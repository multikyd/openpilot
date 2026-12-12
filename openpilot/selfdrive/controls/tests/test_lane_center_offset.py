import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.controls.lib import lane_path as lane_module
from openpilot.selfdrive.controls.lib.lateral_planner import get_lane_center_curvature


class TestLaneCenterOffset(unittest.TestCase):
  def setUp(self):
    self.values = {
      'LaneCenterOffset': -0.03, 'LeftEdgeOffset': 0.0, 'RightEdgeOffset': 0.0,
      'CameraLateralOffsetM': 0.04, 'LaneCurveBiasM': 0.0,
    }
    params = SimpleNamespace(get=lambda key, **kwargs: self.values[key])
    with patch.object(lane_module, 'Params', lambda: params):
      self.lp = lane_module.LanePlanner()
    self.lp.d_prob = 1.0
    self.lp.lane_width = 3.5
    self.cs = SimpleNamespace(vEgo=20., leftBlinker=False, rightBlinker=False, steeringPressed=False)

  def settle(self, active=True, frames=250):
    return [self.lp._get_lane_center_offset(self.cs, active) for _ in range(frames)]

  def test_straight_left_preference(self):
    self.assertAlmostEqual(self.settle()[-1], -0.03, places=7)

  def test_curve_fades_symmetrically(self):
    for curvature, expected in [(0.002, -0.03), (0.0035, -0.015), (0.005, 0.0), (-0.0035, -0.015), (-0.01, 0.0)]:
      self.lp.lane_center_curvature = curvature
      self.assertAlmostEqual(self.settle()[-1], expected, places=7)

  def test_straight_curve_transition_is_smooth(self):
    straight = self.settle()
    self.lp.lane_center_curvature = 0.01
    curve = self.settle()
    self.assertLess(max(abs(x) for x in np.diff(straight + curve)), 0.002)
    self.assertTrue(np.all(np.diff(curve) >= -1e-12))
    self.assertAlmostEqual(curve[-1], 0.0, places=7)

  def test_laneless_has_no_added_offset_even_after_straight(self):
    self.settle()
    self.assertEqual(self.lp._get_lane_center_offset(self.cs, False), 0.0)

  def test_blinker_disables_added_offset(self):
    self.settle()
    for side in ['leftBlinker', 'rightBlinker']:
      setattr(self.cs, side, True)
      self.assertEqual(self.lp._get_lane_center_offset(self.cs, True), 0.0)
      setattr(self.cs, side, False)

  def test_confidence_limits_left_preference_independently_of_width(self):
    self.settle()
    self.lp.d_prob = 0.3
    self.assertEqual(self.lp._get_lane_center_offset(self.cs, True), 0.0)
    self.lp.d_prob = 0.55
    self.assertAlmostEqual(self.lp._get_lane_center_offset(self.cs, True), -0.015, places=7)
    self.lp.d_prob = 1.0
    for width in (2.6, 2.8, 2.9, 3.0):
      self.lp.lane_width = width
      self.assertAlmostEqual(self.lp._get_lane_center_offset(self.cs, True), -0.03, places=7)

  def test_positive_preference_retains_width_scaling(self):
    self.lp.lane_center_offset = .05
    for width, expected in ((2.8, 0.), (2.9, .025), (3.0, .05)):
      self.lp.lane_width = width
      self.assertAlmostEqual(self.settle()[-1], expected, places=7)

  def test_recorded_three_meter_lane_keeps_full_five_cm_preference(self):
    self.lp.lane_center_offset = -0.05
    self.lp.lane_width = 3.024
    self.assertAlmostEqual(self.settle()[-1], -0.05, places=7)

  def test_parameter_disable_and_bound(self):
    self.lp.lane_center_offset = 0.0
    self.assertEqual(self.settle()[-1], 0.0)
    for value, expected in [(-1.0, -0.1), (1.0, 0.1)]:
      with self.subTest(value=value):
        self.lp.lane_center_offset = value
        self.assertAlmostEqual(self.settle(frames=300)[-1], expected, places=7)

  def test_invalid_input_does_not_poison_filter(self):
    self.settle()
    for value, curvature in [(None, 0.0), (math.nan, 0.0), (-0.03, math.inf), (-0.03, math.nan)]:
      self.lp.lane_center_offset = value
      self.lp.lane_center_curvature = curvature
      self.assertEqual(self.lp._get_lane_center_offset(self.cs, True), 0.0)
      self.assertTrue(math.isfinite(self.lp.lane_center_offset_filtered.x))

  def test_preview_reduces_preference_before_curve(self):
    t = np.array([0.0, 0.75, 1.5, 3.0])
    speed = np.ones(4) * 20.0
    for sign in [-1.0, 1.0]:
      yaw_rate = np.array([0.0, 0.02, 0.1, 0.2]) * sign
      self.assertAlmostEqual(get_lane_center_curvature(0.0, t, yaw_rate, speed), 0.005)
    self.assertAlmostEqual(get_lane_center_curvature(-0.01, t, np.zeros(4), speed), 0.01)

  def test_preview_invalid_curvature_disables_preference(self):
    t = np.array([0.0, 0.75, 1.5])
    self.lp.lane_center_curvature = get_lane_center_curvature(math.nan, t, np.zeros(3), np.ones(3) * 20)
    self.assertEqual(self.settle()[-1], 0.0)

  def lane_path(self, frames=250, width=3.5):
    n = lane_module.TRAJECTORY_SIZE
    self.lp.ll_t = np.linspace(0.0, 3.0, n)
    self.lp.ll_x = np.linspace(0.0, 60.0, n)
    self.lp.lll_y = np.ones(n) * (-width/2. + self.lp.total_camera_offset)
    self.lp.rll_y = np.ones(n) * (width/2. + self.lp.total_camera_offset)
    self.lp.lll_prob = self.lp.rll_prob = 1.0
    self.lp.lll_std = self.lp.rll_std = 0.05
    line = lambda y: SimpleNamespace(x=self.lp.ll_x, y=np.full(n, y))
    self.lp.narrow_road_model = SimpleNamespace(
      laneLines=[line(-5.), line(-width/2.), line(width/2.), line(5.)],
      laneLineProbs=[.8, 1., 1., .8], laneLineStds=[.1, .05, .05, .1],
      roadEdges=[line(-5.), line(5.)], roadEdgeStds=[.2, .2],
      meta=SimpleNamespace(laneWidthRight=3., desire='none', laneChangeState='off'),
    )
    self.lp.lane_position_ready = self.lp.narrow_right_ready = True
    path = None
    active = False
    for _ in range(frames):
      xyz = np.column_stack([self.lp.ll_x, np.zeros(n), np.zeros(n)])
      path, active = self.lp.get_d_path(self.cs, 20.0, self.lp.ll_t, xyz, 200.0)
    return path, active

  def test_full_lane_path_applies_preference_once(self):
    self.lp.lanefull_mode = True
    path, active = self.lane_path()
    self.assertTrue(active)
    np.testing.assert_allclose(path[:, 1], 0.04 - 0.03, atol=1e-7)

  def test_narrow_straight_path_applies_full_preference_when_room_allows(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    path, active = self.lane_path(width=2.7)
    self.assertTrue(active)
    np.testing.assert_allclose(path[:, 1], .04-.05, atol=1e-7)

  def test_narrow_straight_path_uses_less_preference_when_close_to_the_line(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    self.lp.total_camera_offset = 0.
    path, active = self.lane_path(width=2.6)
    self.assertTrue(active)
    np.testing.assert_allclose(path[:, 1], -.035, atol=1e-7)

  def test_left_edge_bounds_the_preference_and_recovery_ramps_up(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    self.lane_path(width=2.7)
    edge = self.lp.narrow_road_model.roadEdges[0]
    edge.y[5] = -1.28  # A closer edge ahead, even though the nearest point is clear.
    path, _ = self.step_transition()
    self.assertAlmostEqual(path[0, 1], .04)
    edge.y[5] = -5.
    values = [self.step_transition()[0][0, 1] for _ in range(40)]
    self.assertAlmostEqual(values[0], .04-.03*lane_module.DT_MDL)
    self.assertLessEqual(max(-np.diff(values)), .03*lane_module.DT_MDL+1e-10)
    self.assertAlmostEqual(values[-1], .04-.05, places=7)

  def test_narrow_lane_keeps_only_a_small_near_preference_before_a_pinch(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    self.lp.total_camera_offset = .01
    self.lane_path(width=2.65)
    self.cs.leftLaneLine = 21
    self.lp.lane_width_left = self.lp.lane_width_right = 3.2
    self.lp.lane_position_geometry = (.8, .8, .15, .9, -5., 5., -1.325, 1.325)
    for _ in range(70):
      self.step_transition()
    self.assertEqual(self.lp.lane_position_class, 'left_open')

    model = self.lp.narrow_road_model
    model.roadEdgeStds[0] = .15
    edge = model.roadEdges[0]
    edge.y[6] = -1.30
    path, active = self.step_transition()
    self.assertTrue(active)
    self.assertAlmostEqual(self.lp.applied_lane_center_offset, 0.)
    self.assertAlmostEqual(path[0,1], .01-.02)
    self.assertAlmostEqual(path[6,1], .01)
    self.assertTrue(np.all(np.diff(path[:7,1]) >= -1e-12))
    minimum = np.maximum(model.laneLines[1].y+1.265, edge.y+1.31)
    self.assertTrue(np.all(path[:,1] >= minimum-1e-12))

    edge.y[2] = -1.30
    bounded, _ = self.step_transition()
    np.testing.assert_allclose(bounded[:,1], .01, atol=1e-7)
    edge.y[2] = -5.
    restored, _ = self.step_transition()
    self.assertAlmostEqual(restored[0,1], .01-.03*lane_module.DT_MDL)

  def test_missing_line_confidence_and_driver_override_release_left_preference(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    self.lane_path(width=2.7)
    self.lp.narrow_road_model.laneLineProbs[1] = .4
    self.assertAlmostEqual(self.step_transition()[0][0, 1], .04)
    self.lp.narrow_road_model.laneLineProbs[1] = .95
    self.assertLess(self.step_transition()[0][0, 1], .04)
    self.cs.steeringPressed = True
    self.assertAlmostEqual(self.step_transition()[0][0, 1], .04)

  def prepare_rightmost(self, *, width=3.5):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = -.05
    self.lp.path_offset2 = -.01
    self.lane_path(width=width)
    self.cs.leftLaneLine = 11
    self.lp.lane_width_left, self.lp.lane_width_right = 3.2, .6
    self.lp.lane_position_geometry = (.8, .01, .9, .15, -5., width/2.+.45, -width/2., width/2.)
    model = self.lp.narrow_road_model
    model.laneLineProbs[3] = .01
    model.roadEdges[1].y[:] = width/2.+.45
    model.roadEdgeStds[1] = .15
    model.meta.laneWidthRight = .6

  def test_rightmost_straight_replaces_left_preference_gradually(self):
    self.prepare_rightmost(width=2.7)
    values = [self.step_transition()[0][0, 1] for _ in range(120)]
    self.assertLess(values[0], 0.)
    self.assertEqual(self.lp.lane_position_class, 'right')
    self.assertAlmostEqual(values[-1], .04, places=7)
    self.assertAlmostEqual(self.lp.lane_center_offset, -.05)
    self.assertLessEqual(max(np.diff(values)), .03*lane_module.DT_MDL+1e-8)

  def test_rightmost_straight_respects_a_narrowing_edge_ahead(self):
    self.prepare_rightmost()
    for _ in range(140):
      self.step_transition()
    edge = self.lp.narrow_road_model.roadEdges[1]
    edge.y[5] = 1.32
    self.assertAlmostEqual(self.step_transition()[0][0, 1], .01, places=7)
    edge.y[5] = 2.2
    recovered = self.step_transition()[0][0, 1]
    self.assertAlmostEqual(recovered, .01+.03*lane_module.DT_MDL)

  def test_right_preference_requires_fresh_edge_and_no_blindspot(self):
    for case in ('missing edge', 'right neighbor', 'blindspot', 'driver override'):
      with self.subTest(case=case):
        self.setUp()
        self.prepare_rightmost()
        for _ in range(140):
          self.step_transition()
        if case == 'missing edge':
          self.lp.narrow_road_model.roadEdgeStds[1] = 1.
        if case == 'right neighbor':
          self.lp.lane_width_right = 3.2
          self.lp.lane_position_geometry = (.8, .8, .9, .15, -5., 5., -1.75, 1.75)
        if case == 'blindspot':
          self.cs.rightBlindspot = True
        if case == 'driver override':
          self.cs.steeringPressed = True
        self.assertAlmostEqual(self.step_transition()[0][0, 1], .02)
        self.assertEqual(self.lp.applied_lane_center_offset, 0.)

  def test_rightmost_curves_keep_center_left_and_right_edge_on_matching_turn(self):
    self.prepare_rightmost()
    for curvature, expected in ((-.004, 0.), (.004, .04)):
      self.lp.curvature = curvature
      self.lp.lane_center_curvature = abs(curvature)
      for _ in range(140):
        path, _ = self.step_transition()
      self.assertAlmostEqual(path[0, 1], expected, places=7)

  def test_laneless_preserves_old_calibration_total(self):
    self.lp.lanefull_mode = False
    self.lp.path_offset = -0.01
    self.lp.path_offset2 = 0.02
    path, active = self.lane_path()
    self.assertFalse(active)
    np.testing.assert_allclose(path[:, 1], 2 * (-0.01 + 0.02), atol=1e-12)

  def test_disabled_preference_preserves_lane_calibration_total(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = 0.0
    self.lp.total_camera_offset = 0.05
    self.lp.path_offset = -0.01
    self.lp.path_offset2 = 0.02
    path, active = self.lane_path()
    self.assertTrue(active)
    np.testing.assert_allclose(path[:, 1], 0.05 + 2 * (-0.01 + 0.02), atol=1e-12)

  def prepare_transition(self):
    self.lp.lanefull_mode = True
    self.lp.lane_center_offset = 0.0
    self.lane_path(frames=1)
    self.lp.lane_position_ready = self.lp.narrow_right_ready = False
    self.lp.lll_y[:] = -1.50
    self.lp.rll_y[:] = 2.00

  def step_transition(self):
    n = lane_module.TRAJECTORY_SIZE
    xyz = np.column_stack([self.lp.ll_x, np.zeros(n), np.zeros(n)])
    return self.lp.get_d_path(self.cs, 20., self.lp.ll_t, xyz, 200.)

  def test_reentry_waits_for_confirmation_then_ramps_lane_path(self):
    self.prepare_transition()
    self.lp.d_prob_count = 0
    for _ in range(20):
      path, active = self.step_transition()
      self.assertFalse(active)
      np.testing.assert_allclose(path[:, 1], 0.)
    weights = []
    for _ in range(10):
      path, active = self.step_transition()
      self.assertTrue(active)
      weights.append(self.lp.lane_path_weight)
      np.testing.assert_allclose(path[:, 1], .25 * self.lp.lane_path_weight)
    np.testing.assert_allclose(weights, np.arange(1, 11) / 10., atol=1e-12)

  def test_exit_and_confidence_loss_do_not_hold_old_lane_path(self):
    self.prepare_transition()
    for _ in range(35):
      self.step_transition()
    self.assertAlmostEqual(self.lp.lane_path_weight, 1.)
    self.lp.lll_prob, self.lp.rll_prob = .6, 0.
    self.step_transition()
    self.assertLessEqual(self.lp.lane_path_weight, .6)
    self.lp.lll_prob = self.lp.rll_prob = 0.
    path, active = self.step_transition()
    self.assertFalse(active)
    self.assertEqual(self.lp.lane_path_weight, 0.)
    np.testing.assert_allclose(path[:, 1], 0.)
    self.lp.lll_prob = self.lp.rll_prob = 1.
    for _ in range(35):
      self.step_transition()
    self.lp.lanefull_mode = False
    path, active = self.step_transition()
    self.assertFalse(active)
    self.assertEqual(self.lp.lane_path_weight, 0.)
    np.testing.assert_allclose(path[:, 1], 0.)

  def test_lane_change_releases_path_and_requires_new_confirmation(self):
    self.prepare_transition()
    for _ in range(35):
      self.step_transition()
    self.lp.lane_change_multiplier = 0.
    path, active = self.step_transition()
    self.assertFalse(active)
    self.assertEqual(self.lp.lane_path_weight, 0.)
    np.testing.assert_allclose(path[:, 1], 0.)
    self.lp.lane_change_multiplier = 1.
    for _ in range(20):
      self.assertFalse(self.step_transition()[1])
    self.assertTrue(self.step_transition()[1])
    self.assertAlmostEqual(self.lp.lane_path_weight, .1)


if __name__ == '__main__':
  unittest.main()
