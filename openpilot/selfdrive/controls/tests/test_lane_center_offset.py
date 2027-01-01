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
    for value, expected in [(-1.0, -0.30), (1.0, 0.30)]:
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
    self.assertAlmostEqual(self.lp.applied_lane_center_offset+self.lp.lane_position_offset, 0.)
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
    self.assertAlmostEqual(values[-1], .05, places=7)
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

  def test_rightmost_curves_favor_the_right_edge_in_both_directions(self):
    self.prepare_rightmost()
    for curvature, expected in ((-.004, .03), (.004, .05)):
      self.lp.curvature = curvature
      self.lp.lane_center_curvature = abs(curvature)
      for _ in range(140):
        path, _ = self.step_transition()
      self.assertAlmostEqual(path[0, 1], expected, places=7)

  def test_confirmed_right_edge_keeps_preference_through_faded_right_paint(self):
    for curvature, expected in ((0., .05), (-.004, .03), (.004, .05)):
      with self.subTest(curvature=curvature):
        self.setUp()
        self.prepare_rightmost()
        self.lp.curvature = curvature
        self.lp.lane_center_curvature = abs(curvature)
        for _ in range(140):
          self.step_transition()
        model = self.lp.narrow_road_model
        for probability in (.58, .92)*6:
          self.lp.rll_prob = model.laneLineProbs[2] = probability
          path, active = self.step_transition()
          self.assertTrue(active)
          self.assertEqual(self.lp.lane_position_class, 'right')
          self.assertAlmostEqual(path[0, 1], expected, places=6)

  def test_faded_right_paint_requires_the_edge_to_remain_consistent_ahead(self):
    self.prepare_rightmost()
    self.lp.rll_prob = self.lp.narrow_road_model.laneLineProbs[2] = .58
    for _ in range(140):
      self.step_transition()
    self.lp.narrow_road_model.roadEdges[1].y[5] = 4.2
    path, active = self.step_transition()
    self.assertTrue(active)
    self.assertAlmostEqual(path[0, 1], .02, places=6)
    self.assertAlmostEqual(self.lp.applied_lane_center_offset, 0.)

  def test_rightmost_opposite_curve_checks_the_road_edge_ahead(self):
    self.prepare_rightmost()
    self.lp.curvature = -.004
    self.lp.lane_center_curvature = .004
    for _ in range(140):
      self.step_transition()
    self.lp.narrow_road_model.roadEdges[1].y[4] = 1.32
    for _ in range(60):
      path, _ = self.step_transition()
    self.assertLessEqual(path[0, 1], .010001)

  def prepare_left_position(self, kind):
    self.prepare_rightmost()
    edge = kind == 'left'
    self.cs.leftLaneLine = 21 if kind == 'left_open' else 11
    self.lp.lane_width_left, self.lp.lane_width_right = (.6 if edge else 3.2), 3.2
    outer_prob = .01 if edge else .8
    edge_std = .15 if edge else .9
    edge_y = -2.2 if edge else -5.
    self.lp.lane_position_geometry = (outer_prob, .8, edge_std, .9, edge_y, 5., -1.75, 1.75)
    model = self.lp.narrow_road_model
    model.laneLineProbs[0], model.laneLineProbs[3] = outer_prob, .8
    model.roadEdges[0].y[:] = edge_y
    model.roadEdges[1].y[:] = 5.
    model.roadEdgeStds[:] = [edge_std, .9]
    model.meta.laneWidthRight = 3.2

  def prepare_left_tracking(self):
    self.prepare_left_position('left_open')
    self.lp.lane_center_offset = -.06
    self.lp.path_offset2 = 0.
    self.cs.vEgo = 16.
    model = self.lp.narrow_road_model
    # KYD: Reproduce a car 12 cm right of centre with a persistent left preference.
    self.lp.lll_y -= .12
    self.lp.rll_y -= .12
    for line in model.laneLines:
      line.y -= .12
    model.timestampEof = 1_000_000_000
    for _ in range(160):
      model.timestampEof += 50_000_000
      self.step_transition()
    self.assertAlmostEqual(self.lp.applied_lane_center_offset, -.06, places=5)
    self.assertGreater(self.lp.left_tracking_gain, 0.)
    return model

  def test_flicker_holds_only_established_preference_then_fades(self):
    for side in (1, 2):
      with self.subTest(side=side):
        self.setUp()
        model = self.prepare_left_tracking()
        model.laneLineProbs[side] = .55
        offsets = []
        for _ in range(13):
          model.timestampEof += 50_000_000
          self.step_transition()
          offsets.append(self.lp.applied_lane_center_offset)
          self.assertEqual(self.lp.left_tracking_gain, 0.)
        np.testing.assert_allclose(offsets[:5], -.06, atol=1e-5)
        self.assertTrue(np.all(np.diff(offsets) >= -1e-9))
        self.assertAlmostEqual(offsets[7], -.06 * .2 / .35, places=5)
        self.assertEqual(offsets[-1], 0.)
        model.laneLineProbs[side] = .95
        self.step_transition()
        self.assertAlmostEqual(self.lp.applied_lane_center_offset, -.03 * lane_module.DT_MDL)

  def test_flicker_respects_new_clearance_and_cannot_rearm_itself(self):
    model = self.prepare_left_tracking()
    model.laneLineProbs[1] = .6
    model.roadEdgeStds[0] = .1
    model.roadEdges[0].y[4] = -1.4
    model.timestampEof += 50_000_000
    path, _ = self.step_transition()
    self.assertAlmostEqual(path[4, 1], -1.4 + 1.25 + .4 * .1)
    self.assertEqual(self.lp.applied_lane_center_offset, 0.)
    self.assertAlmostEqual(self.lp.lane_position_offset, -.03, places=5)
    model.roadEdges[0].y[4] = -1.35
    model.timestampEof += 50_000_000
    self.step_transition()
    self.assertEqual(self.lp.applied_lane_center_offset, 0.)
    model.roadEdges[0].y[4] = -5.
    model.timestampEof += 50_000_000
    self.step_transition()
    self.assertEqual(self.lp.applied_lane_center_offset, 0.)

  def test_flicker_cannot_increase_offset_when_uncertainty_recovers(self):
    model = self.prepare_left_tracking()
    model.laneLineProbs[1] = .6
    for std in (.325, .15):
      model.timestampEof += 50_000_000
      model.laneLineStds[1] = std
      self.step_transition()
      self.assertAlmostEqual(self.lp.applied_lane_center_offset, -.03, places=5)
    model.laneLineProbs[1] = .95
    self.step_transition()
    self.assertAlmostEqual(self.lp.applied_lane_center_offset, -.03 - .03 * lane_module.DT_MDL, places=5)

  def test_flicker_release_conditions(self):
    for case in ('driver', 'blinker', 'curve', 'blindspot', 'mode', 'inactive', 'stale', 'both', 'loss', 'std', 'width'):
      with self.subTest(case=case):
        self.setUp()
        model = self.prepare_left_tracking()
        model.laneLineProbs[1] = .6
        if case != 'stale':
          model.timestampEof += 50_000_000
        if case == 'driver':
          self.cs.steeringPressed = True
        elif case == 'blinker':
          self.cs.rightBlinker = True
        elif case == 'curve':
          self.lp.lane_center_curvature = .003
        elif case == 'blindspot':
          self.cs.leftBlindspot = True
        elif case == 'mode':
          self.lp.lanefull_mode = False
        elif case == 'inactive':
          self.lp.narrow_right_ready = False
        elif case == 'both':
          model.laneLineProbs[2] = .6
        elif case == 'loss':
          model.laneLineProbs[1] = .4
        elif case == 'std':
          model.laneLineStds[1] = .45
        elif case == 'width':
          model.laneLines[2].y[4] += .5
        self.step_transition()
        self.assertEqual(self.lp.applied_lane_center_offset, 0.)
        self.assertEqual(self.lp.left_tracking_gain, 0.)
        self.assertIsNone(self.lp.confirmed_left_preference)

  def test_sustained_drift_smooths_path_weight_without_moving_reference(self):
    self.prepare_left_tracking()
    path = np.array([[0., -.16], [8., -.16], [12., -.16]])
    original = path.copy()
    corridor = (path[:, 0], np.full(3, .3))
    def tick():
      self.lp._update_left_tracking(self.cs, path, corridor, 0.)
      return self.lp.left_tracking_gain

    self.lp.straight_left_time = .45
    self.assertLessEqual(max(tick() for _ in range(60)), .4)
    self.lp.straight_left_time = .55
    gains = [tick() for _ in range(60)]
    self.assertGreater(gains[-1], .6)
    self.assertLessEqual(max(gains), .7)
    self.assertLessEqual(max(np.diff(gains)), .4*lane_module.DT_MDL+1e-9)
    np.testing.assert_array_equal(path, original)

    self.lp.lane_position_candidate = 'unknown'
    falling = [gains[-1]] + [tick() for _ in range(8)]
    self.assertTrue(np.all(np.diff(falling) < 0.))
    self.assertGreaterEqual(min(np.diff(falling)), -.6*lane_module.DT_MDL-1e-9)
    self.lp.lane_position_candidate = self.lp.lane_position_class
    path[1,1] = -.03
    self.assertLess(tick(), falling[-1])
    path[1,1] = .01
    self.assertEqual(tick(), 0.)

  def test_tracking_exits_on_conflict_or_lost_clearance(self):
    self.prepare_left_tracking()
    path = np.array([[0., -.16], [8., -.16]])
    for candidate, room in (('right', .3), ('single', .3), ('left_open', .07)):
      self.lp.lane_position_candidate = candidate
      self.lp.left_tracking_gain = .5
      self.lp.straight_left_time = 1.
      self.lp._update_left_tracking(self.cs, path, (path[:,0], np.array([.3, room])), 0.)
      self.assertEqual(self.lp.left_tracking_gain, 0.)

  def test_tracking_gain_respects_target_and_driver(self):
    model = self.prepare_left_tracking()
    self.assertLessEqual(self.lp.left_tracking_gain, .4)
    self.cs.steeringPressed = True
    self.step_transition()
    self.assertEqual(self.lp.left_tracking_gain, 0.)
    self.cs.steeringPressed = False
    gains = []
    for _ in range(60):
      self.step_transition()
      gains.append(self.lp.left_tracking_gain)
    self.assertGreater(gains[-1], .2)
    self.assertLessEqual(max(np.diff(gains)), .5 * lane_module.DT_MDL + 1e-9)
    self.lp.lll_y += .25
    self.lp.rll_y += .25
    for line in model.laneLines:
      line.y += .25
    self.step_transition()
    self.assertEqual(self.lp.left_tracking_gain, 0.)

  def test_persistent_right_drift_uses_only_remaining_straight_preference(self):
    for kind, expected in (('left', -.13), ('middle', -.10)):
      with self.subTest(kind=kind):
        self.setUp()
        self.prepare_left_position(kind)
        self.lp.path_offset2 = 0.
        self.lp.lane_center_offset = -.10
        self.cs.vEgo = 18.8
        for _ in range(240):
          self.step_transition()
        self.assertEqual(self.lp.straight_left_shift, 0.)
        self.lp.lll_y -= .08
        self.lp.rll_y -= .08
        for line in self.lp.narrow_road_model.laneLines:
          line.y -= .08
        self.lp.lane_position_geometry = (*self.lp.lane_position_geometry[:-2], -1.83, 1.67)
        values = [self.step_transition()[0][0,1]+.08 for _ in range(70)]
        self.assertAlmostEqual(values[0], values[8])
        self.assertLessEqual(max(abs(np.diff(values))), .03*lane_module.DT_MDL+1e-8)
        self.assertAlmostEqual(values[-1], expected, places=6)
        self.lp.lane_position_geometry = (0., 0., .9, .9, -5., 5., -1.83, 1.67)
        before = self.lp.straight_left_shift
        self.step_transition()
        self.assertEqual(self.lp.lane_position_candidate, 'unknown')
        self.assertAlmostEqual(self.lp.straight_left_shift, max(0., before-.03*lane_module.DT_MDL))
        self.cs.leftBlindspot = True
        self.step_transition()
        self.assertEqual(self.lp.straight_left_shift, 0.)

  def test_middle_residual_builds_gradually_and_yields_to_clearance(self):
    self.prepare_left_tracking()
    p = self.lp
    p.lane_position_class = p.lane_position_candidate = 'middle'
    p.lane_position_geometry = (*p.lane_position_geometry[:-2], -1.58, 1.42)
    p.straight_left_time = p.straight_left_shift = 0.
    p.applied_near_left_offset = .06
    p.applied_lane_center_offset = -.06
    path = np.array([[0., -.14], [10., -.14]])
    def tick(clearance=.25, existing=0.):
      return p._straight_left_recovery(self.cs, path, (path[:,0], np.array([.25, clearance])), existing)
    values = [tick() for _ in range(60)]
    self.assertTrue(all(v == 0. for v in values[:9]))
    self.assertLessEqual(max(abs(np.diff(values))), .02*lane_module.DT_MDL+1e-9)
    self.assertAlmostEqual(values[-1], -.03)
    self.assertAlmostEqual(tick(existing=-.02), -.01)
    p.l_prob = .7
    self.assertAlmostEqual(tick(), -.0295)
    p.l_prob = .95
    self.assertAlmostEqual(tick(.10), -.01)
    self.assertEqual(tick(.09), 0.)
    for _ in range(60):
      tick()
    # Being at lane centre still leaves six centimetres to the target.
    p.lane_position_geometry = (*p.lane_position_geometry[:-2], -1.5, 1.5)
    path[:, 1] = -.06
    for _ in range(60):
      tick()
    self.assertLess(tick(), -.01)
    p.lane_position_geometry = (*p.lane_position_geometry[:-2], -1.44, 1.56)
    path[:, 1] = 0.
    for _ in range(65):
      tick()
    self.assertEqual(tick(), 0.)
    p.lane_position_geometry = (*p.lane_position_geometry[:-2], -1.58, 1.42)
    path[:, 1] = -.14
    self.cs.leftBlindspot = True
    self.assertTrue(all(tick() == 0. for _ in range(60)))
    self.cs.leftBlindspot = False
    path[1,1] = .01
    self.assertTrue(all(tick() == 0. for _ in range(60)))

  def test_middle_short_variance_spike_does_not_renew_preference(self):
    model = self.prepare_left_tracking()
    p = self.lp
    p.lane_position_class = p.lane_position_candidate = 'middle'
    model.laneLineStds[1] = .326
    model.laneLineProbs[1] = .92
    model.laneLineStds[2] = .11
    def limit(age):
      model.timestampEof = p.confirmed_left_preference[0]+int(age*1e9)
      path = np.column_stack((p.ll_x, np.full_like(p.ll_x, -.12), np.zeros_like(p.ll_x)))
      return p._lane_preference_limits(self.cs, path, 0.)[0]
    self.assertAlmostEqual(limit(.05), -.06, places=5)
    self.assertGreater(limit(.2), -.04)
    self.assertEqual(limit(.61), 0.)
    model.laneLineProbs[1] = .7
    self.assertGreater(limit(.05), -.04)
    self.cs.leftBlindspot = True
    self.assertEqual(limit(.05), 0.)

  def test_straight_recovery_respects_existing_shift_and_forward_room(self):
    self.prepare_left_tracking()
    self.lp.lane_position_geometry = (*self.lp.lane_position_geometry[:-2], -1.87, 1.63)
    self.lp.applied_lane_center_offset = -.1
    self.lp.lane_center_offset = -.1
    self.lp.applied_near_left_offset = .1
    self.lp.straight_manual_weight = 0.  # Existing partial preference at bend entry.
    path = np.array([[0., -.16], [10., -.16]])
    def correction(room=.25, existing=0.):
      return self.lp._straight_left_recovery(self.cs, path, (path[:,0], np.array([.25,room])), existing)
    for _ in range(60):
      correction()
    self.assertAlmostEqual(correction(), -.04)
    self.assertAlmostEqual(correction(existing=-.03), -.01)
    self.assertAlmostEqual(correction(existing=-.05), 0.)
    self.assertAlmostEqual(correction(.14), -.01)
    self.assertEqual(correction(.12), 0.)
    for key, value in (('lane_position_class', 'right'), ('lane_center_curvature', .003), ('narrow_right_shift', .02)):
      previous = getattr(self.lp, key)
      setattr(self.lp, key, value)
      self.assertTrue(all(correction()==0. for _ in range(40)))
      setattr(self.lp, key, previous)

  def test_straight_targets_include_camera_and_configured_left_offset(self):
    for setting in (0., -.04, -.05, -.06, -.07, -.08, -.1):
      expected = {'middle': setting, 'left_open': setting, 'left': setting-.03, 'right': .05}
      for kind, target in expected.items():
        with self.subTest(kind=kind, setting=setting):
          self.setUp()
          if kind == 'right':
            self.prepare_rightmost()
          else:
            self.prepare_left_position(kind)
          self.lp.path_offset2 = 0.
          self.lp.lane_center_offset = setting
          for _ in range(240):
            path, active = self.step_transition()
          self.assertTrue(active)
          self.assertEqual(self.lp.lane_position_class, kind)
          self.assertAlmostEqual(path[0, 1], target, places=7)

  def test_extended_range_slews_in_both_directions_and_caps_raw_values(self):
    self.prepare_left_position('middle')
    self.lp.path_offset2 = 0.
    self.lp.lane_center_offset = 0.
    for _ in range(220):
      path, _ = self.step_transition()
    for setting in (-.30, .30, -.50, .50, 0.):
      self.lp.lane_center_offset = setting
      samples = [path[0, 1]]
      for _ in range(640):
        path, _ = self.step_transition()
        samples.append(path[0, 1])
      self.assertLessEqual(max(abs(np.diff(samples))), .03*lane_module.DT_MDL+1e-8)
      self.assertAlmostEqual(samples[-1], np.clip(setting, -.30, .30), places=6)

  def test_extended_preference_checks_forward_room_and_conflicts_on_both_sides(self):
    for side in (-1, 1):
      with self.subTest(side=side):
        self.setUp()
        self.prepare_left_position('middle')
        self.lp.path_offset2 = 0.
        self.lp.lane_center_offset = side*.30
        for _ in range(440):
          self.step_transition()
        self.assertAlmostEqual(self.lp.extended_lane_offset, side*.20, places=6)
        m = self.lp.narrow_road_model
        edge = 0 if side < 0 else 1
        m.laneLineStds[edge+1] = .26
        self.step_transition()
        self.assertAlmostEqual(side*self.lp.extended_lane_offset, .195, places=6)
        m.laneLineStds[edge+1] = .05
        m.roadEdgeStds[edge] = .1
        m.roadEdges[edge].y[4] = side*1.45
        path, _ = self.step_transition()
        self.assertLessEqual(side*path[4, 1], 1.45-1.25-.04+1e-8)
        m.roadEdges[edge].y[4] = side*5.
        before = self.lp.extended_lane_offset
        self.step_transition()
        self.assertLessEqual(abs(self.lp.extended_lane_offset-before), .001501)
        for key in ('leftBlindspot' if side < 0 else 'rightBlindspot', 'steeringPressed', 'leftBlinker'):
          setattr(self.cs, key, True)
          self.step_transition()
          self.assertEqual(self.lp.extended_lane_offset, 0.)
          setattr(self.cs, key, False)
          self.step_transition()
        m.laneLineStds[edge+1] = .5
        self.step_transition()
        self.assertEqual(self.lp.extended_lane_offset, 0.)

  def test_extended_range_scales_to_narrowest_preview_width(self):
    self.prepare_left_position('middle')
    self.lp.path_offset2 = 0.
    self.lp.lane_center_offset = -.30
    m = self.lp.narrow_road_model
    # Width at 7.5 m narrows from 3.5 to 3.15 m. Leave ample left room.
    m.laneLines[2].y[4] = 1.40
    for _ in range(450):
      path, _ = self.step_transition()
    self.assertAlmostEqual(self.lp.extended_lane_offset, -.10, places=6)
    self.assertAlmostEqual(path[0, 1], -.20, places=6)
    m.laneLines[2].y[4] = 1.04
    self.step_transition()
    self.assertAlmostEqual(self.lp.extended_lane_offset, -.0985, places=6)
    for _ in range(80):
      self.step_transition()
    self.assertEqual(self.lp.extended_lane_offset, 0.)

  def test_extended_preference_leaves_rightmost_and_bends_unchanged(self):
    for side in (-1, 1):
      for kind in ('right', 'middle'):
        with self.subTest(kind=kind, side=side):
          self.setUp()
          if kind == 'right':
            self.prepare_rightmost()
          else:
            self.prepare_left_position(kind)
            self.lp.curvature = self.lp.lane_center_curvature = .004
          self.lp.lane_center_offset = side*.30
          for _ in range(240):
            self.step_transition()
          self.assertEqual(self.lp.extended_lane_offset, 0.)

  def test_live_straight_preference_is_proportional_and_rate_limited(self):
    for kind, bonus in (('middle', 0.), ('left_open', 0.), ('left', -.03)):
      with self.subTest(kind=kind):
        self.setUp()
        self.prepare_left_position(kind)
        self.lp.path_offset2 = 0.
        self.lp.lane_center_offset = -.07
        for _ in range(250):
          path, _ = self.step_transition()
        previous = path[0, 1]
        self.assertAlmostEqual(previous, -.07+bonus, places=6)
        for setting in (-.10, -.07, -.05, 0., .05, .10, -.10):
          self.lp.lane_center_offset = setting
          samples = [previous] + [self.step_transition()[0][0,1] for _ in range(360)]
          changes = np.diff(samples)
          self.assertLessEqual(max(abs(changes)), .03*lane_module.DT_MDL+1e-8)
          self.assertTrue(np.all(changes*np.sign(setting+bonus-previous) >= -1e-8))
          self.assertAlmostEqual(samples[-1], setting+bonus, places=6)
          previous = samples[-1]

  def test_straight_setting_does_not_move_curve_or_right_edge_target(self):
    for kind, curvature in (('right', 0.), ('right', .004), ('right', -.004),
                            ('middle', .004), ('middle', -.004), ('left', .004), ('left', -.004)):
      with self.subTest(kind=kind, curvature=curvature):
        self.setUp()
        if kind == 'right':
          self.prepare_rightmost()
        else:
          self.prepare_left_position(kind)
        self.lp.curvature = curvature
        self.lp.lane_center_curvature = abs(curvature)
        targets = []
        for setting in (-.07, -.10):
          self.lp.lane_center_offset = setting
          for _ in range(230):
            path, _ = self.step_transition()
          targets.append(path[0,1])
        self.assertAlmostEqual(*targets, places=6)

  def test_leftmost_straight_edge_bonus_checks_the_forward_clearance(self):
    self.prepare_left_position('left')
    self.lp.lane_center_offset = -.05
    for _ in range(240):
      path, _ = self.step_transition()
    self.assertAlmostEqual(path[0, 1], -.08, places=7)
    # A physical edge that narrows ahead consumes the extra room.
    self.lp.narrow_road_model.roadEdges[0].y[5] = -1.35
    for _ in range(100):
      path, _ = self.step_transition()
    self.assertAlmostEqual(path[0, 1], -.06, places=7)
    self.assertGreaterEqual(path[5, 1], -1.35+1.25+.4*.15-1e-9)

  def test_leftmost_curves_favor_the_left_edge_with_camera_and_lane_offsets(self):
    self.prepare_left_position('left')
    for curvature, expected in ((.004, -.02), (-.004, -.04)):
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

  def test_blocked_right_tap_needs_driver_and_clear_adjacent_lane(self):
    self.lp.lane_position_ready = self.lp.narrow_right_ready = self.lp.lanefull_mode = True
    self.lp.lane_change_multiplier = self.lp.r_prob = 1.
    self.lp.lane_width_right = 3.1
    cs = self.cs
    cs.blinkerStalkSupported = cs.blinkerStalkValid = cs.canValid = True
    cs.rightBlinker, cs.rightLaneLine, cs.steeringTorque = True, 10, -300.
    cs.leftBlinkerStalk = cs.rightBlinkerStalk = cs.rightBlindspot = False
    cs.steeringPressed = True
    manual = self.lp._manual_right_change
    for _ in range(15):
      self.assertFalse(manual(cs))  # lamp alone cannot arm the reduction
    cs.rightBlinkerStalk = cs.rightBlindspot = True
    self.assertFalse(manual(cs))
    cs.rightBlinkerStalk = cs.rightBlindspot = False
    for _ in range(9):
      self.assertFalse(manual(cs))
    cs.steeringPressed = False
    for _ in range(4):
      self.assertFalse(manual(cs))
    cs.steeringPressed = True
    self.assertTrue(manual(cs))
    cs.rightLaneLine = 21
    self.assertFalse(manual(cs))
    cs.rightLaneLine = 10
    cs.rightBlindspot = True
    self.assertFalse(manual(cs))
    cs.canValid = False
    self.assertFalse(manual(cs))
    cs.canValid, cs.rightBlindspot = True, False
    for _ in range(45):
      self.assertFalse(manual(cs))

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
