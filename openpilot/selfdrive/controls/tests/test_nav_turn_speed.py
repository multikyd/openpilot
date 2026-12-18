import ast
from pathlib import Path
from types import SimpleNamespace as NS
import math
import unittest

import numpy as np

from openpilot.selfdrive.kisapilot.turn_speed import TurnSpeed, lane_numbers, reserved_lane_hint, turn_factor, turn_target


class Messages(dict):
  def __init__(self):
    super().__init__(carState=NS(steeringAngleDeg=0.), controlsState=NS(curvature=0.),
                     lateralPlan=NS(lProb=.9, rProb=.9, laneWidth=3.3),
                     modelV2=NS(orientationRate=NS(z=[-.1]*33), velocity=NS(x=[10.]*33)))
    self.valid = dict.fromkeys(self, True)
    self.recv_time = dict.fromkeys(self, 100.)


class TestNavigationTurnSpeed(unittest.TestCase):
  def setUp(self):
    self.sm = Messages()
    self.policy = TurnSpeed()
    self.policy.lanes, self.policy.current = 4, 1

  def test_reserved_lane_uses_current_lane_and_provider(self):
    for field in ('nSdiType', 'nSdiPlusType'):
      for lane in (0, 1, 2):
        self.assertTrue(reserved_lane_hint('tmap', {field: '9'}, lane))
      self.assertFalse(reserved_lane_hint('tmap', {field: 9}, 3))
      self.assertFalse(reserved_lane_hint('naver-map', {field: 9}, 2))
    self.assertTrue(reserved_lane_hint('naver-map', {'szSdiDescr': '\ubc84\uc2a4 \uc804\uc6a9'}, 2))
    self.assertFalse(reserved_lane_hint('tmap', {'nSdiPlusType': 22}, 0))

  def test_one_is_neutral(self):
    self.assertEqual(turn_factor(None), 1.)
    self.assertEqual(turn_factor(math.nan), 1.)
    self.assertEqual(turn_factor(0.), 0.)
    for code, base in ((12, 30.), (13, 25.)):
      for factor in (.8, .9, 1., 1.1, 1.2):
        self.assertAlmostEqual(turn_target(code, factor), base*factor)

  def test_factor_above_previous_limit(self):
    for value, expected in ((1.25, 1.25), (2.0, 2.0), (2.1, 2.0)):
      with self.subTest(value=value):
        factor = turn_factor(value)
        self.assertEqual(factor, expected)
        self.assertAlmostEqual(turn_target(12, factor), 30. * expected)
        self.assertAlmostEqual(turn_target(13, factor), 25. * expected)

  def test_lane_count_and_width(self):
    self.assertEqual(lane_numbers(dict(currentLane='3', nLaneCount=3)), (3, 3))
    self.assertEqual(lane_numbers(dict(currentLane=4, nLaneCount=3)), (3, 0))
    self.assertEqual(lane_numbers(dict(currentLane=True, nLaneCount=None)), (0, 0))
    for count, expected in enumerate((30., 25.5, 28.5, 33., 36.)):
      self.assertAlmostEqual(turn_target(12, 1., lanes=count, road_width=10., lane_width=3.3, gentle=True), expected)
    self.assertLess(turn_target(12, 1., lanes=4, road_width=5., lane_width=3.3, gentle=True), 30.)
    self.assertLess(turn_target(12, 1., lanes=4, road_width=12., lane_width=2.7, gentle=True), 30.)
    self.assertEqual(turn_target(12, 1., lanes=4, road_width=10., lane_width=3.3), 30.)
    self.assertLess(turn_target(13, 1., lanes=3, current=3), turn_target(13, 1., lanes=3, current=2))
    self.assertLess(turn_target(19, 1.), turn_target(13, 1.))

  def test_preview_and_lateral_limits(self):
    def target():
      return self.policy.update(self.sm, 100., 12, 15., 10., 1., 10., 50., True)
    self.assertEqual(target(), 36.)
    self.sm.valid['modelV2'] = False
    self.assertEqual(target(), 30.)
    self.sm['controlsState'].curvature = -.05
    self.sm['carState'].steeringAngleDeg = 80.
    self.assertAlmostEqual(target(), 3.6*math.sqrt(1.5/.05))
    speeds = [turn_target(12, scale, curvature=.05) for scale in (.9, 1., 1.1)]
    self.assertLess(speeds[0], speeds[1])
    self.assertLess(speeds[1], speeds[2])
    self.assertAlmostEqual(speeds[2], 3.6*math.sqrt(1.7/.05))
    self.assertEqual(turn_target(12, 1.2, road_limit=20.), 20.)

  def test_stale_and_opposite_preview_never_boost(self):
    self.assertEqual(self.policy.update(self.sm, 100., 12, 15., 10., 1., 10., 50., False), 30.)
    self.sm['modelV2'].orientationRate.z = [.1]*33
    self.assertEqual(self.policy.update(self.sm, 100., 12, 15., 10., 1., 10., 50., True), 30.)
    self.sm['modelV2'].orientationRate.z = [-.1]*33
    self.assertEqual(self.policy.update(self.sm, 101., 12, 15., 10., 1., 10., 50., True), 30.)

  def test_fresh_local_junction_reduces_entry_speed_before_vision_sees_turn(self):
    for code, expected in ((12, 25.), (13, 20.)):
      self.policy.reset()
      self.assertEqual(self.policy.update(self.sm, 100., code, 45., 10., 1.5, 8., 30., False), 30.)
      self.assertEqual(self.policy.update(self.sm, 100., code, 45., 10., 1.5, 8., 30., True), expected)
      self.policy.reset()
      self.assertEqual(self.policy.update(self.sm, 100., code, 45., 10., 0., 8., 30., True), 0.)

  def test_approach_envelope_and_next_turn(self):
    path = Path(__file__).parents[2]/'kisapilot/nav_guidance.py'
    tree = ast.parse(path.read_text(encoding='utf8'))
    methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and
               n.name in ('update_auto_turn', 'calculate_current_speed')]
    env = dict(time=NS(monotonic=lambda: 100.), np=np, math=math, turn_target=turn_target)
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(path), 'exec'), env)
    h = NS(nRoadLimitSpeed=50., nTBTNextRoadWidth=10., nTBTTurnType=12, nTBTTurnTypeNext=13,
           autoTurnControlTurnEnd=4., autoNaviSpeedDecelRate=1.2, tbt_blinker_stamp=100.,
           _track_turn_window=lambda ready: None)
    h.calculate_current_speed = lambda *args: env['calculate_current_speed'](h, *args)
    for distance in (10., 50., 100., 180.):
      caps = []
      for factor in (0., .8, .9, 1., 1.1, 1.2):
        h.turn_speed = TurnSpeed()
        h.turn_speed_factor = factor
        caps.append(env['update_auto_turn'](h, 36., self.sm, 1, distance, True)[0])
      self.assertEqual(caps[0], 250.)
      self.assertTrue(all(a < b for a, b in zip(caps[1:], caps[2:])))
    h.turn_speed.lanes = h.turn_speed.current = 4
    self.assertEqual(env['update_auto_turn'](h, 36., self.sm, 2, 10., False)[2], 30.)
    self.assertEqual(env['update_auto_turn'](h, 36., self.sm, 7, 10., False)[2], 1.)
