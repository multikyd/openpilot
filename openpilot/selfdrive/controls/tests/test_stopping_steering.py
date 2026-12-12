from types import SimpleNamespace as NS
import unittest

import numpy as np
from openpilot.selfdrive.controls.lib.stopping_steering import StoppingSteering, StraightStopSteering


class TestStoppingSteering(unittest.TestCase):
  def test_stopping_holds_entry_and_allows_unwind(self):
    guard = StoppingSteering()
    args = dict(actual=26.6, speed=.6, acceleration=-.5,
                enabled=True, driver=False, gas=False, blinker=False)
    self.assertEqual(guard.update(28.08, **args), 26.6)
    self.assertEqual(guard.update(20., **args), 20.)
    args['driver'] = True
    self.assertEqual(guard.update(30., **args), 30.)
    self.assertIsNone(guard.anchor)

  def test_normal_driving_and_turning_are_released(self):
    for change in ({'speed':3.}, {'acceleration':.3}, {'gas':True},
                   {'blinker':True}, {'enabled':False}):
      guard = StoppingSteering()
      args = dict(actual=26., speed=.5, acceleration=-.5,
                  enabled=True, driver=False, gas=False, blinker=False)
      guard.update(28., **args)
      args.update(change)
      self.assertEqual(guard.update(32., **args), 32.)
      self.assertIsNone(guard.anchor)



class TestStraightStopSteering(unittest.TestCase):
  def setUp(self):
    self.guard = StraightStopSteering()
    x = np.linspace(0., 30., 33)
    self.model = NS(laneLines=[NS(x=x, y=np.full_like(x, y)) for y in (-4., -1.6, 1.6, 4.)],
                    laneLineProbs=[.1, .7, .7, .1], laneLineStds=[.5, .2, .2, .5],
                    position=NS(x=x, y=np.zeros_like(x)), meta=NS(desire='none', laneChangeState='off'))
    self.t = 10.

  def tick(self, requested=6., actual=1., speed=1., *, active=True, standstill=False, enabled=True, stopping=True):
    self.t += .05
    return self.guard.update(requested, actual, -.75, speed, self.t, self.model, self.t,
                             active=active, standstill=standstill, enabled=enabled, stopping=stopping)

  def test_straight_stop_unwinds_before_steering_turns_off(self):
    self.assertEqual(self.tick(speed=2.6), 6.)
    for _ in range(5):
      self.tick(speed=2.6)
    self.assertAlmostEqual(self.tick(speed=1.), -.75)
    self.assertEqual(self.tick(actual=3., requested=3., speed=0., active=False, standstill=True), 3.)

  def test_launch_removes_old_request_and_blends_back(self):
    for _ in range(8):
      self.tick(speed=0., active=False, standstill=True)
    self.assertAlmostEqual(self.tick(requested=11., actual=-.75, speed=.31, stopping=False), -.75)
    self.assertAlmostEqual(self.tick(requested=-3., actual=-.75, speed=.6, stopping=False), -.75)
    for _ in range(15):
      blended = self.tick(requested=-6., speed=2.8, stopping=False)
    self.assertGreater(blended, -6.)
    self.assertLess(blended, -.75)
    self.assertEqual(self.tick(requested=-6., speed=4.5, stopping=False), -6.)

  def test_large_residual_request_unwinds_from_actual_angle_without_bypassing_launch(self):
    for _ in range(8):
      self.tick(speed=0., actual=5.3, active=False, standstill=True)
    outputs = [self.tick(requested=8., actual=5.3, speed=.31, stopping=False)]
    for _ in range(10):
      outputs.append(self.tick(requested=21.1, actual=5.3, speed=.5, stopping=False))
    self.assertAlmostEqual(outputs[0], 5.3)
    self.assertLessEqual(max(abs(np.diff(outputs))), 12.*.05+1e-9)
    self.assertLess(outputs[-1], 0.)
    self.assertIsNotNone(self.guard.launch_started)
    for _ in range(10):
      outputs.append(self.tick(requested=-5., speed=2.8, stopping=False))
    self.assertLessEqual(max(abs(np.diff(outputs))), 12.*.05+1e-9)

  def test_turn_evidence_releases_an_active_launch(self):
    for _ in range(8):
      self.tick(speed=0., active=False, standstill=True)
    self.tick(requested=21., actual=4., speed=.4, stopping=False)
    self.assertIsNotNone(self.guard.launch_started)
    self.model.meta.desire = 'turnRight'
    self.assertEqual(self.tick(requested=-17., speed=.5, stopping=False), -17.)
    self.assertIsNone(self.guard.launch_started)

  def test_curves_maneuvers_and_missing_geometry_preserve_the_original_request(self):
    for kind in ('curved lane', 'curved path', 'intent', 'missing geometry', 'driver override'):
      with self.subTest(kind=kind):
        self.setUp()
        for _ in range(8):
          self.tick(speed=0., active=False, standstill=True)
        if kind == 'curved lane':
          for line in self.model.laneLines:
            line.y += .003*line.x**2
        elif kind == 'curved path':
          self.model.position.y += .005*self.model.position.x**2
        elif kind == 'intent':
          self.model.meta.desire = 'turnLeft'
        elif kind == 'missing geometry':
          self.model.laneLineProbs[1] = .1
          for _ in range(9):
            self.tick(speed=0., active=False, standstill=True)
        self.assertEqual(self.tick(requested=9., enabled=kind != 'driver override', stopping=False), 9.)
        self.assertIsNone(self.guard.launch_started)
