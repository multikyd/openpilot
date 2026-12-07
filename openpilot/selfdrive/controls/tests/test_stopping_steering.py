import unittest
from openpilot.selfdrive.controls.lib.stopping_steering import StoppingSteering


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
