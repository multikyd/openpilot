from types import SimpleNamespace as NS
import unittest

import numpy as np

from openpilot.selfdrive.controls.lib.stop_approach_guard import StopApproachGuard


def scene(offset=0., slope=0., bend=0., width=3.1):
  x = np.arange(0., 10.)
  center = offset + slope*x + bend*x*x
  return NS(meta=NS(desire='none', laneChangeState='off'), position=NS(x=x[:5], y=np.zeros(5)),
            laneLineProbs=[0., .6, .6, 0.], laneLineStds=[0., .2, .2, 0.],
            laneLines=[None, NS(x=x, y=center-width/2), NS(x=x, y=center+width/2)])


class TestStopApproachGuard(unittest.TestCase):
  def setUp(self):
    self.guard = StopApproachGuard()
    self.model = scene()
    self.t = 0.

  def tick(self, request=.028, measured=.014, *, enabled=True, tracking=True, age=0.):
    self.t += .05
    return self.guard.update(request, measured, self.model, self.t-age, self.t, tracking=tracking, enabled=enabled)

  def reverse(self, sign=1.):
    self.tick(sign*.028, -sign*.014, enabled=False)
    return [self.tick(sign*.028, sign*.014) for _ in range(12)]

  def test_symmetric_excess_only(self):
    for sign in (-1., 1.):
      self.guard.reset()
      values = np.array(self.reverse(sign))*sign
      np.testing.assert_allclose(values[:3], .028)
      self.assertTrue(np.all(np.diff(values) <= 0.))
      self.assertTrue(.003 < values[-1] < .014)
      self.assertEqual(self.tick(sign*.003, sign*.014), sign*.003)
      self.assertEqual(self.tick(sign*.028, -sign*.014), sign*.028)

  def test_no_prior_reversal_or_expired(self):
    for _ in range(15):
      self.assertEqual(self.tick(), .028)
    self.reverse()
    for _ in range(75):
      result = self.tick()
    self.assertEqual(result, .028)

  def test_preserve_recovery_and_curves(self):
    for model in (scene(offset=.46), scene(slope=.08), scene(bend=.004), scene(width=2.6)):
      self.model = model
      self.assertEqual(self.reverse(), [.028]*12)
    self.model = scene()
    self.model.meta.desire = 'turnLeft'
    self.assertEqual(self.reverse(), [.028]*12)
    self.model = scene()
    self.model.position.y[-1] = .5
    self.assertEqual(self.reverse(), [.028]*12)

  def test_immediate_release_and_reconfirmation(self):
    for options in (dict(enabled=False), dict(tracking=False), dict(age=.2)):
      self.assertLess(self.reverse()[-1], .028)
      self.assertEqual(self.tick(**options), .028)
      self.assertEqual(self.tick(), .028)

  def test_weak_or_invalid_boundaries(self):
    self.model.laneLineProbs[1] = .24
    self.assertEqual(self.reverse(), [.028]*12)
    self.model = scene()
    self.assertLess(self.reverse()[-1], .028)
    self.model.laneLineProbs[1] = .24
    self.assertLess(self.tick(), .028)
    for _ in range(16):
      result = self.tick()
    self.assertEqual(result, .028)
    self.model = scene()
    self.model.laneLines[2].y[1] = np.nan
    self.assertEqual(self.reverse(), [.028]*12)
