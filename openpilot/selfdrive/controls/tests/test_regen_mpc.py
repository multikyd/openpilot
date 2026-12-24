import unittest
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

import numpy as np

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.regen_mpc import RegenMpc, brake_loss, lost_decel


class TestRegenMpc(unittest.TestCase):
  def setUp(self):
    self.t = 10.*(np.arange(13)/12.)**2
    self.solver = MagicMock()
    self.eco = RegenMpc(self.solver, self.t)
    self.lead = NS(present=True, radar=True, radarTrackId=24, dPath=0., dRel=75., vLead=0.,
                   vRel=-10., aLeadK=0., modelProb=.96)
    self.params = np.tile([-3.5, 1.2, 80., 0., 1.45, .75, 2.5, 2.5], (13, 1))
    self.x = np.column_stack([10.*self.t-.5*self.t**2, 10.-self.t, -np.ones(13)])
    self.x[5:8, 2] = -1.5
    self.jerk = np.diff(self.x[:, 2])/np.diff(self.t)
    self.candidate = self.x.copy()
    self.candidate[5:8, 2] = -1.1
    self.smoother = np.diff(self.candidate[:, 2])/np.diff(self.t)

  def test_loss_limits_and_low_speed_fade(self):
    np.testing.assert_allclose(lost_decel(np.array([10., 10., 10., 2.]), np.array([1., -.8, -2., -.8])),
                               [0., 0., .8, .65])
    self.assertLess(brake_loss(self.candidate, self.t), brake_loss(self.x, self.t))

  def test_radar_continuity_and_override(self):
    for i in range(12):
      self.lead.dRel -= .5
      ready = self.eco.ready(self.lead, 10., i*.05, i*.05, True)
      self.assertEqual(ready, i >= 10)
    self.assertFalse(self.eco.ready(self.lead, 10., .55, .55, False))
    for _ in range(20):
      self.assertFalse(self.eco.ready(self.lead, 10., .6, .6, True))
    self.assertFalse(self.eco.ready(self.lead, 10., .6, .81, True))
    self.lead.radarTrackId += 1
    self.assertFalse(self.eco.ready(self.lead, 10., .9, .9, True))
    self.lead.dRel = 15.
    self.assertFalse(self.eco.ready(self.lead, 10., 1., 1., True))

  def test_reject_worse_braking_clearance_jerk_and_loss(self):
    def valid(y, j):
      return self.eco.acceptable(self.x, y, self.jerk, j, self.params)
    self.assertTrue(valid(self.candidate, self.smoother))
    self.assertFalse(valid(self.x, self.smoother))
    marginal = self.x + .001*(self.candidate-self.x)
    self.assertLess(brake_loss(marginal, self.t), brake_loss(self.x, self.t))
    self.assertFalse(valid(marginal, self.smoother))
    self.assertFalse(valid(self.candidate, self.jerk))
    for row, col, value in [(3, 1, 10.), (7, 0, 42.), (11, 0, 82.), (2, 2, -2.),
                            (8, 2, -4.), (10, 1, -.2), (9, 1, np.nan), (12, 1, 1.)]:
      y = self.candidate.copy()
      y[row, col] = value
      self.assertFalse(valid(y, self.smoother))

  def test_solver_failure_falls_back_and_preserves_nominal(self):
    self.eco.duration = 1.5
    self.solver.solve.return_value = 1
    ref = np.zeros((13, 6))
    mpc = NS(x_sol=self.x.copy(), u_sol=self.jerk[:, None], params=self.params.copy(), x0=self.x[0],
             yref=ref.copy(), stage_weights=[5., 0., 0., 0., 200., 5.], slack_weights=np.array([1e6]*3+[100.]))
    self.assertIsNone(self.eco.refine(mpc, self.lead))
    self.solver.reset.assert_called_once()
    np.testing.assert_array_equal(mpc.params, self.params)
    np.testing.assert_array_equal(mpc.yref, ref)
    np.testing.assert_array_equal(mpc.x_sol, self.x)
    self.assertEqual(sum(c.args[1] == 'Zl' for c in self.solver.cost_set.call_args_list), 12)
    self.assertEqual(sum(c.args[1] == 'p' for c in self.solver.set.call_args_list), 13)
