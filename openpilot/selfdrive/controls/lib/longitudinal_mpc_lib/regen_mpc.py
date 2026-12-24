"""Second ACC solve for distant queues, using the existing acados least-squares outputs."""
import math

import numpy as np


def regen_fraction(speed):
  # Speed-dependent recovery proxy, not a measurement of battery power.
  return np.clip((speed*3.6-10.)/10., 0., 1.)


def lost_decel(speed, accel):
  brake = np.maximum(-accel-.15, 0.)
  return brake-regen_fraction(speed)*np.minimum(brake, 1.05)


def brake_loss(x, times):
  """Estimated unrecovered braking work per unit mass over the horizon."""
  # Integrate over the nonuniform grid, including the end of the stop.
  speed = np.maximum(x[:, 1], 0.)
  power = speed*lost_decel(speed, x[:, 2])
  return float(np.dot(np.diff(times), .5*(power[1:]+power[:-1])))


class RegenMpc:
  def __init__(self, solver, times):
    self.solver = solver
    self.times = times
    self.reset()

  def reset(self):
    self.track = self.stamp = None
    self.distance = self.relative = self.duration = 0.

  def ready(self, lead, speed, stamp, now, enabled):
    if (not enabled or not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(math.isfinite(v) for v in (speed, stamp, now, lead.dRel, lead.vLead, lead.vRel,
                                          lead.dPath, lead.modelProb, lead.aLeadK)) or
        not 0. <= now-stamp <= .15 or not 20./3.6 <= speed <= 30. or
        not 3.5*speed < lead.dRel < min(110., 8.*speed) or abs(lead.dPath) > .6 or
        not -.3 <= lead.vLead < speed-2. or lead.aLeadK > .1 or lead.vRel >= -2. or
        abs(lead.vLead-speed-lead.vRel) > .8 or not (.9 if lead.vLead > .5 else .65) <= lead.modelProb <= 1.):
      self.reset()
      return False

    dt = 0. if self.stamp is None else stamp-self.stamp
    if self.track == lead.radarTrackId and dt == 0.:
      return self.duration >= .5
    residual = abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*dt)
    continuous = self.track == lead.radarTrackId and .01 <= dt <= .15 and residual <= .65
    self.duration = self.duration+dt if continuous else 0.
    self.track, self.stamp = lead.radarTrackId, stamp
    self.distance, self.relative = lead.dRel, lead.vRel
    return self.duration >= .5

  def acceptable(self, base, candidate, jerk, new_jerk, params):
    if not (np.isfinite(candidate).all() and np.isfinite(new_jerk).all()):
      return False
    # No weaker speed response throughout the commanded horizon. Do not
    # exchange the nominal safety margin for efficiency at any later node.
    v = candidate[:, 1]
    early = self.times <= 2.5
    if (v[-1] > base[-1, 1]+.1 or np.any(candidate[self.times < 5., 0] > base[self.times < 5., 0]+1e-5) or
        np.any(v[early] > base[early, 1]+1e-6) or np.any(v < -.01) or
        np.any(candidate[:-1, 2] < params[:-1, 0]-.001) or np.any(candidate[:-1, 2] > params[:-1, 1]+.001) or
        np.any(candidate[early, 2] < base[early, 2]-.35) or
        np.max(np.abs(new_jerk)) > np.max(np.abs(jerk))):
      return False

    def clearance(x):
      safe = x[:, 1]**2/(2.*params[:, 6]) + params[:, 4]*x[:, 1] + params[:, 7]
      return params[:, 2]-x[:, 0]-params[:, 5]*safe

    if np.any(clearance(candidate) < np.minimum(0., clearance(base))-1e-5):
      return False
    dt = np.diff(self.times)
    # Avoid switching plans for marginal changes in the recovery proxy.
    return (np.dot(dt, new_jerk**2) < np.dot(dt, jerk**2) and
            brake_loss(candidate, self.times) < .95*brake_loss(base, self.times))

  def refine(self, mpc, lead):
    x, u, p = mpc.x_sol, mpc.u_sol, mpc.params
    if not (np.isfinite(x).all() and np.isfinite(u).all() and np.isfinite(p).all() and np.all(p[:, 6] > 0.)):
      return None
    near, far = np.interp([1.25, 2.], self.times, x[:, 2])
    if near >= -.1 or far >= -.25 or far > near or brake_loss(x, self.times) < .05:
      return None

    # Local quadratic model of lost braking work. Track a level brake
    # where recovery is available. Penalize excess torque and the part of
    # the stop predicted to fall into low-speed friction braking.
    speed = np.maximum(x[:, 1], 0.)
    recovery = regen_fraction(speed)
    if speed[0] < 20./3.6:
      return None
    closing = min(speed[0], -lead.vRel)
    demand = min(1.2, closing**2/(2.*max(1., lead.dRel-p[0, 7])))
    strength = min(1., (self.duration-.5)/.75, (lead.dRel/speed[0]-3.5)/.75)
    # Reduce the change in objective when a stationary target is uncertain.
    strength *= np.clip((lead.modelProb-.65)/.25, 0., 1.)
    if strength <= 0. or demand < .25:
      return None
    level = np.minimum(1.2, demand+.15*recovery)
    loss = lost_decel(speed, x[:, 2])
    weight = strength*np.clip(speed/8., 0., 1.)*(4.*recovery+14.*np.minimum(loss, 1.))
    solver = self.solver
    n = len(u)
    w = np.asfortranarray(np.diag(mpc.stage_weights))
    yref = mpc.yref.copy()
    yref[:, 3] = -level
    for i, t in enumerate(self.times):
      solver.set(i, 'x', x[i])
      solver.set(i, 'p', p[i])
      if i < n:
        solver.set(i, 'u', u[i])
        solver.cost_set(i, 'Zl', mpc.slack_weights)
        solver.cost_set(i, 'yref', yref[i])
        w[3, 3] = weight[i]
        w[4, 4] = mpc.stage_weights[4]*min(1., max(0., 2.-t))
        w[5, 5] = mpc.stage_weights[5]*(1.+strength*(6.+6.*min(1., abs(u[i, 0])/.3)**2))
        solver.cost_set(i, 'W', w)
    # Anchor terminal acceleration to the previous plan and speed to the
    # nominal solve so the optimizer cannot simply defer braking.
    terminal = np.diag(mpc.stage_weights[:-1])
    terminal[2, 2] = 120.*strength
    yref[n, 2] = speed[n]
    solver.cost_set(n, 'W', terminal)
    solver.cost_set(n, 'yref', yref[n, :-1])
    solver.constraints_set(0, 'lbx', mpc.x0)
    solver.constraints_set(0, 'ubx', mpc.x0)
    if solver.solve() != 0:
      solver.reset()
      return None
    result = np.array([solver.get(i, 'x') for i in range(n+1)])
    jerk = np.array([solver.get(i, 'u')[0] for i in range(n)])
    if not self.acceptable(x, result, u[:, 0], jerk, p):
      return None
    return result, jerk
