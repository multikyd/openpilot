"""Bound excess model curvature on a short stopping path behind a stationary vehicle."""
import math

import numpy as np


class StopApproachGuard:
  def __init__(self):
    self.reset()

  def reset(self):
    self.last_turn = {}
    self._clear_corridor()

  def _clear_corridor(self):
    self.first = self.last = self.confirmed_at = None
    self.bound = None
    self.blend = 0.
    self.updated = None

  @staticmethod
  def _corridor(model):
    if str(model.meta.desire) != 'none' or str(model.meta.laneChangeState) != 'off':
      return None
    x, y = np.asarray(model.position.x), np.asarray(model.position.y)
    if (len(x) < 5 or len(x) != len(y) or not np.isfinite(x).all() or not np.isfinite(y).all() or
        not 0. < np.max(x) <= 6. or np.max(np.abs(y)) > .35):
      return None

    probs, stds = (np.asarray(values)[1:3] for values in (model.laneLineProbs, model.laneLineStds))
    if (len(probs) != 2 or len(stds) != 2 or not np.all((.20 <= probs) & (probs <= 1.)) or
        not np.all((0. <= stds) & (stds <= .55))):
      return None
    samples = []
    for index in (1, 2):
      line = model.laneLines[index]
      x, y = np.asarray(line.x), np.asarray(line.y)
      if (len(x) < 5 or len(x) != len(y) or not np.isfinite(x).all() or not np.isfinite(y).all() or
          abs(x[0]) > .4 or x[-1] < 8. or np.any(np.diff(x) <= 0.)):
        return None
      samples.append(np.interp([0., 2., 4., 6., 8.], x, y))
    left, right = samples
    width, center = right-left, (left+right)*.5
    # Preserve normal recovery from a lateral or heading error and all bends.
    if (np.min(width) < 2.85 or np.max(width) > 4.2 or np.ptp(width) > .25 or
        np.max(np.abs(center)) > .40 or np.ptp(center) > .40 or
        np.max(np.abs(np.diff(center, n=2))) > .018):
      return None
    # Curvature of the arc to the lane centre at 8 m, with 12 cm of
    # additional correction margin. Never force a new steering direction.
    offset = abs(center[-1]) + .12
    return 2.*offset/(8.**2 + offset**2), min(probs) >= .34 and max(stds) <= .35

  def update(self, curvature, measured, model, stamp, now, *, tracking, enabled):
    # A single steering action is not a reversal. Observe actual steering
    # through driver input, but never attenuate while the driver is steering.
    if not tracking or not math.isfinite(measured) or not math.isfinite(curvature) or not 0. <= now-stamp <= .15:
      self.reset()
      return curvature
    if abs(measured) >= .01:
      self.last_turn[math.copysign(1., measured)] = now
    age = now - self.last_turn.get(-math.copysign(1., curvature), -math.inf)
    if not enabled or not 0. < age <= 3.5:
      self._clear_corridor()
      return curvature
    if stamp != self.last:
      try:
        corridor = self._corridor(model)
      except (AttributeError, IndexError, TypeError, ValueError):
        corridor = None
      if corridor is None:
        self._clear_corridor()
        return curvature
      if self.last is None or not 0. < stamp-self.last <= .15:
        self._clear_corridor()
      self.last = stamp
      self.bound, strong = corridor
      if strong:
        if self.first is None:
          self.first = stamp
        self.confirmed_at = stamp
      # A stopped lead may obscure one marking. Only bridge a brief drop
      # after confirmation, while both boundaries still pass the geometry checks.
      elif self.confirmed_at is None or self.confirmed_at-self.first < .09 or stamp-self.confirmed_at > .75:
        self._clear_corridor()
        return curvature
    if self.first is None or self.confirmed_at-self.first < .09:
      return curvature
    # Let the wheel unwind and start the recovery first. Fade out only
    # the excess once the measured wheel is turning in the requested direction.
    progress = math.copysign(1., curvature)*measured / self.bound
    dt = 0. if self.updated is None else min(.03, max(0., now-self.updated))
    self.updated = now
    target = min(1., max(0., (progress-.25)/.55))
    self.blend += (target-self.blend)*(1.-math.exp(-dt/.18))
    if progress <= 0.:
      self.blend = 0.
    excess = max(0., abs(curvature)-self.bound)
    return curvature - math.copysign(self.blend*excess, curvature)
