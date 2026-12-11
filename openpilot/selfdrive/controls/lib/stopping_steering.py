"""Bound additional angle demand during the final deceleration to standstill."""
import math

import numpy as np


class StoppingSteering:
  def __init__(self):
    self.anchor = None

  def update(self, requested, actual, speed, acceleration, *, enabled, driver, gas, blinker):
    # KYD: retain the entry angle at walking pace while still allowing unwind.
    if (not enabled or driver or gas or blinker or speed > 1.7 or acceleration > .1 or
        not all(math.isfinite(v) for v in (requested, actual, speed, acceleration))):
      self.anchor = None
      return requested
    if self.anchor is None and speed <= 1.2 and acceleration < -.2:
      self.anchor = actual
    if self.anchor is None:
      return requested
    return min(max(requested, min(0., self.anchor)), max(0., self.anchor))


class StraightStopSteering:
  """Follow a confirmed straight corridor through a stop and lateral re-engagement."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.model_stamp = self.straight_since = self.last_straight = None
    self.launch_started = None
    self.stopped = False

  @staticmethod
  def _straight_geometry(model):
    # Lane boundaries keep extending even when the motion prediction stops.
    stations = np.array((0., 3., 6., 9., 12.))
    try:
      if str(model.meta.desire) not in ('none', '0') or str(model.meta.laneChangeState) not in ('off', '0'):
        return False

      def sample(line):
        x, y = np.asarray(line.x, dtype=float), np.asarray(line.y, dtype=float)
        if x.size < 5 or x.size != y.size or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)):
          return None
        reach = np.flatnonzero(x >= stations[-1])
        if not reach.size:
          return None
        end = int(reach[0])+1
        x, y = x[:end], y[:end]
        if end < 3 or x[0] > .4 or np.any(np.diff(x) <= 0.):
          return None
        return np.interp(stations, x, y)

      path = sample(model.position)
      # An observed turn or deliberate path deflection immediately vetoes the filter.
      if path is not None and (np.ptp(path) > .40 or np.max(np.abs(np.diff(path, n=2))) > .03):
        return False
      if any(not (.34 <= model.laneLineProbs[i] <= 1. and 0. <= model.laneLineStds[i] <= .5) for i in (1, 2)):
        return None
      left, right = (sample(model.laneLines[i]) for i in (1, 2))
      if left is None or right is None:
        return None
      width = right-left
      center = (left+right)*.5
      return (bool(np.all((2.45 < width) & (width < 4.5))) and np.ptp(width) < .5 and
              np.max(np.abs(center)) < .36 and np.max(np.abs(np.diff(center, n=2))) <= .021)
    except (AttributeError, IndexError, TypeError, ValueError):
      return None

  def update(self, requested, actual, neutral, speed, now, model, stamp, *, active, standstill, enabled, stopping):
    if (not enabled or speed > 4.4 or not all(math.isfinite(v) for v in (requested, actual, neutral, speed, now, stamp)) or
        not 0. <= now-stamp <= .2 or abs(actual-neutral) > 12. or abs(requested-neutral) > 16.):
      self.reset()
      return requested
    if stamp != self.model_stamp:
      straight = self._straight_geometry(model)
      if straight is False:
        self.reset()
        return requested
      self.model_stamp = stamp
      if straight:
        if self.last_straight is None or not 0. < stamp-self.last_straight <= .35:
          self.straight_since = stamp
        self.last_straight = stamp
    confirmed = (self.last_straight is not None and 0. <= now-self.last_straight <= .35 and
                 self.last_straight-self.straight_since >= .15)
    if not active:
      self.stopped = self.stopped or standstill
      self.launch_started = None
      return requested
    if self.stopped:
      self.stopped = False
      if confirmed and speed <= .8:
        self.launch_started = now

    if self.launch_started is not None:
      elapsed = now-self.launch_started
      # Start near the calibrated straight angle; blend back as fresh model frames arrive.
      release = max((elapsed-.6)/1.25, (speed-2.2)/2.2)
      if confirmed and 0. <= elapsed and release < 1.:
        return neutral + max(0., release)*(requested-neutral)
      self.launch_started = None
    if confirmed and stopping and speed < 2.8:
      blend = min(1., max(0., (2.8-speed)/1.8))
      return requested + blend*(neutral-requested)
    return requested
