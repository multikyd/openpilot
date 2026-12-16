"""Adapted from commaai/openpilot v1.0, selfdrive/controls/lib/accel_boost.py (MIT)."""
import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.modeld.constants import ModelConstants


def get_accel_boost(personality):
  if personality == log.LongitudinalPersonality.aggressive:
    return .30, .20
  if personality == log.LongitudinalPersonality.standard:
    return .15, .10
  # KYDA's fourth gap (moreRelaxed) shares the relaxed profile.
  return 0., 0.


def valid_preview(model, roll):
  times = model.position.t
  axes = (times, model.position.x, model.velocity.x, model.orientationRate.z)
  return (math.isfinite(roll) and all(len(axis) == ModelConstants.IDX_N for axis in axes) and
          all(math.isfinite(v) for axis in axes for v in axis) and
          all(abs(t-ref) < .001 for t, ref in zip(times, ModelConstants.T_IDXS, strict=True)))


class AccelBoost:
  def __init__(self, dt):
    self.plan_ahead_filter = FirstOrderFilter(0., .3, dt, initialized=False)
    self.bias_filter = FirstOrderFilter(0., 1., dt)

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.

  def update(self, sm, accel, curve_offset):
    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.)
    filtered = self.plan_ahead_filter.update(ahead)
    gate = float(np.interp(filtered, [-.5, 1.], [0., 1.])) if curve_offset == 0. else 0.
    # Drop bias immediately on slowdown and restore gradually as the path clears.
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)
    return accel + gate * gain * max(accel, 0.) + self.bias_filter.update(bias * gate)
