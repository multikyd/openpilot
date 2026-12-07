"""Bound additional angle demand during the final deceleration to standstill."""
import math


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
