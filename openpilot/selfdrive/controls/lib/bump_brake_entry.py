"""Shape bump braking and compensate for the remaining approach distance."""
import math


class BumpBrakeEntry:
  JERK = 1.5  # m/s^3, maximum downward acceleration change

  def __init__(self):
    self.reset()

  def reset(self):
    self.seen = self.running = self.done = self.blocked = False
    self.output = 0.
    self.last_time = self.last_distance = None

  def update(self, now, distance, target, speed, desired, previous, measured, *, active, enabled,
             max_decel=2., response_delay=0., brake_only=False):
    if not active:
      self.reset()
      return desired
    if not all(math.isfinite(v) for v in (now, distance, target, speed, desired, previous, measured, max_decel, response_delay)):
      self.done = self.blocked = True
      return desired
    dt = .05 if self.last_time is None else now-self.last_time
    new_bump = self.last_distance is not None and distance-self.last_distance > 20.
    if new_bump:
      self.reset()
      dt = .05
    if not .001 <= dt <= .25:
      self.done = self.blocked = True
    self.last_time, self.last_distance = now, distance
    if not self.seen:
      self.seen = True
      self.output = min(previous, measured)
    if not enabled or distance <= 0. or target <= 0.:
      self.done = self.blocked = True
    # Once a lead is seen, never resume brake softening on this approach,
    # even if the radar track flickers. Distance compensation remains active.
    if brake_only:
      self.done = True
    if self.blocked or speed <= target+.3:
      return desired

    # KYD: project measured motion during the actuator delay, then calculate
    # the acceleration needed to reach the crossing speed in the remaining room.
    if response_delay > 0. and max_decel > 0.:
      projected_speed = max(0., speed + measured * response_delay)
      delay_distance = .5 * (speed + projected_speed) * response_delay
      # Aim to finish a few metres ahead of the reported bump, not at its centre.
      room = max(1., distance - delay_distance - 4.)
      required = (target**2 - projected_speed**2) / (2. * room)
      # Reserve the velocity lost to ramping up the extra braking, rather
      # than demanding an instantaneous step when little road remains.
      ramp = max(0., previous - max(required, -min(2., max_decel))) / self.JERK
      if required < 0. and ramp > 0.:
        required = (target**2 - projected_speed**2) / (2. * max(1., room - projected_speed * ramp * .5))
      if required < min(-.15, desired):
        # KYD: Add the missing deceleration progressively as the crossing approaches.
        # Keep the existing early response to a late report that already needs firm braking.
        seconds_left = room / max(projected_speed, 1.)
        # Wait until the final approach unless the required deceleration
        # already needs the available jerk / brake reserve.
        proximity = min(1., max(0., 2.25 - seconds_left))
        urgency = min(1., max(0., (-required - 1.2) / .4))
        weight = max(proximity, urgency)
        if weight > 0.:
          self.done = True
          # Bound only the extra braking, leaving a stronger planner request intact.
          requested = desired + weight * (required - desired)
          extra = max(requested, -min(2., max_decel), previous - self.JERK * dt)
          return min(desired, extra)
    if self.done:
      return desired
    if not self.running:
      if desired >= min(previous, measured)-.05:
        return desired
      self.running = True
      self.output = min(previous, measured)
    decel = min(2., max(.5, max_decel))
    ramp_time = max(0., (self.output+decel)/self.JERK)
    # Reserve the extra distance needed for the initial jerk ramp. A late or
    # suddenly closer bump keeps the original braking request immediately.
    needed = (max(0., speed**2-target**2)/(2.*decel) + speed*ramp_time*.5 +
              max(0., self.output)*ramp_time**2*.5 + 3.)
    if distance <= needed:
      self.done = True
      return desired
    baseline = min(previous, self.output)
    self.output = max(desired, baseline-self.JERK*dt)
    # Catching the current request does not end the approach. The speed
    # profile can ask for more braking on the next update.
    return self.output
