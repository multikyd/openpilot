"""Shape bump braking and compensate for the remaining approach distance."""
from collections import deque
import math


class BumpBrakeEntry:
  JERK = 1.5  # m/s^3, maximum downward acceleration change

  def __init__(self):
    self.reset()

  def reset(self):
    self.seen = self.running = self.done = self.blocked = False
    self.output = 0.
    self.last_time = self.last_distance = None
    self.requests = deque()
    self.trim = 0.
    self.releasing = False
    self.shortfall = 0.
    self.crossing_speed = None

  def _feedback(self, now, dt, delay, previous, measured):
    # Match measured acceleration to the request before actuator lag. Comparing
    # with the current request would mistake brake ramp-up for a downhill.
    if self.last_time is not None:
      self.requests.append((self.last_time, previous))
    while len(self.requests) > 1 and self.requests[1][0] <= now - delay:
      self.requests.popleft()
    if not self.requests or not 0. <= now - delay - self.requests[0][0] <= .15:
      self.shortfall = 0.
      return
    reference = self.requests[0][1]
    error = measured - reference if reference <= 0. else 0.
    self.shortfall += dt / (.35 + dt) * (max(-.5, min(.5, error)) - self.shortfall)

  def _crossing(self, now, distance, speed, desired, measured, delay, pitch):
    # Predict the crossing with the base request only, including changes in
    # braking already queued during actuator lag. aEgo includes gravity.
    pending = 0.
    eta = distance / max(speed, 1.)
    horizon = min(delay, eta)
    start = now - delay
    for i, (stamp, request) in enumerate(self.requests):
      end = self.requests[i+1][0] if i+1 < len(self.requests) else now
      span = max(0., min(end, start + horizon) - max(start, stamp))
      pending += span * (request - self.requests[0][1])
    v = max(0., speed + measured * horizon + max(-.5, min(.5, pending)))
    remaining = max(0., distance - .5 * (speed + v) * horizon)
    # Persist more of a measured error when pitch corroborates its sign.
    # Never add a gravity term on top of the measured shortfall.
    confidence = .5
    if pitch is not None and math.isfinite(pitch) and abs(pitch) <= .2:
      alignment = -math.sin(pitch) * self.shortfall
      confidence += max(-.5, min(.5, alignment / .024))
    expected = desired + confidence * self.shortfall
    return math.sqrt(max(0., v*v + 2.*expected*remaining)), eta

  def update(self, now, distance, target, speed, desired, previous, measured, *, active, enabled,
             max_decel=2., response_delay=0., brake_only=False, pitch=None):
    self.crossing_speed = None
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
    prior_trim, self.trim = self.trim, 0.
    if enabled and not self.blocked and 0. < response_delay <= 1.:
      self._feedback(now, dt, response_delay, previous, measured)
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
          # Keep the original onset gate. Only trim predicted overspeed.
          self.crossing_speed, available = self._crossing(now, distance, speed, desired, measured, response_delay, pitch)
          excess = self.crossing_speed - target
          if excess <= 0.:
            return desired
          # Fade only the supplement over the last part of the usable
          # approach. The base planner and any stronger brake request win.
          release_time = min(.45, max(.15, response_delay))
          # Start releasing before the actuator delay if only a small error remains.
          headroom = max(0., 1. - excess / .5)
          lead = response_delay * headroom
          fraction = max(0., min(1., (available - lead) / release_time))
          fade = fraction * fraction * (3. - 2. * fraction)
          limit = min(2., max_decel)
          correction = min(max(0., desired + limit), weight * (desired - required), excess / .2,
                           (speed - target - .3) / .2)
          if available <= release_time + lead:
            self.releasing = True
          if self.releasing:
            # Scale down the previous supplement, never a lead's braking.
            prior = min(1., (max(0., available - lead) + dt) / release_time)
            prior_fade = prior * prior * (3. - 2. * prior)
            correction = min(correction, prior_trim * fade / prior_fade, max(0., desired - previous))
          applied = min(desired, max(desired - correction, -limit, previous - self.JERK * dt))
          self.trim = desired - applied
          return applied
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
