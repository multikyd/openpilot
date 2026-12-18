"""Lead-free red-light stop feedback. Never initiates a stop."""
import math


class SignalStopFeedback:
  def __init__(self):
    self.last = self.since = self.clear_since = self.room_since = None
    self.announced = False
    self.room = 0.

  def update(self, now, speed, red_stop, distance, existing_cue):
    # Count distinct, consecutive planner samples, not 100 Hz actuator ticks.
    if self.last is None or not 0. < now - self.last <= .15:
      self.since = self.clear_since = self.room_since = None
      self.room = 0.
    self.last = now
    if not red_stop:
      self.since = self.room_since = None
      self.room = 0.
      if speed > 1.:
        if self.clear_since is None:
          self.clear_since = now
        if now - self.clear_since >= 2.:
          self.announced = False
      else:
        self.clear_since = None
      return False

    self.clear_since = None
    if self.since is None:
      self.since = now
    elapsed = now - self.since
    speak = not self.announced and speed > .3 and (existing_cue or elapsed >= .25)
    self.announced |= speak
    # Do not use GPS distance to a lamp as stopping clearance. Track the
    # nearer model endpoint and planner target, without accepting outward jumps.
    if math.isfinite(distance) and 0. < distance < 150.:
      if self.room_since is None:
        self.room_since = now
      self.room = min(self.room, distance) if self.room > 0. else distance
    else:
      self.room_since = None
      self.room = 0.
    return speak


def signal_stop_cushion(command, previous, speed, room, dt):
  """Taper moderate braking only while moving, keeping a negative request."""
  if (not all(math.isfinite(v) for v in (command, previous, speed, room, dt)) or
      not .015 < speed <= .35 or not 0. < dt <= .05 or
      not -1.3 < command < -.4 or not -1.3 < previous <= -.4 or not 0. < room <= 4.5):
    return command
  # Reserve 30 cm plus half a second of motion before estimating required deceleration.
  remaining = room - .30 - .5 * speed
  if remaining <= 0. or speed**2 > 2. * .3 * remaining:
    return command
  return max(command, min(-.4, previous + .6 * dt))


class SignalLaunchAssist:
  """Release a weak E2E acceleration cap after a nearby straight signal is confirmed green."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.stopped_at = self.distance = self.green_since = self.last = None

  def update(self, now, light, speed, accel, *, enabled, signal_stop, should_stop):
    if (not enabled or not all(map(math.isfinite, (now, speed, accel))) or not -.05 <= speed < .45 or
        (self.last is not None and not 0. < now-self.last <= .2)):
      self.reset()
      return accel
    self.last = now
    located = (light.movement == 'straight' and light.source in ('MODEL', 'LEARN', 'TMAP', 'VISION') and
               4. <= light.distance <= 35.)
    if signal_stop and located:
      self.stopped_at, self.distance = now, light.distance
    green = (located and self.stopped_at is not None and now-self.stopped_at <= 8. and
             abs(light.distance-self.distance) <= 5. and light.source in ('TMAP', 'VISION') and
             light.operatingMode == 'NORMAL' and light.straightState == 2 and accel >= 0. and not signal_stop and not should_stop)
    if not green:
      self.green_since = None
      return accel
    if self.green_since is None:
      self.green_since = now
    # A stable live green can ease the model cap. The upstream plan remains the limit.
    return max(accel, min(.55, max(0., (now-self.green_since-.25)*1.5)))
