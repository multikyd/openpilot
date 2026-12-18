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
  """Ease a weak positive E2E cap after a live green or sustained model departure."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.stopped_at = self.distance = self.green_since = self.last = None
    self.reset_model()

  def reset_model(self):
    self.red_since = self.armed_at = self.move_since = self.assist_since = self.model_last = None
    self.assist_base = None
    self.stationary_launch = self.reconfirm = False
    self.move_samples = 0
    self.positive_samples = 0
    self.recovering = False

  def model_update(self, now, model, accel, *, enabled, red_stop, green, should_stop, stationary=False):
    # The policy green is inferred from the trajectory, not an independent lamp observation.
    # Require a sustained stopped prediction followed by a fresh, straight departure.
    if (not enabled or not math.isfinite(now) or not math.isfinite(accel) or
        (self.model_last is not None and not 0. < now-self.model_last <= .12)):
      self.reset_model()
      return accel
    dt = min(.05, now-self.model_last) if self.model_last is not None else 0.
    self.model_last = now
    x, y, v = model.position.x, model.position.y, model.velocity.x
    if len(y) != 33 or not all(abs(y[i]) < 1. for i in range(21)):
      self.reset_model()
      return accel
    if red_stop and model.action.shouldStop and 0. <= x[-1] < 5. and v[-1] < 1.:
      if self.red_since is None:
        self.armed_at = None
        self.red_since = now
      if now-self.red_since >= .8:
        self.armed_at = now
      self.move_since = self.assist_since = self.assist_base = None
      self.recovering = self.stationary_launch = self.reconfirm = False
      return accel
    self.red_since = None
    if self.armed_at is None or now-self.armed_at > 4.:
      self.reset_model()
      return accel
    # On the 33-point model grid, indices 11 and 16 are ~1.18 and 2.5 seconds.
    moving = (green and not should_stop and not model.action.shouldStop and x[-1] >= 35. and
              v[11] >= .15 and v[16] >= 1.5 and v[-1] >= 5. and x[16] >= 1.)
    if not moving:
      if self.recovering or self.reconfirm or self.assist_since is not None or (not green and now-self.armed_at > .7):
        self.reset_model()
      self.move_since = None
      return accel
    # Hand a stationary launch back to normal control on motion or loss
    # of eligibility. Never fall through to the rolling assist in that case.
    if self.stationary_launch and not stationary:
      self.reset_model()
      return accel
    self.stationary_launch |= stationary
    # Keep the prediction horizon stable while the path remains valid.
    # Loss of action agreement still cancels the acceleration ramp.
    if self.reconfirm and (accel <= 0. or model.action.desiredAcceleration <= 0.):
      self.reset_model()
      return accel
    if self.move_since is None or self.move_samples == 0:
      self.move_since = now
      self.move_samples = 0
      self.positive_samples = 0
    self.move_samples += 1
    confirmed = self.move_samples >= 5 and now-self.move_since >= .19
    # At standstill the 300 ms filter can still contain the old hold request.
    # Only use a sustained positive *current* action bounded by the near-term
    # velocity plan. Do not apply the assist ramp to this early sample.
    current = model.action.launchAcceleration if stationary else 0.
    agreement = math.isfinite(current) and current > .01 and accel == model.action.desiredAcceleration
    if self.recovering and (not agreement or accel <= -.05):
      self.reset_model()
      return accel
    self.positive_samples = self.positive_samples+1 if agreement else 0
    if accel <= 0. or model.action.desiredAcceleration <= 0.:
      if self.assist_since is not None:
        self.reset_model()
      elif confirmed and self.positive_samples >= 3 and -.05 < accel <= 0.:
        candidate = min(current, accel+1.5*dt)
        if candidate > 0.:
          self.recovering = True
          return candidate
      return accel
    self.recovering = False
    # A smoothed positive command may outlive the underlying launch request.
    # Drop the ramp and require a fresh sequence before assisting again.
    if stationary and not (math.isfinite(current) and current > 0.):
      if not math.isfinite(current):
        self.reset_model()
        return accel
      self.reconfirm |= self.assist_base is not None
      self.assist_since = self.assist_base = None
      self.move_samples = 0
      return accel
    if self.assist_since is None:
      self.assist_since = now
    # Five 20 Hz predictions span 200 ms. Allow for publication jitter
    # without letting a delayed message stand in for missing observations.
    if not confirmed:
      return accel
    self.reconfirm = False
    # Start at the positive request on the first eligible sample. A ramp
    # from zero would spend extra frames catching up to the existing cap.
    if self.assist_base is None:
      self.assist_since = now-dt
      self.assist_base = accel
    self.assist_base = min(self.assist_base, accel)
    return max(accel, min(.45, self.assist_base + (now-self.assist_since)*1.5))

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
