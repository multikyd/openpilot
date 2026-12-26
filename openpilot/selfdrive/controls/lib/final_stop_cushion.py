"""A small brake taper during the final moving instant; standstill hold stays native."""
import math


class FinalStopCushion:
  def __init__(self):
    self.reset()

  def reset(self):
    self.identity = self.stamp = None
    self.distance = self.relative = self.confirm = 0.
    self.used = self.finished = False
    self.last_confident = None
    self.faded = False
    self.last_command = None
    self.stop_started = None

  def update(self, lead, other, speed, standstill, command, previous, stamp, now,
             enabled, stopping, dt, *, acceleration=None, planned=None, hold_accel=None):
    values = (speed, command, previous, stamp, now, dt, lead.dRel, lead.vRel,
              lead.vLead, lead.modelProb, lead.dPath, lead.aLeadK)
    if (not enabled or not all(math.isfinite(v) for v in values) or
        not 0. < dt <= .05 or not 0. <= now-stamp <= .2 or
        not lead.present or not lead.radar or lead.radarTrackId < 0 or not .8 <= lead.modelProb <= 1. or
        abs(lead.dPath) > .7 or not 0. <= speed <= 1.5 or abs(lead.vLead) >= .3 or
        not 1.9 < lead.dRel < 4.5 or abs(lead.vLead-speed-lead.vRel) > .8 or lead.aLeadK < -.8):
      self.reset()
      return command
    # Exact radar duplicates are harmless; independent/ambiguous close objects veto release.
    if other.present and not ((other.radar and other.radarTrackId == lead.radarTrackId and
                              abs(other.dRel-lead.dRel) < .5 and abs(other.vRel-lead.vRel) < .3) or
                              (not other.radar and other.radarTrackId < 0 and
                               all(math.isfinite(v) for v in (other.dRel, other.vRel, other.dPath)) and
                               abs(other.dRel-lead.dRel) < .75 and abs(other.vRel-lead.vRel) < .35 and
                               abs(other.dPath-lead.dPath) < .2)):
      if not math.isfinite(other.dRel) or other.dRel < lead.dRel+5.:
        self.reset()
        return command
    elapsed = 0. if self.stamp is None else stamp-self.stamp
    error = abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*elapsed)
    same = self.identity == lead.radarTrackId and 0. <= elapsed <= .2 and error < .5
    # Reduced confidence can only extend an already confirmed stationary
    # track. Duplicate samples cannot add time or refresh the confidence age.
    if lead.modelProb < .95:
      if (not same or self.confirm < .5 or self.last_confident is None or
          not 0. <= now-self.last_confident <= .75 or now-stamp > .1 or
          error > .2 or speed > 1. or lead.dRel > 3.5 or abs(lead.dPath) > .5 or
          abs(lead.vLead) >= .2 or abs(lead.vLead-speed-lead.vRel) > .4):
        self.reset()
        return command
      self.faded = True
    if not same or self.stamp != stamp:
      if not same or elapsed < .01:
        self.reset()
        if lead.modelProb < .95:
          return command
      else:
        self.confirm += elapsed
      if lead.modelProb >= .95:
        self.last_confident = stamp
      self.identity, self.stamp = lead.radarTrackId, stamp
      self.distance, self.relative = lead.dRel, lead.vRel
    # Hyundai standstill becomes true below about 0.1 m/s, while the wheels
    # can still be moving. Keep cushioning this last crawl until near-zero
    # measured speed; a flag alone must not start the full hold build.
    if self.used and speed <= .015:
      self.finished = True
    prior = self.last_command
    self.last_command = command
    # Begin tapering before actuator lag consumes the entire final crawl.
    # This only extends an already easing PID brake on a verified stop.
    if (self.faded and not self.finished and not stopping and not standstill and
        .15 < speed <= .65 and abs(lead.vLead) < .1 and 2.55 < lead.dRel <= 3. and
        prior is not None and prior <= command and -1.3 < command < -.6 and -1.3 < previous <= -.6 and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -1.):
      closing = max(speed, -lead.vRel)
      required = closing**2/(2.*(lead.dRel-2.55))
      # Brake is already loaded. Retain at least 130% of required braking,
      # and never credit a deceleration not supported by actual measurements.
      floor = -max(.6, 1.3*required)
      if acceleration <= floor and previous <= floor and required <= .9:
        return max(command, min(floor, previous+1.5*dt, command+.1))
    # A heavy PID brake can be latched below the native hold command.
    # Only unwind its excess while moving and the plan is already easing.
    if (stopping and not standstill and not self.finished and not self.faded and self.confirm >= .5 and
        now-stamp <= .1 and .08 < speed <= .3 and lead.modelProb >= .98 and abs(lead.dPath) < .5 and
        abs(lead.vLead) < .2 and abs(lead.aLeadK) < .5 and abs(lead.vLead-speed-lead.vRel) < .3 and
        hold_accel is not None and -2.5 <= hold_accel <= -1.8 and
        -2.6 < previous == command < hold_accel and planned is not None and hold_accel <= planned < 0. and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -1.):
      closing = max(speed, -lead.vRel)
      room = lead.dRel-1.85-.5*closing
      if room > 0. and 1.3*closing**2 <= 2.*room*min(-hold_accel, -acceleration):
        self.used = True
        return min(hold_accel, previous+1.2*dt)
    # Avoid rebuilding brake just because PID handed off to stopping.
    # Only limit the buildup while measured braking is sufficient. Never
    # unwind an existing command or extend this treatment into standstill.
    if stopping and self.stop_started is None:
      self.stop_started = now
    if (stopping and not self.finished and not standstill and not self.faded and
        self.confirm >= 1. and 0. <= now-self.stop_started <= .9 and now-stamp <= .1 and
        .10 < speed <= .35 and lead.modelProb >= .98 and abs(lead.dPath) < .5 and
        abs(lead.vLead) < .15 and abs(lead.aLeadK) < .5 and abs(lead.vLead-speed-lead.vRel) < .3 and
        planned is not None and math.isfinite(planned) and -.5 <= planned < 0. and
        acceleration is not None and math.isfinite(acceleration) and
        -.4 < previous <= -.25 and previous-.8*dt-1e-6 <= command < previous):
      closing = max(speed, -lead.vRel)
      # Reserve 1.8 m plus 5 cm and half a second of travel without
      # deceleration. Fade back to the usual brake as the wheels slow.
      room = lead.dRel-1.85-.5*closing
      needed = 1.3*closing**2/(2.*max(.01, room))
      if room > 0. and -acceleration >= max(.12, needed) and -previous >= needed:
        limit = .3 + .1*max(0., (.18-speed)/.08)
        self.used = True
        return max(command, min(previous, -limit))
    if (self.finished or (standstill and speed <= .015) or not stopping or self.confirm < .5 or
        not .015 < speed <= .35 or not -1.3 < command < -.4 or previous <= -1.3):
      return command
    closing = max(speed, -lead.vRel, 0.)
    # Keep the normal gap throughout a confidence dip, including recovery.
    reserve = 2.5 if self.faded else 1.8
    # At crawl speed the brake is already applied. Only credit deceleration
    # during the delay if both measured and commanded braking support it.
    braking = (self.faded and acceleration is not None and math.isfinite(acceleration) and
               acceleration <= -.5 and previous <= -.5 and command <= -.5 and abs(lead.vLead) < .1)
    if braking:
      travel_time = min(.5, closing/.4)
      travel = closing*travel_time - .5*.4*travel_time**2
      room = lead.dRel-reserve-travel-.03
      closing = max(0., closing-.4*travel_time)
    else:
      room = lead.dRel-reserve-.5*closing
    if room <= 0.:
      return command
    required = closing**2/(2.*room)
    if required > .45:
      return command
    floor = -max(.5 if braking else .4, 1.3*required)
    self.used = True
    # Release by at most .6 m/s^3, never add positive propulsion. Native
    # stopping/StopReq/soft-hold paths resume unchanged once motion ends.
    return max(command, min(floor, previous+.6*dt))
