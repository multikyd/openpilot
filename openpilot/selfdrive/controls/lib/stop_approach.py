"""Soft distance targets for easing behind a moving lead and settling to a stop.

Only the MPC cost reference changes. Follow time, braking/danger constraints,
stop distance and the predicted lead/stop obstacles retain their original values.
"""
import math
import numpy as np


class StopApproach:
  def __init__(self):
    self.reset()

  def reset(self):
    self.identity = self.stamp = None
    self.distance = self.relative_speed = 0.
    self.confirm = self.easing_confirm = 0.
    self.brake_age = 10.
    self.bias = self.stop_bias = 0.
    self.approached_from_distance = False

  @staticmethod
  def same_lead(lead, other):
    return (lead.present and other.present and lead.radar and other.radar and
            lead.radarTrackId >= 0 and lead.radarTrackId == other.radarTrackId and
            math.isfinite(other.dRel) and math.isfinite(other.vRel) and
            abs(lead.dRel-other.dRel) < .5 and abs(lead.vRel-other.vRel) < .3)

  def update(self, lead, other, speed, accel, desired_distance, stop_distance, stamp, now, enabled):
    values = (speed, accel, desired_distance, stop_distance, stamp, now,
              lead.dRel, lead.vRel, lead.vLead, lead.aLeadK, lead.modelProb, lead.dPath)
    # KYD: Allow small signed radar drift only on a settled, continuously tracked approach.
    radar_drift = -.25 < lead.vLead < -.1 and abs(lead.aLeadK) < .5 and speed > .3
    if (not enabled or not all(math.isfinite(x) for x in values) or not 0. <= now-stamp <= .2 or
        not lead.present or not lead.radar or lead.radarTrackId < 0 or lead.modelProb < .9 or
        abs(lead.dPath) > 1.2 or not 2. < lead.dRel < 100. or (lead.vLead < -.1 and not radar_drift) or
        not 2. <= stop_distance <= 10. or abs(lead.vLead-speed-lead.vRel) > 1.5 or
        (other.present and not self.same_lead(lead, other) and (not math.isfinite(other.dRel) or other.dRel < lead.dRel+5.))):
      self.reset()
      return 0.
    if self.stamp == stamp:
      return -self.stop_bias if self.stop_bias > 0. else self.bias
    dt = stamp-self.stamp if self.stamp is not None else 0.
    continuous = (self.identity == lead.radarTrackId and .01 <= dt <= .2 and
                  abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative_speed)*dt) <= 1.5)
    self.identity, self.stamp = lead.radarTrackId, stamp
    self.distance, self.relative_speed = lead.dRel, lead.vRel
    if not continuous:
      self.confirm = self.easing_confirm = self.bias = self.stop_bias = 0.
      self.approached_from_distance = False
      self.brake_age = 10.
      return 0.
    self.confirm += dt
    if self.confirm >= .5 and speed >= 3. and lead.dRel > 6.:
      self.approached_from_distance = True

    # Settle toward a comfort target over the approach, without commanding a
    # stop at a fixed distance. Keep a small margin above 2 m in slow queues.
    if radar_drift and not self.approached_from_distance:
      self.bias = self.stop_bias = self.easing_confirm = 0.
      return 0.
    if self.confirm >= .5 and .1 < speed <= 3. and lead.vLead <= .3 and lead.dRel <= 10.:
      stop_target = 2.5 if self.approached_from_distance else 2.1
      target_bias = max(0., stop_distance-stop_target)
      self.stop_bias = min(target_bias, self.stop_bias+1.0*dt)
      self.bias = self.easing_confirm = 0.
      return -self.stop_bias
    self.stop_bias = 0.
    self.brake_age = 0. if lead.aLeadK <= -.9 else self.brake_age+dt
    easing = (self.confirm >= 2. and self.brake_age <= 4. and 1.2 < speed < 30./3.6 and
              .5 < lead.vLead <= speed+.5 and -.9 < lead.aLeadK < .3 and
              -1.8 < lead.vRel < .5 and accel < -.1 and
              lead.dRel >= max(desired_distance+.5, stop_distance+speed*.9+1.))
    matched_low_speed = (self.confirm >= .5 and self.brake_age <= 4. and 1.2 < speed <= 3. and
                         lead.vLead > 1. and -.25 <= lead.vRel <= .35 and -1.2 < lead.aLeadK < .3 and
                         accel < -.1 and lead.dRel >= max(desired_distance-.35, 2.5+speed*.65))
    close_queue_easing = (self.confirm >= 2. and self.brake_age <= 4. and 1.2 < speed <= 4. and
                          lead.vLead > 1.5 and -.65 <= lead.vRel <= 1.5 and
                          -.8 < lead.aLeadK < .3 and accel < -.1 and
                          lead.dRel >= max(4.5, 2.0 + speed*.7, desired_distance-2.0))
    # A moving lead that has eased or begun to pull away can use the soft
    # approach reference a little sooner if the projected gap still has room.
    projected_gap = lead.dRel + min(0., lead.vRel) + .5*min(0., lead.aLeadK)
    rolling_easing = (self.confirm >= 1. and self.brake_age <= 4. and 1.2 < speed < 30./3.6 and
                      lead.vLead > 1.25 and lead.aLeadK >= -.4 and accel < -.1 and
                      (lead.vRel >= .25 or (speed <= 3. and lead.vRel >= -.5)) and
                      projected_gap >= max(stop_distance+.6, 2.5+.55*speed, desired_distance-.45))
    self.easing_confirm = self.easing_confirm+dt if easing or matched_low_speed or close_queue_easing or rolling_easing else 0.
    target = min(.8, .15*speed) if self.easing_confirm >= (.2 if rolling_easing else .3) else 0.
    # Strong/renewed braking, closing or short room returns to the original goal.
    if not (matched_low_speed or close_queue_easing or rolling_easing) and (lead.aLeadK <= -.9 or lead.vRel <= -1.8 or lead.dRel < desired_distance):
      self.bias = 0.
    else:
      rate = (.8 if matched_low_speed or close_queue_easing or rolling_easing else .35) if target > self.bias else .8
      self.bias += max(-rate*dt, min(rate*dt, target-self.bias))
    if not 1.2 < speed < 30./3.6 or lead.vLead <= .5:
      self.bias = 0.
    return self.bias


def stop_approach_reference(bias, speed_plan, lead_speed_plan, lead_obstacle, other_obstacle, cruise_obstacle, stop_obstacle):
  """Normalize a bounded meter bias for the solver's distance-cost residual.

  Moving-lead bias fades near standstill. Stopped-lead bias applies only when the
  lead bounds the solution. Other lead and stop obstacles retain priority.
  This does not edit any parameter or constraint used by the solver.
  """
  arrays = [np.asarray(v, dtype=float) for v in
            (speed_plan, lead_speed_plan, lead_obstacle, other_obstacle, cruise_obstacle, stop_obstacle)]
  speed, lead_speed, lead_x, other_x, cruise_x, stop_x = arrays
  if not math.isfinite(bias) or bias == 0. or not all(np.all(np.isfinite(a)) for a in arrays):
    return np.zeros_like(speed)
  moving = np.clip((np.minimum(speed, lead_speed)-.5)/1.5, 0., 1.)
  selected_x = np.minimum(lead_x, cruise_x)
  clear = (other_x >= selected_x+2.) & (stop_x >= selected_x+5.)
  if bias < 0.:
    # A negative input represents a stopped-lead comfort target.
    stopped = np.clip((.5-lead_speed)/.2, 0., 1.)
    return bias*stopped*clear*(lead_x <= cruise_x)/(np.maximum(0., speed)+10.)
  return -min(.8, bias)*moving*clear/(np.maximum(0., speed)+10.)


class LeadTransition:
  '''KYD: Shape only the E2E candidate during a continuous radar stop and restart.'''

  def __init__(self):
    self.reset()

  def reset(self):
    self.track = self.stamp = None
    self.distance = self.relative = self.still = self.opening = self.settled = 0.
    self.stopped_gap = None
    self.rollout_origin = None
    self.slow_approach = self.approach_trim = 0.
    self.launch_request = None
    self.trim = 0.

  def update(self, radar, speed, candidate, stamp, now, *, enabled, stopping, standstill, approach, gap):
    lead, other = radar.leadOne, radar.leadTwo
    if (not enabled or not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(math.isfinite(x) for x in (speed, candidate, stamp, now, gap, lead.dRel, lead.vRel,
                                           lead.vLead, lead.modelProb, lead.dPath, lead.aLeadK)) or
        not 0. <= now-stamp <= .2 or not -.05 <= speed <= 4. or not 1.8 <= gap <= 2.5 or
        not 1. <= lead.dRel <= 12. or lead.modelProb < .95 or abs(lead.dPath) > (1. if approach and speed > .3 else .7) or
        abs(lead.vLead-speed-lead.vRel) > .5 or
        (other.present and not StopApproach.same_lead(lead, other) and
         (not math.isfinite(other.dRel) or other.dRel < lead.dRel+5.))):
      self.reset()
      return candidate

    dt = stamp-self.stamp if self.stamp is not None else 0.
    if (self.track != lead.radarTrackId or not 0. <= dt <= .2 or
        abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*dt) > .45):
      self.reset()
      dt = 0.
    self.track, self.stamp = lead.radarTrackId, stamp
    self.distance, self.relative = lead.dRel, lead.vRel
    stationary = abs(lead.vLead) < .25 and abs(lead.aLeadK) < .5
    # A queue may still be rolling when the model begins braking for a stop.
    slow = (approach and gap == 2.5 and not standstill and not stopping and .3 < speed <= 3. and
            -.1 <= lead.vLead <= 1.2 and lead.aLeadK > -.8 and lead.vRel < -.15)
    self.slow_approach = self.slow_approach+dt if slow else 0.
    if not approach or stopping or standstill or not .3 < speed <= 3. or lead.vRel >= -.15:
      self.approach_trim = 0.
    self.settled = self.settled+dt if stationary else 0.
    self.still = self.still+dt if stationary and standstill and speed < .1 else 0.
    if self.still >= .5:
      self.stopped_gap = lead.dRel
    if speed > .1 or (not standstill and self.opening < .2) or lead.dRel > 8. or lead.aLeadK < -.3:
      self.stopped_gap = None
    # A newly associated radar track has to establish its own starting range.
    if not standstill or speed > .1 or lead.aLeadK < -.3 or lead.vRel < -.1:
      self.rollout_origin = None
    elif self.rollout_origin is None and lead.dRel <= 3.5 and 0. <= lead.vLead <= .75:
      self.rollout_origin = lead.dRel
    origin = self.stopped_gap if self.stopped_gap is not None else self.rollout_origin
    opening = (origin is not None and lead.vLead > .6 and lead.vRel > .5 and
               lead.aLeadK >= 0. and lead.dRel >= origin+.25)
    self.opening = self.opening+dt if opening else 0.
    previous_launch = self.launch_request
    self.launch_request = None
    if stopping:
      self.opening = self.trim = 0.
      return candidate

    fast_opening = (opening and self.opening >= .35 and lead.vRel >= 1. and lead.aLeadK >= .5 and
                    lead.dRel >= max(3.2, origin+.5))
    regular_opening = self.stopped_gap is not None and self.opening >= .2 and lead.dRel >= 4.
    if (fast_opening or regular_opening) and candidate > 0.:
      # KYD: Keep the queue profile for a creeping lead. Require measured
      # separation, opening speed and ongoing lead acceleration for extra response.
      headroom = min(.40, .4*max(0., lead.vRel-1.5), .5*max(0., lead.dRel-4.))
      departure = max(0., min(1., (lead.vRel-1.)/1.2, (lead.aLeadK-.3)/1.2,
                              (lead.dRel-origin-.25)/.6))
      ceiling = .45+headroom+.35*departure
      rate = .45+.8*departure
      self.trim = min(.20+.20*departure, self.trim+rate*min(dt, .075), max(0., ceiling-candidate))
      if self.trim > 0.:
        self.launch_request = candidate+self.trim
      return candidate+self.trim

    # KYD: Hand off to the moving model without a step when standstill clears.
    # Never build more assist here or carry it into a slowing or closing lead.
    if (previous_launch is not None and .1 < speed < .7 and 4. <= lead.dRel < 9. and
        lead.vRel > 1. and lead.aLeadK > .3 and 0. < candidate < previous_launch):
      self.trim = max(0., min(self.trim-.7*dt, previous_launch-candidate))
      if self.trim > 0.:
        self.launch_request = candidate+self.trim
      return candidate+self.trim

    self.trim = 0.
    if self.slow_approach >= .3 and -1.5 < candidate < -.08 and 3. < lead.dRel <= 10.:
      # Blend toward the closing speed while the lead rolls. Retain enough room
      # to stop behind a stationary obstacle at moderate braking.
      closing = max(speed, -lead.vRel)
      room = lead.dRel - gap - .25*closing
      if room <= 0. or closing**2 > 2.*.9*room:
        self.approach_trim = 0.
        return candidate
      effective = max(-lead.vRel, speed - .5*max(0., lead.vLead))
      required = effective**2 / (2.*room)
      braking = max(.08, required)
    elif (approach and not standstill and self.settled >= .3 and .3 < speed <= 3. and
          -2. < candidate < -.35 and lead.vRel < -.15 and lead.dRel <= 10.):
      # Account for closing speed and actuator travel before tapering excess braking.
      closing = max(speed, -lead.vRel)
      room = lead.dRel-gap-.35*closing
      required = closing**2/(2.*max(room, .01))
      if room <= 0. or required >= 1.5:
        self.approach_trim = 0.
        return candidate
      braking = max(.35, 1.15*required)
    else:
      self.approach_trim = 0.
      return candidate

    # Both approaches follow the same radar track. Carry the ramp across the
    # transition, clipping it immediately to the current braking requirement.
    self.approach_trim = min(.4, self.approach_trim+.6*dt, max(0., -candidate-braking))
    # KYD: only taper excess E2E braking on a confirmed, slow queue. Keep
    # the original result when there is no surplus beyond a 2.5 m stop.
    result = candidate+self.approach_trim
    if (gap == 2.5 and self.slow_approach >= .3 and now-stamp <= .1 and
        .3 < speed <= 2.5 and 3.25 < lead.dRel <= 7. and lead.modelProb >= .98 and
        abs(lead.dPath) <= .5 and abs(lead.vLead-speed-lead.vRel) <= .25 and
        -.05 <= lead.vLead <= .9 and -.75 < lead.aLeadK <= .2 and result < -.1):
      room = lead.dRel - 2.5 - .35*closing
      needed = 1.15*closing**2/(2.*max(.01, room))
      cushion = min(.12, .35*(self.slow_approach-.3), .3*(lead.dRel-3.25), .4*(speed-.3))
      if room > 0. and needed < .85:
        result = max(result, min(-max(.1, needed), result+cushion))
    return result


class TerminalStopRelease:
  """Ease negative feedforward only in the final crawl behind a confirmed lead."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.identity = self.stamp = None
    self.distance = self.relative = self.confirm = 0.
    self.last_plan = None

  @staticmethod
  def same_target(lead, other):
    # Radar and vision may publish the same close car twice. A different radar
    # identity is always independent; a vision duplicate must overlap tightly.
    if StopApproach.same_lead(lead, other):
      return True
    values = (other.dRel, other.vRel, other.dPath)
    return (other.present and not other.radar and other.radarTrackId < 0 and
            all(math.isfinite(x) for x in values) and
            abs(other.dRel-lead.dRel) < .75 and
            abs(other.vRel-lead.vRel) < .35 and abs(other.dPath-lead.dPath) < .2)

  def update(self, lead, other, speed, command, previous, stamp, now, enabled, dt, *, planned=None, acceleration=None):
    values = (speed, command, previous, stamp, now, dt, lead.dRel, lead.vRel,
              lead.vLead, lead.aLeadK, lead.modelProb, lead.dPath)
    if (not enabled or not all(math.isfinite(x) for x in values) or
        not 0. < dt <= .05 or not 0. <= now-stamp <= .2 or
        not lead.present or not lead.radar or lead.radarTrackId < 0 or
        lead.modelProb < .95 or abs(lead.dPath) > .7 or not 0. <= speed < 15. or
        not 2. < lead.dRel < 60. or abs(lead.vLead-speed-lead.vRel) > 1. or
        (other.present and not self.same_target(lead, other) and
         (not math.isfinite(other.dRel) or other.dRel < lead.dRel+5.))):
      self.reset()
      return command
    if self.stamp != stamp:
      elapsed = stamp-self.stamp if self.stamp is not None else 0.
      continuous = (self.identity == lead.radarTrackId and .01 <= elapsed <= .2 and
                    abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*elapsed) < .5)
      self.confirm = self.confirm+elapsed if continuous else 0.
      self.identity, self.stamp = lead.radarTrackId, stamp
      self.distance, self.relative = lead.dRel, lead.vRel
    # A stronger inherited brake request can also outlast a stopped lead's
    # deceleration. Relax it only in the final crawl after longer confirmation;
    # the same stopping-room calculation below still has to pass.
    last_plan, self.last_plan = self.last_plan, planned
    # On handback from the stop-gap cap the velocity target can jump
    # above ego speed in one frame. Phase in only the positive PID term,
    # never adding more braking than feedforward or delaying a stronger plan.
    if (self.confirm >= 1. and 1.5 <= speed <= 2.5 and 3.5 <= lead.dRel <= 5. and
        now-stamp <= .1 and .98 <= lead.modelProb <= 1. and abs(lead.vLead) < .25 and
        abs(lead.aLeadK) < .5 and abs(lead.dPath) < .5 and abs(lead.vLead-speed-lead.vRel) < .3 and
        acceleration is not None and math.isfinite(acceleration) and acceleration < -1.4 and
        planned is not None and last_plan is not None and math.isfinite(last_plan) and
        -1.6 <= last_plan <= planned <= -1. and 0. < command-planned <= .2 and
        previous < command):
      return min(command, max(planned, previous+2.*dt))
    gentle = -2. < command < -.5
    settled_strong = (-2.8 < command <= -2. and speed <= .8 and self.confirm >= 1. and
                      abs(lead.vLead) < .3 and lead.aLeadK > -.8)
    if (self.confirm < .5 or not 0. <= speed <= 1.5 or abs(lead.vLead) >= .5 or
        not 2. < lead.dRel <= 4.5 or not (gentle or settled_strong)):
      return command
    closing = max(speed, -lead.vRel, 0.)
    # The speed loop may already be easing a loaded brake, leaving the
    # command above feedforward. Keep the taper continuous in that case.
    if (self.confirm >= 1. and .35 < speed <= 1.2 and 2.5 <= lead.dRel <= 3.5 and
        now-stamp <= .1 and .98 <= lead.modelProb <= 1. and abs(lead.dPath) < .5 and
        abs(lead.vLead) < .1 and abs(lead.aLeadK) < .2 and abs(lead.vLead-speed-lead.vRel) < .25 and
        planned is not None and last_plan is not None and math.isfinite(last_plan) and
        last_plan <= planned <= -.5 and .09 < command-planned <= .25 and
        -.95 <= command < -.5 and -.95 <= previous <= -.5 and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -1.):
      # Credit just 0.5 m/s² for the actuator delay. Retain 1.8 m plus
      # sensor margin and 130% of the remaining stopping requirement.
      delay, decel = .5, .5
      spare = lead.dRel - 1.85 - (delay*closing - .5*decel*delay**2)
      needed = 1.3*(closing-decel*delay)**2/(2.*max(.01, spare))
      if spare > 0. and needed <= min(-previous, -command):
        trim = min(.10, .5*(-acceleration-1.), command-planned-.09, -.5*(command+.5))
        return max(command, min(-max(.5, needed), previous+1.5*dt, command+trim))
    # With the brakes already loaded, start tapering before the stopping
    # handoff. Spend only the extra distance needed for a gentle stop,
    # retaining 1.8 m plus measurement margin and actuator travel.
    if (.15 < speed <= .8 and lead.dRel <= 3.2 and
        0. <= now-stamp <= .1 and lead.radarTrackId >= 0 and .98 <= lead.modelProb <= 1. and
        abs(lead.vLead) < .1 and abs(lead.aLeadK) < .5 and abs(lead.dPath) < .5 and
        abs(lead.vLead-speed-lead.vRel) < .25 and -1.7 < command < -.6 and -1.7 < previous <= -.6 and
        planned is not None and math.isfinite(planned) and last_plan is not None and
        math.isfinite(last_plan) and last_plan <= planned <= -.5 and abs(planned-command) <= .09 and
        acceleration is not None and math.isfinite(acceleration) and acceleration < -.65):
      loaded = min(-previous, -acceleration, -command)
      gentle_travel = 1.3*closing**2/(2.*.6)
      reserve = max(1.85+.5*closing, min(2.5, lead.dRel-gentle_travel))
      room = lead.dRel-reserve
      needed = max(.6, 1.3*closing**2/(2.*max(.01, room)))
      if room > 0. and loaded >= needed:
        trim = min(.20, .6*(-acceleration-.65))
        command = max(command, min(-needed, previous+1.5*dt, command+trim))
    if lead.dRel < 2.5:
      return command

    # In a confirmed crawl the speed PID can add brake even as the plan
    # eases. Trim only that excess. Reserve 1.8 m plus measurement margin,
    # crediting just 0.5 m/s² over the actuator delay with brakes loaded.
    if (gentle and self.confirm >= 1. and .35 < speed <= 1.2 and now-stamp <= .1 and
        abs(lead.vLead) < .2 and abs(lead.aLeadK) < .5 and abs(lead.dPath) < .5 and
        abs(lead.vLead-speed-lead.vRel) < .4 and lead.modelProb >= .98 and
        planned is not None and math.isfinite(planned) and command < planned <= -.5 and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= planned and
        last_plan is not None and last_plan <= planned and previous <= planned and previous > -2.):
      delay, decel = .5, .5
      room = lead.dRel - 1.85 - (closing*delay - .5*decel*delay**2)
      remaining = max(0., closing-decel*delay)
      if room > 0. and 1.3*remaining**2 <= -2.*planned*room:
        command = max(command, min(planned, previous+1.5*dt, command+.1))
    # Include actuator travel before easing braking toward the normal 2.5 m stop gap.
    room = lead.dRel-2.5-.3*closing
    required = closing**2/(2.*max(.01, room))
    if room <= 0. or required > .9:
      return command
    floor = -max(.5, 1.3*required)
    return max(command, min(floor, previous+1.5*dt))
