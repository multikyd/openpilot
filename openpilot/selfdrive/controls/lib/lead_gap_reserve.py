import math


class DistantLeadApproach:
  """Advance an expected slowdown, without changing the underlying following plan."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.track = self.stamp = self.cap = None
    self.distance = self.relative = self.confirm = 0.

  def update(self, lead, speed, planned, previous, dt, near, far, stamp, now, enabled, *, acceleration):
    if (not enabled or not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(math.isfinite(v) for v in (speed, planned, previous, dt, near, far, stamp, now, acceleration,
                                          lead.dRel, lead.vRel, lead.vLead, lead.aLeadK, lead.modelProb, lead.dPath)) or
        not 0. <= now-stamp <= .15 or not 0. < dt <= .1 or not 20./3.6 <= speed <= 30. or
        not (.9 if lead.vLead > .5 else .65) <= lead.modelProb <= 1. or abs(lead.dPath) > .6 or abs(lead.vLead-speed-lead.vRel) > .6 or
        not -.3 <= lead.vLead < speed-2. or lead.aLeadK > .1 or lead.vRel >= -2. or
        not 3.5*speed < lead.dRel < min(110., 8.*speed)):
      self.reset()
      return None

    elapsed = stamp-self.stamp if self.stamp is not None else 0.
    same = self.track == lead.radarTrackId
    preview = -.8 < planned <= .1 and near < -.1 and far < -.25 and far <= near
    duplicate = same and elapsed == 0.
    if duplicate:
      if self.cap is None:
        return None
    else:
      error = abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*elapsed)
      self.confirm = self.confirm+elapsed if same and .01 <= elapsed <= .15 and error <= .65 else 0.
      self.track, self.stamp = lead.radarTrackId, stamp
      self.distance, self.relative = lead.dRel, lead.vRel
    prior, self.cap = self.cap, None
    if self.confirm < .5 or not preview:
      return None

    # Use only a fraction of the preview. Fade into the native brake request
    # as it builds, and avoid braking for distant leads with little closure.
    closing = min(speed, -lead.vRel)
    required = closing**2/(2.*(lead.dRel-2.5))
    weight = min(1., max(0., (required-.25)/.35), (lead.dRel/speed-3.5)/.75)
    # Reserve the longer taper for a confident track. Do not chase the
    # full preview when a shallower constant brake is already sufficient.
    confidence = min(1., max(0., (lead.modelProb-.9)/.03))
    limit = min(.24+.56*confidence, required)
    rate = .30+.15*confidence
    margin = max(0., limit+planned)
    preview_room = max(0., planned - .5*(near+far))
    # Taper as the car delivers the needed braking, even if the plan lags.
    headroom = max(0., acceleration+limit)
    advance = min(.12+.06*confidence, .8*margin, headroom, preview_room, -(near+.1), -(far+.25))
    cap = max(-limit, planned-weight*advance, previous-rate*dt)
    if duplicate:
      cap = max(cap, prior)
    if cap < planned:
      self.cap = cap
    return self.cap


class LeadGapReserve:
  """Extra comfort cap; hand back to MPC smoothly without overriding its brakes."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = None
    self.identity = None
    self.distance = self.relative_speed = 0.
    self.confirm = 0.
    self.cap = 0.
    self.approach_target = None
    self.recovery_confirm = 0.
    self.handover_confirm = 0.
    self.releasing = False
    self.reason = 'off'
    self.regen_floor = None

  def regen_approach_cap(self, lead, speed, planned, previous, dt, near_accel, far_accel):
    """Bring forward part of an already planned slowdown on a confirmed moving lead."""
    # update() owns freshness, radar continuity and driver override resets.
    if (self.confirm < .5 or not lead.present or not lead.radar or lead.radarTrackId < 0 or
        self.identity != ('radar', lead.radarTrackId) or
        not all(math.isfinite(v) for v in (speed, planned, previous, dt, near_accel, far_accel,
                                          lead.modelProb, lead.dPath, lead.dRel, lead.vLead, lead.vRel, lead.aLeadK)) or
        not 0. < dt <= .1 or not 20./3.6 <= speed <= 30. or not -.8 < planned <= 0. or
        lead.modelProb < .9 or abs(lead.dPath) > 1. or lead.vLead <= 3. or
        not speed < lead.dRel < 4.*speed or not .5 < -lead.vRel < 5. or lead.aLeadK > -.2):
      return None

    # Both preview points must call for braking. Do not chase a single dip
    # or stack this request on top of existing gap/stop corrections.
    preview = max(near_accel, far_accel)
    if preview > -.35:
      return None
    # Never ratchet down twice on the same radar sample.
    cap = max(-.8, planned-.2, .65*preview, previous-.6*dt)
    if self.regen_floor is not None:
      cap = max(cap, self.regen_floor)
    if cap >= planned:
      return None
    self.regen_floor = cap
    return cap

  def _accel_cap(self, previous_accel, plan_dt):
    reserve_cap = self.cap if self.cap < 0. or self.releasing else None
    if self.approach_target is None or previous_accel is None or not math.isfinite(previous_accel):
      return reserve_cap
    # Start from the command already sent, including when it was positive.
    approach_cap = max(self.approach_target, previous_accel - .4 * plan_dt)
    return approach_cap if reserve_cap is None else min(reserve_cap, approach_cap)

  def update(self, lead, speed, follow, stop_distance, stamp, now, enabled,
             desired_distance=None, planned_accel=None, *, previous_accel=None, plan_dt=.05):
    values = (speed, follow, stop_distance, stamp, now, lead.dRel, lead.vRel,
              lead.vLead, lead.aLeadK, lead.modelProb, lead.dPath)
    if (not enabled or not all(math.isfinite(v) for v in values) or
        not 0. <= now-stamp <= .2 or not lead.present or
        lead.modelProb < (.8 if lead.radar else .95) or abs(lead.dPath) > 1.5 or
        not 2. <= speed <= 30. or not 1. < lead.dRel < 100. or lead.vLead < 0. or
        not .3 <= follow <= 2.5 or not 2. <= stop_distance <= 10. or
        abs(lead.vLead-speed-lead.vRel) > 1.5):
      self.reset()
      return None
    identity = ('radar', lead.radarTrackId) if lead.radar else ('vision',)
    if self.stamp is not None and stamp == self.stamp:
      return self._accel_cap(previous_accel, plan_dt)
    dt = stamp-self.stamp if self.stamp is not None else 0.
    continuous = (self.identity == identity and .01 <= dt <= .2 and
                  abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative_speed)*dt) <= 1.5)
    self.regen_floor = None
    self.stamp, self.identity = stamp, identity
    self.distance, self.relative_speed = lead.dRel, lead.vRel
    if not continuous:
      # A new/cut-in target must establish its own history. MPC remains in charge.
      self.confirm, self.cap, self.recovery_confirm, self.handover_confirm = 0., 0., 0., 0.
      self.approach_target = None
      self.releasing, self.reason = False, 'confirming'
      return None
    self.confirm = min(1., self.confirm+dt)
    if self.confirm < .5:
      return None

    closing = max(0., -lead.vRel)
    # Small moving reserve while a lead is already slowing; fades at low speed.
    extra_follow = .15*min(1., speed/4.) if closing > .4 and lead.aLeadK < -.2 else 0.
    reserve = stop_distance + (max(.9, min(1.6, follow))+extra_follow)*speed
    deficit = reserve-lead.dRel
    target = 0.
    within_closing_range = lead.dRel < reserve + 2. * closing + 5.
    if closing > .6 and lead.aLeadK < .3 and within_closing_range:
      target = -min(.4, max(.12, .1*closing))
    if deficit > 1. and lead.vRel < .5:
      # Restore a moving time gap even when lead speed temporarily equals ours.
      target = min(target, -min(1.6, (closing+deficit/2.5)/1.4))
    # Use the moving gap to taper extra comfort braking as the lead eases.
    # Allow for 1.25 s of closing travel and ongoing lead braking.
    projected_gap = lead.dRel - 1.25*closing + .5*1.25**2*min(0., lead.aLeadK)
    comfort_easing = (lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= .9 and
                      abs(lead.dPath) <= 1. and lead.vLead > 1.5 and closing < 1. and
                      lead.aLeadK >= -.4 and speed <= 50. / 3.6 and planned_accel is not None and
                      math.isfinite(planned_accel) and planned_accel >= -.9 and
                      projected_gap >= max(stop_distance+1., 2.5+.65*speed))
    if comfort_easing:
      target = max(target, -.35*min(1., closing/.75))

    # Match a slowing lead earlier, before the remaining gap demands hard braking.
    # Fade the extra request at crawl speed and leave the final stop to MPC.
    self.approach_target = None
    # A close, already-confirmed lead can start braking before closing speed builds.
    queue_approach = (speed <= 5.5 and .15 <= closing < .45 and
                      lead.aLeadK <= -.2 and lead.dRel <= reserve + 1.5)
    early_braking = (.15 <= closing < .45 and lead.aLeadK <= -.45 and
                     lead.dRel <= reserve + 2.)
    normal_approach = closing >= .45 and lead.aLeadK <= -.25 and within_closing_range
    if (lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= .9 and abs(lead.dPath) <= 1. and
        2.5 < speed <= 40. / 3.6 and lead.vLead > .5 and (queue_approach or early_braking or normal_approach)):
      approach_weight = min(1., (speed - 2.5) / 1.5, lead.vLead - .5)
      approach_decel = min(1., -.55 * lead.aLeadK + .30 * closing)
      self.approach_target = -approach_weight * approach_decel
    # Release only with a stable opening gap AND room according to the current
    # MPC lead-distance objective. Relative speed alone is not sufficient.
    room_confirmed = (desired_distance is not None and planned_accel is not None and
                      math.isfinite(desired_distance) and math.isfinite(planned_accel) and
                      lead.vRel >= 1. and lead.aLeadK >= -.2 and
                      lead.dRel >= max(stop_distance+3., .5*speed) and
                      lead.dRel >= max(0., desired_distance)+max(1., .1*speed))
    self.recovery_confirm = self.recovery_confirm+dt if room_confirmed else 0.
    recovering = self.recovery_confirm >= .25
    # Stop adding comfort braking once the lead is pulling away and MPC has
    # already relaxed its brakes. Full room is still required before allowing
    # a positive cap: this phase can only return toward MPC's negative/zero
    # command, never manufacture acceleration into a short gap.
    # Partial handover only relaxes this extra cap toward nonpositive MPC.
    # The full MPC distance objective remains mandatory for positive recovery.
    opening = (desired_distance is not None and planned_accel is not None and
               math.isfinite(desired_distance) and math.isfinite(planned_accel) and
               lead.vRel >= .5 and lead.aLeadK >= -.2 and
               lead.dRel >= max(stop_distance+3., .7*speed) and
               planned_accel >= -.8 and
               target == 0.)
    self.handover_confirm = self.handover_confirm+dt if opening else 0.
    handing_over = self.handover_confirm >= .2
    if not recovering:
      self.releasing = False
      self.cap = min(0., self.cap)
    elif self.cap < 0.:
      self.releasing = True
    if self.releasing:
      # Continue the cap through zero until it meets the requested acceleration,
      # avoiding an abrupt jump from the last negative cap to full acceleration.
      target = max(0., planned_accel)
    elif handing_over:
      target = min(0., planned_accel)
    self.reason = ('recover' if self.releasing else 'handover' if handing_over and self.cap < target
                   else 'reserve' if target < 0. else 'release' if self.cap < 0. else 'off')
    # Existing stronger MPC braking always wins in apply_lead_gap_cap.
    rate = .6 if target < self.cap else .9 if self.releasing else 1.2 if handing_over or comfort_easing else .35
    self.cap += max(-rate*dt, min(rate*dt, target-self.cap))
    if self.releasing and self.cap >= target:
      self.cap, self.releasing, self.reason = 0., False, 'off'
    if abs(self.cap) < 1e-5:
      self.cap = 0.
    return self._accel_cap(previous_accel, plan_dt)


def apply_lead_gap_cap(accel, velocity, jerk, cap, speed, action_time, previous_accel, dt):
  if cap is None or cap >= accel:
    return accel, velocity, jerk
  # Keep velocity PID/feedforward consistent with the added acceleration ceiling.
  velocity = min(velocity, max(0., speed+max(0., action_time)*cap))
  return cap, velocity, min(jerk, (cap-previous_accel)/dt)


def brake_light_accel_cap(observation, lead, speed, now, previous_accel, dt):
  # Positive acceleration only: camera evidence never requests braking.
  if (not observation.braking or not lead.present or not lead.radar or
      lead.radarTrackId < 0 or lead.radarTrackId != observation.radarTrackId or
      not 0 <= now - observation.frameMonoTime * 1e-9 <= .25 or
      not all(math.isfinite(x) for x in (speed, lead.dRel, lead.vRel, lead.vLead, lead.aLeadK,
                                        lead.modelProb, lead.dPath, observation.distance, previous_accel, dt)) or
      not 1. <= speed <= 30. / 3.6 or not 3. <= lead.dRel <= 14. or
      abs(lead.dRel - observation.distance) > 1.5 or lead.modelProb < .9 or abs(lead.dPath) > 1. or
      lead.vLead <= .4 or lead.vRel > .2 or lead.aLeadK > .2 or
      (lead.vRel > -.15 and lead.aLeadK > -.15)):
    return None
  return max(0., previous_accel - .6 * dt)


class LeadBrakePreview:
  """KYD: ease off for a matched lamp, then follow sustained radar deceleration."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.track = self.stamp = self.since = self.cap = None
    self.samples = 0

  def update(self, obs, lead, speed, now, radar_time, planned, previous, dt, *, enabled):
    if (not enabled or not lead.present or not lead.radar or lead.radarTrackId < 0 or
        not all(math.isfinite(x) for x in (speed, now, radar_time, planned, previous, dt, lead.dRel,
                                         lead.vRel, lead.vLead, lead.aLeadK, lead.modelProb, lead.dPath)) or
        not 0. < dt <= .1 or not 0. <= now-radar_time <= .1 or not 1. <= speed <= 60./3.6 or
        not 3. <= lead.dRel <= max(14., 2.2*speed) or lead.modelProb < .95 or abs(lead.dPath) > .65 or
        lead.vLead <= .4 or abs(lead.vLead-speed-lead.vRel) > .5):
      self.reset()
      return None

    if self.track != lead.radarTrackId or not 0. <= radar_time-self.stamp <= .12:
      self.reset()
    new_sample = radar_time != self.stamp
    self.track, self.stamp = lead.radarTrackId, radar_time
    lit = (obs is not None and obs.braking and obs.radarTrackId == self.track and
           0 <= round(now*1e9)-obs.frameMonoTime <= 250_000_000 and abs(obs.distance-lead.dRel) <= 1.5)
    slowing = lead.aLeadK <= -.5 and lead.vRel <= -.1
    if not slowing:
      self.since = None
      self.samples = 0
    elif new_sample:
      if self.since is None:
        self.since = radar_time
      self.samples += 1

    # Repeated reads of one radar frame cannot build confirmation time.
    confirmed = self.samples >= 3 and radar_time-self.since >= .1
    if lit and lead.vRel <= .5 and lead.aLeadK <= .1:
      target = -min(.45, -.35*lead.aLeadK) if confirmed else 0.
      if confirmed and self.cap is not None:
        target = min(target, self.cap + .8*dt)
      cap = max(target, previous - .9*dt)
    elif self.cap is not None:
      # Unwind a transient limit on the same track without requesting new braking.
      cap = max(self.cap, previous) + .8*dt
      if not confirmed:
        cap = max(0., cap)
    else:
      return None

    # Limit the correction against this cycle's plan and never weaken a stronger stop.
    cap = max(planned - .2, cap)
    self.cap = cap if cap < planned else None
    return self.cap


class NormalStopGap:
  """Comfort stop assistance for a continuous radar lead."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.identity = self.stamp = None
    self.distance = self.relative = self.confirm = 0.
    self.armed = self.stopping = self.gap_locked = False
    self.queue_since = None
    self.target_gap = 2.5
    self.cap = None

  def rolling_brake(self, lead, other, speed, accel, planned, previous, dt, now, *, observation=None):
    # A crawling queue can stop before the stationary-lead logic arms.
    # Spread a small part of that demand over the established approach.
    if (self.stamp is None or self.confirm < .20 or
        not lead.present or not lead.radar or lead.radarTrackId != self.identity or
        not all(math.isfinite(x) for x in (speed, accel, planned, previous, dt, now, lead.dRel, lead.vRel,
                                           lead.vLead, lead.modelProb, lead.aLeadK, lead.dPath)) or
        not 0. <= now-self.stamp <= .1 or not 0. < dt <= .1 or
        not .97 <= lead.modelProb <= 1. or abs(lead.dPath) > .5 or abs(lead.vLead-speed-lead.vRel) > .4 or
        (other.present and not (other.radar and other.radarTrackId == self.identity and
                                abs(other.dRel-lead.dRel) < .5 and abs(other.vRel-lead.vRel) < .3))):
      return 0.
    # After a lead handoff the new in-path radar return can be stationary
    # while the low-speed planner is still building brake. Bring forward
    # only part of the deficit; never release a stronger planner command.
    if (3. < speed < 5.5 and 5. < lead.dRel < 14. and abs(lead.vLead) < .25 and
        abs(lead.aLeadK) < .4 and abs(lead.dPath) < .35 and lead.modelProb >= .98 and
        -1.8 < planned < -.5 and -1.6 < accel < -.2 and previous < 0.):
      room = lead.dRel - 2.5 - .25*speed
      required = speed**2 / (2.*room)
      weight = min(1., (self.confirm-.20)/.25, (speed-3.)/.8, (5.5-speed)/.6,
                   (lead.dRel-5.)/2., 14.-lead.dRel, (required-1.15)/.35, (planned+1.8)/.35)
      return max(0., min(.22*weight, planned+required, planned-previous+1.2*dt))
    if not self.armed or self.confirm < 1.:
      return 0.
    # A close moving lead may brake again while we are already slowing.
    # Advance only a small part of the projected stopping demand. A lamp
    # can corroborate radar braking but cannot initiate it.
    if (1.5 < lead.vLead < 4.5 and 3. < speed < 7. and 4.5 < lead.dRel < 9. and
        -1.5 < planned < -.2 and -1.5 < accel < 0. and lead.aLeadK < -.6 and lead.vRel < -.35):
      room = lead.dRel - 2.5 + lead.vLead**2 / (2.*min(1.5, -lead.aLeadK))
      required = speed**2 / (2.*room)
      weight = min(1., (-lead.aLeadK-.6)/.25, (-lead.vRel-.35)/.5, (lead.vLead-1.5)/.7,
                   4.5-lead.vLead, speed-3., 7.-speed, lead.dRel-4.5, 9.-lead.dRel)
      lit = (observation is not None and
             brake_light_accel_cap(observation, lead, speed, now, previous, dt) is not None)
      limit = .15 if lit else .12
      return max(0., min(limit*weight, planned+required, planned+1.5, accel+1.5, planned-previous+.65*dt))
    if (not .5 < lead.vLead < 1.5 or not -.8 <= lead.aLeadK <= .15 or lead.vRel >= -3. or
        not 4. < speed < 12. or not 7. < lead.dRel < 32. or not -2.2 < planned < -1.3 or
        not -2.2 < accel < -1.):
      return 0.
    # Project a gradual lead stop at 0.8 m/s². Fade at the edges and
    # never demand a step down from the last published acceleration.
    room = lead.dRel - 2.5 + lead.vLead**2 / (2.*.8)
    required = speed**2 / (2.*room)
    weight = min(1., (lead.vLead-.5)/.3, (1.5-lead.vLead)/.3, (lead.dRel-7.)/3.,
                 (32.-lead.dRel)/5., (12.-speed)/2., speed-4., (.15-lead.aLeadK)/.15)
    return max(0., min(.18*weight, planned+required, planned+2.2, accel+2.2, planned-previous+.35*dt))

  def _at_stop(self, lead, speed):
    if self.gap_locked:
      return speed < .3 and abs(lead.vLead) < .2 and lead.dRel <= self.target_gap + .2
    return speed < .1 and lead.vLead < .2 and lead.dRel <= max(1.8, self.target_gap - .3)

  def update(self, lead, speed, planned, stamp, now, enabled, other=None, *, steering_pressed=False, acceleration=None):
    self.stopping = False
    # Steering input inhibits the comfort command. Only retain observations
    # of a stationary in-path queue while steering at low speed.
    queue = (lead.present and lead.radar and lead.radarTrackId >= 0 and
             lead.modelProb >= .95 and abs(lead.dPath) <= .8 and abs(lead.vLead) < .25 and
             2.5 <= speed <= 3.5 and 6. < lead.dRel <= 12. and abs(lead.vRel+speed) < .5 and
             (other is None or not other.present or (other.radar and other.radarTrackId == lead.radarTrackId and
              abs(other.dRel-lead.dRel) < .5 and abs(other.vRel-lead.vRel) < .3)))
    if steering_pressed and not queue:
      self.reset()
      return None
    # On a large stationary vehicle a second return can briefly rank first.
    # Keep the original track only when both current radar returns overlap.
    if (self.gap_locked and other is not None and lead.radarTrackId != self.identity and
        lead.present and lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= .9 and
        other.present and other.radar and other.radarTrackId == self.identity and
        0. <= speed < 3. and 1. < lead.dRel < 8. and abs(lead.dPath) <= .7 and
        abs(lead.vLead) < .5 and abs(other.vLead) < .5 and 0. <= lead.dRel-other.dRel <= .5 and
        abs(lead.dPath-other.dPath) <= .35 and abs(lead.vRel-other.vRel) <= .4):
      lead = other
    # Allow confidence to fade near the bumper only on the already confirmed
    # stationary radar track. A new target still needs full confirmation.
    terminal = (self.gap_locked and lead.radarTrackId == self.identity and speed < 1.25 and
                lead.dRel < 3.5 and abs(lead.dPath) < .5 and abs(lead.vLead) < .3)
    if (not enabled or not all(math.isfinite(x) for x in
        (speed,planned,stamp,now,lead.dRel,lead.vRel,lead.vLead,lead.modelProb,lead.dPath)) or
        not 0.<=now-stamp<=.2 or not lead.present or not lead.radar or lead.radarTrackId<0 or
        lead.modelProb < (.65 if terminal else .9) or abs(lead.dPath)>1. or not 0.<=speed<15. or
        not 1.<lead.dRel<80. or abs(lead.vLead-speed-lead.vRel)>1.5):
      self.reset()
      return None
    if steering_pressed:
      self.confirm = 0.
      self.cap = None
      self.armed = self.gap_locked = False
      self.target_gap = 2.5
      if self.stamp == stamp:
        return None
    if self.stamp==stamp:
      self.stopping = self.armed and self.cap is not None and self._at_stop(lead, speed)
      return self.cap
    dt=stamp-self.stamp if self.stamp is not None else 0.
    residual = abs(lead.dRel-self.distance-.5*(lead.vRel+self.relative)*dt)
    continuous = self.identity == lead.radarTrackId and .01 <= dt <= .2 and residual < 1.
    if not continuous:
      self.reset()
      if lead.modelProb < .9:
        return None
    self.stamp,self.identity=stamp,lead.radarTrackId
    self.distance,self.relative=lead.dRel,lead.vRel
    if not queue:
      self.queue_since = None
    elif self.queue_since is None or residual > .4:
      self.queue_since = stamp
    if not continuous or steering_pressed:
      return None
    self.confirm += dt
    queue_ready = self.queue_since is not None and stamp-self.queue_since >= .5
    if (self.confirm >= .5 and speed >= 3. and lead.dRel > 6.) or queue_ready:
      self.armed=True
    if not self.armed or lead.vLead > .5:
      self.cap = None
      self.target_gap = 2.5
      self.gap_locked = False
      return None
    # Do not move the stop point closer while a comfortable stop at 2.5 m
    # is still feasible. Allow the shorter fallback only for a late approach.
    if (2.5 < speed <= 3.5 and self.target_gap == 2.5 and abs(lead.vLead) < .5 and planned < 0. and
        lead.dRel - .30*speed - speed**2/(2.*1.5) >= self.target_gap):
      self.gap_locked = True
    available = lead.dRel - (.30 if self.gap_locked else .25) * speed
    if not self.gap_locked and .25 < speed <= 2.5 and -2.5 <= planned < 0. and lead.vRel < -.15:
      # Do not demand extra braking solely to keep 2.5 m when the original
      # plan can stop within the allowed shorter gap. Bound this calculation;
      # genuinely stronger emergency braking still takes priority downstream.
      approach_decel = max(.9, min(1.8, -planned))
      comfortable_gap = available - speed * speed / (2. * approach_decel)
      if 1.8 <= comfortable_gap < self.target_gap:
        self.target_gap = 2.0 if comfortable_gap >= 2.0 else 1.8
    room = max(.3, available - self.target_gap)
    target = -min(2.5, speed * speed / (2. * room))
    # While the lead settles, the speed gate for the shorter gap can
    # leave the 2.5 m overlay building on top of already measured braking.
    # Hold (never release) this overlay only if the existing command covers
    # the closing speed after half a second of conservative actuator travel.
    if (not self.gap_locked and self.target_gap == 2.5 and self.confirm >= 1. and
        self.cap is not None and -1.8 <= self.cap <= -1.25 and self.cap < planned < -.9 and
        target < self.cap and 2.25 < speed < 3.25 and 4.5 < lead.dRel < 6. and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -1.2 and
        now-stamp <= .1 and .98 <= lead.modelProb <= 1. and abs(lead.dPath) < .5 and
        abs(lead.vLead) < .35 and abs(lead.vLead-speed-lead.vRel) < .4 and
        (other is None or not other.present or (other.radar and other.radarTrackId == self.identity and
         abs(other.dRel-lead.dRel) < .3 and abs(other.vRel-lead.vRel) < .3))):
      closing = max(speed, -lead.vRel)
      decel = min(1.1, .8*min(-acceleration, -self.cap))
      spare = lead.dRel - 1.85 - .5*closing + .125*decel
      if spare > 0. and 1.1*(closing-.5*decel)**2 <= -2.*self.cap*spare:
        target = self.cap
    # Taper only the extra gap brake on an established stationary track.
    # Reserve 1.8 m plus 5 cm and half a second of actuator travel.
    taper = False
    if (self.gap_locked and self.cap is not None and self.cap <= -.65 and self.cap < planned < 0. and
        self.confirm >= .5 and .2 < speed <= 1.5 and 2.4 < lead.dRel < 4. and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -.95 and
        lead.modelProb >= .9 and abs(lead.dPath) < .5 and abs(lead.vLead) < .15 and
        abs(lead.aLeadK) < .5 and abs(lead.vLead-speed-lead.vRel) < .3 and now-stamp <= .1 and
        (other is None or not other.present or (other.radar and other.radarTrackId == self.identity and
         abs(other.dRel-lead.dRel) < .3 and abs(other.vRel-lead.vRel) < .3))):
      closing = max(speed, -lead.vRel)
      # Credit at most 0.3 m/s² while both measured and requested braking exceed it.
      delay = .5
      spare = lead.dRel-1.85-closing*delay+.5*.3*delay**2
      required = 1.3*(closing-.3*delay)**2/(2.*max(.01, spare))
      if spare > 0. and min(-acceleration, -self.cap) >= required:
        target = max(target, min(-.6, -required, planned))
        taper = True
    # A rolling lead may settle too late to lock a normal gap. Its extra
    # brake can keep building even while the underlying plan is easing.
    late_release = 0.
    if (not self.gap_locked and self.cap is not None and -2.5 <= self.cap <= -1.3 and
        self.cap + .3 < planned < 0. and self.confirm >= 1. and .25 < speed <= 1.2 and
        2.2 <= lead.dRel <= 3. and now-stamp <= .1 and .98 <= lead.modelProb <= 1. and
        abs(lead.dPath) < .5 and abs(lead.vLead) < .15 and abs(getattr(lead, 'aLeadK', math.inf)) < .8 and
        abs(lead.vLead-speed-lead.vRel) < .3 and
        acceleration is not None and math.isfinite(acceleration) and acceleration <= -1.4 and
        (other is None or not other.present or (other.radar and other.radarTrackId == self.identity and
         abs(other.dRel-lead.dRel) < .3 and abs(other.vRel-lead.vRel) < .3))):
      closing = max(speed, -lead.vRel)
      # Credit only braking already measured and commanded. Keep 1.8 m
      # plus sensor margin after half a second of actuator travel.
      decel = min(1.1, .8*min(-acceleration, -self.cap))
      delay = min(.5, closing/decel)
      spare = lead.dRel - 1.85 - closing*delay + .5*decel*delay**2
      required = 1.3*(closing-decel*delay)**2/(2.*max(.01, spare))
      if spare > 0. and min(-acceleration, -self.cap) >= required and target <= -required:
        target = max(target, min(planned, -required, -decel))
        late_release = 1.5 + min(.3, max(0., -acceleration-1.4), max(0., -self.cap-required))
    if self._at_stop(lead, speed):
      target=min(target,-.5)
      self.stopping=True
    if self.cap is None:
      self.cap=min(0.,planned)
    # On a late approach to a stationary queue, the original 2.5 m/s²
    # ceiling can unwind a stronger stop even while the gap is shrinking.
    # Retain existing braking only, never build a new emergency request.
    if (self.cap < -2.5 and planned <= -2. and 3. < speed <= 10. and
        2.5 < lead.dRel <= 20. and -.5 < lead.vLead < .2 and lead.vRel < -2. and
        lead.modelProb >= .95 and abs(lead.dPath) <= .5 and abs(lead.vLead-speed-lead.vRel) < .6 and
        (other is None or not other.present or (other.radar and other.radarTrackId == self.identity and
         abs(other.dRel-lead.dRel) < .5 and abs(other.vRel-lead.vRel) < .3))):
      required = speed**2 / (2. * (lead.dRel-2.5))
      target = min(target, max(self.cap, -3., -required))
    # Hand back unnecessary extra braking smoothly once the shorter target
    # fits the original plan; never weaken the original MPC command itself.
    release_rate = 1.5 if taper or (self.target_gap < 2.5 and target >= planned) else .8
    release_rate = max(release_rate, late_release)
    # Recover lost braking time on a confirmed queue while there is still
    # room to ramp in. Keep the normal release and the existing brake ceiling.
    build_rate = 1.25 if queue_ready and self.gap_locked else .8
    rate = build_rate if target < self.cap else release_rate
    self.cap+=max(-rate*dt,min(rate*dt,target-self.cap))
    return self.cap
