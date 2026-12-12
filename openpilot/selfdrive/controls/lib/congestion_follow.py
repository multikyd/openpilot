import math


ACCEL_LIMIT_RELEASE_RATE = 0.30  # m/s³
HIGHWAY_RESTART_RELEASE_RATE = 0.55  # m/s³
HIGHWAY_RESTART_ACCEL_LIMIT = 1.0  # m/s²


class CongestionFollow:
  """Recognize repeated short stop/go waves; never change standstill clearance."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.time = 0.
    self.stops = []
    self.low_time = self.move_time = self.flow_time = self.missing_time = 0.
    self.ready = True
    self.lead_id = None
    self.lead_time = 0.
    self.strength = 0.
    self.requested_accel_limit = None
    self._applied_accel_limit = None

  def update(self, lead, speed, normal_accel, t_follow, enabled, dt, highway=False, *, restart_opening=False):
    if not enabled or not all(math.isfinite(x) for x in (speed, normal_accel, t_follow, dt)) or not 0. < dt <= .25:
      self.reset()
      self.requested_accel_limit = normal_accel
      return t_follow, normal_accel
    self.time += dt
    self.stops = [t for t in self.stops if self.time-t < 90.]
    reliable = (lead.present and lead.radar and lead.radarTrackId >= 0 and
                all(math.isfinite(x) for x in (lead.modelProb, lead.dRel, lead.dPath, lead.vLead)) and
                lead.modelProb >= .8 and 2. < lead.dRel < 45. and abs(lead.dPath) < 1.8 and lead.vLead >= 0.)
    if reliable:
      self.lead_time = self.lead_time+dt if self.lead_id == lead.radarTrackId else 0.
      self.lead_id = lead.radarTrackId
      self.missing_time = 0.
    else:
      self.lead_time = 0.
      self.lead_id = None
      self.missing_time += dt

    trusted = reliable and self.lead_time >= .8
    # Highway queues can creep through a wave without coming to a full stop.
    # Separate low/moving thresholds prevent small speed fluctuations counting twice.
    low_speed, moving_speed = (2., 3.) if highway else (1.2, 1.5)
    self.low_time = self.low_time+dt if trusted and speed < low_speed and lead.vLead < low_speed else 0.
    self.move_time = self.move_time+dt if trusted and speed > moving_speed and lead.vLead > moving_speed else 0.
    if self.move_time >= 2.:
      self.ready = True
    if self.ready and self.low_time >= 1.:
      self.stops.append(self.time)
      self.ready = False
    self.flow_time = self.flow_time+dt if speed > 8. or (trusted and lead.vLead > 9.) else 0.
    if self.flow_time >= 8. or self.missing_time >= 3.:
      self.stops.clear()
    target = float(len(self.stops) >= 2 and trusted and speed < 10. and lead.vLead < 10.)
    # Two-second entry, four-second release. Only trusted leads affect following distance.
    self.strength += max(-dt/4., min(dt/2., target-self.strength))
    weight = self.strength * max(0., min(1., (10.-speed)/2.)) if trusted else 0.
    extra_follow = .25 * weight * max(0., min(1., speed/2.))
    speed_weight = max(0., min(1., speed/8.))
    accel_cap = (.5 + .25*speed_weight) if highway else (.75 + .35*speed_weight)
    self.requested_accel_limit = min(normal_accel, normal_accel + weight*(accel_cap-normal_accel))
    applied_limit = self.requested_accel_limit
    release_rate = ACCEL_LIMIT_RELEASE_RATE
    restart_limit = min(normal_accel, HIGHWAY_RESTART_ACCEL_LIMIT)
    if highway and restart_opening and trusted and weight > 0. and restart_limit > applied_limit:
      # Relax just the queue cap while the confirmed stopped lead pulls away.
      # The ordinary acceleration ceiling and the queue following time still apply.
      applied_limit = restart_limit
      release_rate = HIGHWAY_RESTART_RELEASE_RATE
    if normal_accel > 0.:
      # KYD: Release an active cap gradually even when the lead or highway flag disappears.
      if self._applied_accel_limit is not None:
        applied_limit = min(applied_limit, self._applied_accel_limit + release_rate*dt)
      self._applied_accel_limit = applied_limit if applied_limit < normal_accel else None
    return t_follow + extra_follow, applied_limit
