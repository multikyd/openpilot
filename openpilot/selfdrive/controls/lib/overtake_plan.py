"""Pure overtake planning state machine. No CAN, steering or speed outputs.

Fresh OEM permissions can supply the surrounding-traffic permission input.
The original vehicle's clearance and the signal path have separate prerequisites.
"""
from dataclasses import dataclass
import math


def overtake_request_distance(speed, lead_speed, follow_time):
  """Nominal request window in metres, independent of the longitudinal braking limits."""
  if not all(map(math.isfinite, (speed, lead_speed, follow_time))) or min(speed, lead_speed) < 0. or not .3 <= follow_time <= 4.:
    return 0.
  closing = max(0., speed - lead_speed)
  # Equal nominal braking (2.5 m/s²), plus six seconds of closing for prediction and lateral motion.
  gap = 2.5 + speed * follow_time
  approach = closing * ((speed + lead_speed) / 5. + 6.)
  return min(180., max(70., gap + approach))


@dataclass(frozen=True)
class OvertakeInput:
  now: float
  enabled: bool = False
  highway: bool = False
  fresh: bool = False
  signal_verified: bool = False
  signal_max_seconds: float = 0.
  rear_tracking_verified: bool = False
  oem_permission_valid: bool = False
  driver_override: bool = False
  route_clear: bool = False
  speed: float = 0.
  set_speed: float = 0.
  lead_id: int = -1
  lead_speed: float = 0.
  lead_distance: float = 0.
  lead_reliable: bool = False
  traffic_eligible: bool = False
  left_ready: bool = False
  right_ready: bool = False
  left_lane_valid: bool = False
  right_lane_valid: bool = False
  left_bsm: bool = True
  right_bsm: bool = True
  left_lamp: bool = False
  right_lamp: bool = False
  change_running: int = 0  # -1 left, +1 right
  change_completed: int = 0  # verified crossing AND settled in the adjacent lane
  rear_track_id: int = -1
  rear_gap: float = 0.
  return_corridor_clear: bool = False
  original_ahead_right: bool = False
  change_finishing: int = 0
  automatic_enabled: bool = False
  owner: int = -1
  lane_state: int = 0
  crossed: bool = False
  follow_time: float = 1.3

  def distance_limit(self, horizon=0.):
    request = overtake_request_distance(self.speed, self.lead_speed, self.follow_time)
    return min(200., request + max(0., self.speed - self.lead_speed) * horizon) if request else 0.

  def slow_lead_within(self, horizon=0.):
    return self.lead_reliable and self.in_approach_window(horizon)

  def in_approach_window(self, horizon):
    return (self.traffic_eligible and self.lead_id >= 0 and
            0. <= self.lead_speed <= self.set_speed-3./3.6 and
            max(15., self.speed) <= self.lead_distance <= self.distance_limit(horizon))


@dataclass(frozen=True)
class OvertakeDecision:
  phase: str
  reason: str
  direction: int = 0
  start_lane_change: bool = False
  original_set_speed: float = 0.
  blocked_by: tuple = ()
  # An intent is never an actuation command, even in offline scenarios.
  actuation_connected: bool = False
  signal_direction: int = 0
  target_speed: float = 0.  # m/s, includes the existing cruise offset
  announce_start: bool = False
  announce_return: bool = False
  pass_advised: bool = False
  recovery_allowed: bool = False


class OvertakePlan:
  SIGNAL_SECONDS = 1.5
  CHANGE_SECONDS = 8.
  PASS_SECONDS = 60.

  def __init__(self):
    self.phase = "idle"
    self.previous = None
    self.since = 0.
    self.cooldown = 0.
    self.slow = self.left_green = self.lamp = self.rear_clear = 0.
    self.target_id = -1
    self.original_speed = 0.
    self.running_seen = False
    self.reason = "waiting"
    self.finishing_seen = False
    self.lane_change_observation = LaneChangeObservation()
    self.restricted_until = -math.inf
    self.pass_advised = False
    self.recovery = PassRecovery()
    self.announce_start = False
    self.announce_return = False

  def restricted_left(self, now, marking, notice):
    # KYD: a brief white reading must not erase a blue boundary or a reserved-lane warning.
    if 30 <= marking < 40 or notice:
      self.restricted_until = now + 6.
    return now < self.restricted_until

  @staticmethod
  def rear_evidence(tracks, target_id=None):
    # A boundary reading cannot prove distance, even alongside a second, valid track.
    result = "rear_missing"
    for car in tracks:
      if not car.present or not car.radar:
        continue
      if not math.isfinite(car.dPath) or not math.isfinite(car.dRel):
        return "rear_invalid"
      if abs(car.dPath) > 5. or car.dRel >= 0.:
        continue
      if car.radarTrackId < 0 or not math.isfinite(car.vLead) or car.vLead < 0.:
        return "rear_invalid"
      if abs(car.dRel + 25.) <= .05:
        return "rear_25m_ambiguous"
      if abs(car.dPath) < 1.8 or not -100. <= car.dRel < -25.:
        return "rear_outside_window"
      if target_id is None or car.radarTrackId == target_id:
        result = "tracked"
      elif result != "tracked":
        result = "rear_id_mismatch"
    return result

  def return_clear(self, speed, tracks):
    # KYD: require positive evidence in the destination lane, including the original vehicle.
    if self.target_id < 0 or not math.isfinite(speed) or speed <= 0.:
      return False
    tracks = tuple(tracks)
    if self.rear_evidence(tracks, self.target_id) != "tracked":
      return False
    identified = False
    for car in tracks:
      if not car.present or not car.radar:
        continue
      if not math.isfinite(car.dPath):
        return False
      if abs(car.dPath) > 5.:
        continue
      if car.radarTrackId < 0 or not math.isfinite(car.dRel) or not math.isfinite(car.vLead) or car.vLead < 0.:
        return False
      # Check the full merge horizon, including a different vehicle closing from behind.
      future = car.dRel + 3. * (car.vLead - speed)
      if car.dRel >= 0.:
        if min(car.dRel, future) < max(15., 1.2 * speed):
          return False
      elif max(car.dRel, future) > -max(15., 1.2 * max(speed, car.vLead)):
        return False
      elif car.radarTrackId == self.target_id and abs(car.dPath) >= 1.8:
        identified = True
    return identified

  def decision(self, reason=None, blocked=()):
    direction = -1 if self.phase in ("signal_left","enter_left") else 1 if self.phase in ("signal_right","return_right") else 0
    return OvertakeDecision(self.phase, reason or self.reason, direction,
                            self.phase in ("enter_left","return_right") and not self.running_seen,
                            self.original_speed, tuple(blocked),
                            signal_direction=0 if self.finishing_seen else direction,
                            recovery_allowed=self.recovery.active and self.phase in ("enter_left", "passing"),
                            target_speed=min(self.original_speed + 10./3.6, 130./3.6) if self.phase == "passing" else self.original_speed,
                            announce_start=self.announce_start, announce_return=self.announce_return, pass_advised=self.pass_advised)

  def transition(self, phase, now, reason):
    if phase not in ("enter_left", "passing"):
      self.recovery.reset()
    self.phase, self.since, self.reason = phase, now, reason
    self.lamp = 0.
    self.running_seen = False
    self.finishing_seen = False

  def cancel(self, now, reason):
    self.transition("cooldown", now, reason)
    self.cooldown = now+30.
    self.slow = self.left_green = self.rear_clear = 0.
    return self.decision()

  def update(self, x, *, confirmed_seconds=None):
    self.announce_start = False
    self.announce_return = False
    finite = all(math.isfinite(v) for v in
                 (x.now,x.speed,x.set_speed,x.lead_speed,x.lead_distance,x.rear_gap,x.signal_max_seconds))
    if not finite:
      return self.cancel(self.previous if self.previous is not None else 0., "invalid_input")
    blockers = []
    for ok, reason in ((x.enabled,"not_engaged"),(x.highway,"not_highway"),
                       (x.fresh,"stale_input"),(not x.driver_override,"driver_override"),
                       (x.route_clear,"route_conflict"),(x.signal_verified and x.signal_max_seconds >= self.SIGNAL_SECONDS + self.CHANGE_SECONDS,
                                                        "signal_path_unverified"),
                       (x.rear_tracking_verified or x.oem_permission_valid,"rear_permission_unavailable"),
                       (70./3.6 <= x.speed <= 130./3.6,"speed_outside_envelope"),
                       (x.speed <= (min(self.original_speed+10./3.6,130./3.6) if self.phase in ("passing", "signal_right", "return_right") else x.set_speed)+5./3.6,
                        "speed_above_setting")):
      if not ok:
        blockers.append(reason)
    if blockers:
      if self.phase not in ("idle","blocked","cooldown"):
        self.cancel(x.now,blockers[0])
      elif self.phase != "cooldown":
        self.transition("blocked",x.now,blockers[0])
      self.previous = x.now
      self.slow = self.left_green = self.rear_clear = 0.
      return self.decision(blockers[0],blockers)
    if self.previous is not None and x.now == self.previous:
      return self.decision()
    dt = x.now-self.previous if self.previous is not None else .05
    self.previous = x.now
    if not .0 < dt <= .2:
      return self.cancel(x.now,"observation_gap")
    if self.phase == "cooldown":
      if x.now < self.cooldown:
        return self.decision()
      self.transition("idle",x.now,"cooldown_complete")
    elif self.phase == "blocked":
      self.transition("idle",x.now,"prerequisites_available")

    # Another lane change breaks the assumption that the original lane is one lane right.
    if self.phase in ("passing", "signal_right") and (x.lane_state != 0 or x.change_running or x.change_completed):
      return self.cancel(x.now, "original_lane_unverified")
    self.recovery.update(x, self.phase, self.target_id, self.pass_advised)
    left_ok = x.left_ready and x.left_lane_valid and not x.left_bsm
    right_ok = x.right_ready and x.right_lane_valid and not x.right_bsm
    self.left_green = self.left_green+dt if left_ok else 0.
    passed = (x.return_corridor_clear and self.target_id >= 0 and not x.original_ahead_right and
              x.rear_track_id == self.target_id and 25.05 < x.rear_gap <= 100. and x.rear_gap >= 1.2*x.speed)
    # KYD: count simultaneous permission and clearance, including after a dropout.
    self.rear_clear = self.rear_clear+dt if passed and right_ok else 0.

    if self.phase == "idle":
      # The live planner shares the countdown clock. Standalone replays supply only observations.
      if confirmed_seconds is None:
        confirmed_seconds = self.slow + dt if x.lead_id == self.target_id else 0.
      self.target_id = x.lead_id
      self.slow = confirmed_seconds if x.slow_lead_within() else 0.
      if self.slow >= 3. and self.left_green >= 1.:
        self.original_speed = x.set_speed
        self.transition("signal_left",x.now,"left_permitted")
        self.announce_start = True
    elif self.phase in ("signal_left","signal_right"):
      left = self.phase == "signal_left"
      ok = left_ok and x.traffic_eligible if left else right_ok and passed
      if not ok:
        return self.cancel(x.now,"permission_lost_before_change")
      lamp = x.left_lamp and not x.right_lamp if left else x.right_lamp and not x.left_lamp
      self.lamp = self.lamp+dt if lamp else 0.
      if x.now-self.since >= self.CHANGE_SECONDS:
        return self.cancel(x.now,"signal_confirmation_timeout")
      if x.now-self.since >= self.SIGNAL_SECONDS and self.lamp >= .3:
        self.transition("enter_left" if left else "return_right",x.now,"lamp_confirmed")
    elif self.phase in ("enter_left","return_right"):
      side = -1 if self.phase == "enter_left" else 1
      self.running_seen |= x.change_running == side
      self.finishing_seen |= self.running_seen and x.change_finishing == side
      if x.change_running not in (0,side):
        return self.cancel(x.now,"unexpected_change_direction")
      if (x.left_bsm if side < 0 else x.right_bsm):
        return self.cancel(x.now,"side_hazard_during_change")
      if side == 1 and not self.running_seen and (not x.right_lamp or x.left_lamp):
        return self.cancel(x.now, "return_lamp_lost")
      if not self.running_seen and not (left_ok and x.traffic_eligible if side < 0 else right_ok and passed):
        return self.cancel(x.now,"permission_lost_before_change")
      # OEM green may disappear as soon as its change status becomes active.
      # That alone never requests a reverse maneuver.
      if self.running_seen and x.change_completed == side:
        if side < 0:
          self.rear_clear = 0.
          self.transition("passing",x.now,"left_change_completed")
        else:
          return self.cancel(x.now,"return_completed")
      elif x.now-self.since >= self.CHANGE_SECONDS:
        return self.cancel(x.now,"change_completion_unverified")
    elif self.phase == "passing":
      if x.now-self.since >= self.PASS_SECONDS:
        return self.cancel(x.now,"pass_completion_unverified")
      if x.now-self.since >= 4. and self.rear_clear >= 2.:
        self.transition("signal_right",x.now,"original_vehicle_cleared")
        self.announce_return = True
    return self.decision()


class LaneChangeObservation:
  """Confirm the running direction, observed crossing and return to lane keeping."""
  def __init__(self):
    self.previous = None
    self.direction = 0
    self.crossed = self.finishing = False

  def update(self, now, state, direction, crossed, fresh):
    if not fresh or not math.isfinite(now):
      self.__init__()
      return 0, 0, 0
    if self.previous is not None and now == self.previous:
      return 0, 0, 0
    if self.previous is not None and not 0. < now - self.previous <= .2:
      self.__init__()
    self.previous = now
    side = -1 if direction == 1 else 1 if direction == 2 else 0
    if state in (2, 3, 4) and side:
      if self.direction != side:
        self.direction = side
        self.crossed = self.finishing = False
      self.crossed |= crossed
      self.finishing |= state == 3 and self.crossed
      return side, side if self.finishing else 0, 0
    completed = self.direction if state == 0 and self.finishing else 0
    self.direction = 0
    self.crossed = self.finishing = False
    return 0, 0, completed


def observe_original_vehicle(target_id, vehicles):
  """Follow the saved radar identity; disappearance never proves a completed pass."""
  ahead = False
  rear = None
  for vehicle in vehicles:
    if (target_id >= 0 and vehicle.present and vehicle.radar and
        vehicle.radarTrackId == target_id and math.isfinite(vehicle.dRel)):
      ahead |= vehicle.dRel >= 0.
      # If duplicate observations disagree, retain the smaller rear clearance.
      if vehicle.dRel < 0. and (rear is None or vehicle.dRel > rear.dRel):
        rear = vehicle
  return ahead, rear


class PassRecovery:
  """Track a single automated left maneuver without changing the cruise target."""
  WINDOW = 4.

  def __init__(self):
    self.reset()

  def reset(self):
    self.armed = self.started = self.active = False
    self.deadline = None

  def update(self, x, phase, target, advised):
    if (not x.automatic_enabled or phase not in ("signal_left", "enter_left", "passing") or
        x.right_lamp or x.left_bsm or target < 0):
      self.reset()
      return
    if x.lane_state == 0:
      # The model clears the signal owner on the first lane-keeping frame.
      if not self.active or (phase != "passing" and x.change_completed != -1):
        self.reset()
        return
    elif x.owner != target or phase == "passing":
      self.reset()
      return
    elif x.lane_state == 1:  # preLaneChange
      self.reset()
      self.armed = advised and x.lead_id == target
      return
    elif not self.armed or x.change_running != -1:
      self.reset()
      return
    elif x.lane_state == 2:  # Starting
      self.started = True
      self.active = False
      return
    elif not self.started or x.lane_state not in (4, 3) or not x.crossed or phase != "enter_left":
      self.active = False
      return
    if self.deadline is None:
      self.deadline = x.now + self.WINDOW
    self.active = x.now < self.deadline


class OvertakeAcceleration:
  """Raise only the cruise acceleration ceiling of a connected passing maneuver."""
  def __init__(self):
    self.extra = 0.

  def update(self, normal_max, dt, active):
    if not active or not all(math.isfinite(v) for v in (normal_max, dt)) or not 0. < dt <= .2:
      self.extra = 0.
      return normal_max
    # At most 0.15 m/s^3 increase in the extra allowance; stronger existing
    # settings remain unchanged. Curve, lead and actuator caps still run later.
    self.extra = min(max(0., 1.0-normal_max), self.extra + .15*dt)
    return normal_max + self.extra
