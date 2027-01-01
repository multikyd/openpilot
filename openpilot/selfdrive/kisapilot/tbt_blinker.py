"""Short-lived SPAS2 requests for the opt-in TBT driving experiment."""
import math
from uuid import uuid4

from opendbc.car.hyundai.blinker_test import (CANCEL, TBT_REQUEST, TBT_MAX_SECONDS, TBT_STALK_GRACE_SECONDS,
                                               TBT_WAIT_MAX_SECONDS, moving_speed_ok, read_json, write_json)

TURN_START_DISTANCE = 70.0
TURN_MAX_START_DISTANCE = 90.0
TURN_FALLBACK_START_DISTANCE = TURN_START_DISTANCE
TURN_APPROACH_SECONDS = 4.0
LEFT_APPROACH_SECONDS = 7.5
LEFT_SLOW_DISTANCE = 50.0
LEFT_SLOW_SECONDS = 12.0
RIGHT_SLOW_APPROACH_SECONDS = 9.0
RIGHT_SLOW_DISTANCE = 40.0
LEFT_WAIT_EXTRA_DISTANCE = 10.0
FOLLOWING_TURN_APPROACH_SECONDS = 7.5
TURN_FINISH_SECONDS = 5.0
SLOW_TURN_SPEED = 30. / 3.6
SLOW_TURN_FINISH_SECONDS = 8.0
HANDOFF_ENTRY_SECONDS = 2.0
CRAWL_TURN_DISTANCE = 25.
CRAWL_TURN_DEG = 40.
TURN_ENTRY_DEG = 30.
CENTER_DEG = 8.
CENTER_HOLD_SECONDS = .6


def lane_advance(lane_count, direction, speed, waiting):
  # KYD: lane count is only a proxy for junction size. Saturate at five lanes.
  if type(lane_count) is not int or not 3 <= lane_count <= 12:
    return 0.
  extra = min(lane_count - 2, 3)
  metres = 4. if direction == 'left' else 3.
  if waiting:
    return extra * metres
  # Keep at least 1.5 seconds of the moving request for turn entry at constant speed.
  seconds = 1. / 3. if direction == 'left' else .5
  return extra * min(metres, abs(speed) * seconds)


class TbtBlinker:
  def __init__(self, request=TBT_REQUEST, cancel=CANCEL):
    self.request, self.cancel = request, cancel
    self.turn_direction = None
    self.turn_id = None
    self.previous_distance = None
    self.following_turn_pending = False
    self.close_following_turn = False
    self.request_id = None
    self.last_request_id = None
    self.start = 0.
    self.request_distance_limit = 0.
    self.stationary_wait = False
    self.peak_turn_angle = 0.
    self.finish_until = None
    self.finish_paused_at = None
    self.stalk_missing_since = None
    self.centered_since = None
    self.last_center_sample = None
    self.cancelled = False

    self.fix_stamp = self.fix_ready_at = None

  def position_ready(self, now, sm, service, instruction_time):
    # KYD: cached route coordinates and simulated phone positions are not a GPS fix.
    gps = sm[service]
    stamp = sm.logMonoTime[service] * 1e-9
    if not (sm.valid[service] and sm.alive[service] and gps.hasFix and
            0. < gps.horizontalAccuracy <= 15. and 0. <= now-stamp <= 1. and
            -90. <= gps.latitude <= 90. and -180. <= gps.longitude <= 180. and
            (gps.latitude or gps.longitude)):
      self.fix_stamp = self.fix_ready_at = None
      return False
    if self.fix_stamp is None or not 0. <= stamp-self.fix_stamp <= 1.:
      self.fix_ready_at = None
    elif stamp > self.fix_stamp and self.fix_ready_at is None:
      self.fix_ready_at = stamp
    self.fix_stamp = stamp
    return self.fix_ready_at is not None and instruction_time >= self.fix_ready_at

  def stop(self, now):
    if self.request_id is not None:
      write_json(self.request, {"id": self.request_id, "action": "off", "start": now,
                                "expires": now, "deadline": now})
      self.request_id = None
      self.stationary_wait = False
      self.peak_turn_angle = 0.
      self.finish_until = None
      self.finish_paused_at = None
      self.stalk_missing_since = None
      self.centered_since = None
      self.last_center_sample = None

  def update(self, now, code, distance, age, cs, enabled, *, position_ready=True, next_road_width=0, lane_width=0., lane_count=0, car_sample_time=None):
    # KYD: keep an existing maneuver through brief dropouts, but never start a new one.
    if not position_ready and self.request_id is None:
      return
    waiting = cs is not None and cs.standstill and abs(cs.vEgo) < .05 and not cs.gasPressed
    # A fresh -1 explicitly ends guidance. It cannot initiate a request.
    fresh = math.isfinite(distance) and 0 <= age <= 2. and code is not None
    valid_turn = fresh and code in (12, 13, 16, 19)
    direction = "left" if code in (12, 16) else "right"
    previous = self.previous_distance
    near = previous is not None and -5. <= previous <= 12.
    next_turn = valid_turn and (direction != self.turn_direction or
                                (previous is not None and (distance - previous >= 45. or
                                 (previous <= 15. and distance >= 45.))))

    # The first steering sample confirming entry can coincide with the TBT handoff.
    # Only an existing request near its original turn may outlive that instruction.
    if fresh and self.request_id is not None and near and cs is not None:
      angle = cs.steeringAngleDeg if self.turn_direction == "left" else -cs.steeringAngleDeg
      slow = abs(cs.vEgo) <= SLOW_TURN_SPEED
      if self.finish_until is None:
        if moving_speed_ok(cs) and math.isfinite(angle):
          self.peak_turn_angle = max(self.peak_turn_angle, angle)
        if self.peak_turn_angle >= TURN_ENTRY_DEG:
          # A nearby second turn in the same direction can be less than 45 m away.
          next_turn |= valid_turn and distance > 12. and distance - previous >= 12.
          if not valid_turn or next_turn or distance < -5.:
            self.finish_until = now + (SLOW_TURN_FINISH_SECONDS if slow else TURN_FINISH_SECONDS)
        elif (code in (-1, 0) or (valid_turn and not next_turn and distance < -5.) or
              (next_turn and distance > TURN_MAX_START_DISTANCE)):
          # Guidance can advance just before steering starts. Wait once, only
          # near the old junction, and require entry in the original direction.
          self.finish_until = now + HANDOFF_ENTRY_SECONDS
      if self.finish_until is not None and self.peak_turn_angle < TURN_ENTRY_DEG:
        conflict = next_turn and distance <= TURN_MAX_START_DISTANCE
        if (conflict or now >= self.finish_until or not position_ready or not slow or
            not moving_speed_ok(cs) or not math.isfinite(angle) or angle < -CENTER_DEG):
          self.stop(now)
          self.cancelled = True
          return
        if angle >= TURN_ENTRY_DEG:
          self.peak_turn_angle = angle
          self.finish_until = now + SLOW_TURN_FINISH_SECONDS

    if self.finish_until is not None:
      # Count only time spent moving after the navigation handoff. Pausing the
      # finish timer must never move the absolute deadline or refresh stale input.
      if self.finish_paused_at is not None:
        self.finish_until += max(0., now - self.finish_paused_at)
      self.finish_paused_at = now if waiting else None
      if now >= self.finish_until or not fresh:
        self.stop(now)
        self.cancelled = True
        return
      self.following_turn_pending |= next_turn
      direction, distance = self.turn_direction, 0.
    elif valid_turn:
      if next_turn or self.following_turn_pending:
        self.close_following_turn = (direction == self.turn_direction and self.last_request_id is not None and
                                     near and 0. <= distance <= TURN_MAX_START_DISTANCE)
        self.following_turn_pending = False
        self.stop(now)
        self.turn_direction = direction
        self.turn_id = uuid4().hex
        self.last_request_id = None
        self.cancelled = False
      self.previous_distance = distance
      if distance < -5:
        self.cancelled = True

    if self.last_request_id is not None and read_json(self.cancel).get("id") == self.last_request_id:
      self.cancelled = True

    if (not enabled or (not valid_turn and self.finish_until is None) or cs is None or self.cancelled or
        not (cs.canValid and cs.blinkerStalkSupported) or
        str(cs.gearShifter) != "drive"):
      self.stop(now)
      return

    moving_threshold = TURN_FALLBACK_START_DISTANCE
    if math.isfinite(lane_width) and 2. <= lane_width <= 5.:
      width_fraction = min(1., max(0., (lane_width - 2.8) / (3.5 - 2.8)))
      moving_threshold = TURN_START_DISTANCE + width_fraction * (TURN_MAX_START_DISTANCE - TURN_START_DISTANCE)
    speed = cs.vEgo
    # KYD: keep close consecutive turns on their own original timing.
    advance = 0. if self.close_following_turn else lane_advance(lane_count, direction, speed, waiting)
    moving_threshold = min(TURN_MAX_START_DISTANCE, moving_threshold + advance)
    if cs.leftBlinkerStalk or cs.rightBlinkerStalk or (cs.leftBlinker and cs.rightBlinker):
      if self.request_id is not None or 0 <= distance <= moving_threshold:
        self.cancelled = True
      self.stop(now)
      return

    moving = moving_speed_ok(cs)
    if not math.isfinite(speed) or not (waiting or moving):
      self.stop(now)
      return

    # Preserve the ID through a short stalk gap without renewing its lease.
    if self.stalk_missing_since is not None and not 0. <= now - self.stalk_missing_since <= TBT_STALK_GRACE_SECONDS:
      self.cancelled = True
      self.stop(now)
      return
    if not cs.blinkerStalkValid:
      self.last_center_sample = None
      if self.request_id is not None and self.peak_turn_angle >= TURN_ENTRY_DEG:
        if self.stalk_missing_since is None:
          self.stalk_missing_since = now
      else:
        self.stop(now)
      return
    self.stalk_missing_since = None

    stopped_threshold = 40. + min(20., max(0., 4. * (next_road_width - 5.)))
    # Keep three seconds of the moving lease for low-speed left turn entry.
    if waiting:
      threshold = stopped_threshold + advance + (LEFT_WAIT_EXTRA_DISTANCE if direction == "left" else 0.)
    else:
      if self.close_following_turn:
        approach = abs(speed) * FOLLOWING_TURN_APPROACH_SECONDS
      elif direction == "left":
        approach = abs(speed) * LEFT_APPROACH_SECONDS
      else:
        # Extend slow right approaches without advancing the existing high-speed trigger.
        approach = max(abs(speed) * TURN_APPROACH_SECONDS, min(RIGHT_SLOW_DISTANCE, abs(speed) * RIGHT_SLOW_APPROACH_SECONDS))
      threshold = min(moving_threshold, approach + advance)
      if direction == "left" and not self.close_following_turn:
        # Do not stack extra lanes onto the low-speed allowance.
        threshold = max(threshold, min(LEFT_SLOW_DISTANCE, abs(speed) * LEFT_SLOW_SECONDS))
      # At walking speed ETA alone may never reach the junction. Require
      # substantial matching steering before allowing the crawl window.
      if not self.close_following_turn and .5 <= speed <= 8. / 3.6:
        angle = cs.steeringAngleDeg if direction == "left" else -cs.steeringAngleDeg
        if math.isfinite(angle) and angle >= CRAWL_TURN_DEG:
          threshold = max(threshold, CRAWL_TURN_DISTANCE)
    if self.request_id is None:
      if not position_ready or not 0 <= distance <= threshold + 1e-6 or cs.leftBlinker or cs.rightBlinker:
        return
      self.request_id = self.last_request_id = uuid4().hex
      self.start = now
      # Keep the initial window when lane lines fade near the junction.
      self.request_distance_limit = moving_threshold + 3.
    elif distance > self.request_distance_limit:
      self.stop(now)
      return

    angle = cs.steeringAngleDeg
    if self.finish_until is not None and not math.isfinite(angle):
      self.cancelled = True
      self.stop(now)
      return
    # Only recognize a turn near the navigation point and while moving.
    if moving and math.isfinite(angle):
      direction_angle = angle if direction == "left" else -angle
      if distance <= 12.:
        self.peak_turn_angle = max(self.peak_turn_angle, direction_angle)
      # Brief steering corrections mid-turn must not count as a completed return.
      if self.peak_turn_angle >= TURN_ENTRY_DEG and distance <= 8. and abs(angle) <= CENTER_DEG:
        sample = now if car_sample_time is None else car_sample_time
        if self.last_center_sample is None or not 0 <= sample - self.last_center_sample <= .25:
          self.centered_since = sample
        self.last_center_sample = sample
        if sample - self.centered_since >= CENTER_HOLD_SECONDS - 1e-9:
          self.cancelled = True
          self.stop(now)
          return
      else:
        self.last_center_sample = None
    else:
      self.last_center_sample = None

    # Only a stop during this live request qualifies for the waiting deadline.
    if now < self.start + TBT_MAX_SECONDS:
      self.stationary_wait |= waiting
    deadline = self.start + (TBT_WAIT_MAX_SECONDS if self.stationary_wait else TBT_MAX_SECONDS)
    if now >= deadline:
      self.cancelled = True
      self.stop(now)
      return
    write_json(self.request, {"id": self.request_id, "voice_id": self.turn_id,
                              "action": direction, "stationary": waiting,
                              "turn_entered": self.peak_turn_angle >= TURN_ENTRY_DEG,
                              "start": self.start, "expires": min(now + .35, deadline),
                              "deadline": deadline})
