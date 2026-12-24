"""Short-lived SPAS2 requests for the opt-in TBT driving experiment."""
import math
from uuid import uuid4

from opendbc.car.hyundai.blinker_test import CANCEL, TBT_REQUEST, TBT_MAX_SECONDS, TBT_WAIT_MAX_SECONDS, moving_speed_ok, read_json, write_json

TURN_START_DISTANCE = 70.0
TURN_MAX_START_DISTANCE = 90.0
TURN_FALLBACK_START_DISTANCE = TURN_START_DISTANCE
TURN_APPROACH_SECONDS = 4.0
LEFT_APPROACH_SECONDS = 7.5
RIGHT_SLOW_APPROACH_SECONDS = 6.0
RIGHT_SLOW_DISTANCE = 40.0
LEFT_WAIT_EXTRA_DISTANCE = 10.0
FOLLOWING_TURN_APPROACH_SECONDS = 7.5
TURN_FINISH_SECONDS = 5.0
TURN_ENTRY_DEG = 30.
FULL_TURN_DEG = 60.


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
    self.centered_since = None
    self.last_center_sample = None
    self.cancelled = False

  def stop(self, now):
    if self.request_id is not None:
      write_json(self.request, {"id": self.request_id, "action": "off", "start": now,
                                "expires": now, "deadline": now})
      self.request_id = None
      self.stationary_wait = False
      self.peak_turn_angle = 0.
      self.finish_until = None
      self.centered_since = None
      self.last_center_sample = None

  def update(self, now, code, distance, age, cs, enabled, *, next_road_width=0, lane_width=0., lane_count=0, car_sample_time=None):
    valid_turn = (code in (12, 13, 16, 19) and math.isfinite(distance) and 0 <= age <= 2.)
    direction = "left" if code in (12, 16) else "right"
    if valid_turn:
      next_turn = (self.following_turn_pending or direction != self.turn_direction or
                   (self.previous_distance is not None and
                    (distance - self.previous_distance >= 45 or
                     (self.previous_distance <= 15 and distance >= 45))))
      # Navigation can advance at the turn point while the car is still turning.
      passed_turn_point = distance < -5 or (next_turn and distance >= 45.)
      if (self.finish_until is None and self.request_id is not None and self.peak_turn_angle >= TURN_ENTRY_DEG and
          self.previous_distance is not None and -5. <= self.previous_distance <= 12. and passed_turn_point):
        self.finish_until = now + TURN_FINISH_SECONDS
      if self.finish_until is not None and now < self.finish_until:
        # Keep the next maneuver queued while the current one finishes.
        self.following_turn_pending = self.following_turn_pending or next_turn
        direction, distance = self.turn_direction, 0.
      else:
        if self.finish_until is not None:
          self.stop(now)
          self.cancelled = True
        if next_turn:
          self.close_following_turn = (
            direction == self.turn_direction and self.last_request_id is not None and
            self.previous_distance is not None and -5. <= self.previous_distance <= 12. and
            0. <= distance <= TURN_MAX_START_DISTANCE)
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

    if (not enabled or not valid_turn or cs is None or self.cancelled or
        not (cs.canValid and cs.blinkerStalkSupported and cs.blinkerStalkValid) or
        str(cs.gearShifter) != "drive"):
      self.stop(now)
      return

    moving_threshold = TURN_FALLBACK_START_DISTANCE
    if math.isfinite(lane_width) and 2. <= lane_width <= 5.:
      width_fraction = min(1., max(0., (lane_width - 2.8) / (3.5 - 2.8)))
      moving_threshold = TURN_START_DISTANCE + width_fraction * (TURN_MAX_START_DISTANCE - TURN_START_DISTANCE)
    speed = cs.vEgo
    waiting = cs.standstill and abs(speed) < .05 and not cs.gasPressed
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
    self.stationary_wait = self.stationary_wait or waiting

    stopped_threshold = 40. + min(20., max(0., 4. * (next_road_width - 5.)))
    # Avoid a fixed minimum distance while crawling: the moving lease is only ten seconds.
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
    if self.request_id is None:
      if not 0 <= distance <= threshold or cs.leftBlinker or cs.rightBlinker:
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
      # KYD: after a pronounced turn, confirm wheel return on two distinct 10 Hz samples.
      # Keep the narrower, longer confirmation for shallow bends and approach corrections.
      full_turn = self.peak_turn_angle >= FULL_TURN_DEG
      center_limit, hold = (15., .09) if full_turn else (8., .4)
      if self.peak_turn_angle >= TURN_ENTRY_DEG and distance <= 8. and abs(angle) <= center_limit:
        sample = now if car_sample_time is None else car_sample_time
        if self.last_center_sample is None or not 0 <= sample - self.last_center_sample <= .25:
          self.centered_since = sample
        self.last_center_sample = sample
        if sample - self.centered_since >= hold:
          self.cancelled = True
          self.stop(now)
          return
      else:
        self.last_center_sample = None
    else:
      self.last_center_sample = None

    deadline = self.start + (TBT_WAIT_MAX_SECONDS if self.stationary_wait else TBT_MAX_SECONDS)
    if now >= deadline:
      self.cancelled = True
      self.stop(now)
      return
    write_json(self.request, {"id": self.request_id, "voice_id": self.turn_id,
                              "action": direction, "stationary": waiting,
                              "start": self.start, "expires": min(now + .35, deadline),
                              "deadline": deadline})
