"""Short-lived SPAS2 requests for app tests and TBT."""
import json
import math
import os
import random
from pathlib import Path

SAFETY_FLAG = 1024
TBT_SAFETY_FLAG = 2048  # Panda ABI: shared moving/stalk checks, not permission for navigation.
MOVING_ROAD_SAFETY_FLAG = 4096
TBT_REQUEST = Path("/dev/shm/kisa_tbt_blinker_request.json")
TBT_MAX_KPH = 50.0
TBT_MAX_SECONDS = 15.0
TBT_STALK_GRACE_SECONDS = .15
TBT_WAIT_MAX_SECONDS = 120.0
REQUEST = Path("/dev/shm/kisa_blinker_request.json")
OVERTAKE_TEST_REQUEST = Path("/dev/shm/kisa_overtake_signal_test.json")
STATUS = Path("/dev/shm/kisa_blinker_status.json")
CANCEL = Path("/dev/shm/kisa_blinker_cancel.json")
LEASE_SECONDS = 0.65
MAX_SECONDS = 10.0
OVERTAKE_FLASH_LIMIT = 10
LAMP_CONFIRM_SECONDS = 1.0
LAMP_PHASE_MS = 400
LAMP_TOLERANCE_MS = 60
LAMP_PAUSE_RANGE = (.15, .25)


# KYD: mirror the Panda directional burst interval. Neutral release is always allowed.
SPAS_MIN_DIRECTION_NS = 15_000_000
SPAS_RX_TIMEOUT_NS = 60_000_000


class LampCadence:
  def __init__(self):
    self.reset()

  def reset(self):
    self.started = self.last_rise = self.last_fall = self.retry_at = None
    self.on = False
    self.outliers = 0

  def pause(self, now, on):
    if self.retry_at is not None:
      if now < self.retry_at:
        return True
      self.reset()
    if self.started is None:
      self.started = now
      # An already illuminated lamp has an unknown start time.
      self.on = on
    if on and not self.on:
      if self.last_rise is not None and self.last_fall is not None:
        # Count each completed cycle once, even if both halves are out of range.
        lit_ms = round((self.last_fall - self.last_rise) * 1000)
        dark_ms = round((now - self.last_fall) * 1000)
        cycle_ms = round((now - self.last_rise) * 1000)
        regular = (abs(lit_ms - LAMP_PHASE_MS) <= LAMP_TOLERANCE_MS and
                   abs(dark_ms - LAMP_PHASE_MS) <= LAMP_TOLERANCE_MS and
                   abs(cycle_ms - 2 * LAMP_PHASE_MS) <= LAMP_TOLERANCE_MS)
        self.outliers = 0 if regular else self.outliers + 1
      self.last_rise = now
      self.last_fall = None
    elif not on and self.on:
      self.last_fall = now
    self.on = on
    reference = self.last_rise if self.last_rise is not None else self.started
    if self.last_rise is None and self.last_fall is not None:
      reference = self.last_fall
    if not on and (self.outliers >= 2 or now - reference >= LAMP_CONFIRM_SECONDS):
      self.retry_at = now + random.uniform(*LAMP_PAUSE_RANGE)
      return True
    return False


def write_json(path, value):
  path = Path(path)
  temporary = path.with_name(path.name + ".tmp")
  temporary.write_text(json.dumps(value, allow_nan=False))
  os.replace(temporary, path)


def read_json(path):
  try:
    path = Path(path)
    if path.stat().st_size >= 8192:
      return {}
    value = json.loads(path.read_text())
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError, UnicodeError):
    return {}


def overtake_signal_enabled(params):
  return params.get_bool("AutomaticOvertakeEnabled") and params.get_bool("MovingBlinkerRoadTest")


def moving_signal_requested(params, *, stalk_present, overtake_supported):
  return stalk_present and (params.get_bool("NavTurnSignalExperiment") or
                            (overtake_supported and overtake_signal_enabled(params)))


def select_signal(params, now, stationary, current, app, passing, navigation):
  # Finish neutral release before switching owners. Disabled requests cannot claim priority.
  if current.clear_frames:
    sender = current
  elif app.has_request(now) and (stationary or params.get_bool("NavTurnSignalExperiment")):
    sender = app
  elif passing is not None and passing.has_request(now) and overtake_signal_enabled(params):
    sender = passing
  else:
    sender = navigation if navigation is not None else app

  if sender is passing:
    enabled = overtake_signal_enabled(params)
  elif sender is navigation or not stationary:
    enabled = params.get_bool("NavTurnSignalExperiment")
  else:
    enabled = True
  return sender, enabled


def moving_speed_ok(cs):
  return not cs.standstill and abs(cs.vEgo) <= TBT_MAX_KPH / 3.6


def conditions(cs, *, allow_moving=False, moving_road_test=False):
  if allow_moving and not cs.standstill:
    # Keep the non-navigation button at its previous Panda limit unless road testing is enabled.
    if not math.isfinite(cs.vEgo) or (not moving_road_test and abs(cs.vEgo) > 40 / 3.6):
      return "speed"
    checks = {"can_valid": cs.canValid, "gear": str(cs.gearShifter) == "drive",
              "doors_closed": not cs.doorOpen,
              "stalk_unavailable": cs.blinkerStalkSupported and cs.blinkerStalkValid,
              "driver_stalk": not (cs.leftBlinkerStalk or cs.rightBlinkerStalk)}
    return next((key for key, value in checks.items() if not value), "ok")
  checks = {"can_valid": bool(cs.canValid), "gear": str(cs.gearShifter) in ("park", "drive"),
            "doors_closed": not cs.doorOpen}
  return next((key for key, value in checks.items() if not value), "ok")


def active_status(now, status=STATUS, cancel=CANCEL):
  value = read_json(status)
  stamp = value.get("time")
  identity = value.get("id")
  if (type(stamp) not in (int, float) or not 0 <= now - stamp <= .25 or
      not isinstance(identity, str) or not identity or value.get("reason") != "ok" or
      read_json(cancel).get("id") == identity):
    return {}
  return value


def cancel_active(now):
  status = active_status(now)
  if not status:
    return False
  try:
    write_json(CANCEL, {"id": status["id"]})
    return True
  except OSError:
    return False


class BlinkerTestSender:
  def __init__(self, request=REQUEST, status=STATUS, cancel=CANCEL, *, tbt=False, allow_moving=False, moving_road_test=False):
    self.tbt = tbt
    self.allow_moving = allow_moving
    self.moving_road_test = moving_road_test
    self.max_seconds = TBT_WAIT_MAX_SECONDS if tbt else MAX_SECONDS
    self.request_path, self.status_path, self.cancel_path = request, status, cancel
    self.cadence = LampCadence()
    self.lamp_was_off = False
    self.confirmed = False
    self.stalk_missing_since = None
    self.blocked_id = None
    self.active_id = None
    self.active_action = None
    self.clear_frames = 0
    self.flashes = 0
    self.flash_on = False
    self.sent = 0
    self.reason = "idle"
    self.last_status = -1.0

  def has_request(self, now):
    request = read_json(self.request_path)
    expires = request.get("expires")
    return (request.get("action") in ("left", "right") and
            type(expires) in (int, float) and 0 < expires - now <= LEASE_SECONDS + .05)

  def update(self, now, cs, cc, supported, stock_spas_active=False, *,
             source_enabled=True, overtake_lamp=None, lamp_fresh=True, raw_lamps=None, counter_ready=True):
    """Called at 50Hz. Return 0/3/4 to pack, or None for no test message."""
    req = read_json(self.request_path)
    identity = req.get("id")
    awaiting_stop_update = False
    if self.tbt:
      waiting = cs.standstill and abs(cs.vEgo) < .05 and not cs.gasPressed
      # The 50 Hz sender can see standstill before the 10 Hz navigation request.
      # Never send on a mismatch. Keep an active request only until its existing lease expires.
      awaiting_stop_update = (waiting and req.get("stationary") is False and
                              self.active_id is not None and identity == self.active_id and
                              req.get("action") == self.active_action)
      waiting = waiting and (req.get("stationary") is True or awaiting_stop_update)
      moving = moving_speed_ok(cs)
      permitted = (cs.canValid and cs.blinkerStalkSupported and
                   str(cs.gearShifter) == "drive" and not cs.doorOpen and not cs.seatbeltUnlatched and
                   math.isfinite(cs.vEgo) and (waiting or moving))
      reason = "ok" if permitted else "tbt_vehicle_guard"
    else:
      reason = conditions(cs, allow_moving=self.allow_moving, moving_road_test=self.moving_road_test)
    action = req.get("action")
    if not supported:
      reason = "unsupported_car_or_bus"
    elif stock_spas_active:
      reason = "stock_spas_active_or_unknown"
    elif not isinstance(identity, str) or not identity or len(identity) > 100:
      reason = "no_request"
    elif not source_enabled:
      reason = "source_disabled"
    elif identity == self.blocked_id or read_json(self.cancel_path).get("id") == identity:
      reason = (self.reason if identity == self.blocked_id and self.reason in ("flashes_complete", "lamp_feedback_stale")
                else "request_cancelled")
    else:
      try:
        start, expires, deadline = (float(req[k]) for k in ("start", "expires", "deadline"))
        if not all(math.isfinite(x) for x in (start, expires, deadline)):
          reason = "invalid_time"
        elif not (0 <= now - start < self.max_seconds and now < expires <= now + LEASE_SECONDS + .05 and
                  now < deadline <= start + self.max_seconds and expires <= deadline):
          reason = "expired"
        elif action not in ("left", "right"):
          reason = "stopped"
      except (ValueError, TypeError, KeyError):
        reason = "invalid_request"
    if reason == "ok" and ((action == "left" and cs.rightBlinker) or
                           (action == "right" and cs.leftBlinker)):
      reason = "opposite_blinker_or_hazards"
    if reason == "ok" and (getattr(cs, "leftBlinkerStalk", False) or getattr(cs, "rightBlinkerStalk", False)):
      reason = "driver_stalk"
    same_action = self.active_id == identity and self.active_action == action
    if self.tbt and reason == "ok" and (not cs.blinkerStalkValid or self.stalk_missing_since is not None):
      # Preserve only an already transmitted turn. Check the gap on recovery
      # too, even if no sender tick fell exactly at the timeout.
      if not (same_action and self.sent > 0 and req.get("turn_entered") is True):
        reason = "tbt_vehicle_guard"
      elif self.stalk_missing_since is not None and not 0. <= now - self.stalk_missing_since <= TBT_STALK_GRACE_SECONDS:
        reason = "tbt_vehicle_guard"
      elif not cs.blinkerStalkValid:
        if self.stalk_missing_since is None:
          self.stalk_missing_since = now
        return None  # Never transmit a direction on a missing stalk sample.
    self.stalk_missing_since = None
    if reason == "ok" and awaiting_stop_update:
      return None
    lamp_on = bool(cs.leftBlinker if action == "left" else cs.rightBlinker)
    # Count complete ON -> OFF pulses only after the first active request.
    if reason == "ok" and overtake_lamp is not None and action == "left":
      if identity != self.active_id or not self.sent:
        self.flash_on = False
        self.flashes = 0
      else:
        if self.flash_on and not overtake_lamp:
          self.flashes += 1
        self.flash_on = overtake_lamp
        if self.flashes >= OVERTAKE_FLASH_LIMIT:
          reason = "flashes_complete"
    result = None
    was_paused = self.cadence.retry_at is not None
    if not same_action:
      self.cadence.reset()
    if reason == "ok" and not self.tbt and not lamp_fresh:
      reason = "lamp_feedback_stale"
    paused = False
    if reason == "ok" and self.active_id == identity:
      # Observe actual lamp edges, not the held UI indication. Keep the original lease and flash count.
      raw_on = raw_lamps[0 if action == "left" else 1] if raw_lamps is not None else lamp_on
      if not self.tbt:
        paused = self.cadence.pause(now, raw_on)
      if same_action and self.sent > 0:
        self.confirmed |= self.lamp_was_off and lamp_on
      if paused:
        self.confirmed = False
    else:
      self.cadence.reset()
    if reason == "ok":
      self.clear_frames = 10
      if not same_action:
        self.lamp_was_off = not lamp_on
        self.confirmed = False
        self.active_action = action
      if self.active_id != identity:
        self.active_id = identity
        self.sent = 0
        result = 0  # explicit neutral first; resets Panda's previous burst after cooldown
      elif not paused and counter_ready:
        result = 3 if action == "left" else 4
        self.sent += 1
    else:
      if identity:
        self.blocked_id = identity  # a renewed lease cannot revive an interrupted press
      self.active_id = None
      if self.clear_frames:
        result = 0
        self.clear_frames -= 1
    changed = self.reason != reason or paused != was_paused
    self.reason = reason
    try:
      if not changed and now - self.last_status < .1:
        return result
      self.last_status = now
      write_json(self.status_path, {"time": now, "id": identity, "reason": reason,
                                   "tbt": self.tbt, "command": result, "requested_frames": self.sent,
                                   "lamp_paused": paused, "lamp_retry_at": self.cadence.retry_at,
                                   "action": action if reason == "ok" else None,
                                   "voice_id": req.get("voice_id", identity) if self.tbt else identity,
                                   "lamp_confirmed": reason == "ok" and self.confirmed,
                                   "left_observed": bool(cs.leftBlinker), "right_observed": bool(cs.rightBlinker)})
    except OSError:
      # Telemetry failure must never crash card or create another request.
      pass
    return result
