import math
import time
from typing import TYPE_CHECKING
import numpy as np

from opendbc.car.structs import car
from openpilot.common.constants import CV

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.kisapilot.section_preview import EXTRA_KPH, lead_blocks_section_target
from opendbc.car import structs

if TYPE_CHECKING:
  from openpilot.common.params import Params

GearShifter = structs.CarState.GearShifter

# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 30
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


class VCruiseHelper:
  def __init__(self, CP, *, kyd_params: "Params | None" = None):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}
    if kyd_params is not None:
      self._init_kyd_cruise(kyd_params)

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric):
    self.v_cruise_kph_last = self.v_cruise_kph

    if CS.cruiseState.available:
      if not self.CP.pcmCruise:
        # if stock cruise is completely disabled, then we can use our own set speed logic
        self._update_v_cruise_non_pcm(CS, enabled, is_metric)
        self.v_cruise_cluster_kph = self.v_cruise_kph
        self.update_button_timers(CS, enabled)
      else:
        self.v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
        self.v_cruise_cluster_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
        if CS.cruiseState.speed == 0:
          self.v_cruise_kph = V_CRUISE_UNSET
          self.v_cruise_cluster_kph = V_CRUISE_UNSET
        elif CS.cruiseState.speed == -1:
          self.v_cruise_kph = -1
          self.v_cruise_cluster_kph = -1
    else:
      self.v_cruise_kph = V_CRUISE_UNSET
      self.v_cruise_cluster_kph = V_CRUISE_UNSET

  def _update_v_cruise_non_pcm(self, CS, enabled, is_metric):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k, timer in self.button_timers.items():
        if timer and timer % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
    if long_press and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = np.clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, initial_speed: int) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_initialized:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(np.clip(max(CS.vEgo * CV.MS_TO_KPH, initial_speed), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph


  # KYD: card opts into the navigation and driver-input extensions explicitly.
  def _init_kyd_cruise(self, params):
    self._kyd_params = params
    self._section_ceiling = self._section_limit = None
    self.v_cruise_kph = self.v_cruise_cluster_kph = self.v_cruise_kph_last = 20
    self._metric_buttons = True
    self._held_switch = ButtonType.unknown
    self._gap_deadline = None
    self._gap_second_pressed = False
    self._gap_lfa_only = False
    self._lfa_e2e = False
    self._e2e_requested = False
    self._e2e_always = False
    self._switch_ticks = 0
    self._hold_threshold = 40
    self._hold_fired = False
    self._cruise_was_available = False
    self._displayed_speed_kph = 0
    self._steering_assist_requested = params.get("StartupEngagementMode") > 0
    self._resume_request = 0
    self._resume_pending = False
    self._manual_cancel = False
    self._resume_inhibit_ticks = 0
    self._hold_braking_ticks = 0
    self._brake_hold_stage = 0
    self._accelerator_ticks = 0
    self._accelerator_tapped = False
    self._paddle_slowdown = False
    self._traffic_speed_assist = False
    self._block_speed_raise = False
    self._nav_command = (0, "", "")
    self._last_nav_command = 0
    self._nav_limit_kph = 200
    self._last_limit_for_raise = 30
    self._observed_limit_kph = None
    self._lead_distance_m = 0
    self._lead_speed_kph = 0
    self._last_settings_poll = time.monotonic()
    self._read_kyd_settings(1.0)

  def _read_kyd_settings(self, speed_conversion):
    params = self._kyd_params
    self._following_bars = self._gap_index() + 1
    mode = params.get("E2EMode")
    self._e2e_mode = mode if mode in (1, 2, 3) else 3
    always = bool(params.get("E2EAlwaysOn") and getattr(self.CP, "openpilotLongitudinalControl", False))
    if always != self._e2e_always:
      self._gap_deadline = None
      self._gap_second_pressed = self._lfa_e2e = False
      self._e2e_always = self._e2e_requested = always
    self._resume_policy = params.get("AutoCruiseResumeMode") * speed_conversion
    self._lead_speed_ceiling_ratio = params.get("LeadSpeedIncreaseLimitPct") * 0.01
    self._limit_adjustment_ratio = params.get("SpeedLimitSetpointPolicy") * 0.01
    self._limit_offset_kph = params.get("RoadLimitOffsetKph")
    self._enforcement_ratio = params.get("EnforcementTargetPct") * 0.01
    self._button_step = params.get("CruiseButtonBasicStep")
    self._extended_step = params.get("CruiseButtonExtendedStep")
    self._set_button_policy = params.get("CruiseButtonActionMode")
    self._paddle_policy = params.get("ShiftPaddleAction")
    self._cancel_policy = params.get("CruiseCancelAction")
    self._lane_button_policy = params.get("LaneAssistButtonAction")
    lane_minimum = params.get("LaneModeMinSpeedKph") * speed_conversion
    if lane_minimum != getattr(self, "_configured_lane_minimum", None):
      self._selected_lane_minimum = lane_minimum
    self._configured_lane_minimum = lane_minimum

  def update_kyd_cruise(self, car_state, channels, is_metric):
    now = time.monotonic()
    if now - self._last_settings_poll >= 5:
      self._last_settings_poll = time.monotonic()
      self._read_kyd_settings(1.0 if is_metric else CV.MPH_TO_KPH)
    self._metric_buttons = is_metric
    self._refresh_kyd_inputs(channels)

    driving = car_state.gearShifter == GearShifter.drive
    self._resume_inhibit_ticks = max(0, self._resume_inhibit_ticks - 1) if driving else 2000
    self.v_cruise_kph_last = self.v_cruise_kph
    self._displayed_speed_kph = int(car_state.vEgoCluster * CV.MS_TO_KPH + 0.5)
    self._resume_request = 0
    self._read_pedal_state(car_state, driving)

    control = channels["carControl"]
    if control.enabled:
      self._resume_pending = False
    target = self._dispatch_kyd_switch(car_state, control, self.v_cruise_kph)
    navigation_valid = (channels.alive["kisaNavigation"] and channels.valid["kisaNavigation"] and
                        (channels["kisaNavigation"].guidanceLevel > 0 or car_state.roadLimitSpeed > 0))
    target = self._follow_changed_road_limit(car_state, control, target, navigation_valid)
    target = self._section_set_speed(target, car_state, channels, now)
    if self._resume_request:
      self._resume_pending = self._resume_request == -2

    available = car_state.cruiseState.available
    if available and not self._cruise_was_available:
      self._steering_assist_requested = True
    lower_bound = 30 if available and self.CP.pcmCruise else 5
    self.v_cruise_kph = self.v_cruise_cluster_kph = np.clip(target, lower_bound, 161)
    self._cruise_was_available = available

  def _section_set_speed(self, target, cs, sm, now):
    # KYD: Temporarily cap the operator selection, never restore it on signal loss.
    nav, control = sm["kisaNavigation"], sm["carControl"]
    limit = nav.xSpdLimitOrg
    fresh = all(sm.valid[k] and sm.alive[k] and 0. <= now-sm.recv_time[k] < .3
                for k in ("kisaNavigation", "carControl", "radarState"))
    if (not fresh or not self._metric_buttons or not nav.sectionSpeedActive or not nav.sectionAverageValid or
        nav.naviSource not in ("naver-map", "tmap") or nav.xSpdType != 4 or nav.xSpdDist <= 0 or
        limit not in EXTRA_KPH or not limit <= nav.desiredSpeed <= limit+EXTRA_KPH[limit] or
        not cs.canValid or cs.gearShifter != GearShifter.drive or not control.enabled or not control.longActive or
        not cs.cruiseState.enabled or cs.brakePressed or cs.gasPressed or self._paddle_slowdown or self._manual_cancel):
      if self._section_limit is not None:
        target = min(target, self._section_limit)
      self._section_ceiling = self._section_limit = None
      return target

    if self._section_limit != limit or target != self.v_cruise_kph or cs.buttonEvents:
      self._section_limit, self._section_ceiling = limit, target
    radar = sm["radarState"]
    blocked = (lead_blocks_section_target(radar, limit + EXTRA_KPH[limit]) or (cs.speedLimit > 0 and cs.speedLimitDistance > 0)
               or not 0. < nav.sectionAverageKph < limit)
    return min(self._section_ceiling, limit if blocked else nav.desiredSpeed)

  def publish_kyd_state(self, car_state, plan):
    car_state.vCruise = 0.0 if self._paddle_slowdown else float(self.v_cruise_kph)
    car_state.vCruiseCluster = 0.0 if self._paddle_slowdown else float(self.v_cruise_cluster_kph)
    car_state.softHoldActive = self._brake_hold_stage
    car_state.activateCruise = self._resume_request
    car_state.latEnabled = self._steering_assist_requested
    lateral_only = self._lfa_e2e and car_state.latEnabled
    car_state.e2eRequested = self._e2e_requested or lateral_only
    car_state.e2eMode = 1 if lateral_only else (self._e2e_mode if self._e2e_requested else 0)
    car_state.useLaneLineSpeed = self._selected_lane_minimum
    car_state.kisaCruise = int(self._traffic_speed_assist)
    car_state.cruiseGap = self._following_bars if self._following_bars == 4 or plan.enableSpeedTF >= 0 else int(plan.personality + 1)
    car_state.gasTok = self._accelerator_tapped

  def _refresh_kyd_inputs(self, channels):
    if channels.alive["kisaNavigation"]:
      nav = channels["kisaNavigation"]
      self._nav_limit_kph = nav.nRoadLimitSpeed
      self._nav_command = nav.commandIndex, nav.commandName, nav.commandArgument
    if channels.alive["radarState"]:
      lead = channels["radarState"].leadOne
      self._lead_distance_m = lead.dRel if lead.present else 0
      self._lead_speed_kph = lead.vLeadK * CV.MS_TO_KPH if lead.present else 0

  def _read_pedal_state(self, car_state, driving):
    self._accelerator_tapped = not car_state.gasPressed and 0 < self._accelerator_ticks < 40
    if car_state.gasPressed:
      self._accelerator_ticks = max(1, self._accelerator_ticks + 1)
      self._paddle_slowdown = False
      self._brake_hold_stage = 0
    else:
      self._accelerator_ticks = min(-1, self._accelerator_ticks - 1)

    if not car_state.brakePressed:
      self._hold_braking_ticks = 0
      return
    self._resume_pending = False
    self._paddle_slowdown = False
    stopped_in_drive = car_state.vEgo < 0.1 and driving
    self._hold_braking_ticks = self._hold_braking_ticks + 1 if stopped_in_drive else 0
    self._brake_hold_stage = int(bool(self._resume_policy) and not self.CP.pcmCruise and self._hold_braking_ticks > 60)

  def _read_kyd_switch(self, button_events, target):
    speed_buttons = (ButtonType.accelCruise, ButtonType.decelCruise)
    held_buttons = (*speed_buttons, ButtonType.gapAdjustCruise, ButtonType.cancel, ButtonType.lfaButton, ButtonType.mainCruise)
    result = ButtonType.unknown
    if self._switch_ticks > 0:
      self._switch_ticks += 1
    for event in button_events:
      button = event.type
      if event.pressed:
        if button in (ButtonType.paddleLeft, ButtonType.paddleRight):
          result = button
          self._clear_kyd_switch()
        elif self._switch_ticks == 0 and button in held_buttons:
          self._held_switch = button
          self._switch_ticks = 1
          self._hold_threshold = 40 if button in speed_buttons else 70
        continue
      if self._switch_ticks <= 0 or button != self._held_switch:
        continue
      if not self._hold_fired:
        target = self._step_kyd_speed(target, button)
      if not self._hold_fired or button in (ButtonType.cancel, ButtonType.mainCruise):
        result = button
      self._clear_kyd_switch()

    if self._switch_ticks > self._hold_threshold:
      self._hold_fired = True
      if self._held_switch in speed_buttons:
        remainder = target % 10
        target = (target + (10 - remainder) if self._held_switch == ButtonType.accelCruise
                  else target - (10 - (-remainder % 10)))
        result = self._held_switch
        self._switch_ticks %= self._hold_threshold
      elif self._switch_ticks == self._hold_threshold + 1:
        result = self._held_switch
    return target, result, self._hold_fired

  def _clear_kyd_switch(self):
    self._switch_ticks = 0
    self._hold_fired = False

  def _step_kyd_speed(self, speed, button):
    unit_scale = 1.0 if self._metric_buttons else CV.MPH_TO_KPH
    if button == ButtonType.accelCruise:
      # KYD: Half steps only for short physical RES taps at low set speeds.
      if self._metric_buttons and self._button_step == 10 and 30 <= speed < 50:
        return min(50., speed + 5.)
      return speed + self._button_step * unit_scale
    if button == ButtonType.decelCruise:
      step = (self._extended_step if self._set_button_policy in (1, 2, 3) else self._button_step) * unit_scale
      return math.floor((speed - 0.01) / step) * step
    return speed

  def _take_nav_command(self, target, button, held):
    sequence, name, argument = self._nav_command
    if sequence == self._last_nav_command:
      return target, button, held
    self._last_nav_command = sequence
    match name, argument:
      case "CRUISE", "OFF":
        self._queue_cruise_request(-2)
      case "CRUISE", "ON":
        self._queue_cruise_request(1)
      case "CRUISE", "GO" if button == ButtonType.unknown:
        button, held = ButtonType.accelCruise, False
      case "CRUISE", "STOP":
        target = 5
      case "SPEED", "UP":
        target = self._nav_speed_raise(target)
      case "SPEED", "DOWN":
        if target > 20:
          target -= 10
      case "SPEED", value:
        speed = int(value)
        if 0 < speed < 200:
          target = speed
    return target, button, held

  def _dispatch_kyd_switch(self, car_state, control, target):
    button_speed, button, held = self._read_kyd_switch(car_state.buttonEvents, target)
    # Resolve short GAP releases before navigation commands. A double tap must
    # never briefly change following distance. Long holds keep their profile action.
    lfa_only = self._steering_assist_requested and not control.enabled
    if not lfa_only:
      self._lfa_e2e = False
    can_toggle = lfa_only or getattr(self.CP, "openpilotLongitudinalControl", False)
    if self._gap_deadline is not None and self._gap_lfa_only != lfa_only:
      self._cycle_gap()
      self._gap_deadline = None
      self._gap_second_pressed = False
    if not self._e2e_always and can_toggle:
      now = time.monotonic()
      gap_tap = button == ButtonType.gapAdjustCruise and not held
      # Measure release-to-press, but commit only on a short second release.
      if (self._gap_deadline is not None and now <= self._gap_deadline and
          self._held_switch == ButtonType.gapAdjustCruise and self._switch_ticks == 1):
        self._gap_second_pressed = True
      if self._gap_deadline is not None and ((now > self._gap_deadline and not self._gap_second_pressed) or
          (button != ButtonType.unknown and not gap_tap)):
        self._cycle_gap()
        self._gap_deadline = None
        self._gap_second_pressed = False
      if gap_tap:
        if self._gap_deadline is None:
          self._gap_deadline = now + .2
          self._gap_lfa_only = lfa_only
        else:
          self._gap_deadline = None
          self._gap_second_pressed = False
          if lfa_only:
            # A selection made in LFA must not arm longitudinal E2E on a future SET.
            self._lfa_e2e = not (self._lfa_e2e or (self._e2e_requested and self._e2e_mode in (1, 3)))
            self._e2e_requested = False
          else:
            self._e2e_requested = not self._e2e_requested
        button = ButtonType.unknown

    manual_res = self._metric_buttons and button == ButtonType.accelCruise and not held
    previous_target = target
    target, button, held = self._take_nav_command(target, button, held)
    if manual_res and target != previous_target:
      # KYD: A simultaneous navigation speed command supersedes the tap.
      button_speed = target
    if button in (ButtonType.accelCruise, ButtonType.decelCruise):
      self._paddle_slowdown = False
      self._resume_inhibit_ticks = 0
      self._manual_cancel = False

    if held:
      target = self._handle_kyd_hold(button, target, button_speed)
    else:
      target = self._handle_kyd_tap(car_state, control, button, target, button_speed, manual_res)

    if self._paddle_policy > 0 and button in (ButtonType.paddleLeft, ButtonType.paddleRight):
      if self._paddle_policy == 3:
        self._traffic_speed_assist = True
      else:
        self._queue_cruise_request(-2)
        if self._paddle_policy == 2:
          self._paddle_slowdown = True
    elif self._paddle_slowdown and not control.enabled:
      self._queue_cruise_request(1)
    if not self._steering_assist_requested:
      self._lfa_e2e = False
    return target

  def _handle_kyd_tap(self, car_state, control, button, target, button_speed, manual_res):
    if button == ButtonType.accelCruise:
      self._steering_assist_requested = True
      self._block_speed_raise = False
      if self._brake_hold_stage > 0:
        self._brake_hold_stage = 0
      elif control.enabled and not (self._resume_pending or car_state.cruiseState.standstill or self._traffic_speed_assist):
        if manual_res:
          target = button_speed
        else:
          # Keep navigation GO and imperial controls on their original increment.
          step = self._button_step * (1.0 if self._metric_buttons else CV.MPH_TO_KPH)
          target += self._limit_offset_kph if self._limit_offset_kph > 0 else step
      self._traffic_speed_assist = False
    elif button == ButtonType.decelCruise:
      target = self._apply_kyd_set(car_state, control, target, button_speed)
    elif button == ButtonType.gapAdjustCruise:
      self._cycle_gap()
    elif button == ButtonType.lfaButton:
      if self._lane_button_policy == 0:
        self._steering_assist_requested = not self._steering_assist_requested
      elif self._lane_button_policy == 2:
        self._traffic_speed_assist = True
      else:
        self._paddle_slowdown = True
    elif button == ButtonType.cancel:
      self._apply_manual_cancel(disable_steering=self._cancel_policy == 1)
    return target

  def _gap_index(self):
    # KYD: the fourth selection means Auto. Invalid saved values fall back to Standard.
    index = self._kyd_params.get("LongitudinalPersonality")
    return index if type(index) is int and 0 <= index < 4 else 1

  def _cycle_gap(self):
    params = self._kyd_params
    max_gap = params.get("MaxFollowingPersonality", return_default=True)
    if type(max_gap) is not int or not 1 <= max_gap <= 4:
      max_gap = 3
    gap = (self._gap_index() - 1) % max_gap
    self._following_bars = gap + 1
    params.put("LongitudinalPersonality", gap)

  def _apply_kyd_set(self, car_state, control, target, button_speed):
    self._steering_assist_requested = True
    self._block_speed_raise = True
    road_limit_known = 0 < self._nav_limit_kph < 150
    suggested = self._nav_limit_kph + self._limit_offset_kph if road_limit_known else button_speed
    cluster_speed = self._displayed_speed_kph
    if self._brake_hold_stage > 0:
      self._queue_cruise_request(-1)
    elif self._resume_pending:
      self._paddle_slowdown = True
    elif not control.enabled:
      return suggested if road_limit_known else max(cluster_speed, 5)
    elif cluster_speed > target + 2 and self._set_button_policy in (2, 3):
      return max(cluster_speed, 5)
    elif self._set_button_policy in (0, 1):
      return suggested
    elif cluster_speed >= 1.0 and cluster_speed > 5 and target > cluster_speed:
      return cluster_speed
    else:
      self._traffic_speed_assist = True
    return target

  def _handle_kyd_hold(self, button, target, button_speed):
    if button == ButtonType.accelCruise:
      return button_speed
    if button == ButtonType.decelCruise:
      self._block_speed_raise = True
      return button_speed
    if button == ButtonType.gapAdjustCruise:
      params = self._kyd_params
      params.put("DrivingProfile", params.get("DrivingProfile") % 4 + 1)
    elif button == ButtonType.lfaButton:
      self._selected_lane_minimum = 0 if self._selected_lane_minimum else max(1, self._configured_lane_minimum)
    elif button == ButtonType.cancel:
      self._apply_manual_cancel(disable_steering=True)
    return target

  def _apply_manual_cancel(self, *, disable_steering):
    self._manual_cancel = True
    self._paddle_slowdown = False
    if disable_steering:
      self._steering_assist_requested = False

  def _queue_cruise_request(self, request):
    if self._manual_cancel:
      return
    if request and (not self._resume_policy or self._resume_inhibit_ticks > 0):
      self._brake_hold_stage = 0
      return
    self._resume_request = request

  def _limit_based_speed(self, limit):
    return limit * self._enforcement_ratio if self._limit_offset_kph < 0 else limit + self._limit_offset_kph

  def _follow_changed_road_limit(self, car_state, control, target, valid):
    # KYD: a fresh limit change applies only while cruise is active and the brake is released.
    limit = self._nav_limit_kph
    if not valid or not math.isfinite(limit) or not 0 < limit < 150:
      return target
    previous, self._observed_limit_kph = self._observed_limit_kph, limit
    if self._limit_adjustment_ratio >= 0:
      return target
    self._last_limit_for_raise = limit
    if previous is None or previous == limit or not control.enabled or not car_state.cruiseState.enabled or car_state.brakePressed:
      return target
    target = self._limit_based_speed(limit)
    self._clear_kyd_switch()
    cloudlog.info(f"KYD set speed {target:.1f} km/h after road limit changed from {previous} to {limit}")
    return target

  def _nav_speed_raise(self, target):
    limit, prior = self._nav_limit_kph, self._last_limit_for_raise
    ceiling = limit * self._lead_speed_ceiling_ratio
    if ceiling < 1.0:
      return target
    if not self._block_speed_raise and self._lead_speed_kph + 5 > target and target < ceiling and self._lead_distance_m < 60:
      target = min(target + 5, ceiling)
    elif self._limit_adjustment_ratio < 0 and limit != prior:
      target = self._limit_based_speed(limit)
    elif self._limit_adjustment_ratio > 0 and limit < prior:
      ratio = self._limit_adjustment_ratio
      target = min(target, limit * ratio + target * (1 - ratio))
    self._last_limit_for_raise = limit
    return target
