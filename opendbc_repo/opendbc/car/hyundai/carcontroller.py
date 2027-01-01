import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance, apply_std_steer_angle_limits
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaicanfd, hyundaican
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, Buttons, CarControllerParams, CAR, CAN_GEARS
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.hyundai.steering_diagnostics import SteeringDiagnostics
from opendbc.car.hyundai.blinker_test import (
  BlinkerTestSender, SPAS_MIN_DIRECTION_NS, SPAS_RX_TIMEOUT_NS, MOVING_ROAD_SAFETY_FLAG, OVERTAKE_TEST_REQUEST, SAFETY_FLAG,
  TBT_REQUEST, TBT_SAFETY_FLAG, select_signal,
)
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# EPS faults if you apply torque while the steering angle is above 90 degrees for more than 1 second
# All slightly below EPS thresholds to avoid fault
MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

# KYD: pulse timing for the camera-deceleration lane-warning override.
CAMERA_ALERT_PULSES_S = (0.0, 1.0, 5.0, 6.0, 7.5)
CAMERA_ALERT_DURATION_S = 8.0


def rate_limit(x, x_last, lo, hi):
  return float(np.clip(x, x_last + lo, x_last + hi))


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning

# KYD: limit steering angle with speed and estimated lateral acceleration.
def _limit_steering_by_vehicle_motion(desired_sw_deg: float,
                                     last_sw_deg: float,
                                     v_ego: float,
                                     steering_sw_deg: float,
                                     lat_active: bool,
                                     wheelbase_m: float,
                                     steer_ratio: float,
                                     steer_sw_max_deg: float) -> float:
  # The lateral limits are applied at the road wheel before converting back.
  speed = max(float(v_ego), 1.0)
  speed_squared = speed * speed
  target = float(np.clip(desired_sw_deg, -steer_sw_max_deg, steer_sw_max_deg))
  max_road_angle = float(np.degrees(np.arctan((5.0 * wheelbase_m) / speed_squared)))
  road_rate = (4.0 * wheelbase_m) / (speed_squared * 1.2)
  per_tick = min(float(np.degrees(road_rate * DT_CTRL)), 2.0 / steer_ratio)
  if abs(target - last_sw_deg) > 20.0:
    per_tick *= 0.5

  if lat_active:
    command = rate_limit(target / steer_ratio, float(last_sw_deg) / steer_ratio, -per_tick, per_tick)
    command = float(np.clip(command, -max_road_angle, max_road_angle))
  else:
    command = float(steering_sw_deg) / steer_ratio
  return float(np.clip(command * steer_ratio, -steer_sw_max_deg, steer_sw_max_deg))


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0
    self.steering_diagnostics = SteeringDiagnostics()
    self.signal_params = Params()
    moving_checks = any(int(c.safetyParam) & TBT_SAFETY_FLAG for c in CP.safetyConfigs)
    stationary_blinker = any(int(c.safetyParam) & SAFETY_FLAG for c in CP.safetyConfigs)
    moving_road_test = any(int(c.safetyParam) & MOVING_ROAD_SAFETY_FLAG for c in CP.safetyConfigs)
    self.blinker_test = BlinkerTestSender(allow_moving=moving_checks, moving_road_test=moving_road_test) if stationary_blinker else None
    self.tbt_blinker = BlinkerTestSender(request=TBT_REQUEST, tbt=True) if moving_checks and stationary_blinker else None
    self.overtake_signal_test = (BlinkerTestSender(request=OVERTAKE_TEST_REQUEST, allow_moving=True, moving_road_test=True)
                                 if moving_road_test and moving_checks and stationary_blinker else None)
    self.spas_sender = self.blinker_test

    self.stock_spas2_rx_nanos = 0
    self.next_auto_signal_frame = None
    self.last_spas2_rx = None
    self.last_spas2_tx_counter = None
    self.last_spas_direction_ns = None
    self.accel_last = 0
    self.apply_torque_last = 0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    # KYD: Track the burst cooldown and the OEM counter separately.
    self._cruise_activation_latched = 0
    self._stock_button_cooldown = 12
    self._stock_button_burst = 0
    self._last_cluster_set_speed = 0
    self._captured_button_signals = None
    self._captured_button_counter = 0
    self._stock_press_limit = 8
    self._stock_press_pause = 30
    self._stock_fd_repeats = 1

    self.longitudinal_profile = KydLongitudinalProfile()
    self.camera_alert_until = 0
    self._camera_alert_haptics = 0
    self.max_angle_frames = MAX_ANGLE_FRAMES
    self.blinking_signal = False # 1Hz
    self.blinking_frame = int(1.0 / DT_CTRL)
    self.soft_hold_mode = 2

    self.apply_angle_last = 0
    self.lkas_max_torque = 0
    self.angle_max_torque = CarControllerParams.ANGLE_MAX_TORQUE
    self.driver_steering_torque_above_timer = 150
    self.driver_steering_angle_above_timer = 150

    self.canfd_debug = 0
    self.assist_request_ticks = (0, 0)

    self.previous_guidance_level = 0
    self.camera_scc_params = Params().get("HyundaiCameraCruiseMode", return_default=True)
    self.is_ldws_car = Params().get_bool("UseClassicLaneWarning")
    self.enable_corner_radar = 0

    self.traffic_detection_mode = Params().get("TrafficSignalControlMode", return_default=True)

    self.e2e_standstill = False
    self.e2e_standstill_stat = False
    self.e2e_standstill_timer = 0
    self.e2e_standstill_timer2 = 0
    self.e2e_standstill_timer_buf = 0
    self.e2e_x = 0
    self.vturn_speed = 250
    self.curvature = 0
    self.kisa_log1 = ""

    self._default_torque_rise = self._torque_rise = self._lane_change_torque_rise = self.params.STEER_DELTA_UP
    self._default_torque_fall = self._torque_fall = self._lane_change_torque_fall = self.params.STEER_DELTA_DOWN

  def _reload_vehicle_tuning(self):
    # KYD: refresh the torque rates and stock cruise button policy on the same schedule.
    settings = Params()
    self._load_steering_tuning(settings)

    self.soft_hold_mode = 1 if settings.get("AutoCruiseResumeMode") > 1 else 2
    self._camera_alert_haptics = int(settings.get("SpeedCameraHapticMode"))

    stock_keys = ("StockCruisePressBurstLimit", "StockCruisePressCooldownFrames", "StockCruisePressRepeatCount")
    self._stock_press_limit, self._stock_press_pause, self._stock_fd_repeats = (settings.get(key) for key in stock_keys)
    canfd_keys = ("HyundaiFdDiagnosticMode", "HyundaiCameraCruiseMode", "CornerRadarMode")
    self.canfd_debug, self.camera_scc_params, self.enable_corner_radar = (settings.get(key) for key in canfd_keys)

  def _load_steering_tuning(self, settings):
    self.max_angle_frames = settings.get("HighSteerAngleFrameLimit")
    limits = ("SteeringTorqueLimit", "SteeringTorqueRiseLimit", "SteeringTorqueFallLimit",
              "LaneChangeTorqueRiseLimit", "LaneChangeTorqueFallLimit")
    maximum, rise, fall, lane_rise, lane_fall = (settings.get(key) for key in limits)
    if maximum > 0:
      self.params.STEER_MAX = maximum

    self._torque_rise = rise if rise > 0 else self._default_torque_rise
    self._torque_fall = fall if fall > 0 else self._default_torque_fall
    self._lane_change_torque_rise = lane_rise if lane_rise > 0 else self._torque_rise
    self._lane_change_torque_fall = lane_fall if lane_fall > 0 else self._torque_fall

  def update(self, CC, CS, now_nanos):
    # Last accepted ECAN receive timestamp for diagnostics, zero until first reception.
    self.stock_spas2_rx_nanos = CS.stock_spas2[0] if CS.stock_spas2 is not None else 0

    if self.frame % 300 == 0:
      self._reload_vehicle_tuning()

    actuators = CC.actuators
    hud_control = CC.hudControl

    try:
      self.e2e_x = hud_control.e2eX[12]
    except:
      self.e2e_x = 0
    try:
      self.vturn_speed = hud_control.vTurnSpeed
    except:
      self.vturn_speed = 250
    try:
      self.curvature = hud_control.curvature
    except:
      self.curvature = 0

    rate_limits = ((self._lane_change_torque_rise, self._lane_change_torque_fall) if hud_control.modelDesire in (3, 4)
                   else (self._torque_rise, self._torque_fall))
    self.params.STEER_DELTA_UP, self.params.STEER_DELTA_DOWN = rate_limits

    angle_control = self.CP.steerControlType == structs.CarParams.SteerControlType.angle

    # steering torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    # >90 degree steering fault prevention
    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, self.max_angle_frames,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)


    apply_angle = _limit_steering_by_vehicle_motion(
      actuators.steeringAngleDeg,
      self.apply_angle_last,
      CS.out.vEgoRaw,
      CS.out.steeringAngleDeg,
      CC.latActive,
      self.CP.wheelbase,
      self.CP.steerRatio,
      self.params.ANGLE_LIMITS.STEER_ANGLE_MAX
    )

    if angle_control:
      apply_steer_req = CC.latActive

    if abs(CS.out.steeringTorque) > 200:
      angle_above_timer_step = int(np.interp(self.lkas_max_torque, [150, self.angle_max_torque], [1, 30]))
      self.driver_steering_angle_above_timer -= angle_above_timer_step
      if self.driver_steering_angle_above_timer <= 10:
        self.driver_steering_angle_above_timer = 10
    else:
      angle_above_timer_step2 = int(np.interp(self.lkas_max_torque, [30, self.angle_max_torque], [10, 1]))
      self.driver_steering_angle_above_timer += angle_above_timer_step2 if not CS.wheel_touched else +1
      if self.driver_steering_angle_above_timer >= 150:
        self.driver_steering_angle_above_timer = 150

    curv_weight = 1.0 if (CS.out.vEgo * CV.MS_TO_KPH < 40 or CS.out.leftBlinker or CS.out.rightBlinker) else np.interp(abs(self.vturn_speed), [15, 50, 100, 250], [3.5, 2.0, 1.0, 0.5])
    ego_weight = min(1.0, np.interp(CS.out.vEgo * CV.MS_TO_KPH, [0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100], [0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.0, 1.0]))
    ego_weight = min(1.0, ego_weight * curv_weight)

    steer_angle_diff = abs(actuators.steeringAngleDeg - CS.out.steeringAngleDeg)
    steer_angle_factor = np.interp(steer_angle_diff, [0.0, 1.0, 3.0, 6.0, 10.0], [1.0, 1.05, 1.15, 1.3, 1.5])
    steer_angle_factor = np.clip(steer_angle_factor, 1.0, 1.6)
    steer_angle_factor = np.interp(CS.out.vEgo * CV.MS_TO_KPH, [10, 80], [steer_angle_factor, 1.0])

    if 0 <= self.driver_steering_angle_above_timer < 150:
      self.lkas_max_torque = int(round(self.angle_max_torque * (self.driver_steering_angle_above_timer / 150) * ego_weight * steer_angle_factor))
    else:
      self.lkas_max_torque = self.angle_max_torque * ego_weight * steer_angle_factor

    self.lkas_max_torque = np.clip(self.lkas_max_torque, 10, self.angle_max_torque)


    if not CC.latActive:
      apply_torque = 0
      self.lkas_max_torque = 0

    self.apply_angle_last = apply_angle

    # Hold torque with induced temporary fault when cutting the actuation bit
    torque_fault = CC.latActive and not apply_steer_req

    self.apply_torque_last = apply_torque

    # accel + longitudinal
    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    # HUD messages
    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)

    camera_warning = self._camera_alert_warning(hud_control.guidanceLevel)
    if camera_warning is not None:
      left_lane_warning = right_lane_warning = camera_warning

    if self.frame % self.blinking_frame == 0:
      self.blinking_signal = True
    elif self.frame % self.blinking_frame == self.blinking_frame / 2:
      self.blinking_signal = False



    can_sends = []

    # *** common hyundai stuff ***

    # tester present - w/ no response (keeps relevant ECU disabled)
    camera_scc = self.CP.flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC)
    if self.frame % 100 == 0 and not camera_scc and self.CP.openpilotLongitudinalControl:
      # for longitudinal control, either radar or ADAS driving ECU
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      # for blinkers
      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(
        CC, CS, actuators, hud_control, camera_scc, apply_steer_req, apply_torque,
        apply_angle, angle_control, accel, stopping, set_speed_in_units,
        left_lane_warning, right_lane_warning, now_nanos))
    else:
      can_sends.extend(self.create_can_msgs(
        CC, CS, actuators, hud_control, camera_scc, apply_steer_req, apply_torque,
        accel, stopping, set_speed_in_units, left_lane_warning, right_lane_warning,
        torque_fault, sys_warning, sys_state))

    if CS.out.cruiseState.enabled:
      self.e2e_standstill = False
      self.e2e_standstill_stat = False
      self.e2e_standstill_timer = 0
      self.e2e_standstill_timer2 = 0
      self.e2e_standstill_timer_buf = 0
    else:
      if self.e2e_standstill:
        self.e2e_standstill_timer += 1
        if self.e2e_standstill_timer > 100:
          self.e2e_standstill = False
          self.e2e_standstill_timer = 0
      elif CS.out.vEgo > 0.2:
        self.e2e_standstill = False
        self.e2e_standstill_stat = False
        self.e2e_standstill_timer = 0
        self.e2e_standstill_timer2 = 0
        self.e2e_standstill_timer_buf = 0
      elif self.e2e_standstill_stat and self.e2e_x > (40 if 0 < CS.out.radarDRel < 15 else 25) and CS.out.vEgo < 0.2:
        self.e2e_standstill_timer2 += 1
        if self.e2e_standstill_timer2 > 20 and not CS.out.gasPressed:
          self.e2e_standstill_timer2 = 0
          self.e2e_standstill = True
          self.e2e_standstill_stat = False
          self.e2e_standstill_timer = 0
          self.e2e_standstill_timer_buf += 500
      elif 0 < self.e2e_x < 10 and CS.out.vEgo == 0:
        self.e2e_standstill_timer += 1
        self.e2e_standstill_timer2 = 0
        if self.e2e_standstill_timer > (100 + self.e2e_standstill_timer_buf):
          self.e2e_standstill_stat = True
      else:
        self.e2e_standstill_timer = 0
        self.e2e_standstill_timer_buf = 0

    self.kisa_log1 = 'VT={:03.0f}  CV={:0.4f}  TQ/MAX={:03.0f}/{:03.0f}  ANG={:0.1f}/{:0.1f}  E2E={:0.1f}  ACC={:0.1f}  ST={}'.format(
      abs(self.vturn_speed), abs(self.curvature), abs(CS.out.steeringTorque), self.lkas_max_torque, CS.out.steeringAngleDeg, self.apply_angle_last, self.e2e_x, self.accel_last, int(stopping))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    new_actuators.steeringAngleDeg = float(apply_angle)
    new_actuators.accel = accel
    new_actuators.e2eStandstill = self.e2e_standstill
    new_actuators.kisaLog1 = self.kisa_log1

    # Read-only diagnostics: these values never feed back into control or CAN packing.
    if angle_control and self.steering_diagnostics is not None:
      try:
        diagnostic_events = self.steering_diagnostics.update(
          now_nanos=now_nanos,
          requested_deg=actuators.steeringAngleDeg, applied_deg=apply_angle,
          maximum_deg=self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
          speed_mps=CS.out.vEgo, actual_deg=CS.out.steeringAngleDeg,
          driver_torque=CS.out.steeringTorque, eps_torque=CS.out.steeringTorqueEps,
          driver_pressed=CS.out.steeringPressed,
          lat_active=CC.latActive, request_active=apply_steer_req,
          temporary_fault=CS.out.steerFaultTemporary, permanent_fault=CS.out.steerFaultPermanent,
          can_valid=CS.out.canValid, can_timeout=CS.out.canTimeout,
          mdps_original=getattr(CS, 'mdps_info', {}), can_sends=can_sends)
        for diagnostic_event in diagnostic_events:
          cloudlog.event('hyundai_steering_diagnostic', **diagnostic_event)
      except Exception:
        # Disable telemetry on failure; never modify, cancel or replace commands.
        self.steering_diagnostics = None
        try:
          cloudlog.event('hyundai_steering_diagnostic_disabled', reason='telemetry_exception')
        except Exception:
          pass

    self.frame += 1
    return new_actuators, can_sends


  def create_canfd_msgs(self, CC, CS, actuators, hud_control, camera_scc, apply_steer_req, apply_torque,
                        apply_angle, angle_control, accel, stopping, set_speed_in_units,
                        left_lane_warning, right_lane_warning, now_nanos):
    can_sends = []
    lka_steering = self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG

    # steering control
    if camera_scc:
      can_sends.extend(hyundaicanfd.pack_camera_scc_lateral(self.frame, self.packer, self.CP, self.CAN, CC, apply_steer_req, apply_torque, CS, apply_angle, self.lkas_max_torque, angle_control))
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(self.packer, self.CP, self.CAN, CC.enabled, apply_steer_req, apply_torque, apply_angle, self.lkas_max_torque, angle_control))

    if self.frame % 5 == 0 and lka_steering and not camera_scc:
      can_sends.extend(hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS))

    # LFA and HDA icons
    if self.frame % 5 == 0 and camera_scc:
      can_sends.extend(hyundaicanfd.create_lfahda_cluster(self.packer, CS, self.CAN, CC.longActive, CC.latActive))

    can_sends.extend(self._create_kyd_blinker_messages(CC, CS, lka_steering, camera_scc, now_nanos))

    # blinkers
    if lka_steering and self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, self.frame, CC.leftBlinker, CC.rightBlinker))

    if self.camera_scc_params in [2, 3]:
      self._advance_assist_requests(CC, CS)
    if self.CP.openpilotLongitudinalControl:
      self.longitudinal_profile.advance(self.CP, CC, CS, accel, actuators, hud_control, stopping)

      # KYD: CCNC displays use their own message schedule.
      can_sends.extend(hyundaicanfd.pack_ccnc_display_updates(
        self.CP, self.packer, self.CAN, self.frame, CC, CS, hud_control, apply_angle,
        left_lane_warning, right_lane_warning, self.enable_corner_radar))
      if self.frame % 2 == 0:
        if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
          can_sends.append(hyundaicanfd.pack_camera_scc_acceleration(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                           set_speed_in_units, hud_control, self.longitudinal_profile, CS))
          can_sends.extend(hyundaicanfd.relay_camera_traction_status(self.packer, self.CAN, CS))
        else:
          can_sends.append(hyundaicanfd.create_acc_control(self.packer, self.CAN, CC.enabled, self.accel_last, accel, stopping, CC.cruiseControl.override,
                                                           set_speed_in_units, hud_control, self.longitudinal_profile.jerk_u, self.longitudinal_profile.jerk_l, CS))
        self.accel_last = accel
    else:
      # button presses
      if self.camera_scc_params == 3:
        button = self._plan_stock_cruise_press(CC, CS)
        can_sends.extend(hyundaicanfd.relay_camera_cruise_switch(self.packer, self.CAN, self.frame, CS, button, *self.assist_request_ticks))
      else:
        can_sends.extend(self._stock_cruise_fd_frames(CC, CS))
    return can_sends

  def _create_kyd_blinker_messages(self, CC, CS, lka_steering, camera_scc, now_nanos):
    # Keep the normal even-frame cadence outside navigation and overtake bursts.
    if self.blinker_test is None:
      return []
    if self.next_auto_signal_frame is not None:
      if self.frame < self.next_auto_signal_frame:
        return []
      self.next_auto_signal_frame = None
    elif self.frame % 2:
      return []
    now = now_nanos / 1e9
    test_supported = (any(int(c.safetyParam) & SAFETY_FLAG for c in self.CP.safetyConfigs) and
                      not (self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS) and
                      self.CAN.ECAN % 4 == (1 if lka_steering and not camera_scc else 0))
    stock_fresh = 0 <= now - getattr(CS, "stock_spas_time", 0) < .25
    # KYD: only a fresh stock sample may authorize a directional packet.
    sample = CS.stock_spas2
    fresh = sample is not None and 0 < sample[0] <= now_nanos < sample[0] + SPAS_RX_TIMEOUT_NS
    ready = fresh and (self.last_spas2_rx is None or
                       (sample[0] > self.last_spas2_rx[0] and sample[1] != self.last_spas2_rx[1]))
    interval_ok = self.last_spas_direction_ns is None or now_nanos - self.last_spas_direction_ns >= SPAS_MIN_DIRECTION_NS
    stock_active = not fresh or not stock_fresh or getattr(CS, "stock_spas_mode", 7) not in (0, 3)
    sender, source_enabled = select_signal(self.signal_params, now, CS.out.standstill, self.spas_sender,
                                           self.blinker_test, self.overtake_signal_test, self.tbt_blinker)
    if sender is not self.spas_sender:
      sender.last_status = -1.0
      self.spas_sender = sender
    raw_left = getattr(CS, "left_lamp_raw", None) if self.spas_sender is self.overtake_signal_test else None
    lamp_stamp = getattr(CS, "lamp_feedback_ns", 0)
    lamp_fresh = lamp_stamp > 0 and 0 <= now_nanos - lamp_stamp < 250_000_000
    raw_lamps = (getattr(CS, "left_lamp_raw", False), getattr(CS, "right_lamp_raw", False))
    test_command = self.spas_sender.update(now, CS.out, CC, test_supported, stock_active, source_enabled=source_enabled,
                                           overtake_lamp=raw_left, lamp_fresh=lamp_fresh, raw_lamps=raw_lamps,
                                           counter_ready=ready and interval_ok)
    auto_signal = sender is self.tbt_blinker or sender is self.overtake_signal_test
    if auto_signal and test_supported and sender.clear_frames:
      # Retry a missed stock sample or interval on the next tick. Rebase the
      # 50 Hz cadence on each command, including neutral release packets.
      deferred = (test_command is None and sender.active_id is not None and
                  sender.cadence.retry_at is None and not (ready and interval_ok))
      self.next_auto_signal_frame = self.frame + (1 if deferred else 2)
    if test_command is None or not test_supported:
      return []
    if ready:
      counter = (sample[1] + 1) & 0xFF
      self.last_spas2_rx = sample
    elif test_command == 0 and self.last_spas2_tx_counter is not None:
      # KYD: a lost stock stream must never prevent the neutral release sequence.
      counter = (self.last_spas2_tx_counter + 1) & 0xFF
    else:
      return []
    if test_command != 0:
      self.last_spas_direction_ns = now_nanos
    self.last_spas2_tx_counter = counter
    return [self.packer.make_can_msg("SPAS2", self.CAN.ECAN, {"COUNTER": counter, "BLINKER_CONTROL": test_command})]

  def create_can_msgs(self, CC, CS, actuators, hud_control, camera_scc, apply_steer_req, apply_torque,
                     accel, stopping, set_speed_in_units, left_lane_warning, right_lane_warning,
                     torque_fault, sys_warning, sys_state):
    can_sends = []
    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning, self.is_ldws_car))

    if not self.CP.openpilotLongitudinalControl:
      can_sends.extend(self._stock_cruise_clu_frames(CC, CS))
    if self.CP.carFingerprint in CAN_GEARS["send_mdps12"]:
      can_sends.append(hyundaican.relay_classic_steering_status(self.packer, self.frame, CS.mdps12))

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      can_sends.extend(self._pack_classic_longitudinal(CC, CS, actuators, hud_control, camera_scc, accel, stopping, set_speed_in_units))

    # 20 Hz LFA MFA message
    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC, self.blinking_signal))

    # KYD: factory camera SCC supplies its own ACC and front-radar options.
    if self.CP.openpilotLongitudinalControl and not camera_scc:
      if self.frame % 20 == 0:
        can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))
      if self.frame % 50 == 0:
        can_sends.append(hyundaican.create_frt_radar_opt(self.packer))
    return can_sends

  def _pack_classic_longitudinal(self, CC, CS, actuators, hud, camera_scc, accel, stopping, set_speed):
    # KYD: The two classic SCC paths share the same jerk update and command arguments.
    self.longitudinal_profile.advance(self.CP, CC, CS, accel, actuators, hud, stopping)
    use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
    common = (self.packer, CC.enabled, accel, self.longitudinal_profile, int(self.frame / 2),
              hud, set_speed, stopping, CC.cruiseControl.override)
    if camera_scc:
      casper_opt = self.CP.carFingerprint in (CAR.HYUNDAI_CASPER_EV)
      return hyundaican.pack_camera_cruise_overlay(*common, casper_opt, CS, self.soft_hold_mode)
    return hyundaican.create_acc_commands(*common, use_fca, self.CP, CS, self.soft_hold_mode)

  def _camera_alert_warning(self, guidance_level):
    entering_decel = guidance_level == 3 and self.previous_guidance_level != 3
    self.previous_guidance_level = guidance_level
    if not entering_decel:
      self.camera_alert_until = -1
      return None

    duration = CAMERA_ALERT_DURATION_S / DT_CTRL
    if self.camera_alert_until < 0:
      self.camera_alert_until = self.frame + duration
    remaining = self.camera_alert_until - self.frame
    warning = None
    if 0 <= remaining < int(duration) and self._camera_alert_haptics > 0:
      elapsed = (self.frame - (self.camera_alert_until - int(duration))) * DT_CTRL
      if any(start <= elapsed < start + 0.5 for start in CAMERA_ALERT_PULSES_S):
        warning = self._camera_alert_haptics
    if remaining <= 0:
      self.camera_alert_until = -1
    return warning

  def _stock_cruise_clu_frames(self, CC, CS):
    # KYD: a brake input blocks both cancellation and synthetic CLU11 button presses.
    if CS.out.brakePressed or CS.out.brakeHoldActive:
      return []

    frames = []
    if CC.cruiseControl.cancel:
      frames.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))

    if self.last_button_frame != self.frame:
      button = self._plan_stock_cruise_press(CC, CS)
      if button > 0:
        frames.append(hyundaican.create_clu11_button(self.packer, self.frame, CS.clu11, button, self.CP))
    return frames

  def _stock_cruise_fd_frames(self, CC, CS):
    # KYD: build each cancel frame separately, because the packer can advance counters.
    if CS.out.brakePressed or CS.out.brakeHoldActive:
      return []

    use_alt = bool(self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS)
    if use_alt and CS.cruise_buttons_msg is not None:
      self._capture_stock_button_frame(CS.cruise_buttons_msg)

    if CC.cruiseControl.cancel and (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
      count = 1 if use_alt else 20
      frames = []
      for _ in range(count):
        frame = self._encode_stock_cruise_press(CS, Buttons.CANCEL, use_alt)
        if frame is not None:
          frames.append(frame)
      self.last_button_frame = self.frame
      return frames

    if self.frame == self.last_button_frame or (use_alt and self._captured_button_signals is None):
      return []
    button = self._plan_stock_cruise_press(CC, CS)
    if not button > 0:
      return []
    frame = self._encode_stock_cruise_press(CS, button, use_alt)
    if frame is None:
      return []
    self._captured_button_counter += 1
    return [frame] * self._stock_fd_repeats

  def _capture_stock_button_frame(self, signals):
    try:
      self._captured_button_signals = {name: samples[0] for name, samples in signals.items()}
    except (IndexError, TypeError, KeyError, AttributeError):
      self._captured_button_counter += 1
    else:
      self._captured_button_counter = 0

  def _encode_stock_cruise_press(self, CS, button, use_alt):
    if use_alt:
      if self._captured_button_signals is None:
        return None
      return hyundaicanfd.pack_captured_alt_switches(self.packer, self.CP, self.CAN, button,
                                            self._captured_button_signals, self._captured_button_counter)
    return hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, button)

  def _advance_assist_requests(self, CC, CS):
    # KYD: keep the two requests in one timer state and give ACC first priority.
    idle = -200
    acc_ticks, lane_ticks = (max(idle, ticks - 1) for ticks in self.assist_request_ticks)
    if acc_ticks == lane_ticks == idle:
      if CC.enabled and not CS.MainMode_ACC and CS.out.vEgo > 3.:
        acc_ticks = 6
      elif CC.latActive and CS.LFA_ICON == 0:
        lane_ticks = 6
    self.assist_request_ticks = acc_ticks, lane_ticks

  def _plan_stock_cruise_press(self, CC, CS):
    # KYD: evaluate the desired press first, then apply driver input and burst pacing.
    units_per_mps = CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH
    stock = CS.out.cruiseState
    target = int(CC.hudControl.setSpeed * units_per_mps + 0.5)
    displayed = int(stock.speed * units_per_mps + 0.5)
    request = self._select_stock_cruise_button(CC, CS, target, displayed)
    starting = request == Buttons.RES_ACCEL and not self._cruise_activation_latched and (
      (CC.enabled and not stock.enabled) or (not CC.enabled and CS.out.activateCruise))
    if starting:
      self._cruise_activation_latched = 1
    if CS.out.brakePressed or CS.out.gasPressed:
      self._cruise_activation_latched = 0

    speed_changed = abs(self._last_cluster_set_speed - displayed) > 0
    self._last_cluster_set_speed = displayed
    if request == Buttons.NONE:
      self._stock_button_burst = 0
      return Buttons.NONE

    return self._pace_stock_cruise_press(request, starting, speed_changed, CS.cruise_buttons[-1], CC.cruiseControl.resume)

  def _pace_stock_cruise_press(self, request, starting, speed_changed, driver_button, resume_requested):
    # KYD: finish the current burst and observe the cooldown before another press.
    driver_pressed = driver_button != Buttons.NONE
    burst_complete = abs(self._stock_button_burst) >= self._stock_press_limit
    if driver_pressed or burst_complete or speed_changed:
      self.last_button_frame = self.frame
      self._stock_button_cooldown = self._stock_press_pause if driver_pressed or burst_complete else 7
      self._stock_button_burst = 0

    wait_complete = self.frame - self.last_button_frame > self._stock_button_cooldown
    resume_tick = resume_requested and self.frame % 2 == 0
    if wait_complete or starting or resume_tick:
      self._stock_button_burst += 1 if request == Buttons.RES_ACCEL else -1
      return request
    self._stock_button_burst = 0
    return Buttons.NONE

  def _select_stock_cruise_button(self, CC, CS, target, displayed):
    if CC.enabled and CS.out.cruiseState.enabled:
      if CC.cruiseControl.resume or displayed < target and displayed < 160:
        return Buttons.RES_ACCEL
      if target < displayed and displayed >= 31:
        return Buttons.SET_DECEL
      return Buttons.NONE

    activation_requested = CC.enabled or CS.out.activateCruise
    can_activate = CC.hudControl.leadVisible or CS.out.vEgo * CV.MS_TO_KPH > 10.0
    return Buttons.RES_ACCEL if activation_requested and can_activate and self._cruise_activation_latched == 0 else Buttons.NONE


# KYD: Kisa cruise and the platform-specific longitudinal jerk profile.
class KydLongitudinalProfile:
  def __init__(self):
    self.params = Params()
    self.jerk = 0.0
    self.jerk_u = self.jerk_l = 0.0
    self.cb_upper = self.cb_lower = 0.0
    self.jerk_u_min = 0.5
    self.kisa_cruise_mode = 1
    self.kisa_cruise_accel = 0.0
    self.kisa_cruise_decel = self.params.get("KisaCruiseDecel", return_default=True)
    self.kisa_turn_decel = self.params.get("KisaTurnDecel", return_default=True)
    self.timer = 0

  def advance(self, CP, CC, CS, accel, actuators, hud_control, stopping):
    state = actuators.longControlState
    self.jerk = self._requested_jerk(state, CS.out.aEgo, actuators)
    self._set_comfort_limits(state, CP.flags, accel)
    self._advance_kisa_target(CC, CS, hud_control.atcDistance, stopping, accel, actuators.aTarget)

  def _requested_jerk(self, state, measured_accel, actuators):
    if state == LongCtrlState.stopping:
      return self.jerk_u_min / 2 - measured_accel
    return actuators.jerk if state == LongCtrlState.pid else 0.0

  def _set_comfort_limits(self, state, flags, accel):
    self.cb_upper = self.cb_lower = 0.0
    max_jerk = 5.0
    if state == LongCtrlState.off:
      self.jerk_u = self.jerk_l = max_jerk
      return

    self.jerk_u = min(max(self.jerk_u_min, self.jerk * 2.0), max_jerk)
    self.jerk_l = min(max(1.0, -self.jerk * 4.0), max_jerk)
    if not flags & HyundaiFlags.CANFD:
      accel_band = accel * 0.2
      self.cb_upper = np.clip(0.9 + accel_band, 0, 1.2)
      self.cb_lower = np.clip(0.8 + accel_band, 0, 1.2)

  def _advance_kisa_target(self, CC, CS, turn_distance, stopping, accel, requested_accel):
    self.timer += 1
    if self.timer % int(3.0 / DT_CTRL) == 0:
      self.timer = 0
      self.kisa_cruise_decel = self.params.get("KisaCruiseDecel", return_default=True)
      self.kisa_turn_decel = self.params.get("KisaTurnDecel", return_default=True)
    if self.kisa_turn_decel >= 0 and 0 < turn_distance < 500:
      self.kisa_cruise_decel = max(self.kisa_cruise_decel, self.kisa_turn_decel)

    adjusting = (CS.out.kisaCruise > 0 and not CC.cruiseControl.override and
                 CS.softHoldActive == 0 and not stopping and CS.out.vEgo > 10 / 3.6)
    if adjusting and not self.kisa_cruise_decel < 0:
      self.kisa_cruise_mode = 2
      speed_limit_accel = min(accel, -self.kisa_cruise_decel * 0.01)
      self.kisa_cruise_accel = max(speed_limit_accel, self.kisa_cruise_accel - DT_CTRL)
    elif adjusting and (requested_accel > -0.1 or accel > -0.1):
      self.kisa_cruise_mode = 1
      self.kisa_cruise_accel = 0.0
    else:
      self.kisa_cruise_mode = 0
      self.kisa_cruise_accel = CS.out.aEgo
