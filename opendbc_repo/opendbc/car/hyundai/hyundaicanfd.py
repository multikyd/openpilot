import copy
import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.crc import CRC8H2F, CRC16_XMODEM, mk_crc8_fun
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExtFlags
from openpilot.common.params import Params
from opendbc.car.common.conversions import Conversions as CV
from openpilot.cereal import log

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire


# KYD: use the shared 0x2F CRC table with register init and xor-out both 0xFF.
hyundai_crc8 = mk_crc8_fun(CRC8H2F, init_crc=0, xor_out=0xFF)


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering and Params().get("HyundaiCameraCruiseMode") == 0:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam

# 160: ADRV_0x160
# 1da: ADRV_0x1da
# 1ea: ADRV_0x1ea
# 200: ADRV_0x200
# 345: ADRV_0x345
# 1fa: FR_CMR_02_100ms
# 12a: LFA
# 1e0: LFAHDA_CLUSTER
# 11a:
# 1b5:
# 1a0: SCC_CONTROL

# CAN LIST (ACAN)
# 160: ADRV_0x160
# 51: ADRV_0x51
# 180: CAM_0x180
# ...
# 185: CAM_0x185
# 1b6: CAM_0x1b6
# ...
# 1b9: CAM_0x1b9
# 1fb: CAM_0x1fb
# 2a2 - 2a4
# 2bb - 2be
# LKAS
# 201 - 2a0



def _pack_camera_mdps(packer, bus, state, angle_control, hands_on_window):
  fields = copy.copy(state.mdps_info)
  if angle_control:
    if state.lfa_alt_info is not None:
      fields["ANGLE_ASSIST_STATUS"] = state.lfa_alt_info["ANGLE_CONTROL_STATE"]
  elif state.lfa_info is not None:
    fields["LANE_ASSIST_STATE"] = int(state.lfa_info["STEER_REQUESTED"] == 1)
  if hands_on_window:
    fields["MDPS_StrTqSnsrVal"] += 220
  return packer.make_can_msg("MDPS", bus, fields)


def _pack_camera_hands_on(packer, bus, captured, hands_on_window):
  # KYD: refresh the touch-sensor CRC when overriding fields in the captured frame.
  fields = copy.copy(captured)
  if hands_on_window:
    fields.update(HANDS_ON_CODE=3, TOUCH_SENSOR_A=50, TOUCH_SENSOR_B=50, TOUCH_CRC8_RAW=0)
    preview = packer.make_can_msg("HOD_FD_01_100ms", 0, fields)
    fields["TOUCH_CRC8_RAW"] = hyundai_crc8(preview[1][1:8])
  return packer.make_can_msg("HOD_FD_01_100ms", bus, fields)


# KYD: camera-SCC platforms can use torque or angle steering messages.
def create_steering_messages_camera_scc(frame, packer, CP, CAN, CC, lat_active, apply_steer, CS, apply_angle, max_torque, angle_control):

  emergency_steering = CS.adrv_info_161 is not None and CS.adrv_info_161["ALERTS_1"] in (
    11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26)
  hands_on_window = frame % 1000 < 40
  ret = [_pack_camera_mdps(packer, CAN.CAM, CS, angle_control, hands_on_window)]
  if frame % 10 == 0 and CS.steer_touch_info is not None:
    ret.append(_pack_camera_hands_on(packer, CAN.CAM, CS.steer_touch_info, hands_on_window))

  if angle_control:
    if emergency_steering:
      values = copy.copy(CS.lfa_alt_info)
    else:
      values = {} #CS.lfa_alt_info
      values["ANGLE_CONTROL_STATE"] = 2 if CC.latActive else 1
      values["STEER_ANGLE_REQUEST"] = -apply_angle
      values["ANGLE_TORQUE_LIMIT"] = max_torque if CC.latActive else 0
    ret.append(packer.make_can_msg("LFA_ALT", CAN.ECAN, values))

    values = copy.copy(CS.lfa_info)
    if not emergency_steering:
      values["LKA_OptUsmSta"] = 0
      values["LANE_ASSIST_INDICATOR"] = 2 if CC.latActive else 1
      values["StrTqReqVal"] = -1024  # apply_steer,
      values["LKA_SysWrn"] = 0 # LKA_ASSIST
      values["STEER_REQUESTED"] = 0  # 1 if lat_active else 0,
      values["LANE_SAFETY_MENU"] = 0  # hide LKAS settings
      values["LANE_ASSIST_STATE"] = 3 if CC.latActive else 0  # this changes sometimes, 3 seems to indicate engaged
      values["STEERING_BYTE_8"] = 0  #STEER_MODE, NEW_SIGNAL_2
      values["STEER_ANGLE_REQUEST"] = -25.6 #-apply_angle,
      values["ANGLE_CONTROL_STATE"] = 0 #2 if lat_active else 1,
      values["ANGLE_TORQUE_LIMIT"] = 0 #max_torque if lat_active else 0,
      values["RAW_BIT_75_WIDTH_4"] = 10

  else:
    values = {
      "LKA_OptUsmSta": 2,
      "LANE_ASSIST_INDICATOR": 2 if lat_active else 1,
      "StrTqReqVal": apply_steer,
      "STEER_REQUESTED": int(bool(lat_active)),
      "STEERING_BYTE_8": 0,
      "LANE_SAFETY_MENU": 0,
      "LANE_ASSIST_STATE": 0,
      "Damping_Gain": 0 if lat_active else 100,
    }

  ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret

def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_steer, apply_angle, max_torque, angle_control):

  ret = []
  damping = 9 if angle_control else 3 if enabled else 100
  if angle_control:
    values = {
      "LKA_OptUsmSta": 0,
      "LANE_ASSIST_INDICATOR": 2 if enabled else 1,
      "StrTqReqVal": 0,  # apply_steer,
      "LKA_SysWrn": 0, # LKA_ASSIST
      "STEER_REQUESTED": 0,  # 1 if lat_active else 0,
      "LANE_SAFETY_MENU": 0,  # hide LKAS settings
      "LANE_ASSIST_STATE": 3 if lat_active else 0,  # this changes sometimes, 3 seems to indicate engaged
      "STEERING_BYTE_8": 0,  #STEER_MODE, NEW_SIGNAL_2
      "STEER_ANGLE_REQUEST": -apply_angle,
      "ANGLE_CONTROL_STATE": 2 if lat_active else 1,
      "ANGLE_TORQUE_LIMIT": max_torque if lat_active else 0,

      # test for EV6PE
      "RAW_BIT_75_WIDTH_4": 10, #2,
      "Damping_Gain": damping,
      "RAW_BIT_231_WIDTH_8": 146,
      "RAW_BIT_239_WIDTH_8": 1,
      "RAW_BIT_247_WIDTH_8": 255,
      "RAW_BIT_255_WIDTH_8": 255,
    }
  else:
    values = {
      "LKA_OptUsmSta": 2,
      "LANE_ASSIST_INDICATOR": 2 if enabled else 1,
      "StrTqReqVal": apply_steer,
      "Damping_Gain": damping,
      "STEER_REQUESTED": 1 if lat_active else 0,
      #"STEER_MODE": 0,
      "LANE_SAFETY_MENU": 0,  # hide LKAS settings
      "LKA_SysWrn": 0,
      "STEERING_BYTE_8": 0,
    }

  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    if not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value):
      # KYD: LKAS uses the upstream damping name at byte 8. LKAS_ALT also has a separate byte 13.
      lkas_values = {name: value for name, value in values.items() if name not in ("STEERING_BYTE_8", "Damping_Gain")}
      lkas_values["Damping_Gain"] = values["STEERING_BYTE_8"]
      if lkas_msg == "LKAS_ALT":
        lkas_values["ALT_STEERING_DAMPING"] = damping
      ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, lkas_values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret

def create_suppress_lfa(packer, CAN, CS):
  # KYD: prefer the 0x362 camera frame when both layouts are present.
  for message, cache in (("CAM_0x362", "msg_0x362"), ("CAM_0x2a4", "msg_0x2a4")):
    factory_frame = getattr(CS, cache)
    if factory_frame is not None:
      values = copy.copy(factory_frame)
      values.update({
        "COUNTER": factory_frame["COUNTER"],
        "SET_ME_0": 0,
        "SET_ME_0_2": 0,
        "LEFT_LANE_LINE": 0,
        "RIGHT_LANE_LINE": 0,
      })
      return [packer.make_can_msg(message, CAN.ACAN, values)]
  return []


def create_buttons(packer, CP, CAN, cnt, btn):
  # KYD: this button frame always goes to ECAN.
  return packer.make_can_msg("CRUISE_BUTTONS", CAN.ECAN, {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  })


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # TODO: why do we copy different values here?
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)

def create_lfahda_cluster(packer, CS, CAN, long_active, lat_active):

  if CS.lfahda_cluster_info is not None:
    values = {} #
    values["HDA_CONTROL_MODE"] = 2 if long_active else 0
    values["LFA_ICON"] = 2 if lat_active else 0

    # 
  else:
    return []
  return [packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)]


def _camera_scc_request(requested, previous_accel, accel, override, profile):
  if profile.kisa_cruise_mode == 1:
    return False, 4 if requested else 0, 0, 0

  mode = (2 if override else 1) if requested else 0
  if not requested or override:
    return requested, mode, 0, 0
  if profile.kisa_cruise_mode == 2:
    previous_accel = accel = profile.kisa_cruise_accel

  max_accel_change = 5 / 50
  ramped = np.clip(accel, previous_accel - max_accel_change, previous_accel + max_accel_change)
  return requested, mode, ramped, accel


# KYD: overlay longitudinal requests on the stock camera SCC frame.
def create_acc_control_scc2(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, hyundai_jerk, CS):
  hold = CS.softHoldActive
  requested = (enabled or hold > 0) and CS.paddle_button_prev == 0
  active, mode, limited_accel, raw_accel = _camera_scc_request(requested, accel_last, accel, gas_override, hyundai_jerk)
  values = copy.copy(CS.cruise_info)
  values.update({
    "ACCMode": mode,
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping or hold > 0 else 0,
    "aReqValue": limited_accel,
    "aReqRaw": raw_accel,
    "VSetDis": set_speed,
    "JerkLowerLimit": hyundai_jerk.jerk_l if active else 1,
    "JerkUpperLimit": 2.0 if stopping or hold else hyundai_jerk.jerk_u,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
    "NAV_CRUISE_STATE": 1 if active else 0,
    "NAV_CRUISE_SETTING": 2,
    "ACC_DRIVE_MODE": 0,
    "SCC_ObjSta": (1 if values["ACC_ObjRelSpd"] > 0 else 2) if hud_control.leadVisible else 0,
    "ACC_DRIVER_WARNING": 0,
    "NEW_SIGNAL_15": CS.out.vEgo * 1.0 + 4.0,
  })
  if values["ACC_DISPLAY_STATE"] != 5:  # Preserve the factory front-car departure notice.
    values["ACC_DISPLAY_STATE"] = 4 if stopping and CS.out.aEgo > -0.3 else 0

  values.update(ACC_TAKEOVER_REQUEST=0, NEW_SIGNAL_1=0, ACC_ACCEL_BAND_HIGH=0.0, ACC_ACCEL_BAND_LOW=0.0, ZEROS_7=1)
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control, jerk_u, jerk_l, CS):

  enabled = enabled or CS.softHoldActive > 0
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping or CS.softHoldActive > 0 else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    #"JerkLowerLimit": jerk if enabled else 1,
    #"JerkUpperLimit": 3.0,
    "JerkLowerLimit": jerk_l if enabled else 1,
    "JerkUpperLimit": jerk_u,

    "ACC_ObjDist": 1,
    #"ObjValid": 0,
    #"OBJ_STATUS": 2,
    "NAV_CRUISE_STATE": 0,
    "NAV_CRUISE_SETTING": 2,
    "ACC_DRIVE_MODE": 0,
    #"SET_ME_3": 0x3,
    "ACC_LEAD_LATERAL": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars, # + 5,
    "ACC_DISPLAY_STATE": 4 if stopping and CS.out.cruiseState.standstill else 0,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, frame, left_blink, right_blink):
  # KYD: send SPAS1 before SPAS2, with left taking precedence.
  command = 3 if left_blink else 4 if right_blink else 0
  bus = CAN.ECAN
  return [
    packer.make_can_msg("SPAS1", bus, {}),
    packer.make_can_msg("SPAS2", bus, {"BLINKER_CONTROL": command}),
  ]


def create_fca_warning_light(CP, packer, CAN, frame):
  ret = []
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    return ret

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
      #'DATA102': 1,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret

# KYD: relay the camera TCS frame using the current ACC request.
def create_tcs_messages(packer, CAN, CS):
  if CS.tcs_info_373 is None:
    return []

  values = copy.copy(CS.tcs_info_373)
  values["DriverBraking"] = 0
  values["DriverBrakingLowSens"] = 0
  values["NEW_SIGNAL_1"] = 0 if values["ACC_REQ"] == 1 else 1
  return [packer.make_can_msg("TCS", CAN.CAM, values)]


def forward_button_message(packer, CAN, frame, CS, cruise_button, MainMode_ACC_trigger, LFA_trigger):
  # KYD: retain driver input when forwarding the camera's button frame.
  if frame % 2 != 0 or CS.cruise_buttons_msg is None:
    return []

  values = copy.copy(CS.cruise_buttons_msg)
  if values["CRUISE_BUTTONS"] == 0:
    values["CRUISE_BUTTONS"] = cruise_button
  if not MainMode_ACC_trigger > 0 and LFA_trigger > 0:
    values["LDA_BTN"] = 1

  return [packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values)]


def _make_ccnc_values(values, CS, lat_active, frame, hud_control, lane_line=True, corner_fields=None):
  if lane_line:
    curvature = round(CS.out.steeringAngleDeg / 3)
    values["LANE_CURVATURE_RAW"] = (min(abs(curvature), 15) + (-1 if curvature < 0 else 0)) if lat_active else 0
    values["NEW_SIGNAL_20"] = 1 if curvature < 0 and lat_active else 0

    md = CS.MD
    if md is not None:
      desire = md.meta.desire.raw
      if desire == 1:
        values['LANE_CHANGE_PHASE'] = 1
        values["LANE_CURVATURE_RAW"] = 15
        values["NEW_SIGNAL_20"] = 0

      elif desire == 2:
        values['LANE_CHANGE_PHASE'] = 2
        values["LANE_CURVATURE_RAW"] = 15
        values["NEW_SIGNAL_20"] = 1

      elif desire == 3:
        values['LANE_CHANGE_PHASE'] = 3

      elif desire == 4:
        values['LANE_CHANGE_PHASE'] = 4

  # KYD: 0x1EA and 0x162 expose their corner fields with distinct DBC names.
  if corner_fields is None:
    corner_fields = (
      ('FRONT_LEFT_OBJECT_STATE', 'FRONT_LEFT_OBJECT_RANGE'),
      ('FRONT_RIGHT_OBJECT_STATE', 'FRONT_RIGHT_OBJECT_RANGE'),
      ('REAR_LEFT_OBJECT_STATE', 'REAR_LEFT_OBJECT_RANGE'),
      ('REAR_RIGHT_OBJECT_STATE', 'REAR_RIGHT_OBJECT_RANGE'),
    )
  if corner_fields:
    for status_key, distance_key in corner_fields:
      if values[status_key] >= 4 and values[distance_key] != 0:
        values[status_key] = 1

    disp_dist = 30.0
    min_dist = 10.0
    max_interval = 100
    t = 1.0
    def apply_one(detect_key, dist_key):
      dist = values.get(dist_key, 0.0)
      if dist <= min_dist:
        return
      d = min(dist, disp_dist)
      interval = int((1 + (max_interval - 1) * (d / disp_dist)) * t)
      interval = max(1, min(interval, max_interval))
      blink = (frame // interval) & 1
      values[detect_key] = 2 - blink
      values[dist_key] = min_dist

    for status_key, distance_key in corner_fields[-2:]:
      apply_one(status_key, distance_key)

def ccnc_lane_color(packed, visible, departure, ready, ready_valid, frame):
  """Keep departure/centre-line priority; mirror fresh OEM readiness as green."""
  if departure:
    return 4 if (frame // 50) % 2 == 0 else 1
  if not visible:
    return 0
  color = 4 if packed // 10 == 2 else 2
  if packed // 10 == 2 or packed % 10 in (3, 8):
    return color
  return 6 if ready_valid and ready else color


# KYD: forward CCNC display frames using their per-message schedules.
def create_ccnc_messages(CP, packer, CAN, frame, CC, CS, hud_control, disp_angle, left_lane_warning, right_lane_warning, enable_corner_radar):
  ret = []
  md = CS.MD
  desire = 0
  lane_changing = 0
  if md is not None:
    desire = md.meta.desire.raw
    desire_state = md.meta.desireState
    if len(desire_state) > 4:
      if desire_state[1] > 0.8: lane_changing = 1
      if desire_state[2] > 0.8: lane_changing = 2
      if desire_state[3] > 0.8: lane_changing = 3
      if desire_state[4] > 0.8: lane_changing = 4

  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    HDA_CntrlModSta = 0
    if CS.lfahda_cluster_info is not None:
      HDA_CntrlModSta = CS.lfahda_cluster_info["HDA_CONTROL_MODE"]

    if frame % 2 == 0:
      if CS.adrv_info_160 is not None:
        values = copy.copy(CS.adrv_info_160)
        # values["SET_ME_2"] = 0x2
        # values["SET_ME_FF"] = 0xff
        # values["SET_ME_FC"] = 0xfc
        # values["SET_ME_9"] = 0x9
        values["RAW_BIT_102_WIDTH_1"] = 0
        ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))

      if CS.cruise_buttons_msg is not None:
        values = copy.copy(CS.cruise_buttons_msg)
        if CS.lfahda_cluster_info is not None and CS.lfahda_cluster_info["LFA_ICON"] == 0 and 0 < frame % 200 < 12:
          values["LDA_BTN"] = 1

        if CC.enabled and CS.MainMode_ACC:
          if CS.ACCMode in [0, 4] and 10 < frame % 200 < 22:
            values["CRUISE_BUTTONS"] = 2
        elif CC.enabled and not CS.MainMode_ACC and 10 < frame % 200 <= 16 and CS.out.vEgo > 3.:
          values["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
        else:
          values["ADAPTIVE_CRUISE_MAIN_BTN"] = 0

        ret.append(packer.make_can_msg(CS.cruise_btns_msg_canfd, CAN.CAM, values))


    if frame % 5 == 0:
      lat_active = CC.latActive
      if CS.adrv_info_161 is not None:
        main_enabled = CS.out.cruiseState.available
        cruise_enabled = CC.enabled
        lat_enabled = CS.out.latEnabled
        nav_active = hud_control.guidanceLevel > 1

        hdp_use = int(Params().get("StockHudAssistDisplayMode"))
        hdp_active = False
        if hdp_use == 1:
            hdp_active = cruise_enabled and nav_active
        elif hdp_use == 2:
            hdp_active = cruise_enabled

        values = copy.copy(CS.adrv_info_161)

        values["SETSPEED"] = (6 if hdp_active else 3 if cruise_enabled else 1) if main_enabled else 0
        values["SETSPEED_HUD"] = (5 if hdp_active else 3 if cruise_enabled else 1) if main_enabled else 0
        set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
        values["SETSPEED_SPEED"] = int(set_speed_in_units + 0.5)

        values["DISTANCE"] = 4 if hdp_active else hud_control.leadDistanceBars
        values["DISTANCE_LEAD"] = 2 if cruise_enabled and hud_control.leadVisible else 1 if main_enabled and hud_control.leadVisible else 0
        values["DISTANCE_CAR"] = 3 if hdp_active else 2 if cruise_enabled else 1 if main_enabled else 0
        values["DISTANCE_SPACING"] = 5 if hdp_active else 1 if cruise_enabled else 0

        values["TARGET"] = 1 if main_enabled else 0
        values["TARGET_DISTANCE"] = int(hud_control.leadDistance)

        values["BACKGROUND"] = 6 if CS.paddle_button_prev > 0 else 1 if cruise_enabled else 3 if main_enabled else 7
        values["CENTERLINE"] = 1 if HDA_CntrlModSta > 0 else 0 #lat_enabled else 0
        values["CAR_CIRCLE"] = 2 if hdp_active else 1 if cruise_enabled else 0

        values["NAV_ICON"] = 2 if nav_active else 0
        values["HDA_ICON"] = 5 if hdp_active else 2 if cruise_enabled else 1 if main_enabled else 0
        values["LFA_ICON"] = 5 if hdp_active else 2 if lat_active else 1 if lat_enabled else 0
        values["LKA_ICON"] = 4 if lat_active else 3 if lat_enabled else 0
        values["FCA_ALT_ICON"] = 0

        if values["ALERTS_2"] in [1, 2, 5, 6, 10, 21, 22]:
          values["ALERTS_2"] = 0
          values["DAW_ICON"] = 0

        values["SOUNDS_1"] = 0
        values["SOUNDS_2"] = 0
        values["SOUNDS_4"] = 0

        if values["ALERTS_3"] in [3, 4, 13, 17, 19, 26, 7, 8, 9, 10]:
          values["ALERTS_3"] = 0
          values["SOUNDS_3"] = 0

        if values["ALERTS_5"] in [1, 2, 3, 4, 5]:
          values["ALERTS_5"] = 0

        if values["ALERTS_5"] in [11] and CS.softHoldActive == 0:
          values["ALERTS_5"] = 0

        curvature = round(CS.out.steeringAngleDeg / 3)

        values["LANELINE_CURVATURE"] = (min(abs(curvature), 15) + (-1 if curvature < 0 else 0)) if lat_active else 0
        values["LANE_CURVATURE_SIGN"] = 1 if curvature < 0 and lat_active else 0

        ready_valid = bool(CS.out.oemLaneChangeStateValid)
        values["LANELINE_LEFT"] = ccnc_lane_color(
          CS.out.leftLaneLine, hud_control.leftLaneVisible, hud_control.leftLaneDepart,
          CS.out.leftOemLaneChangeReady, ready_valid, frame)
        values["LANELINE_RIGHT"] = ccnc_lane_color(
          CS.out.rightLaneLine, hud_control.rightLaneVisible, hud_control.rightLaneDepart,
          CS.out.rightOemLaneChangeReady, ready_valid, frame)
        #values["LANELINE_LEFT_POSITION"] = 15
        #values["LANELINE_RIGHT_POSITION"] = 15

        values["LCA_LEFT_ARROW"] = 2 if CS.out.leftBlinker else 0
        values["LCA_RIGHT_ARROW"] = 2 if CS.out.rightBlinker else 0

        values["LCA_LEFT_ICON"] = 1 if CS.out.leftBlindspot else 2
        values["LCA_RIGHT_ICON"] = 1 if CS.out.rightBlindspot else 2

        values["LANE_LEFT"] = 1 if desire in (1, 3) else 0
        values["LANE_RIGHT"] = 1 if desire in (2, 4) else 0

        ret.append(packer.make_can_msg("CCNC_0x161", CAN.ECAN, values))

      if CS.adrv_info_200 is not None:
        values = copy.copy(CS.adrv_info_200)
        #values["TauGapSet"] = hud_control.leadDistanceBars
        ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

      if CS.adrv_info_1ea is not None:
        values = copy.copy(CS.adrv_info_1ea)
        #values["SET_ME_1C"] = 8
        #values["ADRV_HDA_STATE"] = 1
        if lane_changing == 3:
          values['LEFT_BLINKER_HOLD'] = 1
        elif lane_changing == 4:
          values['RIGHT_BLINKER_HOLD'] = 1

        _make_ccnc_values(values, CS, lat_active, frame, hud_control)

        ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

      if CS.adrv_info_162 is not None:
        values = copy.copy(CS.adrv_info_162)
        if hud_control.leadDistance > 0:
          values["LEAD_DISTANCE"] = hud_control.leadDistance
          #values["LEAD_ICON_CODE"] = 11 if hud_control.leadRelSpeed > -0.1 else 12  # bicycle
          #values["LEAD_ICON_CODE"] = 5 if hud_control.leadRelSpeed > -0.1 else 6 # truck
          ff_type = 3 if hud_control.leadRadar == 1 else 13
          values["LEAD_ICON_CODE"] = ff_type if hud_control.leadRelSpeed > -0.1 else ff_type + 1
          #values["FF_DETECT_LAT"] = - hud_control.leadDPath
        _make_ccnc_values(values, CS, lat_active, frame, hud_control, lane_line=False, corner_fields=(
      ('LEAD_LEFT', 'LEAD_LEFT_DISTANCE'),
      ('LEAD_RIGHT', 'LEAD_RIGHT_DISTANCE'),
      ('LEAD_LEFT_REAR_STATUS', 'LEAD_LEFT_REAR_DISTANCE'),
      ('LEAD_RIGHT_REAR_STATUS', 'LEAD_RIGHT_REAR_DISTANCE'),
        ))

        """
        values["FAULT_FCA"] = 0
        values["FAULT_LSS"] = 0
        values["FAULT_LFA"] = 0
        values["FAULT_LCA"] = 0
        values["FAULT_DAS"] = 0
        values["FAULT_HDA"] = 0
        """

        if (left_lane_warning and not CS.out.leftBlinker) or (right_lane_warning and not CS.out.rightBlinker):
          values["VIBRATE"] = 1
        ret.append(packer.make_can_msg("CCNC_0x162", CAN.ECAN, values))

    if frame % 20 == 0:
      if CS.adrv_info_345 is not None:
        values = copy.copy(CS.adrv_info_345)
        # values['SET_ME_15'] = 0x15
        ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

    if frame % 100 == 0:
      if CS.adrv_info_1da is not None:
        values = copy.copy(CS.adrv_info_1da)
        # values['SET_ME_22'] = 0x22
        # values['SET_ME_41'] = 0x41
        ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

    if enable_corner_radar > 0:
      if HDA_CntrlModSta == 0:
        if frame % 500 in [10,20,30]:
          values = {
            'RAW_BIT_7_WIDTH_8': 0,
            'RAW_BIT_15_WIDTH_8': 0,
            'RAW_BIT_23_WIDTH_8': 0x80,
            'RAW_BIT_31_WIDTH_8': 0x8A,
            'RAW_BIT_39_WIDTH_8': 0x32,
            'RAW_BIT_47_WIDTH_8': 0x30,
            'RAW_BIT_55_WIDTH_8': 0x01,
            'RAW_BIT_63_WIDTH_8': 0x00,
          }
          ret.append(packer.make_can_msg("FRAME_4B9", CAN.CAM, values))
        elif frame % 500 in [40,50,60]:
          values = {
            'RAW_BIT_7_WIDTH_8': 0xff,
            'RAW_BIT_15_WIDTH_8': 0xff,
            'RAW_BIT_23_WIDTH_8': 0xff,
            'RAW_BIT_31_WIDTH_8': 0xff,
            'RAW_BIT_39_WIDTH_8': 0xff,
            'RAW_BIT_47_WIDTH_8': 0xff,
            'RAW_BIT_55_WIDTH_8': 0xff,
            'RAW_BIT_63_WIDTH_8': 0xff,
          }
          ret.append(packer.make_can_msg("FRAME_4B9", CAN.CAM, values))
      if False:
        if CS.hda_info_4a3 is not None:
          values = copy.copy(CS.hda_info_4a3)
          values["ROAD_LINK_CLASS"] = 1
          values["ROAD_CONTEXT_LIMIT"] = 100
          ret.append(packer.make_can_msg("ROAD_CONTEXT_4A3", CAN.CAM, values))

  return ret

def create_adrv_messages(CP, packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  if not CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {}

    ret.extend(create_fca_warning_light(CP, packer, CAN, frame))
    if frame % 5 == 0:
      values = {
        'SET_ME_1C': 0x8,
        'ADRV_HDA_STATE': 0x1,
        #'SET_ME_1C': 0x1c,
        'SET_ME_FF': 0xff,
        #'SET_ME_TMP_F': 0xf,
        #'SET_ME_TMP_F_2': 0xf,
        #'DATA26': 1,  #1
        #'DATA32': 5,  #5
      }
      ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

      values = {
        'SET_ME_E1': 0xe1,
        #'SET_ME_3A': 0x3a,
        'ADRV_GAP_SETTING' : 1,
        'RAW_BIT_35_WIDTH_2': 3,
      }
      ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

    if frame % 20 == 0:
      values = {
        'SET_ME_15': 0x15,
      }
      ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

    if frame % 100 == 0:
      values = {
        'SET_ME_22': 0x22,
        'SET_ME_41': 0x41,
      }
      ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret

def alt_cruise_buttons(packer, CP, CAN, buttons, cruise_btns_msg, cnt):
  cruise_btns_msg["CRUISE_BUTTONS"] = buttons
  cruise_btns_msg["COUNTER"] = (cruise_btns_msg["COUNTER"] + 1 + cnt) % 256
  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS_ALT", bus, cruise_btns_msg)
  
def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc
