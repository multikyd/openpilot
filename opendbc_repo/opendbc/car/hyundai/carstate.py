import ast
from collections import deque
import copy
from datetime import datetime
import math
from zoneinfo import ZoneInfo, ZoneInfoNotFoundError

import numpy as np

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs, DT_CTRL
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams, HyundaiExtFlags, HyundaiSafetyFlags
from opendbc.car.interfaces import CarStateBase

from opendbc.car.structs import car
from openpilot.common.params import Params


ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125

BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel, Buttons.LFA_BUTTON: ButtonType.lfaButton}

GearShifter = structs.CarState.GearShifter


class _VehicleClock:
  # KYD: the navigation region supplies the reference timezone for the CAN clock.
  _REGION_ZONES = {
    36: "Australia/Sydney",
    124: "America/Toronto",
    156: "Asia/Shanghai",
    250: "Europe/Paris",
    276: "Europe/Berlin",
    356: "Asia/Kolkata",
    392: "Asia/Tokyo",
    410: "Asia/Seoul",
    826: "Europe/London",
    840: "America/New_York",
  }
  _CLOCK_FIELDS = ("TIME_YEAR", "TIME_MONTH", "TIME_DAY", "HOURS", "MINUTES", "SECONDS")

  def __init__(self):
    self._country = None
    self._zone = None

  def observe_region(self, country):
    if country == self._country:
      return
    zone_name = self._REGION_ZONES.get(country)
    if zone_name is None:
      return
    try:
      zone = ZoneInfo(zone_name)
    except ZoneInfoNotFoundError:
      return
    self._country, self._zone = country, zone

  def timestamp_ms(self, frame):
    if self._zone is None:
      return None
    try:
      year, *local_fields = (int(frame[key]) for key in self._CLOCK_FIELDS)
      local_time = datetime(2000 + year, *local_fields, tzinfo=self._zone)
      return int(local_time.timestamp() * 1000)
    except (KeyError, TypeError, ValueError, OverflowError, OSError):
      return None


class Spas2ObserverParser(CANParser):
  """Observe ECAN SPAS2 without including its counter or availability in vehicle validity."""
  def __init__(self, dbc_name, messages, bus):
    super().__init__(dbc_name, messages, bus)
    self._spas2 = CANParser(dbc_name, [("SPAS2", math.nan)], bus)
    self.stock_spas2 = None

  def update(self, strings, sendcan=False):
    updated = super().update(strings, sendcan)
    if not sendcan and self._spas2.update(strings):
      # KYD: publish the counter and its validated ECAN receive time together.
      self.stock_spas2 = (self._spas2.ts_nanos["SPAS2"]["COUNTER"], int(self._spas2.vl["SPAS2"]["COUNTER"]))
    return updated


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.stock_spas2 = None
    self.softHoldActive = 0
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)

    self.gear_msg_canfd, gear_location = self._select_gear_signal(CP)
    gear_message, gear_signal = gear_location
    self.shifter_values = can_define.dv[gear_message][gear_signal]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}
    self.lfa_info = {}
    self.lfa_alt_info = {}
    self.lfahda_cluster_info = None
    self.adrv_info_161 = None
    self.adrv_info_200 = None
    self.adrv_info_1ea = None
    self.adrv_info_160 = None
    self.adrv_info_162 = None
    self.adrv_info_345 = None
    self.adrv_info_1da = None
    self.hda_info_4a3 = None
    self.cluster_speed_limit_info = None
    self.new_msg_4b4 = None
    self.tcs_info_373 = None
    self.mdps_info = {}
    self.steer_touch_info = {}

    self.cruise_buttons_msg = None
    self.msg_0x362 = None
    self.msg_0x2a4 = None
    self.wheel_touched = False

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

    self.main_enabled = True if Params().get("StartupEngagementMode") == 2 else False
    self.gear_shifter = GearShifter.drive
    self.i_pedel_stop = False

    self.totalDistance = 0.0
    self.speedLimitDistance = 0
    self.pcmCruiseGap = 0

    self.cruise_buttons_alt =  True if self.CP.carFingerprint in (CAR.HYUNDAI_CASPER, CAR.HYUNDAI_CASPER_EV) else False
    self.MainMode_ACC = False
    self.ACCMode = 0
    self.LFA_ICON = 0
    self.paddle_button_prev = 0

    self.lf_distance = 0
    self.rf_distance = 0
    self.lr_distance = 0
    self.rr_distance = 0

    self._set_kyd_frame_presence(ast.literal_eval(Params().get("DetectedCanFingerprint")))
    self._vehicle_clock = _VehicleClock()

  def _set_kyd_frame_presence(self, fingerprints):
    # KYD: the DBC defines the signals and the fingerprint identifies their buses.
    flags = self.CP.flags
    camera_scc = flags & (HyundaiFlags.CAMERA_SCC | HyundaiFlags.CANFD_CAMERA_SCC)
    scc_disabled = self.CP.openpilotLongitudinalControl and not camera_scc
    cruise_frames = () if scc_disabled else fingerprints[2 if camera_scc else 0]
    for name, address in (("SCC11", 0x420), ("SCC12", 0x421), ("SCC13", 0x50A), ("SCC14", 0x389)):
      setattr(self, name, address in cruise_frames)
    self.FCA11 = False
    self.FCA11_bus = Bus.cam

    self.HAS_LFA_BUTTON = 0x391 in fingerprints[0]
    self.CRUISE_SWITCH_3EF = 0x3EF in fingerprints[0]
    buses = CanBus(self.CP)
    frame_layouts = (
      (buses.CAM, (("CCNC_0x161", 0x161), ("CCNC_0x162", 0x162), ("ADRV_0x200", 0x200),
                   ("ADRV_0x1ea", 0x1EA), ("ADRV_0x160", 0x160), ("ADRV_0x345", 0x345),
                   ("ADRV_0x1DA", 0x1DA), ("LFAHDA_CLUSTER", 0x1E0))),
      (buses.ECAN, (("ROAD_CONTEXT_4A3", 0x4A3), ("CLU_SPD_LIM_INFO", 0x1FA), ("FRAME_4B4", 0x4B4),
                    ("GEAR", 0x45), ("GEAR_ALT", 0x40), ("HOD_FD_01_100ms", 0x2AF),
                    ("TIRE_MONITOR_3A0", 0x3A0), ("LOCAL_TIME", 0x4F0))),
      (buses.ACAN, (("CAM_0x362", 0x362), ("CAM_0x2a4", 0x2A4))),
    )
    for bus, frames in frame_layouts:
      for name, address in frames:
        setattr(self, name, address in fingerprints[bus])

  @staticmethod
  def _select_gear_signal(CP):
    # KYD: use fingerprint-based precedence for CAN FD, including the 0x45 gear frame.
    flags = CP.flags
    fd_message = "GEAR" if CP.extFlags & HyundaiExtFlags.CANFD_GEARS_69 else next(
      (message for flag, message in (
        (HyundaiFlags.EV, "ACCELERATOR"),
        (HyundaiFlags.CANFD_ALT_GEARS, "GEAR_ALT"),
        (HyundaiFlags.CANFD_ALT_GEARS_2, "GEAR_ALT_2"),
      ) if flags & flag), "GEAR_SHIFTER")
    if flags & HyundaiFlags.CANFD:
      return fd_message, (fd_message, "GEAR")

    for flag, location in (
      (HyundaiFlags.HYBRID | HyundaiFlags.EV, ("ELECT_GEAR", "Elect_Gear_Shifter")),
      (HyundaiFlags.CLUSTER_GEARS, ("CLU15", "CF_Clu_Gear")),
      (HyundaiFlags.TCU_GEARS, ("TCU12", "CUR_GR")),
      (HyundaiFlags.FCEV, ("EMS20", "HYDROGEN_GEAR_SHIFTER")),
    ):
      if flags & flag:
        return fd_message, location
    return fd_message, ("LVR12", "CF_Lvr_Gear")

  # KYD: decode tire pressures for the vehicle display.
  def _decode_tire_pressures(self, unit, fl, fr, rl, rr):
    factor = 0.72519 if unit == 1 else 0.1 if unit == 2 else 1 # 0:psi, 1:kpa, 2:bar
    tpms = car.CarState.TPMS.new_message()
    tpms.unit = unit
    tpms.fl = fl * factor
    tpms.fr = fr * factor
    tpms.rl = rl * factor
    tpms.rr = rr * factor
    return tpms

  def update(self, can_parsers) -> structs.CarState:

    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None
    self.stock_spas2 = getattr(cp, "stock_spas2", None)
    if any(int(c.safetyParam) & HyundaiSafetyFlags.STATIONARY_BLINKER_TEST for c in self.CP.safetyConfigs):
      self.stock_spas_mode = cp.vl["SPAS1"]["NEW_SIGNAL_2"]
      self.stock_spas_time = cp.ts_nanos["SPAS1"]["NEW_SIGNAL_2"] / 1e9

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if self.CP.flags & HyundaiFlags.CAMERA_SCC else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)


    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.yawRate = cp.vl["ESP12"]["YAW_RATE"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = self.main_enabled
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      self.main_enabled = ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.aReqValue = cp_cruise.vl["SCC12"]["aReqValue"]
      ret.radarDRel = cp_cruise.vl["SCC11"]["ACC_ObjDist"]
      ret.radarVRel = cp_cruise.vl["SCC11"]["ACC_ObjRelSpd"]
      ret.vSetDis = cp_cruise.vl["SCC11"]["VSetDis"]
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv

      ret.pcmCruiseGap = cp_cruise.vl["SCC11"]["TauGapSet"]

    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      self._read_classic_brake_status(ret, cp)

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
      ret.gearStep = cp.vl["ELECT_GEAR"]["GEAR_POSITION"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]
      ret.gearStep = cp.vl["LVR11"]["CF_Lvr_GearInf"]

    if not self.CP.carFingerprint in (CAR.HYUNDAI_NEXO):
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))
    else:
      ret.gearShifter = self._read_nexo_gear(cp)

    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR and (not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC):
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.enableBsm:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons, prev_main_buttons = self._read_classic_cruise_switches(ret, cp)
    self.mdps12 = copy.copy(cp.vl["MDPS12"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]


    if not self.CP.flags & HyundaiFlags.CC_ONLY_CAR:
      ret.tpms = self._decode_tire_pressures(
        cp.vl["TPMS11"]["UNIT"],
        cp.vl["TPMS11"]["PRESSURE_FL"],
        cp.vl["TPMS11"]["PRESSURE_FR"],
        cp.vl["TPMS11"]["PRESSURE_RL"],
        cp.vl["TPMS11"]["PRESSURE_RR"],
      )

    self._capture_classic_cruise_frames(cp_cruise, can_parsers)
    self._update_classic_cluster_speed(ret, cp.vl["CLU11"], speed_conv)
    self._update_classic_camera_limit(ret, cp)

    if prev_main_buttons == 0 and self.main_buttons[-1] != 0:
      self.main_enabled = not self.main_enabled

    return ret

  def _read_classic_brake_status(self, ret, parser):
    # KYD: Decode pedal override, hold and stability fields from the captured TCS frames.
    brake = parser.vl["TCS13"]
    stability = parser.vl["TCS11"]
    ret.brakePressed = brake["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = parser.vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = brake["PBRAKE_ACT"] == 1
    ret.espDisabled, ret.espActive = stability["TCS_PAS"] == 1, stability["ABS_ACT"] == 1
    ret.accFaulted = brake["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED
    ret.brakeLights = bool(brake["BrakeLight"] or ret.brakePressed)

  def _read_nexo_gear(self, parser):
    # KYD: Retain the last decoded NEXO gear when the selector reports an unknown code.
    selector_codes = {
      1546: GearShifter.drive,
      2314: GearShifter.neutral,
      2569: GearShifter.park,
      2566: GearShifter.reverse,
    }
    raw_gear = parser.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    next_gear = selector_codes.get(raw_gear, GearShifter.unknown)
    if next_gear != GearShifter.unknown and next_gear != self.gear_shifter:
      self.gear_shifter = next_gear
    return self.gear_shifter

  def _capture_classic_cruise_frames(self, cruise_parser, parsers):
    # KYD: retain only the OEM frames detected on this platform.
    for name, present in (("SCC11", self.SCC11), ("SCC12", self.SCC12),
                          ("SCC13", self.SCC13), ("SCC14", self.SCC14)):
      setattr(self, name.lower(), cruise_parser.vl[name] if present else None)
    self.fca11 = parsers[self.FCA11_bus].vl["FCA11"] if self.FCA11 else None

  def _update_classic_cluster_speed(self, ret, cluster, speed_conversion):
    # KYD: Include the fractional cluster speed when it falls in the valid range.
    whole_speed = cluster["CF_Clu_Vanz"]
    fraction = cluster["CF_Clu_VanzDecimal"]
    cluster_speed = whole_speed + fraction if 0. < fraction < 0.5 else whole_speed
    ret.vEgoCluster = cluster_speed * speed_conversion
    filtered_speed, _ = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = ret.vEgo / filtered_speed if filtered_speed > 3. and ret.vEgo > 3. else 1.0

  def _update_classic_camera_limit(self, ret, parser):
    is_camera_limit = False
    if self.CP.extFlags & HyundaiExtFlags.NAVI_CLUSTER.value:
      nav = parser.vl["Navi_HU"]
      reported_limit = nav["SpeedLim_Nav_Clu"]
      is_camera_limit = nav["SpeedLim_Nav_Cam"] == 1
      ret.speedLimit = reported_limit if reported_limit < 255 and is_camera_limit else 0
    else:
      ret.speedLimit = 0
      ret.speedLimitDistance = 0
    self._advance_camera_limit_distance(ret, is_camera_limit)

  # KYD: track the remaining distance for the camera speed limit.
  def _advance_camera_limit_distance(self, ret, speed_limit_cam):
    self.totalDistance += ret.vEgo * DT_CTRL
    camera_limit_active = ret.speedLimit > 0 and not ret.gasPressed and speed_limit_cam
    limit_end = self.totalDistance
    if camera_limit_active:
      limit_end = self.speedLimitDistance
      if limit_end <= self.totalDistance:
        limit_end = self.totalDistance + ret.speedLimit * 6
      limit_end = max(self.totalDistance + 1, limit_end)

    self.speedLimitDistance = limit_end
    ret.speedLimitDistance = limit_end - self.totalDistance

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_alt = can_parsers[Bus.alt] if Bus.alt in can_parsers else None

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1

    ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if self.TIRE_MONITOR_3A0:
      ret.tpms = self._decode_tire_pressures(
        cp.vl["TIRE_MONITOR_3A0"]["TIRE_PRESSURE_UNIT"],
        cp.vl["TIRE_MONITOR_3A0"]["TIRE_PRESSURE_FRONT_LEFT"],
        cp.vl["TIRE_MONITOR_3A0"]["TIRE_PRESSURE_FRONT_RIGHT"],
        cp.vl["TIRE_MONITOR_3A0"]["TIRE_PRESSURE_REAR_LEFT"],
        cp.vl["TIRE_MONITOR_3A0"]["TIRE_PRESSURE_REAR_RIGHT"],
      )

    # TODO: figure out positions
    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FL_16BIT"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FR_16BIT"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RL_16BIT"],
      cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RR_16BIT"],
    )
    ret.standstill = cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FL_16BIT"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_FR_16BIT"] <= STANDSTILL_THRESHOLD and \
                     cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RL_16BIT"] <= STANDSTILL_THRESHOLD and cp.vl["WHEEL_SPEEDS"]["WHEEL_SPEED_RR_16BIT"] <= STANDSTILL_THRESHOLD

    ret.brakeLights = ret.brakePressed or cp.vl["TCS"]["BRAKE_LAMP_STATE"] == 1 or ret.brakeHoldActive or self.i_pedel_stop

    ret.steeringRateDeg = cp.vl["STEERING_SENSORS"]["STEERING_RATE"]

    if self.CP.steerControlType == structs.CarParams.SteerControlType.angle:
      ret.steeringAngleDeg = cp.vl["MDPS"]["MDPS_ANGLE_SECONDARY"] * -1
    else:
      ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"] * -1

    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS"]["LANE_ASSIST_FAULT"] != 0 or cp.vl["MDPS"]["ANGLE_ASSIST_FAULT"] != 0

    self.mdps_info = copy.copy(cp.vl["MDPS"])
    if self.HOD_FD_01_100ms:
      self.steer_touch_info = cp.vl["HOD_FD_01_100ms"]
      self.wheel_touched = self.steer_touch_info["HOD_Dir_Status"] > 0
      ret.steerTouch = self.steer_touch_info["HANDS_ON_CODE"] > 0

    blinkers_info = cp.vl["BLINKERS"]  
    left_blinker_lamp = blinkers_info["LEFT_LAMP"] or blinkers_info["LEFT_LAMP_ALT"]
    right_blinker_lamp = blinkers_info["RIGHT_LAMP"] or blinkers_info["RIGHT_LAMP_ALT"]
    # Keep raw lamp edges separate from the held UI indication.
    self.left_lamp_raw = bool(left_blinker_lamp)
    self.right_lamp_raw = bool(right_blinker_lamp)
    self.lamp_feedback_ns = max(cp.ts_nanos.get("BLINKERS", {}).values(), default=0)
    if self.lamp_feedback_ns > 0 and 0 <= cp._last_update_nanos - self.lamp_feedback_ns <= 300_000_000:
      ret.leftBlinkerLamp = self.left_lamp_raw
      ret.rightBlinkerLamp = self.right_lamp_raw
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, left_blinker_lamp, right_blinker_lamp)

    if self.CP.enableBsm:
      cp_bsm = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value else cp
      bsm_info = cp_bsm.vl["ADAS_CMD_50_50ms"]
      ret.leftBlindspot = (bsm_info["BSM_LEFT_INDICATOR_RAW"] + bsm_info["BSM_LEFT_BIT30"] + bsm_info["BSM_LEFT_BIT138"]) > 0
      ret.rightBlindspot = (bsm_info["BSM_RIGHT_INDICATOR_RAW"] + bsm_info["BSM_RIGHT_BIT32"] + bsm_info["BSM_RIGHT_BIT141"]) > 0

    # cruise state
    if cp.vl[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"] in [Buttons.RES_ACCEL, Buttons.SET_DECEL] and self.CP.openpilotLongitudinalControl:
      self.main_enabled = True
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    ret.cruiseState.available = self.main_enabled
    if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
      self.MainMode_ACC = cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
      self.ACCMode = cp_cam.vl["SCC_CONTROL"]["ACCMode"]
      self.LFA_ICON = cp_cam.vl["LFAHDA_CLUSTER"]["LFA_ICON"]
      ret.aReqValue = cp_cam.vl["SCC_CONTROL"]["aReqValue"]
      ret.radarDRel = cp_cam.vl["SCC_CONTROL"]["ACC_ObjDist"]
      ret.radarVRel = cp_cam.vl["SCC_CONTROL"]["ACC_ObjRelSpd"]
      ret.vSetDis = cp_cam.vl["SCC_CONTROL"]["VSetDis"]

    if self.CP.openpilotLongitudinalControl:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      if self.MainMode_ACC:
        self.main_enabled = True
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      if cp_cruise_info.vl["SCC_CONTROL"]["MainMode_ACC"] == 1:
        ret.cruiseState.available = self.main_enabled = True
        ret.pcmCruiseGap = int(np.clip(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"], 1, 4))
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["ACC_DISPLAY_STATE"] >= 4
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])
      ret.brakeHoldActive = cp.vl["ESP_STATUS"]["AUTO_HOLD"] == 1 and cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] not in (1, 2)

    speed_limit_cam = False
    if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
      self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
      self.lfa_info = copy.copy(cp_cam.vl["LFA"])
      if self.CP.steerControlType == structs.CarParams.SteerControlType.angle:
        self.lfa_alt_info = copy.copy(cp_cam.vl["LFA_ALT"])

      if self.LFAHDA_CLUSTER:
        self.lfahda_cluster_info = cp_cam.vl["LFAHDA_CLUSTER"]
        
      corner = False
      self.adrv_info_161 = cp_cam.vl["CCNC_0x161"] if self.CCNC_0x161 else None
      self.adrv_info_162 = cp_cam.vl["CCNC_0x162"] if self.CCNC_0x162 else None
      if self.adrv_info_162 is not None:
        ret.leftLongDist = self.lf_distance = self.adrv_info_162["LEAD_LEFT_DISTANCE"]
        ret.rightLongDist = self.rf_distance = self.adrv_info_162["LEAD_RIGHT_DISTANCE"]
        self.lr_distance = self.adrv_info_162["LEAD_LEFT_REAR_DISTANCE"]
        self.rr_distance = self.adrv_info_162["LEAD_RIGHT_REAR_DISTANCE"]
        ret.leftLatDist = self.adrv_info_162["LEAD_LEFT_LATERAL"]
        ret.rightLatDist = self.adrv_info_162["LEAD_RIGHT_LATERAL"]
        corner = True
      self.adrv_info_200 = cp_cam.vl["ADRV_0x200"] if self.ADRV_0x200 else None
      self.adrv_info_1ea = cp_cam.vl["ADRV_0x1ea"] if self.ADRV_0x1ea else None
      if self.adrv_info_1ea is not None:
        if not corner:
          ret.leftLongDist = self.adrv_info_1ea["FRONT_LEFT_OBJECT_RANGE"]
          ret.rightLongDist = self.adrv_info_1ea["FRONT_RIGHT_OBJECT_RANGE"]
          self.lr_distance = self.adrv_info_1ea["REAR_LEFT_OBJECT_RANGE"]
          self.rr_distance = self.adrv_info_1ea["REAR_RIGHT_OBJECT_RANGE"]
          ret.leftLatDist = self.adrv_info_1ea["FRONT_LEFT_OBJECT_OFFSET"]
          ret.rightLatDist = self.adrv_info_1ea["FRONT_RIGHT_OBJECT_OFFSET"]
          corner = True
      if corner:
        left_block = True if 0 < ret.leftLongDist < 7.0 or 0 < self.lr_distance < 7.0 else False
        right_block = True if 0 < ret.rightLongDist < 7.0 or 0 < self.rr_distance < 7.0 else False
        if left_block:
          ret.leftBlindspot = True
        if right_block:
          ret.rightBlindspot = True

      lane_colors = self.adrv_info_161
      lane_change = self.adrv_info_1ea
      color_stamp = cp_cam.ts_nanos.get("CCNC_0x161", {}).get("COUNTER", 0)
      state_stamp = cp_cam.ts_nanos.get("ADRV_0x1ea", {}).get("COUNTER", 0)
      now = cp_cam._last_update_nanos
      ret.oemLaneChangeStateValid = bool(
        lane_colors is not None and lane_change is not None and
        color_stamp > 0 and state_stamp > 0 and
        0 <= now - color_stamp <= 200_000_000 and 0 <= now - state_stamp <= 200_000_000)
      if (ret.oemLaneChangeStateValid and
          lane_change["ADRV_HDA_STATE"] == 2 and lane_change["LANE_CHANGE_PHASE"] == 0 and
          lane_colors["LCA_LEFT_ARROW"] == 0 and lane_colors["LCA_RIGHT_ARROW"] == 0):
        ret.leftOemLaneChangeReady = lane_colors["LANELINE_LEFT"] == 6
        ret.rightOemLaneChangeReady = lane_colors["LANELINE_RIGHT"] == 6

      self.adrv_info_160 = cp_cam.vl["ADRV_0x160"] if self.ADRV_0x160 else None
      self.adrv_info_345 = cp_cam.vl["ADRV_0x345"] if self.ADRV_0x345 else None
      self.adrv_info_1da = cp_cam.vl["ADRV_0x1da"] if self.ADRV_0x1DA else None

      speed_limit_cam = self._read_fd_road_context(ret, cp, speed_limit_cam)

      self.clu_spd_lim_info = cp.vl["FR_CMR_02_100ms"] if self.CLU_SPD_LIM_INFO else None
      if self.clu_spd_lim_info is not None:
        if self.clu_spd_lim_info["CLUSTER_LIMIT_PRIMARY_7BIT"] != 0:
          ret.roadLimitSpeed = self.clu_spd_lim_info["CLUSTER_LIMIT_PRIMARY_7BIT"]

      self.new_msg_4b4 = cp.vl["FRAME_4B4"] if self.FRAME_4B4 else None
      self.tcs_info_373 = cp.vl["TCS"]
    
    ret.gearStep = cp.vl["GEAR"]["GEAR_POSITION"] if self.GEAR else 0
    if 1 <= ret.gearStep <= 8 and ret.gearShifter == GearShifter.unknown:
      ret.gearShifter = GearShifter.drive
    ret.gearStep = cp.vl["GEAR_ALT"]["GEAR_POSITION"] if self.GEAR_ALT else ret.gearStep

    if cp_alt and self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
      lane_info = None
      lane_info = cp_alt.vl["CAM_0x362"] if self.CAM_0x362 else None
      lane_info = cp_alt.vl["CAM_0x2a4"] if self.CAM_0x2a4 else lane_info

      if lane_info is not None:
        left_lane_prob = lane_info["BYTE3"]
        right_lane_prob = lane_info["BYTE4"]
        left_lane_type = lane_info["LEFT_MARKING_TYPE"]
        right_lane_type = lane_info["RIGHT_MARKING_TYPE"]
        left_lane_color = lane_info["LEFT_MARKING_COLOR"]
        right_lane_color = lane_info["RIGHT_MARKING_COLOR"]
        left_lane_info = left_lane_color * 10 + left_lane_type
        right_lane_info = right_lane_color * 10 + right_lane_type
        ret.leftLaneLine = left_lane_info
        ret.rightLaneLine = right_lane_info

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if self.CP.flags & HyundaiFlags.EV:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1
      self.i_pedel_stop = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["I_PEDAL_STOP"] == 1

    if self.LOCAL_TIME:
      if self.hda_info_4a3 is not None:
        self._vehicle_clock.observe_region(int(self.hda_info_4a3["NAV_COUNTRY_CODE"]))
      vehicle_time_ms = self._vehicle_clock.timestamp_ms(cp.vl["LOCAL_TIME"])
      if vehicle_time_ms is not None:
        ret.datetime = vehicle_time_ms

    prev_cruise_buttons, prev_main_buttons = self._read_fd_cruise_switches(ret, cp)
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
      self.msg_0x362 = cp_cam.vl["CAM_0x362"]
      self.msg_0x2a4 = cp_cam.vl["CAM_0x2a4"]

    speed_conv = CV.KPH_TO_MS
    cluSpeed = cp.vl["CRUISE_BUTTONS_ALT"]["BYTE8"]
    ret.vEgoCluster = cluSpeed  * speed_conv
    vEgoClu, aEgoClu = self.update_clu_speed_kf(ret.vEgoCluster)
    ret.vCluRatio = (ret.vEgo / vEgoClu) if (vEgoClu > 3. and ret.vEgo > 3.) else 1.0

    self._advance_camera_limit_distance(ret, speed_limit_cam)

    paddle_button = self._read_paddle_button(cp)

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(paddle_button, self.paddle_button_prev, {1: ButtonType.paddleLeft, 2: ButtonType.paddleRight}),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise})]

    self.paddle_button_prev = paddle_button
    return ret

  def _read_classic_cruise_switches(self, ret, cp):
    # KYD: preserve the previous switch state for event generation and CLU reporting.
    previous = self.cruise_buttons[-1], self.main_buttons[-1]
    ret.cruiseButtons = previous[0]
    if self.cruise_buttons_alt:
      lfa_pressed = cp.vl["LANE_ASSIST_SWITCH_416"]["LANE_ASSIST_SWITCH"] > 0
      button = Buttons.LFA_BUTTON if lfa_pressed else cp.vl["CRUISE_SWITCH_3EF"]["CRUISE_SWITCH_CODE"]
      self.cruise_buttons.append(button)
      self.main_buttons.extend(cp.vl_all["CRUISE_SWITCH_3EF"]["CRUISE_MAIN_SWITCH"])
    else:
      lfa_pressed = self.HAS_LFA_BUTTON and cp.vl["BCM_PO_11"]["LDA_BTN"] == 1
      if lfa_pressed:
        self.cruise_buttons.append(Buttons.LFA_BUTTON)
      else:
        self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
      self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    return previous

  def _read_fd_road_context(self, ret, parser, camera_limit):
    context = parser.vl["ROAD_CONTEXT_4A3"] if self.ROAD_CONTEXT_4A3 else None
    self.hda_info_4a3 = context
    if context is None:
      return camera_limit

    # KYD: Convert the captured limit before checking the dashboard's invalid value.
    raw_limit = context["ROAD_CONTEXT_LIMIT"]
    limit_kph = raw_limit if self.is_metric else raw_limit * CV.MPH_TO_KPH
    ret.speedLimit = limit_kph if limit_kph < 255 else 0
    return True if int(context["MAP_ORIGIN_CODE"]) == 2 else camera_limit

  def _read_fd_cruise_switches(self, ret, cp):
    # KYD: retain both the decoded switch history and the original frame for forwarding.
    previous = self.cruise_buttons[-1], self.main_buttons[-1]
    ret.cruiseButtons = previous[0]
    message = self.cruise_btns_msg_canfd
    frame = cp.vl[message]
    samples = cp.vl_all[message]
    if frame["LDA_BTN"]:
      self.cruise_buttons.append(Buttons.LFA_BUTTON)
    else:
      self.cruise_buttons.extend(samples["CRUISE_BUTTONS"])

    if message in cp.vl:
      self.cruise_buttons_msg = copy.copy(frame)
    self.main_buttons.extend(samples["ADAPTIVE_CRUISE_MAIN_BTN"])
    current_main = self.main_buttons[-1]
    if current_main != previous[1] and not current_main:
      self.main_enabled = not self.main_enabled
    self.buttons_counter = frame["COUNTER"]
    return previous

  def _read_paddle_button(self, cp):
    # KYD: The cruise-button and gear frames use different DBC signal names.
    if self.cruise_btns_msg_canfd == "CRUISE_BUTTONS":
      paddle_signals = cp.vl["CRUISE_BUTTONS"]
      left, right = paddle_signals["LEFT_PADDLE"], paddle_signals["RIGHT_PADDLE"]
    elif self.gear_msg_canfd == "GEAR":
      paddle_signals = cp.vl["GEAR"]
      left, right = paddle_signals["PADDLE_LEFT_PRESSED"], paddle_signals["PADDLE_RIGHT_PRESSED"]
    else:
      return self.paddle_button_prev

    return 1 if left == 1 else 2 if right == 1 else 0

  def get_can_parsers_canfd(self, CP):
    dbc_name = DBC[CP.carFingerprint][Bus.pt]
    can_bus = CanBus(CP)
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # KYD: cruise-button history uses this explicitly registered 50 Hz signal.
      msgs.append(("CRUISE_BUTTONS", 50))
    observe_spas2 = any(int(c.safetyParam) & HyundaiSafetyFlags.STATIONARY_BLINKER_TEST for c in CP.safetyConfigs)
    pt_parser = Spas2ObserverParser if observe_spas2 else CANParser
    return {
      Bus.pt: pt_parser(dbc_name, msgs, can_bus.ECAN),
      Bus.cam: CANParser(dbc_name, [], can_bus.CAM),
      Bus.alt: CANParser(dbc_name, [], can_bus.ACAN),
    }

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    dbc_name = DBC[CP.carFingerprint][Bus.pt]
    return {
      Bus.pt: CANParser(dbc_name, [], 0),
      Bus.cam: CANParser(dbc_name, [], 2),
    }
