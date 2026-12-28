from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.blinker_test import moving_signal_requested
from opendbc.car.hyundai.blinker_stalk import BlinkerStalk, STALK_ADDR
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, HyundaiSafetyFlags, HyundaiExtFlags
from opendbc.car.hyundai.radar_interface import (
  RadarInterface, RADAR_START_ADDR, RADAR_START_ADDR_CANFD1, RADAR_START_ADDR_CANFD3, RADAR_MSG_COUNT3,
  CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_MSG_COUNT, CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_MSG_COUNT,
)
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState

from openpilot.common.params import Params

ButtonType = structs.CarState.ButtonEvent.Type
Ecu = structs.CarParams.Ecu

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise)

SteerControlType = structs.CarParams.SteerControlType


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  def __init__(self, CP):
    super().__init__(CP)
    self.blinker_stalk = BlinkerStalk(CanBus(CP).ECAN) if CP.carFingerprint == CAR.HYUNDAI_IONIQ_5_PE else None

  # KYD: report the physical blinker stalk separately from the lamp state.
  def update(self, can_packets):
    ret = super().update(can_packets)
    if self.blinker_stalk is not None:
      ret.blinkerStalkSupported = True
      valid, left, right = self.blinker_stalk.update(can_packets)
      ret.blinkerStalkValid = valid
      ret.leftBlinkerStalk = left
      ret.rightBlinkerStalk = right
    return ret

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport, structs.CarState.GearShifter.manumatic)
  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:

    # KYD: allow parameter overrides for the camera SCC and radar configuration.
    params = Params()
    camera_scc = params.get("HyundaiCameraCruiseMode", return_default=True)
    enable_radar_tracks_param = params.get("FrontRadarTrackMode", return_default=True)
    camera_scc_flag = HyundaiFlags.CANFD_CAMERA_SCC if ret.flags & HyundaiFlags.CANFD else HyundaiFlags.CAMERA_SCC
    if camera_scc > 0:
      ret.flags |= camera_scc_flag.value

    ret.brand = "hyundai"

    # "LKA steering" if LKAS or LKAS_ALT messages are seen coming from the camera.
    # Generally means our LKAS message is forwarded to another ECU (commonly ADAS ECU)
    # that finally retransmits our steering command in LFA or LFA_ALT to the MDPS.
    # "LFA steering" if camera directly sends LFA to the MDPS
    cam_can = CanBus(None, fingerprint).CAM if camera_scc == 0 else 1
    lka_steering = False #0x50 in fingerprint[cam_can] or 0x110 in fingerprint[cam_can]
    lka_steering = lka_steering or params.get("CanfdHighwayAssistMode", return_default=True) > 0
    CAN = CanBus(None, fingerprint, lka_steering)

    if getattr(CAR(candidate).config, "angle_control", False) or params.get("HyundaiFdDiagnosticMode", return_default=True) == -1:
      ret.steerControlType = SteerControlType.angle

    if ret.flags & HyundaiFlags.CANFD:
      # Shared configuration for CAN-FD cars
      ret.alphaLongitudinalAvailable = True
      if 0x1ba in fingerprint[CAN.ECAN] or 0x1ba in fingerprint[cam_can]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      if 0x105 in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value

      if 203 in fingerprint[CAN.CAM]: # LFA_ALT
        ret.steerControlType = SteerControlType.angle

      CarInterface._detect_kyd_radar(ret, fingerprint[CAN.ACAN])

      CarInterface._configure_kyd_canfd_signals(ret, fingerprint, CAN, lka_steering, camera_scc)

      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiCanfd), ]
      if CAN.ECAN >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs
      # SPAS2: keep the existing Panda stalk checks for either moving signal source.
      if (0x16A in fingerprint[CAN.ECAN] and not (ret.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS)):
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.STATIONARY_BLINKER_TEST.value
        if moving_signal_requested(params, stalk_present=fingerprint[CAN.ECAN].get(STALK_ADDR) == 8,
                                   overtake_supported=candidate == CAR.HYUNDAI_IONIQ_5_PE):
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.TBT_BLINKER_TEST.value
          if params.get_bool("NavTurnSignalExperiment"):
            ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.NAV_TURN_SIGNAL.value
        if params.get_bool("MovingBlinkerRoadTest"):
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.MOVING_BLINKER_ROAD_TEST.value

      if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG.value
        if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT.value
      if ret.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

    else:
      # Shared configuration for non CAN-FD cars
      ret.alphaLongitudinalAvailable = True
      if 0x58b in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_BSM.value
      if 0x391 in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_LDA_BUTTON.value

      # Send LFA message on cars with HDA
      if 0x485 in fingerprint[2]:
        ret.flags |= HyundaiFlags.SEND_LFA.value

      # These cars use the FCA11 message for the AEB and FCW signals, all others use SCC12
      if 0x38d in fingerprint[0] or 0x38d in fingerprint[2]:
        ret.flags |= HyundaiFlags.USE_FCA.value

      if ret.flags & HyundaiFlags.LEGACY:
        # these cars require a special panda safety mode due to missing counters and checksums in the messages
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiLegacy)]
      else:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundai, 0)]

      if ret.flags & HyundaiFlags.CAMERA_SCC:
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

    # Common lateral control setup

    ret.centerToFront = ret.wheelbase * 0.4
    ret.steerActuatorDelay = 0.1
    ret.steerLimitTimer = 0.4
    if ret.steerControlType != SteerControlType.angle:
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & HyundaiFlags.ALT_LIMITS:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS.value

    # Common longitudinal control setup

    ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[ret.carFingerprint]
    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable

    if ret.flags & camera_scc_flag or enable_radar_tracks_param > 0:
      ret.radarUnavailable = False
      ret.openpilotLongitudinalControl = True if camera_scc != 3 else False

    ret.radarTimeStep = 0.05 #if params.get("FrontRadarTrackMode") > 0 else 0.02

    ret.pcmCruise = not ret.openpilotLongitudinalControl
    ret.startingState = False
    ret.vEgoStarting = 0.1
    ret.startAccel = 1.0
    ret.longitudinalActuatorDelay = 0.5

    ret.longitudinalTuning.kpBP = [0.]
    ret.longitudinalTuning.kpV = [1.]

    if ret.flags & HyundaiFlags.CANFD:
      if 0x1fa in fingerprint[CAN.ECAN]:
        ret.extFlags |= HyundaiExtFlags.NAVI_CLUSTER.value
    else:
      if 1348 in fingerprint[0]:
        ret.extFlags |= HyundaiExtFlags.NAVI_CLUSTER.value
      if 1157 in fingerprint[0] or 1157 in fingerprint[2]:
        ret.extFlags |= HyundaiExtFlags.HAS_LFAHDA.value

    ret.enableBsm = bool(ret.flags & HyundaiFlags.HAS_BSM)

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
    if ret.flags & HyundaiFlags.HYBRID:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.HYBRID_GAS.value
    elif ret.flags & HyundaiFlags.EV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.EV_GAS.value
    elif ret.flags & HyundaiFlags.FCEV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.FCEV_GAS.value

    # Car specific configuration overrides

    if candidate == CAR.KIA_OPTIMA_G4_FL:
      ret.steerActuatorDelay = 0.2

    # Dashcam cars are missing a test route, or otherwise need validation
    # TODO: Optima Hybrid 2017 uses a different SCC12 checksum

    if (ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
        ret.flags & HyundaiFlags.CANFD_CAMERA_SCC and not ret.openpilotLongitudinalControl):
      # This existing camera-SCC/LKA stock-longitudinal safety configuration
      # uses a different RX bus. Keep the optional test disabled on it.
      ret.safetyConfigs[-1].safetyParam &= ~(HyundaiSafetyFlags.STATIONARY_BLINKER_TEST |
                                            HyundaiSafetyFlags.TBT_BLINKER_TEST |
                                            HyundaiSafetyFlags.NAV_TURN_SIGNAL).value

    return ret

  @staticmethod
  def _configure_kyd_canfd_signals(ret, fingerprint, buses, lka_steering, camera_scc):
    # KYD: camera SCC and HDA2 use different buses for steering variant detection.
    powertrain_frames = fingerprint[buses.ECAN]
    if lka_steering:
      ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value
      steering_frames = fingerprint[buses.ACAN if camera_scc > 0 else buses.CAM]
      if 0x110 in steering_frames:
        ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
      if not camera_scc > 0 and 0x2A4 not in steering_frames:
        ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value

    if 0x1CF not in powertrain_frames:
      ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value

    # KYD: apply the first matching gear layout in fingerprint order.
    layouts = (
      (0x40, HyundaiFlags.CANFD_ALT_GEARS.value, 0),
      (0x45, 0, HyundaiExtFlags.CANFD_GEARS_69.value),
      (0x70, HyundaiFlags.CANFD_ALT_GEARS_2.value, 0),
      (0x130, 0, 0),
    )
    for address, flags, ext_flags in layouts:
      if address in powertrain_frames:
        ret.flags |= flags
        ret.extFlags |= ext_flags
        return

    ret.extFlags |= HyundaiExtFlags.CANFD_GEARS_NONE.value

  @staticmethod
  def _detect_kyd_radar(ret, radar_fingerprint):
    # KYD: front radar groups are exclusive; both corner formats may coexist.
    front_layouts = (
      (HyundaiExtFlags.RADAR_GROUP1, (RADAR_START_ADDR_CANFD1,)),
      (HyundaiExtFlags.RADAR_GROUP3, (RADAR_START_ADDR_CANFD3, RADAR_START_ADDR_CANFD3 + RADAR_MSG_COUNT3 - 1)),
    )
    for flag, addresses in front_layouts:
      if all(address in radar_fingerprint for address in addresses):
        ret.extFlags |= flag.value
        break

    for start_addr, msg_count, flag in (
      (CORNER_OBJECT_235_START_ADDR, CORNER_OBJECT_235_MSG_COUNT, HyundaiExtFlags.CORNER_RADAR_OBJECTS_235),
      (CORNER_OBJECT_180_START_ADDR, CORNER_OBJECT_180_MSG_COUNT, HyundaiExtFlags.CORNER_RADAR_OBJECTS_180),
    ):
      if all(radar_fingerprint.get(addr) == 32 for addr in range(start_addr, start_addr + msg_count)):
        ret.extFlags |= flag.value

  @staticmethod
  def init(CP, can_recv, can_send):

    Params().put('MaxFollowingPersonality', 4)

    if CP.openpilotLongitudinalControl and not (CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)):
      addr, bus = 0x7d0, 0
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, CanBus(CP).ECAN
      disable_ecu(can_recv, can_send, bus=bus, addr=addr, com_cont_req=b'\x28\x83\x01')

    params = Params()
    if params.get("FrontRadarTrackMode", return_default=True) > 0 and not CP.flags & HyundaiFlags.CANFD:
      enable_radar_tracks(CP, can_recv, can_send)

    # for blinkers
    if CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).ECAN, addr=0x7B1, com_cont_req=b'\x28\x83\x01')

def enable_radar_tracks(CP, logcan, sendcan):
  from opendbc.car.isotp_parallel_query import IsoTpParallelQuery

  # KYD: request the radar session before writing the platform track setting.
  radar_bus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC else 0
  radar_address = [0x7d0]
  try:
    session = IsoTpParallelQuery(sendcan, logcan, radar_bus, radar_address, [b'\x10\x07'], [b'\x50\x07'])
    if not session.get_data(0.1):
      return False

    request = b'\x2e\x01\x42\x00\x00\x00\x01\x00\x01'
    write = IsoTpParallelQuery(sendcan, logcan, radar_bus, radar_address, [request], [b'\x68'])
    write.get_data(0)
    return True
  except Exception:
    carlog.exception("Failed to enable Hyundai radar tracks")
    return False
