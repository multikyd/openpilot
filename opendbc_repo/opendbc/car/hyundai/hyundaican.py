import copy
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.hyundai.values import CAR, HyundaiFlags

hyundai_checksum = mk_crc8_fun(CRC8J1850, init_crc=0xFD, xor_out=0xDF)


def create_lkas11(packer, frame, CP, apply_torque, steer_req,
                  torque_fault, lkas11, sys_warning, sys_state, enabled,
                  left_lane, right_lane,
                  left_lane_depart, right_lane_depart, is_ldws_car):
  values = {s: lkas11[s] for s in [
    "CF_Lkas_LdwsActivemode",
    "CF_Lkas_LdwsSysState",
    "CF_Lkas_SysWarning",
    "CF_Lkas_LdwsLHWarning",
    "CF_Lkas_LdwsRHWarning",
    "CF_Lkas_HbaLamp",
    "CF_Lkas_FcwBasReq",
    "CF_Lkas_HbaSysState",
    "CF_Lkas_FcwOpt",
    "CF_Lkas_HbaOpt",
    "CF_Lkas_FcwSysState",
    "CF_Lkas_FcwCollisionWarning",
    "CF_Lkas_FusionState",
    "CF_Lkas_FcwOpt_USM",
    "CF_Lkas_LdwsOpt_USM",
  ]}
  values["CF_Lkas_LdwsSysState"] = sys_state
  values["CF_Lkas_SysWarning"] = 0
  values["CF_Lkas_LdwsLHWarning"] = left_lane_depart
  values["CF_Lkas_LdwsRHWarning"] = right_lane_depart
  values["CR_Lkas_StrToqReq"] = apply_torque
  values["CF_Lkas_ActToi"] = steer_req
  values["CF_Lkas_ToiFlt"] = torque_fault  # seems to allow actuation on CR_Lkas_StrToqReq
  values["CF_Lkas_MsgCount"] = frame % 0x10

if CP.carFingerprint in (CAR.HYUNDAI_SONATA, CAR.HYUNDAI_PALISADE, CAR.KIA_NIRO_EV, CAR.KIA_NIRO_HEV_2021, CAR.KIA_NIRO_PHEV_2022, CAR.HYUNDAI_SANTA_FE,
                           CAR.HYUNDAI_IONIQ_EV_2020, CAR.HYUNDAI_IONIQ_PHEV, CAR.KIA_SELTOS, CAR.HYUNDAI_ELANTRA_2021, CAR.GENESIS_G70_2020,
                           CAR.HYUNDAI_ELANTRA_HEV_2021, CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_KONA_EV, CAR.HYUNDAI_KONA_HEV, CAR.HYUNDAI_KONA_EV_2022,
                           CAR.HYUNDAI_SANTA_FE_2022, CAR.KIA_K5_2021, CAR.HYUNDAI_IONIQ_HEV_2022, CAR.HYUNDAI_SANTA_FE_HEV_2022,
                           CAR.HYUNDAI_SANTA_FE_PHEV_2022, CAR.KIA_STINGER_2022, CAR.KIA_K5_HEV_2020, CAR.KIA_CEED,
                           CAR.HYUNDAI_AZERA_6TH_GEN, CAR.HYUNDAI_AZERA_HEV_6TH_GEN, CAR.HYUNDAI_CUSTIN_1ST_GEN, CAR.HYUNDAI_KONA_2022, CAR.GENESIS_G70, CAR.GENESIS_G70_2024):
    values["CF_Lkas_LdwsActivemode"] = int(left_lane) + (int(right_lane) << 1)
    values["CF_Lkas_LdwsOpt_USM"] = 2

    # FcwOpt_USM 5 = Orange blinking car + lanes
    # FcwOpt_USM 4 = Orange car + lanes
    # FcwOpt_USM 3 = Green blinking car + lanes
    # FcwOpt_USM 2 = Green car + lanes
    # FcwOpt_USM 1 = White car + lanes
    # FcwOpt_USM 0 = No car + lanes
    values["CF_Lkas_FcwOpt_USM"] = 2 if enabled else 1

    # SysWarning 4 = keep hands on wheel
    # SysWarning 5 = keep hands on wheel (red)
    # SysWarning 6 = keep hands on wheel (red) + beep
    # Note: the warning is hidden while the blinkers are on
    values["CF_Lkas_SysWarning"] = 0

  # Likely cars lacking the ability to show individual lane lines in the dash
  elif CP.carFingerprint in (CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL):
    # SysWarning 4 = keep hands on wheel + beep
    values["CF_Lkas_SysWarning"] = 4 if sys_warning else 0

    # SysState 0 = no icons
    # SysState 1-2 = white car + lanes
    # SysState 3 = green car + lanes, green steering wheel
    # SysState 4 = green car + lanes
    values["CF_Lkas_LdwsSysState"] = 3 if enabled else 1
    values["CF_Lkas_LdwsOpt_USM"] = 2  # non-2 changes above SysState definition

    # these have no effect
    values["CF_Lkas_LdwsActivemode"] = 0
    values["CF_Lkas_FcwOpt_USM"] = 0

  elif CP.carFingerprint == CAR.HYUNDAI_GENESIS:
    # This field is actually LdwsActivemode
    # Genesis and Optima fault when forwarding while engaged
    values["CF_Lkas_LdwsActivemode"] = 2

  if is_ldws_car:
    values["CF_Lkas_LdwsOpt_USM"] = 3

  dat = packer.make_can_msg("LKAS11", 0, values)[1]

  if CP.flags & HyundaiFlags.CHECKSUM_CRC8:
    # CRC Checksum as seen on 2019 Hyundai Santa Fe
    dat = dat[:6] + dat[7:8]
    checksum = hyundai_checksum(dat)
  elif CP.flags & HyundaiFlags.CHECKSUM_6B:
    # Checksum of first 6 Bytes, as seen on 2018 Kia Sorento
    checksum = sum(dat[:6]) % 256
  else:
    # Checksum of first 6 Bytes and last Byte as seen on 2018 Kia Stinger
    checksum = (sum(dat[:6]) + dat[7]) % 256

  values["CF_Lkas_Chksum"] = checksum

  return packer.make_can_msg("LKAS11", 0, values)


# KYD: combine the navigation indicator and lane-following state in the cluster.
def create_lfahda_mfc(packer, CC, blinking_signal):
  guidance = CC.hudControl.guidanceLevel
  show_hda = guidance >= 1 and not (guidance == 3 and blinking_signal)
  lfa_active = bool(CC.latActive)
  cluster = {
    "LFA_Icon_State": 2 if lfa_active else int(bool(CC.enabled)),
    "HDA_Icon_State": 2 * int(show_hda),
    "HDA_VSetReq": 0,
    "HDA_USM": 2,
    "HDA_STEERING_ICON": int(lfa_active),
  }
  return packer.make_can_msg("LFAHDA_MFC", 0, cluster)


def create_clu11(packer, frame, clu11, button, CP):
  values = {s: clu11[s] for s in [
    "CF_Clu_CruiseSwState",
    "CF_Clu_CruiseSwMain",
    "CF_Clu_SldMainSW",
    "CF_Clu_ParityBit1",
    "CF_Clu_VanzDecimal",
    "CF_Clu_Vanz",
    "CF_Clu_SPEED_UNIT",
    "CF_Clu_DetentOut",
    "CF_Clu_RheostatLevel",
    "CF_Clu_CluInfo",
    "CF_Clu_AmpInfo",
    "CF_Clu_AliveCnt1",
  ]}
  values["CF_Clu_CruiseSwState"] = button
  values["CF_Clu_AliveCnt1"] = frame % 0x10
  # send buttons to camera on camera-scc based cars
  bus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC else 0
  return packer.make_can_msg("CLU11", bus, values)


# KYD: both classic-CAN SCC paths use the same gap encoding and brake overrides.
def _get_scc_object_gap(hud_control):
  distance = hud_control.leadDistance
  gap = 0 if distance == 0 else 2 if distance < 25 else 3 if distance < 40 else 4 if distance < 70 else 5
  distance_status = 0 if gap == 0 else 2 if hud_control.leadRelSpeed < -0.2 else 1
  return gap, distance_status


def _get_scc_acc_modes(long_enabled, long_override, car_state):
  if not long_enabled or car_state.brakeHoldActive:
    return 0, 4
  mode = 2 if long_override and not car_state.brakePressed else 1
  return mode, mode


def _scc_cluster_fields(hud, available, set_speed, counter, hold):
  # KYD: both SCC paths report the same lead fields and cluster state.
  lead_present = int(bool(hud.leadVisible))
  return {
    "MainMode_ACC": int(bool(available)),
    "TauGapSet": hud.leadDistanceBars,
    "VSetDis": set_speed,
    "AliveCounterACC": counter,
    "SCCInfoDisplay": 4 if hold else 0,
    "ObjValid": lead_present,
    "ACC_ObjStatus": lead_present,
    "ACC_ObjLatPos": 0,
    "ACC_ObjRelSpd": hud.leadRelSpeed,
    "ACC_ObjDist": int(hud.leadDistance),
    "DriverAlertDisplay": 0,
  }


def _scc_gap_and_comfort(profile, lower_jerk, mode, gap, trend):
  return {
    "ComfortBandUpper": profile.cb_upper,
    "ComfortBandLower": profile.cb_lower,
    "JerkUpperLimit": profile.jerk_u,
    "JerkLowerLimit": lower_jerk,
    "ACCMode": mode,
    "ObjGap": gap,
    "LEAD_DISTANCE_TREND": trend,
  }


def _pack_fca11(packer, fields):
  preview = packer.make_can_msg("FCA11", 0, fields)
  fields["CR_FCA_ChkSum"] = hyundai_checksum(preview[1][:7])
  return packer.make_can_msg("FCA11", 0, fields)


# KYD: retain factory fields on the camera path and let the packer generate the SCC12 checksum.
def pack_camera_cruise_overlay(packer, enabled, accel, jerk, idx, hud_control, set_speed, stopping, long_override, use_fca, CS, soft_hold_mode):
  cruise_available = CS.out.cruiseState.available
  if CS.paddle_button_prev > 0:
    cruise_available = False
  soft_hold_enabled = CS.softHoldActive > 0 and soft_hold_mode == 2
  soft_hold_info = CS.softHoldActive > 1 and enabled
  long_enabled = enabled or soft_hold_enabled
  stop_req = 1 if stopping or soft_hold_enabled else 0
  object_gap, object_distance_status = _get_scc_object_gap(hud_control)

  if long_enabled:
    if jerk.kisa_cruise_mode == 1:
      long_enabled = False
      accel = -0.5
    elif jerk.kisa_cruise_mode == 2:
      accel = jerk.kisa_cruise_accel

  scc12_acc_mode, scc14_acc_mode = _get_scc_acc_modes(long_enabled, long_override, CS.out)

  commands = []
  if CS.scc11 is not None:
    cluster = copy.copy(CS.scc11)
    cluster.update(_scc_cluster_fields(hud_control, cruise_available, set_speed if enabled else 0,
                                       idx % 0x10, soft_hold_info))
    commands.append(packer.make_can_msg("SCC11", 0, cluster))

  if CS.scc12 is not None:
    values = copy.copy(CS.scc12)
    values.update({
      "ACCMode": scc12_acc_mode,
      "StopReq": stop_req,
      "aReqRaw": accel,
      "aReqValue": accel,
      "ACCFailInfo": 0,
    })
    values.pop("CR_VSM_ChkSum", None)
    values["CR_VSM_Alive"] = idx % 0xF
    commands.append(packer.make_can_msg("SCC12", 0, values))

  if CS.scc14 is not None:
    comfort = copy.copy(CS.scc14)
    comfort.update(_scc_gap_and_comfort(jerk, jerk.jerk_l if long_enabled else 0,
                                        scc14_acc_mode, object_gap, object_distance_status))
    commands.append(packer.make_can_msg("SCC14", 0, comfort))

  if CS.fca11 is not None and use_fca:
    values = copy.copy(CS.fca11)
    if values["FCA_Failinfo"] != 0:
      values["FCA_Status"] = 2
    values["FCA_Failinfo"] = 0
    commands.append(_pack_fca11(packer, values))

  return commands

def forward_camera_cruise_options(CS, packer):
  # KYD: forward the captured SCC13 payload unchanged.
  return packer.make_can_msg("SCC13", 0, CS.scc13)

def create_acc_commands(packer, enabled, accel, jerk, idx, hud_control, set_speed, stopping, long_override, use_fca, CP, CS, soft_hold_mode):
  cruise_available = CS.out.cruiseState.available
  soft_hold_enabled = CS.softHoldActive > 0 and soft_hold_mode == 2
  soft_hold_info = CS.softHoldActive > 1 and enabled
  long_enabled = enabled or soft_hold_enabled
  stop_req = 1 if stopping or soft_hold_enabled else 0
  object_gap, object_distance_status = _get_scc_object_gap(hud_control)

  scc12_acc_mode, scc14_acc_mode = _get_scc_acc_modes(long_enabled, long_override, CS.out)

  commands = []

  cluster = _scc_cluster_fields(hud_control, cruise_available, set_speed if enabled else 0,
                                idx % 0x10, soft_hold_info)
  commands.append(packer.make_can_msg("SCC11", 0, cluster))

  scc12_values = {
    "ACCMode": scc12_acc_mode,
    "StopReq": stop_req,
    "aReqRaw": 0 if stop_req > 0 else accel,
    "aReqValue": accel,  # stock ramps up and down respecting jerk limit until it reaches aReqRaw
    "CR_VSM_Alive": idx % 0xF,
  }

  # show AEB disabled indicator on dash with SCC12 if not sending FCA messages.
  # these signals also prevent a TCS fault on non-FCA cars with alpha longitudinal
  if not use_fca:
    scc12_values["CF_VSM_ConfMode"] = 1
    scc12_values["AEB_Status"] = 1  # AEB disabled

  commands.append(packer.make_can_msg("SCC12", 0, scc12_values))

  comfort = _scc_gap_and_comfort(jerk, jerk.jerk_l, scc14_acc_mode, object_gap, object_distance_status)
  commands.append(packer.make_can_msg("SCC14", 0, comfort))

  # Only send FCA11 on cars where it exists on the bus
  # On Camera SCC cars, FCA11 is not disabled, so we forward stock FCA11 back to the car forward hooks
  if use_fca and not (CP.flags & HyundaiFlags.CAMERA_SCC):
    # note that some vehicles most likely have an alternate checksum/counter definition
    # https://github.com/commaai/opendbc/commit/9ddcdb22c4929baf310295e832668e6e7fcfa602
    fca11_values = {
      "CR_FCA_Alive": idx % 0xF,
      "PAINT1_Status": 1,
      "FCA_DrvSetStatus": 1,
      "FCA_Status": 1,  # AEB disabled
    }
    commands.append(_pack_fca11(packer, fca11_values))

  return commands


def create_acc_opt(packer, CP):
  commands = []

  scc13_values = {
    "SCCDrvModeRValue": 2,
    "SCC_Equip": 1,
    "Lead_Veh_Dep_Alert_USM": 2,
  }
  commands.append(packer.make_can_msg("SCC13", 0, scc13_values))

  # TODO: this needs to be detected and conditionally sent on unsupported long cars
  # On Camera SCC cars, FCA12 is not disabled, so we forward stock FCA12 back to the car forward hooks
  if not (CP.flags & HyundaiFlags.CAMERA_SCC):
    fca12_values = {
      "FCA_DrvSetState": 2,
      "FCA_USM": 1, # AEB disabled
    }
    commands.append(packer.make_can_msg("FCA12", 0, fca12_values))

  return commands


def create_frt_radar_opt(packer):
  frt_radar11_values = {
    "CF_FCA_Equip_Front_Radar": 1,
  }
  return packer.make_can_msg("FRT_RADAR11", 0, frt_radar11_values)

def create_clu11_button(packer, frame, clu11, button, CP):
  # KYD: advance the captured cluster counter on each synthetic press.
  output_bus = 2 if CP.flags & HyundaiFlags.CAMERA_SCC else 0
  counter = (clu11["CF_Clu_AliveCnt1"] + 1) % 16
  clu11.update(CF_Clu_CruiseSwState=button, CF_Clu_AliveCnt1=counter)
  return packer.make_can_msg("CLU11", output_bus, clu11)


def relay_classic_steering_status(packer, frame, mdps12):
  # KYD: selected classic-CAN platforms need the MDPS12 status on bus 2.
  mdps12.update(CF_Mdps_ToiActive=0, CF_Mdps_ToiUnavail=1,
                CF_Mdps_MsgCount2=frame % 256, CF_Mdps_Chksum2=0)
  _, payload, _ = packer.make_can_msg("MDPS12", 2, mdps12)
  mdps12["CF_Mdps_Chksum2"] = sum(payload) & 0xFF
  return packer.make_can_msg("MDPS12", 2, mdps12)


def hyundai_can_checksum(address: int, sig, d: bytearray) -> int:
  if address == 0x386:
    checksum = sum((b & (0x3F if i % 2 else 0xFF)).bit_count() for i, b in enumerate(d)) ^ 9
    return (checksum >> (2 if sig.name.endswith("_MSB") else 0)) & 0x3

  if address == 0x394:
    d = d[:7]
  return (sig.get_raw_value(d) - sum((b >> 4) + (b & 0xF) for b in d)) & 0xF
