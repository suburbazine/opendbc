from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.hyundai.values import CAR, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.escc import EnhancedSmartCruiseControl
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadData

hyundai_checksum = mk_crc8_fun(CRC8J1850, init_crc=0xFD, xor_out=0xDF)

_CHECKSUM_CRC8 = HyundaiFlags.CHECKSUM_CRC8.value
_CHECKSUM_6B = HyundaiFlags.CHECKSUM_6B.value
_CAMERA_SCC = HyundaiFlags.CAMERA_SCC.value

_NIBBLE_SUM = tuple((b >> 4) + (b & 0xF) for b in range(256))

_LKAS11_USM_CARS = frozenset((
  CAR.HYUNDAI_SONATA, CAR.HYUNDAI_PALISADE, CAR.KIA_NIRO_EV, CAR.KIA_NIRO_HEV_2021, CAR.KIA_NIRO_PHEV_2022, CAR.HYUNDAI_SANTA_FE,
  CAR.HYUNDAI_IONIQ_EV_2020, CAR.HYUNDAI_IONIQ_PHEV, CAR.KIA_SELTOS, CAR.HYUNDAI_ELANTRA_2021, CAR.GENESIS_G70_2020,
  CAR.HYUNDAI_ELANTRA_HEV_2021, CAR.HYUNDAI_SONATA_HYBRID, CAR.HYUNDAI_KONA_EV, CAR.HYUNDAI_KONA_HEV, CAR.HYUNDAI_KONA_EV_2022,
  CAR.HYUNDAI_SANTA_FE_2022, CAR.KIA_K5_2021, CAR.HYUNDAI_IONIQ_HEV_2022, CAR.HYUNDAI_SANTA_FE_HEV_2022,
  CAR.HYUNDAI_SANTA_FE_PHEV_2022, CAR.KIA_STINGER_2022, CAR.KIA_K5_HEV_2020, CAR.KIA_CEED, CAR.KIA_CEED_PHEV,
  CAR.HYUNDAI_AZERA_6TH_GEN, CAR.HYUNDAI_AZERA_HEV_6TH_GEN, CAR.HYUNDAI_CUSTIN_1ST_GEN, CAR.HYUNDAI_KONA_2022,
  CAR.KIA_CEED_PHEV_2022_NON_SCC, CAR.HYUNDAI_KONA_EV_NON_SCC, CAR.HYUNDAI_ELANTRA_2022_NON_SCC,
  CAR.GENESIS_G70_2021_NON_SCC, CAR.KIA_SELTOS_2023_NON_SCC, CAR.HYUNDAI_BAYON_1ST_GEN_NON_SCC,
))
_LKAS11_NO_LANES_CARS = frozenset((CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL, CAR.HYUNDAI_KONA_NON_SCC))
_LKAS11_GENESIS_CARS = frozenset((CAR.HYUNDAI_GENESIS, CAR.KIA_OPTIMA_H))

_SCC13_VALUES = {
  "SCCDrvModeRValue": 2,
  "SCC_Equip": 1,
  "Lead_Veh_Dep_Alert_USM": 2,
}
_FCA12_VALUES = {
  "FCA_DrvSetState": 2,
  "FCA_USM": 1,  # AEB disabled
}
_FRT_RADAR11_VALUES = {
  "CF_FCA_Equip_Front_Radar": 1,
}


def create_lkas11(packer, frame, CP, apply_torque, steer_req,
                  torque_fault, lkas11, sys_warning, sys_state, enabled,
                  left_lane, right_lane,
                  left_lane_depart, right_lane_depart,
                  lkas_icon, hba_sys_state: int | None = None):
  values = {
    "CF_Lkas_LdwsActivemode": lkas11["CF_Lkas_LdwsActivemode"],
    "CF_Lkas_LdwsSysState": sys_state,
    "CF_Lkas_SysWarning": 3 if sys_warning else 0,
    "CF_Lkas_LdwsLHWarning": left_lane_depart,
    "CF_Lkas_LdwsRHWarning": right_lane_depart,
    "CF_Lkas_HbaLamp": lkas11["CF_Lkas_HbaLamp"],
    "CF_Lkas_FcwBasReq": lkas11["CF_Lkas_FcwBasReq"],
    "CF_Lkas_HbaSysState": lkas11["CF_Lkas_HbaSysState"] if hba_sys_state is None else hba_sys_state,
    "CF_Lkas_FcwOpt": lkas11["CF_Lkas_FcwOpt"],
    "CF_Lkas_HbaOpt": lkas11["CF_Lkas_HbaOpt"],
    "CF_Lkas_FcwSysState": lkas11["CF_Lkas_FcwSysState"],
    "CF_Lkas_FcwCollisionWarning": lkas11["CF_Lkas_FcwCollisionWarning"],
    "CF_Lkas_FusionState": lkas11["CF_Lkas_FusionState"],
    "CF_Lkas_FcwOpt_USM": lkas11["CF_Lkas_FcwOpt_USM"],
    "CF_Lkas_LdwsOpt_USM": lkas11["CF_Lkas_LdwsOpt_USM"],
    "CR_Lkas_StrToqReq": apply_torque,
    "CF_Lkas_ActToi": steer_req,
    "CF_Lkas_ToiFlt": torque_fault,  # seems to allow actuation on CR_Lkas_StrToqReq
    "CF_Lkas_MsgCount": frame & 0xF,
  }

  fp = CP.carFingerprint
  if fp in _LKAS11_USM_CARS:
    values["CF_Lkas_LdwsActivemode"] = int(left_lane) + (int(right_lane) << 1)
    values["CF_Lkas_LdwsOpt_USM"] = 2

    # FcwOpt_USM 5 = Orange blinking car + lanes
    # FcwOpt_USM 4 = Orange car + lanes
    # FcwOpt_USM 3 = Green blinking car + lanes
    # FcwOpt_USM 2 = Green car + lanes
    # FcwOpt_USM 1 = White car + lanes
    # FcwOpt_USM 0 = No car + lanes
    values["CF_Lkas_FcwOpt_USM"] = lkas_icon

    # SysWarning 4 = keep hands on wheel
    # SysWarning 5 = keep hands on wheel (red)
    # SysWarning 6 = keep hands on wheel (red) + beep
    # Note: the warning is hidden while the blinkers are on
    values["CF_Lkas_SysWarning"] = 4 if sys_warning else 0

  # Likely cars lacking the ability to show individual lane lines in the dash
  elif fp in _LKAS11_NO_LANES_CARS:
    # SysWarning 4 = keep hands on wheel + beep
    values["CF_Lkas_SysWarning"] = 4 if sys_warning else 0

    # SysState 0 = no icons
    # SysState 1-2 = white car + lanes
    # SysState 3 = green car + lanes, green steering wheel
    # SysState 4 = green car + lanes
    values["CF_Lkas_LdwsSysState"] = lkas_icon
    values["CF_Lkas_LdwsOpt_USM"] = 2  # non-2 changes above SysState definition

    # these have no effect
    values["CF_Lkas_LdwsActivemode"] = 0
    values["CF_Lkas_FcwOpt_USM"] = 0

  elif fp in _LKAS11_GENESIS_CARS:
    # This field is actually LdwsActivemode
    # Genesis and Optima fault when forwarding while engaged
    values["CF_Lkas_LdwsActivemode"] = 2

  msg = packer.dbc.name_to_msg.get("LKAS11")
  if msg is None:
    return packer.make_can_msg("LKAS11", 0, values)

  dat = packer._pack_msg(msg, values)
  flags = CP.flags
  if flags & _CHECKSUM_CRC8:
    # CRC Checksum as seen on 2019 Hyundai Santa Fe
    checksum = hyundai_checksum(dat[:6] + dat[7:8])
  elif flags & _CHECKSUM_6B:
    # Checksum of first 6 Bytes, as seen on 2018 Kia Sorento
    checksum = (dat[0] + dat[1] + dat[2] + dat[3] + dat[4] + dat[5]) & 0xFF
  else:
    # Checksum of first 6 Bytes and last Byte as seen on 2018 Kia Stinger
    checksum = (dat[0] + dat[1] + dat[2] + dat[3] + dat[4] + dat[5] + dat[7]) & 0xFF

  chk_sig = msg.sigs.get("CF_Lkas_Chksum")
  if chk_sig is not None:
    packer._set_value(dat, chk_sig, checksum)

  return msg.address, bytes(dat), 0


def create_clu11(packer, frame, clu11, button, CP):
  values = {
    "CF_Clu_CruiseSwState": button,
    "CF_Clu_CruiseSwMain": clu11["CF_Clu_CruiseSwMain"],
    "CF_Clu_SldMainSW": clu11["CF_Clu_SldMainSW"],
    "CF_Clu_ParityBit1": clu11["CF_Clu_ParityBit1"],
    "CF_Clu_VanzDecimal": clu11["CF_Clu_VanzDecimal"],
    "CF_Clu_Vanz": clu11["CF_Clu_Vanz"],
    "CF_Clu_SPEED_UNIT": clu11["CF_Clu_SPEED_UNIT"],
    "CF_Clu_DetentOut": clu11["CF_Clu_DetentOut"],
    "CF_Clu_RheostatLevel": clu11["CF_Clu_RheostatLevel"],
    "CF_Clu_CluInfo": clu11["CF_Clu_CluInfo"],
    "CF_Clu_AmpInfo": clu11["CF_Clu_AmpInfo"],
    "CF_Clu_AliveCnt1": frame & 0xF,
  }
  # send buttons to camera on camera-scc based cars
  bus = 2 if CP.flags & _CAMERA_SCC else 0
  return packer.make_can_msg("CLU11", bus, values)


def create_lfahda_mfc(packer, enabled, lfa_icon):
  values = {
    "LFA_Icon_State": lfa_icon,
  }
  return packer.make_can_msg("LFAHDA_MFC", 0, values)


def create_acc_commands(packer, enabled, accel, upper_jerk, idx, lead_data: LeadData,
                        hud_control, set_speed, stopping, long_override, use_fca, CP,
                        main_cruise_enabled, tuning, ESCC: EnhancedSmartCruiseControl | None = None):
  commands = []
  lead_visible_int = int(lead_data.lead_visible)
  escc_enabled = bool(ESCC and ESCC.enabled)
  name_to_msg = packer.dbc.name_to_msg

  scc11_values = {
    "MainMode_ACC": 1 if main_cruise_enabled else 0,
    "TauGapSet": hud_control.leadDistanceBars,
    "VSetDis": set_speed if enabled else 0,
    "AliveCounterACC": idx & 0xF,
    "ObjValid": lead_visible_int,  # close lead makes controls tighter
    "ACC_ObjStatus": lead_visible_int,  # close lead makes controls tighter
    "ACC_ObjLatPos": 0,
    "ACC_ObjRelSpd": lead_data.lead_rel_speed,
    "ACC_ObjDist": int(lead_data.lead_distance),  # close lead makes controls tighter
  }
  commands.append(packer.make_can_msg("SCC11", 0, scc11_values))

  scc12_values = {
    "ACCMode": 2 if enabled and long_override else 1 if enabled else 0,
    "StopReq": 1 if tuning.stopping else 0,
    "CF_VSM_DecCmdAct": 1 if tuning.dec_cmd_act else 0,
    "aReqRaw": tuning.desired_accel,
    "aReqValue": tuning.actual_accel,  # stock ramps up and down respecting jerk limit until it reaches aReqRaw
    "CR_VSM_Alive": idx % 0xF,
  }
  # show AEB disabled indicator on dash with SCC12 if not sending FCA messages.
  # these signals also prevent a TCS fault on non-FCA cars with alpha longitudinal
  if not use_fca:
    scc12_values["CF_VSM_ConfMode"] = 1
    scc12_values["AEB_Status"] = 1  # AEB disabled

  # Since we have ESCC available, we can update SCC12 with ESCC values.
  if escc_enabled:
    ESCC.update_scc12(scc12_values)

  scc12_msg = name_to_msg.get("SCC12")
  if scc12_msg is not None:
    d = packer._pack_msg(scc12_msg, scc12_values)
    if not scc12_msg.checksum_sigs:
      ns = _NIBBLE_SUM
      if len(d) == 8:
        nibble_sum = ns[d[0]] + ns[d[1]] + ns[d[2]] + ns[d[3]] + ns[d[4]] + ns[d[5]] + ns[d[6]] + ns[d[7]]
      else:
        nibble_sum = sum(ns[b] for b in d)
      chk_sig = scc12_msg.sigs.get("CR_VSM_ChkSum")
      if chk_sig is not None:
        packer._set_value(d, chk_sig, 0x10 - (nibble_sum & 0xF))
    commands.append((scc12_msg.address, bytes(d), 0))
  else:
    commands.append(packer.make_can_msg("SCC12", 0, scc12_values))

  if tuning.send_scc14:
    scc14_values = {
      "ComfortBandUpper": tuning.comfort_band_upper,  # stock usually is 0 but sometimes uses higher values
      "ComfortBandLower": tuning.comfort_band_lower,  # stock usually is 0 but sometimes uses higher values
      "JerkUpperLimit": tuning.jerk_upper,  # stock usually is 1.0 but sometimes uses higher values
      "JerkLowerLimit": tuning.jerk_lower,  # stock usually is 0.5 but sometimes uses higher values
      "ACCMode": 2 if enabled and long_override else 1 if enabled else 4,  # stock will always be 4 instead of 0 after first disengage
      "ObjGap": lead_data.object_gap,  # 5: >30, m, 4: 25-30 m, 3: 20-25 m, 2: < 20 m, 0: no lead
      "ObjDistStat": lead_data.object_rel_gap,
    }
    commands.append(packer.make_can_msg("SCC14", 0, scc14_values))

  # Only send FCA11 on cars where it exists on the bus
  # On Camera SCC cars, FCA11 is not disabled, so we forward stock FCA11 back to the car forward hooks
  # If we don't use ESCC since ESCC does not block FCA11 from stock radar
  if use_fca and not ((CP.flags & _CAMERA_SCC) or escc_enabled):
    # note that some vehicles most likely have an alternate checksum/counter definition
    # https://github.com/commaai/opendbc/commit/9ddcdb22c4929baf310295e832668e6e7fcfa602
    fca11_values = {
      "CR_FCA_Alive": idx % 0xF,
      "PAINT1_Status": 1,
      "FCA_DrvSetStatus": 1,
      "FCA_Status": 1,
    }
    fca11_msg = name_to_msg.get("FCA11")
    if fca11_msg is not None:
      fca11_dat = packer._pack_msg(fca11_msg, fca11_values)
      chk_sig = fca11_msg.sigs.get("CR_FCA_ChkSum")
      if chk_sig is not None:
        packer._set_value(fca11_dat, chk_sig, hyundai_checksum(fca11_dat[:7]))
      commands.append((fca11_msg.address, bytes(fca11_dat), 0))
    else:
      commands.append(packer.make_can_msg("FCA11", 0, fca11_values))

  return commands


def create_acc_opt(packer, CP, ESCC: EnhancedSmartCruiseControl | None = None):
  """
    Creates SCC13 and FCA12. If ESCC is enabled, it will only create SCC13 since ESCC does not block FCA12.
    :param packer:
    :param ESCC:
    :return:
  """
  commands = [packer.make_can_msg("SCC13", 0, _SCC13_VALUES)]

  # If ESCC is available and enabled, we skip FCA12, since ESCC does not block FCA12
  if ESCC and ESCC.enabled:
    return commands

  # TODO: this needs to be detected and conditionally sent on unsupported long cars
  # On Camera SCC cars, FCA12 is not disabled, so we forward stock FCA12 back to the car forward hooks
  if not (CP.flags & _CAMERA_SCC):
    commands.append(packer.make_can_msg("FCA12", 0, _FCA12_VALUES))

  return commands


def create_frt_radar_opt(packer):
  return packer.make_can_msg("FRT_RADAR11", 0, _FRT_RADAR11_VALUES)


def hyundai_can_checksum(address: int, sig, d: bytearray) -> int:
  if address == 0x386:
    checksum = sum((b & (0x3F if i % 2 else 0xFF)).bit_count() for i, b in enumerate(d)) ^ 9
    return (checksum >> (2 if sig.name.endswith("_MSB") else 0)) & 0x3

  if address == 0x394:
    d = d[:7]
  ns = _NIBBLE_SUM
  return (sig.get_raw_value(d) - sum(ns[b] for b in d)) & 0xF
