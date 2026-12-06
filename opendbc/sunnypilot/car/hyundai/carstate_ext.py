"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.can.parser import CANParser
from opendbc.car.hyundai.values import HyundaiFlags, CAR
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

_FLAG_CANFD = HyundaiFlags.CANFD.value
_FLAG_CANFD_LKA_STEER_MSG = HyundaiFlags.CANFD_LKA_STEER_MSG.value
_FLAG_CANFD_ALT_BUTTONS = HyundaiFlags.CANFD_ALT_BUTTONS.value
_FLAG_EV = HyundaiFlags.EV.value
_FLAG_HYBRID = HyundaiFlags.HYBRID.value
_SP_FLAG_SPEED_LIMIT = HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE.value
_SP_FLAG_HAS_LKAS12 = HyundaiFlagsSP.HAS_LKAS12.value
_SP_FLAG_NON_SCC = HyundaiFlagsSP.NON_SCC.value
_SP_FLAG_NON_SCC_NO_FCA = HyundaiFlagsSP.NON_SCC_NO_FCA.value
_SP_FLAG_NON_SCC_RADAR_FCA = HyundaiFlagsSP.NON_SCC_RADAR_FCA.value
_SP_FLAG_CCNC = HyundaiFlagsSP.CCNC.value


class CarStateExt:
  cruise_btns_msg_canfd: str

  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.aBasis = 0.0
    self.msg_161 = {}
    self.msg_162 = {}
    self.mdps = {}
    self.cruise_buttons_msg = {}

  def update_speed_limit(self, cp, cp_cam) -> float:
    speed_limit = 0
    cp_flags = self.CP.flags
    sp_flags = self.CP_SP.flags

    if cp_flags & _FLAG_CANFD:
      if sp_flags & _SP_FLAG_SPEED_LIMIT:
        bus = cp if cp_flags & _FLAG_CANFD_LKA_STEER_MSG else cp_cam
        speed_limit = bus.vl["FR_CMR_02_100ms"]["ISLW_SpdCluMainDis"]
    else:
      nav, cam = 0, 0
      if sp_flags & _SP_FLAG_SPEED_LIMIT:
        nav = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      if sp_flags & _SP_FLAG_HAS_LKAS12:
        cam = cp_cam.vl["LKAS12"]["CF_Lkas_TsrSpeed_Display_Clu"]

      speed_limit = cam if (cam != 0 and cam != 255) else nav

    if speed_limit == 0 or speed_limit == 255:
      speed_limit = 0

    return speed_limit

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser], speed_conv: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS13"]["aBasis"]
    sp_flags = self.CP_SP.flags

    if sp_flags & _SP_FLAG_NON_SCC:
      cp_flags = self.CP.flags
      is_ev = cp_flags & _FLAG_EV
      is_hybrid = cp_flags & _FLAG_HYBRID
      is_venue = self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC
      cruise_msg = cp.vl["LABEL11" if is_ev else "E_CRUISE_CONTROL" if is_hybrid else "EMS16"]
      cruise_available_sig = "CC_React" if is_ev else "CRUISE_LAMP_M"
      cruise_enabled_sig = "CC_ACT" if is_ev else "CRUISE_LAMP_S"
      cruise_speed_msg = "E_EMS11" if is_ev else \
                         "ELECT_GEAR" if is_hybrid else \
                         "EMS_H12" if is_venue else \
                         "LVR12"
      cruise_speed_sig = "Cruise_Limit_Target" if is_ev else \
                         "SLC_SET_SPEED" if is_hybrid else \
                         "SLD_VS" if is_venue else \
                         "CF_Lvr_CruiseSet"
      ret.cruiseState.available = cruise_msg[cruise_available_sig] != 0
      ret.cruiseState.enabled = cruise_msg[cruise_enabled_sig] != 0
      ret.cruiseState.speed = cp.vl[cruise_speed_msg][cruise_speed_sig] * speed_conv
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False

      if not (sp_flags & _SP_FLAG_NON_SCC_NO_FCA):
        cp_cruise = cp if sp_flags & _SP_FLAG_NON_SCC_RADAR_FCA else cp_cam
        fca11 = cp_cruise.vl["FCA11"]
        aeb_warning = fca11["CF_VSM_Warn"] != 0
        aeb_braking = fca11["CF_VSM_DecCmdAct"] != 0 or fca11["FCA_CmdAct"] != 0
        ret.stockFcw = aeb_warning and not aeb_braking
        ret.stockAeb = aeb_warning and aeb_braking

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_conv

  def update_canfd_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser],
                       speed_factor: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_flags = self.CP.flags
    sp_flags = self.CP_SP.flags

    self.aBasis = cp.vl["TCS"]["aBasis"]

    if (sp_flags & _SP_FLAG_CCNC) and not (cp_flags & _FLAG_CANFD_LKA_STEER_MSG):
      self.msg_161 = cp_cam.vl["CCNC_0x161"].copy()
      self.msg_162 = cp_cam.vl["CCNC_0x162"].copy()
      self.mdps = cp.vl["MDPS"].copy()
      self.cruise_info = cp_cam.vl["SCC_CONTROL"].copy()
      # reading a message adds it to the parser, and one the car doesn't send is never valid
      if not (cp_flags & _FLAG_CANFD_ALT_BUTTONS):
        self.cruise_buttons_msg = cp.vl["CRUISE_BUTTONS"].copy()

    if (cp_flags & _FLAG_CANFD_ALT_BUTTONS) and (cp_flags & _FLAG_CANFD_LKA_STEER_MSG):
      self.cruise_buttons_msg = cp.vl[self.cruise_btns_msg_canfd].copy()

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_factor
