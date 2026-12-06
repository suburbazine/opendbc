"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum
from collections import namedtuple

from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.hyundai.values import CAR

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.mads_base import MadsCarStateBase
from opendbc.can.parser import CANParser

ButtonType = structs.CarState.ButtonEvent.Type

_OPT_G4_CARS = frozenset((CAR.KIA_OPTIMA_G4, CAR.KIA_OPTIMA_G4_FL, CAR.HYUNDAI_KONA_NON_SCC))
_FLAG_CANFD_CAMERA_SCC = HyundaiFlags.CANFD_CAMERA_SCC.value
_SP_FLAG_MAIN_CRUISE_TOGGLE = HyundaiFlagsSP.LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE.value

MadsDataSP = namedtuple("MadsDataSP",
                        ["enable_mads", "lat_active", "disengaging", "paused"])


class MadsCarController:
  def __init__(self):
    self.mads = MadsDataSP(False, False, False, False)

    self.lat_disengage_blink = 0
    self.lat_disengage_init = False
    self.prev_lat_active = False

    self.lkas_icon = 0
    self.lfa_icon = 0

  # display LFA "white_wheel" and LKAS "White car + lanes" when not CC.latActive
  def mads_status_update(self, CC: structs.CarControl, CC_SP: structs.CarControlSP, frame: int) -> MadsDataSP:
    mads_sp = CC_SP.mads
    enable_mads = mads_sp.available
    lat_active = CC.latActive

    if lat_active:
      self.lat_disengage_init = False
    elif self.prev_lat_active:
      self.lat_disengage_init = True

    if not self.lat_disengage_init:
      self.lat_disengage_blink = frame

    paused = mads_sp.enabled and not lat_active
    disengaging = (frame - self.lat_disengage_blink) * DT_CTRL < 1.0 if self.lat_disengage_init else False

    self.prev_lat_active = lat_active

    return MadsDataSP(enable_mads, lat_active, disengaging, paused)

  def create_lkas_icon(self, CP: structs.CarParams, enabled: bool) -> int:
    mads = self.mads
    if mads.enable_mads:
      lkas_icon = 2 if mads.lat_active else 3 if mads.disengaging else 1
    else:
      lkas_icon = 2 if enabled else 1

    # Override common signals for KIA_OPTIMA_G4 and KIA_OPTIMA_G4_FL
    if CP.carFingerprint in _OPT_G4_CARS:
      lkas_icon = 3 if (mads.lat_active if mads.enable_mads else enabled) else 1

    return lkas_icon

  def create_lfa_icon(self, enabled: bool) -> int:
    mads = self.mads
    if mads.enable_mads:
      lfa_icon = 2 if mads.lat_active else 3 if mads.disengaging else 1 if mads.paused else 0
    else:
      lfa_icon = 2 if enabled else 0

    return lfa_icon

  def update_mads(self, CP: structs.CarParams, CC: structs.CarControl, CC_SP: structs.CarControlSP, frame: int) -> None:
    self.mads = self.mads_status_update(CC, CC_SP, frame)
    enabled = CC.enabled
    self.lkas_icon = self.create_lkas_icon(CP, enabled)
    self.lfa_icon = self.create_lfa_icon(enabled)


class MadsCarState(MadsCarStateBase):
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParams):
    super().__init__(CP, CP_SP)
    self.main_cruise_enabled: bool = False

  @staticmethod
  def get_parser(CP, CP_SP, pt_messages) -> None:
    pass

  def get_main_cruise(self, ret: structs.CarState) -> bool:
    if self.CP_SP.flags & _SP_FLAG_MAIN_CRUISE_TOGGLE:
      btn_events = ret.buttonEvents
      if btn_events:
        for be in btn_events:
          if be.type == ButtonType.mainCruise and be.pressed:
            self.main_cruise_enabled = not self.main_cruise_enabled
            break
    else:
      self.main_cruise_enabled = True

    return self.main_cruise_enabled if ret.cruiseState.available else False

  def update_mads(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    pass

  def update_mads_canfd(self, ret: structs.CarState, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if not self.CP.openpilotLongitudinalControl:
      cp_cruise_info = cp_cam if self.CP.flags & _FLAG_CANFD_CAMERA_SCC else cp
      ret.cruiseState.available = cp_cruise_info.vl["SCC_CONTROL"]["MainMode_ACC"] == 1
