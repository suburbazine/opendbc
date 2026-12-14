from collections import deque
import math

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.adas_ext_ipc import (
  AVAIL_AVM,
  AVAIL_BSM,
  AVAIL_FCA,
  AVAIL_LKAS12,
  AVAIL_MFC,
  AVAIL_PARKING,
  DEFAULT_FCA_TTC_MS,
  HYUNDAI_ADAS_EXT_PATH,
  HyundaiAdasExt,
  write_hyundai_adas_ext,
)
from opendbc.car.hyundai.hba_ipc import write_hba_car_state
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase

from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt
from opendbc.sunnypilot.car.hyundai.escc import EsccCarStateBase
from opendbc.sunnypilot.car.hyundai.mads import MadsCarState
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
_ENABLE_BUTTONS_SET = frozenset(ENABLE_BUTTONS)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}
_MAIN_BUTTON_DICT = {1: ButtonType.mainCruise}
_LDA_BUTTON_DICT = {1: ButtonType.lkas}

_FLAG_CANFD = HyundaiFlags.CANFD.value
_FLAG_CAMERA_SCC = HyundaiFlags.CAMERA_SCC.value
_FLAG_HYBRID = HyundaiFlags.HYBRID.value
_FLAG_EV = HyundaiFlags.EV.value
_FLAG_FCEV = HyundaiFlags.FCEV.value
_FLAG_HYBRID_EV = _FLAG_HYBRID | _FLAG_EV
_FLAG_HYBRID_EV_FCEV = _FLAG_HYBRID | _FLAG_EV | _FLAG_FCEV
_FLAG_CLUSTER_GEARS = HyundaiFlags.CLUSTER_GEARS.value
_FLAG_TCU_GEARS = HyundaiFlags.TCU_GEARS.value
_FLAG_USE_FCA = HyundaiFlags.USE_FCA.value
_FLAG_HAS_BSM = HyundaiFlags.HAS_BSM.value
_FLAG_HAS_LDA_BUTTON = HyundaiFlags.HAS_LDA_BUTTON.value
_FLAG_CANFD_CAMERA_SCC = HyundaiFlags.CANFD_CAMERA_SCC.value
_FLAG_CANFD_LKA_STEER_MSG = HyundaiFlags.CANFD_LKA_STEER_MSG.value
_FLAG_CANFD_LKA_STEER_MSG_ALT = HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
_SP_FLAG_NON_SCC = HyundaiFlagsSP.NON_SCC.value
_SP_FLAG_NON_SCC_NO_FCA = HyundaiFlagsSP.NON_SCC_NO_FCA.value
_SP_FLAG_NON_SCC_RADAR_FCA = HyundaiFlagsSP.NON_SCC_RADAR_FCA.value
_SP_FLAG_HAS_LKAS12 = HyundaiFlagsSP.HAS_LKAS12.value
_SP_FLAG_CCNC = HyundaiFlagsSP.CCNC.value

_ADAS_MSG_MAX_AGE_NS = 1_000_000_000
_AVM_MSG_MAX_AGE_NS = 2_500_000_000


def _register_optional_msg(parser: CANParser, msg_name: str) -> None:
  msg = parser.dbc.name_to_msg.get(msg_name)
  if msg is not None and msg.address not in parser.addresses:
    parser._add_message(msg_name, math.nan)


def _get_fresh_msg(parser: CANParser, msg_name: str, max_age_ns: int = _ADAS_MSG_MAX_AGE_NS) -> dict[str, float] | None:
  msg = parser.dbc.name_to_msg.get(msg_name)
  if msg is None:
    return None
  state = parser.message_states.get(msg.address)
  if state is None or state.first_seen_nanos == 0:
    return None
  last_update = parser._last_update_nanos
  if last_update > 0 and (last_update - state._last_ts) > max_age_ns:
    return None
  return dict.__getitem__(parser.vl, msg.address)


class CarState(CarStateBase, EsccCarStateBase, MadsCarState, CarStateExt):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    EsccCarStateBase.__init__(self)
    MadsCarState.__init__(self, CP, CP_SP)
    CarStateExt.__init__(self, CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0
    self.hba_control_mode = False
    self.headlamp_low = False
    self.headlamp_high = False
    self.headlamp_high_sw = False
    self._hba_ipc_counter = 0
    self._adas_ext_path = HYUNDAI_ADAS_EXT_PATH

    self.cruise_info = {}

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)

  def recent_button_interaction(self) -> bool:
    # On some newer model years, the CANCEL button acts as a pause/resume button based on the PCM state
    # To avoid re-engaging when openpilot cancels, check user engagement intention via buttons
    # Main button also can trigger an engagement on these cars
    if any(self.cruise_buttons):
      for btn in self.cruise_buttons:
        if btn in _ENABLE_BUTTONS_SET:
          return True
    return any(self.main_buttons)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_flags = self.CP.flags

    if cp_flags & _FLAG_CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()
    sp_flags = self.CP_SP.flags
    openpilot_long = self.CP.openpilotLongitudinalControl
    cp_vl = cp.vl
    cp_cam_vl = cp_cam.vl
    cp_cruise_vl = cp_cam_vl if cp_flags & _FLAG_CAMERA_SCC else cp_vl

    clu11 = cp_vl["CLU11"]
    self.is_metric = clu11["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    cgw1 = cp_vl["CGW1"]
    cgw2 = cp_vl["CGW2"]
    ret.doorOpen = bool(cgw1["CF_Gway_DrvDrSw"] or cgw1["CF_Gway_AstDrSw"] or
                        cgw2["CF_Gway_RLDrSw"] or cgw2["CF_Gway_RRDrSw"])

    ret.seatbeltUnlatched = cgw1["CF_Gway_DrvSeatBeltSw"] == 0

    whl_spd = cp_vl["WHL_SPD11"]
    whl_fl = whl_spd["WHL_SPD_FL"]
    whl_rr = whl_spd["WHL_SPD_RR"]
    self.parse_wheel_speeds(ret, whl_fl, whl_spd["WHL_SPD_FR"], whl_spd["WHL_SPD_RL"], whl_rr)
    ret.standstill = whl_fl <= STANDSTILL_THRESHOLD and whl_rr <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp_vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      # Mimic how dash converts to imperial.
      # Sorento is the only platform where CF_Clu_VehicleSpeed is already imperial when not is_metric
      # TODO: CGW_USM1->CF_Gway_DrLockSoundRValue may describe this
      if not self.is_metric and self.car_fingerprint != CAR.KIA_SORENTO:
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv

    sas11 = cp_vl["SAS11"]
    ret.steeringAngleDeg = sas11["SAS_Angle"]
    ret.steeringRateDeg = sas11["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cgw1["CF_Gway_TurnSigLh"], cgw1["CF_Gway_TurnSigRh"])
    mdps12 = cp_vl["MDPS12"]
    steer_tq = mdps12["CR_Mdps_StrColTq"]
    ret.steeringTorque = steer_tq
    ret.steeringTorqueEps = mdps12["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(steer_tq) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = mdps12["CF_Mdps_ToiUnavail"] != 0 or mdps12["CF_Mdps_ToiFlt"] != 0

    tcs13 = cp_vl["TCS13"]
    acc_enable = tcs13["ACCEnable"]
    # cruise state
    if openpilot_long:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.available = acc_enable == 0
      ret.cruiseState.enabled = tcs13["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    elif not (sp_flags & _SP_FLAG_NON_SCC):
      scc11 = cp_cruise_vl["SCC11"]
      scc_info = scc11["SCCInfoDisplay"]
      ret.cruiseState.available = scc11["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise_vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = scc_info == 4.
      ret.cruiseState.nonAdaptive = scc_info == 2.  # Shows 'Cruise Control' on dash
      ret.cruiseState.speed = scc11["VSetDis"] * speed_conv

    ret.brakePressed = tcs13["DriverOverride"] == 2  # 2 includes regen braking by user on HEV/EV
    ret.brakeHoldActive = cp_vl["TCS15"]["AVH_LAMP"] == 2  # 0 OFF, 1 ERROR, 2 ACTIVE, 3 READY
    ret.parkingBrake = tcs13["PBRAKE_ACT"] == 1
    tcs11 = cp_vl["TCS11"]
    ret.espDisabled = tcs11["TCS_PAS"] == 1
    ret.espActive = tcs11["ABS_ACT"] == 1
    ret.accFaulted = acc_enable != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if cp_flags & _FLAG_HYBRID_EV_FCEV:
      if cp_flags & _FLAG_FCEV:
        ret.gasPressed = cp_vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif cp_flags & _FLAG_HYBRID:
        ret.gasPressed = cp_vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp_vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp_vl["EMS16"]["CF_Ems_AclAct"])

    # Gear Selection via Cluster - For those Kia/Hyundai which are not fully discovered, we can use the Cluster Indicator for Gear Selection,
    # as this seems to be standard over all cars, but is not the preferred method.
    if cp_flags & _FLAG_HYBRID_EV:
      gear = cp_vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif cp_flags & _FLAG_FCEV:
      gear = cp_vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif cp_flags & _FLAG_CLUSTER_GEARS:
      gear = cp_vl["CLU15"]["CF_Clu_Gear"]
    elif cp_flags & _FLAG_TCU_GEARS:
      gear = cp_vl["TCU12"]["CUR_GR"]
    else:
      gear = cp_vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if (not openpilot_long or (cp_flags & _FLAG_CAMERA_SCC)) and not (sp_flags & _SP_FLAG_NON_SCC):
      use_fca = cp_flags & _FLAG_USE_FCA
      aeb_msg = cp_cruise_vl["FCA11" if use_fca else "SCC12"]
      aeb_sig = "FCA_CmdAct" if use_fca else "AEB_CmdAct"
      aeb_warning = aeb_msg["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise_vl["SCC12"]["TakeOverReq"] == 1  # sometimes only SCC system shows an FCW
      aeb_braking = aeb_msg["CF_VSM_DecCmdAct"] != 0 or aeb_msg[aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if cp_flags & _FLAG_HAS_BSM:
      lca11 = cp_vl["LCA11"]
      ret.leftBlindspot = lca11["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = lca11["CF_Lca_IndRight"] != 0

    # save the entire LKAS11 and CLU11
    self.lkas11 = cp_cam_vl["LKAS11"].copy()
    self.clu11 = clu11.copy()
    self.hba_control_mode = bool(cgw1.get("CF_Gway_HBAControlMode", 0))
    self.headlamp_low = bool(cgw1.get("CF_Gway_HeadLampLow", 0))
    self.headlamp_high = bool(cgw1.get("CF_Gway_HeadLampHigh", 0))
    self.headlamp_high_sw = bool(cgw1.get("CF_Gway_HLpHighSw", 0))
    self._hba_ipc_counter += 1
    if self._hba_ipc_counter >= 5:
      self._hba_ipc_counter = 0
      write_hba_car_state(
        self.hba_control_mode,
        self.headlamp_low,
        self.headlamp_high,
        self.headlamp_high_sw,
        int(self.lkas11.get("CF_Lkas_HbaSysState", 0)),
        int(self.lkas11.get("CF_Lkas_HbaLamp", 0)),
      )
      adas_ext = self._build_adas_ext(cp, cp_cam)
      if adas_ext.avail_mask:
        write_hyundai_adas_ext(adas_ext, path=self._adas_ext_path)
    self.steer_state = mdps12["CF_Mdps_ToiActive"]  # 0 NOT ACTIVE, 1 ACTIVE
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    clu11_all = cp.vl_all["CLU11"]
    sw_state = clu11_all["CF_Clu_CruiseSwState"]
    if sw_state:
      self.cruise_buttons.extend(sw_state)
    sw_main = clu11_all["CF_Clu_CruiseSwMain"]
    if sw_main:
      self.main_buttons.extend(sw_main)
    if cp_flags & _FLAG_HAS_LDA_BUTTON:
      self.lda_button = cp_vl["BCM_PO_11"]["LDA_BTN"]

    cur_cruise = self.cruise_buttons[-1]
    cur_main = self.main_buttons[-1]
    if cur_cruise != prev_cruise_buttons or cur_main != prev_main_buttons or self.lda_button != prev_lda_button:
      ret.buttonEvents = [*create_button_events(cur_cruise, prev_cruise_buttons, BUTTONS_DICT),
                          *create_button_events(cur_main, prev_main_buttons, _MAIN_BUTTON_DICT),
                          *create_button_events(self.lda_button, prev_lda_button, _LDA_BUTTON_DICT)]

    if openpilot_long:
      ret.cruiseState.available = self.get_main_cruise(ret)

    CarStateExt.update_ext(self, ret, ret_sp, can_parsers, speed_conv)

    ret.blockPcmEnable = not self.recent_button_interaction()

    # low speed steer alert hysteresis logic (only for cars with steer cut off above 10 m/s)
    min_steer_speed = self.CP.minSteerSpeed
    if ret.vEgo < (min_steer_speed + 2.) and min_steer_speed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (min_steer_speed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    return ret, ret_sp

  def update_canfd(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_vl = cp.vl
    cp_cam_vl = cp_cam.vl
    cp_flags = self.CP.flags
    sp_flags = self.CP_SP.flags

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.is_metric = cp_vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if cp_flags & _FLAG_HYBRID_EV:
      ret.gasPressed = cp_vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp_vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    tcs = cp_vl["TCS"]
    ret.brakePressed = tcs["DriverBraking"] == 1

    doors = cp_vl["DOORS_SEATBELTS"]
    ret.doorOpen = doors["DRIVER_DOOR"] == 1
    ret.seatbeltUnlatched = doors["DRIVER_SEATBELT"] == 0

    gear = cp_vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # TODO: figure out positions
    whl = cp_vl["WHEEL_SPEEDS"]
    whl_fl = whl["WHL_SpdFLVal"]
    whl_fr = whl["WHL_SpdFRVal"]
    whl_rl = whl["WHL_SpdRLVal"]
    whl_rr = whl["WHL_SpdRRVal"]
    self.parse_wheel_speeds(ret, whl_fl, whl_fr, whl_rl, whl_rr)
    ret.standstill = (whl_fl <= STANDSTILL_THRESHOLD and whl_fr <= STANDSTILL_THRESHOLD and
                      whl_rl <= STANDSTILL_THRESHOLD and whl_rr <= STANDSTILL_THRESHOLD)

    steer_sens = cp_vl["STEERING_SENSORS"]
    ret.steeringRateDeg = steer_sens["STEERING_RATE"]
    ret.steeringAngleDeg = steer_sens["STEERING_ANGLE"]
    mdps = cp_vl["MDPS"]
    steer_tq = mdps["MDPS_StrTqSnsrVal"]
    ret.steeringTorque = steer_tq
    ret.steeringTorqueEps = mdps["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(steer_tq) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = mdps["MDPS_LkaFailSta"] != 0

    # TODO: alt signal usage may be described by cp.vl['BLINKERS']['USE_ALT_LAMP']
    blinkers = cp_vl["BLINKERS"]
    if self.car_fingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN or (sp_flags & _SP_FLAG_CCNC):
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, blinkers["LEFT_LAMP_ALT"], blinkers["RIGHT_LAMP_ALT"])
    else:
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, blinkers["LEFT_LAMP"], blinkers["RIGHT_LAMP"])
    if cp_flags & _FLAG_HAS_BSM:
      bsm = cp_vl["ADAS_CMD_50_50ms"]
      ret.leftBlindspot = bool(bsm["BCW_LtIndSta"])
      ret.rightBlindspot = bool(bsm["BCW_RtIndSta"])

    # cruise state
    # CAN FD cars enable on main button press, set available if no TCS faults preventing engagement
    acc_enable = tcs["ACCEnable"]
    ret.cruiseState.available = acc_enable == 0
    openpilot_long = self.CP.openpilotLongitudinalControl
    if openpilot_long:
      # These are not used for engage/disengage since openpilot keeps track of state using the buttons
      ret.cruiseState.enabled = tcs["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      scc_ctrl = (cp_cam_vl if cp_flags & _FLAG_CANFD_CAMERA_SCC else cp_vl)["SCC_CONTROL"]
      ret.cruiseState.enabled = scc_ctrl["ACCMode"] in (1, 2)
      ret.cruiseState.standstill = scc_ctrl["CRUISE_STANDSTILL"] == 1
      ret.cruiseState.speed = scc_ctrl["VSetDis"] * speed_factor
      self.cruise_info = scc_ctrl.copy()

    # Manual Speed Limit Assist is a feature that replaces non-adaptive cruise control on EV CAN FD platforms.
    # It limits the vehicle speed, overridable by pressing the accelerator past a certain point.
    # The car will brake, but does not respect positive acceleration commands in this mode
    # TODO: find this message on ICE & HYBRID cars + cruise control signals (if exists)
    if cp_flags & _FLAG_EV:
      ret.cruiseState.nonAdaptive = cp_vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    btn_msg_name = self.cruise_btns_msg_canfd
    btn_all = cp.vl_all[btn_msg_name]
    if btn_all["CRUISE_BUTTONS"]:
      self.cruise_buttons.extend(btn_all["CRUISE_BUTTONS"])
    if btn_all["ADAPTIVE_CRUISE_MAIN_BTN"]:
      self.main_buttons.extend(btn_all["ADAPTIVE_CRUISE_MAIN_BTN"])
    btn_vl = cp_vl[btn_msg_name]
    self.lda_button = btn_vl["LDA_BTN"]
    self.buttons_counter = btn_vl["COUNTER"]
    ret.accFaulted = acc_enable != 0  # 0 ACC CONTROL ENABLED, 1-3 ACC CONTROL DISABLED

    if cp_flags & _FLAG_CANFD_LKA_STEER_MSG:
      self.lfa_block_msg = (cp_cam_vl["CAM_0x362"] if cp_flags & _FLAG_CANFD_LKA_STEER_MSG_ALT
                            else cp_cam_vl["CAM_0x2a4"]).copy()

    MadsCarState.update_mads_canfd(self, ret, can_parsers)

    cur_cruise = self.cruise_buttons[-1]
    cur_main = self.main_buttons[-1]
    if cur_cruise != prev_cruise_buttons or cur_main != prev_main_buttons or self.lda_button != prev_lda_button:
      ret.buttonEvents = [*create_button_events(cur_cruise, prev_cruise_buttons, BUTTONS_DICT),
                          *create_button_events(cur_main, prev_main_buttons, _MAIN_BUTTON_DICT),
                          *create_button_events(self.lda_button, prev_lda_button, _LDA_BUTTON_DICT)]

    if openpilot_long:
      ret.cruiseState.available = self.get_main_cruise(ret)

    CarStateExt.update_canfd_ext(self, ret, ret_sp, can_parsers, speed_factor)

    ret.blockPcmEnable = not self.recent_button_interaction()

    return ret, ret_sp

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      # TODO: this can be removed once we add dynamic support to vl_all
      msgs += [
        # this message is 50Hz but the ECU frequently stops transmitting for ~0.5s
        ("CRUISE_BUTTONS", 1)
      ]
    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
    }

  def _fca_parser(self, cp: CANParser, cp_cam: CANParser) -> CANParser:
    if self.CP_SP.flags & _SP_FLAG_NON_SCC:
      return cp if (self.CP_SP.flags & _SP_FLAG_NON_SCC_RADAR_FCA) else cp_cam
    return cp_cam if (self.CP.flags & _FLAG_CAMERA_SCC) else cp

  def _build_adas_ext(self, cp: CANParser, cp_cam: CANParser) -> HyundaiAdasExt:
    avail_mask = 0

    bsm_stat = bsm_ind_left = bsm_ind_right = 0
    bsm_rcta_stat = bsm_rcta_left = bsm_rcta_right = 0
    bsm_rcw_stat = bsm_rcw_warning = bsm_sound_warn_stat = 0
    bsm_corner_warn_mask = bsm_clu_sound_warn = 0
    lca11 = _get_fresh_msg(cp, "LCA11")
    if lca11 is not None:
      avail_mask |= AVAIL_BSM
      bsm_stat = int(lca11.get("CF_Lca_Stat", 0))
      bsm_ind_left = int(lca11.get("CF_Lca_IndLeft", 0))
      bsm_ind_right = int(lca11.get("CF_Lca_IndRight", 0))
      bsm_rcta_stat = int(lca11.get("CF_Rcta_Stat", 0))
      bsm_rcta_left = int(lca11.get("CF_RCTA_IndLeft", 0))
      bsm_rcta_right = int(lca11.get("CF_RCTA_IndRight", 0))
      bsm_rcw_stat = int(lca11.get("CF_Rcw_Stat", 0))
      bsm_rcw_warning = int(lca11.get("CF_RCW_Warning", 0))
      bsm_sound_warn_stat = int(lca11.get("CF_Lca_SndWan_Stat", 0))
      bsm_corner_warn_mask = (
        (1 if lca11.get("CF_FL_SndWan", 0) else 0)
        | (2 if lca11.get("CF_FR_SndWan", 0) else 0)
        | (4 if lca11.get("CF_RL_SndWan", 0) else 0)
        | (8 if lca11.get("CF_RR_SndWan", 0) else 0)
      )
      bsm_clu_sound_warn = 1 if lca11.get("CF_SndWarnForClu", 0) else 0

    pas_option = pas_system_on = pas_distance_mode = 0
    pas_fl = pas_fc = pas_fr = pas_rl = pas_rc = pas_rr = 0
    pas_front_sound = pas_rear_sound = pas_check_sound = 0
    pas11 = _get_fresh_msg(cp, "PAS11")
    if pas11 is not None:
      avail_mask |= AVAIL_PARKING
      pas_option = int(pas11.get("CF_Gway_PASOption", 0))
      pas_system_on = int(pas11.get("CF_Gway_PASSystemOn", 0))
      pas_distance_mode = int(pas11.get("CF_Gway_PASDistance", 0))
      pas_fl = int(pas11.get("CF_Gway_PASDisplayFLH", 0))
      pas_fc = int(pas11.get("CF_Gway_PASDisplayFCTR", 0))
      pas_fr = int(pas11.get("CF_Gway_PASDisplayFRH", 0))
      pas_rl = int(pas11.get("CF_Gway_PASDisplayRLH", 0))
      pas_rc = int(pas11.get("CF_Gway_PASDisplayRCTR", 0))
      pas_rr = int(pas11.get("CF_Gway_PASDisplayRRH", 0))
      pas_front_sound = int(pas11.get("CF_Gway_PASFsound", 0))
      pas_rear_sound = int(pas11.get("CF_Gway_PASRsound", 0))
      pas_check_sound = int(pas11.get("CF_Gway_PASCheckSound", 0))

    avm_view = avm_ready = 0
    avm_msg = _get_fresh_msg(cp, "AVM_HU_PE_00", max_age_ns=_AVM_MSG_MAX_AGE_NS)
    if avm_msg is not None:
      avail_mask |= AVAIL_AVM
      avm_view = int(avm_msg.get("AVM_View", 0))
      avm_ready = int(avm_msg.get("AVM_Ready", 0))

    mfc_fcw_sys_state = mfc_fcw_warning = mfc_fcw_bas_req = 0
    mfc_fusion_state = mfc_ldws_left_warning = mfc_ldws_right_warning = 0
    mfc_sys_warning = mfc_hba_sys_state = mfc_hba_lamp = 0
    lkas11_msg = _get_fresh_msg(cp_cam, "LKAS11")
    if lkas11_msg is not None:
      avail_mask |= AVAIL_MFC
      mfc_fcw_sys_state = int(lkas11_msg.get("CF_Lkas_FcwSysState", 0))
      mfc_fcw_warning = int(lkas11_msg.get("CF_Lkas_FcwCollisionWarning", 0))
      mfc_fcw_bas_req = 1 if lkas11_msg.get("CF_Lkas_FcwBasReq", 0) else 0
      mfc_fusion_state = int(lkas11_msg.get("CF_Lkas_FusionState", 0))
      mfc_ldws_left_warning = int(lkas11_msg.get("CF_Lkas_LdwsLHWarning", 0))
      mfc_ldws_right_warning = int(lkas11_msg.get("CF_Lkas_LdwsRHWarning", 0))
      mfc_sys_warning = int(lkas11_msg.get("CF_Lkas_SysWarning", 0))
      mfc_hba_sys_state = int(lkas11_msg.get("CF_Lkas_HbaSysState", 0))
      mfc_hba_lamp = 1 if lkas11_msg.get("CF_Lkas_HbaLamp", 0) else 0

    mfc_daw_status = mfc_tsr_status = mfc_tsr_speed_kph = 0
    lkas12_msg = _get_fresh_msg(cp_cam, "LKAS12")
    if lkas12_msg is not None:
      avail_mask |= AVAIL_LKAS12
      mfc_daw_status = int(lkas12_msg.get("CF_LkasDawStatus", 0))
      mfc_tsr_status = int(lkas12_msg.get("CF_LkasTsrStatus", 0))
      mfc_tsr_speed_kph = int(lkas12_msg.get("CF_Lkas_TsrSpeed_Display_Clu", 0))

    fca_status = fca_warn = fca_cmd_act = fca_stop_req = 0
    fca_ttc_ms = DEFAULT_FCA_TTC_MS
    fca_rel_vel_mps = 0.0
    fca11_msg = _get_fresh_msg(self._fca_parser(cp, cp_cam), "FCA11")
    if fca11_msg is not None:
      avail_mask |= AVAIL_FCA
      fca_status = int(fca11_msg.get("FCA_Status", 0))
      fca_warn = int(fca11_msg.get("CF_VSM_Warn", 0))
      fca_cmd_act = 1 if fca11_msg.get("FCA_CmdAct", 0) else 0
      fca_stop_req = 1 if fca11_msg.get("FCA_StopReq", 0) else 0
      fca_ttc_ms = int(round(fca11_msg.get("FCA_TimetoCollision", DEFAULT_FCA_TTC_MS)))
      fca_rel_vel_mps = float(fca11_msg.get("FCA_RelativeVelocity", 0.0))

    return HyundaiAdasExt(
      avail_mask=avail_mask,
      bsm_stat=bsm_stat,
      bsm_ind_left=bsm_ind_left,
      bsm_ind_right=bsm_ind_right,
      bsm_rcta_stat=bsm_rcta_stat,
      bsm_rcta_left=bsm_rcta_left,
      bsm_rcta_right=bsm_rcta_right,
      bsm_rcw_stat=bsm_rcw_stat,
      bsm_rcw_warning=bsm_rcw_warning,
      bsm_sound_warn_stat=bsm_sound_warn_stat,
      bsm_corner_warn_mask=bsm_corner_warn_mask,
      bsm_clu_sound_warn=bsm_clu_sound_warn,
      pas_option=pas_option,
      pas_system_on=pas_system_on,
      pas_distance_mode=pas_distance_mode,
      pas_fl=pas_fl,
      pas_fc=pas_fc,
      pas_fr=pas_fr,
      pas_rl=pas_rl,
      pas_rc=pas_rc,
      pas_rr=pas_rr,
      pas_front_sound=pas_front_sound,
      pas_rear_sound=pas_rear_sound,
      pas_check_sound=pas_check_sound,
      avm_view=avm_view,
      avm_ready=avm_ready,
      mfc_fcw_sys_state=mfc_fcw_sys_state,
      mfc_fcw_warning=mfc_fcw_warning,
      mfc_fcw_bas_req=mfc_fcw_bas_req,
      mfc_fusion_state=mfc_fusion_state,
      mfc_ldws_left_warning=mfc_ldws_left_warning,
      mfc_ldws_right_warning=mfc_ldws_right_warning,
      mfc_sys_warning=mfc_sys_warning,
      mfc_hba_sys_state=mfc_hba_sys_state,
      mfc_hba_lamp=mfc_hba_lamp,
      mfc_daw_status=mfc_daw_status,
      mfc_tsr_status=mfc_tsr_status,
      mfc_tsr_speed_kph=mfc_tsr_speed_kph,
      fca_status=fca_status,
      fca_warn=fca_warn,
      fca_cmd_act=fca_cmd_act,
      fca_stop_req=fca_stop_req,
      fca_ttc_ms=fca_ttc_ms,
      fca_rel_vel_mps=fca_rel_vel_mps,
    )

  def get_can_parsers(self, CP, CP_SP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    dbc_name = DBC[CP.carFingerprint][Bus.pt]
    pt_parser = CANParser(dbc_name, [], 0)
    cam_parser = CANParser(dbc_name, [], 2)

    # Register optional ADAS telemetry messages with ignore_alive=True (math.nan)
    # so vehicles lacking PAS11, AVM, LKAS12, LCA11, or OEM FCA11 never fail can_valid.
    _register_optional_msg(pt_parser, "PAS11")
    _register_optional_msg(pt_parser, "AVM_HU_PE_00")
    if not (CP.flags & HyundaiFlags.HAS_BSM):
      _register_optional_msg(pt_parser, "LCA11")
    if not (CP_SP.flags & HyundaiFlagsSP.HAS_LKAS12):
      _register_optional_msg(cam_parser, "LKAS12")

    if CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      fca_parser = pt_parser if (CP_SP.flags & HyundaiFlagsSP.NON_SCC_RADAR_FCA) else cam_parser
      fca_required = not (CP_SP.flags & HyundaiFlagsSP.NON_SCC_NO_FCA)
    else:
      fca_parser = cam_parser if (CP.flags & HyundaiFlags.CAMERA_SCC) else pt_parser
      fca_required = (not CP.openpilotLongitudinalControl or bool(CP.flags & HyundaiFlags.CAMERA_SCC)) and bool(CP.flags & HyundaiFlags.USE_FCA)
    if not fca_required:
      _register_optional_msg(fca_parser, "FCA11")

    return {
      Bus.pt: pt_parser,
      Bus.cam: cam_parser,
    }
