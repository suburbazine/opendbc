"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections import deque
from dataclasses import dataclass

from opendbc.car import structs, DT_CTRL
from opendbc.car.hyundai.values import CarControllerParams, HyundaiFlags
from opendbc.sunnypilot.car.hyundai.longitudinal.config import SCC14Family
from opendbc.sunnypilot.car.hyundai.longitudinal.helpers import get_car_config, jerk_limited_integrator
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

LongCtrlState = structs.CarControl.Actuators.LongControlState

_LONG_TUNING_FLAG = HyundaiFlagsSP.LONG_TUNING.value
_CANFD_FLAG = HyundaiFlags.CANFD.value
_ACCEL_MIN = CarControllerParams.ACCEL_MIN
_ACCEL_MAX = CarControllerParams.ACCEL_MAX
_JERK_UPPER_BP = (0.0, 5.0, 20.0)
_JERK_UPPER_V = (2.0, 3.0, 2.0)


def _interp2(x: float, xp: list[float], y0: float, y1: float) -> float:
  x1 = xp[1]
  if x >= x1:
    return y1
  x0 = xp[0]
  if x <= x0:
    return y0
  return y0 + (x - x0) * (y1 - y0) / (x1 - x0)


def _interp(x: float, xp: list[float] | tuple[float, ...], fp: list[float] | tuple[float, ...]) -> float:
  n = len(xp)
  if n == 1:
    return float(fp[0])
  if x >= xp[n - 1]:
    return float(fp[n - 1])
  if x <= xp[0]:
    return float(fp[0])
  for i in range(1, n):
    if x < xp[i]:
      x0 = xp[i - 1]
      return fp[i - 1] + (x - x0) * (fp[i] - fp[i - 1]) / (xp[i] - x0)
  return float(x)

DT = DT_CTRL * 2  # every SCC12 frame

# what the radar's own SCC sends the ESC for the same request, from the Kia Niro EV's stock cruise
ESC_JERK_LOWER = 0.5
ESC_JERK_LOWER_LEAD = 1.0
ESC_LEAD_GAP_A = 20.0
ESC_LEAD_GAP_T = 0.44
ESC_CLOSE_T_UPPER = 0.9
ESC_CLOSE_T_LOWER = 0.5
ESC_TRACK_BELOW = -0.5
ESC_TRACK_LAUNCH_V = 2.0
ESC_RATE_T = 0.1
ESC_BAND_LOWER_BP = [-2.5, -1.85, -1.25, -0.8, -0.45, -0.05, 0.05, 0.2, 0.45, 0.7]
ESC_BAND_LOWER_V = [0.07, 0.155, 0.19, 0.16, 0.145, 0.145, 0.065, 0.07, 0.02, 0.0]
ESC_BAND_UPPER_BP = [0.05, 0.2, 0.45, 0.8]
ESC_BAND_UPPER_V = [0.0, 0.024, 0.063, 0.085]
ESC_CANFD_BAND_PULL_AWAY = 1.0
ISO_JERK_LOWER_BP = [5.0, 20.0]
ISO_JERK_LOWER_V = [5.0, 2.5]
# Measured from stock Kia Stinger 3.3T SCC stop: 8AT idle creep creates a flat ~+0.65 m/s^2
# decel offset below ~7 km/h (1.7..2.3 m/s). Blend smoothly with speed and commanded braking.
LOW_SPEED_CREEP_V_BP = [1.7, 2.3]
LOW_SPEED_CREEP_A_BP = [0.0, 0.25]
# Measured from 11,004 steady Kia Stinger 3.3T frames: coast-to-hydraulic-pad transition across
# -0.35..-0.75 m/s^2 under-brakes by ~0.13 m/s^2 before hydraulic pads bite linearly by -0.70 m/s^2.
MID_BRAKE_DEADBAND_BP = [0.22, 0.40, 0.62, 0.85]
MID_BRAKE_DEADBAND_V = [0.0, 1.0, 1.0, 0.0]
MID_BRAKE_DEADBAND_V_BP = [2.0, 4.0]
# Measured from Kia Stinger 3.3T autonomous launches: ESC holds standstill brakes until aReq
# crosses ~+0.36..+0.60 m/s^2 (~1.0 s motionless delay), and low-speed light accel has deadband,
# while above ~15 mph (6.7 m/s) ESC already tracks aReqValue at ~1.05..1.09x (+0.008 m/s^2 error).
# Taper low_accel_deadband_offset out across 4.0..8.0 m/s (9..18 mph) to prevent cruise over-gain.
LAUNCH_ACCEL_V_BP = [0.5, 1.8]
LAUNCH_ACCEL_A_BP = [0.02, 0.12]
LOW_ACCEL_DEADBAND_BP = [0.02, 0.12, 0.25, 0.50]
LOW_ACCEL_DEADBAND_V = [0.0, 1.0, 1.0, 0.0]
LOW_ACCEL_DEADBAND_V_BP = [4.0, 8.0]


@dataclass(slots=True)
class LongitudinalState:
  desired_accel: float = 0.0
  actual_accel: float = 0.0
  accel_last: float = 0.0
  jerk_upper: float = 0.0
  jerk_lower: float = 0.0
  comfort_band_upper: float = 0.0
  comfort_band_lower: float = 0.0
  stopping: bool = False
  send_scc14: bool = True
  dec_cmd_act: bool = False


class LongitudinalController:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
    self.CP = CP
    self.CP_SP = CP_SP

    self.tuning = LongitudinalState()
    self.car_config = get_car_config(CP)

    self.accel_cmd = 0.0
    self.accel_cmd_hist: deque[float] = deque(maxlen=round(ESC_RATE_T / DT))
    self.lead_distance_bars = 2
    self.desired_accel = 0.0
    self.actual_accel = 0.0
    self.accel_last = 0.0
    self.jerk_upper = 0.0
    self.jerk_lower = 0.0
    self.comfort_band_upper = 0.0
    self.comfort_band_lower = 0.0
    self.stopping = False

  @property
  def enabled(self) -> bool:
    return bool(self.CP_SP.flags & _LONG_TUNING_FLAG)

  @property
  def scc14(self) -> SCC14Family:
    return self.car_config.scc14 if (self.CP_SP.flags & _LONG_TUNING_FLAG) else SCC14Family.RATE

  def _jerk_caps(self, velocity: float, long_control_state: LongCtrlState) -> tuple[float, float]:
    upper = _interp(velocity, _JERK_UPPER_BP, _JERK_UPPER_V) if long_control_state == LongCtrlState.pid else 0.5
    return upper, _interp2(velocity, ISO_JERK_LOWER_BP, ISO_JERK_LOWER_V[0], ISO_JERK_LOWER_V[1])

  def _lead_within(self, distance: float = float('inf')) -> bool:
    lead = getattr(self, 'lead_one', None)
    return lead is not None and bool(lead.status) and lead.dRel < distance

  def _calculate_esc_jerk(self, velocity: float, long_control_state: LongCtrlState) -> tuple[float, float]:
    following = ESC_LEAD_GAP_A + ESC_LEAD_GAP_T * self.lead_distance_bars * velocity
    free, near = self.car_config.jerk_lower_floor or (ESC_JERK_LOWER, ESC_JERK_LOWER_LEAD)
    floor_lower = near if self._lead_within(following) else free
    if self.stopping:
      return self.car_config.jerk_upper_floor, floor_lower
    hist = self.accel_cmd_hist
    rate = (self.accel_cmd - hist[0]) / (DT * len(hist)) if hist else 0.0
    # the request's own rate only while releasing braking or launching
    if self.accel_last >= ESC_TRACK_BELOW and velocity >= ESC_TRACK_LAUNCH_V:
      rate = 0.0
    gap = self.accel_cmd - self.accel_last
    upper = max(self.car_config.jerk_upper_floor, rate, gap / ESC_CLOSE_T_UPPER)
    lower = max(floor_lower, -rate, -gap / ESC_CLOSE_T_LOWER)
    upper_cap, lower_cap = self._jerk_caps(velocity, long_control_state)
    return min(upper, upper_cap), min(lower, lower_cap)

  def _calculate_stepped_jerk(self, velocity: float, long_control_state: LongCtrlState) -> tuple[float, float]:
    up_acc, lo_acc, up_brk, lo_brk = self.car_config.stepped_jerk
    upper, lower = (up_acc, lo_acc) if self.accel_last > 0.0 else (up_brk, lo_brk)
    upper_cap, lower_cap = self._jerk_caps(velocity, long_control_state)
    return min(upper, upper_cap), min(lower, lower_cap)

  def calculate_jerk(self, CC: structs.CarControl, CS, long_control_state: LongCtrlState) -> None:
    if not self.enabled:
      self.jerk_upper = 3.0 if long_control_state == LongCtrlState.pid else 1.0
      self.jerk_lower = 5.0
    elif not CC.longActive:
      self.jerk_upper = self.jerk_lower = 0.0
    else:
      if self.scc14 == SCC14Family.RATE:
        self.jerk_upper, self.jerk_lower = self._calculate_esc_jerk(CS.out.vEgo, long_control_state)
      elif self.scc14 == SCC14Family.STEPPED:
        self.jerk_upper, self.jerk_lower = self._calculate_stepped_jerk(CS.out.vEgo, long_control_state)
      else:
        self.jerk_upper, self.jerk_lower = self.car_config.scc14_jerk

  def calculate_accel(self, CC: structs.CarControl, CS=None) -> None:
    if not self.enabled:
      self.desired_accel = self.actual_accel = self.accel_cmd
      return

    if not CC.longActive:
      self.desired_accel = self.actual_accel = self.accel_last = 0.0
      return

    cfg = self.car_config
    ramps = self.scc14 != SCC14Family.ZEROS and self.scc14 != SCC14Family.NONE
    if self.stopping and ramps:
      self.desired_accel = 0.0
    else:
      accel_cmd = self.accel_cmd
      if not self.stopping and CS is not None:
        v_ego = CS.out.vEgo
        if accel_cmd < 0.0:
          neg_cmd = -accel_cmd
          if cfg.low_speed_brake_offset > 0.0:
            v_scale = _interp2(v_ego, LOW_SPEED_CREEP_V_BP, 1.0, 0.0)
            a_scale = _interp2(neg_cmd, LOW_SPEED_CREEP_A_BP, 0.0, 1.0)
            accel_cmd -= cfg.low_speed_brake_offset * v_scale * a_scale
          if cfg.mid_brake_deadband_offset > 0.0:
            mv_scale = _interp2(v_ego, MID_BRAKE_DEADBAND_V_BP, 0.0, 1.0)
            ma_scale = _interp(neg_cmd, MID_BRAKE_DEADBAND_BP, MID_BRAKE_DEADBAND_V)
            accel_cmd -= cfg.mid_brake_deadband_offset * mv_scale * ma_scale
        elif accel_cmd > 0.0:
          launch_add = 0.0
          if cfg.launch_accel_offset > 0.0:
            shortfall = cfg.launch_accel_offset - accel_cmd
            if shortfall > 0.0:
              v_scale = _interp2(v_ego, LAUNCH_ACCEL_V_BP, 1.0, 0.0)
              a_scale = _interp2(accel_cmd, LAUNCH_ACCEL_A_BP, 0.0, 1.0)
              launch_add = shortfall * v_scale * a_scale
          deadband_add = 0.0
          if cfg.low_accel_deadband_offset > 0.0:
            dv_scale = _interp2(v_ego, LOW_ACCEL_DEADBAND_V_BP, 1.0, 0.0)
            d_scale = _interp(accel_cmd, LOW_ACCEL_DEADBAND_BP, LOW_ACCEL_DEADBAND_V)
            deadband_add = cfg.low_accel_deadband_offset * dv_scale * d_scale
          accel_cmd += launch_add if launch_add >= deadband_add else deadband_add
      if accel_cmd < _ACCEL_MIN:
        accel_cmd = _ACCEL_MIN
      if accel_cmd > _ACCEL_MAX:
        accel_cmd = _ACCEL_MAX
      self.desired_accel = float(accel_cmd)
    if ramps:
      self.actual_accel = jerk_limited_integrator(self.desired_accel, self.accel_last, self.jerk_upper, self.jerk_lower, DT)
    else:
      self.actual_accel = self.desired_accel
    self.accel_last = self.actual_accel

  def calculate_comfort_band(self, CC: structs.CarControl, CS) -> None:
    self.comfort_band_upper = self.comfort_band_lower = 0.0
    if not self.enabled or not CC.longActive:
      return
    if self.CP.flags & _CANFD_FLAG:
      if self._lead_within() and self.lead_one.vRel < ESC_CANFD_BAND_PULL_AWAY:
        self.comfort_band_upper, self.comfort_band_lower = self.car_config.canfd_band
    elif self.car_config.scc14 == SCC14Family.RATE and self._lead_within() and not self.stopping:
      self.comfort_band_upper = _interp(self.actual_accel, ESC_BAND_UPPER_BP, ESC_BAND_UPPER_V)
      self.comfort_band_lower = _interp(self.actual_accel, ESC_BAND_LOWER_BP, ESC_BAND_LOWER_V)

  def get_tuning_state(self) -> None:
    self.tuning = LongitudinalState(
      desired_accel=self.desired_accel,
      actual_accel=self.actual_accel,
      accel_last=self.accel_last,
      jerk_upper=self.jerk_upper,
      jerk_lower=self.jerk_lower,
      comfort_band_upper=self.comfort_band_upper,
      comfort_band_lower=self.comfort_band_lower,
      stopping=self.stopping,
      send_scc14=self.scc14 != SCC14Family.NONE,
      dec_cmd_act=self.enabled and self.stopping and self.car_config.stop_dec_cmd_act,
    )

  def update_longitudinal(self, CC: structs.CarControl, CS) -> None:
    long_control_state = CC.actuators.longControlState
    self.accel_cmd = CC.actuators.accel
    self.lead_distance_bars = CC.hudControl.leadDistanceBars
    self.stopping = long_control_state == LongCtrlState.stopping

    self.calculate_jerk(CC, CS, long_control_state)
    self.calculate_accel(CC, CS)
    self.calculate_comfort_band(CC, CS)
    self.get_tuning_state()

    if CC.longActive:
      self.accel_cmd_hist.append(self.accel_cmd)
    else:
      self.accel_cmd_hist.clear()
