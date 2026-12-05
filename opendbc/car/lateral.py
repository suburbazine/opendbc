import math
from dataclasses import dataclass
from opendbc.car import structs, rate_limit, DT_CTRL, ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.vehicle_model import VehicleModel


def _clip(val: float, lo: float, hi: float) -> float:
  if val < lo:
    val = lo
  if val > hi:
    val = hi
  return float(val)


def _interp(x: float, xp: list[float], fp: list[float]) -> float:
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

FRICTION_THRESHOLD = 0.2

# - ISO 11270
ISO_LATERAL_ACCEL = 3.0  # m/s^2
ISO_LATERAL_JERK = 5.0  # m/s^3

# - Common angle/curvature safety limits
# Add extra tolerance for average banked road since safety doesn't have the roll
AVERAGE_ROAD_ROLL = 0.06  # ~3.4 degrees, 6% superelevation. higher actual roll lowers lateral acceleration
MAX_LATERAL_ACCEL = ISO_LATERAL_ACCEL + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL)  # ~3.6 m/s^2
# Lower than ISO 11270 lateral jerk limit (5.0 m/s^3) with bank tolerance, matches safety MAX_LATERAL_JERK
MAX_LATERAL_JERK = 3.0 + (ACCELERATION_DUE_TO_GRAVITY * AVERAGE_ROAD_ROLL)  # ~3.6 m/s^3


# TODO: deprecate in favor of vehicle-model-based limiting
#  (need to solve cars having different steering ratios, etc.)
@dataclass
class AngleSteeringLimits:
  # uses apply_std_steer_angle_limits
  STEER_ANGLE_MAX: float
  ANGLE_RATE_LIMIT_UP: tuple[list[float], list[float]]
  ANGLE_RATE_LIMIT_DOWN: tuple[list[float], list[float]]


@dataclass
class AngleSteeringLimitsVM:
  # uses apply_steer_angle_limits_vm
  # Max accepted by the EPS
  STEER_ANGLE_MAX: float
  MAX_LATERAL_ACCEL: float = MAX_LATERAL_ACCEL
  MAX_LATERAL_JERK: float = MAX_LATERAL_JERK
  # Used for comfort or to prevent faults at low speed
  MAX_ANGLE_RATE: float = math.inf


@dataclass
class CurvatureSteeringLimits:
  # Max accepted by the EPS
  CURVATURE_MAX: float
  MAX_LATERAL_ACCEL: float = MAX_LATERAL_ACCEL
  MAX_LATERAL_JERK: float = MAX_LATERAL_JERK

  def apply_limits(self, apply_curvature: float, apply_curvature_last: float, v_ego: float, curvature: float,
                   lat_active: bool, steer_step: int) -> float:
    """Apply accel and jerk constraints to curvature."""
    if v_ego < 1:
      v_ego = 1
    v_ego_sq = v_ego * v_ego

    # *** max lateral accel limit ***
    max_curvature = self.MAX_LATERAL_ACCEL / v_ego_sq
    new_apply_curvature = _clip(apply_curvature, -max_curvature, max_curvature)

    # *** max lateral jerk limit ***
    max_jerk = (self.MAX_LATERAL_JERK / v_ego_sq) * (steer_step * DT_CTRL)
    new_apply_curvature = _clip(new_apply_curvature, apply_curvature_last - max_jerk, apply_curvature_last + max_jerk)

    # curvature is current curvature when inactive
    if not lat_active:
      new_apply_curvature = curvature

    # prevent fault
    return _clip(new_apply_curvature, -self.CURVATURE_MAX, self.CURVATURE_MAX)


def apply_driver_steer_torque_limits(apply_torque: int, apply_torque_last: int, driver_torque: float, LIMITS, steer_max: int | None = None):
  # some safety modes utilize a dynamic max steer
  if steer_max is None:
    steer_max = LIMITS.STEER_MAX

  # limits due to driver torque
  drv_scaled = driver_torque * LIMITS.STEER_DRIVER_FACTOR
  drv_allow = LIMITS.STEER_DRIVER_ALLOWANCE
  drv_mult = LIMITS.STEER_DRIVER_MULTIPLIER
  driver_max_torque = steer_max + (drv_allow + drv_scaled) * drv_mult
  driver_min_torque = -steer_max + (-drv_allow + drv_scaled) * drv_mult
  max_steer_allowed = steer_max if steer_max < driver_max_torque else driver_max_torque
  if max_steer_allowed < 0:
    max_steer_allowed = 0
  min_steer_allowed = -steer_max if -steer_max > driver_min_torque else driver_min_torque
  if min_steer_allowed > 0:
    min_steer_allowed = 0
  if apply_torque < min_steer_allowed:
    apply_torque = min_steer_allowed
  if apply_torque > max_steer_allowed:
    apply_torque = max_steer_allowed

  # slow rate if steer torque increases in magnitude
  delta_up = LIMITS.STEER_DELTA_UP
  delta_down = LIMITS.STEER_DELTA_DOWN
  if apply_torque_last > 0:
    lo = apply_torque_last - delta_down
    if lo < -delta_up:
      lo = -delta_up
    hi = apply_torque_last + delta_up
  else:
    lo = apply_torque_last - delta_up
    hi = apply_torque_last + delta_down
    if hi > delta_up:
      hi = delta_up
  if apply_torque < lo:
    apply_torque = lo
  if apply_torque > hi:
    apply_torque = hi

  return round(apply_torque)


def apply_dist_to_meas_limits(val, val_last, val_meas,
                              STEER_DELTA_UP, STEER_DELTA_DOWN,
                              STEER_ERROR_MAX, STEER_MAX):
  # limits due to comparison of commanded val VS measured val (torque/angle/curvature)
  max_lim = min(max(val_meas + STEER_ERROR_MAX, STEER_ERROR_MAX), STEER_MAX)
  min_lim = max(min(val_meas - STEER_ERROR_MAX, -STEER_ERROR_MAX), -STEER_MAX)

  val = _clip(val, min_lim, max_lim)

  # slow rate if val increases in magnitude
  if val_last > 0:
    val = _clip(val,
                max(val_last - STEER_DELTA_DOWN, -STEER_DELTA_UP),
                val_last + STEER_DELTA_UP)
  else:
    val = _clip(val,
                val_last - STEER_DELTA_UP,
                min(val_last + STEER_DELTA_DOWN, STEER_DELTA_UP))

  return val


def apply_meas_steer_torque_limits(apply_torque, apply_torque_last, motor_torque, LIMITS):
  return int(round(apply_dist_to_meas_limits(apply_torque, apply_torque_last, motor_torque,
                                             LIMITS.STEER_DELTA_UP, LIMITS.STEER_DELTA_DOWN,
                                             LIMITS.STEER_ERROR_MAX, LIMITS.STEER_MAX)))


def apply_std_steer_angle_limits(apply_angle: float, apply_angle_last: float, v_ego: float, steering_angle: float,
                                 lat_active: bool, limits: AngleSteeringLimits) -> float:
  # pick angle rate limits based on wind up/down
  steer_up = apply_angle_last * apply_angle >= 0. and abs(apply_angle) > abs(apply_angle_last)
  rate_limits = limits.ANGLE_RATE_LIMIT_UP if steer_up else limits.ANGLE_RATE_LIMIT_DOWN

  angle_rate_lim = _interp(v_ego, rate_limits[0], rate_limits[1])
  new_apply_angle = _clip(apply_angle, apply_angle_last - angle_rate_lim, apply_angle_last + angle_rate_lim)

  # angle is current steering wheel angle when inactive on all angle cars
  if not lat_active:
    new_apply_angle = steering_angle

  return _clip(new_apply_angle, -limits.STEER_ANGLE_MAX, limits.STEER_ANGLE_MAX)


def get_max_angle_delta_vm(v_ego_raw: float, VM: VehicleModel, limits):
  """Calculate the maximum steering angle rate based on lateral jerk limits."""
  max_curvature_rate_sec = limits.ANGLE_LIMITS.MAX_LATERAL_JERK / (v_ego_raw * v_ego_raw)  # (1/m)/s
  max_angle_rate_sec = math.degrees(VM.get_steer_from_curvature(max_curvature_rate_sec, v_ego_raw, 0))  # deg/s
  return max_angle_rate_sec * (DT_CTRL * limits.STEER_STEP)


def get_max_angle_vm(v_ego_raw: float, VM: VehicleModel, limits):
  """Calculate the maximum steering angle based on lateral acceleration limits."""
  max_curvature = limits.ANGLE_LIMITS.MAX_LATERAL_ACCEL / (v_ego_raw * v_ego_raw)  # 1/m
  return math.degrees(VM.get_steer_from_curvature(max_curvature, v_ego_raw, 0))  # deg


def apply_steer_angle_limits_vm(apply_angle: float, apply_angle_last: float, v_ego_raw: float, steering_angle: float,
                                lat_active: bool, limits, VM: VehicleModel) -> float:
  """Apply jerk, accel, and safety limit constraints to steering angle."""
  if v_ego_raw < 1:
    v_ego_raw = 1

  # *** max lateral jerk limit ***
  max_angle_delta = get_max_angle_delta_vm(v_ego_raw, VM, limits)

  # prevent fault/low speed comfort
  if max_angle_delta > limits.ANGLE_LIMITS.MAX_ANGLE_RATE:
    max_angle_delta = limits.ANGLE_LIMITS.MAX_ANGLE_RATE
  new_apply_angle = rate_limit(apply_angle, apply_angle_last, -max_angle_delta, max_angle_delta)

  # *** max lateral accel limit ***
  max_angle = get_max_angle_vm(v_ego_raw, VM, limits)
  new_apply_angle = _clip(new_apply_angle, -max_angle, max_angle)

  # angle is current angle when inactive
  if not lat_active:
    new_apply_angle = steering_angle

  # prevent fault
  return _clip(new_apply_angle, -limits.ANGLE_LIMITS.STEER_ANGLE_MAX, limits.ANGLE_LIMITS.STEER_ANGLE_MAX)


def common_fault_avoidance(fault_condition: bool, request: bool, above_limit_frames: int,
                           max_above_limit_frames: int, max_mismatching_frames: int = 1):
  """
  Several cars have the ability to work around their EPS limits by cutting the
  request bit of their LKAS message after a certain number of frames above the limit.
  """

  # Count up to max_above_limit_frames, at which point we need to cut the request for above_limit_frames to avoid a fault
  if request and fault_condition:
    above_limit_frames += 1
  else:
    above_limit_frames = 0

  # Once we cut the request bit, count additionally to max_mismatching_frames before setting the request bit high again.
  # Some brands do not respect our workaround without multiple messages on the bus, for example
  if above_limit_frames > max_above_limit_frames:
    request = False

  if above_limit_frames >= max_above_limit_frames + max_mismatching_frames:
    above_limit_frames = 0

  return above_limit_frames, request


def apply_center_deadzone(error, deadzone):
  if (error > - deadzone) and (error < deadzone):
    error = 0.
  return error


def get_friction(lateral_accel_error: float, lateral_accel_deadzone: float, friction_threshold: float,
                 torque_params: structs.CarParams.LateralTorqueTuning) -> float:
  # TODO torque params' friction should be in lat accel space, not torque space
  err = apply_center_deadzone(lateral_accel_error, lateral_accel_deadzone)
  max_f = torque_params.friction * torque_params.latAccelFactor
  if err >= friction_threshold:
    return float(max_f)
  if err <= -friction_threshold:
    return float(-max_f)
  if friction_threshold > 0.0:
    return float((err / friction_threshold) * max_f)
  return float(err)
