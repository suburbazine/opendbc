"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from opendbc.car.lateral import apply_center_deadzone


def get_friction(lateral_accel_error: float, lateral_accel_deadzone: float, friction_threshold: float,
                 torque_params: structs.CarParams.LateralTorqueTuning) -> float:
  # TODO torque params' friction should be in lataxel space, not torque space
  err = apply_center_deadzone(lateral_accel_error, lateral_accel_deadzone)
  max_f = torque_params.friction
  if err >= friction_threshold:
    return float(max_f)
  if err <= -friction_threshold:
    return float(-max_f)
  if friction_threshold > 0.0:
    return float((err / friction_threshold) * max_f)
  return float(err)
