"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import get_lat_accel_from_steer
from opendbc.sunnypilot.car.tesla.hands_on_pause import HandsOnPause

# the EPS drops angle control, with a jolt, once the driver torque averages about 2.5 Nm over 0.25 s
RELEASE_MAX_TORQUE = 2.35 # Nm
RELEASE_MIN_TORQUE = 1.5 # Nm - about what turning the wheel slowly takes
RELEASE_FILTER_TAU = 0.03 # s - faster than the EPS average
RELEASE_SPEED_BP = [8., 12.] # m/s - the matched release fades out over this range

# driver torque that holds the wheel in a curve on the car's own power steering, fitted to manual driving
HOLDING_TORQUE_BASE = 0.35 # Nm
HOLDING_TORQUE_KNEE = 1.15 # Nm - reached around HOLDING_LAT_ACCEL_KNEE
HOLDING_LAT_ACCEL_KNEE = 0.5 # m/s^2
HOLDING_TORQUE_SLOPE = 0.4 # Nm per m/s^2

# at low speed a hand still resting on the wheel often turns it again, so it gets longer than an open one
OPEN_HAND_TORQUE = 0.5 # Nm - an open hand usually reads under 0.3
OPEN_HAND_TIME_V = [0.8, 0.3] # s - over RELEASE_SPEED_BP
STILL_WHEEL_RATE = 15. # deg/s
STILL_WHEEL_TIME_V = [0.5, 0.3] # s - over RELEASE_SPEED_BP, with an open hand the turn is likely over
RESTING_HAND_TIME_V = [2., 0.3] # s - over RELEASE_SPEED_BP
RESTING_HAND_RATE_BP = [10., 30.] # deg/s
RESTING_HAND_TORQUE_V = [1., 0.3] # Nm - lighter on a moving wheel


def get_release_torque(driver_torque: float, steering_angle: float, vEgo: float, VM: VehicleModel) -> float:
  """Driver torque to let go at. When slow it is what the car's own power steering needs there, so letting go hardly moves the wheel."""
  lat_accel = get_lat_accel_from_steer(steering_angle, vEgo, VM) * math.copysign(1., driver_torque)
  if lat_accel > 0:
    release_torque = HOLDING_TORQUE_BASE + HOLDING_TORQUE_KNEE * math.tanh(lat_accel / HOLDING_LAT_ACCEL_KNEE) + HOLDING_TORQUE_SLOPE * lat_accel
  else:
    # out of a curve the wheel would run away with the hand
    release_torque = float(np.interp(-lat_accel, [0., HOLDING_LAT_ACCEL_KNEE], [RELEASE_MIN_TORQUE, RELEASE_MAX_TORQUE]))
  release_torque = min(max(release_torque, RELEASE_MIN_TORQUE), RELEASE_MAX_TORQUE)
  return float(np.interp(vEgo, RELEASE_SPEED_BP, [release_torque, RELEASE_MAX_TORQUE]))


class EarlyRelease(HandsOnPause):
  """Lets go of the wheel before a firm pull makes the EPS drop angle control, and takes it back once the hand lets go."""
  def __init__(self, VM: VehicleModel):
    super().__init__()
    self.VM = VM
    self.open_hand_frames = 0
    self.still_wheel_frames = 0
    self.torque_filter = FirstOrderFilter(0.0, RELEASE_FILTER_TAU, DT_CTRL)

  def is_firm_pull(self, CS: structs.CarState) -> bool:
    return abs(self.torque_filter.x) > get_release_torque(self.torque_filter.x, CS.steeringAngleDeg, CS.vEgo, self.VM)

  def is_let_go(self, CS: structs.CarState) -> bool:
    driver_torque = abs(CS.steeringTorque)
    resting = driver_torque < float(np.interp(abs(CS.steeringRateDeg), RESTING_HAND_RATE_BP, RESTING_HAND_TORQUE_V))
    self.hands_off_frames = self.hands_off_frames + 1 if resting else 0
    # each is capped by the one before, as hands_off_frames restarts with each pause
    self.open_hand_frames = min(self.open_hand_frames + 1, self.hands_off_frames) if driver_torque < OPEN_HAND_TORQUE else 0
    self.still_wheel_frames = min(self.still_wheel_frames + 1, self.open_hand_frames) if abs(CS.steeringRateDeg) < STILL_WHEEL_RATE else 0
    return (self.still_wheel_frames * DT_CTRL >= float(np.interp(CS.vEgo, RELEASE_SPEED_BP, STILL_WHEEL_TIME_V)) or
            self.open_hand_frames * DT_CTRL >= float(np.interp(CS.vEgo, RELEASE_SPEED_BP, OPEN_HAND_TIME_V)) or
            self.hands_off_frames * DT_CTRL >= float(np.interp(CS.vEgo, RELEASE_SPEED_BP, RESTING_HAND_TIME_V)))

  def update(self, lat_requested: bool, hands_on_level: int, CS: structs.CarState) -> bool:
    self.torque_filter.update(CS.steeringTorque)
    return super().update(lat_requested, hands_on_level, CS)
