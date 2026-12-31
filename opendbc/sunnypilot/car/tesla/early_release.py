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

# the hand has let go once it is open, or steady on a still wheel, for this long
LET_GO_TIME = 0.2 # s
LET_GO_FRAMES = round(LET_GO_TIME / DT_CTRL)
START_MAX_RATE = 40. # deg/s - no start on a faster wheel, its measured angle lags
OPEN_HAND_TORQUE = 0.5 # Nm - an open hand usually reads under 0.3
KNOCK_FRAMES = 2 # taken off per frame over that, as the wheel's own weight can briefly read more
STEADY_HAND_TORQUE_RANGE = 0.4 # Nm
STILL_WHEEL_RATE = 15. # deg/s
BEND_ANGLE = 20. # deg - past this a steady pull into the bend is steering
# any other light hand may still be turning, so at low speed it gets longer
LIGHT_HAND_RATE_BP = [10., 30.] # deg/s
LIGHT_HAND_TORQUE_V = [1., 0.3] # Nm - lighter on a moving wheel
LIGHT_HAND_TIME_V = [2., LET_GO_TIME] # s - over RELEASE_SPEED_BP

# a hand that only shifted its grip gets the wheel back with a light pull, once per firm pull so a resting hand can't keep doing it
REGRIP_FRAMES = round(0.5 / DT_CTRL) # after the wheel is taken back
REGRIP_TORQUE = 1. # Nm
REGRIP_MIN_PULL = 0.4 # Nm - more than the hand was resting with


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
    self.steady_torque_min = 0.0
    self.steady_torque_max = 0.0
    self.can_regrip = False
    self.regrip_frames = 0
    self.regrip_torque = 0.0
    self.torque_filter = FirstOrderFilter(0.0, RELEASE_FILTER_TAU, DT_CTRL)

  def restart_wait(self) -> None:
    super().restart_wait()
    self.open_hand_frames = 0
    self.steady_hand_frames = 0

  def is_firm_pull(self, CS: structs.CarState) -> bool:
    if self.regrip_frames > 0 and abs(self.torque_filter.x) > self.regrip_torque:
      self.can_regrip = False
      return True
    return abs(self.torque_filter.x) > get_release_torque(self.torque_filter.x, CS.steeringAngleDeg, CS.vEgo, self.VM)

  def is_let_go(self, CS: structs.CarState) -> bool:
    driver_torque = abs(CS.steeringTorque)
    wheel_rate = abs(CS.steeringRateDeg)
    light = driver_torque < float(np.interp(wheel_rate, LIGHT_HAND_RATE_BP, LIGHT_HAND_TORQUE_V))
    self.hands_off_frames = self.hands_off_frames + 1 if light else 0
    is_open = driver_torque < OPEN_HAND_TORQUE
    self.open_hand_frames = min(self.open_hand_frames + 1, LET_GO_FRAMES) if is_open else max(self.open_hand_frames - KNOCK_FRAMES, 0)

    self.steady_torque_min = min(self.steady_torque_min, CS.steeringTorque)
    self.steady_torque_max = max(self.steady_torque_max, CS.steeringTorque)
    if self.steady_hand_frames == 0 or self.steady_torque_max - self.steady_torque_min > STEADY_HAND_TORQUE_RANGE:
      self.steady_hand_frames = 0
      self.steady_torque_min = self.steady_torque_max = CS.steeringTorque
    holds_bend = abs(CS.steeringAngleDeg) > BEND_ANGLE and CS.steeringTorque * math.copysign(1., CS.steeringAngleDeg) >= OPEN_HAND_TORQUE
    still = wheel_rate < STILL_WHEEL_RATE and not holds_bend
    self.steady_hand_frames = min(self.steady_hand_frames + 1, self.hands_off_frames) if still else 0

    let_go = (self.open_hand_frames >= LET_GO_FRAMES or self.steady_hand_frames >= LET_GO_FRAMES or
              self.hands_off_frames * DT_CTRL >= float(np.interp(CS.vEgo, RELEASE_SPEED_BP, LIGHT_HAND_TIME_V)))
    if let_go and wheel_rate < START_MAX_RATE:
      self.regrip_frames = REGRIP_FRAMES if self.can_regrip else 0
      self.regrip_torque = max(REGRIP_TORQUE, abs(self.torque_filter.x) + REGRIP_MIN_PULL)
      return True
    return False

  def update(self, lat_requested: bool, hands_on_level: int, CS: structs.CarState) -> bool:
    self.torque_filter.update(CS.steeringTorque)
    self.can_regrip = self.can_regrip or abs(self.torque_filter.x) > RELEASE_MIN_TORQUE
    self.regrip_frames = max(self.regrip_frames - 1, 0)
    return super().update(lat_requested, hands_on_level, CS)
