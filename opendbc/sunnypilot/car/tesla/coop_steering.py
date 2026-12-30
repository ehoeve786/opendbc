"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import numpy as np
from collections import namedtuple

from opendbc.car import structs, rate_limit, DT_CTRL
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.values import CarControllerParams
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


DT_LAT_CTRL = DT_CTRL * CarControllerParams.STEER_STEP

# limit steering acceleration when engaging
STEER_RESUME_RATE_LIMIT_RAMP_RATE = 300 # deg/s^2

# light pull: the hand sets how fast the wheel turns, and the planned path fades out as the pull grows
HAND_MIN_TORQUE = 0.5 # Nm - typical steering bias + noise, used as the deadzone
HAND_LEAD_TORQUE = 1.1 # Nm - the planned path has no share from here
HAND_RATE_GAIN = 125. # deg/s per Nm - limits the gain at low speed, a hand and the EPS oscillate above it
HAND_JERK_GAIN = 4. # m/s^3 per Nm - sets the gain at speed
HAND_CENTERING_GAIN = 1. # Nm per m/s^2 - a steady pull settles in a curve, about as on the car's own power steering
HAND_CENTERING_SPEED_BP = [5., 12.] # m/s - no cap from the last breakpoint
HAND_CENTERING_MAX_TORQUE_V = [0.5, 2.] # Nm - a slow turn doesn't get heavier with the angle
HAND_MAX_LEAD = 45. # deg - between the command and a wheel that can't follow, like on dry pavement at standstill
HAND_SHARE_RISE_TAU = 0.04 # s
HAND_SHARE_FALL_TAU = 0.25 # s

# hands off: return to the planned angle
RETURN_GAIN = 4. # 1/s
RETURN_JERK = 1.7 # m/s^3 - like a typical hand-driven turn exit
RETURN_SPEED_BP = [0., 5.] # m/s - nothing centers the wheel at standstill
RETURN_MAX_RATE_V = [0., 150.] # deg/s

# torque of a hand resting on the wheel - learned and removed, which widens the deadzone on that side only
STEER_REST_TORQUE_MAX = 0.3 # Nm - below the deadzone
STEER_REST_TORQUE_TAU = 30. # s
STEER_REST_TORQUE_SPEED_BP = [3., 8.] # m/s - removal fades in over this range, learning only above it


CoopSteeringDataSP = namedtuple("CoopSteeringDataSP",
                                ["steeringAngleDeg", "lat_active"])

def get_steer_from_lat_accel(lat_accel, vEgo: float, VM: VehicleModel):
  """Steering angle for a lateral acceleration."""
  curvature = lat_accel / (max(1, vEgo) ** 2)  # 1/m
  return math.degrees(VM.get_steer_from_curvature(curvature, vEgo, 0))  # deg


def get_lat_accel_from_steer(steering_angle: float, vEgo: float, VM: VehicleModel) -> float:
  """Lateral acceleration for a steering angle."""
  return steering_angle / get_steer_from_lat_accel(1., vEgo, VM)


def apply_bounds(signal: float, limit: float) -> float:
  """Limit input to a range."""
  return float(min(max(signal, -limit), limit))


class SteerRateLimiter:
  """Handles rate limiting of steering angle changes with a configurable rate."""
  def __init__(self):
    self._last = 0.0

  def reset(self, angle: float) -> None:
    """Reset the rate limiter state with the given angle."""
    self._last = angle

  def update(self, angle: float, angle_delta_lim: float) -> float:
    angle_lim = rate_limit(angle, self._last, -angle_delta_lim, angle_delta_lim)
    self._last = angle_lim
    return angle_lim


class RestTorqueLearner:
  """Estimates the steady torque of a hand resting on the wheel."""
  def __init__(self):
    self.rest_torque = 0.0

  def update(self, driver_torque: float, vEgo: float) -> float:
    """Returns driver torque with the learned resting torque removed."""
    if vEgo > STEER_REST_TORQUE_SPEED_BP[-1] and abs(driver_torque) < HAND_MIN_TORQUE + STEER_REST_TORQUE_MAX:
      self.rest_torque += (driver_torque - self.rest_torque) * DT_LAT_CTRL / STEER_REST_TORQUE_TAU
      self.rest_torque = apply_bounds(self.rest_torque, STEER_REST_TORQUE_MAX)
    rest_torque = self.rest_torque * float(np.interp(vEgo, STEER_REST_TORQUE_SPEED_BP, [0., 1.]))
    # only ever reduces the torque, so a wrong estimate can't steer
    return driver_torque - min(max(driver_torque, min(rest_torque, 0.)), max(rest_torque, 0.))


class HandLead:
  """Blends the planned angle with the wheel rate the hand asks for."""
  def __init__(self):
    self.angle_last = 0.0
    self.planned_angle_last = 0.0
    self.offset = 0.0  # between the command and the planned angle
    self.hand_share = 1.0
    self.start_rate = 0.0
    self.active = False
    self.rest_torque_learner = RestTorqueLearner()

  def get_hand_rate(self, driver_torque: float, steering_angle: float, vEgo: float, VM: VehicleModel) -> float:
    """Steering rate in deg/s for the driver torque."""
    if (self.angle_last - steering_angle) * math.copysign(1., driver_torque) > HAND_MAX_LEAD:
      return 0.
    torque = abs(driver_torque) - HAND_MIN_TORQUE
    if driver_torque * self.angle_last > 0:
      lat_accel = abs(get_lat_accel_from_steer(self.angle_last, vEgo, VM))
      max_torque = math.inf if vEgo >= HAND_CENTERING_SPEED_BP[-1] else float(np.interp(vEgo, HAND_CENTERING_SPEED_BP, HAND_CENTERING_MAX_TORQUE_V))
      torque -= min(HAND_CENTERING_GAIN * lat_accel, max_torque)
    gain = min(HAND_RATE_GAIN, get_steer_from_lat_accel(HAND_JERK_GAIN, vEgo, VM))
    return math.copysign(max(torque, 0.) * gain, driver_torque)

  def update(self, planned_angle: float, lat_active: bool, CS: structs.CarState, VM: VehicleModel) -> float:
    if not lat_active:
      self.active = False
      self.offset = 0.0
      self.angle_last = apply_bounds(CS.steeringAngleDeg, CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)
      return self.angle_last

    # the part of the plan above the limit is not the driver's share
    max_angle = min(get_max_angle_vm(max(CS.vEgoRaw, 1), VM, CarControllerParams), CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX)
    planned_angle = apply_bounds(planned_angle, max_angle)

    if not self.active:
      # start from the last sent angle, like panda, with the hand in charge so the planned path fades in
      self.active = True
      self.offset = self.angle_last - planned_angle
      self.planned_angle_last = planned_angle
      self.hand_share = 1.0
      self.start_rate = CS.steeringRateDeg

    driver_torque = self.rest_torque_learner.update(CS.steeringTorque, CS.vEgo)
    share_target = float(np.interp(abs(driver_torque), [HAND_MIN_TORQUE, HAND_LEAD_TORQUE], [0., 1.]))
    tau = HAND_SHARE_RISE_TAU if share_target > self.hand_share else HAND_SHARE_FALL_TAU
    self.hand_share += (share_target - self.hand_share) * DT_LAT_CTRL / (DT_LAT_CTRL + tau)

    # the hand replaces the motion of the planned path, without it the offset runs out
    planned_delta = planned_angle - self.planned_angle_last
    self.planned_angle_last = planned_angle
    max_return_rate = min(get_steer_from_lat_accel(RETURN_JERK, CS.vEgo, VM), float(np.interp(CS.vEgo, RETURN_SPEED_BP, RETURN_MAX_RATE_V)))
    return_rate = apply_bounds(-self.offset * RETURN_GAIN, max_return_rate)

    # a wheel already on its way to the plan isn't stopped at the start
    if share_target > 0 or self.start_rate * return_rate <= 0:
      self.start_rate = 0.0
    hand_rate = self.get_hand_rate(driver_torque, CS.steeringAngleDeg, CS.vEgo, VM) + apply_bounds(self.start_rate, abs(return_rate))
    hand_delta = hand_rate * DT_LAT_CTRL - planned_delta
    self.offset += self.hand_share * hand_delta + (1. - self.hand_share) * return_rate * DT_LAT_CTRL

    # final rate limit - matching panda safety
    apply_angle = planned_angle + self.offset
    self.angle_last = apply_steer_angle_limits_vm(apply_angle, self.angle_last, CS.vEgoRaw, CS.steeringAngleDeg, True, CarControllerParams, VM)
    self.offset -= self.hand_share * (apply_angle - self.angle_last)
    return self.angle_last


class CoopSteeringCarController:
  def __init__(self):
    self.apply_angle_last = 0.0
    self.hand_lead = HandLead()
    self.resume_rate_limiter_delta = SteerRateLimiter()
    self.resume_rate_limiter = SteerRateLimiter()

  @property
  def planned_angle_applied(self) -> float:
    """Last sent angle without the driver's share."""
    return self.apply_angle_last - self.hand_lead.offset

  def resume_steer_desired_rate_limit(self, lat_active: bool, apply_angle: float, v_ego_raw: float, VM: VehicleModel) -> float:
    """Limits steering wheel acceleration when resuming steering"""
    if not lat_active:
      # reset and bypass
      self.resume_rate_limiter_delta.reset(0)
      self.resume_rate_limiter.reset(apply_angle)
      return apply_angle

    angle_rate_delta_lim = self.resume_rate_limiter_delta.update(CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE,
                                                         STEER_RESUME_RATE_LIMIT_RAMP_RATE * DT_LAT_CTRL**2)
    # never a bigger step than panda safety allows per frame
    angle_rate_delta_lim = min(angle_rate_delta_lim, get_max_angle_delta_vm(max(v_ego_raw, 1), VM, CarControllerParams))
    apply_angle_lim = self.resume_rate_limiter.update(apply_angle, angle_rate_delta_lim)
    return apply_angle_lim

  def update(self, planned_angle, apply_angle, lat_active, CP_SP: structs.CarParamsSP, CS: structs.CarState, VM: VehicleModel) -> CoopSteeringDataSP:
    if CP_SP.flags & TeslaFlagsSP.COOP_STEERING.value:
      self.apply_angle_last = self.hand_lead.update(planned_angle, lat_active, CS.out, VM)
    else:
      # avoid sudden rotation on engagement
      self.apply_angle_last = self.resume_steer_desired_rate_limit(lat_active, apply_angle, CS.out.vEgoRaw, VM)
    return CoopSteeringDataSP(self.apply_angle_last, lat_active)
