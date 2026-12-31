import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.tesla.teslacan import TeslaCAN
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.early_release import EarlyRelease, START_MAX_RATE
from opendbc.sunnypilot.car.tesla.hands_on_pause import HandsOnPause
from opendbc.sunnypilot.car.tesla.turn_signal import TurnSignal, create_turn_signal
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP


def get_safety_CP():
  # We use the TESLA_MODEL_Y platform for lateral limiting to match safety
  # A Model 3 at 40 m/s using the Model Y limits sees a <0.3% difference in max angle (from curvature factor)
  from opendbc.car.tesla.interface import CarInterface
  return CarInterface.get_non_essential_params("TESLA_MODEL_Y")


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    self.coop_steer = CoopSteeringCarController()
    self.apply_angle_last = 0
    self.accel_sent = 0.
    self.lat_active = False
    self.packer = CANPacker(dbc_names[Bus.party])
    self.tesla_can = TeslaCAN(CP, self.packer)

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(get_safety_CP())
    self.steer_pause = EarlyRelease(self.VM) if CP_SP.flags & TeslaFlagsSP.COOP_STEERING.value else HandsOnPause()

    self.turn_signal = None
    if CP_SP.flags & TeslaFlagsSP.TURN_SIGNALS:
      self.turn_signal = TurnSignal(test=bool(CP_SP.flags & TeslaFlagsSP.TURN_SIGNAL_TEST))
      self.packer_adas = CANPacker(dbc_names[Bus.adas])

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    can_sends = []

    # Wait until the override condition clears before steering
    # Canceling is done on rising edge of CS.out.steeringDisengage and is handled generically with CC.cruiseControl.cancel
    # Tesla angle signals are filtered - block engagement on high rate to avoid commanding a lagging value on entry.
    paused = self.steer_pause.update(CC.latActive, CS.hands_on_level, CS.out)
    # Panda blocks angle control during the car's own lane keep, so don't start until that ends
    self.lat_active = (CC.latActive and not CS.out.steeringDisengage and not paused
                       and (self.lat_active or (abs(CS.out.steeringRateDeg) < START_MAX_RATE and not CS.stock_lane_keep)))

    if self.frame % 2 == 0:
      # Angular rate limit based on speed
      self.apply_angle_last = apply_steer_angle_limits_vm(actuators.steeringAngleDeg, self.apply_angle_last, CS.out.vEgoRaw, CS.out.steeringAngleDeg,
                                                          self.lat_active, CarControllerParams, self.VM)

      can_sends.append(self.tesla_can.create_steering_control(*self.coop_steer.update(actuators.steeringAngleDeg, self.apply_angle_last, self.lat_active,
                                                                                       self.CP_SP, CS, self.VM)))

    if self.frame % 10 == 0:
      can_sends.append(self.tesla_can.create_steering_allowed())

    # Longitudinal control
    if self.CP.openpilotLongitudinalControl:
      if self.frame % 4 == 0:
        state = 13 if CC.cruiseControl.cancel else 4  # 4=ACC_ON, 13=ACC_CANCEL_GENERIC_SILENT
        # Without steering only slow down, unless a firm pull paused it and the driver steers
        driver_steers = paused and not CS.out.steeringDisengage and not CS.stock_lane_keep
        accel_max = CarControllerParams.ACCEL_MAX if self.lat_active or driver_steers else 0
        self.accel_sent = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, accel_max))
        cntr = (self.frame // 4) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(state, self.accel_sent, cntr, CS.out.vEgo, CS.cruise_override))

    else:
      # Increment counter so cancel is prioritized even without openpilot longitudinal
      if CC.cruiseControl.cancel:
        cntr = (CS.das_control["DAS_controlCounter"] + 1) % 8
        can_sends.append(self.tesla_can.create_longitudinal_command(13, 0, cntr, CS.out.vEgo, True))

    can_sends += self.update_turn_signal(CS, CC.enabled or CC.latActive, self.lat_active, CC_SP.turnSignal)

    # TODO: HUD control
    new_actuators = actuators.as_builder()
    # sent angle without the driver's share in cooperative steering, so controlsd can compare it with its own ask
    new_actuators.steeringAngleDeg = float(self.coop_steer.planned_angle_applied)
    new_actuators.accel = self.accel_sent

    self.frame += 1
    return new_actuators, can_sends

  def update_turn_signal(self, CS, engaged: bool = True, steering: bool = False, wanted: int = 0) -> list[tuple[int, bytes, int]]:
    """Without arguments it ends a highway signal, for when the controls stopped."""
    if self.turn_signal is None:
      return []
    request = self.turn_signal.update(CS, engaged, steering, wanted)
    CS.turn_signal_side, CS.turn_signal_status = self.turn_signal.side, self.turn_signal.status
    return [create_turn_signal(self.packer_adas, CS.body_controls, request)] if request else []
