#!/usr/bin/env python3
import unittest
import numpy as np
from itertools import product
from types import SimpleNamespace

from opendbc.car.lateral import apply_steer_angle_limits_vm, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.tesla.teslacan import get_steer_ctrl_type
from opendbc.car.tesla.values import CANBUS, CarControllerParams, STEER_DISENGAGE_THRESHOLD, TeslaSafetyFlags, TeslaFlags
from opendbc.car.tesla.carcontroller import get_safety_CP
from opendbc.car.structs import CarParams, CarParamsSP, CarState
from opendbc.car.vehicle_model import VehicleModel
from opendbc.can import CANDefine, CANParser
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety, away_round, round_speed, speeds_within_delta

from opendbc.sunnypilot.car.tesla.coop_steering import CoopSteeringCarController
from opendbc.sunnypilot.car.tesla.early_release import EarlyRelease
from opendbc.sunnypilot.car.tesla.hands_on_pause import HANDS_ON_PAUSE_LEVEL
from opendbc.sunnypilot.car.tesla.turn_signal import Request, Status, TurnSignal, create_turn_signal
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP

MSG_DAS_steeringControl = 0x488
MSG_APS_eacMonitor = 0x27d
MSG_DAS_Control = 0x2b9
MSG_DAS_bodyControls = 0x3e9
def round_angle(apply_angle, can_offset=0):
  apply_angle_can = (apply_angle + 1638.35) / 0.1 + can_offset
  # 0.49999_ == 0.5
  rnd_offset = 1e-5 if apply_angle >= 0 else -1e-5
  return away_round(apply_angle_can + rnd_offset) * 0.1 - 1638.35


TESLA_DBC = "tesla_model3_party"


class TestTeslaSafetyBase(common.CarSafetyTest, common.AngleSteeringSafetyTest, common.LongitudinalAccelSafetyTest):

  DBC = TESLA_DBC
  SAFETY_MODEL = CarParams.SafetyModel.tesla

  RELAY_MALFUNCTION_ADDRS = {0: (MSG_DAS_steeringControl, MSG_APS_eacMonitor)}
  FWD_BLACKLISTED_ADDRS = {2: [MSG_DAS_steeringControl, MSG_APS_eacMonitor]}
  TX_MSGS = [[MSG_DAS_steeringControl, 0], [MSG_APS_eacMonitor, 0], [MSG_DAS_Control, 0]]

  STANDSTILL_THRESHOLD = 0.1

  # Angle control limits
  STEER_ANGLE_MAX = 360  # deg
  DEG_TO_CAN = 10

  # Real time limits
  LATERAL_FREQUENCY = 50  # Hz

  # Long control limits
  MAX_ACCEL = 2.0
  MIN_ACCEL = -3.48
  INACTIVE_ACCEL = 0.0

  cnt_angle_cmd = 0

  def _get_steer_cmd_angle_max(self, speed):
    return get_max_angle_vm(max(speed, 1), self.VM, CarControllerParams)

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(get_safety_CP())
    self.define = CANDefine(TESLA_DBC)
    self.acc_states = {d: v for v, d in self.define.dv["DAS_control"]["DAS_accState"].items()}
    self.autopark_states = {d: v for v, d in self.define.dv["DI_state"]["DI_autoparkState"].items()}
    self.active_autopark_states = [self.autopark_states[s] for s in ('ACTIVE', 'COMPLETE', 'SELFPARK_STARTED')]

    self.steer_control_types = {d: v for v, d in self.define.dv["DAS_steeringControl"]["DAS_steeringControlType"].items()}

  def _angle_cmd_msg(self, angle: float, state: bool | int, increment_timer: bool = True, bus: int = 0):
    # If FSD 14, translate steer control type to new flipped definition
    if self.safety.get_current_safety_param() & TeslaSafetyFlags.FSD_14:
      state = get_steer_ctrl_type(TeslaFlags.FSD_14, int(state))

    values = {"DAS_steeringAngleRequest": angle, "DAS_steeringControlType": int(state)}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("DAS_steeringControl", bus, values)

  def _angle_meas_msg(self, angle: float, hands_on_level: int = 0, eac_status: int = 1, eac_error_code: int = 0,
                      torsion_bar_torque: float = 0.0):
    values = {"EPAS3S_internalSAS": angle, "EPAS3S_handsOnLevel": hands_on_level,
              "EPAS3S_torsionBarTorque": torsion_bar_torque,
              "EPAS3S_eacStatus": eac_status, "EPAS3S_eacErrorCode": eac_error_code}
    return self.packer.make_can_msg_safety("EPAS3S_sysStatus", 0, values)

  def _user_brake_msg(self, brake):
    values = {"ESP_driverBrakeApply": 2 if brake else 1}
    return self.packer.make_can_msg_safety("ESP_status", 0, values)

  # ESP_driverBrakeApply 0 is NotInit_orOff, 3 is Faulty_SNA
  RX_QUALITY_FLAGS = {
    "ESP_B": {"ESP_wheelSpeedsQF": (1,)},
    "ESP_status": {"ESP_driverBrakeApply": (1, 2)},
  }

  def _speed_msg(self, speed):
    values = {"DI_vehicleSpeed": speed * 3.6}
    return self.packer.make_can_msg_safety("DI_speed", 0, values)

  def _speed_msg_2(self, speed):
    values = {"ESP_vehicleSpeed": speed * 3.6, "ESP_wheelSpeedsQF": 1}
    return self.packer.make_can_msg_safety("ESP_B", 0, values)

  def _vehicle_moving_msg(self, speed: float):
    values = {"ESP_vehicleStandstillSts": 1 if speed <= self.STANDSTILL_THRESHOLD else 0, "ESP_wheelSpeedsQF": 1}
    return self.packer.make_can_msg_safety("ESP_B", 0, values)

  def _user_gas_msg(self, gas):
    values = {"DI_accelPedalPressed": gas > 0}
    return self.packer.make_can_msg_safety("DI_speed", 0, values)

  def _pcm_status_msg(self, enable, autopark_state=0):
    values = {
      "DI_cruiseState": 2 if enable else 0,
      "DI_autoparkState": autopark_state,
    }
    return self.packer.make_can_msg_safety("DI_state", 0, values)

  def _long_control_msg(self, set_speed, acc_state=0, jerk_limits=(0, 0), accel_limits=(0, 0), aeb_event=0, bus=0):
    values = {
      "DAS_setSpeed": set_speed,
      "DAS_accState": acc_state,
      "DAS_aebEvent": aeb_event,
      "DAS_jerkMin": jerk_limits[0],
      "DAS_jerkMax": jerk_limits[1],
      "DAS_accelMin": accel_limits[0],
      "DAS_accelMax": accel_limits[1],
    }
    return self.packer.make_can_msg_safety("DAS_control", bus, values)

  def _accel_msg(self, accel: float):
    # For common.LongitudinalAccelSafetyTest
    return self._long_control_msg(10, accel_limits=(accel, max(accel, 0)))

  def test_vehicle_speed_measurements(self):
    # OVERRIDDEN: 79.1667 is the max speed in m/s
    self._common_measurement_test(self._speed_msg, 0, 285 / 3.6, 1,
                                  self.safety.get_vehicle_speed_min, self.safety.get_vehicle_speed_max)

  def test_rx_hook_speed_mismatch(self):
    # TODO: overridden because of custom rounding
    # Tesla relies on speed for lateral limits close to ISO 11270, so it checks two sources
    for speed in np.arange(0, 40, 0.5):
      # match signal rounding on CAN
      speed = away_round(speed / 0.08 * 3.6) * 0.08 / 3.6
      for speed_delta in np.arange(-5, 5, 0.1):
        speed_2 = max(speed + speed_delta, 0)
        speed_2 = away_round(speed_2 * 2 * 3.6) / 2 / 3.6

        # Set controls allowed in between rx since first message can reset it
        self.assertTrue(self._rx(self._speed_msg(speed)))
        self.safety.set_controls_allowed(True)
        self.assertTrue(self._rx(self._speed_msg_2(speed_2)))

        within_delta = speeds_within_delta(speed, speed_2)
        self.assertEqual(self.safety.get_controls_allowed(), within_delta)

  def test_steering_wheel_disengage(self):
    # Tesla disengages on a high angle rate fault, when the user overrides the locked-in angle steering control quickly
    # A high hands on level only pauses steering, see test_hands_on_pause
    for hands_on_level in range(4):
      for eac_status in range(8):
        for eac_error_code in range(16):
          self.safety.set_controls_allowed(True)

          should_disengage = eac_status == 0 and eac_error_code == 9
          self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=hands_on_level, eac_status=eac_status,
                                                        eac_error_code=eac_error_code)))
          self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
          self.assertEqual(should_disengage, self.safety.get_steering_disengage_prev())

          # Should not recover
          self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=0, eac_status=1, eac_error_code=0)))
          self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
          self.assertFalse(self.safety.get_steering_disengage_prev())

  def test_steering_wheel_torque_disengage(self):
    for torsion_bar_torque, should_disengage in (
      (-STEER_DISENGAGE_THRESHOLD - 0.01, True),
      (-STEER_DISENGAGE_THRESHOLD, False),
      (STEER_DISENGAGE_THRESHOLD, False),
      (STEER_DISENGAGE_THRESHOLD + 0.01, True),
    ):
      self.safety.set_controls_allowed(True)

      self.assertTrue(self._rx(self._angle_meas_msg(0, torsion_bar_torque=torsion_bar_torque)))
      self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
      self.assertEqual(should_disengage, self.safety.get_steering_disengage_prev())

      # Should not recover
      self.assertTrue(self._rx(self._angle_meas_msg(0)))
      self.assertNotEqual(should_disengage, self.safety.get_controls_allowed())
      self.assertFalse(self.safety.get_steering_disengage_prev())

  def _allow_steering(self, mads_only):
    self.safety.set_controls_allowed(not mads_only)
    self.safety.set_controls_allowed_lateral(mads_only)

  def test_no_disengage_on_gas(self):
    # unlike other cars, openpilot keeps speed control while the driver presses gas
    self._rx(self._user_gas_msg(0))
    self.safety.set_controls_allowed(True)
    self._rx(self._user_gas_msg(1))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_longitudinal_allowed())

  def test_hands_on_pause(self):
    # Steering is blocked until the level drops, controls stay allowed
    for mads_only, hands_on_level in product((False, True), range(4)):
      should_pause = hands_on_level >= HANDS_ON_PAUSE_LEVEL
      self._allow_steering(mads_only)
      self._reset_angle_measurement(0)

      self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=hands_on_level)))
      self.assertEqual(mads_only, self.safety.get_controls_allowed_lateral())
      self.assertEqual(not should_pause, self._tx(self._angle_cmd_msg(0, True)))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
      self.assertNotEqual(mads_only, self.safety.get_controls_allowed())

      # Recovers as soon as the level drops
      self.assertTrue(self._rx(self._angle_meas_msg(0)))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_hands_on_pause_resumes_from_measured_angle(self):
    # Commands blocked during the pause must not move the angle that the rate limits start from
    speed = 10.
    angle_meas = 10.
    max_angle_delta = get_max_angle_delta_vm(speed, self.VM, CarControllerParams)
    for mads_only in (False, True):
      self._allow_steering(mads_only)
      self._reset_speed_measurement(speed + 1)  # safety fudges the speed
      self._reset_angle_measurement(angle_meas)

      self.assertTrue(self._rx(self._angle_meas_msg(angle_meas, hands_on_level=HANDS_ON_PAUSE_LEVEL)))
      for angle in np.arange(angle_meas, angle_meas + 20, 0.9 * max_angle_delta):
        self.assertFalse(self._tx(self._angle_cmd_msg(angle, True)))

      self.assertTrue(self._rx(self._angle_meas_msg(angle_meas)))
      self.assertFalse(self._tx(self._angle_cmd_msg(angle_meas + 20, True)))
      self.assertTrue(self._tx(self._angle_cmd_msg(angle_meas, True)))

  def test_hands_on_pause_resumes_within_the_angle_limit(self):
    # the wheel can be turned past the 360 deg that may be commanded
    for sign in (-1, 1):
      self._allow_steering(False)
      self._reset_speed_measurement(0)
      self._reset_angle_measurement(sign * 450)
      self.assertTrue(self._rx(self._angle_meas_msg(sign * 450, hands_on_level=HANDS_ON_PAUSE_LEVEL)))
      self.assertFalse(self._tx(self._angle_cmd_msg(sign * self.STEER_ANGLE_MAX, True)))
      self.assertEqual(sign * self.STEER_ANGLE_MAX * self.DEG_TO_CAN, self.safety.safety_a.state.desired_angle_last)

  def test_cruise_states(self):
    for state in range(8):
      self._rx(self._pcm_status_msg(False))
      self._rx(self.packer.make_can_msg_safety("DI_state", 0, {"DI_cruiseState": state}))
      self.assertEqual(state in (2, 3, 4, 6, 7), self.safety.get_controls_allowed())

  def test_autopark_summon_while_enabled(self):
    # We should not respect Autopark that activates while controls are allowed
    self._rx(self._pcm_status_msg(True, 0))

    self._rx(self._pcm_status_msg(True, self.autopark_states["SELFPARK_STARTED"]))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"])))

    # We should still not respect Autopark if we disengage cruise
    self._rx(self._pcm_status_msg(False, self.autopark_states["SELFPARK_STARTED"]))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
    self.assertTrue(self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"])))

  def test_autopark_summon_behavior(self):
    for autopark_state in range(16):
      self._rx(self._pcm_status_msg(False, 0))

      # We shouldn't allow controls if Autopark is an active state
      autopark_active = autopark_state in self.active_autopark_states
      self._rx(self._pcm_status_msg(False, autopark_state))
      self._rx(self._pcm_status_msg(True, autopark_state))
      self.assertNotEqual(autopark_active, self.safety.get_controls_allowed())

      # We should also start blocking all inactive/active openpilot msgs
      self.assertNotEqual(autopark_active, self._tx(self._angle_cmd_msg(0, False)))
      self.assertNotEqual(autopark_active, self._tx(self._angle_cmd_msg(0, True)))
      self.assertNotEqual(autopark_active, self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"])))
      self.assertNotEqual(autopark_active or not self.LONGITUDINAL, self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_ON"])))
      self.assertEqual(0 if autopark_active else -1, self.safety.safety_fwd_hook(2, MSG_APS_eacMonitor))

      # Regain controls when Autopark disables
      self._rx(self._pcm_status_msg(True, 0))
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
      self.assertTrue(self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"])))
      self.assertEqual(self.LONGITUDINAL, self._tx(self._long_control_msg(0, acc_state=self.acc_states["ACC_ON"])))

  def test_steering_control_type(self):
    # Only angle control is allowed (no LANE_KEEP_ASSIST, EMERGENCY_LANE_KEEP, or FSD)
    self.safety.set_controls_allowed(True)
    for steer_control_type in range(8):
      should_tx = steer_control_type in (self.steer_control_types["NONE"],
                                         self.steer_control_types["ANGLE_CONTROL"])
      self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(0, state=steer_control_type)))

  def test_stock_lkas_passthrough(self):
    # TODO: make these generic passthrough tests
    no_lkas_msg = self._angle_cmd_msg(0, state=False)
    no_lkas_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['NONE'], bus=2)
    lkas_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['LANE_KEEP_ASSIST'], bus=2)

    # stock system sends no LKAS -> no forwarding, and OP is allowed to TX
    self.assertEqual(1, self._rx(no_lkas_msg_cam))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, no_lkas_msg_cam.addr))
    self.assertTrue(self._tx(no_lkas_msg))

    # stock system sends LKAS -> forwarding, and OP is not allowed to TX
    self.assertEqual(1, self._rx(lkas_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, lkas_msg_cam.addr))
    self.assertFalse(self._tx(no_lkas_msg))

  def test_stock_lkas_not_latched_while_engaged(self):
    for controls_allowed, controls_allowed_lateral in ((False, False), (True, False), (False, True)):
      self.setUp()
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
      lkas_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['LANE_KEEP_ASSIST'], bus=2)
      self.assertEqual(1, self._rx(lkas_msg_cam))
      engaged = controls_allowed or controls_allowed_lateral
      self.assertEqual(-1 if engaged else 0, self.safety.safety_fwd_hook(2, lkas_msg_cam.addr))

  def test_stock_emergency_lane_keep_passthrough(self):
    # goes through whenever openpilot isn't steering, also with cruise or MADS still allowed
    for controls_allowed, controls_allowed_lateral, steering in product((False, True), (False, True), (False, True)):
      allowed = controls_allowed or controls_allowed_lateral
      if steering and not allowed:
        continue
      self.setUp()
      self._reset_angle_measurement(0)
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.set_controls_allowed_lateral(controls_allowed_lateral)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, steering)))

      elk_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['EMERGENCY_LANE_KEEP'], bus=2)
      self.assertEqual(1, self._rx(elk_msg_cam))
      self.assertEqual(-1 if steering else 0, self.safety.safety_fwd_hook(2, elk_msg_cam.addr))
      self.assertEqual(steering, self._tx(self._angle_cmd_msg(0, steering)))

  def test_stock_emergency_lane_keep_without_rising_edge(self):
    # after ordinary lane keep that was blocked, and when openpilot stops steering while it is active
    for steering, before in product((False, True), ('NONE', 'LANE_KEEP_ASSIST')):
      self.setUp()
      self._reset_angle_measurement(0)
      self._allow_steering(False)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, steering)))
      self.assertEqual(1, self._rx(self._angle_cmd_msg(0, state=self.steer_control_types[before], bus=2)))
      elk_msg_cam = self._angle_cmd_msg(0, state=self.steer_control_types['EMERGENCY_LANE_KEEP'], bus=2)
      self.assertEqual(1, self._rx(elk_msg_cam))
      self.assertEqual(-1 if steering else 0, self.safety.safety_fwd_hook(2, elk_msg_cam.addr))
      if steering:
        self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))
        self.assertEqual(1, self._rx(self._angle_cmd_msg(0, state=self.steer_control_types['EMERGENCY_LANE_KEEP'], bus=2)))
        self.assertEqual(0, self.safety.safety_fwd_hook(2, elk_msg_cam.addr))

  def test_steering_resumes_from_measured_angle_after_stock_lane_keep(self):
    self._reset_speed_measurement(10.)
    self._reset_angle_measurement(-8)
    self._allow_steering(False)
    self.assertEqual(1, self._rx(self._angle_cmd_msg(0, state=self.steer_control_types['EMERGENCY_LANE_KEEP'], bus=2)))
    for angle in np.arange(-8, 4, 0.3):
      self.assertFalse(self._tx(self._angle_cmd_msg(angle, True)))
    self.assertEqual(1, self._rx(self._angle_cmd_msg(0, state=self.steer_control_types['NONE'], bus=2)))
    self.assertFalse(self._tx(self._angle_cmd_msg(4, True)))
    self.assertTrue(self._tx(self._angle_cmd_msg(-8, True)))

  # Tesla uses get_max_angle_delta_vm and get_max_angle_vm for real lateral accel and jerk limits
  # TODO: integrate this into AngleSteeringSafetyTest
  def test_angle_cmd_when_enabled(self):
    # We properly test lateral acceleration and jerk below
    pass

  def test_lateral_accel_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      # match DI_vehicleSpeed rounding on CAN
      speed = round_speed(away_round(speed / 0.08 * 3.6) * 0.08 / 3.6)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed

        # angle signal can't represent 0, so it biases one unit down
        angle_unit_offset = -1 if sign == -1 else 0

        # at limit (safety tolerance adds 1)
        max_angle = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 1) * sign
        max_angle = np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))

        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # 1 unit above limit
        max_angle_raw = round_angle(get_max_angle_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 2) * sign
        max_angle = np.clip(max_angle_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX)
        self._tx(self._angle_cmd_msg(max_angle, True))

        # at low speeds max angle is above 360, so adding 1 has no effect
        should_tx = abs(max_angle_raw) >= self.STEER_ANGLE_MAX
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(max_angle, True)))

  def test_lateral_jerk_limit(self):
    for speed in np.linspace(0, 40, 100):
      speed = max(speed, 1)
      # match DI_vehicleSpeed rounding on CAN
      speed = round_speed(away_round(speed / 0.08 * 3.6) * 0.08 / 3.6)
      for sign in (-1, 1):  # (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # safety fudges the speed
        self._tx(self._angle_cmd_msg(0, True))

        # angle signal can't represent 0, so it biases one unit down
        angle_unit_offset = 1 if sign == -1 else 0

        # Stay within limits
        # Up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), angle_unit_offset) * sign
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # Inject too high rates
        # Up
        max_angle_delta = round_angle(get_max_angle_delta_vm(speed, self.VM, CarControllerParams), angle_unit_offset + 1) * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Don't change
        self.safety.set_desired_angle_last(round(max_angle_delta * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle_delta, True)))

        # Down
        self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))

        # Recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_engage_ramp_is_accepted(self):
    # Every frame the car controller sends as steering engages (its rate limiter, then the engage ramp) has to pass:
    # a blocked frame resets the angle these limits start from, and the car controller is never told
    for flags, speed, wheel, offset, rate in product((0, TeslaFlagsSP.COOP_STEERING.value), (5., 10., 15., 20., 25., 30., 40.),
                                                     (0., 3.), (-10., -2., 2., 10.), (-39., 0., 39.)):
      self.setUp()
      coop, CP_SP, target = CoopSteeringCarController(), CarParamsSP(flags=flags), wheel + offset
      CS = SimpleNamespace(out=SimpleNamespace(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=wheel, steeringRateDeg=rate, steeringTorque=0.))
      self._reset_speed_measurement(speed)
      self._reset_angle_measurement(wheel)
      self.safety.set_controls_allowed(True)

      apply_angle, settled = wheel, 0
      for frame in range(-5, 100):
        lat_active = frame >= 0
        self._rx(self._angle_meas_msg(CS.out.steeringAngleDeg))
        apply_angle = apply_steer_angle_limits_vm(target, apply_angle, speed, CS.out.steeringAngleDeg, lat_active,
                                                  CarControllerParams, self.VM)
        angle = coop.update(target, apply_angle, lat_active, CP_SP, CS, self.VM).steeringAngleDeg
        self.assertTrue(self._tx(self._angle_cmd_msg(angle, lat_active)), (flags, speed, wheel, target, rate, frame))
        if lat_active:
          CS.out.steeringAngleDeg += (angle - CS.out.steeringAngleDeg) * 0.02 / 0.15  # the wheel trails the command
        settled = settled + 1 if angle == target else 0
        if settled > 5:
          break

  def test_hand_steering_commands_are_allowed(self):
    # light and firm pulls while the car steers: early release, take back and the hand-led angle all stay within the limits
    rng = np.random.default_rng(0)
    released_frames = 0
    taken_back_moving = 0
    for mads_only, speed in product((False, True), (1., 5., 10., 20., 30.)):
      self.setUp()
      CP_SP = CarParamsSP(flags=TeslaFlagsSP.COOP_STEERING.value)
      coop, early_release = CoopSteeringCarController(), EarlyRelease(self.VM)
      out = SimpleNamespace(vEgo=speed, vEgoRaw=speed, steeringAngleDeg=0., steeringTorque=0., steeringRateDeg=0.)
      self._reset_speed_measurement(speed)
      self._reset_angle_measurement(0)
      self._allow_steering(mads_only)

      max_angle = get_max_angle_vm(speed, self.VM, CarControllerParams)
      pull = planned_angle = 0.
      lat_active = True
      for frame in range(3000):
        if frame % 75 == 0:
          pull = rng.choice([0., 0., 0.8, 1.3, 3.]) * rng.choice([-1, 1])
          planned_angle = rng.uniform(-0.5, 0.5) * max_angle
        out.steeringTorque += (pull - out.steeringTorque) * 0.1
        released = early_release.update(True, 0, out)
        released_frames += released
        taken_back_moving += not released and not lat_active and 15. < abs(out.steeringRateDeg) < 40.
        lat_active = not released and (lat_active or abs(out.steeringRateDeg) < 40.)  # as in the car controller
        if frame % 2 == 0:
          self._rx(self._angle_meas_msg(out.steeringAngleDeg))
          angle = coop.update(planned_angle, 0., lat_active, CP_SP, SimpleNamespace(out=out), self.VM).steeringAngleDeg
          self.assertTrue(self._tx(self._angle_cmd_msg(angle, lat_active)), (mads_only, speed, frame))
          step = (angle - out.steeringAngleDeg) * 0.02 / 0.15 if lat_active else out.steeringTorque - 0.01 * out.steeringAngleDeg  # self-centers
          angle_last = out.steeringAngleDeg
          out.steeringAngleDeg = float(np.clip(angle_last + step, -max_angle, max_angle))
          out.steeringRateDeg = (out.steeringAngleDeg - angle_last) / 0.02
    self.assertGreater(released_frames, 0)
    self.assertGreater(taken_back_moving, 0)


class TestTeslaStockSafety(TestTeslaSafetyBase):

  LONGITUDINAL = False

  def test_cancel(self):
    for acc_state in range(16):
      self.safety.set_controls_allowed(True)
      should_tx = acc_state == self.acc_states["ACC_CANCEL_GENERIC_SILENT"]
      self.assertFalse(self._tx(self._long_control_msg(0, acc_state=acc_state, accel_limits=(self.MIN_ACCEL, self.MAX_ACCEL))))
      self.assertEqual(should_tx, self._tx(self._long_control_msg(0, acc_state=acc_state)))

  def test_no_aeb(self):
    for aeb_event in range(4):
      should_tx = aeb_event == 0
      ret = self._tx(self._long_control_msg(10, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"], aeb_event=aeb_event))
      self.assertEqual(ret, should_tx)

  def test_stock_aeb_no_cancel(self):
    # No passthrough logic since we always forward DAS_control,
    # but ensure we can't send cancel cmd while stock AEB is active
    no_aeb_msg = self._long_control_msg(10, acc_state=self.acc_states["ACC_CANCEL_GENERIC_SILENT"], aeb_event=0)
    no_aeb_msg_cam = self._long_control_msg(10, aeb_event=0, bus=2)
    aeb_msg_cam = self._long_control_msg(10, aeb_event=1, bus=2)

    # stock system sends no AEB -> no forwarding, and OP is allowed to TX
    self.assertEqual(1, self._rx(no_aeb_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, no_aeb_msg_cam.addr))
    self.assertTrue(self._tx(no_aeb_msg))

    # stock system sends AEB -> forwarding, and OP is not allowed to TX
    self.assertEqual(1, self._rx(aeb_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, aeb_msg_cam.addr))
    self.assertFalse(self._tx(no_aeb_msg))


class TestTeslaFSD14StockSafety(TestTeslaStockSafety):
  SAFETY_PARAM = TeslaSafetyFlags.FSD_14


class TestTeslaLongitudinalSafety(TestTeslaSafetyBase):
  SAFETY_PARAM = TeslaSafetyFlags.LONG_CONTROL

  RELAY_MALFUNCTION_ADDRS = {0: (MSG_DAS_steeringControl, MSG_APS_eacMonitor, MSG_DAS_Control)}
  FWD_BLACKLISTED_ADDRS = {2: [MSG_DAS_steeringControl, MSG_APS_eacMonitor, MSG_DAS_Control]}

  def test_no_aeb(self):
    for aeb_event in range(4):
      self.assertEqual(self._tx(self._long_control_msg(10, aeb_event=aeb_event)), aeb_event == 0)

  def test_stock_aeb_passthrough(self):
    no_aeb_msg = self._long_control_msg(10, aeb_event=0)
    no_aeb_msg_cam = self._long_control_msg(10, aeb_event=0, bus=2)
    aeb_msg_cam = self._long_control_msg(10, aeb_event=1, bus=2)

    # stock system sends no AEB -> no forwarding, and OP is allowed to TX
    self.assertEqual(1, self._rx(no_aeb_msg_cam))
    self.assertEqual(-1, self.safety.safety_fwd_hook(2, no_aeb_msg_cam.addr))
    self.assertTrue(self._tx(no_aeb_msg))

    # stock system sends AEB -> forwarding, and OP is not allowed to TX
    self.assertEqual(1, self._rx(aeb_msg_cam))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, aeb_msg_cam.addr))
    self.assertFalse(self._tx(no_aeb_msg))

  def test_accel_during_hands_on_pause(self):
    # the driver steers, cruise may still speed up
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._rx(self._angle_meas_msg(0, hands_on_level=HANDS_ON_PAUSE_LEVEL)))
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
    self.assertTrue(self._tx(self._accel_msg(self.MAX_ACCEL)))

  def test_prevent_reverse(self):
    # Note: Tesla can reverse while at a standstill if both accel_min and accel_max are negative.
    self.safety.set_controls_allowed(True)

    # accel_min and accel_max are positive
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(1.1, 0.8))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(1.1, 0.8))))

    # accel_min and accel_max are both zero
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(0, 0))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0, 0))))

    # accel_min and accel_max have opposing signs
    self.assertTrue(self._tx(self._long_control_msg(set_speed=10, accel_limits=(-0.8, 1.3))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0.8, -1.3))))
    self.assertTrue(self._tx(self._long_control_msg(set_speed=0, accel_limits=(0, -1.3))))

    # accel_min and accel_max are negative
    self.assertFalse(self._tx(self._long_control_msg(set_speed=10, accel_limits=(-1.1, -0.6))))
    self.assertFalse(self._tx(self._long_control_msg(set_speed=0, accel_limits=(-0.6, -1.1))))
    self.assertFalse(self._tx(self._long_control_msg(set_speed=0, accel_limits=(-0.1, -0.1))))


class TestTeslaFSD14LongitudinalSafety(TestTeslaLongitudinalSafety):
  SAFETY_PARAM = TeslaSafetyFlags.LONG_CONTROL | TeslaSafetyFlags.FSD_14


class TestTeslaIgnition(common.SafetyTestBase):
  DBC = TESLA_DBC
  SAFETY_MODEL = None

  TX_MSGS: list = []

  def _gear_msg(self, counter, gear, bus=0):
    return self.packer.make_can_msg_safety("DI_systemStatus", bus,
                                           {"DI_systemStatusCounter": counter,
                                            "DI_gear": gear})

  def _ui_msg(self, counter, buckled, door_open):
    return self.packer.make_can_msg_safety("UI_warning", 0,
                                           {"UI_warningCounter": counter,
                                            "buckleStatus": 1 if buckled else 0,
                                            "anyDoorOpen": 1 if door_open else 0})

  def _power_msg(self, counter, power_state):
    return self.packer.make_can_msg_safety("VCFRONT_LVPowerState", 0,
                                           {"VCFRONT_LVPowerStateCounter": counter,
                                            "VCFRONT_vehiclePowerState": power_state})

  def test_ignition_on_drive_gears(self):
    # DI_gear: 2=R, 3=N, 4=D -> ignition on, only once the counter follows the previous msg
    for gear in (2, 3, 4):
      for i in range(16):
        self.safety.init_tests()
        self.safety.ignition_can_hook(self._gear_msg(i, gear))
        self.assertFalse(self.safety.get_ignition_can())
        self.safety.ignition_can_hook(self._gear_msg((i + 1) % 16, gear))
        self.assertTrue(self.safety.get_ignition_can(), (gear, i))

  def test_ignition_park(self):
    # Park turns ignition off only with the seatbelt unlatched or a door open
    for buckled, door_open, ignition in ((True, False, True), (False, False, False), (True, True, False), (False, True, False)):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self._ui_msg(0, buckled, door_open))
      self.safety.ignition_can_hook(self._ui_msg(1, buckled, door_open))
      self.safety.ignition_can_hook(self._gear_msg(2, 4))
      self.safety.ignition_can_hook(self._gear_msg(3, 4))
      self.assertTrue(self.safety.get_ignition_can())
      self.safety.ignition_can_hook(self._gear_msg(4, 1))
      self.safety.ignition_can_hook(self._gear_msg(5, 1))
      self.assertEqual(ignition, self.safety.get_ignition_can(), (buckled, door_open))

  def test_ignition_off_when_leaving_in_park(self):
    # in Park with the belt on and the doors shut ignition stays, and the first of the two to change turns it off
    for buckled, door_open in ((False, False), (True, True)):
      self.safety.init_tests()
      for i, (belt, door) in enumerate(((True, False), (True, False), (buckled, door_open))):
        self.safety.ignition_can_hook(self._ui_msg(i, belt, door))
        for j, gear in enumerate((4, 4, 1, 1)):
          self.safety.ignition_can_hook(self._gear_msg(4 * i + j, gear))
        self.assertEqual((belt, door) == (True, False) and i > 0, self.safety.get_ignition_can(), (buckled, door_open, i))

  def test_ignition_ignored_msgs(self):
    # a repeated or skipped counter, another bus and an unknown gear change nothing
    for prev, msgs in product((False, True), (
      lambda gear: (self._gear_msg(5, gear), self._gear_msg(5, gear), self._gear_msg(7, gear)),
      lambda gear: (self._gear_msg(2, gear, bus=1), self._gear_msg(2, gear, bus=2)),
      lambda gear: (self._gear_msg(2, 0), self._gear_msg(3, 7)),
    )):
      self.safety.init_tests()
      for i in range(2):
        self.safety.ignition_can_hook(self._gear_msg(i, 4 if prev else 1))
      self.assertEqual(prev, self.safety.get_ignition_can())
      for msg in msgs(1 if prev else 4):
        self.safety.ignition_can_hook(msg)
        self.assertEqual(prev, self.safety.get_ignition_can())

  def test_belt_and_power_skipped_counter(self):
    self.safety.init_tests()
    for msg in (self._ui_msg(0, True, False), self._ui_msg(1, True, False), self._gear_msg(0, 4), self._gear_msg(1, 4),
                self._ui_msg(3, False, True), self._gear_msg(2, 1), self._power_msg(0, 2), self._power_msg(2, 2)):
      self.safety.ignition_can_hook(msg)
    self.assertTrue(self.safety.get_ignition_can())
    self.assertFalse(self.safety.wake_on_can)

  def test_wake_on_can(self):
    # VCFRONT_vehiclePowerState other than OFF wakes the panda; it never sets ignition
    for power_state in range(4):
      self.safety.init_tests()
      self.safety.ignition_can_hook(self._power_msg(0, power_state))
      self.assertFalse(self.safety.wake_on_can)
      self.safety.ignition_can_hook(self._power_msg(1, power_state))
      self.assertEqual(power_state != 0, self.safety.wake_on_can, power_state)
      self.assertFalse(self.safety.get_ignition_can())


class TestTeslaVehicleBusSafety(TestTeslaSafetyBase):

  LONGITUDINAL = False

  def setUp(self):
    super().setUp()
    self.safety = libsafety_py.libsafety
    self.packer_adas = CANPackerSafety("tesla_model3_vehicle")
    self._safety_param_sp = TeslaSafetyFlagsSP.HAS_VEHICLE_BUS | TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    self.safety.init_tests()

  @property
  def _all_packers(self):
    return [self.packer, self.packer_adas]

  def _packer_for_addr(self, addr):
    for p in self._all_packers:
      if addr in p.dbc.addr_to_msg:
        return p
    raise KeyError(f"addr {hex(addr)} not in any DBC")

  def _rx_check_msg(self, addr, bus, values=None):
    p = self._packer_for_addr(addr)
    name = p.dbc.addr_to_msg[addr].name
    quality_flags = {sig: valid[0] for sig, valid in self.RX_QUALITY_FLAGS.get(name, {}).items()}
    return p.make_can_msg_safety(addr, bus, {**quality_flags, **(values or {})})

  def _rx_check_builders(self):
    import functools
    cfg = self.safety.safety_a.setup.current_safety_config
    builders = []
    for i in range(cfg.rx_checks_len):
      msgs = [m for m in cfg.rx_checks[i].msg
              if any(m.addr in p.dbc.addr_to_msg for p in self._all_packers)]
      self.assertTrue(msgs, f"RX check {i}: none of its msgs are in {self.DBC} or tesla_model3_vehicle")
      builders += [(i, m, functools.partial(self._rx_check_msg, m.addr, m.bus)) for m in msgs]
    return builders

  def _lkas_button_msg(self, enabled):
    values = {"UI_activeTouchPoints": 3 if enabled else 0}
    return self.packer_adas.make_can_msg_safety("UI_status2", CANBUS.vehicle, values)

  def _ignore_frequency_check_msgs(self):
    return [self._lkas_button_msg(False)]

  def test_rx_reads_only_signal_bits(self):
    from opendbc.safety.tests.common import set_value, state_buffer
    for _, m, build in self._rx_check_builders():
      with self.subTest(addr=hex(m.addr), bus=m.bus):
        msg = build()
        dat = bytes(msg[0].data)[:m.len]
        p = self._packer_for_addr(m.addr)
        sigs = p.dbc.addr_to_msg[m.addr].sigs.values()
        signal_bits = bytearray(m.len)
        for sig in sigs:
          set_value(signal_bits, sig, (1 << sig.size) - 1)
        noisy_dat = bytearray(byte | (~mask & 0xFF) for byte, mask in zip(dat, signal_bits, strict=True))
        for sig in sigs:
          if sig.calc_checksum:
            set_value(noisy_dat, sig, sig.calc_checksum(m.addr, sig, noisy_dat))
        states = []
        for frame, fill in ((dat, 0x00), (bytes(noisy_dat), 0xFF)):
          self._reset_safety_hooks()
          self.assertTrue(self._rx(libsafety_py.make_CANPacket(m.addr, m.bus, frame, fill)), f"{fill=:#x}")
          states.append(state_buffer("safety_a")[:])
        self.assertEqual(states[0], states[1])

  def _set_mads_screen_button_config(self, finger_flag):
    param_sp = TeslaSafetyFlagsSP.HAS_VEHICLE_BUS
    if finger_flag is not None:
      param_sp |= finger_flag
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, 0)
    self.safety.init_tests()

  def _touch_points_msg(self, touch_points):
    return self.packer_adas.make_can_msg_safety("UI_status2", CANBUS.vehicle, {"UI_activeTouchPoints": touch_points})

  def test_mads_screen_button_finger_count_match(self):
    """Configured finger count must match received touch-point count to register a MADS button press."""
    configs = [
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER, 3),
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER, 4),
      (TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER, 5),
    ]
    for config_flag, config_count in configs:
      for actual in (0, 3, 4, 5):
        with self.subTest(configured=config_count, actual=actual):
          self._set_mads_screen_button_config(config_flag)
          self._rx(self._touch_points_msg(actual))
          expected = 1 if actual == config_count else 0  # PRESSED vs NOT_PRESSED
          self.assertEqual(expected, self.safety.get_mads_button_press())

  def test_mads_screen_button_disabled(self):
    """With no finger-count flag set, touch messages must not change the MADS button state from UNAVAILABLE."""
    self._set_mads_screen_button_config(None)
    for actual in (0, 3, 4, 5):
      with self.subTest(actual=actual):
        self._rx(self._touch_points_msg(actual))
        self.assertEqual(-1, self.safety.get_mads_button_press())  # UNAVAILABLE


class TestTeslaTurnSignalSafetyBase(TestTeslaVehicleBusSafety):
  """Turn signal requests: each a copy of the car's latest DAS_bodyControls"""

  TX_MSGS = [*TestTeslaSafetyBase.TX_MSGS, [MSG_DAS_bodyControls, CANBUS.vehicle]]
  LEFT, RIGHT, CANCEL = 1, 2, 3
  PARK, DRIVE = 1, 4
  GEAR = PARK
  FLAGS = 0
  MAX_TIME_US = 10_000_000
  RESET_TIME_US = 15_000_000

  def setUp(self):
    super().setUp()
    self._safety_param_sp |= self.FLAGS
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, self.SAFETY_PARAM)
    self.safety.init_tests()
    self.counter = 0
    self.time_us = 0

  def _ignore_frequency_check_msgs(self):
    return [self._lkas_button_msg(False), self._body_msg(0)]

  def _gear_msg(self, gear):
    return self.packer.make_can_msg_safety("DI_systemStatus", 0, {"DI_gear": gear})

  @staticmethod
  def _body_msg(request, counter=0, dat=b"\x5a\xa4\xe1\x12\x34\x56\x07", bus=CANBUS.vehicle, checksum_error=0):
    # dat: other bits set, which a request has to copy
    dat = bytearray(dat)
    dat[1] |= request
    dat[6] |= (counter % 16) << 4
    return libsafety_py.make_CANPacket(MSG_DAS_bodyControls, bus, bytes(dat) + bytes([(0xe9 + 0x03 + sum(dat) + checksum_error) & 0xff]))

  def _wait(self, us):
    self.time_us += us
    self.safety.set_timer(self.time_us % 2 ** 32)

  def _car_frame(self, **kwargs):
    self.counter += 1
    self._rx(self._gear_msg(self.GEAR))
    self._rx(self._body_msg(0, self.counter, **kwargs))

  def _request(self, request, **kwargs):
    return self._tx(self._body_msg(request, self.counter + 1, **kwargs))

  def test_nothing_before_the_cars_frame(self):
    for request in (self.LEFT, self.CANCEL):
      self.assertFalse(self._request(request, dat=bytes(7)))

  def test_once_per_car_frame(self):
    for first, second in product((self.LEFT, self.RIGHT, self.CANCEL), repeat=2):
      self._wait(self.RESET_TIME_US)
      self._car_frame()
      self.assertTrue(self._request(first))
      self.assertFalse(self._request(second))
      # a refused request doesn't use the frame up
      self._car_frame()
      self.assertFalse(self._request(first, checksum_error=1))
      self.assertTrue(self._request(first))

  def test_right_after_the_cars_frame(self):
    for request, delay in product((self.LEFT, self.CANCEL), (0, 100_000, 100_001, 1_000_000)):
      self._car_frame()
      self._wait(delay)
      self._rx(self._gear_msg(self.GEAR))
      self.assertEqual(delay <= 100_000, self._request(request), delay)

  def test_only_the_request_bits_may_differ(self):
    free_bits = {8, 9, 17, 18, 19, 20}  # DAS_turnIndicatorRequest and its reason
    for request, bit in product((self.LEFT, self.CANCEL), range(56)):
      self._wait(self.RESET_TIME_US)
      self._car_frame()
      dat = bytearray(self._body_msg(request, self.counter + 1)[0].data)[:7]
      dat[bit // 8] ^= 1 << (bit % 8)
      msg = self._body_msg(0, dat=bytes(dat))
      still_a_request = dat[1] & 3 != 0
      self.assertEqual(bit in free_bits and still_a_request, self._tx(msg), (request, bit))

  def test_counter_and_checksum(self):
    for request in (self.LEFT, self.CANCEL):
      for offset in range(16):
        self._car_frame()
        self.assertEqual(offset == 1, self._tx(self._body_msg(request, self.counter + offset)))
      for error in range(1, 256):
        self._car_frame()
        self.assertFalse(self._request(request, checksum_error=error))

  def test_car_frame_with_bad_checksum(self):
    self.safety.set_controls_allowed(True)
    self._car_frame()
    self._car_frame(checksum_error=1)
    self.assertFalse(self._request(self.CANCEL))
    self.assertTrue(self.safety.get_controls_allowed())  # it isn't a reason to disengage

  def test_other_buses_ignored(self):
    self._car_frame()
    for bus in (0, 2):
      self._rx(self._body_msg(0, self.counter + 3, bus=bus))
      self._rx(self.packer.make_can_msg_safety("DI_systemStatus", 1 if bus == 0 else 2, {"DI_gear": 4}))
      self.assertFalse(self._request(self.LEFT, bus=bus))
    self.assertTrue(self._request(self.LEFT))

  def test_autopark_blocks_requests(self):
    self._car_frame()
    for request in (self.LEFT, self.CANCEL):
      self._rx(self._pcm_status_msg(False, self.autopark_states["SELFPARK_STARTED"]))
      self._car_frame()
      self.assertFalse(self._request(request))
      self._rx(self._pcm_status_msg(False, 0))
      self.assertTrue(self._request(request))

  def test_sender_is_accepted(self):
    # the car controller's side: every frame it sends has to pass, whatever happens to the lamp and with up to 90 ms on the way
    highway = self.GEAR == self.DRIVE
    rng = np.random.default_rng(0)
    parser = CANParser("tesla_model3_vehicle", [("DAS_bodyControls", float("nan"))], CANBUS.vehicle)
    turn_signal, lamp, ends = TurnSignal(), Request.NONE, set()
    wanted, start = Request.NONE, 0  # by the highway lane change, which keeps its signals apart
    CS = SimpleNamespace(body_controls_ts=0, body_controls_fresh=True, turn_stalk=0, summon=False, out=SimpleNamespace(
      gearShifter=CarState.GearShifter.drive if highway else CarState.GearShifter.park, standstill=not highway, vEgoRaw=30,
      leftBlinker=False, rightBlinker=False, accFaulted=False, invalidLkasSetting=False))
    for frame in range(1, 60_000):
      self._wait(10_000)
      if frame % 50 == 0:
        self._car_frame()
        parser.update([(self.time_us, [(MSG_DAS_bodyControls, bytes(self._body_msg(0, self.counter)[0].data)[:8], CANBUS.vehicle)])])
        CS.body_controls, CS.body_controls_ts = parser.vl["DAS_bodyControls"], self.time_us
      if frame % 200 == 0 and not highway:
        turn_signal.commands.append(rng.choice([Request.LEFT, Request.RIGHT, Request.CANCEL, Request.NONE, Request.NONE]))
      elif frame % 200 == 0 and wanted:
        wanted = rng.choice([wanted, wanted, Request.NONE])
      elif frame % 200 == 0 and frame - start > 1100:
        wanted, start = rng.choice([Request.LEFT, Request.RIGHT]), frame
      CS.turn_stalk = 4 if rng.random() < 0.0005 else 0
      if CS.turn_stalk or rng.random() < 0.0002:
        lamp = Request.NONE
      CS.out.leftBlinker, CS.out.rightBlinker = lamp == Request.LEFT, lamp == Request.RIGHT
      request = turn_signal.update(CS, highway, highway, wanted)
      ends.add(turn_signal.status)
      if request:
        self.safety.set_timer((self.time_us + int(rng.integers(90_000))) % 2 ** 32)
        addr, dat, bus = create_turn_signal(self.packer_adas, CS.body_controls, request)
        self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, dat)), (frame, request))
        if rng.random() < 0.8:
          lamp = request if request != Request.CANCEL else Request.NONE
    self.assertLessEqual({Status.ON, Status.STALK, Status.LOCKED, Status.OFF} | (set() if highway else {Status.TIMEOUT}), ends)

  def test_off_without_the_setting(self):
    for param_sp in (0, TeslaSafetyFlagsSP.HAS_VEHICLE_BUS, self.FLAGS):
      self.safety.set_current_safety_param_sp(param_sp)
      self.safety.set_safety_hooks(CarParams.SafetyModel.tesla, self.SAFETY_PARAM)
      self.safety.init_tests()
      cfg = self.safety.safety_a.setup.current_safety_config
      self.assertNotIn(MSG_DAS_bodyControls, [cfg.tx_msgs[i].addr for i in range(cfg.tx_msgs_len)])
      for request in range(4):
        self._car_frame()
        self.assertFalse(self._request(request))
      self.assertFalse(self.safety.safety_a.state.tesla_park)
      self.assertEqual(bytes(7), bytes(self.safety.safety_a.state.tesla_body_controls))


class TestTeslaTurnSignalSafety(TestTeslaTurnSignalSafetyBase):
  """Turn signal test: left and right in Park only"""

  FLAGS = TeslaSafetyFlagsSP.TURN_SIGNAL_TEST

  def test_requests_in_park(self):
    for request in range(4):
      self._car_frame()
      self.assertEqual(request != 0, self._request(request))

  def test_left_and_right_only_in_park(self):
    for gear, request in product(range(8), (self.LEFT, self.RIGHT, self.CANCEL)):
      self._car_frame()
      self._rx(self._gear_msg(gear))
      self.assertEqual(gear == self.PARK or request == self.CANCEL, self._request(request), (gear, request))

  def test_gear_has_to_be_fresh(self):
    for age, request in product((0, 500_000, 500_001), (self.LEFT, self.CANCEL)):
      self._rx(self._gear_msg(self.PARK))
      self._wait(age)
      self.counter += 1
      self._rx(self._body_msg(0, self.counter))
      self.assertEqual(age <= 500_000 or request == self.CANCEL, self._request(request), age)

  def test_left_and_right_only_at_standstill(self):
    for moving, request in product((False, True), (self.LEFT, self.RIGHT, self.CANCEL)):
      self._rx(self._vehicle_moving_msg(1. if moving else 0.))
      self._car_frame()
      self.assertEqual(not moving or request == self.CANCEL, self._request(request))

  def test_left_and_right_only_when_not_engaged(self):
    for request in (self.LEFT, self.RIGHT, self.CANCEL):
      self.safety.set_controls_allowed(True)
      self._car_frame()
      self.assertEqual(request == self.CANCEL, self._request(request))
      self.safety.set_controls_allowed(False)

      # MADS: allowed to steer is fine while parked, steering isn't
      self.safety.set_controls_allowed_lateral(True)
      self._car_frame()
      self.assertTrue(self._request(request))
      self._reset_angle_measurement(0)
      self.assertTrue(self._tx(self._angle_cmd_msg(0, True, increment_timer=False)))
      self._car_frame()
      self.assertEqual(request == self.CANCEL, self._request(request))
      self.assertTrue(self._tx(self._angle_cmd_msg(0, False, increment_timer=False)))
      self.safety.set_controls_allowed_lateral(False)

  def test_time_limit(self):
    # 10 s from the first left or right, then nothing until 15 s, also where the timer wraps around
    for start in (1_000_000, 2 ** 32 - 1_000_000, 2 ** 32 - 12_000_000):
      for sides in ((self.LEFT,), (self.LEFT, self.RIGHT)):
        self.setUp()
        self.time_us = start
        self._wait(0)
        for elapsed in range(0, 2 * self.RESET_TIME_US, 500_000):
          self._car_frame()
          request = sides[elapsed // 500_000 % len(sides)]
          should_tx = elapsed % self.RESET_TIME_US < self.MAX_TIME_US
          self.assertEqual(should_tx, self._request(request), (start, elapsed))
          self._wait(500_000)

  def test_time_limit_boundaries(self):
    for elapsed, should_tx in ((self.MAX_TIME_US - 1, True), (self.MAX_TIME_US, False), (self.RESET_TIME_US - 1, False), (self.RESET_TIME_US, True)):
      self.setUp()
      self._car_frame()
      self.assertTrue(self._request(self.LEFT))
      self._wait(elapsed)
      self._car_frame()
      self.assertEqual(should_tx, self._request(self.LEFT), elapsed)

  def test_time_limit_does_not_block_cancel(self):
    self._car_frame()
    self.assertTrue(self._request(self.LEFT))
    self._wait(self.MAX_TIME_US)
    self._car_frame()
    self.assertFalse(self._request(self.LEFT))
    self.assertTrue(self._request(self.CANCEL))
    # and a cancel ends the wait
    self._car_frame()
    self.assertTrue(self._request(self.RIGHT))


class TestTeslaTurnSignalLongitudinalSafety(TestTeslaTurnSignalSafety, TestTeslaLongitudinalSafety):
  LONGITUDINAL = True


class TestTeslaHighwayTurnSignalSafety(TestTeslaTurnSignalSafetyBase):
  """Highway lane change: left and right while steering at speed"""

  FLAGS = TeslaSafetyFlagsSP.TURN_SIGNAL_HIGHWAY
  GEAR = TestTeslaTurnSignalSafetyBase.DRIVE

  def setUp(self):
    super().setUp()
    self.driving = False

  def _car_frame(self, **kwargs):
    if not self.driving:
      self._drive()
    super()._car_frame(**kwargs)

  def _drive(self):
    self.driving = True
    self._wait(self.MAX_TIME_US)
    self._reset_speed_measurement(30)
    self.safety.set_controls_allowed_lateral(True)
    self._steer(True)

  def _steer(self, steer):
    self._reset_angle_measurement(0)
    self.safety.set_desired_angle_last(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, steer, increment_timer=False)))

  def _test_signal(self, allowed):
    for request in (self.CANCEL, self.LEFT, self.CANCEL, self.RIGHT):
      self._wait(self.RESET_TIME_US)
      self._car_frame()
      self.assertEqual(allowed or request == self.CANCEL, self._request(request), request)

  def test_requests_while_steering(self):
    self._test_signal(True)
    self._steer(False)
    self._test_signal(False)

  def test_left_and_right_only_while_allowed_to_steer(self):
    self._drive()
    for controls_allowed, lateral in product((False, True), repeat=2):
      self.safety.set_controls_allowed(controls_allowed)
      self.safety.set_controls_allowed_lateral(lateral)
      self._test_signal(controls_allowed or lateral)

  def test_left_and_right_only_at_speed(self):
    self._drive()
    for speed in (0, 39.5, 40.5, 100):
      self._reset_speed_measurement(speed / 3.6)
      self._test_signal(speed > 40)
    # one slow sample is enough to refuse
    self._rx(self._speed_msg(39.5 / 3.6))
    self._test_signal(False)

  def test_not_in_park(self):
    self.driving = True
    self._rx(self._vehicle_moving_msg(0))
    self._reset_speed_measurement(0)
    self._steer(False)
    self.safety.set_controls_allowed_lateral(False)
    self._rx(self._gear_msg(self.PARK))
    self._test_signal(False)

  def test_one_side_at_a_time(self):
    for first, second in ((self.LEFT, self.RIGHT), (self.RIGHT, self.LEFT)):
      self._wait(self.RESET_TIME_US)
      for request, should_tx in ((first, True), (second, False), (first, True), (self.CANCEL, True), (second, False), (first, False)):
        self._car_frame()
        self.assertEqual(should_tx, self._request(request), (first, request))

  def test_time_between_signals(self):
    # 10 s from the start of the last one, however it ended
    for elapsed in (self.MAX_TIME_US - 1, self.MAX_TIME_US):
      self._wait(self.RESET_TIME_US)
      self._car_frame()
      self.assertTrue(self._request(self.LEFT))
      self._wait(1_000_000)
      self._car_frame()
      self.assertTrue(self._request(self.CANCEL))
      self._wait(elapsed - 1_000_000)
      self._car_frame()
      self.assertEqual(elapsed >= self.MAX_TIME_US, self._request(self.RIGHT))

  def test_timer_wraps_around(self):
    self._car_frame()
    self.assertTrue(self._request(self.LEFT))
    self._wait(self.RESET_TIME_US)
    self._car_frame()
    self._wait(2 ** 32 - self.RESET_TIME_US)
    self._car_frame()
    self.assertTrue(self._request(self.RIGHT))

  def test_time_limit(self):
    for elapsed, should_tx in ((self.MAX_TIME_US - 1, True), (self.MAX_TIME_US, False), (self.RESET_TIME_US - 1, False), (self.RESET_TIME_US, True)):
      self._wait(self.RESET_TIME_US)
      self._car_frame()
      self.assertTrue(self._request(self.LEFT))
      self._wait(elapsed)
      self._car_frame()
      self.assertEqual(should_tx, self._request(self.LEFT), elapsed)
      if elapsed == self.MAX_TIME_US:
        self.assertTrue(self._request(self.CANCEL))


class TestTeslaHighwayTurnSignalLongitudinalSafety(TestTeslaHighwayTurnSignalSafety, TestTeslaLongitudinalSafety):
  LONGITUDINAL = True


class TestTeslaBothTurnSignalsSafety(TestTeslaTurnSignalSafety):
  """The highway lane change adds nothing in Park"""

  FLAGS = TeslaSafetyFlagsSP.TURN_SIGNAL_TEST | TeslaSafetyFlagsSP.TURN_SIGNAL_HIGHWAY


if __name__ == "__main__":
  unittest.main()
