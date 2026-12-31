#ifndef SAFETY_MODES_TESLA_H
#define SAFETY_MODES_TESLA_H

#include "opendbc/safety/declarations.h"

#define TESLA_COMMON_RX_CHECKS \
  {.msg = {{0x2b9, 2, 8, 25U, .max_counter = 7U, .ignore_quality_flag = true}, { 0 }, { 0 }}},    /* DAS_control */                                  \
  {.msg = {{0x488, 2, 4, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DAS_steeringControl */                          \
  {.msg = {{0x257, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_speed (speed in kph, gas pressed) */         \
  {.msg = {{0x155, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_B (2nd speed in kph) */                     \
  {.msg = {{0x370, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* EPAS3S_sysStatus (steering angle) */            \
  {.msg = {{0x145, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},                                /* ESP_status (brakes) */                          \
  {.msg = {{0x286, 0, 8, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* DI_state (acc state) */                         \
  {.msg = {{0x311, 0, 7, 10U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},   /* UI_warning (blinkers, buckle switch & doors) */ \

#define TESLA_VEHICLE_BUS_ADDR_CHECK \
  {.msg = {{0x3DF, 1, 8, 2U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},    /* UI_status2 */ \

// Turn signals only. DAS_bodyControls (~2 Hz) ends controls after 10 s without it, but not on a bad checksum, see tesla_turn_signal_rx
#define TESLA_TURN_SIGNAL_RX_CHECKS \
  {.msg = {{0x118, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* DI_systemStatus (gear) */ \
  {.msg = {{0x3E9, 1, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},    /* DAS_bodyControls */ \

#define TESLA_COMMON_TX_MSGS \
  {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  /* DAS_steeringControl */          \
  {0x2b9, 0, 8, .check_relay = false},                                  /* DAS_control (for cancel) */     \
  {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  /* APS_eacMonitor */               \

#define TESLA_LONG_COMMON_TX_MSGS \
  {0x488, 0, 4, .check_relay = true, .disable_static_blocking = true},  /* DAS_steeringControl */          \
  {0x2b9, 0, 8, .check_relay = true, .disable_static_blocking = true},  /* DAS_control */                  \
  {0x27D, 0, 3, .check_relay = true, .disable_static_blocking = true},  /* APS_eacMonitor */               \

#define TESLA_TURN_SIGNAL_TX_MSGS \
  {0x3E9, 1, 8, .check_relay = false},                                  /* DAS_bodyControls */             \

#define TESLA_STEERING_DISENGAGE_TORQUE 500  // cNm, mirrors STEER_DISENGAGE_THRESHOLD in car/tesla/values.py

static uint8_t tesla_get_counter(const CANPacket_t *msg) {
  // default: 0x257, 0x145, 0x286, 0x311, 0x118
  // Signal: DI_speedCounter, ESP_statusCounter, DI_locStatusCounter, UI_warningCounter, DI_systemStatusCounter
  uint8_t cnt = msg->data[1] & 0x0FU;
  if (msg->addr == 0x2b9U) {
    // Signal: DAS_controlCounter
    cnt = msg->data[6] >> 5;
  }
  if (msg->addr == 0x488U) {
    // Signal: DAS_steeringControlCounter
    cnt = msg->data[2] & 0x0FU;
  }
  if (msg->addr == 0x155U) {
    // Signal: ESP_wheelRotationCounter
    cnt = msg->data[6] >> 4;
  }
  if (msg->addr == 0x370U) {
    // Signal: EPAS3S_sysStatusCounter
    cnt = msg->data[6] & 0x0FU;
  }
  return cnt;
}

static uint32_t tesla_get_checksum_byte(const uint32_t addr) {
  // default: 0x257, 0x145, 0x286, 0x311, 0x118
  // Signal: DI_speedChecksum, ESP_statusChecksum, DI_locStatusChecksum, UI_warningChecksum, DI_systemStatusChecksum
  uint32_t checksum_byte = 0U;
  if ((addr == 0x370U) || (addr == 0x2b9U) || (addr == 0x155U) || (addr == 0x3E9U)) {
    // Signal: EPAS3S_sysStatusChecksum, DAS_controlChecksum, ESP_wheelRotationChecksum, DAS_bodyControlsChecksum
    checksum_byte = 7U;
  }
  if (addr == 0x488U) {
    // Signal: DAS_steeringControlChecksum
    checksum_byte = 3U;
  }
  return checksum_byte;
}

static uint32_t tesla_get_checksum(const CANPacket_t *msg) {
  return msg->data[tesla_get_checksum_byte(msg->addr)];
}

static uint32_t tesla_compute_checksum(const CANPacket_t *msg) {
  uint32_t checksum_byte = tesla_get_checksum_byte(msg->addr);
  uint8_t chksum = (uint8_t)((msg->addr & 0xFFU) + ((msg->addr >> 8) & 0xFFU));
  uint32_t len = GET_LEN(msg);
  for (uint32_t i = 0U; i < len; i++) {
    if (i != checksum_byte) {
      chksum += msg->data[i];
    }
  }
  return chksum;
}

static bool tesla_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == 0x155U) {
    valid = GET_BIT(msg, 40U);  // ESP_wheelSpeedsQF
  }
  if (msg->addr == 0x145U) {
    uint8_t user_brake_status = (msg->data[3] >> 5) & 0x03U;
    valid = (user_brake_status != 0U) && (user_brake_status != 3U);  // ESP_driverBrakeApply=NotInit_orOff, Faulty_SNA
  }
  return valid;
}

static void tesla_latch_rising_edge(bool now, bool *prev, bool *latched, bool engaged) {
  if (now && !*prev && !engaged) {
    *latched = true;
  }
  if (!now) {
    *latched = false;
  }
  *prev = now;
}

static void tesla_turn_signal_rx(const CANPacket_t *msg) {
  const uint32_t TESLA_SIGNAL_MAX_TIME = 10000000U;  // since the first left or right
  const uint32_t TESLA_SIGNAL_RESET_TIME = 15000000U;

  if (msg_matches(msg, 0x118U, 0U)) {
    safety.tesla_park = (msg->data[2] >> 5) == 1U;  // DI_gear
    safety.tesla_gear_ts = safety_ts;
  }

  if (msg_matches(msg, 0x3E9U, 1U)) {
    for (uint32_t i = 0U; i < 7U; i++) {
      safety.tesla_body_controls[i] = msg->data[i];
    }
    safety.tesla_body_controls_ts = safety_ts;
    safety.tesla_body_controls_unused = tesla_get_checksum(msg) == tesla_compute_checksum(msg);

    uint32_t elapsed = safety_get_ts_elapsed(safety_ts, safety.tesla_signal_ts);
    if (elapsed >= TESLA_SIGNAL_MAX_TIME) {
      safety.tesla_signal_recent = false;
    }
    if (elapsed >= TESLA_SIGNAL_RESET_TIME) {
      safety.tesla_signal = 0U;
    }
  }
}

// A turn signal request is the car's latest DAS_bodyControls with only the request, its reason, the counter and the checksum changed
static bool tesla_turn_signal_tx(const CANPacket_t *msg) {
  const uint8_t TESLA_SIGNAL_COPIED_BITS[7] = {0xFFU, 0xFCU, 0xE1U, 0xFFU, 0xFFU, 0xFFU, 0x0FU};
  const uint32_t TESLA_SIGNAL_MAX_DELAY = 100000U;    // since the car's frame
  const uint32_t TESLA_SIGNAL_MAX_GEAR_AGE = 500000U;
  const float TESLA_SIGNAL_MIN_SPEED = 40.f * KPH_TO_MS;  // while driving

  uint8_t request = msg->data[1] & 0x03U;  // DAS_turnIndicatorRequest
  bool cancel = request == 3U;

  // once per frame of the car
  bool allowed = safety.tesla_body_controls_unused &&
                 (safety_get_ts_elapsed(safety_ts, safety.tesla_body_controls_ts) <= TESLA_SIGNAL_MAX_DELAY);

  for (uint32_t i = 0U; i < 7U; i++) {
    if (((msg->data[i] ^ safety.tesla_body_controls[i]) & TESLA_SIGNAL_COPIED_BITS[i]) != 0U) {
      allowed = false;
    }
  }

  uint8_t next_counter = ((safety.tesla_body_controls[6] >> 4) + 1U) & 0x0FU;
  if (((msg->data[6] >> 4) != next_counter) || (tesla_get_checksum(msg) != tesla_compute_checksum(msg)) || (request == 0U)) {
    allowed = false;
  }

  // Left and right for a limited time, in Park and not engaged or while steering at speed. Cancel always
  if (!cancel) {
    bool parked = safety_setup.tesla_turn_signal_test && safety.tesla_park && !safety.vehicle_moving &&
                  (safety_get_ts_elapsed(safety_ts, safety.tesla_gear_ts) <= TESLA_SIGNAL_MAX_GEAR_AGE) &&
                  !safety.controls_allowed && !safety.tesla_steering;
    // while driving one side at a time, and the next one 10 s after the last one started
    bool same_or_next = (safety.tesla_signal == 0U) ? !safety.tesla_signal_recent : (request == safety.tesla_signal);
    bool driving = safety_setup.tesla_turn_signal_highway && safety.tesla_steering && same_or_next &&
                   (safety.controls_allowed || safety.controls_allowed_lateral) &&
                   (vehicle_speed_ms(safety.vehicle_speed.min) > TESLA_SIGNAL_MIN_SPEED);
    bool timed_out = (safety.tesla_signal != 0U) && !safety.tesla_signal_recent;
    if ((!parked && !driving) || timed_out) {
      allowed = false;
    }
  }

  if (allowed) {
    safety.tesla_body_controls_unused = false;
    if (!cancel && (safety.tesla_signal == 0U)) {
      safety.tesla_signal_ts = safety_ts;
      safety.tesla_signal_recent = true;
    }
    safety.tesla_signal = cancel ? 0U : request;
  }
  return allowed;
}

static void tesla_rx_hook(const CANPacket_t *msg) {
  // Steering angle: (0.1 * val) - 819.2 in deg.
  if (msg_matches(msg, 0x370U, 0U)) {
    // Store it 1/10 deg to match steering request
    const int angle_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x3FFFU, 8192);
    update_sample(&safety.angle_meas, angle_meas_new);

    const uint8_t hands_on_level = msg->data[4] >> 6;  // EPAS3S_handsOnLevel
    const int torsion_bar_torque = from_offset(GET_BYTES_BE(msg, 2, 2) & 0x0FFFU, 2050);  // EPAS3S_torsionBarTorque in 0.01 Nm
    const uint8_t eac_status = msg->data[6] >> 5;  // EPAS3S_eacStatus
    const uint8_t eac_error_code = msg->data[2] >> 4;  // EPAS3S_eacErrorCode

    // Disengage on a hard user override, or if high angle rate fault from user overriding extremely quickly
    safety.steering_disengage = (torsion_bar_torque > TESLA_STEERING_DISENGAGE_TORQUE) || (torsion_bar_torque < -TESLA_STEERING_DISENGAGE_TORQUE) ||
                                ((eac_status == 0U) && (eac_error_code == 9U));

    // Hands on level 3: the EPS drops angle control. Block angle commands, keep controls allowed
    safety.tesla_hands_on_pause = hands_on_level >= 3U;
  }

  if (msg_matches(msg, 0x3DFU, 1U)) {
    if (safety_setup.tesla_mads_screen_button_fingers != 0U) {
      safety.mads_button_press = (msg->data[3] == safety_setup.tesla_mads_screen_button_fingers) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
    }
  }

  // Vehicle speed (DI_speed)
  if (msg_matches(msg, 0x257U, 0U)) {
    // Vehicle speed: ((val * 0.08) - 40) / MS_TO_KPH
    uint32_t raw_speed = GET_BYTES_LE(msg, 1, 2) >> 4;
    float speed = (((float)raw_speed * 0.08f) - 40.f) * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED(speed);

    // Signal: DI_accelPedalPressed
    safety.gas_pressed = GET_BIT(msg, 34U);
  }

  // 2nd vehicle speed (ESP_B)
  if (msg_matches(msg, 0x155U, 0U)) {
    // Disable controls if speeds from DI (Drive Inverter) and ESP ECUs are too far apart.
    uint32_t raw_esp_speed = (GET_BYTES_LE(msg, 5, 2) >> 2) & 0x3FFU;
    float esp_speed = (float)raw_esp_speed * 0.5f * KPH_TO_MS;
    speed_mismatch_check(esp_speed);
  }

  // Brake pressed
  if (msg_matches(msg, 0x145U, 0U)) {
    safety.brake_pressed = ((msg->data[3] >> 5) & 0x03U) == 2U;
  }

  // Cruise and Autopark/Summon state
  if (msg_matches(msg, 0x286U, 0U)) {
    // Autopark state
    uint8_t autopark_state = (msg->data[3] >> 1) & 0x0FU;  // DI_autoparkState
    bool tesla_autopark_now = (autopark_state == 3U) ||  // ACTIVE
                              (autopark_state == 4U) ||  // COMPLETE
                              (autopark_state == 9U);    // SELFPARK_STARTED

    tesla_latch_rising_edge(tesla_autopark_now, &safety.tesla_autopark_prev, &safety.tesla_autopark, safety.cruise_engaged_prev);

    // Cruise state
    uint8_t cruise_state = (msg->data[1] >> 4) & 0x07U;
    bool cruise_engaged = (cruise_state == 2U) ||  // ENABLED
                          (cruise_state == 3U) ||  // STANDSTILL
                          (cruise_state == 4U) ||  // OVERRIDE
                          (cruise_state == 6U) ||  // PRE_FAULT
                          (cruise_state == 7U);    // PRE_CANCEL
    cruise_engaged = cruise_engaged && !safety.tesla_autopark;

    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x155U, 0U)) {
    safety.vehicle_moving = !GET_BIT(msg, 41U);  // ESP_vehicleStandstillSts
  }

  // DAS_control
  if (msg_matches(msg, 0x2b9U, 2U)) {
    // "AEB_ACTIVE"
    safety.tesla_stock_aeb = (msg->data[2] & 0x03U) == 1U;
  }

  // DAS_steeringControl
  if (msg_matches(msg, 0x488U, 2U)) {
    uint8_t steering_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    bool tesla_stock_lkas_now = steering_control_type != 0U;  // not "NONE": LDA, ELDA, Autopark

    tesla_latch_rising_edge(tesla_stock_lkas_now, &safety.tesla_stock_lkas_prev, &safety.tesla_stock_lkas, safety.controls_allowed || safety.controls_allowed_lateral);

    // EMERGENCY_LANE_KEEP goes through whenever openpilot isn't steering
    if ((steering_control_type == 3U) && !safety.tesla_steering) {
      safety.tesla_stock_lkas = true;
    }
  }

  tesla_turn_signal_rx(msg);
}

static bool tesla_tx_hook(const CANPacket_t *msg) {
  const AngleSteeringLimits TESLA_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, EPAS faults above this
    .angle_deg_to_can = 10.f,
    .frequency = 50U,
  };

  // NOTE: based off TESLA_MODEL_Y to match openpilot
  const AngleSteeringParams TESLA_STEERING_PARAMS = {
    .slip_factor = -0.000580374383851451f,  // calc_slip_factor(VM)
    .steer_ratio = 12.f,
    .wheelbase = 2.89f,
  };

  const LongitudinalLimits TESLA_LONG_LIMITS = {
    .max_accel = 425,       // 2 m/s^2
    .min_accel = 288,       // -3.48 m/s^2
    .inactive_accel = 375,  // 0. m/s^2
  };

  bool tx = true;
  bool violation = false;

  // Don't send any messages when Autopark is active
  if (safety.tesla_autopark) {
    violation = true;
  }

  // Steering control: (0.1 * val) - 1638.35 in deg.
  if (msg->addr == 0x488U) {
    // We use 1/10 deg as a unit here
    int desired_angle = from_offset(GET_BYTES_BE(msg, 0, 2) & 0x7FFFU, 16384);
    uint8_t steer_control_type = msg->data[2] >> 5;  // DAS_steeringControlType
    const int angle_ctrl_type = safety_setup.tesla_fsd_14 ? 2 : 1;  // FSD 14 swaps the angle control type value
    bool steer_control_enabled = steer_control_type == (uint8_t)angle_ctrl_type;  // ANGLE_CONTROL

    if (steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, TESLA_STEERING_LIMITS, TESLA_STEERING_PARAMS)) {
      violation = true;
    }

    bool valid_steer_control_type = (steer_control_type == 0U) ||                        // NONE
                                    (steer_control_type == (uint8_t)angle_ctrl_type);    // ANGLE_CONTROL
    if (!valid_steer_control_type) {
      violation = true;
    }

    // Don't allow any steering commands while car-initiated steering is active, and no angle control while the driver is steering
    if (safety.tesla_stock_lkas || (safety.tesla_hands_on_pause && steer_control_enabled)) {
      violation = true;
      // angle control must resume from the measured angle
      safety.desired_angle_last = safety_clamp_int(safety.angle_meas.values[0], -TESLA_STEERING_LIMITS.max_angle, TESLA_STEERING_LIMITS.max_angle);
    }

    if (!violation) {
      safety.tesla_steering = steer_control_enabled;
    }
  }

  // DAS_control: longitudinal control message
  if (msg->addr == 0x2b9U) {
    // No AEB events may be sent by openpilot
    uint8_t aeb_event = msg->data[2] & 0x03U;
    if (aeb_event != 0U) {
      violation = true;
    }

    // Don't send long/cancel messages when the stock AEB system is active
    if (safety.tesla_stock_aeb) {
      violation = true;
    }

    uint32_t raw_accel_max = (GET_BYTES_LE(msg, 5, 2) >> 4) & 0x1FFU;
    uint32_t raw_accel_min = (GET_BYTES_LE(msg, 4, 2) >> 3) & 0x1FFU;
    uint8_t acc_state = msg->data[1] >> 4;
    const uint32_t inactive_accel = (uint32_t)TESLA_LONG_LIMITS.inactive_accel;

    if (safety_setup.tesla_longitudinal) {
      // Prevent both acceleration from being negative, as this could cause the car to reverse after coming to standstill
      if ((raw_accel_max < inactive_accel) && (raw_accel_min < inactive_accel)) {
        violation = true;
      }

      // Don't allow any acceleration limits above the safety limits
      const bool max_accel_violation = longitudinal_accel_checks((int)raw_accel_max, TESLA_LONG_LIMITS);
      const bool min_accel_violation = longitudinal_accel_checks((int)raw_accel_min, TESLA_LONG_LIMITS);
      violation = violation || max_accel_violation || min_accel_violation;
    } else {
      // Can only send cancel longitudinal messages when not controlling longitudinal
      if (acc_state != 13U) {  // ACC_CANCEL_GENERIC_SILENT
        violation = true;
      }

      // No actuation is allowed when not controlling longitudinal
      if ((raw_accel_max != inactive_accel) || (raw_accel_min != inactive_accel)) {
        violation = true;
      }
    }
  }

  // DAS_bodyControls: turn signals
  if ((msg->addr == 0x3E9U) && !violation) {
    violation = !tesla_turn_signal_tx(msg);
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static bool tesla_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == 2) {
    if (!safety.tesla_autopark) {
      // APS_eacMonitor
      if (addr == 0x27d) {
        block_msg = true;
      }

      // DAS_steeringControl
      if ((addr == 0x488) && !safety.tesla_stock_lkas) {
        block_msg = true;
      }

      // DAS_control
      if (safety_setup.tesla_longitudinal && (addr == 0x2b9) && !safety.tesla_stock_aeb) {
        block_msg = true;
      }
    }
  }

  return block_msg;
}

static safety_config tesla_init(uint16_t param) {
  static const CanMsg TESLA_M3_Y_TX_MSGS[] = {
    TESLA_COMMON_TX_MSGS
  };

  static const CanMsg TESLA_M3_Y_LONG_TX_MSGS[] = {
    TESLA_LONG_COMMON_TX_MSGS
  };

  static const CanMsg TESLA_M3_Y_TURN_SIGNAL_TX_MSGS[] = {
    TESLA_COMMON_TX_MSGS
    TESLA_TURN_SIGNAL_TX_MSGS
  };

  static const CanMsg TESLA_M3_Y_LONG_TURN_SIGNAL_TX_MSGS[] = {
    TESLA_LONG_COMMON_TX_MSGS
    TESLA_TURN_SIGNAL_TX_MSGS
  };

  const uint16_t TESLA_FLAG_FSD_14 = 2;
  safety_setup.tesla_fsd_14 = GET_FLAG(param, TESLA_FLAG_FSD_14);

  SAFETY_UNUSED(param);
#ifdef ALLOW_DEBUG
  const uint16_t TESLA_FLAG_LONGITUDINAL_CONTROL = 1;
  safety_setup.tesla_longitudinal = GET_FLAG(param, TESLA_FLAG_LONGITUDINAL_CONTROL);
#endif

  const uint16_t TESLA_PARAM_SP_VEHICLE_BUS = 1;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER = 2;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER = 4;
  const uint16_t TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER = 8;
  const uint16_t TESLA_PARAM_SP_TURN_SIGNAL_TEST = 16;
  const uint16_t TESLA_PARAM_SP_TURN_SIGNAL_HIGHWAY = 32;

  bool tesla_has_vehicle_bus = GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_VEHICLE_BUS);
  safety_setup.tesla_turn_signal_test = tesla_has_vehicle_bus && GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_TURN_SIGNAL_TEST);
  safety_setup.tesla_turn_signal_highway = tesla_has_vehicle_bus && GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_TURN_SIGNAL_HIGHWAY);
  bool tesla_turn_signals = safety_setup.tesla_turn_signal_test || safety_setup.tesla_turn_signal_highway;

  if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_3_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 3U;
  } else if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_4_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 4U;
  } else if (GET_FLAG(safety_setup.current_safety_param_sp, TESLA_PARAM_SP_MADS_SCREEN_BUTTON_5_FINGER)) {
    safety_setup.tesla_mads_screen_button_fingers = 5U;
  } else {
    safety_setup.tesla_mads_screen_button_fingers = 0U;
  }
  // we need to assume Autopark/Summon on startup since DI_state is a low freq msg.
  // this is so that we don't fault if starting while these systems are active
  safety.tesla_autopark = true;

  static const RxCheck tesla_model3_y_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
  };

  static const RxCheck tesla_model3_y_vehicle_bus_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
  };

  static const RxCheck tesla_model3_y_turn_signal_rx_checks[] = {
    TESLA_COMMON_RX_CHECKS
    TESLA_VEHICLE_BUS_ADDR_CHECK
    TESLA_TURN_SIGNAL_RX_CHECKS
  };

  safety_config ret;
  if (safety_setup.tesla_longitudinal) {
    if (tesla_turn_signals) {
      SET_TX_MSGS(TESLA_M3_Y_LONG_TURN_SIGNAL_TX_MSGS, ret);
    } else {
      SET_TX_MSGS(TESLA_M3_Y_LONG_TX_MSGS, ret);
    }
  } else if (tesla_turn_signals) {
    SET_TX_MSGS(TESLA_M3_Y_TURN_SIGNAL_TX_MSGS, ret);
  } else {
    SET_TX_MSGS(TESLA_M3_Y_TX_MSGS, ret);
  }

  if (tesla_turn_signals) {
    SET_RX_CHECKS(tesla_model3_y_turn_signal_rx_checks, ret);
  } else if (tesla_has_vehicle_bus) {
    SET_RX_CHECKS(tesla_model3_y_vehicle_bus_rx_checks, ret);
  } else {
    SET_RX_CHECKS(tesla_model3_y_rx_checks, ret);
  }
  return ret;
}

static const safety_hooks tesla_hooks = {
  .init = tesla_init,
  .rx = tesla_rx_hook,
  .tx = tesla_tx_hook,
  .fwd = tesla_fwd_hook,
  .get_counter = tesla_get_counter,
  .get_checksum = tesla_get_checksum,
  .compute_checksum = tesla_compute_checksum,
  .get_quality_flag_valid = tesla_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_TESLA_H
