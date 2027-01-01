#ifndef SAFETY_MODES_NISSAN_H
#define SAFETY_MODES_NISSAN_H

#include "opendbc/safety/declarations.h"

#define NISSAN_COMMON_RX_CHECKS                                                                                                                           \
  {.msg = {{0x185, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* STEER_TORQUE_SENSOR */  \
  {.msg = {{0x285, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x285, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, /* WHEEL_SPEEDS_REAR */             \
  {.msg = {{0x30f, 2, 3, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x30f, 1, 3, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }}}, /* CRUISE_STATE */                  \
  {.msg = {{0x15c, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x15c, 1, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x239, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* GAS_PEDAL */                            \
  {.msg = {{0x454, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x454, 1, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true},                                              \
           {0x1cc, 0, 4, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}}}, /* DOORS_LIGHTS / BRAKE */                \

#define NISSAN_PRO_PILOT_RX_CHECKS(alt_eps_bus)                                                                                                      \
  {.msg = {{0x1B6, alt_eps_bus, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \


// sunnypilot: Leaf IC ProPILOT Parking (PPP) interlock, experimental.
// While PPP steers, the camera's LKAS (0x169) is forwarded to the car and the host may not control.
// It is also forwarded whenever the host is blocked: the EPS latches a fault if nobody sends LKAS.
// After PPP, after a timeout and after an invalid camera LKAS frame, the host stays blocked until a
// cruise main OFF -> ON cycle. The state is in safety.nissan_ppp, so each copy updates it once per frame.
#define NISSAN_PPP_TIMEOUT_US 100000U  // camera LKAS is 100Hz

static bool nissan_ppp_fresh(void) {
  return safety.nissan_ppp.seen && (safety_get_ts_elapsed(safety_ts, safety.nissan_ppp.ts) <= NISSAN_PPP_TIMEOUT_US);
}

static void nissan_ppp_fault(void) {
  safety.nissan_ppp.rearm = true;
  safety.nissan_ppp.main_off_seen = false;
}

// reads the state only, so the forwarding hooks can use it
static bool nissan_ppp_blocking(void) {
  return safety_setup.nissan_ppp_interlock && (!nissan_ppp_fresh() || safety.nissan_ppp.active || safety.nissan_ppp.rearm);
}

// controls_blocked hook: like nissan_ppp_blocking, and a timeout is latched as a fault
static bool nissan_ppp_controls_blocked(void) {
  if (safety_setup.nissan_ppp_interlock && safety.nissan_ppp.seen && !nissan_ppp_fresh()) {
    nissan_ppp_fault();
  }
  return nissan_ppp_blocking();
}

static bool nissan_ppp_checksum_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (GET_LEN(msg) == 8U) {
    uint8_t crc = 0xFFU;  // mk_crc8_fun(0x11D, initCrc=0, xorOut=0xFF)
    for (int i = 0; i < 7; i++) {
      crc = crc8_update(crc, msg->data[i], 0x1DU);
    }
    valid = (uint8_t)(crc ^ 0xFFU) == msg->data[7];
  }
  return valid;
}

// frames since the last camera LKAS frame with a valid checksum, from the 4-bit rolling counter
static uint8_t nissan_ppp_counter_delta(const CANPacket_t *msg) {
  const uint8_t counter = msg->data[6] & 0xFU;
  return (uint8_t)(counter - safety.nissan_ppp.counter) & 0xFU;
}

static void nissan_ppp_rx(const CANPacket_t *msg) {
  (void)nissan_ppp_controls_blocked();  // latch a timeout before accepting a recovered frame
  if (msg_matches(msg, 0x169U, 2U)) {
    if (!nissan_ppp_checksum_valid(msg)) {
      safety.nissan_ppp.seen = false;
      nissan_ppp_fault();
    } else {
      // up to two missed frames, but no repeat or backwards jump: a valid checksum alone is no liveness
      const uint8_t delta = nissan_ppp_counter_delta(msg);
      const bool counter_ok = !safety.nissan_ppp.counter_seen || ((delta >= 1U) && (delta <= 3U));
      safety.nissan_ppp.counter = msg->data[6] & 0xFU;
      safety.nissan_ppp.counter_seen = true;
      if (!counter_ok) {
        safety.nissan_ppp.seen = false;
        nissan_ppp_fault();
      } else {
        safety.nissan_ppp.seen = true;
        safety.nissan_ppp.ts = safety_ts;
        safety.nissan_ppp.active = GET_BIT(msg, 53U);  // LKAS.PPP_ACTIVE_CANDIDATE
        if (safety.nissan_ppp.active) {
          nissan_ppp_fault();
        }
      }
    }
  }
  if (msg_matches(msg, 0x30FU, 2U)) {
    safety.nissan_ppp.cruise_on = GET_BIT(msg, 3U);
  }
  if (msg_matches(msg, 0x239U, 0U)) {
    const bool main_on = GET_BIT(msg, 17U);
    if (nissan_ppp_fresh() && !safety.nissan_ppp.active && !safety.nissan_ppp.cruise_on) {
      if (!main_on) {
        safety.nissan_ppp.main_off_seen = true;
      } else if (!safety.nissan_ppp.main_on && safety.nissan_ppp.main_off_seen) {
        safety.nissan_ppp.rearm = false;
        safety.nissan_ppp.main_off_seen = false;
      } else {
      }
    }
    safety.nissan_ppp.main_on = main_on;
  }
}

// the PPP TX messages opt out of static blocking: the camera's LKAS, the stock HUD and the driver's
// buttons are forwarded while the host is blocked, so exactly one of the host and the camera sends them
static bool nissan_fwd_hook(int bus_num, int addr) {
  bool block = false;
  if (safety_setup.nissan_ppp_interlock) {
    if (((bus_num == 2) && ((addr == 0x169) || (addr == 0x2B1) || (addr == 0x4CC))) || ((bus_num == 0) && (addr == 0x239))) {
      block = !nissan_ppp_blocking();
    } else {
    }
  }
  return block;
}

// never forward a corrupt or repeated camera LKAS frame, or a PPP frame on the previous frame's state:
// the firmware forwards a frame before safety_rx_hook processes it
static bool nissan_ppp_fwd_packet_blocked(const CANPacket_t *msg) {
  bool block = false;
  if (safety_setup.nissan_ppp_interlock && msg_matches(msg, 0x169U, 2U)) {
    block = true;
    if (nissan_ppp_checksum_valid(msg) && safety.nissan_ppp.counter_seen) {
      const uint8_t delta = nissan_ppp_counter_delta(msg);
      const bool ppp_unexpected = GET_BIT(msg, 53U) && !(nissan_ppp_fresh() && safety.nissan_ppp.active);
      block = (delta < 1U) || (delta > 3U) || ppp_unexpected;
    }
  }
  return block;
}

static const AngleSteeringLimits NISSAN_STEERING_LIMITS = {
  .max_angle = 60000,  // 600 deg, reasonable limit
  .angle_deg_to_can = 100.0f,
  .angle_rate_up_lookup = {
    {0.f, 5.f, 15.f},
    {5.f, .8f, .15f},
  },
  .angle_rate_down_lookup = {
    {0.f, 5.f, 15.f},
    {5.f, 3.5f, .4f},
  },
};

// Nissan's angle signal is inverted around 1310 degrees
static int nissan_flip_angle(uint32_t angle) {
  const float flipped = (1310.0f * NISSAN_STEERING_LIMITS.angle_deg_to_can) - (float)angle;
  return (int)flipped;
}

static void nissan_rx_hook(const CANPacket_t *msg) {
  if (safety_setup.nissan_ppp_interlock) {
    nissan_ppp_rx(msg);
  }

  // Altima: on camera bus, others: on pt bus
  if (msg_matches(msg, 0x185U, 0U)) {
    // Current steering angle
    // Factor is -0.01, offset is 1310. Flip to correct sign, but keep units in CAN scale
    int angle_meas_new = nissan_flip_angle(GET_BYTES_BE(msg, 2, 3) >> 6);

    // update array of samples
    update_sample(&safety.angle_meas, angle_meas_new);
  }

  if (msg_matches(msg, 0x285U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    // Get current speed and standstill
    uint32_t right_rear = GET_BYTES_BE(msg, 0, 2);
    uint32_t left_rear = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = (right_rear | left_rear) != 0U;
    uint32_t speed_sum = right_rear + left_rear;
    UPDATE_VEHICLE_SPEED((float)speed_sum / 2.0f * 0.005f * KPH_TO_MS);
  }

  // X-Trail 0x15c, Leaf 0x239
  if (msg_matches(msg, 0x15cU, safety_setup.nissan_alt_eps ? 1U : 0U) || msg_matches(msg, 0x239U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    if (msg->addr == 0x15cU) {
      safety.gas_pressed = (GET_BYTES_BE(msg, 5, 2) >> 6) > 3U;  // GAS_PEDAL
    } else {
      safety.gas_pressed = msg->data[0] > 3U;
    }
  }

  // X-trail 0x454, Leaf 0x239
  if (msg_matches(msg, 0x454U, safety_setup.nissan_alt_eps ? 1U : 0U) || msg_matches(msg, 0x239U, safety_setup.nissan_alt_eps ? 1U : 0U)) {
    if (msg->addr == 0x454U) {
      safety.brake_pressed = GET_BIT(msg, 23U);
    } else {
      safety.brake_pressed = GET_BIT(msg, 37U);
    }
  }

  // Handle cruise enabled
  if (msg_matches(msg, 0x30fU, safety_setup.nissan_alt_eps ? 1U : 2U)) {
    bool cruise_engaged = GET_BIT(msg, 3U);
    pcm_cruise_check(cruise_engaged);
  }

  if (msg_matches(msg, 0x239U, 0U)) {
    safety.acc_main_on = GET_BIT(msg, 17U);
  }

  if (msg_matches(msg, 0x1B6U, safety_setup.nissan_alt_eps ? 2U : 1U)) {
    safety.acc_main_on = GET_BIT(msg, 36U);
  }
}

static bool nissan_tx_hook(const CANPacket_t *msg) {
  bool tx = true;
  bool violation = false;

  // steer cmd checks
  if (msg->addr == 0x169U) {
    // Factor is -0.01, offset is 1310. Flip to correct sign, but keep units in CAN scale
    int desired_angle = nissan_flip_angle(GET_BYTES_BE(msg, 0, 3) >> 6);
    bool lka_active = GET_BIT(msg, 52U);

    if (steer_angle_cmd_checks(desired_angle, lka_active, NISSAN_STEERING_LIMITS)) {
      violation = true;
    }

    // Signal: LKAS.MAX_TORQUE
    // the EPS torque limit, at most the 1 Nm openpilot sends, which the driver can easily overpower
    const uint8_t NISSAN_MAX_LKAS_TORQUE = 100U;  // 0.01 Nm/LSB
    if (msg->data[4] > NISSAN_MAX_LKAS_TORQUE) {
      violation = true;
    }
  }

  if (violation) {
    tx = false;
  }

  return tx;
}

static safety_config nissan_init(uint16_t param) {
  static const CanMsg NISSAN_TX_MSGS_LEAF[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x239, 2, 8, .check_relay = true}    // CRUISE_THROTTLE (Leaf)
  };

  // sunnypilot: forwarding of these is decided by nissan_fwd_hook
  static const CanMsg NISSAN_TX_MSGS_LEAF_PPP[] = {
    {0x169, 0, 8, .check_relay = true, .disable_static_blocking = true},  // LKAS
    {0x2b1, 0, 8, .check_relay = true, .disable_static_blocking = true},  // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true, .disable_static_blocking = true},  // PROPILOT_HUD_INFO_MSG
    {0x239, 2, 8, .check_relay = true, .disable_static_blocking = true},  // CRUISE_THROTTLE (Leaf)
  };

  static const CanMsg NISSAN_TX_MSGS_XTRAIL[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x20b, 2, 6, .check_relay = true}    // CRUISE_THROTTLE (X-Trail)
  };

  static const CanMsg NISSAN_TX_MSGS_ALTIMA[] = {
    {0x169, 0, 8, .check_relay = true},   // LKAS
    {0x2b1, 0, 8, .check_relay = true},   // PROPILOT_HUD
    {0x4cc, 0, 8, .check_relay = true},   // PROPILOT_HUD_INFO_MSG
    {0x20b, 1, 6, .check_relay = false}   // CRUISE_THROTTLE (Altima)
  };

  // Signals duplicated below due to the fact that these messages can come in on either CAN bus, depending on car model.
  static const RxCheck nissan_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
    NISSAN_PRO_PILOT_RX_CHECKS(1)
  };

  static const RxCheck nissan_alt_eps_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
    NISSAN_PRO_PILOT_RX_CHECKS(2)
  };

  static const RxCheck nissan_leaf_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
  };

  static const RxCheck nissan_leaf_ppp_rx_checks[] = {
    NISSAN_COMMON_RX_CHECKS
    // camera LKAS, its checksum and counter are checked by nissan_ppp_rx
    {.msg = {{0x169, 2, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // EPS Location. false = V-CAN, true = C-CAN
  const uint16_t NISSAN_PARAM_ALT_EPS_BUS = 1;

  const uint16_t NISSAN_PARAM_SP_LEAF = 1;
  const uint16_t NISSAN_PARAM_SP_PPP_INTERLOCK = 2;

  safety_setup.nissan_alt_eps = GET_FLAG(param, NISSAN_PARAM_ALT_EPS_BUS);
  const bool nissan_leaf = GET_FLAG(safety_setup.current_safety_param_sp, NISSAN_PARAM_SP_LEAF);
  // safety.nissan_ppp was reset with the rest of the state by set_safety_hooks
  safety_setup.nissan_ppp_interlock = nissan_leaf && !safety_setup.nissan_alt_eps &&
                                      GET_FLAG(safety_setup.current_safety_param_sp, NISSAN_PARAM_SP_PPP_INTERLOCK);

  safety_config ret;
  if (safety_setup.nissan_ppp_interlock) {
    SET_TX_MSGS(NISSAN_TX_MSGS_LEAF_PPP, ret);
    SET_RX_CHECKS(nissan_leaf_ppp_rx_checks, ret);
  } else if (nissan_leaf) {
    SET_TX_MSGS(NISSAN_TX_MSGS_LEAF, ret);
    SET_RX_CHECKS(nissan_leaf_rx_checks, ret);
  } else if (safety_setup.nissan_alt_eps) {
    SET_TX_MSGS(NISSAN_TX_MSGS_ALTIMA, ret);
    SET_RX_CHECKS(nissan_alt_eps_rx_checks, ret);
  } else {
    SET_TX_MSGS(NISSAN_TX_MSGS_XTRAIL, ret);
    SET_RX_CHECKS(nissan_rx_checks, ret);
  }

  return ret;
}

static const safety_hooks nissan_hooks = {
  .init = nissan_init,
  .rx = nissan_rx_hook,
  .tx = nissan_tx_hook,
  .fwd = nissan_fwd_hook,
  .controls_blocked = nissan_ppp_controls_blocked,
  .fwd_packet_blocked = nissan_ppp_fwd_packet_blocked,
};

#endif  // SAFETY_MODES_NISSAN_H
