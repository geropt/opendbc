#pragma once

#include "opendbc/safety/declarations.h"

#define FCA_GIORGIO_ABS_1           0xEE
#define FCA_GIORGIO_ABS_3           0xFA
#define FCA_GIORGIO_EPS_2           0x106
#define FCA_GIORGIO_EPS_3           0x122
#define FCA_GIORGIO_LKA_COMMAND     0x1F6
#define FCA_GIORGIO_LKA_HUD_1       0x4AE
#define FCA_GIORGIO_LKA_HUD_2       0x547
#define FCA_GIORGIO_ACC_1           0x5A2

static uint8_t fca_giorgio_crc8_lut_j1850[256];  // Static lookup table for CRC8 SAE J1850
static bool fca_giorgio_no_eps_3 = false;

static safety_config fca_giorgio_init(uint16_t param) {
  // Some cars in this family do not carry EPS_3 or ACC_1 on the bus reachable at the camera
  // connector. Confirmed on a 2025 Jeep Compass MP: neither address appears on any bus over
  // 28 minutes of full-rate CAN. Those cars take driver torque from EPS_2 instead.
  const uint32_t FCA_GIORGIO_PARAM_NO_EPS_3 = 1U;
  fca_giorgio_no_eps_3 = GET_FLAG(param, FCA_GIORGIO_PARAM_NO_EPS_3);

  // TODO: need to find a button message for cancel spam
  static const CanMsg FCA_GIORGIO_TX_MSGS[] = {{FCA_GIORGIO_LKA_COMMAND, 0, 8, .check_relay = true}, {FCA_GIORGIO_LKA_HUD_1, 0, 8, .check_relay = true}, {FCA_GIORGIO_LKA_HUD_2, 0, 8, .check_relay = true}};

  // TODO: need to find a message for driver gas
  // TODO: re-check counter/checksum for ABS_3
  // TODO: reenable checksums/counters once checksums are bruteforced
  static RxCheck fca_giorgio_rx_checks[] = {
    {.msg = {{FCA_GIORGIO_ACC_1, 0, 8, 12U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FCA_GIORGIO_ABS_1, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FCA_GIORGIO_ABS_3, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FCA_GIORGIO_EPS_3, 0, 4, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // Cars without EPS_3 and ACC_1: watch EPS_2 for driver torque instead. Without ACC_1 there
  // is no cruise state, so controls_allowed can never be set and nothing can be actuated.
  static RxCheck fca_giorgio_no_eps_3_rx_checks[] = {
    {.msg = {{FCA_GIORGIO_ABS_1, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FCA_GIORGIO_ABS_3, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FCA_GIORGIO_EPS_2, 0, 7, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  gen_crc_lookup_table_8(0x2F, fca_giorgio_crc8_lut_j1850);
  return fca_giorgio_no_eps_3 ? BUILD_SAFETY_CFG(fca_giorgio_no_eps_3_rx_checks, FCA_GIORGIO_TX_MSGS)
                              : BUILD_SAFETY_CFG(fca_giorgio_rx_checks, FCA_GIORGIO_TX_MSGS);
}

static uint32_t fca_giorgio_get_checksum(const CANPacket_t *msg) {
  int checksum_byte = GET_LEN(msg) - 1U;
  return (uint8_t)msg->data[checksum_byte];
}

static uint8_t fca_giorgio_get_counter(const CANPacket_t *msg) {
  int counter_byte = GET_LEN(msg) - 2U;
  return (uint8_t)msg->data[counter_byte] & 0xFU;
}

static uint32_t fca_giorgio_compute_crc(const CANPacket_t *msg) {
  int len = GET_LEN(msg);

  // CRC is in the last byte, poly is same as SAE J1850 but uses a different init value and output XOR
  uint8_t crc = 0U;
  uint8_t final_xor = 0U;

  for (int i = 0; i < (len - 1); i++) {
    crc ^= (uint8_t)msg->data[i];
    crc = fca_giorgio_crc8_lut_j1850[crc];
  }

  // TODO: bruteforce final XORs for Panda relevant messages
  if (msg->addr == 0xFF) {
    final_xor = 0xFFU;
  } else {
    final_xor = 0x0;
  }

  return (uint8_t)(crc ^ final_xor);
}

static void fca_giorgio_rx_hook(const CANPacket_t *msg) {
  if (msg->bus == 0U) {
    // Update in-motion state by sampling wheel speeds
    if (msg->addr == FCA_GIORGIO_ABS_1) {
      // Thanks, FCA, for these 13 bit signals. Makes perfect sense. Great work.
      // Signals: ABS_3.WHEEL_SPEED_[FL,FR,RL,RR]
      int wheel_speed_fl = (msg->data[1] >> 3) | (msg->data[0] << 5);
      int wheel_speed_fr = (msg->data[3] >> 6) | (msg->data[2] << 2) | ((msg->data[1] & 0x7U) << 10);
      int wheel_speed_rl = (msg->data[4] >> 1) | ((msg->data[3] & 0x3FU) << 7);
      int wheel_speed_rr = (msg->data[6] >> 4) | (msg->data[5] << 4) | ((msg->data[4] & 0x1U) << 12);
      vehicle_moving = (wheel_speed_fl + wheel_speed_fr + wheel_speed_rl + wheel_speed_rr) > 0;
    }

    // Update driver input torque samples
    // Signal: EPS_3.EPS_TORQUE
    if (!fca_giorgio_no_eps_3 && (msg->addr == FCA_GIORGIO_EPS_3)) {
      int torque_driver_new = ((msg->data[1] >> 4) | (msg->data[0] << 4)) - 2048U;
      update_sample(&torque_driver, torque_driver_new);
    }

    // Signal: EPS_2.DRIVER_TORQUE, 23|11@0+ (1,-1024)
    // Extraction verified against 6002 frames from a 2025 Jeep Compass MP: zero mismatches
    // versus the DBC parser. This is the actual driver torque; EPS_3.EPS_TORQUE above is the
    // motor's output torque, so the pre-existing path is measuring a different quantity.
    if (fca_giorgio_no_eps_3 && (msg->addr == FCA_GIORGIO_EPS_2)) {
      int torque_driver_new = (int)(((uint32_t)msg->data[2] << 3) | ((uint32_t)msg->data[3] >> 5)) - 1024;
      update_sample(&torque_driver, torque_driver_new);
    }

    if (msg->addr == FCA_GIORGIO_ACC_1) {
      // When using stock ACC, enter controls on rising edge of stock ACC engage, exit on disengage
      // Always exit controls on main switch off
      // Signal: ACC_1.CRUISE_STATUS
      int acc_status = (msg->data[2] & 0x60U) >> 5;
      bool cruise_engaged = (acc_status == 2) || (acc_status == 3);
      acc_main_on = cruise_engaged || (acc_status == 1);

      pcm_cruise_check(cruise_engaged);

      if (!acc_main_on) {
        controls_allowed = false;
      }
    }

    // TODO: find cruise button message

    // TODO: find a driver gas message

    // Signal: ABS_3.BRAKE_PEDAL_SWITCH
    if (msg->addr == FCA_GIORGIO_ABS_3) {
      brake_pressed = GET_BIT(msg, 3U);
    }
  }
}

static bool fca_giorgio_tx_hook(const CANPacket_t *msg) {
  // lateral limits
  const TorqueSteeringLimits FCA_GIORGIO_STEERING_LIMITS = {
    .max_torque = 300,
    .max_rt_delta = 150,
    .max_rate_up = 4,
    .max_rate_down = 4,
    .driver_torque_allowance = 80,
    .driver_torque_multiplier = 3,
    // The controller uses apply_driver_steer_torque_limits with STEER_DRIVER_ALLOWANCE 80 and
    // STEER_DRIVER_MULTIPLIER 3, and these limits already carry the matching driver fields, so
    // the motor-limited type was inconsistent with both. Motor-limited would also need
    // max_torque_error, which was never set here.
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // Safety check for HCA_01 Heading Control Assist torque
  // Signal: LKA_COMMAND.
  // Signal: HCA_01.HCA_01_LM_OffSign (direction)
  if (msg->addr == FCA_GIORGIO_LKA_COMMAND) {
    // Signal: LKA_COMMAND.LKA_TORQUE, 7|11@0+ (1,-1024): all of byte 0 plus the top 3 bits of
    // byte 1. The shift was 8 rather than 3, so a commanded 0 was read as 31744. Verified
    // against CANPacker over the full signal range: the old form was wrong for every value
    // except -1024, which packs to all zeros.
    int desired_torque = (int)(((uint32_t)msg->data[0] << 3) | ((uint32_t)msg->data[1] >> 5)) - 1024;
    bool steer_req = GET_BIT(msg, 11U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, FCA_GIORGIO_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // TODO: sanity check cancel spam, once a button message is found


  return tx;
}

const safety_hooks fca_giorgio_hooks = {
  .init = fca_giorgio_init,
  .rx = fca_giorgio_rx_hook,
  .tx = fca_giorgio_tx_hook,
  .get_counter = fca_giorgio_get_counter,
  .get_checksum = fca_giorgio_get_checksum,
  .compute_checksum = fca_giorgio_compute_crc,
};
