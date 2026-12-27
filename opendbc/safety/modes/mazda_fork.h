#ifndef SAFETY_MODES_MAZDA_FORK_H
#define SAFETY_MODES_MAZDA_FORK_H

#include "opendbc/safety/modes/mazda_common.h"
#include "opendbc/safety/modes/mazda_angle.h"
#include "opendbc/safety/modes/mazda_fallback.h"

// What only this fork adds to the Mazda mode: the Auto Hold press (MAZDA_PARAM_SP_AUTO_HOLD), the camera-only TJA
// press-off (MAZDA_PARAM_SP_TJA_BUTTON), the Smart CAN Filter (MAZDA_PARAM_SP_CAN_FILTER), the tire pressure reads and
// the oil and transmission temperature reads, and the turn signal extension (MAZDA_PARAM_SP_TURN_SIGNAL).

// sunnypilot safety param: radar-teardown longitudinal through the Smart CAN Filter, an inline board between the radar
// and the car (opendbc/car/mazda/can_filter.py). No UDS takeover and no stand-in radar frames: the radar stays online
// and the board drops its CRZ_INFO/CRZ_CTRL toward the car. Only with MAZDA_PARAM_LONG.
#define MAZDA_PARAM_SP_CAN_FILTER 2U
// The board's control frame: magic, subcommand 0x2e (FILTER_CTRL)
#define MAZDA_CAN_FILTER_CTRL 0x2A0U

// sunnypilot safety param: Auto Hold may be pressed while the car reports it off (opendbc/car/mazda/auto_hold.py).
#define MAZDA_PARAM_SP_AUTO_HOLD 4U
// The Auto Hold button and parking brake switch, from the car.
#define MAZDA_AUTO_HOLD_BTN 0x203U
// The instrument cluster's UDS requests: only the tire pressure and temperature reads (mazda_tpms_tx).
#define MAZDA_CLUSTER_UDS 0x720U
// The engine and transmission computers' UDS requests: only one temperature read each (mazda_temps_tx).
#define MAZDA_ENGINE_UDS 0x7E0U
#define MAZDA_TRANS_UDS  0x7E1U
// The parking brake and Auto Hold status, from the car.
#define MAZDA_EPB           0x79U

// The camera-only TJA press-off: at least this far apart, at most MAZDA_CAM_PRESS_MAX in a burst,
// and the burst ends after MAZDA_CAM_PRESS_QUIET_US without one. Its burst state is in SafetyState.
#define MAZDA_CAM_PRESS_MIN_US 900000U
#define MAZDA_CAM_PRESS_MAX 4U
#define MAZDA_CAM_PRESS_QUIET_US 5000000U
// Frames allowed in one Auto Hold press, the quiet time before the next press, and how old the real button
// frame and the status may be.
#define MAZDA_AUTO_HOLD_MAX_FRAMES 12U
#define MAZDA_AUTO_HOLD_QUIET_US 2000000U
#define MAZDA_AUTO_HOLD_FRESH_US 50000U

// sunnypilot safety param: the driver's turn signal tap may be repeated while openpilot steers (opendbc/car/mazda/turn_signal.py).
#define MAZDA_PARAM_SP_TURN_SIGNAL 32U
// The turn signal stalk and hazard switch, from the car (10 Hz and on change), and its bits in byte 1.
#define MAZDA_TURN_SWITCH 0x91U
#define MAZDA_TURN_LEFT_MASK 0x20U
#define MAZDA_TURN_RIGHT_MASK 0x10U
#define MAZDA_TURN_HAZARD_MASK 0x04U
#define MAZDA_TURN_ALL_MASK (MAZDA_TURN_LEFT_MASK | MAZDA_TURN_RIGHT_MASK | MAZDA_TURN_HAZARD_MASK)
// How long after the driver's press it may be repeated, the longest press that is a tap and not a latched stalk, how old
// the real frame may be, and one tap's frames, length and the quiet time before the next.
#define MAZDA_TURN_LIMIT_US 8050000U
#define MAZDA_TURN_TAP_US 700000U
#define MAZDA_TURN_FRESH_US 150000U
#define MAZDA_TURN_MAX_FRAMES 12U
#define MAZDA_TURN_BURST_US 300000U
#define MAZDA_TURN_QUIET_US 1000000U

static bool mazda_cam_tja_press_msg_valid(const CANPacket_t *msg) {
  // Exact wheel TJA press over the idle pattern (route 00000097: 0009ffcc00000000): every other
  // button bit 0, its inversions 1, CTR the only free bits in byte 3.
  return (GET_LEN(msg) == 8U) && (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x09U) && (msg->data[2] == 0xffU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// openpilot's tire reads (0x720, main bus): exactly ReadDataByIdentifier 2A05 to 2A08 (pressure) and 2A0A to 2A0D
// (temperature), zero padded. It is the UDS service that only reads; no session, write, routine or reset request gets through, at any speed.
static bool mazda_tpms_tx(const CANPacket_t *msg) {
  const uint8_t did = msg->data[3];
  bool tire_did = ((did >= 0x05U) && (did <= 0x08U)) || ((did >= 0x0aU) && (did <= 0x0dU));
  return (msg->data[0] == 0x03U) && (msg->data[1] == 0x22U) && (msg->data[2] == 0x2aU) &&
         tire_did && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// openpilot's oil (0x7E0, 1310) and transmission (0x7E1, 1E1C) temperature reads, main bus: exactly these two
// ReadDataByIdentifier requests, zero padded. Nothing else gets through to the two computers, at any speed.
static bool mazda_temps_tx(const CANPacket_t *msg) {
  const bool engine = msg->addr == MAZDA_ENGINE_UDS;
  return (msg->data[0] == 0x03U) && (msg->data[1] == 0x22U) &&
         (msg->data[2] == (engine ? 0x13U : 0x1eU)) && (msg->data[3] == (engine ? 0x10U : 0x1cU)) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

static bool mazda_auto_hold_press_msg_valid(const CANPacket_t *msg) {
  // The car's last 0x203 with only the Auto Hold bit set (byte 3 bit 0), its counter one ahead and its
  // checksum to match. The parking brake switch bits (byte 6 bits 6-7) must be clear, so this can
  // never apply or release the parking brake, and the driver's own press is never extended.
  const uint8_t *last = safety.mazda_auto_hold_btn;
  bool valid = safety.mazda_auto_hold_btn_seen && (GET_LEN(msg) == 8U) &&
               ((last[3] & 0x1U) == 0U) && ((last[6] & 0xc0U) == 0U);
  for (int i = 0; i < 8; i++) {
    if ((i != 3) && (i != 4) && (i != 5)) {
      valid = valid && (msg->data[i] == last[i]);
    }
  }
  uint32_t last_ctr = (uint32_t)last[4] >> 4;
  uint32_t ctr = (last_ctr + 1U) & 0xfU;
  uint32_t chk = ((uint32_t)last[5] + last_ctr + 0xffU - ctr) & 0xffU;
  valid = valid && (msg->data[3] == (last[3] | 0x1U)) && (msg->data[4] == ((ctr << 4) | (last[4] & 0xfU))) && (msg->data[5] == chk);
  return valid;
}

// openpilot's Auto Hold press (0x203, main bus)
static bool mazda_auto_hold_tx(const CANPacket_t *msg) {
  bool tx = true;
  // The button toggles: only while the car reports Auto Hold off, so a press does not end a
  // reported hold, and in short presses with a quiet time between them.
  bool fresh = (safety_get_ts_elapsed(safety_ts, safety.mazda_auto_hold_btn_ts) < MAZDA_AUTO_HOLD_FRESH_US) &&
               (safety_get_ts_elapsed(safety_ts, safety.mazda_auto_hold_status_ts) < MAZDA_AUTO_HOLD_FRESH_US);
  if (safety_get_ts_elapsed(safety_ts, safety.mazda_auto_hold_tx_ts) >= MAZDA_AUTO_HOLD_QUIET_US) {
    safety.mazda_auto_hold_count = 0U;
  }
  if (safety_setup.mazda_auto_hold && safety.mazda_auto_hold_off && fresh && mazda_auto_hold_press_msg_valid(msg) &&
      (safety.mazda_auto_hold_count < MAZDA_AUTO_HOLD_MAX_FRAMES)) {
    safety.mazda_auto_hold_count += 1U;
    safety.mazda_auto_hold_tx_ts = safety_ts;
  } else {
    tx = false;
  }
  return tx;
}

// The driver's own taps (0x91, main bus). Only one made while openpilot steers may be repeated, and an opposite tap, the
// hazards, a latched stalk or openpilot no longer steering ends it until the next.
static void mazda_turn_signal_rx(const CANPacket_t *msg) {
  // past the limit it is over for good: the elapsed time wraps after 71 minutes
  if (!mazda_openpilot_controlling() ||
      (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_press_ts) >= MAZDA_TURN_LIMIT_US)) {
    safety.mazda_turn_side = 0U;
  }
  if (msg_matches(msg, MAZDA_TURN_SWITCH, MAZDA_MAIN) && (GET_LEN(msg) == 8U)) {
    const uint8_t now = msg->data[1] & MAZDA_TURN_ALL_MASK;
    // the first frame heard is no press: when it began is not known
    const uint8_t last = safety.mazda_turn_switch_seen ? (safety.mazda_turn_switch[1] & MAZDA_TURN_ALL_MASK) : now;
    if ((now == MAZDA_TURN_LEFT_MASK) || (now == MAZDA_TURN_RIGHT_MASK)) {
      if ((last & now) == 0U) {
        safety.mazda_turn_side = mazda_openpilot_controlling() ? now : 0U;
        safety.mazda_turn_press_ts = safety_ts;
      } else if ((now != safety.mazda_turn_side) ||
                 (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_press_ts) > MAZDA_TURN_TAP_US)) {
        safety.mazda_turn_side = 0U;
      } else {
      }
    } else if (now != 0U) {
      safety.mazda_turn_side = 0U;
    } else {
    }
    for (int i = 0; i < 8; i++) {
      safety.mazda_turn_switch[i] = msg->data[i];
    }
    safety.mazda_turn_switch_seen = true;
    safety.mazda_turn_switch_ts = safety_ts;
  }
}

// openpilot's repeat of the driver's tap: the stalk's last frame, itself with no switch on, with only the driver's side added.
// Its counter is free (several frames follow one real one), its checksum must match.
static bool mazda_turn_signal_msg_valid(const CANPacket_t *msg) {
  const uint8_t *last = safety.mazda_turn_switch;
  bool valid = (GET_LEN(msg) == 8U) && ((last[1] & MAZDA_TURN_ALL_MASK) == 0U);
  uint32_t sum = 0U;
  for (int i = 0; i < 8; i++) {
    sum += msg->data[i];
    if ((i != 1) && (i != 3) && (i != 4)) {
      valid = valid && (msg->data[i] == last[i]);
    }
  }
  return valid && (msg->data[1] == (last[1] | safety.mazda_turn_side)) && ((msg->data[3] & 0xf0U) == (last[3] & 0xf0U)) &&
         ((sum & 0xffU) == 0x45U);
}

static bool mazda_turn_signal_tx(const CANPacket_t *msg) {
  bool tx = true;
  if (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_tx_ts) >= MAZDA_TURN_QUIET_US) {
    safety.mazda_turn_count = 0U;
  }
  const bool in_burst = (safety.mazda_turn_count == 0U) ||
                        ((safety.mazda_turn_count < MAZDA_TURN_MAX_FRAMES) &&
                         (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_burst_ts) < MAZDA_TURN_BURST_US));
  const bool driver_tap = (safety.mazda_turn_side != 0U) && mazda_openpilot_controlling() &&
                          (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_press_ts) < MAZDA_TURN_LIMIT_US);
  const bool fresh = safety.mazda_turn_switch_seen &&
                     (safety_get_ts_elapsed(safety_ts, safety.mazda_turn_switch_ts) < MAZDA_TURN_FRESH_US);
  if (safety_setup.mazda_turn_signal && driver_tap && fresh && in_burst && mazda_turn_signal_msg_valid(msg)) {
    if (safety.mazda_turn_count == 0U) {
      safety.mazda_turn_burst_ts = safety_ts;
    }
    safety.mazda_turn_count += 1U;
    safety.mazda_turn_tx_ts = safety_ts;
  } else {
    tx = false;
  }
  return tx;
}

// openpilot's Smart CAN Filter control (0x2A0, main bus): FILTER_CTRL only, MODE/FILTER bits, reserved bytes zero. The
// board's bootloader, softloader, reset (0x1e) and feature-save (0x1f) subcommands never pass.
static bool mazda_can_filter_tx(const CANPacket_t *msg) {
  return safety_setup.mazda_can_filter && (GET_LEN(msg) == 8U) &&
         (msg->data[0] == 0xceU) && (msg->data[1] == 0xfaU) && (msg->data[2] == 0xadU) &&
         (msg->data[3] == 0xdeU) && (msg->data[4] == 0x2eU) && ((msg->data[5] & 0xfcU) == 0U) &&
         (msg->data[6] == 0U) && (msg->data[7] == 0U);
}

// openpilot's camera-only TJA press (CRZ_BTNS, camera bus)
static bool mazda_cam_press_tx(const CANPacket_t *msg) {
  bool tx = true;
  // Camera-only TJA press (mads update_camera_tja: press the camera's own TJA off): the exact
  // press, only while openpilot steers, paced and capped per burst.
  // It reaches the camera alone, never the body or the panda's own MADS button.
  // safety_ts: both safety copies decide on the same time
  uint32_t ts = safety_ts;
  uint32_t since = safety_get_ts_elapsed(ts, safety.mazda_cam_press_ts);
  if ((safety.mazda_cam_press_count > 0U) && (since >= MAZDA_CAM_PRESS_QUIET_US)) {
    safety.mazda_cam_press_count = 0U;
  }
  bool paced = (safety.mazda_cam_press_count == 0U) || (since >= MAZDA_CAM_PRESS_MIN_US);
  if (safety_setup.mazda_tja_button && mazda_cam_tja_press_msg_valid(msg) && mazda_openpilot_controlling() &&
      paced && (safety.mazda_cam_press_count < MAZDA_CAM_PRESS_MAX)) {
    safety.mazda_cam_press_count += 1U;
    safety.mazda_cam_press_ts = ts;
  } else {
    tx = false;
  }
  return tx;
}

// The Auto Hold button (0x203) and parking brake status (0x79) are no rx checks: a car without them still
// steers and cruises. They are read here, and a press needs both fresh (MAZDA_AUTO_HOLD_FRESH_US, mazda_auto_hold_tx).
static void mazda_rx_unchecked(const CANPacket_t *msg) {
  if (safety_setup.mazda_auto_hold && (GET_LEN(msg) == 8U)) {
    if (msg_matches(msg, MAZDA_AUTO_HOLD_BTN, MAZDA_MAIN)) {
      for (int i = 0; i < 8; i++) {
        safety.mazda_auto_hold_btn[i] = msg->data[i];
      }
      safety.mazda_auto_hold_btn_seen = true;
      safety.mazda_auto_hold_btn_ts = safety_ts;
    }
    if (msg_matches(msg, MAZDA_EPB, MAZDA_MAIN)) {
      safety.mazda_auto_hold_off = (msg->data[3] & 0xc0U) == 0U;
      safety.mazda_auto_hold_status_ts = safety_ts;
    }
  }
  if (safety_setup.mazda_turn_signal) {
    mazda_turn_signal_rx(msg);
  }
  mazda_fallback_rx_unchecked(msg);
  mazda_angle_rx_unchecked(msg);
}

#endif  // SAFETY_MODES_MAZDA_FORK_H
