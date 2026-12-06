#ifndef SAFETY_MODES_MAZDA_H
#define SAFETY_MODES_MAZDA_H

#include "opendbc/safety/declarations.h"

// CAN msgs we care about
#define MAZDA_LKAS          0x243U
#define MAZDA_LKAS_HUD      0x440U
#define MAZDA_CRZ_INFO      0x21bU
#define MAZDA_CRZ_CTRL      0x21cU
#define MAZDA_CRZ_BTNS      0x09dU
// Physical TJA button, DBC start bit 11 (byte 1, bit 3); trims without the button hold it low.
#define MAZDA_TJA_BUTTON_BIT 11U
// MRCC ON intent (MODE_Y), DBC start bit 13; the KE's OFF button sets only MODE_X.
#define MAZDA_MODE_Y_BIT 13U
// sunnypilot safety param: the TJA button is the MADS lateral switch
#define MAZDA_PARAM_SP_TJA_BUTTON 1U
// sunnypilot safety param: a Smart CAN Filter keeps the radar online under alpha long
#define MAZDA_PARAM_SP_CAN_FILTER 2U
// Auto Hold may be pressed while the car reports it off (opendbc/car/mazda/auto_hold.py).
#define MAZDA_PARAM_SP_AUTO_HOLD 4U
#define MAZDA_RADAR_STATIC  0x499U
#define MAZDA_RADAR_TRACK_1 0x361U
#define MAZDA_RADAR_TRACK_2 0x362U
#define MAZDA_RADAR_TRACK_3 0x363U
#define MAZDA_RADAR_TRACK_4 0x364U
#define MAZDA_RADAR_TRACK_5 0x365U
#define MAZDA_RADAR_TRACK_6 0x366U
#define MAZDA_RADAR_UDS     0x764U
#define MAZDA_STEER_TORQUE  0x240U
#define MAZDA_ENGINE_DATA   0x202U
#define MAZDA_PEDALS        0x165U
// Smart CAN Filter control: magic, subcommand 0x2e (FILTER_CTRL)
#define MAZDA_CAN_FILTER_CTRL 0x2A0U
// The Auto Hold button and parking brake switch, from the car.
#define MAZDA_AUTO_HOLD_BTN 0x203U
// The parking brake and Auto Hold status, from the car.
#define MAZDA_EPB           0x79U

// CAN bus numbers
#define MAZDA_MAIN 0
#define MAZDA_CAM  2

#define MAZDA_PARAM_LONGITUDINAL 1U
// The measured gen1 EPS envelope; the interface sets it on every Mazda it admits.
#define MAZDA_PARAM_EPS_HW 2U

// Keep SET/RES intent fresh until PEDALS reports engagement.
#define MAZDA_ENGAGE_BTN_WINDOW 10U
// Both PEDALS cruise bits low for this many samples is a main-off: values'
// MAIN_OFF_DEBOUNCE_SAMPLES, which carstate counts the same way.
#define MAZDA_MAIN_OFF_DEBOUNCE 10U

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

static bool mazda_mrcc_off_msg_valid(const CANPacket_t *msg) {
  // Exact active-low MRCC master tap. CTR occupies the variable bits in byte 3;
  // all other buttons and payload bits remain pinned. The TX whitelist pins the length.
  return (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x81U) && (msg->data[2] == 0xfeU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

static bool mazda_cam_tja_press_msg_valid(const CANPacket_t *msg) {
  // Exact wheel TJA press over the idle pattern (route 00000097: 0009ffcc00000000): every other
  // button bit 0, its inversions 1, CTR the only free bits in byte 3.
  return (GET_LEN(msg) == 8U) && (msg->data[0] == 0x00U) &&
         (msg->data[1] == 0x09U) && (msg->data[2] == 0xffU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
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

// Replaced-radar frames must be one of the stock captures (mazdacan.py): every byte pinned, and on
// the tracks only the counter nibble in byte 7 free. The 0x499 static frame has one capture per
// radar generation; the controller picks the dialect.
typedef struct {
  unsigned int addr;
  uint8_t data[8];
  uint8_t last_byte_mask;
} MazdaRadarCapture;

static bool mazda_radar_capture_msg_valid(const CANPacket_t *msg) {
  static const MazdaRadarCapture MAZDA_RADAR_CAPTURES[] = {
    {MAZDA_RADAR_STATIC,  {0x00U, 0x08U, 0xe0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // 2022 family
    {MAZDA_RADAR_STATIC,  {0x00U, 0x98U, 0x40U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U}, 0xffU},  // G46L
    {MAZDA_RADAR_TRACK_1, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_2, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc7U, 0x8cU, 0x80U}, 0xf0U},
    {MAZDA_RADAR_TRACK_3, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_4, {0xffU, 0xf7U, 0xfeU, 0xfeU, 0x1fU, 0xc0U, 0x00U, 0x00U}, 0xf0U},
    {MAZDA_RADAR_TRACK_5, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
    {MAZDA_RADAR_TRACK_6, {0xffU, 0xf7U, 0xfeU, 0x7fU, 0xfbU, 0xffU, 0x3fU, 0xc0U}, 0xf0U},
  };

  bool valid = false;

  for (unsigned int i = 0U; i < (sizeof(MAZDA_RADAR_CAPTURES) / sizeof(MazdaRadarCapture)); i++) {
    const MazdaRadarCapture *capture = &MAZDA_RADAR_CAPTURES[i];
    if (capture->addr == msg->addr) {
      bool match = (msg->data[7] & capture->last_byte_mask) == capture->data[7];
      for (int j = 0; j < 7; j++) {
        match = match && (msg->data[j] == capture->data[j]);
      }
      valid = valid || match;
    }
  }

  return valid;
}

// track msgs coming from OP so that we know what CAM msgs to drop and what to forward
static void mazda_rx_hook(const CANPacket_t *msg) {
  // Both reach this hook only with MAZDA_PARAM_SP_AUTO_HOLD.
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

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    // sample speed: scale by 0.01 to get kph
    uint32_t speed = GET_BYTES_BE(msg, 2, 2);
    safety.vehicle_moving = speed > 10U;  // moving when speed > 0.1 kph
  }

  if (msg_matches(msg, MAZDA_STEER_TORQUE, MAZDA_MAIN)) {
    int torque_driver_new = (int)msg->data[0] - 127;
    // update array of samples
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (!safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
    bool cruise_engaged = GET_BIT(msg, 3U);
    pcm_cruise_check(cruise_engaged);
    // With the TJA button owning lateral, MRCC no longer drives the MADS main edge: its
    // falling edge would exit the panda's lateral while the software's MADS stays on.
    if (!safety_setup.mazda_tja_button) {
      safety.acc_main_on = GET_BIT(msg, 17U);
    }
  }

  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // TJA-declared cars keep their own lateral switch. Otherwise ON rearms lateral in standby,
    // since a main that stayed on through boot can expire before selfdrived is ready.
    const bool tja_button = GET_BIT(msg, MAZDA_TJA_BUTTON_BIT);
    const bool mode_y_button = safety.acc_main_on && GET_BIT(msg, MAZDA_MODE_Y_BIT);
    bool lateral_button = safety_setup.mazda_tja_button ? tja_button : mode_y_button;
    safety.mads_button_press = lateral_button ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN) && safety_setup.mazda_longitudinal) {
    // A physical cancel press always exits controls: CAN_OFF (bit 0), or the wheel's CANCEL (bit 1) with its
    // inverse (bit 18) cleared.
    const bool wheel_cancel = GET_BIT(msg, 1U) && !GET_BIT(msg, 18U);
    if (GET_BIT(msg, 0U) || wheel_cancel) {
      exit_controls();
    }
    // Record SET/RES intent for the engagement qualifier below.
    if (GET_BIT(msg, 2U) || GET_BIT(msg, 4U) || GET_BIT(msg, 5U)) {
      safety.mazda_engage_btn_frames = MAZDA_ENGAGE_BTN_WINDOW;
    } else if (safety.mazda_engage_btn_frames > 0U) {
      safety.mazda_engage_btn_frames -= 1U;
    } else {
    }
  }

  if (msg_matches(msg, MAZDA_ENGINE_DATA, MAZDA_MAIN)) {
    safety.gas_pressed = (msg->data[4] | (msg->data[5] & 0xF0U)) != 0U;
  }

  if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
    safety.brake_pressed = GET_BIT(msg, 4U);
    // The live MRCC arm from the body's own PEDALS bits, the sample mrcc_armed_raw reads, so the
    // MRCC-off exception opens on the frame the controller first sends (CRZ_CTRL lags it).
    safety.mazda_acc_armed = GET_BIT(msg, 2U) || GET_BIT(msg, 3U);
    if (safety_setup.mazda_longitudinal) {
      // Derive cruise state from PEDALS after radar teardown.
      bool cruise_engaged = GET_BIT(msg, 3U);
      bool brake_free = !safety.brake_pressed && !safety.brake_pressed_prev;

      // Main mirrors carstate's cruise_available sample for sample: a main that falls on one side
      // only steers MADS into rejected frames (docs/zoompilot/mazda-longitudinal.md).
      if (safety_setup.mazda_tja_button) {
        // the button is the lateral switch; MRCC is cruise only
      } else if (safety.mazda_acc_armed) {
        // The radar takeover gates cruise (controls_allowed below), never main.
        safety.acc_main_on = true;
        safety.mazda_main_off_samples = 0U;
      } else {
        if (safety.mazda_main_off_samples < MAZDA_MAIN_OFF_DEBOUNCE) {
          safety.mazda_main_off_samples += 1U;
        }
        if (safety.mazda_main_off_samples >= MAZDA_MAIN_OFF_DEBOUNCE) {
          safety.acc_main_on = false;
        }
      }

      if (safety.mazda_acc_armed || safety.cruise_engaged_prev || brake_free) {
        // Require recent SET/RES intent on the engaged edge; ACC_ACTIVE alone may acknowledge
        // synthetic traffic rather than a driver request.
        if (cruise_engaged && !safety.cruise_engaged_prev && (safety.mazda_engage_btn_frames > 0U)) {
          enter_controls();
        }
        if (!cruise_engaged) {
          exit_controls();
        }
        safety.cruise_engaged_prev = cruise_engaged;
      }
    }
  }
}

static bool mazda_is_lka_addr(int addr) {
  return (((unsigned int)addr == MAZDA_LKAS) || ((unsigned int)addr == MAZDA_LKAS_HUD));
}

// The camera owns the LKAS addresses whenever openpilot is not steering. Lateral is its own
// axis under MADS (controls_allowed_lateral); with MADS off it follows cruise. Cruise alone must
// not claim them, or it silences the camera's own TJA/CTS while the dash shows nothing.
static bool mazda_openpilot_controlling(void) {
  return safety.controls_allowed_lateral || (safety.controls_allowed && !safety.m_mads_state.system_enabled);
}

// The EPS maps the request to torque through a table with two bends: past 660 counts a request
// count moves the delivered torque a fifth to a quarter as far, up to 1320. How many of the counts
// between two requests lie in that zone, on either side of zero.
#define MAZDA_EPS_KNEE 660
#define MAZDA_EPS_PLATEAU 1320
static int mazda_flat_span(int a, int b) {
  int lo = safety_min_int(a, b);
  int hi = safety_max_int(a, b);
  int pos = safety_min_int(hi, MAZDA_EPS_PLATEAU) - safety_max_int(lo, MAZDA_EPS_KNEE);
  int neg = safety_min_int(hi, -MAZDA_EPS_KNEE) - safety_max_int(lo, -MAZDA_EPS_PLATEAU);
  return safety_max_int(pos, 0) + safety_max_int(neg, 0);
}

static bool mazda_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits MAZDA_STEERING_LIMITS = {
    .max_torque = 800,
    .max_rate_up = 10,
    .max_rate_down = 25,
    .max_rt_delta = 300,
    .driver_torque_multiplier = 1,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // The 2022 EPS's envelope, which MAZDA_PARAM_EPS_HW selects over the one above. max_torque is
  // where the EPS's own map stops giving more torque (its plateau below 40 km/h; it limits itself
  // to 622 counts from 50 km/h). The rate is about the EPS's 933 counts/s slew at 100 Hz, with
  // max_rate_down equal to the controller retreat rate so driver-limit winddown frames remain
  // valid. A count inside the map's flat zone weighs 2/7 of one outside it, in both rates and in
  // the real-time delta: 35 a frame there delivers what 10 a frame does below the knee.
  // CarControllerParams.request_delta is the controller's copy.
  int eps_hw_torque = 0;
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    eps_hw_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);
  }
  const int eps_hw_rate = (70 + (5 * mazda_flat_span(safety.desired_torque_last, eps_hw_torque))) / 7;
  const TorqueSteeringLimits MAZDA_EPS_HW_STEERING_LIMITS = {
    .max_torque = MAZDA_EPS_PLATEAU,
    .max_rate_up = eps_hw_rate,
    .max_rate_down = eps_hw_rate,
    .max_rt_delta = (2240 + (5 * mazda_flat_span(safety.rt_torque_last, eps_hw_torque))) / 7,
    .driver_torque_multiplier = 15,
    .driver_torque_allowance = 15,
    .type = TorqueDriverLimited,
  };

  // CRZ_INFO.ACCEL_CMD uses 1/1024 m/s2 raw units after removing the offset: 2.0 and -3.5 m/s2.
  const LongitudinalLimits MAZDA_LONG_LIMITS = {
    .max_accel = 2048,
    .min_accel = -3584,
    .inactive_accel = 0,
  };

  bool tx = true;
  // Check if msg is sent on the main BUS
  // steer cmd checks
  if (msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN)) {
    int desired_torque = from_offset(GET_BYTES_BE(msg, 0, 2) & 0xFFFU, 2048);

    const TorqueSteeringLimits *limits = &MAZDA_STEERING_LIMITS;
    if (safety_setup.mazda_eps_hw) {
      limits = &MAZDA_EPS_HW_STEERING_LIMITS;
    }
    if (steer_torque_cmd_checks(desired_torque, true, *limits)) {
      tx = false;
    }
  }

  // Run after steering checks, which reset rate-limit state while disengaged.
  if ((msg_matches(msg, MAZDA_LKAS, MAZDA_MAIN) || msg_matches(msg, MAZDA_LKAS_HUD, MAZDA_MAIN)) && !mazda_openpilot_controlling()) {
    tx = false;
  }

  // longitudinal replaces the radar's frames on both sides of the harness: MAZDA_LONG_TX_MSGS
  // admits them on the main and the camera bus only, and the same checks apply on both
  if (safety_setup.mazda_longitudinal && (msg->addr == MAZDA_CRZ_INFO)) {
    // Allow byte-exact stock standby patterns with the raw 8190 command sentinel. Byte 5 bit 0 is the
    // radar's echo of the dash frame's white TJA=2, outside the factory checksum (Sept-Oct captures).
    bool stock_standby = (msg->data[0] == 0x01U) && (msg->data[1] == 0xffU) &&
                         (msg->data[2] == 0xe3U) && (msg->data[3] == 0xffU) &&
                         ((msg->data[4] & 0xfbU) == 0xc0U) &&
                         ((msg->data[5] & 0x7eU) == 0x00U) &&
                         ((msg->data[6] & 0xf0U) == 0x00U) &&
                         (msg->data[7] == ((0xffU - ((msg->data[0] + msg->data[1] + msg->data[2] + msg->data[3] +
                                                     msg->data[4] + (msg->data[5] & 0xfeU) + msg->data[6]) & 0xffU)) & 0xffU));

    // Assemble the 13-bit ACCEL_CMD unsigned for MISRA 10.1, then remove its 4096 offset.
    uint32_t accel_raw = (((uint32_t)msg->data[2] & 0x3U) << 11) | ((uint32_t)msg->data[3] << 3) | ((uint32_t)msg->data[4] >> 5);
    int desired_accel = (int)accel_raw - 4096;
    if (!stock_standby && longitudinal_accel_checks(desired_accel, MAZDA_LONG_LIMITS)) {
      tx = false;
    }

    // ACC_ACTIVE requires prior controls permission established from the physical SET edge.
    // So do the standstill bits sent only with it: STOPPING, STOPPING_2 and RESUME_UNLATCHING (a hold release).
    bool acc_active = GET_BIT(msg, 33U);
    bool standstill_bits = GET_BIT(msg, 42U) || GET_BIT(msg, 52U) || GET_BIT(msg, 54U);
    if (!safety.controls_allowed && (acc_active || standstill_bits)) {
      tx = false;
    }
  }

  if (safety_setup.mazda_longitudinal && (msg->addr == MAZDA_CRZ_CTRL)) {
    // CRZ_ACTIVE and ACC_ACTIVE_2, which is sent only with it
    bool cruise_active = GET_BIT(msg, 3U) || GET_BIT(msg, 52U);
    if (!safety.controls_allowed && cruise_active) {
      tx = false;
    }
  }

  bool radar_frame = (msg->addr == MAZDA_RADAR_STATIC) || ((msg->addr >= MAZDA_RADAR_TRACK_1) && (msg->addr <= MAZDA_RADAR_TRACK_6));
  if (safety_setup.mazda_longitudinal && radar_frame) {
    if (!mazda_radar_capture_msg_valid(msg)) {
      tx = false;
    }
  }

  if (safety_setup.mazda_longitudinal && msg_matches(msg, MAZDA_RADAR_UDS, MAZDA_MAIN)) {
    // Allow tester-present and default/programming session control only.
    bool tester_present = (msg->data[0] == 0x02U) && (msg->data[1] == 0x3eU) && (msg->data[2] == 0x80U);
    bool session_control = (msg->data[0] == 0x02U) && (msg->data[1] == 0x10U) &&
                           ((msg->data[2] == 0x01U) || (msg->data[2] == 0x02U));
    if (!tester_present && !session_control) {
      tx = false;
    }
  }

  if (msg_matches(msg, MAZDA_CAN_FILTER_CTRL, MAZDA_MAIN)) {
    // FILTER_CTRL only: MODE/FILTER bits, reserved bytes zero. The board's bootloader, softloader,
    // reset (0x1e) and feature-save (0x1f) subcommands never pass.
    bool filter_ctrl = (msg->data[0] == 0xceU) && (msg->data[1] == 0xfaU) && (msg->data[2] == 0xadU) &&
                       (msg->data[3] == 0xdeU) && (msg->data[4] == 0x2eU) && ((msg->data[5] & 0xfcU) == 0U) &&
                       (msg->data[6] == 0U) && (msg->data[7] == 0U);
    if (!filter_ctrl) {
      tx = false;
    }
  }

  if (msg_matches(msg, MAZDA_AUTO_HOLD_BTN, MAZDA_MAIN)) {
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
  }

  // cruise buttons check
  if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
    // Permit resume only while controlling and cancel only while not controlling.
    bool cancel_cmd = (msg->data[0] == 0x1U);
    const bool mrcc_off_candidate = !GET_BIT(msg, 16U) && GET_BIT(msg, 15U);
    const bool mrcc_off_cmd = safety_setup.mazda_tja_button && safety.mazda_acc_armed && mazda_mrcc_off_msg_valid(msg);
    if (!safety.controls_allowed && !cancel_cmd && !mrcc_off_cmd) {
      tx = false;
    }
    // An MRCC-off-shaped frame is either the exact narrow exception or invalid; it cannot
    // borrow the normal cancel authorization as a composite command.
    if (mrcc_off_candidate && !mrcc_off_cmd) {
      tx = false;
    }
    // The TJA button is never pressed on the car's side: it would toggle MADS through the
    // rx hook and arm MRCC in the body.
    if (GET_BIT(msg, MAZDA_TJA_BUTTON_BIT)) {
      tx = false;
    }
  }

  if ((msg->bus == (unsigned char)MAZDA_CAM) && (msg->addr == MAZDA_CRZ_BTNS)) {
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
  }

  return tx;
}

static bool mazda_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;

  if (bus_num == MAZDA_CAM) {
    if (mazda_is_lka_addr(addr)) {
      block_msg = mazda_openpilot_controlling();
    }
  }

  return block_msg;
}

static safety_config mazda_init(uint16_t param) {
  // CRZ_BTNS on the camera bus is the camera-only TJA press; no relay check, so the real wheel
  // stream, the driver's TJA press included, keeps forwarding to the camera.
  static const CanMsg MAZDA_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_AUTO_HOLD_BTN, 0, 8, .check_relay = false},
    {MAZDA_CRZ_BTNS, MAZDA_CAM, 8, .check_relay = false},
  };

// Replaced-radar addresses omit relay checks because the radar remains live during boot and
// hand-back. carstate enforces single ownership instead.
  static const CanMsg MAZDA_LONG_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_AUTO_HOLD_BTN, 0, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, 0, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, 0, 8, .check_relay = false},
    {MAZDA_RADAR_UDS, 0, 8, .check_relay = false},
    {MAZDA_CRZ_BTNS, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_STATIC, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_1, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_2, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_3, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_4, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_5, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_RADAR_TRACK_6, MAZDA_CAM, 8, .check_relay = false},
  };

// The Smart CAN Filter keeps the radar online: no UDS takeover and no synthetic radar frames, and
// its FILTER_CTRL is the one extra message.
  static const CanMsg MAZDA_LONG_FILTER_TX_MSGS[] = {
    {MAZDA_LKAS, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_CRZ_BTNS, 0, 8, .check_relay = false},
    {MAZDA_LKAS_HUD, 0, 8, .check_relay = true, .disable_static_blocking = true},
    {MAZDA_AUTO_HOLD_BTN, 0, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, 0, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, 0, 8, .check_relay = false},
    {MAZDA_CAN_FILTER_CTRL, 0, 8, .check_relay = false},
    {MAZDA_CRZ_BTNS, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_INFO, MAZDA_CAM, 8, .check_relay = false},
    {MAZDA_CRZ_CTRL, MAZDA_CAM, 8, .check_relay = false},
  };

  static const RxCheck mazda_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // CRZ_CTRL intentionally disappears after radar teardown.
  static const RxCheck mazda_long_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  // With the Auto Hold press declared, the button frame it continues and the status are checked too.
#define MAZDA_AUTO_HOLD_RX_CHECKS \
    {.msg = {{MAZDA_AUTO_HOLD_BTN, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{MAZDA_EPB,           0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

  static const RxCheck mazda_auto_hold_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_CTRL,     0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    MAZDA_AUTO_HOLD_RX_CHECKS
  };

  static const RxCheck mazda_long_auto_hold_rx_checks[] = {
    {.msg = {{MAZDA_CRZ_BTNS,     0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_STEER_TORQUE, 0, 8, 83U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_ENGINE_DATA,  0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{MAZDA_PEDALS,       0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    MAZDA_AUTO_HOLD_RX_CHECKS
  };

  safety_setup.mazda_longitudinal = GET_FLAG(param, MAZDA_PARAM_LONGITUDINAL);
  safety_setup.mazda_auto_hold = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_AUTO_HOLD);
  safety_setup.mazda_eps_hw = GET_FLAG(param, MAZDA_PARAM_EPS_HW);
  safety_setup.mazda_tja_button = GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_TJA_BUTTON);
  // Alpha long through the Smart CAN Filter instead of the radar's UDS takeover.
  bool can_filter = safety_setup.mazda_longitudinal && GET_FLAG(safety_setup.current_safety_param_sp, MAZDA_PARAM_SP_CAN_FILTER);

  safety_config ret;
  if (can_filter) {
    ret = BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_FILTER_TX_MSGS);
  } else if (safety_setup.mazda_longitudinal) {
    ret = BUILD_SAFETY_CFG(mazda_long_rx_checks, MAZDA_LONG_TX_MSGS);
  } else {
    ret = BUILD_SAFETY_CFG(mazda_rx_checks, MAZDA_TX_MSGS);
  }
  if (safety_setup.mazda_auto_hold) {
    if (safety_setup.mazda_longitudinal) {
      SET_RX_CHECKS(mazda_long_auto_hold_rx_checks, ret);
    } else {
      SET_RX_CHECKS(mazda_auto_hold_rx_checks, ret);
    }
  }
  return ret;
}

static const safety_hooks mazda_hooks = {
  .init = mazda_init,
  .rx = mazda_rx_hook,
  .tx = mazda_tx_hook,
  .fwd = mazda_fwd_hook,
};

#endif  // SAFETY_MODES_MAZDA_H
