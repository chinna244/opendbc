#ifndef SAFETY_MODES_MAZDA_FALLBACK_H
#define SAFETY_MODES_MAZDA_FALLBACK_H

#include "opendbc/safety/modes/mazda_common.h"
#include "opendbc/safety/modes/mazda_teardown.h"
#include "opendbc/safety/modes/mazda_race.h"

// fork: the radar race's fallback (MAZDA_PARAM_SP_RADAR_FALLBACK, opendbc/car/mazda/radar_fallback.py). When the live radar
// reports a fault of its own while openpilot drives, openpilot may silence it over UDS and stand in for it, as the radar
// teardown does (mazda_teardown.h), until the radar is heard again. The rule everything here keeps: the race slot and the
// stand-in frames never run together. The race runs until the radar has acknowledged the programming session, the stand-in
// frames go out only from then on, and the first radar frame after that puts the race back.
//
// It also holds the one exception to "only the driver's SET or RES starts cruise": for MAZDA_FB_RESTART_US after a fault that
// took cruise away from openpilot, with nothing touched since, openpilot may press main and SET itself.
//
// Behind the Smart CAN Filter (mazda_filter_fallback, opendbc/car/mazda/filter_fallback.py) the same exception and the same session
// requests follow a board that dropped out while openpilot drove: its status without mode or filtering, no status for
// MAZDA_FILTER_STALE_US, or one of the radar's cruise frames on the car's side. The cruise frames are refused
// from the first of the radar's own until the board or the radar goes quiet again; the radar's other frames wait for a lost board.
#define MAZDA_PARAM_SP_RADAR_FALLBACK 8U

#define MAZDA_RADAR_UDS_RESP 0x76cU
// CRZ_CTRL byte 0 bit 4: the radar's own fault. Up in the 4 FSC cancels and the 2 refusals after them, and nowhere else in
// 341 segments (routes 00000043 and 0000004f).
#define MAZDA_CRZ_CTRL_FAULT_BIT 4U
#define MAZDA_FB_REQUEST_US 1000000U  // the radar is asked to go silent this long after its fault
#define MAZDA_FB_ANSWER_US 1000000U   // and answers within this
#define MAZDA_FB_RESTART_US 2000000U  // cruise is brought back this long after the fault
#define MAZDA_FB_STRAY_US 100000U     // a radar frame already on its way when it acknowledged (up to 11 ms seen)
#define MAZDA_FILTER_STATE 0x2a8U
#define MAZDA_FILTER_STATE_BITS 0x60U  // FILTERING and MODE
#define MAZDA_FILTER_STALE_US 400000U  // sent at 5 Hz; openpilot waits 0.5 s
// The radar's own checks sit last in the race's rx checks, so they go by shortening the list (mazda_init).
#define MAZDA_RACE_RADAR_CHECKS 2

static bool mazda_radar_replaced(void) {
  return safety_setup.mazda_longitudinal || safety.mazda_radar_off;
}

static bool mazda_fb_since_fault(uint32_t limit_us) {
  return safety.mazda_fb_fault && (safety_get_ts_elapsed(safety_ts, safety.mazda_fb_fault_ts) < limit_us);
}

static bool mazda_fb_may_restart(void) {
  return safety.mazda_radar_off && mazda_fb_since_fault(MAZDA_FB_RESTART_US) && !safety.mazda_fb_ended && !safety.mazda_fb_touched &&
         !safety.brake_pressed && !safety.gas_pressed;
}

static bool mazda_has_fallback(void) {
  return safety_setup.mazda_radar_fallback || safety_setup.mazda_filter_fallback;
}

static void mazda_fb_begin(void) {
  safety.mazda_fb_fault = true;
  safety.mazda_fb_fault_ts = safety_ts;
  // a press this recent, the driver's or openpilot's cancel, may be what ended cruise
  safety.mazda_fb_ended = safety.mazda_cruise_off_btn_seen &&
                          (safety_get_ts_elapsed(safety_ts, safety.mazda_cruise_off_btn_ts) < MAZDA_QUIT_HOLD_BTN_US);
  safety.mazda_fb_touched = safety.gas_pressed;
  safety.mazda_fb_main_count = 0U;
  safety.mazda_fb_set_count = 0U;
}

// A lost board shows in more than one way: the later ones only move the windows on, what the driver did since the first stands.
static void mazda_filter_lost(void) {
  if (safety.controls_allowed) {
    if (mazda_fb_since_fault(MAZDA_FB_RESTART_US)) {
      safety.mazda_fb_fault_ts = safety_ts;
    } else {
      mazda_fb_begin();
    }
  }
  safety.mazda_filter_owned = false;
}

static void mazda_fb_radar_off(void) {
  safety.mazda_radar_off = true;
  safety.mazda_radar_off_ts = safety_ts;
  safety.mazda_fb_requested = false;
  safety.mazda_quit_hold = false;
  safety.mazda_quit_hold_ending = false;
  safety_setup.current_safety_config.rx_checks_len = safety_setup.mazda_race_rx_checks_len - MAZDA_RACE_RADAR_CHECKS;
  // cruise is PEDALS' from here. CRZ_CTRL still showed it for 0.3 s after the PCM had left it.
  safety.cruise_engaged_prev = safety.mazda_pcm_acc_active;
  safety.mazda_engage_btn_frames = 0U;
  safety.mazda_main_off_samples = 0U;
  if (!safety.mazda_pcm_acc_active) {
    exit_controls();
  }
}

static void mazda_fb_radar_back(void) {
  const int len = safety_setup.mazda_race_rx_checks_len;
  safety.mazda_radar_off = false;
  safety.mazda_fb_fault = false;
  safety.mazda_fb_fault_seen = false;
  safety.mazda_radar_acc_active = false;
  safety.cruise_engaged_prev = true;  // a cruise the radar comes back with is nobody's press: it has to be seen off first
  for (int i = len - MAZDA_RACE_RADAR_CHECKS; i < len; i++) {
    safety.rx_status[i].last_timestamp = safety_ts;
    safety.rx_status[i].wrong_counters = 0;
  }
  safety_setup.current_safety_config.rx_checks_len = len;
  exit_controls();
}

// Runs before mazda_rx_hook's own cruise handling, so a fault is judged on the controls it arrived under.
static void mazda_fallback_rx(const CANPacket_t *msg) {
  if (mazda_has_fallback()) {
    // over with its windows, so that none opens again as the timer wraps
    safety.mazda_fb_fault = mazda_fb_since_fault(MAZDA_FB_RESTART_US);
    safety.mazda_fb_requested = safety.mazda_fb_requested && (safety_get_ts_elapsed(safety_ts, safety.mazda_fb_request_ts) < MAZDA_FB_ANSWER_US);
    if (safety_setup.mazda_filter_fallback) {
      if (safety.mazda_filter_owned && (safety_get_ts_elapsed(safety_ts, safety.mazda_filter_status_ts) >= MAZDA_FILTER_STALE_US)) {
        mazda_filter_lost();
      }
      if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
        mazda_quit_hold_button(msg);
      }
      if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN)) {
        safety.mazda_pcm_acc_active = GET_BIT(msg, 3U);
      }
    } else if (msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) {
      const bool fault = GET_BIT(msg, MAZDA_CRZ_CTRL_FAULT_BIT);
      if (fault && !safety.mazda_fb_fault_seen && safety.controls_allowed) {
        mazda_fb_begin();
      }
      safety.mazda_fb_fault_seen = fault;
    } else {
      // no fault to read
    }
    if (msg_matches(msg, MAZDA_CRZ_BTNS, MAZDA_MAIN)) {
      // CAN_OFF, CANCEL, MODE_Y, MODE_X and main (mazda_quit_hold_button) end it; any other button means the driver has it
      if (((msg->data[0] & 0x03U) != 0U) || ((msg->data[1] & 0xE0U) != 0U)) {
        safety.mazda_fb_ended = true;
      }
      // and the distance buttons, and TJA, whose press arms main by itself
      if (((msg->data[0] & 0xF4U) != 0U) || GET_BIT(msg, 11U)) {
        safety.mazda_fb_touched = true;
      }
    }
    if (msg_matches(msg, MAZDA_PEDALS, MAZDA_MAIN) && GET_BIT(msg, 4U)) {
      safety.mazda_fb_ended = true;
    }
    if (safety.gas_pressed) {
      safety.mazda_fb_touched = true;
    }
  }
}

// The frames that are no rx check: the radar's answer to the session request, and its own frames while it is replaced.
static void mazda_fallback_rx_unchecked(const CANPacket_t *msg) {
  if (safety_setup.mazda_filter_fallback) {
    if (msg_matches(msg, MAZDA_FILTER_STATE, MAZDA_MAIN) && (GET_LEN(msg) == 8U)) {
      if ((msg->data[7] & MAZDA_FILTER_STATE_BITS) == MAZDA_FILTER_STATE_BITS) {
        safety.mazda_filter_owned = true;
        safety.mazda_filter_quiet = true;
      } else if (safety.mazda_filter_owned) {
        mazda_filter_lost();
      } else {
        // not filtering, as before
      }
      safety.mazda_filter_status_ts = safety_ts;
    }
    const bool stray = safety.mazda_radar_off && (safety_get_ts_elapsed(safety_ts, safety.mazda_radar_off_ts) < MAZDA_FB_STRAY_US);
    if ((msg_matches(msg, MAZDA_CRZ_INFO, MAZDA_MAIN) || msg_matches(msg, MAZDA_CRZ_CTRL, MAZDA_MAIN)) && !stray) {
      if (safety.mazda_filter_quiet) {
        mazda_filter_lost();
      }
      safety.mazda_filter_quiet = false;
      safety.mazda_radar_off = false;
    }
  }
  if (mazda_has_fallback()) {
    if (msg_matches(msg, MAZDA_RADAR_UDS_RESP, MAZDA_MAIN) && safety.mazda_fb_requested && (GET_LEN(msg) == 8U)) {
      const bool acked = (msg->data[0] == 0x06U) && (msg->data[1] == 0x50U) && (msg->data[2] == 0x02U);
      if (acked && (safety_get_ts_elapsed(safety_ts, safety.mazda_fb_request_ts) < MAZDA_FB_ANSWER_US)) {
        if (safety_setup.mazda_filter_fallback) {
          safety.mazda_radar_off = true;
          safety.mazda_radar_off_ts = safety_ts;
          safety.mazda_fb_requested = false;
          safety.mazda_filter_quiet = true;
        } else {
          mazda_fb_radar_off();
        }
      }
    }
    if (safety_setup.mazda_radar_fallback && safety.mazda_radar_off && msg_matches(msg, MAZDA_CRZ_INFO, MAZDA_MAIN) &&
        (safety_get_ts_elapsed(safety_ts, safety.mazda_radar_off_ts) >= MAZDA_FB_STRAY_US)) {
      mazda_fb_radar_back();
    }
  }
}

// openpilot's session requests under the race: programming only for a fault that came while it drove and that the driver has
// not answered, tester present only for a radar held silent, the default session (the radar back) at any time after a request.
static bool mazda_fallback_uds_tx(const CANPacket_t *msg) {
  const bool zeros = (msg->data[3] == 0U) && (msg->data[4] == 0U) && (msg->data[5] == 0U) && (msg->data[6] == 0U) && (msg->data[7] == 0U);
  const bool asked = safety.mazda_radar_off || safety.mazda_fb_requested;
  bool tx = false;
  if (!mazda_has_fallback() || (msg->data[0] != 0x02U) || !zeros) {
    tx = false;
  } else if ((msg->data[1] == 0x3eU) && (msg->data[2] == 0x80U)) {
    tx = asked;
  } else if ((msg->data[1] == 0x10U) && (msg->data[2] == 0x01U)) {
    tx = asked;
  } else if ((msg->data[1] == 0x10U) && (msg->data[2] == 0x02U)) {
    // a filter board that filters again is no reason any more
    tx = !safety.mazda_radar_off && !safety.mazda_filter_owned && !safety.mazda_fb_ended && !safety.brake_pressed && mazda_fb_since_fault(MAZDA_FB_REQUEST_US);
    if (tx) {
      safety.mazda_fb_requested = true;
      safety.mazda_fb_request_ts = safety_ts;
    }
  } else {
    // nothing else
  }
  return tx;
}

// The stand-in frames (both buses), the tracks and the static frame among them: only for a silenced radar.
static bool mazda_fallback_radar_frame(const CANPacket_t *msg) {
  return (msg->addr == MAZDA_RADAR_STATIC) || ((msg->addr >= MAZDA_RADAR_TRACK_1) && (msg->addr <= MAZDA_RADAR_TRACK_6));
}

static bool mazda_fallback_stand_in(const CANPacket_t *msg) {
  const bool radar_frame = mazda_fallback_radar_frame(msg);
  const bool camera_copy = (msg->bus == (unsigned char)MAZDA_CAM) && ((msg->addr == MAZDA_CRZ_INFO) || (msg->addr == MAZDA_CRZ_CTRL));
  return radar_frame || camera_copy;
}

// The wheel's SET+ over its idle pattern (mazdacan.create_button_cmd), CTR the only free bits.
static bool mazda_set_press_msg_valid(const CANPacket_t *msg) {
  return (msg->data[0] == 0x10U) && (msg->data[1] == 0x01U) && (msg->data[2] == 0xdfU) &&
         ((msg->data[3] & 0xc3U) == 0xc0U) && (msg->data[4] == 0x00U) &&
         (msg->data[5] == 0x00U) && (msg->data[6] == 0x00U) && (msg->data[7] == 0x00U);
}

// openpilot's own press to bring cruise back. Main is a toggle: only while PEDALS reads it off. SET only with main on and the
// PCM out of cruise; it stands in for the driver's press in mazda_teardown_rx.
#define MAZDA_FB_PRESS_MAX 20U
static bool mazda_fallback_press_tx(const CANPacket_t *msg, bool main_press) {
  bool tx = false;
  if (!mazda_fb_may_restart()) {
    tx = false;
  } else if (main_press && !safety.mazda_acc_armed && (safety.mazda_fb_main_count < MAZDA_FB_PRESS_MAX)) {
    safety.mazda_fb_main_count += 1U;
    tx = true;
  } else if (!main_press && mazda_set_press_msg_valid(msg) && safety.mazda_acc_armed && !safety.mazda_pcm_acc_active &&
             (safety.mazda_fb_set_count < MAZDA_FB_PRESS_MAX)) {
    safety.mazda_fb_set_count += 1U;
    safety.mazda_engage_btn_frames = MAZDA_ENGAGE_BTN_WINDOW;
    tx = true;
  } else {
    // neither
  }
  return tx;
}

#endif  // SAFETY_MODES_MAZDA_FALLBACK_H
