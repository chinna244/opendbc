"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The hands-on-wheel frame on the car's own dash: the rules are DashSteerWarning's docstring, the
frame the cluster draws is mazdacan.create_alert_command's.
"""

import pytest

from opendbc.car.mazda.carcontroller import DASH_STEER_WARNING_QUIET_FRAMES, HUD_ALERT_FRAMES
from opendbc.car.mazda.tests.conftest import CAM_LANEINFO, VisualAlert, frames, hands_code, step

WARNING = (0b111, 1, 1)  # the text code; the OEM icon code (0b101, 0, 0) needs the green wheel
IDLE = (0, 0, 0)
ALERT = dict(visual_alert=VisualAlert.steerRequired)

OFF = dict(enabled=False, long_active=False, lat_active=False)
CRUISE = dict(enabled=True, long_active=False, lat_active=True)
MADS_ONLY = dict(enabled=False, long_active=False, lat_active=True)


def drive(cc, cs, cycles, **kwargs) -> list[tuple[int, int, int]]:
  """The hands code of every dash frame sent."""
  hud = []
  for _ in range(cycles):
    _, out = step(cc, cs, **kwargs)
    hud.extend(hands_code(d) for d in frames(out, CAM_LANEINFO))
  return hud


def settle(cc, cs, **mode):
  """Run past the post-engage quiet window with no alert up."""
  drive(cc, cs, DASH_STEER_WARNING_QUIET_FRAMES + 1, **mode)


def warning_up(cc, cs, **mode):
  settle(cc, cs, **mode)
  assert drive(cc, cs, HUD_ALERT_FRAMES, **ALERT, **mode) == [WARNING]


@pytest.mark.parametrize("mode, extra, expected", [
  (CRUISE, ALERT, WARNING),
  (MADS_ONLY, ALERT, WARNING),
  (CRUISE, {}, IDLE),
  (CRUISE, dict(ALERT, lkas_allowed_speed=False), IDLE),
  (OFF, ALERT, IDLE),
], ids=["cruise", "mads_only", "no_alert", "below_speed_floor", "not_steering"])
def test_mirror(stock_cc, stock_cs, mode, extra, expected):
  settle(stock_cc, stock_cs, **mode)
  # exactly the two cadence slots in 2 * HUD_ALERT_FRAMES cycles, nothing off-cadence
  assert drive(stock_cc, stock_cs, 2 * HUD_ALERT_FRAMES, **extra, **mode) == [expected, expected]


class TestQuietWindow:
  def test_alert_at_engagement_waits_out_the_window(self, stock_cc, stock_cs):
    drive(stock_cc, stock_cs, 1, **OFF)
    quiet = drive(stock_cc, stock_cs, DASH_STEER_WARNING_QUIET_FRAMES, **ALERT, **MADS_ONLY)
    after = drive(stock_cc, stock_cs, HUD_ALERT_FRAMES, **ALERT, **MADS_ONLY)
    assert quiet and all(code == IDLE for code in quiet)
    assert after == [WARNING]

  def test_cruise_engaging_under_mads_reopens_the_window(self, stock_cc, stock_cs):
    settle(stock_cc, stock_cs, **MADS_ONLY)
    hud = drive(stock_cc, stock_cs, DASH_STEER_WARNING_QUIET_FRAMES, **ALERT, **CRUISE)
    assert hud and all(code == IDLE for code in hud)


class TestWithdraw:
  def test_brake_press_withdraws_immediately(self, stock_cc, stock_cs):
    warning_up(stock_cc, stock_cs, **CRUISE)
    # the next frame is off-cadence; the withdraw does not wait for the slot
    assert drive(stock_cc, stock_cs, 1, brake_pressed=True, **ALERT, **CRUISE) == [IDLE]

  def test_cruise_cancel_withdraws_and_holds_until_the_alert_clears(self, stock_cc, stock_cs):
    warning_up(stock_cc, stock_cs, **CRUISE)
    hud = drive(stock_cc, stock_cs, 2 * HUD_ALERT_FRAMES, **ALERT, **MADS_ONLY)
    assert hud and all(code == IDLE for code in hud)
    # the alert clears; a fresh one shows again in the steady state
    drive(stock_cc, stock_cs, 1, **MADS_ONLY)
    assert drive(stock_cc, stock_cs, HUD_ALERT_FRAMES, **ALERT, **MADS_ONLY) == [WARNING]

  def test_lateral_dropping_withdraws(self, stock_cc, stock_cs):
    warning_up(stock_cc, stock_cs, **MADS_ONLY)
    assert drive(stock_cc, stock_cs, 1, **ALERT, **OFF) == [IDLE]

  def test_no_transition_no_extra_frames(self, stock_cc, stock_cs):
    warning_up(stock_cc, stock_cs, **CRUISE)
    assert drive(stock_cc, stock_cs, HUD_ALERT_FRAMES - 1, **ALERT, **CRUISE) == []


def test_alpha_long_crz_ctrl_hands_code_rides_tja_3(cc, cs):
  """Under alpha long with openpilot on both cruise and wheel, the hands code in CRZ_CTRL rides TJA 3, the OEM
  radar's frame for it (route 0000003c: 0a018b4030001b00); the wheel is green (TJA 4) before and after."""
  from opendbc.car.mazda.tests.conftest import CRZ_CTRL
  both = dict(enabled=True, long_active=True, lat_active=True, mads_active=True, cruise_engaged=True, available=True,
              v_ego=20.)

  radar = []

  def crz(cycles, **kw):
    out = []
    for _ in range(cycles):
      _, sends = step(cc, cs, **both, **kw)
      out += [d for d in frames(sends, CRZ_CTRL, 0)]
      radar.extend(frames(sends, CRZ_CTRL, 2))
    return out

  crz(DASH_STEER_WARNING_QUIET_FRAMES + HUD_ALERT_FRAMES + 1)
  before = crz(4)
  assert before and all((d[4] >> 4) & 7 == 4 and d[6] & 0x0b == 0 for d in before)
  during = crz(2 * HUD_ALERT_FRAMES, **ALERT)
  warned = [d for d in during if d[6] & 0x0b]
  assert all(d[7] & 0x0f == 0 for d in during), "the text code's HANDS_ON_STEER_WARN 9 leaked into icon mode"
  assert warned and all((d[4] >> 4) & 7 == 3 and d[6] & 0x0b == 0x0b for d in warned)
  assert all((d[4] >> 4) & 7 == 4 for d in during if not d[6] & 0x0b)
  after = crz(HUD_ALERT_FRAMES + 2)
  assert all(d[6] & 0x0b == 0 for d in after[1:]) and (after[-1][4] >> 4) & 7 == 4
  assert radar and all((d[4] >> 4) & 7 == 0 for d in radar)


@pytest.mark.parametrize("cruise", [False, True], ids=["mads_only", "cruise_and_wheel"])
def test_alpha_long_text_without_green_icon_with_it(cc, cs, cruise):
  """MADS steering with openpilot cruise not engaged: the "Please hold steering wheel" text code in both frames
  (0x440 level 7 + both warn bits, CRZ_CTRL 1/9). With openpilot on cruise and wheel (green): the OEM icon code."""
  from opendbc.car.mazda.tests.conftest import CRZ_CTRL
  mode = dict(enabled=cruise, long_active=cruise, lat_active=True, mads_active=True, cruise_engaged=cruise,
              available=True, v_ego=20.)
  for _ in range(DASH_STEER_WARNING_QUIET_FRAMES + HUD_ALERT_FRAMES + 1):
    step(cc, cs, **mode)
  hud, crz = [], []
  for _ in range(2 * HUD_ALERT_FRAMES):
    _, out = step(cc, cs, **mode, **ALERT)
    hud += [(hands_code(d), d[6] & 0x01) for d in frames(out, CAM_LANEINFO)]
    crz += frames(out, CRZ_CTRL, 0)
  warned = [d for d in crz if d[6] & 0x01]
  assert hud and warned
  if cruise:
    assert set(hud) == {((0b101, 0, 0), 1)}
    assert all(d[6] & 0x0b == 0x0b and d[7] & 0x0f == 0 and (d[4] >> 4) & 7 == 3 for d in warned)
  else:
    assert set(hud) == {(WARNING, 0)}
    assert all(d[6] & 0x0b == 0x01 and d[7] & 0x0f == 0x09 and (d[4] >> 4) & 7 == 2 for d in warned)


@pytest.mark.parametrize("drop", ["lat", "cancel"])
def test_alpha_long_icon_warning_never_turns_into_text_on_the_way_out(cc, cs, drop):
  """Green drops with the icon warning up: no CRZ_CTRL frame on either bus ever carries the text code (WARN 9), and
  bus 2 never carries TJA 3 or the icon bits."""
  from opendbc.car.mazda.tests.conftest import CRZ_CTRL
  both = dict(enabled=True, long_active=True, lat_active=True, mads_active=True, cruise_engaged=True, available=True,
              v_ego=20.)
  for _ in range(DASH_STEER_WARNING_QUIET_FRAMES + HUD_ALERT_FRAMES + 1):
    step(cc, cs, **both)
  crz0, crz2 = [], []
  for _ in range(2 * HUD_ALERT_FRAMES):
    _, out = step(cc, cs, **both, **ALERT)
    crz0 += frames(out, CRZ_CTRL, 0)
    crz2 += frames(out, CRZ_CTRL, 2)
  assert any(d[6] & 0x0b == 0x0b for d in crz0), "icon warning never went out"
  off = dict(both, lat_active=False) if drop == "lat" else dict(both, enabled=False, long_active=False, cruise_engaged=False)
  for _ in range(HUD_ALERT_FRAMES):
    _, out = step(cc, cs, **off, **ALERT)
    crz0 += frames(out, CRZ_CTRL, 0)
    crz2 += frames(out, CRZ_CTRL, 2)
  assert all(d[7] & 0x0f == 0 for d in crz0 + crz2), "text code appeared around the icon warning"
  assert all((d[4] >> 4) & 7 == 0 and d[6] & 0x0a == 0 for d in crz2)
