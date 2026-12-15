"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The MADS white wheel: with lateral active on a TJA-declared car and cruise completely
off, the TJA=2 state is XORed into the camera's own allowlisted idle frame. Under test:
an undeclared car is byte-identical to the base behavior, every fail-closed deny holds,
and an unsafe state already on the bus is withdrawn immediately, outside the 2 Hz cadence.
"""

import pytest

from opendbc.car.mazda import mazdacan
from opendbc.sunnypilot.car.mazda.mads import MADS_HUD_SAFE_BASE_PAYLOADS, MADS_HUD_WHITE_TJA_XOR, \
  MADS_WHITE_HUD_LAUNCH_FRAMES, MADS_WHITE_HUD_OFF_CONFIRM_FRAMES, apply_mads_white_hud, white_hud_allowlist_base
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

from opendbc.car.mazda.tests.conftest import (CAM_LANEINFO, CRZ_CTRL, SendButtonState, VisualAlert, car_control,
                                               car_control_sp, car_controller, mazda_car_state, packer, set_car_state, step)

BASE = bytes.fromhex("4201000000001040")  # the canonical OFF-family idle base
CADENCE = 50                              # the normal 2 Hz alert slot


def hud_frames(sends) -> list[bytes]:
  return [d for a, d, b in sends if a == CAM_LANEINFO and b == 0]


def is_white(dat: bytes) -> bool:
  """An allowlisted idle base with exactly the white TJA bit XORed in."""
  return bytes(a ^ b for a, b in zip(dat, MADS_HUD_WHITE_TJA_XOR, strict=True)) in MADS_HUD_SAFE_BASE_PAYLOADS


def test_white_hud_allowlist_maps_tja_states_to_their_idle_base():
  # a frame that already carries a TJA/transition state maps back to its idle base
  assert white_hud_allowlist_base(bytes.fromhex("4201000020001040")) == BASE
  # the counter-nibble twins are separately audited entries, not normalized away
  assert white_hud_allowlist_base(bytes.fromhex("4201000000001060")) == bytes.fromhex("4201000000001060")


def test_apply_mads_white_hud_only_touches_an_allowlisted_base():
  assert apply_mads_white_hud(BASE, BASE, True) == bytes.fromhex("4201000020001040")
  assert apply_mads_white_hud(b"\xff" * 8, b"\xff" * 8, True) == b"\xff" * 8
  assert apply_mads_white_hud(BASE, BASE, False) == BASE


def tja_controller(alpha_long=True):
  cc = car_controller(alpha_long=alpha_long)
  cc.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
  cs = mazda_car_state(cc.CP, cc.CP_SP)
  return cc, cs


def drive(cc, cs, cycles, **kwargs):
  hud, sends = [], []
  for _ in range(cycles):
    _, out = step(cc, cs, **kwargs)
    hud.extend((cc.frame - 1, d) for d in hud_frames(out))
    sends.extend(out)
  return hud, sends


class TestShipsDark:
  def test_undeclared_car_is_byte_identical_and_on_cadence(self):
    cc, cs = tja_controller()
    cc.CP_SP.flags &= ~MazdaFlagsSP.TJA_BUTTON
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, mads_active=True, cam_laneinfo_raw=BASE,
                   cam_laneinfo_live=True, available=False, mrcc_armed_raw=False)
    assert hud, "the alert cadence itself must not change"
    assert all(frame % CADENCE == 0 for frame, _ in hud)
    assert not any(is_white(d) for _, d in hud)
    expected = mazdacan.create_alert_command(packer(), cs.cam_laneinfo, False, False)[1]
    assert all(d == expected for _, d in hud)


class TestWhiteWheelGate:
  def kwargs(self, **over):
    # moving and not steering: the MADS-only white wheel, apart from the standstill pause
    kw = dict(mads_active=True, cam_laneinfo_raw=BASE, cam_laneinfo_live=True,
              available=False, mrcc_armed_raw=False, v_ego=5.)
    kw.update(over)
    return kw

  def test_white_wheel_displays_on_the_allowlisted_base(self):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.kwargs())
    whites = [d for _, d in hud if is_white(d)]
    assert whites, "the white wheel must display once confirmed"
    assert all(d == bytes.fromhex("4201000020001040") for d in whites)
    assert cc.mads_white_hud_on_bus

  def test_confirmation_delay_before_display(self):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, CADENCE, **self.kwargs())
    # the frame-0 slot is inside the 0.5 s confirmation window: base frame, no white
    assert hud and not any(is_white(d) for _, d in hud)

  @pytest.mark.parametrize("deny,over", [
    ("MADS off", dict(mads_active=False)),
    ("cruise armed", dict(mrcc_armed_raw=True)),
    ("cruise available", dict(available=True)),
    ("stock ECU hand-back", dict(handback=True)),
    ("stale camera frame", dict(cam_laneinfo_live=False)),
    ("unknown camera payload", dict(cam_laneinfo_raw=b"\xff" * 8)),
    ("no camera payload", dict(cam_laneinfo_raw=None)),
    ("wheel button held", dict(tja_button=1)),
    ("MRCC button held", dict(mrcc_button=1)),
    ("ICBM set button", dict(send_button=SendButtonState.increase)),
    ("wheel cancel held", dict(cancel_button=1)),
    ("RES held", dict(resume_button=1)),
    ("visual alert", dict(visual_alert=VisualAlert.steerRequired)),
  ])
  def test_every_deny_blocks_the_white_state(self, deny, over):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.kwargs(**over))
    assert not any(is_white(d) for _, d in hud), deny

  def test_stock_ecu_handback_blocks_the_white_state(self):
    cc, cs = tja_controller(alpha_long=False)
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.kwargs(handback=True))
    assert not any(is_white(d) for _, d in hud)

  def test_unsafe_state_is_withdrawn_immediately(self):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.kwargs())
    assert cc.mads_white_hud_on_bus

    # cruise arms mid-display: the white bit leaves the bus on the very next cycle,
    # not at the next 2 Hz slot
    withdrawn, _ = drive(cc, cs, 3, **self.kwargs(mrcc_armed_raw=True))
    frames_out = [f for f, d in withdrawn]
    assert frames_out, "the withdraw frame must go out at once"
    assert all(f % CADENCE != 0 for f in frames_out)
    assert all(not is_white(d) for _, d in withdrawn)
    assert not cc.mads_white_hud_on_bus




class TestRaceWhiteWheel:
  """Under the radar race the live radar sends its own CRZ_CTRL and sets the white bit in it from our TJA=2 frame
  (route 00000023 t=217-229), so openpilot steering with cruise armed or engaged carries TJA=2 on CAM_LANEINFO, and the
  panda's copy carries the bit exactly then (routes 00000029/0000002a flickered from a copy-only bit). The radar was seen
  doing so with its cruise off; with it engaged is unproven on the car."""
  KW = dict(mads_active=True, lat_active=True, cam_laneinfo_raw=BASE, cam_laneinfo_live=True, mrcc_armed_raw=True)

  @pytest.mark.parametrize("engaged", [False, True])
  def test_white_with_cruise_armed_or_engaged(self, engaged):
    cc, cs = tja_controller()
    assert cc.radar_race
    hud, sends = drive(cc, cs, 2 * CADENCE + 5, **self.KW, available=True, cruise_engaged=engaged, long_active=engaged)
    assert any(is_white(d) for _, d in hud) and cc.mads_white_hud_on_bus
    reqs = [d for a, d, b in sends if a == CRZ_CTRL and b == 0]
    assert reqs and bool(reqs[-1][4] & 0x20)

  @pytest.mark.parametrize("deny,over", [
    ("MADS off", dict(mads_active=False)),
    ("not steering", dict(lat_active=False, v_ego=5.)),
    ("not steering, crawling", dict(lat_active=False, v_ego=0.4)),
    ("stopped, MADS off", dict(lat_active=False, mads_active=False)),
    ("stopped, steer fault", dict(lat_active=False, steer_fault=True)),
    ("stopped, permanent steer fault", dict(lat_active=False, steer_fault_permanent=True)),
    ("CAN invalid", dict(can_valid=False)),
    ("stock ECU hand-back", dict(handback=True)),
    ("visual alert", dict(visual_alert=VisualAlert.steerRequired)),
    ("wheel button held", dict(tja_button=1)),
    ("MRCC button held", dict(mrcc_button=1)),
    ("openpilot cancel", dict(cancel=True)),
    ("openpilot cancel on the bus", dict(cancel_button=1, can_off_button=1)),
    ("stale camera frame", dict(cam_laneinfo_live=False)),
    ("unknown camera payload", dict(cam_laneinfo_raw=b"\xff" * 8)),
    ("no camera payload", dict(cam_laneinfo_raw=None)),
  ])
  def test_denies_hold(self, deny, over):
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, **over}
    hud, sends = drive(cc, cs, 2 * CADENCE + 5, **kw)
    assert not any(is_white(d) for _, d in hud), deny
    assert not any(d[4] & 0x20 for a, d, b in sends if a == CRZ_CTRL), deny

  @pytest.mark.parametrize("engaged", [True, False])
  @pytest.mark.parametrize("stop", [dict(v_ego=0.), dict(v_ego=0.29), dict(v_ego=1., standstill=True)])
  def test_kept_through_the_standstill_pause(self, stop, engaged):
    # controlsd drops latActive at a stop while MADS stays active: the wheel stays white, before and through the stop
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": engaged, "cruise_enabled": engaged, "long_active": engaged}
    drive(cc, cs, 2 * CADENCE + 5, **kw, v_ego=5.)
    assert cc.mads_white_hud_on_bus
    hud, _ = drive(cc, cs, 2 * CADENCE, **{**kw, "lat_active": False}, **stop)
    assert cc.mads_white_hud_on_bus and all(is_white(d) for _, d in hud)

  @pytest.mark.parametrize("engaged", [True, False])
  def test_kept_through_the_launch(self, engaged):
    # card hands over the latActive controlsd computed on the stopped carState: the first frames past 0.3 m/s still
    # read latActive False, and the wheel must not drop there
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": engaged, "cruise_enabled": engaged, "long_active": engaged}
    drive(cc, cs, 2 * CADENCE + 5, **{**kw, "lat_active": False}, v_ego=0.)
    assert cc.mads_white_hud_on_bus
    hud, _ = drive(cc, cs, 3, **{**kw, "lat_active": False}, v_ego=0.5)
    assert cc.mads_white_hud_on_bus and all(is_white(d) for _, d in hud)
    hud, _ = drive(cc, cs, 2 * CADENCE, **kw, v_ego=1.)
    assert cc.mads_white_hud_on_bus and all(is_white(d) for _, d in hud)

  def test_launch_hold_is_bounded(self):
    # latActive never coming back after the stop (a blinker pause, say) withdraws the wheel within the launch hold
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "lat_active": False}
    drive(cc, cs, 2 * CADENCE + 5, **kw, v_ego=0.)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, MADS_WHITE_HUD_LAUNCH_FRAMES - 1, **kw, v_ego=1.)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, 2, **kw, v_ego=1.)
    assert not cc.mads_white_hud_on_bus
    # a launch hold, not a delay: a fraction of a second, which controlsd's frame-or-two latActive lag fits in
    assert MADS_WHITE_HUD_LAUNCH_FRAMES <= 30

  def test_launch_hold_ends_once_steering_is_back(self):
    # latActive back, then dropped again while moving (a blinker pause): withdrawn at once, no leftover launch hold
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True}
    drive(cc, cs, 2 * CADENCE + 5, **{**kw, "lat_active": False}, v_ego=0.)
    drive(cc, cs, 1, **{**kw, "lat_active": False}, v_ego=1.)
    drive(cc, cs, 1, **{**kw, "lat_active": True}, v_ego=1.)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, 1, **{**kw, "lat_active": False}, v_ego=1.)
    assert not cc.mads_white_hud_on_bus

  def test_white_as_soon_as_cruise_arms(self):
    # PEDALS arms before the radar's CRZ_AVAILABLE: no gap at the arm
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.KW, available=False, cruise_available=False, cruise_enabled=False)
    assert any(is_white(d) for _, d in hud) and cc.mads_white_hud_on_bus

  @pytest.mark.parametrize("button", [dict(accel_button=1), dict(decel_button=1),
                                      dict(send_button=SendButtonState.increase),
                                      dict(resume=True)])
  def test_set_speed_buttons_keep_it_while_engaged(self, button):
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": True, "cruise_enabled": True, "long_active": True}
    drive(cc, cs, 2 * CADENCE + 5, **kw)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, CADENCE, **kw, **button)
    assert cc.mads_white_hud_on_bus

  @pytest.mark.parametrize("engaged", [True, False])
  @pytest.mark.parametrize("button", [dict(resume_button=1), dict(resume=True), dict(cancel_button=1)])
  def test_res_and_wheel_cancel_keep_it(self, button, engaged):
    # the stock camera keeps TJA=2 through RES and the wheel's cancel (route 0000013d t=62.3, 112.7, 113.2)
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": engaged, "cruise_enabled": engaged, "long_active": engaged}
    drive(cc, cs, 2 * CADENCE + 5, **kw)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, CADENCE, **kw, **button)
    assert cc.mads_white_hud_on_bus

  @pytest.mark.parametrize("button", [dict(accel_button=1), dict(send_button=SendButtonState.increase)])
  def test_set_speed_buttons_withdraw_it_when_not_engaged(self, button):
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": False, "cruise_enabled": False, "long_active": False}
    drive(cc, cs, 2 * CADENCE + 5, **kw)
    assert cc.mads_white_hud_on_bus
    drive(cc, cs, 3, **kw, **button)
    assert not cc.mads_white_hud_on_bus

  @pytest.mark.parametrize("sign", [1., -1.])
  def test_tight_turn_withdraws_it_with_hysteresis(self, sign):
    # the radar cancelled its engaged cruise past ~390 deg under our TJA=2 (routes 0000002b, 00000030, 00000031): gone
    # at 300, kept off until below 260, then back after the usual confirm
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": True, "cruise_enabled": True, "long_active": True, "v_ego": 2.}
    drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=sign * 299.)
    assert cc.mads_white_hud_on_bus, "below the limit"
    hud, sends = drive(cc, cs, 1, **kw, steer_angle=sign * 300.)
    assert not cc.mads_white_hud_on_bus and not any(is_white(d) for _, d in hud), "withdrawn at once, off cadence"
    assert hud, "the withdrawal is sent immediately"
    hud, sends = drive(cc, cs, 2 * CADENCE, **kw, steer_angle=sign * 261.)
    assert not cc.mads_white_hud_on_bus and not any(is_white(d) for _, d in hud), "hysteresis holds it off"
    assert not any(d[4] & 0x20 for a, d, b in sends if a == CRZ_CTRL)
    drive(cc, cs, 1, **kw, steer_angle=sign * 260.)
    assert cc.mads_white_hud_tight_turn, "260 still latched"
    hud, _ = drive(cc, cs, MADS_WHITE_HUD_OFF_CONFIRM_FRAMES - 1, **kw, steer_angle=sign * 259.)
    assert not cc.mads_white_hud_tight_turn and not cc.mads_white_hud_on_bus, "the confirm delay runs on return"
    drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=sign * 259.)
    assert cc.mads_white_hud_on_bus, "back after unwinding"

  def test_tight_turn_latch_clears_when_cruise_leaves(self):
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": True, "cruise_enabled": True, "long_active": True, "v_ego": 2.}
    drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=400.)
    assert cc.mads_white_hud_tight_turn and not cc.mads_white_hud_on_bus
    drive(cc, cs, 1, **{**kw, "mads_active": False}, steer_angle=280.)
    assert not cc.mads_white_hud_tight_turn

  def test_tight_turn_latch_clears_when_the_radar_disengages(self):
    # the radar's cruise drops (MADS on, still armed): the latch clears and the armed white wheel returns after the confirm
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": True, "cruise_enabled": True, "long_active": True, "v_ego": 2.}
    drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=400.)
    assert cc.mads_white_hud_tight_turn and not cc.mads_white_hud_on_bus
    off = {**kw, "cruise_engaged": False, "cruise_enabled": False, "long_active": False}
    drive(cc, cs, 1, **off, steer_angle=400.)
    assert not cc.mads_white_hud_tight_turn and not cc.mads_white_hud_on_bus
    drive(cc, cs, 2 * CADENCE + 5, **off, steer_angle=400.)
    assert cc.mads_white_hud_on_bus

  def test_tight_turn_keeps_it_while_only_armed(self):
    # armed, not engaged: no cruise to cancel; armed turns past 300 deg are ~3 a drive and never cancelled anything
    cc, cs = tja_controller()
    kw = {**self.KW, "available": True, "cruise_engaged": False, "cruise_enabled": False, "long_active": False,
          "v_ego": 2.}
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=450.)
    assert cc.mads_white_hud_on_bus and not cc.mads_white_hud_tight_turn and is_white(hud[-1][1])

  def test_tight_turn_keeps_the_mads_only_wheel(self):
    # cruise fully off: no radar cruise to cancel (77 turns past 370 deg with TJA=2 and cruise off, none an issue)
    cc, cs = tja_controller()
    kw = {**self.KW, "mrcc_armed_raw": False, "available": False, "cruise_available": False, "cruise_enabled": False,
          "v_ego": 2.}
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **kw, steer_angle=450.)
    assert cc.mads_white_hud_on_bus and not cc.mads_white_hud_tight_turn and is_white(hud[-1][1])

  def test_tight_turn_teardown_is_unchanged(self):
    # the teardown has no race radar: openpilot owning cruise keeps the wheel through a tight turn
    cc = car_controller(teardown=True)
    cc.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    cs = mazda_car_state(cc.CP, cc.CP_SP)
    set_car_state(cs, cam_laneinfo_raw=BASE, cam_laneinfo_live=True, cruise_available=True, cruise_enabled=True,
                  mrcc_armed_raw=True, v_ego=2., steer_angle=450.)
    cs.radar_bus_healthy = True
    cc.radar_session.control_active = True
    white = [cc.update_white_hud(car_control(enabled=True, lat_active=True), car_control_sp(mads_active=True), cs)
             for _ in range(60)]
    assert white[-1]

  def test_teardown_is_unchanged(self):
    # race_cruise never applies under the radar teardown: MADS steering, cruise on, openpilot not engaged
    cc = car_controller(teardown=True)
    cc.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    cs = mazda_car_state(cc.CP, cc.CP_SP)
    assert not cc.radar_race
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.KW, available=True, cruise_available=True, enabled=False,
                   long_active=False)
    assert not any(is_white(d) for _, d in hud)

  @pytest.mark.parametrize("v_ego", [5., 0.])
  def test_teardown_stop_needs_lat_active(self, v_ego):
    # the standstill pause is the race's alone: openpilot owning cruise under the radar teardown still needs latActive
    cc = car_controller(teardown=True)
    cc.CP_SP.flags |= MazdaFlagsSP.TJA_BUTTON
    cs = mazda_car_state(cc.CP, cc.CP_SP)
    set_car_state(cs, cam_laneinfo_raw=BASE, cam_laneinfo_live=True, cruise_available=True, cruise_enabled=True,
                  mrcc_armed_raw=True, v_ego=v_ego)
    cs.radar_bus_healthy = True
    cc.radar_session.control_active = True
    white = [cc.update_white_hud(car_control(enabled=True, lat_active=lat), car_control_sp(mads_active=True), cs)
             for lat in [True] * 60 + [False] * 3]
    assert white[59], "owned + latActive shows the wheel"
    assert not white[-1]

  def test_not_without_the_race(self):
    cc, cs = tja_controller(alpha_long=False)
    assert not cc.radar_race
    hud, _ = drive(cc, cs, 2 * CADENCE + 5, **self.KW, available=True)
    assert not any(is_white(d) for _, d in hud)


@pytest.mark.parametrize("cam", ["4103000c00004040", "4104000a00004040", "4104000000004040"])
def test_night_one_line_frames_carry_the_white_state(cam):
  # camera frames seen at night above 40 mph with one lane line (routes 00000072/75), byte 3 armed or not
  raw = bytes.fromhex(cam)
  base = white_hud_allowlist_base(raw)
  assert base == raw[:3] + b"\x00" + raw[4:]
  assert apply_mads_white_hud(raw, base, True) == base[:4] + bytes([base[4] | 0x20]) + base[5:]


def test_ldw_frames_never_carry_the_white_state():
  # byte 7 0x04 (LDW_WARN_RL) on the camera's frame: no allowlisted base
  assert white_hud_allowlist_base(bytes.fromhex("4103000c00001044")) is None
