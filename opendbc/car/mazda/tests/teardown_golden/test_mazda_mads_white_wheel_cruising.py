"""fork: the cruising white wheel is the radar teardown's (mads.py: owned = the radar held silent).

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
from opendbc.sunnypilot.car.mazda.mads import MADS_HUD_SAFE_BASE_PAYLOADS, MADS_HUD_WHITE_TJA_XOR, apply_mads_white_hud, \
  white_hud_allowlist_base
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

from opendbc.car.mazda.tests.teardown_golden.conftest import (CAM_LANEINFO, SendButtonState, VisualAlert, car_controller,
                                               mazda_car_state, packer, step)

BASE = bytes.fromhex("4201000000001040")  # the canonical OFF-family idle base
CADENCE = 50                              # the normal 2 Hz alert slot


def hud_frames(sends) -> list[bytes]:
  return [d for a, d, b in sends if a == CAM_LANEINFO and b == 0]


def is_white(dat: bytes) -> bool:
  """An allowlisted idle base with exactly the white TJA bit XORed in."""
  return bytes(a ^ b for a, b in zip(dat, MADS_HUD_WHITE_TJA_XOR, strict=True)) in MADS_HUD_SAFE_BASE_PAYLOADS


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


class TestCruisingWhiteWheel:
  """openpilot steering and cruising under alpha long, the radar held silent: the white state rides
  the camera frame with cruise on, which brings the dash's lane lines. Every other case is unchanged."""

  def kwargs(self, **over):
    kw = dict(enabled=True, long_active=True, lat_active=True, mads_active=True, cam_laneinfo_raw=BASE,
              cam_laneinfo_live=True, available=True, cruise_engaged=True, mrcc_armed_raw=True, v_ego=20.)
    kw.update(over)
    return kw

  def test_steering_and_cruising_displays_white(self):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 3 * CADENCE, **self.kwargs())
    assert cc.radar_session.control_active
    assert any(d == bytes.fromhex("4201000020001040") for _, d in hud)
    assert cc.mads_white_hud_on_bus

  @pytest.mark.parametrize("deny,over", [
    ("not steering", dict(lat_active=False)),
    ("not cruising", dict(enabled=False, long_active=False)),
    ("radar bus unhealthy", dict(radar_bus_healthy=False)),
    ("stock ECU hand-back", dict(handback=True)),
    ("stale camera frame", dict(cam_laneinfo_live=False)),
    ("unknown camera payload", dict(cam_laneinfo_raw=b"\xff" * 8)),
    ("visual alert", dict(visual_alert=VisualAlert.steerRequired)),
    ("cruise button", dict(accel_button=1)),
  ])
  def test_every_deny_blocks_the_cruising_white(self, deny, over):
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 3 * CADENCE, **self.kwargs(**over))
    assert not any(is_white(d) for _, d in hud), deny

  def test_live_stock_radar_stays_off(self):
    # alpha long before the takeover: the stock radar is still on the bus and reads this frame
    cc, cs = tja_controller()
    hud, _ = drive(cc, cs, 3 * CADENCE, **self.kwargs(stock_radar_alive=True))
    assert not cc.radar_session.control_active
    assert not any(is_white(d) for _, d in hud)

  def test_stock_long_cruise_stays_off(self):
    # stock MRCC owns cruise: its radar reads this frame, so cruising never carries white
    cc, cs = tja_controller(alpha_long=False)
    hud, _ = drive(cc, cs, 3 * CADENCE, **self.kwargs())
    assert not any(is_white(d) for _, d in hud)

  def test_disengage_withdraws_immediately(self):
    cc, cs = tja_controller()
    drive(cc, cs, 3 * CADENCE + 5, **self.kwargs())
    assert cc.mads_white_hud_on_bus
    withdrawn, _ = drive(cc, cs, 3, **self.kwargs(enabled=False, long_active=False))
    assert withdrawn and all(f % CADENCE != 0 for f, _ in withdrawn)
    assert all(not is_white(d) for _, d in withdrawn)
    assert not cc.mads_white_hud_on_bus
