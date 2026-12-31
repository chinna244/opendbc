"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

openpilot's accel request to the panda's race slot, driven through the real
CarController.update_longitudinal: the request's rate and bus, when it is sent at all, the
takeover from the radar's command, the radar's standstill hold, and the command shaping.
"""
import numpy as np
import pytest

from opendbc.car import DT_CTRL
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.tests.conftest import (CRZ_BTNS, CRZ_CTRL, CRZ_INFO, LongCtrlState, SendButtonState, accel_cmd_raw, addrs,
                                              car_controller, frame, frames, mazda_car_state, parse_frame, step, step_long)
from opendbc.car.mazda.longitudinal import RELEASE_DEBOUNCE_FRAMES, RESUME_UNLATCH_LATCHED_FRAMES, STOP_SPEED, AccelShaper, GasTapStop, \
  StandstillHold
from opendbc.car.mazda.values import CarControllerParams
from opendbc.sunnypilot.car.stock_ecu import StockEcuState

OFF = LongCtrlState.off


def seconds(t):
  return int(t / DT_CTRL)


def test_request_is_bus_0_crz_info_at_50hz(cc, cs):
  """One CRZ_INFO per two control frames on the main bus, nothing else of the old takeover: no
  CRZ_CTRL, no tracks, no UDS, nothing on the camera bus (the camera keeps the radar's frames)."""
  sent = []
  for _ in range(100):
    sends = step_long(cc, cs, accel=0.5, cruise_engaged=True, v_ego=10.)
    sent.extend(sends)
  assert len(frames(sent, CRZ_INFO, 0)) == 50
  assert set(addrs(sent)) == {CRZ_INFO}
  assert all(b == 0 for _, _, b in sent)


@pytest.mark.parametrize("lead_visible", [False, True])
def test_the_dash_lead_stays_the_radars(cc, cs, lead_visible):
  """No CRZ_CTRL of ours under the race, engaged or not: a second sender makes the dash lead blink."""
  for engaged in (True, False):
    for _ in range(seconds(1.5)):
      sends = step_long(cc, cs, lead_visible=lead_visible, long_active=engaged, cruise_engaged=True, v_ego=10.)
      assert not frames(sends, CRZ_CTRL)


def white_requests(cc, cs, n, **kwargs) -> list[bytes]:
  sent = []
  for _ in range(n):
    sent.extend(step_long(cc, cs, **kwargs))
  return frames(sent, CRZ_CTRL)


def white(dat: bytes) -> bool:
  return bool(dat[4] & 0x20)


@pytest.mark.parametrize("hud_white", [True, False])
@pytest.mark.parametrize("mads_active, available, engaged", [
  (True, True, True), (True, True, False), (True, False, False), (False, True, True), (False, False, False),
])
def test_white_request_follows_the_tja_frame(cc, cs, hud_white, mads_active, available, engaged):
  """The panda's copy of the radar's CRZ_CTRL carries byte 4 0x20 exactly while our CAM_LANEINFO carries TJA=2,
  the frame the radar draws its own white wheel from: a white bit on the copy alone alternates with the radar's
  frame on the bus and the dash flickers (routes 00000029, 0000002a). Nothing else is in the request, no lead."""
  cc.mads_white_hud_on_bus = hud_white
  reqs = white_requests(cc, cs, seconds(1.0), mads_active=mads_active, available=available, cruise_engaged=engaged,
                       long_active=engaged, radar_acc_active=engaged, lead_visible=True, v_ego=10.)
  assert len(reqs) in ((10, 11) if hud_white else (0,))
  assert all(white(r) for r in reqs)
  assert all(r[:4] + bytes([r[4] & 0xDF]) + r[5:] == bytes(8) for r in reqs)


def test_white_wheel_change_goes_out_at_once(cc, cs):
  """The bit is withdrawn (and raised) on the next frame, not at the next 10 Hz slot."""
  kw = dict(available=True, cruise_engaged=True, lead_visible=False, v_ego=10., mads_active=True)
  white_requests(cc, cs, seconds(0.5) + 1, **kw)
  for hud_white in (True, False, True):
    cc.mads_white_hud_on_bus = hud_white
    reqs = frames(step_long(cc, cs, **kw), CRZ_CTRL)
    assert len(reqs) == 1 and white(reqs[0]) == hud_white


def test_request_carries_the_shaped_command(cc, cs):
  for _ in range(seconds(2.0)):
    sends = step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=10.)
    dat = frame(sends, CRZ_INFO)
    if dat is not None:
      assert accel_cmd_raw(sends) == round(cc.accel_last * 1024)
      assert mazdacan.crz_info_checksum(dat) == dat[7]
      assert parse_frame(CRZ_INFO, dat)["ACC_ACTIVE"] == 1
  assert cc.accel_last == pytest.approx(-1.0, abs=1e-6)


@pytest.mark.parametrize("kwargs", [
  dict(radar_acc_active=False),                                     # the radar is not controlling: nothing to race
  dict(long_active=False, enabled=False, long_state=OFF),           # openpilot disengaged
], ids=["radar_idle", "disengaged"])
def test_no_request_unless_racing(cc, cs, kwargs):
  """The panda drops a request older than three radar frames, so not sending is how the radar's
  own command comes back."""
  for _ in range(20):
    sends = step_long(cc, cs, accel=0.5, cruise_engaged=True, **kwargs)
    assert frame(sends, CRZ_INFO) is None


# ---- before the panda has measured the PCM's read (CarControlSP.raceReadNeeded)

def read_requests(cc, cs, n, **kwargs):
  sent = []
  for _ in range(n):
    sent.extend(step_long(cc, cs, read_needed=True, **kwargs))
  return [parse_frame(CRZ_INFO, dat) for dat in frames(sent, CRZ_INFO)]


def test_read_requests_go_out_stopped_with_the_cruise_off(cc, cs):
  """50 Hz, ACC_ACTIVE clear (the panda takes them as no command), a deceleration that moves every frame."""
  reqs = read_requests(cc, cs, 200, long_active=False, enabled=False, long_state=OFF, radar_acc_active=False, standstill=True)
  assert len(reqs) == 100
  assert all(r["ACC_ACTIVE"] == 0 for r in reqs)
  accels = [r["ACCEL_CMD"] for r in reqs]
  assert CarControllerParams.RACE_READ_ACCEL_MIN - 0.01 <= min(accels) and max(accels) <= CarControllerParams.RACE_READ_ACCEL_MAX + 0.01
  assert max(accels) < 0
  steps = np.abs(np.diff(accels))
  assert steps.min() > 2 / 31.75 and steps.max() < 0.1
  assert [r["COUNTER"] for r in reqs[:17]] == [i % 16 for i in range(17)]


@pytest.mark.parametrize("kwargs", [
  dict(radar_acc_active=False, standstill=False, v_ego=3.),         # rolling
  dict(radar_acc_active=True, standstill=True),                     # the radar's cruise on: its frames are commands
], ids=["moving", "cruise_on"])
def test_no_read_request_otherwise(cc, cs, kwargs):
  assert read_requests(cc, cs, 40, long_active=False, enabled=False, long_state=OFF, **kwargs) == []


def test_no_read_request_once_measured(cc, cs):
  for _ in range(40):
    sends = step_long(cc, cs, long_active=False, enabled=False, long_state=OFF, radar_acc_active=False, standstill=True)
    assert frame(sends, CRZ_INFO) is None
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED


def test_the_radar_keeps_the_car_until_the_read_is_measured(cc, cs):
  """Engaged on the radar's cruise with the read unmeasured: no accel request, so the panda races nothing."""
  assert read_requests(cc, cs, 40, accel=0.5, cruise_engaged=True, v_ego=10.) == []
  assert cc.stock_ecu_state == StockEcuState.STOCK_CRUISE_ON
  # measured: the race starts
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, accel=0.5, cruise_engaged=True, v_ego=10.))
  assert parse_frame(CRZ_INFO, frames(sent, CRZ_INFO)[-1])["ACC_ACTIVE"] == 1
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED


def test_the_radar_keeps_the_car_once_the_race_is_off(cc, cs):
  """A car taken off the race mid-drive (CarControlSP.raceOff, which card sends with the read requests cleared): no
  accel request while engaged, none at a stop, and longitudinal reported as handed back to the car's cruise."""
  for _ in range(40):
    sends = step_long(cc, cs, race_off=True, accel=0.5, cruise_engaged=True, v_ego=10.)
    assert frame(sends, CRZ_INFO) is None
  for _ in range(40):
    sends = step_long(cc, cs, race_off=True, long_active=False, enabled=False, long_state=OFF,
                      radar_acc_active=False, standstill=True)
    assert frame(sends, CRZ_INFO) is None
  assert cc.stock_ecu_state == StockEcuState.HANDED_BACK


def test_a_car_with_an_earlier_drives_read_measures_without_waiting(cc, cs):
  """raceReadMeasure alone: the requests go out at a stop with the cruise off, and nothing is held back."""
  off = dict(long_active=False, enabled=False, long_state=OFF, radar_acc_active=False)
  sent = []
  for _ in range(40):
    sent.extend(step_long(cc, cs, read_measure=True, standstill=True, **off))
  assert len(frames(sent, CRZ_INFO)) == 20
  assert all(parse_frame(CRZ_INFO, dat)["ACC_ACTIVE"] == 0 for dat in frames(sent, CRZ_INFO))
  assert cc.stock_ecu_state == StockEcuState.NOT_NEEDED
  # engaged: the race, as on any drive
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, read_measure=True, accel=0.5, cruise_engaged=True, v_ego=10.))
  assert parse_frame(CRZ_INFO, frames(sent, CRZ_INFO)[-1])["ACC_ACTIVE"] == 1


def test_the_wait_silences_nothing(cc, teardown_cc):
  """Card hands back only a silenced ECU (stock_ecu.py): the race's wait is not one, the teardown's states are."""
  assert not cc.stock_ecu_silenced
  assert teardown_cc.stock_ecu_silenced


def test_the_driver_is_told_to_stay_stopped_while_it_measures(cc, cs):
  off = dict(long_active=False, enabled=False, long_state=OFF, radar_acc_active=False)
  read_requests(cc, cs, 2, standstill=True, **off)
  assert cc.stock_ecu_state == StockEcuState.STARTING
  read_requests(cc, cs, 2, standstill=False, v_ego=5., **off)
  assert cc.stock_ecu_state == StockEcuState.PARK_TO_TAKE_OVER


def test_takeover_starts_from_the_radars_command(cc, cs):
  """Before the race the PCM runs on the radar's command; the first request is slewed from it, not
  from zero, so the handover is invisible."""
  for _ in range(10):
    step_long(cc, cs, long_active=False, enabled=False, long_state=OFF, radar_accel=-1.5, cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-1.5)
  step_long(cc, cs, accel=1.0, radar_accel=-1.5, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-1.5 + CarControllerParams.ACCEL_WINDUP_LIMIT, abs=1e-6)


def test_gas_override_keeps_the_plan(cc, cs):
  """Through the driver's gas the request is the plan's, as stock MRCC keeps its own in: the PCM
  lets the pedal win, and the radar's command never gets the PCM for the press."""
  for _ in range(100):
    step_long(cc, cs, accel=-2.0, cruise_engaged=True, v_ego=10.)
  sent = []
  for _ in range(100):
    sent.extend(step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, accel=0., plan_accel=-0.5,
                          radar_accel=-0.8, cruise_engaged=True, v_ego=10.))
  assert len(frames(sent, CRZ_INFO)) == 50
  assert cc.accel_last == pytest.approx(-0.5)
  assert all(stop_bits(d) == (0, 0, 0) for d in frames(sent, CRZ_INFO))
  # the gas ends: openpilot's own request picks up from the plan's, not the radar's
  step_long(cc, cs, accel=-0.5, radar_accel=-0.8, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-0.5)


@pytest.mark.parametrize("plan, radar, expected", [(-2.0, -0.3, -0.3), (-2.0, 0.5, 0.), (0.5, -1.0, 0.5)])
def test_gas_override_brakes_no_harder_than_the_radar(cc, cs, plan, radar, expected):
  """As the panda enforces (mazda_race.h): stock's braking envelope through a press."""
  for _ in range(300):
    step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=plan, radar_accel=radar,
              cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(expected)


def test_radar_hold_keeps_the_radars_command(cc, cs):
  """While the radar holds the car at a stop the panda keeps the radar's command, so the shaper
  follows it; the request still flows, so the race does not drop and pick up again around the hold."""
  sent = []
  for _ in range(20):
    sent.extend(step_long(cc, cs, accel=0.5, radar_hold=True, radar_accel=-1.0, standstill=True, cruise_engaged=True))
    assert cc.accel_last == pytest.approx(-1.0)
  assert len(frames(sent, CRZ_INFO)) == 10


STOPPING = LongCtrlState.stopping


def stop_bits(dat):
  sig = parse_frame(CRZ_INFO, dat)
  return int(sig["STOPPING"]), int(sig["STOPPING_2"]), int(sig["RESUME_UNLATCHING"])


def stop(cc, cs, t, **kwargs):
  """openpilot holding its own stop for t seconds; returns the requests sent."""
  sent = []
  for _ in range(seconds(t)):
    sent.extend(frames(step_long(cc, cs, accel=-1.0, long_state=STOPPING, standstill=True, cruise_engaged=True, **kwargs), CRZ_INFO))
  return sent


def test_own_stop_asks_the_body_to_hold(cc, cs):
  """The radar sets STOPPING only at a stop it planned. At openpilot's own the request carries the
  bits, or the body gives the stop up about 2.7 s in (route 00000189 t+72 and t+779)."""
  moving = frames(step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=3.), CRZ_INFO)
  assert stop_bits(moving[0]) == (0, 0, 0)
  for dat in stop(cc, cs, 5.0)[1:]:
    assert stop_bits(dat) == (1, 1, 0)
  # the plan's own hold value under the bits, as stock holds raw -1024
  assert cc.accel_last == pytest.approx(-1.0, abs=1e-6)


def test_own_stop_relaxes_once_the_body_holds(cc, cs):
  stop(cc, cs, 3.0)
  held = stop(cc, cs, 1.0, body_hold=True)
  for dat in held[1:]:
    assert stop_bits(dat) == (0, 0, 0)
  assert accel_cmd_raw([(CRZ_INFO, held[-1], 0)]) == -1


def test_own_latched_hold_releases_on_one_pulse(cc, cs):
  stop(cc, cs, 3.0)
  stop(cc, cs, 1.0, body_hold=True)
  sent = []
  for _ in range(seconds(1.0)):
    sent.extend(frames(step_long(cc, cs, accel=0.8, standstill=True, body_hold=True, cruise_engaged=True), CRZ_INFO))
  bits = [stop_bits(d) for d in sent]
  pulse = [b for b in bits if b[2]]
  # 0.18 s of RESUME_UNLATCHING at 50 Hz, never together with STOPPING, and the command stays
  # under stock's pulse ceiling while the body still holds
  assert 8 <= len(pulse) <= 10 and all(b[:2] == (0, 0) for b in pulse)
  assert all(accel_cmd_raw([(CRZ_INFO, d, 0)]) <= 250 for d in sent)


def test_still_stopped_release_builds_faster_only_until_the_car_rolls(cc, cs):
  """fork: the race takes our breakaway too. Past the pulse window the release builds at ACCEL_RELEASE_RAMP_STOPPED
  while the car still stands, and returns to stock's ramp once it rolls (the wire lags the ramp by one frame)."""
  assert cc.accel_shaper.race
  lead = dict(lead_visible=True, lead_d_rel=4.0, lead_v_rel=0.0)
  for _ in range(seconds(2.0)):
    step_long(cc, cs, long_state=LongCtrlState.stopping, accel=-1.024, standstill=True, cruise_engaged=True, **lead)
  for _ in range(RELEASE_DEBOUNCE_FRAMES + RESUME_UNLATCH_LATCHED_FRAMES + 2):
    step_long(cc, cs, accel=1.0, standstill=True, cruise_engaged=True, **lead)
  prev = cc.accel_last
  step_long(cc, cs, accel=1.0, standstill=True, cruise_engaged=True, **lead)
  assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_RELEASE_RAMP_STOPPED * DT_CTRL, abs=1e-6)
  step_long(cc, cs, accel=1.0, standstill=False, cruise_engaged=True, **lead)
  prev = cc.accel_last
  step_long(cc, cs, accel=1.0, standstill=False, cruise_engaged=True, **lead)
  assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_RELEASE_RAMP * DT_CTRL, abs=1e-6)


def test_radar_hold_takes_the_bits_back(cc, cs):
  stop(cc, cs, 1.0)
  for dat in stop(cc, cs, 1.0, radar_hold=True, radar_accel=-1.0):
    assert stop_bits(dat) == (0, 0, 0)
  assert not cc.standstill_hold.holding


def test_gas_at_a_held_stop_releases_the_hold(cc, cs):
  stop(cc, cs, 3.0)
  sent = []
  for _ in range(4):
    sent.extend(step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0.5,
                          standstill=True, cruise_engaged=True))
  assert frames(sent, CRZ_INFO) and all(stop_bits(d) == (0, 0, 0) for d in frames(sent, CRZ_INFO))
  assert not cc.standstill_hold.holding


def test_resume_presses_res_under_the_race(cc, cs):
  """The radar owns the standstill hold, so the plan's go is a RES press as on stock long."""
  sent = []
  for _ in range(10):
    _, sends = step(cc, cs, resume=True, cruise_engaged=True, standstill=True, radar_hold=True)
    sent.extend(sends)
  presses = [parse_frame(CRZ_BTNS, d) for d in frames(sent, CRZ_BTNS)]
  assert presses and all(p["RES"] == 1 for p in presses)


@pytest.mark.parametrize("teardown", [False, True], ids=["race", "teardown"])
def test_an_i_stopped_engine_is_restarted_with_res(teardown):
  """openpilot's own latched stop with the engine off: RES until it runs and the release pulse throughout, the command
  relaxed until the body lets go. ICBM keeps off the buttons meanwhile."""
  cc = car_controller(teardown=teardown)
  cs = mazda_car_state(cc.CP, cc.CP_SP)

  def run(t, stopping=False, **kwargs):
    plan = dict(accel=-1.0, long_state=STOPPING) if stopping else dict(accel=0.8)
    sent = []
    for _ in range(seconds(t)):
      sent.extend(step(cc, cs, standstill=True, cruise_engaged=True, send_button=SendButtonState.increase, **plan, **kwargs)[1])
    return sent

  def res(sent):
    return [parse_frame(CRZ_BTNS, d)["RES"] for d in frames(sent, CRZ_BTNS)]

  run(3.0, stopping=True)
  run(1.0, stopping=True, body_hold=True)
  assert not any(res(run(2.0, stopping=True, body_hold=True, i_stopped=True)))

  run(0.1, body_hold=True, i_stopped=True)
  restart = run(0.4, body_hold=True, i_stopped=True)
  assert res(restart) == [1] * 8  # 20 Hz, and only RES
  requests = frames(restart, CRZ_INFO)
  assert requests and all(stop_bits(d) == (0, 0, 1) for d in requests)
  assert all(accel_cmd_raw([(CRZ_INFO, d, 0)]) == -1 for d in requests)

  running = run(1.0)
  assert not any(res(running)[1:])
  assert 8 <= sum(stop_bits(d)[2] for d in frames(running, CRZ_INFO)) <= 10


def test_the_engine_restart_leaves_the_buttons_to_a_radar_quit_cancel():
  """fork: no RES against the cancel that ends a PCM still in cruise with no radar behind it."""
  cc = car_controller(teardown=False)
  cs = mazda_car_state(cc.CP, cc.CP_SP)
  stopped = dict(standstill=True, cruise_engaged=True, body_hold=True)
  for _ in range(seconds(3.0)):
    step(cc, cs, accel=-1.0, long_state=STOPPING, **stopped)
  for _ in range(seconds(0.3)):
    step(cc, cs, accel=0.8, i_stopped=True, **stopped)
  assert cc.standstill_hold.restarting_engine
  for _ in range(seconds(0.2)):  # nor against the driver's cancel
    assert not frames(step(cc, cs, accel=0.8, i_stopped=True, cancel_button=1, **stopped)[1], CRZ_BTNS)
  cs.quit_hold_orphan = True
  sent = []
  for _ in range(seconds(0.5)):
    sent.extend(step(cc, cs, accel=0.8, i_stopped=True, **stopped)[1])
  assert cc.standstill_hold.restarting_engine
  presses = [parse_frame(CRZ_BTNS, d) for d in frames(sent, CRZ_BTNS)]
  assert presses and all(p["CAN_OFF"] == 1 and p["RES"] == 0 for p in presses)


@pytest.mark.parametrize("seed", range(20))
def test_race_shapes_like_the_teardown(seed):
  """fork: the race runs our shaper (gear caps, kicks, handover, launch and low-gear ceilings): fed the
  same plan, gear, speed, steering, lead and gas, the race's command is the teardown's frame for frame. Only the brake
  release differs by design (the race's by speed), so the DSC is never braking here."""
  rng = np.random.default_rng(seed)
  race_sh, tear_sh = AccelShaper(race=True), AccelShaper(race=False)
  race_sm, tear_sm = StandstillHold(commit_stop=True), StandstillHold(commit_stop=True)
  race_last = tear_last = 0.
  v, gear = 0., 1
  for _ in range(3000):
    plan = float(rng.choice([rng.uniform(-3., 2.), rng.uniform(-0.3, 0.8)]))
    v = float(np.clip(v + plan * 0.01 + rng.normal(0., 0.02), 0., 35.))
    gear = int(np.clip(gear + rng.choice([-1, 0, 0, 0, 0, 0, 0, 0, 1]), 1, 6))
    standstill = v < 0.05
    lead, gas = bool(rng.random() < 0.5), bool(rng.random() < 0.02)
    active = not gas
    steer, v_set = float(rng.uniform(-60., 60.)), float(rng.uniform(0., 35.))
    for sm in (race_sm, tear_sm):
      sm.update(True, plan < 0. and v < 0.3, standstill, plan, False, gas, v_ego=v)
    race_last = race_sh.update(active, plan, race_last, race_sm, standstill, False, v, gear, a_ego=plan, lead_visible=lead,
                               gas_pressed=gas, long_engaged=True, steer_angle=steer, v_set=v_set)
    tear_last = tear_sh.update(active, plan, tear_last, tear_sm, standstill, False, v, gear, a_ego=plan, lead_visible=lead,
                               gas_pressed=gas, long_engaged=True, steer_angle=steer, v_set=v_set)
    assert race_last == pytest.approx(tear_last, abs=1e-9)


def test_throttle_lift_follows_stock_but_braking_does_not_wait(cc, cs):
  """Stock lifts the throttle at no more than 2.0 m/s3 (99.98% of falling positive frames). A plan
  easing off toward zero follows that; a plan asking for brake drops at the winddown limit."""
  for _ in range(seconds(3.0)):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(1.0, abs=1e-6)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL, abs=1e-6)
    prev = cc.accel_last
  step_long(cc, cs, accel=-1.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDDOWN_LIMIT, abs=1e-6)


def release_top(v_ego):
  return float(np.interp(v_ego, CarControllerParams.ACCEL_BRAKE_RELEASE_BP, CarControllerParams.ACCEL_BRAKE_RELEASE_V))


def test_brake_release_walks_the_command_up_until_the_dsc_lets_go(cc, cs):
  """With the DSC braking the PCM holds the engine at fuel cut until the DSC lets go: 132 times in 113 engaged
  minutes the plan sat at zero or above while the car still coasted down, half of them for over 0.37 s and a
  tenth for over 1.45 s. The command climbs past the plan until the DSC answers, then drops back to the plan in
  one frame, because the PCM gives the engine its torque back the frame the DSC's report falls."""
  ramp = CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL
  cc.accel_last = 0.02
  prev = cc.accel_last
  for _ in range(seconds(0.1)):
    step_long(cc, cs, accel=0.02, cruise_engaged=True, v_ego=15., friction_braking=True)
    assert cc.accel_last - prev == pytest.approx(ramp, abs=1e-6)
    prev = cc.accel_last
  step_long(cc, cs, accel=0.02, cruise_engaged=True, v_ego=15.)
  assert cc.accel_last == pytest.approx(0.02, abs=1e-6)


@pytest.mark.parametrize("v_ego, top", [(3., 0.45), (7., 0.45), (8.5, 0.40), (10., 0.35), (15., 0.27), (20., 0.23),
                                        (30., 0.23)])
def test_brake_release_stops_at_the_dscs_release_point(cc, cs, v_ego, top):
  """The p90 of the command the DSC let go at, by speed. The command holds there for as long as the DSC still
  brakes, within the bound."""
  cc.accel_last = 0.
  for _ in range(seconds(0.6)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=v_ego, friction_braking=True)
  assert cc.accel_last == pytest.approx(top, abs=1e-6)


def test_brake_release_hands_back_to_a_rising_plan_where_it_would_be(cc, cs):
  """The plan's own shaping runs underneath the release, so the frame the DSC lets go the command is where it
  would have been without the release, not at the release's level and not back at the start."""
  # at 20 m/s the plan builds at stock's 0.6 m/s3, slower than the release's 1.5
  cc.accel_last = 0.
  n = seconds(0.15)
  for _ in range(n):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=20., friction_braking=True)
  assert cc.accel_last == pytest.approx(n * CarControllerParams.ACCEL_BRAKE_RELEASE_RAMP * DT_CTRL, abs=1e-6)
  step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=20.)
  build = CarControllerParams.ACCEL_BUILD_V[-1] * DT_CTRL
  assert cc.accel_last == pytest.approx((n + 1) * build, abs=1e-6)


def test_brake_release_hands_back_to_braking_at_once(cc, cs):
  # the plan asking to brake again while the release is up: straight down, not at the winddown limit from +0.25
  cc.accel_last = 0.
  for _ in range(seconds(0.3)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  step_long(cc, cs, accel=-0.05, cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(-0.05, abs=1e-6)


def test_brake_release_is_bounded_and_gives_up(cc, cs):
  cc.accel_last = 0.
  peak = 0.
  for _ in range(seconds(CarControllerParams.ACCEL_BRAKE_RELEASE_T_RACE)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
    peak = max(peak, cc.accel_last)
    assert cc.accel_last > 0.
  assert peak == pytest.approx(release_top(15.), abs=1e-6)
  # a DSC that keeps braking is not leaned on: back to the plan at once, and no second try in this episode
  step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(0., abs=1e-6)
  for _ in range(seconds(1.0)):
    step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last == pytest.approx(0., abs=1e-6)
  # the next braking episode gets its own attempt
  step_long(cc, cs, accel=-0.5, cruise_engaged=True, v_ego=15., friction_braking=True)
  cc.accel_last = 0.
  step_long(cc, cs, accel=0., cruise_engaged=True, v_ego=15., friction_braking=True)
  assert cc.accel_last > 0.


def test_teardown_keeps_its_brake_release():
  """The radar teardown keeps the release it drove with: up to +0.45 at any speed, back down at the lift rate."""
  shaper, sm = AccelShaper(race=False), StandstillHold()

  def step(accel, friction_braking=True):
    return shaper.update(True, 0., accel, sm, False, False, 15., friction_braking=friction_braking)

  accel, peak = 0., 0.
  for _ in range(seconds(0.5)):
    accel = step(accel)
    peak = max(peak, accel)
  assert peak == pytest.approx(CarControllerParams.ACCEL_BRAKE_RELEASE_MAX, abs=1e-6)
  after = step(accel, friction_braking=False)
  assert after == pytest.approx(accel + CarControllerParams.ACCEL_LIFT_LIMIT * DT_CTRL, abs=1e-6)
  # and gives up after its own 0.75 s
  shaper = AccelShaper(race=False)
  for _ in range(seconds(CarControllerParams.ACCEL_BRAKE_RELEASE_T)):
    accel = step(accel)
  assert accel == pytest.approx(CarControllerParams.ACCEL_BRAKE_RELEASE_MAX, abs=1e-6)
  accel = step(accel)
  assert accel < CarControllerParams.ACCEL_BRAKE_RELEASE_MAX


@pytest.mark.parametrize("kwargs", [
  dict(accel=-0.1, v_ego=15.),                   # the plan still wants to slow: the hysteresis is the PCM's to keep
  dict(accel=0.2, v_ego=0., standstill=True),    # a stopped car's release is the radar's
])
def test_brake_release_leaves_braking_and_standstill_alone(cc, cs, kwargs):
  cc.accel_last = min(kwargs["accel"], 0.)
  for _ in range(seconds(0.3)):
    step_long(cc, cs, cruise_engaged=True, friction_braking=True, **kwargs)
    assert cc.accel_last <= max(kwargs["accel"], 0.) + 1e-6


def test_brake_release_never_lowers_a_plan_already_past_it(cc, cs):
  cc.accel_last = 1.0
  step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=8., friction_braking=True)
  assert cc.accel_last == pytest.approx(1.0, abs=1e-6)




def test_command_slew_is_rate_limited(cc, cs):
  """The plan can step; the wire should not. Windup is limited tightly because dumping the
  brake in one frame is what the driver feels, winddown loosely so braking is never delayed."""
  for _ in range(200):
    step_long(cc, cs, accel=-2.0, cruise_engaged=True, v_ego=10.)
  assert cc.accel_last == pytest.approx(-2.0, rel=1e-6, abs=1e-12)

  # plan jumps straight to +1.0: the command must ramp, not step; brake release at the windup
  # limit, then the positive part at the town build rate
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDUP_LIMIT, abs=1e-6)
    prev = cc.accel_last
  while cc.accel_last <= 0.:
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(_build(10.) * DT_CTRL, abs=1e-6)
    prev = cc.accel_last

  # and the other way, at the looser winddown limit
  for _ in range(200):
    step_long(cc, cs, accel=1.0, cruise_engaged=True, v_ego=10.)
  prev = cc.accel_last
  for _ in range(5):
    step_long(cc, cs, accel=-3.0, cruise_engaged=True, v_ego=10.)
    assert cc.accel_last - prev == pytest.approx(CarControllerParams.ACCEL_WINDDOWN_LIMIT, abs=1e-6)
    prev = cc.accel_last


def _build(v_ego):
  return float(np.interp(v_ego, CarControllerParams.ACCEL_BUILD_BP, CarControllerParams.ACCEL_BUILD_V))


def test_race_lift_off_arms_the_handover_and_the_gentle_brake(cc, cs):
  """fork: through a gas override the race keeps racing (long_active high), so the shaper is told of the override:
  a rolling lift-off with no lead climbs back to the pull the car had and builds a mild brake gently, as on the teardown."""
  assert cc.accel_shaper.race
  for _ in range(seconds(1.0)):
    step_long(cc, cs, accel=0.3, cruise_engaged=True, v_ego=15., a_ego=0.6, lead_visible=False)
  for _ in range(seconds(1.0)):
    step_long(cc, cs, long_active=False, enabled=True, accel=0.3, gas=True, cruise_engaged=True, v_ego=15., a_ego=0.6,
              lead_visible=False)
  step_long(cc, cs, accel=0.3, cruise_engaged=True, v_ego=15., a_ego=0.6, lead_visible=False)
  assert cc.accel_shaper.handover_climb
  assert cc.accel_shaper.liftoff_frames > 0


@pytest.mark.parametrize("seed", range(20))
def test_race_handover_state_follows_the_teardown(seed):
  """fork: the race's handover and lift-off state equals the teardown's frame for frame, the race told of the override
  (long_active stays high) where the teardown sees long_active low."""
  rng = np.random.default_rng(seed)
  race, tear = AccelShaper(race=True), AccelShaper(race=False)
  race_sm, tear_sm = StandstillHold(commit_stop=False), StandstillHold(commit_stop=False)
  last_r = last_t = 0.
  engaged, gas, v = True, False, 10.
  for k in range(3000):
    engaged ^= bool(rng.random() < 0.003)
    gas = bool(rng.random() < 0.3) if rng.random() < 0.05 else gas
    v = float(np.clip(v + rng.normal(0., 0.1), 0., 30.))
    standstill = v < 0.05
    plan, a_ego, lead = float(rng.uniform(-2., 1.5)), float(rng.uniform(-1., 1.5)), bool(rng.random() < 0.3)
    override = engaged and gas
    for sm in (race_sm, tear_sm):
      sm.update(engaged, False, standstill, plan, False, gas, v_ego=v)
    last_r = race.update(engaged, plan, last_r, race_sm, standstill, False, v, 4, a_ego=a_ego, lead_visible=lead,
                         gas_pressed=gas, long_engaged=engaged, override=override)
    last_t = tear.update(engaged and not gas, plan, last_t, tear_sm, standstill, False, v, 4, a_ego=a_ego, lead_visible=lead,
                         gas_pressed=gas, long_engaged=engaged)
    assert (race.handover_frames, race.handover_climb, race.liftoff_frames, race.gas_override) == \
           (tear.handover_frames, tear.handover_climb, tear.liftoff_frames, tear.gas_override), f"frame {k}"


def tap(cc, cs, t=0.6):
  """The driver's gas at a stop openpilot holds, then off it."""
  stop(cc, cs, 2.0)
  for _ in range(seconds(t)):
    step_long(cc, cs, long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0., radar_accel=0.9,
              standstill=True, cruise_engaged=True)


def test_stop_after_a_gas_tap_is_asked_for_at_once(cc, cs):
  """The press released the brake and the DSC takes nothing above about -0.4: long control's stopping ramp from
  zero left the car creeping on idle (route 00000207 t+276.6)."""
  tap(cc, cs)
  sent = []
  for accel in (-0.04, -0.08, -0.12, -0.16, -0.2, -0.24, -0.28, -0.32, -0.36, -0.4, -0.44, -0.48):
    sent.extend(frames(step_long(cc, cs, accel=accel, long_state=STOPPING, standstill=True, cruise_engaged=True), CRZ_INFO))
  assert cc.accel_last == pytest.approx(-1.0)
  # brake first: the request carries the panda's marker, STOPPING_2 without STOPPING
  assert all(stop_bits(dat) == (0, 1, 0) for dat in sent)


def test_gas_tap_stop_outlasts_the_stopping_state_and_the_radars_restart(cc, cs):
  """Rolling past 0.3 m/s put long control back on the plan's -0.1, and the radar's own stop then started over
  from -0.24 (route 00000207 t+276.9, t+277.2). The request stays at the stop command, with the stop bits the
  panda needs to take it under the radar's hold."""
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  for _ in range(seconds(0.3)):
    step_long(cc, cs, accel=-0.1, v_ego=0.6, cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-1.0)
  sent = []
  for _ in range(seconds(1.0)):
    sent.extend(frames(step_long(cc, cs, accel=-0.1, v_ego=0.9, radar_hold=True, radar_accel=-0.24, cruise_engaged=True), CRZ_INFO))
  assert cc.accel_last == pytest.approx(-1.0)
  assert all(stop_bits(dat) == (0, 1, 0) for dat in sent)
  assert all(accel_cmd_raw([(CRZ_INFO, dat, 0)]) == -1024 for dat in sent)


def rolling_tap_stop(cc, cs, t, **kwargs):
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  sent = []
  for _ in range(seconds(t)):
    sent.extend(frames(step_long(cc, cs, accel=-0.1, cruise_engaged=True, **kwargs), CRZ_INFO))
  return sent


def test_gas_tap_stop_adds_the_stop_bits_once_the_dsc_brakes_a_crawl(cc, cs):
  """Under STOPPING the DSC took 0.6 to 2.6 s to start on a rolling car and 0.35 s without (routes 185 on), so the
  bits wait for it, and for stock's speed for them."""
  assert all(stop_bits(d) == (0, 1, 0) for d in rolling_tap_stop(cc, cs, 0.3, v_ego=0.7, friction_braking=True))
  sent = frames(step_long(cc, cs, accel=-0.1, v_ego=0.7, friction_braking=True, cruise_engaged=True), CRZ_INFO)
  for _ in range(seconds(0.3)):
    sent = frames(step_long(cc, cs, accel=-0.1, v_ego=0.4, friction_braking=True, cruise_engaged=True), CRZ_INFO) or sent
  assert stop_bits(sent[-1]) == (1, 1, 0)
  assert cc.accel_last == pytest.approx(-1.0)


@pytest.mark.parametrize("radar_hold", [False, True])
def test_gas_tap_stop_brakes_first_only_so_long(cc, cs, radar_hold):
  sent = rolling_tap_stop(cc, cs, 3.0, v_ego=0.7, radar_hold=radar_hold, radar_accel=-0.3)
  assert all(stop_bits(d) == (0, 1, 0) for d in sent[:seconds(1.4) // 2])
  assert all(stop_bits(d) == (1, 1, 0) for d in sent[seconds(1.6) // 2:])
  assert cc.accel_last == pytest.approx(-1.0)


def test_gas_tap_stop_ends_once_the_brake_holds_the_car(cc, cs):
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
  assert cc.gas_tap_stop.active
  step_long(cc, cs, accel=-0.3, long_state=STOPPING, standstill=True, friction_braking=True, cruise_engaged=True)
  assert not cc.gas_tap_stop.active
  # and the radar's hold is the radar's again
  for _ in range(seconds(0.5)):
    step_long(cc, cs, accel=-0.3, long_state=STOPPING, standstill=True, friction_braking=True, radar_hold=True, radar_accel=-0.5,
              cruise_engaged=True)
  assert cc.accel_last == pytest.approx(-0.5)


@pytest.mark.parametrize("after", [
  dict(accel=0.5, standstill=True),                       # the lead left: the plan launches
  dict(accel=0.1, v_ego=0.4),                             # the plan creeps up
  dict(accel=-0.3, v_ego=3.0),                            # driven off, a moving car's braking is the plan's
])
def test_no_gas_tap_stop_without_a_stop_to_take_back(cc, cs, after):
  tap(cc, cs)
  for _ in range(seconds(0.5)):
    step_long(cc, cs, cruise_engaged=True, **after)
    assert not cc.gas_tap_stop.active


def test_gas_tap_stop_gives_way_to_the_plan_and_the_driver(cc, cs):
  for ending in (dict(accel=0.3, v_ego=0.6), dict(accel=-0.1, v_ego=1.2),
                 dict(long_active=False, enabled=True, long_state=OFF, gas=True, plan_accel=0., v_ego=0.6)):
    tap(cc, cs)
    step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True)
    step_long(cc, cs, accel=-0.1, v_ego=0.6, cruise_engaged=True)
    assert cc.gas_tap_stop.active
    step_long(cc, cs, cruise_engaged=True, **ending)
    assert not cc.gas_tap_stop.active, ending


def test_a_stop_without_a_press_ramps_as_before(cc, cs):
  for accel in (-0.1, -0.2, -0.3):
    step_long(cc, cs, accel=accel, long_state=STOPPING, standstill=True, cruise_engaged=True)
    assert not cc.gas_tap_stop.active
  assert cc.accel_last == pytest.approx(-0.3, abs=0.05)


def test_no_gas_tap_stop_while_the_plan_launches(cc, cs):
  """fork: a tap, then a stop the plan asks for on its way to its own launch, stays the plan's (route 0000006a t=414.7)."""
  tap(cc, cs)
  for _ in range(seconds(1.0)):
    step_long(cc, cs, accel=-0.2, long_state=STOPPING, v_ego=0.3, cruise_engaged=True, plan_speed_ahead=2.6)
    assert not cc.gas_tap_stop.active
    assert cc.accel_last > -0.5


def test_gas_tap_stop_ends_once_the_plan_means_to_go(cc, cs):
  """fork: the stop taken back is handed to the plan as soon as its speed ahead reaches STOP_SPEED."""
  tap(cc, cs)
  step_long(cc, cs, accel=-0.08, long_state=STOPPING, standstill=True, cruise_engaged=True, plan_speed_ahead=0.06)
  step_long(cc, cs, accel=-0.3, v_ego=0.4, cruise_engaged=True, plan_speed_ahead=0.06)
  assert cc.gas_tap_stop.active
  step_long(cc, cs, accel=-0.3, v_ego=0.4, cruise_engaged=True, plan_speed_ahead=STOP_SPEED)
  assert not cc.gas_tap_stop.active


def _upstream_rule(g, long_engaged, stopping, plan_accel, gas, v_ego, standstill, fb):
  return GasTapStop.update(g, long_engaged, stopping, plan_accel, gas, v_ego, standstill, fb, 0.)


@pytest.mark.parametrize("seed", range(30))
def test_gas_tap_stop_gate_invariant(seed):
  """fork, invariant: the gated filter is active exactly when the ungated (upstream) rule, run on the same frames up to
  the gate's first refusal, is active and the plan's speed ahead is under STOP_SPEED; and never while that speed
  is at or over STOP_SPEED. Checked against a reference that restates upstream's rule plus the gate."""
  rng = np.random.default_rng(seed)
  g = GasTapStop()
  ref_active, ref_since = False, 31
  for _ in range(4000):
    eng = bool(rng.random() > 0.01); stp = bool(rng.random() < 0.5); pa = float(rng.uniform(-1., 0.5))
    gas = bool(rng.random() < 0.05); v = float(rng.choice([0., 0.2, 0.4, 0.6, 0.9, 1.2])); ss = v == 0.
    fb = bool(rng.random() < 0.3); ahead = float(rng.choice([0., 0.06, 0.49, 0.5, 0.52, 2.6]))
    a = g.update(eng, stp, pa, gas, v, ss, fb, ahead)
    holds, stay, was = ss and fb, ahead < STOP_SPEED, ref_active
    ref_active = False
    if not eng: ref_since = 31
    elif gas: ref_since = 0 if v < STOP_SPEED else 31
    elif was: ref_active = (stp or pa < 0.) and v < 1.0 and not holds and stay
    elif ref_since <= 30:
      ref_since += 1
      ref_active = stp and v < STOP_SPEED and not holds and stay
    if was and not ref_active: ref_since = 31
    assert a == ref_active
    if ahead >= STOP_SPEED:
      assert not a and not g.brake_first

