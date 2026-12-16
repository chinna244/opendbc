"""openpilot's side of the race's tight-turn hold (safety/modes/mazda_race.h): engaged only while the panda's own race
frames hold the PCM in cruise, and RES for the radar once the wheel is back."""
from types import SimpleNamespace

from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.carstate import CarState, RACE_LIVE_FRAMES
from opendbc.car.mazda.values import CarControllerParams

BTNS = {"CAN_OFF": 0, "CANCEL": 0, "MODE_X": 0, "MODE_Y": 0}


def cp(radar=0, pcm=1, set_allowed=1, **btns):
  return SimpleNamespace(vl={"CRZ_CTRL": {"CRZ_ACTIVE": radar}, "PEDALS": {"ACC_ACTIVE": pcm},
                             "CRZ_BTNS": {**BTNS, **btns}, "CRZ_INFO": {"ACC_SET_ALLOWED": set_allowed}})


def cs(engaged=True):
  s = CarState.__new__(CarState)
  s.turn_hold = s.turn_hold_orphan = s.radar_set_allowed = s.turn_hold_confirmed = False
  s.turn_hold_wait = 0
  s.turn_hold_btn_age = 100
  s.cruise_enabled = engaged
  s.race_in_cruise_age = 0
  return s


def ret(brake=False, angle=-396., v=1.5):
  return SimpleNamespace(brakePressed=brake, steeringAngleDeg=angle, vEgoRaw=v)


def test_held_only_on_the_pandas_frames():
  s = cs()
  s.update_turn_hold(cp(), ret())
  assert s.turn_hold
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  s.update_turn_hold(cp(), ret())
  assert not s.turn_hold and s.turn_hold_orphan


def test_waits_for_the_pandas_first_frame():
  # route 0000003b t+388.70: the radar's cancel read one update before the panda's held frame
  s = cs()
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  for _ in range(RACE_LIVE_FRAMES):
    s.update_turn_hold(cp(), ret())
    s.cruise_enabled = s.turn_hold
    assert s.turn_hold
  s.race_in_cruise_age = 0
  s.update_turn_hold(cp(), ret())
  assert s.turn_hold and s.turn_hold_confirmed


def test_no_panda_frames_ends_the_wait():
  s = cs()
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  states = []
  for _ in range(RACE_LIVE_FRAMES + 2):
    s.update_turn_hold(cp(), ret())
    s.cruise_enabled = s.turn_hold
    states.append(s.turn_hold)
  assert states == [True] * RACE_LIVE_FRAMES + [False, False] and s.turn_hold_orphan


def test_never_from_disengaged():
  s = cs(engaged=False)
  s.update_turn_hold(cp(), ret())
  assert not s.turn_hold and not s.turn_hold_orphan


def test_the_driver_or_the_pcm_ends_it_at_once():
  for kwargs, r in ((dict(pcm=0), ret()), (dict(), ret(brake=True)), (dict(CANCEL=1), ret()), (dict(CAN_OFF=1), ret()),
                    (dict(MODE_X=1), ret())):
    s = cs()
    s.update_turn_hold(cp(), ret())
    s.update_turn_hold(cp(**kwargs), r)
    assert not s.turn_hold, kwargs


def test_the_radar_back_ends_it():
  s = cs()
  s.update_turn_hold(cp(), ret())
  s.update_turn_hold(cp(radar=1), ret())
  assert not s.turn_hold and not s.turn_hold_orphan


def _cc_cs(angle, hold=True, set_allowed=True, standstill=False, enabled=True):
  cc = CarController.__new__(CarController)
  cc.turn_hold_res_frames = 0
  CS = SimpleNamespace(turn_hold=hold, turn_hold_confirmed=hold, radar_set_allowed=set_allowed,
                       out=SimpleNamespace(standstill=standstill, steeringAngleDeg=angle))
  return cc, SimpleNamespace(enabled=enabled), CS


def test_res_once_the_wheel_is_back():
  lim = CarControllerParams.TURN_HOLD_RES_ANGLE
  for angle, kw, want in ((lim + 1, {}, False), (-(lim - 1), {}, True), (0, dict(hold=False), False),
                          (0, dict(set_allowed=False), False), (0, dict(standstill=True), False), (0, dict(enabled=False), False)):
    cc, CC, CS = _cc_cs(angle, **kw)
    assert cc.turn_hold_resume(CC, CS) == want, (angle, kw)


def test_res_pressed_0_2_s_each_second():
  cc, CC, CS = _cc_cs(0)
  presses = [cc.turn_hold_resume(CC, CS) for _ in range(300)]
  assert sum(presses) == 60 and all(presses[:20]) and not any(presses[20:100])


def test_a_pair_split_across_updates_still_holds():
  from opendbc.car.mazda.interface import CarInterface
  ci = CarInterface.__new__(CarInterface)
  s = cs()
  s.race_radar_off = False
  s.cam_laneinfo_raw = b""
  s.cam_laneinfo_stale_frames = s.auto_hold_button_age = 0
  s.angle_eps = False
  ci.CS = s
  off = bytes([0x01, 0xff, 0xe3, 0xff, 0xd4, 0x81, 0x09, 0xc0])
  ours = bytes([0x01, 0xff, 0xe2, 0x4c, 0x26, 0x81, 0x0a, 0x00])
  import opendbc.car.interfaces as ifs
  orig = ifs.CarInterfaceBase.update
  ifs.CarInterfaceBase.update = lambda self, p: None
  try:
    ci.update([(0, [(0x21B, off, 0)])])
    ci.update([(1, [(0x21B, ours, 128)])])
    assert s.race_in_cruise_age == 0
    # the panda's frame listed ahead of the radar's in one update (route 0000003b t+388.70)
    s.race_radar_off, s.race_in_cruise_age = False, 3
    ci.update([(2, [(0x21B, ours, 128), (0x21B, off, 0)])])
    assert s.race_in_cruise_age == 0
    # normal racing never reads as a hold
    on = bytes([0x01, 0xff, 0xe2, 0xa9, 0x66, 0x81, 0x07, 0x87])
    s.race_radar_off, s.race_in_cruise_age = False, 3
    ci.update([(3, [(0x21B, ours, 128), (0x21B, on, 0)])])
    assert s.race_in_cruise_age == 4
  finally:
    ifs.CarInterfaceBase.update = orig


def test_no_wait_where_the_panda_cannot_hold():
  # route 0000003a t+2750.88: the radar ended cruise at 9.8 m/s, wheel straight
  for r in (ret(angle=0., v=9.8), ret(angle=-396., v=6.), ret(angle=-300., v=1.5)):
    s = cs()
    s.race_in_cruise_age = RACE_LIVE_FRAMES
    s.update_turn_hold(cp(), r)
    assert not s.turn_hold


def test_a_cancel_press_counts_for_half_a_second():
  s = cs()
  s.update_turn_hold(cp(radar=1, CANCEL=1), ret())
  for _ in range(40):
    s.update_turn_hold(cp(radar=1), ret())
  s.race_in_cruise_age = 0
  s.update_turn_hold(cp(), ret())
  assert not s.turn_hold
  for _ in range(20):
    s.update_turn_hold(cp(radar=1), ret())
  s.cruise_enabled = True
  s.update_turn_hold(cp(), ret())
  assert s.turn_hold


def test_no_res_in_the_wait():
  cc, CC, CS = _cc_cs(0)
  CS.turn_hold_confirmed = False
  assert not any(cc.turn_hold_resume(CC, CS) for _ in range(5))
