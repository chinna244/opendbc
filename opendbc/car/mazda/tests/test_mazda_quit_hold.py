"""openpilot's side of the race's radar-quit hold (safety/modes/mazda_race.h): engaged only while the panda's own race
frames hold the PCM in cruise."""
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.mazda.carstate import CarState, RACE_LIVE_FRAMES

BTNS = {"CAN_OFF": 0, "CANCEL": 0, "MODE_X": 0, "MODE_Y": 0, "BIT1_INV": 0}


def cp(radar=0, pcm=1, info=None, **btns):
  return SimpleNamespace(vl={"CRZ_CTRL": {"CRZ_ACTIVE": radar}, "CRZ_INFO": {"ACC_ACTIVE": radar if info is None else info}, "PEDALS": {"ACC_ACTIVE": pcm},
                             "CRZ_BTNS": {**BTNS, **btns}})


def cs(engaged=True):
  s = CarState.__new__(CarState)
  s.quit_hold = s.quit_hold_orphan = s.quit_hold_confirmed = False
  s.quit_hold_wait = 0
  s.quit_hold_btn_age = 100
  s.cruise_enabled = engaged
  s.cruise_available = True
  s.race_in_cruise_age = 0
  return s


GEAR = structs.CarState.GearShifter


def ret(brake=False, gear=GEAR.drive, door=False, belt=False):
  return SimpleNamespace(brakePressed=brake, gearShifter=gear, doorOpen=door, seatbeltUnlatched=belt)


def test_held_only_on_the_pandas_frames():
  s = cs()
  s.update_quit_hold(cp(), ret())
  assert s.quit_hold
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  s.update_quit_hold(cp(), ret())
  assert not s.quit_hold and s.quit_hold_orphan


def test_waits_for_the_pandas_first_frame():
  # route 0000003b t+388.70: the radar's cancel read one update before the panda's held frame
  s = cs()
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  for _ in range(RACE_LIVE_FRAMES):
    s.update_quit_hold(cp(), ret())
    s.cruise_enabled = s.quit_hold
    assert s.quit_hold
  s.race_in_cruise_age = 0
  s.update_quit_hold(cp(), ret())
  assert s.quit_hold and s.quit_hold_confirmed


def test_no_panda_frames_ends_the_wait():
  s = cs()
  s.race_in_cruise_age = RACE_LIVE_FRAMES
  states = []
  for _ in range(RACE_LIVE_FRAMES + 2):
    s.update_quit_hold(cp(), ret())
    s.cruise_enabled = s.quit_hold
    states.append(s.quit_hold)
  assert states == [True] * RACE_LIVE_FRAMES + [False, False] and s.quit_hold_orphan


def test_never_from_disengaged():
  s = cs(engaged=False)
  s.update_quit_hold(cp(), ret())
  assert not s.quit_hold and not s.quit_hold_orphan


def test_the_driver_or_the_pcm_ends_it_at_once():
  for kwargs, r in ((dict(pcm=0), ret()), (dict(), ret(brake=True)), (dict(CANCEL=1), ret()), (dict(CAN_OFF=1), ret()),
                    (dict(MODE_X=1), ret()), (dict(BIT1_INV=1), ret()),
                    (dict(), ret(gear=GEAR.neutral)), (dict(), ret(gear=GEAR.reverse)), (dict(), ret(gear=GEAR.park)),
                    (dict(), ret(door=True)), (dict(), ret(belt=True))):
    s = cs()
    s.update_quit_hold(cp(), ret())
    s.update_quit_hold(cp(**kwargs), r)
    assert not s.quit_hold, kwargs


def test_the_radar_back_ends_it():
  s = cs()
  s.update_quit_hold(cp(), ret())
  s.update_quit_hold(cp(radar=1), ret())
  assert not s.quit_hold and not s.quit_hold_orphan


def test_a_pair_split_across_updates_still_holds():
  from opendbc.car.mazda.interface import CarInterface
  ci = CarInterface.__new__(CarInterface)
  s = cs()
  s.race_radar_off = False
  s.cam_laneinfo_raw = b""
  s.cam_laneinfo_stale_frames = s.auto_hold_button_age = 0
  s.turn_signal = None
  s.angle_eps = False
  ci.CS = s
  ci.CC = SimpleNamespace(can_filter=None, filter_board=None, radar_fallback=None)
  s.can_filter_state = None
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


def test_a_cancel_press_counts_for_half_a_second():
  s = cs()
  s.update_quit_hold(cp(radar=1, CANCEL=1), ret())
  for _ in range(40):
    s.update_quit_hold(cp(radar=1), ret())
  s.race_in_cruise_age = 0
  s.update_quit_hold(cp(), ret())
  assert not s.quit_hold
  for _ in range(20):
    s.update_quit_hold(cp(radar=1), ret())
  s.cruise_enabled = True
  s.update_quit_hold(cp(), ret())
  assert s.quit_hold


def test_held_while_a_faulted_radars_two_frames_disagree():
  # route 0000004f t+613.0: CRZ_CTRL still in cruise, not available, for 0.3 s after CRZ_INFO left it
  s = cs()
  s.cruise_available = False
  s.update_quit_hold(cp(radar=1, info=0), ret())
  assert s.quit_hold and s.cruise_available
  # not once the driver has ended it
  s.cruise_available = False
  s.update_quit_hold(cp(radar=1, info=0), ret(brake=True))
  assert not s.quit_hold and not s.cruise_available
