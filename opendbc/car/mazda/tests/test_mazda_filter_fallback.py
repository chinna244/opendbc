"""fork: the Smart CAN Filter handing over to openpilot standing in for the radar when its board drops out (filter_fallback.py), in
a closed loop with the real panda safety code and a simulated board, radar and PCM. No dropout was ever recorded."""
import random

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.mazda.filter_fallback import TAKEOVERS, FilterFallback
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.radar_fallback import FallbackState
from opendbc.car.mazda.tests.radar_fallback_sim import RADAR_ADDRS, Loop, Pcm
from opendbc.car.mazda.tests.test_mazda_can_filter import filter_params
from opendbc.car.mazda.tests.test_mazda_radar_fallback import MAIN, SET, TOUCHES, Drive
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP

CRUISE = (0x21b, 0x21c)


class BoardLoop(Loop):
  """dead: nothing passes either way. passthrough: reset or released, everything passes. mute: it filters and says nothing."""
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.board, self.mode, self.age = "ok", False, 0
    self.status_ms = 0

  def _tx(self, addr, dat, bus):
    answers, before, silent = self.answers, len(self.refused), self.radar_silent
    self.answers = answers and self.board != "dead"  # the radar only hears what the board passes
    super()._tx(addr, dat, bus)
    self.answers = answers
    if addr == 0x764 and dat[:3] == b"\x02\x10\x02":
      self.radar_silent = silent  # not before it answers
    if addr == 0x2a0 and len(self.refused) == before and self.board in ("ok", "mute"):
      self.mode = bool(dat[5] & 1)
      self.status_ms = 0

  def step(self, frames, v_kph, driver_off=False, ms=10):
    filtering = self.mode and self.board in ("ok", "mute")
    out = []
    for f in frames:
      if f[2] == 0 and f[0] in RADAR_ADDRS and (self.board == "dead" or (filtering and f[0] in CRUISE)):
        continue
      out.append(f)
    self.status_ms -= ms
    if self.board in ("ok", "passthrough") and self.status_ms <= 0:
      self.status_ms = 200
      out.append((0x2a8, bytes(7) + bytes([0x60 if filtering else 0]), 0))
    return super().step(out, v_kph, driver_off, ms)

  def _rx(self, addr, dat, bus):
    super()._rx(addr, dat, bus)
    if addr == 0x76c:
      self.radar_silent |= dat[:3] == b"\x06\x50\x02"
      self.wire.append((self.t, "car", addr, bytes(dat), bus))

  def check_one_master(self, since):
    """openpilot sends no cruise frame from the read that brings one of the radar's until the radar has acknowledged going silent.
    One in the 100 ms after that was on its way (STRAY_FRAMES)."""
    heard, acked = None, -1000
    for t, who, addr, dat, _ in self.wire:
      if t <= since:
        continue
      if who == "car" and addr in CRUISE and t - acked >= 110:
        heard = t if heard is None else heard
      elif who == "car" and addr == 0x76c and dat[:3] == b"\x06\x50\x02":
        heard, acked = None, t
      elif who == "op" and addr in CRUISE:
        assert heard is None, (t, heard)


class FilterDrive(Drive):
  def __init__(self, **pcm):
    CP, CP_SP = filter_params()
    assert CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK and CP_SP.flags & MazdaFlagsSP.CAN_FILTER
    self.answers, ack_reads = pcm.pop("answers", True), pcm.pop("ack_reads", 1)
    self.loop = BoardLoop(CP, CP_SP, Pcm(kph=110., active=False, **pcm), self.answers, ack_reads=ack_reads)
    self.pk = CANPacker("mazda_2017")
    self.names = [s.name for s in CarInterface(CP, CP_SP).can_parsers[Bus.pt].message_states.values()
                  if s.name not in ("CRZ_INFO", "CRZ_CTRL", "RADAR_UDS_RESPONSE", "NAV_SPEED_LIMIT")]
    self.names += [n for n in ("STEER", "BLINK_INFO", "CRZ_BTNS", "PEDALS", "ENGINE_DATA", "WHEEL_SPEEDS", "CRZ_EVENTS", "GEAR",
                               "STEER_TORQUE", "STEER_RATE", "SEATBELT", "DOORS", "BSM") if n not in self.names]
    self.n = self.ctr = 0
    self.kph, self.fault, self.radar_acc = 100., False, False
    self.btn, self.brake, self.gas = {}, False, 0
    self.run(150)
    self.press(**SET)
    self.run(100)
    assert self.on(), self.last
    self.loop.pcm.kph = 110.  # the driver's speed, above the car's
    self.run(30)
    self.t0 = self.loop.t

  @property
  def fb(self):
    return self.loop.fallback

  def frames(self):
    self.radar_acc = self.loop.pcm.active  # the radar follows the PCM (RADAR_ENGAGED, route 74)
    out = super().frames()
    if self.n % 10 == 0:
      out += [(a, bytes(8), 0) for a in range(0x361, 0x367)]
    return out

  def lose(self, board):
    self.loop.board = board
    self.loop.status_ms = 0
    self.loop.fault_at = self.loop.t
    return self

  def since(self):
    return [x for x in self.loop.log if x["t"] > self.t0]

  def refused(self):
    """By the panda since the board was lost, the steering frames of a car that is not steering apart."""
    return [r for r in self.loop.refused if r[0] > self.t0 and r[1] not in (0x243, 0x440)]

  def sent(self, addr):
    return [w for w in self.loop.wire if w[1] == "op" and w[2] == addr and w[0] > self.t0]


def never_dropped(d):
  return all(x["op"] and x["pcm"] and x["panda"] and x["valid"] and not x["fault"] for x in d.since())


@pytest.mark.parametrize("ack_reads", (1, 2, 5))
def test_a_reset_board_costs_no_cruise(ack_reads):
  d = FilterDrive(ack_reads=ack_reads)
  d.lose("passthrough").run(600)
  assert never_dropped(d) and d.fb.state == FallbackState.OFF and d.last["silent"] and d.last["aeb_off"]
  assert d.alerts() == ["restarting", "cameraOnly"] and not d.loop.CI.CC.stock_ecu_lost
  assert d.loop.gaps(d.t0, d.loop.t) <= 60 and not d.refused()
  d.loop.check_one_master(d.t0)


def test_a_dead_board_costs_no_cruise():
  d = FilterDrive()
  d.lose("dead").run(600)
  assert never_dropped(d) and d.fb.state == FallbackState.SEVERED and d.last["aeb_off"]
  assert d.alerts() == ["restarting", "cameraOnly"] and not d.loop.CI.CC.stock_ecu_lost
  assert d.loop.gaps(d.t0, d.loop.t) <= 30 and not d.refused()
  assert {w[2] for w in d.loop.wire if w[4] == 2} >= {0x499, *range(0x361, 0x367)}


@pytest.mark.parametrize("dead", (40, 60, 90, 120, 200, 700))
def test_a_dead_board_that_comes_back(dead):
  d = FilterDrive()
  d.lose("dead").run(dead)
  d.lose("passthrough").run(600)
  assert never_dropped(d) and d.fb.state == FallbackState.OFF and not d.refused()
  d.loop.check_one_master(d.t0)


def test_a_board_that_only_goes_quiet_is_released_and_the_radar_silenced():
  d = FilterDrive()
  d.lose("mute").run(600)
  assert never_dropped(d) and d.fb.state == FallbackState.OFF
  asked = min(t for t, *_ in d.sent(0x764))
  assert not [w for w in d.sent(0x361) if w[0] <= asked + 5], "beside the radar's own, which it lets through"
  d.loop.check_one_master(d.t0)


@pytest.mark.parametrize("main_drops", (True, False))
def test_a_dropped_cruise_comes_back_at_its_speed(main_drops):
  d = FilterDrive(main_drops=main_drops)
  d.loop.pcm.drop_ms = 80
  d.lose("passthrough").run(700)
  assert d.on() and 0 < sum(10 for x in d.since() if not x["pcm"]) <= 500
  assert abs(d.loop.pcm.kph - 110) < 1.7 and d.loop.pcm.main_toggles == int(main_drops)
  assert d.alerts()[-1] == "cameraOnly"
  d.loop.check_one_master(d.t0)


def test_a_radar_that_does_not_answer_gets_the_car_and_its_cruise_is_cancelled():
  d = FilterDrive(answers=False)
  d.lose("passthrough")
  d.run(45)
  assert not d.last["op"] and d.loop.CI.CC.stock_ecu_lost and d.last["alert"] == "none"
  d.run(100)
  assert not d.last["pcm"], "the car drove on in its own cruise"
  assert not d.fb.cancel_wanted
  d.loop.check_one_master(d.t0)
  # and the car's own cruise is the driver's again
  n = len(d.sent(0x9d))
  d.press(**SET)
  d.run(200)
  assert d.last["pcm"] and not d.last["op"] and len(d.sent(0x9d)) == n


def test_no_cancel_while_the_radar_brakes(monkeypatch):
  d = FilterDrive(answers=False)
  monkeypatch.setattr(type(d.loop.CI.CS), "friction_braking", property(lambda _: True, lambda *_: None), raising=False)
  d.lose("passthrough").run(150)
  assert d.fb.cancel_wanted and not d.sent(0x9d)


@pytest.mark.parametrize("board", ("passthrough", "dead", "mute"))
def test_a_loss_without_openpilot_driving_takes_nothing(board):
  d = FilterDrive()
  d.press(**TOUCHES["cancel"])
  d.run(100)
  assert not d.last["op"]
  d.lose(board).run(300)
  assert d.fb.state == FallbackState.IDLE and not d.sent(0x764) and d.loop.CI.CC.stock_ecu_lost


@pytest.mark.parametrize("board", ("passthrough", "dead"))
@pytest.mark.parametrize("what", ("brake", "cancel", "main"))
@pytest.mark.parametrize("after", (0, 1, 2, 3, 5, 10, 48, 52, 60, 75, 150))
def test_the_driver_at_any_moment(board, what, after):
  d = FilterDrive()
  d.lose(board).run(after)
  if what == "brake":
    d.brake, d.loop.pcm.active = True, False
    d.run(30)
    d.brake = False
  else:
    d.press(**TOUCHES[what])
  d.run(100)
  assert not d.last["op"] and not d.last["pcm"] and not d.last["panda"], "openpilot brought back a cruise the driver ended"
  d.loop.check_one_master(d.t0)


@pytest.mark.parametrize("board", ("passthrough", "dead"))
def test_set_after_a_brake_drives_on_the_camera(board):
  d = FilterDrive()
  d.lose(board).run(200)
  d.brake, d.loop.pcm.active = True, False
  d.run(30)
  d.brake = False
  d.run(50)
  assert not d.last["op"]
  d.press(**SET)
  d.run(50)
  assert d.on()


def test_main_off_gives_the_radar_back_and_the_drive_stays_without_openpilots_cruise():
  d = FilterDrive()
  d.lose("passthrough").run(200)
  d.press(**MAIN)
  d.run(1500)
  assert not d.last["silent"] and d.fb.state == FallbackState.IDLE and d.loop.CI.CC.can_filter is not None
  assert not any(x["fault"] for x in d.since()) and d.loop.CI.CC.stock_ecu_lost
  back = next(x["t"] for x in d.since() if x["silent"]) and next(i for i, x in enumerate(d.since()) if i > 300 and not x["silent"])
  assert all(x["aeb_off"] for x in d.since()[back + 5:back + 1000]), "its AEB is still starting"
  d.press(**MAIN)
  d.run(1500)
  assert not d.last["aeb_off"] and d.last["ecu"] == "restored"
  d.press(**SET)
  d.run(100)
  assert d.last["pcm"] and not d.last["op"]
  assert not [w for w in d.sent(0x21b) if w[0] > d.loop.t - 10000]


def test_a_flapping_board_is_given_up():
  d = FilterDrive()
  for _ in range(TAKEOVERS + 2):
    d.lose("dead").run(100)
    d.loop.radar_silent = False  # its session times out behind the dead board
    d.lose("passthrough").run(300)
  assert d.fb.takeovers == TAKEOVERS and d.fb.state == FallbackState.IDLE and not d.last["op"] and not d.last["pcm"]
  d.loop.check_one_master(d.t0)


def test_a_hand_back_ends_the_stand_in(monkeypatch):
  d = FilterDrive()
  d.lose("dead").run(200)
  assert d.loop.CI.CC.stock_ecu_state == "ready"
  apply = d.loop.CI.apply

  def handing_back(CC, CC_SP, now):
    CC_SP.stockEcuHandBack = True
    return apply(CC, CC_SP, now)
  monkeypatch.setattr(d.loop.CI, "apply", handing_back)
  d.run(5)
  n = len(d.sent(0x21b))
  d.run(50)
  assert not d.loop.CI.CC.filter_bridging and d.loop.CI.CC.stock_ecu_state != "ready" and len(d.sent(0x21b)) == n


def test_a_radar_frame_on_its_way_at_the_answer():
  d = FilterDrive()
  d.lose("passthrough").run(100, until=lambda: d.fb.state == FallbackState.OFF)
  d.loop.radar_silent = False
  d.run(3)
  d.loop.radar_silent = True
  d.run(300)
  assert never_dropped(d) and d.fb.state == FallbackState.OFF and d.fb.takeovers == 1


@pytest.mark.parametrize("before", (1, 5, 20))
def test_a_press_just_before_the_loss_is_the_drivers(before):
  d = FilterDrive()
  frame = d.loop.pcm.frame
  d.loop.pcm.frame = lambda t, addr, dat, v: None if addr == 0x9d else frame(t, addr, dat, v)  # a car slow to take the press
  d.press(frames=10, **TOUCHES["main"])
  assert d.last["pcm"] and d.fb.engaged
  d.run(before)
  asked = len(d.sent(0x764))
  d.lose("passthrough").run(20)
  assert len(d.sent(0x764)) == asked and d.fb.state == FallbackState.IDLE


@pytest.mark.parametrize("start", (0, 5, 10, 20, 28, 33))
@pytest.mark.parametrize("button", ("set", "minus", "res"))
def test_no_press_keeps_the_car_in_its_own_cruise(start, button):
  d = FilterDrive(answers=False)
  d.lose("passthrough").run(start)
  d.press(frames=25, **{"set": SET, "minus": {"SET_M": 1, "SET_M_INV": 0}, "res": {"RES": 1, "RES_INV": 0}}[button])
  d.run(150)
  assert not d.last["op"] and not d.last["pcm"]


@pytest.mark.parametrize("kph", (90., 110.))
@pytest.mark.parametrize("after", (3, 5, 20, 60, 100))
def test_the_drivers_speed_outlasts_a_second_return(kph, after):
  d = FilterDrive()
  d.loop.pcm.kph = kph  # the car does 100, which openpilot's SET takes
  d.run(30)
  d.loop.pcm.drop_ms = 80
  d.lose("passthrough").run(200, until=lambda: d.fb.came_back)
  assert d.fb.came_back
  d.run(after)
  back = d.loop.t
  d.loop.radar_silent = False
  d.run(900)
  assert d.on() and d.fb.takeovers == 2 and abs(d.loop.pcm.kph - kph) < 1.7
  assert all(abs(x["set_kph"] - kph) < 1.7 for x in d.loop.log if x["t"] > back)


def test_a_return_before_openpilot_is_back_in_ends_it_aloud():
  d = FilterDrive()
  d.loop.pcm.drop_ms = 80
  d.lose("passthrough").run(200, until=lambda: d.fb.came_back)
  d.loop.radar_silent = False
  d.run(100)
  assert d.fb.state == FallbackState.IDLE and not d.last["pcm"] and not d.last["op"] and d.loop.CI.CC.stock_ecu_lost


def test_the_drivers_press_in_a_second_return_stands():
  d = FilterDrive()
  d.loop.pcm.kph = 90.
  d.run(30)
  d.loop.pcm.drop_ms = 80
  d.loop.ack_reads = 1
  d.lose("passthrough").run(200, until=lambda: d.fb.came_back)
  d.run(5)
  d.loop.radar_silent, d.loop.ack_reads = False, 10
  d.run(5, until=lambda: d.fb.state == FallbackState.ASKED)
  assert d.fb.state == FallbackState.ASKED
  d.press(frames=12, **SET)  # the wheel sends its buttons at 10 Hz
  d.run(300)
  assert d.on() and d.loop.pcm.kph > 99 and d.last["set_kph"] == pytest.approx(d.loop.pcm.kph, abs=.1)


@pytest.mark.parametrize("restarted", (True, False))
@pytest.mark.parametrize("engaged", (True, False))
def test_the_aeb_marker_behind_a_dead_board(engaged, restarted):
  d = FilterDrive()
  if not engaged:
    d.press(**TOUCHES["cancel"])
    d.run(100)
  assert not d.last["aeb_off"]
  d.lose("dead").run(100)
  assert d.last["aeb_off"]
  if engaged:
    d.press(**TOUCHES["cancel"])
    d.loop.CI.CC.radar_fallback.give_up("hand-back")
  n = len(d.loop.log)
  d.run(500)
  assert all(x["aeb_off"] for x in d.loop.log[n:])
  every = d.frames

  def no_set():  # a radar that starts withholds SET for 12 s
    d.fault = True
    out = every()
    d.fault = False
    return out
  if restarted:
    d.frames = no_set
  d.lose("passthrough").run(1000 if restarted else 5)
  assert not d.last["op"] and all(x["aeb_off"] for x in d.loop.log[n:]) == restarted
  d.run(300)
  assert not d.last["aeb_off"]


def test_a_radar_without_tracks_behind_a_good_board_is_not_called_off():
  d = FilterDrive()
  every = d.frames
  d.frames = lambda: [f for f in every() if f[0] not in range(0x361, 0x367)]  # the G46L sends none
  d.run(200)
  assert d.on() and not any(x["aeb_off"] for x in d.since())


def test_a_silenced_radar_counts_as_starting_whatever_it_allows():
  d = FilterDrive()
  d.lose("passthrough").run(100)
  assert d.fb.state == FallbackState.OFF
  d.press(**TOUCHES["cancel"])
  d.loop.radar_silent = False
  n = len(d.loop.log)
  d.run(1000)
  assert all(x["aeb_off"] for x in d.loop.log[n:])


def test_a_silenced_radar_cut_off_as_it_starts_is_still_starting():
  d = FilterDrive()
  d.lose("passthrough").run(100)
  d.press(**TOUCHES["cancel"])
  d.loop.radar_silent = False
  d.run(100)
  n = len(d.loop.log)
  d.lose("dead").run(100)
  d.lose("passthrough").run(900)
  assert d.loop.CI.CS.stock_set_allowed and all(x["aeb_off"] for x in d.loop.log[n:])


def test_a_cut_off_radar_silenced_as_it_comes_back_is_starting_after_it():
  d = FilterDrive()
  d.lose("dead").run(100)
  every = d.frames
  d.frames = lambda: [f for f in every() if f[0] != 0x21b]  # heard, and not yet whether it allows SET
  d.lose("passthrough").run(100)
  assert d.fb.state == FallbackState.OFF
  d.frames = every
  d.press(**TOUCHES["cancel"])
  d.loop.radar_silent = False
  n = len(d.loop.log)
  d.run(1000)
  assert not d.last["silent"] and all(x["aeb_off"] for x in d.loop.log[n:])


def test_what_the_radar_allowed_before_it_was_cut_off_says_nothing():
  d = FilterDrive()
  d.press(**TOUCHES["cancel"])
  d.run(100)
  d.loop.CI.CS.stock_radar_seen = d.loop.CI.CS.stock_set_allowed = True  # from before the board filtered
  d.lose("dead").run(100)
  every = d.frames
  d.frames = lambda: [f for f in every() if f[0] not in CRUISE]
  n = len(d.loop.log)
  d.lose("passthrough").run(300)
  assert all(x["aeb_off"] for x in d.loop.log[n:])


def test_a_live_radar_behind_a_lost_board_keeps_its_aeb():
  d = FilterDrive()
  d.press(**TOUCHES["cancel"])
  d.run(100)
  d.lose("passthrough").run(300)
  assert not any(x["aeb_off"] for x in d.since())


def test_an_answer_after_the_driver_braked():
  """The radar has gone silent by then: openpilot stands in for it, and no loss is said on the way."""
  d = FilterDrive(ack_reads=6)
  lost = []
  d.lose("passthrough").run(3)
  d.brake, d.loop.pcm.active = True, False
  d.run(20, until=lambda: lost.append(d.loop.CI.CC.stock_ecu_lost))
  assert d.fb.state == FallbackState.OFF and not any(lost) and not d.last["op"]


def test_a_brake_before_the_board_is_known_dead():
  d = FilterDrive()
  d.lose("dead").run(100, until=lambda: d.fb.state == FallbackState.ASKED)
  d.run(5)
  d.brake, d.loop.pcm.active = True, False
  d.run(20)
  assert d.fb.state == FallbackState.IDLE and d.loop.CI.CC.stock_ecu_lost


def test_the_radars_other_frames_are_not_doubled():
  fb = FilterFallback()
  fb.engaged = True
  fb.receive([], lost=True)
  assert fb.standing_in and fb.radar_absent
  fb.receive([(0, [(0x363, bytes(8), 0)])])
  assert fb.standing_in and not fb.radar_absent
  fb.receive([(0, [(0x21c, bytes(8), 0)])])
  assert not fb.standing_in


def test_no_presses_with_the_radar_cut_off():
  d = FilterDrive()
  d.lose("dead").run(90)
  d.loop.pcm.active = False
  d.run(300)
  assert not d.last["op"] and not d.sent(0x9d) and not [r for r in d.refused() if r[1] == 0x9d]


ALL_BUTTONS = {**TOUCHES, "minus": {"SET_M": 1, "SET_M_INV": 0}, "res": {"RES": 1, "RES_INV": 0}}


@pytest.mark.parametrize("touch", ("gas", "set", "minus", "res", "less", "tja", "own"))
@pytest.mark.parametrize("board, answers", (("passthrough", False), ("passthrough", True), ("dead", True)))
def test_the_asking_always_ends(touch, board, answers):
  """Whatever else is touched as the car drops cruise in it; and openpilot never drives beside a radar that is heard."""
  d = FilterDrive(answers=answers, ack_reads=20)
  d.lose(board).run(100, until=lambda: d.fb.state == FallbackState.ASKED)
  if touch == "gas":
    d.gas = 200
  elif touch == "own":
    d.loop.no_entry = True
  else:
    d.btn = ALL_BUTTONS[touch]
  d.run(12)
  d.loop.pcm.active = False
  d.run(12)
  d.gas, d.btn, d.loop.no_entry = 0, {}, False
  d.run(100)
  assert d.fb.state != FallbackState.ASKED
  d.press(**SET)
  d.run(100)
  assert d.last["op"] == answers
  d.lose("passthrough").run(300)
  assert d.last["op"] == answers and (not answers or d.fb.state == FallbackState.OFF)
  d.loop.check_one_master(d.t0)


@pytest.mark.parametrize("what", ("cancel", "main"))
def test_the_driver_ends_the_asking_after_the_drop_too(what):
  d = FilterDrive(answers=False)
  d.lose("passthrough").run(3)
  d.gas, d.loop.pcm.active = 200, False
  d.run(3)
  assert d.fb.state == FallbackState.ASKED and not d.fb.episode
  d.btn = TOUCHES[what]
  d.run(12)
  assert d.fb.state == FallbackState.IDLE


@pytest.mark.parametrize("late", range(6))
@pytest.mark.parametrize("drop_ms", (80, 500, 1000))
def test_openpilots_own_set_does_not_outlive_it(late, drop_ms):
  d = FilterDrive()
  d.loop.pcm.drop_ms = drop_ms
  d.lose("passthrough").run(300, until=lambda: any(w[3][0] == 0x10 for w in d.sent(0x9d)))
  d.run(late)
  assert not d.last["op"]
  d.loop.radar_silent = False
  d.run(150)
  assert d.fb.state == FallbackState.IDLE and not d.last["op"] and not d.last["pcm"]


@pytest.mark.parametrize("ack_reads", range(26, 50))
def test_an_answer_around_the_giving_up(ack_reads):
  d = FilterDrive(ack_reads=ack_reads)
  went = []
  d.loop.pcm.tick = lambda *_: None  # it keeps its cruise through the wait
  d.lose("passthrough").run(60, until=lambda: went.append(d.last["op"]) or d.fb.state == FallbackState.OFF)
  drove = d.last["op"]
  assert drove == all(went)
  d.run(10)
  del d.loop.pcm.tick
  d.run(150)
  assert d.last["op"] == drove, "openpilot cancelled the cruise it had kept"
  assert d.fb.state == FallbackState.OFF and d.last["op"] == d.last["pcm"] and not d.fb.cancel_wanted
  assert d.last["alert"] == ("cameraOnly" if d.last["op"] else "pressSet")
  if not d.last["op"]:
    assert "cameraOnly" not in d.alerts()
  d.press(**SET)
  d.run(50)
  assert d.on()


@pytest.mark.parametrize("seed", range(40))
def test_fuzz(seed):
  """Any order of board states, everything the driver can touch, openpilot's own disengagements, drops and late answers: one master,
  the asking always over in time, openpilot never driving beside a radar that is heard, nothing the driver ended coming back, and no car
  left in a cruise openpilot says is lost."""
  rng = random.Random(seed)
  d = FilterDrive(answers=rng.random() < .8, ack_reads=rng.choice((1, 1, 2, 4, 20, 31, 60)))
  ended, own, asking, beside, left = False, False, 0, 0, 0

  def run(n):
    nonlocal own, asking, beside, left
    for _ in range(n):
      d.run(1)
      x = d.last
      assert not (ended and x["op"])
      asking = asking + 1 if d.fb.state == FallbackState.ASKED else 0
      assert asking <= 32
      heard = any(w[1] == "car" and w[2] == 0x21b and w[0] >= x["t"] - 10 for w in d.loop.wire[-60:])
      beside = beside + 1 if heard and x["op"] else 0
      assert beside <= 34
      lost = d.loop.CI.CC.stock_ecu_lost
      own &= x["pcm"] or not d.loop.log[-2]["pcm"]  # until the cruise it started ends
      left = left + 1 if lost and x["pcm"] and not own else 0
      assert left < 60

  for _ in range(40):
    op = rng.random()
    if op < .3:
      d.lose(rng.choice(("dead", "passthrough", "mute")))
    elif op < .4:
      d.loop.radar_silent = False
    elif op < .5:
      d.loop.pcm.drop_ms = rng.choice((0, 50, 100, 500))
    elif op < .55:
      d.loop.no_entry = True
      run(rng.choice((1, 5, 20)))
      d.loop.no_entry = False
    elif op < .62:
      d.gas = 200
      run(rng.choice((5, 30)))
      d.gas = 0
    elif op < .75:
      what = rng.choice(("brake", "cancel", "main", "less", "more", "tja", "minus", "res"))
      if what == "brake":
        d.brake, d.loop.pcm.active = True, False
        run(20)
        d.brake = False
      elif what != "main" or d.loop.pcm.armed:
        own |= what in ("minus", "res") and d.loop.CI.CC.stock_ecu_lost
        ended &= what not in ("minus", "res")
        d.btn = ALL_BUTTONS[what]
        run(20)
        d.btn = {}
        run(10)
      if what in ("brake", "cancel", "main") and not d.loop.pcm.active:
        ended = True
    elif op < .85:
      if not d.loop.pcm.armed:
        d.press(**MAIN)
      ended, own = False, d.loop.CI.CC.stock_ecu_lost
      d.btn = SET
      run(20)
      d.btn = {}
    run(rng.choice((1, 3, 10, 40, 100)))
  d.loop.check_one_master(d.t0)
