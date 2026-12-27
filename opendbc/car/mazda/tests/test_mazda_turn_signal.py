"""The driver's turn signal tap kept flashing through a lane change (turn_signal.py): the frames match the stalk's own, only
the driver's tap is repeated and only while the car moves over, openpilot sees only the driver's signal, and the real panda
accepts exactly that."""
import random

import pytest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.conftest import DBC_NAME, car_control, car_control_sp, car_params, car_params_sp
from opendbc.car.mazda.turn_signal import LEFT, RIGHT, SIDE_BITS, STALK_ADDR, create_tap
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import _initialize_mazda
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

# route 0000007f--19be956437: the stalk off, then the next frame, a left tap
REAL_OFF, REAL_LEFT = bytes.fromhex("c800c00473004600"), bytes.fromhex("c820c00552004600")
REAL_RIGHT = bytes.fromhex("c810c00364004600")  # same drive


def stalk(ctr, left=False, right=False, hazard=False):
  d = bytearray(REAL_OFF)
  d[1] = left * 0x20 | right * 0x10 | hazard * 0x04
  d[3], d[4] = ctr % 16, 0
  d[4] = (0x45 - sum(d)) & 0xFF
  return bytes(d)


def params(enabled=True, candidate=CAR.MAZDA_CX5_2022):
  CP = car_params(candidate, alpha_long=True)
  CP_SP = car_params_sp(CP, candidate, alpha_long=True)
  _initialize_mazda(CP, CP_SP, {"MazdaTurnSignalExtend": "1" if enabled else "0"})
  return CP, CP_SP


class Lamps:
  """The body as the logs show it: 3 flashes a tap, a tap while lit counts that flash, one in the dark phase adds three."""
  def __init__(self):
    self.left, self.start, self.lit = 0, None, False

  def tap(self, t):
    if self.start is None:
      self.start, self.lit = t, True
    self.left = max(self.left, 3)

  def step(self, t):
    if self.start is not None:
      if self.lit and t - self.start >= 34:
        self.lit = False
        self.left -= 1
      if t - self.start >= 68:
        self.start, self.lit = (t, True) if self.left > 0 else (None, False)
    return self.lit


class Car:
  """The real CarInterface and CarController at 100 Hz, the real panda between them and the body."""
  def __init__(self, enabled=True, answers=True, panda_mute=False):
    self.CP, self.CP_SP = params(enabled)
    self.ci = CarInterface(self.CP, self.CP_SP)
    self.packer = CANPacker(DBC_NAME)
    self.s = libsafety_py.libsafety
    self.s.set_current_safety_param_sp(self.CP_SP.safetyParam)
    self.s.set_safety_hooks(structs.CarParams.SafetyModel.mazda, int(MazdaSafetyFlags.LONG))
    self.s.init_tests()
    self.t, self.ctr, self.sw, self.answers = 0, 0, (False, False, False), answers
    self.lamps = [Lamps(), Lamps()]
    self.mute, self.returned = panda_mute, []
    self.tapped = [False, False]
    self.sent, self.refused, self.lit, self.blinker = [], [], [], []

  def body(self, sw):
    for k in (LEFT, RIGHT):
      if sw[k] and not self.tapped[k]:
        self.lamps[k].tap(self.t)
        self.lamps[1 - k].left = 0
      self.tapped[k] = sw[k]

  def step(self, sw=(False, False, False), change=None, lat=True, waiting=False):
    self.t += 1
    self.s.set_timer(self.t * 10_000)
    self.s.set_controls_allowed(lat)
    frames, self.returned = self.returned, []
    if sw != self.sw or self.t % 10 == 0:
      self.ctr += 1
      self.number = self.ctr
      frames.append((STALK_ADDR, stalk(self.ctr, *sw), 0))
      self.s.safety_rx_hook(make_msg(0, STALK_ADDR, 8, frames[-1][1]))
      self.body(sw)
      self.sw = sw
    lit = [x.step(self.t) for x in self.lamps]
    frames.append(self.packer.make_can_msg("BLINK_INFO", 0, {"LEFT_BLINK": lit[LEFT], "RIGHT_BLINK": lit[RIGHT]}))
    cs, _ = self.ci.update([(self.t * 10_000_000, [tuple(f) for f in frames])])
    self.lit.append(tuple(lit))
    self.blinker.append((cs.leftBlinker, cs.rightBlinker))
    cc, cc_sp = car_control(enabled=False, long_active=False, lat_active=lat).as_builder(), car_control_sp()
    cc.leftBlinker, cc.rightBlinker, cc_sp.zoompilot.laneChanging = \
      change == LEFT, change == RIGHT, change is not None and not waiting
    for addr, dat, bus in self.ci.apply(cc.as_reader(), cc_sp, self.t * 10_000_000)[1]:
      if addr == STALK_ADDR:
        self.number += 1  # on from the last frame on the bus
        assert dat[3] & 0xF == self.number % 16
        ok = not self.mute and bool(self.s.safety_tx_hook(make_msg(bus, addr, 8, dat)))
        self.returned.append((addr, dat, bus + (128 if ok else 192)))
        (self.sent if ok else self.refused).append((self.t, dat, bus))
        if ok and self.answers:
          self.body((bool(dat[1] & 0x20), bool(dat[1] & 0x10), False))

  def run(self, n, **kw):
    for _ in range(n):
      self.step(**kw)

  def tap(self, side, frames=20, **kw):
    self.run(frames, sw=(side == LEFT, side == RIGHT, False), **kw)

  def lit_after(self, t, side):
    return [i for i, x in enumerate(self.lit) if x[side] and i > t]


@pytest.fixture(autouse=True)
def reset_panda():
  yield
  libsafety_py.libsafety.set_current_safety_param_sp(0)


def lane_change(side=LEFT, length=430, delay=100, **kw):
  car = Car(**kw)
  car.run(30)
  car.tap(side)
  car.run(delay - 20)
  car.run(length, change=side)
  car.end = car.t
  car.run(400)
  return car


def test_tap_matches_the_stalks_own():
  assert create_tap(REAL_OFF, LEFT, 1)[1] == REAL_LEFT
  assert stalk(3, right=True) == REAL_RIGHT and stalk(5, left=True) == REAL_LEFT
  for ctr in range(16):
    for ahead in range(1, 5):
      assert create_tap(stalk(ctr), RIGHT, ahead)[1] == stalk(ctr + ahead, right=True)


def test_off_by_default_and_other_cars():
  assert not params(enabled=False)[1].flags & MazdaFlagsSP.TURN_SIGNAL_EXTEND
  assert params()[1].flags & MazdaFlagsSP.TURN_SIGNAL_EXTEND and params()[1].safetyParam & MazdaSafetyFlagsSP.TURN_SIGNAL_EXTEND
  other = next(c for c in CAR if c != CAR.MAZDA_CX5_2022)
  assert not params(candidate=other)[1].flags & MazdaFlagsSP.TURN_SIGNAL_EXTEND
  car = lane_change(enabled=False)
  assert car.ci.CS.turn_signal is None and not car.sent and not car.refused


@pytest.mark.parametrize("side", [LEFT, RIGHT])
@pytest.mark.parametrize("length", [200, 330, 430, 610])
def test_flashes_until_the_change_ends(side, length):
  car = lane_change(side, length)
  assert car.sent and not car.refused
  assert all(bus == 0 and dat[1] == SIDE_BITS[side] for _, dat, bus in car.sent)
  # a tap only as each third flash lights
  starts = [b[0] for a, b in zip(car.sent, car.sent[1:], strict=False) if b[0] - a[0] > 20]
  assert all(b - a >= 130 for a, b in zip([car.sent[0][0], *starts], starts, strict=False))
  lit = [i for i, x in enumerate(car.lit) if x[side]]
  assert max(b - a for a, b in zip(lit, lit[1:], strict=False)) <= 35  # never pauses
  assert car.end - 40 <= lit[-1] <= car.end + 175
  assert not any(x[1 - side] for x in car.lit)


def test_openpilot_sees_only_the_drivers_signal():
  with_it, without = lane_change(length=610), lane_change(length=610, enabled=False)
  assert len(with_it.lit_after(300, LEFT)) > 100 and not without.lit_after(300, LEFT)
  assert sum(a != b for a, b in zip(with_it.blinker, without.blinker, strict=True)) <= 3


def test_a_latched_stalk_stays_visible_after_a_tap_of_ours():
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(400, change=LEFT)
  assert car.ci.CS.turn_signal.masking
  t = car.t
  for i in range(400):  # the body flashes for as long as the stalk is held
    if i % 68 == 0:
      car.lamps[LEFT].tap(car.t)
    car.step(sw=(True, False, False))
  assert all(b[LEFT] for b in car.blinker[t + 5:])


def test_stalk_already_pressed_or_steering_off_is_no_tap():
  car = Car()
  car.tap(LEFT, change=LEFT)  # pressed in the first frame heard
  car.run(300, change=LEFT)
  assert not car.sent and not car.refused
  car = Car()
  car.run(30)
  car.tap(LEFT, lat=False)
  car.run(300, change=LEFT)
  assert not car.sent and not car.refused


def test_a_second_tap_counts_the_flash_it_lands_on():
  car = Car()
  car.run(30)
  car.tap(LEFT)
  while not (car.lit[-1][LEFT] and car.t > 80):
    car.run(1)
  car.tap(LEFT)
  second = car.t
  car.run(300, change=LEFT)
  assert 105 <= car.sent[0][0] - second + 20 <= 140  # two flashes on, not three


def test_an_answer_cut_short_is_not_a_refusal():
  car = Car()
  car.run(30)
  car.tap(LEFT)
  while not car.sent:
    car.step(change=LEFT)
  car.tap(RIGHT, change=LEFT)
  car.run(300)
  car.tap(LEFT)
  n = len(car.sent)
  car.run(300, change=LEFT)
  assert len(car.sent) > n and not car.ci.CS.turn_signal.ignored


def test_only_while_the_car_moves_over():
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(400)
  assert not car.sent and not car.refused
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(400, change=LEFT, waiting=True)  # a car in the blind spot, or no nudge yet
  assert not car.sent and not car.refused
  car = Car()
  car.run(400, change=LEFT)  # a change no tap started
  assert not car.sent and not car.refused
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(400, change=RIGHT)
  assert not car.sent and not car.refused


@pytest.mark.parametrize("what", ["opposite", "hazards", "steering", "latched"])
def test_ends_until_the_next_tap(what):
  car = Car()
  car.run(30)
  if what == "latched":
    car.tap(LEFT, frames=150, change=LEFT)
  else:
    car.tap(LEFT)
    car.run(180, change=LEFT)
    assert car.sent
  t = car.t
  if what == "opposite":
    car.tap(RIGHT, change=LEFT)
  elif what == "hazards":
    car.run(50, sw=(False, False, True), change=LEFT)
  elif what == "steering":
    car.run(5, lat=False, change=LEFT)
  car.run(300, change=LEFT)
  assert not [s for s in car.sent if s[0] > t] and not car.refused
  if what != "opposite":
    assert not car.ci.CS.turn_signal.ignored  # the car was not the reason
  car.run(200)
  car.tap(LEFT)
  car.run(200, change=LEFT)
  assert [s for s in car.sent if s[0] > t]


def test_a_car_that_ignores_it_is_asked_once():
  car = lane_change(answers=False)
  assert car.ci.CS.turn_signal.ignored and 0 < len(car.sent) <= 12
  n = len(car.sent)
  car.tap(LEFT)
  car.run(400, change=LEFT)
  assert len(car.sent) == n


def test_a_tap_the_panda_held_back_is_not_the_cars_refusal():
  car = lane_change(panda_mute=True)
  assert car.refused and not car.sent and not car.ci.CS.turn_signal.ignored
  car.mute = False
  car.tap(LEFT)
  car.run(300, change=LEFT)
  assert car.sent


@pytest.mark.parametrize("wait", range(60, 135, 7))
def test_the_opposite_signal_starts_afresh_for_openpilot(wait):
  """A new blinker edge needs both sides on or both off in between: a straight swap hides it from the lane-change code."""
  car = Car()
  car.run(30)
  car.tap(RIGHT)
  car.run(400, change=RIGHT)
  car.tap(RIGHT)
  car.run(wait)
  t = car.t
  car.tap(LEFT)
  car.run(100)
  one = [left != right for left, right in car.blinker[t:]]
  assert car.blinker[-1] == (True, False)
  swap = one.index(False)
  assert not any(one[swap:swap + 5])  # one of the 20 Hz lane-change code's frames at least


def test_a_change_that_never_ends_is_limited():
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(2000, change=LEFT)
  assert car.sent[-1][0] - 30 <= 802 and not car.refused
  assert car.lit_after(0, LEFT)[-1] - 30 <= 802 + 175


def test_a_new_tap_after_the_change_reaches_openpilot():
  """The driver wants another lane while openpilot's flashes still run."""
  car = Car()
  car.run(30)
  car.tap(LEFT)
  car.run(400, change=LEFT)
  car.run(20)
  assert car.lit_after(car.t - 60, LEFT) and not car.blinker[-1][LEFT]
  car.tap(LEFT)
  car.run(40)
  assert car.blinker[-1][LEFT]


def test_never_beside_the_stalks_next_frame():
  car = lane_change(length=610)
  assert all(t % 10 <= 6 for t, _, _ in car.sent)


class TestPanda:
  """The rule alone, against a sender that does not behave."""
  def setup_method(self):
    self.s = libsafety_py.libsafety
    self.init()

  def init(self, sp=MazdaSafetyFlagsSP.TURN_SIGNAL_EXTEND, param=MazdaSafetyFlags.LONG):
    self.s.set_current_safety_param_sp(sp)
    self.s.set_safety_hooks(structs.CarParams.SafetyModel.mazda, int(param))
    self.s.init_tests()
    self.at(1_000_000)
    self.s.set_controls_allowed(True)

  def at(self, t):
    self.now = t
    self.s.set_timer(t)

  def rx(self, dat, bus=0):
    self.s.safety_rx_hook(make_msg(bus, STALK_ADDR, 8, dat))

  def tx(self, dat, bus=0):
    return bool(self.s.safety_tx_hook(make_msg(bus, STALK_ADDR, 8, dat)))

  def tapped(self, side=LEFT, hold=200_000):
    self.rx(stalk(1))
    self.rx(stalk(2, left=side == LEFT, right=side == RIGHT))
    self.at(self.now + hold)
    self.rx(stalk(3, left=side == LEFT, right=side == RIGHT))
    self.rx(stalk(4))

  @pytest.mark.parametrize("side", [LEFT, RIGHT])
  def test_exact_tap_only(self, side):
    self.tapped(side)
    good = create_tap(stalk(4), side, 1)[1]
    assert self.tx(good)
    for i in range(8):
      for bit in range(8):
        self.init()
        self.tapped(side)
        bad = bytearray(good)
        bad[i] ^= 1 << bit
        assert not self.tx(bytes(bad)), (i, bit)  # the checksum
        bad[4] = 0
        bad[4] = (0x45 - sum(bad)) & 0xFF
        assert self.tx(bytes(bad)) == (i == 4 or (i == 3 and bit < 4)), (i, bit)
    assert not self.tx(stalk(5)) and not self.tx(good, bus=2) and not self.tx(create_tap(stalk(4), 1 - side, 1)[1])

  @pytest.mark.parametrize("param", [0, MazdaSafetyFlags.LONG, MazdaSafetyFlags.RADAR_RACE])
  def test_every_longitudinal_mode_and_the_param(self, param):
    good = create_tap(stalk(4), LEFT, 1)[1]
    self.init(param=param)
    self.tapped()
    assert self.tx(good)
    self.init(sp=0, param=param)
    self.tapped()
    assert not self.tx(good)

  def test_needs_a_drivers_tap(self):
    good = create_tap(stalk(4), LEFT, 1)[1]
    assert not self.tx(good)
    self.rx(stalk(4))
    assert not self.tx(good)
    self.init()
    self.rx(stalk(3, left=True))  # already pressed when first heard
    self.rx(stalk(4))
    assert not self.tx(good)
    self.init()
    self.tapped(hold=700_001)  # latched
    assert not self.tx(good)

  def test_time_and_freshness(self):
    good = create_tap(stalk(4), LEFT, 1)[1]
    for wait, ok in ((8_049_999, True), (8_050_000, False)):
      self.init()
      self.tapped()
      self.at(1_000_000 + wait)
      self.rx(stalk(4))
      assert self.tx(good) == ok
    for age, ok in ((149_999, True), (150_000, False)):
      self.init()
      self.tapped()
      self.at(self.now + age)
      assert self.tx(good) == ok

  def test_the_limit_outlasts_the_timers_wrap(self):
    self.tapped()
    for s in range(1, 4300, 4):
      self.at((1_200_000 + s * 1_000_000) % 2**32)
      self.rx(stalk(4))
      if s > 8:
        assert not self.tx(create_tap(stalk(4), LEFT, 1)[1]), s

  def test_steering_off_ends_it_for_good(self):
    good = create_tap(stalk(4), LEFT, 1)[1]
    self.tapped()
    self.s.set_controls_allowed(False)
    assert not self.tx(good)
    self.rx(stalk(4))
    self.s.set_controls_allowed(True)
    assert not self.tx(good)
    self.init()
    self.s.set_controls_allowed(False)
    self.tapped()  # a tap made before engaging
    self.s.set_controls_allowed(True)
    self.rx(stalk(4))
    assert not self.tx(good)

    self.init()
    self.rx(stalk(1))
    self.s.set_controls_allowed(False)
    self.rx(stalk(2, left=True))
    self.s.set_controls_allowed(True)  # engaged with the stalk pressed
    self.rx(stalk(4))
    assert not self.tx(good)

  @pytest.mark.parametrize("other", [{"right": True}, {"hazard": True}, {"left": True, "right": True}, {"left": True, "hazard": True}])
  def test_another_switch_ends_it(self, other):
    self.tapped()
    self.rx(stalk(3, **other))
    self.rx(stalk(4))
    assert not self.tx(create_tap(stalk(4), LEFT, 1)[1])
    assert not self.tx(stalk(5))  # nor a copy of the stalk's own frame

  def test_one_tap_is_short_and_the_next_waits(self):
    good = create_tap(stalk(4), LEFT, 1)[1]
    for wait, ok in ((299_999, True), (300_000, False)):
      self.init()
      self.tapped()
      assert self.tx(good)
      self.at(self.now + wait)
      self.rx(stalk(4))
      assert self.tx(good) == ok
    for wait, ok in ((999_999, False), (1_000_000, True)):
      self.init()
      self.tapped()
      assert self.tx(good)
      self.at(self.now + wait)
      self.rx(stalk(4))
      assert self.tx(good) == ok

  def test_any_sender_stays_inside_the_limits(self):
    """Random stalk, engagement and frames: whatever gets out repeats a tap the driver made while openpilot steered."""
    passed = 0
    for seed in range(12):
      r = random.Random(seed)
      self.init()
      lat, sw, until, ctr, sent = True, (False, False, False), 0, 0, []
      allowed, press, prev = None, 0, sw
      for i in range(1500):
        self.at(2_000_000 + i * 10_000)
        fresh = i % 10 == 0
        if i >= until:
          x = r.random()
          sw = (x > .5 and x < .75, x >= .75 and x < .93, x >= .93)
          until, fresh = i + (r.randint(10, 90) if any(sw) else r.randint(30, 700)), True
        if r.random() < .002:
          lat = not lat
          self.s.set_controls_allowed(lat)
        if not lat:
          allowed = None
        if fresh:
          ctr += 1
          self.rx(stalk(ctr, *sw))
          for k in (LEFT, RIGHT):
            if sw[k] and not prev[k]:
              allowed, press = (k if lat else None), self.now
            elif sw[k] and self.now - press > 700_000:
              allowed = None
          if sw[2]:
            allowed = None
          prev = sw
        else:
          # what the panda learns with the next frame it hears
          self.rx(stalk(ctr, *prev))
        side = r.randrange(2)
        if r.random() < .5 and self.tx(create_tap(stalk(ctr), side, r.randint(1, 15))[1]):
          assert side == allowed and lat and not any(prev) and self.now - press < 8_050_000
          sent.append(self.now)
          assert sum(t > self.now - 1_000_000 for t in sent) <= 12
          passed += 1
    assert passed > 100
