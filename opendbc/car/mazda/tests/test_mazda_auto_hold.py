"""Auto Hold turned on once per ignition (auto_hold.py): the frames match the car's own presses, the press goes
out belted with the doors closed and the status off, is retried until the car takes it, and the real panda
accepts exactly that and nothing else."""
import pytest

from opendbc.car import Bus, structs
from opendbc.car.mazda.auto_hold import BUTTON_ADDR, PRESS_FRAMES_MAX, RETRY_FRAMES, SETTLE_FRAMES, STARTUP_FRAMES, STATUS_ADDR, create_press
from opendbc.car.mazda.carcontroller import CarController
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.conftest import DBC_NAME, car_control, car_control_sp, car_params, car_params_sp, car_state, \
  mazda_car_state, set_car_state
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import _initialize_mazda
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

# The car's own presses, the last released frame and the first pressed one after it: route 0000002a--e60079a093
# t=21.42, then 00000038--3788a953d1 t=6.14 and 38.71 (parking brake on) and t=24.14 (off).
REAL_PAIRS = [("0000a640d00c0000", "0000a641e00a0000"), ("4000a658e0f20800", "4000a659f0f00800"),
              ("4000a65670fb0800", "4000a65780f90800"), ("0000a64000190000", "0000a64110170000")]
Gear = structs.CarState.GearShifter

EPB_OFF = bytes.fromhex("1f403203ffbf8c39")  # status 0, parking brake off, HOLD_STATE 2


def epb(status=0, on=False):
  d = bytearray(EPB_OFF)
  d[3] = (status << 6) | (0x20 if on else 0) | (d[3] & 0x1F)
  return bytes(d)


def idle(ctr):
  """The button module's idle frame: CHK + CTR fixed by the rest of the payload."""
  base = 0x19  # 0000a640........ : 0x19
  return bytes([0, 0, 0xA6, 0x40, (ctr % 16) << 4, (base - ctr % 16) & 0xFF, 0, 0])


def params(enabled=True, candidate=CAR.MAZDA_CX5_2022):
  CP = car_params(candidate, alpha_long=True)
  CP_SP = car_params_sp(CP, candidate, alpha_long=True)
  _initialize_mazda(CP, CP_SP, {"MazdaAutoHold": "1" if enabled else "0"})
  return CP, CP_SP


def setup_car(enabled=True):
  CP, CP_SP = params(enabled)
  cc = CarController({Bus.pt: DBC_NAME}, CP, CP_SP)
  cs = mazda_car_state(CP, CP_SP)
  cs.epb_raw, cs.auto_hold_button_raw, cs.auto_hold_button_age = epb(), idle(0), 0
  return cc, cs


def parked_out(**kw):
  """The carState of a parked, belted driver on the brake; step() takes it whole."""
  out = car_state(v_ego=0.)
  for k, v in (dict(gearShifter=Gear.park, standstill=True, brakePressed=True, gasPressed=False, seatbeltUnlatched=False, doorOpen=False) | kw).items():
    setattr(out, k, v)
  return out


def frame(cc, cs, **kw):
  set_car_state(cs, parked_out(**kw))
  return cc.update(car_control(enabled=False, long_active=False, lat_active=False), car_control_sp(), cs, 0)[1]


def run(cc, cs, n, start=0, status_after=None, **kw):
  """n controller frames with a new real 0x203 every second one; the body answers `status_after` frames into the press."""
  sent = []
  for i in range(n):
    if (start + i) % 2 == 0:
      cs.auto_hold_button_raw, cs.auto_hold_button_age = idle((start + i) // 2), 0
    else:
      cs.auto_hold_button_age = 1
    if status_after is not None and len(sent) >= status_after:
      cs.epb_raw = epb(status=1)
    sends = frame(cc, cs, **kw)
    sent += [s for s in sends if s[0] == BUTTON_ADDR]
  return sent


def test_press_matches_the_cars_own():
  for real, pressed in REAL_PAIRS:
    assert create_press(bytes.fromhex(real))[1] == bytes.fromhex(pressed)


def test_off_by_default_and_other_cars():
  assert not params(enabled=False)[1].flags & MazdaFlagsSP.AUTO_HOLD
  assert params()[1].flags & MazdaFlagsSP.AUTO_HOLD and params()[1].safetyParam & MazdaSafetyFlagsSP.AUTO_HOLD
  other = next(c for c in CAR if c != CAR.MAZDA_CX5_2022)
  assert not params(candidate=other)[1].flags & MazdaFlagsSP.AUTO_HOLD
  cc, cs = setup_car(enabled=False)
  assert cc.auto_hold is None and not run(cc, cs, 400)


def test_one_press_stops_when_the_body_answers():
  cc, cs = setup_car()
  sent = run(cc, cs, 400, status_after=6)
  assert len(sent) == 6 and all(s[2] == 0 for s in sent)
  # the driver turns it off again: no second press this ignition
  cs.epb_raw = epb()
  assert not run(cc, cs, 2000, start=400)


def test_waits_for_the_panda_to_leave_startup():
  cc, cs = setup_car()
  assert not run(cc, cs, STARTUP_FRAMES)
  assert run(cc, cs, 20, start=STARTUP_FRAMES, status_after=6)


def test_ignored_press_is_retried_until_it_is_on():
  cc, cs = setup_car()
  when = []
  for i in range(2000):
    when += [i] * len(run(cc, cs, 1, start=i))
  starts = [w for k, w in enumerate(when) if k == 0 or w - when[k - 1] > 10]
  presses = [sum(a <= w < a + 100 for w in when) for a in starts]
  assert len(starts) >= 4 and set(presses[:-1]) == {PRESS_FRAMES_MAX}
  assert all(b - a >= RETRY_FRAMES for a, b in zip(starts, starts[1:], strict=False))
  assert run(cc, cs, 500, start=2000, status_after=6)
  assert cc.auto_hold.done


def test_refused_press_stops_then_retries():
  cc, cs = setup_car()
  assert len(run(cc, cs, STARTUP_FRAMES + 11)) == 6
  cs.epb_raw = epb(status=3)
  assert not run(cc, cs, 175, start=STARTUP_FRAMES + 11) and not cc.auto_hold.done
  cs.epb_raw = epb()
  assert not run(cc, cs, RETRY_FRAMES - 180, start=0)
  assert len(run(cc, cs, 60, status_after=6)) == 6 and cc.auto_hold.done


@pytest.mark.parametrize("bad", [dict(seatbeltUnlatched=True), dict(doorOpen=True)])
def test_belt_and_doors_are_required(bad):
  cc, cs = setup_car()
  assert not run(cc, cs, 400, **bad)
  assert not run(cc, cs, SETTLE_FRAMES, start=400)
  assert run(cc, cs, 20, start=400, status_after=6)


@pytest.mark.parametrize("bad", [dict(seatbeltUnlatched=True), dict(doorOpen=True)])
def test_belting_waits_for_the_car_to_restore_auto_hold(bad):
  cc, cs = setup_car()
  assert not run(cc, cs, 1000, **bad)
  assert not run(cc, cs, 4)
  cs.epb_raw = epb(status=1)  # by itself, as on route ff
  assert not run(cc, cs, 400) and cc.auto_hold.done


def test_belt_off_ends_the_press():
  cc, cs = setup_car()
  assert len(run(cc, cs, STARTUP_FRAMES + 5)) == 3
  assert not run(cc, cs, 1, seatbeltUnlatched=True)
  assert not run(cc, cs, RETRY_FRAMES - 1)
  assert run(cc, cs, 20)


def test_button_frames_lost_mid_press():
  cc, cs = setup_car()
  assert len(run(cc, cs, STARTUP_FRAMES + 5)) == 3
  cs.auto_hold_button_age = 1
  for _ in range(100):
    assert not [s for s in frame(cc, cs) if s[0] == BUTTON_ADDR]
  assert not run(cc, cs, 200)  # the press had ended: the retry wait runs


def test_retry_outlasts_the_refusal_and_the_pandas_quiet_time():
  assert RETRY_FRAMES > 200


@pytest.mark.parametrize("other", [dict(gearShifter=Gear.drive), dict(gearShifter=Gear.drive, standstill=False), dict(brakePressed=False),
                                   dict(gasPressed=True)])
def test_nothing_else_is_required(other):
  cc, cs = setup_car()
  cs.epb_raw = epb(on=True)  # the parking brake on, too
  assert len(run(cc, cs, 400, **other)) == PRESS_FRAMES_MAX


def test_already_on_or_the_driver_on_a_switch():
  cc, cs = setup_car()
  cs.epb_raw = epb(status=1)
  assert not run(cc, cs, 400) and cc.auto_hold.done
  for pressed in (create_press(idle(0))[1], bytes([0, 0, 0xA6, 0x40, 0, 0, 0x40, 0]), bytes([0, 0, 0xA6, 0x40, 0, 0, 0x80, 0])):
    cc, cs = setup_car()
    assert not run(cc, cs, STARTUP_FRAMES)
    cs.auto_hold_button_raw, cs.auto_hold_button_age = pressed, 0
    assert not [s for s in frame(cc, cs) if s[0] == BUTTON_ADDR]
    assert not run(cc, cs, RETRY_FRAMES)
    assert run(cc, cs, 20)


def test_interface_latches_the_raw_frames():
  CP, CP_SP = params()
  ci = CarInterface(CP, CP_SP)
  ci.update([(1, [(BUTTON_ADDR, idle(3), 0), (STATUS_ADDR, epb(), 0), (BUTTON_ADDR, idle(9), 2), (BUTTON_ADDR, idle(10), 128)])])
  assert ci.CS.auto_hold_button_raw == idle(3) and ci.CS.epb_raw == epb() and ci.CS.auto_hold_button_age == 0
  ci.update([(2, [])])
  assert ci.CS.auto_hold_button_age == 1


class TestPanda:
  def setup_method(self):
    self.s = libsafety_py.libsafety
    self.init()

  def teardown_method(self):
    self.s.set_current_safety_param_sp(0)

  def init(self, sp=MazdaSafetyFlagsSP.AUTO_HOLD, param=MazdaSafetyFlags.LONG):
    self.s.set_current_safety_param_sp(sp)
    self.s.set_safety_hooks(structs.CarParams.SafetyModel.mazda, int(param))
    self.s.init_tests()
    self.s.set_timer(1_000_000)

  def rx(self, addr, dat, bus=0):
    self.s.safety_rx_hook(make_msg(bus, addr, 8, dat))

  def car(self, ctr=4, status=0):
    self.rx(STATUS_ADDR, epb(status=status))
    self.rx(BUTTON_ADDR, idle(ctr))

  def tx(self, dat, bus=0):
    return bool(self.s.safety_tx_hook(make_msg(bus, BUTTON_ADDR, 8, dat)))

  def test_exact_press_only(self):
    good = create_press(idle(4))[1]
    self.car()
    assert self.tx(good)
    for i in range(8):
      for bit in range(8):
        bad = bytearray(good)
        bad[i] ^= 1 << bit
        assert not self.tx(bytes(bad)), (i, bit)
    assert not self.tx(idle(5)) and not self.tx(good, bus=2)

  def test_parking_brake_switch_never(self):
    sw = bytearray(idle(4))
    for b in (0x40, 0x80, 0xC0):
      sw[6] = b
      self.car()
      self.rx(BUTTON_ADDR, bytes(sw))
      assert not self.tx(create_press(bytes(sw))[1])

  def test_never_extends_the_drivers_press(self):
    self.car()
    pressed = create_press(idle(4))[1]
    self.rx(BUTTON_ADDR, pressed)
    assert not self.tx(create_press(pressed)[1])

  @pytest.mark.parametrize("status", [1, 2, 3])
  def test_only_while_the_car_reports_it_off(self, status):
    self.car(status=status)
    assert not self.tx(create_press(idle(4))[1])
    self.car()
    assert self.tx(create_press(idle(4))[1])

  def test_engaged_is_allowed(self):
    self.car()
    self.s.set_controls_allowed(True)
    assert self.tx(create_press(idle(4))[1])

  def test_stale_unseen_or_undeclared(self):
    good = create_press(idle(4))[1]
    self.rx(BUTTON_ADDR, idle(4))
    assert not self.tx(good)  # no status yet
    self.init()
    self.rx(STATUS_ADDR, epb())
    assert not self.tx(good)  # no button frame yet
    for fresh, dat in ((STATUS_ADDR, epb()), (BUTTON_ADDR, idle(4))):
      self.init()
      self.car()
      self.s.set_timer(1_060_000)
      self.rx(fresh, dat)
      assert not self.tx(good)  # the other one is old
    self.init(sp=0)
    self.car()
    assert not self.tx(good)

  def test_frame_cap_per_press_and_stock_long(self):
    sp = MazdaSafetyFlagsSP.AUTO_HOLD
    for param, sp_param in ((MazdaSafetyFlags.LONG, sp), (MazdaSafetyFlags.LONG, sp | MazdaSafetyFlagsSP.CAN_FILTER), (0, sp)):
      self.init(sp=sp_param, param=param)
      t = 10_000_000
      for _ in range(3):
        ok = 0
        for c in range(90):  # 1.8 s of trying without a pause
          self.s.set_timer(t + c * 20_000)
          self.car(ctr=c)
          ok += self.tx(create_press(idle(c))[1])
        assert ok == PRESS_FRAMES_MAX
        # quiet time counts from the last frame sent
        last = t + (PRESS_FRAMES_MAX - 1) * 20_000
        self.s.set_timer(last + 1_999_000)
        self.car()
        assert not self.tx(create_press(idle(4))[1])
        t = last + 2_000_000
