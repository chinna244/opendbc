"""fork: the radar race handing over to openpilot standing in for a faulted radar (radar_fallback.py), in a closed loop with the real
panda safety code (radar_fallback_sim.py). Recorded faults were replayed through the same loop (routes 00000043 and 0000004f)."""
import random

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.mazdacan import CRZ_INFO_IDLE
from opendbc.car.mazda.tests.conftest import CRZ_BTNS, SendButtonState, car_controller, car_params, frames, mazda_car_state, step
from opendbc.car.mazda.tests.radar_fallback_sim import Loop, Pcm
from opendbc.car.mazda.values import CAR, MazdaFlags
from opendbc.sunnypilot.car.mazda.long_mode import apply_race_hold, apply_radar_fallback
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

IDLE_BTNS = {f"{b}_INV": 1 for b in ("CAN_OFF", "SET_P", "RES", "SET_M", "DISTANCE_LESS", "DISTANCE_MORE", "MODE_X", "MODE_Y")} | \
            {"BIT1": 1, "BIT2": 1, "BIT3": 1}


def race_params():
  CP = car_params(CAR.MAZDA_CX5_2022, alpha_long=True)  # conftest's: by the race
  CP_SP = structs.CarParamsSP()
  apply_radar_fallback(CP, CP_SP)
  assert CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK and not CP.flags & MazdaFlags.RADAR_TEARDOWN
  return CP, CP_SP


class Drive:
  """The road: 100 km/h, all of the car's messages at 100 Hz, the radar's at 50."""
  def __init__(self, **pcm):
    CP, CP_SP = race_params()
    self.answers = pcm.pop("answers", True)
    ack_reads = pcm.pop("ack_reads", 1)
    self.loop = Loop(CP, CP_SP, Pcm(kph=110., **pcm), self.answers, ack_reads=ack_reads)
    self.pk = CANPacker("mazda_2017")
    self.names = [s.name for s in CarInterface(CP, CP_SP).can_parsers[Bus.pt].message_states.values()
                  if s.name not in ("CRZ_INFO", "CRZ_CTRL", "RADAR_UDS_RESPONSE", "NAV_SPEED_LIMIT")]
    self.names += [n for n in ("STEER", "BLINK_INFO", "CRZ_BTNS", "PEDALS", "ENGINE_DATA", "WHEEL_SPEEDS", "CRZ_EVENTS", "GEAR",
                               "STEER_TORQUE", "STEER_RATE", "SEATBELT", "DOORS", "BSM") if n not in self.names]
    self.n = self.ctr = 0
    self.kph, self.fault, self.radar_acc = 100., False, True
    self.btn, self.brake, self.gas = {}, False, 0
    self.loop.cancels = False
    self.run(100)
    self.loop.safety.set_controls_allowed(True)
    self.loop.enabled = self.loop.cancels = True
    self.run(50)
    assert self.on(), self.last

  @property
  def last(self):
    return self.loop.log[-1]

  def on(self):
    x = self.last
    return x["op"] and x["cruise"] and x["pcm"] and x["panda"] and x["valid"]

  def frames(self):
    vals = {"ENGINE_DATA": {"SPEED": self.kph, "PEDAL_GAS": self.gas, "RPM": 2000}, "PEDALS": {"BRAKE_ON": int(self.brake)}, "GEAR": {"GEAR": 4, "GEAR_BOX": 6},
            "WHEEL_SPEEDS": dict.fromkeys(("FL", "FR", "RL", "RR"), self.kph), "SEATBELT": {"DRIVER_SEATBELT": 1},
            "CRZ_BTNS": {**IDLE_BTNS, **self.btn, "CTR": self.n // 10 % 16}}
    out = [self.pk.make_can_msg(n, 0, vals.get(n, {})) for n in self.names if n != "CRZ_BTNS" or self.n % 10 == 0]
    out += [self.pk.make_can_msg(n, 2, {}) for n in ("CAM_LKAS", "CAM_LANEINFO")]
    if self.n % 2 == 0:
      self.ctr = (self.ctr + 1) % 16
      acc = self.radar_acc and not self.fault
      out.append(self.pk.make_can_msg("CRZ_INFO", 0, {**CRZ_INFO_IDLE, "ACCEL_CMD": 0.1 if acc else 3.99, "ACC_ACTIVE": int(acc), "COUNTER": self.ctr,
                                                      "ACC_SET_ALLOWED": int(not self.fault)}))
      out.append((0x21c, bytes.fromhex("1a01010022000600") if self.fault else bytes([0x0a if acc else 0x02, 0x02, 0x93, 0x80, 0x20, 0, 0x10, 0]), 0))
    return out

  def run(self, n, until=None):
    for _ in range(n):
      self.n += 1
      self.loop.step(self.frames(), self.kph, driver_off=self.brake)
      if until is not None and until():
        break
    return self

  def press(self, frames=20, **btn):
    self.btn = btn
    self.run(frames)
    self.btn = {}
    self.run(10)

  def alerts(self):
    out = []
    for x in self.loop.log:
      if x["alert"] != "none" and (not out or out[-1] != x["alert"]):
        out.append(x["alert"])
    return out


MAIN = {"BIT1": 0, "BIT1_INV": 1}
SET = {"SET_P": 1, "SET_P_INV": 0}
TOUCHES = {"cancel": {"CANCEL": 1, "BIT2": 0}, "main": MAIN, "set": SET, "tja": {"TJA_BUTTON": 1}, "less": {"DISTANCE_LESS": 1, "DISTANCE_LESS_INV": 0},
           "more": {"DISTANCE_MORE": 1, "DISTANCE_MORE_INV": 0}}


def test_only_the_cx5_race_has_it():
  CP, CP_SP = race_params()
  assert CarInterface(CP, CP_SP).CC.radar_fallback is not None
  CP = car_params(CAR.MAZDA_CX5_2022, alpha_long=True, teardown=True)
  CP_SP = structs.CarParamsSP()
  apply_radar_fallback(CP, CP_SP)
  assert not CP_SP.flags & MazdaFlagsSP.RADAR_FALLBACK and CarInterface(CP, CP_SP).CC.radar_fallback is None


def test_cruise_never_drops_if_the_pcm_takes_the_stand_in():
  d = Drive()
  d.fault = True
  d.run(600)
  after = [x for x in d.loop.log if x["t"] >= d.loop.fault_at]
  assert all(x["op"] and x["pcm"] and x["panda"] and x["valid"] and not x["fault"] for x in after)
  assert d.alerts() == ["cameraOnly"] and d.last["aeb_off"]
  assert d.loop.gaps(d.loop.fault_at - 100, d.last["t"]) <= 50 and d.loop.pcm.main_toggles == 0
  d.loop.check_one_master()


@pytest.mark.parametrize("main_drops", (True, False))
def test_a_dropped_cruise_comes_back_at_its_speed(main_drops):
  d = Drive(drop_ms=80, main_drops=main_drops)
  d.fault = True
  d.run(600)
  off = sum(10 for x in d.loop.log if x["t"] >= d.loop.fault_at and not x["pcm"])
  assert 0 < off <= 500 and d.on()
  assert abs(d.loop.pcm.kph - 110) < 1.7 and d.loop.pcm.main_toggles == int(main_drops)
  assert d.alerts() == ["restarting", "cameraOnly"]
  d.loop.check_one_master()


def test_a_car_that_refuses_is_said_loudly_and_the_pressing_ends():
  d = Drive(drop_ms=80, deaf=True)
  d.fault = True
  d.run(300)
  assert d.alerts() == ["restarting", "cruiseLost"]
  sent = [t for t, who, addr, _, _ in d.loop.wire if who == "op" and addr == 0x9d]
  assert max(sent) < d.loop.fault_at + 2000
  # the driver's own press later, on a car that takes it
  d.loop.pcm.deaf = False
  d.press(**SET)
  d.run(20)
  assert d.on() and d.last["alert"] == "cameraOnly"


@pytest.mark.parametrize("main_drops", (True, False))
@pytest.mark.parametrize("held", (72., 150.))
def test_openpilot_drives_to_the_drivers_speed_throughout(main_drops, held):
  """SET takes the car's 100: under the driver's 150, or over their 72 with the car still slowing to it."""
  d = Drive(drop_ms=80, main_drops=main_drops)
  d.loop.pcm.kph = held
  d.run(30)
  d.fault = True
  d.run(1700)
  after = [x for x in d.loop.log if x["t"] >= d.loop.fault_at]
  assert min(x["kph"] for x in after if x["pcm"]) >= min(held, 100) - 2 and any(abs(x["kph"] - 100) < 1 for x in after)
  assert all(abs(x["set_kph"] - held) < 1.7 for x in after), {round(x["set_kph"]) for x in after}
  assert d.on() and abs(d.loop.pcm.kph - held) < 1.7


def test_the_gas_does_not_leave_the_cars_speed_standing():
  d = Drive(drop_ms=80)
  d.loop.pcm.kph = 72.
  d.run(30)
  d.fault = True
  d.run(100)
  assert d.on() and d.loop.fallback.restoring_speed
  d.gas = 800
  d.run(50)
  d.gas = 0
  d.run(1000)
  assert abs(d.last["set_kph"] - 72) < 1.7 and abs(d.loop.pcm.kph - 72) < 1.7


@pytest.mark.parametrize("kph, accel, said_ms", ((100., 0., 600), (100., -1., 100), (20., 0., 100), (0., 0., 100)))
def test_a_drop_is_said_at_once_where_it_matters(kph, accel, said_ms):
  d = Drive(drop_ms=80, deaf=True)
  d.kph, d.loop.accel = kph, accel
  d.run(100)
  d.fault = True
  d.run(300)
  said = next(x["t"] for x in d.loop.log if x["alert"] == "cruiseLost") - d.loop.fault_at
  assert said <= said_ms
  assert said >= said_ms - 40


def test_openpilot_refusing_its_own_cruise():
  d = Drive(drop_ms=80)
  d.fault = True
  d.run(600, until=lambda: d.loop.fallback.dropped)
  d.loop.no_entry = True
  d.run(400)
  assert not d.last["op"] and not d.last["pcm"] and d.last["alert"] == "cruiseLost"


def op_presses(d):
  """openpilot's own main and SET presses since the fault, not its cancels."""
  return [dat for t, who, addr, dat, _ in d.loop.wire if who == "op" and addr == 0x9d and t >= d.loop.fault_at and dat[0] != 1]


@pytest.mark.parametrize("drop_ms", (None, 80))
@pytest.mark.parametrize("after", (1, 5, 20, 60, 120))
@pytest.mark.parametrize("lasts", (5, 50))
def test_openpilots_own_disengage_is_not_undone(drop_ms, after, lasts):
  d = Drive(drop_ms=drop_ms)
  d.fault = True
  d.run(after)
  if not d.last["pcm"] or d.loop.fallback.dropped:
    pytest.skip("cruise dropped first: the restart's case")
  already = len(op_presses(d))
  d.loop.no_entry = True
  d.run(lasts)
  d.loop.no_entry = False
  d.run(400)
  assert len(op_presses(d)) == already and not d.last["op"] and not d.last["pcm"]


@pytest.mark.parametrize("btn", ("cancel", "main"))
@pytest.mark.parametrize("before", (1, 4, 10, 30))
def test_a_press_just_before_the_fault_is_the_drivers(btn, before):
  for phase in range(10):
    d = Drive(drop_ms=80)
    d.run(phase)
    d.btn = TOUCHES[btn]
    d.run(12)
    d.btn = {}
    d.run(before)
    d.fault = True
    d.run(400)
    if d.loop.fault_at is not None:
      assert op_presses(d) == []
      assert not [1 for t, addr, *_ in d.loop.refused if addr == 0x764]  # not even asked for


@pytest.mark.parametrize("main_ms", (40, 90, 120, 150))
def test_main_is_never_pressed_twice_for_a_slow_answer(main_ms):
  d = Drive(drop_ms=80, main_ms=main_ms)
  d.fault = True
  d.run(300)
  assert d.loop.pcm.main_toggles == 1 and d.on()


def test_radar_tracks_lost_after_the_race_is_back():
  ri = CarInterface(*race_params()).RadarInterface(*race_params())
  assert not ri.camera_fallback
  ri.update([(1, [(0x76c, bytes.fromhex("065002001901f400"), 0)])])
  assert ri.camera_fallback
  frames = [(a, bytes.fromhex("fff7fefe1fc00080"), 0) for a in range(0x361, 0x367)]
  for i in range(300):
    ri.update([(i * 10_000_000, frames if i % 10 == 0 else [])])
  assert not ri.camera_fallback


def test_no_answer_leaves_the_race():
  d = Drive(answers=False, fault_ms=10000)
  d.fault = True
  d.run(300)
  assert d.on() and d.last["state"] == "idle" and d.alerts() == [] and not d.last["aeb_off"]
  assert not [1 for _, who, addr, _, _ in d.loop.wire if who == "op" and addr in (0x21b, 0x21c, 0x499)]


def test_a_fault_openpilot_was_not_driving_through():
  d = Drive()
  d.radar_acc = False
  d.press(CANCEL=1, BIT2=0)
  assert not d.last["op"]
  d.fault = True
  d.run(300)
  assert d.alerts() == [] and d.last["state"] == "idle" and not d.last["silent"]
  assert not [1 for _, _, addr, _, _ in d.loop.wire if addr == 0x764]


@pytest.mark.parametrize("phase", range(10))
def test_nothing_without_cruise_reaches_the_car_as_the_radar_goes(phase):
  """The race's white wheel request is a CRZ_CTRL with every cruise bit clear, for the panda's shadow slot only."""
  d = Drive(ack_reads=3)
  CC = d.loop.CI.CC
  CC.update_hud = lambda *a: setattr(CC, "mads_white_hud_on_bus", True) or []
  d.run(50 + phase)
  d.fault = True
  d.run(60)
  assert d.on()
  sent = [dat for _, who, addr, dat, bus in d.loop.wire if who == "op" and addr == 0x21c and bus == 0]
  assert sent and all(dat[0] & 0x08 for dat in sent)


@pytest.mark.parametrize("what", ("brake", "gas", *TOUCHES))
@pytest.mark.parametrize("after", range(14))
@pytest.mark.parametrize("ack_reads", (1, 3))
def test_the_driver_at_any_moment(what, after, ack_reads):
  d = Drive(drop_ms=80, ack_reads=ack_reads)
  d.fault = True
  d.run(2, until=lambda: d.loop.fault_at is not None)
  d.run(after)
  d.brake, d.gas = what == "brake", 800 if what == "gas" else 0
  d.btn = TOUCHES.get(what, {})
  touched = d.loop.t + 10
  d.run(12)
  # the wheel's buttons come at 10 Hz, so a press can be up to 100 ms old before anybody hears it
  heard = touched + (100 if d.btn else 20)
  d.run(200)
  sent = [t for t, who, addr, _, _ in d.loop.wire if who == "op" and addr == 0x9d and t > heard]
  assert not sent
  assert not [t for t, addr, _, _ in d.loop.refused if addr == 0x9d and t > heard]  # nor left to the panda to refuse
  if what in ("brake", "cancel"):
    assert not d.last["op"] and not d.last["panda"]
  d.brake, d.gas, d.btn = False, 0, {}
  d.run(700)  # a radar asked to go silent and then left alone would be back by now, or is still openpilot's
  assert d.last["silent"] == (d.last["state"] == "off") and d.last["valid"] and not d.last["fault"]
  d.loop.check_one_master()


def test_main_off_gives_the_radar_back_and_a_second_fault_takes_it_again():
  d = Drive()
  d.fault = True
  d.run(700)
  d.fault = d.radar_acc = False
  d.press(**MAIN)
  assert not d.last["pcm"] and not d.last["armed"]
  d.run(100)
  assert not d.last["silent"] and d.last["state"] == "idle" and d.last["ecu"] == "notNeeded"
  assert d.last["aeb_off"] and d.last["valid"] and not d.last["fault"]  # its AEB still restarting
  assert not d.loop.CI.CC.radar_teardown and d.loop.CI.CC.radar_race and not d.loop.CI.CS.radar_teardown
  d.run(1200)
  assert not d.last["aeb_off"]
  d.press(**MAIN)
  d.btn = SET
  d.run(12)
  d.radar_acc, d.btn = True, {}
  d.run(30)
  assert d.on() and d.last["alert"] == "none"
  n = len([1 for _, who, addr, _, _ in d.loop.wire if who == "race"])
  d.run(20)
  assert len([1 for _, who, addr, _, _ in d.loop.wire if who == "race"]) >= n + 8
  d.fault = True
  d.run(100)
  assert d.on() and d.last["state"] == "off"
  d.loop.check_one_master()


def test_main_dropped_by_the_car_is_no_hand_back():
  d = Drive(drop_ms=80, deaf=True)
  d.fault = True
  d.run(5)
  d.gas = 800  # touched before openpilot could press main
  d.run(15)
  d.gas = 0
  d.run(900)
  assert d.last["silent"] and not d.last["armed"] and d.last["alert"] == "pressMain"
  d.press(**MAIN)
  assert d.last["alert"] == "pressSet"
  d.press(**MAIN)  # the driver's own main off is one
  d.run(100)
  assert not d.last["silent"]


def test_a_radar_that_wakes_up_by_itself():
  d = Drive()
  d.fault = True
  d.run(300)
  d.fault = d.radar_acc = False
  d.loop.radar_silent = False
  d.run(100)
  assert not d.last["op"] and not d.last["panda"] and d.last["state"] == "idle"
  stand_in = [t for t, who, addr, _, _ in d.loop.wire if who == "op" and addr == 0x21b]
  assert max(stand_in) <= d.loop.t - 900


@pytest.mark.parametrize("seed", range(12))
def test_fuzz(seed):
  rng = random.Random(seed)
  for _ in range(4):
    d = Drive(drop_ms=rng.choice((None, 30, 50, 80, 100)), main_drops=rng.random() < .7, deaf=rng.random() < .3, answers=rng.random() < .85)
    for _ in range(30):
      d.fault = rng.random() < .6
      d.brake, d.gas = rng.random() < .1, 800 if rng.random() < .1 else 0
      d.btn = rng.choice(({}, {}, {}, MAIN, SET, {"CANCEL": 1, "BIT2": 0}))
      d.radar_acc = d.loop.pcm.active and not d.fault
      d.run(rng.choice((1, 3, 10, 30, 80)))
    d.loop.check_one_master()
    for x in d.loop.log[150:]:
      # openpilot's cruise only on a PCM in cruise, give or take the frame it learns of it
      assert not (x["panda"] and not x["pcm"] and x["state"] == "off") or any(y["pcm"] for y in d.loop.log if x["t"] - 30 <= y["t"] < x["t"])


def test_holds_only_for_a_change_on_the_engine_part_seen_to_ignore_repeats():
  def param(fw, **kw):
    CP, CP_SP = car_params(CAR.MAZDA_CX5_2022, **kw), structs.CarParamsSP()
    CP.carFw = [structs.CarParams.CarFw(ecu="engine", fwVersion=fw)] if fw else []
    apply_race_hold(CP, CP_SP)
    return CP_SP.safetyParam & MazdaSafetyFlagsSP.RACE_HOLD_ON_CHANGE
  assert param(b"PW67-188K2-E\x00\x00", alpha_long=True)
  for fw in (b"SHBT-188K2-F\x00", b"PX2G-188K2-H\x00", None):  # the first acts on a repeat
    assert not param(fw, alpha_long=True)
  assert not param(b"PW67-188K2-E\x00\x00", alpha_long=False)  # not raced


@pytest.mark.parametrize("state,pressed", [("quit_hold", True), ("quit_hold_orphan", False)])
def test_the_set_speed_is_still_stepped_after_the_radar_quit(state, pressed):
  """Route 00000076 t+214: 65 mph accepted, the car's set speed left at 43 for the rest of the hold."""
  cc = car_controller(alpha_long=True)
  assert cc.radar_race
  cs = mazda_car_state(cc.CP, cc.CP_SP)
  setattr(cs, state, True)
  sent = [d for _ in range(100) for d in frames(step(cc, cs, enabled=True, available=True, send_button=SendButtonState.increase)[1], CRZ_BTNS, bus=0)]
  assert any(d[0] & 0x10 for d in sent) == pressed  # SET+


ACK_FRAME = (0x76c, bytes.fromhex("065002001901f400"), 0)
TRACKS = [(a, bytes.fromhex("fff7fefe1fc00080"), 0) for a in range(0x361, 0x367)]


@pytest.mark.parametrize("reads", ([[*TRACKS, ACK_FRAME]], [[ACK_FRAME, *TRACKS]], [[ACK_FRAME], TRACKS], [TRACKS[:3], [*TRACKS[3:], ACK_FRAME]],
                                   [TRACKS[:3], [ACK_FRAME], TRACKS[3:]], [[ACK_FRAME], [], [], [], TRACKS]))
def test_a_burst_around_the_radars_answer_does_not_end_the_camera_leads(reads):
  """13 of 143 recorded answers had one: radarTracks then stopped for good and openpilot with it."""
  ri = CarInterface(*race_params()).RadarInterface(*race_params())
  t = 0
  for i in range(100):
    ri.update([(t := t + 10_000_000, TRACKS if i % 10 == 0 else [])])
  for read in reads:
    ri.update([(t := t + 10_000_000, read)])
  said = [r for i in range(1, 401) if (r := ri.update([(t + i * 10_000_000, [])])) is not None]
  t += 4_000_000_000
  assert ri.camera_fallback and len(said) > 30 and all(r.errors.radarUnavailableTemporary for r in said)
  for i in range(100):  # and the radar back is seen
    ri.update([(t := t + 10_000_000, TRACKS if i % 10 == 0 else [])])
  assert not ri.camera_fallback
