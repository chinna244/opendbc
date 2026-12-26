#!/usr/bin/env python3
"""fork: the radar race's fallback (mazda_fallback.h): a radar that faults while openpilot drives may be silenced and stood in for."""
import random
import unittest

from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_mazda import race_accel_msg, race_radar_msg
from opendbc.sunnypilot.car.mazda.values import MazdaSafetyFlagsSP

RACE = MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.EPS_HW
NULL = libsafety_py.ffi.NULL
PROGRAMMING, DEFAULT, PRESENT = b"\x02\x10\x02" + bytes(5), b"\x02\x10\x01" + bytes(5), b"\x02\x3e\x80" + bytes(5)
ACK, REFUSED = bytes.fromhex("065002001901f400"), bytes.fromhex("037f102200000000")
MAIN, SET, RES = bytes.fromhex("0081fecc00000000"), bytes.fromhex("1001dfcc00000000"), bytes.fromhex("0401f7cc00000000")
NO_BUTTON = bytes.fromhex("0001ffc000000000")


def pkt(addr, dat, bus=0):
  return libsafety_py.make_CANPacket(addr, bus, dat)


class Base(unittest.TestCase):
  PARAM = RACE
  # without the TJA button: its own exception (mrcc_off_cmd) lets openpilot switch an armed main off, and would hide ours
  PARAM_SP = MazdaSafetyFlagsSP.RADAR_FALLBACK

  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(self.PARAM_SP)
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, self.PARAM)
    self.safety.init_tests()
    self.t, self.ctr = 1000000, 0
    self.safety.set_timer(self.t)
    self.speed()
    self.pedals(active=True)
    self.radar()
    self.safety.set_controls_allowed(True)

  def tearDown(self):
    self.safety.set_current_safety_param_sp(0)

  def advance(self, ms):
    self.t += ms * 1000
    self.safety.set_timer(self.t & 0xffffffff)

  def rx(self, msg):
    return self.safety.safety_rx_hook(msg)

  def tx(self, addr, dat, bus=0):
    return self.safety.safety_tx_hook(pkt(addr, dat, bus))

  def speed(self, kph=100, gas=0):
    self.rx(self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": kph, "PEDAL_GAS": gas}))

  def pedals(self, active=False, armed=True, brake=False):
    self.rx(self.packer.make_can_msg_safety("PEDALS", 0, {"ACC_ACTIVE": int(active), "ACC_OFF": int(armed and not active), "BRAKE_ON": int(brake)}))

  def buttons(self, dat=NO_BUTTON):
    self.rx(pkt(0x9d, dat))

  def radar(self, active=True, fault=False):
    self.ctr = (self.ctr + 1) % 16
    self.rx(race_radar_msg(self.packer, active=active, ctr=self.ctr))
    self.rx(pkt(0x21c, bytes([(0x08 if active or fault else 0) | (0x12 if fault else 0x02), 0x02, 0x81 if fault else 0x93, 0, 0x22, 0, 0x06, 0])))

  def fault(self):
    self.radar(active=False, fault=True)

  def off(self):
    self.fault()
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.rx(pkt(0x76c, ACK))
    self.assertTrue(self.is_off())

  def is_off(self):
    return self.safety.safety_race_slot() == NULL

  def stand_in(self, accel=0.5, active=True, bus=0):
    return self.safety.safety_tx_hook(self.packer.make_can_msg_safety(
      "CRZ_INFO", bus, {"ERROR_STATUS": 1, "STATIC_1": 0x7ff, "ACCEL_CMD": accel, "ACC_ACTIVE": int(active), "NEW_SIGNAL_7": 1, "ACC_SET_ALLOWED": 1}))


class TestMazdaRadarFallback(Base):
  def test_no_session_request_without_a_fault_of_openpilots_cruise(self):
    for dat in (PROGRAMMING, DEFAULT, PRESENT):
      self.assertFalse(self.tx(0x764, dat))
    self.safety.set_controls_allowed(False)
    self.fault()
    self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_a_radar_that_only_quits_is_not_silenced(self):
    # a tight turn, or the 2 straight ones with no fault (routes 0000003a, 0000003c): the radar-quit hold's
    self.radar(active=False)
    self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_the_driver_comes_first(self):
    for name, act in (("brake", lambda: self.pedals(active=True, brake=True)), ("cancel", lambda: self.buttons(bytes.fromhex("0201fbc000000000"))),
                      ("main", lambda: self.buttons(MAIN))):
      with self.subTest(name):
        self.setUp()
        self.fault()
        act()
        self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_a_press_just_before_the_fault_comes_first_too(self):
    for name, dat in (("cancel", bytes.fromhex("0201fbc000000000")), ("main", MAIN)):
      for ms, tx in ((10, False), (490, False), (510, True)):
        with self.subTest(name, ms=ms):
          self.setUp()
          self.buttons(dat)
          self.buttons()
          self.advance(ms)
          self.fault()
          self.assertEqual(tx, self.tx(0x764, PROGRAMMING))

  def test_openpilots_own_cancel_ends_it(self):
    self.fault()
    self.assertTrue(self.tx(0x9d, bytes.fromhex("0101fdc000000000")))
    self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_the_request_ages_out(self):
    self.fault()
    self.advance(1000)
    self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_the_race_runs_until_the_answer(self):
    self.fault()
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.assertFalse(self.is_off())
    for addr, dat in ((0x499, mazdacan.RADAR_STATIC_MSG[1]), *mazdacan.RADAR_TRACK_MSGS.items()):
      self.assertFalse(self.tx(addr, dat))
      self.assertFalse(self.tx(addr, dat, 2))
    self.assertFalse(self.stand_in(bus=2))
    self.rx(pkt(0x76c, REFUSED))
    self.assertFalse(self.is_off())
    self.rx(pkt(0x76c, ACK))
    self.assertTrue(self.is_off())
    self.assertTrue(self.safety.safety_shadow_slot() == NULL)
    for addr, dat in ((0x499, mazdacan.RADAR_STATIC_MSG[1]), *mazdacan.RADAR_TRACK_MSGS.items()):
      self.assertTrue(self.tx(addr, dat))
      self.assertTrue(self.tx(addr, dat, 2))
    self.assertTrue(self.stand_in() and self.stand_in(bus=2))

  def test_an_answer_nobody_asked_for(self):
    self.rx(pkt(0x76c, ACK))
    self.assertFalse(self.is_off())
    self.fault()
    self.rx(pkt(0x76c, ACK))
    self.assertFalse(self.is_off())
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.advance(1000)
    self.rx(pkt(0x76c, ACK))
    self.assertFalse(self.is_off())

  def test_controls_stay_with_the_pcm_in_cruise_and_go_with_it(self):
    self.off()
    self.assertTrue(self.safety.get_controls_allowed())
    self.pedals(active=True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.stand_in(accel=2.1))
    self.assertFalse(self.stand_in(accel=-3.6))
    self.pedals(active=False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.stand_in())

  def test_controls_go_if_the_pcm_had_already_left(self):
    self.fault()
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.pedals(active=False)
    self.rx(pkt(0x76c, ACK))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_a_silent_radar_is_no_lag(self):
    self.off()
    for i in range(400):
      self.advance(10)
      self.speed()
      self.pedals(active=True)
      self.rx(self.packer.make_can_msg_safety("STEER_TORQUE", 0, {}))
      if i % 10 == 0:
        self.buttons()
      if i % 100 == 99:
        self.safety.safety_tick()
        self.assertTrue(self.safety.safety_config_valid())
    self.assertTrue(self.safety.get_controls_allowed())

  def restart_ready(self):
    self.off()
    self.pedals(active=False, armed=False)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_openpilot_brings_cruise_back(self):
    self.restart_ready()
    self.assertFalse(self.tx(0x9d, SET))  # main is off
    self.assertTrue(self.tx(0x9d, MAIN))
    self.pedals(armed=True)
    self.assertFalse(self.tx(0x9d, MAIN))  # a toggle: now it would turn main off
    self.assertFalse(self.tx(0x9d, RES))
    self.assertTrue(self.tx(0x9d, SET))
    self.assertFalse(self.safety.get_controls_allowed())  # the press alone allows nothing
    self.pedals(active=True)
    self.assertTrue(self.safety.get_controls_allowed())
    # and only for this fault's window
    self.pedals(active=False)
    self.advance(2000)
    self.assertFalse(self.tx(0x9d, SET))
    self.advance(1000)
    for _ in range(12):
      self.buttons()
    self.pedals(active=True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_never_after_the_driver_touched_something(self):
    for name, act in (("brake", lambda: (self.pedals(armed=False, brake=True), self.pedals(armed=False))), ("gas", lambda: (self.speed(gas=400), self.speed())),
                      ("cancel", lambda: self.buttons(bytes.fromhex("0201fbc000000000"))), ("main", lambda: self.buttons(MAIN)),
                      ("set", lambda: self.buttons(SET)), ("res", lambda: self.buttons(RES)),
                      *((n, lambda d=d: self.buttons(bytes.fromhex(d))) for n, d in (("tja", "0009ffc000000000"), ("less", "8000ffc000000000"),
                                                                                  ("more", "40017fc000000000")))):
      for armed, press in ((False, MAIN), (True, SET)):
        with self.subTest(name, armed=armed):
          self.setUp()
          self.restart_ready()
          act()
          self.pedals(armed=armed)
          self.assertFalse(self.tx(0x9d, press))

  def test_the_timer_wrapping_opens_nothing(self):
    self.off()
    self.advance(2001)
    self.speed()
    self.t += 2**32 - 2001 * 1000 + 500 * 1000  # as young as the fault again
    self.safety.set_timer(self.t & 0xffffffff)
    self.pedals(armed=False)
    self.assertFalse(self.tx(0x9d, MAIN))

  def test_no_press_with_the_radar_on(self):
    self.fault()
    self.pedals(active=False, armed=False)
    self.assertFalse(self.tx(0x9d, MAIN))
    self.safety.set_controls_allowed(False)
    self.pedals(armed=True)
    self.assertFalse(self.tx(0x9d, SET))

  def test_the_drivers_own_set(self):
    self.off()
    self.pedals(active=False)
    self.advance(5000)
    self.buttons(SET)
    self.pedals(active=True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_the_radar_back_is_the_race_again(self):
    self.off()
    self.radar(active=False)  # already on its way when it answered
    self.assertTrue(self.is_off())
    self.advance(100)
    self.assertTrue(self.tx(0x764, DEFAULT) and self.tx(0x764, PRESENT))
    self.radar(active=False)
    self.assertFalse(self.is_off())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.stand_in(bus=2))
    self.assertFalse(self.tx(0x764, PROGRAMMING))
    # its checks are back: silence is a lag again
    for _ in range(3):
      self.advance(1000)
      self.safety.safety_tick()
    self.assertFalse(self.safety.safety_config_valid())

  def test_nothing_without_the_flag(self):
    self.PARAM_SP = 0
    self.setUp()
    self.fault()
    self.assertFalse(self.tx(0x764, PROGRAMMING))
    self.assertFalse(self.tx(0x764, PRESENT))
    self.assertFalse(self.stand_in(bus=2))

  def test_fuzz(self):
    """Any order of anything: the race slot and the stand-in frames never together, the slot gone only after our request and
    the radar's answer, controls only while the PCM is in cruise with the radar off, and up only on a press, with openpilot's own
    refused after any touch."""
    rng = random.Random(7)
    for _ in range(400):
      self.setUp()
      asked, touched, pcm, armed, pressed, faulted, gas = False, False, True, True, 1000, False, 0
      for _ in range(150):
        self.advance(rng.choice((1, 10, 10, 20, 100, 400)))
        was, before = self.is_off(), self.safety.get_controls_allowed()
        op = rng.randrange(13)
        pressed += 1
        if op == 0:
          fault = rng.random() < .5
          self.radar(active=rng.random() < .5, fault=fault)
          if not was:
            if fault and not faulted and (before or self.safety.get_controls_allowed()):
              touched = gas > 0  # a new fault under openpilot's cruise: what the driver did before it does not count
            faulted = fault
        elif op == 1:
          asked |= self.tx(0x764, PROGRAMMING)
        elif op == 2:
          self.rx(pkt(0x76c, rng.choice((ACK, REFUSED))))
        elif op in (3, 4):
          armed = rng.random() < .7
          pcm = armed and rng.random() < .6
          brake = rng.random() < .1
          self.pedals(active=pcm, armed=armed, brake=brake)
          touched |= brake
        elif op == 5:
          dat = rng.choice((SET, RES, MAIN, bytes.fromhex("0201fbc000000000"), bytes.fromhex("0001ffc000000000")))
          self.buttons(dat)
          touched |= dat[0] != 0 or dat[1] & 0x88 != 0
          pressed = 0 if dat[0] & 0x34 else pressed
        elif op == 6:
          gas = rng.choice((0, 0, 400))
          self.speed(gas=gas)
          touched |= gas > 0
        elif op == 7:
          dat = rng.choice((SET, MAIN))
          if self.tx(0x9d, dat) and not before:
            self.assertTrue(was)
            self.assertFalse(touched)
            self.assertEqual(armed, dat == SET)
            pressed = 0
        elif op == 8:
          self.assertFalse(self.stand_in(bus=2, active=False, accel=0) and not was)
        elif op == 9:
          self.assertFalse(self.stand_in() and not before)
        elif op == 10:
          self.safety.safety_tx_hook(race_accel_msg(self.packer, 0.3))
        elif op == 11:
          self.tx(0x764, rng.choice((DEFAULT, PRESENT)))
        else:
          self.assertEqual(self.tx(0x499, mazdacan.RADAR_STATIC_MSG[1]), was)
        off, now = self.is_off(), self.safety.get_controls_allowed()
        if off and not was:
          self.assertTrue(asked and op == 2)
        if was and not off:
          self.assertEqual(op, 0)
          self.assertFalse(now)
          asked = touched = faulted = False
        if off and now and op in (3, 4):
          self.assertTrue(pcm)
        if off and was and now and not before:
          self.assertTrue(op in (3, 4) and pressed <= 150)


class TestMazdaRadarFallbackAngle(TestMazdaRadarFallback):
  PARAM = RACE | MazdaSafetyFlags.ANGLE

  def test_a_silent_radar_is_no_lag(self):
    pass  # the angle EPS's own checks need its frames: the closed loop on recorded drives covers it


if __name__ == "__main__":
  unittest.main()
