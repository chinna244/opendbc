#!/usr/bin/env python3
"""fork: the Smart CAN Filter's fallback (mazda_fallback.h, mazda_filter_fallback): a radar whose filter board dropped out while
openpilot drove may be silenced and stood in for."""
import random
import unittest

from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_mazda import TestMazdaCanFilterSafety
from opendbc.safety.tests.test_mazda_radar_fallback import ACK, DEFAULT, MAIN, NO_BUTTON, PRESENT, PROGRAMMING, REFUSED, RES, SET, Base, pkt
from opendbc.sunnypilot.car.mazda.values import MazdaSafetyFlagsSP

STATIC, TRACK = bytes.fromhex("0008e00000000000"), bytes.fromhex("fff7fefe1fc00080")
CANCEL_OP = bytes.fromhex("0101fecc00000000")
FALLBACK = MazdaSafetyFlagsSP.CAN_FILTER | MazdaSafetyFlagsSP.RADAR_FALLBACK


class FilterBase(Base):
  PARAM = MazdaSafetyFlags.LONG | MazdaSafetyFlags.EPS_HW
  PARAM_SP = FALLBACK

  def setUp(self):
    super().setUp()
    self.buttons()
    self.status()
    self.pedals(active=True)
    self.safety.set_controls_allowed(True)

  def status(self, bits=0x60):
    self.rx(pkt(0x2a8, bytes(7) + bytes([bits])))

  def off(self):
    self.status(0)
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.rx(pkt(0x76c, ACK))

  LOSSES = {"status": lambda s: s.status(0), "mode only": lambda s: s.status(0x40), "filtering only": lambda s: s.status(0x20),
            "radar": lambda s: s.radar(), "stale": lambda s: (s.advance(400), s.pedals(active=True))}


class TestMazdaFilterFallback(FilterBase):
  def test_nothing_while_the_board_filters(self):
    for _ in range(5):
      self.advance(200)
      self.status()
      self.pedals(active=True)
      for dat in (PROGRAMMING, DEFAULT, PRESENT):
        self.assertFalse(self.tx(0x764, dat))
      for bus in (0, 2):
        self.assertFalse(self.tx(0x499, STATIC, bus))
        self.assertFalse(self.tx(0x361, TRACK, bus))
        self.assertTrue(self.stand_in(bus=bus))

  def test_every_loss_opens_the_request_and_the_radars_frames(self):
    for name, lose in self.LOSSES.items():
      with self.subTest(name):
        self.setUp()
        lose(self)
        self.assertFalse(self.tx(0x764, PRESENT))
        self.assertTrue(self.tx(0x764, PROGRAMMING))
        self.assertTrue(self.tx(0x764, PRESENT) and self.tx(0x764, DEFAULT))
        for heard in (False, True):  # the radar's own, until it has answered
          if heard:
            self.radar()
          for bus in (0, 2):
            for ok in (self.tx(0x499, STATIC, bus), self.tx(0x361, TRACK, bus), self.stand_in(bus=bus), self.tx(0x21c, bytes(8), bus)):
              self.assertEqual(ok, not heard and name != "radar", bus)
        self.rx(pkt(0x76c, ACK))
        self.assertTrue(self.tx(0x499, STATIC) and self.tx(0x361, TRACK, 2) and self.stand_in() and self.stand_in(bus=2))

  def test_nothing_before_the_board_is_confirmed(self):
    self.status = lambda *_: None
    self.setUp()
    for bus in (0, 2):
      self.assertFalse(self.stand_in(bus=bus) or self.tx(0x499, STATIC, bus) or self.tx(0x361, TRACK, bus))

  def test_not_without_controls(self):
    for name, lose in self.LOSSES.items():
      with self.subTest(name):
        self.setUp()
        self.pedals(active=False)
        self.assertFalse(self.safety.get_controls_allowed())
        lose(self)
        self.pedals(active=False)
        self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_the_driver_comes_first(self):
    for name, act in (("brake", lambda: self.pedals(active=True, brake=True)), ("cancel", lambda: self.buttons(bytes.fromhex("0201fbc000000000"))),
                      ("main", lambda: self.buttons(MAIN)), ("op's cancel", lambda: self.assertTrue(self.tx(0x9d, CANCEL_OP)))):
      for later in (False, True):
        with self.subTest(name, later=later):
          self.setUp()
          self.status(0)
          act()
          if later:
            self.advance(50)
            self.radar()  # the board's second sign does not wipe it
          self.pedals(active=True)
          self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_a_press_just_before_the_loss(self):
    for ms, ok in ((400, False), (510, True)):
      self.setUp()
      self.buttons(MAIN)
      self.buttons()
      self.status()
      for _ in range(ms // 10):
        self.advance(10)
        self.pedals(active=True)
        self.status()
      self.safety.set_controls_allowed(True)
      self.status(0)
      self.assertEqual(self.tx(0x764, PROGRAMMING), ok, ms)

  def test_the_request_window(self):
    self.status(0)
    self.advance(999)
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.advance(1)
    self.pedals(active=True)
    self.assertFalse(self.tx(0x764, PROGRAMMING))
    # a radar heard only now, on a dead board that came back, opens it again
    self.radar()
    self.assertTrue(self.tx(0x764, PROGRAMMING))

  def test_a_board_that_filters_again_closes_it(self):
    self.status(0)
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.status()
    self.assertFalse(self.tx(0x764, PROGRAMMING))
    self.status(0x40)
    self.assertTrue(self.tx(0x764, PROGRAMMING))

  def test_the_radar_is_heard_once_per_silence(self):
    self.radar()
    self.advance(1100)
    self.pedals(active=True)
    self.radar()
    self.assertFalse(self.tx(0x764, PROGRAMMING))

  def test_restart_only_behind_an_answered_request(self):
    self.status(0)
    self.pedals(active=False, armed=True)
    self.assertFalse(self.tx(0x9d, SET))
    self.pedals(active=True)
    self.setUp()
    self.off()
    self.assertFalse(self.tx(0x9d, RES) and not self.safety.get_controls_allowed())
    self.pedals(active=False, armed=False)
    self.assertFalse(self.tx(0x9d, SET))
    self.assertTrue(self.tx(0x9d, MAIN))
    self.pedals(active=False, armed=True)
    self.assertFalse(self.tx(0x9d, MAIN))
    self.assertTrue(self.tx(0x9d, SET))
    self.pedals(active=True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_restart_ends_with_time_touch_and_count(self):
    for name, act in (("time", lambda: self.advance(2000)), ("gas", lambda: self.speed(gas=100)), ("set", lambda: self.buttons(SET)),
                      ("brake", lambda: self.pedals(active=False, brake=True)), ("cancel", lambda: self.buttons(bytes.fromhex("0201fbc000000000")))):
      with self.subTest(name):
        self.setUp()
        self.off()
        self.pedals(active=False, armed=True)
        self.assertTrue(self.tx(0x9d, SET))
        act()
        self.buttons(NO_BUTTON)
        self.speed()
        self.pedals(active=False, armed=True)
        self.assertFalse(self.tx(0x9d, SET))
    self.setUp()
    self.off()
    self.pedals(active=False, armed=True)
    self.assertEqual(sum(self.tx(0x9d, SET) for _ in range(40)), 20)

  def test_answers(self):
    for dat, ms, ok in ((ACK, 0, True), (ACK, 999, True), (ACK, 1000, False), (REFUSED, 0, False), (ACK[:3], 0, False)):
      self.setUp()
      self.status(0)
      self.assertTrue(self.tx(0x764, PROGRAMMING))
      self.advance(ms)
      self.rx(pkt(0x76c, dat))
      self.pedals(active=False, armed=True)
      self.assertEqual(self.tx(0x9d, SET), ok, (dat, ms))
    self.setUp()
    self.status(0)
    self.rx(pkt(0x76c, ACK))  # to nobody's request
    self.pedals(active=False, armed=True)
    self.assertFalse(self.tx(0x9d, SET))

  def test_a_radar_that_comes_back(self):
    self.off()
    self.advance(90)
    self.radar()  # on its way already
    self.assertFalse(self.tx(0x764, PROGRAMMING))
    self.assertTrue(self.tx(0x764, PRESENT))
    self.advance(20)
    self.radar()
    self.assertTrue(self.tx(0x764, PROGRAMMING))
    self.pedals(active=False, armed=True)
    self.assertFalse(self.tx(0x9d, SET))

  def test_needs_both_bits_and_the_teardown(self):
    for sp, param in ((MazdaSafetyFlagsSP.CAN_FILTER, self.PARAM), (MazdaSafetyFlagsSP.RADAR_FALLBACK, self.PARAM)):
      self.PARAM_SP, self.PARAM = sp, param
      self.setUp()
      self.status(0)
      self.pedals(active=False, armed=True)
      self.assertFalse(self.tx(0x9d, SET))

  def test_fuzz(self):
    """Any order of anything: no programming request but within 1 s of a sign of a lost board that came while controls were allowed,
    none after the driver ended it, and no press of openpilot's but behind an answer, untouched."""
    rng = random.Random(11)
    for _ in range(300):
      self.setUp()
      now, sign, ended, touched, acked, asked = 0, -1e9, False, False, False, -1e9
      pcm, armed = True, True
      status_t, owned, quiet, ack_t, off_btn = 0, True, True, -1e9, -1e9
      for _ in range(120):
        dt = rng.choice((1, 10, 20, 100, 300))
        now += dt
        self.advance(dt)
        ctrl = self.safety.get_controls_allowed()

        def lost(now=now, off_btn=off_btn):
          nonlocal sign, ended, touched, owned
          if self.ctrl_before:
            if now - sign >= 2000:
              ended, touched = now - off_btn < 500, False
            sign = now
          owned = False
        self.ctrl_before = ctrl
        op = rng.randrange(9)
        if op <= 1:
          pcm, armed = rng.random() < .8, rng.random() < .8
          brake = rng.random() < .1
          pcm &= armed
          if owned and now - status_t >= 400:
            lost()
          ended |= brake
          self.pedals(active=pcm, armed=armed, brake=brake)
          if rng.random() < .5 and pcm:
            self.safety.set_controls_allowed(True)
        elif op == 2:
          bits = rng.choice((0x60, 0x60, 0x40, 0x20, 0))
          if bits == 0x60:
            owned = quiet = True
          elif owned:
            lost()
          status_t = now
          self.status(bits)
        elif op == 3:
          if now - ack_t >= 100:
            if quiet:
              lost()
            quiet = acked = False
          self.radar(active=pcm)
        elif op == 4:
          dat = rng.choice((NO_BUTTON, SET, MAIN))
          if owned and now - status_t >= 400:
            lost()
          if dat == MAIN:
            ended, off_btn = True, now
          touched |= dat == SET
          self.buttons(dat)
        elif op == 5:
          if self.tx(0x764, PROGRAMMING):
            self.assertTrue(now - sign < 1000 and not ended and not acked and not owned, (now, sign, ended, acked, owned))
            asked = now
        elif op == 6:
          self.rx(pkt(0x76c, ACK))
          if now - asked < 1000 and not acked:
            acked, ack_t, quiet, asked = True, now, True, -1e9
        elif op == 7:
          self.assertEqual(self.tx(0x21c, bytes(8)), quiet)
        elif not ctrl:
          if self.tx(0x9d, rng.choice((SET, MAIN))):
            self.assertTrue(acked and now - sign < 2000 and not ended and not touched and not pcm, (now, sign, ended, touched, acked))
        self.assertTrue(pcm or not self.safety.get_controls_allowed())


class TestMazdaFilterFallbackKeepsTheFilter(TestMazdaCanFilterSafety):
  """Every check of the filter holds with the fallback on; only the transmit list is the teardown's, and shut until a loss."""
  TX_MSGS = [*TestMazdaCanFilterSafety.TX_MSGS, *[[a, b] for b in (0, 2) for a in (0x499, *range(0x361, 0x367))], [0x764, 0]]
  _safety_param_sp = FALLBACK

  def setUp(self):
    super().setUp()
    self._rx(libsafety_py.make_CANPacket(0x2a8, 0, bytes(7) + b"\x60"))


# not collected twice
del TestMazdaCanFilterSafety, Base, FilterBase

if __name__ == "__main__":
  unittest.main()
