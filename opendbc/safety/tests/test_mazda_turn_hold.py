#!/usr/bin/env python3
"""The radar race's tight-turn hold (mazda_race.h): the radar cancels its own cruise past ~390 deg at a crawl, and the race
keeps the PCM in cruise until the radar is back, the driver brakes or cancels, the PCM leaves, controls drop or time runs out."""
import unittest

from opendbc.car.mazda.mazdacan import crz_info_checksum
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.test_mazda import race_accel_msg, race_radar_msg, race_build
from opendbc.safety.tests.test_mazda_angle import steer_bytes

PARAM = MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.EPS_HW | MazdaSafetyFlags.ANGLE
ACC = 0x02  # CRZ_INFO byte 4: ACC_ACTIVE
ENDED = 0x10


class TestMazdaTurnHold(unittest.TestCase):
  def setUp(self):
    self.packer = CANPackerSafety("mazda_2017")
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, PARAM)
    self.safety.init_tests()
    self.t = 0
    self.ctr = 0
    self.op = race_accel_msg(self.packer, 0.3)
    self._advance()
    self.safety.set_controls_allowed(True)
    self._speed(1.5)
    self._angle(-396)
    self._pedals(cruise=True)
    self._radar(True)

  def _advance(self, us=20000):
    self.t += us
    self.safety.set_timer(self.t)

  def _rx(self, msg):
    self.assertTrue(self.safety.safety_rx_hook(msg))

  def _speed(self, ms):
    self._rx(self.packer.make_can_msg_safety("ENGINE_DATA", 0, {"SPEED": ms * 3.6}))

  def _angle(self, deg):
    self._rx(libsafety_py.make_CANPacket(0x082, 0, steer_bytes(int(round(deg * 10)))))

  def _pedals(self, cruise, brake=False):
    self._rx(self.packer.make_can_msg_safety("PEDALS", 0, {"ACC_ACTIVE": int(cruise), "BRAKE_ON": int(brake)}))

  def _button(self, **btn):
    self._rx(self.packer.make_can_msg_safety("CRZ_BTNS", 0, btn))

  def _radar(self, active, hands_off=None):
    """One radar burst: CRZ_INFO, then CRZ_CTRL. Returns what the race builds from the CRZ_INFO."""
    info = race_radar_msg(self.packer, active=active, ctr=self.ctr % 16)
    dat = bytearray(info[0].data[0:8])
    if not active:  # the radar's own cancel frame: no command, CRZ_ENDED, set not allowed
      dat[4] = (dat[4] & ~0x04) | ENDED
      dat[7] = crz_info_checksum(dat)
      info = libsafety_py.make_CANPacket(0x21b, 0, bytes(dat))
    self.ctr += 1
    self._rx(info)
    built = race_build(self.safety, info, self.op)
    self._rx(self.packer.make_can_msg_safety("CRZ_CTRL", 0, {"CRZ_ACTIVE": int(active), "CRZ_AVAILABLE": 1,
                                                             "HANDS_OFF_STEERING": int(not active if hands_off is None else hands_off)}))
    self._advance()
    return built

  def _held(self, built):
    ok, dat = built
    return ok and bool(dat[4] & ACC) and not dat[4] & (ENDED | 0x08)

  def test_the_turn_cancel_is_held(self):
    for _ in range(50):
      self.assertTrue(self._held(self._radar(False)))
      self.assertTrue(self.safety.get_controls_allowed())
    # the radar back: its own frames again, the race as before
    ok, dat = self._radar(True)
    self.assertTrue(ok and dat[4] & ACC)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_no_hold_without_the_turn_the_crawl_or_the_cruise(self):
    for name, setup in (("angle", lambda: self._angle(-300)), ("speed", lambda: self._speed(6.)),
                        ("brake", lambda: self._pedals(True, brake=True)), ("cancel", lambda: self._button(CANCEL=1)),
                        ("can_off", lambda: self._button(CAN_OFF=1)), ("pcm", lambda: self._pedals(False)),
                        ("controls", lambda: self.safety.set_controls_allowed(False))):
      with self.subTest(name=name):
        self.setUp()
        setup()
        self.assertFalse(self._held(self._radar(False)))
        self.assertFalse(self._held(self._radar(False)))

  def test_no_hold_without_the_radars_hands_off(self):
    self._radar(False, hands_off=False)
    self.assertFalse(self._held(self._radar(False, hands_off=False)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_a_recent_cancel_press_is_the_drivers(self):
    self._button(CANCEL=1)
    self._advance(400000)
    self._angle(-396)
    self.assertFalse(self._held(self._radar(False)))
    self.setUp()
    self._button(CANCEL=1)
    self._advance(500000)
    self._angle(-396)
    self.assertTrue(self._held(self._radar(False)))

  def _ends_with_ended(self, end):
    self.assertTrue(self._held(self._radar(False)))
    end()
    ok, dat = self._radar(False)
    self.assertTrue(ok and not dat[4] & ACC and dat[4] & ENDED, dat.hex())

  def test_the_driver_ends_it_and_the_pcm_is_told(self):
    for name, end in (("brake", lambda: self._pedals(True, brake=True)), ("cancel", lambda: self._button(CANCEL=1)),
                      ("mode_x", lambda: self._button(MODE_X=1))):
      with self.subTest(name=name):
        self.setUp()
        self._ends_with_ended(end)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_the_pcm_leaving_ends_it(self):
    self.assertTrue(self._held(self._radar(False)))
    self._pedals(False)
    self.assertFalse(self._radar(False)[0])
    self.assertFalse(self.safety.get_controls_allowed())

  def test_it_times_out_and_tells_the_pcm_for_a_second(self):
    for _ in range(399):
      self.assertTrue(self._held(self._radar(False)))
    ended = [self._radar(False) for _ in range(60)]
    self.assertTrue(all(ok and d[4] & ENDED and not d[4] & ACC for ok, d in ended[1:49]), [d.hex() for _, d in ended[:5]])
    self.assertFalse(ended[-1][0])
    self.assertFalse(self.safety.get_controls_allowed())

  def test_openpilot_going_quiet_ends_it(self):
    self.assertTrue(self._held(self._radar(False)))
    info = race_radar_msg(self.packer, active=False, ctr=self.ctr)
    ok, dat = race_build(self.safety, info, self.op, age_us=200000)
    self.assertTrue(ok and dat[4] & ENDED and not dat[4] & ACC)

  def test_an_emergency_in_a_hold_is_the_radars(self):
    self.assertTrue(self._held(self._radar(False)))
    info = race_radar_msg(self.packer, active=False, ctr=self.ctr)
    dat = bytearray(info[0].data[0:8])
    dat[0] |= 60 << 2  # the deceleration level
    dat[4] |= ENDED
    dat[7] = crz_info_checksum(dat)
    ok, out = race_build(self.safety, libsafety_py.make_CANPacket(0x21b, 0, bytes(dat)), self.op)
    # not raced: the radar is out of cruise, so its frame goes to the brakes untouched
    self.assertFalse(ok and out[4] != dat[4])

  def test_stopped_it_does_not_time_out(self):
    self.assertTrue(self._held(self._radar(False)))
    self._speed(0.)
    for _ in range(1000):  # 20 s
      self._angle(-396)
      self.assertTrue(self._held(self._radar(False)))
    self._speed(1.)
    for _ in range(399):
      self._angle(-396)
      self.assertTrue(self._held(self._radar(False)))
    self._radar(False)
    ok, dat = self._radar(False)
    self.assertTrue(ok and dat[4] & ENDED and not dat[4] & ACC)

  def test_no_hold_without_the_angle_eps(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.EPS_HW)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._speed(1.5)
    self._pedals(cruise=True)
    self._radar(True)
    self.assertFalse(self._held(self._radar(False)))


if __name__ == "__main__":
  unittest.main()
