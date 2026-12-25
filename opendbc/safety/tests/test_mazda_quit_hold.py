#!/usr/bin/env python3
"""The radar race's radar-quit hold (mazda_race.h): the radar ends its own cruise with no brake and no button, and the race
keeps the PCM in cruise until the driver or openpilot ends it, the PCM leaves, controls drop or the radar is back."""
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

  def _op_cancel(self):
    msg = self.packer.make_can_msg_safety("CRZ_BTNS", 0, {"CAN_OFF": 1})
    self.assertTrue(self.safety.safety_tx_hook(msg))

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

  def test_the_radars_own_quit_is_held(self):
    for _ in range(50):
      self.assertTrue(self._held(self._radar(False)))
      self.assertTrue(self.safety.get_controls_allowed())
    # the radar back: its own frames again, the race as before
    ok, dat = self._radar(True)
    self.assertTrue(ok and dat[4] & ACC)
    self.assertTrue(self.safety.get_controls_allowed())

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
                      ("mode_x", lambda: self._button(MODE_X=1)), ("main", lambda: self._button(BIT1_INV=1)),
                      ("openpilot cancel", self._op_cancel)):
      with self.subTest(name=name):
        self.setUp()
        self._ends_with_ended(end)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_the_pcm_leaving_ends_it(self):
    self.assertTrue(self._held(self._radar(False)))
    self._pedals(False)
    self.assertFalse(self._radar(False)[0])
    self.assertFalse(self.safety.get_controls_allowed())

  def test_openpilot_going_quiet_ends_it(self):
    self.assertTrue(self._held(self._radar(False)))
    info = race_radar_msg(self.packer, active=False, ctr=self.ctr)
    ok, dat = race_build(self.safety, info, self.op, age_us=200000)
    self.assertTrue(ok and dat[4] & ENDED and not dat[4] & ACC)

  def test_an_emergency_in_a_hold_reaches_the_brakes_whole(self):
    # the brake ECU drops the radar's own frame as a repeat of the hold's last: the panda sends it again on the next counter
    self.assertTrue(self._held(self._radar(False)))
    info = race_radar_msg(self.packer, active=False, ctr=self.ctr % 16)
    dat = bytearray(info[0].data[0:8])
    dat[0] |= 60 << 2  # the deceleration level
    dat[4] |= ENDED
    dat[7] = crz_info_checksum(dat)
    ok, out = race_build(self.safety, libsafety_py.make_CANPacket(0x21b, 0, bytes(dat)), self.op)
    self.assertTrue(ok)
    self.assertEqual(bytes(dat[:6]), bytes(out[:6]))
    self.assertEqual(((dat[6] & 0xF) + 1) & 0xF, out[6] & 0xF)
    self.assertEqual(crz_info_checksum(out), out[7])

  def test_a_radar_that_quit_in_its_own_stop_gives_no_accel(self):
    # off, its accel field reads full scale; its stop or release bits would have kept it
    for b5, b6 in ((0x04, 0x10), (0, 0x40), (0x04, 0)):
      for accel in (-1.0, 0.3):
        with self.subTest(b5=b5, b6=b6, accel=accel):
          self.setUp()
          self.op = race_accel_msg(self.packer, accel)
          self.assertTrue(self._held(self._radar(False)))
          info = race_radar_msg(self.packer, active=False, ctr=self.ctr % 16)
          dat = bytearray(info[0].data[0:8])
          dat[2], dat[3], dat[4] = dat[2] | 0x03, 0xFF, 0xD0
          dat[5] |= b5
          dat[6] |= b6
          dat[7] = crz_info_checksum(dat)
          ok, out = race_build(self.safety, libsafety_py.make_CANPacket(0x21b, 0, bytes(dat)), self.op)
          self.assertTrue(ok)
          self.assertAlmostEqual(accel, (((out[2] << 16 | out[3] << 8 | out[4]) >> 5 & 0x1fff) - 4096) / 1024, delta=0.002)
          self.assertFalse(out[6] & 0x40)
          self.assertEqual(crz_info_checksum(out), out[7])

  def test_held_at_any_speed_and_wheel_angle_with_and_without_the_angle_eps(self):
    # the FSC faults came at 16 to 64 mph and the straight ones at 22 and 30, none of them with the wheel turned
    for param in (PARAM, MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.EPS_HW):
      for speed, angle in ((0., 0), (1.5, -396), (10., 0), (13.4, 1), (28.6, 4)):
        for hands_off in (True, False):   # a fault has no hands-off cancel with it
          with self.subTest(param=param, speed=speed, hands_off=hands_off):
            self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, param)
            self.safety.init_tests()
            self.safety.set_controls_allowed(True)
            self._speed(speed)
            self._angle(angle)
            self._pedals(cruise=True)
            self._radar(True)
            for _ in range(20):
              self.assertTrue(self._held(self._radar(False, hands_off=hands_off)))
              self.assertTrue(self.safety.get_controls_allowed())

  def test_it_has_no_time_limit(self):
    for _ in range(6000):  # 2 min
      self.assertTrue(self._held(self._radar(False)))
    self._pedals(True, brake=True)
    ok, dat = self._radar(False)
    self.assertTrue(ok and dat[4] & ENDED and not dat[4] & ACC)

  def test_a_quit_the_driver_or_openpilot_asked_for_is_never_held(self):
    for name, setup in (("brake", lambda: self._pedals(True, brake=True)), ("cancel", lambda: self._button(CANCEL=1)),
                        ("can_off", lambda: self._button(CAN_OFF=1)), ("main", lambda: self._button(BIT1_INV=1)),
                        ("mode_y", lambda: self._button(MODE_Y=1)), ("openpilot cancel", self._op_cancel),
                        ("pcm", lambda: self._pedals(False)), ("controls", lambda: self.safety.set_controls_allowed(False))):
      with self.subTest(name=name):
        self.setUp()
        setup()
        for _ in range(60):
          self.assertFalse(self._held(self._radar(False)))

  def test_a_hold_that_ended_does_not_come_back(self):
    self.assertTrue(self._held(self._radar(False)))
    self._pedals(True, brake=True)
    self._radar(False)
    self._pedals(True)
    for _ in range(100):
      self.assertFalse(self._held(self._radar(False)))

  def test_openpilots_command_goes_through_it(self):
    self._radar(False)
    for accel in (-3.5, -1.2, 0., 0.5, 2.0):
      self.op = race_accel_msg(self.packer, accel)
      ok, dat = self._radar(False)
      got = (((dat[2] << 16 | dat[3] << 8 | dat[4]) >> 5 & 0x1fff) - 4096) / 1024
      self.assertTrue(ok)
      self.assertAlmostEqual(accel, got, delta=0.002)

  def test_the_panda_measures_nothing_on_a_held_stop(self):
    # stopped with the radar's cruise off is when it measures the PCM's read, and it sends no race frame meanwhile: in a hold
    # that would let the car's brake go at a stop. CRZ_ENDED clear is the case the radar's own bit does not cover
    self._speed(0.)
    self.assertTrue(self._held(self._radar(False)))
    idle = race_radar_msg(self.packer, active=False, ctr=self.ctr % 16)
    self.assertFalse(self.safety.safety_race_idle(idle))
    self._pedals(True, brake=True)
    self._radar(False)
    self.assertFalse(self.safety.safety_race_idle(idle))   # the PCM still being told to leave
    self._pedals(False)
    self.assertTrue(self.safety.safety_race_idle(idle))

  def test_only_the_radars_own_leaving_starts_it(self):
    # a radar already out of cruise, with the PCM's bit and controls on: nothing the radar quit, nothing to hold
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, PARAM)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._pedals(cruise=True)
    self.assertFalse(self._held(self._radar(False)))

  def test_nothing_is_held_outside_the_race(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, MazdaSafetyFlags.EPS_HW)
    self.safety.init_tests()
    self.safety.set_controls_allowed(True)
    self._pedals(cruise=True)
    self._radar(True)
    self._radar(False)
    self.assertFalse(self.safety.get_controls_allowed())


if __name__ == "__main__":
  unittest.main()
