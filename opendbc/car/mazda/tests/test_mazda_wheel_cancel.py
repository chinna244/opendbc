"""The wheel's cancel press (CRZ_BTNS bit 1, inverse bit 18) suppresses ICBM but makes no cancel event."""
from opendbc.car import structs
from opendbc.car.mazda.tests.test_mazda_mads_main_on import StandbyRig

ButtonType = structs.CarState.ButtonEvent.Type
# recorded on the car (routes 00000042 t430.6, 00000044 t243.4): idle, then the wheel's cancel press
IDLE = bytes.fromhex('0001ffe400000000')
WHEEL_CANCEL = bytes.fromhex('0201fbf000000000')
# bit 1 set without its inverse cleared: not a valid press
BAD_INVERSE = bytes.fromhex('0201fff000000000')


def cancel_events(cs):
  return [be.pressed for be in cs.buttonEvents if be.type == ButtonType.cancel]


def test_wheel_cancel_sets_flag_without_event():
  rig = StandbyRig(alpha_long=True)
  rig.step(raw=IDLE, cruise=True)
  assert rig.ci.CS.cancel_button == 0
  cs = rig.step(raw=WHEEL_CANCEL, cruise=True)
  assert rig.ci.CS.cancel_button == 1
  assert cancel_events(cs) == []
  cs = rig.step(raw=IDLE)
  assert rig.ci.CS.cancel_button == 0
  assert cancel_events(cs) == []


def test_bit1_with_inverse_still_set_is_ignored():
  rig = StandbyRig(alpha_long=True)
  rig.step(raw=IDLE, cruise=True)
  cs = rig.step(raw=BAD_INVERSE, cruise=True)
  assert rig.ci.CS.cancel_button == 0
  assert cancel_events(cs) == []


def test_can_off_keeps_flag_and_event():
  rig = StandbyRig(alpha_long=True)
  rig.step(raw=IDLE, cruise=True)
  cs = rig.step(buttons={'CAN_OFF': 1, 'CAN_OFF_INV': 0}, cruise=True)
  assert rig.ci.CS.cancel_button == 1
  assert cancel_events(cs) == [True]
  cs = rig.step(raw=IDLE)
  assert rig.ci.CS.cancel_button == 0
  assert cancel_events(cs) == [False]
