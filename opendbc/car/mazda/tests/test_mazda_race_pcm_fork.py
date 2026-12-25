"""fork: our sunnypilot flags never share a bit with upstream's (Auto Hold moved to 32 when upstream took 4 and retired 8
and 16, and to 128 when upstream took 32 for the angle EPS V6)."""
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP


def test_sunnypilot_flags_share_no_bit():
  # __members__ lists aliases too, so two names on one value show up here
  values = [m.value for m in MazdaFlagsSP.__members__.values()]
  assert len(values) == len(set(values)) and all(v & (v - 1) == 0 for v in values)
  assert MazdaFlagsSP.AUTO_HOLD.value not in (4, 8, 16, MazdaFlagsSP.V6_ANGLE_MODE_OFF.value)
  assert MazdaSafetyFlagsSP.AUTO_HOLD == 4 and MazdaSafetyFlagsSP.TJA_BUTTON == 1
