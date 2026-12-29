"""fork: our sunnypilot flags never share a bit with upstream's (Auto Hold moved to 32 when upstream took 4 and retired 8
and 16, and to 128 when upstream took 32 for the angle EPS V6)."""
from opendbc.car import structs
from opendbc.car.mazda.values import MazdaSafetyFlags
from opendbc.sunnypilot.car.mazda.long_mode import apply_race_hold
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP


def test_sunnypilot_flags_share_no_bit():
  # __members__ lists aliases too, so two names on one value show up here
  values = [m.value for m in MazdaFlagsSP.__members__.values()]
  assert len(values) == len(set(values)) and all(v & (v - 1) == 0 for v in values)
  assert MazdaFlagsSP.AUTO_HOLD.value not in (4, 8, 16, 32)  # retired upstream bits
  assert MazdaSafetyFlagsSP.AUTO_HOLD == 4 and MazdaSafetyFlagsSP.TJA_BUTTON == 1


def test_a_pw67_races_with_the_forks_hold_rule_only():
  """Upstream's RACE_FEW_HOLDS names the same engine part: the fork's rule, the one driven, takes its place."""
  CP, CP_SP = structs.CarParams(), structs.CarParamsSP()
  CP.carFw = [structs.CarParams.CarFw(ecu="engine", fwVersion=b"PW67-188K2-E")]
  CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyParam=(MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.RACE_FEW_HOLDS | MazdaSafetyFlags.ANGLE).value)]
  apply_race_hold(CP, CP_SP)
  assert CP_SP.safetyParam & MazdaSafetyFlagsSP.RACE_HOLD_ON_CHANGE
  assert CP.safetyConfigs[0].safetyParam == (MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.ANGLE).value
