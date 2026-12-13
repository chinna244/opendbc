"""fork: the radar race is verified on the CX-5 2022's PW67 PCM (upstream lists it too), and our sunnypilot flags never share a bit with
upstream's (Auto Hold moved to 32 when upstream took 4 and retired 8 and 16)."""
from opendbc.car.mazda.values import MazdaSafetyFlags, race_pcm, race_safety_param
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

PW67 = b'PW67-188K2-E\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00'  # routes 00000021/00000022


def test_pw67_is_offered_the_race_with_the_bus_hold():
  assert race_pcm([PW67])
  assert race_safety_param([PW67]) == MazdaSafetyFlags.RADAR_RACE | MazdaSafetyFlags.PCM_HOLD  # not a known Denso part


def test_other_pw_parts_are_not_verified():
  assert not race_pcm([b'PW66-188K2-E'])
  assert not race_pcm([b'PW67188K2-E'])


def test_sunnypilot_flags_share_no_bit():
  values = [m.value for m in MazdaFlagsSP.__members__.values()]
  assert len(values) == len(set(values)) and all(v & (v - 1) == 0 for v in values)
  assert MazdaFlagsSP.AUTO_HOLD.value not in (4, 8, 16)
  assert MazdaSafetyFlagsSP.AUTO_HOLD == 4 and MazdaSafetyFlagsSP.TJA_BUTTON == 1
