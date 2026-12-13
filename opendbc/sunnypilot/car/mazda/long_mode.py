"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import Bus, structs
from opendbc.car.mazda.values import DBC, MazdaFlags, MazdaSafetyFlags, pcm_id, race_pcm, race_safety_param, radar_race

# The driver's choice of how alpha long takes the car, read at car start: the radar teardown (RADAR_MODE_TEARDOWN,
# the interface's default), which silences the radar over UDS and stands in for it, or the radar race
# (RADAR_MODE_RACE), still being proven. The race is offered on any engine part openpilot read: verified on the PCM
# classes it has been driven on (values.race_pcm), unverified on the rest, where card stores the part in RACE_LOST_PARAM
# at the first loss (carstate.race_lost) and the race is no longer offered for it.
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1
RACE_LOST_PARAM = "MazdaRaceLostPcm"


def race_chosen(params_dict: dict[str, str]) -> bool:
  """Only an explicit race; anything else is the teardown."""
  try:
    return int(params_dict.get(RADAR_MODE_PARAM) or RADAR_MODE_TEARDOWN) == RADAR_MODE_RACE
  except (TypeError, ValueError):
    return False


def engine_fw(CP: structs.CarParams) -> list[bytes]:
  return [fw.fwVersion for fw in CP.carFw if fw.ecu == 'engine']


def _text(value) -> str:
  if isinstance(value, bytes):
    return value.decode(errors='replace')
  return value or ""


def race_lost(CP: structs.CarParams, lost_pcm) -> bool:
  """The race lost on this unverified engine part on an earlier drive (RACE_LOST_PARAM); never on a verified one."""
  fw = engine_fw(CP)
  return bool(fw) and not race_pcm(fw) and _text(lost_pcm) == pcm_id(fw)


def race_offered(CP: structs.CarParams, lost_pcm=None) -> bool:
  """From the engine part in carFw, not a flag, so the settings show it from a CarParams any build cached: right
  after an install, before the car starts. Any read part, except an unverified one the race already lost on."""
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and bool(engine_fw(CP)) and not race_lost(CP, lost_pcm)


def race_verified(CP: structs.CarParams) -> bool:
  """The race has been driven on this engine part's class (values.race_pcm)."""
  return race_pcm(engine_fw(CP))


def race_unverified_pcm(CP: structs.CarParams) -> str:
  """The engine part RACE_LOST_PARAM stores at a loss: set only while racing on a part the race is not verified on."""
  fw = engine_fw(CP)
  return pcm_id(fw) if radar_race(CP) and fw and not race_pcm(fw) else ""


def apply_long_mode(CP: structs.CarParams, params_dict: dict[str, str]) -> None:
  """Switch alpha long from the interface's radar teardown to the radar race (mazda.h, mazda_race_build) where it is
  offered and the driver chose it: the radar keeps engagement, the dash, the standstill hold and the camera's AEB
  inputs, and openpilot keeps its tracks. Runs before the interface builds its CarState and CarController, which
  read the flag."""
  if not (CP.openpilotLongitudinalControl and race_offered(CP, params_dict.get(RACE_LOST_PARAM)) and race_chosen(params_dict)):
    return
  CP.flags &= ~MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam = (safety.safetyParam & ~MazdaSafetyFlags.LONG.value) | race_safety_param(engine_fw(CP))
  # the live radar's tracks, as the interface's radar verdict has them
  CP.radarUnavailable = Bus.radar not in DBC[CP.carFingerprint] or bool(CP.flags & MazdaFlags.G46L_RADAR)
