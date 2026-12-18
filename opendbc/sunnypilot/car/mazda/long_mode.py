"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from opendbc.car import Bus, structs
from opendbc.car.mazda.values import CAR, DBC, MazdaFlags, MazdaSafetyFlags, race_denied, race_pcm
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

# The driver's choice of how alpha long takes the car, read at car start: the radar teardown (RADAR_MODE_TEARDOWN,
# the interface's default), which silences the radar over UDS and stands in for it, or the radar race
# (RADAR_MODE_RACE), still being proven. The race is offered on any engine part openpilot read, except the ones it is
# known not to work on (values.race_denied): verified on the PCM classes it has been driven on (values.race_pcm),
# unverified on the rest.
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1
# fork: the radar teardown through the Smart CAN Filter, an inline board between the radar and the car
# (opendbc/car/mazda/can_filter.py): no UDS, the radar stays online (its AEB and tracks), and the board drops its cruise
# frames toward the car while openpilot sends its own. Bench-tested on the CX-5 2022 only.
RADAR_MODE_CAN_FILTER = 2


def race_chosen(params_dict: dict[str, str]) -> bool:
  """Only an explicit race; anything else is the teardown."""
  try:
    return int(params_dict.get(RADAR_MODE_PARAM) or RADAR_MODE_TEARDOWN) == RADAR_MODE_RACE
  except (TypeError, ValueError):
    return False


def can_filter_chosen(params_dict: dict[str, str]) -> bool:
  """fork: only an explicit Smart CAN Filter."""
  try:
    return int(params_dict.get(RADAR_MODE_PARAM) or RADAR_MODE_TEARDOWN) == RADAR_MODE_CAN_FILTER
  except (TypeError, ValueError):
    return False


def can_filter_offered(CP: structs.CarParams) -> bool:
  """fork: the Smart CAN Filter is offered where it was bench-tested: the CX-5 2022 with alpha long available."""
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and CP.carFingerprint == CAR.MAZDA_CX5_2022


def engine_fw(CP: structs.CarParams) -> list[bytes]:
  return [fw.fwVersion for fw in CP.carFw if fw.ecu == 'engine']


def race_offered(CP: structs.CarParams) -> bool:
  """From the engine part in carFw, not a flag, so the settings show it from a CarParams any build cached: right
  after an install, before the car starts. Any read part the race is not known to fail on."""
  fw = engine_fw(CP)
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and bool(fw) and not race_denied(fw)


def race_verified(CP: structs.CarParams) -> bool:
  """The race has been driven on this engine part's class (values.race_pcm)."""
  return race_pcm(engine_fw(CP))


def apply_long_mode(CP: structs.CarParams, params_dict: dict[str, str]) -> None:
  """Switch alpha long from the interface's radar teardown to the radar race (mazda.h, mazda_race_build) where it is
  offered and the driver chose it: the radar keeps engagement, the dash, the standstill hold and the camera's AEB
  inputs, and openpilot keeps its tracks. Runs before the interface builds its CarState and CarController, which
  read the flag."""
  if not (CP.openpilotLongitudinalControl and race_offered(CP) and race_chosen(params_dict)):
    return
  CP.flags &= ~MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam = (safety.safetyParam & ~MazdaSafetyFlags.LONG.value) | MazdaSafetyFlags.RADAR_RACE.value
  # the live radar's tracks, as the interface's radar verdict has them
  CP.radarUnavailable = Bus.radar not in DBC[CP.carFingerprint] or bool(CP.flags & MazdaFlags.G46L_RADAR)


def apply_can_filter(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """fork: keep the radar teardown's controller, but through the Smart CAN Filter in place of the UDS takeover, where it
  is offered and the driver chose it. Runs after apply_long_mode (the race clears the teardown) and before the interface
  builds its CarState and CarController, which read the flag."""
  if not (CP.openpilotLongitudinalControl and CP.flags & MazdaFlags.RADAR_TEARDOWN and can_filter_offered(CP) and
          can_filter_chosen(params_dict)):
    return
  CP_SP.flags |= MazdaFlagsSP.CAN_FILTER.value
  CP_SP.safetyParam |= MazdaSafetyFlagsSP.CAN_FILTER
  # The radar stays online behind the board, so its tracks (0x361-0x366) feed radard again. The G46L never publishes
  # them and stays vision-only.
  CP.radarUnavailable = Bus.radar not in DBC[CP.carFingerprint] or bool(CP.flags & MazdaFlags.G46L_RADAR)
