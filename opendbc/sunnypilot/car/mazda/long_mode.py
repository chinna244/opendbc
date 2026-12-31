"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from collections.abc import Callable
from functools import cache
from pathlib import Path
from typing import Any, NamedTuple

from opendbc.car import Bus, structs
from opendbc.car.mazda.values import CAR, DBC, RACE_PLATFORMS, MazdaFlags, MazdaSafetyFlags, long_capable, race_denied, race_few_holds, radar_race
from opendbc.sunnypilot.car.mazda.values import MazdaFlagsSP, MazdaSafetyFlagsSP

# How openpilot longitudinal takes a Mazda, settled at car start. Two ways to do it: the radar race (the panda
# splices openpilot's accel into the live radar's CRZ_INFO: the radar keeps engagement, the dash, the standstill
# hold, its tracks and the car's emergency braking) and the radar teardown (the radar silenced over UDS and openpilot
# standing in for it: no tracks, no radar emergency braking). And two ways a car is offered them (long_offer):
#
# - by default: a platform the race is driven on (values.RACE_PLATFORMS), its engine part read and not one the race
#   is known to fail on. Longitudinal is on, by the race, with no alpha switch; the one setting hands cruise back to
#   the car's own MRCC (STOCK_CRUISE_PARAM)
# - by the alpha switch: every other car longitudinal can run on, and a default car held on this interface
#   (HOLD_PARAM). By the teardown, unless the driver picks the race (RADAR_MODE_PARAM) where it is offered
RADAR_MODE_PARAM = "MazdaRadarMode"
RADAR_MODE_TEARDOWN = 0
RADAR_MODE_RACE = 1
# fork: the radar teardown through the Smart CAN Filter, an inline board between the radar and the car
# (opendbc/car/mazda/can_filter.py): no UDS, the radar stays online (its AEB and tracks), and the board drops its cruise
# frames toward the car while openpilot sends its own. Bench-tested on the CX-5 2022 only.
RADAR_MODE_CAN_FILTER = 2
STOCK_CRUISE_PARAM = "MazdaStockCruise"
# Why a car the race is the default on is on the alpha interface all the same. Unset until the device's settings
# have been carried over once (sunnypilot params_migration).
HOLD_PARAM = "MazdaAlphaLong"
HOLD_NONE = 0
HOLD_KEPT = 1         # set up on alpha long by the teardown before the default existed
HOLD_RACE_FAILED = 2  # the race failed its first drives here (sunnypilot selfdrive/car/race_trial.py)


DEVICE_MODEL = Path("/sys/firmware/devicetree/base/model")


@cache
def panda_can_race() -> bool:
  """Not the comma three's: its STM32F4 has no race slot driver (panda board/drivers/race_none.h), so openpilot's
  accel would go nowhere while the car's own cruise drove on."""
  try:
    return "comma tici" not in DEVICE_MODEL.read_text()
  except OSError:
    return True  # a PC


class LongOffer(NamedTuple):
  """How a car is offered openpilot longitudinal, and what its settings make of it. For card, the settings screens
  and sunnylink alike, so they cannot disagree."""
  alpha_switch: bool = False   # the alpha switch turns longitudinal on
  stock_switch: bool = False   # longitudinal is the default: STOCK_CRUISE_PARAM hands cruise back to the car
  radar_method: bool = False   # under the alpha switch the driver may pick the race (RADAR_MODE_PARAM)
  untested: bool = False       # ... on a platform the race has not been driven on
  failed: bool = False         # ... after it failed here
  on: bool = False             # openpilot longitudinal, as the settings stand
  race: bool = False           # ... by the race


def can_filter_chosen(params_dict: dict) -> bool:
  """fork: only an explicit Smart CAN Filter."""
  return _int(params_dict.get(RADAR_MODE_PARAM)) == RADAR_MODE_CAN_FILTER


def can_filter_offered(CP: structs.CarParams) -> bool:
  """fork: the Smart CAN Filter is offered where it was bench-tested: the CX-5 2022 with alpha long available."""
  return CP.brand == "mazda" and CP.alphaLongitudinalAvailable and CP.carFingerprint == CAR.MAZDA_CX5_2022


def long_offer(candidate, capable: bool, car_fw, get: Callable[[str], Any], alpha_long: bool) -> LongOffer:
  """From the platform, the firmware and the settings alone: card asks before CarParams exists (capable from
  values.long_capable), the settings screens of a CarParams from any earlier start (its alphaLongitudinalAvailable).
  An unread engine part cannot be held against the deny list, so the race is not offered on one. Nor is it on a
  comma three (panda_can_race): a Mazda there has the alpha switch and the teardown."""
  if not capable:
    return LongOffer()
  engine = [fw.fwVersion for fw in car_fw if fw.ecu == 'engine']
  offered = bool(engine) and not race_denied(engine) and panda_can_race()
  supported = offered and candidate in RACE_PLATFORMS
  hold = _int(get(HOLD_PARAM))
  # fork: a stored Smart CAN Filter is a choice of the alpha interface: never raced instead, whatever the hold says
  if supported and hold == HOLD_NONE and _int(get(RADAR_MODE_PARAM)) != RADAR_MODE_CAN_FILTER:
    on = not get(STOCK_CRUISE_PARAM)
    return LongOffer(stock_switch=True, on=on, race=on)
  return LongOffer(alpha_switch=True, radar_method=offered, untested=offered and not supported, failed=hold == HOLD_RACE_FAILED,
                   on=alpha_long, race=alpha_long and offered and _int(get(RADAR_MODE_PARAM)) == RADAR_MODE_RACE)


def car_long_offer(CP: structs.CarParams, get: Callable[[str], Any], alpha_long: bool) -> LongOffer:
  return long_offer(CP.carFingerprint, CP.alphaLongitudinalAvailable, CP.carFw, get, alpha_long)


def long_on(candidate, car_fw, get: Callable[[str], Any], alpha_long: bool) -> bool:
  """What card builds CarParams on in place of the alpha switch."""
  return long_offer(candidate, long_capable(candidate, car_fw), car_fw, get, alpha_long).on


def apply_long_mode(CP: structs.CarParams, params_dict: dict) -> None:
  """Longitudinal goes from the interface's radar teardown to the radar race (mazda.h, mazda_race_build) where the
  race is the default or the driver chose it. Runs before the interface builds its CarState and CarController,
  which read the flag."""
  if not car_long_offer(CP, params_dict.get, CP.openpilotLongitudinalControl).race:
    return
  CP.flags &= ~MazdaFlags.RADAR_TEARDOWN.value
  safety = CP.safetyConfigs[0]
  safety.safetyParam = (safety.safetyParam & ~MazdaSafetyFlags.LONG.value) | MazdaSafetyFlags.RADAR_RACE.value
  if race_few_holds([fw.fwVersion for fw in CP.carFw if fw.ecu == 'engine']):
    safety.safetyParam |= MazdaSafetyFlags.RACE_FEW_HOLDS.value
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


def apply_radar_fallback(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
  """fork: the race hands over to the radar teardown when the radar faults (car/mazda/radar_fallback.py), and the Smart CAN Filter
  when its board drops out (car/mazda/filter_fallback.py), on the CX-5 2022, whose radar's fault bit and answer to the takeover
  are on record. Runs after apply_long_mode and apply_can_filter."""
  if (radar_race(CP) or CP_SP.flags & MazdaFlagsSP.CAN_FILTER) and CP.carFingerprint == CAR.MAZDA_CX5_2022:
    CP_SP.flags |= MazdaFlagsSP.RADAR_FALLBACK.value
    CP_SP.safetyParam |= MazdaSafetyFlagsSP.RADAR_FALLBACK


# fork: engine parts seen to ignore the radar's repeated frame, by their echo (route 00000076 t+138.8)
IGNORES_REPEATS = (b"PW67-188K2",)


def apply_race_hold(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
  """fork: the race's bus holds run only for a command the engine may not have, on a part that ignores a repeat. Runs after
  apply_long_mode."""
  if radar_race(CP) and any(fw.ecu == "engine" and bytes(fw.fwVersion).startswith(IGNORES_REPEATS) for fw in CP.carFw):
    CP_SP.safetyParam |= MazdaSafetyFlagsSP.RACE_HOLD_ON_CHANGE
    CP.safetyConfigs[0].safetyParam &= ~MazdaSafetyFlags.RACE_FEW_HOLDS.value  # upstream's rule for the same parts


def _int(value) -> int:
  try:
    return int(value or 0)
  except (TypeError, ValueError):
    return 0
