"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class MazdaSafetyFlagsSP:
  DEFAULT = 0
  # The physical TJA button is the MADS lateral switch; MRCC no longer drives the main edge.
  TJA_BUTTON = 1
  # fork: the radar teardown through the Smart CAN Filter (opendbc/car/mazda/can_filter.py): FILTER_CTRL (0x2A0) may be
  # sent, and no UDS or stand-in radar frames. Only with MazdaSafetyFlags.LONG.
  CAN_FILTER = 2
  # Auto Hold's button (0x203) may be pressed while the car reports it off (opendbc/car/mazda/auto_hold.py).
  AUTO_HOLD = 4


class MazdaFlagsSP(IntFlag):
  # Fitted to some trims only and not predicted by the fingerprint, so the driver declares it.
  TJA_BUTTON = 1
  # The cluster shows the held cruise speed over-read, displayed = held / 0.98 + 1 km/h
  # (ADR speedometer calibration, indicated never below true). Measured on a NZ CX-9 2021 (four
  # samples, zero residual, zoompilot/opendbc#7); NA and non-Oceania export clusters show the
  # CAN value exactly. Keyed on the Oceania WMI, so cruiseState.speedCluster is the dash number.
  OCEANIA_CLUSTER = 2
  # (4 was the angle EPS's plan-lead switch, 8 and 16 the older firmwares' low-speed hold and roll boost switches.)
  # fork: turn Auto Hold on once per ignition, so ignition off sets the parking brake (opendbc/car/mazda/auto_hold.py).
  # 32: 4 was upstream's ANGLE_NO_PLAN_LEAD and 8/16 are retired upstream bits.
  AUTO_HOLD = 32
  # fork: the radar teardown through the Smart CAN Filter, an inline board that keeps the radar online
  # (opendbc/car/mazda/can_filter.py): no UDS takeover, and the radar's tracks feed radard. 64: 4 is upstream's.
  CAN_FILTER = 64
