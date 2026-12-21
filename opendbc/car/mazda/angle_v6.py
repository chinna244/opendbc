"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS V6 (build 0x16) on the host: log-only telemetry and checks for the first V6 drives (zoompilot-research
eps_angle v6_2026-12-21, V6_IMPL_SPEC.md W7 and V6-T1, D02 sections 5 and 10, D03, D05 M10). Nothing here feeds the
controller, the panda or an alert: carstate updates a LimitWatch after everything it acts on, and card_ext copies its
values to carStateSP for the logs and zoomlink's angle report. A failure inside it is logged once and turns it off.

- The applied ceiling and slew. The EPS sends no dlim or slew (D05 amendment A10); they follow from the image it runs (its
  CAL_ID, V6_ROWS: D03's rows), the raised flag on its LIMIT page and the speed on its SPEED page, computed here as the cave
  computes them (V6-C0, V6-C1), in table units (u) and 0x241 counts per second.
- Page LIMIT's flags counted over the drive (D06 section 9 item 8): ZONE, TWIN and RATE pages, and those that came while no
  hand was on the wheel (D02 section 10 stops a stage on a flag set hands-off).
- The wheel rate from this side's own 0x082 angle against 1.5 x rate_row(v) + 5 deg/s (D02 section 5, the rate half the EPS
  does not enforce), while the EPS steers: excursions, those hands-off, and the largest rate over the threshold.
- The EPS's speed (SPEED page SPD_USED) against carState's (vEgoRaw, the wheel speeds; D02 F6, recommended log-only).
"""
from collections import deque

from opendbc.car import DT_CTRL
from opendbc.car.carlog import carlog
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.mazda import angle

# ---- the cave's tables (spec30 consts.py, V6 section; the tests check them against it when the spec is present) ----
AXIS6 = (0, 40, 80, 120, 160, 240)          # V6-C0: interp6's axis, raw 0.5 km/h
RECIP6 = (1638, 1638, 1638, 1638, 819)      # floor(2^16 / segment width)
STK6 = (1724, 1724, 1379, 345, 345, 345)    # the stock table on AXIS6, with STK_FLOOR
STK_FLOOR = 862
RL6_CAP = 12818                             # MON6[0]: d_limit_v6's cap on the raised limiter rate, rl_q10
RL_Q10_STOCK = 5296                         # rl_q10 of stock's 909 counts/s
STOCK_SLEW_CNT = 909
SPEED_MAX_RAW = 600
# the ROM's slot-path limit table (the stock code interpolates it into 0xFFF8504E, the cave's L): stock (K) and raised (R)
ROM_AXIS = (20, 40, 60, 80, 100, 120, 160, 200, 240)
ROM_VALS = {"K": (1724, 1724, 1552, 1379, 862, 862, 862, 862, 862),
            "R": (2208, 2208, 1900, 1720, 1360, 1300, 1095, 1025, 862)}

# ---- the four images (D03_tables.json "images", 2026-12-21), by the name angle.V6_IMAGES gives each listed CAL_ID ----
# rom: the ROM table variant; d_max: the main calibration's; raise_mask: the assist sets the raised rows apply to;
# ceil6 (u) and rl6 (rl_q10) on AXIS6
V6_ROWS = {
  "K-S0": {"rom": "K", "d_max": 1724, "raise_mask": 0x000, "ceil_floor": 862, "ceil6": (1724, 1724, 1379, 345, 345, 345),
           "rl6": (5296, 5296, 5296, 5296, 5296, 5296)},
  "R-S0": {"rom": "R", "d_max": 1724, "raise_mask": 0x120, "ceil_floor": 862, "ceil6": (1724, 1724, 1379, 345, 345, 345),
           "rl6": (5296, 5296, 5296, 5296, 5296, 5296)},
  "R-S1": {"rom": "R", "d_max": 2208, "raise_mask": 0x120, "ceil_floor": 862, "ceil6": (1951, 1951, 1379, 964, 964, 862),
           "rl6": (8238, 8238, 6496, 5412, 5412, 5296)},
  "R-S2": {"rom": "R", "d_max": 2208, "raise_mask": 0x020, "ceil_floor": 862, "ceil6": (2208, 2208, 1720, 1247, 1078, 862),
           "rl6": (12817, 10487, 7865, 5534, 5534, 5296)},
}

# ---- D02 section 5: the wheel-rate flag ----
RATE_K = 1.5
RATE_OFF_DEG_S = 5.
RATE_WINDOW = 5                    # carState frames the wheel rate is taken over (50 ms; 0x082 comes every 15 ms)
RATE_Q8_CAP = 40960                # rate_row's cap, 250 deg/s in A/tick Q8
A_PER_TGT = 16                     # A (1/160 deg) per 0.1 deg
PANDA_RT_FRAMES_PER_S = 128        # the panda's sustained target rate (frames/s), as the spec's rate_row takes it


def image_of(firmware: tuple[int, int] | None) -> str | None:
  """The V6 image an IDENT pair names (angle.V6_IMAGES by CAL_IDS_V6), None for any other build or an unlisted CAL_ID."""
  if firmware is None or firmware[0] != angle.V6_BUILD:
    return None
  return dict(zip(angle.CAL_IDS_V6, angle.V6_IMAGES, strict=True)).get(firmware[1])


def interp6(tab, v: int) -> int:
  """V6-C0: interp_floor's expressions on the code axis AXIS6 and RECIP6."""
  v = max(0, v)
  if v >= AXIS6[5]:
    return tab[5]
  i = max(k for k in range(5) if AXIS6[k] <= v)
  a0, a1, rq = AXIS6[i], AXIS6[i + 1], RECIP6[i]
  if v == a0:
    return tab[i]
  if tab[i + 1] >= tab[i]:
    return tab[i] + (((tab[i + 1] - tab[i]) * ((v - a0) * rq)) >> 16)
  return tab[i + 1] + (((tab[i] - tab[i + 1]) * ((a1 - v) * rq)) >> 16)


def rom_limit(v_raw: int, rom: str) -> int:
  """The ROM's slot-path limit at v_raw (spec consts.stock_limit / rom_limit): flat outside the axis, linear between."""
  v = max(-SPEED_MAX_RAW, min(SPEED_MAX_RAW, v_raw))
  vals = ROM_VALS[rom]
  if v < ROM_AXIS[0]:
    return vals[0]
  for i in range(len(ROM_AXIS) - 1):
    if v < ROM_AXIS[i + 1]:
      return vals[i] + (vals[i + 1] - vals[i]) * (v - ROM_AXIS[i]) // (ROM_AXIS[i + 1] - ROM_AXIS[i])
  return vals[-1]


def applied_limit(image: str, v_raw: int, raised: bool) -> int:
  """V6-C1's dlim (u) for an image at v_raw: the raised rows when raised, the stock line otherwise, under d_max and the ROM."""
  row = V6_ROWS[image]
  t = max(interp6(row["ceil6"], v_raw), row["ceil_floor"]) if raised else max(interp6(STK6, v_raw), STK_FLOOR)
  return min(row["d_max"], t, rom_limit(v_raw, row["rom"]))


def applied_slew(image: str, v_raw: int, raised: bool) -> int:
  """The limiter's slew (0x241 counts/s, rounded) for an image at v_raw: V6-C1's raised row, capped at RL6_CAP, or stock's 909."""
  if not raised:
    return STOCK_SLEW_CNT
  return (min(interp6(V6_ROWS[image]["rl6"], v_raw), RL6_CAP) * STOCK_SLEW_CNT + RL_Q10_STOCK // 2) // RL_Q10_STOCK


_RATE_ROW: list[float] | None = None


def rate_row_deg_s(v_raw: int) -> float:
  """The EPS's shaper rate row at v_raw in deg/s (spec consts.gen_rate_row): the panda's sustained target rate at the lowest
  speed the panda can then hold (the jump row's floor), 128 frames/s of its per-frame delta, capped at 250 deg/s."""
  global _RATE_ROW
  if _RATE_ROW is None:
    row = []
    for r in range(SPEED_MAX_RAW + 1):
      floor_ms = max(0, r - angle.CLAMP_SPEED_MARGIN_RAW) * 0.5 / 3.6
      d_can = int(get_max_angle_delta_vm(max(floor_ms - 1., 1.), angle.panda_vm(), angle.AngleLimits) * angle.DEG_TO_CAN + 1.)
      q8 = min(RATE_Q8_CAP, -(-(d_can * A_PER_TGT * PANDA_RT_FRAMES_PER_S * 4 * 256) // 1000))
      row.append(q8 * 250. / RATE_Q8_CAP)
    _RATE_ROW = row
  return _RATE_ROW[max(0, min(SPEED_MAX_RAW, v_raw))]


def rate_limit_deg_s(v_raw: int) -> float:
  """D02 section 5's wheel-rate line: 1.5 x rate_row(v) + 5 deg/s."""
  return RATE_K * rate_row_deg_s(v_raw) + RATE_OFF_DEG_S


class LimitWatch:
  """V6.0's log-only checks, once per carState frame after carstate has read everything it acts on. Reads AngleFeedback and
  carState values, writes only its own attributes."""

  def __init__(self):
    self.enabled = True
    # the image the IDENT page named, the latest LIMIT page's RAISED, the SPEED page's speed, and the ceiling and slew there
    self.image: str | None = None
    self.raised = False
    self.v_raw: int | None = None
    self.dlim: int | None = None
    self.slew: int | None = None
    # page LIMIT's flags this ignition: pages with each, and pages with any of them while no hand was on the wheel
    self.limit_pages = 0
    self.zone_pages = 0
    self.twin_pages = 0
    self.rate_pages = 0
    self.flag_pages_hands_off = 0
    # the EPS's speed against carState's: at the latest SPEED page, the largest |difference|, pages beyond SPEED_MARGIN_KPH
    self.speed_ns: int | None = None
    self.speed_diff: float | None = None
    self.speed_diff_max = 0.
    self.speed_pages_over = 0
    # the wheel rate while the EPS steers, against rate_limit_deg_s
    self.angles: deque[float] = deque(maxlen=RATE_WINDOW + 1)
    self.rate_excursions = 0
    self.rate_excursions_hands_off = 0
    self.rate_ratio_max = 0.
    self.in_excursion = False

  def update(self, fb: angle.AngleFeedback, v_ego_raw: float, wheel_deg: float, pressed: bool) -> None:
    """fb: this frame's feedback (after its update); v_ego_raw, wheel_deg: carState vEgoRaw and steeringAngleDeg (0x082);
    pressed: a hand on the wheel (steeringPressed or the sustained HandsOn)."""
    if not self.enabled:
      return
    try:
      self._update(fb, v_ego_raw, wheel_deg, pressed)
    except Exception:
      # logs only: whatever went wrong stays here
      self.enabled = False
      carlog.exception("mazdaAngleEpsLimitWatch")

  def _update(self, fb: angle.AngleFeedback, v_ego_raw: float, wheel_deg: float, pressed: bool) -> None:
    self.image = image_of(fb.firmware)
    if fb.limit_pages != self.limit_pages and fb.limit is not None:
      self.limit_pages = fb.limit_pages
      page = fb.limit
      self.raised = page["raised"]
      self.zone_pages += page["zone"]
      self.twin_pages += page["twin"]
      self.rate_pages += page["rate"]
      self.flag_pages_hands_off += (page["zone"] or page["twin"] or page["rate"]) and not pressed
    if fb.speed is not None and fb.speed_ns != self.speed_ns:
      self.speed_ns = fb.speed_ns
      self.v_raw = round(fb.speed["speed_used_kph"] * 2)
      self.speed_diff = fb.speed["speed_used_kph"] - v_ego_raw * 3.6
      self.speed_diff_max = max(self.speed_diff_max, abs(self.speed_diff))
      self.speed_pages_over += abs(self.speed_diff) > angle.SPEED_MARGIN_KPH
    if self.image is not None and self.v_raw is not None:
      self.dlim = applied_limit(self.image, self.v_raw, self.raised)
      self.slew = applied_slew(self.image, self.v_raw, self.raised)
    else:
      self.dlim = self.slew = None

    self.angles.append(wheel_deg)
    steering = fb.fresh and fb.reason in angle.DRIVE_REASONS
    if not steering or len(self.angles) <= RATE_WINDOW:
      self.in_excursion = False
      return
    rate = abs(self.angles[-1] - self.angles[0]) / (RATE_WINDOW * DT_CTRL)
    v_raw = self.v_raw if self.v_raw is not None else round(v_ego_raw * 3.6 * 2)
    limit = rate_limit_deg_s(v_raw)
    self.rate_ratio_max = max(self.rate_ratio_max, rate / limit)
    over = rate > limit
    if over and not self.in_excursion:
      self.rate_excursions += 1
      self.rate_excursions_hands_off += not pressed
    self.in_excursion = over


assert all(len(r["ceil6"]) == len(r["rl6"]) == len(AXIS6) for r in V6_ROWS.values())
assert RECIP6 == tuple((1 << 16) // (b - a) for a, b in zip(AXIS6, AXIS6[1:], strict=False))
