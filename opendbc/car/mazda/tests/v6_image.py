"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The tables this side keeps of a V6 image (angle_v6.py, angle_v6_rows.py) against that image's own bytes: the speed axis with
its reciprocals, the ceiling and slew rows, the ROM table's two copies and the target clamp. refill_v6.sh runs it before it
lists an image, so a host with another axis or row never does.

  python -m opendbc.car.mazda.tests.v6_image IMAGE.bin R-S1
"""
import struct
import sys

from opendbc.car.mazda import angle, angle_v6

SIZE = 0x60000
CAL_AREA = (0x40000, 0x5FF80)                      # the cave and the calibrations
ROM_AXES, ROM_TABLES = (0x5665A, 0x1D11A), (0x5666C, 0x1D12C)       # the application's and the monitor's
CAL6, CAL6_MAGIC = (0x57BA0, 0x57BE8), b"C60C"          # D19's layout, 72 B; before it 0x57B00, 64 B
SPEED_MAX_RAW = 600
CLAMP_AT = 0x4F1E4                                  # the main calibration's clamp_row (0x4F00C + 0x1D8), u16 x 601
AHEAD_RAW = 4                                       # D22's ruled look-ahead, 2.0 km/h: written here again, not taken from angle.py


def _find(img: bytes, words: bytes, area) -> list[int]:
  out, at = [], img.find(words, area[0], area[1])
  while at >= 0:
    out.append(at)
    at = img.find(words, at + 1, area[1])
  return out


def axes(img: bytes) -> list[tuple[tuple[int, ...], tuple[int, ...]]]:
  """Every (axis, reciprocals) in the calibration area: six s32 from 0, rising, and floor(2^16 / width) of each segment."""
  out = []
  for a in range(CAL_AREA[0], CAL_AREA[1] - 44, 4):
    if img[a:a + 4] != b"\0\0\0\0" or img[a + 4:a + 6] != b"\0\0":
      continue
    v = struct.unpack_from(">11i", img, a)
    ax, rq = v[:6], v[6:]
    if ax[5] <= SPEED_MAX_RAW and all(y > x for x, y in zip(ax, ax[1:], strict=False)) and \
       rq == tuple((1 << 16) // (y - x) for x, y in zip(ax, ax[1:], strict=False)):
      out.append((ax, rq))
  return out


def cap_problems(img: bytes, name: str) -> list[str]:
  """The host's angle cap is a safety function: what the car does when the EPS loses its torque is proved for targets that are never over
  the image's own clamp row AHEAD_RAW further on (D22, review 11.20). At all 601 speeds, by the image's bytes at the row's own address,
  with the sender's real cap; and both rows word for word."""
  row = struct.unpack_from(f">{SPEED_MAX_RAW + 1}H", img, CLAMP_AT)
  pair = (angle.V6_BUILD, angle.CAL_IDS_V6[angle.V6_IMAGES.index(name)])
  own = angle.V6_CLAMP.get(pair)
  if own is None:
    return ["target clamp: this side has no row for the image"]
  if row[0] != 4700 or any(b > a for a, b in zip(row, row[1:], strict=False)):
    return [f"target clamp: no clamp row at {CLAMP_AT:#x}"]
  out = [f"target clamp at {r / 2:g} km/h: the image has {i}, this side {o}" for r, (i, o) in enumerate(zip(row, own, strict=True)) if i != o]
  fb = angle.AngleFeedback()
  fb.firmware = pair
  for r in range(SPEED_MAX_RAW + 1):
    fb.speed = {"speed_used_kph": r / 2}
    cap = fb.target_cap_deg(r / 7.2) * angle.DEG_TO_CAN
    if cap > row[min(r + AHEAD_RAW, SPEED_MAX_RAW)] + 1e-6:
      out.append(f"the cap at {r / 2:g} km/h is {cap:.1f}, over the image's row {AHEAD_RAW / 2:g} km/h ahead, {row[min(r + AHEAD_RAW, SPEED_MAX_RAW)]}")
  return out


def problems(img: bytes, name: str) -> list[str]:
  """Where this side's tables for image `name` differ from the image. Empty: none."""
  if len(img) != SIZE:
    return ["not a 0x60000 byte image"]
  if name not in angle_v6.V6_ROWS or name not in angle.V6_IMAGES:
    return [f"{name} is not an image of this side"]
  out, row, found = [], angle_v6.V6_ROWS[name], axes(img)
  if found != [(tuple(angle_v6.AXIS6), tuple(angle_v6.RECIP6))]:
    out.append(f"speed axis and reciprocals: the image has {found or 'none'}, angle_v6.py {angle_v6.AXIS6} {angle_v6.RECIP6}")
  if img[CAL6[0]:CAL6[0] + 4] != CAL6_MAGIC:
    out.append(f"cal6: no block at {CAL6[0]:#x}, an image of another layout")
  for k in ("ceil6", "rl6"):
    if len(_find(img, struct.pack(">6i", *row[k]), CAL6)) != 1:
      out.append(f"{k}: angle_v6.py's {row[k]} is not in the image's cal6 block")
  # speeds and values together: the one without the other gives a wrong limit
  axis, vals = angle_v6.ROM_TABLES[row["rom"]]
  for a, t in zip(ROM_AXES, ROM_TABLES, strict=True):
    if (got := (struct.unpack_from(">9h", img, a), struct.unpack_from(">9h", img, t))) != (tuple(axis), tuple(vals)):
      out.append(f"ROM table at {a:#x} and {t:#x}: the image has {got}, this side {(axis, vals)}")
  return out + cap_problems(img, name)


def main(argv) -> int:
  with open(argv[1], "rb") as f:
    bad = problems(f.read(), argv[2])
  print("\n".join(bad) or f"{argv[2]}: every table this side keeps is the image's")
  return 1 if bad else 0


if __name__ == "__main__":
  sys.exit(main(sys.argv))
