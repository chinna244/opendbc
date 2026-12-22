"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

This side's tables of the listed V6 image are the image's own (v6_image.py), and any that is not is found. The image itself
is not in this repo: EPS_V6_IMAGE_BIN names it.
"""
import os
import struct

import pytest

from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.tests import v6_image

NAME = angle.V6_IMAGES[0]


def image(axis=None, recip=None, row=None, rom=None, clamp=None, mon=None, speeds=None) -> bytearray:
  """A blank image with this side's tables, or the given ones, where V6 has them."""
  b = bytearray(b"\xFF" * v6_image.SIZE)
  axis = axis or angle_v6.AXIS6
  recip = recip or tuple((1 << 16) // (y - x) for x, y in zip(axis, axis[1:], strict=False))
  row = {**angle_v6.V6_ROWS[NAME], **(row or {})}
  rom_axis, vals = angle_v6.ROM_TABLES[row["rom"]]
  rom = rom or vals
  struct.pack_into(">11i", b, 0x4F09C, *axis, *recip)
  b[v6_image.CAL6[0]:v6_image.CAL6[0] + 4] = v6_image.CAL6_MAGIC
  struct.pack_into(">12i", b, v6_image.CAL6[0] + 16, *row["ceil6"], *row["rl6"])
  for at in v6_image.ROM_AXES:
    struct.pack_into(">9h", b, at, *(speeds or rom_axis))
  for at, t in zip(v6_image.ROM_TABLES, (rom, mon or rom), strict=True):
    struct.pack_into(">9h", b, at, *t)
  clamp = clamp or angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID]
  struct.pack_into(f">{len(clamp)}h", b, 0x4F1E4, *clamp)
  return b


def test_the_listed_image():
  path = os.environ.get("EPS_V6_IMAGE_BIN", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_IMAGE_BIN does not name the V6 image")
  with open(path, "rb") as f:
    assert v6_image.problems(f.read(), NAME) == []


def test_equal_tables_pass():
  assert v6_image.problems(image(), NAME) == []


@pytest.mark.parametrize("axis", [(0, 40, 80, 100, 120, 160), (0, 40, 80, 120, 160, 240), (0, 40, 80, 120, 160, 200)])
def test_another_axis_is_refused(axis):
  got = v6_image.problems(image(axis=axis), NAME)
  assert (got == []) is (axis == angle_v6.AXIS6)
  assert not got or (len(got) == 1 and "speed axis" in got[0] and str(axis) in got[0])


def test_the_other_way_round(monkeypatch):
  # the image as it is, this side one table behind
  b = image()
  monkeypatch.setattr(angle_v6, "AXIS6", (0, 40, 80, 120, 160, 280))
  assert any("speed axis" in p for p in v6_image.problems(b, NAME))


def test_reciprocals_missing_or_a_second_axis():
  r = list(angle_v6.RECIP6)
  assert "none" in v6_image.problems(image(recip=(*r[:4], r[4] + 1)), NAME)[0]
  b = image()
  struct.pack_into(">11i", b, 0x58000, 0, 10, 20, 30, 40, 50, *[6553] * 5)
  assert any("speed axis" in p for p in v6_image.problems(b, NAME))


@pytest.mark.parametrize("k", ["ceil6", "rl6"])
def test_a_row_one_unit_off_is_refused(k):
  for i in range(6):
    t = list(angle_v6.V6_ROWS[NAME][k])
    t[i] += 1
    assert [p[:len(k)] for p in v6_image.problems(image(row={k: tuple(t)}), NAME)] == [k]


def test_the_rom_table_and_the_clamp():
  t = list(angle_v6.ROM_TABLES[angle_v6.V6_ROWS[NAME]["rom"]][1])
  t[4] -= 1
  assert len(v6_image.problems(image(rom=tuple(t)), NAME)) == 2
  assert ["0x1d12c" in p for p in v6_image.problems(image(mon=tuple(t)), NAME)] == [True]
  # the right values on other speeds: stock's where this side has V6's own, and the other way round
  other = next(s for s in ((20, 40, 60, 80, 100, 120, 160, 200, 240), (40, 80, 90, 100, 120, 160, 200, 220, 240)) if s != angle_v6.ROM_TABLES["R"][0])
  assert len(v6_image.problems(image(speeds=other), NAME)) == 2


class TestCap:
  """The host's cap against the clamp row in the image's bytes, at all 601 speeds."""

  def test_the_images_own_row_passes(self):
    assert v6_image.cap_problems(bytes(image()), NAME) == []

  @pytest.mark.parametrize("raw", [0, 40, 68, 100, 139, 160, 200, 599, 600])
  def test_the_hosts_row_one_step_too_high_at_one_speed(self, monkeypatch, raw):
    b, pair = bytes(image()), (angle.V6_BUILD, angle.CAL_ID)
    row = list(angle.V6_CLAMP[pair])
    row[raw] += 1
    monkeypatch.setitem(angle.V6_CLAMP, pair, tuple(row))
    got = v6_image.cap_problems(b, NAME)
    assert any(f"at {raw / 2:g} km/h" in p and p.startswith("target clamp") for p in got)
    # from 35 km/h up the row is what holds the target: the cap itself is then too high as well, 2 km/h earlier
    assert any(p.startswith(f"the cap at {raw / 2 - 2:g} km/h") for p in got) or raw < 70

  @pytest.mark.parametrize("raw", [68, 139, 200, 600])
  def test_the_images_row_one_step_lower_at_one_speed(self, raw):
    row = list(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])
    row[raw] -= 1
    assert any(f"at {raw / 2:g} km/h" in p for p in v6_image.cap_problems(bytes(image(clamp=row)), NAME))

  @pytest.mark.parametrize("ahead", [0., 1., 1.5])
  def test_a_smaller_look_ahead(self, monkeypatch, ahead):
    monkeypatch.setattr(angle, "V6_CLAMP_AHEAD_KPH", ahead)
    assert sum(p.startswith("the cap at") for p in v6_image.cap_problems(bytes(image()), NAME)) > 50

  def test_no_row_at_its_address_or_none_on_this_side(self, monkeypatch):
    b = image()
    b[v6_image.CLAMP_AT:v6_image.CLAMP_AT + 2] = b"\xFF\xFF"
    assert v6_image.cap_problems(bytes(b), NAME) == [f"target clamp: no clamp row at {v6_image.CLAMP_AT:#x}"]
    whole = bytes(image())
    monkeypatch.setattr(angle, "V6_CLAMP", {})
    assert v6_image.cap_problems(whole, NAME) == ["target clamp: this side has no row for the image"]


def test_an_image_of_the_layout_before_d19():
  b = image()
  at, size = v6_image.CAL6[0], 72
  b[0x57B00:0x57B00 + size], b[at:at + size] = b[at:at + size], b"\xFF" * size
  assert "another layout" in v6_image.problems(b, NAME)[0]


def test_what_is_no_image():
  assert v6_image.problems(b"\xFF" * 100, NAME) and v6_image.problems(bytes(image()), "K-S0")
