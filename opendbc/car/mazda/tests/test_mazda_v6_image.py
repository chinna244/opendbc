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


def image(row=None, rom=None, clamp=None, mon=None, speeds=None) -> bytearray:
  """A blank image with this side's tables, or the given ones, where V6 has them."""
  b = bytearray(b"\xFF" * v6_image.SIZE)
  row = {**angle_v6.V6_ROWS[NAME], **(row or {})}
  rom_axis, vals = angle_v6.ROM_TABLES[row["rom"]]
  rom = rom or vals
  b[v6_image.CAL6[0]:v6_image.CAL6[0] + 4] = v6_image.CAL6_MAGIC
  struct.pack_into(">HH", b, v6_image.CAL6[0] + 4, row["raise_mask"], row["raise_mask"] ^ 0xFFFF)
  struct.pack_into(">H", b, v6_image.CAL6[0] + 64, row["v_end"])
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
    img = f.read()
  assert v6_image.identity_problems(img) == [] and v6_image.problems(img, NAME) == []


def test_equal_tables_pass():
  assert v6_image.problems(image(), NAME) == []


@pytest.mark.parametrize("k", ["ceil6", "rl6"])
def test_a_row_one_unit_off_is_refused(k):
  for i in range(6):
    t = list(angle_v6.V6_ROWS[NAME][k])
    t[i] += 1
    assert [p[:len(k)] for p in v6_image.problems(image(row={k: tuple(t)}), NAME)] == [k]


@pytest.mark.parametrize("k,v", [("raise_mask", 0x120), ("raise_mask", 0), ("v_end", 211), ("v_end", 240)])
def test_another_set_or_end_of_the_raise_is_refused(k, v):
  assert [p[:len(k)] for p in v6_image.problems(image(row={k: v}), NAME)] == [k]


def test_the_rows_against_the_trial_image():
  """The numbers of this side against the newest trial image the builder has, whatever its CAL_ID (EPS_V6_CARLIKE)."""
  path = os.environ.get("EPS_V6_CARLIKE", "")
  if not os.path.exists(path):
    pytest.skip("EPS_V6_CARLIKE does not name a trial image")
  with open(path, "rb") as f:
    img = f.read()
  assert v6_image.problems(img, NAME) == []
  bad = bytearray(img)
  bad[0x1D13A] ^= 1                  # one bit of the monitor's table
  assert v6_image.problems(bytes(bad), NAME) != []


@pytest.mark.parametrize("raw", [150, 209, 220])
def test_a_rise_anywhere_else_is_no_row(raw):
  row = list(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])
  row[raw + 1] = row[raw] + 1
  assert v6_image.cap_problems(bytes(image(clamp=row)), NAME) == [f"target clamp: no clamp row at {v6_image.CLAMP_AT:#x}"]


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
    # from 35 km/h up the row is what holds the target: the cap itself is then too high as well, 2 km/h earlier or at that speed
    # (not on a flat piece: the words beside it hold the cap)
    assert any(p.startswith((f"the cap at {raw / 2 - 2:g} km/h", f"the cap at {raw / 2:g} km/h")) for p in got) or raw < 70 or raw in (200, 599, 600)

  @pytest.mark.parametrize("raw", [68, 139, 200, 600])
  def test_the_images_row_one_step_lower_at_one_speed(self, raw):
    row = list(angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID])
    raw = next(k for k in range(raw, 601) if k == 600 or row[k] > row[k + 1])      # the end of a flat piece: it stays a row that never rises
    row[raw] -= 1
    assert any(f"at {raw / 2:g} km/h" in p for p in v6_image.cap_problems(bytes(image(clamp=row)), NAME))

  @pytest.mark.parametrize("ahead", [0., 1., 1.5])
  def test_a_smaller_look_ahead(self, monkeypatch, ahead):
    monkeypatch.setattr(angle, "V6_CLAMP_AHEAD_KPH", ahead)
    assert sum(p.startswith("the cap at") for p in v6_image.cap_problems(bytes(image()), NAME)) > 50

  @pytest.mark.parametrize("inside", [0., 0.2, 0.3])
  def test_a_smaller_distance(self, monkeypatch, inside):
    monkeypatch.setattr(angle, "V6_CLAMP_INSIDE_DEG", inside)
    assert sum("closer than" in p for p in v6_image.cap_problems(bytes(image()), NAME)) > 100

  def test_no_row_at_its_address_or_none_on_this_side(self, monkeypatch):
    b = image()
    b[v6_image.CLAMP_AT:v6_image.CLAMP_AT + 2] = b"\xFF\xFF"
    assert v6_image.cap_problems(bytes(b), NAME) == [f"target clamp: no clamp row at {v6_image.CLAMP_AT:#x}"]
    whole = bytes(image())
    monkeypatch.setattr(angle, "V6_CLAMP", {})
    assert v6_image.cap_problems(whole, NAME) == ["target clamp: this side has no row for the image"]


class TestCapOnTheMove:
  """The host's cap against the row the EPS clamps to, the target held at the cap: least distance in 0.1 deg, and where. The row comes from
  the trial image's bytes if there is one (EPS_V6_CARLIKE), else from this side."""

  @staticmethod
  def row():
    own, path = angle.V6_CLAMP[angle.V6_BUILD, angle.CAL_ID], os.environ.get("EPS_V6_CARLIKE", "")
    if not os.path.exists(path):
      return own
    with open(path, "rb") as f:
      f.seek(v6_image.CLAMP_AT)
      got = struct.unpack(">601H", f.read(1202))
    assert got == own
    return got

  @staticmethod
  def least(row, accels, offs, ages, shift=0):
    """offs: vEgoRaw against the EPS's speed (km/h); ages: the SPEED page's age (s), the car having changed speed by accel (m/s^2) since"""
    out = (999, None)
    for r in range(72, 581):                        # 36 to 290 km/h: below, the row is the steering's own end
      v = r / 2
      for a in accels:
        for age in ages:
          page = round(max(v - a * 3.6 * age, 0.) * 2) / 2
          for off in offs:
            cap = angle.v6_row_cap_deg(row, max(page, v + off), min(page, v + off))
            out = min(out, (row[r] + shift - round(cap * angle.DEG_TO_CAN), (v, a, age, off)), key=lambda x: x[0])
    return out

  def test_at_a_steady_speed(self):
    row = self.row()
    assert self.least(row, [0.], [x / 2 for x in range(-6, 7)], [0.])[0] >= 5
    # a page that is up to 4 words old
    for d in range(-4, 5):
      for r in range(72, 581):
        assert row[r] - round(angle.v6_row_cap_deg(row, max(r + d, r) / 2, min(r + d, r) / 2) * angle.DEG_TO_CAN) >= 5, (r, d)

  def test_while_the_speed_changes(self):
    accels, offs, ages = [-8., -6., -4., -2., 0., 1., 2., 3., 4.], [-1.5, -1., -.5, 0., .5, 1., 1.5], [0., .05, .1]
    got = self.least(self.row(), accels, offs, ages)
    assert got[0] >= 0, got                                                   # 0: on the row, at 103 km/h; the EPS clamps past it
    assert self.least(self.row(), [a for a in accels if a < 3.], offs, ages)[0] >= 1
    assert self.least(self.row(), accels, offs, ages, shift=-2)[0] < 0        # planted: a row 0.2 deg lower in the EPS shows


def test_an_image_of_the_layout_before_d19():
  b = image()
  at, size = v6_image.CAL6[0], 72
  b[0x57B00:0x57B00 + size], b[at:at + size] = b[at:at + size], b"\xFF" * size
  assert "another layout" in v6_image.problems(b, NAME)[0]


def test_what_is_no_image():
  assert v6_image.problems(b"\xFF" * 100, NAME) and v6_image.problems(bytes(image()), "K-S0")
