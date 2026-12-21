"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The angle EPS V6 (build 0x16) on the car side, package W7 of eps_angle v6_2026-12-21 V6_IMPL_SPEC.md: page LIMIT
(decode_slow, AngleFeedback), the images' D03 rows and the log-only checks (angle_v6.LimitWatch), and that none of it
changes what the car side sends, refuses or raises.
"""
import importlib.util
import json
import os
import random

import pytest

from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.angle import AngleFeedback, Page, Reason
from opendbc.car.mazda.angle_v6 import LimitWatch
from opendbc.car.mazda.tests.test_mazda_angle import READY_CTRS, _feed, _ready_fb, fast, slow, speed_payload
from opendbc.car.mazda.tests.test_mazda_angle_stack import AngleEpsCar, _sine, phase, run

# the spec's consts (eps_angle cfw spec30, V6 on) and D03's tables, read only by the tests that check a value against them
SPEC30 = os.environ.get("EPS_SPEC30_DIR", "")
D03_JSON = os.environ.get("EPS_D03_JSON", "")
LIMIT_KEYS = {"set_id", "env_k", "limit_flags", "raised", "c6_ok", "zone", "twin", "rel_x", "rate"}


def _s12(x):
  return x - 0x1000 if x & 0x800 else x


def decode_slow_v53(dat, build=None):
  """angle.decode_slow as the V6 gate shipped it (opendbc 570495cd04, the V5.3 candidate's), frozen: every page of every build
  before 0x16, and every page but LIMIT of 0x16, must decode to exactly this. Its default branch (any other page) gives the
  common fields only."""
  page = dat[1] >> 5
  d = {"layout": dat[0] >> 4, "counter": dat[0] & 0xF, "page": page,
       "tgt_clamp": bool(dat[1] & 0x10), "at_limit": (dat[0] >> 4) == 5 and bool(dat[1] & 0x8), "stock_clip": bool(dat[1] & 0x4),
       "rl_active": bool(dat[1] & 0x2), "d_sat": bool(dat[1] & 0x1), "slot": int.from_bytes(dat[2:4], "big", signed=True)}
  v53 = build is not None and build >= 0x15
  if page == 0:
    d.update(build=dat[4], cal_id=int.from_bytes(dat[5:7], "big"))
  elif page == 1:
    d.update(authority=dat[4], law_latched=bool(dat[5] & 0x80), seeds=dat[5] & 0x7F, driver=int.from_bytes(dat[6:7], "big", signed=True))
  elif page == 2:
    w = int.from_bytes(dat[4:7], "big")
    d.update(i_term=_s12(w >> 12), d_pre=_s12(w & 0xFFF))
  elif page == 3:
    d.update(motor=int.from_bytes(dat[4:6], "big", signed=True), shaper_clamp=bool(dat[6] & 0x1), hands=(dat[6] >> 1) & 0x3,
             drv_oppose=bool(dat[6] & 0x8), assist=bool(dat[6] & 0x40))
    if v53:
      d.update(set_bad=bool(dat[6] & 0x10), fine_bad=bool(dat[6] & 0x20), limp=bool(dat[6] & 0x80))
  elif page == 4:
    sel = (dat[6] >> 1) & 0xF
    if not v53 or sel <= 10:
      d.update(trim_deg=int.from_bytes(dat[4:6], "big", signed=True) / 4096)
    d.update(trim_learn=bool(dat[6] & 0x1))
    if v53:
      d.update(auth_lost=bool(dat[6] & 0x20), motor_mode=bool(dat[6] & 0x40), service=bool(dat[6] & 0x80))
      if sel <= 10:
        d.update(assist_set=sel)
      else:
        d.update(meas=sel)
        if sel in (11, 14):
          lag = int.from_bytes(dat[4:5], "big", signed=True)
          d.update({"lag16": None if lag == -128 else lag, "abs_ok_b" if sel == 11 else "fine_bad_raw": dat[5]})
        elif sel == 12:
          d.update(coarse_offset=int.from_bytes(dat[4:6], "big", signed=True))
        elif sel == 13:
          d.update(coarse_conf=int.from_bytes(dat[4:6], "big"))
        elif sel == 15:
          d.update(pass_timer=int.from_bytes(dat[4:6], "big"))
  elif page == 5:
    w = int.from_bytes(dat[4:7], "big")
    d.update(speed_bad=bool(w >> 23 & 1), speed_subst=bool(w >> 22 & 1), speed_target_kph=(w >> 10 & 0x3FF) * 0.5,
             speed_used_kph=(w & 0x3FF) * 0.5)
    if v53:
      d.update(auth_held=bool(w >> 20 & 1))
  return d


def slow_frame_ok_v53(s):
  """angle.slow_frame_ok as it shipped with the V6 gate (layout 5, pages 0-5, BUILDS 0x13-0x16): page 6 is a frame it does
  not speak."""
  if s["layout"] != 5 or s["page"] > 5:
    return False
  if s["page"] == 0:
    return s["build"] in (0x13, 0x14, 0x15, 0x16)
  return s["counter"] != 0


def cal_of(image):
  """The CAL_ID of a V6 image, skipping the test if that image is not shipped (refill_v6.sh named fewer)."""
  if image not in angle.V6_IMAGES:
    pytest.skip(f"{image} is not one of V6_IMAGES")
  return angle.CAL_IDS_V6[angle.V6_IMAGES.index(image)]


def limit_payload(set_id=5, env_k=512, raised=True, c6_ok=True, zone=False, twin=False, rel_x=0, rate=False):
  """Page LIMIT's bytes 4-6 as V6-T1 builds them (spec30 angle_ref_mazda.limit_page, cave53.c frame_slow_v53)."""
  b6 = int(raised) | int(c6_ok) << 1 | int(zone) << 2 | int(twin) << 3 | (rel_x & 3) << 4 | int(rate) << 6
  return [set_id & 0xFF, min(env_k >> 2, 255), b6]


def limit_frame(c, **kw):
  return slow(c, Page.LIMIT, payload=limit_payload(**kw))


def _frames():
  """Every page 0-7 with every byte 6 (two byte-4/5 patterns), and random frames of every page and layout."""
  out = [slow(3, p, payload=[b4, b5, b6]) for p in range(8) for b6 in range(256) for b4, b5 in ((0x5A, 0xA5), (0x00, 0xFF))]
  rng = random.Random(6)
  out += [bytes(rng.randrange(256) for _ in range(8)) for _ in range(4000)]
  return out


def _spec_consts():
  path = os.path.join(SPEC30, "consts.py")
  if not SPEC30 or not os.path.exists(path):
    pytest.skip("EPS_SPEC30_DIR does not name the eps_angle spec30 tree")
  s = importlib.util.spec_from_file_location("eps_spec30_consts", path)
  mod = importlib.util.module_from_spec(s)
  s.loader.exec_module(mod)
  return mod


class TestDecode:
  def test_old_builds_decode_as_before(self):
    # every build before 0x16 (and a page before any IDENT) decodes every frame, page 6 included, exactly as before
    for dat in _frames():
      for build in (None, 0x13, 0x14, 0x15):
        assert angle.decode_slow(dat, build) == decode_slow_v53(dat, build), (dat.hex(), build)

  def test_v6_adds_only_the_limit_fields(self):
    for dat in _frames():
      new, old = angle.decode_slow(dat, 0x16), decode_slow_v53(dat, 0x16)
      if dat[1] >> 5 == Page.LIMIT:
        assert {k: new[k] for k in old} == old and set(new) - set(old) == LIMIT_KEYS, dat.hex()
      else:
        assert new == old, dat.hex()

  def test_a_host_without_page_6(self):
    # The V6 gate's decoder (no LIMIT page) takes page 6 through its default branch: the common fields only, nothing read
    # from bytes 4-6. Its frame check then refuses the frame (pages 0-5 only), which on the controller is a build it does not
    # speak (sticky, Cause.BUILD) and on the panda the same (MAZDA_ANGLE_PAGE_LAST). Such a host never steers a V6 EPS: a host
    # before the gate refuses its IDENT page first (BUILD_NEW), so page 6 adds no refusal there.
    dat = limit_frame(3, zone=True, rate=True)
    old = decode_slow_v53(dat, 0x16)
    assert set(old) == {"layout", "counter", "page", "tgt_clamp", "at_limit", "stock_clip", "rl_active", "d_sat", "slot"}
    assert not slow_frame_ok_v53(old)
    # this side: a status frame from V6, its fields decoded
    assert angle.slow_frame_ok(angle.decode_slow(dat, 0x16)) and Page.LIMIT in angle.BUILD_PAGES[0x16]
    assert all(Page.LIMIT not in angle.BUILD_PAGES[b] for b in (0x13, 0x14, 0x15))
    assert not angle.slow_frame_ok(angle.decode_slow(slow(3, 7), 0x16))

  def test_limit_page_fields(self):
    for set_id in (0, 1, 5, 8, 10, 15, 255):
      for env_k in (0, 16, 32, 64, 128, 256, 273, 512):
        for b6 in range(128):
          kw = {"raised": bool(b6 & 1), "c6_ok": bool(b6 & 2), "zone": bool(b6 & 4), "twin": bool(b6 & 8),
                "rel_x": (b6 >> 4) & 3, "rate": bool(b6 & 64)}
          d = angle.decode_slow(limit_frame(5, set_id=set_id, env_k=env_k, **kw), 0x16)
          assert (d["page"], d["set_id"], d["env_k"], d["limit_flags"]) == (Page.LIMIT, set_id, (env_k >> 2) << 2, b6)
          assert {k: d[k] for k in kw} == kw
    # 273 (the narrowest zone) reads back as 272; bit 7 is reserved and only kept in limit_flags
    assert angle.decode_slow(limit_frame(5, env_k=273), 0x16)["env_k"] == 272
    d = angle.decode_slow(slow(5, Page.LIMIT, payload=[5, 128, 0x80]), 0x16)
    assert d["limit_flags"] == 0x80 and not any(d[k] for k in ("raised", "c6_ok", "zone", "twin", "rate")) and d["rel_x"] == 0

  def test_limit_page_keeps_the_frame_header(self):
    # the TRIM-id frame's byte 1 flags and the slot stay (the page id alone changes)
    d = angle.decode_slow(slow(5, Page.LIMIT, payload=limit_payload(), tgt_clamp=True, at_limit=True), 0x16)
    assert (d["tgt_clamp"], d["at_limit"], d["slot"]) == (True, True, 0)

  def test_wire_bits_match_the_spec(self):
    C = _spec_consts()
    assert (C.PAGE_LIMIT, C.LIMIT_SUBPAGES, C.BUILD_ID_V6) == (Page.LIMIT, (3, 5), angle.V6_BUILD)
    # state v6f bits RAISED 1, ZONE 2, TWIN 4, RATE 8 go to the wire as RAISED | c6_ok << 1 | ZONE << 1 | TWIN << 1 | RATE << 6
    assert (C.V6F_RAISED, C.V6F_ZONE << 1, C.V6F_TWIN << 1) == (angle.V6_RAISED, angle.V6_ZONE, angle.V6_TWIN)


class TestFeedback:
  def test_limit_before_ident_is_kept_out(self):
    # a run joined late: a LIMIT page before any IDENT page passes (PAGES_ANY_BUILD) and is not read; the IDENT page decides
    fb = AngleFeedback()
    _feed(fb, [(angle.FB_SLOW_ADDR, limit_frame(7)), (angle.FB_FAST_ADDR, fast(7))])
    assert not fb.protocol_bad and not fb.build_bad and fb.limit is None and fb.limit_pages == 0

  def test_counted_and_logged(self, monkeypatch):
    logs = []
    monkeypatch.setattr(angle.carlog, "info", logs.append)
    monkeypatch.setattr(angle.carlog, "error", logs.append)
    fb = _ready_fb(build=angle.V6_BUILD)
    c = READY_CTRS[-1]
    pages = [dict(), dict(), dict(raised=False), dict(twin=True), dict(set_id=8)]
    for kw in pages:
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_SLOW_ADDR, limit_frame(c, **kw)), (angle.FB_FAST_ADDR, fast(c))])
    assert fb.limit_pages == len(pages) and fb.limit["set_id"] == 8 and fb.ready
    ev = [(x["event"], x.get("set"), x.get("raised")) for x in logs if isinstance(x, dict) and x["event"].startswith("mazdaAngleEps")
          and x["event"] != "mazdaAngleEpsFirmware"]
    assert ev == [("mazdaAngleEpsLimit", 5, True), ("mazdaAngleEpsLimit", 5, False), ("mazdaAngleEpsLimit", 5, True),
                  ("mazdaAngleEpsTwin", 5, None), ("mazdaAngleEpsLimit", 8, True)]

  def test_pass_timer_max(self):
    # MEAS_PASS (sub-page 7, untouched by V6): the latest and the largest this ignition (D05 M10)
    fb = _ready_fb(build=angle.V6_BUILD)
    c = READY_CTRS[-1]
    for t in (1200, 4100, 900):
      c = angle.next_counter(c)
      _feed(fb, [(angle.FB_SLOW_ADDR, slow(c, Page.TRIM, payload=[t >> 8, t & 0xFF, angle.MEAS_PASS << 1])),
                 (angle.FB_FAST_ADDR, fast(c))])
    assert (fb.pass_timer, fb.pass_timer_max) == (900, 4100)


class TestTables:
  def test_images(self):
    assert set(angle.V6_IMAGES) <= set(angle_v6.V6_ROWS) and len(set(angle.CAL_IDS_V6)) == len(set(angle.V6_IMAGES))
    for cal_id, name in zip(angle.CAL_IDS_V6, angle.V6_IMAGES, strict=True):
      assert angle_v6.image_of((angle.V6_BUILD, cal_id)) == name
      assert angle.FIRMWARES[(angle.V6_BUILD, cal_id)] == "v6_" + name
    assert angle_v6.image_of((0x15, angle.CAL_ID_R9G)) is None and angle_v6.image_of((0x16, 0x1234)) is None
    assert angle_v6.image_of(None) is None

  def test_s0_and_unraised_are_the_stock_line(self):
    # D03 section 7: S0 is stock-equal (0 or 1 u under the stock limit, the two S0 images identical); unraised, every image is
    for v in range(angle_v6.SPEED_MAX_RAW + 1):
      stock = angle_v6.rom_limit(v, "K")
      for name in angle_v6.V6_ROWS:
        assert 0 <= stock - angle_v6.applied_limit(name, v, False) <= 1, (name, v)
        assert angle_v6.applied_slew(name, v, False) == 909
      for name in ("K-S0", "R-S0"):
        assert angle_v6.applied_limit(name, v, True) == angle_v6.applied_limit("K-S0", v, False), (name, v)
        assert angle_v6.applied_slew(name, v, True) == 909

  def test_raised_rows(self):
    # spot values: R-S1 at 0 km/h is its ceil6 knot; R-S2 at 30 km/h is held by the ROM (1900 < its cal row); 120 km/h stock
    assert [angle_v6.applied_limit("R-S1", v, True) for v in (0, 40, 80, 240, 600)] == [1951, 1951, 1379, 862, 862]
    assert angle_v6.applied_limit("R-S2", 60, True) == 1900 == angle_v6.rom_limit(60, "R")
    assert [angle_v6.applied_slew("R-S2", v, True) for v in (0, 40, 80, 120, 240)] == [2200, 1800, 1350, 950, 909]
    assert [angle_v6.applied_slew("R-S1", v, True) for v in (0, 80, 120, 600)] == [1414, 1115, 929, 909]
    for name in angle_v6.V6_ROWS:
      for v in range(angle_v6.SPEED_MAX_RAW + 1):
        assert angle_v6.applied_limit(name, v, True) <= min(2208, angle_v6.rom_limit(v, angle_v6.V6_ROWS[name]["rom"]))

  def test_rate_line(self):
    # 1.5 x rate_row + 5 deg/s; rate_row 250 deg/s (the cap) at a crawl, the panda's sustained rate above it
    assert angle_v6.rate_limit_deg_s(0) == pytest.approx(380.)
    assert angle_v6.rate_row_deg_s(240) == pytest.approx(25.6, abs=0.01) and angle_v6.rate_limit_deg_s(240) == pytest.approx(43.4, abs=0.01)
    rows = [angle_v6.rate_row_deg_s(v) for v in range(601)]
    assert all(a >= b for a, b in zip(rows, rows[1:], strict=False)) and angle_v6.rate_row_deg_s(-5) == rows[0]

  def test_against_the_spec(self):
    C = _spec_consts()
    assert (C.AXIS6, C.RECIP6, C.STK6, C.STK_FLOOR, C.RL6_CAP) == (angle_v6.AXIS6, angle_v6.RECIP6, angle_v6.STK6, angle_v6.STK_FLOOR,
                                                                  angle_v6.RL6_CAP)
    assert (C.STOCK_LIM_AXIS, C.STOCK_LIM_VALS, C.ROM_R_VALS) == (angle_v6.ROM_AXIS, *angle_v6.ROM_VALS.values())
    for name, row in angle_v6.V6_ROWS.items():
      cal = C.V6_CALS[name]
      c6 = cal["cal6"]
      assert (row["rom"], row["d_max"], row["raise_mask"], row["ceil_floor"], list(row["ceil6"]), list(row["rl6"])) == \
        ("KR"[cal["rom_variant"]], cal["main"]["d_max"], c6["raise_mask"], c6["ceil_floor"], c6["ceil6"], c6["rl6"]), name
      for v in range(C.SPEED_MAX_RAW + 1):
        assert angle_v6.applied_limit(name, v, True) == min(C.cal_row_v6(name, v), C.rom_limit(v, cal["rom_variant"])), (name, v)
    for tab in [angle_v6.STK6, *(r["ceil6"] for r in angle_v6.V6_ROWS.values()), *(r["rl6"] for r in angle_v6.V6_ROWS.values())]:
      assert [angle_v6.interp6(tab, v) for v in range(601)] == [C.interp6(tab, v) for v in range(601)]
    rate_row = C.gen_rate_row()
    assert [round(angle_v6.rate_row_deg_s(v) * angle_v6.RATE_Q8_CAP / 250) for v in range(601)] == rate_row

  def test_against_d03(self):
    if not D03_JSON or not os.path.exists(D03_JSON):
      pytest.skip("EPS_D03_JSON does not name decisions/D03_tables.json")
    with open(D03_JSON) as f:
      d03 = json.load(f)
    assert tuple(d03["rom"]["rom_r_vals"]) == angle_v6.ROM_VALS["R"] and tuple(d03["cal6_axis_raw"]) == angle_v6.AXIS6
    for name, img in d03["images"].items():
      row, c6 = angle_v6.V6_ROWS[name], img["cal6"]
      assert (row["rom"], row["d_max"], row["raise_mask"], row["ceil_floor"], list(row["ceil6"]), list(row["rl6"])) == \
        (d03["rom"]["variants"][str(img["rom_variant"])]["name"], img["main"]["d_max"], c6["raise_mask"], c6["ceil_floor"],
         c6["ceil6"], c6["rl6"]), name


class WatchRun:
  """A V6 run (IDENT with an image's CAL_ID) through AngleFeedback and a LimitWatch, one carState frame a step."""

  def __init__(self, image="R-S1", reason=Reason.STEERING):
    cal_id = cal_of(image)
    self.fb = AngleFeedback()
    _feed(self.fb, [(angle.FB_SLOW_ADDR, slow(0, payload=[angle.V6_BUILD, *cal_id.to_bytes(2, "big")])),
                    (angle.FB_FAST_ADDR, fast(0, reason))])
    self.c, self.reason = 0, reason
    self.w = LimitWatch()
    self.fb._test_no_speed = True
    for _ in READY_CTRS:
      self.step()

  def step(self, wheel=0., v_kph=50., pressed=False, page=None, reason=None):
    self.c = angle.next_counter(self.c)
    frames = [(angle.FB_FAST_ADDR, fast(self.c, self.reason if reason is None else reason))]
    if page is not None:
      frames.insert(0, (angle.FB_SLOW_ADDR, page(self.c)))
    _feed(self.fb, frames, speed=v_kph)
    self.w.update(self.fb, v_kph / 3.6, wheel, pressed)


class TestWatch:
  def test_limit_flags_counted(self):
    r = WatchRun()
    pages = [(dict(zone=True), False), (dict(zone=True), True), (dict(rate=True), False), (dict(twin=True), False), (dict(), False),
             (dict(zone=True, rate=True), False)]
    for kw, pressed in pages:
      r.step(page=lambda c, kw=kw: limit_frame(c, **kw), pressed=pressed)
      r.step(pressed=pressed)   # a frame with no new page counts nothing
    w = r.w
    assert (w.limit_pages, w.zone_pages, w.rate_pages, w.twin_pages, w.flag_pages_hands_off) == (6, 3, 2, 1, 4)

  def test_speed_cross_check(self):
    r = WatchRun()
    assert r.w.speed_diff is None
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(50.)), v_kph=48.)
    assert r.w.speed_diff == pytest.approx(2.) and r.w.speed_pages_over == 0
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(40.)), v_kph=43.)
    assert r.w.speed_diff == pytest.approx(-3.) and r.w.speed_diff_max == pytest.approx(3.) and r.w.speed_pages_over == 1
    r.step(v_kph=80.)   # judged on SPEED pages only
    assert r.w.speed_diff == pytest.approx(-3.)

  def test_ceiling_and_slew_at_the_eps_speed(self):
    r = WatchRun("R-S1")
    assert r.w.image == "R-S1" and r.w.dlim is None
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(20.)), v_kph=20.)
    # no LIMIT page yet: not raised, the stock line
    assert (r.w.v_raw, r.w.dlim, r.w.slew) == (40, angle_v6.applied_limit("R-S1", 40, False), 909)
    r.step(page=lambda c: limit_frame(c, raised=True))
    assert (r.w.dlim, r.w.slew) == (1951, 1414)
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(60.)), v_kph=60.)
    assert (r.w.dlim, r.w.slew) == (angle_v6.applied_limit("R-S1", 120, True), angle_v6.applied_slew("R-S1", 120, True)) == (964, 929)
    r.step(page=lambda c: limit_frame(c, raised=False, c6_ok=False))
    assert (r.w.dlim, r.w.slew) == (angle_v6.applied_limit("R-S1", 120, False), 909)

  def test_no_image_no_ceiling(self):
    fb = _ready_fb(build=0x15)
    w = LimitWatch()
    _feed(fb, [(angle.FB_SLOW_ADDR, slow(3, Page.SPEED, payload=speed_payload(50.))), (angle.FB_FAST_ADDR, fast(3))], speed=50.)
    w.update(fb, 50 / 3.6, 0., False)
    assert (w.image, w.dlim, w.slew, w.speed_diff) == (None, None, None, 0.)

  def test_wheel_rate_excursions(self):
    # 50 km/h: rate_row 102.4 deg/s (rounded up to the row's Q8), the line 158.6 deg/s
    limit = angle_v6.rate_limit_deg_s(100)
    assert limit == pytest.approx(1.5 * 102.4 + 5, abs=0.01)
    r = WatchRun()
    r.step(page=lambda c: slow(c, Page.SPEED, payload=speed_payload(50.)))
    wheel = 0.

    def ramp(n, rate, pressed=False, reason=None):
      nonlocal wheel
      for _ in range(n):
        wheel += rate * 0.01
        r.step(wheel=wheel, pressed=pressed, reason=reason)
    ramp(50, 0.95 * limit)
    assert (r.w.rate_excursions, r.w.rate_ratio_max) == (0, pytest.approx(0.95))
    ramp(30, 1.2 * limit)          # one excursion while it lasts
    ramp(20, 0.)
    ramp(30, -1.3 * limit, pressed=True)   # another, a hand on the wheel
    assert (r.w.rate_excursions, r.w.rate_excursions_hands_off) == (2, 1)
    assert r.w.rate_ratio_max == pytest.approx(1.3)
    ramp(20, 0.)
    ramp(30, 2. * limit, reason=Reason.NO_REQUEST)   # not steering: not counted
    assert (r.w.rate_excursions, r.w.rate_ratio_max) == (2, pytest.approx(1.3))

  def test_a_failure_stays_inside(self, monkeypatch):
    logged = []
    monkeypatch.setattr(angle_v6.carlog, "exception", logged.append)
    w = LimitWatch()
    w.update(object(), 10., 0., False)     # not a feedback: raises inside
    assert not w.enabled and logged == ["mazdaAngleEpsLimitWatch"]
    w.update(object(), 10., 0., False)     # off for the ignition
    assert logged == ["mazdaAngleEpsLimitWatch"]


# ---- end to end: what the car side sends, refuses and raises does not depend on the watch ----
class V6EpsCar(AngleEpsCar):
  """The stack's EPS stand-in on build 0x16 with an image's CAL_ID, sending page LIMIT on TRIM sub-pages 3 and 5 with every
  flag cycling (RATE, ZONE, TWIN as a broken build would)."""

  def __init__(self, image="R-S1"):
    super().__init__()
    self.build, self.cal_id = angle.V6_BUILD, cal_of(image)
    self.sub = 0
    self.limits = 0

  def slot_page(self, page):
    if page != Page.TRIM:
      return page
    k, self.sub = self.sub, (self.sub + 1) % 8
    return Page.LIMIT if k in (3, 5) else page

  def page_payload(self, page):
    if page != Page.LIMIT:
      return super().page_payload(page)
    self.limits += 1
    n = self.limits
    return limit_payload(set_id=5, env_k=(16 << (n % 6)), raised=n % 5 != 0, c6_ok=n % 7 != 0, zone=n % 2 == 0, twin=n % 3 == 0,
                         rel_x=n % 4, rate=n % 2 == 1)


def _phases():
  def turn(sim, i):
    # a driver turning the wheel fast through the EPS's AUTHORITY_ZERO: wheel-rate excursions while it "steers"
    sim.override_wheel = None if i < 100 or i > 160 else 3. * (i - 100)
  return [("idle", 100, False, lambda i: 0., None), ("engaged", 500, True, _sine(10., 300), None),
          ("turn", 200, True, lambda i: 0., turn)]


class TestNoEffect:
  @staticmethod
  def _run(monkeypatch, mode):
    watches = []
    init = LimitWatch.__init__

    def keep(self):
      init(self)
      watches.append(self)
    monkeypatch.setattr(LimitWatch, "__init__", keep)
    if mode == "off":
      monkeypatch.setattr(LimitWatch, "update", lambda self, *a: None)
    elif mode == "raise":
      def broken(self, *a):
        raise ZeroDivisionError
      monkeypatch.setattr(LimitWatch, "_update", broken)
    recs = run(_phases(), sim=V6EpsCar())
    monkeypatch.undo()
    return recs, watches[-1]

  def test_v6_steers_with_limit_pages(self, monkeypatch):
    recs, w = self._run(monkeypatch, "on")
    engaged = phase(recs, "engaged")
    assert all(r["ok"] for r in engaged) and any(r["mode"] == angle.MODE_DRIVE for r in engaged)
    assert not any(r["fault_temp"] or r["fault_perm"] for r in engaged)
    # the watch saw the pages and the flags, the image and its ceiling
    assert w.enabled and w.limit_pages > 10 and w.zone_pages and w.twin_pages and w.rate_pages and w.image == "R-S1"
    assert w.dlim is not None and w.rate_excursions >= 1

  @pytest.mark.parametrize("mode", ["off", "raise"])
  def test_outputs_do_not_depend_on_the_watch(self, monkeypatch, mode):
    on, _ = self._run(monkeypatch, "on")
    other, w = self._run(monkeypatch, mode)
    assert other == on
    assert (w.enabled, w.limit_pages) == ((mode == "off"), 0)
