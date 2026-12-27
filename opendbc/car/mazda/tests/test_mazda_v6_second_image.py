"""The second V6 image (R-S2, local low-speed, TEST ONLY): this side's tables are the image's own, and R-S1 stays what it was. EPS_V6_SECOND_BIN names it."""
import os

import pytest

from opendbc.car.mazda import angle, angle_v6
from opendbc.car.mazda.tests import test_mazda_angle as helpers, v6_image

PATH = os.environ.get("EPS_V6_SECOND_BIN", "")


@pytest.mark.skipif(not os.path.isfile(PATH), reason="EPS_V6_SECOND_BIN not set")
def test_the_image_and_the_tables():
  with open(PATH, "rb") as f:
    img = f.read()
  assert v6_image.identity_problems(img) == [] and v6_image.problems(img, "R-S2") == [] and v6_image.problems(img, "R-S1") != []


@pytest.mark.parametrize("cal_id,ready", [(0x1A15, True), (0x3F14, True), (0x3F15, False), (0x1A14, False)])
def test_what_the_eps_says_decides(monkeypatch, cal_id, ready):
  real, ident = helpers.slow, [angle.V6_BUILD, *cal_id.to_bytes(2, "big")]
  monkeypatch.setattr(helpers, "slow", lambda *a, **kw: real(*a, **(kw if len(a) > 1 or "payload" in kw else {**kw, "payload": ident})))
  fb = helpers._ready_fb(build=angle.V6_BUILD)
  assert fb.ready is ready
  if ready:
    assert angle_v6.image_of(fb.firmware) == {0x1A15: "R-S1", 0x3F14: "R-S2"}[cal_id]


def test_never_under_the_first_image():
  for v in range(601):
    a, b = angle_v6.applied_limit("R-S1", v, True), angle_v6.applied_limit("R-S2", v, True)
    assert 0 < a <= b <= 2208
