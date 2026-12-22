"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

unasked_torque.py: the EPS gives steering torque though neither openpilot nor the car's own lane keeping has asked for any.
"""
import pytest

from opendbc.car.mazda import angle, unasked_torque
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.test_mazda_angle_stack import ThinEpsCar, _sine, phase, run
from opendbc.car.mazda.unasked_torque import UNASKED_TORQUE_S, UnaskedTorque, camera_asks

MS = 1_000_000
BUILDS = [b for b, _ in angle.FIRMWARES]
CAL = dict(angle.FIRMWARES.keys())
STOCK_FRAME = "88000020020000c7"         # the camera's 0x243 with lines in sight and nothing asked, 0 km/h to 113 km/h alike (drive 00000200)


def go(w, torque, ms, asked=lambda t: False, start=0, frames=True):
  """10 ms updates, 0x241 every 12: the ms from start at which it came on, else None. torque: counts, or of the ms from start."""
  on = None
  for t in range(start, start + ms, 10):
    y = torque(t - start) if callable(torque) else torque
    n = ((t + 10) // 12 - t // 12) if frames else 0
    w.update(1_000_000 * MS + t * MS, asked(t - start), [y] * n)
    if w.on and on is None:
      on = t - start
  return on


def steered(torque=600):
  """Openpilot has steered up to 0 ms."""
  w = UnaskedTorque()
  go(w, torque, 1000, asked=lambda t: True, start=-1000)
  assert not w.on and not w.seen
  return w


class TestWatch:
  @pytest.mark.parametrize("sign", [1, -1])
  @pytest.mark.parametrize("torque", [44, 408, 1244])
  def test_a_torque_that_stays_is_told_after_the_wait_and_until_it_is_gone(self, sign, torque):
    w = steered(sign * torque)
    assert 880 <= go(w, sign * torque, 3000) <= 920
    go(w, sign * 24, 500, start=3000)
    assert w.on                                                        # under 40 again is not gone
    go(w, sign * 16, 100, start=3500)
    assert not w.on and w.seen
    assert go(w, 0, 60_000, start=3600) is None and w.seen             # the drive's, whatever comes

  @pytest.mark.parametrize("full,step", [(1724, 8), (1724, 9), (1178, 6), (862, 6)])
  def test_the_longest_healthy_fades(self, full, step):
    # the EPS's own release, units a 4 ms tick, from full torque: 0.86 s to nothing at the longest
    assert go(steered(), lambda t: max(0., full - step * t / 4) * .7217, 5000) is None

  def test_the_edges(self):
    assert go(steered(), 40, 20_000) is None                           # not over it
    assert go(steered(), lambda t: 400 if t < 860 else 0, 5000) is None
    assert go(steered(), lambda t: 400 if t % 500 < 12 else 0, 20_000) is None      # single frames are no torque

  def test_the_cars_own_lane_keeping(self):
    # 2.7 s of asking, as in drive 00000200, on and on: silent; and from its last frame the same wait
    w = steered()
    assert go(w, 224, 30_000, asked=lambda t: t % 62 < 10) is None
    assert 830 <= go(w, 224, 2000, start=30_000) <= 920             # its last frame is up to 50 ms back
    assert go(steered(), lambda t: 224 if t < 2700 else max(0, 224 - (t - 2700)), 6000, asked=lambda t: t < 2700 and t % 62 < 10) is None

  @pytest.mark.parametrize("away", [150, 500, 30_000])
  def test_a_lost_0x241_starts_the_wait_over(self, away):
    # what asked meanwhile was not seen either: the comma's own link was away
    w = steered()
    go(w, 0, away, frames=False)
    assert go(w, lambda t: 600 if t < 800 else 0, 3000, start=away) is None
    w = steered()
    go(w, 400, away, frames=False)
    assert 880 <= go(w, 400, 2000, start=away) <= 920                  # but a torque that stays is found after it

  def test_a_short_gap_does_not(self):
    w = steered()
    go(w, 400, 500)
    go(w, 400, 60, start=500, frames=False)
    assert 320 <= go(w, 400, 1000, start=560) <= 360

  def test_a_cold_start(self):
    for first in (0, -2048, 4):                                        # an EPS that is not up yet sends an empty frame: raw 0
      w = UnaskedTorque()
      assert go(w, first, 20_000) is None and not w.seen
      assert go(w, 0, 20_000, start=20_000) is None and not w.seen
    assert 880 <= go(UnaskedTorque(), 300, 3000) <= 920                # but a comma that starts beside a fault says so

  def test_the_camera_frames(self):
    idle, ready = bytes.fromhex("58000820020000c2"), bytes.fromhex(STOCK_FRAME)
    assert not camera_asks(idle) and not camera_asks(ready)
    for req in (1, 231, -300):
      raw = 0x800 + req
      assert camera_asks(bytes([0x80 | raw >> 8, raw & 0xFF]) + ready[2:])


class FaultyEpsCar(ThinEpsCar):
  """An EPS whose torque word keeps `stuck` counts whatever it is asked. camera: the 0x243 the panda forwards to it, for its echo."""
  stuck = None
  camera = None

  def __init__(self, build):
    super().__init__()
    self.build, self.cal_id = build, CAL[build]

  def react(self, sends, allowed):
    super().react(sends, allowed)
    self.eps_effective = self.stuck if self.stuck is not None else 600. if self.drive else 0.


@pytest.mark.parametrize("build", BUILDS)
class TestStack:
  """The real interface, carState and controller behind the simulated EPS of each listed build."""

  def drive(self, monkeypatch, build, stuck=None, camera=None, after=400, again=300, src=128):
    seen, init = [], UnaskedTorque.update

    def keep(self, *a):
      init(self, *a)
      seen.append((self.on, self.seen))
    monkeypatch.setattr(unasked_torque.UnaskedTorque, "update", keep)
    sim, update = FaultyEpsCar(build), CarInterface.update

    def echo(self, can_packets):
      # what the panda forwarded comes back as src 128, every 60 ms as the camera sends it
      ((t, frames),) = can_packets
      forwarded = [(0x243, sim.camera, src)] if sim.camera is not None and sim.frame % 6 == 0 else []
      return update(self, [(t, frames + forwarded)])
    monkeypatch.setattr(CarInterface, "update", echo)

    def fault(s, i):
      s.stuck = stuck if i >= 300 else None

    def off(s, i):
      s.camera = bytes.fromhex(camera) if camera else None

    def back(s, i):
      s.stuck = s.camera = None
    recs = run([("idle", 100, False, lambda i: 0., None), ("engaged", 500, True, _sine(3., 300), fault), ("off", after, False, lambda i: 0., off),
                ("again", again, True, lambda i: 0., back)], sim=sim)
    monkeypatch.undo()
    return recs, seen

  def test_healthy(self, monkeypatch, build):
    recs, seen = self.drive(monkeypatch, build)
    assert set(seen) == {(False, False)}
    assert all(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "engaged")[100:] + phase(recs, "again")[100:])

  def test_told_after_openpilot_let_go_and_no_drive_after_it(self, monkeypatch, build):
    recs, seen = self.drive(monkeypatch, build, stuck=-400., camera=STOCK_FRAME)
    up = next(i for i, (on, _) in enumerate(seen) if on)
    assert abs(up - 600 - UNASKED_TORQUE_S * 100) <= 4
    assert all(on for on, _ in seen[up:1000]) and not any(on for on, _ in seen[1010:]) and all(s for _, s in seen[up:])
    assert all(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "engaged")[100:])       # while it is asked for there is nothing to see here
    assert not any(r["mode"] == angle.MODE_DRIVE for r in phase(recs, "again"))
    assert not any(r["fault_temp"] or r["fault_perm"] for r in recs[:1000])

  @pytest.mark.parametrize("src", [128, 0])
  def test_silent_while_the_cars_lane_keeping_asks(self, monkeypatch, build, src):
    # 0: the panda's relay is not open yet, or it is a dashcam; drive 0000000c--eb4d40dd2a had 314 false ones without it
    asks = bytes([0x88, 0xE7]) + bytes.fromhex(STOCK_FRAME)[2:]
    _, seen = self.drive(monkeypatch, build, stuck=224., camera=asks.hex(), again=50, src=src)
    assert set(seen) == {(False, False)}
