"""
The stop brake match (experiment): on arriving at a stop, the hold asks for no less brake than the car
was measuring as it stopped, for STOP_MATCH_FRAMES, then eases back. Every other path must send exactly
what it sent without the match: each test compares against the same drive with no car accel reading.
"""
from opendbc.car import DT_CTRL
from opendbc.car.mazda.longitudinal import (RELEASE_DEBOUNCE_FRAMES, STOP_MATCH_FRAMES, STOP_MATCH_MAX,
                                            STOP_MATCH_SAMPLE_FRAMES, AccelShaper, StandstillHold)
from opendbc.car.mazda.values import CarControllerParams

ROLL = 50  # frames rolling into the stop, more than the sample window
HOLD = int(5.0 / DT_CTRL)


class Drive:
  def __init__(self):
    self.sm, self.sh, self.last, self.out = StandstillHold(), AccelShaper(), 0., []

  def run(self, frames, standstill=False, stopping=True, plan=-0.66, car_accel=None, gas=False, body_hold=False,
          long_active=True):
    for _ in range(frames):
      self.sm.update(long_active, stopping, standstill, plan, body_hold, gas)
      a = self.sh.update(long_active, plan, self.last, self.sm, standstill, body_hold, 0. if standstill else 0.3,
                         lead_visible=True, gas_pressed=gas, long_engaged=long_active, car_accel=car_accel)
      self.last = a
      self.out.append(a)
    return self


def stop(car_accel, plan_at_stop=-0.66, hold_plan=-1.0, frames=HOLD, sample=True):
  """Roll in braking car_accel while the plan eases, then stand still on a -1.0 hold plan."""
  d = Drive()
  d.run(ROLL, plan=plan_at_stop, car_accel=car_accel if sample else None)
  d.run(frames, standstill=True, plan=hold_plan, car_accel=None)
  return d


def test_matches_the_cars_braking_then_eases_back():
  d, ref = stop(-1.36), stop(None)
  held = d.out[ROLL:]
  # the whole match window asks for the car's own braking, not the eased command
  assert all(abs(a - -1.36) < 1e-6 for a in held[:STOP_MATCH_FRAMES])
  assert all(a <= r + 1e-9 for a, r in zip(d.out, ref.out, strict=True))  # never less brake than before
  # then it eases back at STOP_MATCH_EASE and ends on exactly the old hold
  ease = int(0.36 / 1.0 / DT_CTRL) + 2
  assert held[STOP_MATCH_FRAMES + ease:] == ref.out[ROLL + STOP_MATCH_FRAMES + ease:]
  assert min(held) >= STOP_MATCH_MAX
  # and the ease is smooth: no step bigger than one frame of ease after the window
  steps = [b - a for a, b in zip(held[STOP_MATCH_FRAMES:-1], held[STOP_MATCH_FRAMES + 1:], strict=True)]
  assert max(steps) <= 1.0 * DT_CTRL + 1e-9


def test_rolling_in_is_untouched():
  d, ref = stop(-1.36), stop(None)
  assert d.out[:ROLL] == ref.out[:ROLL]


def test_car_braking_less_than_the_command_changes_nothing():
  # 26 of 34 logged stops: the car braked no harder than the hold asks
  assert stop(-0.3).out == stop(None).out
  assert stop(+0.2).out == stop(None).out


def test_capped():
  held = stop(-3.0).out[ROLL:ROLL + STOP_MATCH_FRAMES]
  assert all(abs(a - STOP_MATCH_MAX) < 1e-9 for a in held)


def test_missing_or_short_sample_changes_nothing():
  assert stop(-1.36, sample=False).out == stop(None).out
  d = Drive()
  d.run(ROLL - STOP_MATCH_SAMPLE_FRAMES + 1, car_accel=-1.36)
  d.run(1, car_accel=None)  # a gap inside the last 0.25 s
  d.run(STOP_MATCH_SAMPLE_FRAMES - 2, car_accel=-1.36)
  d.run(HOLD, standstill=True, plan=-1.0)
  assert d.out == stop(None).out


def _release_after(frames, car_accel, **release):
  d = Drive()
  d.run(ROLL, car_accel=car_accel)
  d.run(frames, standstill=True, plan=-1.0)
  d.run(RELEASE_DEBOUNCE_FRAMES + 200, standstill=True, stopping=False, **release)
  return d


def test_plan_release_inside_the_window_pulls_away_as_before():
  # the hold opens on the same frame and the release ramp starts from the same relaxed command
  for when in (10, 50, STOP_MATCH_FRAMES - 1):
    d, ref = _release_after(when, -1.36, plan=0.8), _release_after(when, None, plan=0.8)
    first = ROLL + when
    rel = next(i for i in range(first, len(d.out)) if not d.out[i] < -0.5)
    rel_ref = next(i for i in range(first, len(ref.out)) if not ref.out[i] < -0.5)
    assert rel == rel_ref
    assert d.out[rel:] == ref.out[rel:]


def test_gas_inside_the_window_releases_as_before():
  # a gas press is a longitudinal override: longActive drops with it, and comes back after
  for kw in (dict(plan=-1.0, gas=True, long_active=False), dict(plan=0.5, gas=True, long_active=False)):
    d, ref = _release_after(30, -1.36, **kw), _release_after(30, None, **kw)
    assert d.out[ROLL + 30:] == ref.out[ROLL + 30:]
    assert d.sh.stop_match is None


def test_body_hold_takes_over_as_before():
  d, ref = Drive(), Drive()
  for x, ca in ((d, -1.36), (ref, None)):
    x.run(ROLL, car_accel=ca)
    x.run(20, standstill=True, plan=-1.0)
    x.run(300, standstill=True, plan=-1.0, body_hold=True)
  assert d.out[ROLL + 20:] == ref.out[ROLL + 20:]
  assert d.out[-1] == CarControllerParams.ACCEL_HOLD_LATCHED


def test_standstill_blip_keeps_the_match():
  d = Drive()
  d.run(ROLL, car_accel=-1.36)
  d.run(80, standstill=True, plan=-1.0)
  d.run(5, standstill=False, plan=-1.0, car_accel=-0.2)  # the creep reads a little speed
  d.run(20, standstill=True, plan=-1.0)
  assert all(abs(a - -1.36) < 1e-6 for a in d.out[ROLL:])


def test_disengage_clears_and_next_stop_needs_its_own_sample():
  d = Drive()
  d.run(ROLL, car_accel=-1.36)
  d.run(30, standstill=True, plan=-1.0)
  d.run(5, standstill=True, plan=-1.0, long_active=False)
  assert d.sh.stop_match is None
  d.run(20, standstill=True, plan=-1.0)  # re-engaged while stopped: no fresh arrival, no match
  assert d.sh.stop_match is None and abs(d.out[-1] - -1.0) < 1e-6


def test_hold_ending_while_creeping_pulls_away_as_before():
  # the reviewer's case: wheels creep inside the window and the plan leaves stopping asking to go
  d, ref = Drive(), Drive()
  for x, ca in ((d, -1.36), (ref, None)):
    x.run(ROLL, car_accel=ca)
    x.run(38, standstill=True, plan=-1.0)
    x.run(60, standstill=False, stopping=False, plan=0.3)
  assert d.out[ROLL + 38:] == ref.out[ROLL + 38:]


def test_slow_plan_to_move_while_holding_eases_out():
  # plan above zero but under the settle threshold: the hold stays, the match still eases back to the old command
  d, ref = Drive(), Drive()
  for x, ca in ((d, -1.36), (ref, None)):
    x.run(ROLL, car_accel=ca)
    x.run(HOLD, standstill=True, plan=0.1)
  assert d.out[-200:] == ref.out[-200:]


def test_no_arm_when_the_plan_already_wants_to_go_or_twice_in_one_hold():
  d = Drive()
  d.run(ROLL, car_accel=-1.36, plan=0.1)
  d.run(5, standstill=True, plan=0.1)
  assert d.sh.stop_match is None
  d = Drive()
  d.run(ROLL, car_accel=-1.36)
  d.run(int(3.0 / DT_CTRL), standstill=True, plan=-1.0)  # match armed and fully eased out
  assert d.sh.stop_match is None
  d.run(40, standstill=False, plan=-1.0, car_accel=-2.5)  # a creep and a grab inside the same hold
  d.run(5, standstill=True, plan=-1.0)
  assert d.sh.stop_match is None


def test_fuzz_only_ever_more_brake_and_exactly_old_when_off():
  import random
  for seed in range(400):
    rnd = random.Random(seed)
    d, ref = Drive(), Drive()
    for _ in range(60):
      kw = dict(standstill=rnd.random() < 0.6, stopping=rnd.random() < 0.7, plan=rnd.choice([-1.5, -1.0, -0.66, -0.2, 0., 0.1, 0.3, 0.8]),
                gas=rnd.random() < 0.05, body_hold=rnd.random() < 0.1, long_active=rnd.random() < 0.95)
      if kw['gas']:
        kw['long_active'] = False
      ca = rnd.choice([None, -2.0, -1.36, -0.5, 0.2])
      n = rnd.randint(1, 40)
      for _ in range(n):
        d.run(1, car_accel=ca, **kw)
        ref.run(1, car_accel=None, **kw)
        a, r = d.out[-1], ref.out[-1]
        assert a <= r + 1e-9, (seed, a, r)
        if d.sh.stop_match is None:
          assert a == r, (seed, a, r)
        else:
          assert a == min(r, d.sh.stop_match) and a >= STOP_MATCH_MAX, (seed, a, r)
