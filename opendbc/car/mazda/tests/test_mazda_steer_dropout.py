"""fork: the EPS letting go of a rolling car openpilot steers (carstate.update_steer_dropout)."""
import random

import pytest

from opendbc.car import DT_CTRL, structs
from opendbc.car.mazda.carstate import CarState
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.test_mazda_angle import _get_params
from opendbc.car.mazda.values import CarControllerParams as P

TOLD = round(P.STEER_DROPOUT_T / DT_CTRL)
HANDS = round(P.STEER_DROPOUT_HANDS_T / DT_CTRL)


@pytest.fixture
def cs():
  CP = _get_params([])
  state = CarState(CP, CarInterface.get_non_essential_params_sp(CP, CP.carFingerprint))
  run(state, 200)
  return state


def run(cs, frames, v=10., standby=False, hands=False, wanted=True):
  out = []
  for _ in range(frames):
    cs.steer_wanted = wanted
    cs.update_steer_dropout(v, standby, hands)
    out.append(cs.steer_dropout)
  return out


def test_told_at_once_and_until_it_steers_again(cs):
  assert run(cs, 300, standby=True) == [False] * (TOLD - 1) + [True] * (300 - TOLD + 1)
  assert run(cs, 1) == [False]


@pytest.mark.parametrize("ready", (1, 5, 14))
@pytest.mark.parametrize("v", (0.35, 0.6))
def test_a_launch_that_loses_it_is_told(cs, ready, v):
  # route 00000079 t=256.5, 0.14 s after the EPS was ready; also one that comes before openpilot's first steering frame
  run(cs, 100, v=0., standby=True)
  run(cs, ready, v=v)
  assert run(cs, 50, v=1.5, standby=True)[-1]


@pytest.mark.parametrize("v", (0., 0.2, 0.29))
def test_the_standby_of_a_stop_is_not(cs, v):
  assert not any(run(cs, 100, v=v, standby=True))
  # nor as the car pulls away with the EPS still in it, for its 3 s and more
  assert not any(run(cs, 600, v=5., standby=True))


def test_not_with_a_hand_on_the_wheel_until_it_lets_go(cs):
  assert not any(run(cs, 100, standby=True, hands=True))
  assert run(cs, 100, standby=True).index(True) == HANDS - 1


def test_not_while_openpilot_does_not_steer(cs):
  assert not any(run(cs, 400, standby=True, wanted=False))
  assert run(cs, 50, standby=True)[-1]  # and it is once it wants to


def test_an_interruption_does_not_silence_the_rest(cs):
  for kw in ({"wanted": False}, {"hands": True}, {"v": 0.4}):
    run(cs, 200)
    assert run(cs, 50, standby=True)[-1]
    run(cs, 10, standby=True, **kw)
    assert run(cs, HANDS, standby=True)[-1]


def test_not_while_the_eps_rearms_after_lane_keep_came_back(cs):
  cs.lkas_arming = True
  assert not any(run(cs, 300, standby=True))
  cs.lkas_arming = False
  assert run(cs, 50, standby=True)[-1]


def test_a_blip_is_not_told(cs):
  assert not any(run(cs, TOLD - 1, standby=True) + run(cs, 5) + run(cs, TOLD - 1, standby=True))


def test_the_controller_says_what_openpilot_wants():
  CP = _get_params([])
  CP_SP = CarInterface.get_non_essential_params_sp(CP, CP.carFingerprint)
  CI = CarInterface(CP, CP_SP)
  CI.update([(0, [])])
  for wanted in (True, False):
    CC = structs.CarControl()
    CC.latActive = wanted
    CI.apply(CC.as_reader(), structs.CarControlSP(), 0)
    assert CI.CS.steer_wanted == wanted


def test_told_exactly_when_it_should_be(cs):
  """Whatever comes in whatever order: told means standby, rolling, wanted for TOLD frames, no hand for HANDS, and out of standby since the last stop."""
  rng = random.Random(1)
  n, ready, hands_age, told = 0, True, HANDS, 0
  for _ in range(6000):
    kw = dict(v=rng.choice((0., 0.29, 0.31, 0.44, 0.46, 1., 20., 20.)), standby=rng.random() < .6, hands=rng.random() < .1, wanted=rng.random() < .8)
    for out in run(cs, rng.choice((1, 3, 12, 60)), **kw):
      hands_age = 0 if kw["hands"] else hands_age + 1
      ready = kw["v"] >= 0.3 and (ready or not kw["standby"])
      n = n + 1 if kw["standby"] and kw["wanted"] and kw["v"] >= 0.45 and ready else 0
      assert out == (n >= TOLD and hands_age >= HANDS)
      told += out
  assert told > 1000
