import math
from types import SimpleNamespace as NS

import pytest

from opendbc.car.interfaces import ACCEL_MAX
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.turn_accel_cap import (TurnAccelCap, TURN_CAP_RELEASE_JERK,
                                                                        TURN_CAP_STRAIGHT_RELEASE_JERK)


class _Lat:
  def __init__(self, saturated):
    self.angleState = NS(saturated=saturated)

  def which(self):
    return 'angleState'


def make_sm(v=0.0, steer=0.0, curv=0.0, desired=None, model=None, saturated=False):
  desired = curv if desired is None else desired
  model = desired if model is None else model
  return {'carState': NS(vEgo=v, steeringAngleDeg=steer),
          'controlsState': NS(curvature=curv, desiredCurvature=desired, lateralControlState=_Lat(saturated)),
          'modelV2': NS(action=NS(desiredCurvature=model))}


def cap(brand='tesla'):
  return TurnAccelCap(NS(brand=brand), DT_MDL)


def v_for(lat_accel, curv):
  return math.sqrt(lat_accel / curv)


# Dec 4 rlogs: tight low-speed junction turns, ~0.5-0.8 m/s^2 lateral; the old steer/curvature tables pinned these to 0.
@pytest.mark.parametrize('steer, v', [(193.6, 2.472),   # 0000003b--ee18795a08 seg 4 11:58:35.524
                                      (206.5, 3.094)])  # 0000003c--c7671c043b seg 2 12:28:04.060
def test_low_speed_tight_turn_keeps_launch_accel(steer, v):
  out = cap().update(make_sm(v=v, steer=steer, curv=0.08))
  assert out == pytest.approx(0.8)
  assert out >= 0.6


def test_high_lateral_accel_caps():
  assert cap().update(make_sm(v=v_for(1.8, 0.02), steer=10., curv=0.02)) <= 0.1 + 1e-9
  assert cap().update(make_sm(v=v_for(2.0, 0.02), steer=10., curv=0.02)) <= 0.1
  assert cap().update(make_sm(v=v_for(2.2, 0.02), steer=10., curv=0.02)) == pytest.approx(0.0, abs=1e-9)
  assert cap().update(make_sm(v=v_for(3.0, 0.02), steer=10., curv=0.02)) == 0.0


@pytest.mark.parametrize('desired, model', [(0.02, 0.0), (0.0, 0.02)])
def test_curve_entry_capped_from_desired_or_model_curvature(desired, model):
  # Car still straight (actual curvature 0); 12 m/s into a 0.02 curve is 2.88 m/s^2 ahead.
  assert cap().update(make_sm(v=12., curv=0.0, desired=desired, model=model)) == 0.0
  assert cap().update(make_sm(v=12., curv=0.0, desired=0.0, model=0.0)) == ACCEL_MAX


def test_saturated_turn_is_zero():
  assert cap().update(make_sm(v=6., steer=30., curv=0.02, saturated=True)) == 0.0


def test_straight_road_is_accel_max():
  assert cap().update(make_sm(v=30., steer=2., curv=0.001)) == ACCEL_MAX


def test_unwinding_adds_exit_headroom():
  v = v_for(1.45, 0.05)
  holding = cap().update(make_sm(v=v, steer=30., curv=0.05, desired=0.05))
  unwinding = cap().update(make_sm(v=v, steer=30., curv=0.05, desired=0.01, model=0.0))
  assert holding == pytest.approx(0.8 - 0.7 * 0.25 / 0.6)
  assert unwinding == pytest.approx(holding + 0.25)
  assert cap().update(make_sm(v=3., steer=30., curv=0.05, desired=0.01, model=0.0)) == pytest.approx(0.8)  # capped at TURN_EXIT_MAX


def test_tightens_at_once_and_releases_by_jerk():
  c = cap()
  assert c.update(make_sm(v=30., curv=0.0)) == ACCEL_MAX
  assert c.update(make_sm(v=12., curv=0.02)) == 0.0  # straight to 0 in one frame
  assert c.update(make_sm(v=2.5, steer=190., curv=0.08)) == pytest.approx(TURN_CAP_RELEASE_JERK * DT_MDL)
  assert c.update(make_sm(v=30., curv=0.0)) == pytest.approx((TURN_CAP_RELEASE_JERK + TURN_CAP_STRAIGHT_RELEASE_JERK) * DT_MDL)


def test_reset():
  c = cap()
  c.update(make_sm(v=12., curv=0.02))
  assert c.cap == 0.0
  assert c.update(make_sm(v=2.5, steer=190., curv=0.08), reset=True) == pytest.approx(0.8)
  c.update(make_sm(v=12., curv=0.02))
  c.reset()
  assert c.cap == ACCEL_MAX


def test_non_tesla_always_accel_max():
  c = cap('toyota')
  for sm in (make_sm(v=12., curv=0.02), make_sm(v=6., steer=30., curv=0.02, saturated=True), make_sm(v=2.5, steer=190., curv=0.08)):
    assert c.update(sm) == ACCEL_MAX


def test_non_finite_inputs_never_nan():
  c = cap()
  nan, inf = float('nan'), float('inf')
  for sm in (make_sm(v=nan, steer=nan, curv=nan), make_sm(v=inf, steer=inf, curv=inf, desired=-inf, model=nan)):
    assert math.isfinite(c.update(sm))
  # A single bad curvature does not hide the others.
  assert cap().update(make_sm(v=12., curv=nan, desired=0.02, model=nan)) == 0.0
