from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib import tesla_drive_assist as da


def scene():
  side = da.SideAvoidanceOffsetController()
  side._enabled = True
  side._refresh_config = lambda: None
  cs = NS(vEgo=80/3.6, leftBlindspot=False, rightBlindspot=True, steeringPressed=False, leftBlinker=False, rightBlinker=False)
  md = NS(meta=NS(laneChangeState=log.LaneChangeState.off), laneLines=[line(y) for y in (-5, -1.85, 1.85, 5)],
          laneLineProbs=[1.]*4, roadEdges=[], leadsV3=[])
  return side, cs, md


def line(y):
  return NS(x=[0., 10., 25., 50.], y=[y]*4)


@pytest.mark.parametrize("case", ("swap", "both", "lost", "driver", "blinker", "guardrail"))
def test_transition_never_keeps_unsafe_bias(case):
  side, cs, md = scene()
  for _ in range(130):
    assert side.update(cs, md, True, 0.) < 0
  if case == "swap":
    cs.leftBlindspot, cs.rightBlindspot = True, False
  elif case == "both":
    cs.leftBlindspot = True
  elif case == "lost":
    md.laneLineProbs = [0.]*4
  elif case == "driver":
    cs.steeringPressed = True
  elif case == "blinker":
    cs.leftBlinker = True
  else:
    md.roadEdges, md.roadEdgeStds = [line(-1.30), line(4.)], [.2, .2]
  assert side.update(cs, md, True, 0.) == 0.


@pytest.mark.parametrize("std", (99., float("nan"), -1., None))
def test_untrusted_edges_do_not_authorize_shift(std):
  side, cs, md = scene()
  md.laneLineProbs = [0.]*4
  md.roadEdges = [line(-4.), line(4.)]
  md.roadEdgeStds = [] if std is None else [std, std]
  assert side.update(cs, md, True, 0.) == 0.


def test_p4_needs_space_and_fresh_data():
  side, cs, md = scene()
  cs.vEgo, cs.rightBlindspot = 4., False
  peer = dict(front_left_corner_cm=50, front_right_corner_cm=200, front_left_corner_confirmed=True, ts=10., front_ts=10.)
  with patch.object(da.time, "monotonic", return_value=10.1):
    md.laneLines[2] = line(1.)
    assert side.update(cs, md, True, 0., p4_peer=peer) == 0.
    md.laneLines[2] = line(1.85)
    assert side.update(cs, md, True, 0., p4_peer=peer) > 0.
    assert side.update(cs, md, True, 0., p4_peer=dict(peer, front_ts=8.)) == 0.


def test_pure_vision_with_p4_disabled():
  side, cs, md = scene()
  cs.vEgo, cs.rightBlindspot = 7., False
  with patch.object(da, "get_p4_enabled", return_value=False), patch("builtins.open", side_effect=AssertionError):
    assert side.update(cs, md, True, 0.) == 0.
    md.leadsV3 = [NS(prob=.95, x=[20.], y=[1.], v=[0.])]
    assert side.update(cs, md, True, 0.) < 0.


def test_no_p4_file_after_disconnect():
  side, cs, md = scene()
  cs.vEgo, cs.rightBlindspot = 4., False
  side._p4_last_read = 10.
  side._p4_cache = dict(front_left_corner_cm=50, front_right_corner_cm=200, front_left_corner_confirmed=True, ts=10., front_ts=10.)
  with patch.object(da.time, "monotonic", return_value=10.1):
    assert side.update(cs, md, True, 0.) > 0.
  with patch.object(da.time, "monotonic", return_value=10.31), patch.object(da, "get_p4_enabled", return_value=True), \
       patch("builtins.open", side_effect=FileNotFoundError):
    assert side.update(cs, md, True, 0.) == 0.
    assert side._p4_cache is None
