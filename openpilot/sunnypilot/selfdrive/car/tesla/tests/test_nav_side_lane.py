"""NavSideLaneChange: the pure side-approach policy, and its taps through the shared Tesla stalk arbiter."""
from types import SimpleNamespace as S

import pytest

from openpilot.sunnypilot.selfdrive.car.tesla.tests import test_turn_signal_priority as priority  # module import: no re-collection
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signal_arbiter import Owner
from openpilot.sunnypilot.selfdrive.controls.lib.nav_maneuver import LEFT, RIGHT, read_maneuver
from openpilot.sunnypilot.selfdrive.controls.lib.nav_side_lane import EXIT, MOVE, NavSideApproach, maneuver_side

MS = 1_000_000
BOTH = (True, True)


def nav(distance, maneuver, remaining=None):
  state = S(distanceToManeuverM=distance, maneuverType=maneuver, onRoute=True, ageMs=0)
  if remaining is not None:
    state.routeRemainingM = remaining
  return S(phoneLocationOk=True, routeOk=True, hasNavState=True, rerouting=False, navState=state)


def man(distance, maneuver, remaining=None):
  return read_maneuver(nav(distance, maneuver, remaining), v_ego=0.0)


def test_maneuver_side():
  assert [maneuver_side(t) for t in (9, 10, 18, 20, 23)] == [RIGHT] * 5
  assert [maneuver_side(t) for t in (13, 15, 16, 19, 21, 24)] == [LEFT] * 6
  assert [maneuver_side(t) for t in (0, 4, 17, 22, 25, 255)] == [0] * 6


def test_move_window_scales_with_speed():
  p = NavSideApproach()
  assert p.update(man(400, 10), 15.0, BOTH) == (0, 0)  # beyond max(250, 15 * 25) = 375 m
  assert p.update(man(300, 10), 15.0, BOTH) == (RIGHT, MOVE)
  assert p.update(man(79, 10), 15.0, BOTH) == (0, 0)  # inside the 80 m turn band
  assert NavSideApproach().update(man(700, 15), 30.0, BOTH) == (LEFT, MOVE)  # 30 m/s: up to 750 m
  assert NavSideApproach().update(man(300, 10), 3.0, BOTH) == (0, 0)  # below 20 km/h
  assert NavSideApproach().update(man(300, 10), 15.0, None) == (0, 0)  # lane presence unknown
  assert NavSideApproach().update(man(300, 22), 15.0, BOTH) == (0, 0)  # straight ahead: nothing to approach


def test_exit_signal_only_from_the_outermost_lane_once():
  p = NavSideApproach()
  assert p.update(man(200, 9), 15.0, (True, False)) == (0, 0)  # exit window max(80, 15 * 6) = 90 m
  assert p.update(man(85, 9), 15.0, (True, False)) == (RIGHT, EXIT)
  p.spend(EXIT)
  assert p.update(man(60, 9), 15.0, (True, False)) == (0, 0)
  # An ordinary turn from the outermost lane is the junction-turn tap's job, not this one.
  assert NavSideApproach().update(man(60, 10), 15.0, (True, False)) == (0, 0)
  assert NavSideApproach().update(man(60, 21), 15.0, (False, True)) == (LEFT, EXIT)


def test_pause_lasts_for_one_junction():
  p = NavSideApproach()
  assert p.update(man(300, 10, remaining=5_300), 15.0, BOTH) == (RIGHT, MOVE)
  p.pause()
  assert p.update(man(250, 10, remaining=5_250), 15.0, BOTH) == (0, 0)  # same junction: junction_m 5,000
  assert p.update(man(300, 10, remaining=6_300), 15.0, BOTH) == (RIGHT, MOVE)  # next junction on the route
  p.pause()
  assert p.update(man(250, 15, remaining=6_250), 15.0, BOTH) == (LEFT, MOVE)  # another side is another maneuver
  q = NavSideApproach()
  q.update(man(300, 10), 15.0, BOTH)
  q.pause()
  assert q.update(man(200, 10), 15.0, BOTH) == (0, 0)
  assert q.update(man(330, 10), 15.0, BOTH) == (RIGHT, MOVE)  # no junction_m: a 130 m longer distance is a new maneuver


def scenario(maneuver=10, distance=300, right_lane=True, veto=None):
  t = priority.TestTurnSignalPriority()
  t.setUp()
  a, s = t.arbiter, t.sm
  s['modelDataV2SP'].navLaneChange = 0
  s['modelDataV2SP'].navigationActive = s['modelDataV2SP'].navigationModel = False
  s['navStateSP'] = nav(distance, maneuver)
  a.nav_side_enabled = veto != 'off'
  g = S(chEnabled=True, nearSideTargetLeft=False, nearSideTargetRight=False, virtualLaneViewRange=60, lanesFresh=veto != 'stale_ch',
        leftLaneExists=True, rightLaneExists=right_lane, leftFork=3, rightFork=3, laneStatusFresh=True, laneStatus=10, requestStatus=0,
        autoLaneStatusFresh=False, autoLaneStatus=0, blindSpotClearLeft=True, blindSpotClearRight=veto != 'blind',
        disabledChecksMask=0, laneStatusSeen=True)
  if veto == 'brake':
    t.cs.brakePressed = True

  def tick(now):
    for k in ('modelV2', 'navStateSP', 'modelDataV2SP'):
      s.valid[k] = True
      s.logMonoTime[k] = now
    a.observe_frame(now, 0x249, priority.stock(counter=(now // 10_000_000) % 8), 1)
    a.observe_frame(now, 0x311, priority.warning(0), 0)
    return a.update(t.cs, t.cc, now, lambda *_: True, now, g)

  if veto == 'manual':
    tick(priority.BASE - 50 * MS)
    a.observe_frame(priority.BASE - 40 * MS, 0x249, priority.stock(turn=2), 1)  # the driver's stalk pauses this approach
    tick(priority.BASE - 30 * MS)
    a.observe_frame(priority.BASE - 20 * MS, 0x249, priority.stock(), 1)
  return a, tick(priority.BASE), tick


@pytest.mark.parametrize("maneuver,direction", [(10, RIGHT), (15, LEFT), (18, RIGHT), (24, LEFT)])
def test_arbiter_moves_toward_the_maneuver_side(maneuver, direction):
  a, out, tick = scenario(maneuver)
  assert out and a.nav_turn == direction and a.lamp.owner == Owner.NAV_SIDE and a.nav_side_kind == MOVE
  # One tap per spacing: the next move waits for the lane change and SPACING_NS.
  for k in range(1, 40):
    tick(priority.BASE + k * 50 * MS)
  assert not tick(priority.BASE + 4_000 * MS)


@pytest.mark.parametrize("veto", ['off', 'blind', 'stale_ch', 'brake', 'manual'])
def test_arbiter_vetoes(veto):
  a, out, _ = scenario(veto=veto)
  assert not out and a.lamp.owner != Owner.NAV_SIDE, veto
  assert a.nav_side.paused == (veto == 'manual')


def test_arbiter_no_move_inside_the_turn_band_or_without_a_lane():
  assert not scenario(distance=70)[1]
  assert not scenario(right_lane=False)[1]  # an ordinary right turn from the rightmost lane: the junction tap's job


def test_arbiter_exit_signal_from_the_outermost_lane():
  a, out, tick = scenario(maneuver=9, distance=120, right_lane=False)  # 25 m/s: exit window 150 m
  assert out and a.nav_turn == RIGHT and a.lamp.owner == Owner.NAV_SIDE and a.nav_side_kind == EXIT
  assert not tick(priority.BASE + 10_000 * MS)  # spent for this approach
