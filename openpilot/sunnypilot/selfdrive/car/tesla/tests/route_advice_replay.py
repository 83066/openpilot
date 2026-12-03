from types import SimpleNamespace as S
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_turn_signal_priority import TestTurnSignalPriority, BASE, stock, warning


def scenario(direction, veto=None):
  t = TestTurnSignalPriority()
  t.setUp()
  a = t.arbiter
  s = t.sm
  s['modelDataV2SP'].navLaneChange = 0
  s['modelDataV2SP'].navigationActive = False
  s['modelDataV2SP'].navigationModel = False
  s['navStateSP'] = S(
    phoneLocationOk=True,
    routeOk=True,
    hasNavState=True,
    rerouting=False,
    navState=S(distanceToManeuverM=400, maneuverType=15, onRoute=True, navigationFed=False),
  )
  a.route_advice_enabled = veto != 'off'
  g = S(
    chEnabled=True,
    nearSideTargetLeft=False, nearSideTargetRight=False, virtualLaneViewRange=60,
    lanesFresh=True,
    leftLaneExists=True,
    rightLaneExists=True,
    leftFork=3,  # real HW4 0x239: SNA when no fork is selected
    rightFork=3,
    laneStatusFresh=True,
    laneStatus=10,
    requestStatus=0,
    autoLaneStatusFresh=False,
    autoLaneStatus=0,
    blindSpotClearLeft=True,
    blindSpotClearRight=True,
    disabledChecksMask=0, laneStatusSeen=True,  # the gate fields the verdict builder reads
  )

  def tick(now, stamp, move, status=0):
    for k in ('modelV2', 'navStateSP', 'routeLaneAdvice', 'modelDataV2SP'):
      s.valid[k] = True
      s.logMonoTime[k] = now
    s['routeLaneAdvice'] = S(sampleMonoTime=stamp, direction=move, confirmedCrossing=0, pathId=3, groupId=4, segment=1, link=2)
    a.observe_frame(now, 0x249, stock(counter=(now // 10000000) % 8), 1)
    a.observe_frame(now, 0x311, warning(3 if veto=="lamps" else status), 0)
    return a.update(t.cs, t.cc, now, lambda *_: True, now, g)

  assert not tick(BASE, BASE, direction)
  if veto == 'blind':
    setattr(g, "blindSpotClearLeft" if direction < 0 else "blindSpotClearRight", False)
  if veto == 'edge':
    setattr(g, "leftLaneExists" if direction < 0 else "rightLaneExists", False)
  if veto == 'fork':
    g.leftFork = 2  # FORK_SELECTED
  if veto == 'view':
    g.virtualLaneViewRange = 0
  if veto == 'slow':
    t.cs.vEgo = 2.
  if veto == 'stale_ch':
    g.lanesFresh = False
  if veto == 'unmatched':
    s['navStateSP'].routeOk = False
  if veto == 'junction':
    s['navStateSP'].navState.distanceToManeuverM = 75
  if veto == 'brake':
    t.cs.brakePressed = True
  if veto == 'manual':
    a.observe_frame(BASE + 100000000, 0x249, stock(turn=2), 1)
  second = BASE + 1000000000
  out = tick(second, second, direction)
  if veto:
    assert not out and not a.advice_pulse, veto
    return
  assert out and a.advice_pulse and a.nav_turn == direction
  # The car lights our own blinker mid-pulse: that is the pulse working, not a conflict.
  own = "leftBlinker" if direction < 0 else "rightBlinker"
  setattr(t.cs, own, True)
  assert tick(second + 60000000, second, direction, 1 if direction < 0 else 4) and a.advice_pulse and a.nav_turn == direction
  # DesireHelper reacts to that blinker on the next model frame: its own-side lane change must not cancel the pulse.
  meta = s['modelV2'].meta
  meta.laneChangeDirection = "left" if direction < 0 else "right"
  for k, lc_state in enumerate(("preLaneChange", "laneChangeStarting")):
    meta.laneChangeState = lc_state
    tick(second + 80000000 + k * 20000000, second, direction, 1 if direction < 0 else 4)
    assert a.advice_pulse and a.nav_turn == direction, lc_state
  setattr(g, "blindSpotClearLeft" if direction < 0 else "blindSpotClearRight", False)
  assert not tick(second + 120000000, second, direction) and not a.nav_turn
  assert not a.advice_pulse  # a cancelled advice pulse never leaks into a later model lane change
  setattr(t.cs, own, False)
  meta.laneChangeState, meta.laneChangeDirection = "off", "none"
  setattr(g, "blindSpotClearLeft" if direction < 0 else "blindSpotClearRight", True)
  assert not tick(second + 10000000000, second + 10000000000, direction)


for case in [None, 'off', 'blind', 'edge', 'fork', 'brake', 'manual', 'view', 'slow', 'stale_ch', 'unmatched', 'junction', 'lamps']:
  for side in (-1, 1):
    scenario(side, case)
print('PASS recommendation -> shared arbiter -> left/right stalk requests; vetoes, interruption, no duplicate')
