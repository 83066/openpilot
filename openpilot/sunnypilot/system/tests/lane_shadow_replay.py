"""Replay wire-format junction observations through the same shadow tracker used by phonelinkd.

Failure modes covered: an ordinary-road report with only a valid link lane count is dropped (phonelinkd unlinks the shadow
and the AMap strip vanishes); a link-only report emits a lane-change direction, signal_qualified or goals from a lane list
that belongs to another link; an invalid link lane count (0, 33, bool, missing) is accepted; the discrete diagnostics carry a
continuous age, so a steady state no longer deduplicates in phonelinkd; a right-turn pocket's longer junction lane list several
links ahead is dropped as "link lanes only" although the nav maneuver it belongs to is still ahead (3b / 3c); the pocket
opening beside ego is not counted; the lane list outlives its maneuver.
"""

from types import SimpleNamespace as S

from openpilot.sunnypilot.system.lane_fusion_shadow import LaneShadow


def main():
  tracker = LaneShadow()
  ns = 10_000_000_000
  ch = S(
    chEnabled=True,
    lanesFresh=True,
    virtualLaneViewRange=65,
    virtualLaneWidth=3.5,
    leftFork=3,  # real HW4 0x239 reports SNA (3) when no fork is selected
    rightFork=3,
    leftLaneExists=True,
    rightLaneExists=True,
    virtualLaneC0=0.0,
    navDriverPaused=False,
  )
  car = S(leftBlinker=False, rightBlinker=False)
  model = S(
    laneLineProbs=[0.1, 0.95, 0.95, 0.1], laneLines=[S(y=[y]) for y in (-5.25, -1.75, 1.75, 5.25)], roadEdges=[], roadEdgeStds=[], meta=S(laneChangeState="off")
  )
  packet = dict(path=3, group=7, count=4, raw=-1, lane_age_ms=0, rec_age_ms=0, front=[0, 255, 255, 255], segment=5, link=10, rec_segment=5, rec_link=10)

  def sample(left_open=True):
    nonlocal ns
    ns += 100_000_000
    return tracker.observe((ns, packet.copy()), ns, ch, car, model, left_open, True)

  def stable():
    for _ in range(10):
      result = sample()
    return result

  assert stable()["lanes"] == [2, 3] and sample()["move"] == -1
  packet["front"] = [0, 0, 255, 255]
  assert sample()["actions"] == [-1, 0] and sample()["move"] == 0
  packet["front"] = [0, 255, 255, 0]
  assert sample()["actions"] == [-1, 1] and sample()["move"] == 0
  packet["front"] = [0, 255, 255, 255]
  assert sample(False)["move"] == 0
  packet["rec_link"] = 12  # not this link nor the next one
  assert sample()["move"] == 0
  packet["rec_link"] = 10
  for front in ([0, 255, 255, 255, 0], [0, 0]):
    packet["front"] = front  # the junction arrows do not align with the digital-track lane numbering
    r = sample()
    assert (r["count"], r["goals"], r["actions"], r["move"], r["aligned"], r["signal_qualified"]) == (4, [], [], 0, False, False), r
  packet["front"] = [0, 255, 255, 255]
  ch.leftFork = 2
  assert sample()["move"] == 0
  ch.leftFork = 3
  ch.leftLaneExists = False
  packet["raw"] = 0
  assert stable()["lanes"] == [1]
  ch.leftLaneExists = True
  packet["raw"] = 2
  assert stable()["lanes"] == [3]
  # Drop map lane fixes, keep continuous Tesla + visual observations past ten seconds.
  packet["lane_age_ms"] = 9000
  for _ in range(130):
    assert sample()["lanes"] == [3]
  ch.navDriverPaused = True
  assert sample()["move"] == 0
  ch.navDriverPaused = False
  assert stable()["scheme"] == [[0, False]]
  assert tracker.observe((ns - 3_000_000_000, packet), ns, ch, car, model, True, True) is None
  # A transient stale report keeps the drive's lane-numbering calibration.
  assert sample()["scheme"] == [[0, False]]
  print("PASS lane calibration, four lanes, asymmetric and opposing advice, blocked side, widening, fork, driver pause, dropout, expiry")
  urban()
  sp_edges()
  link_only()
  turn_pocket()


def urban():
  # Ordinary road: no digital-track group/raw, event-driven onShowNaviLaneInfo sent once on entering the link.
  tracker = LaneShadow()
  ns = 10_000_000_000
  ch = S(chEnabled=True, lanesFresh=True, virtualLaneViewRange=65, virtualLaneWidth=3.5, leftFork=3, rightFork=3,
         leftLaneExists=True, rightLaneExists=True, virtualLaneC0=0.0, navDriverPaused=False)
  car = S(leftBlinker=False, rightBlinker=False)
  model = S(laneLineProbs=[0.1, 0.73, 0.74, 0.1], laneLines=[S(y=[y]) for y in (-5.25, -1.75, 1.75, 5.25)], roadEdges=[], roadEdgeStds=[],
            meta=S(laneChangeState="off"))
  packet = {"path": 3, "group": -1, "rec_age_ms": 30_000, "front": [0, 255, 255], "segment": 5, "link": 10, "rec_segment": 5, "rec_link": 11,
            "link_lanes": 3}

  def sample():
    nonlocal ns
    ns += 100_000_000
    return tracker.observe((ns, packet.copy()), ns, ch, car, model, True, True)

  for _ in range(10):
    r = sample()
  assert r["lanes"] == [2] and r["source"] == "tesla" and r["move"] == -1 and r["signal_qualified"], r
  packet["link_lanes"] = 2  # R20 segment 2: the adjacent link's three arrows include a turn pocket
  ch.rightLaneExists = False
  for _ in range(10):
    r = sample()
  assert (r["reason"], r["count"], r["lanes"], r["goals"], r["actions"], r["move"]) == ("link lanes only", 2, [2], [], [], 0), r
  assert r["link_match"] and not r["lanes_match"] and not r["aligned"] and not r["signal_qualified"], r
  ch.rightLaneExists = True
  for missing in (None, 0):  # without a link lane count the list may be an unopened turn pocket on the next link
    packet["link_lanes"] = missing
    assert not sample()["signal_qualified"]
  packet["link_lanes"] = 3
  ch.navDriverPaused = True  # the driver cancels at this junction
  assert sample()["cancelled"]
  ch.navDriverPaused = False
  packet.update(link=20, rec_link=21)  # a later junction with the same lane count
  for _ in range(10):
    r = sample()
  assert not r["cancelled"] and r["move"] == -1 and r["signal_qualified"], r
  packet.update(link=10, rec_link=11)
  for _ in range(10):
    r = sample()
  packet["rec_link"] = 13  # not the next link: only this link's lane count is usable, display only
  r = sample()
  assert (r["reason"], r["count"], r["goals"], r["move"], r["signal_qualified"]) == ("link lanes only", 3, [], 0, False), r
  assert not r["link_match"] and r["link_lanes"] == 3 and r["front"] == [], r
  packet["rec_link"], packet["rec_age_ms"] = 10, 61_000  # lane info older than a minute
  for _ in range(10):
    r = sample()
  assert r["lanes"] == [2] and r["move"] == 0 and not r["signal_qualified"] and not r["rec_fresh"], r
  packet["rec_active"] = True  # the phone still shows this lane info
  assert sample()["signal_qualified"]
  print("PASS ordinary road: no group/raw, approaching link, event-driven lane info, SNA forks")


def sp_edges():
  # Ordinary 4-lane road; Tesla 0x239 leaves lanes 2,3. SP road edges (real HW4 stds ~1 m) pick lane 2.
  tracker = LaneShadow()
  ns = 10_000_000_000
  ch = S(chEnabled=True, lanesFresh=True, virtualLaneViewRange=65, virtualLaneWidth=3.5, leftFork=3, rightFork=3,
         leftLaneExists=True, rightLaneExists=True, virtualLaneC0=0.0, navDriverPaused=False)
  car = S(leftBlinker=False, rightBlinker=False)
  edges = [S(y=[-5.25]), S(y=[8.75])]
  model = S(laneLineProbs=[0.4, 0.72, 0.75, 0.4], laneLines=[S(y=[y]) for y in (-5.25, -1.75, 1.75, 5.25)], roadEdges=edges,
            roadEdgeStds=[0.95, 1.05], meta=S(laneChangeState="off"))
  packet = {"path": 4, "group": -1, "rec_age_ms": 0, "front": [0, 255, 255, 255], "segment": 2, "link": 7, "rec_segment": 2, "rec_link": 7,
            "link_lanes": 4}

  def sample():
    nonlocal ns
    ns += 100_000_000
    return tracker.observe((ns, packet.copy()), ns, ch, car, model, True, True)

  for _ in range(10):
    r = sample()
  assert r["lanes"] == [2] and r["source"] == "edges" and r["move"] == -1 and r["signal_qualified"], r
  edges[0].y = [-8.75]  # one jittery frame points at lane 3
  r = sample()
  assert r["lanes"] == [2] and r["source"] == "edges", r
  edges[0].y = [-5.25]
  model.roadEdgeStds = [1.5, 1.5]  # too uncertain: back to the two Tesla candidates
  for _ in range(10):
    r = sample()
  assert r["lanes"] == [2, 3] and r["source"] == "tesla", r
  print("PASS SP road-edge fusion at real HW4 confidence, median rejects single-frame jitter")


def link_only():
  # Ordinary 5-lane road without an AMap junction lane icon: only link_lanes arrives. Display the strip, never advise.
  tracker = LaneShadow()
  ns = 10_000_000_000
  ch = S(chEnabled=True, lanesFresh=True, virtualLaneViewRange=65, virtualLaneWidth=3.5, leftFork=3, rightFork=3,
         leftLaneExists=True, rightLaneExists=True, virtualLaneC0=0.0, navDriverPaused=False)
  car = S(leftBlinker=False, rightBlinker=False)
  model = S(laneLineProbs=[0.1, 0.73, 0.74, 0.1], laneLines=[S(y=[y]) for y in (-5.25, -1.75, 1.75, 5.25)], roadEdges=[], roadEdgeStds=[],
            meta=S(laneChangeState="off"))
  packet = {"path": 3, "group": -1, "segment": 5, "link": 10, "link_lanes": 5}

  def sample(stamp_offset=0):
    nonlocal ns
    ns += 100_000_000
    return tracker.observe((ns - stamp_offset, packet.copy()), ns, ch, car, model, True, True)

  for _ in range(10):
    r = sample()
  expect = {"count": 5, "group": -1, "lanes": [2, 3, 4], "goals": [], "actions": [], "move": 0, "source": "tesla",
            "reason": "link lanes only", "aligned": False, "signal_qualified": False, "front": [], "link_lanes": 5, "link_match": False,
            "lanes_match": False, "uncertain_flags": []}
  assert all(r[k] == v for k, v in expect.items()), r
  assert sample() == r  # steady state: discrete fields only, so phonelinkd logs it once
  # A front lane list for another link (3 lanes, rec_link two links ahead) never becomes goals on this 5-lane link.
  packet.update(front=[0, 255, 255], rec_segment=5, rec_link=12, rec_age_ms=0)
  r = sample()
  assert (r["count"], r["goals"], r["front"], r["move"], r["signal_qualified"]) == (5, [], [], 0, False), r
  for flag, setup, undo in (("blinker", lambda: setattr(car, "leftBlinker", True), lambda: setattr(car, "leftBlinker", False)),
                            ("lc_state", lambda: setattr(model.meta, "laneChangeState", "preLaneChange"),
                             lambda: setattr(model.meta, "laneChangeState", "off")),
                            ("no_geom", lambda: setattr(ch, "lanesFresh", False), lambda: setattr(ch, "lanesFresh", True))):
    setup()
    r = sample()
    assert flag in r["uncertain_flags"] and r["move"] == 0 and not r["signal_qualified"], (flag, r)
    undo()
  for bad in (0, 33, True, None, "5"):
    packet["link_lanes"] = bad
    assert sample() is None, bad
  packet["link_lanes"] = 5
  assert sample()["reason"] == "link lanes only"
  assert sample(stamp_offset=2_000_000_000) is None  # stale report
  packet["path"] = 0  # no active route
  assert sample() is None
  print("PASS ordinary road link lanes only: display strip, never advise, invalid counts rejected, discrete diagnostics")


def turn_pocket():
  # Ordinary road, right turn ahead. The junction lane list (4 lanes, goal 4 = the right-turn pocket) arrives three links
  # early while the current link has 3 lanes. Ego drives the rightmost lane; the pocket opens on its right later.
  ch = S(chEnabled=True, lanesFresh=True, virtualLaneViewRange=65, virtualLaneWidth=3.5, leftFork=3, rightFork=3,
         leftLaneExists=True, rightLaneExists=False, virtualLaneC0=0.0, navDriverPaused=False)
  car = S(leftBlinker=False, rightBlinker=False)
  model = S(laneLineProbs=[0.1, 0.73, 0.74, 0.1], laneLines=[S(y=[y]) for y in (-5.25, -1.75, 1.75, 5.25)], roadEdges=[], roadEdgeStds=[],
            meta=S(laneChangeState="off"))
  state = S(maneuverType=10, distanceToManeuverM=150, routeRemainingM=2000, onRoute=True, ageMs=100)  # junction_m 1850
  nav = S(phoneLocationOk=True, routeOk=True, hasNavState=True, rerouting=False, navState=state)
  packet = {"path": 3, "group": -1, "rec_age_ms": 0, "front": [255, 255, 255, 2], "segment": 5, "link": 10, "rec_segment": 5,
            "rec_link": 13, "link_lanes": 3}
  ns = 10_000_000_000

  def run(tracker, nav, samples=10):
    nonlocal ns
    for _ in range(samples):
      ns += 100_000_000
      state.distanceToManeuverM -= 1
      state.routeRemainingM -= 1  # both shrink as ego drives: the junction_m stays
      r = tracker.observe((ns, packet.copy()), ns, ch, car, model, True, True, nav)
    return r

  r = run(LaneShadow(), None)
  assert (r["reason"], r["goals"], r["move"], r["signal_qualified"]) == ("link lanes only", [], 0, False), r  # the old rule
  tracker = LaneShadow()
  r = run(tracker, nav)
  assert r["aligned"] and (r["count"], r["goals"], r["from_right"], r["move"], r["reason"]) == (3, [4], 1, 0, "already recommended"), r
  packet["link"] = 11  # the next link: the counts and the bound lane list carry over
  r = run(tracker, nav, 3)
  assert r["aligned"] and (r["from_right"], r["move"]) == (1, 0), r
  ch.rightLaneExists = True  # the pocket opens beside ego, no crossing
  r = run(tracker, nav)
  assert (r["from_right"], r["move"], r["reason"], r["signal_qualified"]) == (2, 1, "unanimous adjacent move", True), r
  state.distanceToManeuverM, state.routeRemainingM = 300, 1850  # nav moved on to the next maneuver (junction_m 1550)
  r = run(tracker, nav, 1)
  assert (r["reason"], r["goals"], r["move"], r["signal_qualified"]) == ("link lanes only", [], 0, False), r
  # Never anchored at an edge (both 0x239 lanes present from the start): no move, whatever the goal.
  state.distanceToManeuverM, state.routeRemainingM = 150, 2000
  r = run(LaneShadow(), nav)
  assert (r["from_left"], r["from_right"], r["move"]) == (None, None, 0), r
  print("PASS maneuver-bound turn pocket: lane list three links early, link change, pocket opening counted, released past it, unanchored")


if __name__ == "__main__":
  main()
