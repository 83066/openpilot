"""Replay wire-format junction observations through the same shadow tracker used by phonelinkd."""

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
  packet["front"].append(255)
  assert sample()["move"] == 0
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
  packet["link_lanes"] = 4  # the lane list does not describe this link
  assert not sample()["signal_qualified"]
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
  packet["rec_link"] = 13  # not the next link
  assert sample() is None
  packet["rec_link"], packet["rec_age_ms"] = 10, 61_000  # lane info older than a minute
  for _ in range(10):
    r = sample()
  assert r["lanes"] == [2] and r["move"] == 0 and not r["signal_qualified"], r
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


if __name__ == "__main__":
  main()
