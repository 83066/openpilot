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
    leftFork=0,
    rightFork=0,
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
  packet["rec_link"] = 11
  assert sample()["move"] == 0
  packet["rec_link"] = 10
  packet["front"].append(255)
  assert sample()["move"] == 0
  packet["front"] = [0, 255, 255, 255]
  ch.leftFork = 2
  assert sample()["move"] == 0
  ch.leftFork = 0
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
  assert tracker.observe((ns - 3_000_000_000, packet), ns, ch, car, model, True, True) is None
  print("PASS lane calibration, four lanes, asymmetric and opposing advice, blocked side, widening, fork, driver pause, dropout, expiry")


if __name__ == "__main__":
  main()
