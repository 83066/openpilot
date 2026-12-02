import json
import math
from pathlib import Path
import threading

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.utils import atomic_write
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.system.lane_fusion_shadow import LANE_OBSERVATION_TTL_NS, LaneShadow
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import ch_side_open
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, MdnsPhone, XlinkCompanionGpsPusher, companion_peer, companion_token


def sample_loop(ch_gps: ChGpsBridge, pusher: XlinkCompanionGpsPusher) -> None:
  sm = messaging.SubMaster(['deviceState', 'carState', 'carStateSP', 'modelV2'])
  pm = messaging.PubMaster(["routeLaneAdvice"])
  tracker = LaneShadow()
  started = False
  output = Path(Paths.shm_path()) / "xlink_lane_shadow.json"
  previous = None
  written = 0
  while True:
    sm.update(100)
    if sm.updated['deviceState'] or sm.updated['carState']:
      onroad = sm.valid['deviceState'] and sm['deviceState'].started
      gear, speed = 'unknown', 0.0
      if onroad and sm.valid['carState'] and sm.alive['carState']:
        car = sm['carState']
        value = str(car.gearShifter)
        gear = value if value in ('park', 'reverse', 'neutral', 'drive') else 'unknown'
        speed = car.vEgo if math.isfinite(car.vEgo) else 0.0
      pusher.vehicle = (onroad, gear, speed)
    if sm.updated['deviceState']:
      if started and not sm['deviceState'].started:
        tracker = LaneShadow()  # a new drive; modeld stops offroad, so this cannot wait for a modelV2 frame
      started = sm['deviceState'].started
    if sm.updated['carStateSP'] and sm.valid['carStateSP']:  # an invalid carStateSP is never a fix
      ch_gps.ingest(sm['carStateSP'].teslaLaneGate, ch_gps.clock_ns())

    model_updated = sm.updated["modelV2"]
    if not model_updated and previous is None:
      continue
    now = ch_gps.clock_ns()
    report = pusher.lane_observation
    car, state = sm["carState"], sm["carStateSP"]
    g = state.teslaLaneGate
    shadow_enabled = sm["deviceState"].started and g.chEnabled and car.canValid
    checked = model_updated and sm.all_checks(["deviceState", "carState", "carStateSP", "modelV2"])
    result = None
    if checked and shadow_enabled and report:
      result = tracker.observe(report, now, g, car, sm["modelV2"],
                               ch_side_open(state, "Left") and g.blindSpotClearLeft and not (car.leftBlindspot or g.nearSideTargetLeft),
                               ch_side_open(state, "Right") and g.blindSpotClearRight and not (car.rightBlindspot or g.nearSideTargetRight))
    if model_updated:
      msg = messaging.new_message("routeLaneAdvice", valid=result is not None)
      if result is not None:
        sample, raw = report
        advice = msg.routeLaneAdvice
        advice.pathId, advice.groupId = result["path"], result["group"]
        advice.segment, advice.link = (v if type(v := raw.get(k)) is int and v >= 0 else -1 for k in ("segment", "link"))
        advice.sampleMonoTime = sample
        advice.confirmedCrossing = result["crossed"]
        advice.crossingMonoTime = result["crossing_ns"]
        # signal_qualified already excludes an uncalibrated map recommendation and an unanchored estimate.
        if result["signal_qualified"]:
          advice.direction = result["move"]
      pm.send("routeLaneAdvice", msg)
    if result is None:
      # On unchecked frames the UI may retain the last shadow under its existing timestamp expiry.
      path_id = report[1].get("path") if report else None
      report_fresh = type(path_id) is int and path_id > 0 and 0 <= now - report[0] < LANE_OBSERVATION_TTL_NS
      if previous is not None and (checked or not (shadow_enabled and report_fresh)):
        output.unlink(missing_ok=True)
        cloudlog.info("BYD lane shadow cleared")
        previous = None  # an onroad dropout keeps the drive's lane-numbering calibration
    elif result != previous or now-written >= 1_000_000_000:
      if result != previous:
        cloudlog.info("BYD lane shadow %s",result)
      with atomic_write(str(output), overwrite=True) as out:
        json.dump(dict(result,stamp_ns=now), out)
      previous,written = result,now


def main():
  ch_gps = ChGpsBridge()
  params = Params()
  pusher = XlinkCompanionGpsPusher(ch_gps, lambda: companion_peer(params), lambda: params.get("XlinkCompanionToken") or companion_token(),
                                   params.get("DongleId") or "", params=params, branch=params.get("GitBranch") or "", discover=MdnsPhone())
  threading.Thread(target=pusher.run, daemon=True).start()
  try:
    sample_loop(ch_gps, pusher)
  finally:
    pusher.stop()


if __name__ == '__main__':
  main()
