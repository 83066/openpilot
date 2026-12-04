import json
import math
from pathlib import Path
import threading

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.utils import atomic_write
from openpilot.common.hardware.hw import Paths
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.system.lane_fusion_shadow import LANE_OBSERVATION_TTL_NS, LaneShadow
from openpilot.sunnypilot.selfdrive.car.tesla.ch_can_bled import ReceiveClock, ble_message
from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import CH_ADDRESSES
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action, published_allows
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, MdnsPhone, XlinkCompanionGpsPusher, companion_peer, companion_token


def should_relay_ch_ble(params) -> bool:
  """Own `bleTurnIntent` from phone companion only when C3 has no local BLE peer configured (dual-BLE direct default)."""
  return not bool(params.get("TeslaChBleDevice", return_default=True))


class ChCompanionRelay:
  """Publishes phone-relayed ESP32 CH CAN frames onto `bleTurnIntent` so `card` reuses the stock 0x249 turn-signal path."""

  def __init__(self, publish, clock_ns=boottime_ns):
    self._publish = publish
    self._clock_ns = clock_ns
    self._clock = ReceiveClock()

  def handle(self, frames: list[dict] | None, source: str) -> None:
    if frames is None:
      self._clock.reset()
      self._publish(ble_message(source, None, 0))
      return
    for frame in frames:
      if frame.get("flags", 0) != 0 or frame.get("id") not in CH_ADDRESSES:
        continue
      try:
        received_ns = self._clock.stamp(frame.get("source_ms"), self._clock_ns())
      except ValueError:
        self._clock.reset()
        self._publish(ble_message(source, None, 0))
        continue
      self._publish(ble_message(source, frame, received_ns))


def lane_raw_key(raw: dict) -> dict:
  """The companion lane report without its request id and ages: a steady report logs once."""
  return {k: v for k, v in raw.items() if k != "req" and not k.endswith("_age_ms")}


def sample_loop(ch_gps: ChGpsBridge, pusher: XlinkCompanionGpsPusher) -> None:
  sm = messaging.SubMaster(['deviceState', 'carState', 'carStateSP', 'modelV2', 'navStateSP'])
  pm = messaging.PubMaster(["routeLaneAdvice"])
  tracker = LaneShadow()
  started = False
  output = Path(Paths.shm_path()) / "xlink_lane_shadow.json"
  previous = None
  written = 0
  raw_key = None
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
    if report and isinstance(report[1], dict) and (key := lane_raw_key(report[1])) != raw_key:
      cloudlog.info("BYD lane raw %s", report[1])  # replayable input of the shadow, once per change
      raw_key = key
    car, state = sm["carState"], sm["carStateSP"]
    g = state.teslaLaneGate
    shadow_enabled = sm["deviceState"].started and g.chEnabled and car.canValid
    checked = model_updated and sm.all_checks(["deviceState", "carState", "carStateSP", "modelV2"])
    result = None
    if checked and shadow_enabled and report:
      nav = sm["navStateSP"] if sm.valid.get("navStateSP") and sm.alive.get("navStateSP") else None
      result = tracker.observe(report, now, g, car, sm["modelV2"],
                               published_allows(Action.ROUTE_ADVICE, state, "Left", car.leftBlindspot),
                               published_allows(Action.ROUTE_ADVICE, state, "Right", car.rightBlindspot), nav)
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
  ch_relay = None
  if should_relay_ch_ble(params):
    ble_pm = messaging.PubMaster(["bleTurnIntent"])
    ch_relay = ChCompanionRelay(lambda msg: ble_pm.send("bleTurnIntent", msg))
  pusher = XlinkCompanionGpsPusher(ch_gps, lambda: companion_peer(params), lambda: params.get("XlinkCompanionToken") or companion_token(),
                                   params.get("DongleId") or "", params=params, branch=params.get("GitBranch") or "", discover=MdnsPhone(),
                                   on_ch_can=ch_relay.handle if ch_relay is not None else None)
  threading.Thread(target=pusher.run, daemon=True).start()
  try:
    sample_loop(ch_gps, pusher)
  finally:
    pusher.stop()
    if ch_relay is not None:
      ch_relay.handle(None, "shutdown")


if __name__ == '__main__':
  main()
