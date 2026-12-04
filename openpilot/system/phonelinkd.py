import json
import math
from pathlib import Path
import platform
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


NAV_EXPIRE_MS = 2500  # a phone nav_state received this long ago, or this old by its own ageMs, is cleared
NAV_PERIOD_NS = 50_000_000  # navStateSP at 20 Hz, with or without modelV2
NAV_DROP_LOG_NS = 10_000_000_000
U16_SATURATED, U16_INVALID = 0xFFFE, 0xFFFF
CURVE_SPACING_M = 10  # the only spacing map_controller.read_targets accepts


def mem_params():
  return Params("/dev/shm/params") if platform.system() != "Darwin" else Params()


def aged_ms(base_ms: int, received_ns: int, now_ns: int) -> int:
  """The phone's age plus the time since receipt; unknown stays unknown, the rest saturates."""
  return base_ms if base_ms == U16_INVALID else min(base_ms + (now_ns - received_ns) // 1_000_000, U16_SATURATED)


def live_nav_state(stored, now_ns: int):
  """The pusher's (received_ns, nav_state) while fresh: received at most NAV_EXPIRE_MS ago and its navState no older."""
  if stored is None:
    return None
  received_ns, nav = stored
  if not 0 <= now_ns - received_ns <= NAV_EXPIRE_MS * 1_000_000:
    return None
  state = nav["navState"]
  return None if state is not None and aged_ms(state["ageMs"], received_ns, now_ns) > NAV_EXPIRE_MS else stored


def nav_state_message(live, now_ns: int):
  """navStateSP for the live phone nav_state with honest ages; invalid with every flag cleared when there is none."""
  msg = messaging.new_message("navStateSP", valid=live is not None)
  if live is None:
    return msg
  received_ns, nav = live
  ns = msg.navStateSP
  ns.frameIndex, ns.timestampEofNs = nav["seq"] & 0xFFFFFFFF, received_ns
  for key in ("phoneLocationOk", "routeOk", "navOk", "rerouting"):
    setattr(ns, key, nav[key])
  for block, flag in (("navState", "hasNavState"), ("roadAttributes", "hasRoadAttributes"), ("curveAhead", "hasCurveAhead")):
    if nav[block] is not None:
      setattr(ns, flag, True)
      fields = getattr(ns, block)
      for key, value in nav[block].items():
        setattr(fields, key, aged_ms(value, received_ns, now_ns) if key == "ageMs" else value)
  if nav["curveAhead"] is not None:
    ns.curveAhead.pointCount = len(nav["curveAhead"]["curvaturesPerM"])
  return msg


def map_targets(live, now_ns: int) -> str:
  """The NavMapTargetVelocities envelope map_controller.read_targets accepts (bigmodeld MapTargetWriter's rules), or "[]"."""
  if live is None:
    return "[]"
  received_ns, nav = live
  state, curve = nav["navState"], nav["curveAhead"]
  if (state is None or curve is None or not nav["phoneLocationOk"] or nav["rerouting"] or
      (curve["alongRoute"] and not nav["routeOk"]) or U16_INVALID in (state["ageMs"], curve["ageMs"])):
    return "[]"
  ks, offset = curve["curvaturesPerM"], curve["firstOffsetM"]
  if (curve["spacingM"] != CURVE_SPACING_M or not ks or not all(math.isfinite(k) and abs(k) <= 0.32767 for k in ks) or
      not math.isfinite(offset) or abs(offset) > 1200 or offset + (len(ks) - 1) * CURVE_SPACING_M < 0):
    return "[]"
  sample_ns = received_ns - curve["ageMs"] * 1_000_000
  valid_until_ns = min(sample_ns, received_ns - state["ageMs"] * 1_000_000) + 2_000_000_000
  if not 0 < sample_ns <= now_ns <= valid_until_ns:
    return "[]"
  return json.dumps({"sample_time_ns": sample_ns, "valid_until_ns": valid_until_ns, "spacing_m": CURVE_SPACING_M,
                     "first_offset_m": offset, "curvatures": ks}, separators=(",", ":"))


class NavStateLink:
  """phonelinkd is the only owner of navStateSP and NavMapTargetVelocities: both come from the phone's nav_state on
  ws://phone:7071/v1. Published at 20 Hz so consumers see ages grow and a revoke / disconnect / expiry clear at once."""

  def __init__(self, pm, params):
    self.pm = pm
    self.params = params  # mem Params, as map_controller reads them
    self.next_ns = 0
    self.targets = None  # last NavMapTargetVelocities written
    self.nav = None  # the last published navStateSP, for the lane shadow
    self.ok_path = None  # AMap path of the lane observations while navStateSP had a route
    self.drop_log_ns = None

  def tick(self, stored, report, now_ns: int) -> None:
    if now_ns < self.next_ns:
      return
    # Keep the 20 Hz cadence; after a stall restart it rather than burst.
    self.next_ns = self.next_ns + NAV_PERIOD_NS if now_ns - self.next_ns < NAV_PERIOD_NS else now_ns + NAV_PERIOD_NS
    live = live_nav_state(stored, now_ns)
    msg = nav_state_message(live, now_ns)
    self.pm.send("navStateSP", msg)
    self.nav = msg.navStateSP
    targets = map_targets(live, now_ns)
    if targets != self.targets:
      self.targets = targets  # a failed write is not retried at 20 Hz: the next sample rewrites, valid_until expires it
      try:
        self.params.put("NavMapTargetVelocities", targets)
      except Exception:
        cloudlog.exception("phonelinkd: NavMapTargetVelocities write failed")
    path = report[1].get("path") if report and isinstance(report[1], dict) else None
    lane_fresh = type(path) is int and path > 0 and 0 <= now_ns - report[0] < LANE_OBSERVATION_TTL_NS
    if msg.valid and self.nav.routeOk and self.nav.hasNavState:
      self.ok_path = path if lane_fresh else self.ok_path
    elif lane_fresh and path == self.ok_path and (self.drop_log_ns is None or now_ns - self.drop_log_ns >= NAV_DROP_LOG_NS):
      cloudlog.warning("phonelinkd: navStateSP lost its route while AMap lane observations continue on path %s (phone nav %s)",
                       path, "absent, revoked or expired" if live is None else "without route")
      self.drop_log_ns = now_ns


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
  sm = messaging.SubMaster(['deviceState', 'carState', 'carStateSP', 'modelV2'])
  pm = messaging.PubMaster(["routeLaneAdvice", "navStateSP"])
  nav_link = NavStateLink(pm, mem_params())
  tracker = LaneShadow()
  started = False
  output = Path(Paths.shm_path()) / "xlink_lane_shadow.json"
  previous = None
  written = 0
  raw_key = None
  while True:
    sm.update(50)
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
    nav_link.tick(getattr(pusher, "nav_state", None), getattr(pusher, "lane_observation", None), ch_gps.clock_ns())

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
      result = tracker.observe(report, now, g, car, sm["modelV2"],
                               published_allows(Action.ROUTE_ADVICE, state, "Left", car.leftBlindspot),
                               published_allows(Action.ROUTE_ADVICE, state, "Right", car.rightBlindspot), nav_link.nav)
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
