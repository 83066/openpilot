"""Read-only Tesla route diagnostics. No publishers, control configuration or CAN sends."""

import json
import math
from pathlib import Path
import re
import shutil
import time

from openpilot.common.road_limits import MapLimitReader, recent
from openpilot.system.hardware import driving_learning
from openpilot.system.hardware import road_speed_control as road

ROOT = Path("/data/road_speed_shadow")
SERVICES = ("carState", "carStateSP", "carControl", "radarState", "modelV2", "longitudinalPlan", "liveMapDataSP", "deviceMotion")
ROUTE = re.compile(r"[A-Za-z0-9_-]{1,96}")


def number(value, digits=2):
  return round(value, digits) if type(value) in (float, int) and math.isfinite(value) else None


def lateral_sample(md):
  def position(lines, idx):
    if len(lines) > idx and len(lines[idx].y):
      return number(lines[idx].y[0])
    return None

  lanes = [position(md.laneLines, i) for i in (1, 2)]
  probs = [number(md.laneLineProbs[i]) if len(md.laneLineProbs) > i else None for i in (1, 2)]
  return {
    "lanes_y": lanes,
    "lane_probs": probs,
    "edges_y": [position(md.roadEdges, i) for i in (0, 1)],
    "edge_std": [number(v) for v in md.roadEdgeStds][:2],
    "lc_state": str(md.meta.laneChangeState),
    "lc_dir": str(md.meta.laneChangeDirection),
  }


class Review:
  def __init__(self, gps):
    self.gps = gps
    self.reader = MapLimitReader()
    self.can = road.TeslaCAN()
    self.last = self.last_tick = 0
    self.interrupted = False
    self.event = self.previous = None

    self.access = self.road_class = None
    self.access_ns = 0
    self.pedal_ns = self.light_ns = 0
    self.pedal = self.signal = None

  def observe(self, packet):
    self.can.observe(packet)
    for frame in packet.can:
      if frame.address == 0x118 and frame.src == 0 and packet.logMonoTime > self.pedal_ns:
        self.pedal_ns = packet.logMonoTime
        self.pedal = frame.dat[4] if packet.valid and len(frame.dat) == 8 and frame.dat[4] <= 250 else None
      if frame.address == 0x25D and frame.src == 2 and packet.logMonoTime > self.light_ns:
        self.light_ns = packet.logMonoTime
        self.signal = None
        if packet.valid and len(frame.dat) == 6:
          self.signal = {"color": frame.dat[3] & 7, "line_raw": frame.dat[2]}
      if frame.address == 0x238 and frame.src == 1 and packet.logMonoTime > self.access_ns:
        self.access_ns = packet.logMonoTime
        self.access = self.road_class = None
        if packet.valid and len(frame.dat) == 8:
          self.access = (frame.dat[4] >> 5) & 1
          self.road_class = (frame.dat[0] >> 3) & 7

  def sample(self, sm, now):
    def fresh(key):
      return sm.valid[key] and recent(now, sm.logMonoTime[key], 0.25)

    cs = sm["carState"]
    stamp = sm.logMonoTime["carState"]
    if not fresh("carState") or stamp <= self.last:
      return None
    if not cs.canValid or str(cs.gearShifter) != "drive":
      self.interrupted = True
      return None
    v = 0.0 if -0.1 <= cs.vEgo < 0 and abs(cs.vEgoRaw) < 0.05 else cs.vEgo
    if not 0 <= v < 100 or not math.isfinite(cs.aEgo):
      self.interrupted = True
      return None
    gap = (stamp - self.last) * 1e-6 if self.last else None
    interrupted, self.interrupted = self.interrupted, False
    if interrupted or (gap is not None and gap > 500):
      self.reader = MapLimitReader()
      self.previous = self.event = None
    self.last = stamp
    gps, data = sm[self.gps], sm["liveMapDataSP"]
    view = self.reader.read(sm, self.gps, v, now)
    current = road.limit(view.current * 3.6)
    ahead = road.limit(view.ahead * 3.6)
    sign = self.can.value(now)
    fused = road.limit(sm["carStateSP"].speedLimit * 3.6) if fresh("carStateSP") else None
    conflict = bool(sign and current and sign != current)
    preview = bool(ahead and current and ahead < current)
    needed = road.approach_distance(v, ahead) if preview else None
    # Compare a hypothetical map-based approach against the measured trajectory.
    # Neither an engagement nor a simulated driver cruise setting is required.
    key = (current, ahead) if preview else None
    if key != self.previous:
      self.event = stamp if preview else None
      self.previous = key
    if not preview:
      state = "no_drop"
    elif conflict:
      state = "conflict"
    elif not view.confirmed:
      state = "waiting"
    elif v * 3.6 <= ahead:
      state = "below"
    elif view.distance > needed:
      state = "far"
    else:
      state = "slow"
    tick = None
    if self.can.tick_ns > self.last_tick:
      self.last_tick = self.can.tick_ns
      if recent(now, self.last_tick, 0.5):
        tick = self.can.direction

    cc, plan, model = sm["carControl"], sm["longitudinalPlan"], sm["modelV2"].action
    mode = "unknown"
    if fresh("carControl"):
      mode = "op" if cc.longActive else "cruise" if cs.cruiseState.enabled else "manual"
    radar = sm["radarState"]
    errors = radar.radarErrors
    radar_ok = fresh("radarState") and not (errors.canError or errors.radarFault or errors.wrongConfig or errors.radarUnavailableTemporary)
    leads = (
      [
        {
          "m": number(l.dRel),
          "rel_ms": number(l.vRel),
          "v_ms": number(l.vLead),
          "a": number(l.aLeadK),
          "y": number(l.yRel),
          "id": l.radarTrackId,
          "prob": number(l.modelProb),
          "radar": l.radar,
        }
        if l.present
        else None
        for l in (radar.leadOne, radar.leadTwo)
      ]
      if radar_ok
      else None
    )
    motion = sm["deviceMotion"]
    gyro = motion.angularVelocityDevice
    pedal = self.pedal if recent(now, self.pedal_ns, 0.2) else None
    gps_ok = sm.valid[self.gps] and recent(now, sm.logMonoTime[self.gps], 2.0)
    gps_state = "stale" if not gps_ok else "no_fix" if not gps.hasFix else "fix"
    if gps_state == "fix" and not 0 <= time.time_ns() / 1e6 - gps.unixTimestampMillis <= 3000:
      gps_state = "bad_time"
    map_ok = sm.valid["liveMapDataSP"] and recent(now, sm.logMonoTime["liveMapDataSP"], 2.0)
    live = road.status(now)
    access, road_class, origin = None, None, None
    if self.access is not None and recent(now, self.access_ns, 1.0):
      access, road_class, origin = self.access, self.road_class, "vehicle"
    return {
      "version": 2,
      "interrupted": interrupted,
      "raw_speed_ms": number(cs.vEgo, 5),
      "gps_state": gps_state,
      "satellites": getattr(gps, "satelliteCount", None) if gps_ok else None,
      "map_valid": map_ok,
      "pedal_raw": pedal,
      "pedal_pct": round(pedal * 0.4, 1) if pedal is not None else None,
      "pedal_ns": self.pedal_ns,
      "signal": self.signal if recent(now, self.light_ns, 1.1) else None,
      "signal_ns": self.light_ns,
      "stopped": cs.standstill,
      "hold": None,
      "yaw": number(gyro.z, 5) if fresh("deviceMotion") and motion.sensorsOK and gyro.valid else None,
      "steer_rate": number(cs.steeringRateDeg),
      "steer_torque": number(cs.steeringTorque),
      "hands": cs.steeringPressed,
      "blind_l": cs.leftBlindspot,
      "blind_r": cs.rightBlindspot,
      "lat_active": cc.latActive if fresh("carControl") else None,
      "op_enabled": cc.enabled if fresh("carControl") else None,
      "op_angle": number(cc.actuators.steeringAngleDeg) if fresh("carControl") and cc.latActive else None,
      "op_accel": number(cc.actuators.accel, 3) if mode == "op" else None,
      "lateral": lateral_sample(sm["modelV2"]) if fresh("modelV2") else None,
      "ns": stamp,
      "read_ns": now,
      "gap_ms": number(gap),
      "mode": mode,
      "access": access,
      "road_class": road_class,
      "road_source": origin,
      "access_ns": self.access_ns if origin == "vehicle" else None,
      "stamps": {k: sm.logMonoTime[k] for k in (*SERVICES, self.gps)},
      "kph": number(v * 3.6),
      "accel": number(cs.aEgo, 3),
      "gas": cs.gasPressed,
      "brake": cs.brakePressed,
      "regen": None,
      "steer": number(cs.steeringAngleDeg),
      "blinker": "left" if cs.leftBlinker else "right" if cs.rightBlinker else None,
      "cruise": number(cs.vCruise) if 0 < cs.vCruise <= 200 else None,
      "stock": self.can.stock_setting if recent(now, self.can.units_ns, 0.25) else None,
      "wheel": tick,
      "wheel_ns": self.last_tick if tick else None,
      "sign": sign,
      "sign_ns": self.can.limit_ns,
      "fused": fused,
      "leads": leads,
      "model_a": number(model.desiredAcceleration) if fresh("modelV2") else None,
      "model_stop": model.shouldStop if fresh("modelV2") else None,
      "plan_a": number(plan.aTarget) if fresh("longitudinalPlan") else None,
      "plan_source": str(plan.longitudinalPlanSource) if fresh("longitudinalPlan") else None,
      "sync": live.get("sync_state"),
      "feedback": live.get("feedback_status"),
      "gps": self.gps,
      "accuracy": number(gps.horizontalAccuracy) if gps_state == "fix" and 0 < gps.horizontalAccuracy < 100000 else None,
      "course": number(gps.bearingDeg) if gps_state == "fix" else None,
      "course_error": number(gps.bearingAccuracyDeg) if gps_state == "fix" else None,
      "fix_age_ms": number(time.time_ns() / 1e6 - gps.unixTimestampMillis) if gps_state == "fix" else None,
      "bearing": number(data.previewBearingDeg) if map_ok and getattr(data, "previewBearingValid", False) else None,
      "raw_ahead": road.limit(data.speedLimitAhead * 3.6) if map_ok and data.speedLimitAheadValid else None,
      "raw_m": number(data.speedLimitAheadDistance) if map_ok and data.speedLimitAheadValid else None,
      "map_status": view.status,
      "mapped": current,
      "ahead": ahead,
      "confirmed": view.confirmed,
      "remaining_m": number(view.distance) if ahead else None,
      "event": self.event,
      "shadow": state,
      "conflict": conflict,
      "needed_m": number(needed),
      "margin_m": number(view.distance - needed) if preview else None,
    }


def segment(root, route, now):
  if not ROUTE.fullmatch(route):
    raise ValueError("invalid route")
  root.mkdir(mode=0o700, parents=True, exist_ok=True)
  if shutil.disk_usage(root).free < 2 * 1024**3:
    raise OSError("low space")
  for path in sorted(root.glob("review-*.jsonl"), key=lambda p: p.stat().st_mtime_ns)[:-239]:
    path.unlink()
  return (root / f"review-{route}-{now}.jsonl").open("x", encoding="utf-8")


def run(params, messaging, gps):
  sm = messaging.SubMaster([*SERVICES, gps])
  can = messaging.sub_sock("can")
  out = route = None
  learning = driving_learning.Session()

  def snapshot():
    if count and route:
      road.write(road.SHADOW_STATUS.with_name("speed_last.json"), {"route": route, "count": count, "last": last_row})

  rotate = check = count = last_row = 0
  try:
    while True:
      start = time.monotonic_ns()
      if not road.shadow_enabled() or params.get_bool("DisableLogging"):
        return
      key = params.get("CurrentRoute")
      key = key.decode() if isinstance(key, bytes) else key
      if key != route:
        learning.update()
        if out:
          out.close()
          snapshot()
          out = None
        route, review, count, last_row, check = key, Review(gps), 0, 0, 0
      if start >= check:
        if out:
          out.flush()
          snapshot()
        road.write(road.SHADOW_STATUS, {"ns": start, "count": count, "last": last_row, "state": "running" if route else "route", "learning_error": learning.error})
        check = start + 1_000_000_000
      sm.update(0)
      if route:
        for _ in range(40):
          packet = messaging.recv_one_or_none(can)
          if packet is None:
            break
          review.observe(packet)
        row = review.sample(sm, time.monotonic_ns())
        if row:
          if out is None or start >= rotate:
            if out:
              out.close()
            out = segment(ROOT, route, start)
            rotate = start + 60_000_000_000
          out.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
          learning.update(route, row)
          count += 1
          last_row = row["ns"]
      time.sleep(max(0.005, 0.1 - (time.monotonic_ns() - start) * 1e-9))
  finally:
    learning.update()
    if out:
      out.close()
      snapshot()


def main():
  from openpilot.cereal import messaging
  from openpilot.common.gps import get_gps_location_service
  from openpilot.common.params import Params

  params = Params()
  while road.shadow_enabled() and not params.get_bool("DisableLogging"):
    try:
      run(params, messaging, get_gps_location_service(params))
    except Exception:
      from openpilot.common.swaglog import cloudlog

      cloudlog.exception("Road shadow paused")
      try:
        road.write(road.SHADOW_STATUS, {"ns": time.monotonic_ns(), "state": "error"})
      except OSError:
        pass
      time.sleep(5)


if __name__ == "__main__":
  main()
