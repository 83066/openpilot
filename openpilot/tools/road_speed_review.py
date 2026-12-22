"""Offline only. Run python3 openpilot/tools/road_speed_review.py DIRECTORY [--route ID]."""

import argparse
from collections import Counter, defaultdict, deque
import json
from pathlib import Path
import re

NAME = re.compile(r"review-([A-Za-z0-9_-]+)-(\d+)\.jsonl")


def distribution(values):
  if not values:
    return {"n": 0}
  ordered = sorted(values)
  return {"n": len(values), **{f"p{p}": round(ordered[round((len(values) - 1) * p / 100)], 3) for p in (10, 50, 90)}}


class Habits:
  """Keep separate populations for each axis, road type and speed range."""

  def __init__(self):
    self.samples = defaultdict(lambda: defaultdict(list))
    self.events = []
    self.profiles = defaultdict(list)
    self.coast = defaultdict(list)
    self.window = []
    self.window_key = self.coasting = self.pull_kind = None
    self.vision_frames = 0
    self.gps = Counter()
    self.previous = self.stop = self.pull = self.lift = None
    self.waiting = False

  def feed(self, r, road):
    t, v, mode = r["ns"], r["kph"] / 3.6, r["mode"]
    prev = self.previous
    self.previous = r
    dt = (t - prev["ns"]) * 1e-9 if prev else 0.0
    # A legacy recording can drop negative filter noise while stationary.
    # Bridge only the stop timer, never a target track, brake delay or jerk.
    if r.get("interrupted") or not 0.05 <= dt <= 0.25 or (prev and prev["mode"] != mode):
      if not (
        prev
        and prev["mode"] == mode
        and not r.get("interrupted")
        and 0.25 < dt <= 0.8
        and ((prev.get("stopped") and r.get("stopped")) or ("interrupted" not in prev and "interrupted" not in r and max(prev["kph"], r["kph"]) < 0.1))
        and v < 0.25
        and prev["kph"] < 0.9
      ):
        self.stop = None
        self.waiting = False
      prev = self.pull = self.lift = self.coasting = None
      self.window.clear()
      self.vision_frames = 0
    self.gps[r.get("gps_state", "not_recorded")] += 1
    band = "0-30" if r["kph"] < 30 else "30-80" if r["kph"] < 80 else "80+"
    long = self.samples[f"{road}/{band}/long/{mode}"]
    lat_mode = {True: "op", False: "manual"}.get(r.get("lat_active"), "unknown")
    lat = self.samples[f"{road}/{band}/lat/{lat_mode}"]

    def event(name, **data):
      self.events.append({"ns": t, "kind": name, "road": road, "mode": mode, "lat": lat_mode, "kph": r["kph"], **data})

    lead = r["leads"][0] if r["leads"] else None
    old = prev["leads"][0] if prev and prev["leads"] else None
    same = bool(
      lead
      and old
      and lead.get("id", -1) >= 0
      and lead["id"] == old["id"]
      and lead["m"] is not None
      and old["m"] is not None
      and abs(lead["m"] - old["m"]) < 4.0
    )
    vision_pair = bool(
      lead
      and old
      and lead.get("id") == old.get("id") == -1
      and all((x.get("prob") or 0) >= 0.8 and x.get("m") is not None and x.get("y") is not None for x in (lead, old))
      and not r["blinker"]
      and not prev["blinker"]
      and all(x.get("rel_ms") is not None and x["m"] > 0 for x in (old, lead))
      and abs(lead["m"] - old["m"] - old["rel_ms"] * dt) < 0.8
      and abs(lead["rel_ms"] - old["rel_ms"]) < 1.5
      and abs(lead["y"] - old["y"]) < 0.5
    )
    if not vision_pair:
      self.vision_frames = 0
    elif r.get("stamps", {}).get("radarState", t) > prev.get("stamps", {}).get("radarState", prev["ns"]):
      self.vision_frames += 1
    vision = self.vision_frames >= 4
    gap_key = None
    if v > 0.5:
      if r["accel"] > 0.1:
        long["accel_ms2"].append(r["accel"])
      elif r["accel"] < -0.1:
        long["decel_ms2"].append(r["accel"])
      if r.get("pedal_pct") is not None and r["pedal_pct"] > 0:
        long["pedal_pct"].append(r["pedal_pct"])
      if prev and prev["mode"] == mode:
        long["abs_jerk_ms3"].append(abs(r["accel"] - prev["accel"]) / dt)
      if (
        (same or vision)
        and not r["brake"]
        and v >= 5.0
        and lead["rel_ms"] is not None
        and abs(lead["rel_ms"]) <= 1.0
        and not r["blinker"]
        and 0.3 <= lead["m"] / v <= 4.0
        and abs(r["accel"]) < 0.5
      ):
        long["steady_gap_s" if same else "vision_gap_s"].append(lead["m"] / v)
        if mode == "manual" and road != "unknown" and r.get("lat_active") is False:
          gap_key = (road, band, "tracked" if same else "vision", lead["id"])
    if gap_key != self.window_key or not gap_key:
      self.window.clear()
    self.window_key = gap_key
    if gap_key:
      self.window.append((t, lead["m"] / v))
      if t - self.window[0][0] >= 1_000_000_000:
        key = "/".join(gap_key[:3])
        self.profiles[key].append(distribution([gap for _, gap in self.window])["p50"])
        self.window.clear()

    # A complete pedal release is observable. Regenerative torque is not.
    pedal = r.get("pedal_pct")
    if mode != "manual" or pedal is None or pedal > 0 or r["brake"] or r["gas"] or v < 0.5:
      self.coasting = None
    elif prev and (prev.get("pedal_pct") or 0) > 0 and prev["gas"] and v >= 2 and not prev["brake"]:
      self.coasting = (t, v, f"{road}/{band}")
    if self.coasting:
      start, speed, key = self.coasting
      elapsed = (t - start) * 1e-9
      if elapsed >= 1:
        self.coast[key].append((v - speed) / elapsed)
        self.coasting = None
    if prev and prev["mode"] == mode:
      if prev["gas"] and not r["gas"] and v >= 2.0:
        self.lift = t
        event("lift", lead_m=lead["m"] if lead else None)
      if r["gas"]:
        self.lift = None
      if r["brake"] and not prev["brake"]:
        delay = (t - self.lift) / 1e9 if self.lift and t - self.lift <= 10e9 else None
        event("brake", lift_to_brake_s=delay, lead_m=lead["m"] if lead else None)
        self.lift = None
    if v < 0.25:
      if self.stop is None:
        self.stop = t
      if not self.waiting and t - self.stop >= 500_000_000:
        self.waiting = True
        event("stop", lead_m=lead["m"] if lead else None, signal=r.get("signal"))
        if (same or vision) and 0 < lead["m"] < 15 and lead.get("v_ms") is not None and abs(lead["v_ms"]) < 0.5:
          long["stop_gap_m" if same else "vision_stop_gap_m"].append(lead["m"])
    if self.waiting:
      if not (same or vision) or lead.get("v_ms") is None or old.get("v_ms") is None:
        self.pull = None
      else:
        if lead["v_ms"] < 0.4:
          self.pull = None
        elif old["v_ms"] < 0.5 <= lead["v_ms"] and lead["m"] < 20 and v < 0.5:
          self.pull = t
          self.pull_kind = "tracked" if same else "vision"
          self.pull_m = lead["m"]
      if v >= 0.5:
        delay = (t - self.pull) / 1e9 if self.pull else None
        if delay is not None and (delay > 10 or (self.pull_kind == "vision" and (delay < 0.2 or lead["m"] - self.pull_m < 0.2))):
          delay = None
        event(
          "start", lead_source=self.pull_kind if delay is not None else None, stopped_s=(t - self.stop) / 1e9, lead_start_delay_s=delay, signal=r.get("signal")
        )
        self.waiting = False
        self.stop = self.pull = None
    elif v >= 0.25:
      self.stop = None
    if prev:
      if r.get("hands") and not prev.get("hands") and prev.get("lat_active"):
        event("steering_input", torque=r.get("steer_torque"))
      if r["blinker"] and prev["blinker"] != r["blinker"]:
        event("indicator", side=r["blinker"], blind=r.get("blind_l" if r["blinker"] == "left" else "blind_r"))
      if prev.get("op_enabled") and r.get("op_enabled") is False:
        event("op_exit", brake=r["brake"], hands=r.get("hands"))
      if r.get("lateral") and prev.get("lateral") and r["lateral"]["lc_state"] != prev["lateral"]["lc_state"]:
        event("lane_change_state", state=r["lateral"]["lc_state"], direction=r["lateral"]["lc_dir"])
    if v >= 3 and r.get("yaw") is not None and not r["blinker"]:
      ay = abs(v * r["yaw"])
      if ay > 0.5:
        lat["curve_abs_ay_ms2"].append(ay)
      geom = r.get("lateral")
      if geom and ay < 0.5 and all(p is not None and p >= 0.8 for p in geom["lane_probs"]):
        left, right = geom["lanes_y"]
        if left is not None and right is not None and left < 0 < right and 2.5 <= right - left <= 4.5:
          lat["lane_midpoint_y_m"].append((left + right) / 2.0)

  def report(self):
    return {k: {name: distribution(values) for name, values in group.items()} for k, group in self.samples.items() if group}


def summarize(rows):
  habits = Habits()
  modes, bands, quality, decisions = Counter(), Counter(), Counter(), Counter()
  events = []
  roads = Counter()
  last = start = current = None
  count = duplicates = gaps = conflicts = wheels = 0
  history = deque()
  for row in rows:
    t = row["ns"]
    if last is not None and t <= last:
      duplicates += 1
      continue
    if last is not None and t - last > 500_000_000:
      gaps += 1
      history.clear()
      current = None
    if start is None:
      start = t
    last = t
    count += 1
    modes[row["mode"]] += 1
    access = None if row.get("road_source") == "p4" else row.get("access")
    kind = {1: "controlled_access", 0: "ordinary"}.get(access, "unknown")
    roads[kind] += 1
    if row.get("version") == 2:
      habits.feed(row, kind)
    bands["80+" if row["kph"] >= 80 else "0-80"] += 1
    quality[row["map_status"]] += 1
    decisions[row["shadow"]] += 1
    conflicts += int(row["conflict"])
    wheels += int(row["wheel"] is not None)
    history.append(row)
    while history and t - history[0]["ns"] > 500_000_000:
      history.popleft()
    if not row["event"]:
      current = None
      continue
    if current is None or current["ns"] != row["event"]:
      current = {
        "ns": row["event"],
        "offset_s": round((t - start) / 1e9, 2),
        "kph": row["kph"],
        "limit": row["ahead"],
        "first_m": row["remaining_m"],
        "margin_m": row["margin_m"],
        "mode": row["mode"],
        "road": kind,
        "road_source": row.get("road_source") if access is not None else None,
        "lift_s": None,
        "source_conflict": False,
        "confirmed": False,
        "shadow_s": None,
        "decel_s": None,
        "delta_s": None,
        "brake_s": None,
        "lead": False,
        "radar_missing": False,
        "nearest_m": None,
        "near_kph": None,
      }
      events.append(current)
    elapsed = round((t - current["ns"]) / 1e9, 2)
    current["confirmed"] |= row["confirmed"]
    current["source_conflict"] |= row["conflict"]
    if current["lift_s"] is None and len(history) > 1 and history[-2]["gas"] and not row["gas"]:
      current["lift_s"] = elapsed
    if current["mode"] != row["mode"]:
      current["mode"] = "mixed"
    current["radar_missing"] |= row["leads"] is None
    current["lead"] |= bool(row["leads"] and any(row["leads"]))
    if row["shadow"] == "slow" and current["shadow_s"] is None:
      current["shadow_s"] = elapsed
    if row["brake"] and current["brake_s"] is None:
      current["brake_s"] = elapsed
    # Treat deceleration already underway at first sight as left-censored.
    if current["decel_s"] is None and t - history[0]["ns"] >= 400_000_000 and len(history) >= 4 and all(h["accel"] <= -0.4 for h in history):
      current["decel_s"] = round((history[0]["ns"] - current["ns"]) / 1e9, 2)
      current["already_slowing"] = current["decel_s"] <= 0
    if current["nearest_m"] is None or row["remaining_m"] < current["nearest_m"]:
      current["nearest_m"] = row["remaining_m"]
      current["near_kph"] = row["kph"] if row["remaining_m"] <= 10 else None
    if current["mode"] == "manual" and current["decel_s"] is not None and current["decel_s"] > 0 and current["shadow_s"] is not None:
      current["delta_s"] = round(current["decel_s"] - current["shadow_s"], 2)
    else:
      current["delta_s"] = None

  for event in events:
    event["comparable"] = event["delta_s"] is not None and not (event["lead"] or event["radar_missing"] or event["source_conflict"])
  return {
    "driving": habits.report(),
    "following_profile": {k: distribution(v) for k, v in habits.profiles.items()},
    "coasting": {k: distribution(v) for k, v in habits.coast.items()},
    "gps_states": habits.gps,
    "driving_events": habits.events,
    "road_samples": roads,
    "samples": count,
    "span_s": round((last - start) / 1e9, 2) if count else 0.0,
    "gaps_over_500ms": gaps,
    "duplicates": duplicates,
    "control_modes": modes,
    "speed_bands_kph": bands,
    "map_status": quality,
    "shadow": decisions,
    "source_conflicts": conflicts,
    "wheel_events": wheels,
    "events": events,
  }


def review(root, route=None):
  files = {}
  for path in root.glob("review-*.jsonl"):
    match = NAME.fullmatch(path.name)
    if match and (route is None or route == match[1]):
      files.setdefault(match[1], []).append((int(match[2]), path))

  def stream(parts, errors):
    for _, file in sorted(parts):
      with file.open("rb") as f:
        for line in f:
          try:
            item = json.loads(line)
            if not isinstance(item, dict) or item.get("version") not in (1, 2) or type(item.get("ns")) is not int:
              raise ValueError
            yield item
          except ValueError:
            errors["bad_lines"] += 1

  for identifier, parts in sorted(files.items()):
    errors = Counter()
    yield dict(route=identifier, segments=len(parts), **summarize(stream(parts, errors)), **errors)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("directory", type=Path)
  parser.add_argument("--route")
  args = parser.parse_args()
  reports = list(review(args.directory, args.route))
  if not reports:
    parser.error("No matching shadow segments")
  print(json.dumps(reports, ensure_ascii=False, indent=2, allow_nan=False))
