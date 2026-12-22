"""Offline shadow-log study. No publishers, live subscriptions or parameter writes.

Run as python -m openpilot.tools.driving_profile DIRECTORY ROUTE OUTPUT
in a development environment with the longitudinal MPC built.
"""

import argparse
from collections import deque
import json
import math
from pathlib import Path
from statistics import mean
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.tools.road_speed_review import NAME
from openpilot.system.hardware.driving_learning import Trip, aggregate, bucket, manual, classify

DT = 0.05
SECOND = 1_000_000_000


def load_rows(root, route):
  parts = []
  for path in root.glob("review-*.jsonl"):
    m = NAME.fullmatch(path.name)
    if m and m[1] == route:
      parts.append((int(m[2]), path))
  rows = []
  for _, path in sorted(parts):
    with path.open() as f:
      for line in f:
        r = json.loads(line)
        if rows and r["ns"] <= rows[-1]["ns"]:
          raise ValueError("Overlapping or out-of-order segments")
        rows.append(r)
  if len(rows) < 100 or rows[-1]["ns"] - rows[0]["ns"] < 60 * SECOND:
    raise ValueError("Need at least a minute of shadow data")
  return rows


def windows(rows, seconds):
  """Non-overlapping time intervals with shared boundary samples."""
  buf = []
  for r in rows:
    if buf and (r.get("interrupted") or not 0.05 <= (r["ns"] - buf[-1]["ns"]) / SECOND <= 0.20):
      buf = []
    if not manual(r):
      buf = []
      continue
    buf.append(r)
    if r["ns"] - buf[0]["ns"] >= seconds * SECOND:
      yield buf
      buf = [r]


def split(rows):
  cut = rows[0]["ns"] + (rows[-1]["ns"] - rows[0]["ns"]) * 3 // 5
  return [r for r in rows if r["ns"] < cut], [r for r in rows if r["ns"] >= cut + 10 * SECOND]


def collect(rows):
  trip = Trip()
  for r in rows:
    trip.feed(r)
  return trip.data


def candidate(profile, base, prev, speed, demand, closing, blocked, kind):
  # Offline comfort experiment only. Never weaken a brake or introduce positive thrust.
  if blocked or base <= 0 or speed < 10 / 3.6:
    return base
  cell = profile["cells"].get(f"{kind}/response/{bucket(speed, demand, closing)}")
  if not cell or cell["windows"] < 12:
    return base
  cap = max(0.0, cell["median"])
  return min(base, max(cap, prev - 0.6 * DT))


def project(lead, delta, speed):
  return lead["m"] + delta, lead["v_ms"] - speed


def simulate(w, profile, delay=0.2):
  # Reuse the existing in-memory message fixture. No live car, CAN or network.
  from openpilot.selfdrive.controls.tests.test_tesla_lead_launch_planner import Sub, SERVICES, lp, LongCtrlState, custom, structs
  from openpilot.cereal import log

  first = w[0]
  v, a = first["kph"] / 3.6, first["accel"]
  cruise = max(first["kph"], first.get("cruise") or 0.0, 15.0)
  cp = structs.CarParams(brand="tesla", openpilotLongitudinalControl=True, longitudinalActuatorDelay=delay)
  planner = lp.LongitudinalPlanner(cp, custom.CarParamsSP.new_message(), init_v=v, init_a=a)
  planner.auto_personality.update = lambda *_: log.LongitudinalPersonality.standard
  planner.lead_pullaway.p4_radar._is_active = lambda _: False
  planner.tesla_tlssc.update = lambda *_: (lp.ACCEL_MAX, False)
  sm = Sub()
  sm["selfdriveState"].active = sm["selfdriveState"].enabled = True
  sm["carControl"].enabled = sm["carControl"].longActive = True
  sm["controlsState"].longControlState = LongCtrlState.pid
  cs, md, radar = sm["carState"], sm["modelV2"], sm["radarState"]
  cs.canValid = True
  cs.vCruise = cs.vCruiseCluster = cruise
  clock = SimpleNamespace(monotonic_ns=lambda: stamp, monotonic=lambda: stamp / SECOND)
  pending = deque([a] * round(delay / DT))
  x = actual_x = 0.0
  i = 0
  out = []
  prev = a
  stamp = first["ns"]
  first_overlap = None
  kind = None
  since = stamp
  with patch.object(lp, "time", clock), patch.object(lp, "launch_trace", lambda *args, **kwargs: None):
    while stamp + 50_000_000 <= w[-1]["ns"]:
      while i + 1 < len(w) and w[i + 1]["ns"] <= stamp:
        i += 1
      r, nxt = w[i], w[i + 1]
      if classify(r) != kind:
        kind = classify(r)
        since = stamp
      age = (stamp - r["ns"]) / SECOND
      cs.vEgo, cs.aEgo, cs.standstill = v, a, v < 0.1
      sm.logMonoTime = dict.fromkeys(SERVICES, r["ns"])
      md.action.desiredAcceleration, md.action.shouldStop = r["model_a"], r["model_stop"]
      md.velocity.x = [v] * 33
      md.position.x = [v * j * 0.1 for j in range(33)]
      md.orientationRate.z = [r.get("yaw") or 0.0] * 33
      gaps = []
      for target, lead in zip((radar.leadOne, radar.leadTwo), r["leads"], strict=True):
        target.present = bool(lead)
        if lead:
          distance, rel = project(lead, actual_x - x + (lead["rel_ms"] or 0.0) * age, v)
          gaps.append(distance)
          if distance <= 0 and first_overlap is None:
            first_overlap = {"ns": stamp, "recorded_gap": lead["m"], "projected_gap": distance, "ego_offset": x - actual_x}
          target.dRel, target.vRel, target.yRel = max(0.01, distance), rel, lead["y"] or 0.0
          target.vLead = target.vLeadK = lead["v_ms"]
          target.aLeadK, target.aLeadTau, target.modelProb = lead["a"] or 0.0, 1.5, lead["prob"] or 0.0
      planner.update(sm)
      base = float(planner.output_a_target)
      if not math.isfinite(base) or planner.mpc.solution_status:
        raise RuntimeError(f"invalid planner output at {stamp}")
      blocked = bool(stamp - since < 2 * SECOND or planner.output_should_stop or r["model_stop"] or r["blinker"] or planner.fcw)
      closing = radar.leadOne.present and radar.leadOne.vRel < -0.5
      cmd = base if profile is None else candidate(profile, base, prev, v, r["model_a"], closing, blocked, kind)
      if cmd > base or (base <= 0 and cmd != base):
        raise RuntimeError("invalid candidate")
      prev = cmd
      pending.append(cmd)
      applied = pending.popleft()
      next_a = a + DT / (0.25 + DT) * (applied - a)
      next_v = max(0.0, v + DT * (a + next_a) / 2)
      x += (v + next_v) * DT / 2
      # Interpolate the recorded trajectory for scoring and reconstructing lead world positions only.
      frac = (stamp - r["ns"]) / (nxt["ns"] - r["ns"])
      ref_v = (r["kph"] + (nxt["kph"] - r["kph"]) * frac) / 3.6
      actual_x += ref_v * DT
      out.append((abs(v - ref_v) * 3.6, abs(a - r["accel"]), abs(next_a - a) / DT, base - cmd, min(gaps, default=None), bool(planner.fcw)))
      a, v = next_a, next_v
      stamp += 50_000_000
  gaps = [x[4] for x in out if x[4] is not None]
  return {
    "overlap": first_overlap,
    "speed_mae_kph": mean(t[0] for t in out),
    "accel_mae": mean(t[1] for t in out),
    "mean_abs_jerk": mean(t[2] for t in out),
    "changed": sum(t[3] > 1e-6 for t in out),
    "min_gap": min(gaps, default=None),
    "fcw": any(t[5] for t in out),
    "distance_error_m": x - actual_x,
  }


def tags(w):
  result = ["all"]
  if any(r["leads"][0] for r in w):
    result.append("following")
  if any(r["kph"] < 0.9 for r in w) and max(r["kph"] for r in w) > 3:
    result.append("stop_or_start")
  if any(r["access"] == 1 for r in w):
    result.append("controlled_access")
  if all(r["access"] == 0 for r in w):
    result.append("ordinary")
  for i, r in enumerate(w):
    if i < 5 or r["kph"] < 10 or r["brake"]:
      continue
    pedal = [x["pedal_pct"] for x in w[i - 5 : i + 1]]
    if None not in pedal and pedal[0] - pedal[-1] >= 5:
      result.append("pedal_reduction")
      break
  return result


def metrics(results):
  summary = {}
  for tag in sorted({k for item in results for k in item["tags"]}):
    data = [item for item in results if tag in item["tags"]]
    summary[tag] = {"n": len(data), "changed_windows": sum(bool(item["candidate"]["changed"]) for item in data)}
    for metric in ("speed_mae_kph", "mean_abs_jerk"):
      diffs = [item["candidate"][metric] - item["baseline"][metric] for item in data]
      summary[tag][metric + "_better_equal_worse"] = [sum(d < -1e-6 for d in diffs), sum(abs(d) <= 1e-6 for d in diffs), sum(d > 1e-6 for d in diffs)]
    for method in ("baseline", "candidate"):
      values = [x[method] for x in data]
      m = {k: round(mean(v[k] for v in values), 5) for k in ("speed_mae_kph", "accel_mae", "mean_abs_jerk")}
      m["overlap_windows"] = sum(v["overlap"] is not None for v in values)
      m["fcw_windows"] = sum(v["fcw"] for v in values)
      m["min_gap"] = min((v["min_gap"] for v in values if v["min_gap"] is not None), default=None)
      summary[tag][method] = m
  return summary


def dataset(rows, route, archives):
  history = dict(archives)
  history.pop(route, None)
  if history:
    return aggregate(history), [], rows
  training, validation = split(rows)
  return aggregate({route: collect(training)}), training, validation


def run(root, route, dest, history=None):
  rows = load_rows(root, route)
  archives = json.loads(history.read_text()) if history else {}
  profile, training, validation = dataset(rows, route, archives)
  cases = list(windows(validation, 5))
  if not cases:
    raise ValueError("No complete manual validation windows")
  report = {
    "route": route,
    "rows": len(rows),
    "training_end_ns": training[-1]["ns"] if training else None,
    "previous_trips": len(set(archives) - {route}),
    "validation_start_ns": validation[0]["ns"],
    "profile": profile,
    "training_samples": len(training),
    "validation_samples": len(validation),
    "deployable": False,
    "trials": {},
  }
  for delay in (0.2, 0.4):
    results = []
    for w in cases:
      results.append(
        {
          "start_s": round((w[0]["ns"] - rows[0]["ns"]) / SECOND, 2),
          "tags": tags(w),
          "baseline": simulate(w, None, delay),
          "candidate": simulate(w, profile, delay),
        }
      )
    valid = [r for r in results if all(r[k]["overlap"] is None for k in ("baseline", "candidate"))]
    report["trials"][str(delay)] = {"metrics": metrics(results), "without_overlap": metrics(valid), "windows": results}
  dest.mkdir(parents=True, exist_ok=True)
  (dest / "simulation.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
  archives.pop(route, None)
  archives[route] = collect(rows)
  archives = dict(list(archives.items())[-30:])
  (dest / "next_trips.json").write_text(json.dumps(archives, allow_nan=False) + "\n")
  (dest / "next_profile.json").write_text(json.dumps(aggregate(archives), indent=2, allow_nan=False) + "\n")
  for delay, trial in report["trials"].items():
    print(delay, trial["metrics"]["all"])
  return report


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("root", type=Path)
  parser.add_argument("route")
  parser.add_argument("dest", type=Path)
  parser.add_argument("--history", type=Path, help="trips.json from earlier drives only")
  run(**vars(parser.parse_args()))
