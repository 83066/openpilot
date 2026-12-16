"""Offline causal replay of a single P4 route, using optional extracted CAN pedal samples."""
import gzip
import json
from collections import Counter, deque
from statistics import median

from openpilot.system.hardware.p4_shadow import Shadow, TTL
from openpilot.system.hardware.p4_observations import DriverProfile, Pedal
from openpilot.tools.p4_shadow_replay import stream


def replay(packets, observations, raw):
  state, pedal, profile = Shadow(), Pedal(), DriverProfile()
  events = [(t, 0, k, v) for t, k, v in observations if k in TTL]
  events.extend((t, 1, "", val) for t, val in raw)
  for row in packets:
    if "frames" in row:
      events.append((row["rx_ns"], 2, "", row["frames"]))
    elif "radar" in row:
      events.append((row["rx_ns"], 3, "", row))
  events.sort(key=lambda event: event[:2])
  for t, kind, k, x in events:
    if kind == 0:
      state.add(k, t, x)
    elif kind == 1:
      pedal.add(t, x)
    elif kind == 2:
      state.chassis(t, x)
    else:
      x["shadow"] = state.evaluate(x)
      cs, _ = state.at("carState", t)
      x["review_speed"] = cs[0] if cs else None
      x["pedal"] = pedal.at(t) or x.get("pedal")
      if "driver" in x:
        x["profile"] = profile.update(x, state.at("radarState", t)[0], signal=not cs or cs[4])
      yield x


def summarize(rows):
  counts = Counter()
  starts, near, gaps = [], [], {}
  last_trend = None
  confirmations = []
  future = deque()
  lift_queue = deque()
  probabilities = []
  context_errors = []
  followup = {"closing": [], "other": []}
  for x in rows:
    sh, t, d = x["shadow"], x["rx_ns"], x.get("driver", {})
    p = x.get("profile", {})
    pct = (x.get("pedal") or {}).get("pct")
    counts["packets"] += 1
    hit = sh.get("near", {}).get("same")
    v = x.get("review_speed")
    if hit and v is not None and .3 <= v < 25/3.6:
      if not confirmations or t-confirmations[-1]["end"] > 220_000_000 or confirmations[-1]["indices"] != hit:
        confirmations.append({"start": t, "indices": hit, "kph": round(v*3.6, 1), "min_cm": 500, "samples": 0})
      current = confirmations[-1]
      current["end"] = t
      current["samples"] += 1
      current["min_cm"] = min(current["min_cm"], *(x["radar"]["front_raw"][i] for i in hit))
    counts["valid_pedal"] += int(pct is not None)
    counts["rear_after_front"] += int(sh.get("near", {}).get("after_front", False))
    counts["hold"] += int(sh.get("direction_gate") == "hold")
    if d.get("mode") != "manual" or x["gap"] or x["duplicate_or_late"] or (future and t-future[-1][0] > 220_000_000):
      future.clear()
      lift_queue.clear()
    if d.get("mode") == "manual":
      # Future observations are used for evaluation only. Never feed them to the model.
      trend = sh.get("trend")
      if trend and trend["ns"] == last_trend:
        trend = None
      future.append((t, p, d["v"], trend))
      if "lift_frequency" in p:
        lift_queue.append((t, p["lift_frequency"], pct, p["lift_context_only"]))
      while lift_queue and t-lift_queue[0][0] >= 450_000_000:
        when, prob, start_pct, baseline = lift_queue.popleft()
        if pct is not None and t-when <= 600_000_000:
          lifted = int(start_pct-pct >= 4)
          probabilities.append((prob, lifted))
          context_errors.append((baseline-lifted)**2)
      while future and t-future[0][0] >= 950_000_000:
        when, prev, speed, trend = future.popleft()
        elapsed = (t-when)/1e9
        if trend and elapsed <= 1.1 and "v_rel" in p and "v_rel" in prev:
          # Reject discontinuous first-target ranges. Neither target has a stable ID.
          if abs(p["d_m"]-prev["d_m"]-prev["v_rel"]*elapsed) <= 2:
            followup["closing" if trend["closing"] else "other"].append(d["v"]+p["v_rel"]-speed-prev["v_rel"] <= -1)
    if sh.get("trend") and sh["trend"]["ns"] != last_trend:
      last_trend = sh["trend"]["ns"]
      counts["trend_updates"] += 1
      counts["closing"] += int(sh["trend"]["closing"])
    if d.get("mode") != "manual":
      continue
    if "lift_frequency" in p:
      counts["lift_estimates"] += 1
    if "headway_s" in p:
      gaps.setdefault(p["scene"], []).append(p["headway_s"])
    if "launch_bin" in p:
      if not starts or t-starts[-1]["end"] > 220_000_000:
        starts.append({"start": t, "bins": {}})
      starts[-1]["end"] = t
      starts[-1]["bins"].setdefault(p["launch_bin"], []).append(d["a"])
    if d.get("p4") in ("center", "corner"):
      if not near or t-near[-1]["end"] > 220_000_000 or near[-1]["zone"] != d["p4"]:
        near.append({"start": t, "zone": d["p4"], "samples": []})
      near[-1]["end"] = t
      near[-1]["samples"].append({"ns": t, "frame": x["radar"]["front_frames"], "cm": x["radar"]["front_raw"],
                                 "pedal": pct, "brake": d["brake"], "a": d["a"], "model_a": d.get("model_a"),
                                 "same": sh.get("near", {}).get("same")})
  for event in starts:
    event["bins"] = {i: round(median(v), 3) for i, v in event["bins"].items()}
  scores = {}
  if probabilities:
    base = sum(v for _, v in probabilities)/len(probabilities)
    scores = {"n": len(probabilities), "frequency": base,
              "brier": sum((p-v)**2 for p,v in probabilities)/len(probabilities),
              "context_brier": sum(context_errors)/len(context_errors), "constant_brier_in_sample": base*(1-base)}
  return {"confirmations": confirmations, "lift_check": scores, "second_check": {k: [sum(v), len(v)] for k,v in followup.items()},
          "counts": counts, "headway": {k: [len(v), median(v)] for k, v in gaps.items()}, "starts": starts, "near": near}


if __name__ == "__main__":
  import argparse
  parser = argparse.ArgumentParser()
  parser.add_argument("p4")
  parser.add_argument("op")
  parser.add_argument("--pedal")
  args = parser.parse_args()
  def pedal_rows():
    if args.pedal:
      with gzip.open(args.pedal, "rt") as f:
        for line in f:
          t, raw = map(int, line.split())
          yield t, raw
  print(json.dumps(summarize(replay(stream(args.p4), stream(args.op), pedal_rows())), indent=2))
