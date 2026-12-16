"""Review a single route's ch-*.jsonl files or their gzipped copies. Model intent is not a control command."""
import gzip
import json
import sys
from collections import Counter
from statistics import median


def records(paths):
  for path in paths:
    with (gzip.open if path.endswith(".gz") else open)(path, "rt") as src:
      for line in src:
        if not line.endswith("\n"):
          continue
        d = json.loads(line)
        if "driver" in d:
          yield d


def review(rows):
  modes, proximity, direction = Counter(), Counter(), Counter()
  acc, lateral, groups = [], [], []
  for row in sorted(rows, key=lambda r: r.get("driver_ns") or r["rx_ns"]):
    d = row["driver"]
    modes[d["mode"]] += 1
    if d["mode"] != "manual":
      continue
    if "model_a" in d:
      acc.append(abs(d["model_a"]-d["a"]))
      if "curvature" in d and d["v"] >= 2:
        lateral.append(abs(d["curvature"]-d["model_curvature"]))
    proximity[d.get("p4", "no_packet")] += 1
    direction[row.get("shadow", {}).get("direction", "unknown")] += 1
    if d.get("p4") in ("corner", "center"):
      t = row["rx_ns"]
      if not groups or t-groups[-1]["last_ns"] > 220_000_000 or d["p4"] != groups[-1]["zone"]:
        groups.append(dict(start_ns=t, zone=d["p4"], speed_kph=round(d["v"]*3.6, 1), gas=False, brake=False, min_a=d["a"]))
      current = groups[-1]
      current["last_ns"] = t
      current["gas"] |= d["gas"]
      current["brake"] |= d["brake"]
      current["min_a"] = min(current["min_a"], d["a"])
  return dict(samples=modes, proximity=proximity, direction=direction, near_events=groups,
              median_abs_a_gap=median(acc) if acc else None, median_abs_curvature_gap=median(lateral) if lateral else None)


if __name__ == "__main__":
  print(json.dumps(review(records(sys.argv[1:])), indent=2))
