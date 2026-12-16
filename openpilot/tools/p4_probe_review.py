"""Offline audit of isolated close front echoes. Counts are candidates, not verified obstacles."""
import argparse
from collections import Counter
import gzip
import json
from pathlib import Path


def timeline(rows):
  # Archives can concatenate segments in filename order (e.g. 10 before 9).
  # Only retain the diagnostic fields, not driver/vision payloads.
  samples = []
  for row in rows:
    if "radar" in row:
      r = row["radar"]
      samples.append((row["rx_ns"], r["front_frames"], r.get("boot"), row.get("duplicate_or_late"),
                      row.get("gap"), row["fresh"]["front"] and row["fresh"]["udp"], r["gear"],
                      r["kph"], r.get("front_raw", r["front"]), r.get("front_valid", [])))
  samples.sort(key=lambda x: x[0])
  return samples


def review(rows):
  counts = Counter()
  events = []
  runs = {}
  prev = None
  for t, frame, boot, late, gap, fresh, gear, kph, p, valid in timeline(rows):
    counts["packets"] += 1
    if late:
      continue
    if prev and prev[0] == boot:
      delta = (frame-prev[1]) & 0xffffffff
      if not 0 < delta < 2**31:
        continue
    if not prev or prev[0] != boot or not 0 < t-prev[2] <= 220_000_000 or gap:
      runs.clear()
    prev = boot, frame, t
    if not fresh or gear != 4 or not 1.08 <= kph < 25 or len(p) != 6 or len(valid) != 6:
      runs.clear()
      continue
    counts["moving_frames"] += 1
    for i in range(6):
      neighbours = [j for j in (i-1, i+1) if 0 <= j < 6]
      if not valid[i] or not 1 <= p[i] <= 80:
        runs.pop(i, None)
        continue
      if any(valid[j] and 1 <= p[j] <= 150 for j in neighbours):
        if i in runs:
          runs.pop(i)["next_confirmed"] = True
        counts["confirmed_readings"] += 1
        continue
      if not all(valid[j] for j in neighbours):
        counts["unknown_neighbour"] += 1
        runs.pop(i, None)
        continue
      counts["isolated_readings"] += 1
      if i not in runs:
        runs[i] = dict(probe=i, start_ns=t, frames=0, min_cm=p[i], kph=kph, next_confirmed=False)
        events.append(runs[i])
      e = runs[i]
      e["frames"] += 1
      e["min_cm"] = min(e["min_cm"], p[i])
      e["duration_ms"] = round((t-e["start_ns"])/1e6)
  counts["isolated_runs"] = len(events)
  counts["repeated_runs"] = sum(e["frames"] >= 2 for e in events)
  counts["confirmed_next"] = sum(e["next_confirmed"] for e in events)
  return dict(counts=counts, events=events)


def read(paths):
  for path in paths:
    with (gzip.open if path.suffix == ".gz" else open)(path, "rt") as f:
      for line in f:
        yield json.loads(line)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("segments", type=Path, nargs="+", help="One route on a single C4 boot (.jsonl or .gz)")
  print(json.dumps(review(read(parser.parse_args().segments)), indent=2))
