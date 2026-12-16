#!/usr/bin/env python3
"""Offline replay of Tesla 0x25D traffic-light frames through the tesla_tl_shadow logic. Never touches the car.

Input: JSONL from `--extract` (run on the c4) with motion rows {"t","v","a",...} and frame rows {"t","tl":hex,...}.

  # on the c4, once per route
  PYTHONPATH=. python openpilot/tools/tesla_tl_replay.py --extract 000000d2--e95e7fc24f /data/tmp_tl/d2.jsonl
  # anywhere
  python openpilot/tools/tesla_tl_replay.py d1.jsonl d2.jsonl [--rows]
"""
import argparse
import glob
import json
import math
import sys
from collections import Counter

from openpilot.selfdrive.controls.lib.tesla_tl_shadow import (
  DIST_FAR_M, DIST_SNA, FIELDS_25D, LIGHT_NAMES, SOURCE_NAMES, TrafficShadow, decode_25d,
)


def extract(route: str, out_path: str) -> None:
  from openpilot.tools.lib.logreader import LogReader
  segs = sorted(glob.glob(f"/data/media/0/realdata/{route}--*"), key=lambda p: int(p.rsplit("--", 1)[1]))
  st, last, t0 = {}, 0.0, None
  with open(out_path, "w") as out:
    for seg in segs:
      try:
        lr = LogReader(seg + "/rlog.zst")
      except Exception as e:  # noqa: BLE001
        print("skip", seg, e, file=sys.stderr)
        continue
      for m in lr:
        w, t = m.which(), m.logMonoTime / 1e9
        t0 = t0 or t
        if w == "carParams":
          st["delay"] = round(float(m.carParams.longitudinalActuatorDelay), 3)
        elif w == "carState":
          c = m.carState
          st.update(v=round(c.vEgo, 3), a=round(c.aEgo, 3), gas=int(c.gasPressed), brk=int(c.brakePressed))
        elif w == "selfdriveState":
          st["en"] = int(m.selfdriveState.enabled)
        elif w == "longitudinalPlan":
          st["at"] = round(m.longitudinalPlan.aTarget, 3)
        elif w == "can":
          for f in m.can:
            if f.address == 0x25D and f.src == 2:
              out.write(json.dumps({"t": round(t - t0, 3), "tl": bytes(f.dat).hex(), **st}, separators=(",", ":")) + "\n")
        if "v" in st and t - last >= 0.05:
          last = t
          out.write(json.dumps({"t": round(t - t0, 3), **st}, separators=(",", ":")) + "\n")


def replay(path: str, shadow: TrafficShadow, show_rows: bool = False) -> dict:
  census = {name: Counter() for name, _, _ in FIELDS_25D}
  continuity = []  # (raw delta, ego travel) between consecutive same-control-type frames <= 0.75 s apart
  events, flashes, rows, offs = Counter(), [], [], []
  prev = None
  with open(path) as f:
    for line in f:
      r = json.loads(line)
      if "delay" in r and not math.isclose(shadow.delay, r["delay"]):
        shadow.delay = r["delay"]
      if "v" in r:
        shadow.motion(r["t"], r["v"], r.get("a", 0.0))
      if "tl" not in r:
        continue
      fields = decode_25d(bytes.fromhex(r["tl"]))
      if fields is None:
        continue
      for k, v in fields.items():
        census[k][v] += 1
      if fields["light"] == 4:
        offs.append((r["t"], fields["dist"], fields["sm"]))
      if prev is not None and fields["dist"] < DIST_FAR_M and prev[1]["dist"] < DIST_FAR_M and r["t"] - prev[0] <= 0.75:
        continuity.append((r["t"], prev[1]["dist"] - fields["dist"], shadow.tracker.ego - prev[2]))
      prev = (r["t"], fields, shadow.tracker.ego)
      row = shadow.frame(r["t"], fields)
      events[row["event"]] += 1
      if row["flash"]:
        flashes.append(row)
      if show_rows:
        rows.append(row)
  return dict(census=census, continuity=continuity, events=events, flashes=flashes, rows=rows, offs=offs,
              sessions=shadow.finish(), counts=shadow.counts)


def report(path: str, res: dict) -> None:
  print(f"\n===== {path}")
  c = res["census"]
  print("0x25D field census (value:count):")
  names = {"light": LIGHT_NAMES, "source": SOURCE_NAMES}
  for k, cnt in c.items():
    if k == "dist":
      print(f"  dist: SNA(255)={cnt[255]} range={min((d for d in cnt if d != 255), default=None)}..{max((d for d in cnt if d != 255), default=None)}")
      continue
    label = names.get(k)
    print(f"  {k}: " + ", ".join(f"{label[v] if label else v}:{n}" for v, n in sorted(cnt.items())))
  jumps = [(t, dd, ego) for t, dd, ego in res["continuity"] if abs(dd - ego) > 6.0]
  print(f"distance continuity: {len(res['continuity'])} frame pairs, {len(jumps)} with |raw step - ego travel| > 6 m")
  for t, dd, ego in jumps[:12]:
    print(f"  t={t:7.2f} raw step {dd:+5.0f} m vs travelled {ego:4.1f} m")
  print("tracker events:", dict(res["events"]))
  if res["offs"]:
    print(f"OFF(4) frames: {len(res['offs'])}; first: " + ", ".join(f"t={t:.2f} d={d} sm={sm}" for t, d, sm in res["offs"][:6]))
  print(f"flash confirmations: {len(res['flashes'])}" + "".join(f"\n  t={r['t']:.2f} d={r['raw']} track={r['track']}" for r in res["flashes"][:6]))
  print(f"stop sessions: {len(res['sessions'])}")
  keys = ("id", "t", "first_light", "v0_kph", "a0", "first_raw_m", "first_fused_m", "need_m", "margin_m", "req_decel",
          "min_a", "flips", "jumps", "stop_margin_m", "wait_s", "launch_delay_s", "end")
  print("  " + " ".join(f"{k:>9}" for k in keys))
  for s in res["sessions"]:
    print("  " + " ".join(f"{str(s[k]):>9}" for k in keys))


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("inputs", nargs="*")
  ap.add_argument("--extract", nargs=2, metavar=("ROUTE", "OUT"))
  ap.add_argument("--rows", action="store_true", help="print every shadow row")
  ap.add_argument("--brake", type=float, default=2.8)
  ap.add_argument("--jerk", type=float, default=2.8)
  args = ap.parse_args()
  if args.extract:
    extract(*args.extract)
    return
  for path in args.inputs:
    res = replay(path, TrafficShadow(brake=args.brake, jerk=args.jerk), show_rows=args.rows)
    report(path, res)
    for row in res["rows"]:
      print(json.dumps(row))


if __name__ == "__main__":
  main()
