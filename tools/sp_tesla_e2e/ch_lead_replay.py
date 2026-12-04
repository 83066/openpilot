#!/usr/bin/env python3
"""Read-only offline replay of the Tesla CH 0x5D9 lead (TeslaChLead) on real rlogs: a baseline git ref vs the working tree.

Each rlog is read with LogReader in log-time order. The latest carState / carStateSP / radarState / modelV2 / carControl (seen, valid,
logMonoTime: what plannerd's SubMaster keeps) feed, at every longitudinalPlan (one plannerd cycle), two TeslaChLead objects called with
the planner's own arguments: the baseline, executed from `git show <ref>:<module>` into an isolated module (nothing is checked out), and
the working tree's. Both are forced enabled (TeslaChLongSafety + TeslaChCan) by an in-memory params stub: no Params are read or written,
and no file is written except the --json report.

Report: source / baseline commits and module hashes, per-rlog SHA-256, per-version reason and active cycle counts, cycles where active
differs or d_rel differs by more than 1 m, close / high-decel CH injections (v_ego >= 15 m/s and TTC < 2 s or d_rel < 30 m), every
hold_jump / jump episode, and every vision_sees release of an active lead with whether radar still saw the car 1 s later.

  python tools/sp_tesla_e2e/ch_lead_replay.py <rlog | dir | manifest.json> ... [--baseline-ref 11b26c0e0] [--json report.json]
  python tools/sp_tesla_e2e/ch_lead_replay.py --self-test   (synthetic capnp events, no rlogs; exit 0 only if every check passes)
"""
import argparse
import hashlib
import itertools
import json
import math
import random
import re
import subprocess
import sys
import tempfile
import types
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))  # runs as a plain script from any directory

from openpilot.cereal import messaging
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.sunnypilot.selfdrive.controls.lib import tesla_ch_lead as current_module
from openpilot.tools.lib.logreader import LogReader

MODULE = "openpilot/sunnypilot/selfdrive/controls/lib/tesla_ch_lead.py"
DEFAULT_BASELINE_REF = "11b26c0e0"  # TeslaChLead before hold_jump: every new frame adopted, a radar sighting releases a held lead
SELF_TEST_CURRENT_REF = "dfea73ee2"  # the TeslaChLead (hold_jump) the --self-test expectations were written for
SERVICES = ("carState", "carStateSP", "radarState", "modelV2", "carControl")
VERSIONS = ("baseline", "current")
DIFF_D_REL_M = 1.0
HAZARD_V_EGO, HAZARD_TTC_S, HAZARD_D_REL_M = 15.0, 2.0, 30.0  # a CH-only lead this close at speed means a hard MPC brake
RLOG_NAME = re.compile(r"rlog(\.bz2|\.zst)?$")


def git(*args: str) -> bytes:
  r = subprocess.run(["git", "-C", str(REPO), *args], capture_output=True)
  if r.returncode:
    raise SystemExit(f"git {' '.join(args)}: {r.stderr.decode().strip()}")
  return r.stdout


def sha256_file(path: Path) -> str:
  with open(path, "rb") as f:
    return hashlib.file_digest(f, "sha256").hexdigest()


def load_baseline(ref: str):
  """TeslaChLead as of ref, executed from `git show` into a module of its own: the working tree and its module stay untouched."""
  commit = git("rev-parse", "--verify", f"{ref}^{{commit}}").decode().strip()
  source = git("show", f"{commit}:{MODULE}")
  module = types.ModuleType(f"_tesla_ch_lead_{commit[:12]}")
  module.__file__ = f"{commit[:12]}:{MODULE}"
  sys.modules[module.__name__] = module  # under its own name only, so dataclasses / pickling can resolve it
  exec(compile(source, module.__file__, "exec"), module.__dict__)
  return module, {"ref": ref, "commit": commit, "module_sha256": hashlib.sha256(source).hexdigest()}


def source_info() -> dict:
  modified = subprocess.run(["git", "-C", str(REPO), "diff", "--quiet", "HEAD", "--", MODULE]).returncode != 0
  return {"commit": git("rev-parse", "HEAD").decode().strip(), "module": current_module.__file__,
          "module_sha256": sha256_file(Path(current_module.__file__)), "module_modified": modified}


def manifest_rlogs(path: Path) -> list[Path]:
  """Every string in the manifest naming an rlog file (with a directory part or a suffix); relative paths are from the manifest."""
  found, missing = [], []

  def walk(node):
    if isinstance(node, dict):
      node = list(node.values())
    if isinstance(node, list):
      for item in node:
        walk(item)
    elif isinstance(node, str) and RLOG_NAME.search(node) and ("/" in node or "." in node):
      p = Path(node).expanduser()
      p = p if p.is_absolute() else path.parent / p
      (found if p.is_file() else missing).append(p)

  walk(json.loads(path.read_text()))
  for p in missing:
    print(f"warning: {path} lists a missing rlog: {p}", file=sys.stderr)
  return found


def rlog_paths(inputs: list[str]) -> list[Path]:
  """rlog files, directories (searched recursively) and manifest.json files -> unique rlog paths, in the given order."""
  out: dict[Path, None] = {}
  for raw in inputs:
    p = Path(raw).expanduser()
    if p.is_dir():
      found = sorted(f for f in p.rglob("*") if f.is_file() and RLOG_NAME.search(f.name))
    elif p.is_file() and p.suffix == ".json":
      found = manifest_rlogs(p)
    elif p.is_file():
      found = [p]
    else:
      raise SystemExit(f"{raw}: no such file or directory")
    if not found:
      raise SystemExit(f"{raw}: no rlogs found")
    out.update(dict.fromkeys(f.resolve() for f in found))
  return list(out)


def segment_name(path: Path) -> str:
  return path.parent.name if RLOG_NAME.fullmatch(path.name) else path.name


class ForcedParams:
  """TeslaChLongSafety + TeslaChCan forced on in memory: the replay never reads or writes Params."""

  def get_bool(self, key, *args, **kwargs):
    return key in ("TeslaChLongSafety", "TeslaChCan")


class ReplaySM:
  """What TeslaChLead reads from plannerd's SubMaster: per service the latest message, seen, valid and logMonoTime."""

  def __init__(self):
    self.data = {s: getattr(messaging.new_message(s).as_reader(), s) for s in SERVICES}  # SubMaster's defaults before a message
    self.seen = dict.fromkeys(SERVICES, False)
    self.valid = dict.fromkeys(SERVICES, False)
    self.logMonoTime = dict.fromkeys(SERVICES, 0)

  def __getitem__(self, service):
    return self.data[service]

  def observe(self, which: str, evt) -> None:
    self.data[which] = getattr(evt, which)
    self.seen[which], self.valid[which], self.logMonoTime[which] = True, evt.valid, evt.logMonoTime


def replay_rlog(path: Path, modules: dict) -> list[dict]:
  """One rlog from a fresh state: per longitudinalPlan, the shared inputs and each version's decision."""
  # shortcut: every rlog starts from a fresh state, so an episode across a segment boundary is split; chain segments if that matters.
  clock = [0]  # TeslaChLead's fallback clock, used only before the first carState
  leads = {name: mod.TeslaChLead(ForcedParams(), now_ns=lambda: clock[0]) for name, mod in modules.items()}
  for ch in leads.values():
    ch.refresh_params(force=True)
  sm, rows, t0 = ReplaySM(), [], None
  for evt in LogReader(str(path), sort_by_time=True, only_union_types=True):
    t0 = evt.logMonoTime if t0 is None else t0
    which = evt.which()
    if which in SERVICES:
      sm.observe(which, evt)
    elif which == "longitudinalPlan":
      # shortcut: inputs are the newest before this plan; plannerd read them at its modelV2 wake-up, a few ms earlier.
      clock[0] = evt.logMonoTime
      cs, cc, gate, radar = sm["carState"], sm["carControl"], sm["carStateSP"].teslaLaneGate, sm["radarState"].leadOne
      v_cruise = min(cs.vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS  # as LongitudinalPlannerSP.effective_radar_state calls it
      row = {"t": (evt.logMonoTime - t0) * 1e-9, "mono": evt.logMonoTime, "v_ego": float(cs.vEgo), "gate_dx": float(gate.leadTargetDx),
             "gate_vx": float(gate.leadTargetVxRel), "gate_ns": int(gate.carLogMux4MonoTime), "radar": float(radar.dRel) if radar.present else None}
      for name, ch in leads.items():
        ch.update(sm, cc.enabled, cc.cruiseControl.override, v_cruise)
        # effective_radar_state hands the MPC the CH lead unless radar leadOne is already at or before it (+ VISION_COVER_M)
        injected = ch.active and not (row["radar"] is not None and row["radar"] <= ch.d_rel + modules[name].VISION_COVER_M)
        row[name] = {"active": bool(ch.active), "reason": ch.reason, "d_rel": float(ch.d_rel), "v_lead": float(ch.v_lead), "injected": injected,
                     "held": (getattr(ch, "_frame_dx", math.nan), getattr(ch, "_frame_vx_rel", math.nan), getattr(ch, "_frame_ns", 0))}
      rows.append(row)
  return rows


def runs(flags: list[bool]) -> list[tuple[int, int]]:
  """(first, last) index of each run of consecutive True flags."""
  out, start = [], None
  for i, flag in enumerate([*flags, False]):
    if flag and start is None:
      start = i
    elif not flag and start is not None:
      out.append((start, i - 1))
      start = None
  return out


def differs(row: dict) -> bool:
  b, c = row["baseline"], row["current"]
  return b["active"] != c["active"] or (b["active"] and abs(b["d_rel"] - c["d_rel"]) > DIFF_D_REL_M)


def ttc(row: dict, s: dict) -> float:
  closing = row["v_ego"] - s["v_lead"]
  return s["d_rel"] / closing if closing > 0 else math.inf


def hazard(row: dict, s: dict) -> bool:
  return s["injected"] and row["v_ego"] >= HAZARD_V_EGO and (ttc(row, s) < HAZARD_TTC_S or s["d_rel"] < HAZARD_D_REL_M)


def cycle(row: dict, seg: str) -> dict:
  return {"segment": seg, "t": row["t"], "logMonoTime": row["mono"], "v_ego": row["v_ego"], "gate_dx": row["gate_dx"], "gate_vx": row["gate_vx"],
          "radar_d_rel": row["radar"], **{n: {k: row[n][k] for k in ("active", "reason", "d_rel", "v_lead", "injected")} for n in VERSIONS}}


def span(rows: list[dict], a: int, b: int, seg: str) -> dict:
  return {"segment": seg, "t_start": rows[a]["t"], "t_end": rows[b]["t"], "n": b - a + 1, "cycles": [cycle(r, seg) for r in rows[a:b + 1]]}


def jump_episodes(rows: list[dict], name: str, mod, seg: str) -> list[dict]:
  """hold_jump runs (or a bare jump release): the held frame, the first rejected frame and its residual against the held track (rejected
  dx minus the dx the held frame predicts), how many rejected frames, how long, and how it ended."""
  out, ep = [], None

  def close(i: int, outcome: str) -> None:
    ep["duration"], ep["frames"], ep["outcome"] = (rows[i]["mono"] - ep["logMonoTime"]) * 1e-9, len(ep["frames"]), outcome
    out.append(ep)

  for i, row in enumerate(rows):
    s = row[name]
    jumping = s["reason"] in ("hold_jump", "jump")
    if ep is None and jumping:
      dx0, vx0, ns0 = s["held"]
      dt = ((row["gate_ns"] or row["mono"]) - ns0) * 1e-9
      ep = {"segment": seg, "t": row["t"], "logMonoTime": row["mono"], "adopted_dx": dx0, "adopted_vx": vx0, "rejected_dx": row["gate_dx"],
            "rejected_vx": row["gate_vx"], "residual": row["gate_dx"] - (dx0 + 0.5 * (vx0 + row["gate_vx"]) * dt),
            "tol": max(mod.CONFIRM_DX_TOL_M, mod.CONFIRM_DX_RATE_TOL * dt), "frames": set()}
    if ep is None:
      continue
    if jumping:
      ep["frames"].add(row["gate_ns"])
    if s["reason"] != "hold_jump":
      if s["reason"] == "active":
        close(i, "adopted in place" if s["held"][2] in ep["frames"] else "recovered")  # in place: a full stop keeps the new frame
      else:
        close(i, f"{'kept' if s['active'] else 'released'} ({s['reason']})")
      ep = None
  if ep is not None:
    close(len(rows) - 1, "open at log end")
  return out


def _radar_sees(row: dict, t_ns: int, d_rel: float, closing: float, cover_m: float) -> bool:
  """radar leadOne at or before the released lead dead-reckoned to this row (+ cover_m): the baseline's own vision_sees rule."""
  return row["radar"] is not None and row["radar"] <= d_rel - closing * (row["mono"] - t_ns) * 1e-9 + cover_m


def vision_releases(rows: list[dict], name: str, mod, seg: str) -> list[dict]:
  """Every active -> vision_sees release, and whether radar still saw that car 1 s later (and in what share of that second)."""
  out = []
  for i in range(1, len(rows)):
    held, row = rows[i - 1][name], rows[i]
    if not (held["active"] and row[name]["reason"] == "vision_sees"):
      continue
    closing = max(0.0, row["v_ego"] - held["v_lead"])
    window, after = [], None
    for r in rows[i + 1:]:
      window.append(r)
      if r["mono"] - row["mono"] >= 1_000_000_000:
        after = r
        break
    seen = [_radar_sees(r, row["mono"], held["d_rel"], closing, mod.VISION_COVER_M) for r in window]
    out.append({"segment": seg, "t": row["t"], "logMonoTime": row["mono"], "v_ego": row["v_ego"], "d_rel": held["d_rel"], "radar_d_rel": row["radar"],
                "sees_1s": seen[-1] if after else None, "radar_d_rel_1s": after["radar"] if after else None,
                "seen_share_1s": sum(seen) / len(seen) if seen else None,
                "others_active_1s": {n: after[n]["active"] for n in VERSIONS if n != name} if after else None})
  return out


def new_report(source: dict, baseline: dict) -> dict:
  return {"source": source, "baseline": baseline, "rlogs": [], "reasons": {n: Counter() for n in VERSIONS}, "active_cycles": dict.fromkeys(VERSIONS, 0),
          "diff_spans": [], "hazards": {n: [] for n in VERSIONS}, "jump_episodes": {n: [] for n in VERSIONS}, "vision_releases": {n: [] for n in VERSIONS}}


def add_rlog(rep: dict, path: Path, rows: list[dict], modules: dict) -> None:
  seg = segment_name(path)
  rep["rlogs"].append({"path": str(path), "segment": seg, "sha256": sha256_file(path), "cycles": len(rows)})
  for row in rows:
    for n in VERSIONS:
      rep["reasons"][n][row[n]["reason"]] += 1
      rep["active_cycles"][n] += row[n]["active"]
  for a, b in runs([differs(r) for r in rows]):
    deltas = [abs(r["baseline"]["d_rel"] - r["current"]["d_rel"]) for r in rows[a:b + 1] if r["baseline"]["active"] and r["current"]["active"]]
    rep["diff_spans"].append({**span(rows, a, b, seg), "max_d_rel_delta": max(deltas, default=None)})
  for n in VERSIONS:
    for a, b in runs([hazard(r, r[n]) for r in rows]):
      rep["hazards"][n].append({**span(rows, a, b, seg), "v_ego": rows[a]["v_ego"], "min_d_rel": min(r[n]["d_rel"] for r in rows[a:b + 1]),
                                "min_ttc": min(ttc(r, r[n]) for r in rows[a:b + 1])})
    rep["jump_episodes"][n] += jump_episodes(rows, n, modules[n], seg)
    rep["vision_releases"][n] += vision_releases(rows, n, modules[n], seg)


def _f(x, spec: str = ".1f") -> str:
  return "-" if x is None or (isinstance(x, float) and not math.isfinite(x)) else format(x, spec)


def _state(s: dict) -> str:
  return f"{'ON ' if s['active'] else 'off'} {s['reason']:<12} d_rel {_f(s['d_rel'] if s['active'] else None):>5} v_lead {_f(s['v_lead']):>4}"


def _out(indent: int, *parts: str) -> None:
  print(" " * indent + "  ".join(parts))


def print_report(rep: dict) -> None:
  src, base, reasons, active = rep["source"], rep["baseline"], rep["reasons"], rep["active_cycles"]
  print(f"CH lead replay: {len(rep['rlogs'])} rlog(s), {sum(r['cycles'] for r in rep['rlogs'])} planner cycles")
  print(f"current  {src['commit']}{' + uncommitted tesla_ch_lead.py' if src['module_modified'] else ''}  module sha256 {src['module_sha256']}")
  print(f"baseline {base['ref']} = {base['commit']}  module sha256 {base['module_sha256']}")
  for r in rep["rlogs"]:
    print(f"  rlog sha256 {r['sha256']}  {r['cycles']:5d} cycles  {r['path']}")

  print(f"\n{'reason (cycles)':<16}{'baseline':>9}{'current':>9}")
  for k in sorted(set(reasons["baseline"]) | set(reasons["current"]), key=lambda k: -(reasons["baseline"].get(k, 0) + reasons["current"].get(k, 0))):
    print(f"  {k:<14}{reasons['baseline'].get(k, 0):>9}{reasons['current'].get(k, 0):>9}")
  print(f"  {'(active)':<14}{active['baseline']:>9}{active['current']:>9}")

  d = rep["diff_spans"]
  print(f"\ndifferences (active differs, or both active and |d_rel delta| > {DIFF_D_REL_M:g} m): {len(d)} span(s), {sum(s['n'] for s in d)} cycle(s)")
  for s in d:
    first, last = s["cycles"][0], s["cycles"][-1]
    _out(2, s["segment"], f"t {s['t_start']:.2f}-{s['t_end']:.2f} s", f"{s['n']} cyc", f"max |d_rel delta| {_f(s['max_d_rel_delta'])} m",
         f"v_ego {first['v_ego']:.1f}")
    print(f"    first  baseline {_state(first['baseline'])} | current {_state(first['current'])}")
    print(f"    last   baseline {_state(last['baseline'])} | current {_state(last['current'])}")

  print(f"\nclose / high-decel CH injections (v_ego >= {HAZARD_V_EGO:g} m/s and (TTC < {HAZARD_TTC_S:g} s or d_rel < {HAZARD_D_REL_M:g} m)):")
  for n in VERSIONS:
    hz = rep["hazards"][n]
    print(f"  {n}: {len(hz)} span(s), {sum(s['n'] for s in hz)} cycle(s)")
    for s in hz:
      _out(4, s["segment"], f"t {s['t_start']:.2f}-{s['t_end']:.2f} s", f"{s['n']} cyc", f"v_ego {s['v_ego']:.1f}", f"min d_rel {s['min_d_rel']:.1f} m",
           f"min TTC {_f(s['min_ttc'])} s")

  print("\nhold_jump / jump episodes (residual = rejected dx - the dx the held frame predicts at the rejected frame's time):")
  for n in VERSIONS:
    eps = rep["jump_episodes"][n]
    print(f"  {n}: {len(eps)}")
    for e in eps:
      _out(4, e["segment"], f"t {e['t']:.2f} s", f"adopted dx {e['adopted_dx']:.1f} vx {e['adopted_vx']:+.1f}",
           f"rejected dx {e['rejected_dx']:.1f} vx {e['rejected_vx']:+.1f}", f"residual {e['residual']:+.1f} m (tol {e['tol']:.1f})",
           f"{e['frames']} frame(s)", f"{e['duration']:.2f} s", e["outcome"])

  print("\nvision_sees releases of an active lead (radar sees = leadOne at or before the dead-reckoned lead + VISION_COVER_M):")
  for n in VERSIONS:
    vr = rep["vision_releases"][n]
    print(f"  {n}: {len(vr)}")
    for v in vr:
      others = ", ".join(f"{k} active {'yes' if a else 'no'}" for k, a in (v["others_active_1s"] or {}).items())
      sees = "-" if v["sees_1s"] is None else ("yes" if v["sees_1s"] else "no")
      _out(4, v["segment"], f"t {v['t']:.2f} s", f"v_ego {v['v_ego']:.1f}", f"d_rel {v['d_rel']:.1f}", f"radar {_f(v['radar_d_rel'])}",
           f"+1 s: radar sees {sees} (radar {_f(v['radar_d_rel_1s'])}, seen {_f(v['seen_share_1s'], '.0%')} of 1 s)", others)

  eps, hz = rep["jump_episodes"]["current"], rep["hazards"]
  print()
  _out(0, f"summary: diff spans {len(d)};", f"close injections baseline {len(hz['baseline'])} / current {len(hz['current'])} spans;",
       f"current hold_jump/jump episodes {len(eps)} (recovered {sum(e['outcome'] == 'recovered' for e in eps)});",
       f"baseline vision_sees releases {len(rep['vision_releases']['baseline'])}")


def write_json(rep: dict, path: Path) -> None:
  def clean(x):
    if isinstance(x, float):
      return round(x, 4) if math.isfinite(x) else None
    if isinstance(x, dict):
      return {k: clean(v) for k, v in x.items()}
    if isinstance(x, list | tuple):
      return [clean(v) for v in x]
    return x
  path.write_text(json.dumps(clean(rep), indent=1) + "\n")


# ============================================================ self-test ============================================================

SELF_TEST_T0, SELF_TEST_CYCLES = 10**12, 240


def synthetic_events() -> list:
  """12 s of 20 Hz plannerd cycles: ego 20 -> 10 m/s (-2 m/s^2 from 3.5 s) behind a 10 m/s lead 90 m ahead; 0x5D9 mux 4 at n + 0.5 s.
  Frame 4 is a 20 m adjacent pop-in, frames 9+ another target at 80 m; radar sees the lead in cycles 130-132 only (a flicker);
  carStateSP is invalid in cycle 4."""
  events, frame = [], None

  def add(service: str, t_ns: int, valid: bool = True):
    msg = messaging.new_message(service, valid=valid, logMonoTime=t_ns)
    events.append(msg)
    return getattr(msg, service)

  for k in range(SELF_TEST_CYCLES):
    t, tc = k / 20, SELF_TEST_T0 + k * 50_000_000
    tau = min(max(t - 3.5, 0.0), 5.0)
    v, gap = 20.0 - 2.0 * tau, 90.0 - 10.0 * min(t, 3.5) - (10.0 * tau - tau * tau)
    if k % 20 == 10:
      n = k // 20
      frame = (tc, 20.0, -2.0) if n == 4 else (tc, 80.0, 0.0) if n >= 9 else (tc, gap, 10.0 - v)
    cs = add("carState", tc)
    cs.vEgo, cs.vCruise = v, 100.0
    add("carControl", tc + 1_000_000).enabled = True
    add("modelV2", tc + 2_000_000)
    radar = add("radarState", tc + 3_000_000).leadOne
    if 130 <= k <= 132:
      radar.present, radar.dRel, radar.vLead = True, gap, 10.0
    gate = add("carStateSP", tc + 4_000_000, valid=k != 4).teslaLaneGate
    gate.chEnabled = True
    if frame is not None:
      gate.carLogMux4Fresh, gate.carLogMux4MonoTime, gate.leadTargetVxRelValid = True, frame[0], True
      gate.leadTargetDx, gate.leadTargetVxRel = frame[1], frame[2]
    add("longitudinalPlan", tc + 10_000_000)
  return events


def self_test() -> int:
  results = []

  def check(name: str, ok: bool) -> None:
    results.append(bool(ok))
    print(("PASS " if ok else "FAIL ") + name)

  def near(x, want, tol=1e-3) -> bool:
    return x is not None and abs(x - want) <= tol

  baseline, baseline_info = load_baseline(DEFAULT_BASELINE_REF)  # the expectations below are this change's: 11b26c0e0 vs hold_jump
  current, _ = load_baseline(SELF_TEST_CURRENT_REF)  # pinned too: later TeslaChLead changes must not break the replay's own test
  modules = {"baseline": baseline, "current": current}
  with tempfile.TemporaryDirectory(prefix="ch_lead_replay_") as tmp:
    rlog = Path(tmp) / "synthetic--0" / "rlog"
    rlog.parent.mkdir()
    events = synthetic_events()
    random.Random(0).shuffle(events)  # stored out of order: the replay must read in log-time order
    rlog.write_bytes(b"".join(e.to_bytes() for e in events))
    manifest = Path(tmp) / "manifest.json"
    manifest.write_text(json.dumps({"kind": "rlog", "rlogs": [{"path": "synthetic--0/rlog"}, {"path": "missing--1/rlog.zst"}]}))
    check("inputs: a directory, a manifest (one listed rlog missing) and the file name the same single rlog",
          rlog_paths([tmp, str(manifest), str(rlog)]) == [rlog.resolve()])

    rows = replay_rlog(rlog, modules)
    check(f"one cycle per longitudinalPlan, in log-time order ({len(rows)})",
          len(rows) == SELF_TEST_CYCLES and all(a["mono"] < b["mono"] for a, b in itertools.pairwise(rows)))
    rep = new_report(source_info(), baseline_info)
    add_rlog(rep, rlog, rows, modules)
    print_report(rep)
    print()

    check("carStateSP valid=False in one cycle: both versions report no_gate exactly once",
          all(rep["reasons"][n]["no_gate"] == 1 for n in VERSIONS))
    # the 1.5 s frame (75 m) aged 0.5 s is 70 m at 10 m/s closing: TTC 7 s, a hazard; the 2.5 s frame (65 m) confirms it
    check("both versions start confirming at 2.0 s and enter at 2.5 s", len(rows) > 50 and all(
      rows[39][n]["reason"] == "no_hazard" and rows[40][n]["reason"] == "confirming" and rows[50][n]["active"] for n in VERSIONS))
    eps = rep["jump_episodes"]["current"]
    e = eps[0] if eps else {}
    check("current, 20 m pop-in at 4.5 s: hold_jump, adopted 55 m / rejected 20 m, residual -29 m (tol 8), recovered after 1.0 s",
          len(eps) == 2 and near(e["t"], 4.51) and near(e["adopted_dx"], 55.0) and near(e["adopted_vx"], -10.0) and e["rejected_dx"] == 20.0 and
          e["rejected_vx"] == -2.0 and near(e["residual"], -29.0) and near(e["tol"], 8.0) and e["frames"] == 1 and near(e["duration"], 1.0) and
          e["outcome"] == "recovered")
    e = eps[1] if len(eps) > 1 else {}
    check("current, another target at 80 m from 9.5 s: 2 rejected frames, released (jump) 2.2 s after the held 8.5 s frame",
          near(e.get("t"), 9.51) and near(e.get("adopted_dx"), 30.0) and e.get("rejected_dx") == 80.0 and near(e.get("residual"), 50.0) and
          e.get("frames") == 2 and near(e.get("duration"), 1.25) and e.get("outcome") == "released (jump)")
    check("baseline has no hold_jump / jump episode", not rep["jump_episodes"]["baseline"])
    v = rep["vision_releases"]["baseline"]
    check("radar flicker at 6.5 s: baseline releases vision_sees, radar gone 1 s later (seen 10%), current still active",
          len(v) == 1 and near(v[0]["t"], 6.51) and v[0]["sees_1s"] is False and near(v[0]["seen_share_1s"], 0.1) and
          v[0]["others_active_1s"] == {"current": True} and not rep["vision_releases"]["current"])
    spans_t = [(round(s["t_start"], 2), round(s["t_end"], 2), s["n"]) for s in rep["diff_spans"]]
    check(f"differences: the pop-in (d_rel) and the flicker release until the jump release (active) {spans_t}",
          spans_t == [(4.51, 5.46, 20), (6.51, 10.71, 85)] and near(rep["diff_spans"][0]["max_d_rel_delta"], 26.0, 1.0))
    hz = [(round(s["t_start"], 2), round(s["t_end"], 2)) for s in rep["hazards"]["baseline"]]
    check(f"close injection: only the baseline's adopted 20 m pop-in at 18 m/s {hz}", hz == [(4.51, 5.46)] and not rep["hazards"]["current"])
    out = Path(tmp) / "report.json"
    write_json(rep, out)
    loaded = json.loads(out.read_text())
    check("--json round-trips (every differing cycle listed, rlog sha256 recorded)",
          len(loaded["diff_spans"]) == 2 and len(loaded["diff_spans"][1]["cycles"]) == 85 and loaded["rlogs"][0]["sha256"] == sha256_file(rlog))
  print(f"{sum(results)}/{len(results)} checks passed")
  return 0 if all(results) else 1


def main() -> int:
  ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("inputs", nargs="*", help="rlog files, directories (searched recursively) or manifest.json files")
  ap.add_argument("--baseline-ref", default=DEFAULT_BASELINE_REF, help="git ref of the baseline TeslaChLead (default %(default)s)")
  ap.add_argument("--json", type=Path, help="also write the full report (every differing / close cycle) as JSON to this path")
  ap.add_argument("--self-test", action="store_true", help="replay synthetic capnp events and check the driver and the report")
  args = ap.parse_args()
  if args.self_test:
    return self_test()
  if not args.inputs:
    ap.error("give rlogs, directories or a manifest.json (or --self-test)")
  if args.json and not args.json.resolve().parent.is_dir():
    ap.error(f"--json: no such directory: {args.json.resolve().parent}")
  paths = rlog_paths(args.inputs)
  baseline, baseline_info = load_baseline(args.baseline_ref)
  modules = {"baseline": baseline, "current": current_module}
  rep = new_report(source_info(), baseline_info)
  for i, path in enumerate(paths, 1):
    print(f"[{i}/{len(paths)}] {path}", file=sys.stderr)
    add_rlog(rep, path, replay_rlog(path, modules), modules)
  print_report(rep)
  if args.json:
    write_json(rep, args.json)
  return 0


if __name__ == "__main__":
  sys.exit(main())
