#!/usr/bin/env python3
"""Closed-loop simulator for the Tesla traffic-light controller (TeslaTlsscController).

A point-mass car (0.15 s actuator delay + 0.25 s lag) runs a simple base planner: cruise toward a set speed and an
IDM-style follow of an optional lead, combined with the controller output through min(), as longitudinal_planner does.
The controller sees 0x25D frames at their own times. Recorded drives are replayed closed-loop: every recorded frame's
stop line is placed in the world at (recorded station + recorded distance), and the simulated car gets the distance from
its own position, so a different stop profile still sees a consistent stop line, colour timeline and Tesla's noise.

  python openpilot/tools/tesla_tl_sim.py              # new vs committed controller on all built-in scenarios
  python openpilot/tools/tesla_tl_sim.py --trace NAME # every step of one scenario (new controller)
"""
from __future__ import annotations

import argparse
import importlib.util
import inspect
import json
import math
import subprocess
import sys
import types
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / "openpilot/selfdrive/controls/tests/fixtures/tesla_tl_real_windows.json"
CONTROLLER = "openpilot/selfdrive/controls/lib/tesla_tlssc.py"
DT = 0.05
ACT_DELAY_S = 0.15
ACT_TAU_S = 0.25
PLAN_JERK = 5.0
RED, GREEN, YELLOW, OFF, NONE = 1, 2, 3, 4, 0


def _ensure_imports():
  """Let the controller import on a Mac without capnp/cereal: stub only what is missing."""
  if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
  try:
    import opendbc.car.interfaces  # noqa: F401
  except ImportError:
    mod = types.ModuleType("opendbc.car.interfaces")
    mod.ACCEL_MAX = 2.0
    sys.modules["opendbc.car.interfaces"] = mod
  try:
    import openpilot.common.realtime  # noqa: F401
  except ImportError:
    mod = types.ModuleType("openpilot.common.realtime")
    mod.DT_MDL = 0.05
    sys.modules["openpilot.common.realtime"] = mod
  try:
    import openpilot.common.constants  # noqa: F401
  except ImportError:
    mod = types.ModuleType("openpilot.common.constants")
    mod.CV = SimpleNamespace(MS_TO_KPH=3.6, KPH_TO_MS=1 / 3.6)
    sys.modules["openpilot.common.constants"] = mod


def load_controller(source: str | None = None):
  """TeslaTlsscController from the working file, or from a git revision (e.g. 'HEAD') for an A/B baseline."""
  _ensure_imports()
  if source is None:
    from openpilot.selfdrive.controls.lib.tesla_tlssc import TeslaTlsscController
    return TeslaTlsscController
  code = subprocess.run(["git", "-C", str(ROOT), "show", f"{source}:{CONTROLLER}"], check=True,
                        capture_output=True, text=True).stdout
  name = f"tesla_tlssc_{source.replace('/', '_').replace('~', '_')}"
  spec = importlib.util.spec_from_loader(name, loader=None)
  mod = importlib.util.module_from_spec(spec)
  exec(compile(code, f"{source}:{CONTROLLER}", "exec"), mod.__dict__)
  return mod.TeslaTlsscController


# ---- scenarios --------------------------------------------------------------------------------------------------

@dataclass
class Frame:
  t: float
  light: int
  line: float | None   # world station of the stop line, None = no valid distance (raw passed through)
  raw: int = 255
  sm: int = 2
  ctype: int = 3
  v_light: int = 1


@dataclass
class Lead:
  x0: float                     # world station at t=0
  v: float = 0.0
  events: list = field(default_factory=list)  # [(t, accel, v_target)]: accelerate/brake toward v_target from t
  gone_t: float | None = None   # the lead turns off the road at this time


@dataclass
class Scenario:
  name: str
  v0: float
  v_set: float
  duration: float
  frames: list
  lead: Lead | None = None
  radar_sees_lead: bool = True
  p4_lead: bool = False         # relay the lead through the 0x5D9 reader too
  green_t: float | None = None
  a0: float = 0.0


def _decode(hex_payload):
  _ensure_imports()
  from openpilot.selfdrive.controls.lib.tesla_tl_shadow import decode_25d
  return decode_25d(bytes.fromhex(hex_payload))


def recorded(name: str, fixture: Path = FIXTURE) -> Scenario:
  # Interleaved CAN/carState events in the fixture can be a few ms out of order.
  rows = sorted(json.loads(fixture.read_text())["windows"][name], key=lambda r: r["t"])
  t0, x, last_t, frames, vmax = rows[0]["t"], 0.0, rows[0]["t"], [], 0.0
  green_t = None
  for r in rows:
    x += r["v"] * (r["t"] - last_t)
    last_t = r["t"]
    vmax = max(vmax, r["v"])
    if "tl" in r:
      f = _decode(r["tl"])
      d = f["dist"]
      line = x + d if d < 240 else None
      frames.append(Frame(r["t"] - t0, f["light"], line, d, f["sm"], f["ctype"], f["v_light"]))
      if green_t is None and f["light"] == GREEN and any(fr.light == RED for fr in frames):
        green_t = r["t"] - t0
  return Scenario(name, rows[0]["v"], max(vmax, rows[0]["v"]), rows[-1]["t"] - t0, frames,
                  green_t=green_t, a0=rows[0]["a"])


def synthetic_frames(timeline, line: float, until: float, hz: float = 4.0, sm: int = 2):
  """timeline [(t_from, light)] -> frames at hz with a fixed stop line."""
  frames, t = [], 0.0
  while t <= until:
    light = [lt for t_from, lt in timeline if t_from <= t][-1]
    frames.append(Frame(round(t, 3), light, line, sm=sm))
    t += 1.0 / hz
  return frames


def flashing(t_from: float, t_to: float, period: float = 1.0, dark: int = OFF):
  """GREEN/dark alternation (half a period each) from t_from, then YELLOW at t_to."""
  out, t = [], t_from
  while t < t_to:
    out += [(t, GREEN), (t + period / 2, dark)]
    t += period
  return out + [(t_to, YELLOW)]


def scenarios() -> dict[str, Scenario]:
  kph = 1 / 3.6
  s = {name: recorded(name) for name in json.loads(FIXTURE.read_text())["windows"]}
  # Counterfactual: steady red rather than the real window's contradictory green.
  s["late_steady_red_54m"] = Scenario("late_steady_red_54m", 14.44, 14.44, 15.0,
                                      synthetic_frames([(0.0, RED)], 54.0, 15.0, hz=20.0))
  # Steady 50 km/h, red seen at 130 m and held: coast first, then brake.
  s["red_50kph_from_130m"] = Scenario("red_50kph_from_130m", 50 * kph, 50 * kph, 25.0,
                                      synthetic_frames([(0.0, RED)], 130.0, 25.0))
  # 30 km/h, still accelerating toward 60 km/h, red seen at 70 m.
  s["red_accelerating_30kph"] = Scenario("red_accelerating_30kph", 30 * kph, 60 * kph, 20.0,
                                         synthetic_frames([(0.0, RED)], 70.0, 20.0), a0=1.0)
  # 30 km/h steady, red seen at 100 m: room to lift the throttle before braking starts.
  s["red_30kph_from_100m"] = Scenario("red_30kph_from_100m", 30 * kph, 30 * kph, 25.0,
                                      synthetic_frames([(0.0, RED)], 100.0, 25.0))
  # Flashing green that is comfortably stoppable: confirmed (third dark edge) ~88 m from the line at 50 km/h, as in
  # drive 000000d3 at 290.7 s.
  s["flash_green_stoppable"] = Scenario("flash_green_stoppable", 50 * kph, 50 * kph, 25.0,
                                        synthetic_frames([(0.0, GREEN)] + flashing(2.0, 5.0) + [(8.0, RED)],
                                                         150.0, 25.0, hz=10.0), green_t=None)
  # Same, the way this car reports it: the dark half of the flash comes as NONE (drive 000000d3 at 288-291 s).
  s["flash_green_none_stoppable"] = Scenario("flash_green_none_stoppable", 50 * kph, 50 * kph, 25.0,
                                             synthetic_frames([(0.0, GREEN)] + flashing(2.0, 5.0, dark=NONE) +
                                                              [(8.0, RED)], 150.0, 25.0, hz=10.0), green_t=None)
  # Flashing green too close to stop comfortably: starts ~25 m from the line at 50 km/h -> carry on through.
  s["flash_green_too_close"] = Scenario("flash_green_too_close", 50 * kph, 50 * kph, 8.0,
                                        synthetic_frames([(0.0, GREEN)] + flashing(1.0, 4.0) + [(7.0, RED)],
                                                         39.0, 8.0, hz=10.0))
  # Queue: red at 80 m, a car ahead braking to a stop ~22 m before the line, then crawling up after green.
  s["queue_behind_lead"] = Scenario("queue_behind_lead", 40 * kph, 40 * kph, 45.0,
                                    synthetic_frames([(0.0, RED), (30.0, GREEN)], 80.0, 45.0),
                                    lead=Lead(30.0, 30 * kph, [(0.0, -1.5, 0.0), (31.5, 1.2, 12.0)]), green_t=30.0)
  # Same queue, but the car ahead turns off at 5 s (~40 m before the line at ~25 km/h): the light must take over.
  s["queue_lead_turns_away"] = Scenario("queue_lead_turns_away", 40 * kph, 40 * kph, 25.0,
                                        synthetic_frames([(0.0, RED)], 80.0, 25.0),
                                        lead=Lead(30.0, 30 * kph, [(0.0, -1.5, 0.0)], gone_t=5.0))
  # Green at standstill with nobody ahead: the launch assist starts at once.
  s["green_no_lead"] = Scenario("green_no_lead", 0.0, 40 * kph, 8.0,
                                synthetic_frames([(0.0, RED), (4.0, GREEN)], 3.0, 8.0, sm=5), green_t=4.0)
  # Stopped at the line behind a car 4 m ahead; green at 6 s, the car ahead only moves off at 7.5 s.
  s["green_lead_moves_late"] = Scenario("green_lead_moves_late", 0.0, 40 * kph, 14.0,
                                        synthetic_frames([(0.0, RED), (6.0, GREEN)], 9.0, 14.0, sm=5),
                                        lead=Lead(4.0, 0.0, [(7.5, 1.5, 10.0)]), green_t=6.0)
  s["green_lead_moves_late_5d9_only"] = Scenario("green_lead_moves_late_5d9_only", 0.0, 40 * kph, 14.0,
                                                 synthetic_frames([(0.0, RED), (6.0, GREEN)], 9.0, 14.0, sm=5),
                                                 lead=Lead(4.0, 0.0, [(7.5, 1.5, 10.0)]), radar_sees_lead=False,
                                                 p4_lead=True, green_t=6.0)
  return s


# ---- simulation -------------------------------------------------------------------------------------------------

class _P4Lead:
  def __init__(self):
    self.value = None

  def get(self, now_ns=None):
    return self.value


def run(sc: Scenario, controller_cls, trace: bool = False) -> dict:
  ctl = controller_cls(dt=DT)
  ctl._refresh_enabled = lambda: True
  ctl._publish_ui_state = lambda *a, **k: None
  p4 = _P4Lead()
  if hasattr(ctl, "p4_lead"):
    ctl.p4_lead = p4
  cs = SimpleNamespace(gasPressed=False, brakePressed=False, aEgo=sc.a0, vEgo=sc.v0)
  lead_ns = SimpleNamespace(present=False, dRel=0.0, vLead=0.0, aLeadK=0.0)
  class SimInputs(dict):
    def all_checks(self, keys):
      return all(k in self.logMonoTime for k in keys)

  errors = SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
  sm = SimInputs({"carState": cs, "selfdriveState": SimpleNamespace(enabled=True),
        "controlsState": SimpleNamespace(forceDecel=False), "radarState": SimpleNamespace(leadOne=lead_ns, radarErrors=errors)})

  x, v, a_act, a_plan = 0.0, sc.v0, sc.a0, sc.a0
  pipe = deque([sc.a0] * int(round(ACT_DELAY_S / DT)))
  lead = None if sc.lead is None else SimpleNamespace(x=sc.lead.x0, v=sc.lead.v, a=0.0)
  frames = sorted(sc.frames, key=lambda f: f.t)
  fi, data, p4_next = 0, None, 0.0
  out = {"min_a": 0.0, "min_cmd": 0.0, "max_jerk": 0.0, "coast_s": 0.0, "coast_start_m": None, "brake_start_m": None,
         "stop_margin_m": None, "launch_t": None, "move_t": None, "queue_owned_s": 0.0, "gap_min_m": None,
         "crossed_red": False, "crossing_kph": None, "max_v_kph": v * 3.6, "max_jerk_t": None,
         "coast_min_cmd": None}
  rows, jerk_hist, t, active_line = [], deque(maxlen=5), 0.0, None
  was_braking = False
  out["last_brake_m"] = None
  steps = int(round(sc.duration / DT))
  for _ in range(steps):
    t = round(t + DT, 6)
    # lead car
    if lead is not None:
      for t_ev, acc, v_tgt in sc.lead.events:
        if t >= t_ev:
          lead.a = acc if (acc > 0 and lead.v < v_tgt) or (acc < 0 and lead.v > v_tgt) else 0.0
      lead.v = max(0.0, lead.v + lead.a * DT)
      lead.x += lead.v * DT
    if lead is not None and sc.lead.gone_t is not None and t >= sc.lead.gone_t:
      lead = None
    gap = (lead.x - x) if lead is not None else None
    if gap is not None:
      out["gap_min_m"] = gap if out["gap_min_m"] is None else min(out["gap_min_m"], gap)
    see = lead is not None and sc.radar_sees_lead and 0.0 < gap < 150.0
    lead_ns.present, lead_ns.dRel, lead_ns.vLead = see, (gap if see else 0.0), (lead.v if see else 0.0)
    if sc.p4_lead and lead is None:
      p4.value = None
    if sc.p4_lead and lead is not None and t >= p4_next:   # 0x5D9 mux 4 at ~1 Hz, 0.3 s late
      p4_next = t + 1.0
      p4.value = (gap, lead.v - v) if 0.0 < gap < 200.0 else None

    # 0x25D frames up to now
    while fi < len(frames) and frames[fi].t <= t:
      f = frames[fi]
      fi += 1
      # Past a line by more than a car length Tesla stops reporting it (the next point or nothing follows).
      passed = f.line is not None and f.line - x < -2.0
      if passed:
        data = {"ts": f.t, "sm": 0, "ctype": 0, "dist": 254., "light": NONE, "vL": 0}
        continue
      dist = f.raw if f.line is None else int(min(max(round(f.line - x), 0), 239))
      if f.line is not None:
        active_line = f.line
      data = {"ts": f.t, "sm": f.sm, "ctype": f.ctype, "dist": float(dist), "light": f.light, "vL": f.v_light,
              "ctrl_access": 0, "road_class": 0, "fused_lim_kph": 50.0}

    sm.logMonoTime = {"radarState": int((t-.01)*1e9)}
    cs.vEgo, cs.aEgo = v, a_act
    a_prev = a_plan
    if data is None:
      a_tl, stop_tl = 2.0, False
    else:
      a_tl, stop_tl = ctl.update(sm, v, a_prev, False, now=t, tlssc_data=data)

    a_cruise = max(-1.2, min(1.2, 0.8 * (sc.v_set - v)))
    a_lead = 9.0
    if lead is not None and gap is not None:
      s_star = 3.5 + v * 1.2 + v * (v - lead.v) / (2 * math.sqrt(1.5 * 2.0))
      a_lead = max(-3.5, min(1.5, 1.5 * (1 - (v / max(sc.v_set, 1.0)) ** 4 - (max(s_star, 0.1) / max(gap - 0.0, 0.1)) ** 2)))
    a_base = a_cruise
    if "allowed" in inspect.signature(ctl.launch_assist).parameters:
      # Refactored planner: the green boost never runs while the camera/radar reports a car ahead.
      launch_active, a_launch = ctl.launch_assist(v, a_cruise, allowed=not lead_ns.present, allow_rolling=True)
    else:
      launch_active, a_launch = ctl.launch_assist(v, a_cruise)
    if launch_active:
      a_base = max(a_base, a_launch)
      if out["launch_t"] is None:
        out["launch_t"] = t
    target = min(a_base, a_lead, a_tl)
    if stop_tl and v < 0.3:
      target = min(target, -0.5)
    a_plan = max(a_plan - PLAN_JERK * DT, min(a_plan + PLAN_JERK * DT, target))

    # actuator + vehicle
    pipe.append(a_plan)
    a_del = pipe.popleft()
    a_act += (a_del - a_act) * DT / ACT_TAU_S
    if v <= 0.0 and a_act < 0.0:
      a_act = 0.0 if a_del <= 0.0 else a_act
    x_prev = x
    v_new = max(0.0, v + a_act * DT)
    x += 0.5 * (v + v_new) * DT
    v = v_new

    # metrics
    jerk_hist.append(a_act if v > 0.3 else None)  # the point-mass clamp at standstill is not a real jerk
    if len(jerk_hist) == jerk_hist.maxlen and None not in jerk_hist:
      jerk = abs(jerk_hist[-1] - jerk_hist[0]) / (DT * (len(jerk_hist) - 1))
      if jerk > out["max_jerk"]:
        out["max_jerk"], out["max_jerk_t"] = jerk, t
    out["min_a"] = min(out["min_a"], a_act)
    out["min_cmd"] = min(out["min_cmd"], a_tl)
    out["max_v_kph"] = max(out["max_v_kph"], v * 3.6)
    coasting = getattr(ctl, "coasting", False)
    if coasting:
      out["coast_s"] += DT
      out["coast_min_cmd"] = a_tl if out["coast_min_cmd"] is None else min(out["coast_min_cmd"], a_tl)
      if out["coast_start_m"] is None and active_line is not None:
        out["coast_start_m"] = active_line - x
    if ctl.braking and not was_braking and active_line is not None:
      out["last_brake_m"] = active_line - x
      if out["brake_start_m"] is None:
        out["brake_start_m"] = active_line - x
    was_braking = ctl.braking
    if getattr(ctl, "queue_owned", False):
      out["queue_owned_s"] += DT
    if v < 0.05 and out["stop_margin_m"] is None and active_line is not None and t > 0.5 and ctl.red_active:
      out["stop_margin_m"] = active_line - x
    if active_line is not None and x_prev <= active_line < x and data:
      if data["light"] == RED:
        out["crossed_red"] = True
      if ctl.red_active and out["crossing_kph"] is None:
        out["crossing_kph"] = v * 3.6
    if sc.green_t is not None and t >= sc.green_t and v > 0.5 and out["move_t"] is None:
      out["move_t"] = t
    if trace:
      rows.append(f"{t:6.2f} x={x:7.2f} v={v * 3.6:5.1f} a={a_act:+.2f} tl={a_tl:+.2f} stop={int(stop_tl)} "
                  f"light={data['light'] if data else '-'} d={data['dist'] if data else '-':>5} "
                  f"brk={int(ctl.braking)} coast={int(coasting)} queue={int(getattr(ctl, 'queue_owned', False))} "
                  f"sid={getattr(ctl, 'session_id', '-')} gap={'' if gap is None else f'{gap:.1f}'} launch={int(launch_active)}")
  out["final_line_m"] = None if active_line is None else active_line - x
  if sc.green_t is not None:
    for k in ("launch_t", "move_t"):
      out[k] = None if out[k] is None else round(out[k] - sc.green_t, 2)
  out["rows"] = rows
  return out


def fmt(v, nd=2):
  return "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))


def compare(base_source="HEAD"):
  new_cls, old_cls = load_controller(), load_controller(base_source)
  cols = ("min_a", "max_jerk", "coast_s", "coast_start_m", "brake_start_m", "stop_margin_m", "queue_owned_s",
          "gap_min_m", "launch_t", "move_t", "crossed_red", "crossing_kph", "last_brake_m")
  print(f"{'scenario':32s} {'ctl':4s} " + " ".join(f"{c:>13s}" for c in cols))
  results = {}
  for name, sc in scenarios().items():
    for label, cls in (("old", old_cls), ("new", new_cls)):
      r = run(sc, cls)
      results[(name, label)] = r
      print(f"{name:32s} {label:4s} " + " ".join(f"{fmt(r[c]):>13s}" for c in cols))
  return results


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--base", default="HEAD", help="git revision of the baseline controller")
  ap.add_argument("--trace", help="print every step of one scenario with the working controller")
  args = ap.parse_args()
  if args.trace:
    r = run(scenarios()[args.trace], load_controller(), trace=True)
    print("\n".join(r["rows"]))
  else:
    compare(args.base)


if __name__ == "__main__":
  main()
