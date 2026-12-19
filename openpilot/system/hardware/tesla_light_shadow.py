"""Read-only light/queue diagnostics independent of the optional P4 daemon."""
import json
import math
from pathlib import Path
import re
import shutil
import time

from openpilot.selfdrive.controls.lib.tesla_custom_config import TLSSC_BRAKE_PROFILES, load_config, tlssc_can_time
from openpilot.selfdrive.controls.lib.tesla_p4_lead import Reader
from openpilot.selfdrive.controls.lib.tesla_signal import read_tlssc_shm
from openpilot.selfdrive.controls.lib.tesla_tl_shadow import TrafficShadow, required_stop_distance

ROOT = Path("/data/tl_shadow")
SERVICES = ("carState", "modelV2", "radarState", "carControl", "longitudinalPlan", "carParams")


class LightReview:
  def __init__(self, level=2, delay=.15):
    self.profile = TLSSC_BRAKE_PROFILES[level]
    self.delay = delay
    self.track = TrafficShadow(max(2.6, -self.profile["a_min"]), max(2.5, self.profile["j_urgent"]), delay)
    self.last_frame = self.last_motion = -10.
    self.lead_since = self.prev_lead = None
    self.pending = None

  def sample(self, t, v, a, data, model, radar, p4):
    if not all(math.isfinite(x) for x in (t, v, a)) or t <= self.last_motion:
      return None
    if t-self.last_motion > .35:
      self.track = TrafficShadow(self.track.brake, self.track.jerk, self.delay)
      self.pending = self.lead_since = self.prev_lead = None
    self.last_motion = t
    # Keep the approach ID through a nearby STOP/NONE with a visible line (e1).
    # This extends the geometric track only, never a green or red confirmation.
    self.track.motion(t, v, a)
    lead = radar[0] if radar else None
    if not lead or not (0 < lead[0] < 200 and math.isfinite(lead[1])):
      lead = self.lead_since = None
    elif self.prev_lead is None or abs(lead[0]-self.prev_lead) > 3.:
      self.lead_since = t
    self.prev_lead = lead[0] if lead else None
    ts = data.get("ts", 0.)
    if not isinstance(ts, (float, int)) or not 0 < ts or not -.05 <= t-ts <= 1.1 or ts <= self.last_frame:
      return None
    d, kind, color = data.get("dist"), data.get("ctype"), data.get("light")
    if not isinstance(d, (float, int)) or not 0 <= d <= 255 or not isinstance(color, int) or color not in range(8):
      return None
    if ts-self.last_frame > 1.1:
      self.track.red_since = self.track.green_since = self.pending = None
    self.last_frame = ts
    before = self.track.session
    if (before and kind == 2 and color == 0 and data.get("vLn") and 0 <= d <= 20
        and self.track.tracker.remaining is not None and abs(self.track.tracker.remaining-d) < 6):
      self.track.evidence_t = ts
    valid = kind == 3 and d < 240 and data.get("vL") == 1
    # Only explicit OFF can establish a dark phase here. NONE means unavailable.
    if color == 0 or kind != 3 or d >= 240:
      self.track.flash.reset()
    observed = color if valid or (color == 4 and kind == 3 and d < 240) else 0
    if observed == 0:
      self.track.green_since = None
    row = self.track.frame(ts, dict(light=observed, ctype=kind, dist=d))
    if before is not self.track.session:
      self.pending = None
    if self.track.session and not hasattr(self.track.session, "uid"):
      self.track.session.uid = round(ts*1e9)
    session = self.track.session or before
    row.update(session_ns=getattr(session, "uid", None), raw_color=color, ctype=kind, v=v, a=a,
               model=model, radar=radar, p4=p4, delay=self.delay)
    # Action disagreement is not a visual colour classification. Keep both
    # signals so a later camera annotation can be joined on the CAN timestamp.
    row["can_ts"] = ts
    row["action_conflict"] = None
    if model and valid:
      if observed == 2 and model[0]:
        row["action_conflict"] = "green_model_stop"
      elif observed == 1 and not model[0] and model[1] > .15:
        row["action_conflict"] = "red_model_accel"
    if session:
      if not hasattr(session, "lead_move_t") and lead and lead[1] < .3 and v < .3:
        session.waiting_lead = self.lead_since
      if (lead and lead[1] >= .7 and getattr(session, "waiting_lead", None) == self.lead_since
          and not hasattr(session, "lead_move_t")):
        session.lead_move_t = t
      row.update(green_t=session.green_t, lead_move_t=getattr(session, "lead_move_t", None), ego_move_t=session.go_t)
    rem = row["fused"]
    onset = required_stop_distance(v, a, self.delay, -self.profile["a_onset"], self.profile["j_comfort"])
    target = rem-2.5 if rem is not None else None
    queue = bool(lead and t-self.lead_since >= .5 and target is not None and
                 lead[0]+max(0., lead[1])**2/4 < target and target > max(5., row["need_m"] or 0.))
    row["owner"] = ("none" if not session else "unknown" if radar is None or target is None
                    else "queue" if queue else "line")
    row["p4_hold"] = None if not p4 else 0 < p4[0] < 10 and v+p4[1] < .5
    row["coast"] = bool(self.track.session and observed == 1 and target is not None and not queue
                        and v > 1 and onset < target <= onset+2*v and row["event"] == "fuse")
    row["coast_model_a"] = min(0., model[1]) if row["coast"] and model else None
    # Keep the actual observations behind a possible stale stop. This never releases a car.
    far = kind in (2, 3) and 45 < d < self.profile["max_dist"]
    vanished = kind == 0 and d in (254, 255)
    reason = None
    if self.track.session and abs(v) < .1 and color == 0:
      if not (far or vanished):
        reason = "near_model_stop" if model and model[0] else "near_or_uncertain"
      elif not model or model[0] or model[1] < .15:
        reason = "model_stop_or_unknown"
      elif radar is None or radar[1] or (lead and lead[0] < 10 and lead[1] < .5) or row["p4_hold"]:
        reason = "lead_or_unknown"
      else:
        if not self.pending or self.pending[1] != kind or abs(d-self.pending[2]) > 6:
          self.pending = (ts, kind, d)
        reason = "persistent_loss" if ts-self.pending[0] >= 2. else "waiting"
    if reason not in ("waiting", "persistent_loss"):
      self.pending = None
    row["loss"] = reason
    self.track.closed.clear()  # summaries are already handled by the P4 logger
    return row


def snapshot(sm, review, reader):
  now = time.monotonic_ns()
  def fresh(k):
    return sm.valid[k] and 0 <= now-sm.logMonoTime[k] <= 150_000_000

  cs = sm["carState"]
  if not fresh("carState") or not cs.canValid or str(cs.gearShifter) != "drive":
    return None
  r = sm["radarState"]
  e = r.radarErrors
  radar = None
  if fresh("radarState") and not (e.canError or e.radarFault or e.wrongConfig or e.radarUnavailableTemporary):
    radar = [(l.dRel, l.vLead) if l.present else None for l in (r.leadOne, r.leadTwo)]
    if any(l and (not all(map(math.isfinite, l)) or l[0] <= 0) for l in radar):
      radar = None
  act = sm["modelV2"].action
  model = (act.shouldStop, act.desiredAcceleration) if fresh("modelV2") and math.isfinite(act.desiredAcceleration) else None
  p4 = reader.get()
  row = review.sample(tlssc_can_time(), cs.vEgo, cs.aEgo, read_tlssc_shm() or {}, model, radar,
                      p4 if p4 and all(map(math.isfinite, p4)) else None)
  if row:
    plan = sm["longitudinalPlan"]
    row.update(gas=cs.gasPressed, brake=cs.brakePressed, active=sm["carControl"].longActive if fresh("carControl") else None,
               plan=(plan.shouldStop, plan.aTarget) if fresh("longitudinalPlan") and math.isfinite(plan.aTarget) else None)
  return row


def segment(root, route):
  root.mkdir(mode=0o700, parents=True, exist_ok=True)
  if not re.fullmatch(r"[a-zA-Z0-9_-]{1,96}", route) or shutil.disk_usage(root).free < 2*1024**3:
    raise ValueError("invalid route or low space")
  files = sorted(root.glob("light-*.jsonl"), key=lambda p: p.stat().st_mtime_ns)
  for f in files[:-239]:
    f.unlink()
  return (root / f"light-{route}-{time.monotonic_ns()}.jsonl").open("x")


def main():
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  params = Params()
  sm = messaging.SubMaster(list(SERVICES), poll="modelV2")
  reader = Reader()
  route = None
  while True:
    current = params.get("CurrentRoute")
    if not current:
      time.sleep(.25)
      continue
    if current != route:
      route = current
      review = LightReview(load_config()["brake_level"])
    try:
      with segment(ROOT, route.decode() if isinstance(route, bytes) else route) as out:
        start = flush = time.monotonic()
        while time.monotonic()-start < 60:
          sm.update(250)
          if sm.updated["carParams"] and sm.valid["carParams"]:
            delay = sm["carParams"].longitudinalActuatorDelay
            if 0 < delay <= 1:
              review.delay = review.track.delay = delay
          row = snapshot(sm, review, reader)
          if row:
            out.write(json.dumps(row, allow_nan=False, separators=(",", ":"))+"\n")
          if time.monotonic()-flush >= 1:
            out.flush()
            flush = time.monotonic()
            if params.get("CurrentRoute") != route:
              break
    except (OSError, ValueError) as exc:
      print("Light shadow paused", exc, flush=True)
      time.sleep(5)


if __name__ == "__main__":
  main()
