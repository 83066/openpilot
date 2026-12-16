"""Passive stop and departure events. All event times in seconds on the CAN boot clock."""
from collections import deque
import math
import time

from openpilot.selfdrive.controls.lib.tesla_custom_config import TLSSC_BRAKE_PROFILES, load_config
from openpilot.selfdrive.controls.lib.tesla_signal import SignalHistory, SHM_STALE_S, read_tlssc_shm, stop_envelope


class SignalReview:
  def __init__(self):
    self.history = SignalHistory()
    self.odometry = deque(maxlen=64)
    self.line_ref = self.disagreement = None
    self.model_since = self.model_last = self.line_since = self.line_last = None
    self.risk_logged = 0
    self.samples = deque(maxlen=64)
    self.last = self.last_red = self.last_frame = -100.
    self.color = 0
    self.still = self.stop = self.green = self.lead = None
    self.lead_since = self.ego_since = None
    self.kind = "unknown"
    self.gap = None
    self.reversed = False

  def sample(self, sm, boot_ns):
    mono = time.monotonic_ns()

    def valid(key):
      return sm.valid[key] and 0 <= mono - sm.logMonoTime[key] <= 150_000_000

    cs = sm["carState"]
    if not valid("carState") or not cs.canValid or str(cs.gearShifter) != "drive":
      self.__init__()
      return []
    t = (boot_ns - (mono - sm.logMonoTime["carState"])) * 1e-9
    radar = sm["radarState"]
    e = radar.radarErrors
    lead = radar.leadOne
    radar_ok = valid("radarState") and not (e.canError or e.radarFault or e.wrongConfig or e.radarUnavailableTemporary)
    obj = None
    if radar_ok:
      if not lead.present:
        obj = () if not radar.leadTwo.present else None
      elif math.isfinite(lead.dRel) and math.isfinite(lead.vLead) and lead.dRel > 0:
        obj = (lead.dRel, lead.vLead)
    active = bool(sm["carControl"].longActive) if valid("carControl") else None
    model = None
    if valid("modelV2"):
      action = sm["modelV2"].action
      if math.isfinite(action.desiredAcceleration):
        model = ((boot_ns - (mono - sm.logMonoTime["modelV2"])) * 1e-9,
                 action.desiredAcceleration, bool(action.shouldStop))
    return self.update(t, cs.vEgo, cs.aEgo, obj, read_tlssc_shm() or {}, active, model)

  def update(self, t, v, a, obj, data, active=None, model=None):
    if t <= self.last or not math.isfinite(v) or not math.isfinite(a) or v < -.1:
      return []
    v = max(v, 0.)  # filtered wheel speed fluctuates slightly below zero at rest
    if t - self.last > .35:
      self.__init__()
    position = 0.
    if self.odometry:
      _, speed, position = self.odometry[-1]
      position += (speed+v)*.5*(t-self.last)
    self.odometry.append((t, v, position))
    self.last = t
    rows = []

    def emit(event, **fields):
      rows.append(dict(event=event, t=t, long_active=active, v=v, direction="unknown", **fields))

    # A sustained model slowdown is context only. It could be caused by a bend or a lead.
    if model is not None and not -.15 <= t-model[0] <= .15:
      model = None
    if model is None or model[1] > -.3:
      self.model_since = self.model_last = None
    elif self.model_last is None or model[0] > self.model_last:
      if self.model_last is None or model[0]-self.model_last > .25:
        self.model_since = model[0]
      self.model_last = model[0]

    ts, dist = data.get("ts"), data.get("dist")
    ok = (all(isinstance(x, (int, float)) and math.isfinite(x) for x in (ts, dist))
          and ts > 0 and -.15 <= t-ts <= SHM_STALE_S and 0 <= dist < 255 and data.get("ctype") == 3 and data.get("vL") == 1)
    color = data.get("light") if ok else 0
    # Distinguish a model request from evidence of lamp colour. Never assign a lane here.
    slow = self.model_since is not None and self.model_last-self.model_since >= .2
    reason = None
    if ok and ts >= self.last_frame and model and abs(model[0]-ts) <= .55 and v > 1.:
      if color == 2 and (slow or model[2]):
        reason = "green_model_stop" if model[2] else "green_model_slow"
      elif color == 1 and model[1] > .1 and not model[2]:
        reason = "red_model_accel"
    if reason and reason != self.disagreement:
      emit("signal_model_conflict", source=ts, model_ts=model[0], reason=reason, dist=dist,
           model_a=model[1], ego_a=a, radar_valid=obj is not None, lead_m=obj[0] if obj else None)
    self.disagreement = reason
    if not ok or ts < self.last_frame:
      self.line_ref = None
      self.line_since = self.line_last = None
    if ok and ts > self.last_frame:
      # Compare two distinct source timestamps, not two logger ticks reading the same frame.
      residual = None
      if ts >= self.odometry[0][0]:
        pos = position + v*(ts-t)
        for stamp, speed, x in reversed(self.odometry):
          if stamp <= ts:
            pos = x + speed*(ts-stamp)
            break
        if self.line_ref and ts-self.line_ref[0] <= SHM_STALE_S:
          _, old_dist, old_pos = self.line_ref
          traveled = pos-old_pos
          residual = dist-old_dist+traveled
          if abs(residual) >= 4.:
            emit("line_discontinuity", source=ts, dist=dist, prev_m=old_dist, traveled_m=round(traveled, 2),
                 residual_m=round(residual, 2), vision_line=bool(data.get("vLn")))
            self.line_since = self.line_last = None
        self.line_ref = ts, dist, pos
      else:
        self.line_ref = None
      if data.get("vLn") == 1:
        if self.line_last is None or ts-self.line_last > SHM_STALE_S:
          self.line_since = ts
        self.line_last = ts
      else:
        self.line_since = self.line_last = None
      previous = self.history.reason
      conflict = self.history.observe(ts, color, dist)
      if color != self.color or conflict != previous or ts-self.last_frame > SHM_STALE_S:
        emit("signal", source=ts, color=color, dist=dist, conflict=conflict)
      if color == 1:
        first = self.color != 1 or ts-self.last_red > SHM_STALE_S
        if first:
          self.level = load_config()["brake_level"]
          self.risk_logged = 0
        # Recheck even if the light stays red. This is a hypothetical fresh application
        # from zero acceleration, not an estimate of where a braking car actually stops.
        budget = stop_envelope(v, dist, max(0., t-ts), TLSSC_BRAKE_PROFILES[self.level])
        # Stress scenario only. 300 ms is not a measured vehicle delay.
        delayed_margin = round(budget["margin_m"] - .30*v, 3)
        risk = 3 if budget["margin_m"] < 0 else 2 if delayed_margin < 0 else int(budget["risk"] == "buffer")
        if first or (risk > self.risk_logged and v > 1.):
          emit("red_budget", source=ts, dist=dist, level=self.level, first=first, conflict=conflict,
               margin_300ms_m=delayed_margin, ego_a=a, lead_m=obj[0] if obj else None,
               line_residual_m=round(residual, 2) if residual is not None else None,
               model_a=model[1] if model else None,
               model_stop=model[2] if model else None,
               model_slow_before_s=round(ts-self.model_since, 3) if self.model_since is not None
               and self.model_last-self.model_since >= .2 and ts >= self.model_since else None,
               line_before_s=round(ts-self.line_since, 3) if self.line_since is not None else None, **budget)
          self.risk_logged = risk
        self.last_red = ts
      if color == 2 and self.green is None and ts-self.last_red < 6:
        self.green = ts
      if color == 1 and self.green is not None:
        if self.still is not None:
          self.reversed = True
        else:
          self.green = None
      self.color, self.last_frame = color, ts
    if t-self.last_frame > SHM_STALE_S:
      self.color = 0
    if v <= 3. and self.still is None:
      self.samples.append((t, a, obj))
    while self.samples and t-self.samples[0][0] > 3.:
      self.samples.popleft()
    if not self.stop:
      if v > .1:
        self.still = None
        return rows
      if self.still is None:
        self.still = t
      if t-self.still < .3:
        return rows
      self.stop = self.still
      if self.green is not None and self.green < self.stop-1:
        self.green = None
      recent = [o for stamp, _, o in self.samples if self.stop-stamp <= .6]
      if len(recent) >= 3 and all(o and o[0] <= 15 and abs(o[1]) < 1 for o in recent):
        self.kind, self.gap = "queue", recent[-1][0]
      elif len(recent) >= 3 and all(o == () for o in recent) and color == 1 and dist <= 8:
        self.kind = "first_candidate"
      acc = [x for _, x, _ in self.samples]
      jerk = []
      samples = list(self.samples)
      for i, (stamp, x, _) in enumerate(samples):
        for prev, y, _ in reversed(samples[:i]):
          if stamp-prev >= .18:
            if stamp-prev <= .35:
              jerk.append(abs(x-y)/(stamp-prev))
            break
      emit("stop", stop=self.stop, kind=self.kind, gap=self.gap, dist=dist if ok else None,
           min_a=min(acc, default=None), mean_a=sum(acc)/len(acc) if acc else None, peak_abs_jerk=max(jerk, default=None),
           samples=len(acc))
    if self.gap is not None and self.lead is None:
      if not obj or abs(obj[0]-self.gap) > 2.:
        self.gap = None  # lost track, do not time a replacement
      else:
        opening = obj[1] > .3
        self.gap = obj[0]
        self.lead_since = (self.lead_since or t) if opening else None
        if opening and t-self.lead_since >= .2:
          self.lead = self.lead_since
          emit("lead_move", stop=self.stop, lead=self.lead, green=self.green)
    self.ego_since = (self.ego_since or t) if v > .3 else None
    if self.ego_since and t-self.ego_since >= .2:
      emit("departure", green_reversed=self.reversed, kind=self.kind, stop=self.stop, green=self.green, lead=self.lead, ego=self.ego_since,
           green_to_lead=self.lead-self.green if self.lead and self.green else None,
           green_to_ego=self.ego_since-self.green if self.green else None,
           lead_to_ego=self.ego_since-self.lead if self.lead else None)
      self.still = self.stop = self.lead = self.green = self.ego_since = self.lead_since = self.gap = None
      self.kind = "unknown"
      self.reversed = False
      self.samples.clear()
    return rows
