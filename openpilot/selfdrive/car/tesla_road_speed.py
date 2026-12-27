"""Tesla full-control speed cap and feedback-gated stock cruise synchronization."""
import math
import time
from types import SimpleNamespace

from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP, TeslaSafetyFlagsSP
from openpilot.system.hardware import road_speed_control as road


class RoadSpeed:
  def __init__(self, cp_sp, params):
    from openpilot.cereal import messaging
    from openpilot.common.gps import get_gps_location_service
    self.gps = get_gps_location_service(params)
    self.maps = messaging.SubMaster(["liveMapDataSP", self.gps])
    cfg = road.config()
    self.has_bus = bool(cp_sp.flags & TeslaFlagsSP.SPEED_WHEEL)
    self.sync = cfg["enabled"] and cfg["sync"] and self.has_bus
    if self.sync:
      cp_sp.safetyParam |= TeslaSafetyFlagsSP.SPEED_WHEEL
    self.settings = cfg, {}, time.monotonic_ns()
    self.next_map = self.last_tx = 0
    self.reset()

  def reset(self):
    self.can = road.TeslaCAN()
    self.policy = road.SpeedPolicy()
    self.row = {}
    self.pending = None
    self.sync_fault = self.automatic_setting = False
    self.panda_ready = False
    self.planner_limit = 0.
    self.blocked_count = None
    self.feedback_ns = 0
    self.feedback_status = "idle"
    self.preview_start = self.preview_limit = None
    self.active = False
    self.cap = 0.

  def refresh(self):
    # Only the params thread touches files. STATUS is diagnostic only.
    row = self.row
    cfg = road.config()
    if self.settings[0]["enabled"] and not cfg["enabled"] and road.read(road.CONFIG).get("enabled") is not False:
      return  # unreadable config: age out the snapshot without lifting the last cap
    self.settings = cfg, road.read(road.CONFIRM) if row.get("token") else {}, time.monotonic_ns()
    if row and cfg["enabled"]:
      try:
        road.write(road.STATUS, row)
      except (OSError, ValueError, TypeError):
        pass

  def check_sync(self, sm, now, cfg):
    self.panda_ready = False
    self.planner_limit = 0.
    self.plan_target = self.plan_accel = None
    self.plan_source = None
    if sm.all_checks(["longitudinalPlanSP"]) and road.recent(now, sm.logMonoTime["longitudinalPlanSP"], .15):
      plan = sm["longitudinalPlanSP"]
      value = getattr(plan, "vTarget", None)
      if value is not None and 0 <= value <= 200 / 3.6:
        self.plan_target = round(value * 3.6, 1)
      self.plan_source = str(getattr(plan, "longitudinalPlanSource", ""))
      self.plan_accel = getattr(plan, "aTarget", None)
      ceiling = getattr(plan, "roadSpeedCeilingKph", 0.)
      if 0. < ceiling <= 130.:
        self.planner_limit = ceiling
    if not cfg["sync"]:
      return "disabled"
    if not self.has_bus:
      return "bus"
    if not self.sync:
      return "restart"
    if self.sync_fault:
      return "fault"
    if not (sm.all_checks(["pandaStates"]) and road.recent(now, sm.logMonoTime["pandaStates"], .35) and sm["pandaStates"]):
      return "offline"
    ps = sm["pandaStates"][0]
    if ps.safetyModel != "tesla" or not (ps.safetyParam & 1):
      return "mode"
    if not getattr(ps, "teslaCapabilitiesKnown", False):
      reader = getattr(ps, "teslaCapabilityReader", None)
      return "unknown" if reader is None else "h7_legacy" if reader else "pandad_legacy"
    if not ps.teslaLongConfigured:
      return "no_long"
    if not ps.teslaWheelConfigured:
      return "firmware"
    if self.blocked_count is not None and ps.safetyTxBlocked != self.blocked_count and self.pending:
      self.sync_fault = True
      return "fault"
    self.blocked_count = ps.safetyTxBlocked
    if (not ps.controlsAllowedLongitudinal or ps.safetyRxChecksInvalid or ps.heartbeatLost or
        ps.faultStatus != "none" or ps.powerSaveEnabled or ps.hardfaultReset or ps.nmiReset):
      return "locked"
    self.panda_ready = True
    if not self.can.metric:
      return "units"
    if not road.recent(now, self.can.wheel_ns, .25) or not road.recent(now, self.can.units_ns, .25):
      return "stale"
    return "ready"

  def update(self, packets, cs, sm, lateral_only):
    now = time.monotonic_ns()
    cfg, confirm, stamp = self.settings
    if not cfg["enabled"]:
      if self.row:
        self.reset()
      return 0.
    if now >= self.next_map:
      self.maps.update(0)
      self.next_map = now + 100_000_000
    cc = sm["carControl"]
    valid = sm.all_checks(["carControl"]) and road.recent(now, sm.logMonoTime["carControl"], .15)
    engaged = valid and cc.enabled and cc.longActive and not lateral_only and not cc.cruiseControl.cancel
    # A transient brake, lateral-only control or stale target is not a new session.
    if valid and not cc.enabled and (self.policy.last_set is not None or self.sync_fault):
      self.reset()
    for ts, frames in packets:
      for addr, data, bus in frames:
        if (addr == 646 and bus == 0) or (addr == 923 and bus == 2) or (addr == 962 and bus == 1):
          frame = SimpleNamespace(address=addr, dat=data, src=bus)
          self.can.observe(SimpleNamespace(can=(frame,), logMonoTime=ts, valid=cs.canValid))
    sync_state = self.check_sync(sm, now, cfg)
    return self.resolve(now, cs, cfg, confirm, engaged, valid and road.recent(now, stamp, .5), sync_state, cc)

  def resolve(self, now, cs, cfg, confirm, engaged, healthy, sync_state, cc):
    active = engaged and healthy and cs.canValid and not cs.gasPressed and not cs.brakePressed
    self.automatic_setting = False
    if self.pending:
      sent, before, direction = self.pending
      if self.can.tick_ns >= sent:
        self.policy.manual = True
        self.feedback_status = "manual"
        self.pending = None
      elif not active or not self.panda_ready or not self.can.metric or not road.recent(now, sent, 1.2):
        self.feedback_status = "timeout" if not road.recent(now, sent, 1.2) else "interrupted"
        self.sync_fault = True
        self.pending = None
      elif self.can.units_ns > sent and road.recent(now, self.can.units_ns, .25):
        # Raw and processed setpoints may arrive in separate cycles. Never retransmit a pending step.
        expected = before + direction
        cruise = cs.cruiseState.speed * 3.6
        setting = round(cs.vCruise) if 0 < cs.vCruise <= 200 else None
        stock = self.can.stock_setting
        if (setting not in (before, expected) or stock not in (before, expected) or
            not (abs(cruise - expected) < .1 or abs(cruise - before) < .1)):
          self.sync_fault = True
          self.feedback_status = "mismatch"
          self.pending = None
        elif setting == expected and stock == expected and abs(cruise - expected) < .1:
          self.policy.acknowledge_setting(expected, direction)
          self.feedback_ns = now
          self.feedback_status = "recovered" if self.feedback_status == "partial" else "ok"
          self.pending = None
        elif setting == expected or stock == expected or abs(cruise - expected) < .1:
          self.feedback_status = "partial"
          self.policy.last_set = setting

    # A missing or inconsistent acknowledgement is not a driver override.
    # Keep lower caps and accept new reductions until the next engagement.
    effective = cfg
    if self.sync_fault and cfg["mode"] != 0:
      effective = dict(cfg, mode=1, sync=False)
      if active and 0 < cs.vCruise <= 200 and self.policy.current is not None:
        self.policy.last_set = round(cs.vCruise)
        self.policy.current = min(self.policy.current, self.policy.last_set)
    row = road.sample(self.maps, self.gps, now, self.can, self.policy, effective, live=(cs, healthy, active, confirm),
                      sync_pending=self.pending is not None)
    self.active = active and row["set_kph"] is not None
    if self.active or cfg["mode"] == 0 or (not engaged and healthy):
      self.cap = float(row["target"] or 0.)
    self.automatic_setting = (self.active and not self.policy.manual and
                              (self.pending is not None or road.recent(now, self.feedback_ns, .2)))
    # Driver holds suppress automation except a confirmed overshoot. Only
    # correct the excess, never chase a lower planner or preview target.
    ceiling = row["effective_limit"]
    correction = (self.active and self.policy.manual and ceiling is not None and
                  self.policy.confirmed_limit == ceiling and row["car"] and not row["conflict"] and
                  row["set_kph"] > ceiling and row["target"] is not None and row["target"] <= ceiling and
                  not self.policy.tracked and self.policy.feedback is None and
                  now - self.can.last_scroll_ns >= 600_000_000)
    if self.sync_fault:
      sync_state = "fault"
    elif self.pending:
      sync_state = "pending"
    elif sync_state == "ready":
      if not self.active or cfg["mode"] == 0:
        sync_state = "idle"
      elif self.policy.manual and not correction:
        sync_state = "manual"
      elif row["target"] > row["set_kph"] and self.planner_limit < row["set_kph"] + 1:
        sync_state = "limited"
      elif not self.can.template:
        sync_state = "neutral"
    preview = row["ahead"] if self.active and road.active_preview(row) else None
    if preview != self.preview_limit or not road.recent(now, self.row.get("ns"), .6):
      self.preview_start, self.preview_limit = now, preview
    start = self.policy.since if row["state"] == "stable" else self.preview_start
    stock = self.can.stock_setting if road.recent(now, self.can.units_ns, .25) else None
    reason = row["state"]
    if self.active and row["target"] is not None:
      if self.plan_target is None:
        reason = "plan_stale"
      elif self.plan_target + .5 < min(row["target"], row["set_kph"]):
        reason = self.plan_source if self.plan_source in ("sccMap", "sccVision", "speedLimitAssist") else "lower"
      elif self.policy.manual:
        reason = "manual"
      elif row["target"] > row["set_kph"]:
        reason = "braking" if not self._raise_allowed(cc) else "setpoint"
      elif row["target"] == cfg["maximum"] and (row["effective_limit"] or 0) > cfg["maximum"]:
        reason = "maximum"
    self.row = dict(row, correction=bool(correction), cfg=cfg, sync_state=sync_state, planner_limit=self.planner_limit, feedback_status=self.feedback_status,
                    stock_kph=stock, plan_kph=self.plan_target, reason=reason,
                    preview_shortfall_m=round(road.preview_shortfall_m(row), 1) if self.active else 0.,
                    warning=road.short_notice(row, self.active, cfg, (now - start) * 1e-9))
    return self.cap

  def verified_sign(self):
    r = self.row
    if (self.active and r and r["source"] in ("car", "both") and not r["conflict"] and r["car"]
        and not r["tracking"] and not r["preview_hold"] and not self.sync_fault
        and self.cap == self.policy.confirmed_limit == r["effective_limit"] and r["car"] <= self.cap <= r["car"] + road.MAX_OFFSET_KPH):
      return float(r["car"])
    return 0.

  def ahead_distance(self):
    return float(self.row["distance"]) if self.active and road.active_preview(self.row) else 0.

  def _raise_allowed(self, cc):
    return (self.plan_target is not None and self.plan_target > 0. and self.can.stock_setting is not None and self.plan_target + .5 >= self.can.stock_setting
            and self.plan_accel is not None and math.isfinite(self.plan_accel) and self.plan_accel >= 0.
            and math.isfinite(cc.actuators.accel) and cc.actuators.accel >= 0.
            and not getattr(cc.cruiseControl, "override", False))

  def append_tick(self, sends, cs, cc):
    now = time.monotonic_ns()
    row, can = self.row, self.can
    if not (self.active and self.sync and self.panda_ready and row["sync_state"] == "ready" and self.pending is None and
            (row["correction"] or row["state"] in ("up", "down", "ahead", "hold")) and not row["conflict"] and
            road.recent(now, row["ns"], .05) and now - self.last_tx >= 500_000_000 and
            can.metric and can.template and road.recent(now, can.wheel_ns, .25) and road.recent(now, can.units_ns, .25) and
            cs.cruiseState.enabled and cs.vEgo > 1 and cc.enabled and cc.longActive and not cc.cruiseControl.cancel):
      return
    # Same cycle as an active DAS_control, never during standby, cancel or stock AP ownership.
    if not any(a == 0x2B9 and b == 0 and d[1] >> 4 == 4 for a, d, b in sends):
      return
    current, target = row["set_kph"], row["target"]
    if row["correction"]:
      target = row["effective_limit"]
      if current <= target:
        return
    if current == target or current < 30 or not 30 <= target <= 130 or can.stock_setting != current:
      return
    if not abs(cs.cruiseState.speed * 3.6 - current) < .1:
      return
    direction = 1 if target > current else -1
    if direction < 0 and now - can.last_scroll_ns < 600_000_000:
      return
    if direction > 0 and now - self.last_tx < road.UP_INTERVAL_NS[row["cfg"].get("style", 1)]:
      return
    if direction > 0 and (not row["car"] or self.planner_limit < current + 1 or row["cfg"]["mode"] < 2 or target > row["cfg"]["maximum"] or
                          self.policy.before_raise is None or not self._raise_allowed(cc)):
      return
    data = bytearray(can.template)
    data[3] |= direction & 63
    sends.append((0x3C2, bytes(data), 1))
    can.template = None
    self.last_tx = now
    self.pending = now, current, direction
    self.feedback_status = "pending"
