"""Tesla full-control speed cap and feedback-gated stock cruise synchronization."""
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
    self.next_map = self.last_tx = self.next_p4_check = 0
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
    # Only the params thread touches files. Neither STATUS nor the P4 log is a control input.
    row = self.row
    cfg = road.config()
    if self.settings[0]["enabled"] and not cfg["enabled"] and road.read(road.CONFIG).get("enabled") is not False:
      return  # unreadable config: age out the snapshot without lifting the last cap
    self.settings = cfg, road.read(road.CONFIRM) if row.get("token") else {}, time.monotonic_ns()
    if row and cfg["enabled"]:
      try:
        # Optional status only. Avoid a failed file open every 100 ms on cars without a P4.
        now = time.monotonic_ns()
        p4 = None
        if now >= self.next_p4_check:
          p4 = road.p4_sample(now, row)
          self.next_p4_check = now if p4 else now + 1_000_000_000
        road.write(road.STATUS, dict(row, p4=p4))
      except (OSError, ValueError, TypeError):
        pass

  def check_sync(self, sm, now, cfg):
    self.panda_ready = False
    self.planner_limit = 0.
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
      return "unknown"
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
    if (sm.all_checks(["longitudinalPlanSP"]) and road.recent(now, sm.logMonoTime["longitudinalPlanSP"], .15)):
      ceiling = getattr(sm["longitudinalPlanSP"], "roadSpeedCeilingKph", 0.)
      if 0. < ceiling <= 130.:
        self.planner_limit = ceiling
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
    return self.resolve(now, cs, cfg, confirm, engaged, valid and road.recent(now, stamp, .5), sync_state)

  def resolve(self, now, cs, cfg, confirm, engaged, healthy, sync_state):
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
          self.policy.last_set = expected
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
    row = road.sample(self.maps, self.gps, now, self.can, self.policy, effective, live=(cs, healthy, active, confirm))
    self.active = active and row["set_kph"] is not None
    if self.active or cfg["mode"] == 0 or (not engaged and healthy):
      self.cap = float(row["target"] or 0.)
    self.automatic_setting = (self.active and not self.policy.manual and
                              (self.pending is not None or road.recent(now, self.feedback_ns, .2)))
    if self.sync_fault:
      sync_state = "fault"
    elif self.pending:
      sync_state = "pending"
    elif sync_state == "ready":
      if not self.active or cfg["mode"] == 0:
        sync_state = "idle"
      elif self.policy.manual:
        sync_state = "manual"
      elif row["target"] > row["set_kph"] and self.planner_limit < row["set_kph"] + 1:
        sync_state = "limited"
      elif not self.can.template:
        sync_state = "neutral"
    preview = row["ahead"] if self.active and row["source"] == "ahead" and row["state"] in ("ahead", "hold") else None
    if preview != self.preview_limit or not road.recent(now, self.row.get("ns"), .6):
      self.preview_start, self.preview_limit = now, preview
    start = self.policy.since if row["state"] == "stable" else self.preview_start
    self.row = dict(row, cfg=cfg, sync_state=sync_state, planner_limit=self.planner_limit, feedback_status=self.feedback_status,
                    warning=road.short_notice(row, self.active, cfg, (now - start) * 1e-9))
    return self.cap

  def ahead_distance(self):
    row = self.row
    if (self.active and row["source"] == "ahead" and row["state"] in ("ahead", "hold")
        and not row["conflict"] and self.cap == row["ahead"] and row["distance"]):
      return float(row["distance"])
    return 0.

  def append_tick(self, sends, cs, cc):
    now = time.monotonic_ns()
    row, can = self.row, self.can
    if not (self.active and self.sync and self.panda_ready and row["sync_state"] == "ready" and self.pending is None and
            row["state"] in ("up", "down", "ahead", "hold") and not row["conflict"] and
            road.recent(now, row["ns"], .05) and now - self.last_tx >= 500_000_000 and
            can.metric and can.template and road.recent(now, can.wheel_ns, .25) and road.recent(now, can.units_ns, .25) and
            cs.cruiseState.enabled and cs.vEgo > 1 and cc.enabled and cc.longActive and not cc.cruiseControl.cancel):
      return
    # Same cycle as an active DAS_control, never during standby, cancel or stock AP ownership.
    if not any(a == 0x2B9 and b == 0 and d[1] >> 4 == 4 for a, d, b in sends):
      return
    current, target = row["set_kph"], row["target"]
    if current == target or current < 30 or not 30 <= target <= 130 or can.stock_setting != current:
      return
    if not abs(cs.cruiseState.speed * 3.6 - current) < .1:
      return
    direction = 1 if target > current else -1
    if direction > 0 and (self.planner_limit < current + 1 or row["cfg"]["mode"] < 2 or target > row["cfg"]["maximum"] or
                          self.policy.before_raise is None or not cc.actuators.accel >= 0):
      return
    data = bytearray(can.template)
    data[3] |= direction & 63
    sends.append((0x3C2, bytes(data), 1))
    can.template = None
    self.last_tx = now
    self.pending = now, current, direction
    self.feedback_status = "pending"
