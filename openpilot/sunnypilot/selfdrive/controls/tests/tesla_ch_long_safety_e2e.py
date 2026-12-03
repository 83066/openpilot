"""Offline Params -> settings page -> real 0x5D9 frames -> TeslaCardAdapter -> carStateSP over msgq -> SubMaster -> LongitudinalPlannerSP.

Covers TeslaChLongSafety end to end with no vehicle I/O and a fake CLOCK_BOOTTIME: the toggle lives under Tesla -> Longitudinal and is
enabled only with CH CAN, defaults off, persists, and is translated; the planner ignores it until both params are on; a vision
miss is capped by a smooth envelope in [v_lead, v_cruise) after two distinct hazard frames or one urgent frame; every yield
condition releases at once and clears confirmation; stale frames never tail; the cap only ever lowers the cruise target.
Then the same chain through the real LongitudinalPlanner.update (get_cruise_accel included): the envelope really brakes below the
-0.5 m/s^2 cruise floor, holds through v_ego < 3 m/s down to a stop and a matched lead speed, and releases only on the explicit
conditions; carLogMux4MonoTime and the carState logMonoTime clock make the frame age exact and replay deterministic.

python openpilot/sunnypilot/selfdrive/controls/tests/tesla_ch_long_safety_e2e.py
"""
import math
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pyray as rl
from opendbc.car import structs
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.experimental.planner import LongitudinalPlanner as ExperimentalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tn_no_dec.planner import LongitudinalPlanner as TNPlanner
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import mux4_frame
from openpilot.sunnypilot.selfdrive.controls.lib import tesla_ch_long_safety as safety_mod
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP, LongitudinalPlanSource
from openpilot.system.ui.lib.application import MousePos, gui_app

SERVICES = ['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState',
            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'trafficRadarState', 'gpsLocation']
V_CRUISE = 110.0 / 3.6  # m/s
V_EGO = 25.0
DT = 0.05  # planner cycle (DT_MDL)
T0 = 1_000_000_000_000
LANE_CHANGE_ACTIVE = log.LaneChangeState.preLaneChange
RESULTS = []


def check(name, cond):
  RESULTS.append((name, bool(cond)))
  assert cond, f"FAIL: {name}"


def adapter_for(clock):
  sm = {"modelDataV2SP": SimpleNamespace(navLaneChange=0, navigationActive=False, navigationModel=False),
        "modelV2": SimpleNamespace(meta=SimpleNamespace(laneChangeState="off"))}
  sm = type("SM", (dict,), {})(sm)
  sm.valid, sm.updated = {"modelDataV2SP": True, "navStateSP": False, "modelV2": True}, {"modelDataV2SP": False}
  sm.logMonoTime = {"modelDataV2SP": clock[0], "modelV2": clock[0]}
  adapter = TeslaCardAdapter("tesla", SimpleNamespace(CS=None, CP_SP=SimpleNamespace(flags=0)), sm)
  adapter.configure_ch(True, False)
  return adapter


def test_ui_and_translations(params):
  from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.tesla import TeslaSettings
  from openpilot.selfdrive.ui.sunnypilot.tesla_settings import BOOL_KEYS, CH_LONG_SAFETY_DESC, LABELS, TITLES
  from openpilot.selfdrive.ui.ui_state import ui_state
  from openpilot.system.ui.lib.multilang import load_translations

  check("params: default off", not params.get_bool("TeslaChLongSafety") and not params.get_bool("TeslaChCan"))
  check("ui: registered", all("TeslaChLongSafety" in d for d in (LABELS, TITLES)) and "TeslaChLongSafety" in BOOL_KEYS)
  with patch.object(gui_app, "font", return_value=rl.Font()), patch.object(ui_state, "params", params):
    page = TeslaSettings()
    check("ui: under Tesla > Longitudinal", page.ch_long_safety in page.sections["Longitudinal"])
    check("ui: not under Lateral/CAN or Other", all(page.ch_long_safety not in page.sections[k] for k in ("Lateral/CAN", "Other")))
    page.update_longitudinal()
    check("ui: disabled without CH CAN", not page.ch_long_safety.action_item.enabled)
    params.put_bool("TeslaChCan", True, block=True)
    page.update_longitudinal()
    check("ui: enabled with CH CAN", page.ch_long_safety.action_item.enabled)
    toggle = page.ch_long_safety.action_item.toggle
    toggle._handle_mouse_release(MousePos(0, 0))
    deadline = time.monotonic() + 1
    while not params.get_bool("TeslaChLongSafety") and time.monotonic() < deadline:
      time.sleep(0.01)
    check("ui: toggle persists to Params", params.get_bool("TeslaChLongSafety"))
    params.put_bool("TeslaChLongSafety", False, block=True)
    params.put_bool("TeslaChCan", False, block=True)

  root = Path(__file__).parents[4] / "selfdrive/ui/translations"
  expected = {
    "app_zh-CHS.po": ("0x5D9 纵向辅助安全（试用）", "当视觉大模型漏检或明显高估前方慢车/静止车距离时"),
    "app_zh-CHT.po": ("0x5D9 縱向輔助安全（試用）", "當視覺大模型漏檢或明顯高估前方慢車/靜止車距離時"),
  }
  for po, (title, desc_prefix) in expected.items():
    translations, _ = load_translations(root / po)
    check(f"i18n: {po} title", translations.get(TITLES["TeslaChLongSafety"]) == title)
    check(f"i18n: {po} description", translations.get(CH_LONG_SAFETY_DESC, "").startswith(desc_prefix))
  check("i18n: app.pot has both msgids", all(f'msgid "{m}"' in (root / "app.pot").read_text() for m in (TITLES["TeslaChLongSafety"], CH_LONG_SAFETY_DESC)))
  check("i18n: english title", TITLES["TeslaChLongSafety"] == "0x5D9 Longitudinal Safety Assist (Trial)")


class Harness:
  """Publishes every planner service over msgq each step; carStateSP comes from the real adapter decode path."""

  def __init__(self, params, real_planner=False):
    self.params = params
    self.real_planner = real_planner
    self.clock = [T0]
    self.adapter = adapter_for(self.clock)
    self.pm = messaging.PubMaster(SERVICES)
    ignore = list(SERVICES)
    self.sm = messaging.SubMaster(SERVICES, ignore_alive=ignore, ignore_avg_freq=ignore, ignore_valid=['carStateSP'])
    cp, cp_sp = structs.CarParams(), structs.CarParamsSP()
    cp.brand, cp.openpilotLongitudinalControl = "tesla", True
    self.planner = LongitudinalPlanner(cp, cp_sp) if real_planner else LongitudinalPlannerSP(cp, cp_sp, None)
    self.safety = self.planner.tesla_ch_long_safety
    # A fake CLOCK_BOOTTIME shared by the can stamps and the carState logMonoTime; the fallback clock must never be read.
    self.safety._now_ns = self._no_fallback_clock
    self.last_mux4 = T0

  @staticmethod
  def _no_fallback_clock():
    raise AssertionError("carState logMonoTime must be the safety clock")

  def publish(self, lead_dx=None, vx_rel=None, advance_s=1.0, radar_dx=None, v_ego=V_EGO, a_ego=0.0, enabled=True, override=False,
              blinker=False, lane_change=log.LaneChangeState.off, curvature=0.0, overtake_state=0, standstill=False, new_frame=True,
              advance_ns=None, v_cruise=V_CRUISE, gas=False, mux4_stamp_ns=None):
    """Advance the fake clock and publish one cycle of every service. lead_dx/vx_rel None: no new mux 4 frame (the last one ages)."""
    self.clock[0] += int(advance_s * 1e9) if advance_ns is None else advance_ns
    now = self.clock[0]
    if lead_dx is not None and new_frame:
      self.adapter.observe_can([(now, [mux4_frame(lead_dx, vx=vx_rel)])], now)
      self.last_mux4 = now
    state = messaging.new_message('carStateSP', valid=True)
    self.adapter.publish_state(state.carStateSP, now, now)
    if mux4_stamp_ns is not None:
      state.carStateSP.teslaLaneGate.carLogMux4MonoTime = mux4_stamp_ns
    msgs = {s: messaging.new_message(s, valid=True) for s in SERVICES if s != 'carStateSP'}
    cs = msgs['carState'].carState
    msgs['carState'].logMonoTime = now
    cs.vEgo, cs.aEgo, cs.vCruise, cs.vCruiseCluster = v_ego, a_ego, v_cruise * 3.6, v_cruise * 3.6
    cs.leftBlinker, cs.standstill = blinker, standstill
    cs.gasPressed = gas
    msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
    msgs['selfdriveState'].selfdriveState.enabled = True
    msgs['carControl'].carControl.enabled = enabled
    msgs['carControl'].carControl.cruiseControl.override = override
    model = msgs['modelV2'].modelV2
    model.meta.laneChangeState, model.action.desiredCurvature = lane_change, curvature
    model.orientationRate.z, model.velocity.x = [1e-4] * 33, [v_ego] * 33  # SCC vision reads these on every cycle
    model.action.desiredAcceleration = 2.0  # the e2e candidate must not mask the cruise accel (default 0 would cap it)
    if radar_dx is not None:
      lead = msgs['radarState'].radarState.leadOne
      lead.present, lead.dRel, lead.vRel = True, radar_dx, -5.0
    for s, m in msgs.items():
      self.pm.send(s, m)
    state.carStateSP.teslaLaneGate.autoOvertakeState = overtake_state
    self.pm.send('carStateSP', state)
    self.sm.update(100)
    self.safety.refresh_params(force=True)

  def step(self, *args, v_ego=V_EGO, **kwargs):
    """One planner cycle; returns the cruise target v_target."""
    self.publish(*args, v_ego=v_ego, **kwargs)
    if self.real_planner:
      self.planner.update(self.sm)
      return self.planner.output_v_target
    self.planner.update(self.sm)
    return self.planner.update_targets(self.sm, v_ego, 0.0, V_CRUISE)[0]

  def released(self, v_target):
    return v_target == V_CRUISE and not self.safety.active

  def expect_envelope(self, v_target, lead_dx, vx_rel, v_ego=V_EGO, age_s=0.0):
    v_lead = max(0.0, v_ego + vx_rel)
    lag = min(0.5 * max(0.0, -vx_rel) * safety_mod.A_COMFORT / safety_mod.JERK_RAMP, safety_mod.JERK_LAG_MAX_M)
    dx = max(0.0, lead_dx + min(vx_rel, 0.0) * age_s)  # dead-reckoned with the (constant here) closing speed
    d_avail = max(0.0, dx - max(8.0, v_lead * 1.5) - lag)
    expected = min(max(math.sqrt(v_lead * v_lead + 2.0 * safety_mod.A_COMFORT * d_avail), v_lead), V_CRUISE)
    return self.safety.active and v_lead <= v_target < V_CRUISE and abs(v_target - expected) < 0.05


def test_planner_chain(params):
  h = Harness(params)
  # 1. Defaults / dependency: both params are needed.
  check("planner: only on for tesla", h.safety is not None)
  hazard = {'lead_dx': 40.0, 'vx_rel': -10.0}  # v_lead 15 m/s, ttc 4 s: hazard, not urgent
  check("planner: params off -> released", h.released(h.step(**hazard)))
  params.put_bool("TeslaChLongSafety", True, block=True)
  check("planner: long safety without CH CAN -> released", h.released(h.step(**hazard)))
  params.put_bool("TeslaChCan", True, block=True)
  h.adapter.configure_ch(True, False)

  # 2. Throttled refresh: no disk read between periods.
  reads = []
  real_get_bool = h.safety.params.get_bool
  with patch.object(h.safety.params, "get_bool", side_effect=lambda k: reads.append(k) or real_get_bool(k)):
    h.safety._params_checked = time.monotonic()
    for _ in range(40):
      h.safety.refresh_params()
    check("planner: params read at most once per period", not reads)
    h.safety._params_checked -= safety_mod.PARAM_REFRESH_S + 0.1
    h.safety.refresh_params()
    check("planner: params refreshed after period", sorted(reads) == ["TeslaChCan", "TeslaChLongSafety"])
  check("planner: enabled with both params", h.safety.enabled)

  # 3. Confirmation: one hazard frame is not enough, a second distinct frame within 2 s is.
  check("confirm: first frame holds cruise", h.released(h.step(**hazard)) and h.safety.reason == "confirming")
  v = h.step(lead_dx=30.0, vx_rel=-10.0)
  check("confirm: second distinct frame activates smooth envelope", h.expect_envelope(v, 30.0, -10.0))
  check("source stays cruise, target never above v_cruise", h.planner.source == LongitudinalPlanSource.cruise and v <= V_CRUISE)
  v_rep = h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=0.05)
  check("confirm: repeated sample dead-reckons the same frame", h.expect_envelope(v_rep, 30.0, -10.0, age_s=0.05))
  # 4. Release: the lead leaves, v_target returns to v_cruise at once.
  check("release: lead gone -> v_cruise", h.released(h.step(lead_dx=0.0, vx_rel=-10.0)))
  # 5. Single-frame glitch never activates.
  check("glitch: one hazard frame holds", h.released(h.step(**hazard)))
  check("glitch: non-hazard follow-up stays clear", h.released(h.step(lead_dx=75.0, vx_rel=-10.0 + 9.6)))
  # 6. Frames more than 2 s apart do not confirm.
  h.step(**hazard)
  check("confirm: gap > 2 s restarts confirmation", h.released(h.step(lead_dx=35.0, vx_rel=-10.0, advance_s=2.1)))
  # 7. Urgent single-frame fast path.
  h.step(lead_dx=0.0, vx_rel=-10.0)
  v = h.step(lead_dx=25.0, vx_rel=-10.0)
  check("urgent: single frame activates (dx<=30, ttc<=3)", h.expect_envelope(v, 25.0, -10.0))
  # 8. Stopped lead: envelope floors at v_lead = 0 .. never negative.
  h.step(lead_dx=0.0, vx_rel=0.0)
  h.step(lead_dx=60.0, vx_rel=-V_EGO)
  v = h.step(lead_dx=45.0, vx_rel=-V_EGO)
  check("stopped lead: capped, finite, >= 0", h.safety.active and 0.0 <= v < V_CRUISE and math.isfinite(v))

  # 9. Vision already sees the car (radar leadOne present at dRel <= dx + 12) -> immediate yield, state cleared.
  h.step(lead_dx=0.0, vx_rel=0.0)
  h.step(**hazard)
  check("vision: radar lead at dx+12 yields", h.released(h.step(lead_dx=30.0, vx_rel=-10.0, radar_dx=42.0)) and h.safety.reason == "vision_sees")
  check("vision: confirmation was cleared", h.released(h.step(lead_dx=36.0, vx_rel=-10.0)) and h.safety.reason == "confirming")
  check("vision: radar lead beyond dx+12 is a miss", h.safety.active is False and
        h.expect_envelope(h.step(lead_dx=30.0, vx_rel=-10.0, radar_dx=42.5), 30.0, -10.0))

  # 10. Immediate yield conditions; each one must also clear the confirmation.
  yields = {
    "not enabled": {'enabled': False}, "driver override": {'override': True},
    "blinker": {'blinker': True}, "lane change": {'lane_change': LANE_CHANGE_ACTIVE},
    "auto overtake": {'overtake_state': 2}, "tight curve": {'curvature': 0.0051}, "nan curvature": {'curvature': float("nan")},
  }
  for name, kw in yields.items():
    h.step(lead_dx=0.0, vx_rel=0.0)
    h.step(lead_dx=40.0, vx_rel=-10.0)
    confirmed = h.expect_envelope(h.step(lead_dx=36.0, vx_rel=-10.0), 36.0, -10.0)  # ttc 3.6 s: not urgent, needs the pair
    check(f"yield[{name}]: active before", confirmed)
    check(f"yield[{name}]: releases immediately", h.released(h.step(lead_dx=35.5, vx_rel=-10.0, **kw)))
    check(f"yield[{name}]: confirmation cleared", h.released(h.step(lead_dx=35.0, vx_rel=-10.0)) and h.safety.reason == "confirming")
  h.step(lead_dx=0.0, vx_rel=0.0)
  check("entry[standstill]: never enters from standstill", h.released(h.step(lead_dx=20.0, vx_rel=-10.0, standstill=True)))
  for name, kw in {"lead too far": {'lead_dx': 81.0, 'vx_rel': -10.0}, "not approaching": {'lead_dx': 40.0, 'vx_rel': -0.4},
                   "lead near cruise speed": {'lead_dx': 20.0, 'vx_rel': -0.6, 'v_ego': 30.4}}.items():
    h.step(lead_dx=0.0, vx_rel=0.0)
    check(f"no lead[{name}]", h.released(h.step(**kw)))

  # 11. Stale frames never tail: an active hold survives one missed 1 Hz frame (2.2 s) but not more, though the CH gate (2.5 s) is fresh.
  h.step(lead_dx=0.0, vx_rel=0.0)
  h.step(**hazard)
  h.step(lead_dx=30.0, vx_rel=-10.0)
  v_05 = h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=0.5)
  check("stale: active at 0.5 s age", h.safety.active and h.expect_envelope(v_05, 30.0, -10.0, age_s=0.5))
  v_21 = h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=1.6)
  check("stale: active hold survives a 2.1 s old frame", h.expect_envelope(v_21, 30.0, -10.0, age_s=2.1))
  v = h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=0.2)
  check("stale: released > 2.2 s while gate still fresh", h.released(v) and h.safety.reason == "stale"
        and h.sm['carStateSP'].teslaLaneGate.carLogMux4Fresh)

  # 12. Turning the param off releases the next refresh.
  params.put_bool("TeslaChLongSafety", False, block=True)
  check("off: param off -> released", h.released(h.step(lead_dx=30.0, vx_rel=-10.0)))
  params.put_bool("TeslaChLongSafety", True, block=True)
  params.put_bool("TeslaChCan", False, block=True)
  check("off: CH CAN off -> released", h.released(h.step(lead_dx=30.0, vx_rel=-10.0)))


class Drive:
  """Closed loop around the real LongitudinalPlanner.update: ego follows output_a_target through a 0.4 s actuator lag.

  The lead is a point at gap m with speed v_lead(t); mux 4 frames (1 Hz) report its true dx / vx_rel; vision never sees it (radar
  leadOne absent) unless vision_dx() says so. Returns per-cycle traces for the assertions."""

  def __init__(self, params, v_ego, gap, v_lead=lambda t: 0.0, v_cruise=None):
    v_cruise = v_ego if v_cruise is None else v_cruise  # cruising at the set speed: a_cruise starts at 0
    self.h = Harness(params, real_planner=True)
    self.h.planner.v_desired_filter.x = v_ego
    self.v, self.a, self.gap, self.v_lead, self.v_cruise, self.t = v_ego, 0.0, gap, v_lead, v_cruise, 0.0
    self.next_frame = 0.0
    self.trace = []

  def run(self, seconds, vision_dx=None, **flags):
    for _ in range(round(seconds / DT)):
      frame = self.t >= self.next_frame - 1e-9
      if frame:
        self.next_frame += 1.0
      v_lead = self.v_lead(self.t)
      kw = dict(flags)
      kw.setdefault('standstill', self.v < 0.01)
      self.h.publish(lead_dx=max(self.gap, 0.0625) if frame else None, vx_rel=v_lead - self.v if frame else None, advance_s=DT, v_ego=self.v,
                     a_ego=self.a, radar_dx=vision_dx(self.gap) if vision_dx else None, v_cruise=self.v_cruise,
                     new_frame=frame, **kw)
      planner = self.h.planner
      planner.update(self.h.sm)
      a_cmd = float(planner.output_a_target)
      self.trace.append(SimpleNamespace(t=self.t, v=self.v, gap=self.gap, a_cmd=a_cmd, a_cruise=float(getattr(planner, 'a_cruise', 0.0)),
                                        v_target=planner.output_v_target, active=self.h.safety.active, reason=self.h.safety.reason))
      self.a += (a_cmd - self.a) * DT / 0.4
      self.v = max(0.0, self.v + self.a * DT)
      self.gap += (v_lead - self.v) * DT
      self.t += DT
    return self.trace


def test_real_planner_envelope(params):
  params.put_bool("TeslaChLongSafety", True, block=True)
  params.put_bool("TeslaChCan", True, block=True)

  # 1. 20 m/s toward a stopped car 60 m ahead that vision misses: the real chain must brake far below the -0.5 m/s^2 cruise floor.
  d = Drive(params, 20.0, 60.0)
  d.h.adapter.configure_ch(True, False)
  d.run(2.9)  # 60 m at 20 m/s is 3 s of travel and 100 m is needed at 2 m/s^2: this scenario proves the braking onset, not a stop
  a_min = min(r.a_cmd for r in d.trace)
  a_cruise_min = min(r.a_cruise for r in d.trace)
  print(f"  real planner, 20 m/s -> stopped lead at 60 m: min output_a_target {a_min:.2f}, min a_cruise {a_cruise_min:.2f} m/s^2")
  check("real planner: first frames only confirm, then the envelope is active", d.trace[0].reason == "confirming" and d.h.safety.active)
  check("real planner: output_a_target <= -1.5 m/s^2 (not stuck at -0.5)", a_min <= -1.5)
  check("real planner: a_cruise itself leaves the -0.5 floor, down to the -2.0 envelope limit", -2.0 - 1e-6 <= a_cruise_min <= -1.5)
  check("real planner: never brakes harder than the envelope's -2.0 for a cruise target", a_cruise_min >= -2.0 - 1e-6)
  check("real planner: v_target stays <= v_cruise", all(r.v_target <= d.v_cruise + 1e-9 for r in d.trace))

  # Control: without the decel-limit hook the same scene is stuck at the planner's -0.5 m/s^2 cruise floor (what the review found).
  floor = Drive(params, 20.0, 60.0)
  floor.h.safety.decel_limit = lambda a_min: a_min
  floor.h.adapter.configure_ch(True, False)
  floor.run(2.9)
  check("real planner: control without decel_limit stays at the -0.5 floor", -0.5 - 1e-6 <= min(r.a_cruise for r in floor.trace) < -0.4)

  # The legacy-MPC backends (Experimental / TN-NoDEC) take the same limit through mpc.cruise_min_accel (-1.2 * 1.05 before).
  for name, planner_cls in (("experimental", ExperimentalPlanner), ("tn_no_dec", TNPlanner)):
    legacy = Drive(params, 12.0, 72.0)
    cp, cp_sp = structs.CarParams(), structs.CarParamsSP()
    cp.brand, cp.openpilotLongitudinalControl = "tesla", True
    legacy.h.planner = planner_cls(cp, cp_sp)
    legacy.h.safety = legacy.h.planner.tesla_ch_long_safety
    legacy.h.safety._now_ns = legacy.h._no_fallback_clock
    legacy.h.planner.v_desired_filter.x = 12.0
    legacy.h.adapter.configure_ch(True, False)
    legacy.run(12.0)
    a_legacy = min(r.a_cmd for r in legacy.trace)
    print(f"  {name} backend, 12 m/s -> stopped lead at 72 m: min output_a_target {a_legacy:.2f}"
          + f" (cruise limit was -1.26), mpc.cruise_min_accel {legacy.h.planner.mpc.cruise_min_accel:.2f}")
    check(f"{name}: envelope brakes below the old -1.2 cruise limit", a_legacy <= -2.0 and legacy.h.planner.mpc.cruise_min_accel == -safety_mod.A_COMFORT)

  off = Drive(params, 20.0, 60.0)
  params.put_bool("TeslaChLongSafety", False, block=True)
  off.h.adapter.configure_ch(True, False)
  off.run(2.9)
  params.put_bool("TeslaChLongSafety", True, block=True)
  check("real planner: control run with the toggle off never brakes", min(r.a_cmd for r in off.trace) > -0.1 and not any(r.active for r in off.trace))

  # 2. Run all the way to a stop in front of the stopped car: no release, no reverse acceleration below 3 m/s.
  def stop_drive():
    drive = Drive(params, 12.0, 72.0)  # 15 m/s from 80 m is beyond a 2 m/s^2 stop once the 2-frame confirmation is paid
    drive.h.adapter.configure_ch(True, False)
    drive.run(20.0)
    return drive

  d = stop_drive()
  low = [(a, b) for a, b in zip(d.trace, d.trace[1:], strict=False) if b.v < safety_mod.MIN_EGO_SPEED]
  stopped = [r for r in d.trace if r.v < 0.01]
  print(f"  stop: final v {d.v:.2f} m/s, gap {d.gap:.1f} m, min gap {min(r.gap for r in d.trace):.1f} m, "
        + f"v<3 for {len(low) * DT:.1f} s, stopped for {len(stopped) * DT:.1f} s")
  check("stop: never collides, ends stopped short of the lead", min(r.gap for r in d.trace) > 0.5 and d.v < 0.01 and d.gap > 2.0)
  check("stop: active (never released) from the first activation to the end",
        d.trace[-1].active and all(r.active for r in d.trace[[r.active for r in d.trace].index(True):]))
  check("stop: a long phase below 3 m/s was exercised", len(low) * DT >= 3.0)
  check("stop: no reverse acceleration below 3 m/s", all(b.v <= a.v + 1e-9 for a, b in low) and all(r.v_target <= 3.0 + 1e-6 for _, r in low))
  check("stop: cruise target held at 0.0 at the stop line", len(stopped) * DT >= 3.0 and all(r.v_target == 0.0 and r.a_cmd <= 0.0 for r in stopped[-40:]))

  for name, kw, vision, lead_leaves in (("driver override", {'override': True}, None, False), ("driver disengage", {'enabled': False}, None, False),
                                         ("vision takes over", {}, lambda gap: gap + 1.0, False), ("lead drives off", {}, None, True)):
    d = stop_drive()
    if lead_leaves:
      d.v_lead = lambda t, t0=d.t: 14.0
    d.run(4.0 if lead_leaves else 2.5, vision_dx=vision, **kw)
    check(f"stop: released on {name}", not d.trace[-1].active and abs(d.trace[-1].v_target - d.v_cruise) < 1e-3)

  # 2b. Codex regression: stopped lead slowly creeping to 1 m/s raises v_target smoothly instead of jumping straight to v_cruise.
  d_creep = stop_drive()
  d_creep.v_lead = lambda t: 1.0
  d_creep.run(1.5)
  check("stop creep: v_target stays capped smoothly (< 5 m/s) instead of jumping to v_cruise",
        d_creep.trace[-1].active and 0.5 <= d_creep.trace[-1].v_target < 5.0)

  # 3. Approaching a slower lead down to a matched speed, then it pulls away.
  d = Drive(params, 15.0, 25.0, v_lead=lambda t: 10.0)
  d.h.adapter.configure_ch(True, False)
  d.run(25.0)
  active_idx = [i for i, r in enumerate(d.trace) if r.active]
  matched = [r for r in d.trace if abs(r.v - 10.0) < 0.5]
  toggles = sum(1 for a, b in zip(d.trace, d.trace[1:], strict=False) if a.active != b.active)
  a_hold = [r.a_cmd for r in matched]
  a_settled = [r.a_cmd for r in matched[-100:]]
  print(f"  match: closing 5 -> {abs(d.v - 10.0):.2f} m/s off, gap {d.gap:.1f} m, active toggles {toggles}, "
        + f"a_cmd settled [{min(a_settled):.2f}, {max(a_settled):.2f}]")
  check("match: activated and never collided", bool(active_idx) and min(r.gap for r in d.trace) > 2.0)
  check("match: envelope active continuously once on (no release/re-enter chatter)", toggles == 1 and d.trace[-1].active)
  check("match: reaches closing < 0.5 m/s and keeps holding", len(matched) * DT >= 5.0 and all(r.active for r in matched))
  check("match: no sawtooth while matched (settled accel near 0, no sharp re-accel, speed within +-1 m/s)",
        max(abs(x) for x in a_settled) < 0.25 and max(a_hold) < 1.0 and all(abs(r.v - 10.0) < 1.0 for r in matched))
  check("match: never speeds up past the lead while held", all(r.v <= 15.0 + 1e-6 for r in d.trace))
  d.v_lead = lambda t: 20.0
  d.run(1.2)
  check("match: lead pulling away (vx_rel > +0.5) releases cleanly to v_cruise",
        not d.trace[-1].active and abs(d.trace[-1].v_target - d.v_cruise) < 1e-3 and
        any(r.reason == "receding" for r in d.trace))

  # 3b. Opus regression: 25 m/s matching 20 m/s lead starting 30 m ahead (jerk undershoot gives vx_rel > +0.5 while close).
  d_close = Drive(params, 25.0, 30.0, v_lead=lambda t: 20.0)
  d_close.h.adapter.configure_ch(True, False)
  d_close.run(20.0)
  toggles_close = sum(1 for a, b in zip(d_close.trace, d_close.trace[1:], strict=False) if a.active != b.active)
  min_gap_close = min(r.gap for r in d_close.trace)
  print(f"  25->20@30m: min_gap {min_gap_close:.2f} m, toggles {toggles_close}, end_v {d_close.v:.2f} m/s")
  check("25->20@30m: never rear-ends and no receding sawtooth", min_gap_close > 5.0 and toggles_close == 1 and d_close.trace[-1].active)

  # 3c. Opus regression: 25 m/s approaching 15 m/s lead at 60 m with conservative jerk lag & scaled decel_limit.
  d_hwy = Drive(params, 25.0, 60.0, v_lead=lambda t: 15.0)
  d_hwy.h.adapter.configure_ch(True, False)
  d_hwy.run(20.0)
  toggles_hwy = sum(1 for a, b in zip(d_hwy.trace, d_hwy.trace[1:], strict=False) if a.active != b.active)
  min_gap_hwy = min(r.gap for r in d_hwy.trace)
  print(f"  25->15@60m: min_gap {min_gap_hwy:.2f} m, toggles {toggles_hwy}, min_a_cmd {min(r.a_cmd for r in d_hwy.trace):.2f}")
  check("25->15@60m: keeps healthy margin without sawtooth", min_gap_hwy > 12.0 and toggles_hwy == 1)

  # 3d. Opus regression: 25 m/s approaching 15 m/s lead that accelerates gently (+0.5 m/s^2) up to 30 m/s.
  d_acc = Drive(params, 25.0, 60.0, v_lead=lambda t: min(30.0, 15.0 + 0.5 * max(0.0, t - 3.0)))
  d_acc.h.adapter.configure_ch(True, False)
  d_acc.run(25.0)
  toggles_acc = sum(1 for a, b in zip(d_acc.trace, d_acc.trace[1:], strict=False) if a.active != b.active)
  print(f"  25->acc lead: min_gap {min(r.gap for r in d_acc.trace):.2f} m, toggles {toggles_acc}, end_active {d_acc.trace[-1].active}")
  check("25->acc lead: no receding chatter and releases once lead exceeds v_cruise",
        min(r.gap for r in d_acc.trace) > 10.0 and toggles_acc == 2 and not d_acc.trace[-1].active)

  # 3e. Opus regression: 15 m/s approaching stopped lead at 80 m now comes to a full stop.
  d_15 = Drive(params, 15.0, 80.0, v_lead=lambda t: 0.0)
  d_15.h.adapter.configure_ch(True, False)
  d_15.run(20.0)
  print(f"  15->0@80m: min_gap {min(r.gap for r in d_15.trace):.2f} m, end_v {d_15.v:.2f} m/s")
  check("15->0@80m: stops cleanly before the stopped lead", min(r.gap for r in d_15.trace) > 1.0 and d_15.v < 0.05)


def test_clock_and_stamp(params):
  params.put_bool("TeslaChLongSafety", True, block=True)
  params.put_bool("TeslaChCan", True, block=True)

  # 4. carLogMux4MonoTime: real adapter -> carStateSP over msgq -> SubMaster; the age comes from sm.logMonoTime['carState'].
  h = Harness(params)
  h.adapter.configure_ch(True, False)
  h.step(lead_dx=0.0, vx_rel=0.0)
  h.publish(lead_dx=25.0, vx_rel=-10.0, advance_s=0.5)
  frame_ns = h.clock[0]
  gate = h.sm['carStateSP'].teslaLaneGate
  check("stamp: gate carries the can logMonoTime of the last mux 4 frame", gate.carLogMux4MonoTime == frame_ns)
  check("stamp: carState logMonoTime is the replay clock", h.sm.logMonoTime['carState'] == frame_ns)
  check("stamp: stamp is 0 before any frame", Harness(params).sm['carStateSP'].teslaLaneGate.carLogMux4MonoTime == 0)

  def trace_run():
    """The same scripted log twice; the host's real clock differs (patched), the result must not."""
    out = []
    hh = Harness(params)
    hh.adapter.configure_ch(True, False)
    for kw in ({'lead_dx': 40.0, 'vx_rel': -10.0}, {'lead_dx': 36.0, 'vx_rel': -10.0}, {'lead_dx': 36.0, 'vx_rel': -10.0, 'new_frame': False},
               {'lead_dx': 32.0, 'vx_rel': -10.0}, {'lead_dx': 32.0, 'vx_rel': -10.0, 'new_frame': False, 'advance_s': 1.9}):
      out.append((hh.step(**kw), hh.safety.reason))
    return out

  with patch.object(safety_mod, "time", SimpleNamespace(monotonic=lambda: 1.0)), patch.object(safety_mod, "boottime_ns", return_value=7):
    first = trace_run()
  with patch.object(safety_mod, "time", SimpleNamespace(monotonic=lambda: 9e6)), patch.object(safety_mod, "boottime_ns", return_value=3 * 10**15):
    second = trace_run()
  check("replay: identical results whatever the host clock reads", first == second and first[1][1] == "active")

  # 5. Age limits are exact: entry 1.8 s, hold 2.2 s, measured against the carState clock.
  def fresh_entry(extra_ns):
    hh = Harness(params)
    hh.adapter.configure_ch(True, False)
    hh.step(lead_dx=0.0, vx_rel=0.0)
    hh.step(lead_dx=25.0, vx_rel=-10.0)  # urgent: dx <= 30, ttc <= 3 -> active on one frame
    hh.step(advance_ns=0, v_ego=V_EGO)  # same cycle again: age 0
    return hh, hh.step(lead_dx=None, advance_ns=extra_ns)

  hh, v = fresh_entry(safety_mod.MAX_AGE_NS)
  check("age: hold survives the entry limit (1.8 s) because active allows 2.2 s", hh.safety.active and v < V_CRUISE)
  hh, v = fresh_entry(safety_mod.ACTIVE_MAX_AGE_NS)
  check("age: active frame exactly 2.2 s old still holds", hh.safety.active and v < V_CRUISE)
  hh, v = fresh_entry(safety_mod.ACTIVE_MAX_AGE_NS + 1)
  check("age: active frame 2.2 s + 1 ns is stale", hh.released(v) and hh.safety.reason == "stale")

  # 5b. Codex regression: out-of-order regressed carLogMux4MonoTime must never loosen an active cap.
  for reason, flags in (
    ("driver", {"override": True}),
    ("driver", {"enabled": False}),
    ("blinker", {"blinker": True}),
    ("overtake", {"overtake_state": safety_mod.AUTO_OVERTAKE_ACTIVE[0]}),
    ("lane_change", {"lane_change": LANE_CHANGE_ACTIVE}),
    ("curve", {"curvature": 2 * safety_mod.MAX_CURVATURE}),
  ):
    hh = Harness(params)
    v_stop = hh.step(lead_dx=7.0, vx_rel=-10.0, v_ego=10.0)
    older_stamp = hh.last_mux4 - 100_000_000
    v_regressed = hh.step(lead_dx=50.0, vx_rel=-5.0, v_ego=10.0, advance_s=0.1, mux4_stamp_ns=older_stamp)
    check(f"stamp regression: holds cap until {reason}", v_stop == 0.0 and v_regressed == 0.0)
    v = hh.step(lead_dx=7.0, vx_rel=-10.0, v_ego=10.0, advance_s=0.1, mux4_stamp_ns=older_stamp, **flags)
    check(f"stamp regression: yields to {reason}", hh.released(v) and hh.safety.reason == reason)
    v = hh.step(v_ego=10.0, advance_s=0.1, mux4_stamp_ns=older_stamp)
    check(f"stamp regression: stays released on the same old frame after {reason}", hh.released(v) and hh.safety.reason == "stale")

  hh = Harness(params)
  v = hh.step(lead_dx=25.0, vx_rel=-10.0)
  check("stamp regression: established a positive cap", hh.safety.active and 5.0 < v < V_CRUISE)
  hh.publish(advance_s=0.1, mux4_stamp_ns=hh.last_mux4 - 100_000_000)
  v, _ = hh.planner.update_targets(hh.sm, V_EGO, 0.0, 5.0)
  check("stamp regression: honors a lower cruise setpoint", hh.safety.active and v == 5.0 and hh.safety.decel_limit(-0.5) == -0.5)

  def entry_with_age(age_ns, *, confirm_first: bool = False):
    hh = Harness(params)
    hh.adapter.configure_ch(True, False)
    if confirm_first:
      hh.step(lead_dx=40.0, vx_rel=-10.0)
    hh.publish(lead_dx=25.0, vx_rel=-10.0, advance_s=1.0)  # frame published, not yet evaluated: entry sees it age_ns old
    hh.clock[0] += age_ns
    hh.publish(lead_dx=None, advance_ns=0)
    return hh.planner.update_targets(hh.sm, V_EGO, 0.0, V_CRUISE)[0], hh

  v, hh = entry_with_age(safety_mod.URGENT_MAX_AGE_NS)
  check("age: single-frame urgent accepts a frame exactly 0.6 s old", hh.safety.active and v < V_CRUISE)
  v, hh = entry_with_age(safety_mod.URGENT_MAX_AGE_NS + 1)
  check("age: single-frame urgent rejects a frame 0.6 s + 1 ns old (waits for confirm)",
        hh.released(v) and hh.safety.reason == "confirming")
  v, hh = entry_with_age(safety_mod.MAX_AGE_NS, confirm_first=True)
  check("age: confirmed entry accepts a frame exactly 1.2 s old", hh.safety.active and v < V_CRUISE)
  v, hh = entry_with_age(safety_mod.MAX_AGE_NS + 1, confirm_first=True)
  check("age: confirmed entry rejects a frame 1.2 s + 1 ns old", hh.released(v) and hh.safety.reason == "stale")
  v, hh = entry_with_age(2_400_000_000)
  check("age: entry rejects 2.4 s even while the CH gate (2.5 s) is fresh", hh.released(v) and hh.safety.reason == "stale" and
        hh.sm['carStateSP'].teslaLaneGate.carLogMux4Fresh)

  # 6. Older card without carLogMux4MonoTime: changed readings count as new frames, and a frame that arrives during an early
  # return (blinker) is aged from its arrival, never re-born as age 0 when the blinker ends.
  h = Harness(params)
  h.adapter.configure_ch(True, False)
  real_sm = h.sm

  class UnstampedSM:
    def __getattr__(self, name):
      return getattr(real_sm, name)

    def __getitem__(self, key):
      if key != 'carStateSP':
        return real_sm[key]
      gate = real_sm[key].teslaLaneGate
      fields = {n: getattr(gate, n) for n in ("chEnabled", "carLogMux4Fresh", "leadTargetDx", "leadTargetVxRel", "leadTargetVxRelValid", "autoOvertakeState")}
      return SimpleNamespace(teslaLaneGate=SimpleNamespace(**fields, carLogMux4MonoTime=0))

  def legacy(**kw):
    h.publish(**kw)
    return h.safety.update(UnstampedSM(), kw.get('enabled', True), False, V_CRUISE), h.safety.reason

  legacy(lead_dx=0.0, vx_rel=0.0)
  check("legacy: first frame confirms nothing", legacy(lead_dx=40.0, vx_rel=-10.0) == (V_CRUISE, "confirming"))
  v, reason = legacy(lead_dx=36.0, vx_rel=-10.0)
  check("legacy: second changed reading activates", reason == "active" and v < V_CRUISE)
  check("legacy: blinker releases", legacy(lead_dx=35.5, vx_rel=-10.0, blinker=True)[1] == "blinker")
  check("legacy: frame seen during the blinker is not new after it (1.0 s old, unconfirmed)", legacy(advance_s=1.0)[1] == "confirming")
  check("legacy: ...and goes stale on its own clock, not the blinker's end", legacy(advance_s=0.3)[1] == "stale")
  legacy(lead_dx=0.0, vx_rel=0.0)
  legacy(lead_dx=40.0, vx_rel=-10.0)
  legacy(lead_dx=36.0, vx_rel=-10.0)
  check("legacy: held stop scene (identical readings) is not aged out of an active cap", legacy(advance_s=2.0)[1] == "active")


def test_stopped_target_replacement_and_gas_cooldown(params):
  def stopped():
    h = Harness(params)
    approach_cap = h.step(lead_dx=7.0, vx_rel=-10.0, v_ego=10.0)
    hold_cap = h.step(lead_dx=7.0, vx_rel=0.0, v_ego=0.0, standstill=True)
    check("stopped lead: cap holds at zero", h.safety.active and approach_cap == hold_cap == 0.0)
    return h

  h = stopped()
  cap = h.step(lead_dx=10.0, vx_rel=0.0, v_ego=0.0, standstill=True)
  check("stopped lead: small distance increase keeps the ratchet", h.safety.active and cap == 0.0)
  cap = h.step(lead_dx=28.0, vx_rel=0.0, v_ego=0.0, standstill=True)
  check("stopped lead: farther stopped target raises the cap", h.expect_envelope(cap, 28.0, 0.0, v_ego=0.0))

  urgent = {"lead_dx": 7.0, "vx_rel": -10.0, "v_ego": 10.0}
  for regressed in (False, True):
    h = stopped()
    stamp = h.last_mux4 - 100_000_000 if regressed else None
    cap = h.step(v_ego=0.2, override=True, gas=True, mux4_stamp_ns=stamp, advance_s=0.1)
    check(f"stop cooldown: gas releases the cap (regressed={regressed})", h.released(cap) and h.safety.reason == "driver")
    for advance_s in (1.0, 8.9):
      cap = h.step(advance_s=advance_s, **urgent)
      check(f"stop cooldown: suppresses urgent re-entry after {advance_s=} (regressed={regressed})",
            h.released(cap) and h.safety.reason == "overruled")
    cap = h.step(advance_s=0.1, **urgent)
    check(f"stop cooldown: expires at ten seconds (regressed={regressed})", h.safety.active and cap == 0.0)

  h = stopped()
  h.step(v_ego=0.0, standstill=True, enabled=False, advance_s=0.1)
  cap = h.step(**urgent)
  check("stop cooldown: disengagement without gas permits immediate re-entry", h.safety.active and cap == 0.0)

  h = Harness(params)
  cap = h.step(**urgent)
  check("moving override: approaching a stopped lead can also produce a zero cap", h.safety.active and cap == 0.0)
  h.step(v_ego=10.0, override=True, gas=True, advance_s=0.1)
  cap = h.step(**urgent)
  check("moving override: gas during approach permits immediate re-entry", h.safety.active and cap == 0.0)

  h = stopped()
  cap = h.step(v_ego=0.0, standstill=True, gas=True, advance_s=0.1)
  check("stop cooldown: gas releases the cap before the carControl override arrives", h.released(cap))
  cap = h.step(**urgent)
  check("stop cooldown: gas before carControl override suppresses re-entry", h.released(cap) and h.safety.reason == "overruled")

  h = stopped()
  cap = h.step(v_ego=0.0, standstill=True, override=True, gas=True, advance_s=2.6)
  check("stop cooldown: gas coinciding with stale CAN releases the cap", h.released(cap))
  cap = h.step(**urgent)
  check("stop cooldown: CAN recovery after gas still suppresses re-entry", h.released(cap) and h.safety.reason == "overruled")

  h = stopped()
  h.step(v_ego=0.0, standstill=True, override=True, gas=True, advance_s=0.1)
  h.clock[0] = T0
  h.adapter = adapter_for(h.clock)
  h.step(lead_dx=0.0, vx_rel=0.0)
  cap = h.step(advance_s=1.2, **urgent)
  check("stop cooldown: a clock rewind clears the old deadline", h.safety.active and cap == 0.0)


def main():
  with OpenpilotPrefix():
    params = Params()
    test_ui_and_translations(params)
    test_planner_chain(params)
    test_real_planner_envelope(params)
    test_clock_and_stamp(params)
    test_stopped_target_replacement_and_gas_cooldown(params)
  failed = [name for name, ok in RESULTS if not ok]
  print(f"{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
  assert not failed, failed


if __name__ == "__main__":
  main()
