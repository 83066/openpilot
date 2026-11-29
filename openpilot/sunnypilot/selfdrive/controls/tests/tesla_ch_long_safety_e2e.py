"""Offline Params -> settings page -> real 0x5D9 frames -> TeslaCardAdapter -> carStateSP over msgq -> SubMaster -> LongitudinalPlannerSP.

Covers TeslaChLongSafety end to end with no vehicle I/O and a fake CLOCK_BOOTTIME: the toggle lives under Tesla -> Longitudinal and is
enabled only with CH CAN, defaults off, persists, and is translated; the planner ignores it until both params are on; a vision
miss is capped by a smooth envelope in [v_lead, v_cruise) after two distinct hazard frames or one urgent frame; every yield
condition releases at once and clears confirmation; stale frames never tail; the cap only ever lowers the cruise target.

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
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_tesla_ch_overtake import mux4_frame
from openpilot.sunnypilot.selfdrive.controls.lib import tesla_ch_long_safety as safety_mod
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP, LongitudinalPlanSource
from openpilot.system.ui.lib.application import MousePos, gui_app

SERVICES = ['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState',
            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'trafficRadarState', 'gpsLocation']
V_CRUISE = 110.0 / 3.6  # m/s
V_EGO = 25.0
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

  def __init__(self, params):
    self.params = params
    self.clock = [T0]
    self.adapter = adapter_for(self.clock)
    self.pm = messaging.PubMaster(SERVICES)
    ignore = list(SERVICES)
    self.sm = messaging.SubMaster(SERVICES, ignore_alive=ignore, ignore_avg_freq=ignore, ignore_valid=['carStateSP'])
    cp, cp_sp = structs.CarParams(), structs.CarParamsSP()
    cp.brand, cp.openpilotLongitudinalControl = "tesla", True
    self.planner = LongitudinalPlannerSP(cp, cp_sp, None)
    self.safety = self.planner.tesla_ch_long_safety
    self.safety._now_ns = lambda: self.clock[0]
    self.gate_ns = None  # when set, expose carLogMux4Ns the way a gate stamped by the card thread would
    self.last_mux4 = T0

  def step(self, lead_dx=None, vx_rel=None, advance_s=1.0, radar_dx=None, v_ego=V_EGO, enabled=True, override=False, blinker=False,
           lane_change=log.LaneChangeState.off, curvature=0.0, overtake_state=0, standstill=False, new_frame=True, refresh=True):
    """One planner cycle. lead_dx/vx_rel None: no new 0x5D9 mux 4 frame (the previous one ages)."""
    self.clock[0] += int(advance_s * 1e9)
    now = self.clock[0]
    if lead_dx is not None and new_frame:
      self.adapter.observe_can([(now, [mux4_frame(lead_dx, vx=vx_rel)])], now)
      self.last_mux4 = now
    state = messaging.new_message('carStateSP', valid=True)
    self.adapter.publish_state(state.carStateSP, now, now)
    msgs = {s: messaging.new_message(s, valid=True) for s in SERVICES if s != 'carStateSP'}
    cs = msgs['carState'].carState
    cs.vEgo, cs.vCruise, cs.vCruiseCluster, cs.leftBlinker, cs.standstill = v_ego, V_CRUISE * 3.6, V_CRUISE * 3.6, blinker, standstill
    msgs['carControl'].carControl.enabled = enabled
    msgs['carControl'].carControl.cruiseControl.override = override
    model = msgs['modelV2'].modelV2
    model.meta.laneChangeState, model.action.desiredCurvature = lane_change, curvature
    model.orientationRate.z, model.velocity.x = [1e-4] * 33, [v_ego] * 33  # SCC vision reads these on every cycle
    if radar_dx is not None:
      lead = msgs['radarState'].radarState.leadOne
      lead.present, lead.dRel, lead.vRel = True, radar_dx, -5.0
    for s, m in msgs.items():
      self.pm.send(s, m)
    state.carStateSP.teslaLaneGate.autoOvertakeState = overtake_state
    self.pm.send('carStateSP', state)
    self.sm.update(100)
    if refresh:
      self.safety.refresh_params(force=True)
    self.planner.update(self.sm)
    v_target, _ = self.planner.update_targets(self.sm, v_ego, 0.0, V_CRUISE)
    return v_target

  def released(self, v_target):
    return v_target == V_CRUISE and not self.safety.active

  def expect_envelope(self, v_target, lead_dx, vx_rel, v_ego=V_EGO):
    v_lead = max(0.0, v_ego + vx_rel)
    d_avail = max(0.0, lead_dx - max(8.0, v_lead * 1.5))
    expected = min(max(math.sqrt(v_lead * v_lead + 4.0 * d_avail), v_lead), V_CRUISE)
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
  check("confirm: repeated sample holds the same cap", abs(h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=0.05) - v) < 1e-6)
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
    "not enabled": {'enabled': False}, "driver override": {'override': True}, "standstill": {'standstill': True},
    "v_ego < 3": {'v_ego': 2.5}, "blinker": {'blinker': True}, "lane change": {'lane_change': LANE_CHANGE_ACTIVE},
    "auto overtake": {'overtake_state': 2}, "tight curve": {'curvature': 0.0051}, "nan curvature": {'curvature': float("nan")},
  }
  for name, kw in yields.items():
    h.step(lead_dx=0.0, vx_rel=0.0)
    h.step(lead_dx=40.0, vx_rel=-10.0)
    confirmed = h.expect_envelope(h.step(lead_dx=36.0, vx_rel=-10.0), 36.0, -10.0)  # ttc 3.6 s: not urgent, needs the pair
    check(f"yield[{name}]: active before", confirmed)
    check(f"yield[{name}]: releases immediately", h.released(h.step(lead_dx=35.5, vx_rel=-10.0, **kw)))
    check(f"yield[{name}]: confirmation cleared", h.released(h.step(lead_dx=35.0, vx_rel=-10.0)) and h.safety.reason == "confirming")
  for name, kw in {"lead too far": {'lead_dx': 81.0, 'vx_rel': -10.0}, "not approaching": {'lead_dx': 40.0, 'vx_rel': -0.4},
                   "lead near cruise speed": {'lead_dx': 20.0, 'vx_rel': -0.6, 'v_ego': 30.4}}.items():
    h.step(lead_dx=0.0, vx_rel=0.0)
    check(f"no lead[{name}]", h.released(h.step(**kw)))

  # 11. Stale frames never tail: no new 0x5D9 frame for > 1.8 s releases even though the CH gate (2.5 s) is still fresh.
  h.step(lead_dx=0.0, vx_rel=0.0)
  h.step(**hazard)
  h.step(lead_dx=30.0, vx_rel=-10.0)
  check("stale: active at 0.5 s age", h.safety.active and h.expect_envelope(h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=0.5), 30.0, -10.0))
  v = h.step(lead_dx=30.0, vx_rel=-10.0, new_frame=False, advance_s=1.5)
  check("stale: released > 1.8 s while gate still fresh", h.released(v) and h.safety.reason == "stale"
        and h.sm['carStateSP'].teslaLaneGate.carLogMux4Fresh)

  # 12. Frame timestamps (carLogMux4Ns) when the gate carries them: age is measured against boottime_ns().
  real_sm = h.sm

  class StampedSM:
    def __init__(self, ns):
      self.ns = ns

    def __getattr__(self, name):
      return getattr(real_sm, name)

    def __getitem__(self, key):
      if key != 'carStateSP':
        return real_sm[key]
      gate = real_sm[key].teslaLaneGate
      fields = {n: getattr(gate, n) for n in ("chEnabled", "carLogMux4Fresh", "leadTargetDx", "leadTargetVxRel", "leadTargetVxRelValid", "autoOvertakeState")}
      return SimpleNamespace(teslaLaneGate=SimpleNamespace(**fields, carLogMux4Ns=self.ns))

  h.step(lead_dx=0.0, vx_rel=0.0)
  h.step(lead_dx=40.0, vx_rel=-10.0)  # carStateSP fields stay fresh in the real gate; stamps come from the stub
  now = h.clock[0]
  cs_ns = lambda stamp: StampedSM(stamp)  # noqa: E731
  h.safety._reset_confirm()
  args = (True, False, V_CRUISE)
  check("stamped: first frame confirms nothing", h.safety.update(cs_ns(now - 1_000_000_000), *args) == V_CRUISE and h.safety.reason == "confirming")
  v = h.safety.update(cs_ns(now - 100_000_000), *args)
  check("stamped: second distinct stamp (<=2 s apart) activates", h.safety.active and v < V_CRUISE)
  check("stamped: same stamp does not re-confirm a reset state", h.safety.update(cs_ns(now - 100_000_000), *args) < V_CRUISE)
  check("stamped: 1.85 s old frame is stale", h.safety.update(cs_ns(now - 1_850_000_000), *args) == V_CRUISE and h.safety.reason == "stale")
  check("stamped: frame from the future is stale", h.safety.update(cs_ns(now + 1_000_000_000), *args) == V_CRUISE and h.safety.reason == "stale")

  # 13. Turning the param off releases the next refresh.
  params.put_bool("TeslaChLongSafety", False, block=True)
  check("off: param off -> released", h.released(h.step(lead_dx=30.0, vx_rel=-10.0)))
  params.put_bool("TeslaChLongSafety", True, block=True)
  params.put_bool("TeslaChCan", False, block=True)
  check("off: CH CAN off -> released", h.released(h.step(lead_dx=30.0, vx_rel=-10.0)))


def main():
  with OpenpilotPrefix():
    params = Params()
    test_ui_and_translations(params)
    test_planner_chain(params)
  failed = [name for name, ok in RESULTS if not ok]
  print(f"{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
  assert not failed, failed


if __name__ == "__main__":
  main()
