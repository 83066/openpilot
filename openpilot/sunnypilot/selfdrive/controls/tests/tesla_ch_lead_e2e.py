"""Closed-loop E2E for the Tesla CH 0x5D9 lead (TeslaChLongSafety param): the real planners, a plant, and 1 Hz carStateSP frames.

Drives the REAL LongitudinalPlanner.update of the Official, Experimental (legacy MPC) and TN-NoDEC backends over msgq with a
radarState and a modelV2 that carries leadsV3, and records the radarState each MPC actually receives. The CH lead must reach the
MPC as a radar-only lead (modelProb 0), the MPC must do the stopping, and every yield/stale/cooldown rule must hold.

Scenario 1 uses 12 m/s: from 20 m/s the 2-frame confirmation leaves 40 m, and a 5.9 m/s^2 stop exceeds the MPC ACCEL_MIN of -3.5.

Ways this can fail (each is covered by a scenario below):
  - the lead never reaches an MPC (a backend still reads sm['radarState']); it fuses with modelV2.leadsV3 (modelProb > 0) or trips FCW
  - a single-frame close-range pop-in (Dec 4 80 km/h shoulder/adjacent encroachment at 20 m) or a 2-frame close-range pop-in brakes
  - a single far frame (70 m @ 80 km/h) brakes; a 2-frame mid-range encroachment (62 -> 40 m @ 80 km/h, TTC 1.8 s) slams -3.5 m/s^2
  - an aged frame passes the entry floor on its stale distance instead of its age-compensated distance now
  - two kinematically inconsistent glitch frames confirm each other
  - a distant highway stopped car at 90 / 100 / 120 km/h fails to confirm early in some 1 Hz frame phase
  - the MPC is fed a CH lead on top of a radar lead that already sees the car (radarState must stay untouched)
  - a blinker / gas / disengage does not yield; a stopped car creeps toward the target when 0x5D9 goes stale; gas does not start the 10 s cooldown
  - a pulling-away target is not released
  - a traffic-light GO launches the car at a CH-only stopped car
  - the param off still changes the radarState or the plan
  - while active, one inconsistent frame (a 20 m adjacent pop-in, a 190 m jump) or a 2-frame shoulder truck replaces the held lead
  - a radar / vision flicker releases a held CH lead: moving, the MPC loses the lead; stopped, the car launches at the CH-only car
  - an aged frame's raw distance, not its distance now, hides a CH target behind a farther radar lead at entry
  - after the tracked lead changes lanes, the stopped car revealed behind it is braked for late (slam, or no stop)
Dec 4 real rlogs (0000003b--ee18795a08 seg 8, 0000003c--c7671c043b segs 2 / 3: CH-only phantoms braked up to -3.66 m/s^2) changed
the spec (tesla_ch_lead D1-D6), so a CH-only lead now stops the car, holds a stop or vetoes a start only once vision confirmed it:
  - an oncoming target (3b/8: 15.55 m/s ego, vx_rel -19.3) enters; a vision lead farther down the lane (3c/3) does not release it
  - an unconfirmed lead brakes harder than A_CH(v) + 0.25 on any planner, or is held below D_VS (3c/2); an unconfirmed lead vetoes
    a traffic-light start
  - after vision confirms (sees it for 2 cycles, then loses it) the MPC does not get the true distance every cycle, or does not stop
  - two farther frames in a row keep a vanished target held

python -m openpilot.sunnypilot.selfdrive.controls.tests.tesla_ch_lead_e2e   (exit 0 only if every check passes)
"""
import sys
from types import SimpleNamespace

import numpy as np
from opendbc.car import structs
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner as OfficialPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.experimental.planner import LongitudinalPlanner as ExperimentalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tn_no_dec.planner import LongitudinalPlanner as TNPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_lead import D_VS, HAZARD_TTC_S, _entry_max_dx, authority_cap

SERVICES = ['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState',
            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'trafficRadarState', 'gpsLocation']
BACKENDS = (("official", OfficialPlanner), ("experimental", ExperimentalPlanner), ("tn_no_dec", TNPlanner))
DT = 0.05
T0 = 1_000_000_000_000
MIN_STOP_GAP = 6.0 - 1.5  # long_mpc STOP_DISTANCE minus 1.5 m: this plant's 0.4 s lag stops 0.5-0.9 m short even for a radar-seen car
TESLA_DELAY = 0.15  # s, CarParams.longitudinalActuatorDelay in the Dec 4 rlogs
CAP_MARGIN = 0.25  # m/s^2 over A_CH(v) an unconfirmed CH lead may cost
VISION_SEEN_M = 103.4  # m, p50 first radarState.leadOne detection of approaching leads >= 60 km/h (56-segment Dec 4 set, n=4)
RESULTS = []


def check(name, cond):
  RESULTS.append((name, bool(cond)))
  print(("PASS " if cond else "FAIL ") + name)


class Sink:
  def __init__(self):
    self.sent = {}

  def send(self, name, msg):
    self.sent[name] = msg


class Sim:
  def __init__(self, params, cls, v0, gap, v_lead=lambda t: 0.0, v_cruise=None, tesla=True, delay=None, personality=None):
    self.clock, self.t = T0, 0.0
    self.v, self.a, self.gap, self.v_lead = v0, 0.0, gap, v_lead
    self.v_cruise = v0 if v_cruise is None else v_cruise
    self.frame = None  # (stamp_ns, dx, vx_rel)
    self.next_frame_t = 0.0
    self.pm = messaging.PubMaster(SERVICES)
    ignore = list(SERVICES)
    self.sm = messaging.SubMaster(SERVICES, ignore_alive=ignore, ignore_avg_freq=ignore, ignore_valid=['carStateSP'])
    cp, cp_sp = structs.CarParams(), structs.CarParamsSP()
    cp.brand, cp.openpilotLongitudinalControl = "tesla" if tesla else "toyota", True
    if delay is not None:
      cp.longitudinalActuatorDelay = delay
    self.personality = personality
    self.planner = cls(cp, cp_sp)
    self.ch = getattr(self.planner, "tesla_ch_lead", None)
    self.planner.v_desired_filter.x = v0
    self.seen = []
    orig = self.planner.mpc.update

    def tap(*args, **kwargs):
      rs = next(x for x in args if hasattr(x, 'leadOne'))
      self.seen.append(SimpleNamespace(
        one=(bool(rs.leadOne.present), float(rs.leadOne.dRel), float(rs.leadOne.vLead), float(rs.leadOne.modelProb), float(rs.leadOne.aLeadK)),
        two=(bool(rs.leadTwo.present), float(rs.leadTwo.dRel))))
      return orig(*args, **kwargs)
    self.planner.mpc.update = tap
    self.trace = []
    self.sink = Sink()
    self.last_plan = None

  def injected(self, rec):  # an MPC leadOne that did not come from the radar fixture
    return rec.one[0] and rec.one[3] == 0.0

  def run(self, seconds, frames=True, radar=None, freeze=False, frame_age_s=0.0, fresh=True, **flags):
    """radar: (dRel, vLead, modelProb) leadOne from the radar. freeze: the plant is pinned (to test pure decisions)."""
    for _ in range(round(seconds / DT)):
      self.clock += int(DT * 1e9)
      if frames and self.t >= self.next_frame_t - 1e-9:
        self.next_frame_t += 1.0
        self.frame = (self.clock - int(frame_age_s * 1e9), max(self.gap, 0.0625), self.v_lead(self.t) - self.v)
      self._publish(radar, fresh, **flags)
      self.planner.update(self.sm)
      self.planner.publish(self.sm, self.sink)
      self.last_plan = self.sink.sent['longitudinalPlan'].longitudinalPlan
      a_cmd = float(self.planner.output_a_target)
      rec = self.seen[-1]
      ch = self.ch
      self.trace.append(SimpleNamespace(t=self.t, v=self.v, gap=self.gap, a_cmd=a_cmd, mpc=rec, inj=self.injected(rec),
                                        has_lead=bool(self.last_plan.hasLead), fcw=bool(self.last_plan.fcw),
                                        conf=bool(ch and ch.vision_confirmed), d_rel=ch.d_rel if ch else 0.0, reason=ch.reason if ch else ""))
      if not freeze:
        self.a += (a_cmd - self.a) * DT / 0.4
        self.v = max(0.0, self.v + self.a * DT)
        self.gap += (self.v_lead(self.t) - self.v) * DT
      self.t += DT
    return self.trace

  def _publish(self, radar, fresh, enabled=True, override=False, gas=False, blinker=False, **_):
    msgs = {s: messaging.new_message(s, valid=True) for s in SERVICES if s != 'carStateSP'}
    msgs['carState'].logMonoTime = self.clock
    cs = msgs['carState'].carState
    cs.vEgo, cs.aEgo, cs.vCruise, cs.vCruiseCluster = self.v, self.a, self.v_cruise * 3.6, self.v_cruise * 3.6
    cs.standstill, cs.gasPressed, cs.leftBlinker = self.v < 0.01, gas, blinker
    msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
    msgs['selfdriveState'].selfdriveState.enabled = True
    if self.personality is not None:
      msgs['selfdriveState'].selfdriveState.personality = self.personality
    msgs['carControl'].carControl.enabled = enabled
    msgs['carControl'].carControl.longActive = enabled
    msgs['carControl'].carControl.cruiseControl.override = override
    model = msgs['modelV2'].modelV2
    model.init('leadsV3', 3)
    for ld in model.leadsV3:  # a modelProb > 0.5 radar lead fuses with this, so it needs full-length trajectories
      ld.x, ld.v, ld.a = [0.0] * 6, [0.0] * 6, [0.0] * 6
    model.action.desiredAcceleration = 2.0  # the e2e candidate must not mask the MPC / cruise accel
    model.orientationRate.z, model.velocity.x = [1e-4] * 33, [self.v] * 33
    if radar is not None:
      lead = msgs['radarState'].radarState.leadOne
      d_rel = self.gap if radar[0] is None else radar[0]  # None: the radar tracks the true gap
      lead.present, lead.dRel, lead.vLead, lead.vLeadK = True, d_rel, radar[1], radar[1]
      lead.vRel, lead.modelProb, lead.radar = radar[1] - self.v, radar[2], True
    for s, m in msgs.items():
      self.pm.send(s, m)
    sp = messaging.new_message('carStateSP', valid=True)
    gate = sp.carStateSP.teslaLaneGate
    gate.chEnabled = True
    if self.frame is not None:
      stamp, dx, vx = self.frame
      gate.carLogMux4MonoTime, gate.leadTargetDx, gate.leadTargetVxRel, gate.leadTargetVxRelValid = stamp, dx, vx, True
      gate.carLogMux4Fresh = fresh and self.clock - stamp <= 2_500_000_000
    self.pm.send('carStateSP', sp)
    self.sm.update(100)


def new_sim(params, cls, ch=True, **kw):
  params.put_bool("TeslaChCan", ch, block=True)
  params.put_bool("TeslaChLongSafety", ch, block=True)
  return Sim(params, cls, **kw)


def _vision_flicker(s):
  s.run(0.15, radar=(None, 0.0, 0.7))  # radar / vision sees the car for 3 cycles, then loses it


def _vision_due(s):
  """Vision sees the CH-held car once stopping for it needs 2.5 m/s^2, or at D_VS + 5 m."""
  return s.trace and s.trace[-1].inj and (s.gap <= D_VS + 5.0 or s.v ** 2 / (2 * max(s.gap - 6.0, 0.1)) >= 2.5)


def _vision_at(s, d_rel, limit_s=15.0):
  """Vision sees the car at d_rel, once the CH lead tracks it, for 3 cycles, then loses it (D2 confirmation)."""
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj and s.gap <= d_rel and abs(s.trace[-1].d_rel - s.gap) < 5.0, limit_s)
  _vision_flicker(s)
  return ok and s.ch.vision_confirmed


def _confirm_after_entry(s, limit_s=10.0):
  """Run until the CH lead reaches the MPC, then vision sees it briefly (D2 confirmation) and loses it again."""
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj, limit_s)
  _vision_flicker(s)
  return ok and s.ch.vision_confirmed


def s1_stop_behind_unseen_stopped_car(params, name, cls):
  # D2 / D4: only a vision-confirmed CH lead stops the car; vision sees it right after entry and then loses it for the whole stop.
  s = new_sim(params, cls, v0=12.0, gap=60.0)
  confirmed = _confirm_after_entry(s)
  s.run(25.0)
  tag = f"[{name}] 1 stop from 12 m/s behind a stopped car at 60 m that only CH sees after vision confirmed it once"
  min_gap = min(r.gap for r in s.trace)
  print(f"  final v {s.v:.2f}, gap {s.gap:.1f}, min gap {min_gap:.1f}")
  check(f"{tag}: stopped, gap >= {MIN_STOP_GAP:.1f} m, no collision", confirmed and s.v < 0.1 and min_gap >= MIN_STOP_GAP)
  check(f"{tag}: MPC got the CH lead as radar-only (modelProb 0) and the plan reports hasLead", any(r.inj for r in s.trace) and s.trace[-1].has_lead)
  check(f"{tag}: no FCW", not any(r.fcw for r in s.trace))
  check(f"{tag}: no hard braking beyond -3.5 m/s^2", min(r.a_cmd for r in s.trace) >= -3.5)


def s2_close_range_popins(params, name, cls):
  # Exact Dec 4 incident: 79.7 km/h, single 0x5D9 frame at 20.06 m / -22.2 m/s, gone 0.55 s later.
  s = new_sim(params, cls, v0=22.14, gap=20.06)
  s.frame = (s.clock, 20.06, -22.2)
  s.run(0.55, frames=False, freeze=True)
  s.frame = None
  s.run(0.3, frames=False, freeze=True)
  check(f"[{name}] 2a Dec 4 single-frame close pop-in (20 m @ 80 km/h): no lead, no braking",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)

  # Even a 2-frame close-range encroaching adjacent-lane truck (32 m -> 20 m @ 80 km/h, TTC < 1.8 s) must not trigger CH-only braking.
  s = new_sim(params, cls, v0=22.2, gap=32.2)
  s.frame = (s.clock, 32.2, -22.2)
  s.run(0.55, frames=False, freeze=True)
  s.frame = (s.clock, 20.0, -22.2)
  s.run(0.55, frames=False, freeze=True)
  check(f"[{name}] 2b 2-frame close pop-in (32 -> 20 m @ 80 km/h): no lead, no braking",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)

  # A single far frame (70 m @ 80 km/h, TTC 3.2 s) that never repeats: one frame never confirms.
  s = new_sim(params, cls, v0=22.2, gap=70.0)
  s.frame = (s.clock, 70.0, -22.2)
  s.run(1.0, frames=False, freeze=True)
  s.frame = None
  s.run(1.0, frames=False, freeze=True)
  check(f"[{name}] 2c single far frame (70 m @ 80 km/h): no lead, no braking",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)

  # 2-frame mid-range encroachment (62 -> 40 m @ 80 km/h): kinematically consistent, but TTC 1.8 s would need a -3.5 m/s^2 slam.
  s = new_sim(params, cls, v0=22.2, gap=62.0)
  s.frame = (s.clock, 62.0, -22.2)
  s.run(1.0, frames=False, freeze=True)
  s.frame = (s.clock, 40.0, -22.2)
  s.run(1.0, frames=False, freeze=True)
  check(f"[{name}] 2d 2-frame mid-range encroachment (62 -> 40 m @ 80 km/h, TTC 1.8 s): no lead, no -3.5 slam",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)

  # Two 1.0 s old frames @ 80 km/h: raw 97 -> 75 m both pass the 3 s TTC floor (66.7 m), but frame 2 is 52.8 m now (TTC 2.4 s).
  s = new_sim(params, cls, v0=22.2, gap=97.0)
  s.frame = (s.clock + int(DT * 1e9) - 1_000_000_000, 97.0, -22.2)
  s.run(1.0, frames=False, freeze=True)
  s.frame = (s.clock + int(DT * 1e9) - 1_000_000_000, 75.0, -22.2)
  s.run(1.0, frames=False, freeze=True)
  check(f"[{name}] 2e aged frame (1.0 s old, raw 75 m, 52.8 m now @ 80 km/h): age-compensated floor rejects it, no lead",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)


def s3_kinematic_consistency_and_far_highway(params, name, cls):
  # Two frames 0.8 s apart jumping from 75 m to 38 m at -15 m/s (expected 63 m, error 25 m): must not confirm.
  s = new_sim(params, cls, v0=15.0, gap=75.0)
  s.frame = (s.clock, 75.0, -15.0)
  s.run(0.8, frames=False, freeze=True)
  s.frame = (s.clock, 38.0, -15.0)
  s.run(0.5, frames=False, freeze=True)
  check(f"[{name}] 3a kinematically inconsistent 2-frame jump (75 -> 38 m in 0.8 s): no lead, no braking",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)


def s4_radar_sees_it(params, name, cls):
  s = new_sim(params, cls, v0=20.0, gap=60.0)
  s.run(3.0, radar=(None, 0.0, 0.7))
  check(f"[{name}] 4 radar leadOne at the same distance: radarState passed to the MPC unchanged",
        all(r.mpc.one[0] and r.mpc.one[3] == float(np.float32(0.7)) and abs(r.mpc.one[1] - r.gap) < 1.0 and not r.mpc.two[0] for r in s.trace))
  # Distant CH target (90 -> 70 m @ 20 m/s, TTC 4.5 -> 3.5 s) with a radar lead at 130 m, beyond max(12 m, 20 %) of it: D3 (3c/3
  # evidence) reads the lane as clear at the CH distance, so no CH lead (14 covers a radar lead within that tolerance as leadTwo).
  s = new_sim(params, cls, v0=20.0, gap=90.0)
  s.run(3.0, radar=(130.0, 5.0, 0.0))
  check(f"[{name}] 4b radar leadOne far beyond the CH target (130 m vs 90 -> 70 m): vision contradicts it, radarState untouched",
        "vision_contradicts" in {r.reason for r in s.trace} and not any(r.d_rel for r in s.trace) and
        all(abs(r.mpc.one[1] - 130.0) < 1e-3 and not r.mpc.two[0] for r in s.trace))


def s5_blinker(params, name, cls):
  s = new_sim(params, cls, v0=20.0, gap=40.0)
  s.run(1.5, blinker=True)
  check(f"[{name}] 5 blinker on: no CH lead", not any(r.inj for r in s.trace))


def _stopped(params, cls):
  s = new_sim(params, cls, v0=12.0, gap=60.0)
  _confirm_after_entry(s)
  s.run(25.0)
  return s


def s6_stale_hold_and_gas(params, name, cls):
  s = _stopped(params, cls)
  ok = s.v < 0.1
  n = len(s.trace)
  s.run(5.0, frames=False)
  check(f"[{name}] 6a stopped behind CH-only car, 0x5D9 stale: stays stopped with the lead kept",
        ok and all(r.v < 0.1 and r.inj for r in s.trace[n:]))
  n = len(s.trace)
  s.run(0.2, gas=True, override=True, frames=False)
  s.run(1.0, frames=False)
  check(f"[{name}] 6b driver gas: lead released", not any(r.inj for r in s.trace[n + 2:n + 5]))
  s.run(6.0, frames=False, freeze=True)
  s.v, s.gap, s.a, s.v_lead = 12.0, 70.0, 0.0, (lambda t: 0.0)  # valid distant 2-frame target (>= D_VS) still inside the 10 s cooldown
  s.frame, s.next_frame_t = None, s.t
  n = len(s.trace)
  s.run(2.5)
  check(f"[{name}] 6c no re-entry for 10 s after gas out of the full stop", not any(r.inj for r in s.trace[n:]))
  s.run(1.5, frames=False, freeze=True)
  s.v, s.gap, s.a, s.v_lead = 12.0, 70.0, 0.0, (lambda t: 0.0)
  s.frame, s.next_frame_t = None, s.t
  n = len(s.trace)
  s.run(2.5)
  check(f"[{name}] 6d re-entry allowed after the cooldown", any(r.inj for r in s.trace[n:]))


def s7_target_pulls_away(params, name, cls):
  s = _stopped(params, cls)
  s.v_lead = lambda t, t0=s.t: 0.0 if t < t0 + 1.0 else 6.0
  s.run(3.5)  # a moving lead that is really there is a legitimate new target once the car has caught up: judge the release only
  tail = s.trace[-20:]
  check(f"[{name}] 7 target pulls away (vx_rel > 0.5): released, car accelerates normally", not any(r.inj for r in tail) and s.v > 1.5)


def s8_start_veto(params, name, cls):
  from openpilot.sunnypilot.selfdrive.traffic_control.final_plan_arbitrator import FinalPlanArbitrator
  from openpilot.sunnypilot.selfdrive.traffic_control.tests.test_final_plan_arbitrator import NOW_NS, base_plan, fake_sm
  from openpilot.sunnypilot.selfdrive.traffic_control.controller import TrafficControlPhase
  s = _stopped(params, cls)
  lead = getattr(s.planner, "tesla_ch_lead", None) or s.planner.tesla_ch_long_safety
  veto = getattr(lead, "start_veto", None) or lead.stop_held
  arb = FinalPlanArbitrator(SimpleNamespace(longitudinalActuatorDelay=0.2))
  arb.start_veto = veto
  hold = fake_sm(phase=TrafficControlPhase.hold, light_state=1, target=True, allowed=True, event_id=100, session_id=100, distance=0.0, v_ego=0.0)
  arb.apply(base_plan(a_target=0.0, should_stop=True), hold, NOW_NS)
  green = fake_sm(phase=TrafficControlPhase.release, light_state=2, allowed=True, start=True, event_id=101, session_id=100, distance=0.0, v_ego=0.0)
  plan = base_plan(a_target=0.0, should_stop=True)
  arb.apply(plan, green, NOW_NS + 50_000_000)
  check(f"[{name}] 8 traffic-light GO vetoed while held behind a vision-confirmed, now CH-only stopped car",
        bool(veto()) and plan.aTarget <= 0.0 and plan.shouldStop)
  # D4: an unconfirmed CH-only lead never vetoes a start, even active on a stopped target with the car at a standstill.
  s = new_sim(params, cls, v0=12.0, gap=80.0)
  entered = _until(s, lambda s: s.trace and s.trace[-1].inj, 10.0)
  s.v = s.a = 0.0
  s.run(0.2, frames=False, freeze=True)
  lead = s.ch
  check(f"[{name}] 8b unconfirmed CH lead at {lead.d_rel:.0f} m, car at standstill: no start veto",
        entered and lead.active and not lead.vision_confirmed and not lead.start_veto())


def s9_param_off(params, name, cls):
  on = new_sim(params, cls, ch=False, v0=20.0, gap=60.0)
  on.run(6.0)
  base = new_sim(params, cls, ch=False, v0=20.0, gap=60.0)
  base.run(6.0, frames=False)
  check(f"[{name}] 9 param off: radarState untouched and plan identical to the no-CH baseline",
        not any(r.inj or r.mpc.one[0] for r in on.trace) and [r.a_cmd for r in on.trace] == [r.a_cmd for r in base.trace])


def s10_highway_phase_sweep(params, name, cls):
  # Stopped car entering the entry window 1.5 s after start; the 1 Hz frame phase sweeps 0..1 s. Entry must confirm on the
  # 2nd in-window frame (TTC >= 4 s at entry) and braking must start right away. D1 caps an unconfirmed lead at A_CH(v) (3b/8
  # phantom: -3.66 m/s^2), which the MPC ramps into: braking starts within 1 s and reaches A_CH(v) - 0.3 within 3 s.
  for kph in (90, 100, 120):
    v0 = kph / 3.6
    window = min(200.0, max(100.0, v0 * 7.0))
    for offset in (0.0, 0.25, 0.5, 0.75, 0.95):
      s = new_sim(params, cls, v0=v0, gap=window + v0 * 1.5)
      s.next_frame_t = offset
      s.run(6.0)
      first = next((i for i, r in enumerate(s.trace) if r.inj), None)
      ok = first is not None and s.trace[first].gap >= 4.0 * v0 - 1.0
      ok = ok and min(r.a_cmd for r in s.trace[first:first + 20]) <= -0.5
      ok = ok and min(r.a_cmd for r in s.trace[first:first + 60]) <= -(authority_cap(v0) - 0.3)
      detail = "never" if first is None else f"at {s.trace[first].gap:.0f} m (TTC {s.trace[first].gap / v0:.1f} s)"
      check(f"[{name}] 10 stopped car @ {kph} km/h, frame phase {offset:.2f} s: early entry {detail}, braking starts", ok)


def _until(s, cond, limit_s):
  for _ in range(round(limit_s / DT)):
    if cond(s):
      return True
    s.run(DT)
  return cond(s)


def _inject(s, frames):
  """Replace the next 0x5D9 frames with (dx, vx_rel) readings 1 s apart, the plant running; then resume true frames."""
  for dx, vx in frames:
    s.run(DT, frames=False)  # a real frame has its own CAN stamp: never reuse the stamp of a true frame sent this cycle
    s.frame = (s.clock, dx, vx)
    s.run(1.0 - DT, frames=False)
  s.next_frame_t = s.t


def s11_active_one_frame_glitch(params, name, cls):
  for label, glitch, at_gap in (("20 m adjacent pop-in", (20.06, -2.0), 110.0), ("190 m far jump", (190.0, -22.2), 80.0)):
    # Vision confirms the lead right after entry (D2), so the glitch hits a lead with full MPC authority, as before D1; s12 and
    # s20 cover the unconfirmed hold.
    s = new_sim(params, cls, v0=22.2, gap=165.0)
    ok = _confirm_after_entry(s) and _until(s, lambda s, at_gap=at_gap: s.trace and s.trace[-1].inj and s.gap < at_gap, 10.0)
    n = len(s.trace)
    _inject(s, [glitch])
    s.run(25.0)
    win = s.trace[n:n + 40]
    min_a, min_gap = min(r.a_cmd for r in win), min(r.gap for r in s.trace)
    near = [r for r in win if r.inj and r.mpc.one[1] < r.gap - 10.0]
    check(f"[{name}] 11 active CH lead, one {label} frame at {at_gap:.0f} m: no jump, no slam, stops (min a {min_a:.2f}, min gap {min_gap:.1f})",
          ok and not near and min_a > -3.0 and s.v < 0.1 and min_gap >= MIN_STOP_GAP)


def s12_active_two_frame_shoulder_truck(params, name, cls):
  # Active on a stopped car at 200 m; 0x5D9 then reports a stationary shoulder truck at 62 -> 40 m (consistent with each other, not
  # with the held track; entry refuses it: TTC 1.8 s), then the real target again. Never adopt it in place.
  s = new_sim(params, cls, v0=22.2, gap=200.0)
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj, 10.0)
  n = len(s.trace)
  _inject(s, [(62.0, -s.v), (40.0, -s.v)])
  s.run(25.0)
  win = s.trace[n:n + 50]
  near = [r for r in win if r.inj and r.mpc.one[1] < 70.0 and r.gap > 90.0]
  min_a = min(r.a_cmd for r in win)
  check(f"[{name}] 12 active CH lead, 2-frame shoulder truck 62 -> 40 m: never adopted, no slam (min a {min_a:.2f})", ok and not near and min_a > -3.0)


def s13_vision_flicker(params, name, cls):
  s = new_sim(params, cls, v0=20.0, gap=150.0)
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj and s.gap < 50.0, 15.0)
  n = len(s.trace)
  s.run(0.15, radar=(None, 0.0, 0.7))  # radar / vision sees it for 3 cycles, then loses it
  s.run(20.0)
  lost = [r for r in s.trace[n:] if not r.mpc.one[0]]
  min_gap = min(r.gap for r in s.trace)
  check(f"[{name}] 13a radar flicker at 50 m while moving: the MPC keeps the lead, stops (min gap {min_gap:.1f}, cycles lost {len(lost)})",
        ok and not lost and s.v < 0.1 and min_gap >= MIN_STOP_GAP)
  s = _stopped(params, cls)
  stopped = s.v < 0.1
  n = len(s.trace)
  s.run(0.15, radar=(None, 0.0, 0.7))  # stopped behind the CH-only car; radar / vision sees it briefly, then loses it
  s.run(10.0)
  max_v = max(r.v for r in s.trace[n:])
  check(f"[{name}] 13b radar flicker while stopped behind a CH-only car: stays stopped, lead kept (max v after {max_v:.2f})",
        stopped and max_v < 0.1 and all(r.mpc.one[0] for r in s.trace[n:]))


def s14_aged_frame_radar_beyond(params, name, cls):
  # 1.0 s old frames @ 80 km/h; a radar lead 20 m beyond the CH target's distance now (the raw dx is 22 m larger): CH must enter.
  # The fixture stamps the true gap 1 s old, so the CH distance now is gap - v * 1 s (the radar used to sit 42 m beyond it).
  s = new_sim(params, cls, v0=22.2, gap=150.0)
  for _ in range(round(4.0 / DT)):
    s.run(DT, frame_age_s=1.0, radar=(s.gap - s.v * 1.0 + 20.0, 0.0, 0.7))
  # Entry only: closer in, 20 m beyond is past max(12 m, 20 %) and D3 (3c/3 evidence) then releases the unconfirmed lead.
  first = next((r.mpc for r in s.trace if r.inj and r.d_rel), None)
  check(f"[{name}] 14 aged frames, radar lead 20 m beyond the CH target now: CH enters as leadOne",
        first is not None and first.one[3] == 0.0 and first.two[0])


def s15_lead_leaves_reveals_stopped_car(params, name, cls):
  # The tracked 5 m/s lead changes lanes; a stopped car 60 / 90 m beyond it is revealed. The held track bridges at most
  # ACTIVE_MAX_AGE_NS, then the stopped car enters through the entry rules: the car must still stop without a slam. Vision sees
  # each car at VISION_SEEN_M (D2). +60 m: vision had confirmed the slow lead too, so its track keeps full MPC authority; +90 m:
  # the slow lead was CH-only, so D1 caps the braking on it.
  for extra, lead_seen in ((60.0, True), (90.0, False)):
    s = new_sim(params, cls, v0=22.2, gap=125.0, v_lead=lambda t: 5.0)
    ok = not lead_seen or _vision_at(s, VISION_SEEN_M)
    ok = _until(s, lambda s: s.trace and s.trace[-1].inj and s.gap < 70.0, 20.0) and ok
    n = len(s.trace)
    s.gap, s.v_lead = s.gap + extra, (lambda t: 0.0)
    ok = _vision_at(s, VISION_SEEN_M) and ok
    s.run(20.0)
    min_a, min_gap = min(r.a_cmd for r in s.trace[n:]), min(r.gap for r in s.trace)
    tag = f"[{name}] 15 {'vision-confirmed' if lead_seen else 'CH-only'} lead leaves, stopped car revealed +{extra:.0f} m"
    check(f"{tag}: stops, no slam (min a {min_a:.2f}, min gap {min_gap:.1f})", ok and s.v < 0.1 and min_a > -3.0 and min_gap >= MIN_STOP_GAP)


def _frames(s, seq, **kw):
  """0x5D9 frames (gap_s after the previous one, dx, vx_rel), each with its own CAN stamp."""
  for gap_s, dx, vx in seq:
    s.run(gap_s - DT, frames=False, **kw)
    s.frame = (s.clock + int(DT * 1e9), dx, vx)
    s.run(DT, frames=False, **kw)


def s16_oncoming_phantom_3b8(params, name, cls):
  # 0000003b--ee18795a08 seg 8: 15.55 m/s, 0x5D9 dx 73.1 -> 61.4 -> 51.9 -> 42.2 m, vx_rel -19.3 .. -17.5 m/s; v_ego + vx_rel
  # -3.75 .. -1.95 m/s with frames 1-3 below -3.5 (vx_rel of frames 2 / 3 placed in that band; frame gaps chosen to give the logged
  # rate residuals 1.28 / 0.42 / 3.32 m). The old entry adopted it as a stopped car (-3.66 m/s^2). D5 rejects frames 1-3 and
  # frame 4 is under D_VS.
  s = new_sim(params, cls, v0=15.55, gap=200.0, delay=TESLA_DELAY)
  _frames(s, [(0.5, 73.1, -19.3), (0.67, 61.4, -19.2), (0.52, 51.9, -19.1), (0.71, 42.2, -17.5)], freeze=True)
  s.run(1.0, frames=False, freeze=True)
  reasons = sorted({r.reason for r in s.trace})
  check(f"[{name}] 16 3b/8 oncoming phantom (v_ego + vx_rel -3.75 m/s): never a lead, no braking ({', '.join(reasons)})",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3 and "oncoming" in reasons)


def s17_vision_contradicts_3c3(params, name, cls):
  # 0000003c--c7671c043b seg 3: interleaved 0x5D9 targets at 25-40 m while vision's leadOne is at 78.4 m (lane clear before it).
  vision = (78.4, 8.0, 0.9)
  s = new_sim(params, cls, v0=12.0, gap=200.0, delay=TESLA_DELAY)
  _frames(s, [(0.5, 40.0, -12.0), (0.5, 25.0, -12.0), (0.5, 38.0, -12.0), (0.5, 27.0, -12.0)], freeze=True, radar=vision)
  check(f"[{name}] 17a 3c/3 interleaved 25-40 m targets, vision lead at 78.4 m: never a lead, no braking",
        not any(r.inj for r in s.trace) and min(r.a_cmd for r in s.trace) > -0.3)
  # Active unconfirmed CH lead on a phantom stopped target; vision then reports its lead at 78.4 m with the CH lead at ~55 m.
  s = new_sim(params, cls, v0=12.0, gap=80.0, delay=TESLA_DELAY)
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj and s.gap < 58.0, 10.0)
  n = len(s.trace)
  s.run(DT, frames=False, radar=vision)
  s.frame = (s.clock, 27.0, -12.0)  # an interleaved near frame arrives too: hold_jump must not keep the lead
  s.run(1.5, frames=False, radar=vision)
  after = s.trace[n:]
  check(f"[{name}] 17b unconfirmed CH lead at 55 m, vision lead at 78.4 m: released at once ({after[0].reason}), no hard braking",
        ok and not any(r.inj for r in after) and after[0].reason == "vision_contradicts" and
        min(r.a_cmd for r in s.trace) >= -(authority_cap(12.0) + CAP_MARGIN))


def s18_unconfirmed_close_3c2(params, name, cls):
  # 0000003c--c7671c043b seg 2 style: 1 Hz frames of a CH-only stopped target 57 -> 50 -> 41 -> 32 m at 30 km/h, never seen by
  # vision. Bounded by A_CH(v) above D_VS, released below it (the logged phantom braked at 29 m).
  s = new_sim(params, cls, v0=8.33, gap=57.0, delay=TESLA_DELAY)
  s.run(3.5)
  inj = [r for r in s.trace if r.inj]
  worst = max((-r.a_cmd - authority_cap(r.v) for r in inj), default=float('nan'))
  late = [r for r in s.trace if r.inj and r.d_rel < D_VS]
  released = next((r for r in s.trace if r.reason == "unconfirmed_close"), None)
  tag = f"[{name}] 18 3c/2-style unconfirmed target 57 -> 32 m @ 30 km/h"
  check(f"{tag}: decel <= A_CH + {CAP_MARGIN} (worst {worst:+.2f}), released below {D_VS:.0f} m (at gap {released.gap if released else 0:.0f} m)",
        inj and worst <= CAP_MARGIN and not late and released is not None)


def s19_stopped_car_envelope(params, name, cls):
  # D1 / D2 envelope for a real stopped car: 30 / 60 / 90 / 120 km/h x 0x5D9 frame phase 0-1.2 s (and relaxed follow at 90 km/h),
  # Tesla actuator delay. U: never seen by vision: decel <= A_CH(v) + CAP_MARGIN until D_VS releases it. C: vision sees it for
  # 3 cycles once a stop needs 2.5 m/s^2 (or at D_VS + 5 m) and then loses it: the MPC gets the true distance every cycle (braking
  # past the cap when the stop needs it) and stops the car.
  relaxed = log.LongitudinalPersonality.relaxed
  cells = [(kph, phase, None) for kph in (30, 60, 90, 120) for phase in (0.0, 0.3, 0.6, 0.9, 1.2)] + [(90, 0.0, relaxed)]
  for kph, phase, personality in cells:
    v0 = kph / 3.6
    gap0 = min(_entry_max_dx(v0), v0 * HAZARD_TTC_S) + v0 * 1.5
    tag = f"[{name}] 19 stopped car @ {kph} km/h, phase {phase:.1f} s{', relaxed' if personality is not None else ''}"
    s = new_sim(params, cls, v0=v0, gap=gap0, delay=TESLA_DELAY, personality=personality)
    s.next_frame_t = phase
    _until(s, lambda s: s.gap < 40.0 or (any(r.inj for r in s.trace) and not s.trace[-1].inj), 25.0)
    inj = [r for r in s.trace if r.inj]
    worst = max((-r.a_cmd - authority_cap(r.v) for r in inj), default=float('nan'))
    check(f"{tag}, U: unconfirmed decel <= A_CH(v) + {CAP_MARGIN} (worst {worst:+.2f}), released at {s.trace[-1].d_rel:.0f} m",
          inj and worst <= CAP_MARGIN and not any(r.conf for r in inj))
    if phase not in (0.0, 0.6, 1.2):
      continue
    s = new_sim(params, cls, v0=v0, gap=gap0, delay=TESLA_DELAY, personality=personality)
    s.next_frame_t = phase
    due = _until(s, _vision_due, 25.0)
    v_c, need = s.v, s.v ** 2 / (2 * max(s.gap - 6.0, 0.1))
    n = len(s.trace)
    _vision_flicker(s)
    confirmed = s.ch.vision_confirmed
    _until(s, lambda s: s.v < 0.05, 30.0)
    s.run(1.0)
    after = s.trace[n:]
    min_a, min_gap = min(r.a_cmd for r in after), min(r.gap for r in s.trace)
    authority = need <= authority_cap(v_c) + 0.5 or min_a < -(authority_cap(v_c) + CAP_MARGIN)
    # Past 3 m/s^2 the MPC's -3.5 limit and the plant lag eat the stop margin (120 km/h, late 0x5D9 phase): no collision then.
    floor = MIN_STOP_GAP if need <= 3.0 else 0.0
    detail = f"confirmed at {s.trace[n].gap:.0f} m ({v_c:.1f} m/s, stop needs {need:.2f}), min a {min_a:.2f}, stops at {min_gap:.1f} m"
    check(f"{tag}, C: lead every cycle after vision, {detail}", due and confirmed and all(r.mpc.one[0] for r in after) and authority and s.v < 0.1 and
          min_gap >= floor and not any(r.fcw for r in after))


def s20_two_far_frames(params, name, cls):
  # D6: the held target vanishes and 0x5D9 reports a farther one twice: release on the 2nd far frame, not 2.2 s later.
  s = new_sim(params, cls, v0=20.0, gap=135.0, delay=TESLA_DELAY)
  ok = _until(s, lambda s: s.trace and s.trace[-1].inj, 10.0)
  _frames(s, [(1.0, 190.0, -20.0)])
  one = s.trace[-1].inj
  _frames(s, [(1.0, 175.0, -20.0)])
  check(f"[{name}] 20 two far frames in a row (190, 175 m vs a ~100 m track): one is held, two release ({s.trace[-1].reason})",
        ok and one and not s.trace[-1].inj and s.trace[-1].reason == "jump_far")


def main():
  with OpenpilotPrefix():
    params = Params()
    for name, cls in BACKENDS:
      for scenario in (s1_stop_behind_unseen_stopped_car, s2_close_range_popins, s3_kinematic_consistency_and_far_highway,
                       s4_radar_sees_it, s5_blinker, s6_stale_hold_and_gas, s7_target_pulls_away, s8_start_veto, s9_param_off,
                       s10_highway_phase_sweep, s11_active_one_frame_glitch, s12_active_two_frame_shoulder_truck, s13_vision_flicker,
                       s14_aged_frame_radar_beyond, s15_lead_leaves_reveals_stopped_car, s16_oncoming_phantom_3b8,
                       s17_vision_contradicts_3c3, s18_unconfirmed_close_3c2, s19_stopped_car_envelope, s20_two_far_frames):
        try:
          scenario(params, name, cls)
        except Exception as e:  # a crash is a failure of that scenario, not of the whole run
          check(f"[{name}] {scenario.__name__}: crashed {type(e).__name__}: {e}", False)
  failed = [n for n, ok in RESULTS if not ok]
  print(f"{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
