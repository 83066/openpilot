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

python -m openpilot.sunnypilot.selfdrive.controls.tests.tesla_ch_lead_e2e   (exit 0 only if every check passes)
"""
import sys
from types import SimpleNamespace

import numpy as np
from opendbc.car import structs
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner as OfficialPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.experimental.planner import LongitudinalPlanner as ExperimentalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_backends.tn_no_dec.planner import LongitudinalPlanner as TNPlanner

SERVICES = ['carControl', 'carState', 'controlsState', 'vehicleParameters', 'radarState', 'modelV2', 'selfdriveState',
            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', 'trafficRadarState', 'gpsLocation']
BACKENDS = (("official", OfficialPlanner), ("experimental", ExperimentalPlanner), ("tn_no_dec", TNPlanner))
DT = 0.05
T0 = 1_000_000_000_000
MIN_STOP_GAP = 6.0 - 1.5  # long_mpc STOP_DISTANCE minus 1.5 m: this plant's 0.4 s lag stops 0.5-0.9 m short even for a radar-seen car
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
  def __init__(self, params, cls, v0, gap, v_lead=lambda t: 0.0, v_cruise=None, tesla=True):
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
    self.planner = cls(cp, cp_sp)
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
      self.trace.append(SimpleNamespace(t=self.t, v=self.v, gap=self.gap, a_cmd=a_cmd, mpc=rec, inj=self.injected(rec),
                                        has_lead=bool(self.last_plan.hasLead), fcw=bool(self.last_plan.fcw)))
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


def s1_stop_behind_unseen_stopped_car(params, name, cls):
  s = new_sim(params, cls, v0=12.0, gap=60.0)
  s.run(25.0)
  tag = f"[{name}] 1 stop from 12 m/s behind CH-only stopped car at 60 m"
  min_gap = min(r.gap for r in s.trace)
  print(f"  final v {s.v:.2f}, gap {s.gap:.1f}, min gap {min_gap:.1f}")
  check(f"{tag}: stopped, gap >= {MIN_STOP_GAP:.1f} m, no collision", s.v < 0.1 and min_gap >= MIN_STOP_GAP)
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
  # Valid distant CH lead (90 -> 70 m @ 20 m/s, TTC 4.5 -> 3.5 s) with a radar lead well beyond CH dx + 12 m.
  s = new_sim(params, cls, v0=20.0, gap=90.0)
  s.run(3.0, radar=(130.0, 5.0, 0.0))
  last = s.trace[-1].mpc
  check(f"[{name}] 4b radar leadOne far behind the CH dRel: CH becomes leadOne, radar moves to leadTwo",
        last.one[0] and last.one[3] == 0.0 and last.one[1] < 90.0 and last.two[0] and abs(last.two[1] - 130.0) < 1e-3)


def s5_blinker(params, name, cls):
  s = new_sim(params, cls, v0=20.0, gap=40.0)
  s.run(1.5, blinker=True)
  check(f"[{name}] 5 blinker on: no CH lead", not any(r.inj for r in s.trace))


def _stopped(params, cls):
  s = new_sim(params, cls, v0=12.0, gap=60.0)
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
  s.v, s.gap, s.a, s.v_lead = 12.0, 55.0, 0.0, (lambda t: 0.0)  # valid distant 2-frame target still inside the 10 s cooldown
  s.frame, s.next_frame_t = None, s.t
  n = len(s.trace)
  s.run(2.5)
  check(f"[{name}] 6c no re-entry for 10 s after gas out of the full stop", not any(r.inj for r in s.trace[n:]))
  s.run(1.5, frames=False, freeze=True)
  s.v, s.gap, s.a, s.v_lead = 12.0, 55.0, 0.0, (lambda t: 0.0)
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
  check(f"[{name}] 8 traffic-light GO vetoed while held behind a CH-only stopped car", bool(veto()) and plan.aTarget <= 0.0 and plan.shouldStop)


def s9_param_off(params, name, cls):
  on = new_sim(params, cls, ch=False, v0=20.0, gap=60.0)
  on.run(6.0)
  base = new_sim(params, cls, ch=False, v0=20.0, gap=60.0)
  base.run(6.0, frames=False)
  check(f"[{name}] 9 param off: radarState untouched and plan identical to the no-CH baseline",
        not any(r.inj or r.mpc.one[0] for r in on.trace) and [r.a_cmd for r in on.trace] == [r.a_cmd for r in base.trace])


def s10_highway_phase_sweep(params, name, cls):
  # Stopped car entering the entry window 1.5 s after start; the 1 Hz frame phase sweeps 0..1 s. Entry must confirm on the
  # 2nd in-window frame (TTC >= 4 s at entry) and braking must start right away.
  for kph in (90, 100, 120):
    v0 = kph / 3.6
    window = min(200.0, max(100.0, v0 * 7.0))
    for offset in (0.0, 0.25, 0.5, 0.75, 0.95):
      s = new_sim(params, cls, v0=v0, gap=window + v0 * 1.5)
      s.next_frame_t = offset
      s.run(4.0)
      first = next((i for i, r in enumerate(s.trace) if r.inj), None)
      ok = first is not None and s.trace[first].gap >= 4.0 * v0 - 1.0
      ok = ok and min(r.a_cmd for r in s.trace[first:first + 20]) <= -1.0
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
    s = new_sim(params, cls, v0=22.2, gap=165.0)
    ok = _until(s, lambda s, at_gap=at_gap: s.trace and s.trace[-1].inj and s.gap < at_gap, 10.0)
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
  s = new_sim(params, cls, v0=12.0, gap=60.0)
  s.run(25.0)
  stopped = s.v < 0.1
  n = len(s.trace)
  s.run(0.15, radar=(None, 0.0, 0.7))  # stopped behind the CH-only car; radar / vision sees it briefly, then loses it
  s.run(10.0)
  max_v = max(r.v for r in s.trace[n:])
  check(f"[{name}] 13b radar flicker while stopped behind a CH-only car: stays stopped, lead kept (max v after {max_v:.2f})",
        stopped and max_v < 0.1 and all(r.mpc.one[0] for r in s.trace[n:]))


def s14_aged_frame_radar_beyond(params, name, cls):
  # 1.0 s old frames @ 80 km/h; a radar lead 20 m beyond the CH target's distance now (the raw dx is 22 m larger): CH must enter.
  s = new_sim(params, cls, v0=22.2, gap=150.0)
  for _ in range(round(4.0 / DT)):
    s.run(DT, frame_age_s=1.0, radar=(s.gap + 20.0, 0.0, 0.7))
  last = s.trace[-1].mpc
  check(f"[{name}] 14 aged frames, radar lead 20 m beyond the CH target now: CH enters as leadOne",
        any(r.inj for r in s.trace) and last.one[3] == 0.0 and last.two[0])


def s15_lead_leaves_reveals_stopped_car(params, name, cls):
  # The tracked 5 m/s lead changes lanes; a stopped car 60 / 90 m beyond it is revealed. The held track bridges at most
  # ACTIVE_MAX_AGE_NS, then the stopped car enters through the entry rules: the car must still stop without a slam.
  for extra in (60.0, 90.0):
    s = new_sim(params, cls, v0=22.2, gap=125.0, v_lead=lambda t: 5.0)
    ok = _until(s, lambda s: s.trace and s.trace[-1].inj and s.gap < 70.0, 20.0)
    n = len(s.trace)
    s.gap, s.v_lead = s.gap + extra, (lambda t: 0.0)
    s.run(20.0)
    min_a, min_gap = min(r.a_cmd for r in s.trace[n:]), min(r.gap for r in s.trace)
    check(f"[{name}] 15 lead leaves, stopped car revealed +{extra:.0f} m: stops, no slam (min a {min_a:.2f}, min gap {min_gap:.1f})",
          ok and s.v < 0.1 and min_a > -3.0 and min_gap >= MIN_STOP_GAP)


def main():
  with OpenpilotPrefix():
    params = Params()
    for name, cls in BACKENDS:
      for scenario in (s1_stop_behind_unseen_stopped_car, s2_close_range_popins, s3_kinematic_consistency_and_far_highway,
                       s4_radar_sees_it, s5_blinker, s6_stale_hold_and_gas, s7_target_pulls_away, s8_start_veto, s9_param_off,
                       s10_highway_phase_sweep, s11_active_one_frame_glitch, s12_active_two_frame_shoulder_truck, s13_vision_flicker,
                       s14_aged_frame_radar_beyond, s15_lead_leaves_reveals_stopped_car):
        try:
          scenario(params, name, cls)
        except Exception as e:  # a crash is a failure of that scenario, not of the whole run
          check(f"[{name}] {scenario.__name__}: crashed {type(e).__name__}: {e}", False)
  failed = [n for n, ok in RESULTS if not ok]
  print(f"{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
  return 1 if failed else 0


if __name__ == "__main__":
  sys.exit(main())
