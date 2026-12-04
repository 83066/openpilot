"""TeslaAutoOvertake state machine and its bounded 0x249 pulse through TurnSignalArbiter / TeslaCardAdapter.

Failure modes covered: a pulse without a continuous 3 s dwell (or the dwell surviving a side flip or an evaluation gap);
overtaking a lead that is pulling away or whose vxRel is invalid; the wrong side preference or no right fallback; crossing a
solid line, a missing lane or a selected fork; ignoring an occupied target lane, a blind spot or a CH block; running next to
a navigation or 0x24A request; a repeat inside the 15 s cooldown; an unbounded or unabortable pulse; starting inside the
shared 3 s stalk gap; running without CH turn signals; overtaking without affirmative fresh perception (NaN inputs, a stale or
invalid modelV2, a native 0x39B blind spot that is SNA rather than clear, an unusable 0x239 line, 0x247 and 0x399 both stale);
a pulse that keeps sending after a manual stalk move, the feature being switched off, a new blind spot or a new CH block.
"""
import math
from types import SimpleNamespace
from unittest import TestCase

from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import (BLINDSPOT_CLEAR_HOLD_NS, NEAR_SIDE_VANISH_HOLD_NS, RecentObstruction,
                                                                    overtake_side_blocks)
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import CH, auto_frame, das_status_frame, intent_frame, lane_frame, make_adapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, MS, stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import PULSE_NS, create_stalk_frame
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT
from openpilot.sunnypilot.selfdrive.controls.lib.route_lane_policy import RouteLanePolicy, _zones
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import (
  INVALIDATE_GRACE_NS, OVERTAKE_CONFIRM_MAX_NS, OVERTAKE_CONFIRM_MIN_NS, OVERTAKE_CONFIRM_NS, OVERTAKE_COOLDOWN_NS,
  OvertakeReason as R, OvertakeState as S, confirm_duration_ns, min_view_range)
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import TeslaAutoOvertake as _TeslaAutoOvertake

STEP = 50 * MS


def lanes_frame(left=True, right=True, view=60, width_raw=5, left_fork=0, right_fork=0, left_usage=2, right_usage=2, src=CH):
  """0x239 DAS_lanes: bit 0 left lane, bit 1 right lane, width raw bits 4..7, view range byte 1, line usage bits 48..51
  (2 FUSED), forks bits 52..55."""
  value = (int(left) | int(right) << 1 | width_raw << 4 | view << 8 | 100 << 16 | left_usage << 48 | right_usage << 50 |
           left_fork << 52 | right_fork << 54)
  return (0x239, value.to_bytes(8, "little"), src)


def mux4_frame(lead_m=0.0, second_m=0.0, left_m=0.0, right_m=0.0, vx=None, src=CH):
  """0x5D9 mux 4: in-lane lead / 2nd lead dx, side target dx (0.0625 m) and lead vxRel (0.1 m/s - 51.1; raw 0 invalid)."""
  raw = lambda m: int(round(m / 0.0625))  # noqa: E731
  vx_raw = int(round((vx + 51.1) / 0.1)) if vx is not None else 0
  value = 4 | raw(lead_m) << 4 | raw(second_m) << 16 | raw(left_m) << 28 | raw(right_m) << 40 | vx_raw << 52
  return (0x5D9, value.to_bytes(8, "little"), src)


class TeslaAutoOvertake(_TeslaAutoOvertake):
  """Fake gates carry no recent-obstruction latches: TeslaChLaneGate.snapshot() owns them on the card thread, so this harness
  runs the same RecentObstruction over each fake gate before every update."""

  def __init__(self, right_allowed: bool = False):
    super().__init__(right_allowed)
    self._recent = RecentObstruction()

  def set_enabled(self, enabled):
    if not enabled:
      self._recent.reset()
    super().set_enabled(enabled)

  def update(self, cs, car_control, gate, *args, **kwargs):
    if self.enabled and gate is not None and gate.chEnabled:
      now_ns = args[1]  # (sm, now_ns, ...)
      self._recent.update(now_ns, (cs.leftBlindspot or getattr(gate, "blindSpotWarnLeft", False),
                                   cs.rightBlindspot or getattr(gate, "blindSpotWarnRight", False)),
                          gate.carLogMux4Fresh, int(getattr(gate, "carLogMux4Ns", 0) or 0), (gate.leftLaneTargetDx, gate.rightLaneTargetDx))
      for side in ("Left", "Right"):
        setattr(gate, f"recentBlind{side}", self._recent.blind(side, now_ns))
        setattr(gate, f"recentNear{side}", self._recent.near(side, now_ns))
    return super().update(cs, car_control, gate, *args, **kwargs)


def good_gate(**kw):
  gate = {"chEnabled": True, "ordinaryRoad": True, "carLogMux4Fresh": True, "leadTargetDx": 40.0, "leadTargetVxRel": -5.0, "leadTargetVxRelValid": True,
              "lanesFresh": True, "virtualLaneViewRange": 60, "leftLaneExists": True, "rightLaneExists": True, "leftFork": 0, "rightFork": 0,
              "leftLaneTargetDx": 0.0, "rightLaneTargetDx": 0.0, "laneStatusFresh": True, "laneStatus": 10, "requestStatus": 0,
              "autoLaneStatusFresh": True, "autoLaneStatus": 0, "leftLineUsage": 2, "rightLineUsage": 2,
              "blindSpotFresh": True, "blindSpotClearLeft": True, "blindSpotClearRight": True,
              "disabledChecksMask": 0, "laneStatusSeen": True, "nearSideTargetLeft": False, "nearSideTargetRight": False}
  return SimpleNamespace(**{**gate, **kw})


def car_state(**kw):
  cs = {"canValid": True, "vEgo": 25.0, "aEgo": 0., "vCruise": 110.0, "leftBlinker": False, "rightBlinker": False, "leftBlindspot": False,
            "rightBlindspot": False, "steeringPressed": False, "gasPressed": False, "brakePressed": False}
  return SimpleNamespace(**{**cs, **kw})


class ModelSM(dict):
  """modelV2 only; run_for keeps it fresh unless stale=True."""

  def __init__(self, lane_change="off", curvature=0.0, valid=True, stale=False):
    super().__init__(modelV2=SimpleNamespace(meta=SimpleNamespace(laneChangeState=lane_change),
                                             action=SimpleNamespace(desiredCurvature=curvature)))
    self.valid, self.logMonoTime, self.stale = {'modelV2': valid}, {'modelV2': BASE - 300 * MS}, stale


def model_sm(lane_change="off", curvature=0.0, **kw):
  return ModelSM(lane_change, curvature, **kw)


CC = SimpleNamespace(enabled=True, latActive=True)


class TestOvertakeStateMachine(TestCase):
  def setUp(self):
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)

  def run_for(self, seconds, start=BASE, gate=None, cs=None, sm=None, available=lambda d, t: True, conflict=0, nav=False):
    """Evaluate every 50 ms; returns [(t, direction)] for nonzero results."""
    fired, sm = [], sm or model_sm()
    for t in range(start, start + int(seconds * 1e9) + 1, STEP):
      if not getattr(sm, 'stale', False):
        sm.logMonoTime['modelV2'] = t
      direction = self.ot.update(cs or car_state(), CC, gate or good_gate(), sm, t, available, conflict, nav)
      if direction:
        fired.append((t, direction))
    return fired

  def test_dynamic_dwell_left_first_then_cooldown(self):
    # Closing at 5 m/s uses the fast 0.6 s dwell; steady behind a moderately slow lead uses a longer dwell (~1.3 s).
    self.assertEqual(self.run_for(0.55), [])
    self.assertEqual((self.ot.state, self.ot.direction), (S.EVALUATING, LEFT))
    fired = self.run_for(0.1, BASE + 600 * MS)
    self.assertEqual(fired, [(BASE + OVERTAKE_CONFIRM_MIN_NS, LEFT)])
    self.assertEqual((self.ot.state, self.ot.reason), (S.OVERTAKING_LEFT, R.READY))
    t = BASE + OVERTAKE_CONFIRM_MIN_NS
    self.assertEqual(self.run_for(4.9, t + STEP), [])
    self.assertEqual(self.ot.state, S.OVERTAKING_LEFT)  # shown for 5 s
    self.assertEqual(self.run_for(4.9, t + 5_000 * MS), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.COOLDOWN, R.COOLDOWN))
    # After 10 s cooldown the dwell starts again from zero.
    self.assertEqual(self.run_for(0.5, t + OVERTAKE_COOLDOWN_NS), [])
    self.assertEqual(self.run_for(0.2, t + OVERTAKE_COOLDOWN_NS + 550 * MS)[0],
                     (t + OVERTAKE_COOLDOWN_NS + OVERTAKE_CONFIRM_MIN_NS, LEFT))
    # Steady closing speed (vxRel=0) with moderate speed gain needs longer than 0.6 s, bounded by 1.5 s.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    steady_cs = car_state(vEgo=18.0, vCruise=75.0)
    steady_gate = good_gate(leadTargetVxRel=0.0)
    expected_ns = confirm_duration_ns(75.0 / 3.6, 18.0, 0.0)
    self.assertTrue(OVERTAKE_CONFIRM_MIN_NS < expected_ns <= OVERTAKE_CONFIRM_MAX_NS)
    self.assertEqual(self.run_for((expected_ns - 100 * MS) / 1e9, cs=steady_cs, gate=steady_gate), [])
    self.assertEqual(self.run_for(0.2, BASE + expected_ns - 50 * MS, cs=steady_cs, gate=steady_gate)[0][1], LEFT)

  def test_controlled_access_road_overtakes_left(self):
    # 2026-12-04 logs: 90 s of NO_PASSING_LANE on controlled-access (elevated) roads with a confirmed-open left lane, and no stock
    # 0x24A intent there. Controlled-access roads now overtake like ordinary ones; only an unmatched 0x238 still blocks.
    self.assertEqual(self.run_for(1.0, gate=good_gate(ordinaryRoad=False))[0][1], LEFT)

  def test_default_is_left_only(self):
    # 2026-12-04 logs: 18 of 39 overtakes went right, into the slow lane. The production default never picks right.
    for name, gate in {"right lane only": good_gate(leftLaneExists=False),
                       "left occupied, right open": good_gate(leftLaneTargetDx=30.0, rightLaneTargetDx=0.0),
                       "left line rejected": good_gate(leftLineUsage=0)}.items():
      with self.subTest(name=name):
        self.ot = TeslaAutoOvertake()
        self.ot.set_enabled(True)
        self.assertEqual(self.run_for(3.0, gate=gate), [])
        self.assertEqual(self.ot.state, S.BLOCKED)
    self.ot = TeslaAutoOvertake()
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(1.0)[0][1], LEFT)

  def test_right_fallback_and_dwell_restarts_on_flip_or_gap(self):
    self.assertEqual(self.run_for(1.2, gate=good_gate(leftLaneExists=False))[0][1], RIGHT)
    ot = self.ot = TeslaAutoOvertake(right_allowed=True)
    ot.set_enabled(True)
    self.assertEqual(self.run_for(0.4), [])
    # Left blind spot at 0.4 s: candidate flips to right and needs its own full dwell.
    self.assertEqual(self.run_for(0.5, BASE + 450 * MS, cs=car_state(leftBlindspot=True)), [])
    self.assertEqual(self.run_for(0.2, BASE + 1_000 * MS, cs=car_state(leftBlindspot=True))[0], (BASE + 1_050 * MS, RIGHT))
    ot = self.ot = TeslaAutoOvertake(right_allowed=True)
    ot.set_enabled(True)
    self.assertEqual(self.run_for(0.4), [])
    self.assertEqual(self.run_for(0.8, BASE + 800 * MS)[0][0], BASE + 1_400 * MS)  # a 400 ms gap restarts the dwell

  def test_proactive_early_planning_and_side_speed_selection(self):
    # Highway speed (100 km/h) closing on a slow lead at 95 m starts proactively BEFORE decelerating.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    fired = self.run_for(0.8, cs=car_state(vEgo=100.0 / 3.6, vCruise=100.0),
                         gate=good_gate(leadTargetDx=95.0, leadTargetVxRel=-6.0))
    self.assertEqual(fired[0][1], LEFT)

    # Empty right lane beats an occupied left lane (middle lane: car at 65 m on left, open road on right).
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    fired = self.run_for(1.0, gate=good_gate(leftLaneTargetDx=65.0, rightLaneTargetDx=0.0))
    self.assertEqual(fired[0][1], RIGHT)

    # Slow car on the left (tracked via 0x5D9 mux 4 timestamps) is avoided in favor of a faster car on the right.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    sm = model_sm()
    cs = car_state(vEgo=25.0, vCruise=105.0)
    # Feed 3 seconds of 0x5D9 mux 4 updates: ego lead at 20 m/s (vxRel=-5), left car at 19.5 m/s (closing -5.5 m/s),
    # right car at 28 m/s (pulling ahead +3.0 m/s).
    picked = []
    for step in range(40):
      t = BASE + step * STEP
      sm.logMonoTime['modelV2'] = t
      mux_idx = step // 10  # 1 Hz mux4 updates (every 0.5 s)
      mux_ts = BASE + mux_idx * 500 * MS
      left_dx = 85.0 - 5.5 * (mux_idx * 0.5)
      right_dx = 65.0 + 3.0 * (mux_idx * 0.5)
      gate = good_gate(leadTargetDx=45.0, leadTargetVxRel=-5.0, leftLaneTargetDx=left_dx, rightLaneTargetDx=right_dx,
                       carLogMux4Ns=mux_ts)
      d = self.ot.update(cs, CC, gate, sm, t, lambda side, now: True, 0, False)
      if d:
        picked.append((t, d))
    self.assertEqual(picked[0][1], RIGHT)

    # Faster left lane beats a slower right lane even when the right target is slightly farther ahead.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    gate = good_gate(leadTargetDx=45.0, leadTargetVxRel=-5.0,
                     leftLaneTargetDx=62.0, leftLaneTargetVxRel=3.0,   # 28 m/s
                     rightLaneTargetDx=90.0, rightLaneTargetVxRel=-3.5) # 21.5 m/s
    self.assertEqual(self.run_for(1.0, cs=cs, gate=gate)[0][1], LEFT)

  def test_moving_below_60_and_approaching_at_cruise(self):
    self.assertEqual(self.run_for(1.5, cs=car_state(vEgo=10.0, vCruise=60.0))[0][1], LEFT)
    # Approaching a slow lead while ego is still at set cruise speed starts evaluating without waiting to slow down.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(1.5, cs=car_state(vEgo=70.0 / 3.6, vCruise=70.0),
                                  gate=good_gate(leadTargetDx=55.0, leadTargetVxRel=-4.0))[0][1], LEFT)

  def test_view_range_speed_scaling_and_jitter_grace(self):
    # At 50 km/h (13.9 m/s), 20 m view range exceeds the speed-scaled floor (15 m) and overtakes cleanly.
    self.assertEqual(min_view_range(50.0 / 3.6), 15)
    self.assertEqual(self.run_for(1.5, cs=car_state(vEgo=50.0 / 3.6, vCruise=70.0),
                                  gate=good_gate(virtualLaneViewRange=20))[0][1], LEFT)
    # Brief < 400 ms dip below hold floor pauses dwell without wiping it; sustained >= 400 ms dip resets.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(0.4), [])
    self.assertEqual(self.run_for(0.2, BASE + 450 * MS, gate=good_gate(virtualLaneViewRange=8)), [])
    self.assertEqual(self.ot.state, S.EVALUATING)
    fired = self.run_for(0.4, BASE + 700 * MS)
    self.assertEqual(len(fired), 1)
    self.assertEqual(fired[0][1], LEFT)
    # Sustained dip >= 400 ms resets to BLOCKED / NO_PASSING_LANE.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(0.4), [])
    self.assertEqual(self.run_for(INVALIDATE_GRACE_NS / 1e9 + 0.1, BASE + 450 * MS, gate=good_gate(virtualLaneViewRange=8)), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.NO_PASSING_LANE))

  def test_accelerating_matched_lead(self):
    sm = model_sm()
    sm['radarState'] = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=40., vRel=-5., aLeadK=4.))
    sm.valid['radarState'] = True
    for step in range(70):
      now = BASE + step * STEP
      sm.logMonoTime.update(modelV2=now, radarState=now)
      self.assertEqual(self.ot.update(car_state(), CC, good_gate(), sm, now, lambda d, t: True, 0, False), 0)
    self.assertEqual(self.ot.reason, R.NO_SLOW_LEAD)

  def test_braking_ego_is_not_a_lead_pulling_away(self):
    # Ego braking toward a steady slow lead (aEgo -2.5) must not read as the lead pulling clear.
    sm = model_sm()
    sm['radarState'] = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=40., vRel=-2., aLeadK=0.))
    sm.valid['radarState'] = True
    fired = []
    for step in range(30):
      now = BASE + step * STEP
      sm.logMonoTime.update(modelV2=now, radarState=now)
      if self.ot.update(car_state(aEgo=-2.5), CC, good_gate(), sm, now, lambda d, t: True, 0, False):
        fired.append(now)
    self.assertTrue(fired)

  def test_side_lane_projection_and_debounce(self):
    # A faster car close ahead in the target lane pulls clear before the pass completes: not occupied.
    gate = good_gate(leftLaneTargetDx=35.0, leftLaneTargetVxRel=5.0, rightLaneExists=False)
    self.assertEqual(self.run_for(1.5, gate=gate)[0][1], LEFT)
    # A slower car far ahead (110 m) is not reached before the pass completes: not occupied.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    gate = good_gate(leftLaneTargetDx=110.0, leftLaneTargetVxRel=-6.0, rightLaneExists=False)
    self.assertEqual(self.run_for(1.5, gate=gate)[0][1], LEFT)
    # A slow car that will be reached during the pass blocks.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    gate = good_gate(leftLaneTargetDx=70.0, leftLaneTargetVxRel=-6.0, rightLaneExists=False)
    self.assertEqual(self.run_for(3.0, gate=gate), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.TARGET_LANE_OCCUPIED))
    # Hard floor: a target this close never counts as clear, however fast it is.
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(3.0, gate=good_gate(leftLaneTargetDx=15.0, leftLaneTargetVxRel=20.0, rightLaneExists=False)), [])

    def tracked(dxs, seconds=3.0, steady=True, states=None):
      """0x5D9 mux 4 left-lane samples every 0.5 s, then held. steady: behind a lead 2 m/s under cruise (~1.3 s dwell);
      otherwise closing at 5 m/s (0.6 s dwell)."""
      self.ot = TeslaAutoOvertake(right_allowed=True)
      self.ot.set_enabled(True)
      sm, fired = model_sm(), []
      cs = car_state(vCruise=27.0 * 3.6) if steady else car_state()
      for step in range(int(seconds * 1e9) // STEP + 1):
        t = BASE + step * STEP
        sm.logMonoTime['modelV2'] = t
        idx = min(step // 10, len(dxs) - 1)
        gate = good_gate(leadTargetVxRel=0.0 if steady else -5.0, leftLaneTargetDx=dxs[idx], rightLaneExists=False,
                         carLogMux4Ns=BASE + idx * 500 * MS)
        if self.ot.update(cs, CC, gate, sm, t, lambda d, now: True, 0, False):
          fired.append(t)
        if states is not None:
          states.append((self.ot.state, self.ot.reason))
      return fired
    # One slow estimate (60 -> 55 m in 0.5 s) does not veto or restart the dwell; the next normal one keeps it clear.
    self.assertEqual(len(tracked([60.0, 55.0, 56.0])), 1)
    # Two consecutive slow estimates veto.
    self.assertEqual(tracked([60.0, 55.0, 50.0]), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.TARGET_LANE_OCCUPIED))
    # 0.6 s dwell completes while one slow estimate is pending: hold in EVALUATING, fire on the clearing estimate at 1.0 s.
    states = []
    self.assertEqual(tracked([60.0, 55.0, 56.0], steady=False, states=states), [BASE + 1_000 * MS])
    self.assertEqual(states[16], (S.EVALUATING, R.NONE))  # 0.8 s: dwell done, still waiting
    # The second estimate also blocks: veto, never fire.
    self.assertEqual(tracked([60.0, 55.0, 50.0], steady=False), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.TARGET_LANE_OCCUPIED))
    # No next estimate within 1.5 s: give up as occupied, never fire.
    states = []
    self.assertEqual(tracked([60.0, 55.0], steady=False, states=states), [])
    self.assertEqual(states[int(2.05e9) // STEP], (S.BLOCKED, R.TARGET_LANE_OCCUPIED))

  def test_vetoes_and_reasons(self):
    cases = {
      "pulling away": ({"gate": good_gate(leadTargetVxRel=2.0)}, S.OFF, R.NO_SLOW_LEAD),
      "vxRel invalid": ({"gate": good_gate(leadTargetVxRelValid=False)}, S.OFF, R.NO_SLOW_LEAD),
      "lead far": ({"gate": good_gate(leadTargetDx=130.0)}, S.OFF, R.NO_SLOW_LEAD),
      "no lead": ({"gate": good_gate(leadTargetDx=0.0)}, S.OFF, R.NO_SLOW_LEAD),
      "lead near cruise": ({"cs": car_state(vCruise=92.0), "gate": good_gate(leadTargetVxRel=0.0)}, S.OFF, R.NO_SLOW_LEAD),
      "0x5D9 stale": ({"gate": good_gate(carLogMux4Fresh=False)}, S.OFF, R.NO_SLOW_LEAD),
      "stopped": ({"cs": car_state(vEgo=0.0)}, S.OFF, R.LOW_SPEED),
      "crawling": ({"cs": car_state(vEgo=5.0, vCruise=50.0)}, S.OFF, R.LOW_SPEED),
      "unknown road": ({"gate": good_gate(ordinaryRoad=None)}, S.BLOCKED, R.ROAD_UNKNOWN),
      "cruise unset": ({"cs": car_state(vCruise=255.0)}, S.OFF, R.LOW_SPEED),
      "curve": ({"sm": model_sm(curvature=-0.004)}, S.BLOCKED, R.HIGH_CURVATURE),
      "NaN curvature": ({"sm": model_sm(curvature=math.nan)}, S.BLOCKED, R.HIGH_CURVATURE),
      "NaN vEgo": ({"cs": car_state(vEgo=math.nan)}, S.OFF, R.LOW_SPEED),
      "inf vCruise": ({"cs": car_state(vCruise=math.inf)}, S.OFF, R.LOW_SPEED),
      "stale modelV2": ({"sm": model_sm(stale=True)}, S.OFF, R.NONE),
      "invalid modelV2": ({"sm": model_sm(valid=False)}, S.OFF, R.NONE),
      "raw blind spot SNA": ({"gate": good_gate(blindSpotClearLeft=False, blindSpotClearRight=False)}, S.BLOCKED, R.LANE_BLOCKED),
      "lines blacklisted": ({"gate": good_gate(leftLineUsage=3, rightLineUsage=3)}, S.BLOCKED, R.NO_PASSING_LANE),
      "lines rejected": ({"gate": good_gate(leftLineUsage=0, rightLineUsage=0)}, S.BLOCKED, R.NO_PASSING_LANE),
      "0x247 and 0x399 stale": ({"gate": good_gate(laneStatusFresh=False, autoLaneStatusFresh=False)}, S.BLOCKED, R.LANE_BLOCKED),
      "nav": ({"nav": True}, S.BLOCKED, R.NAV_CONFLICT),
      "0x24A": ({"conflict": RIGHT}, S.BLOCKED, R.NAV_CONFLICT),
      "0x239 stale": ({"gate": good_gate(lanesFresh=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "short view": ({"gate": good_gate(virtualLaneViewRange=15)}, S.BLOCKED, R.NO_PASSING_LANE),
      "no lanes": ({"gate": good_gate(leftLaneExists=False, rightLaneExists=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "fork": ({"gate": good_gate(leftFork=2, rightLaneExists=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "blind spots": ({"cs": car_state(leftBlindspot=True, rightBlindspot=True)}, S.BLOCKED, R.LANE_BLOCKED),
      "CH block": ({"available": lambda d, t: False}, S.BLOCKED, R.LANE_BLOCKED),
      "solid 0x247": ({"gate": good_gate(laneStatusFresh=True, laneStatus=16)}, S.BLOCKED, R.LANE_BLOCKED),
      "no lanes 0x247": ({"gate": good_gate(laneStatusFresh=True, laneStatus=3)}, S.BLOCKED, R.LANE_BLOCKED),
      "no lanes 0x399": ({"gate": good_gate(laneStatusFresh=True, laneStatus=4, autoLaneStatusFresh=True, autoLaneStatus=1)}, S.BLOCKED, R.LANE_BLOCKED),
      "occupied": ({"gate": good_gate(leftLaneTargetDx=30.0, rightLaneExists=False)}, S.BLOCKED, R.TARGET_LANE_OCCUPIED),
      "steering": ({"cs": car_state(steeringPressed=True)}, S.OFF, R.NONE),
      "blinker": ({"cs": car_state(rightBlinker=True)}, S.OFF, R.NONE),
      "lane change": ({"sm": model_sm(lane_change="laneChangeStarting")}, S.OFF, R.NONE),
      "CH off": ({"gate": good_gate(chEnabled=False)}, S.OFF, R.DISABLED),
    }
    for name, (kwargs, state, reason) in cases.items():
      with self.subTest(name=name):
        self.ot = TeslaAutoOvertake(right_allowed=True)
        self.ot.set_enabled(True)
        self.assertEqual(self.run_for(4.0, **kwargs), [])
        self.assertEqual((self.ot.state, self.ot.reason), (state, reason))
    self.ot = TeslaAutoOvertake(right_allowed=True)  # TeslaAutoOvertake off
    self.assertEqual(self.run_for(4.0), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.OFF, R.DISABLED))

  def test_traffic_control_and_route_veto_ranges(self):
    # Any stop-type control (a red light included) vetoes within max(100 m, 5 s of travel); a farther one lets the dwell run.
    def tc_update(t, distance, v_ego, light_state=1):
      tc = SimpleNamespace(available=True, control_type=3, distance=distance, light_state=light_state, frame_mono_time=t)
      sm = model_sm()
      sm.logMonoTime['modelV2'] = t
      return self.ot.update(car_state(vEgo=v_ego, vCruise=v_ego * 3.6 + 15.0), CC, good_gate(), sm, t, lambda d, t: True, 0, False,
                            traffic_control=tc)
    for v_ego, clear_m, veto_m in ((15.0, 101.0, 99.0), (20.0, 101.0, 99.0), (100.0 / 3.6, 140.0, 138.0)):
      self.ot = TeslaAutoOvertake(right_allowed=True)
      self.ot.set_enabled(True)
      tc_update(BASE, clear_m, v_ego)
      self.assertEqual((self.ot.state, self.ot.reason), (S.EVALUATING, R.NONE), v_ego)
      tc_update(BASE + STEP, veto_m, v_ego)
      self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.TRAFFIC_CONTROL), v_ego)
    # Navigation: the turn-side restriction starts 300 m out; the both-sides block never reaches beyond 300 m.
    self.assertEqual(_zones(10.0), (150.0, 300.0))
    self.assertEqual(_zones(40.0), (300.0, 300.0))

  def test_latched_red_survives_a_shrinking_speed_scaled_range(self):
    # A red at 138.5 m latches at 27.8 m/s (range 139 m). Braking to 27.55 m/s shrinks the range to 137.75 m: the repeated
    # observation of the same stop line must keep the latch, and so must the signal dropping out afterwards.
    def tc_update(t, v_ego, available=True):
      tc = SimpleNamespace(available=available, control_type=3, distance=138.5, light_state=1, frame_mono_time=BASE)
      sm = model_sm()
      sm.logMonoTime['modelV2'] = t
      self.ot.update(car_state(vEgo=v_ego, vCruise=115.0), CC, good_gate(), sm, t, lambda d, t: True, 0, False, traffic_control=tc)
      return (self.ot.state, self.ot.reason)
    self.assertEqual(tc_update(BASE, 27.8), (S.BLOCKED, R.TRAFFIC_CONTROL))
    self.assertEqual(tc_update(BASE + STEP, 27.55), (S.BLOCKED, R.TRAFFIC_CONTROL))
    self.assertEqual(tc_update(BASE + 2 * STEP, 27.55, available=False), (S.BLOCKED, R.TRAFFIC_CONTROL))

  def test_overtake_side_block_diagnostics(self):
    gate = good_gate(laneStatus=3, autoLaneStatus=1, virtualLaneViewRange=22, rightLaneExists=False)
    self.assertEqual(overtake_side_blocks(gate, "Left"), ("no_lanes",))
    self.assertEqual(self.run_for(4.0, gate=gate, cs=car_state(vEgo=17.0)), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.BLOCKED, R.LANE_BLOCKED))

    for fields, side, expected in (
      ({"laneStatus": 16}, "Right", ("solid_line",)),
      ({"requestStatus": 11}, "Left", ("solid_line",)),
      ({"requestStatus": 16}, "Right", ("solid_line",)),
      ({"autoLaneStatus": 21}, "Left", ("solid_line",)),
      ({"autoLaneStatus": 26}, "Right", ()),
      ({"autoLaneStatus": 27}, "Right", ("solid_line",)),
      ({"blindSpotFresh": False}, "Left", ("blindspot_stale",)),  # native 0x39B stale
      ({"autoLaneStatusFresh": False}, "Left", ()),  # 0x399 says nothing about blind spots
      ({"blindSpotClearRight": False, "blindSpotWarnRight": True}, "Right", ("blindspot_occupied",)),
      ({"blindSpotClearLeft": False}, "Left", ("blindspot_unconfirmed",)),
    ):
      with self.subTest(fields=fields, side=side):
        self.assertEqual(overtake_side_blocks(good_gate(disabledChecksMask=1, **fields), side), expected)

  def test_side_specific_vetoes_fall_back_right(self):
    for name, kwargs in {"0x399 left lane type": {"gate": good_gate(autoLaneStatusFresh=True, autoLaneStatus=26)},
                         "0x247 left line": {"gate": good_gate(laneStatusFresh=True, requestStatus=11)},
                         "left occupied": {"gate": good_gate(leftLaneTargetDx=50.0)},  # < 40 + 15
                         "left fork": {"gate": good_gate(leftFork=2)},
                         "left blind spot not clear": {"gate": good_gate(blindSpotClearLeft=False)},
                         "left line blacklisted": {"gate": good_gate(leftLineUsage=3)},
                         "left line rejected": {"gate": good_gate(leftLineUsage=0)},
                         "left CH block": {"available": lambda d, t: d == RIGHT}}.items():
      with self.subTest(name=name):
        self.ot = TeslaAutoOvertake(right_allowed=True)
        self.ot.set_enabled(True)
        self.assertEqual(self.run_for(3.1, **kwargs)[0][1], RIGHT)
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(3.1, gate=good_gate(leftLaneTargetDx=55.0, rightLaneExists=False))[0][1], LEFT)  # far enough ahead
    for usage in (1, 2):  # AVAILABLE and FUSED both count as an actively used line
      self.ot = TeslaAutoOvertake(right_allowed=True)
      self.ot.set_enabled(True)
      self.assertEqual(self.run_for(3.1, gate=good_gate(leftLineUsage=usage, rightLineUsage=0))[0][1], LEFT)
    self.ot = TeslaAutoOvertake(right_allowed=True)
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(3.1, gate=good_gate(laneStatusFresh=False, autoLaneStatusFresh=True))[0][1], LEFT)  # 0x399 alone


  def step_gates(self, seconds, gate_at, cs_at=None, start=BASE):
    """Evaluate every 50 ms with gate_at(t) / cs_at(t); returns [(t, direction)] and the (state, reason) per step."""
    fired, trace, sm = [], {}, model_sm()
    for t in range(start, start + int(seconds * 1e9) + 1, STEP):
      sm.logMonoTime['modelV2'] = t
      direction = self.ot.update(cs_at(t) if cs_at else car_state(), CC, gate_at(t), sm, t, lambda d, now: True, 0, False)
      trace[t] = (self.ot.state, self.ot.reason)
      if direction:
        fired.append((t, direction))
    return fired, trace

  @staticmethod
  def side_sequence(side, samples):
    """gate_at(t) for a one-passing-lane road whose 0x5D9 mux 4 side target follows samples [(frame_t, dx)]."""
    def gate_at(t):
      frame_t, dx = max((s for s in samples if s[0] <= t), key=lambda s: s[0])
      left = side == "Left"
      return good_gate(leftLaneExists=left, rightLaneExists=not left, carLogMux4Ns=frame_t,
                       **{"leftLaneTargetDx" if left else "rightLaneTargetDx": dx})
    return gate_at

  def test_near_side_target_vanishing_into_blind_spot_holds_3_5_s(self):
    # Field 0000002a segment 7: 0x5D9 mux 4 right reports 0.625 m, 0.53 s later the car slides into the blind-spot
    # transition zone and mux 4 reports 0 (then a far car at 52.75 m). The overtake fired 0.6 s after the 0 and 0x39B only
    # reported the right blind spot 1.14 s after that. The side stays latched 3.5 s from the vanish (0.55 s: 50 ms grid).
    vanish = BASE + 550 * MS
    gate_at = self.side_sequence("Right", [(BASE, 0.625), (vanish, 0.0), (BASE + 1_530 * MS, 52.75)])
    fired, trace = self.step_gates(6.0, gate_at)
    self.assertTrue(fired, "the hold must expire")
    self.assertEqual(fired[0][1], RIGHT)
    self.assertGreaterEqual(fired[0][0], vanish + NEAR_SIDE_VANISH_HOLD_NS)
    for t in (vanish, vanish + 600 * MS, vanish + 1_150 * MS, vanish + 3_450 * MS):
      self.assertEqual(trace[t], (S.BLOCKED, R.TARGET_LANE_OCCUPIED), (t - BASE) / 1e6)
    # A jump of more than 15 m away from a near (<= 12 m) target also latches, here on the left.
    self.setUp()
    jump = BASE + 1_000 * MS
    fired, trace = self.step_gates(6.0, self.side_sequence("Left", [(BASE, 8.0), (jump, 31.0)]), start=BASE)
    self.assertTrue(fired and fired[0][1] == LEFT and fired[0][0] >= jump + NEAR_SIDE_VANISH_HOLD_NS, fired)
    self.assertEqual(trace[jump + 3_000 * MS], (S.BLOCKED, R.TARGET_LANE_OCCUPIED))
    # A side target farther than 12 m is no near-side target: once it is gone, the normal dwell applies.
    self.setUp()
    fired, _ = self.step_gates(2.0, self.side_sequence("Right", [(BASE, 13.0), (vanish, 0.0)]))
    self.assertTrue(fired and fired[0][0] < vanish + 1_000 * MS, fired)

  def test_blind_spot_clear_hysteresis_1_5_s(self):
    cleared = BASE + 1_000 * MS
    for name, cs_at, gate_at in (
      ("carState", lambda t: car_state(rightBlindspot=t < cleared), lambda t: good_gate(leftLaneExists=False)),
      ("gate warning", None, lambda t: good_gate(leftLaneExists=False, blindSpotWarnRight=t < cleared,
                                                    blindSpotClearRight=t >= cleared)),
    ):
      with self.subTest(source=name):
        self.setUp()
        fired, trace = self.step_gates(4.0, gate_at, cs_at)
        self.assertTrue(fired and fired[0][1] == RIGHT, fired)
        self.assertGreaterEqual(fired[0][0], cleared - STEP + BLINDSPOT_CLEAR_HOLD_NS)
        self.assertEqual(trace[cleared + 1_400 * MS], (S.BLOCKED, R.LANE_BLOCKED))
    # The hold is per side: a left blind spot never delays a right overtake.
    self.setUp()
    fired, _ = self.step_gates(1.0, lambda t: good_gate(), lambda t: car_state(leftBlindspot=t < BASE + 200 * MS))
    self.assertEqual(fired[0], (BASE + OVERTAKE_CONFIRM_MIN_NS, RIGHT))


class TestRawBlindSpotClear(TestCase):
  """TeslaChLaneGate.snapshot(): only a fresh native bus 2 0x39B 0 is clear; SNA (3), a warning, a CarState warning, a stale
  frame or any BLE 0x399 blind-spot bits are not."""

  def snapshot(self, *frames, now=BASE, cs_levels=(None, None)):
    adapter = make_adapter()
    for t, frame in frames:
      adapter.observe_can([(t, [frame])])
    snap = adapter.lane_gate.snapshot(now, cs_levels)
    return snap.blindSpotClearLeft, snap.blindSpotClearRight

  def test_raw_levels(self):
    self.assertEqual(self.snapshot((BASE, das_status_frame(0, 0))), (True, True))
    self.assertEqual(self.snapshot((BASE, das_status_frame(3, 3))), (False, False))  # SNA on both sides
    self.assertEqual(self.snapshot((BASE, das_status_frame(3, 0))), (False, True))  # opendbc would read SNA as False
    self.assertEqual(self.snapshot((BASE, das_status_frame(1, 2))), (False, False))
    self.assertEqual(self.snapshot((BASE, das_status_frame(0, 0)), cs_levels=(2, 0)), (False, True))
    self.assertEqual(self.snapshot((BASE, das_status_frame(0, 0)), cs_levels=(0, 0)), (True, True))
    self.assertEqual(self.snapshot(cs_levels=(0, 0)), (False, False))  # CarState 0 alone may be SNA: never clear
    self.assertEqual(self.snapshot((BASE, das_status_frame(0, 0)), now=BASE + 1_001 * MS), (False, False))  # stale
    self.assertEqual(self.snapshot((BASE, auto_frame(8, blindspot=(0, 0)))), (False, False))  # BLE 0x399 bits never clear
    self.assertEqual(self.snapshot((BASE, auto_frame(8, blindspot=(2, 2))), (BASE, das_status_frame(0, 0))), (True, True))


class TestOvertakePulse(TestCase):
  """Real bus 1 CH frames -> TeslaCardAdapter -> TurnSignalArbiter -> 0x249."""

  def setUp(self):
    self.adapter = make_adapter()
    self.adapter.configure_ch(True, True, True)
    self.adapter.turn_signals.sm.update(model_sm())
    self.cs = car_state()
    self.counter = 0

  def tick(self, t, *extra, mux4=True, blindspot=(0, 0), auto=True, status=None):
    """blindspot: native bus 2 0x39B (left, right) raw levels; None sends no 0x39B. 0x399 keeps its noise blind-spot bits
    (raw 3 SNA), which must never matter. status: the 0x311 payload (default: both lamps off)."""
    self.counter += 1
    self.adapter.turn_signals.sm.logMonoTime['modelDataV2SP'] = t  # modelDataV2SP and modelV2 stay fresh
    self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
    # Matched ordinary road, map class 2, Tesla additive checksum.
    frames = [(0x238, bytes.fromhex("100000100000005a"), CH), lanes_frame(), lane_frame(10),
              *([auto_frame(8)] if auto else []), *([das_status_frame(*blindspot)] if blindspot is not None else []),
              (0x249, stock(self.counter & 15), 1), (0x311, status or warning(), 0), *extra]
    if mux4:
      frames.append(mux4_frame(40.0, vx=-5.0))
    self.adapter.observe_can([(t, frames)])
    return [s.dat[2] & 15 for s in self.adapter.control_sends(self.cs, CC, t) if s.address == 0x249]

  def drive(self, seconds, start=BASE, **kw):
    return [(t, turns) for t in range(start, start + int(seconds * 1e9) + 1, STEP) if (turns := self.tick(t, **kw))]

  def test_left_pulse_after_dwell_is_bounded_and_published(self):
    sends = self.drive(1.6)
    self.assertEqual(sends[0], (BASE + OVERTAKE_CONFIRM_NS, [6]))
    self.assertTrue(all(t - sends[0][0] < PULSE_NS for t, _ in sends), sends)  # 350 ms pulse, one frame per stock counter
    self.assertTrue(all(turns == [6] for _, turns in sends))
    state = messaging.new_message('carStateSP').carStateSP
    self.adapter.publish_state(state, BASE + 1_600 * MS)
    gate = state.teslaLaneGate
    self.assertEqual((gate.autoOvertakeState, gate.autoOvertakeDirection, gate.autoOvertakeReason), (2, 1, 10))
    self.assertEqual(self.drive(8.0, BASE + 1_650 * MS), [])  # inside 10 s cooldown

  def test_preemption_and_aborts(self):
    # 0x24A intent for the other side forbids overtaking; the arbiter's CH path owns the stalk.
    adapter = self.adapter
    sends = [(t, turns) for t in range(BASE, BASE + 2_000 * MS, STEP) if (turns := self.tick(t, intent_frame("right")))]
    self.assertTrue(all(6 not in turns for _, turns in sends), sends)
    self.assertEqual((adapter.turn_signals.auto_overtake.state, adapter.turn_signals.auto_overtake.reason), (S.BLOCKED, R.NAV_CONFLICT))

    # Navigation lane-change request active: no overtake.
    self.setUp()
    model = self.adapter.turn_signals.sm['modelDataV2SP']
    model.navLaneChange, model.navigationActive, model.navigationModel = RIGHT, True, True
    self.adapter.turn_signals.sm.updated['modelDataV2SP'] = True
    self.assertFalse(self.adapter.turn_signals.nav_enabled)  # NavLaneChange off: no navigation tap, but still a request
    self.assertEqual(self.drive(2.0), [])
    self.assertEqual(self.adapter.turn_signals.auto_overtake.reason, R.NAV_CONFLICT)

    # Steering mid-pulse aborts it; 0x311 hazards abort it.
    for name, change in (("steering", lambda: setattr(self.cs, 'steeringPressed', True)),
                         ("opposite blinker", lambda: setattr(self.cs, 'rightBlinker', True))):
      with self.subTest(name=name):
        self.setUp()
        self.assertEqual(self.drive(0.6)[0][1], [6])
        change()
        self.assertEqual(self.drive(0.3, BASE + 650 * MS), [])
    self.setUp()
    self.assertEqual(self.drive(0.6)[0][1], [6])
    hazard = warning(bits=0b0101)
    self.adapter.observe_can([(BASE + 650 * MS, [(0x311, hazard, 0), (0x249, stock(14), 1)])])
    self.assertEqual(self.adapter.control_sends(self.cs, CC, BASE + 650 * MS), [])

  def test_stalk_gap_and_turn_signal_requirement(self):
    self.adapter.turn_signals.stalk.last_started_ns = BASE + 1_000 * MS  # e.g. a 0x24A pulse 1 s in
    sends = self.drive(5.5)
    self.assertEqual(sends[0][0], BASE + 4_000 * MS + OVERTAKE_CONFIRM_NS)  # the dwell counts only after the 3 s stalk gap
    adapter = make_adapter(turn_signal=False)
    adapter.configure_ch(True, False, True)
    self.assertFalse(adapter.turn_signals.auto_overtake.enabled)
    adapter.configure_ch(True, True, False)
    self.assertFalse(adapter.turn_signals.auto_overtake.enabled)

  def test_stale_targets_never_pulse(self):
    self.assertEqual(self.drive(4.0, mux4=False), [])

  def test_no_raw_blind_spot_reading_never_pulses(self):
    for blindspot in (None, (3, 3)):
      with self.subTest(blindspot=blindspot):
        self.setUp()
        self.assertEqual(self.drive(4.0, blindspot=blindspot), [])  # CarState reads raw SNA as no blind spot; overtake must not
        self.assertEqual(self.adapter.turn_signals.auto_overtake.reason, R.LANE_BLOCKED)

  def test_production_overtake_never_pulses_right(self):
    right_only = lanes_frame(left=False)
    self.assertEqual([t for t in range(BASE, BASE + 3_000 * MS, STEP) if self.tick(t, right_only, blindspot=None)], [])
    self.assertEqual(self.adapter.turn_signals.auto_overtake.reason, R.NO_PASSING_LANE)

  def test_native_0x39b_gap_during_right_overtake_pulse(self):
    # Native 0x39B arrives at only ~2 Hz: one sample keeps the blind-spot clear fresh for 1 s, then the pulse aborts.
    pulse_start = BASE + OVERTAKE_CONFIRM_NS
    first = pulse_start - 694 * MS
    right_only = lanes_frame(left=False)
    for next_sample in (True, False):
      with self.subTest(next_sample=next_sample):
        self.setUp()
        self.adapter.turn_signals.auto_overtake.right_allowed = True  # the 0x39B gap mechanics, not the side policy
        self.adapter.observe_can([(first, [das_status_frame(0, 0)])])
        sends = [t for t in range(BASE, pulse_start + 1, STEP) if self.tick(t, right_only, blindspot=None)]
        self.assertEqual(sends, [pulse_start])
        self.assertEqual(self.adapter.turn_signals.auto_overtake.direction, RIGHT)
        self.assertEqual(self.tick(pulse_start + 57 * MS, right_only, blindspot=None), [2])
        if next_sample:
          self.assertEqual(self.tick(first + 978 * MS, right_only, das_status_frame(0, 0), blindspot=None), [2])
          self.assertEqual(self.tick(first + 978 * MS + STEP, right_only, blindspot=None), [2])
        else:
          self.assertEqual(self.tick(first + 1_001 * MS, right_only, blindspot=None), [])
          self.assertEqual(self.adapter.turn_signals.auto_overtake.reason, R.LANE_BLOCKED)

  def test_solid_line_aborts_pulse_even_with_permission_check_off(self):
    self.adapter.lane_gate.checks["TeslaLanePermissionCheck"] = False
    t0 = self.start_pulse()
    self.assert_aborted(t0, lane_frame(16))

  def assert_aborted(self, start, *extra):
    """0 frames at +50 / +100 ms and the HUD no longer shows the overtake."""
    for t in (start + STEP, start + 2 * STEP):
      self.assertEqual(self.tick(t, *extra), [], t - start)
    ot = self.adapter.turn_signals.auto_overtake
    self.assertNotIn(ot.state, (S.OVERTAKING_LEFT, S.OVERTAKING_RIGHT))
    self.assertEqual((ot.direction, self.adapter.turn_signals.overtake_turn), (0, 0))
    state = messaging.new_message('carStateSP').carStateSP
    self.adapter.publish_state(state, start + 2 * STEP)
    self.assertEqual(state.teslaLaneGate.autoOvertakeDirection, 0)
    self.assertNotIn(state.teslaLaneGate.autoOvertakeState, (2, 3))

  def start_pulse(self):
    sends = self.drive(0.6)
    self.assertEqual(sends, [(BASE + OVERTAKE_CONFIRM_NS, [6])])
    return sends[0][0]

  def test_manual_stalk_override_cancels_pulse(self):
    t0 = self.start_pulse()
    manual = create_stalk_frame(stock(3), "right")  # valid checksum, but not a neutral template: the driver moved the stalk
    self.adapter.observe_can([(t0 + 10 * MS, [(0x249, manual, 1)])])
    self.assertEqual(self.adapter.turn_signals.overtake_turn, 0)  # cancelled on arrival, not at the next update
    self.assert_aborted(t0)  # neutral frames afterwards must not resume it

  def test_opposite_0x311_cancels_pulse_on_arrival(self):
    t0 = self.start_pulse()
    self.adapter.observe_can([(t0 + 10 * MS, [(0x311, warning(bits=0b0100), 0)])])
    self.assertEqual(self.adapter.turn_signals.overtake_turn, 0)
    self.assert_aborted(t0)

  def test_disable_mid_pulse_cancels(self):
    for name, config in (("TeslaAutoOvertake off", (True, True, False)), ("TeslaChCan off", (False, True, False)),
                         ("CH turn signal off", (True, False, False))):
      with self.subTest(name=name):
        self.setUp()
        t0 = self.start_pulse()
        self.adapter.configure_ch(*config)
        self.assert_aborted(t0)
        self.assertEqual(self.adapter.turn_signals.auto_overtake.state, S.OFF)

  def test_new_blind_spot_or_ch_block_mid_pulse_cancels(self):
    t0 = self.start_pulse()
    self.cs.leftBlindspot = True
    self.assert_aborted(t0)
    self.setUp()
    t0 = self.start_pulse()
    self.assert_aborted(t0, lane_frame(29))  # fresh explicit 0x247 BLOCKED_LEFT
    for name, bs in (("0x39B raw warning", (1, 0)), ("0x39B raw SNA", (3, 0))):
      with self.subTest(name=name):
        self.setUp()
        t0 = self.start_pulse()
        for t in (t0 + STEP, t0 + 2 * STEP):
          self.assertEqual(self.tick(t, blindspot=bs), [], t - t0)
        ot = self.adapter.turn_signals.auto_overtake
        self.assertNotIn(ot.state, (S.OVERTAKING_LEFT, S.OVERTAKING_RIGHT))
        self.assertEqual((ot.direction, self.adapter.turn_signals.overtake_turn), (0, 0))
    self.setUp()
    t0 = self.start_pulse()
    self.cs.rightBlindspot = True  # the other side does not matter
    self.assertEqual(self.tick(t0 + STEP), [6])

  def test_cancel_blinker_after_lane_change_completes(self):
    # Start a left lane change, hold laneChangeStarting for 1.2 s with desire prob >= 0.05, then finish while blinker stays ON.
    t = BASE
    meta = self.adapter.turn_signals.sm['modelV2'].meta
    meta.laneChangeState = "laneChangeStarting"
    meta.laneChangeDirection = "left"
    meta.desireState = [0.0, 0.0, 0.0, 0.8, 0.0]
    self.cs.leftBlinker = True
    for i in range(25):  # 1.25 s
      t = BASE + i * STEP
      self.counter += 1
      self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
      self.adapter.turn_signals.sm.logMonoTime['modelDataV2SP'] = t
      self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, warning(bits=0b0001), 0)])])
      self.assertEqual(self.adapter.control_sends(self.cs, CC, t), [])

    # Lane change finishes -> transitions to preLaneChange while left blinker is still latched ON -> sends same-side cancel (6).
    meta.laneChangeState = "preLaneChange"
    meta.desireState = [0.0, 0.0, 0.0, 0.0, 0.0]
    t += STEP
    self.counter += 1
    self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
    self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, warning(bits=0b0001), 0)])])
    sends = [s.dat[2] & 15 for s in self.adapter.control_sends(self.cs, CC, t) if s.address == 0x249]
    self.assertEqual(sends, [6])

    # As soon as 0x311 reports blinker OFF, cancel stops immediately (never re-enables the blinker).
    t += STEP
    self.counter += 1
    self.cs.leftBlinker = False
    self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
    self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, warning(bits=0), 0)])])
    self.assertEqual(self.adapter.control_sends(self.cs, CC, t), [])

    # Aborted by blind spot: must NOT cancel the blinker.
    self.setUp()
    meta = self.adapter.turn_signals.sm['modelV2'].meta
    meta.laneChangeState = "laneChangeStarting"
    meta.laneChangeDirection = "right"
    meta.desireState = [0.0, 0.0, 0.0, 0.0, 0.7]
    self.cs.rightBlinker = True
    for i in range(25):
      t = BASE + i * STEP
      self.counter += 1
      self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
      self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, warning(bits=0b0100), 0)])])
      self.adapter.control_sends(self.cs, CC, t)
    self.cs.rightBlindspot = True
    meta.laneChangeState = "preLaneChange"
    t += STEP
    self.counter += 1
    self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
    self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, warning(bits=0b0100), 0)])])
    self.assertEqual(self.adapter.control_sends(self.cs, CC, t), [])

  def finish_lane_change(self, direction, *end_frames, ch_available=None):
    """Hold laneChangeStarting 1.25 s with the blinker latched, then leave it with end_frames on bus 1 (raw 0x399 blind spot
    clear, CarState blind spot clear). ch_available: call TurnSignalArbiter.update on the last frame without turn_available.
    Returns the 0x249 cancel-tap sends of the last frame."""
    self.setUp()
    left = direction == "left"
    meta = self.adapter.turn_signals.sm['modelV2'].meta
    meta.laneChangeState, meta.laneChangeDirection = "laneChangeStarting", direction
    meta.desireState = [0.0, 0.0, 0.0, 0.8 if left else 0.0, 0.0 if left else 0.8]
    setattr(self.cs, "leftBlinker" if left else "rightBlinker", True)
    status = warning(bits=0b0001 if left else 0b0100)
    t = BASE
    for i in range(26):
      t = BASE + i * STEP
      if i == 25:
        meta.laneChangeState = "preLaneChange"
        meta.desireState = [0.0] * 5
      self.counter += 1
      self.adapter.turn_signals.sm.logMonoTime['modelV2'] = t
      self.adapter.turn_signals.sm.logMonoTime['modelDataV2SP'] = t
      self.adapter.observe_can([(t, [(0x249, stock(self.counter & 15), 1), (0x311, status, 0), *(end_frames if i == 25 else ())])])
      if i == 25 and ch_available is not None:
        sends = self.adapter.turn_signals.update(self.cs, CC, t, ch_available, t, self.adapter.lane_gate.snapshot(t))
      else:
        sends = self.adapter.control_sends(self.cs, CC, t)
    return [s.dat[2] & 15 for s in sends if s.address == 0x249]

  def test_ch_obstacle_abort_does_not_cancel_blinker(self):
    for direction in ("left", "right"):
      baseline = self.finish_lane_change(direction)
      self.assertTrue(baseline, direction)  # a clean completion taps the same-side cancel
      left = direction == "left"
      # Physical CH obstacles on the completed side: the lane change was aborted, keep the driver's blinker on.
      obstacles = ((auto_frame(15 if left else 16, blindspot=(0, 0)), "0x399 side obstacle"),
                   (auto_frame(22 if left else 24, blindspot=(0, 0)), "0x399 TTC"),
                   (auto_frame(13 if left else 14, blindspot=(0, 0)), "0x399 front obstacle"),
                   (lane_frame(10, 7 if left else 12), "0x247 ultrasound"),
                   (lane_frame(10, 10 if left else 15), "0x247 ultrasound+camera"),
                   (lane_frame(29 if left else 30), "0x247 side blocked"),
                   (lane_frame(36), "0x247 blind-spot restriction"))
      for frame, name in obstacles:
        with self.subTest(direction=direction, obstacle=name):
          self.assertEqual(self.finish_lane_change(direction, frame), [])
      # Lane-change-only blocks (slow target, line type, no lane) and an opposite-side obstacle are not aborts.
      others = ((lane_frame(10, 20 if left else 21), "0x247 slow target"),
                (lane_frame(10, 11 if left else 16), "0x247 line type"),
                (auto_frame(26 if left else 27, blindspot=(0, 0)), "0x399 line type"),
                (lane_frame(9 if left else 8), "0x247 other side only"),
                (auto_frame(16 if left else 15, blindspot=(0, 0)), "0x399 opposite side obstacle"))
      for frame, name in others:
        with self.subTest(direction=direction, block=name):
          self.assertEqual(self.finish_lane_change(direction, frame), baseline)
      # Callers that omit turn_available keep the old behavior: a non-obstacle ch_available block is not an abort.
      with self.subTest(direction=direction, caller="no turn_available"):
        self.assertEqual(self.finish_lane_change(direction, ch_available=lambda d, t: False), baseline)


  def c3_lane_change(self, t0, state="laneChangeStarting", blindspot=(0, 0), until_ms=1_000, start_ms=400):
    """After the left overtake pulse at t0 the car lights the left lamp and the model starts the lane change.
    Returns {t: 0x249 turns} for ticks from t0 + start_ms to t0 + until_ms."""
    meta = self.adapter.turn_signals.sm['modelV2'].meta
    meta.laneChangeState, meta.laneChangeDirection, meta.desireState = state, "left", [0.0, 0.0, 0.0, 0.8, 0.0]
    self.cs.leftBlinker = True
    return {t: self.tick(t, status=warning(bits=0b0001), blindspot=blindspot)
            for t in range(t0 + start_ms * MS, t0 + until_ms * MS + 1, STEP)}

  def test_level2_blind_spot_cancels_c3_blinker_after_start_guard(self):
    for state in ("laneChangeStarting", "preLaneChange"):
      with self.subTest(state=state):
        self.setUp()
        t0 = self.start_pulse()
        self.assertFalse(any(self.c3_lane_change(t0, state, until_ms=450).values()))
        sends = self.c3_lane_change(t0, state, blindspot=(2, 0), start_ms=500, until_ms=1_100)
        # Armed at once, but held off until POST_START_CANCEL_GUARD_NS after the start pulse, then a same-side tap.
        self.assertFalse(any(turns for t, turns in sends.items() if t < t0 + 1_000 * MS), sends)
        self.assertEqual(sends[t0 + 1_000 * MS], [6])
        self.assertEqual(self.adapter.turn_signals.lamp.cancel_reason, "obstacle_abort")
    # Level 1 alone in preLaneChange is not an abort: DesireHelper waits, the lamp stays on.
    self.setUp()
    t0 = self.start_pulse()
    self.assertFalse(any(self.c3_lane_change(t0, "preLaneChange", blindspot=(1, 0), until_ms=1_500).values()))

  def test_c3_lane_change_withdrawn_for_blind_spot_cancels_blinker(self):
    t0 = self.start_pulse()
    self.assertFalse(any(self.c3_lane_change(t0, until_ms=1_050).values()))
    meta = self.adapter.turn_signals.sm['modelV2'].meta
    meta.laneChangeState = "preLaneChange"  # DesireHelper withdrew the desire for a level 1 blind spot
    sends = self.tick(t0 + 1_100 * MS, status=warning(bits=0b0001), blindspot=(1, 0))
    self.assertEqual(sends, [6])
    # Withdrawn without any obstacle (model never committed): not an abort, no cancel.
    self.setUp()
    t0 = self.start_pulse()
    self.c3_lane_change(t0, until_ms=1_050)
    self.adapter.turn_signals.sm['modelV2'].meta.laneChangeState = "preLaneChange"
    self.assertEqual(self.tick(t0 + 1_100 * MS, status=warning(bits=0b0001)), [])

  def test_driver_stalk_lamp_is_never_cancelled_for_level2(self):
    t0 = self.start_pulse()
    self.c3_lane_change(t0, until_ms=450)
    manual = create_stalk_frame(stock(3), "left")  # the driver takes the lamp over with the physical stalk
    self.adapter.observe_can([(t0 + 460 * MS, [(0x249, manual, 1)])])
    sends = self.c3_lane_change(t0, blindspot=(2, 0), start_ms=500, until_ms=2_000)
    self.assertFalse(any(sends.values()), sends)


class _NavSM(SimpleNamespace):
  def __getitem__(self, k):
    return self.data[k]


class TestRouteLanePolicyStaleAge(TestCase):
  """A fresh navStateSP whose phone ageMs aged out (>= 2000 ms, 0xFFFE, 0xFFFF) dead-reckons the junction latch instead of
  clearing it; explicit arrived / off-route / routeOk=False still clear at once."""

  @staticmethod
  def _update(policy, now_ns, age_ms=100, status='navigating', on_route=True, route_ok=True):
    state = SimpleNamespace(ageMs=age_ms, onRoute=on_route, distanceToManeuverM=100.0, maneuverType=6, status=status)
    nav = SimpleNamespace(navState=state, phoneLocationOk=True, routeOk=route_ok, hasNavState=True, rerouting=False, frameIndex=now_ns)
    sm = _NavSM(valid={'navStateSP': True}, logMonoTime={'navStateSP': now_ns}, recv_time={}, data={'navStateSP': nav})
    return policy.update(sm, v_ego=10.0, now_ns=now_ns)

  def test_stale_age_keeps_latch_explicit_states_clear(self):
    for age in (2000, 0xFFFE, 0xFFFF):
      p = RouteLanePolicy()
      d = self._update(p, BASE)
      self.assertTrue(d.block_both)
      self.assertEqual(d.forbidden_dir, RIGHT)
      d = self._update(p, BASE + 1_000 * MS, age_ms=age)
      self.assertTrue(d.block_both, age)
      self.assertEqual(d.forbidden_dir, RIGHT, age)
      self.assertTrue(p.latch.active, age)
    for kw in ({'status': 'arrived'}, {'on_route': False}, {'route_ok': False}):
      p = RouteLanePolicy()
      self.assertTrue(self._update(p, BASE).block_both)
      d = self._update(p, BASE + 1_000 * MS, age_ms=0xFFFF, **kw)
      self.assertFalse(d.block_both, kw)
      self.assertFalse(p.latch.active, kw)
