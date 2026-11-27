"""TeslaAutoOvertake state machine and its bounded 0x249 pulse through TurnSignalArbiter / TeslaCardAdapter.

Failure modes covered: a pulse without a continuous 3 s dwell (or the dwell surviving a side flip or an evaluation gap);
overtaking a lead that is pulling away or whose vxRel is invalid; the wrong side preference or no right fallback; crossing a
solid line, a missing lane or a selected fork; ignoring an occupied target lane, a blind spot or a CH block; running next to
a navigation or 0x24A request; a repeat inside the 15 s cooldown; an unbounded or unabortable pulse; starting inside the
shared 3 s stalk gap; running without CH turn signals.
"""
from types import SimpleNamespace
from unittest import TestCase

from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import intent_frame, lane_frame, make_adapter
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_turn_signals import BASE, MS, stock, warning
from openpilot.sunnypilot.selfdrive.car.tesla.turn_signals import PULSE_NS
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import LEFT, RIGHT
from openpilot.sunnypilot.selfdrive.controls.lib.tesla_ch_overtake import (OVERTAKE_CONFIRM_NS, OVERTAKE_COOLDOWN_NS, OvertakeReason as R,
                                                                         OvertakeState as S, TeslaAutoOvertake)

STEP = 50 * MS


def lanes_frame(left=True, right=True, view=60, width_raw=5, left_fork=0, right_fork=0, src=1):
  """0x239 DAS_lanes: bit 0 left lane, bit 1 right lane, width raw bits 4..7, view range byte 1, forks bits 52..55."""
  value = int(left) | int(right) << 1 | width_raw << 4 | view << 8 | 100 << 16 | left_fork << 52 | right_fork << 54
  return (0x239, value.to_bytes(8, "little"), src)


def mux4_frame(lead_m=0.0, second_m=0.0, left_m=0.0, right_m=0.0, vx=None, src=1):
  """0x5D9 mux 4: in-lane lead / 2nd lead dx, side target dx (0.0625 m) and lead vxRel (0.1 m/s - 51.1; raw 0 invalid)."""
  raw = lambda m: int(round(m / 0.0625))  # noqa: E731
  vx_raw = int(round((vx + 51.1) / 0.1)) if vx is not None else 0
  value = 4 | raw(lead_m) << 4 | raw(second_m) << 16 | raw(left_m) << 28 | raw(right_m) << 40 | vx_raw << 52
  return (0x5D9, value.to_bytes(8, "little"), src)


def good_gate(**kw):
  gate = {"chEnabled": True, "carLogMux4Fresh": True, "leadTargetDx": 40.0, "leadTargetVxRel": -5.0, "leadTargetVxRelValid": True,
              "lanesFresh": True, "virtualLaneViewRange": 60, "leftLaneExists": True, "rightLaneExists": True, "leftFork": 0, "rightFork": 0,
              "leftLaneTargetDx": 0.0, "rightLaneTargetDx": 0.0, "laneStatusFresh": False, "laneStatus": 0, "requestStatus": 0,
              "autoLaneStatusFresh": False, "autoLaneStatus": 0}
  return SimpleNamespace(**{**gate, **kw})


def car_state(**kw):
  cs = {"canValid": True, "vEgo": 25.0, "vCruise": 110.0, "leftBlinker": False, "rightBlinker": False, "leftBlindspot": False,
            "rightBlindspot": False, "steeringPressed": False, "gasPressed": False, "brakePressed": False}
  return SimpleNamespace(**{**cs, **kw})


def model_sm(lane_change="off", curvature=0.0):
  return {'modelV2': SimpleNamespace(meta=SimpleNamespace(laneChangeState=lane_change),
                                     action=SimpleNamespace(desiredCurvature=curvature))}


CC = SimpleNamespace(enabled=True, latActive=True)


class TestOvertakeStateMachine(TestCase):
  def setUp(self):
    self.ot = TeslaAutoOvertake()
    self.ot.set_enabled(True)

  def run_for(self, seconds, start=BASE, gate=None, cs=None, sm=None, available=lambda d, t: True, conflict=0, nav=False):
    """Evaluate every 50 ms; returns [(t, direction)] for nonzero results."""
    fired = []
    for t in range(start, start + int(seconds * 1e9) + 1, STEP):
      direction = self.ot.update(cs or car_state(), CC, gate or good_gate(), sm or model_sm(), t, available, conflict, nav)
      if direction:
        fired.append((t, direction))
    return fired

  def test_three_second_dwell_left_first_then_cooldown(self):
    self.assertEqual(self.run_for(2.95), [])
    self.assertEqual((self.ot.state, self.ot.direction), (S.EVALUATING, LEFT))
    fired = self.run_for(0.1, BASE + 3_000 * MS)
    self.assertEqual(fired, [(BASE + OVERTAKE_CONFIRM_NS, LEFT)])
    self.assertEqual((self.ot.state, self.ot.reason), (S.OVERTAKING_LEFT, R.READY))
    t = BASE + OVERTAKE_CONFIRM_NS
    self.assertEqual(self.run_for(4.9, t + STEP), [])
    self.assertEqual(self.ot.state, S.OVERTAKING_LEFT)  # shown for 5 s
    self.assertEqual(self.run_for(9.9, t + 5_000 * MS), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.COOLDOWN, R.COOLDOWN))
    # After 15 s the dwell starts again from zero.
    self.assertEqual(self.run_for(2.9, t + OVERTAKE_COOLDOWN_NS), [])
    self.assertEqual(self.run_for(0.2, t + OVERTAKE_COOLDOWN_NS + 2_950 * MS)[0],
                     (t + OVERTAKE_COOLDOWN_NS + OVERTAKE_CONFIRM_NS, LEFT))

  def test_right_fallback_and_dwell_restarts_on_flip_or_gap(self):
    self.assertEqual(self.run_for(3.1, gate=good_gate(leftLaneExists=False))[0][1], RIGHT)
    ot = self.ot = TeslaAutoOvertake()
    ot.set_enabled(True)
    self.assertEqual(self.run_for(2.0), [])
    # Left blind spot at 2 s: the candidate flips to right and needs its own 3 s.
    self.assertEqual(self.run_for(2.9, BASE + 2_050 * MS, cs=car_state(leftBlindspot=True)), [])
    self.assertEqual(self.run_for(0.2, BASE + 5_000 * MS, cs=car_state(leftBlindspot=True))[0], (BASE + 5_050 * MS, RIGHT))
    ot = self.ot = TeslaAutoOvertake()
    ot.set_enabled(True)
    self.assertEqual(self.run_for(2.0), [])
    self.assertEqual(self.run_for(3.1, BASE + 2_400 * MS)[0][0], BASE + 5_400 * MS)  # a 400 ms gap restarts the dwell

  def test_vetoes_and_reasons(self):
    cases = {
      "pulling away": ({"gate": good_gate(leadTargetVxRel=2.0)}, S.OFF, R.NO_SLOW_LEAD),
      "vxRel invalid": ({"gate": good_gate(leadTargetVxRelValid=False)}, S.OFF, R.NO_SLOW_LEAD),
      "lead far": ({"gate": good_gate(leadTargetDx=60.0)}, S.OFF, R.NO_SLOW_LEAD),
      "no lead": ({"gate": good_gate(leadTargetDx=0.0)}, S.OFF, R.NO_SLOW_LEAD),
      "lead near cruise": ({"cs": car_state(vCruise=100.0), "gate": good_gate(leadTargetVxRel=0.0)}, S.OFF, R.NO_SLOW_LEAD),
      "0x5D9 stale": ({"gate": good_gate(carLogMux4Fresh=False)}, S.OFF, R.NO_SLOW_LEAD),
      "slow ego": ({"cs": car_state(vEgo=15.0, vCruise=80.0)}, S.OFF, R.LOW_SPEED),
      "at set speed": ({"cs": car_state(vCruise=92.0)}, S.OFF, R.LOW_SPEED),
      "cruise unset": ({"cs": car_state(vCruise=255.0)}, S.OFF, R.LOW_SPEED),
      "curve": ({"sm": model_sm(curvature=-0.003)}, S.BLOCKED, R.HIGH_CURVATURE),
      "nav": ({"nav": True}, S.BLOCKED, R.NAV_CONFLICT),
      "0x24A": ({"conflict": RIGHT}, S.BLOCKED, R.NAV_CONFLICT),
      "0x239 stale": ({"gate": good_gate(lanesFresh=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "short view": ({"gate": good_gate(virtualLaneViewRange=20)}, S.BLOCKED, R.NO_PASSING_LANE),
      "no lanes": ({"gate": good_gate(leftLaneExists=False, rightLaneExists=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "fork": ({"gate": good_gate(leftFork=2, rightLaneExists=False)}, S.BLOCKED, R.NO_PASSING_LANE),
      "blind spots": ({"cs": car_state(leftBlindspot=True, rightBlindspot=True)}, S.BLOCKED, R.LANE_BLOCKED),
      "CH block": ({"available": lambda d, t: False}, S.BLOCKED, R.LANE_BLOCKED),
      "solid 0x247": ({"gate": good_gate(laneStatusFresh=True, laneStatus=16)}, S.BLOCKED, R.LANE_BLOCKED),
      "occupied": ({"gate": good_gate(leftLaneTargetDx=30.0, rightLaneExists=False)}, S.BLOCKED, R.TARGET_LANE_OCCUPIED),
      "steering": ({"cs": car_state(steeringPressed=True)}, S.OFF, R.NONE),
      "blinker": ({"cs": car_state(rightBlinker=True)}, S.OFF, R.NONE),
      "lane change": ({"sm": model_sm(lane_change="laneChangeStarting")}, S.OFF, R.NONE),
      "CH off": ({"gate": good_gate(chEnabled=False)}, S.OFF, R.DISABLED),
    }
    for name, (kwargs, state, reason) in cases.items():
      with self.subTest(name=name):
        self.ot = TeslaAutoOvertake()
        self.ot.set_enabled(True)
        self.assertEqual(self.run_for(4.0, **kwargs), [])
        self.assertEqual((self.ot.state, self.ot.reason), (state, reason))
    self.ot = TeslaAutoOvertake()  # TeslaAutoOvertake off
    self.assertEqual(self.run_for(4.0), [])
    self.assertEqual((self.ot.state, self.ot.reason), (S.OFF, R.DISABLED))

  def test_side_specific_vetoes_fall_back_right(self):
    for name, kwargs in {"0x399 left lane type": {"gate": good_gate(autoLaneStatusFresh=True, autoLaneStatus=26)},
                         "0x247 left line": {"gate": good_gate(laneStatusFresh=True, requestStatus=11)},
                         "left occupied": {"gate": good_gate(leftLaneTargetDx=50.0)},  # < 40 + 15
                         "left fork": {"gate": good_gate(leftFork=2)},
                         "left CH block": {"available": lambda d, t: d == RIGHT}}.items():
      with self.subTest(name=name):
        self.ot = TeslaAutoOvertake()
        self.ot.set_enabled(True)
        self.assertEqual(self.run_for(3.1, **kwargs)[0][1], RIGHT)
    self.ot = TeslaAutoOvertake()
    self.ot.set_enabled(True)
    self.assertEqual(self.run_for(3.1, gate=good_gate(leftLaneTargetDx=55.0))[0][1], LEFT)  # far enough ahead


class TestOvertakePulse(TestCase):
  """Real bus 1 CH frames -> TeslaCardAdapter -> TurnSignalArbiter -> 0x249."""

  def setUp(self):
    self.adapter = make_adapter()
    self.adapter.configure_ch(True, True, True)
    self.adapter.turn_signals.sm.update(model_sm())
    self.cs = car_state()
    self.counter = 0

  def tick(self, t, *extra, mux4=True):
    self.counter += 1
    self.adapter.turn_signals.sm.logMonoTime['modelDataV2SP'] = t  # modelDataV2SP stays fresh
    frames = [lanes_frame(), lane_frame(10), (0x249, stock(self.counter & 15), 1), (0x311, warning(), 0), *extra]
    if mux4:
      frames.append(mux4_frame(40.0, vx=-5.0))
    self.adapter.observe_can([(t, frames)])
    return [s.dat[2] & 15 for s in self.adapter.control_sends(self.cs, CC, t) if s.address == 0x249]

  def drive(self, seconds, start=BASE, **kw):
    return [(t, turns) for t in range(start, start + int(seconds * 1e9) + 1, STEP) if (turns := self.tick(t, **kw))]

  def test_left_pulse_after_dwell_is_bounded_and_published(self):
    sends = self.drive(3.6)
    self.assertEqual(sends[0], (BASE + OVERTAKE_CONFIRM_NS, [6]))
    self.assertTrue(all(t - sends[0][0] < PULSE_NS for t, _ in sends), sends)  # 350 ms pulse, one frame per stock counter
    self.assertTrue(all(turns == [6] for _, turns in sends))
    state = messaging.new_message('carStateSP').carStateSP
    self.adapter.publish_state(state, BASE + 3_600 * MS)
    gate = state.teslaLaneGate
    self.assertEqual((gate.autoOvertakeState, gate.autoOvertakeDirection, gate.autoOvertakeReason), (2, 1, 10))
    self.assertEqual(self.drive(10.0, BASE + 3_650 * MS), [])  # cooldown

  def test_preemption_and_aborts(self):
    # 0x24A intent for the other side forbids overtaking; the arbiter's CH path owns the stalk.
    adapter = self.adapter
    sends = [(t, turns) for t in range(BASE, BASE + 3_600 * MS, STEP) if (turns := self.tick(t, intent_frame("right")))]
    self.assertTrue(all(6 not in turns for _, turns in sends), sends)
    self.assertEqual((adapter.turn_signals.auto_overtake.state, adapter.turn_signals.auto_overtake.reason), (S.BLOCKED, R.NAV_CONFLICT))

    # Navigation lane-change request active: no overtake.
    self.setUp()
    model = self.adapter.turn_signals.sm['modelDataV2SP']
    model.navLaneChange, model.navigationActive, model.navigationModel = RIGHT, True, True
    self.adapter.turn_signals.sm.updated['modelDataV2SP'] = True
    self.assertFalse(self.adapter.turn_signals.nav_enabled)  # NavLaneChange off: no navigation tap, but still a request
    self.assertEqual(self.drive(3.6), [])
    self.assertEqual(self.adapter.turn_signals.auto_overtake.reason, R.NAV_CONFLICT)

    # Steering mid-pulse aborts it; 0x311 hazards abort it.
    for name, change in (("steering", lambda: setattr(self.cs, 'steeringPressed', True)),
                         ("opposite blinker", lambda: setattr(self.cs, 'rightBlinker', True))):
      with self.subTest(name=name):
        self.setUp()
        self.assertEqual(self.drive(3.0)[0][1], [6])
        change()
        self.assertEqual(self.drive(0.3, BASE + 3_050 * MS), [])
    self.setUp()
    self.assertEqual(self.drive(3.0)[0][1], [6])
    hazard = warning(bits=0b0101)
    self.adapter.observe_can([(BASE + 3_050 * MS, [(0x311, hazard, 0), (0x249, stock(14), 1)])])
    self.assertEqual(self.adapter.control_sends(self.cs, CC, BASE + 3_050 * MS), [])

  def test_stalk_gap_and_turn_signal_requirement(self):
    self.adapter.turn_signals.stalk.last_started_ns = BASE + 1_000 * MS  # e.g. a 0x24A pulse 1 s in
    sends = self.drive(7.5)
    self.assertEqual(sends[0][0], BASE + 4_000 * MS + OVERTAKE_CONFIRM_NS)  # the dwell counts only after the 3 s stalk gap
    adapter = make_adapter(turn_signal=False)
    adapter.configure_ch(True, False, True)
    self.assertFalse(adapter.turn_signals.auto_overtake.enabled)
    adapter.configure_ch(True, True, False)
    self.assertFalse(adapter.turn_signals.auto_overtake.enabled)

  def test_stale_targets_never_pulse(self):
    self.assertEqual(self.drive(4.0, mux4=False), [])
