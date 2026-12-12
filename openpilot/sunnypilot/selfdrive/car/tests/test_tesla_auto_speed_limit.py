"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import itertools
import unittest
from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.car.tesla_auto_speed_limit import (
  FEEDBACK_RETRY_COOLDOWN_NS, FEEDBACK_TIMEOUT_NS, KPH_TO_MS, MAX_FEEDBACK_RETRIES, MIN_TX_INTERVAL_NS, MPH_TO_MS,
  PLAN_FUTURE_SKEW_NS, PLAN_MAX_AGE_NS, SPEED_AUTO_RESUME_GESTURE_NS, SWITCH_STATUS_ADDR, TARGET_STABLE_NS,
  TEMPLATE_MAX_AGE_NS, VEHICLE_BUS, TeslaAutoSpeedLimit, create_speed_wheel_frame,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from opendbc.car.can_definitions import CanData

MS = 1_000_000
TEMPLATE = bytes([0x21, 0x84, 0x10, 0xC0, 0x05, 0x00, 0x42, 0x01])


class FakeParams:
  def __init__(self, metric=True, mode=Mode.off):
    self.values = {"IsMetric": metric, "SpeedLimitMode": int(mode)}

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def get(self, key, return_default=False):
    return self.values.get(key)


class FakeSM:
  def __init__(self):
    self.resolver = SimpleNamespace(speedLimitValid=True, speedLimitFinal=0.)
    self.assist = SimpleNamespace(enabled=False)
    self.logMonoTime = {'longitudinalPlanSP': 0}
    self.seen = {'longitudinalPlanSP': True}
    self.valid = {'longitudinalPlanSP': True}

  def __getitem__(self, key):
    assert key == 'longitudinalPlanSP'
    return SimpleNamespace(speedLimit=SimpleNamespace(resolver=self.resolver, assist=self.assist))


def tick_frame(tick, template=TEMPLATE):
  dat = bytearray(template)
  dat[3] = (dat[3] & 0xC0) | (tick & 0x3F)
  return bytes(dat)


def di_state(kph):
  dat = bytearray(8)
  dat[3] = 0x01 if kph else 0x00
  return bytes(dat)


class TestTeslaAutoSpeedLimit(unittest.TestCase):
  def setUp(self):
    self.params = FakeParams()
    self.ctrl = TeslaAutoSpeedLimit(self.params)
    self.sm = FakeSM()
    self.t = 10_000 * MS
    self.CS = SimpleNamespace(cruiseState=SimpleNamespace(enabled=True, speedCluster=0.), canValid=True, brakePressed=False,
                              invalidLkasSetting=False)
    self.CC = SimpleNamespace(enabled=True, longActive=True, cruiseControl=SimpleNamespace(cancel=False))
    self.set_display(80, 100)

  # helpers
  def set_display(self, current, target, unit=KPH_TO_MS):
    self.CS.cruiseState.speedCluster = current * unit
    self.sm.resolver.speedLimitFinal = target * unit

  def rx(self, frames, dt=10 * MS):
    self.t += dt
    self.ctrl.observe([(self.t, frames)])

  def step(self, dt=10 * MS, frames=None):
    """one card cycle: CAN with an idle template, a fresh plan, then update"""
    self.rx(frames if frames is not None else [(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)], dt)
    self.sm.logMonoTime['longitudinalPlanSP'] = self.t
    return self.ctrl.update(self.CS, self.CC, self.sm)

  def run_until_tx(self, max_s=3.):
    for _ in range(int(max_s * 100)):
      sends = self.step()
      if sends:
        return sends
    return []

  def apply_tick(self, sends, unit_display=1, unit=KPH_TO_MS):
    tick = 1 if (sends[0].dat[3] & 0x3F) == 1 else -1
    self.CS.cruiseState.speedCluster += tick * unit_display * unit

  # template and encoding
  def test_tick_encoding(self):
    self.assertEqual(create_speed_wheel_frame(TEMPLATE, 1), tick_frame(1))
    self.assertEqual(create_speed_wheel_frame(TEMPLATE, -1), tick_frame(0x3F))
    for bad in (tick_frame(1), bytes(8), TEMPLATE[:7]):
      with self.assertRaises(ValueError):
        create_speed_wheel_frame(bad, 1)
    with self.assertRaises(ValueError):
      create_speed_wheel_frame(TEMPLATE, 2)

  def test_template_capture_and_up_tick(self):
    sends = self.run_until_tx()
    self.assertEqual(len(sends), 1)
    self.assertEqual((sends[0].address, sends[0].src), (SWITCH_STATUS_ADDR, VEHICLE_BUS))
    self.assertEqual(sends[0].dat, tick_frame(1))
    self.assertIsInstance(sends[0].dat, bytes)

  def test_down_tick(self):
    self.set_display(100, 80)
    self.assertEqual(self.run_until_tx()[0].dat, tick_frame(0x3F))

  def test_tx_echo_and_other_buses_ignored(self):
    for src in (VEHICLE_BUS | 0x80, 0, 2):
      self.rx([(SWITCH_STATUS_ADDR, TEMPLATE, src)])
    self.assertIsNone(self.ctrl._template)
    # an echo of our own tick doesn't count as a driver adjustment
    self.rx([(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS | 0x80)])
    self.assertIsNone(self.ctrl._wheel_event)

  def test_mux_0_and_bad_length_ignored(self):
    self.rx([(SWITCH_STATUS_ADDR, bytes([TEMPLATE[0] & 0xFC, *TEMPLATE[1:]]), VEHICLE_BUS),
             (SWITCH_STATUS_ADDR, TEMPLATE[:7], VEHICLE_BUS)])
    self.assertIsNone(self.ctrl._template)

  def test_multi_frame_batch(self):
    other = bytes([0x25, *TEMPLATE[1:]])
    self.ctrl.observe([(self.t + 1 * MS, [(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS), (0x286, di_state(False), 0)]),
                       (self.t + 2 * MS, [(SWITCH_STATUS_ADDR, other, VEHICLE_BUS)])])
    self.assertEqual(self.ctrl._template, other)
    self.assertEqual(self.ctrl._template_nanos, self.t + 2 * MS)
    self.assertEqual(self.ctrl._last_can_mono_time, self.t + 2 * MS)
    self.assertEqual(self.ctrl.units, "MPH")

  # units
  def test_speed_units(self):
    self.assertEqual(self.ctrl.units, "KPH")  # IsMetric fallback
    self.assertEqual(TeslaAutoSpeedLimit(FakeParams(metric=False)).units, "MPH")
    self.rx([(0x286, di_state(False), 0)])
    self.assertEqual(self.ctrl.units, "MPH")
    self.rx([(0x286, di_state(True), 0)])
    self.assertEqual(self.ctrl.units, "KPH")
    self.rx([(0x286, di_state(False), 1), (0x286, di_state(False)[:7], 0)])  # wrong bus, wrong length
    self.assertEqual(self.ctrl.units, "KPH")

  def test_mph_targets(self):
    self.rx([(0x286, di_state(False), 0)])
    self.set_display(60, 65, unit=MPH_TO_MS)
    self.run_until_tx()
    self.assertEqual((self.ctrl.current_display, self.ctrl.target_display), (60, 65))

  def test_round_boundary(self):
    self.set_display(80, 29.9999 + 10)
    self.CS.cruiseState.speedCluster = 29.9999 / 3.6 + 50 / 3.6
    self.run_until_tx()
    self.assertEqual(self.ctrl.current_display, 80)
    self.assertEqual(self.ctrl.target_display, 40)

  def test_clamp(self):
    for units, current, target, expected in (("KPH", 50, 10, 30), ("KPH", 120, 200, 140), ("MPH", 30, 5, 18), ("MPH", 70, 120, 85)):
      with self.subTest(units=units, target=target):
        self.setUp()
        self.rx([(0x286, di_state(units == "KPH"), 0)])
        self.set_display(current, target, unit=KPH_TO_MS if units == "KPH" else MPH_TO_MS)
        self.run_until_tx()
        self.assertEqual(self.ctrl.target_display, expected)
    # at the bound already: nothing to do
    self.setUp()
    self.set_display(30, 10)
    self.assertEqual(self.run_until_tx(), [])

  # timing
  def test_stabilizing_window(self):
    first = self.step()
    self.assertEqual(first, [])
    start = self.t
    sends = self.run_until_tx()
    self.assertTrue(sends)
    self.assertGreaterEqual(self.t - start + 10 * MS, TARGET_STABLE_NS)
    self.assertLess(self.t - start, TARGET_STABLE_NS + 20 * MS)

  def test_tx_interval_and_feedback(self):
    self.run_until_tx()
    tx_t = self.t
    self.apply_tick([SimpleNamespace(dat=tick_frame(1))])
    sends = self.run_until_tx()
    self.assertTrue(sends)
    self.assertGreaterEqual(self.t - tx_t, MIN_TX_INTERVAL_NS)
    self.assertLess(self.t - tx_t, MIN_TX_INTERVAL_NS + 20 * MS)

  def test_converges(self):
    for _ in range(30):
      sends = self.run_until_tx()
      if not sends:
        break
      self.apply_tick(sends)
    self.assertEqual(self.ctrl.current_display, 100)
    self.assertFalse(self.ctrl.manual_override_active)

  def test_feedback_timeout_cooldown_and_max_retries(self):
    txs = []
    for _ in range(int(20. * 100)):
      if self.step():
        txs.append(self.t)
    # the first tick, then MAX_FEEDBACK_RETRIES retries, each after the timeout and cooldown
    self.assertEqual(len(txs), 1 + MAX_FEEDBACK_RETRIES)
    for a, b in itertools.pairwise(txs):
      self.assertGreaterEqual(b - a, FEEDBACK_TIMEOUT_NS + FEEDBACK_RETRY_COOLDOWN_NS)
    self.assertFalse(self.ctrl.manual_override_active)

  def test_new_target_resets_retries(self):
    for _ in range(int(20. * 100)):
      self.step()
    self.set_display(80, 110)
    self.assertTrue(self.run_until_tx())

  def test_stale_template(self):
    self.rx([(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)])
    template_t = self.t
    # no more 0x3C2, only other traffic: the first tick is due after the stabilizing window
    sends = []
    while self.t - template_t <= TEMPLATE_MAX_AGE_NS:
      sends += self.step(frames=[(0x257, bytes(8), 0)])
    self.assertEqual(len(sends), 1)
    self.CS.cruiseState.speedCluster += KPH_TO_MS  # feedback, the next tick is due but the template is stale
    for _ in range(300):
      self.assertEqual(self.step(frames=[(0x257, bytes(8), 0)]), [])

  def test_stale_template_blocks_first_tick(self):
    self.rx([(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)])
    self.t += TEMPLATE_MAX_AGE_NS
    for _ in range(100):
      self.assertEqual(self.step(frames=[]), [])

  def test_stale_plan(self):
    for _ in range(100):
      self.rx([(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)])
      self.sm.logMonoTime['longitudinalPlanSP'] = self.t - PLAN_MAX_AGE_NS - 1
      self.assertEqual(self.ctrl.update(self.CS, self.CC, self.sm), [])
    self.sm.logMonoTime['longitudinalPlanSP'] = self.t - PLAN_MAX_AGE_NS
    self.ctrl.update(self.CS, self.CC, self.sm)
    self.assertEqual(self.ctrl.target_display, 100)

  def test_invalid_limit(self):
    self.sm.resolver.speedLimitValid = False
    self.assertEqual(self.run_until_tx(), [])

  # driver override
  def test_manual_wheel_latches_override(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.assertTrue(self.ctrl.manual_override_active)
    self.assertEqual(self.run_until_tx(), [])

  def test_opposite_gesture_clears_override(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.assertTrue(self.ctrl.manual_override_active)
    sends = self.step(dt=SPEED_AUTO_RESUME_GESTURE_NS - 20 * MS, frames=[(SWITCH_STATUS_ADDR, tick_frame(0x3F), VEHICLE_BUS)])
    self.assertFalse(self.ctrl.manual_override_active)
    # trailing non-zero frames before the idle frame don't re-arm it
    for _ in range(3):
      sends += self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(0x3F), VEHICLE_BUS)])
    self.assertFalse(self.ctrl.manual_override_active)
    self.assertEqual(sends + self.run_until_tx(), [CanData(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])

  def test_slow_opposite_tick_is_manual(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.step(dt=SPEED_AUTO_RESUME_GESTURE_NS + 10 * MS, frames=[(SWITCH_STATUS_ADDR, tick_frame(0x3F), VEHICLE_BUS)])
    self.assertTrue(self.ctrl.manual_override_active)

  def test_gesture_observed_while_gated(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.CS.brakePressed = True
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(0x3F), VEHICLE_BUS)])
    self.assertFalse(self.ctrl.manual_override_active)

  def test_external_cluster_change_latches_override(self):
    self.set_display(100, 100)
    for _ in range(int(2. * 100)):
      self.assertEqual(self.step(), [])  # on target, past the stabilizing and resume guard windows
    self.CS.cruiseState.speedCluster += 5 * KPH_TO_MS  # e.g. the driver used the screen
    self.step()
    self.assertTrue(self.ctrl.manual_override_active)
    self.assertEqual(self.run_until_tx(), [])

  def test_resume_guard_ignores_cluster_change(self):
    self.set_display(100, 100)
    self.step()
    self.CS.cruiseState.speedCluster += 5 * KPH_TO_MS  # within the guard after engaging
    self.step()
    self.assertFalse(self.ctrl.manual_override_active)

  def test_sp_reengage_clears_override(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.assertTrue(self.ctrl.manual_override_active)
    self.CC.enabled = self.CC.longActive = False
    self.step()
    self.assertTrue(self.ctrl.manual_override_active)
    self.CC.enabled = self.CC.longActive = True
    self.step()
    self.assertFalse(self.ctrl.manual_override_active)
    self.assertTrue(self.run_until_tx())

  def test_long_active_rising_edge_clears_override(self):
    self.step()
    self.step(frames=[(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)])
    self.CC.longActive = False
    self.step()
    self.CC.longActive = True
    self.step()
    self.assertFalse(self.ctrl.manual_override_active)

  # gates
  def test_inert_gates(self):
    gates = {
      "brakePressed": lambda: setattr(self.CS, "brakePressed", True),
      "cancel": lambda: setattr(self.CC.cruiseControl, "cancel", True),
      "not longActive": lambda: setattr(self.CC, "longActive", False),
      "not enabled": lambda: setattr(self.CC, "enabled", False),
      "not cruise enabled": lambda: setattr(self.CS.cruiseState, "enabled", False),
      "not canValid": lambda: setattr(self.CS, "canValid", False),
      "invalidLkasSetting": lambda: setattr(self.CS, "invalidLkasSetting", True),
    }
    for name, gate in gates.items():
      with self.subTest(name):
        self.setUp()
        gate()
        self.assertEqual(self.run_until_tx(), [])

  def test_gate_resets_pending(self):
    self.run_until_tx()
    self.assertTrue(self.ctrl.pending_direction)
    self.CS.brakePressed = True
    self.step()
    self.assertFalse(self.ctrl.pending_direction)

  def test_inert_with_speed_limit_assist(self):
    self.params.values["SpeedLimitMode"] = int(Mode.assist)
    self.ctrl = TeslaAutoSpeedLimit(self.params)
    self.assertEqual(self.run_until_tx(), [])

  def test_speed_limit_mode_handoff_and_assist_enabled(self):
    self.step()
    self.params.values["SpeedLimitMode"] = int(Mode.assist)
    # params_thread handoff takes effect immediately
    self.ctrl.update_params()
    self.assertTrue(self.ctrl._assist_mode)
    self.assertEqual(self.run_until_tx(), [])
    # any other mode, including warning, leaves it active
    self.params.values["SpeedLimitMode"] = int(Mode.warning)
    self.ctrl.update_params()
    self.assertTrue(self.run_until_tx())
    # active SLA in longitudinalPlanSP also yields immediately before params poll
    self.sm.assist.enabled = True
    self.assertEqual(self.run_until_tx(), [])

  def test_incompatible_pending_feedback_latches_override(self):
    # Pending up-tick from 80 -> driver drops speed on screen to 75 -> must latch manual override, not ack
    self.assertTrue(self.run_until_tx())
    self.assertEqual(self.ctrl.pending_direction, 1)
    self.CS.cruiseState.speedCluster = 75 * KPH_TO_MS
    self.assertEqual(self.step(), [])
    self.assertTrue(self.ctrl.manual_override_active)
    self.assertEqual(self.run_until_tx(), [])

    # Large same-direction jump (> 2 units) also latches override
    self.setUp()
    self.assertTrue(self.run_until_tx())
    self.CS.cruiseState.speedCluster = 85 * KPH_TO_MS
    self.assertEqual(self.step(), [])
    self.assertTrue(self.ctrl.manual_override_active)

  def test_plan_validation_rejects_future_invalid_nonfinite_and_empty_can(self):
    self.step()
    # Far-future plan timestamp rejected
    self.rx([(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)])
    self.sm.logMonoTime['longitudinalPlanSP'] = self.t + PLAN_FUTURE_SKEW_NS + 1
    self.assertIsNone(self.ctrl._plan_target(self.sm, self.t))

    # Small normal scheduling skew accepted
    self.sm.logMonoTime['longitudinalPlanSP'] = self.t + PLAN_FUTURE_SKEW_NS
    self.assertIsNotNone(self.ctrl._plan_target(self.sm, self.t))

    # Invalid / unseen / zero timestamp rejected
    self.sm.valid['longitudinalPlanSP'] = False
    self.assertIsNone(self.ctrl._plan_target(self.sm, self.t))
    self.sm.valid['longitudinalPlanSP'] = True
    self.sm.seen['longitudinalPlanSP'] = False
    self.assertIsNone(self.ctrl._plan_target(self.sm, self.t))
    self.sm.seen['longitudinalPlanSP'] = True
    self.sm.logMonoTime['longitudinalPlanSP'] = 0
    self.assertIsNone(self.ctrl._plan_target(self.sm, self.t))

    # Non-finite target or cluster speed does not crash card
    for bad in (float('inf'), float('nan'), float('-inf')):
      self.sm.resolver.speedLimitFinal = bad
      self.assertEqual(self.step(), [])
    self.set_display(80, 100)
    for bad in (float('inf'), float('nan')):
      self.CS.cruiseState.speedCluster = bad
      self.assertEqual(self.step(), [])

    # Empty CAN batch must not emit TX on frozen clock
    self.setUp()
    for _ in range(60):
      self.step()
    self.ctrl.observe([])
    self.assertEqual(self.ctrl.update(self.CS, self.CC, self.sm), [])

  def test_batch_gesture_order_preserves_final_manual_action(self):
    self.step()
    # Manual up -> opposite down (resume) -> idle -> manual up all in one batch: final manual action must win
    self.ctrl.observe([
      (self.t + 10 * MS, [(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)]),
      (self.t + 20 * MS, [(SWITCH_STATUS_ADDR, tick_frame(0x3F), VEHICLE_BUS)]),
      (self.t + 30 * MS, [(SWITCH_STATUS_ADDR, TEMPLATE, VEHICLE_BUS)]),
      (self.t + 40 * MS, [(SWITCH_STATUS_ADDR, tick_frame(1), VEHICLE_BUS)]),
    ])
    self.t += 40 * MS
    self.sm.logMonoTime['longitudinalPlanSP'] = self.t
    self.assertEqual(self.ctrl.update(self.CS, self.CC, self.sm), [])
    self.assertTrue(self.ctrl.manual_override_active)


if __name__ == "__main__":
  unittest.main()
