import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch

from opendbc.can import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.tesla import carstate
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.values import CANBUS, CAR
from openpilot.cereal import log, messaging
from openpilot.selfdrive.controls.lib import tesla_tlssc
from openpilot.selfdrive.controls.lib.tesla_drive_assist import SideAvoidanceOffsetController
from openpilot.selfdrive.controls.lib.tesla_tlssc import ACCEL_MAX, TeslaTlsscController
from openpilot.sunnypilot.selfdrive.controls.controls_lateral_zp import ControlsLateralZP


class TestTrafficLightCAN(unittest.TestCase):
  def test_stop_line_units_and_source_timestamp(self):
    fingerprint = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.TESLA_MODEL_Y, fingerprint, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.TESLA_MODEL_Y, fingerprint, [], False, False, False)
    interface = CarInterface(cp, cp_sp)
    interface.CS.coexist = False
    packer = CANPacker("tesla_model3_party")
    frame = packer.make_can_msg("DAS_road", CANBUS.autopilot_party, {"DAS_stopLineDist": 30.5})
    self.assertEqual(frame[1][2], 61)
    saturated = packer.make_can_msg("DAS_road", CANBUS.autopilot_party, {"DAS_stopLineDist": 127.5})
    self.assertEqual(saturated[1][2], 0xFF)

    with (patch.object(carstate, "open", mock_open(), create=True),
          patch.object(carstate.os, "replace"),
          patch.object(carstate.json, "dump", wraps=json.dump) as dump,
          patch.object(carstate, "time", SimpleNamespace(monotonic=Mock(side_effect=(100.10, 100.60, 101.10))))):
      interface.update([(100_000_000_000, [frame])])
      interface.update([(100_550_000_000, [])])
      interface.update([(101_000_000_000, [saturated])])

    payloads = [call.args[0] for call in dump.call_args_list]
    # Unchanged middle cycle (no new 0x25D frame) is deduplicated instead of rewriting shm
    self.assertEqual([data["dist"] for data in payloads], [61.0, 255.0])
    self.assertEqual([data["ts"] for data in payloads], [100.0, 101.0])

  def test_fused_limit_sentinel_and_stale_status_without_p4(self):
    fp = gen_empty_fingerprint()
    cp = CarInterface.get_params(CAR.TESLA_MODEL_Y, fp, [], False, False, False)
    cp_sp = CarInterface.get_params_sp(cp, CAR.TESLA_MODEL_Y, fp, [], False, False, False)
    ci = CarInterface(cp, cp_sp)
    self.assertFalse(hasattr(ci.CS, "map_limit"))
    ci.CS.map_limit = Mock(get=Mock(return_value=30.))
    packer = CANPacker("tesla_model3_party")
    with patch.object(carstate, "open", mock_open(), create=True), patch.object(carstate.os, "replace"):
      ci.update([(99_000_000_000, [])])  # Register lazily loaded DI_state and DAS_status.
      for i, (limit, expected) in enumerate(((50, 50.), (155, 0.), (60, 60.), (None, 0.))):
        frames = [packer.make_can_msg("DI_state", CANBUS.party, {"DI_speedUnits": 1})]
        if limit is not None:
          frames.append(packer.make_can_msg("DAS_status", CANBUS.autopilot_party, {"DAS_fusedSpeedLimit": limit}))
        _, sp = ci.update([((100+i)*1_000_000_000, frames)])
        self.assertAlmostEqual(sp.speedLimit*3.6, expected, places=3)

    ci.CS.map_limit.get.assert_not_called()

  def make_planner(self):
    controller = TeslaTlsscController(dt=0.05)
    controller._refresh_enabled = lambda: True
    controller._publish_ui_state = Mock()
    controller.p4_lead = SimpleNamespace(get=lambda now_ns=None: None)  # never the live /dev/shm 0x5D9 relay
    sm = {
      "carState": SimpleNamespace(gasPressed=False, brakePressed=False),
      "selfdriveState": SimpleNamespace(enabled=True),
      "controlsState": SimpleNamespace(forceDecel=False),
    }
    data = {"ts": 100.0, "sm": 4, "ctype": 3, "dist": 3.0, "light": 1, "vL": 1}
    return controller, sm, data

  def test_cached_red_cannot_arm_and_expiry_cannot_release_a_confirmed_stop(self):
    controller, sm, data = self.make_planner()
    for tick in range(1, 22):
      now = 100.0 + tick * 0.05
      self.assertEqual(controller.update(sm, 0., 0., False, now=now, tlssc_data=data), (ACCEL_MAX, False))
    controller, sm, data = self.make_planner()
    self.latch_red(controller, sm, data, 0.)
    self.assertTrue(controller.update(sm, 0., 0., False, now=101.35, tlssc_data=data)[1])
    self.assertTrue(controller.red_latched)

  def test_rejects_saturated_distance_and_invalid_source_time(self):
    for update in ({"dist": 255.0}, {"ts": 0.0}, {"ts": 105.0}):
      with self.subTest(update=update):
        controller, sm, data = self.make_planner()
        data.update(update)
        for tick in range(1, 7):
          accel, stop = controller.update(sm, 12.0, 0.0, False, now=100.0 + tick * 0.05, tlssc_data=data)
          self.assertEqual((accel, stop), (ACCEL_MAX, False))
        self.assertFalse(controller.red_active)

  def test_can_age_uses_boot_time_and_tolerates_a_near_future_frame(self):
    controller, sm, data = self.make_planner()
    with (patch.object(tesla_tlssc.time, "monotonic", return_value=40.0),
          patch.object(tesla_tlssc, "tlssc_can_time", return_value=100.0)):
      for stamp in (99.75, 100.049):
        controller.update(sm, 0.0, 0.0, False, tlssc_data={**data, "ts": stamp})
      self.assertTrue(controller.red_latched)
      self.assertEqual(controller.now, 40.0)
      result = controller.update(sm, 0.0, 0.0, False, tlssc_data={**data, "ts": 100.051})
      self.assertTrue(result[1] and controller.red_latched)
      self.assertEqual(controller.last_frame_ts, 100.049)

  def test_expired_signal_cancels_green_launch(self):
    controller, sm, data = self.make_planner()
    self.latch_red(controller, sm, data, 0.)
    for t in (100.25, 100.50):
      controller.update(sm, 0., 0., False, now=t, tlssc_data={**data, "ts": t, "light": 2})
    self.assertTrue(controller.launch_assist(0., .1, allowed=True)[0])
    controller.update(sm, 0., 0., False, now=101.65, tlssc_data={**data, "ts": 100.5, "light": 2})
    self.assertFalse(controller.launch_assist(0., .1, allowed=True)[0])

  def test_cached_green_never_releases_stopped_car(self):
    c, sm, red = self.make_planner()
    self.latch_red(c, sm, red, 0.)
    for i in range(20):
      _, stop = c.update(sm, 0., 0., False, now=100.25+i*.05, tlssc_data={**red, "ts": 100.25, "light": 2})
      self.assertTrue(stop)
      self.assertFalse(c.launch_assist(0., .1, allowed=True)[0])

  def test_launch_cancels_on_dark_or_denied_and_cannot_resume(self):
    for dark in (False, True):
      c, sm, red = self.make_planner()
      self.latch_red(c, sm, red, 0.)
      for t in (100.25, 100.5):
        c.update(sm, 0., 0., False, now=t, tlssc_data={**red, "ts": t, "light": 2})
      self.assertTrue(c.launch_assist(0., .1, allowed=True)[0])
      if dark:
        c.update(sm, 0., 0., False, now=100.6, tlssc_data={**red, "ts": 100.6, "light": 0})
      self.assertFalse(c.launch_assist(0., .1, allowed=dark)[0])
      self.assertFalse(c.launch_assist(0., .1, allowed=True)[0])

  def latch_red(self, controller, sm, data, v_ego):
    for tick in range(5):
      now = 100.0 + tick * 0.05
      controller.update(sm, v_ego, 0.0, False, now=now, tlssc_data={**data, "ts": now})
    self.assertTrue(controller.red_latched)

  def test_first_moving_green_keeps_brake_until_confirmation(self):
    controller, sm, red = self.make_planner()
    self.latch_red(controller, sm, red, 2.0)
    green = {**red, "ts": 100.25, "light": 2}
    self.assertLess(controller.update(sm, 2.0, 0.0, False, now=100.25, tlssc_data=green)[0], 0.)
    self.assertTrue(controller.red_latched and controller.green_pending)
    self.assertFalse(controller.launch_assist(2.0, 0.08)[0])
    self.assertLess(controller.update(sm, 2.0, 0.0, False, now=100.30, tlssc_data=green)[0], 0.)
    self.assertTrue(controller.red_latched)
    controller.update(sm, 2., 0., False, now=100.35, tlssc_data={**green, "ts": 100.35})
    self.assertFalse(controller.red_latched)

  def test_reappearing_red_restores_braking_and_stopped_green_still_debounces(self):
    controller, sm, red = self.make_planner()
    self.latch_red(controller, sm, red, 2.0)
    green = {**red, "ts": 100.25, "light": 2}
    controller.update(sm, 2.0, 0.0, False, now=100.25, tlssc_data=green)
    accel, stop = controller.update(sm, 0.0, 0.0, False, now=100.30, tlssc_data={**red, "ts": 100.30})
    self.assertLess(accel, 0.0)
    self.assertTrue(stop)
    green["ts"] = 100.35
    for tick in range(4):
      accel, stop = controller.update(sm, 0.0, 0.0, False, now=100.35 + tick * 0.05, tlssc_data=green)
      self.assertLess(accel, 0.0)
      self.assertTrue(stop)
    self.assertTrue(controller.update(sm, 0., 0., False, now=100.60, tlssc_data={**green, "ts": 100.60})[1])
    self.assertTrue(controller.signal_ambiguous)
    self.assertEqual(controller.update(sm, 0., 0., False, now=101.2, tlssc_data={**green, "ts": 101.2}), (ACCEL_MAX, False))
    self.assertFalse(controller.launch_active)

  def test_green_with_distance_jump_keeps_stop(self):
    c, sm, red = self.make_planner()
    self.latch_red(c, sm, red, 0.)
    for t in (100.25, 100.55):
      c.update(sm, 0., 0., False, now=t, tlssc_data={**red, "ts": t, "dist": 9., "light": 2})
    self.assertTrue(c.signal_ambiguous and c.red_latched)
    self.assertFalse(c.launch_active)

  def test_continuing_without_green_does_not_release_stopped_car(self):
    controller, sm, red = self.make_planner()
    self.latch_red(controller, sm, red, 0.0)
    sm["radarState"] = SimpleNamespace(leadOne=SimpleNamespace(present=True, vLead=5.0, aLeadK=1.0, dRel=18.0))
    dark = {**red, "ts": 100.25, "ctype": 2, "vL": 0, "light": 0}
    self.assertTrue(controller.update(sm, 0.0, 0.0, False, now=100.25, tlssc_data=dark)[1])
    continuing = {**dark, "ts": 100.30, "sm": 6}
    self.assertTrue(controller.update(sm, 0.0, 0.0, False, now=100.30, tlssc_data={**continuing, "light": 1})[1])
    self.assertTrue(controller.update(sm, 0., 0., False, now=100.35, tlssc_data=continuing)[1])
    self.assertTrue(controller.red_latched)
    self.assertFalse(controller.launch_assist(0., .1, allowed=True)[0])

  def test_rolling_green_coasts_only_with_prior_red_and_no_stop_conflict(self):
    speed = 15.0 / 3.6
    for prior_red, allow_rolling, model_accel, expected in (
      (True, True, -0.4, True),
      (True, False, -0.4, False),
      (True, True, -0.6, False),
      (False, True, -0.4, False),
    ):
      with self.subTest(prior_red=prior_red, allow_rolling=allow_rolling, model_accel=model_accel):
        controller, sm, red = self.make_planner()
        if prior_red:
          self.latch_red(controller, sm, red, speed)
        green = {**red, "ts": 100.25, "light": 2}
        controller.update(sm, speed, 0.0, False, now=100.25, tlssc_data=green)
        controller.update(sm, speed, 0.0, False, now=100.35, tlssc_data={**green, "ts": 100.35})
        self.assertEqual(controller.launch_assist(speed, model_accel, allowed=True, allow_rolling=allow_rolling), (expected, 0.0))
        if expected:
          self.assertFalse(controller.launch_assist(18.0 / 3.6, model_accel, allowed=True, allow_rolling=True)[0])

  def test_rolling_green_ends_on_signal_loss_or_after_one_second(self):
    speed = 15.0 / 3.6
    for signal_lost in (True, False):
      with self.subTest(signal_lost=signal_lost):
        controller, sm, red = self.make_planner()
        self.latch_red(controller, sm, red, speed)
        green = {**red, "ts": 100.25, "light": 2}
        controller.update(sm, speed, 0.0, False, now=100.25, tlssc_data=green)
        controller.update(sm, speed, 0.0, False, now=100.35, tlssc_data={**green, "ts": 100.35})
        self.assertTrue(controller.launch_assist(speed, -0.4, allowed=True, allow_rolling=True)[0])
        now = 100.40 if signal_lost else 101.4
        sample = {**green, "ts": now, "light": 0 if signal_lost else 2}
        controller.update(sm, speed, 0.0, False, now=now, tlssc_data=sample)
        self.assertFalse(controller.launch_assist(speed, -0.4, allowed=True, allow_rolling=True)[0])

  def test_pedal_override_in_dark_stop_never_arms_launch(self):
    for source_age in (0.0, 1.2):
      with self.subTest(source_age=source_age):
        controller, sm, red = self.make_planner()
        self.latch_red(controller, sm, red, 0.0)
        now = 101.25
        dark = {**red, "ts": now - source_age, "ctype": 2, "light": 0, "vL": 0}
        sm["carState"].gasPressed = True
        self.assertEqual(controller.update(sm, 0.0, 0.0, False, now=now, tlssc_data=dark), (ACCEL_MAX, False))
        self.assertFalse(controller.launch_assist(0., .08, allowed=True)[0])

  def test_continuing_yellow_arms_fast_and_escalates_urgent_braking(self):
    controller, sm, data = self.make_planner()
    controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[0]  # 柔和: a_min = -1.75
    v = 50.0 / 3.6
    dist = 47.0
    min_accel = 0.0
    # Replay seg 16: GREEN -> YELLOW while Tesla keeps sm=6 (SM_CONTINUING)
    for tick in range(1, 140):
      now = 100.0 + tick * 0.05
      yellow = {**data, "ts": now, "sm": 6, "ctype": 3, "light": 3, "vL": 1, "dist": max(dist, 0.0)}
      accel, stop = controller.update(sm, v, 0.0, False, now=now, tlssc_data=yellow)
      if tick == 2:
        self.assertTrue(controller.red_active)
        self.assertLess(accel, 0.0)
      if accel < ACCEL_MAX:
        min_accel = min(min_accel, accel)
        v = max(0.0, v + accel * 0.05)
      dist = max(0.0, dist - v * 0.05)
      if stop and v == 0.0:
        break
    self.assertEqual(v, 0.0)
    self.assertGreaterEqual(dist, 1.0)
    self.assertLess(min_accel, controller.brake_profile["a_min"])
    self.assertGreaterEqual(min_accel, tesla_tlssc.A_TLSSC_URGENT_MIN - 1e-6)

  def test_too_close_yellow_proceeds_and_early_red_stays_gentle(self):
    controller, sm, data = self.make_planner()
    controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[0]
    v = 50.0 / 3.6
    # Yellow at 25 m @ 50 kph (< 34.65 m) should not slam brakes
    for tick in range(1, 6):
      now = 100.0 + tick * 0.05
      yellow = {**data, "ts": now, "sm": 6, "ctype": 3, "light": 3, "vL": 1, "dist": 25.0}
      self.assertEqual(controller.update(sm, v, 0.0, False, now=now, tlssc_data=yellow), (ACCEL_MAX, False))
    self.assertFalse(controller.red_active)

    # Normal early red at 110 m @ 50 kph stays within gentle -1.75 m/s^2 cap
    controller2, sm2, data2 = self.make_planner()
    controller2.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[0]
    v2, dist2, min_accel2 = v, 110.0, 0.0
    for tick in range(1, 300):
      now = 100.0 + tick * 0.05
      red = {**data2, "ts": now, "sm": 4, "ctype": 3, "light": 1, "vL": 1, "dist": max(dist2, 0.0)}
      accel, stop = controller2.update(sm2, v2, 0.0, False, now=now, tlssc_data=red)
      if accel < ACCEL_MAX:
        min_accel2 = min(min_accel2, accel)
        v2 = max(0.0, v2 + accel * 0.05)
      dist2 = max(0.0, dist2 - v2 * 0.05)
      if stop and v2 == 0.0:
        break
    self.assertEqual(v2, 0.0)
    self.assertGreaterEqual(min_accel2, controller2.brake_profile["a_min"] - 1e-6)

  def drive_to_stop(self, controller, sm, data, v, dist, frames, light_at=lambda tick, dist: 1, dist_at=None, period=1):
    """Closed-loop approach: TLSSC alone brakes; returns (min accel, final speed, final distance, accels)."""
    accels = []
    for tick in range(1, frames):
      now = 100.0 + tick * 0.05
      reported = dist if dist_at is None else dist_at(tick, dist)
      light = light_at(tick, dist)
      if (tick - 1) % period == 0:
        sample = {**data, "ts": now, "sm": 2, "ctype": 3, "light": light, "vL": 1 if light else 0, "dist": float(round(reported))}
      accel, stop = controller.update(sm, v, 0.0, False, now=now, tlssc_data=sample)
      if accel < ACCEL_MAX:
        v = max(0.0, v + accel * 0.05)
      accels.append(accel)
      dist -= v * 0.05
      if stop and v == 0.0:
        break
    return min(accels), v, dist, accels

  def test_crawl_inside_buffer_finishes_softly_before_the_line(self):
    # Route 000000d1 t=63.5: 8 km/h with 3 m to the line used to demand -2.8 m/s^2 for the last second
    controller, sm, data = self.make_planner()
    controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[2]
    min_accel, v, dist, accels = self.drive_to_stop(controller, sm, data, 8.0 / 3.6, 3.4, 80)
    self.assertEqual(v, 0.0)
    self.assertGreater(min(a for a in accels if a > -1.5 or a == tesla_tlssc.A_TLSSC_HOLD), -1.51)
    self.assertGreater(dist, 0.0)  # still stops before the line

  def test_red_dropout_keeps_braking_for_the_same_intersection(self):
    # Route 000000d1 t=341: red armed, colour drops to NONE at 35/24 m, red back at 16 m
    controller, sm, data = self.make_planner()
    controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[2]
    dark = lambda tick, dist: 0 if 15.0 < dist < 40.0 else 1
    min_accel, v, dist, _ = self.drive_to_stop(controller, sm, data, 48.0 / 3.6, 90.0, 400, light_at=dark)
    self.assertEqual(v, 0.0)
    self.assertGreater(dist, 0.0)
    self.assertGreaterEqual(min_accel, controller.brake_profile["a_min"] - 1e-6)  # no urgent escalation

  def test_long_dark_releases(self):
    controller, sm, data = self.make_planner()
    v = 12.0
    for tick in range(1, 8):
      now = 100.0 + tick * 0.05
      controller.update(sm, v, 0.0, False, now=now, tlssc_data={**data, "ts": now, "sm": 2, "dist": 60.0})
    self.assertTrue(controller.red_active)
    released_at = None
    for tick in range(8, 120):
      now = 100.0 + tick * 0.05
      dark = {**data, "ts": now, "sm": 2, "light": 0, "vL": 0, "dist": 60.0}
      if controller.update(sm, v, 0.0, False, now=now, tlssc_data=dark) == (ACCEL_MAX, False):
        released_at = tick
        break
    self.assertIsNotNone(released_at)
    self.assertGreater((released_at - 8) * 0.05, tesla_tlssc.DARK_HOLD_S - 0.1)

  def test_red_at_the_line_while_crossing_is_ignored_until_next_intersection(self):
    # Route 000000d1 t=168.3: 44 km/h, dist 0, a left-turn red arrow -> braked to -2.2 m/s^2 in the junction
    controller, sm, data = self.make_planner()
    v = 44.0 / 3.6
    for tick, dist in enumerate([1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], start=1):
      now = 100.0 + tick * 0.05
      red = {**data, "ts": now, "sm": 6, "dist": dist}
      self.assertEqual(controller.update(sm, v, 0.0, False, now=now, tlssc_data=red), (ACCEL_MAX, False))
    self.assertFalse(controller.red_active or controller.red_latched)
    # A new intersection far ahead re-arms normally
    for tick in range(10, 20):
      now = 100.0 + tick * 0.05
      controller.update(sm, v, 0.0, False, now=now, tlssc_data={**data, "ts": now, "sm": 2, "dist": 80.0})
    self.assertTrue(controller.red_active)

  def test_spurious_zero_distance_does_not_mask_corrected_near_red(self):
    for state in (2, 6):
      controller, sm, data = self.make_planner()
      for tick in range(22):
        now = 100.0 + tick * .05
        dist = 0.0 if tick == 0 else 20.0 - tick * .4
        a, _ = controller.update(sm, 8., 0., False, now=now, tlssc_data={**data, "ts": now, "sm": state, "dist": dist})
      self.assertTrue(controller.red_active and controller.red_latched)
      self.assertLess(a, 0)

  def test_first_red_budget_against_final_stop_position(self):
    from openpilot.selfdrive.controls.lib.tesla_signal import stop_envelope
    for kmh, start, risk in ((40, 23, True), (50, 35, True), (30, 45, False), (40, 60, False), (50, 80, False)):
      for period in (1, 2, 10):  # 20, 10 and 2 Hz CAN input against the 20 Hz planner
        with self.subTest(kmh=kmh, start=start, period=period):
          controller, sm, data = self.make_planner()
          controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[2]
          estimate = stop_envelope(kmh/3.6, start, 0., controller.brake_profile)
          self.assertEqual(estimate["risk"] == "line", risk)
          _, v, margin, _ = self.drive_to_stop(controller, sm, data, kmh/3.6, start, 400, dist_at=lambda i, d: max(0., d), period=period)
          self.assertEqual(v, 0.)
          if margin <= 0:
            self.assertEqual(estimate["risk"], "line")
          if not risk:
            self.assertGreater(margin, 0.)

  def test_delay_and_terminal_ramp(self):
    from openpilot.tools.tesla_stop_replay import approach
    for kmh, distance in ((40, 23), (50, 35), (30, 45), (40, 60), (50, 80)):
      for period in (2, 10):
        for lag in (0, 3, 6, 10):
          results = []
          for soften in (False, True):
            c, sm, _ = self.make_planner()
            c.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[2]
            results.append(approach(c, sm, kmh/3.6, distance, delay_ticks=lag, period=period, soften=soften))
          (base, peak), (candidate, modified_peak) = results
          if distance in (23, 35):
            self.assertLess(base, 0.)
            self.assertAlmostEqual(candidate, base)
          else:
            self.assertGreater(min(base, candidate), 0.)
            self.assertLessEqual(modified_peak, peak + 1e-6)

  def test_single_frame_distance_jump_does_not_ease_braking(self):
    controller, sm, data = self.make_planner()
    controller.brake_profile = tesla_tlssc.TLSSC_BRAKE_PROFILES[2]
    jump = lambda tick, dist: 118.0 if tick in (40, 41) else dist
    _, _, _, accels = self.drive_to_stop(controller, sm, data, 48.0 / 3.6, 80.0, 60, dist_at=jump)
    braking = [a for a in accels[30:45] if a < ACCEL_MAX]
    self.assertTrue(braking)
    self.assertLessEqual(max(braking), min(braking) + 0.3)


class TestForwardAvoidanceRadar(unittest.TestCase):
  def test_missing_invalid_timed_out_and_slow_radar_use_vision_fallback(self):
    ctrl = ControlsLateralZP.__new__(ControlsLateralZP)
    ctrl._inactive_frames = 0
    ctrl.lane_change_smoothing = SimpleNamespace(update=lambda *_args: 1.0)
    ctrl.side_avoid = SideAvoidanceOffsetController()
    ctrl.side_avoid._enabled = True
    ctrl.side_avoid._refresh_config = lambda: None

    sm = messaging.SubMaster.__new__(messaging.SubMaster)
    sm.ignore_alive = sm.ignore_valid = sm.ignore_average_freq = ()
    sm.valid = {"lateralManeuverPlan": False, "radarState": True}
    sm.alive = {"radarState": True}
    sm.freq_ok = {"radarState": True}
    for field in (sm.valid, sm.alive, sm.freq_ok):
      field.update(modelV2=True, carState=True)
    model = SimpleNamespace(
      meta=SimpleNamespace(laneChangeState=log.LaneChangeState.off),
      laneLines=[SimpleNamespace(y=[-2.3]), SimpleNamespace(y=[-1.9]),
                 SimpleNamespace(y=[1.9]), SimpleNamespace(y=[2.3])],
      laneLineProbs=[1.0] * 4,
      leadsV3=[],
    )
    radar = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=20.0, yRel=-1.0, vRel=-4.0))
    sm.data = {
      "carState": SimpleNamespace(canValid=True, vEgo=10.0, leftBlinker=False, rightBlinker=False,
                                  leftBlindspot=False, rightBlindspot=False, steeringPressed=False),
      "modelV2": model,
      "radarState": radar,
    }

    ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
    # radar yRel=-1.0 (RIGHT) -> escape LEFT -> negative desired_curvature (positive steering angle)
    self.assertLess(ctrl.side_avoid._bias, 0.0)
    for field in (sm.valid, sm.alive, sm.freq_ok):
      field["radarState"] = False
      ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
      self.assertEqual(ctrl.side_avoid._bias, 0.0)
      field["radarState"] = True
    for field in (sm.valid, sm.alive, sm.freq_ok):
      ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
      self.assertLess(ctrl.side_avoid._bias, 0.)
      field["modelV2"] = False
      ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
      self.assertEqual(ctrl.side_avoid._bias, 0.)
      field["modelV2"] = True
    radar.radarErrors = SimpleNamespace(canError=True)
    ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
    self.assertEqual(ctrl.side_avoid._bias, 0.)
    del sm.data["radarState"]
    ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
    self.assertEqual(ctrl.side_avoid._bias, 0.0)

    sm.data["radarState"] = radar
    sm.alive["radarState"] = False
    model.leadsV3 = [SimpleNamespace(prob=0.9, x=[20.0], y=[-1.0], v=[6.0])]
    ctrl.lane_change_curvature(sm, True, 10.0, 0.0, 0.0)
    # vision y=-1.0 (LEFT) -> escape RIGHT -> positive desired_curvature (negative steering angle)
    self.assertGreater(ctrl.side_avoid._bias, 0.0)

  def test_early_road_edge_pinch_and_secondary_lead_avoidance(self):
    avoid = SideAvoidanceOffsetController()
    avoid._enabled = True
    avoid._refresh_config = lambda: None
    cs = SimpleNamespace(vEgo=11.0, leftBlinker=False, rightBlinker=False,
                         leftBlindspot=False, rightBlindspot=False, steeringPressed=False)

    # 1. Right roadEdge pinches inward from 2.4 m to 1.85 m at x=35 m (parked roadside car, no lead!)
    xs = [0.0, 5.0, 15.0, 25.0, 35.0, 45.0]
    model = SimpleNamespace(
      meta=SimpleNamespace(laneChangeState=log.LaneChangeState.off),
      laneLines=[SimpleNamespace(x=xs, y=[-5.0]*6), SimpleNamespace(x=xs, y=[-1.85]*6),
                 SimpleNamespace(x=xs, y=[1.85]*6), SimpleNamespace(x=xs, y=[5.0]*6)],
      laneLineProbs=[1.0] * 4,
      roadEdges=[SimpleNamespace(x=xs, y=[-3.5]*6), SimpleNamespace(x=xs, y=[2.4, 2.4, 2.3, 2.0, 1.85, 2.3])],
      roadEdgeStds=[0.2, 0.2],
      leadsV3=[],
    )
    bias_out = avoid.update(cs, model, True, 0.0, dt=0.05)
    self.assertLess(bias_out, 0.0)  # shifts LEFT (-desired_curvature -> +steeringAngleDeg) away from right parked car

    # 2. Both edges pinch symmetrically (narrow lane/toll) -> stay centered
    avoid.reset()
    model.roadEdges[0] = SimpleNamespace(x=xs, y=[-2.4, -2.4, -2.3, -2.0, -1.85, -2.3])
    self.assertEqual(avoid.update(cs, model, True, 0.0, dt=0.05), 0.0)

    # 3. Secondary lead at 50 m, y=+1.9 m (hugging right line), prob=0.45 -> detected early, shifts LEFT (-curv)
    avoid.reset()
    model.roadEdges = [SimpleNamespace(x=xs, y=[-3.5]*6), SimpleNamespace(x=xs, y=[3.5]*6)]
    model.leadsV3 = [
      SimpleNamespace(prob=0.9, x=[70.0], y=[0.1], v=[11.0]),
      SimpleNamespace(prob=0.45, x=[50.0], y=[1.9], v=[0.0]),
    ]
    self.assertLess(avoid.update(cs, model, True, 0.0, dt=0.05), 0.0)

  def test_highway_blindspot_sign_clearance_and_speed_scaling(self):
    avoid = SideAvoidanceOffsetController()
    avoid._enabled = True
    avoid._refresh_config = lambda: None
    xs = [0.0, 10.0, 25.0, 40.0, 60.0]
    wide_model = SimpleNamespace(
      meta=SimpleNamespace(laneChangeState=log.LaneChangeState.off),
      laneLines=[SimpleNamespace(x=xs, y=[-5.4]*5), SimpleNamespace(x=xs, y=[-1.85]*5),
                 SimpleNamespace(x=xs, y=[1.85]*5), SimpleNamespace(x=xs, y=[5.4]*5)],
      laneLineProbs=[1.0] * 4,
      roadEdges=[SimpleNamespace(x=xs, y=[-3.5]*5), SimpleNamespace(x=xs, y=[3.5]*5)],
      roadEdgeStds=[0.2, 0.2],
      leadsV3=[],
    )

    # 1. Right blindspot -> steer LEFT (-desired_curvature -> latcontrol_angle -desired_curvature > 0)
    cs_right = SimpleNamespace(vEgo=80.0 / 3.6, leftBlinker=False, rightBlinker=False,
                               leftBlindspot=False, rightBlindspot=True, steeringPressed=False)
    curv_right_bsm = avoid.update(cs_right, wide_model, True, 0.0, dt=1.0)
    self.assertLess(curv_right_bsm, 0.0)
    self.assertGreater(-curv_right_bsm, 0.0)  # +steeringAngleDeg (LEFT)

    # 2. Left blindspot -> steer RIGHT (+desired_curvature -> latcontrol_angle -desired_curvature < 0)
    avoid.reset()
    cs_left = SimpleNamespace(vEgo=80.0 / 3.6, leftBlinker=False, rightBlinker=False,
                              leftBlindspot=True, rightBlindspot=False, steeringPressed=False)
    curv_left_bsm = avoid.update(cs_left, wide_model, True, 0.0, dt=1.0)
    self.assertGreater(curv_left_bsm, 0.0)
    self.assertLess(-curv_left_bsm, 0.0)  # -steeringAngleDeg (RIGHT)

    # 3. Right blindspot with close LEFT guardrail (roadEdge at -1.30 m < half_car 0.96 + margin 0.30 + min_offset 0.10) -> NO shift
    avoid.reset()
    guardrail_model = SimpleNamespace(
      meta=wide_model.meta,
      laneLines=wide_model.laneLines,
      laneLineProbs=wide_model.laneLineProbs,
      roadEdges=[SimpleNamespace(x=xs, y=[-1.30]*5), SimpleNamespace(x=xs, y=[3.5]*5)],
      roadEdgeStds=[0.2, 0.2],
      leadsV3=[],
    )
    self.assertEqual(avoid.update(cs_right, guardrail_model, True, 0.0, dt=1.0), 0.0)

    # 4. Speed scaling: added lateral accel |curv| * v^2 stays <= 0.18 m/s^2 across 60..120 km/h and shrinks with speed
    curvs = {}
    for kph in (60.0, 80.0, 100.0, 120.0):
      avoid.reset()
      v = kph / 3.6
      cs_v = SimpleNamespace(vEgo=v, leftBlinker=False, rightBlinker=False,
                             leftBlindspot=False, rightBlindspot=True, steeringPressed=False)
      for _ in range(200):
        c = avoid.update(cs_v, wide_model, True, 0.0, dt=0.05)
      curvs[kph] = abs(c)
      self.assertLess(c, 0.0)
      self.assertLessEqual(abs(c) * v * v, 0.18 + 1e-6)
    self.assertGreater(curvs[60.0], curvs[100.0])
    self.assertGreater(curvs[100.0], curvs[120.0])
