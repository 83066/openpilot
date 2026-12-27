"""Closed-loop checks of the traffic-light items ported from onemiless dev-sp-chcan (pre-arm coast, stop distance,
flashing green, stop sessions, queue ownership, 0x5D9 launch hold). Runs the controller in openpilot/tools/tesla_tl_sim.py
against synthetic approaches and the recorded 0x25D windows."""
import importlib.util
import os
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[4]
_spec = importlib.util.spec_from_file_location("tesla_tl_sim", ROOT / "openpilot/tools/tesla_tl_sim.py")
sim = importlib.util.module_from_spec(_spec)
sys.modules["tesla_tl_sim"] = sim  # dataclasses resolve annotations through sys.modules
_spec.loader.exec_module(sim)
TeslaTlsscController = sim.load_controller()
SCENARIOS = sim.scenarios()

from openpilot.selfdrive.controls.lib import tesla_p4_lead  # noqa: E402


def run(name):
  return sim.run(SCENARIOS[name], TeslaTlsscController, trace=True)


def speeds(rows, t_from):
  return [float(r.split("v=")[1].split()[0]) for r in rows if float(r.split()[0]) >= t_from]


class TestStopProfile(unittest.TestCase):
  def test_steady_red_stops_stop_near_the_target_without_hard_braking(self):
    for name in ("red_50kph_from_130m", "red_30kph_from_100m", "red_accelerating_30kph", "d2_queue_red_far_green_jump"):
      with self.subTest(name=name):
        r = run(name)
        self.assertFalse(r["crossed_red"])
        self.assertGreaterEqual(r["stop_margin_m"], 2.0)
        self.assertLessEqual(r["stop_margin_m"], 3.5)
        self.assertGreater(r["min_a"], -2.0)

  def test_pre_arm_coast_lifts_throttle_before_braking_and_never_brakes(self):
    r = run("red_30kph_from_100m")
    self.assertGreater(r["coast_s"], 1.5)
    self.assertGreaterEqual(r["coast_min_cmd"], 0.0)
    self.assertGreater(r["coast_start_m"], r["brake_start_m"])

  def test_no_coast_when_braking_is_already_due(self):
    self.assertEqual(run("red_50kph_from_130m")["coast_s"], 0.0)

  def test_still_accelerating_starts_braking_earlier(self):
    # The constant-decel onset alone (a_onset -0.75) gave 60.6 m here; with aEgo +1.0 and the delay it is ~66 m.
    self.assertGreater(run("red_accelerating_30kph")["brake_start_m"], 64.0)

  def test_late_steady_red_stops_before_line(self):
    r = run("late_steady_red_54m")
    self.assertFalse(r["crossed_red"])
    self.assertGreater(r["stop_margin_m"], 0.)
    self.assertGreaterEqual(r["min_cmd"], -2.6)

  def test_d1_late_approach_requests_braking_before_sixty_seconds(self):
    out, _ = replay_window("d1_late_red_stop")
    self.assertTrue(any(59.86 < t < 60 and a < 0 for t, a, _, _ in out))
    # Do not count the earlier brief reversal followed by 2 s of green.
    r = run("d1_late_red_stop")
    self.assertEqual(r["brake_start_m"], r["last_brake_m"])
    self.assertGreater(r["last_brake_m"], 18.)

  def test_passed_line_does_not_replay_recorded_distance(self):
    sc = sim.Scenario("passed", 10., 10., .5, [sim.Frame(.1, sim.RED, -5., raw=20)])
    r = sim.run(sc, TeslaTlsscController, trace=True)
    self.assertIn("light=0 d=254.0", r["rows"][-1])

  def test_fast_confirmation_requires_independent_consistent_frames(self):
    for ts, dist, armed in [(100., 40., False), (100.05, 25., False), (100.05, 39., True)]:
      c, sm = make_controller()
      c.update(sm, 14., 0., False, now=100., tlssc_data=tl(100., sim.RED, 40.))
      c.update(sm, 14., 0., False, now=100.05, tlssc_data=dict(tl(ts, sim.RED, dist), ts=ts))
      self.assertEqual(c.red_active, armed)

  def test_recorded_red_at_line_is_unchanged(self):
    r = run("d1_red_at_line_crossing")
    self.assertGreater(r["min_a"], -1.7)  # the signal-history refactor alone gives -1.62 here, the port adds nothing


class TestFlashingGreen(unittest.TestCase):
  def test_stoppable_flashing_green_stops_gently_before_the_line(self):
    r = run("flash_green_stoppable")
    self.assertFalse(r["crossed_red"])
    self.assertGreater(r["stop_margin_m"], 0.5)
    self.assertGreater(r["min_a"], -2.1)

  def test_flashing_green_too_close_carries_on_without_braking(self):
    r = run("flash_green_too_close")
    self.assertFalse(r["crossed_red"])
    self.assertGreater(r["min_a"], -0.05)

  def test_this_cars_green_none_flash_stops_earlier_and_gentler(self):
    r = run("flash_green_none_stoppable")  # without flash detection the yellow arms it at 78 m and peaks at -1.58
    self.assertFalse(r["crossed_red"])
    self.assertGreater(r["brake_start_m"], 84.0)
    self.assertGreater(r["min_a"], -1.55)

  def test_single_off_frames_seen_in_real_drives_are_not_a_flash(self):
    # Real drives: OFF only as single frames inside RED while stopped, or at a GREEN -> RED changeover.
    ctl, sm = make_controller()
    t = 100.0
    for light, n in ((sim.GREEN, 20), (sim.OFF, 5), (sim.RED, 10), (sim.OFF, 5), (sim.RED, 10)):
      for _ in range(n):
        t += 0.05
        ctl.update(sm, 5.0, 0.0, False, now=t, tlssc_data=frame(t, light, 60.0))
        self.assertLess(ctl.flash_until, t)
    self.assertEqual(ctl.session_id, 1)


class TestSessions(unittest.TestCase):
  def test_each_stop_gets_its_own_session_id(self):
    ctl, sm = make_controller()
    t = hold_at_red(ctl, sm)
    self.assertEqual(ctl.session_id, 1)
    for _ in range(10):  # green releases the stop
      t += 0.05
      ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=frame(t, sim.GREEN, 3.0))
    self.assertFalse(ctl.red_active)
    self.assertEqual(ctl.launch_session, 1)
    hold_at_red(ctl, sm, t)
    self.assertEqual(ctl.session_id, 2)
    self.assertEqual(ctl.approach_id, 1)
    self.assertEqual(ctl.launch_session, 1)

  def test_integrated_motion_and_missing_snapshot(self):
    c, sm = make_controller()
    for i in range(6):
      t = 100. + i*.05
      c.update(sm, 10., 0., False, now=t, tlssc_data=dict(frame(t, sim.RED, 40.-.5*i), ts=t))
    self.assertTrue(c.braking)
    initial = c._dist_now(10., t)
    for j, speed in enumerate((9., 8., 7.), 1):
      a, _ = c.update(sm, speed, 0., False, now=t+j*.1, tlssc_data={})
      self.assertLess(a, 0.)
    self.assertAlmostEqual(c._dist_now(7., t+.3), initial - 2.55)
    c.update(sm, 7., 0., False, now=t+.61, tlssc_data={})
    self.assertFalse(c.red_active)

  def test_dark_outlier_cannot_replace_or_ratchet_line(self):
    c, sm = make_controller()
    t = hold_at_red(c, sm)
    for i, dist in enumerate([18., 0., 0., 0., 0.], 1):
      ts = t + i*.05
      _, stop = c.update(sm, 0., -1.5, False, now=ts, tlssc_data=dict(frame(ts, sim.NONE, dist), ts=ts))
      self.assertTrue(stop)
      self.assertTrue(2. <= c._dist_now(0., ts) <= 3.)

  def test_different_intersection_after_green_has_new_approach(self):
    c, sm = make_controller()
    t = hold_at_red(c, sm)
    for i in range(1, 22):
      ts = t + .05*i
      light, d = (sim.GREEN, 3.) if i <= 10 else (sim.RED, 50.)
      c.update(sm, 0., 0., False, now=ts, tlssc_data=dict(frame(ts, light, d), ts=ts))
    self.assertEqual(c.approach_id, 2)

  def test_dropout_inside_one_stop_keeps_the_session(self):
    ctl, sm = make_controller()
    t = hold_at_red(ctl, sm)
    for light in (sim.NONE, sim.OFF, sim.RED):
      for _ in range(5):
        t += 0.05
        ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=frame(t, light, 3.0))
    self.assertEqual(ctl.session_id, 1)


class TestQueue(unittest.TestCase):
  def test_a_stopping_queue_owns_the_stop(self):
    r = run("queue_behind_lead")
    self.assertGreater(r["queue_owned_s"], 20.0)
    self.assertGreater(r["gap_min_m"], 3.0)

  def test_lead_turning_away_hands_back_without_speeding_up_toward_the_red(self):
    r = run("queue_lead_turns_away")
    v = speeds(r["rows"], 5.0)
    self.assertLessEqual(max(v), v[0] + 0.5)  # km/h: coast, never accelerate toward the red
    self.assertFalse(r["crossed_red"])
    self.assertGreaterEqual(r["stop_margin_m"], 1.5)
    self.assertLessEqual(r["stop_margin_m"], 3.5)


class TestLaunchHold(unittest.TestCase):
  def test_near_lead_lost_on_confirmed_green(self):
    for key in ("leadOne", "leadTwo"):
      ctl, sm = make_controller()
      lead = getattr(sm["radarState"], key)
      lead.dRel, lead.vLead = 4., 0.
      for i in range(24):
        t = 100. + i * .05
        sm.stamp(t)
        lead.present = i < 15
        data = dict(frame(t, sim.RED if i < 10 else sim.GREEN, 3.), ts=t)
        _, stop = ctl.update(sm, 0., 0., False, now=t, tlssc_data=data)
        if i >= 15:
          self.assertFalse(stop)  # confirmed green, base planner still owns motion
          self.assertEqual(ctl.launch_assist(0., .1, allowed=True)[0], i == 23)

  def test_radar_clear_requires_continuous_source_frames(self):
    for fault in ("cached", "error", "gap", "return", "backwards"):
      ctl, sm = make_controller()
      radar = sm["radarState"]
      radar.leadOne.dRel = 4.
      for i in range(11):
        t = 100. + i * .05
        ctl.now = t
        sm.stamp(t)
        radar.leadOne.present = i == 0 or (fault == "return" and i == 7)
        radar.radarErrors.canError = fault == "error" and i == 7
        if fault == "cached" and i > 0:
          sm.logMonoTime["radarState"] = 100_040_000_000
        if fault == "gap" and 5 <= i <= 7:
          continue
        if fault == "backwards" and i == 7:
          sm.logMonoTime["radarState"] -= 100_000_000
        ctl._update_near_lead(sm)
        self.assertTrue(ctl.near_lead_blocked, fault)
      ctl.reset()
      self.assertFalse(ctl.near_lead_blocked)

  def test_green_with_nobody_ahead_launches_at_once(self):
    self.assertLessEqual(run("green_no_lead")["launch_t"], 0.35)

  def test_green_never_boosts_into_a_car_the_camera_sees(self):
    # The planner gives a camera/radar lead to the pull-away assist; the green boost stays off (the car ahead moves
    # off 1.5 s after green).
    self.assertIsNone(run("green_lead_moves_late")["launch_t"])

  def test_0x5d9_covers_a_car_the_camera_does_not_report(self):
    r = run("green_lead_moves_late_5d9_only")  # 1 Hz relay: up to ~1 s later than the camera
    self.assertGreaterEqual(r["launch_t"], 1.5)
    self.assertLessEqual(r["launch_t"], 2.8)


def replay_window(name, model=None, sensors=None):
  """Open-loop: recorded speed/accel, 0x25D frames and driving-model action into the controller."""
  import json
  from openpilot.selfdrive.controls.lib.tesla_tl_shadow import decode_25d
  rows = sorted(json.loads(sim.FIXTURE.read_text())["windows"][name], key=lambda r: r["t"])
  ctl, sm = make_controller()
  act = SimpleNamespace(shouldStop=False, desiredAcceleration=0.0)
  if "ma" in rows[0]:
    sm["modelV2"] = SimpleNamespace(action=act)
  lead = sm["radarState"].leadOne
  data, out, first_green = None, [], None
  for r in rows:
    if "tl" in r:
      f = decode_25d(bytes.fromhex(r["tl"]))
      data = {"ts": r["t"], "sm": f["sm"], "ctype": f["ctype"], "dist": float(f["dist"]), "light": f["light"],
              "vL": f["v_light"]}
      if first_green is None and f["light"] == sim.GREEN and f["dist"] < 240:
        first_green = r["t"]
    sm.stamp(r["t"])
    m = model(r) if model else r
    if "ma" in m:
      act.shouldStop, act.desiredAcceleration = bool(m["mstop"]), m["ma"]
    if "ld" in r:
      lead.present, lead.dRel, lead.vLead = r["ld"] > 0, r["ld"], r["lv"]
    if sensors:
      sensors(sm, r)
    sm["carState"].aEgo = r["a"]
    if data is not None:
      accel, _ = ctl.update(sm, r["v"], 0.0, False, now=r["t"], tlssc_data=data)
      out.append((r["t"], accel, ctl.red_reversal_ignored, ctl.red_active))
  return out, first_green


class TestGreenReversal(unittest.TestCase):
  WINDOW = "d3_follow_launch_red_flicker"  # 000000d3: queue at red, GREEN at 12 m, RED frames at 10-8 m 2.3 s later

  def test_d3_single_reversal_debounced_but_sustained_red_rearms(self):
    out, green = replay_window(self.WINDOW)
    after = [x for x in out if x[0] > green]
    self.assertTrue(any(x[2] for x in after))
    self.assertTrue(all(x[1] >= 0 for x in after if x[2]))
    self.assertTrue(any(x[1] < 0 and x[3] for x in after if x[0] >= 528.44))
    self.assertTrue(any(x[1] < 0 for x in out if x[0] < green))  # the red stop before it is still braked

  def test_d3_only_eases_braking_during_corroborated_green(self):
    def commands(**kwargs):
      out, _ = replay_window(self.WINDOW, **kwargs)
      return {t: a for t, a, _, _ in out if 529.56 <= t < 530.0}

    normal = commands()
    self.assertTrue(all(a < 0 for a in normal.values()))
    self.assertGreater(normal[529.971], -1.0)
    for fault in ("model_stop", "second", "radar", "stale", "no_lead"):
      def inhibit(sm, row):
        if row["t"] < 529.56:
          return
        if fault == "model_stop":
          sm["modelV2"].action.shouldStop = True
        elif fault == "second":
          sm["radarState"].leadTwo.present = True
        elif fault == "radar":
          sm["radarState"].radarErrors.canError = True
        elif fault == "stale":
          sm.logMonoTime["radarState"] = 0
        else:
          sm["radarState"].leadOne.present = False

      blocked = commands(sensors=inhibit)
      self.assertEqual(normal[529.561], blocked[529.561])
      self.assertLess(blocked[529.971], -1.2, fault)

  def test_the_same_red_counts_when_the_model_also_stops(self):
    out, green = replay_window(self.WINDOW, model=lambda r: {**r, "mstop": 1, "ma": -0.5} if r["t"] > 528.0 else r)
    self.assertLess(min(x[1] for x in out if x[0] > 528.0), 0.0)

  def test_red_after_yellow_is_a_real_change(self):
    ctl, sm = make_controller()
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.5))
    t, v, d = 100.0, 8.0, 70.0
    for light, n in ((sim.GREEN, 10), (sim.YELLOW, 4), (sim.RED, 10)):
      for _ in range(n):
        t += 0.05
        d -= v * 0.05
        ctl.update(sm, v, 0.0, False, now=t, tlssc_data=frame(t, light, round(d)))
    self.assertTrue(ctl.red_active)
    self.assertFalse(ctl.red_reversal_ignored)

  def test_a_reversal_at_standstill_still_counts(self):
    ctl, sm = make_controller()
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.5))
    t = 100.0
    for light, n in ((sim.GREEN, 10), (sim.RED, 10)):
      for _ in range(n):
        t += 0.05
        ctl.update(sm, 0.0, 0.0, False, now=t, tlssc_data=frame(t, light, 3.0))
    self.assertTrue(ctl.red_active)


def blind(t, dist=4.0):
  """What 0x25D reports at the line once the light is overhead: the stop line (STOP), no colour."""
  return {"ts": round(int(t / 0.25) * 0.25, 3), "sm": 2, "ctype": 2, "dist": dist, "light": sim.NONE, "vL": 1}


class TestBlindLineModelGo(unittest.TestCase):
  """000000d6 (2026-12-15): held at 4 m with the light out of view, the GREEN never came on 0x25D."""

  def held_blind(self, ma, stop=False, quiet_s=3.0, lead=None):
    ctl, sm = make_controller()
    act = SimpleNamespace(shouldStop=True, desiredAcceleration=0.0)
    sm["modelV2"] = SimpleNamespace(action=act)
    if lead:
      sm["radarState"].leadOne = SimpleNamespace(present=True, dRel=lead, vLead=0.0)
    t = self.red_end = hold_at_red(ctl, sm)
    for _ in range(int(quiet_s / 0.05)):     # the red goes out of view, the car waits
      t += 0.05
      ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=blind(t))
    self.assertTrue(ctl.red_latched)
    act.shouldStop, act.desiredAcceleration = stop, ma
    released_at, launched = None, False
    for _ in range(40):
      t += 0.05
      sm.stamp(t)
      accel, held = ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=blind(t))
      if not held and released_at is None:
        released_at = t
        launched = ctl.launch_assist(0.0, ma, allowed=True)[0]
    return released_at, launched, ctl, sm, t

  def test_the_models_go_releases_and_launches(self):
    released, launched, ctl, sm, t = self.held_blind(0.3)
    self.assertIsNotNone(released)
    self.assertTrue(launched)
    for _ in range(10):                       # the launch survives the colourless frames that follow
      t += 0.05
      ctl.update(sm, 0.5, 0.5, False, now=t, tlssc_data=blind(t))
    self.assertTrue(ctl.launch_assist(0.5, 0.3, allowed=True)[0])

  def test_no_release_while_the_model_stops_or_barely_creeps(self):
    self.assertIsNone(self.held_blind(0.3, stop=True)[0])
    self.assertIsNone(self.held_blind(0.06)[0])         # what the model gave during the d6 red

  def test_no_release_right_after_a_red(self):
    from openpilot.selfdrive.controls.lib.tesla_tlssc import MODEL_GO_RED_QUIET_S
    released = self.held_blind(0.3, quiet_s=0.5)[0]
    self.assertGreaterEqual(released - self.red_end, MODEL_GO_RED_QUIET_S - 0.3)

  def test_no_release_into_a_stopped_car_close_ahead(self):
    self.assertIsNone(self.held_blind(0.3, lead=4.0)[0])

  def test_visible_red_cancels_a_model_launch(self):
    released, launched, ctl, sm, t = self.held_blind(0.3)
    t += 0.05
    ctl.update(sm, 0.5, 0.5, False, now=t, tlssc_data=frame(t, sim.RED, 3.0))
    self.assertFalse(ctl.launch_assist(0.5, 0.3, allowed=True)[0])


def tl(t, light, dist, sm_state=2):
  return {"ts": round(int(t / 0.1) * 0.1, 3), "sm": sm_state, "ctype": 3, "dist": dist, "light": light, "vL": 1}


class TestD8RedAndGreen(unittest.TestCase):
  """000000d8 (2026-12-15)."""

  def test_a_red_already_at_the_line_starts_no_stop(self):
    # 209 s: past the intersection on green at 30 kph, a red at 1 m then 0 m braked to -2.1
    ctl, sm = make_controller()
    t, v = 100.0, 30 / 3.6
    for i in range(20):
      t += 0.05
      accel, stop = ctl.update(sm, v, 0.5, False, now=t, tlssc_data=tl(t, sim.RED, 1.0 if i < 8 else 0.0))
      self.assertEqual((accel, stop), (2.0, False))
    self.assertFalse(ctl.red_active or ctl.red_latched)

  def test_a_red_that_can_be_stopped_for_still_brakes(self):
    ctl, sm = make_controller()
    t, v, low = 100.0, 30 / 3.6, 2.0
    for _ in range(20):
      t += 0.05
      low = min(low, ctl.update(sm, v, 0.0, False, now=t, tlssc_data=tl(t, sim.RED, 25.0))[0])
    self.assertTrue(ctl.red_active)
    self.assertLess(low, 0.0)

  def test_a_short_continuing_green_releases_despite_a_jumpy_red(self):
    # 369 s: the red's line jittered 96 -> 105 -> 115 m (a distance-jump flag), then a 0.75 s green with CONTINUING
    ctl, sm = make_controller()
    t, v = 100.0, 50 / 3.6
    for d in [100.0] * 10 + [106.0] * 10 + [112.0] * 10 + [70.0] * 20:
      t += 0.05
      ctl.update(sm, v, -0.8, False, now=t, tlssc_data=tl(t, sim.RED, d))
    self.assertTrue(ctl.red_active)
    released = None
    for _ in range(15):
      t += 0.05
      accel, stop = ctl.update(sm, 35 / 3.6, -0.8, False, now=t, tlssc_data=tl(t, sim.GREEN, 60.0, sm_state=6))
      if accel == 2.0 and released is None:
        released = t
    self.assertIsNotNone(released)
    self.assertFalse(ctl.red_active)


class TestAntiStallReleases(unittest.TestCase):
  def test_standstill_latch_releases_when_target_completely_vanishes(self):
    ctl, sm = make_controller()
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.3))
    t = hold_at_red(ctl, sm)
    vanished = lambda ts: {"ts": round(int(ts / 0.25) * 0.25, 3), "sm": 0, "ctype": 0, "dist": 254.0, "light": sim.NONE, "vL": 0}
    released = None
    for _ in range(60):  # 3.0 s
      t += 0.05
      sm.stamp(t)
      accel, stop = ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=vanished(t))
      if not stop and accel == 2.0 and released is None:
        released = t
    self.assertIsNotNone(released)
    self.assertFalse(ctl.red_latched)

  def test_standstill_latch_releases_when_0x25d_jumps_to_distant_next_intersection(self):
    ctl, sm = make_controller()
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.3))
    t = hold_at_red(ctl, sm)
    next_inter = lambda ts: {"ts": round(int(ts / 0.25) * 0.25, 3), "sm": 2, "ctype": 2, "dist": 85.0, "light": sim.NONE, "vL": 0}
    released = None
    for _ in range(60):  # 3.0 s
      t += 0.05
      sm.stamp(t)
      accel, stop = ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=next_inter(t))
      if not stop and accel == 2.0 and released is None:
        released = t
    self.assertIsNotNone(released)
    self.assertFalse(ctl.red_latched)

  def test_standstill_latch_stays_held_when_target_vanishes_but_model_stops(self):
    ctl, sm = make_controller()
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=True, desiredAcceleration=-0.2))
    t = hold_at_red(ctl, sm)
    vanished = lambda ts: {"ts": round(int(ts / 0.25) * 0.25, 3), "sm": 0, "ctype": 0, "dist": 254.0, "light": sim.NONE, "vL": 0}
    for _ in range(60):
      t += 0.05
      sm.stamp(t)
      _, stop = ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=vanished(t))
      self.assertTrue(stop)
    self.assertTrue(ctl.red_latched)

  def test_unconfirmed_distant_target_cannot_clear_hold(self):
    for case in ("26m", "45m", "rolling", "red", "yellow", "off", "stale", "missing", "fault",
                 "second", "unhealthy", "hesitation", "jitter", "cached", "stopped_lead"):
      with self.subTest(case=case):
        ctl, sm = make_controller()
        t = hold_at_red(ctl, sm)
        sm.stamp(t)
        if case != "missing":
          sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=.05 if case == "hesitation" else .3))
        sm["radarState"].radarErrors.canError = case == "fault"
        sm["radarState"].leadTwo.present = case == "second"
        sm["radarState"].leadOne = SimpleNamespace(present=case == "stopped_lead", dRel=4., vLead=0.)
        sm.healthy = case != "unhealthy"
        for i in range(80):
          t += .05
          if case != "stale":
            sm.stamp(t)
          dist = {"26m": 26., "45m": 45., "jitter": 85.+20*((i//5)%2)}.get(case, 85.)
          light = {"red": 1, "yellow": 3, "off": 4}.get(case, 0)
          frame_ts = 100.5 + (i//20 if case == "cached" else i//5*.25)
          data = dict(ts=frame_ts, sm=2, ctype=3, dist=dist, light=light, vL=0)
          if case == "cached" and i >= 39:
            break
          ctl.update(sm, 1.3 if case == "rolling" else 0., -1.5, False, now=t, tlssc_data=data)
          self.assertTrue(ctl.red_latched)
          self.assertFalse(ctl.launch_active)

  def test_e1_line_still_present_until_pedal(self):
    ctl, sm = make_controller()
    t = hold_at_red(ctl, sm)
    sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=True, desiredAcceleration=.051))
    for tick in range(1000):
      t += .05
      sm.stamp(t)
      _, stop = ctl.update(sm, 0., -1.5, False, now=t, tlssc_data=blind(t, 3.))
      self.assertTrue(stop)
    sm["carState"].gasPressed = True
    self.assertFalse(ctl.update(sm, 0., -1.5, False, now=t+.05, tlssc_data=blind(t, 3.))[1])
    self.assertFalse(ctl.launch_active)

  def test_intermediate_target_does_not_count_as_lost_while_moving(self):
    ctl, sm = make_controller()
    t = hold_at_red(ctl, sm)
    for tick in range(20):
      t += .05
      ctl.update(sm, 3.5, -1.5, False, now=t, tlssc_data=blind(t, 30.))
    self.assertTrue(ctl.red_latched)

  def test_queue_creep_behind_moving_lead_in_mid_range(self):
    ctl, sm = make_controller()
    t = 100.0
    # Arm red and stop 9 m from stop line behind a stopped lead
    sm["radarState"].leadOne = SimpleNamespace(present=True, dRel=4.0, vLead=0.0)
    for _ in range(15):
      t += 0.05
      ctl.update(sm, 0.0, -0.5, False, now=t, tlssc_data=frame(t, sim.RED, 9.0))
    self.assertTrue(ctl.red_latched)
    # Lead pulls away while red is still shown at 9 m -> TLSSC must not drag at -0.35 m/s^2
    sm["radarState"].leadOne = SimpleNamespace(present=True, dRel=5.0, vLead=1.2)
    t += 0.05
    sm.stamp(t)
    accel, stop = ctl.update(sm, 0.0, -0.35, False, now=t, tlssc_data=frame(t, sim.RED, 9.0))
    self.assertEqual((accel, stop), (2.0, False))
    self.assertTrue(ctl.red_active)  # stays armed for the stop line ahead

  def test_green_launch_overcomes_mild_e2e_hesitation_but_aborts_on_emergency_brake(self):
    ctl, sm = make_controller()
    t = hold_at_red(ctl, sm)
    for _ in range(10):
      t += 0.05
      ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=frame(t, sim.GREEN, 3.0))
    ok, a_cmd = ctl.launch_assist(0.0, -0.2, allowed=True)
    self.assertTrue(ok)
    self.assertGreaterEqual(a_cmd, 0.5)
    ok_abort, _ = ctl.launch_assist(0.0, -0.7, allowed=True)
    self.assertFalse(ok_abort)


class TestGreenModelWait(unittest.TestCase):
  def start(self, level=1):
    from openpilot.selfdrive.controls.lib.tesla_custom_config import LAUNCH_PROFILES
    c, sm = make_controller()
    c.launch_profile = LAUNCH_PROFILES[level]
    t = hold_at_red(c, sm)
    for i in range(1, 8):
      now = t + .05*i
      sm.stamp(now)
      c.update(sm, 0., 0., False, now=now, tlssc_data=dict(frame(now, sim.GREEN, 3.), ts=now))
      self.assertEqual(c.launch_assist(0., -.1, allowed=True, model_stop=True, model_ns=i, model_a=-.1), (False, 0.))
    self.assertIsNotNone(c.launch_wait)
    self.assertEqual(c.launch_accel, 0.)
    self.assertEqual(c._ui_chime_seq, 0)
    return c, sm, now

  def test_wait_then_ramp_only_after_motion(self):
    for level in range(3):
      c, sm, t = self.start(level)
      a0 = c.launch_profile["a_start"]
      for stamp, a, expected in [(7, .2, False), (8, -.1, False), (9, .2, True), (10, .2, True)]:
        t += .05
        sm.stamp(t)
        c.update(sm, 0., 0., False, now=t, tlssc_data=dict(frame(t, sim.GREEN, 3.), ts=t))
        self.assertEqual(c.launch_assist(0., a, allowed=True, model_ns=stamp, model_a=a), (expected, a0 if expected else 0.))
      self.assertEqual(c._ui_chime_seq, 1)
      self.assertGreater(c.launch_assist(.4, .2, allowed=True)[1], a0)
      self.assertFalse(c.launch_assist(.4, .2, allowed=True, model_stop=True, model_ns=11)[0])
      self.assertFalse(c.launch_assist(0., .2, allowed=True, model_ns=12, model_a=.2)[0])

  def running(self):
    c, sm, t = self.start()
    c.launch_wait = None
    self.assertTrue(c.launch_assist(0., .1, allowed=True, model_ns=8, model_a=.1)[0])
    return c, sm, t

  def test_a_running_start_outlasts_a_flip_of_the_stop_flag(self):
    c, sm, t = self.running()
    seen = []
    for i, stop in enumerate((True, True, False, False, True, False)):  # drive 114
      t += .05
      sm.stamp(t)
      c.update(sm, .05, 0., False, now=t, tlssc_data=dict(frame(t, sim.GREEN, 3.), ts=t))
      ok, a = c.launch_assist(.05, .08, allowed=True, model_stop=stop, model_ns=9+i, model_a=.08, model_goes=stop)
      self.assertTrue(ok, i)
      seen.append(a)
    self.assertEqual(seen[0], seen[1], "no build-up while the flag shows")
    self.assertGreater(seen[3], seen[1])
    self.assertEqual(c._ui_chime_seq, 1)

  def test_a_running_start_still_ends_on_a_real_stop(self):
    for case, kw in dict(path_stays=dict(model_goes=False), veto=dict(allowed=False), moving=dict(v=.4), lasting={}, red={}).items():
      c, sm, t = self.running()
      out = []
      for i in range(14):
        t += .05
        sm.stamp(t)
        v = kw.get("v", .05)
        c.update(sm, v, 0., False, now=t, tlssc_data=dict(frame(t, sim.RED if case == "red" else sim.GREEN, 3.), ts=t))
        out.append(c.launch_assist(v, .08, allowed=kw.get("allowed", True), model_stop=True, model_ns=9+i, model_a=.08,
                                   model_goes=kw.get("model_goes", True))[0])
      self.assertFalse(out[-1], case)
      if case == "lasting":
        self.assertIn(sum(out), (10, 11), "half a second")
      else:
        self.assertFalse(out[0], case)
      self.assertFalse(c.launch_assist(.05, .2, allowed=True, model_ns=99, model_a=.2)[0], case)

  def test_fast_green_wait_needs_live_green_and_two_new_go_frames(self):
    for case in ("release", "timeout", "red", "cached", "driver", "veto", "repeat", "brake", "session"):
      c, sm, t = self.start(2)
      origin = t
      for i in range(1, 56):
        t = origin + i * .05
        sm.stamp(t)
        sm["carState"].gasPressed = case == "driver" and i == 23
        ts = origin if case == "cached" else origin + (i // 10) * .5
        light = sim.RED if case == "red" and i >= 20 else sim.GREEN
        c.update(sm, 0., 0., False, now=t, tlssc_data=dict(frame(ts, light, 3.), ts=ts))
        if case == "session" and i == 23:
          c.session_id += 1
        stop = i < (54 if case == "timeout" else 25)
        ns = min(i, 25) if case == "repeat" else i
        a = -.8 if case == "brake" and i == 23 else .15
        active, accel = c.launch_assist(0., a, allowed=not (case == "veto" and i == 23),
                                        model_ns=(ns+7)*50_000_000, model_stop=stop, model_a=a)
        if case == "release" and i == 26:
          self.assertTrue(active)
          self.assertEqual(accel, c.launch_profile["a_start"])
          break
        self.assertEqual((active, accel), (False, 0.), (case, i))

  def test_wait_cancellation_is_terminal(self):
    for case in ("timeout", "stop_return", "dark", "driver", "veto", "near", "p4", "session", "old_model",
                 "cached_green", "moving", "hard_brake", "missing"):
      c, sm, t = self.start()
      for i in range(1, 24):
        t += .05
        sm.stamp(t)
        sm["carState"].gasPressed = case == "driver"
        light = {"stop_return": sim.RED, "dark": sim.NONE}.get(case, sim.GREEN)
        ts = t-i*.05 if case == "cached_green" else t
        data = dict(frame(ts, light, 3.), ts=ts)
        v = .4 if case == "moving" else 0.
        c.update(sm, v, 0., False, now=t, tlssc_data={} if case == "missing" else data)
        if case == "session":
          c.session_id += 1
        if case == "p4":
          c.p4_lead = SimpleNamespace(get=lambda: (3., 0.))
        if case == "near":
          c.near_lead_blocked = True
        stop = (case == "timeout" and i < 22) or (case == "cached_green" and i < 14)
        ok, _ = c.launch_assist(v, .1, allowed=case != "veto", model_stop=stop,
                                model_ns=6 if case == "old_model" else 7+i, model_a=-.8 if case == "hard_brake" else .1)
        self.assertFalse(ok, case)
      self.assertIsNone(c.launch_wait)
      self.assertFalse(c.launch_active)
      self.assertEqual(c._ui_chime_seq, 0)


class TestLaunchAndSignalIntegrity(unittest.TestCase):
  def test_cached_red_and_repeated_time_cannot_arm(self):
    c, sm = make_controller()
    data = frame(100., sim.RED, 20.)
    for i in range(20):
      c.update(sm, 8., 0., False, now=100+i*.05, tlssc_data=data)
      self.assertFalse(c.red_active)
    c.update(sm, 8., 0., False, now=101., tlssc_data=frame(101., sim.RED, 12.))
    self.assertTrue(c.red_active)

  def test_unconfirmed_green_never_shields_following_red(self):
    for valid in (0, 1):
      c, sm = make_controller()
      sm["modelV2"] = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=.5))
      c.update(sm, 8., 0., False, now=100., tlssc_data=dict(frame(100., sim.GREEN, 42.), vL=valid))
      for i in range(1, 21):
        t = 100. + i*.05
        sm.stamp(t)
        a, _ = c.update(sm, 8., 0., False, now=t, tlssc_data=frame(t, sim.RED, 42-2*(i//5)))
        self.assertFalse(c.red_reversal_ignored)
      self.assertTrue(c.red_active)
      self.assertLess(a, 0.)

  def test_loss_and_stale_map_preserve_stop_until_confirmed_green(self):
    c, sm = make_controller()
    t = hold_at_red(c, sm)
    sm["liveMapDataSP"] = SimpleNamespace(speedLimitValid=True, speedLimit=30.)
    for data in ({}, frame(90., sim.RED, 3.), dict(frame(t+.75, sim.RED, 3.), ctrl_access=1, map_ts=70., fused_lim_kph=110.)):
      t += .25
      self.assertEqual(c.update(sm, 0., -1.5, False, now=t, tlssc_data=data), (-1.5, True))
      self.assertTrue(c.red_latched)
    for i in range(1, 5):
      c.update(sm, 0., -1.5, False, now=t+i*.25, tlssc_data=frame(t+i*.25, sim.GREEN, 3.))
    self.assertFalse(c.red_latched)

  def test_cached_queue_cannot_suppress_red(self):
    for fault in ("age", "invalid", "canError"):
      c, sm = make_controller()
      sm["radarState"].leadOne = SimpleNamespace(present=True, dRel=9., vLead=0.)
      sm["radarState"].radarErrors.canError = fault == "canError"
      sm.healthy = fault != "invalid"
      for i in range(20):
        t = 100. + i*.05
        sm.stamp(t-1 if fault == "age" else t)
        a, _ = c.update(sm, 8., 0., False, now=t, tlssc_data=frame(t, sim.RED, 40.-2*(i//5)))
      self.assertFalse(c.queue_owned)
      self.assertLess(a, 0.)

  def test_cached_jump_projects_once_and_never_becomes_confirmed(self):
    c, sm = make_controller()
    for t, d in [(100., 32.), (100.25, 30.)]:
      c.update(sm, 8., 0., False, now=t, tlssc_data=frame(t, sim.RED, d))
    for i in range(1, 22):
      c.update(sm, 8., 0., False, now=100.25+i*.05, tlssc_data=dict(frame(100.3, sim.RED, 110.), ts=100.3))
      self.assertAlmostEqual(c.last_dist, 30.-.4*i)

  def test_moving_latch_rejects_single_cached_far_jump(self):
    c, sm = make_controller()
    for t in (100., 100.25):
      c.update(sm, 5., 0., False, now=t, tlssc_data=frame(t, sim.RED, 16.))
    for i in range(20):
      c.update(sm, 5., 0., False, now=100.5+i*.05, tlssc_data=blind(100.5, 85.))
      self.assertTrue(c.red_latched)

  def test_new_5d9_target_vetoes_running_assist(self):
    c, sm = make_controller()
    t = hold_at_red(c, sm)
    for i in range(1, 5):
      c.update(sm, 0., 0., False, now=t+.25*i, tlssc_data=frame(t+.25*i, sim.GREEN, 3.))
    self.assertTrue(c.launch_assist(0., .2, allowed=True)[0])
    c.p4_lead = SimpleNamespace(get=lambda: (3., 0.))
    self.assertFalse(c.launch_assist(0., .2, allowed=True)[0])
    c.p4_enabled = False
    self.assertFalse(c.p4_blocks_launch(0.))


class TestP4LeadRelay(unittest.TestCase):
  def test_round_trip_staleness_and_no_target(self):
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, "lead")
      w, r = tesla_p4_lead.Writer(path), tesla_p4_lead.Reader(path, poll_ns=0)
      w.observe([{"id": "0x5d9", "mux": 3, "hex": "00"},
                 {"id": "0x5d9", "mux": 4, "values": {"leadTargetDx": 3.875, "leadTargetVxRel": 0.0}}], 1_000)
      self.assertEqual(r.get(1_000 + 1_000_000_000), (3.875, 0.0))
      self.assertIsNone(r.get(1_000 + tesla_p4_lead.MAX_AGE_NS + 1))
      t = 5_000_000_000
      w.observe([{"id": "0x5d9", "mux": 4, "values": {"leadTargetDx": 0.0, "leadTargetVxRel": 0.0}}], t)
      self.assertIsNone(r.get(t))
      w.observe([{"id": "0x5d9", "mux": 4, "values": {"leadTargetDx": 7.9, "leadTargetVxRel": 0.8}}], t + 1)
      self.assertEqual(r.get(t + 2), (7.9, 0.8))
      w.clear()
      self.assertIsNone(r.get(t + 3))


class FreshInputs(dict):
  healthy = True

  def all_checks(self, keys):
    return self.healthy

  def stamp(self, t):
    self.logMonoTime = dict.fromkeys(("carState", "modelV2", "radarState"), int((t-.01)*1e9))


def make_controller():
  ctl = TeslaTlsscController(dt=0.05)
  ctl._refresh_enabled = lambda: True
  ctl._publish_ui_state = lambda *a, **k: None
  ctl.p4_lead = SimpleNamespace(get=lambda now_ns=None: None)
  sm = {"carState": SimpleNamespace(gasPressed=False, brakePressed=False, aEgo=0.0),
        "selfdriveState": SimpleNamespace(enabled=True), "controlsState": SimpleNamespace(forceDecel=False),
        "radarState": SimpleNamespace(leadOne=SimpleNamespace(present=False, dRel=0.0, vLead=0.0))}
  sm = FreshInputs(sm)
  sm["carState"].canValid = True
  sm["radarState"].leadTwo = SimpleNamespace(present=False)
  sm["radarState"].radarErrors = SimpleNamespace(canError=False, radarFault=False, wrongConfig=False, radarUnavailableTemporary=False)
  return ctl, sm


def frame(t, light, dist, quantum=0.25):
  return {"ts": round(int(t / quantum) * quantum, 3), "sm": 5, "ctype": 3, "dist": dist, "light": light, "vL": 1}


def hold_at_red(ctl, sm, t=100.0):
  for _ in range(10):
    t += 0.05
    accel, stop = ctl.update(sm, 0.0, -1.5, False, now=t, tlssc_data=frame(t, sim.RED, 3.0))
  assert stop and ctl.red_active
  return t


if __name__ == "__main__":
  unittest.main()
