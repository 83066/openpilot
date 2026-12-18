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


def replay_window(name, model=None):
  """Open-loop: recorded speed/accel, 0x25D frames and driving-model action into the controller."""
  import json
  from openpilot.selfdrive.controls.lib.tesla_tl_shadow import decode_25d
  rows = json.loads(sim.FIXTURE.read_text())["windows"][name]
  ctl, sm = make_controller()
  act = SimpleNamespace(shouldStop=False, desiredAcceleration=0.0)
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
    m = model(r) if model else r
    act.shouldStop, act.desiredAcceleration = bool(m["mstop"]), m["ma"]
    lead.present, lead.dRel, lead.vLead = r["ld"] > 0, r["ld"], r["lv"]
    sm["carState"].aEgo = r["a"]
    if data is not None:
      accel, _ = ctl.update(sm, r["v"], 0.0, False, now=r["t"], tlssc_data=data)
      out.append((r["t"], accel, ctl.red_reversal_ignored, ctl.red_active))
  return out, first_green


class TestGreenReversal(unittest.TestCase):
  WINDOW = "d3_follow_launch_red_flicker"  # 000000d3: queue at red, GREEN at 12 m, RED frames at 10-8 m 2.3 s later

  def test_real_red_flicker_after_green_does_not_brake_the_follow_launch(self):
    out, green = replay_window(self.WINDOW)
    after = [x for x in out if x[0] > green]
    self.assertTrue(any(x[2] for x in after))
    self.assertGreaterEqual(min(x[1] for x in after), 0.0)
    self.assertTrue(any(x[1] < 0 for x in out if x[0] < green))  # the red stop before it is still braked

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
