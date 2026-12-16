import math
import unittest

from openpilot.selfdrive.controls.lib.tesla_tl_shadow import (
  FIELDS_25D, LIGHT_GREEN, LIGHT_NONE, LIGHT_OFF, LIGHT_RED, FlashDetector, StopLineTracker, TrafficShadow,
  decode_25d, required_stop_distance,
)


def encode(**values) -> bytes:
  raw = 0
  for name, start, length in FIELDS_25D:
    raw |= (values.get(name, 0) & ((1 << length) - 1)) << start
  return raw.to_bytes(8, "little")[:6]


def simulate_stop(v, a, delay, brake, jerk, dt=1e-4):
  """Numerical reference for required_stop_distance."""
  t = dist = 0.0
  acc = a
  while v > 0.0:
    if t >= delay:
      acc = max(-brake, acc - jerk * dt)
    dist += v * dt
    v += acc * dt
    t += dt
  return dist


class TestDecode(unittest.TestCase):
  def test_round_trip_all_fields(self):
    values = dict(feature=3, sm=6, source=2, ctype=3, dist=187, light=4, continuation=9, confirmation=2,
                  warn_suppress=17, unavailable=5, v_light=1, v_sign=0, v_road_marking=1, v_line=1)
    self.assertEqual(decode_25d(encode(**values)), values)

  def test_short_payload(self):
    self.assertIsNone(decode_25d(b"\x00" * 5))

  def test_light_bits_match_party_dbc(self):
    # tesla_model3_party DAS_trafficLightColor is 26|3@0+ (Motorola): same three bits, same weights as 24|3@1+
    for light in range(8):
      payload = encode(light=light)
      raw = int.from_bytes(payload, "little")
      motorola = ((raw >> 26) & 1) * 4 + ((raw >> 25) & 1) * 2 + ((raw >> 24) & 1)
      self.assertEqual(decode_25d(payload)["light"], motorola)


class TestStopDistance(unittest.TestCase):
  def test_matches_numeric_reference(self):
    for v, a, delay in ((11.1, 0.0, 0.25), (11.1, 0.8, 0.25), (11.1, -1.7, 0.25), (3.0, -2.5, 0.5), (15.0, 1.2, 0.0)):
      with self.subTest(v=v, a=a, delay=delay):
        self.assertAlmostEqual(required_stop_distance(v, a, delay, 2.8, 2.8), simulate_stop(v, a, delay, 2.8, 2.8),
                               delta=0.02)

  def test_measured_accel_changes_the_answer(self):
    # 40 km/h: accelerating needs more room than coasting, braking already at -1.7 needs less
    coast = required_stop_distance(11.1, 0.0, 0.25, 2.8, 2.8)
    self.assertGreater(required_stop_distance(11.1, 0.8, 0.25, 2.8, 2.8), coast + 3.0)
    self.assertLess(required_stop_distance(11.1, -1.7, 0.25, 2.8, 2.8), coast - 3.0)

  def test_edges(self):
    self.assertEqual(required_stop_distance(0.0, 1.0, 0.3, 2.8, 2.8), 0.0)
    self.assertTrue(math.isinf(required_stop_distance(float("nan"), 0.0, 0.3, 2.8, 2.8)))
    # already braking hard enough to stop inside the delay
    self.assertAlmostEqual(required_stop_distance(1.0, -2.8, 0.5, 2.8, 2.8), 1.0 / (2 * 2.8), places=6)


class TestStopLineTracker(unittest.TestCase):
  def drive(self, tracker, samples):
    """samples: (t, ego travel since previous sample, can distance) -> events"""
    events = []
    for t, ds, d in samples:
      tracker.advance(ds)
      events.append(tracker.observe(t, d))
    return events

  def test_logged_small_jumps_are_slew_limited_not_followed(self):
    # Real 0x25D steps from route 000000d1: 75 -> 64 m after 1.29 m, 38 -> 48 m after 1.30 m, 39 -> 30 m after 1.0 m
    for before, after, travel in ((75, 64, 1.29), (38, 48, 1.30), (39, 30, 1.0)):
      with self.subTest(before=before, after=after):
        tr = StopLineTracker()
        self.assertEqual(self.drive(tr, [(0.0, 0.0, before), (0.5, travel, after)]), ["new", "fuse"])
        moved = (before - travel) - tr.remaining
        self.assertLessEqual(abs(moved), max(1.0 if after > 20 else 2.0, 0.8 * travel + 0.5) + 1e-6)

  def test_single_frame_far_jump_is_rejected_then_tracking_continues(self):
    # 11 m -> 84 m for one frame (route 000000d1), then back on the original line
    tr = StopLineTracker()
    events = self.drive(tr, [(0.0, 0.0, 15.0), (0.5, 2.0, 13.0), (1.0, 2.0, 84.0), (1.5, 2.0, 9.0)])
    self.assertEqual(events, ["new", "fuse", "jump_rejected", "fuse"])
    self.assertEqual(tr.track_id, 1)
    self.assertAlmostEqual(tr.remaining, 9.0, delta=1.0)

  def test_persistent_new_distance_replaces_track(self):
    tr = StopLineTracker()
    events = self.drive(tr, [(0.0, 0.0, 40.0)] + [(0.5 * i, 1.0, 120.0 - i) for i in range(1, 5)])
    self.assertEqual(events[:3], ["new", "jump_rejected", "jump_rejected"])
    self.assertIn("replaced", events)
    self.assertEqual(tr.track_id, 2)

  def test_passing_the_line_starts_next_control_point(self):
    tr = StopLineTracker()
    events = self.drive(tr, [(0.0, 0.0, 5.0), (0.5, 4.0, 1.0), (1.0, 6.0, 150.0)])
    self.assertEqual(events, ["new", "fuse", "next_point"])
    self.assertEqual(tr.track_id, 2)
    self.assertAlmostEqual(tr.remaining, 150.0)


class TestFlash(unittest.TestCase):
  def feed(self, pattern, period=0.25):
    det, out = FlashDetector(), []
    for i, light in enumerate(pattern):
      out.append(det.observe(i * period, light, 1))
    return out

  def test_green_off_alternation_confirms_on_third_dark_edge(self):
    G, O = LIGHT_GREEN, LIGHT_OFF
    out = self.feed([G, G, O, O, G, G, O, O, G, G, O, O, G])
    self.assertEqual(out.index(True), 10)

  def test_green_none_alternation_is_this_cars_flash(self):
    # 000000d3 at 288.6-291.6 s: GREEN ~0.5 s / NONE ~0.5 s, then YELLOW.
    G, N = LIGHT_GREEN, LIGHT_NONE
    out = self.feed([G, G, G, G, N, N, G, G, N, N, G, G, N, N, G])
    self.assertEqual(out.index(True), 12)

  def test_one_dropout_cycle_or_long_phases_are_not_flashing(self):
    G, N = LIGHT_GREEN, LIGHT_NONE
    self.assertFalse(any(self.feed([G] * 8 + [N, N] + [G, G] + [N, N] + [G] * 8)))          # only two dark edges
    self.assertFalse(any(self.feed([G] * 4 + ([N, N] + [G] * 5) * 4)))                       # green 1.25 s: not a flash
    self.assertFalse(any(self.feed([G] * 4 + ([N] * 5 + [G, G]) * 4)))                       # dark 1.25 s: lost light

  def test_single_off_or_too_fast_is_not_flashing(self):
    G, O = LIGHT_GREEN, LIGHT_OFF
    self.assertFalse(any(self.feed([G, G, G, O, G, G, G, G, G, G])))
    self.assertFalse(any(self.feed([G, O, G, O, G, O, G, O, G, O, G, O], period=0.05)))

  def test_track_change_resets(self):
    det = FlashDetector()
    G, O = LIGHT_GREEN, LIGHT_OFF
    seq = [(0.0, G, 1), (0.25, G, 1), (0.5, O, 1), (0.75, O, 1), (1.0, G, 2), (1.25, G, 2), (1.5, O, 2)]
    self.assertFalse(any(det.observe(t, c, k) for t, c, k in seq))


class TestSessions(unittest.TestCase):
  def run_intersection(self, shadow, t0, v0, dist0, wait_s=5.0, green_flicker=False):
    """Approach a red at constant decel, wait, green, pull away. 20 Hz motion, 4 Hz 0x25D."""
    t, v = t0, v0
    decel = v0 * v0 / (2 * (dist0 - 2.0))
    station0 = shadow.tracker.ego + dist0
    stop_t = None
    for _ in range(4000):
      t = round(t + 0.05, 3)
      if stop_t is None:
        v = max(0.0, v - decel * 0.05)
        if v == 0.0:
          stop_t = t
      shadow.motion(t, v, -decel if v > 0 else 0.0)
      if round(t * 20) % 5 == 0:
        if stop_t is None or t < stop_t + wait_s:
          light = LIGHT_RED
          if green_flicker and stop_t is not None and stop_t + 2.0 <= t < stop_t + 2.5:
            light = LIGHT_GREEN
        else:
          light = LIGHT_GREEN
        d = max(0.0, station0 - shadow.tracker.ego)
        shadow.frame(t, decode_25d(encode(sm=2, ctype=3, dist=round(d), light=light, v_light=1)))
      if stop_t is not None and t >= stop_t + wait_s + 0.8:
        v = min(v + 1.5 * 0.05, 8.0)
      if shadow.tracker.ego > station0 + 30.0:
        return t

  def test_one_session_per_intersection_with_wait_and_launch_delay(self):
    sh = TrafficShadow(delay=0.25)
    t = self.run_intersection(sh, 0.0, 11.0, 80.0, green_flicker=True)
    self.run_intersection(sh, t + 1.0, 11.0, 60.0)
    sessions = sh.finish()
    self.assertEqual([s["id"] for s in sessions], [1, 2])
    first = sessions[0]
    self.assertEqual(first["first_light"], "RED")
    self.assertEqual(first["end"], "green_go")
    self.assertAlmostEqual(first["stop_margin_m"], 2.0, delta=1.0)
    self.assertAlmostEqual(first["launch_delay_s"], 0.8 + 0.5 / 1.5, delta=0.15)  # reaction + time to 0.5 m/s
    self.assertGreater(first["flips"], 0)  # the short green flicker stayed inside session 1
    self.assertGreater(first["margin_m"], 0.0)

  def test_red_after_crossing_starts_new_session_not_old(self):
    sh = TrafficShadow()
    t = 0.0
    for i in range(1, 60):  # drive through on green at 12 m/s
      t = i * 0.05
      sh.motion(t, 12.0, 0.0)
      if i % 5 == 0:
        sh.frame(t, decode_25d(encode(sm=6, ctype=3, dist=max(0, round(20 - 12 * t)), light=LIGHT_GREEN)))
    self.assertEqual(sh.session_seq, 0)


if __name__ == "__main__":
  unittest.main()


class TestRealWindows(unittest.TestCase):
  """Raw 0x25D frames and ego motion from the c4 (routes 000000d1, 000000d2)."""

  @classmethod
  def setUpClass(cls):
    import json
    import os
    path = os.path.join(os.path.dirname(__file__), "fixtures", "tesla_tl_real_windows.json")
    with open(path) as f:
      cls.windows = json.load(f)["windows"]

  def run_window(self, name):
    sh = TrafficShadow(brake=2.8, jerk=2.8, delay=0.15)
    frames = []
    for r in self.windows[name]:
      sh.motion(r["t"], r["v"], r["a"])
      if "tl" in r:
        frames.append(sh.frame(r["t"], decode_25d(bytes.fromhex(r["tl"]))))
    return sh, frames, sh.finish()

  def test_late_red_is_flagged_infeasible_and_off_is_not_a_flash(self):
    # t=60: Tesla showed green until 22 m at 39 km/h, already braking at -1.8 m/s^2; the car stopped 1.8 m short
    sh, frames, sessions = self.run_window("d1_late_red_stop")
    late = [s for s in sessions if 59.0 <= s["t"] <= 61.0]
    self.assertEqual(len(late), 1)
    self.assertLess(late[0]["margin_m"], 0.5)               # not stoppable within 2.8 m/s^2 from first red
    self.assertAlmostEqual(late[0]["stop_margin_m"], 1.8, delta=1.0)
    self.assertGreaterEqual(sh.counts.get("OFF", 0), 3)     # GREEN -> OFF -> RED change-over at 57.4 s
    self.assertFalse(any(f["flash"] for f in frames))

  def test_red_at_the_line_while_crossing_is_infeasible(self):
    # t=168.2: a red arrow appeared at 0 m while crossing at 44 km/h
    _, _, sessions = self.run_window("d1_red_at_line_crossing")
    crossing = [s for s in sessions if 168.0 <= s["t"] <= 168.5]
    self.assertEqual(len(crossing), 1)
    self.assertEqual(crossing[0]["first_raw_m"], 0.0)
    self.assertLess(crossing[0]["margin_m"], -20.0)
    self.assertIsNone(crossing[0]["stop_margin_m"])  # never stopped for it

  def test_queue_stop_keeps_one_session_and_one_track_through_far_green(self):
    # t=84-146: red seen at 191 m, a 3-frame GREEN at 235 m (another light) mid-approach, queue stop, green at 144.9
    sh, frames, sessions = self.run_window("d2_queue_red_far_green_jump")
    self.assertEqual(len(sessions), 2)  # a brief earlier red at 81.6 s, then the real stop
    stop = sessions[1]
    self.assertEqual(stop["end"], "green_go")
    self.assertAlmostEqual(stop["wait_s"], 42.9, delta=1.0)
    self.assertAlmostEqual(stop["launch_delay_s"], 1.4, delta=0.3)
    self.assertGreaterEqual(stop["jumps"], 3)
    far_green = [f for f in frames if f["light"] == "GREEN" and f["raw"] > 200 and 88.0 < f["t"] < 89.0]
    self.assertTrue(far_green and all(f["event"] == "jump_rejected" for f in far_green))
    self.assertEqual(sh.tracker.track_id, 1)
