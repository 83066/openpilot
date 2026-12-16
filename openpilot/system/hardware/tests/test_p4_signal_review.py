import unittest
from unittest.mock import patch

from openpilot.system.hardware.p4_signal_review import SignalReview
from openpilot.selfdrive.controls.lib.tesla_signal import SignalHistory, stop_envelope


def lamp(t, color=1, d=5):
  return dict(ts=t, dist=d, ctype=3, vL=1, light=color)


class TestReview(unittest.TestCase):
  def setUp(self):
    cfg = patch("openpilot.system.hardware.p4_signal_review.load_config", return_value={"brake_level": 2})
    cfg.start()
    self.addCleanup(cfg.stop)

  def stopped(self, obj, d=5):
    review = SignalReview()
    rows = []
    for i in range(16):
      t = 100 + i*.1
      rows.extend(review.update(t, max(0., 1.-i*.1), -1.+i*.05, obj, lamp(t, d=d)))
    stop, = [r for r in rows if r["event"] == "stop"]
    return review, stop

  def test_queue_timing(self):
    review, stop = self.stopped((6., 0.), 22)
    self.assertEqual(stop["kind"], "queue")
    self.assertAlmostEqual(stop["peak_abs_jerk"], .5)
    self.assertLess(stop["mean_a"], 0.)
    rows = []
    for i in range(18):
      t = 101.6 + .1*i
      rows.extend(review.update(t, float(i >= 12), 0., (6.+.1*max(i-5, 0), float(i >= 5)), lamp(t, 2, 22)))
    depart, = [r for r in rows if r["event"] == "departure"]
    self.assertAlmostEqual(depart["green_to_lead"], .5)
    self.assertAlmostEqual(depart["lead_to_ego"], .7)
    self.assertAlmostEqual(depart["green_to_ego"], 1.2)

  def test_classification_requires_evidence(self):
    for obj, d, expected in [((), 5, "first_candidate"), (None, 5, "unknown"), ((), 22, "unknown"), ((5., 4.), 6, "unknown")]:
      self.assertEqual(self.stopped(obj, d)[1]["kind"], expected)

  def test_missing_lead_and_no_green(self):
    review, _ = self.stopped((6., 0.), 22)
    rows = []
    for i in range(10):
      rows.extend(review.update(101.6+i*.1, 1., 0., None if not i else (12., 2.), {}))
    row, = [r for r in rows if r["event"] == "departure"]
    self.assertIsNone(row["lead_to_ego"])
    self.assertIsNone(row["green_to_ego"])

  def test_frame_age(self):
    p = {"a_min": -2.8, "j_urgent": 2.8}
    self.assertAlmostEqual(stop_envelope(10, 30, .5, p)["need_m"] - stop_envelope(10, 30, 0, p)["need_m"], 5)
    review = SignalReview()
    self.assertFalse(review.update(100., 10., 0., None, lamp(98)))
    self.assertEqual(len(review.update(100.1, 10., 0., None, lamp(100.1))), 2)
    self.assertFalse(review.update(100.2, 10., 0., None, lamp(100.1)))

  def test_d2_pattern(self):
    h = SignalHistory()
    for i in range(6):
      self.assertIsNone(h.observe(100+i*.5, 2, 22))
    self.assertEqual(h.observe(102.87, 1, 27), "distance_jump")
    self.assertTrue(h.observe(104.29, 2, 19))
    self.assertEqual(h.observe(104., 2, 19), "out_of_order")

  def test_zero_noise_and_reversal_during_departure(self):
    review, stop = self.stopped((6., 0.), 22)
    rows = []
    for i in range(36):
      t = 101.6 + .1*i
      v = -.036 if i < 26 else .4
      rows.extend(review.update(t, v, 0., (6., .4 if i >= 23 else 0.), lamp(t, 2 if i < 27 else 1, 22)))
    self.assertFalse(any(r["event"] == "stop" for r in rows))
    depart, = [r for r in rows if r["event"] == "departure"]
    self.assertEqual(depart["stop"], stop["stop"])
    self.assertTrue(depart["green_reversed"])
    self.assertAlmostEqual(depart["green_to_ego"], 2.6)
    self.assertAlmostEqual(depart["lead_to_ego"], .3)

  def test_model_slowing_before_red_is_not_a_red_detection(self):
    review = SignalReview()
    rows = []
    for i in range(11):
      t = 100 + i*.1
      rows += review.update(t, 11.3, -1.7, (), dict(lamp(t, 1 if i == 10 else 2, 24), vLn=1),
                            model=(t, -1.71, False))
    budget, = [r for r in rows if r["event"] == "red_budget"]
    self.assertEqual(budget["model_slow_before_s"], 1.)
    self.assertEqual(budget["line_before_s"], 1.)
    self.assertFalse(budget["model_stop"])
    self.assertEqual(budget["risk"], "line")

  def test_new_risk_during_red_and_stale_model(self):
    review = SignalReview()
    rows = []
    for i in range(8):
      t = 100 + i*.1
      rows += review.update(t, 11., 0., (), lamp(t, 1, 60 if i < 4 else 20), model=(100., -1., False))
    first, late = [r for r in rows if r["event"] == "red_budget"]
    self.assertTrue(first["first"])
    self.assertFalse(late["first"])
    self.assertIsNone(late["model_slow_before_s"])
    self.assertIsNone(late["model_a"])
    self.assertEqual(late["risk"], "line")

  def test_can_odometry_both_jump_directions_and_cache(self):
    review = SignalReview()
    rows = []
    for i, distance in enumerate([60, 59, 58, 46, 56, 55]):
      t = 100 + i*.1
      rows += review.update(t, 10., 0., (), lamp(t, 2, distance))
      rows += review.update(t+.04, 10., 0., (), lamp(t, 2, distance))
    self.assertEqual([r["residual_m"] for r in rows if r["event"] == "line_discontinuity"], [-11., 11.])

  def test_green_disagreement_and_model_dropout(self):
    review = SignalReview()
    rows = []
    for i in range(9):
      t = 100 + i*.1
      rows += review.update(t, 12., -1., (9., 8.), lamp(t, 2, 40-i), model=(t, -1., False) if i < 6 else None)
    conflict, = [r for r in rows if r["event"] == "signal_model_conflict"]
    self.assertEqual(conflict["reason"], "green_model_slow")
    self.assertEqual(conflict["lead_m"], 9.)
    self.assertIsNone(review.disagreement)


class TestOfflineEvidence(unittest.TestCase):
  def test_gps_direction_and_quality(self):
    from openpilot.system.hardware.p4_ch import GPS_POSITION_ADDRESS, GPS_MOTION_ADDRESS, ROAD_ADDRESS, ChFrame
    from openpilot.system.hardware.p4_stop_history import StopHistory
    history = StopHistory()

    def check(seconds, heading, accuracy=2, kind="first_candidate"):
      now = seconds * 10**9
      for key, values in [(GPS_POSITION_ADDRESS, dict(latitude=30., longitude=110., accuracy=accuracy)),
                          (GPS_MOTION_ADDRESS, dict(UI_gpsVehicleHeading=heading, UI_gpsHDOP=1., UI_gpsNmeaMIA=0)),
                          (ROAD_ADDRESS, dict(UI_gpsRoadMatch=1))]:
        history.observe(ChFrame(key, now, {}, values))
      return history.compare(dict(event="stop", kind=kind), now)

    self.assertIsNone(check(1, 0, kind="queue"))
    self.assertEqual(check(2, 359), "new")
    self.assertEqual(check(10, 0), "recent")
    self.assertEqual(check(200, 180), "new")
    self.assertEqual(check(210, 1, 12), "unknown")
    self.assertEqual(check(230, 1), "near_previous_stop")
    self.assertEqual(history.compare(dict(event="stop", kind="first_candidate"), 232*10**9), "unknown")

  def test_arrow_crop(self):
    from openpilot.tools.tesla_arrow_review import direction
    green, black = (0, 230, 0), (0, 0, 0)
    left = [[green if (x <= 10 and abs(y-10) <= x) or (x > 10 and 8 <= y <= 12) else black
             for x in range(21)] for y in range(21)]
    self.assertEqual(direction(left), "left")
    self.assertEqual(direction([r[::-1] for r in left]), "right")
    self.assertEqual(direction(list(zip(*left))), "straight")
    self.assertEqual(direction(list(zip(*left))[::-1]), "unknown")
    self.assertEqual(direction([[green if (x-10)**2+(y-10)**2 <= 100 else black for x in range(21)] for y in range(21)]), "unknown")
    self.assertEqual(direction([r+r for r in left]), "unknown")

  def test_delay_only_risk_then_line_risk(self):
    review = SignalReview()
    rows = []
    for i, dist in enumerate((60, 28, 20)):
      t = 100 + i*.1
      rows.extend(review.update(t, 10., 0., (), lamp(t, 1, dist)))
    budgets = [r for r in rows if r["event"] == "red_budget"]
    self.assertEqual(len(budgets), 3)
    self.assertGreater(budgets[1]["margin_m"], 0)
    self.assertLess(budgets[1]["margin_300ms_m"], 0)
    self.assertLess(budgets[2]["margin_m"], 0)
