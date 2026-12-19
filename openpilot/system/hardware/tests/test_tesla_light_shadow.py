import json
import unittest
from openpilot.system.hardware.tesla_light_shadow import LightReview


class TestLightReview(unittest.TestCase):
  def setUp(self):
    self.cam = LightReview()

  def tick(self, t, d=4, color=1, v=0., a=0., lead=None, p4=None, kind=3, model=(False, .3)):
    return self.cam.sample(t, v, a, dict(ts=t, ctype=kind, dist=d, light=color, vL=1, vLn=1), model, [lead, None], p4)

  def test_e1_blind_wait(self):
    for i in range(6):
      start = self.tick(10+i*.1, 8, v=2.)
    self.assertTrue(start["session_ns"])
    for i in range(550):
      r = self.tick(10.6+i*.1, max(3., 8-i*.2), 0, v=2. if i<25 else 0., kind=2, model=(True, 0.))
      self.assertEqual(start["session_ns"], r["session_ns"])
    self.assertEqual(r["loss"], "near_model_stop")
    self.assertIsNone(r["p4_hold"])

  def test_distant_loss_separate_from_intermediate_distance(self):
    for i in range(6):
      self.tick(1.4+i*.1)
    for i in range(30):
      r = self.tick(2+i*.1, 30, 0)
      self.assertNotEqual(r["loss"], "persistent_loss")
    for i in range(25):
      r = self.tick(5+i*.1, 85, 0)
    self.assertEqual(r["loss"], "persistent_loss")
    self.assertEqual(self.tick(7.5, 85, 0, p4=(4., 0.))["loss"], "lead_or_unknown")

  def test_coast_and_queue(self):
    for i in range(7):
      r = self.tick(10+i*.1, 70-i, v=10.)
    self.assertTrue(r["coast"])
    self.assertEqual(r["coast_model_a"], 0.)
    for i in range(7, 14):
      r = self.tick(10+i*.1, 70-i, v=10., lead=(9., 1.), p4=(8., -10.))
    self.assertEqual(r["owner"], "queue")
    self.assertTrue(r["p4_hold"])
    self.assertFalse(r["coast"])
    self.assertGreater(r["need_m"], 0)
    self.assertIsNone(self.tick(11.3))
    json.dumps(r, allow_nan=False)

  def test_model_action_is_separate_from_light_and_queue_motion(self):
    for i in range(8):
      row = self.tick(1.+i*.1, lead=(4., 0.))
    self.assertEqual(row["action_conflict"], "red_model_accel")
    row = self.tick(1.8, color=2, lead=(4.1, 1.), model=(True, -.2))
    self.assertEqual(row["action_conflict"], "green_model_stop")
    self.assertEqual(row["lead_move_t"], 1.8)
    self.assertIsNone(row["ego_move_t"])
    self.assertEqual(row["can_ts"], 1.8)

  def test_annotated_arrow_conflicts_only_for_same_lane_and_direction(self):
    from openpilot.tools.tesla_arrow_review import review_head
    def result(rgb=(0,230,0), **kw):
      crop = [[rgb if (x <= 10 and abs(y-10) <= x) or (x > 10 and 8 <= y <= 12) else (0,0,0)
               for x in range(21)] for y in range(21)]
      data = dict(can_color="red", can_ts=10., image_ts=10.01, lane="A", ego_lane="A", movement="left")
      return review_head(crop, **{**data, **kw})
    self.assertEqual(result()["comparison"], "conflict")
    self.assertEqual(result((230,0,0))["comparison"], "match")
    self.assertEqual(result(lane="B")["association"], "other_lane")
    self.assertEqual(result(movement="straight")["association"], "other_direction")
    self.assertEqual(result(lane=None)["comparison"], "unknown")
    self.assertEqual(result(image_ts=9.)["comparison"], "unaligned")

  def test_only_explicit_off_for_shadow_flash(self):
    for dark in (0, 4):
      self.cam = LightReview()
      flashes = []
      for i in range(31):
        r = self.tick(10+i*.1, 50, 2 if (i//5)%2==0 else dark)
        flashes.append(r["flash"])
      self.assertEqual(any(flashes), dark == 4)
