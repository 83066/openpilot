import unittest

from openpilot.tools.p4_probe_review import review


def sample(n, near=57, adjacent=500, valid=True):
  r = dict(front_frames=n, front=[500, 500, near, adjacent, 500, 500],
           front_valid=[True, True, True, valid, True, True], gear=4, kph=10)
  return dict(rx_ns=n*100_000_000, radar=r, fresh=dict(udp=True, front=True))


class TestProbeReview(unittest.TestCase):
  def test_independent_frames_and_support(self):
    rows = [sample(1), sample(1), sample(2), sample(3, adjacent=114), sample(4, valid=False)]
    result = review(rows)
    self.assertEqual(result, review(rows[2:]+rows[:2]))
    self.assertEqual(result["counts"]["repeated_runs"], 1)
    self.assertEqual(result["counts"]["unknown_neighbour"], 1)
    self.assertEqual(result["events"][0]["frames"], 2)
    self.assertTrue(result["events"][0]["next_confirmed"])

  def test_restart_stale_gap_and_isolated_spike(self):
    rows = [sample(n) for n in range(1, 8)]
    rows[1]["fresh"]["front"] = False
    rows[3]["radar"]["gear"] = 2
    rows[5]["gap"] = 1
    rows[6]["radar"]["boot"] = 2
    self.assertEqual(review(rows)["counts"]["repeated_runs"], 0)
