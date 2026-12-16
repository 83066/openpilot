import unittest

from openpilot.tools.chestnut_link import summarize


def sample(t, errors, address='2', lane='a'):
  return dict(t=t, errors=errors, address=address, lane=lane)


class TestLink(unittest.TestCase):
  def test_rate(self):
    self.assertEqual(summarize([sample(0, 40), sample(30, 45)])['errors_per_min'], 10.)

  def test_reset_missing_and_saturation(self):
    result = summarize([sample(i, v) for i, v in enumerate([50, 1, None, 12, 65535, 65535])])
    self.assertIsNone(result['errors_per_min'])
    self.assertEqual(result['counter_resets'], 1)
    self.assertTrue(result['saturated'])
    self.assertEqual(result['missing'], 1)

  def test_new_address_flip_and_disconnect(self):
    rows = [sample(0, 2), sample(1, 20, '3'), sample(2, 50, '3', 'b'), sample(3, None, None), sample(4, 70)]
    result = summarize(rows)
    self.assertEqual(result['transitions'], 4)
    self.assertEqual(result['presence_losses'], 1)
    self.assertEqual(result['errors_added'], 0)

  def test_directions_are_reported_separately(self):
    rows = [sample(0, 10), sample(30, 12), sample(31, 0, lane='b'), sample(61, 10, lane='b')]
    lanes = summarize(rows)['lanes']
    self.assertEqual(lanes['a']['errors_per_min'], 4.)
    self.assertEqual(lanes['b']['errors_per_min'], 20.)
