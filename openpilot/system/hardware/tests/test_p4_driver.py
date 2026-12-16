import unittest
from openpilot.system.hardware.p4_driver import DriverLog, MS
from openpilot.system.hardware.tests.test_p4_shadow import packet


class TestDriver(unittest.TestCase):
  def setUp(self):
    self.d = DriverLog()
    self.cs = [4, .1, 3, .2, False, False, False, "drive", False, False, False, True]
    for k, v in (("carState", self.cs), ("selfdriveState", (False,)), ("carControl", (False,)),
                 ("modelV2", (.2, .01)), ("controlsState", (.005,))):
      self.d.history[k].append((100*MS, v))

  def test_modes(self):
    self.assertEqual(self.d.snapshot(100*MS)["mode"], "manual")
    for i in (8, 9, 10):
      self.cs[i] = True
      self.assertEqual(self.d.snapshot(100*MS)["mode"], "assisted")
      self.cs[i] = False
    self.cs[7] = "reverse"
    self.assertEqual(self.d.snapshot(100*MS)["mode"], "not_drive")
    self.cs[7] = "drive"
    self.d.history["carControl"].append((110*MS, (True,)))
    self.assertEqual(self.d.snapshot(109*MS)["mode"], "manual")
    self.assertEqual(self.d.snapshot(110*MS)["mode"], "assisted")
    self.assertEqual(self.d.snapshot(201*MS)["mode"], "unknown")

  def test_confirm(self):
    def close(i):
      p = packet(i)
      p["radar"]["front_raw"][1] = 38
      return p
    self.assertEqual(self.d.compare(close(1))["p4"], "none")
    self.assertEqual(self.d.compare(close(1))["p4"], "repeat_or_old")
    self.assertEqual(self.d.compare(close(2))["p4"], "center")
    self.assertEqual(self.d.compare(close(3))["p4"], "unknown")

  def test_invalid(self):
    p = packet(1)
    p["radar"]["front_valid"][0] = False
    self.assertEqual(self.d.compare(p)["p4"], "unknown")

  def test_review(self):
    from openpilot.tools.p4_driver_review import review
    manual = dict(mode="manual", v=5, gas=True, brake=False, a=.2, model_a=-.3, p4="center")
    rows = [dict(driver=manual, rx_ns=t*MS) for t in (100,200,600)]
    rows.append(dict(driver=dict(manual, mode="assisted"), rx_ns=700*MS))
    result = review(rows)
    self.assertEqual(len(result["near_events"]), 2)
    self.assertEqual(result["median_abs_a_gap"], .5)
    self.assertEqual(result["proximity"]["center"], 3)
