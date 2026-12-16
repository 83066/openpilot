import unittest
from types import SimpleNamespace as NS

from openpilot.system.hardware.p4_observations import DriverProfile, MS, Pedal, SecondTrend, proximity
from openpilot.system.hardware.p4_shadow import Shadow
from openpilot.system.hardware.tests.test_p4_shadow import packet


class TestObservations(unittest.TestCase):
  def test_pedal(self):
    p = Pedal()
    def frame(bus, n):
      return NS(src=bus, address=280, dat=bytes(4)+bytes([n])+bytes(3))
    it = iter([NS(logMonoTime=10, valid=True, can=[frame(0, 1), frame(0, 25), frame(2, 100)]), None])
    p.receive(lambda: next(it))
    self.assertEqual(p.at(10), dict(raw=25, ns=10, pct=10., batch_change=True))
    p.add(20, 255)
    self.assertIsNone(p.at(20)["pct"])
    self.assertIsNone(p.at(9))
    self.assertEqual(p.at(19)["pct"], 10)
    self.assertIsNone(p.at(101*MS))

  def test_continuity(self):
    prev = [500, 38, 500, 500, 500, 500]
    after = [500, 500, 38, 500, 500, 500]
    self.assertEqual(proximity(prev, None, prev, True)["same"], [1])
    self.assertEqual(proximity(after, None, prev, True)["same"], [])
    self.assertTrue(proximity(after, None, prev, True)["jump"])
    self.assertIsNone(proximity(prev, None, prev, False)["same"])

  def test_hold(self):
    s = Shadow()
    for i in range(1, 5):
      p = packet(i, rear=500)
      p["radar"]["front_raw"][0] = 50
      s.add("carState", p["rx_ns"], [3, False, False, False, False])
      s.add("modelV2", p["rx_ns"], [-2, 2, -3, 3, .9, .9, .3, 2 if i == 3 else .3, "off"])
      if i == 4:
        p["radar"]["rear_raw"][1] = 60
      self.assertEqual(s.evaluate(p)["direction_gate"], "review" if i == 2 else "hold")

  def test_trend(self):
    s = SecondTrend()
    for i in range(3):
      s.observe(i*1000*MS, dict(leadTargetDx=10, secondLeadTargetDx=40-i*3))
    self.assertTrue(s.at(2000*MS, 1)["closing"])
    self.assertIsNone(s.at(3001*MS, 1))
    self.assertIsNone(s.at(2000*MS, 6))
    s.observe(3000*MS, dict(leadTargetDx=10, secondLeadTargetDx=100))
    self.assertIsNone(s.at(3000*MS, 1))

  def test_dynamic(self):
    s = Shadow()
    for i in range(1, 4):
      p = packet(i)
      s.add("carState", p["rx_ns"], [3, False, False, False, False])
      if i == 1:
        p["radar"]["front_raw"][2] = 40
      if i == 3:
        p["gap"] = 1
      self.assertEqual(s.evaluate(p)["near"]["after_front"], i == 2)

  def test_learning(self):
    pr = DriverProfile()
    for i in range(1, 70):
      p = packet(i)
      p.update(driver=dict(mode="manual", v=10, a=0, brake=False), pedal=dict(pct=16),
               shadow=dict(status="shadow", road_type="class_3"))
      result = pr.update(p, [20, None, 0, 0])
      if i <= 50:
        self.assertNotIn("lift_frequency", result)
    self.assertEqual(result["lift_frequency"], 0)
    self.assertEqual(result["personal_headway_s"], 2)
    p["rx_ns"] += 100*MS
    p["shadow"]["road_type"] = "controlled_access"
    self.assertIsNone(pr.update(p, [20, None, 0, 0])["personal_headway_s"])
    p["rx_ns"] += 100*MS
    p["driver"]["mode"] = "assisted"
    self.assertFalse(pr.update(p, [20, None, 0, 0]))
    self.assertFalse(pr.pending)

  def test_launch(self):
    pr = DriverProfile()
    for i in range(1, 37):
      stopped = i < 14
      p = packet(i)
      p.update(driver=dict(mode="stopped" if stopped else "manual", v=0 if stopped else 1, a=.7, brake=False),
               shadow=dict(status="shadow", road_type="class_3"))
      result = pr.update(p, [5, None, 1, 0])
      if i == 14:
        self.assertEqual(result["launch_bin"], 0)
        self.assertIsNone(result["personal_a"])
    self.assertEqual(list(pr.launches[3]), [.7])
