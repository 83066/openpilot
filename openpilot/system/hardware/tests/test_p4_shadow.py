import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.system.hardware import p4_diag
from openpilot.system.hardware.p4_shadow import MS, Shadow, vision_check
from openpilot.tools.p4_shadow_replay import replay


def packet(i=1, rear=70):
  r = {"boot": 1}
  for side, cm in (("front", 500), ("rear", rear)):
    r.update({side+"_frames": i, side+"_valid": [True]*6, side+"_raw": [cm]*6})
  return {"rx_ns": i*100*MS, "fresh": dict(udp=True, front=True, rear=True),
          "radar": r, "duplicate_or_late": False, "ip": "192.168.43.131", "gap": 0}


class TestP4Shadow(unittest.TestCase):
  def setUp(self):
    self.s = Shadow()
    self.cs = [3, False, False, False, False]
    self.model = [-1.6, 1.6, -2, 2, .9, .9, .2, .2, "off"]

  def test_causal(self):
    self.s.add("carState", 10, self.cs)
    self.s.add("carState", 20, None)
    self.assertEqual(self.s.at("carState", 19)[0], self.cs)
    self.assertIsNone(self.s.at("carState", 20)[0])
    self.assertIsNone(self.s.at("carState", 9)[0])

  def test_space(self):
    for i in range(1, 4):
      self.s.add("carState", i*100*MS, self.cs)
      p = packet(i)
      if i == 3:
        p["gap"] = 1
      out = self.s.evaluate(p)
      self.assertEqual(out["rear_only_ms"], 100 if i == 2 else 0)
    p = packet(4)
    p["radar"]["rear_valid"][2] = False
    self.assertEqual(self.s.evaluate(p)["space"], "unknown")
    p = packet(5)
    p["fresh"]["rear"] = False
    self.assertEqual(self.s.evaluate(p)["space"], "unknown")

  def test_conflict(self):
    f = [60]+[500]*5
    self.assertEqual(vision_check(f, self.cs, self.model), "no_near_conflict")
    self.model[7] = 1.1
    self.assertEqual(vision_check(f, self.cs, self.model), "unknown")
    self.model[1] = 1.2
    self.assertEqual(vision_check(f, self.cs, self.model), "conflict")
    self.cs[2] = True
    self.assertEqual(vision_check(f, self.cs, self.model), "blindspot")
    self.model[2] = -1
    self.assertEqual(vision_check(f[::-1], self.cs, self.model), "conflict")

  def test_chassis(self):
    self.s.chassis(1, [{"id": "0x5d9", "mux": 4, "values": {"leadTargetDx": 7, "secondLeadTargetDx": 30}},
                       {"id": "0x5d9", "mux": 0, "values": {"alcState": 0}},
                       {"id": "0x238", "values": {"UI_gpsRoadMatch": 0, "UI_roadClass": 2}}])
    self.s.add("radarState", 1, [7.1, 7.1])
    row = self.s.evaluate(packet())
    self.assertEqual(row["second"], "op_near_first")
    self.assertIsNone(row["road_class"])
    self.assertIsNone(self.s.at("0x5d9", 1001*MS)[0])
    self.s.chassis(105*MS, [{"id": "0x5d9", "mux": 4, "error": "stale"}])
    self.assertIsNone(self.s.at("0x5d9", 110*MS)[0])

  def test_replay(self):
    f = [{"id": "0x239", "values": dict(DAS_leftLaneExists=1, DAS_rightLaneExists=1,
                                          DAS_virtualLaneViewRange=22, DAS_virtualLaneWidth=4)},
         {"id": "0x399", "values": {"DAS_autoLaneChangeState": 1}},
         {"id": "0x247", "values": {"laneChangeState": 7}}]
    output = list(replay([packet(), {"rx_ns": 2, "frames": f}], [(1, "carState", self.cs), (1, "modelV2", self.model)]))
    self.assertEqual(output[0][1]["lane_check"], "disagree")
    self.assertEqual(output[0][1]["change_pair"], "op_idle")

  def test_road_and_change(self):
    self.s.add("carState", 1, self.cs)
    self.s.add("modelV2", 1, self.model)
    self.s.add("0x238", 1, dict(UI_gpsRoadMatch=1, UI_roadClass=3, UI_controlledAccess=1))
    self.s.add("0x247", 1, dict(laneChangeState=7))
    self.s.add("0x399", 1, dict(DAS_autoLaneChangeState=9))
    self.s.add("0x24a", 1, dict(DAS_behaviorType=3))
    row = self.s.evaluate(packet())
    self.assertEqual(row["road_type"], "controlled_access")
    self.assertEqual(row["change_check"], "oem_direction_disagreement")
    self.assertEqual(self.s.evaluate(packet(12))["road_type"], "unknown")

  def test_trace(self):
    r = SimpleNamespace(front_frame=23, front_center_min_cm=38, front_corner_min_cm=150, _center_close_frames=2,
                        shadow_center_confirmed=True, shadow_near_pair=False)
    for first, hybrid, expected in [(0,False,"center"),(-2.8,False,"other"),(-3,False,"other"),(0,True,"hybrid_override")]:
      with patch.object(p4_diag, "mirror") as send:
        p4_diag.brake_trace(r, [(first,), (-1,), (-2.8,)], True, True, hybrid, min(first,-2.8), 88)
        buf = p4_diag.HEADER.pack(100, 0, bytes(4)) + send.call_args.args[0]
        trace = p4_diag.Tracker().packet(buf)[0]["brake"]
        self.assertEqual(trace["selected"], expected)
        self.assertTrue(trace["shadow_center_confirmed"])
        self.assertFalse(trace["shadow_near_pair"])
        self.assertEqual(trace.get("shadow_min_a"), -1 if expected == "center" else None)

  def test_launch_trace(self):
    with patch.object(p4_diag, "mirror") as send:
      p4_diag.launch_trace(99, SimpleNamespace(front_frame=45), False, True, True, False,
                           False, "lead1", .07, False, .46, False, False, model_stop=True, reason="p4", wait_s=.1234)
      buf = p4_diag.HEADER.pack(100, 0, bytes(4)) + send.call_args.args[0]
      row = p4_diag.Tracker().packet(buf)[0]
      self.assertEqual(row["event"], "p4_launch")
      self.assertTrue(row["launch"]["blocked"])
      self.assertFalse(row["launch"]["single"])
      self.assertEqual(row["launch"]["mpc_a"], .07)
      self.assertEqual(row["launch"]["green_block"], "p4")
      self.assertTrue(row["launch"]["model_stop"])
      self.assertEqual(row["launch"]["wait_s"], .123)
