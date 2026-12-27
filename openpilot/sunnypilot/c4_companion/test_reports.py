import hashlib
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
import zipfile

import zstandard

from openpilot.cereal import log
from openpilot.sunnypilot.c4_companion import maintenance as mt, reports
from openpilot.sunnypilot.c4_companion import test_companion as harness


def frame(name, sec):
  e = log.Event.new_message(logMonoTime=int(1e9*sec), valid=True)
  e.init(name)
  if name == "carState":
    e.carState.vEgo = 11
    e.carState.aEgo = -4
  elif name == "gpsLocationExternal":
    e.gpsLocationExternal.latitude = 31.123456
  elif name == "sentinel":
    e.sentinel.type = "endOfSegment"
  return e.to_bytes()


class TestReports(unittest.TestCase):
  request = harness.CompanionTest.request

  def setUp(self):
    harness.CompanionTest.setUp(self)
    self.s.REPORTS = reports.Reports(self.root / "cache")
    self.seg = self.root / (self.route+"--0")
    self.seg.mkdir()
    self.body = dict(route=self.route, mode="full", start=0, end=0)
    data = b"".join(frame(k,i*.5+10) for i,k in enumerate(("carState","gpsLocationExternal","thumbnail","carState","sentinel")))
    for name in ("qlog.zst","rlog.zst"):
      (self.seg / name).write_bytes(zstandard.ZstdCompressor().compress(data))

  def job(self, mode):
    with patch.object(mt,"system_info",return_value={}), patch.object(mt,"settings",return_value={"progress":{}}):
      code, reply = self.request("logs/export",dict(self.body, mode=mode))
    self.assertEqual(code,200,reply)
    key = json.loads(reply.split(b"\r\n\r\n")[1])["id"]
    for _ in range(100):
      result = json.loads(self.request("logs/status?id="+key)[1].split(b"\r\n\r\n")[1])
      if result["state"] != "working":
        return key,result
      time.sleep(.01)
    self.fail("timeout")

  def test_route_without_camera_and_fault(self):
    result = self.request("logs/routes")[1]
    self.assertIn(self.route.encode(),result)
    code,reply = self.request("logs/segment?route="+self.route+"&index=0")
    self.assertEqual(code,200,reply)
    obj = json.loads(reply.split(b"\r\n\r\n")[1])
    self.assertTrue(obj["complete"])
    self.assertEqual(obj["peak"],39.6)
    self.assertEqual(obj["events"][0]["kind"],"较强减速")

  def test_filtered_zip_and_range(self):
    with patch.object(reports,"DATA",self.root):
      shadow = self.root / "road_speed_shadow"
      shadow.mkdir()
      (shadow/f"review-{self.route}-123.jsonl").write_text('{"ns":10500000000,"kph":45,"latitude":31.1}\n{"ns":99999999999,"kph":99}\n')
      key,job = self.job("full")
    self.assertEqual(job["state"],"ready",job)
    url = "logs/file?id="+key
    code,reply = self.request(url)
    self.assertEqual(code,200)
    data = reply.split(b"\r\n\r\n")[1]
    self.assertEqual(hashlib.sha256(data).hexdigest(),job["sha256"])
    with zipfile.ZipFile(io.BytesIO(data)) as z:
      self.assertIsNone(z.testzip())
      self.assertEqual(json.loads(z.read("driving/shadow.jsonl")),dict(ns=10500000000,kph=45))
      for name in ("qlog","rlog"):
        content = zstandard.ZstdDecompressor().stream_reader(z.read("segments/000/"+name+".zst")).read()
        self.assertEqual([e.which() for e in log.Event.read_multiple_bytes(content)],["carState","carState"])
    status,chunk = self.request(url,extra="Range: bytes=-128\r\n")
    self.assertEqual(status,206)
    self.assertEqual(chunk.split(b"\r\n\r\n")[1],data[-128:])
    self.s._IGNITION = (self.s._now(),True)
    self.assertEqual(self.request(url)[0],423)

  def test_expire_archive(self):
    key, _ = self.job("quick")
    manager = self.s.REPORTS
    path = manager.cache / (key + ".zip")
    manager.expire()
    self.assertTrue(path.exists())
    manager.expiry = 0
    manager.expire()
    self.assertFalse(path.exists())
    with self.assertRaises(ValueError):
      manager.status(key)

  def test_streaming_logger_window(self):
    path = self.seg / "qlog.zst"
    with path.open("wb") as f, zstandard.ZstdCompressor(level=1).stream_writer(f) as writer:
      writer.write(frame("carState", 10))
      writer.write(frame("sentinel", 11))
    self.assertGreater(zstandard.get_frame_parameters(path.read_bytes()).window_size, 32768)
    self.assertTrue(reports.inspect_segment(path, lambda: None)["complete"])

  def test_partial_logs(self):
    (self.seg / "qlog.zst").write_bytes(b"bad")
    self.body["end"] = 2
    _,job = self.job("quick")
    self.assertIn("2",job["missing"])
    self.assertIn("0/qlog incomplete",job["missing"])

  def test_reject_active_locked_and_symlinks(self):
    self.s.CompanionHandler.params.get.return_value = self.route
    self.assertNotIn(self.route.encode(),self.request("logs/routes")[1])
    self.s.CompanionHandler.params.get.return_value = None
    lock = self.seg / "rlog.lock"
    lock.touch()
    self.assertFalse(reports.segments(self.root,""))
    lock.unlink()
    (self.root / (self.route+"--1")).symlink_to(self.seg)
    self.assertEqual(len(reports.segments(self.root,"")[self.route]),1)
    for name in ("../",None,"",self.route+"/x"):
      with self.assertRaises(ValueError):
        self.s.REPORTS.start(self.root,"",dict(self.body,route=name),lambda: True,{})
    self.assertEqual(self.request("logs/file?id=../")[0],422)

  def test_interruption(self):
    self.s.REPORTS.start(self.root,"",self.body,lambda: False,{})
    for _ in range(100):
      if self.s.REPORTS.job.get("state")=="failed":
        break
      time.sleep(.01)
    self.assertEqual(self.s.REPORTS.job.get("state"),"failed")
    self.assertFalse(list(self.root.glob("cache/*.zip")))

  def test_gps_lease(self):
    s = mt.Instruments()
    with patch.object(mt,"LEASE", self.root/"lease"), patch.object(mt.time,"monotonic",return_value=100.):
      s.renew(100)
      self.assertTrue(mt.gps_requested())
      with patch.object(mt.time,"monotonic",return_value=106.):
        self.assertFalse(mt.gps_requested())
      s.stop("interrupted")
      self.assertFalse(mt.gps_requested())
    for val in (1,True,"60",1200):
      with self.assertRaises(ValueError):
        s.request(val,lambda:True)
    with self.assertRaises(ValueError):
      s.request(60,lambda:False)

  def test_no_p4_and_offroad_gate(self):
    self.assertEqual(self.request("gps")[0],200)
    self.assertEqual(self.request("driving")[0],200)
    self.assertEqual(self.request("config",{"p4_enabled":"false"})[0],400)
    self.s._IGNITION=(self.s._now(),True)
    self.s._CAR_PARKED=(self.s._now(),True)
    for path in ("logs/export","software","gps","driving","backup","system/reboot"):
      self.assertEqual(self.request(path,{"confirm":True})[0],423)

  def test_only_stock_and_preserve_guards(self):
    from openpilot.system.hardware import road_speed_control as road, driving_learning as learning
    with patch.object(road,"CONFIG",self.root/"speed.json"), patch.object(road,"SHADOW_DISABLED",self.root/"disabled"), patch.object(learning,"ROOT",self.root):
      body = dict(speed=road.DEFAULTS.copy(), learning=True, shadow=True)
      result = mt.apply_settings(body)
      self.assertEqual(result["speed"]["source"],3)
      for k,v in (("source",1),("offset",11),("mode",True),("protect",False),("manual",False)):
        with self.assertRaises(ValueError):
          mt.apply_settings(dict(body,speed={**body["speed"],k:v}))
