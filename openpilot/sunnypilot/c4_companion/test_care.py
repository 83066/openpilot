import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.sunnypilot.c4_companion import care, test_companion as harness


class TestCare(unittest.TestCase):
  request = harness.CompanionTest.request

  def setUp(self):
    harness.CompanionTest.setUp(self)
    self.seg = self.root / (self.route + "--0")
    self.seg.mkdir()
    self.file = self.create(self.seg / "fcamera.hevc")
    self.s.FAULTS = self.s.TOOLS.faults = care.Faults(self.root / "faults.json")

  def create(self, path):
    path.write_bytes(b"test")
    os.utime(path, (time.time()-180,)*2)
    return path

  def api(self, path="storage", data=None, expect=200):
    status, raw = self.request(path, data)
    self.assertEqual(status, expect, raw[:256])
    return json.loads(raw.split(b"\r\n\r\n")[1])

  def clear(self, plan, expect=200, group="video"):
    return self.api("storage/clear", dict(group=group, token=plan["token"]), expect)

  def test_selective_cleanup(self):
    log = self.create(self.seg / "rlog.zst")
    extra = self.create(self.seg / "other.hevc")
    preview = self.create(self.seg / "qcamera.ts")
    new = self.seg / "dcamera.hevc"
    new.touch()
    (self.seg / "ecamera.hevc").symlink_to(log)
    plan = self.api()
    self.assertEqual(plan["video"], dict(count=2, size=8))
    self.assertEqual(self.clear(plan)["removed"], 2)
    self.assertTrue(all(p.exists() for p in (log, extra, new)))
    self.assertFalse(self.file.exists() or preview.exists())
    self.clear(plan, 400)

  def test_late_lock(self):
    plan = self.api()
    other = self.root / (self.route+"--1")
    other.mkdir()
    (other / "rlog.lock").touch()
    self.assertEqual(self.clear(plan)["removed"], 0)
    self.assertTrue(self.file.exists())

  def test_switch_route(self):
    plan = self.api()
    self.s.CompanionHandler.params.get.return_value = self.route
    self.assertEqual(self.clear(plan)["removed"], 0)

  def test_ignition_and_expiry(self):
    plan = self.api()
    self.s._IGNITION = (self.s._now(), True)
    self.clear(plan, 423)
    self.s._IGNITION = (self.s._now(), False)
    self.s.STORAGE.until = 0
    self.clear(plan, 400)
    self.assertTrue(self.file.exists())

  def test_cache_only(self):
    self.s.MP4_CACHE_DIR.mkdir()
    clip = self.create(self.s.MP4_CACHE_DIR / "segment.mp4")
    plan = self.api()
    self.clear(plan, 400, "../")
    self.clear(plan, group="cache")
    self.assertTrue(self.file.exists())
    self.assertFalse(clip.exists())

  def test_preserve(self):
    with patch.object(care.os, "getxattr", create=True, return_value=b"1"):
      self.assertEqual(self.api()["video"]["count"], 0)

  def test_replacement(self):
    plan = self.api()
    self.file.write_bytes(b"replacement")
    self.assertEqual(self.clear(plan)["skipped"], 1)
    self.assertTrue(self.file.exists())

  def test_guard_each_file(self):
    storage = self.s.STORAGE
    extra = self.create(self.seg / "dcamera.hevc")
    plan = self.api()
    def guard():
      if not self.file.exists():
        raise PermissionError
    with self.assertRaises(PermissionError):
      storage.run(self.root, self.s.MP4_CACHE_DIR, lambda:"", guard, dict(group="video", token=plan["token"]))
    self.assertTrue(extra.exists())

  def test_fault_restart(self):
    text = json.dumps(dict(levelnum=40, filename="/secret/modeld.py", lineno=120,
                           msg="RuntimeError user=secret libusb -7"))
    for _ in range(20):
      self.s.TOOLS.observe(text)
    faults = self.s.FAULTS
    faults.flush()
    self.assertNotIn("secret", faults.path.read_text())
    row = care.Faults(faults.path).snapshot()[0]
    self.assertEqual(row["count"], 20)
    self.assertIn("modeld.py:120", row["detail"])
    with patch.object(self.s.maintenance, "system_info", return_value={}):
      self.assertEqual(self.api("faults")["events"], [row])
    self.assertIsNone(care.identify('{"levelnum":20,"msg":"libusb initialized"}'))

  def test_status_and_network(self):
    self.assertIsNone(care.identify('{"msg":"STATUS_PACKET","fault":"noError"}'))
    self.assertIsNone(care.identify('{"msg":"noError","levelnum":20}'))
    self.assertEqual(care.identify("NameResolutionError")[0], "网络域名解析失败")
    self.assertEqual(care.identify("WebSocketAddressException")[0], "WebSocket 地址解析失败")

  def test_bounded(self):
    f = self.s.FAULTS
    for i in range(300):
      f.add(str(i), "测"*128)
    f.flush()
    self.assertLessEqual(f.path.stat().st_size, 65536)
    self.assertEqual(len(f.snapshot()), 80)
    self.assertEqual(f.snapshot()[0]["kind"], "299")
