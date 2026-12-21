"""Offline companion tests with stubbed vehicle dependencies and a real HTTP handler."""
import importlib.util
import io
import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from openpilot.sunnypilot.c4_companion.access import Access, PairingDisplay, byte_range
from openpilot.sunnypilot.c4_companion.diagnostics import Diagnostics


def load_server():
  spec = importlib.util.spec_from_file_location("offline_companion", Path(__file__).with_name("server.py"))
  module = importlib.util.module_from_spec(spec)
  modules = ["cereal", "common.hardware.hw", "common.hardware.usb", "common.params", "common.swaglog",
             "selfdrive.controls.lib", "sunnypilot.models.fetcher", "sunnypilot.models.helpers"]
  with patch.dict(sys.modules, {"openpilot." + n: Mock() for n in modules}):
    spec.loader.exec_module(module)
  return module


class CompanionTest(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)
    self.s = s = load_server()
    s.REALDATA_DIR = self.root
    s.MP4_CACHE_DIR = self.root / "clips"
    s.ACCESS = Access(self.root, self.root / "pin")
    s.ACCESS.issue()
    self.cookie = "c4key=" + s.ACCESS.pair(s.ACCESS.pin)
    s.CompanionHandler.params.get_bool.return_value = True
    s.CompanionHandler.params.get.return_value = None
    s._STATE = s._IGNITION = (s._now(), False)
    s._DEMAND = time.monotonic() + 5
    s._READY.set()
    s._SNAPSHOT = {"ts": time.time(), "gpu": {"online": False}}
    self.route = "000000ab--1234567890"

  def request(self, path, body=None, cookie=True, extra=""):
    raw = json.dumps(body).encode() if body is not None else b""
    method = "POST" if raw else "GET"
    headers = f"Host: localhost\r\nContent-Type: application/json\r\nContent-Length: {len(raw)}\r\nConnection: close\r\n"
    if cookie:
      headers += "Cookie: " + self.cookie + "\r\n"
    req = (f"{method} /api/{path} HTTP/1.1\r\n" + headers + extra + "\r\n").encode() + raw
    sock = Mock()
    sock.makefile.return_value = io.BytesIO(req)
    output = io.BytesIO()
    sock.sendall.side_effect = output.write
    self.s.CompanionHandler(sock, ("localhost", 0), None)
    result = output.getvalue()
    return int(result.split()[1]), result

  def test_auth(self):
    self.assertEqual(self.request("status", cookie=False)[0], 401)
    self.assertEqual(self.request("pair/start", {}, False)[0], 200)
    pin = self.s.ACCESS.pin
    self.assertIn(b"Set-Cookie: c4key=", self.request("pair", {"code": pin}, False)[1])
    self.assertEqual(self.request("pair", {"code": pin}, False)[0], 403)
    self.assertEqual(self.request("unpair", {})[0], 200)
    self.assertEqual(self.request("status")[0], 401)

  def test_pair_display(self):
    s = self.s
    display = PairingDisplay(s.ACCESS.pin_file)
    now = s._now()
    with patch.object(s, "_now", return_value=now), patch("time.monotonic", return_value=100.), patch("secrets.randbelow", return_value=72):
      status, response = self.request("pair/start", {}, False)
      self.assertEqual(status, 200)
      self.assertNotIn(b"000072", response)
      display.poll(100., True)
      self.assertEqual(display.request[0], "000072")
      self.assertEqual(s.ACCESS.pin_file.stat().st_mode & 0o777, 0o600)
      self.assertEqual(self.request("pair", {"code": "000073"}, False)[0], 403)
      first = display.request
      s.ACCESS.pin_file.unlink()
      self.assertEqual(self.request("pair/start", {}, False)[0], 200)
      display.poll(101., True)
      self.assertEqual(display.request[0], first[0])
      self.assertEqual(s.ACCESS.attempts, 4)
      display.poll(102., False)
      self.assertIsNone(display.request)
      self.assertEqual(self.request("pair", {"code": first[0]}, False)[0], 200)
      display.poll(103., True)
      self.assertIsNone(display.request)

  def test_pair_expiry(self):
    s = self.s
    display = PairingDisplay(s.ACCESS.pin_file)
    with patch.object(s, "_now", return_value=s._now()), patch("time.monotonic", return_value=100.) as clock:
      self.assertEqual(self.request("pair/start", {}, False)[0], 200)
      code = s.ACCESS.pin
      clock.return_value = 180.
      status, response = self.request("pair/start", {}, False)
      self.assertEqual(status, 200)
      self.assertEqual(json.loads(response.split(b"\r\n\r\n")[1])["expires_in"], 10)
      display.poll(180., True)
      self.assertEqual(display.request[0], code)
      clock.return_value = 190.
      display.poll(190., True)
      self.assertIsNone(display.request)
      self.assertEqual(self.request("pair", {"code": code}, False)[0], 403)

  def test_pair_after_suspend(self):
    s = self.s
    with patch.object(s, "_now", return_value=125.), patch("time.monotonic", return_value=100.):
      s._IGNITION = (124.95, False)
      s._STATE = (s._device_state_time(99_950_000_000), False)
      self.assertEqual(self.request("pair/start", {}, False)[0], 200)
      for source in (97_000_000_000, 101_000_000_000):
        s._STATE = (s._device_state_time(source), False)
        self.assertEqual(self.request("pair/start", {}, False)[0], 423)
      s._STATE = (124.95, False)
      for ignition in (True, None):
        s._IGNITION = (124.95, ignition)
        self.assertEqual(self.request("pair/start", {}, False)[0], 423)

  def test_lockout(self):
    a = self.s.ACCESS
    a.issue()
    for _ in range(5):
      with self.assertRaises(PermissionError):
        a.pair("bad")
    with self.assertRaises(PermissionError):
      a.issue()

  def test_driving(self):
    s = self.s
    s._STATE = (s._now(), True)
    self.assertEqual(self.request("status")[0], 423)
    s._STATE = (s._now(), False)
    self.assertEqual(self.request("drive_sync", {"enabled": True})[0], 200)
    self.assertTrue(Access(self.root).sync)
    s._STATE = (s._now(), True)
    for path in ("status", "gpu"):
      self.assertEqual(self.request(path)[0], 200)
    for path in ("config", "dashcam/routes", "models"):
      self.assertEqual(self.request(path)[0], 423)
    for path in ("config", "system/reboot", "system/onroad_cycle", "models/select", "models/delete",
                 "dashcam/delete_route", "pair/start", "drive_sync"):
      self.assertEqual(self.request(path, {"confirm": True})[0], 423)

  def test_stale(self):
    self.s._IGNITION = (self.s._now(), True)
    self.assertFalse(self.s._parked())
    self.s._IGNITION = (self.s._now() - 2, False)
    self.assertFalse(self.s._parked())
    self.s._IGNITION = (self.s._now(), False)
    self.s._STATE = (self.s._now() - 3, False)
    self.assertEqual(self.request("config", {})[0], 423)

  def test_delete(self):
    d = self.root / (self.route + "--0")
    d.mkdir()
    self.s.CompanionHandler.params.get.return_value = self.route.encode()
    with self.assertRaises(PermissionError):
      self.s._delete_route(self.route)
    self.s.CompanionHandler.params.get.return_value = None
    (d / "rlog.lock").touch()
    with self.assertRaises(PermissionError):
      self.s._delete_route(self.route)
    self.assertTrue(d.exists())

  def test_range(self):
    d = self.root / (self.route + "--0")
    d.mkdir()
    (d / "qcamera.ts").write_bytes(b"0123456789")
    path = f"dashcam/raw/{d.name}/qcamera.ts"
    code, data = self.request(path, extra="Range: bytes=-3\r\n")
    self.assertEqual(code, 206)
    self.assertTrue(data.endswith(b"\r\n\r\n789"))
    self.assertEqual(self.request(path, extra="Range: bytes=-0\r\n")[0], 416)
    self.assertEqual(byte_range("bytes=4-", 10), (4, 9))
    self.assertEqual(byte_range("bytes=-11", 10), (0, 9))

  def test_interrupted_transfer(self):
    d = self.root / (self.route + "--0")
    d.mkdir()
    (d / "qcamera.ts").write_bytes(b"x" * 524288)
    with patch.object(self.s, "_parked", side_effect=[True, True, True, False]):
      _, data = self.request(f"dashcam/raw/{d.name}/qcamera.ts")
    self.assertEqual(len(data.split(b"\r\n\r\n")[1]), 262144)

  def test_segments(self):
    for idx in [0, 2]:
      d = self.root / f"{self.route}--{idx}"
      d.mkdir()
      (d / "fcamera.hevc").touch()
    with patch.object(self.s, "mux_hevc_clip_to_mp4") as mux:
      self.s._get_or_mux_clip(self.route, "fcamera", 0, 0, 60)
      self.assertEqual(len(mux.call_args.args[0]), 1)
      for start, dur in [(0, 180), (1, 120), (2, 120)]:
        with self.assertRaises(FileNotFoundError):
          self.s._get_or_mux_clip(self.route, "fcamera", start, 0, dur)
      self.assertEqual(mux.call_count, 1)

  def test_telemetry(self):
    s = self.s
    s._TELEM_CACHE.update(model_exec_ms=42, exec_ts=s._now()-3, c4_fan_rpm=700, fan_ts=s._now()-6)
    with patch("builtins.open", side_effect=FileNotFoundError):
      g = s._read_gpu_telemetry(s.CompanionHandler.params, None)
    self.assertFalse(g["online"])
    for field in ("vram_total_gb", "model_exec_ms", "c4_fan_rpm"):
      self.assertIsNone(g[field])

  def test_smu_age(self):
    s = self.s
    s._USB = {"present": True}
    for age, online in [(10, True), (16, False), (-2, False)]:
      files = [io.StringIO("{}"), io.StringIO(json.dumps({"ts": time.time()-age, "temp_c": 55}))]
      with patch("builtins.open", side_effect=files):
        g = s._read_gpu_telemetry(s.CompanionHandler.params, None)
      self.assertEqual(g["online"], online)
      self.assertEqual(g["temp_c"], 55 if online else None)

  def test_cache(self):
    with patch.object(self.s, "_scan_routes", return_value=[]) as scan:
      self.s._list_routes()
      self.s._list_routes()
      self.assertEqual(scan.call_count, 1)
      self.s._ROUTES["ts"] -= 16
      self.s._list_routes()
      self.assertEqual(scan.call_count, 2)

  def test_reboot_rechecks(self):
    with patch.object(self.s.threading, "Timer") as timer, patch.object(self.s.subprocess, "run") as run:
      self.assertEqual(self.request("system/reboot", {"confirm": True})[0], 200)
      self.s._STATE = (self.s._now(), True)
      timer.call_args.args[1]()
      run.assert_not_called()

  def test_incident(self):
    d = Diagnostics(self.root)
    now = time.time()
    status = {"ts": now-5, "active_big_model": "A", "chestnut_active_raw": True,
              "gpu": {"temp_c": 60, "power_w": 42, "model_exec_ms": 22, "online": True}}
    d.link({"present": True})
    d.sample(status, {"present": True})
    d.observe("big model failed, fall back to small libusb -7")
    d.observe("chestnut load failed usb error -71")
    for kind in ["timeout", "fallback", "load_failed", "usb_error"]:
      self.assertEqual(d.counts[kind], 1)
    d.link({"present": False})
    d.sample(dict(status, ts=now), {"present": False})
    d.sample(dict(status, ts=now+31), {"present": False})
    self.assertEqual(d.counts["disconnect"], 1)
    self.assertEqual(len(json.loads(next(self.root.glob("gpu-*.json")).read_text())["samples"]), 3)


if __name__ == "__main__":
  unittest.main()
