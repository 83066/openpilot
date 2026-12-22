"""Offline companion tests with stubbed vehicle dependencies and a real HTTP handler."""
import hashlib
import importlib.util
import io
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from openpilot.sunnypilot.c4_companion.access import Access, PairingDisplay, byte_range
from openpilot.sunnypilot.c4_companion.diagnostics import Diagnostics
from openpilot.sunnypilot.models import model_files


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
    s.get_selected_bundle.return_value = None
    s._bundle_artifacts.side_effect = lambda bundle: [
      (m.artifact.fileName, m.artifact.downloadUri.sha256) for m in bundle.models if getattr(m.artifact, "downloadUri", None)]
    s._STATE = s._IGNITION = (s._now(), False)
    s._CAR_PARKED = (0., None)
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

  def test_direct_lan_access_without_pairing(self):
    self.assertEqual(self.request("status", cookie=False)[0], 200)
    self.assertEqual(self.request("pair/start", {}, False)[0], 200)
    self.assertFalse(self.s.ACCESS.pin_file.exists())
    self.assertEqual(self.request("pair", {"code": "000000"}, False)[0], 200)
    self.assertEqual(self.request("unpair", {}, False)[0], 200)
    self.assertEqual(self.request("status", cookie=False)[0], 200)

  def test_tesla_park_gear_allows_access_while_awake(self):
    s = self.s
    now = s._now()
    s._IGNITION = (now, True)
    s._STATE = (now, True)
    s._CAR_PARKED = (now, True)
    self.assertTrue(s._parked())
    self.assertEqual(self.request("status", cookie=False)[0], 200)
    self.assertEqual(self.request("dashcam/routes", cookie=False)[0], 200)
    # Shifting out of Park locks writes and dashcam immediately.
    s._CAR_PARKED = (now, False)
    self.assertFalse(s._parked())
    self.assertEqual(self.request("dashcam/routes", cookie=False)[0], 423)
    self.assertEqual(self.request("config", {}, False)[0], 423)
    # Stale Park reading also locks access.
    s._CAR_PARKED = (now - 3.0, True)
    self.assertFalse(s._parked())

  def test_models_require_offroad_even_in_tesla_park(self):
    s = self.s
    now = s._now()
    s._IGNITION = (now, True)
    s._STATE = (now, True)
    s._CAR_PARKED = (now, True)
    s.CompanionHandler.params.get_bool.side_effect = lambda key: key != "IsOffroad"
    self.assertTrue(s._parked())
    self.assertEqual(self.request("models", cookie=False)[0], 200)
    self.assertEqual(self.request("models/select", {"source": "chestnut", "ref": "abc"}, False)[0], 400)
    self.assertEqual(self.request("models/delete", {"source": "chestnut", "file_name": "a.pkl"}, False)[0], 400)
    s._STATE = (now, False)
    s.CompanionHandler.params.get_bool.side_effect = None
    s.CompanionHandler.params.get_bool.return_value = True
    for ignition, error in ((True, "请熄火后再管理模型"), (False, "model catalog not cached")):
      s._IGNITION = (now, ignition)
      with self.assertRaises(ValueError) as raised:
        s._select_model(s.CompanionHandler.params, "chestnut", "abc")
      self.assertEqual(str(raised.exception), error)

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
                 "dashcam/delete_route", "drive_sync"):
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

  def test_select_model_validates_all_artifacts_and_refreshes_runner(self):
    from types import SimpleNamespace
    s = self.s
    model_dir = self.root / "models"
    model_dir.mkdir()
    (model_dir / "a.pkl").write_bytes(b"ok")
    target = SimpleNamespace(
      ref="big-a",
      displayName="Big A",
      models=[
        SimpleNamespace(artifact=SimpleNamespace(fileName=name, downloadUri=SimpleNamespace(sha256=hashlib.sha256(b"ok").hexdigest())))
        for name in ("a.pkl", "b.pkl")
      ],
      to_dict=lambda: {"ref": "big-a"},
    )
    params = Mock()
    params.get.side_effect = lambda k: {"bundles": []} if "ModelsCache" in k else None
    params.get_bool.return_value = True
    s.CompanionHandler.params = params
    with patch.object(s, "ACTIVE_BUNDLE_KEYS", {"chestnut": "ModelManager_ActiveBundleChestnut", "qcom": "ModelManager_ActiveBundle"}), \
         patch.object(s.Paths, "model_root", return_value=str(model_dir)), \
         patch.object(s.ModelParser, "parse_models", return_value=[target]), \
         patch.object(s, "record_manual_choice") as snap, \
         patch.object(s, "get_active_model_runner") as refresh:
      # Missing second artifact -> queues download instead of switching to broken bundle.
      res = s._select_model(params, "chestnut", "big-a")
      self.assertFalse(res["switched"])
      self.assertTrue(res["downloading"])
      snap.assert_not_called()
      refresh.assert_not_called()

      # Both artifacts present & valid -> switches, records manual choice, and refreshes runner cache.
      (model_dir / "b.pkl").write_bytes(b"ok")
      res2 = s._select_model(params, "chestnut", "big-a")
      self.assertTrue(res2["switched"])
      snap.assert_called_once_with(params, "chestnut", model_root=str(model_dir))
      refresh.assert_called_once_with(params, force_check=True)

  def test_delete_model_protects_secondary_cross_source_and_downloading(self):
    from types import SimpleNamespace
    s = self.s
    model_dir = self.root / "models"
    model_dir.mkdir()
    for name in ("big_main.pkl", "big_aux.pkl", "small_dl.onnx", "unused.pkl"):
      (model_dir / name).write_bytes(b"1234")
    big_active = SimpleNamespace(models=[
      SimpleNamespace(artifact=SimpleNamespace(fileName="big_main.pkl")),
      SimpleNamespace(artifact=SimpleNamespace(fileName="big_aux.pkl")),
    ])
    params = Mock()
    params.get_bool.return_value = True
    params.get.side_effect = lambda k: (
      "dl-ref" if k == "ModelManager_DownloadRef" else
      {"bundles": [{"ref": "dl-ref", "models": [{"artifact": {"file_name": "small_dl.onnx"}}]}]}
      if k == "ModelManager_ModelsCache" else None
    )
    s.CompanionHandler.params = params
    with patch.object(s.Paths, "model_root", return_value=str(model_dir)), \
         patch.object(s, "get_selected_bundle", side_effect=lambda _p, src: big_active if src == "chestnut" else None), \
         patch.object(s, "forget_file") as forget:
      for protected in ("big_aux.pkl", "big_main.pkl", "small_dl.onnx"):
        with self.assertRaises(ValueError):
          s._delete_model(params, "qcom", protected)
      res = s._delete_model(params, "chestnut", "unused.pkl")
      self.assertTrue(res["ok"])
      self.assertFalse((model_dir / "unused.pkl").exists())
      forget.assert_called_once_with("unused.pkl")

  def _select_setup(self, content=b"ok"):
    import hashlib
    from types import SimpleNamespace
    s = self.s
    root = self.root / "models"
    root.mkdir()
    (root / "a.pkl").write_bytes(content)
    uri = SimpleNamespace(sha256=hashlib.sha256(b"ok").hexdigest())
    target = SimpleNamespace(ref="a", displayName="A", to_dict=lambda: {"ref": "a"},
                             models=[SimpleNamespace(artifact=SimpleNamespace(fileName="a.pkl", downloadUri=uri))])
    params = Mock()
    params.get.side_effect = lambda k: {"bundles": []} if "ModelsCache" in k else None
    params.get_bool.return_value = True
    s.CompanionHandler.params = params
    for p in (patch.object(s.Paths, "model_root", return_value=str(root)), patch.object(s.ModelParser, "parse_models", return_value=[target]),
              patch.object(s, "record_manual_choice"), patch.object(s, "get_active_model_runner")):
      p.start()
      self.addCleanup(p.stop)
    return params, root

  def test_the_list_tells_the_states_of_a_model_apart(self):
    from types import SimpleNamespace
    s = self.s
    root = self.root / "models"
    root.mkdir()
    good = hashlib.sha256(b"ok").hexdigest()
    for name in ("ok", "slot", "bad", "new"):
      (root / f"{name}.pkl").write_bytes(b"no" if name == "bad" else b"ok")
    refs = ("ok", "slot", "bad", "new", "absent", "coming")
    catalog = {"bundles": [{"ref": r, "models": [{"artifact": {"file_name": f"{r}.pkl", "download_uri": {"sha256": good}}}]} for r in refs]}
    values = {"ModelManager_ModelsCache": catalog, "ModelManager_DownloadRef": "coming"}
    params = Mock()
    params.get.side_effect = values.get
    params.get_bool.return_value = False
    def states():
      with patch.object(s.threading, "Thread") as thread:
        listed = s._list_models(params)["qcom"]
      if thread.called:
        s._VERIFY_LOCK.release()
      self.unchecked = [Path(f[0]).stem for f in thread.call_args.kwargs["args"][0]] if thread.called else []
      return {m["ref"]: m["state"] for m in listed}, {m["ref"]: m["downloaded"] for m in listed}
    with patch.object(s.Paths, "model_root", return_value=str(root)), \
         patch.object(model_files, "HASHES_PATH", self.root / "hashes.json"), patch.object(model_files, "_hashes", None), \
         patch.object(s, "get_selected_bundle", side_effect=lambda _p, src: SimpleNamespace(ref="slot") if src == "qcom" else None), \
         patch.object(s, "_offroad_models_ready", return_value=True):
      state, _ = states()
      self.assertEqual(state, {"ok": "downloaded", "slot": "selected", "bad": "downloaded", "new": "downloaded",
                               "absent": "not_downloaded", "coming": "downloading"})
      self.assertEqual(sorted(self.unchecked), ["bad", "new", "ok", "slot"])
      s._VERIFY_LOCK.acquire()
      s._verify_files([(str(root / f"{n}.pkl"), good) for n in ("ok", "slot", "bad")])
      state, downloaded = states()
      self.assertEqual({k: state[k] for k in ("ok", "bad", "new")}, {"ok": "verified", "bad": "invalid", "new": "downloaded"})
      self.assertFalse(downloaded["bad"], "an app that knows no states must not offer it as downloaded")
      self.assertEqual(self.unchecked, ["new"])
      values["ModelManager_CarryOver"] = {"qcom": {"ref": "mine", "fallback": "slot"}}
      self.assertEqual(states()[0]["slot"], "fallback")
      s._STATE = (s._now(), True)
      self.assertEqual(states()[0]["slot"], "fallback", "no model messages: nothing drives")
      s._TELEM_CACHE["exec_ts"] = s._now()
      self.addCleanup(s._TELEM_CACHE.pop, "exec_ts", None)
      self.assertEqual(states()[0]["slot"], "active")
      params.get_bool.side_effect = lambda k: k == "ChestnutActive"
      self.assertEqual(states()[0]["slot"], "fallback", "the big model is driving")
      # when modeld falls back to an earlier verified model 'ok', 'ok' must show as active and 'slot' not
      runtime_file = self.root / "opc4_active_model.json"
      live = {"source": "qcom", "ref": "ok", "display_name": "OK", "fallback": True, "fallback_reason": "small_verify_failed",
              "ts": time.time(), "mono": time.monotonic(), "pid": os.getpid()}
      runtime_file.write_text(json.dumps(live))
      with patch.object(s, "ACTIVE_MODEL_STATE_PATH", runtime_file):
        st, _ = states()
        self.assertEqual(st["ok"], "active")
        self.assertEqual(st["slot"], "fallback")
        # what a dead or replaced modeld, or one from before this format, left behind says nothing
        for stale in ({"mono": time.monotonic() - 10}, {"mono": time.monotonic() + 60}, {"mono": None}, {"pid": 2 ** 22 + 1}, {"pid": None}):
          runtime_file.write_text(json.dumps({**live, "source": "chestnut", **stale}))
          self.assertIsNone(s._read_running_model(True), stale)
        s._TELEM_CACHE["exec_ts"] = s._now() - 10
        params.get_bool.side_effect = lambda k: False
        self.assertNotIn("active", states()[0].values())

  def test_the_list_says_when_the_small_pick_failed(self):
    s = self.s
    params = Mock()
    params.get.return_value = None
    params.get_bool.return_value = False
    for ready, failed, words in ((True, None, ()), (False, None, ("熄火",)), (True, {"ref": "a", "displayName": "Alpha"}, ("Alpha", "重新选择")),
                                 (False, {"ref": "a"}, ("熄火", "小模型 a "))):
      with patch.object(s, "_offroad_models_ready", return_value=ready), patch.object(s, "get_selected_bundle", return_value=None), \
           patch.object(s, "failed_pick", return_value=failed):
        hint = s._list_models(params)["hint"]
      self.assertEqual(hint is None, not words)
      for word in words:
        self.assertIn(word, hint)

  def test_the_file_check_stops_when_the_car_starts(self):
    s = self.s
    s._VERIFY_LOCK.acquire()
    with patch.object(s, "_offroad_models_ready", side_effect=[True, False]), patch.object(s, "file_matches") as check:
      s._verify_files([("a", ""), ("b", "")])
    check.assert_called_once()
    self.assertFalse(s._VERIFY_LOCK.locked())

  def test_select_checks_the_content(self):
    params, _ = self._select_setup(b"no")
    self.assertFalse(self.s._select_model(params, "qcom", "a")["switched"])
    self.assertEqual([c.args[0] for c in params.put.call_args_list], ["ModelManager_DownloadRef"])

  def test_select_refuses_a_file_it_cannot_read(self):
    params, _ = self._select_setup()
    with patch.object(self.s, "file_matches", side_effect=OSError(5, "Input/output error")):
      with self.assertRaisesRegex(ValueError, "读取模型文件失败.*Input/output error"):
        self.s._select_model(params, "qcom", "a")
    params.put.assert_not_called()

  def test_models_wait_for_the_ignition_itself(self):
    # the panda reports ignition before deviceState.started and IsOffroad follow
    s = self.s
    s.CompanionHandler.params.get_bool.return_value = True
    for ignition, age, ready in ((False, 0, True), (True, 0, False), (None, 0, False), (False, 1.5, False)):
      s._STATE = s._CAR_PARKED = (s._now(), False)
      s._IGNITION = (s._now() - age, ignition)
      self.assertEqual(s._offroad_models_ready(), ready, (ignition, age))

  def test_a_start_during_the_file_check_stops_the_switch_and_the_delete(self):
    s = self.s
    params, root = self._select_setup()
    def started(*_):
      s._IGNITION = (s._now(), True)
      return True
    with patch.object(s, "file_matches", side_effect=started), self.assertRaises(ValueError):
      s._select_model(params, "qcom", "a")
    params.put.assert_not_called()
    s._IGNITION = (s._now(), False)
    with patch.object(s, "_protected_model_files", side_effect=lambda _p: started() and set()), self.assertRaises(ValueError):
      s._delete_model(params, "qcom", "a.pkl")
    self.assertTrue((root / "a.pkl").exists())

  def test_manager_ready_and_in_park_awake_consistency(self):
    s = self.s
    now = s._now()
    s._IGNITION = (now, True)
    s._STATE = (now, True)
    s._CAR_PARKED = (now, True)
    s.CompanionHandler.params.get_bool.return_value = True
    # Even if IsOffroad param lags True, started=True must report manager_ready=False and in_park_awake=True.
    self.assertFalse(s._offroad_models_ready())
    code, resp = self.request("status", cookie=False)
    self.assertEqual(code, 200)
    body = json.loads(resp.split(b"\r\n\r\n", 1)[1])
    self.assertTrue(body["is_offroad"])
    self.assertFalse(body["models_ready"])
    self.assertTrue(body["in_park_awake"])
    code_m, resp_m = self.request("models", cookie=False)
    self.assertEqual(code_m, 200)
    body_m = json.loads(resp_m.split(b"\r\n\r\n", 1)[1])
    self.assertFalse(body_m["manager_ready"])


if __name__ == "__main__":
  unittest.main()
