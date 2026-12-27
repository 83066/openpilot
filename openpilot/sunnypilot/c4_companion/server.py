#!/usr/bin/env python3
"""Lightweight LAN companion HTTP API + iOS PWA server for comma four (c4).

Trusted LAN only. Driving sync is read-only and disabled by default.
Provides:
  - GET  /                               -> Mobile Web App (iOS PWA)
  - GET  /api/status                     -> Temps, RAM, disk, Chestnut GPU, active models, P4 radar & battery
  - GET  /api/config  / POST /api/config -> Read/write Tesla custom config, toggles, P4 & battery preheat
  - GET  /api/models  / POST /api/models/select -> List & switch Chestnut/QCOM models
  - POST /api/system/reboot | onroad_cycle      -> Safe system actions
  - GET  /api/dashcam/routes                    -> Grouped dashcam routes from /data/media/0/realdata
  - GET  /api/dashcam/hls/<route_or_seg>.m3u8   -> Native Apple HLS playlist for instant qcamera.ts playback
  - GET  /api/dashcam/raw/<seg>/qcamera.ts      -> HTTP Range streaming of qcamera.ts
  - GET  /api/dashcam/mp4/<seg>/<cam>.mp4       -> Lossless hvc1 MP4 mux for iPhone Photos download
"""

from __future__ import annotations

import datetime
import hashlib
import math
from collections import deque
import json
import os
import re
import shutil
import subprocess
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

from openpilot.cereal import messaging
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib import tesla_custom_config as tcfg
from openpilot.common.hardware.usb import is_chestnut_usb_id
from openpilot.sunnypilot.c4_companion import care, maintenance
from openpilot.system.hardware import cloud_ready
from openpilot.sunnypilot.c4_companion.reports import Reports, segments, inspect_segment
from openpilot.sunnypilot.c4_companion.access import Access, byte_range, parked
from openpilot.sunnypilot.c4_companion.diagnostics import Diagnostics
from openpilot.sunnypilot.c4_companion.hevc_mp4 import mux_hevc_clip_to_mp4, mux_hevc_to_mp4
from openpilot.sunnypilot.models.fetcher import ModelParser
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, _bundle_artifacts, get_active_model_runner, get_selected_bundle
from openpilot.sunnypilot.models.model_files import file_matches, known_match
from openpilot.sunnypilot.system.opc4_model_choices import failed_pick, forget_file, record_manual_choice, snapshot_model_choices

PORT = int(os.environ.get("C4_COMPANION_PORT", "8088"))
REALDATA_DIR = Path(os.environ.get("C4_REALDATA_DIR", "/data/media/0/realdata"))
MP4_CACHE_DIR = Path("/data/tmp/c4_companion_mp4")
ACTIVE_MODEL_STATE_PATH = Path("/dev/shm/opc4_active_model.json")
ACTIVE_MODEL_MAX_AGE_S = 4.  # modeld rewrites it every second while it publishes model messages
MP4_CACHE_MAX_FILES = 3
UI_HTML_PATH = Path(__file__).with_name("ui.html")
_LOCAL_TZ = datetime.timezone(datetime.timedelta(hours=8))

_SEG_RE = re.compile(r"^[0-9a-f]{8}--[0-9a-f]{10}--\d+$")
_ROUTE_RE = re.compile(r"^[0-9a-f]{8}--[0-9a-f]{10}$")
_VALID_CAMS = frozenset({"fcamera", "ecamera", "dcamera"})
_MUX_LOCK = threading.Lock()
_TELEM_LOCK = threading.Lock()
_TELEM_CACHE: dict = {
  "c4_fan_rpm": None,
  "model_exec_ms": None,
}


STORAGE = care.Storage()
LOG_CLEANUP = care.LogCleanup()
FAULTS = care.Faults()
REPORTS = Reports()
TOOLS = maintenance.Instruments()
TOOLS.faults = FAULTS
ACCESS = Access()
DIAG = Diagnostics()
_STATE = (0., None)
_IGNITION = (0., None)
_CAR_PARKED = (0., None)
_USB = {}
_TIMES = deque(maxlen=1200)
_ROUTES = {}
_ROUTE_LOCK = threading.Lock()
_SNAPSHOT = {}
_DEMAND = 0.
_WAKE = threading.Event()
_READY = threading.Event()


def _now():
  return time.clock_gettime(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic()


def _device_state_time(log_mono_ns):
  # Python hardwared stamps deviceState with MONOTONIC. C++ pandad uses
  # BOOTTIME. Translate at receipt, preserving source age across suspend.
  boot = _now()
  return boot - (time.monotonic() - log_mono_ns * 1e-9)


def _parked():
  now = _now()
  car_ts, car_parked = _CAR_PARKED
  if car_parked is True and 0 <= now - car_ts < 2.:
    return True
  ts, ignition = _IGNITION
  return ignition is False and 0 <= now - ts < 1 and parked(CompanionHandler.params, _STATE, now)


def _require_parked():
  if not _parked():
    raise PermissionError("parking required")


def _offroad_models_ready() -> bool:
  # models_manager only runs offroad. Tesla P-gear can unlock companion while
  # C4 is still started, so model download/switch/delete must wait for ignition off.
  # The panda reports ignition before deviceState and IsOffroad follow it, so all three have to agree.
  now = _now()
  ts, ignition = _IGNITION
  return ignition is False and 0 <= now - ts < 1. and bool(parked(CompanionHandler.params, _STATE, now))


def _require_offroad_models():
  if not _offroad_models_ready():
    raise ValueError("请熄火后再管理模型")


def _telemetry_loop() -> None:
  global _STATE, _USB, _IGNITION, _CAR_PARKED
  try:
    sm = messaging.SubMaster(["deviceState", "pandaStates", "peripheralState", "drivingModelData", "carState"], poll="deviceState")
  except Exception:
    cloudlog.exception("companion telemetry unavailable")
    return
  while True:
    try:
      sm.update(200)
      if sm.updated["pandaStates"]:
        states = sm["pandaStates"]
        known = sm.valid["pandaStates"] and len(states) and all(str(ps.pandaType) != "unknown" for ps in states)
        _IGNITION = (sm.logMonoTime["pandaStates"] * 1e-9, any(ps.ignitionCan or ps.ignitionLine for ps in states) if known else None)
      if sm.updated["carState"]:
        cs = sm["carState"]
        if sm.valid["carState"]:
          in_park = str(cs.gearShifter).lower() == "park" and abs(float(cs.vEgo)) < 0.2
          _CAR_PARKED = (_device_state_time(sm.logMonoTime["carState"]), in_park)
        else:
          _CAR_PARKED = (0., None)
      if sm.updated["deviceState"]:
        ds = sm["deviceState"]
        _STATE = (_device_state_time(sm.logMonoTime["deviceState"]), bool(ds.started) if sm.valid["deviceState"] else None)
      if sm.updated["deviceState"]:
        usb = next((d for d in ds.usbState.devices if is_chestnut_usb_id(d.vendorId, d.productId)), None)
        _USB = {"present": usb is not None, "mbps": int(usb.speedMbps) if usb else None,
                "errors": int(usb.linkErrorCount) if usb else None}
        if sm.valid["deviceState"]:
          DIAG.link(_USB)
      with _TELEM_LOCK:
        if sm.updated["peripheralState"] and sm.valid["peripheralState"]:
          _TELEM_CACHE["fan_ts"] = sm.logMonoTime["peripheralState"] * 1e-9
          _TELEM_CACHE["c4_fan_rpm"] = int(sm["peripheralState"].fanSpeedRpm)
        if sm.updated["drivingModelData"] and sm.valid["drivingModelData"]:
          mt = float(sm["drivingModelData"].modelExecutionTime)
          if mt > 0 and math.isfinite(mt):
            _TELEM_CACHE["exec_ts"] = sm.logMonoTime["drivingModelData"] * 1e-9
            _TIMES.append((_TELEM_CACHE["exec_ts"], round(mt * 1000, 1)))
            _TELEM_CACHE["model_exec_ms"] = round(mt * 1000.0, 1)
    except Exception:
      time.sleep(1.0)


def _read_gpu_telemetry(params: Params, big_bundle) -> dict:
  specs = {}
  try:
    with open("/data/chestnut_gpu_specs.json", "r", encoding="utf-8") as f:
      specs = json.load(f)
  except (OSError, ValueError):
    pass

  shm_info = None
  try:
    with open("/dev/shm/chestnut_gpu_info.json", "r", encoding="utf-8") as f:
      d = json.load(f)
      # ChestnutGpuState.send repeats cached metrics at 10 Hz. Only the SMU
      # sidecar timestamps actual hardware reads (every 100 publishes).
      if 0 <= time.time() - float(d.get("ts", 0)) <= 15 and _USB.get("present"):
        shm_info = d
  except (OSError, ValueError):
    pass

  with _TELEM_LOCK:
    now = _now()
    fan_ts, exec_ts = _TELEM_CACHE.get("fan_ts"), _TELEM_CACHE.get("exec_ts")
    c4_fan_rpm = _TELEM_CACHE["c4_fan_rpm"] if 0 <= now - _TELEM_CACHE.get("fan_ts", -10) < 5 else None
    model_exec_ms = _TELEM_CACHE["model_exec_ms"] if 0 <= now - _TELEM_CACHE.get("exec_ts", -10) < 2 else None
    times = sorted(v for ts, v in _TIMES if 0 <= now - ts <= 60)

  src = shm_info or {}
  active = params.get_bool("ChestnutActive")
  model_vram_gb = None
  if active and src and src.get("vram_used_gb") is None and big_bundle and big_bundle.models:
    pkl_path = os.path.join(Paths.model_root(), big_bundle.models[0].artifact.fileName)
    if os.path.isfile(pkl_path):
      # Weights + runtime activations/KV buffers (~1.35x pkl size when active)
      model_vram_gb = round(os.path.getsize(pkl_path) / (1024 ** 3) * 1.35, 2)

  vram_total_gb = (shm_info or {}).get("vram_total_gb") or specs.get("vram_total_gb")
  vram_used_gb = (shm_info or {}).get("vram_used_gb")
  active = active and bool(src) and bool(_USB.get("present"))
  return {
    "online": bool(src),
    "sample_ts": float(src["ts"]) if src else None,
    "estimated_gb": model_vram_gb if active and vram_used_gb is None else None,
    "p95_ms": times[math.ceil(.95 * len(times)) - 1] if active and times and model_exec_ms else None,
    "temp_c": src.get("temp_c"),
    "mem_temp_c": src.get("mem_temp_c"),
    "usage_pct": src.get("usage_pct"),
    "clock_mhz": src.get("clock_mhz"),
    "fan_rpm": src.get("fan_rpm"),
    "power_w": src.get("power_w"),
    "power_limit_w": src.get("power_limit_w") or specs.get("power_limit_w"),
    "vram_used_gb": vram_used_gb,
    "vram_total_gb": vram_total_gb,
    "model_exec_ms": model_exec_ms if active else None,
    "exec_ts": exec_ts,
    "fan_ts": fan_ts,
    "c4_fan_rpm": c4_fan_rpm,
  }


def _read_thermal_temps() -> tuple[float | None, float | None]:
  cpu_temps: list[float] = []
  gpu_temps: list[float] = []
  thermal_root = Path("/sys/class/thermal")
  if not thermal_root.is_dir():
    return None, None
  for zone in thermal_root.glob("thermal_zone*"):
    try:
      ztype = (zone / "type").read_text().strip().lower()
      val = int((zone / "temp").read_text().strip())
      c = val / 1000.0 if val > 200 else float(val)
      if not (0.0 < c < 130.0):
        continue
      if "cpu" in ztype:
        cpu_temps.append(c)
      elif "gpu" in ztype:
        gpu_temps.append(c)
    except (OSError, ValueError):
      continue
  cpu = round(max(cpu_temps), 1) if cpu_temps else None
  gpu = round(max(gpu_temps), 1) if gpu_temps else None
  return cpu, gpu


def _read_mem_used_pct() -> int:
  try:
    info = {}
    with open("/proc/meminfo", "r", encoding="utf-8") as f:
      for line in f:
        parts = line.split()
        if len(parts) >= 2:
          info[parts[0].rstrip(":")] = int(parts[1])
    total = info.get("MemTotal", 0)
    avail = info.get("MemAvailable", info.get("MemFree", 0))
    return int(round((1.0 - avail / total) * 100)) if total > 0 else 0
  except OSError:
    return 0


def _build_status(params: Params) -> dict:
  cpu_c, gpu_c = _read_thermal_temps()
  try:
    disk = shutil.disk_usage("/data")
    disk_free_gb = round(disk.free / (1024 ** 3), 1)
    disk_free_pct = round(disk.free / disk.total * 100, 1) if disk.total else 0.0
  except OSError:
    disk_free_gb, disk_free_pct = 0.0, 0.0

  big_b = get_selected_bundle(params, "chestnut")
  small_b = get_selected_bundle(params, "qcom")
  p4_peer = tcfg.get_p4_peer(max_age_s=2.)
  def probes(side):
    if not p4_peer:
      return None
    diag = p4_peer.get("diagnostic_probes", {})
    stamp = (p4_peer if side == "front" else diag).get(side+"_ts", 0)
    readings = diag.get(side)
    if type(stamp) in (int, float) and 0 <= time.monotonic()-stamp <= .5 and isinstance(readings, list) and len(readings) == 6:
      return [v if type(v) is int and 1 <= v <= 500 else None for v in readings]
    return None

  p4_info = {
    "front": probes("front"), "rear": probes("rear"),
    "hz": p4_peer.get("eff_hz") if p4_peer else None,
    "gap": p4_peer.get("gap_ms") if p4_peer else None,
    "enabled": tcfg.get_p4_enabled(),
    "online": p4_peer is not None,
    "front_min_cm": p4_peer.get("front_min_cm", -1) if p4_peer else -1,
    "rear_min_cm": p4_peer.get("rear_min_cm", -1) if p4_peer else -1,
    "pack_temp_c": round(float(p4_peer.get("pack_temp_c", 0.0)), 1) if p4_peer else None,
    "ambient_temp_c": round(float(p4_peer.get("ambient_temp_c", 0.0)), 1) if p4_peer else None,
    "preheat_enabled": tcfg.get_p4_preheat_enabled(),
    "preheat_heating": bool(p4_peer.get("preheat_heating", False)) if p4_peer else False,
    "preheat_target_c": tcfg.get_p4_preheat_target_c(),
  }

  return {
    "ok": True,
    "ts": time.time(), "sample_mono": time.monotonic(), "companion_api": 15,
    "is_offroad": params.get_bool("IsOffroad"),
    "chestnut_present": bool(_USB.get("present")),
    "chestnut_active": params.get_bool("ChestnutActive"),
    "chestnut_loading": params.get_bool("ChestnutLoading"),
    "active_big_model": big_b.displayName if big_b else None,
    "active_small_model": small_b.displayName if small_b else None,
    "cpu_temp_c": cpu_c,
    "gpu_temp_c": gpu_c,
    "mem_used_pct": _read_mem_used_pct(),
    "disk_free_gb": disk_free_gb,
    "disk_free_pct": disk_free_pct,
    "gpu": _read_gpu_telemetry(params, big_b),
    "p4": p4_info,
  }


def _sync_local_uploader_toggle(enabled: bool) -> None:
  """Update optional local CAN uploader daemon's enabled flag without reading/exposing any server fields."""
  cfg_path = Path("/data/c4_can_uploader.json")
  if not cfg_path.is_file():
    return
  try:
    data = json.loads(cfg_path.read_text(encoding="utf-8"))
    if isinstance(data, dict):
      data["enabled"] = bool(enabled)
      tmp = cfg_path.with_suffix(".json.tmp")
      tmp.write_text(json.dumps(data, indent=2), encoding="utf-8")
      os.replace(tmp, cfg_path)
  except (OSError, ValueError):
    pass


def _build_config() -> dict:
  return {
    "levels": tcfg.load_config(),
    "flags": {
      "tlssc": tcfg.get_tlssc_enabled(),
      "tlssc_alert": tcfg.get_tlssc_alert_enabled(),
      "auto_personality": tcfg.get_auto_personality_enabled(),
      "auto_lc_smooth": tcfg.get_auto_lc_smooth_enabled(),
      "cutin": tcfg.get_cutin_assist_enabled(),
      "side_avoid": tcfg.get_side_avoid_enabled(),
      "blinker_pause": tcfg.get_blinker_pause_lat_enabled(),
      "cem": tcfg.get_cem_enabled(),
      "lc_abort": tcfg.get_lc_abort_enabled(),
      "p4_enabled": tcfg.get_p4_enabled(),
      "p4_preheat_enabled": tcfg.get_p4_preheat_enabled(),
      "log_upload": tcfg.get_log_upload_enabled(),
    },
    "p4_preheat_target_c": tcfg.get_p4_preheat_target_c(),
  }


def _apply_config(patch: dict) -> dict:
  flags = {"tlssc", "tlssc_alert", "auto_personality", "auto_lc_smooth", "cutin", "side_avoid", "blinker_pause",
           "cem", "lc_abort", "p4_enabled", "p4_preheat_enabled", "log_upload"}
  for key, val in patch.items():
    if key in flags:
      valid = type(val) is bool
    elif key == "p4_preheat_target_c":
      valid = type(val) in (int, float) and 20 <= val <= 50
    else:
      valid = type(val) is int and val in tcfg.CONFIG_VALID_RANGES.get(key, ())
    if not valid:
      raise ValueError("设置项或数值无效")
  if "preset_mode" in patch:
    val = int(patch["preset_mode"])
    if val in (0, 1, 2):
      tcfg.apply_preset(val)
    else:
      tcfg.set_level("preset_mode", 3)
  if "control_mode" in patch:
    tcfg.set_control_mode(int(patch["control_mode"]))

  for key in ("launch_level", "lead_launch_level", "brake_level", "follow_level", "coast_level", "sla_mode", "coop_mode"):
    if key in patch:
      tcfg.set_level(key, int(patch[key]))

  flag_setters = {
    "tlssc": tcfg.set_tlssc_enabled,
    "tlssc_alert": tcfg.set_tlssc_alert_enabled,
    "auto_personality": tcfg.set_auto_personality_enabled,
    "auto_lc_smooth": tcfg.set_auto_lc_smooth_enabled,
    "cutin": tcfg.set_cutin_assist_enabled,
    "side_avoid": tcfg.set_side_avoid_enabled,
    "blinker_pause": tcfg.set_blinker_pause_lat_enabled,
    "cem": tcfg.set_cem_enabled,
    "lc_abort": tcfg.set_lc_abort_enabled,
    "p4_enabled": tcfg.set_p4_enabled,
    "p4_preheat_enabled": tcfg.set_p4_preheat_enabled,
    "log_upload": lambda v: (tcfg.set_log_upload_enabled(v), _sync_local_uploader_toggle(v)),
  }
  for key, setter in flag_setters.items():
    if key in patch:
      setter(bool(patch[key]))
  if "p4_preheat_target_c" in patch:
    tcfg.set_p4_preheat_target_c(float(patch["p4_preheat_target_c"]))
  saved = _build_config()
  for key, value in patch.items():
    actual = saved["flags"].get(key, saved["levels"].get(key, saved.get(key)))
    if actual != value and key != "preset_mode":
      raise ValueError("部分配置未保存，请刷新核对")
  return saved


_VERIFY_LOCK = threading.Lock()


def _verify_files(files: list[tuple[str, str]]) -> None:
  """Check files nobody has checked yet, one by one, so the list can tell a damaged one. The results are kept
  (model_files), so this runs once per download."""
  try:
    for path, sha256 in files:
      if not _offroad_models_ready():
        return
      try:
        file_matches(path, sha256)
      except OSError:
        cloudlog.exception("companion could not read a model file")
  finally:
    _VERIFY_LOCK.release()


def _read_running_model(started: bool) -> dict | None:
  """The model driving now, as modeld_v2 publishes it (accurate even during backup fallback). None once modeld
  stopped sending model messages, or was replaced: the file can outlive it."""
  if not started:
    return None
  try:
    data = json.loads(ACTIVE_MODEL_STATE_PATH.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict):
    return None
  src, ref = data.get("source"), data.get("ref")
  if src not in ("chestnut", "qcom") or not isinstance(ref, str) or not ref:
    return None
  mono, pid = data.get("mono"), data.get("pid")
  if not isinstance(mono, (int, float)) or not 0 <= time.monotonic() - mono <= ACTIVE_MODEL_MAX_AGE_S:
    return None
  if not isinstance(pid, int) or pid <= 0 or not _process_alive(pid):
    return None
  return data


def _process_alive(pid: int) -> bool:
  try:
    os.kill(pid, 0)
  except ProcessLookupError:
    return False
  except OSError:  # someone else's process: alive
    pass
  return True


def _model_messages_fresh() -> bool:
  with _TELEM_LOCK:
    return 0 <= _now() - _TELEM_CACHE.get("exec_ts", -10) < 2


def _model_state(ref: str, files: list[tuple[str, str]], present: int, slot: dict) -> str:
  """What the apps show: not_downloaded, incomplete, downloading, downloaded (not checked yet), verified, invalid
  (damaged), and for the model in the slot selected, active (driving now) or fallback (standing in for the pick)."""
  if ref and ref == slot["downloading"]:
    return "downloading"
  if not files or present < len(files):
    return "incomplete" if present else "not_downloaded"
  checks = [known_match(path, sha256) for path, sha256 in files]
  if False in checks:
    return "invalid"
  if ref and ref == slot.get("running_ref"):
    return "active"
  if ref and ref == slot["ref"]:
    return "active" if (slot["running"] and not slot.get("running_ref")) else "fallback" if ref == slot["fallback"] else "selected"
  return "downloaded" if None in checks else "verified"


def _list_models(params: Params) -> dict:
  model_root = Paths.model_root()
  unchecked: list[tuple[str, str]] = []
  downloading = params.get("ModelManager_DownloadRef")
  if isinstance(downloading, bytes):
    downloading = downloading.decode(errors="ignore")
  pending = params.get("ModelManager_CarryOver")
  pending = pending if isinstance(pending, dict) else {}
  big_b = get_selected_bundle(params, "chestnut")
  small_b = get_selected_bundle(params, "qcom")
  started = _STATE[1] is True
  running_model = _read_running_model(started)
  # a modeld that does not say which model it runs (stock, Jetlink): the slot's, as long as model messages arrive
  driving = running_model is not None or (started and _model_messages_fresh())
  big_drives = (running_model["source"] == "chestnut") if running_model else (driving and params.get_bool("ChestnutActive"))
  failed = failed_pick("qcom")

  def _slot(source: str, bundle, running: bool) -> dict:
    waiting = pending.get(source)
    running_ref = running_model["ref"] if (running_model and running_model["source"] == source) else None
    return {"ref": bundle.ref if bundle else None, "running": running, "running_ref": running_ref,
            "downloading": downloading, "fallback": waiting.get("fallback") if isinstance(waiting, dict) else None}

  def _extract(cache_key: str, slot: dict) -> list[dict]:
    raw = params.get(cache_key)
    if not isinstance(raw, dict):
      return []
    out = []
    for b in reversed(raw.get("bundles", [])):
      models = b.get("models") or []
      fns = [(m.get("artifact") or {}).get("file_name", "") for m in models if (m.get("artifact") or {}).get("file_name")]
      fn = fns[0] if fns else None
      present = [os.path.join(model_root, name) for name in fns if os.path.isfile(os.path.join(model_root, name)) and os.path.getsize(os.path.join(model_root, name)) > 0]
      dl = bool(fns) and len(present) == len(fns)
      status = "ready" if dl else ("incomplete" if present else "not_downloaded")
      hashes = {(m.get("artifact") or {}).get("file_name"): ((m["artifact"].get("download_uri") or {}).get("sha256") or "")
                for m in models if m.get("artifact")}
      files = [(os.path.join(model_root, name), hashes[name]) for name in fns]
      state = _model_state(b.get("ref", ""), files, len(present), slot)
      if dl:
        unchecked.extend(f for f in files if known_match(*f) is None and f not in unchecked)
      if state == "invalid":
        dl, status = False, "invalid"  # apps that know no states must not call it downloaded
      size_mb = round(sum(os.path.getsize(p) for p in present) / (1024 * 1024), 1) if present else 0.0
      out.append({
        "ref": b.get("ref", ""),
        "display_name": b.get("display_name", ""),
        "generation": b.get("generation"),
        "file_name": fn,
        "downloaded": dl,
        "status": status,
        "state": state,
        "size_mb": size_mb,
      })
    return out

  manager_ready = _offroad_models_ready()
  chestnut = _extract("ModelManager_ModelsCache_Chestnut", _slot("chestnut", big_b, big_drives))
  qcom = _extract("ModelManager_ModelsCache", _slot("qcom", small_b, driving and not big_drives))
  if unchecked and manager_ready and _VERIFY_LOCK.acquire(blocking=False):
    threading.Thread(target=_verify_files, args=(unchecked,), daemon=True).start()
  return {
    "chestnut": chestnut,
    "qcom": qcom,
    "active_chestnut": big_b.ref if big_b else None,
    "active_qcom": small_b.ref if small_b else None,
    "running_model": running_model,
    "manager_ready": manager_ready,
    "hint": " ".join(filter(None, (
      None if manager_ready else "请熄火后再切换、下载或删除模型",
      f"小模型 {failed.get('displayName') or failed['ref']} 启动测试失败，已停用或改用其他模型；重新选择它可再试一次" if failed else None))) or None,
  }


def _bundle_all_files_valid(bundle) -> bool:
  models = getattr(bundle, "models", None) or []
  if not models:
    return False
  model_root = Paths.model_root()
  if not all(m.artifact.fileName and os.path.isfile(os.path.join(model_root, m.artifact.fileName)) for m in models):
    return False
  try:
    return all(file_matches(os.path.join(model_root, name), sha256) for name, sha256 in _bundle_artifacts(bundle))
  except OSError as e:
    cloudlog.exception("companion could not read a model file")
    raise ValueError(f"读取模型文件失败，未切换，仍使用原来的模型（{e.strerror or type(e).__name__}）") from e


def _protected_model_files(params: Params) -> set[str]:
  protected: set[str] = set()
  for src in ("chestnut", "qcom"):
    bundle = get_selected_bundle(params, src)
    if bundle and getattr(bundle, "models", None):
      for m in bundle.models:
        fn = getattr(getattr(m, "artifact", None), "fileName", "")
        if fn:
          protected.add(fn)
  dl_ref = params.get("ModelManager_DownloadRef")
  if isinstance(dl_ref, bytes):
    dl_ref = dl_ref.decode(errors="ignore")
  if isinstance(dl_ref, str) and dl_ref:
    for cache_key in ("ModelManager_ModelsCache_Chestnut", "ModelManager_ModelsCache"):
      raw = params.get(cache_key)
      if isinstance(raw, dict):
        for b in raw.get("bundles") or []:
          if b.get("ref") == dl_ref:
            for m in b.get("models") or []:
              fn = (m.get("artifact") or {}).get("file_name", "")
              if fn:
                protected.add(fn)
  return protected


def _select_model(params: Params, source: str, ref: str) -> dict:
  _require_offroad_models()
  if source not in ("chestnut", "qcom") or not ref:
    raise ValueError("invalid source or ref")
  cache_key = "ModelManager_ModelsCache_Chestnut" if source == "chestnut" else "ModelManager_ModelsCache"
  raw = params.get(cache_key)
  if not isinstance(raw, dict):
    raise ValueError("model catalog not cached")
  parsed = ModelParser.parse_models(raw)
  target = next((b for b in parsed if b.ref == ref), None)
  if target is None:
    raise ValueError("model ref not found")
  valid = _bundle_all_files_valid(target)
  _require_offroad_models()  # checking the files can take seconds: the car may have been started since
  if valid:
    params.put(ACTIVE_BUNDLE_KEYS[source], target.to_dict(), block=True)
    record_manual_choice(params, source, model_root=Paths.model_root())
    try:
      get_active_model_runner(params, force_check=True)
    except Exception:
      pass
    return {"ok": True, "switched": True, "display_name": target.displayName}
  params.put("ModelManager_DownloadRef", ref, block=True)
  return {"ok": True, "switched": False, "downloading": True, "display_name": target.displayName}


def _delete_model(params: Params, source: str, file_name: str) -> dict:
  _require_offroad_models()
  if source not in ("chestnut", "qcom") or not file_name or "/" in file_name or ".." in file_name:
    raise ValueError("invalid model file")
  if file_name in _protected_model_files(params):
    raise ValueError("不能删除当前正在使用或下载中的模型")
  model_root = Paths.model_root()
  target = os.path.join(model_root, file_name)
  if not os.path.isfile(target):
    raise FileNotFoundError("model file not found")
  freed = os.path.getsize(target)
  _require_offroad_models()
  os.unlink(target)
  cache_file = target + ".cache"
  if os.path.isfile(cache_file):
    freed += os.path.getsize(cache_file)
    os.unlink(cache_file)
  forget_file(file_name)
  return {"ok": True, "freed_mb": round(freed / (1024 * 1024), 1)}


def _list_routes(limit=30):
  with _ROUTE_LOCK:
    if not _ROUTES or time.monotonic() - _ROUTES["ts"] >= 15:
      _ROUTES.update(rows=_scan_routes(limit), ts=time.monotonic())
    return _ROUTES["rows"][:limit]


def _delete_route(route: str) -> dict:
  with _MUX_LOCK, _ROUTE_LOCK:
    _ROUTES.clear()
    return _remove_segments(route)


def _remove_segments(route):
  if not _ROUTE_RE.match(route):
    raise ValueError("invalid route name")
  removed = 0
  freed = 0
  entries = list(REALDATA_DIR.glob(f"{route}--*"))
  current = CompanionHandler.params.get("CurrentRoute") or ""
  if isinstance(current, bytes):
    current = current.decode()
  if route in current or any(any(e.glob("*.lock")) for e in entries):
    raise PermissionError("current or locked route")
  for entry in entries:
    if entry.is_dir() and _SEG_RE.match(entry.name):
      for p in entry.rglob("*"):
        if p.is_file():
          freed += p.stat().st_size
      _require_parked()
      shutil.rmtree(entry)
      removed += 1
  if removed == 0:
    raise FileNotFoundError("route not found")
  return {"ok": True, "removed_segments": removed, "freed_mb": round(freed / (1024 * 1024), 1)}


def _get_or_mux_clip(route: str, cam: str, start_seg: int, offset_sec: float, duration_sec: float) -> Path:
  if not _ROUTE_RE.match(route) or cam not in _VALID_CAMS:
    raise FileNotFoundError("invalid route or camera")
  if start_seg < 0 or not 0 <= offset_sec < 60 or not 10 <= duration_sec <= 300:
    raise ValueError("invalid clip interval")
  count = math.ceil((offset_sec + duration_sec) / 60)
  hevc_paths = []
  signature = []
  for idx in range(start_seg, start_seg + count):
    fp = REALDATA_DIR / f"{route}--{idx}" / f"{cam}.hevc"
    if not fp.is_file():
      raise FileNotFoundError(f"missing segment {idx}")
    st = fp.stat()
    signature.append((st.st_mtime_ns, st.st_size))
    hevc_paths.append(str(fp))
  digest = hashlib.sha256(repr((signature, offset_sec, duration_sec)).encode()).hexdigest()[:20]
  MP4_CACHE_DIR.mkdir(parents=True, exist_ok=True)
  tag = f"clip_{route}_s{start_seg}_{digest}_{cam}.mp4"
  dst = MP4_CACHE_DIR / tag
  with _MUX_LOCK:
    if not dst.is_file():
      mux_hevc_clip_to_mp4(hevc_paths, str(dst), start_sec=offset_sec, duration_sec=duration_sec, fps=20, check=_require_parked)
    cached = sorted(MP4_CACHE_DIR.glob("*.mp4"), key=lambda p: p.stat().st_mtime, reverse=True)
    for old in cached[MP4_CACHE_MAX_FILES:]:
      try:
        old.unlink()
      except OSError:
        pass
  return dst


def _scan_routes(limit: int = 30) -> list[dict]:
  if not REALDATA_DIR.is_dir():
    return []
  grouped: dict[str, list[dict]] = {}
  for entry in REALDATA_DIR.iterdir():
    if not entry.is_dir() or not _SEG_RE.match(entry.name):
      continue
    route, idx_str = entry.name.rsplit("--", 1)
    idx = int(idx_str)
    cams = []
    has_qcam = (entry / "qcamera.ts").is_file()
    seg_bytes = 0
    for cam in ("fcamera", "ecamera", "dcamera"):
      p = entry / f"{cam}.hevc"
      if p.is_file():
        cams.append(cam)
        seg_bytes += p.stat().st_size
    if has_qcam:
      seg_bytes += (entry / "qcamera.ts").stat().st_size
    if not has_qcam and not cams:
      continue
    mtime = entry.stat().st_mtime
    grouped.setdefault(route, []).append({
      "name": entry.name,
      "index": idx,
      "mtime": mtime,
      "has_qcamera": has_qcam,
      "cameras": cams,
      "size_bytes": seg_bytes,
    })

  routes = []
  for route, segs in grouped.items():
    segs.sort(key=lambda s: s["index"])
    latest_mtime = max(s["mtime"] for s in segs)
    earliest_mtime = min(s["mtime"] for s in segs)
    dt_str = datetime.datetime.fromtimestamp(earliest_mtime, _LOCAL_TZ).strftime("%m-%d %H:%M")
    routes.append({
      "route": route,
      "time_str": dt_str,
      "earliest_mtime": earliest_mtime,
      "latest_mtime": latest_mtime,
      "segment_count": len(segs),
      "total_mb": round(sum(s["size_bytes"] for s in segs) / (1024 * 1024), 1),
      "segments": segs,
    })
  routes.sort(key=lambda r: r["latest_mtime"], reverse=True)
  return routes[:limit]


def _get_or_mux_mp4(seg_name: str, cam: str) -> Path:
  if not _SEG_RE.match(seg_name) or cam not in _VALID_CAMS:
    raise FileNotFoundError("invalid segment or camera")
  src = REALDATA_DIR / seg_name / f"{cam}.hevc"
  if not src.is_file():
    raise FileNotFoundError(f"missing {src.name}")

  MP4_CACHE_DIR.mkdir(parents=True, exist_ok=True)
  dst = MP4_CACHE_DIR / f"v2_{seg_name}_{cam}.mp4"
  with _MUX_LOCK:
    if not dst.is_file() or dst.stat().st_mtime < src.stat().st_mtime:
      mux_hevc_to_mp4(str(src), str(dst), fps=20, check=_require_parked)
    # Trim LRU cache so /tmp never fills up
    cached = sorted(MP4_CACHE_DIR.glob("*.mp4"), key=lambda p: p.stat().st_mtime, reverse=True)
    for old in cached[MP4_CACHE_MAX_FILES:]:
      try:
        old.unlink()
      except OSError:
        pass
  return dst


def _current_route():
  value = CompanionHandler.params.get("CurrentRoute") or ""
  return value.decode() if isinstance(value, bytes) else value


def _require_maintenance():
  if not _offroad_models_ready():
    raise PermissionError("请结束行程并关闭点火后操作")


def _storage(body=None):
  _require_maintenance()
  if not _MUX_LOCK.acquire(False):
    raise ValueError("录像正在处理，请稍后再试")
  try:
    if REPORTS.job.get("state") == "working":
      raise ValueError("日志正在导出，请稍后再试")
    return STORAGE.run(REALDATA_DIR, MP4_CACHE_DIR, _current_route, _require_maintenance, body)
  finally:
    if body is not None:
      with _ROUTE_LOCK:
        _ROUTES.clear()
    _MUX_LOCK.release()


def _driver_backup(body):
  path = maintenance.BACKUP
  if body.get("action") == "save":
    config = _build_config()
    data = {**config["levels"], **{k: v for k, v in config["flags"].items() if k not in ("p4_preheat_enabled", "log_upload", "p4_enabled")}}
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data))
    tmp.replace(path)
  elif body.get("action") == "restore" and body.get("confirm") is True:
    _apply_config(json.loads(path.read_text()))
  else:
    raise ValueError("请确认配置操作")
  return {"ok": True}


class CompanionHandler(BaseHTTPRequestHandler):
  protocol_version = "HTTP/1.1"
  params = Params()

  def log_message(self, format: str, *args) -> None:
    return

  def _authenticated(self):
    # No PIN. Do not expose management or reports via a public interface.
    from ipaddress import ip_address, ip_network
    address = ip_address(self.client_address[0])
    return address.is_loopback or any(address in ip_network(net) for net in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "169.254.0.0/16"))

  def _headers(self):
    self.send_header("Cache-Control", "no-store")
    self.send_header("X-Frame-Options", "DENY")
    self.send_header("Cross-Origin-Resource-Policy", "same-origin")

  def _send_json(self, payload: dict, status: int = HTTPStatus.OK) -> None:
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    self.send_response(status)
    self._headers()
    self.send_header("Content-Type", "application/json; charset=utf-8")
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def _send_bytes(self, body: bytes, content_type: str, status: int = HTTPStatus.OK) -> None:
    self.send_response(status)
    self._headers()
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(len(body)))
    self.end_headers()
    self.wfile.write(body)

  def _send_file_range(self, path: Path, content_type: str, download_name: str | None = None) -> None:
    size = path.stat().st_size
    range_hdr = self.headers.get("Range")
    _require_parked()
    try:
      start, end = byte_range(range_hdr, size)
    except ValueError:
      self.send_response(416)
      self.send_header("Content-Range", f"bytes */{size}")
      self.send_header("Content-Length", "0")
      self.end_headers()
      return
    status = HTTPStatus.PARTIAL_CONTENT if range_hdr else HTTPStatus.OK

    length = end - start + 1
    self.send_response(status)
    self._headers()
    self.send_header("Content-Type", content_type)
    self.send_header("Accept-Ranges", "bytes")
    self.send_header("Content-Length", str(length))
    if status == HTTPStatus.PARTIAL_CONTENT:
      self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
    if download_name:
      self.send_header("Content-Disposition", f'attachment; filename="{download_name}"')
    self.end_headers()
    with open(path, "rb") as f:
      f.seek(start)
      remaining = length
      while remaining > 0:
        chunk = f.read(min(256 * 1024, remaining))
        if not chunk or (content_type == "application/zip" and not _offroad_models_ready()) or not _parked() or not self._authenticated():
          self.close_connection = True
          return
        self.wfile.write(chunk)
        remaining -= len(chunk)

  def do_OPTIONS(self) -> None:
    self.send_response(HTTPStatus.NO_CONTENT)
    self._headers()
    self.send_header("Content-Length", "0")
    self.end_headers()

  def do_GET(self) -> None:
    parsed_url = urlparse(self.path)
    path = unquote(parsed_url.path)
    query = parse_qs(parsed_url.query)
    try:
      if path in ("/", "/index.html"):
        self._send_bytes(UI_HTML_PATH.read_bytes(), "text/html; charset=utf-8")
        return
      if not self._authenticated():
        return self._send_json({"error": "LAN only"}, 401)
      if path in ("/api/status", "/api/gpu"):
        return self._send_json(_snapshot(path, query))
      _require_parked()
      if path == "/api/storage":
        return self._send_json(_storage())
      if path == "/api/faults":
        _require_maintenance()
        network = cloud_ready.diagnostics(self.params)
        network["boot"] = FAULTS.boot
        return self._send_json(dict(events=FAULTS.snapshot(), network=network,
                                    device=maintenance.system_info(self.params, TOOLS)))
      if path == "/api/device":
        return self._send_json(maintenance.system_info(self.params, TOOLS))
      if path == "/api/driving":
        return self._send_json(maintenance.settings())
      if path == "/api/gps":
        return self._send_json(TOOLS.gps())
      if path.startswith("/api/logs/"):
        _require_maintenance()
        current = _current_route()
        if path == "/api/logs/routes":
          return self._send_json(REPORTS.listing(REALDATA_DIR, current, int(query.get("offset", ["0"])[0])))
        if path == "/api/logs/segment":
          route = query.get("route", [""])[0]
          index = int(query.get("index", ["-1"])[0])
          if not any(x["index"] == index for x in segments(REALDATA_DIR, current, route).get(route, [])):
            raise ValueError("无可读日志")
          with _MUX_LOCK:
            return self._send_json(inspect_segment(REALDATA_DIR / f"{route}--{index}" / "qlog.zst", _require_maintenance))
        key = query.get("id", [""])[0]
        job = REPORTS.status(key)
        if path == "/api/logs/status":
          return self._send_json(job)
        if path == "/api/logs/file" and job["state"] == "ready" and not job.get("cancel"):
          return self._send_file_range(REPORTS.cache / (key+".zip"), "application/zip", "C4-report.zip")
        raise ValueError("导出未完成")
      if path == "/api/config":
        self._send_json(_build_config())
        return
      if path == "/api/models":
        self._send_json(_list_models(self.params))
        return
      if path == "/api/dashcam/routes":
        rows = _list_routes()
        _require_parked()
        self._send_json({"routes": rows})
        return

      if path.startswith("/api/dashcam/hls/") and path.endswith(".m3u8"):
        target = path[len("/api/dashcam/hls/"):-len(".m3u8")]
        segs: list[str] = []
        if _SEG_RE.match(target):
          if (REALDATA_DIR / target / "qcamera.ts").is_file():
            segs = [target]
        elif _ROUTE_RE.match(target):
          matched = [
            e.name for e in REALDATA_DIR.glob(f"{target}--*")
            if e.is_dir() and _SEG_RE.match(e.name) and (e / "qcamera.ts").is_file()
          ]
          segs = sorted(matched, key=lambda n: int(n.rsplit("--", 1)[1]))
        if not segs:
          self._send_json({"error": "playlist not found"}, HTTPStatus.NOT_FOUND)
          return
        lines = [
          "#EXTM3U",
          "#EXT-X-VERSION:3",
          "#EXT-X-TARGETDURATION:65",
          "#EXT-X-MEDIA-SEQUENCE:0",
          "#EXT-X-PLAYLIST-TYPE:VOD",
        ]
        for s in segs:
          lines.append("#EXTINF:60.0,")
          lines.append(f"/api/dashcam/raw/{s}/qcamera.ts")
        lines.append("#EXT-X-ENDLIST")
        self._send_bytes(("\n".join(lines) + "\n").encode("utf-8"), "application/vnd.apple.mpegurl")
        return

      if path.startswith("/api/dashcam/raw/"):
        parts = path[len("/api/dashcam/raw/"):].split("/")
        if len(parts) == 2 and _SEG_RE.match(parts[0]) and parts[1] == "qcamera.ts":
          fp = REALDATA_DIR / parts[0] / "qcamera.ts"
          if fp.is_file():
            self._send_file_range(fp, "video/mp2t")
            return
        self._send_json({"error": "file not found"}, HTTPStatus.NOT_FOUND)
        return

      if path.startswith("/api/dashcam/mp4/") and path.endswith(".mp4"):
        parts = path[len("/api/dashcam/mp4/"):-len(".mp4")].split("/")
        if len(parts) == 2:
          mp4 = _get_or_mux_mp4(parts[0], parts[1])
          dl_name = f"{parts[0]}_{parts[1]}.mp4" if query.get("download") == ["1"] else None
          self._send_file_range(mp4, "video/mp4", download_name=dl_name)
          return
        self._send_json({"error": "invalid mp4 path"}, HTTPStatus.BAD_REQUEST)
        return

      if path.startswith("/api/dashcam/clip/") and path.endswith(".mp4"):
        parts = path[len("/api/dashcam/clip/"):-len(".mp4")].split("/")
        if len(parts) == 2:
          start_seg = int(query.get("start_seg", ["0"])[0])
          offset_sec = float(query.get("offset", ["0"])[0])
          duration_sec = float(query.get("duration", ["60"])[0])
          mp4 = _get_or_mux_clip(parts[0], parts[1], start_seg, offset_sec, duration_sec)
          dl_name = f"{parts[0]}_s{start_seg}_{int(duration_sec)}s_{parts[1]}.mp4"
          self._send_file_range(mp4, "video/mp4", download_name=dl_name)
          return
        self._send_json({"error": "invalid clip path"}, HTTPStatus.BAD_REQUEST)
        return

      self._send_json({"error": "not found"}, HTTPStatus.NOT_FOUND)
    except (BrokenPipeError, ConnectionResetError):
      self.close_connection = True
    except PermissionError as e:
      self._send_json({"error": str(e)}, 423)
    except ValueError as e:
      self._send_json({"error": str(e)}, 422)
    except FileNotFoundError as e:
      self._send_json({"error": str(e)}, HTTPStatus.NOT_FOUND)
    except Exception as e:
      cloudlog.exception(f"c4_companion GET {path} failed: {e}")
      self._send_json({"error": str(e)}, HTTPStatus.INTERNAL_SERVER_ERROR)

  def do_POST(self) -> None:
    path = unquote(urlparse(self.path).path)
    try:
      if not self._authenticated():
        self.close_connection = True
        return self._send_json({"error":"LAN only"}, 403)
      clen = int(self.headers.get("Content-Length", "0"))
      if not 0 <= clen <= 65536 or self.headers.get_content_type() != "application/json" or (
          "Origin" in self.headers and self.headers["Origin"] != "http://" + self.headers.get("Host", "")):
        self.close_connection = True
        return self._send_json({"error": "invalid request"}, 400)
      body = json.loads(self.rfile.read(clen))
      if not isinstance(body, dict):
        raise ValueError("expected object")
      if not ACCESS.lock.acquire(False):
        return self._send_json({"error": "设备正在处理其他操作，请稍后再试"}, 409)
      try:
        if path in ("/api/pair/start", "/api/pair", "/api/unpair"):
          # Pairing code removed; keep endpoints as no-op for older iOS app builds.
          result = {"ok": True}
        else:
          _require_parked()
          result = self._write(path, body)
      finally:
        ACCESS.lock.release()
      self._send_json(result, 200)
    except PermissionError as e:
      self._send_json({"error": str(e)}, 423)
    except (ValueError, FileNotFoundError) as e:
      self._send_json({"error": str(e)}, 400)
    except Exception:
      cloudlog.exception("companion write failed")
      self._send_json({"error": "write failed"}, 500)

  def _write(self, path, body):
    if path in ("/api/logs/delete-preview", "/api/logs/delete"):
      _require_maintenance()
      if not _MUX_LOCK.acquire(False):
        raise ValueError("录像或日志正在读取，请稍后再试")
      try:
        if REPORTS.job.get("state") == "working":
          raise ValueError("日志正在导出，请稍后再试")
        if path == "/api/logs/delete-preview":
          return LOG_CLEANUP.preview(REALDATA_DIR, body, _current_route, _require_maintenance)
        try:
          return LOG_CLEANUP.execute(REALDATA_DIR, body, _current_route, _require_maintenance)
        finally:
          with REPORTS.lock:
            REPORTS.index_time = 0.
      finally:
        _MUX_LOCK.release()
    if path == "/api/storage/clear":
      return _storage(body)
    if path in ("/api/driving", "/api/gps", "/api/software", "/api/backup", "/api/logs/export", "/api/logs/cancel", "/api/system/reboot", "/api/system/onroad_cycle"):
      _require_maintenance()
      if path == "/api/gps":
        return TOOLS.request(body.get("seconds"), _offroad_models_ready)
      if path == "/api/driving":
        return maintenance.apply_settings(body)
      if path == "/api/software":
        return maintenance.update(self.params, body.get("action"))
      if path == "/api/backup":
        return _driver_backup(body)
      if path == "/api/logs/cancel":
        return REPORTS.status(body.get("id"), True)
      if path == "/api/logs/export":
        route = body.get("route")
        return REPORTS.start(REALDATA_DIR, _current_route(), body,
                             lambda: _offroad_models_ready() and _current_route() != route,
                             dict(system=maintenance.system_info(self.params, TOOLS), gpu=DIAG.details(),
                                  progress=maintenance.settings()["progress"]))
    if path == "/api/drive_sync" and isinstance(body.get("enabled"), bool):
      ACCESS.save(ACCESS.devices, body["enabled"])
    elif path == "/api/config":
      return _apply_config(body)
    elif path == "/api/models/select":
      return _select_model(self.params, str(body.get("source", "")), str(body.get("ref", "")))
    elif path == "/api/models/delete":
      return _delete_model(self.params, str(body.get("source", "")), str(body.get("file_name", "")))
    elif path == "/api/dashcam/delete_route":
      return _delete_route(str(body.get("route", "")))
    elif path == "/api/system/onroad_cycle" and body.get("confirm") is True:
      self.params.put_bool("OnroadCycleRequested", True)
    elif path == "/api/system/reboot" and body.get("confirm") is True:
      threading.Timer(.5, lambda: _offroad_models_ready() and subprocess.run(["sudo", "reboot"], check=False)).start()
    else:
      raise ValueError("unknown operation or missing confirmation")
    return {"ok": True}


def _snapshot(path, query):
  global _DEMAND
  off = _parked()
  ts, started = _STATE
  if not off and not (ACCESS.sync and started is True and 0 <= _now() - ts < 2):
    raise PermissionError("parking required")
  models_ready = _offroad_models_ready()
  base = {"is_offroad": off, "models_ready": models_ready, "in_park_awake": off and not models_ready, "drive_sync": ACCESS.sync}
  if query.get("fields") == ["access"]:
    return base
  if time.monotonic() >= _DEMAND:
    _READY.clear()
    _DEMAND = time.monotonic() + 7
    _WAKE.set()
  else:
    _DEMAND = time.monotonic() + 7
  if not _READY.is_set():
    _READY.wait(1.5)
    if _parked() != off or (not off and not (ACCESS.sync and _STATE[1] is True and 0 <= _now() - _STATE[0] < 2)):
      raise PermissionError("parking state changed")
  snap = _SNAPSHOT
  if not snap or not (0 <= (time.monotonic() - snap["sample_mono"] if "sample_mono" in snap else time.time() - snap["ts"]) <= 6):
    raise ValueError("sampler unavailable")
  if path == "/api/gpu":
    return DIAG.details()
  result = {**snap, **base}
  if models_ready:
    with FAULTS.lock:
      result["fault_count"] = len(FAULTS.rows)
      if FAULTS.rows:
        result["latest_fault"] = FAULTS.rows[0]["kind"]
  if "p4" in snap and time.monotonic()-snap.get("sample_mono",0.) > .5:
    result["p4"] = dict(snap["p4"], front=None, rear=None)
  gpu = snap["gpu"]
  if gpu["online"] and (not _USB.get("present") or not 0 <= time.time() - gpu["sample_ts"] <= 15):
    result.update(gpu={"online": False}, chestnut_active=False)
  else:
    result["gpu"] = dict(gpu)
    if _now() - (gpu.get("exec_ts") or -10) >= 2:
      result["gpu"].update(model_exec_ms=None, p95_ms=None)
      result["chestnut_active"] = False
    if _now() - (gpu.get("fan_ts") or -10) >= 5:
      result["gpu"]["c4_fan_rpm"] = None
  return result


def _sample_loop():
  global _SNAPSHOT
  while True:
    try:
      FAULTS.flush()
      try:
        REPORTS.expire()
      except OSError:
        pass
      if time.monotonic() < _DEMAND:
        snap = _build_status(CompanionHandler.params)
      else:
        # Keep the flight recorder running without scanning P4/config, disk and thermal zones.
        params = CompanionHandler.params
        big = get_selected_bundle(params, "chestnut")
        idle = {"ts": time.time(), "gpu": _read_gpu_telemetry(params, big),
                "active_big_model": big.displayName if big else None,
                "chestnut_active_raw": params.get_bool("ChestnutActive")}
        DIAG.sample(idle, _USB)
        _WAKE.wait(5)
        _WAKE.clear()
        continue
      snap["chestnut_active_raw"] = snap["chestnut_active"]
      snap["chestnut_active"] &= snap["gpu"]["online"] and snap["chestnut_present"] and snap["gpu"]["model_exec_ms"] is not None
      DIAG.sample(snap, _USB)
      _SNAPSHOT = snap
      _READY.set()
    except Exception:
      cloudlog.exception("companion sampler failed")
    time.sleep(1 if _SNAPSHOT.get("p4", {}).get("online") else 2)


def _start_logs():
  sock = messaging.sub_sock("logMessage", conflate=False)
  while True:
    for msg in messaging.drain_sock(sock, wait_for_one=True):
      try:
        text = str(msg.logMessage)
        DIAG.observe(text)
        TOOLS.observe(text)
      except (ValueError, TypeError, AttributeError, RecursionError):
        continue


def _start_bonjour(port: int) -> subprocess.Popen | None:
  bin_path = shutil.which("avahi-publish-service")
  if not bin_path:
    return None
  try:
    return subprocess.Popen(
      [bin_path, "C4 Companion", "_c4companion._tcp", str(port), "path=/api/status"],
      stdout=subprocess.DEVNULL,
      stderr=subprocess.DEVNULL,
    )
  except OSError:
    return None


class CompanionServer(ThreadingHTTPServer):
  slots = threading.BoundedSemaphore(8)

  def process_request(self, request, client_address):
    if not self.slots.acquire(False):
      self.shutdown_request(request)
      return
    try:
      request.settimeout(15)
      super().process_request(request, client_address)
    except Exception:
      self.slots.release()
      raise

  def process_request_thread(self, request, client_address):
    try:
      super().process_request_thread(request, client_address)
    finally:
      self.slots.release()


def main() -> None:
  try:
    os.nice(10)
  except OSError:
    pass

  ACCESS.cancel()
  threading.Thread(target=TOOLS.watch, args=(messaging, _offroad_models_ready, CompanionHandler.params, cloudlog), daemon=True).start()
  for worker in (_telemetry_loop, _sample_loop, _start_logs):
    threading.Thread(target=worker, daemon=True).start()
  avahi = _start_bonjour(PORT)
  server = CompanionServer(("0.0.0.0", PORT), CompanionHandler)
  cloudlog.warning(f"c4_companion listening on 0.0.0.0:{PORT}")
  try:
    server.serve_forever()
  finally:
    server.server_close()
    if avahi is not None:
      avahi.terminate()


if __name__ == "__main__":
  main()
