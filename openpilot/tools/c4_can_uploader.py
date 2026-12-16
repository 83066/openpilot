#!/usr/bin/env python3
"""c4 CAN Log Collector & Offroad Auto-Uploader (WebDAV / SFTP / HTTP-PUT).

Features:
- Offroad-only: automatically skips whenever the vehicle is onroad (zero driving load).
- Lightweight full CAN: uploads filtered `rlog.zst` + `qlog.zst` + auto-generated `summary.json`
  (skips all large video files: fcamera/ecamera/dcamera/qcamera).
- Incremental: tracks uploaded segments in `/data/c4_can_uploaded.json` so segments are never re-uploaded.
- Safe: skips segments modified within the last 20s (in-progress writes).
- Multi-backend: supports `webdav` (NAS / Alist / 网盘), `sftp` (Linux server / NAS), and `http_put` (S3/OSS presigned or custom endpoint).

Usage:
  python3 /data/c4_can_uploader.py --init-config   # create /data/c4_can_uploader.json template
  python3 /data/c4_can_uploader.py --dry-run       # test scanning & summary generation without uploading
  python3 /data/c4_can_uploader.py --once          # run one upload pass now
  python3 /data/c4_can_uploader.py --daemon        # background loop (checks every 5 min when offroad)
"""
from __future__ import annotations

import argparse
import re
import tempfile
import hashlib
import json
import logging
import os
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from urllib.parse import quote

import requests

REALDATA_DIR = Path("/data/media/0/realdata")
CONFIG_PATH = Path("/data/c4_can_uploader.json")
STATE_PATH = Path("/data/c4_can_uploaded.json")
MIN_SEGMENT_AGE_S = 20.0  # *.lock check guards active loggerd writes; 20s lets post-drive upload start promptly
ALLOWED_LOG_FILES = ("rlog.zst", "qlog.zst")
CHUNK_SIZE_BYTES = 512 * 1024  # 512 KB resumable chunks for weak garage Wi-Fi / cellular
POST_DRIVE_SETTLE_S = 20.0     # wait after onroad->offroad before immediate upload
OFFROAD_CHECK_STEP_S = 5.0     # lightweight 5s edge-detection tick in daemon mode

CONFIG_TEMPLATE = {
  "enabled": True,
  "backend": "webdav",  # "webdav" | "sftp" | "http_put"
  "include_rlog": True,
  "include_qlog": True,
  "generate_summary": True,
  "max_segments_per_run": 20,
  "poll_interval_s": 300,
  "webdav": {
    "base_url": "https://your-nas-or-alist.example.com/dav/c4_logs",
    "username": "your_username",
    "password": "your_password",
    "verify_ssl": True,
  },
  "sftp": {
    "host": "192.168.1.100",
    "port": 22,
    "username": "root",
    "remote_dir": "/data/c4_logs",
    "identity_file": "/home/comma/.ssh/id_ed25519",
  },
  "http_put": {
    "base_url": "https://your-oss-or-server.example.com/c4_logs",
    "headers": {
      "Authorization": "Bearer YOUR_TOKEN",
    },
    "verify_ssl": True,
  },
}


def is_offroad() -> bool:
  """Check openpilot IsOffroad param safely without requiring full openpilot import."""
  p = Path("/data/params/d/IsOffroad")
  try:
    return p.read_text().strip() == "1" and p.with_name("IsEngaged").read_text().strip() == "0"
  except OSError:
    # Fail closed: only upload when IsOffroad is explicitly confirmed as "1"
    return False


def rejoin_saved_wifi_if_parked() -> None:
  """Inspired by StarPilot 4d616f7: if parked and wlan0 is disconnected, rescan and rejoin saved Wi-Fi."""
  if not is_offroad():
    return
  try:
    st = subprocess.run(["nmcli", "-t", "-f", "DEVICE,STATE", "device"], capture_output=True, text=True, timeout=10)
    if "wlan0:connected" in st.stdout:
      return
    if "wlan0:disconnected" not in st.stdout:
      return
    logging.info("Parked with wlan0 disconnected; rescanning saved Wi-Fi networks...")
    subprocess.run(["nmcli", "device", "wifi", "rescan"], capture_output=True, timeout=15)
    time.sleep(3)
    avail = subprocess.run(["nmcli", "-t", "-f", "SSID", "device", "wifi", "list"], capture_output=True, text=True, timeout=10)
    avail_ssids = {s.strip() for s in avail.stdout.splitlines() if s.strip()}
    if not avail_ssids:
      return
    saved = subprocess.run(["nmcli", "-t", "-f", "NAME,TYPE,TIMESTAMP", "connection", "show"], capture_output=True, text=True, timeout=10)
    candidates = []
    for line in saved.stdout.splitlines():
      parts = line.split(":")
      if len(parts) >= 3 and parts[1] == "802-11-wireless":
        name = parts[0]
        ts = int(parts[2]) if parts[2].isdigit() else 0
        # Match either exact SSID or openpilot's "openpilot connection <SSID>" naming
        ssid = name.replace("openpilot connection ", "", 1)
        if ssid in avail_ssids or name in avail_ssids:
          candidates.append((ts, name))
    candidates.sort(reverse=True)
    for _, conn_name in candidates[:2]:
      res = subprocess.run(["nmcli", "connection", "up", conn_name], capture_output=True, text=True, timeout=25)
      if res.returncode == 0:
        logging.info(f"Rejoined saved Wi-Fi connection: {conn_name}")
        return
  except Exception as e:
    logging.debug(f"Wi-Fi rejoin check skipped: {e}")


def load_json(path: Path, default):
  try:
    return json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return default


def save_json_atomic(path: Path, data) -> None:
  tmp = path.with_suffix(path.suffix + ".tmp")
  tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
  os.replace(tmp, path)


def collect_c4_snapshot() -> dict:
  """Collect privacy-safe c4 behavior/config/model snapshot (no VIN, IP, keys, or tokens)."""
  snap: dict = {}
  cfg_p = Path("/data/tesla_custom_config.json")
  if cfg_p.is_file():
    try:
      snap["tesla_custom_config"] = json.loads(cfg_p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
      pass

  flags = {}
  for name in ("tlssc", "coexist", "lc_abort", "auto_personality", "auto_lc_smooth",
               "cutin_assist", "tlssc_alert", "coop_steer", "side_avoid", "blinker_pause_lat", "cem"):
    fp = Path(f"/data/tesla_{name}")
    if fp.is_file():
      try:
        flags[name] = fp.read_text(encoding="utf-8").strip() in ("1", "true", "on", "yes")
      except OSError:
        pass
  if flags:
    snap["tesla_flags"] = flags

  params_dir = Path("/data/params/d")
  for key in ("Mads", "MadsSteeringMode", "AutoLaneChangeTimer", "ChestnutSeen"):
    kp = params_dir / key
    if kp.is_file():
      try:
        snap[key] = kp.read_text(encoding="utf-8").strip()
      except OSError:
        pass
  for key in ("ModelManager_ActiveBundle", "ModelManager_ActiveBundleChestnut"):
    kp = params_dir / key
    if kp.is_file():
      try:
        b = json.loads(kp.read_text(encoding="utf-8"))
        if isinstance(b, dict):
          snap[key] = b.get("internalName") or b.get("displayName")
      except (OSError, ValueError):
        pass

  try:
    res = subprocess.run(["git", "-C", "/data/openpilot", "rev-parse", "--short", "HEAD"],
                         capture_output=True, text=True, timeout=5)
    if res.returncode == 0 and res.stdout.strip():
      snap["openpilot_commit"] = res.stdout.strip()
  except Exception:
    pass
  return snap


def generate_segment_summary(seg_dir: Path) -> dict:
  """Generate a compact privacy-safe driving & CAN diagnostic summary from qlog.zst."""
  qlog = seg_dir / "qlog.zst"
  summary: dict = {
    "segment": seg_dir.name,
    "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    "files": {
      name: (seg_dir / name).stat().st_size
      for name in ALLOWED_LOG_FILES
      if (seg_dir / name).exists()
    },
    "c4_snapshot": collect_c4_snapshot(),
  }
  if not qlog.exists():
    summary["note"] = "qlog.zst not found"
    return summary

  try:
    if "/data/openpilot" not in sys.path:
      sys.path.insert(0, "/data/openpilot")
    if "/data/openpilot/opendbc_repo" not in sys.path:
      sys.path.insert(0, "/data/openpilot/opendbc_repo")
    from openpilot.tools.lib.logreader import LogReader

    lr = LogReader(str(qlog))
    t_first = None
    t_last = None
    v_max_kph = 0.0
    a_min = 0.0
    a_max = 0.0
    enabled_frames = 0
    total_sd_frames = 0
    bsm_left = 0
    bsm_right = 0
    coop_frames = 0
    max_steer_torque = 0.0
    harsh_brake_frames = 0
    max_lat_accel = 0.0
    lc_states = Counter()
    speed_limits = Counter()
    can_bus_counts = Counter()
    rx_invalid_max = False
    tx_blocked_max = 0
    op_enabled_now = False
    v_ego_now = 0.0

    for msg in lr:
      w = msg.which()
      if t_first is None:
        t_first = msg.logMonoTime
      t_last = msg.logMonoTime

      if w == "carState":
        cs = msg.carState
        v_ego_now = float(cs.vEgo)
        v_kph = v_ego_now * 3.6
        if v_kph > v_max_kph:
          v_max_kph = v_kph
        if cs.aEgo < a_min:
          a_min = float(cs.aEgo)
        if cs.aEgo > a_max:
          a_max = float(cs.aEgo)
        if op_enabled_now and cs.aEgo < -2.6:
          harsh_brake_frames += 1
        tq = abs(float(cs.steeringTorque))
        if tq > max_steer_torque:
          max_steer_torque = tq
        if op_enabled_now and 0.5 <= tq <= 2.5:
          coop_frames += 1
        if cs.leftBlindspot:
          bsm_left += 1
        if cs.rightBlindspot:
          bsm_right += 1
      elif w == "carStateSP":
        lim = int(round(float(msg.carStateSP.speedLimit) * 3.6))
        if lim > 0:
          speed_limits[str(lim)] += 1
      elif w == "selfdriveState":
        total_sd_frames += 1
        op_enabled_now = bool(msg.selfdriveState.enabled)
        if op_enabled_now:
          enabled_frames += 1
      elif w == "controlsState":
        curv = abs(float(msg.controlsState.curvature))
        lat_a = curv * (v_ego_now ** 2)
        if lat_a > max_lat_accel:
          max_lat_accel = lat_a
      elif w == "modelV2":
        lc_states[str(msg.modelV2.meta.laneChangeState)] += 1
      elif w == "pandaStates":
        for ps in msg.pandaStates:
          if ps.safetyRxChecksInvalid:
            rx_invalid_max = True
          if ps.safetyTxBlocked > tx_blocked_max:
            tx_blocked_max = int(ps.safetyTxBlocked)
      elif w == "can":
        for c in msg.can:
          can_bus_counts[str(c.src)] += 1

    dur_s = ((t_last - t_first) * 1e-9) if (t_first is not None and t_last is not None) else 0.0
    advice = []
    if harsh_brake_frames >= 5 or a_min < -3.0:
      advice.append("检测到较重制动，建议将「红绿灯刹停」调为「柔和」或开启「加塞缓刹」。")
    if max_lat_accel > 2.4:
      advice.append("弯道横向加速度偏高(>2.4 m/s²)，建议确认 SCC-V/SCC-M 弯道减速已开启。")
    if enabled_frames > 20 and coop_frames / max(1, enabled_frames) > 0.15:
      advice.append("人机混控转向介入较频繁，如觉得方向盘偏沉可将「人机混控转向」调为「灵敏」。")
    if rx_invalid_max:
      advice.append("检测到 Panda safetyRxChecksInvalid，请排查 CAN 帧率/接线。")
    if not advice:
      advice.append("本段各项纵横向舒适度与安全指标表现平稳，无需调整。")

    summary["telemetry"] = {
      "duration_s": round(dur_s, 1),
      "v_max_kph": round(v_max_kph, 1),
      "a_min_ms2": round(a_min, 2),
      "a_max_ms2": round(a_max, 2),
      "harsh_brake_frames": harsh_brake_frames,
      "max_lat_accel_ms2": round(max_lat_accel, 2),
      "coop_steer_frames": coop_frames,
      "max_steer_torque_nm": round(max_steer_torque, 2),
      "op_enabled_ratio": round(enabled_frames / max(1, total_sd_frames), 3),
      "blindspot_left_frames": bsm_left,
      "blindspot_right_frames": bsm_right,
      "lane_change_states": dict(lc_states),
      "speed_limits_kph": dict(speed_limits),
      "safety_rx_invalid": rx_invalid_max,
      "safety_tx_blocked_max": tx_blocked_max,
      "can_frames_by_bus": dict(can_bus_counts),
    }
    summary["tuning_advice"] = advice
  except Exception as e:
    summary["summary_error"] = str(e)

  return summary


def upload_webdav(cfg: dict, seg_name: str, local_files: list[tuple[str, Path]]) -> None:
  wd = cfg["webdav"]
  base = wd["base_url"].rstrip("/")
  auth = (wd["username"], wd["password"]) if wd.get("username") else None
  verify = bool(wd.get("verify_ssl", True))

  # Ensure remote segment directory exists (MKCOL; 201 Created or 405 Already Exists are OK)
  seg_url = f"{base}/{quote(seg_name)}"
  r = requests.request("MKCOL", seg_url, auth=auth, verify=verify, timeout=30)
  if r.status_code not in (200, 201, 204, 301, 302, 405):
    raise RuntimeError(f"WebDAV MKCOL {seg_url} failed: HTTP {r.status_code} {r.text[:200]}")

  for remote_name, local_path in local_files:
    file_url = f"{seg_url}/{quote(remote_name)}"
    with open(local_path, "rb") as f:
      resp = requests.put(file_url, data=f, auth=auth, verify=verify, timeout=180)
    if resp.status_code not in (200, 201, 204):
      raise RuntimeError(f"WebDAV PUT {file_url} failed: HTTP {resp.status_code} {resp.text[:200]}")


def upload_sftp(cfg: dict, seg_name: str, local_files: list[tuple[str, Path]]) -> None:
  sc = cfg["sftp"]
  host = sc["host"]
  port = str(sc.get("port", 22))
  user = sc["username"]
  remote_seg_dir = f"{sc['remote_dir'].rstrip('/')}/{seg_name}"
  ssh_opts = ["-o", "StrictHostKeyChecking=no", "-o", "BatchMode=yes", "-o", "ConnectTimeout=15"]
  if sc.get("identity_file"):
    ssh_opts += ["-i", sc["identity_file"]]

  subprocess.run(["ssh", *ssh_opts, "-p", port, f"{user}@{host}", f"mkdir -p '{remote_seg_dir}'"], check=True)
  for remote_name, local_path in local_files:
    subprocess.run(
      ["scp", *ssh_opts, "-P", port, str(local_path), f"{user}@{host}:{remote_seg_dir}/{remote_name}"],
      check=True,
    )


def _file_sha256(path: Path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    while True:
      b = f.read(256 * 1024)
      if not b:
        break
      h.update(b)
  return h.hexdigest()


def _upload_file_resumable(url: str, local_path: Path, headers: dict, verify: bool,
                           chunk_size: int = CHUNK_SIZE_BYTES, check_offroad: bool = True) -> None:
  total = local_path.stat().st_size
  if total == 0:
    return

  if check_offroad and not is_offroad():
    raise RuntimeError("onroad")
  # 1. Query server offset via HEAD (fallback to legacy PUT if endpoint does not support HEAD/PATCH)
  offset = 0
  try:
    hr = requests.head(url, headers=headers, verify=verify, timeout=20)
    if hr.status_code in (405, 501):
      with open(local_path, "rb") as f:
        resp = requests.put(url, data=f, headers=headers, verify=verify, timeout=180)
      if resp.status_code not in (200, 201, 204):
        raise RuntimeError(f"HTTP PUT {url} failed: HTTP {resp.status_code} {resp.text[:200]}")
      return
    if hr.status_code == 200:
      srv_off = int(hr.headers.get("X-Upload-Offset", "0"))
      if hr.headers.get("X-Upload-Complete") == "1" and srv_off == total:
        logging.info(f"Already complete on server ({total} B): {local_path.name}")
        return
      if 0 <= srv_off < total:
        offset = srv_off
  except requests.RequestException as e:
    logging.warning(f"HEAD {url} failed ({e}), starting from offset 0")

  file_sha = _file_sha256(local_path)
  with open(local_path, "rb") as f:
    while offset < total:
      if check_offroad and not is_offroad():
        raise RuntimeError("Paused mid-file: vehicle transitioned to onroad (progress saved on server)")
      f.seek(offset)
      chunk = f.read(chunk_size)
      if not chunk:
        break
      is_last = (offset + len(chunk) == total)
      patch_headers = {
        **headers,
        "Content-Type": "application/octet-stream",
        "X-Upload-Offset": str(offset),
        "X-Upload-Total": str(total),
      }
      if is_last:
        patch_headers["X-Upload-Sha256"] = file_sha

      last_err = None
      for attempt in range(3):
        if check_offroad and not is_offroad():
          raise RuntimeError("onroad")
        try:
          resp = requests.patch(url, data=chunk, headers=patch_headers, verify=verify, timeout=60)
          if resp.status_code in (200, 201, 204):
            offset = int(resp.headers.get("X-Upload-Offset", str(offset + len(chunk))))
            last_err = None
            break
          if resp.status_code == 409:
            srv_off = int(resp.headers.get("X-Upload-Offset", "0"))
            logging.info(f"Offset resync on {local_path.name}: {offset} -> {srv_off}")
            offset = srv_off if 0 <= srv_off < total else 0
            last_err = None
            break
          if resp.status_code in (405, 501):
            # Legacy server fallback
            f.seek(0)
            put_r = requests.put(url, data=f, headers=headers, verify=verify, timeout=180)
            if put_r.status_code not in (200, 201, 204):
              raise RuntimeError(f"HTTP PUT {url} failed: HTTP {put_r.status_code} {put_r.text[:200]}")
            return
          last_err = RuntimeError(f"HTTP PATCH {url} failed: HTTP {resp.status_code} {resp.text[:200]}")
        except requests.RequestException as e:
          last_err = e
        time.sleep(min(2.0 * (attempt + 1), 6.0))
      if last_err is not None:
        raise last_err


def upload_http_put(cfg: dict, seg_name: str, local_files: list[tuple[str, Path]], check_offroad: bool = True) -> None:
  hc = cfg["http_put"]
  base = hc["base_url"].rstrip("/")
  headers = dict(hc.get("headers") or {})
  verify = bool(hc.get("verify_ssl", True))
  chunk_size = int(hc.get("chunk_size_bytes", CHUNK_SIZE_BYTES))
  for remote_name, local_path in local_files:
    url = f"{base}/{quote(seg_name)}/{quote(remote_name)}"
    _upload_file_resumable(url, local_path, headers, verify, chunk_size=chunk_size, check_offroad=check_offroad)


def _uploaded_file_names(uploaded: dict, seg_name: str) -> set[str]:
  rec = uploaded.get(seg_name)
  if not isinstance(rec, dict):
    return set()
  files = rec.get("files")
  if isinstance(files, list):
    return set(files)
  # Legacy state entries without per-file tracking are treated as completed
  return {"rlog.zst", "qlog.zst"}


def _pending_segment_files(seg: Path, uploaded: dict, include_rlog: bool, include_qlog: bool) -> list[Path]:
  done = _uploaded_file_names(uploaded, seg.name)
  files: list[Path] = []
  if include_rlog and "rlog.zst" not in done and (seg / "rlog.zst").exists():
    files.append(seg / "rlog.zst")
  if include_qlog and "qlog.zst" not in done and (seg / "qlog.zst").exists():
    files.append(seg / "qlog.zst")
  return files


def list_ready_segments(uploaded: dict, include_rlog: bool, include_qlog: bool) -> list[Path]:
  if not REALDATA_DIR.exists():
    return []
  now = time.time()
  segs = sorted(p for p in REALDATA_DIR.iterdir() if p.is_dir() and not p.is_symlink() and "--" in p.name)
  ready: list[Path] = []
  for seg in segs:
    # Skip segments still being written/compressed by loggerd (e.g. rlog.lock / qlog.lock)
    if any(seg.glob("*.lock")):
      continue
    files = _pending_segment_files(seg, uploaded, include_rlog, include_qlog)
    if not files:
      continue
    newest_mtime = max(f.stat().st_mtime for f in files)
    if (now - newest_mtime) < MIN_SEGMENT_AGE_S:
      continue
    ready.append(seg)
  return sorted(ready, key=lambda seg: seg.stat().st_mtime_ns)


def sanitize(src, dest):
  """Stream unpacked, word-aligned Cap'n Proto records. Never fall back to the input."""
  import struct
  import zstandard as zstd
  if "/data/openpilot" not in sys.path:
    sys.path.insert(0, "/data/openpilot")
  from openpilot.cereal import log
  if src.is_symlink() or src.name not in ALLOWED_LOG_FILES:
    raise ValueError("unexpected log source")
  kept = removed = 0
  with src.open("rb") as inp, dest.open("xb") as out, zstd.ZstdDecompressor().stream_reader(inp) as reader, \
       zstd.ZstdCompressor(level=2).stream_writer(out) as writer:
    while first := reader.read(4):
      n = struct.unpack("<I", first)[0]+1
      if n > 512:
        raise ValueError("invalid segment count")
      sizes = reader.read(4*n)
      length = 8*sum(struct.unpack(f"<{n}I", sizes)) + (4 if n%2 == 0 else 0)
      if not 0 < length <= 32*1024**2:
        raise ValueError("invalid event length")
      body = reader.read(length)
      if len(body) != length:
        raise ValueError("short event")
      raw = first + sizes + body
      with log.Event.from_bytes(raw) as event:
        key = event.which()
        if ("thumbnail" in key.lower() or key.endswith("EncodeData") or key == "rawAudioData"
            or (key.endswith("CameraState") and getattr(event, key).image)):
          removed += 1
          continue
      writer.write(raw)
      kept += 1
  if not kept:
    raise ValueError("no events")
  return kept, removed


def upload_p4(cfg, state, limit):
  import zstandard as zstd
  done = state.setdefault("p4", {})
  count = 0
  for path in sorted(Path("/data/p4_ch_logs").glob("ch-*.jsonl"), reverse=True):
    match = re.fullmatch(r"ch-([0-9a-f]{8}--[0-9a-f]{10})-([0-9]+)\.jsonl", path.name)
    if not match or path.is_symlink() or not path.is_file() or path.name in done:
      continue
    if count >= limit or not is_offroad():
      break
    st = path.stat()
    if not st.st_size or time.time()-st.st_mtime < MIN_SEGMENT_AGE_S:
      continue
    with tempfile.TemporaryDirectory(dir="/data") as tmp:
      output = Path(tmp)/"p4.jsonl.zst"
      with path.open("rb") as src, output.open("wb") as dst:
        zstd.ZstdCompressor(level=3).copy_stream(src, dst)
      if path.stat().st_mtime_ns != st.st_mtime_ns:
        continue
      upload_http_put(cfg, match[1]+"--p4-"+match[2], [(output.name, output)])
      done[path.name] = _file_sha256(output)
      save_json_atomic(STATE_PATH, state)
      count += 1
  return count


def run_once(cfg: dict, dry_run: bool = False) -> int:
  if not cfg.get("enabled", True):
    logging.info("Uploader disabled in config.")
    return 0
  if not dry_run and not is_offroad():
    logging.info("Vehicle is onroad; skipping upload pass.")
    return 0

  state = load_json(STATE_PATH, {"uploaded": {}})
  uploaded: dict = state.setdefault("uploaded", {})

  include_rlog = bool(cfg.get("include_rlog", True))
  include_qlog = bool(cfg.get("include_qlog", True))
  gen_summary = bool(cfg.get("generate_summary", True))
  max_segs = int(cfg.get("max_segments_per_run", 20))
  backend = cfg.get("backend", "webdav")

  p4_count = 0
  if backend == "http_put" and not dry_run:
    try:
      p4_count = upload_p4(cfg, state, max_segs)
    except Exception as e:
      logging.error("P4 upload paused: %s", e)
  ready = list_ready_segments(uploaded, include_rlog, include_qlog)
  if not ready:
    logging.info("No new completed segments to upload.")
    return p4_count

  # Upload newest segments first so latest road tests arrive immediately
  targets = list(reversed(ready))[:max_segs]
  logging.info(f"Found {len(ready)} pending segments; processing {len(targets)} (backend={backend}, dry_run={dry_run}).")

  ok_count = 0
  for seg in targets:
    if not dry_run and not is_offroad():
      logging.info("Transitioned to onroad; pausing uploads immediately.")
      break

    pending = _pending_segment_files(seg, uploaded, include_rlog, include_qlog)
    if not pending:
      continue
    files_to_send: list[tuple[str, Path]] = [(p.name, p) for p in pending]

    tmp_summary: Path | None = None
    if gen_summary:
      summary = generate_segment_summary(seg)
      tmp_summary = Path(f"/tmp/c4_summary_{seg.name}.json")
      tmp_summary.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
      files_to_send.append(("summary.json", tmp_summary))

    total_mb = sum(p.stat().st_size for _, p in files_to_send) / (1024 * 1024)
    if dry_run:
      logging.info(f"[DRY-RUN] {seg.name}: {[n for n, _ in files_to_send]} ({total_mb:.2f} MB)")
      if tmp_summary:
        print(tmp_summary.read_text(encoding="utf-8"))
        tmp_summary.unlink(missing_ok=True)
      ok_count += 1
      continue

    try:
      with tempfile.TemporaryDirectory(dir="/data") as tmp:
        filtered = []
        for name, src in files_to_send:
          if name == "summary.json":
            filtered.append((name, src))
          else:
            dest = Path(tmp)/name
            sanitize(src, dest)
            filtered.append((name, dest))
        if not is_offroad():
          break
        if backend == "webdav":
          upload_webdav(cfg, seg.name, filtered)
        elif backend == "sftp":
          upload_sftp(cfg, seg.name, filtered)
        elif backend == "http_put":
          upload_http_put(cfg, seg.name, filtered)
        else:
          raise ValueError(f"Unsupported backend: {backend}")
  
      prev_done = _uploaded_file_names(uploaded, seg.name)
      now_done = sorted(prev_done | {n for n, _ in files_to_send if n != "summary.json"})
      uploaded[seg.name] = {
        "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
        "mb": round(total_mb, 2),
        "backend": backend,
        "files": now_done,
      }
      save_json_atomic(STATE_PATH, state)
      logging.info(f"Uploaded {seg.name} ({total_mb:.2f} MB) via {backend}.")
      ok_count += 1
    except Exception as e:
      logging.error(f"Failed to upload {seg.name}: {e}")
      break
    finally:
      if tmp_summary:
        tmp_summary.unlink(missing_ok=True)

  return max(ok_count, p4_count)


def main() -> None:
  parser = argparse.ArgumentParser(description="c4 CAN Log Collector & Offroad Auto-Uploader")
  parser.add_argument("--init-config", action="store_true", help="Write template config to /data/c4_can_uploader.json")
  parser.add_argument("--dry-run", action="store_true", help="Scan newest segment & print summary without uploading")
  parser.add_argument("--once", action="store_true", help="Run one upload pass and exit")
  parser.add_argument("--daemon", action="store_true", help="Run continuously, uploading when offroad")
  parser.add_argument("--status", action="store_true", help="Show uploaded vs pending segment counts")
  parser.add_argument("--max", type=int, default=None, help="Override max segments per run")
  args = parser.parse_args()

  logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s")

  if args.init_config:
    if CONFIG_PATH.exists():
      print(f"Config already exists at {CONFIG_PATH} (not overwriting).")
    else:
      save_json_atomic(CONFIG_PATH, CONFIG_TEMPLATE)
      os.chmod(CONFIG_PATH, 0o600)
      print(f"Created template config at {CONFIG_PATH} (chmod 600). Please edit credentials.")
    return

  cfg = load_json(CONFIG_PATH, CONFIG_TEMPLATE)
  if args.max is not None:
    cfg["max_segments_per_run"] = args.max

  if args.status:
    state = load_json(STATE_PATH, {"uploaded": {}})
    uploaded = state.get("uploaded", {})
    pending = list_ready_segments(uploaded, cfg.get("include_rlog", True), cfg.get("include_qlog", True))
    print(f"Uploaded: {len(uploaded)} segments | Pending: {len(pending)} segments | Offroad: {is_offroad()}")
    return

  if args.dry_run:
    if args.max is None:
      cfg["max_segments_per_run"] = 1
    run_once(cfg, dry_run=True)
    return

  if args.daemon:
    interval = max(30, int(cfg.get("poll_interval_s", 300)))
    logging.info(f"Starting c4 CAN uploader daemon (post-drive immediate trigger + {interval}s offroad poll)...")
    os.nice(10)
    prev_offroad = is_offroad()
    last_pass_ts = -interval
    clock_offset = time.time() - time.monotonic()
    while True:
      now_mono = time.monotonic()
      offset = time.time() - now_mono
      if abs(offset - clock_offset) > 5:
        last_pass_ts = -interval
      clock_offset = offset
      cur_offroad = is_offroad()
      drive_just_ended = (not prev_offroad) and cur_offroad
      prev_offroad = cur_offroad

      if drive_just_ended:
        logging.info(f"Drive ended (onroad -> offroad); waiting {POST_DRIVE_SETTLE_S:.0f}s for loggerd flush then uploading...")
        time.sleep(POST_DRIVE_SETTLE_S)
        if not is_offroad():
          continue
      if cur_offroad and (drive_just_ended or now_mono - last_pass_ts >= interval):
        cfg = load_json(CONFIG_PATH, CONFIG_TEMPLATE)
        full_batch = False
        try:
          rejoin_saved_wifi_if_parked()
          count = run_once(cfg, dry_run=False)
          full_batch = count >= max(1, int(cfg.get("max_segments_per_run", 20)))
        except Exception as e:
          logging.error(f"Daemon pass error: {e}")
        last_pass_ts = -interval if full_batch else time.monotonic()

      time.sleep(OFFROAD_CHECK_STEP_S)
  else:
    run_once(cfg, dry_run=False)


if __name__ == "__main__":
  main()
