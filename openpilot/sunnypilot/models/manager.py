"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import asyncio
from openpilot.system.hardware import cloud_ready
import itertools
import os
import re
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import requests
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.hardware.hw import Paths

from openpilot.cereal import messaging, custom, log
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.sunnypilot.models.default_bootstrap import CARRY_OVER_KEY, carry_over_picks, find_default_bundle, maybe_apply_default_model
from openpilot.sunnypilot.models.fetcher import ModelFetcher
from openpilot.sunnypilot.models.fetcher_zp import ModelFetcherZP, _is_jetlinks
from openpilot.sunnypilot.models.mirrors import candidate_download_urls, get_via_doh, is_html_hijack, mark_preferred
from openpilot.sunnypilot.models.helpers import (ACTIVE_BUNDLE_KEYS, _bundle_artifacts, _bundle_is_valid_locally, _bundle_needs_reset, _parse_active_bundle,
                                                  get_active_bundle, get_selected_bundle, resolve_bundle_by_ref, validate_active_bundles, verify_file)
from openpilot.sunnypilot.models.model_files import file_matches
from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL_REF, DEFAULT_MODEL_REF
from openpilot.sunnypilot.system.opc4_model_choices import (get_choice_seq, is_default_choice, is_set_aside, kept_files, record_manual_choice,
                                                             runnable_fallbacks, saved_bundle, snapshot_model_choices)

# (connect, read) seconds. read is per-request inactivity, not a total cap
DOWNLOAD_TIMEOUT = (30, 30)
DOWNLOAD_BACKOFF_S = (5.0, 15.0, 30.0, 60.0, 300.0)  # waits between attempts of a failing download, then it is dropped
# 6 concurrent 4 MB pieces balance mobile/portable-WiFi stability and link saturation with lower retry waste
MAX_CONCURRENT_PIECES = 2
PIECE_SIZE = 4 * 1024 * 1024
PIECE_ATTEMPTS = 3
PIECE_BACKOFF = 1.0  # seconds, growing linearly: waits 1 s then 2 s between a piece's three attempts
TRANSIENT_HTTP_STATUS = frozenset({408, 429, 500, 502, 503, 504})
REPORT_INTERVAL = 0.5  # seconds between progress publications
# byte ranges count encoded bytes but iter_content yields decoded ones, so ask for an unencoded body
NO_COMPRESSION = {"Accept-Encoding": "identity"}
SPEED_SMOOTHING = 0.7  # weight of the previous speed sample in the published speed
SPEED_FLOOR = 0.05 * 1024 ** 2  # bytes/s; anything slower would only display as 0.0 MB/s, so it reads as no rate
# what the comma says about the chestnut's model offroad; the downloading one pulses the chestnut icon
CHESTNUT_ALERTS = ("Offroad_ChestnutModelDownloading", "Offroad_ChestnutModelMissing")


class DownloadCancelled(Exception):
  pass


def _is_transient(e: BaseException) -> bool:
  if isinstance(e, requests.HTTPError):
    return e.response is not None and e.response.status_code in TRANSIENT_HTTP_STATUS
  return isinstance(e, (requests.ConnectionError, requests.Timeout, requests.exceptions.ChunkedEncodingError))


class _Progress:
  def __init__(self):
    self._bytes = 0
    self._lock = threading.Lock()

  def add_bytes(self, n: int) -> None:
    with self._lock:
      self._bytes += n

  def snapshot(self) -> int:
    with self._lock:
      return self._bytes


def _piece_ranges(total: int, piece_size: int) -> list[tuple[int, int]]:
  return [(start, min(start + piece_size, total)) for start in range(0, total, piece_size)]


def _prepare_target(path: str, total: int) -> None:
  with open(path, "wb") as f:
    f.truncate(total)


def _content_range_total(response: requests.Response) -> int | None:
  if response.status_code != 206:
    return None
  match = re.fullmatch(r"bytes \d+-\d+/(\d+)", response.headers.get("Content-Range", ""))
  return int(match.group(1)) if match else None


def _probe_size(url: str, timeout: tuple[float, float] | float = DOWNLOAD_TIMEOUT, *, use_doh: bool = False) -> tuple[int, bool]:
  headers = {**NO_COMPRESSION, "Range": "bytes=0-0"}
  if use_doh:
    resp = get_via_doh(url, headers=headers, stream=True, timeout=timeout)
    if resp is None:
      raise requests.exceptions.ConnectionError(f"DoH resolution failed for {url}")
  else:
    resp = requests.get(url, headers=headers, stream=True, timeout=timeout)
  with resp as response:
    response.raise_for_status()
    if is_html_hijack(response):
      raise requests.exceptions.ContentDecodingError(f"HTML hijack response from {url}")
    total = _content_range_total(response)
    if total is not None:
      return total, True
    return int(response.headers.get("Content-Length", 0)), False


def _probe_source(url: str, idx: int, short_timeout: bool) -> tuple[int, bool, bool]:
  timeout = (5, 10) if short_timeout else DOWNLOAD_TIMEOUT
  try:
    total, ranged = _probe_size(url, timeout=timeout)
    return total, ranged, False
  except requests.RequestException:
    if idx == 0:
      raise
    total, ranged = _probe_size(url, timeout=timeout, use_doh=True)
    return total, ranged, True


def _fetch_piece(url: str, path: str, index: int, start: int, end: int | None, progress: _Progress,
                 cancel: threading.Event, block_size: int, *, use_doh: bool = False) -> None:
  headers = {**NO_COMPRESSION, "Range": f"bytes={start}-{end - 1}"} if end is not None else NO_COMPRESSION
  label = f"{os.path.basename(path)} piece {index}"
  for attempt in range(PIECE_ATTEMPTS):
    written = 0
    try:
      if use_doh:
        resp = get_via_doh(url, headers=headers, stream=True, timeout=DOWNLOAD_TIMEOUT)
        if resp is None:
          raise requests.exceptions.ConnectionError(f"DoH resolution failed for {url}")
      else:
        resp = requests.get(url, headers=headers, stream=True, timeout=DOWNLOAD_TIMEOUT)
      with resp as response:
        response.raise_for_status()
        if end is not None and response.status_code != 206:
          raise ValueError(f"server ignored byte range for {label}")
        with open(path, "r+b") as f:
          f.seek(start)
          for block in response.iter_content(chunk_size=block_size):
            if cancel.is_set():
              raise DownloadCancelled("Download cancelled")
            f.write(block)
            written += len(block)
            progress.add_bytes(len(block))
          if end is None:
            f.truncate()  # unknown length: the body defines the file size
          if end is not None and written != end - start:
            raise requests.exceptions.ConnectionError(f"short read: {written} of {end - start} bytes")
      return
    except requests.RequestException as e:
      progress.add_bytes(-written)  # the piece restarts from scratch
      if not _is_transient(e) or attempt == PIECE_ATTEMPTS - 1:
        raise
      cloudlog.warning(f"retrying {label} after {type(e).__name__}: {e}")
      if cancel.wait(PIECE_BACKOFF * (1 + attempt)):
        raise DownloadCancelled("Download cancelled") from None


class ModelManagerSP:
  """Manages model downloads and status reporting"""

  def __init__(self):
    self.params = Params()
    self.model_fetcher = ModelFetcherZP(self.params)
    self.pm = messaging.PubMaster(["modelManagerSP"])
    self.sm = messaging.SubMaster(["deviceState"])
    self.chestnut_present = False
    self.chestnut_seen = False  # ChestnutSeen: hardwared latches it, as the board may only have power onroad
    self.online = False
    self._prev_online = False
    self._fail_counts: dict[str, int] = {}
    self._retry_after: dict[str, float] = {}
    self._unresolved_ticks: dict[str, int] = {}
    self._auto_refs: set[str] = set()
    self._retry_ref: str | None = None  # left queued by a failed attempt, waiting for _retry_after
    self._retry_written: tuple[int, int] | None = None  # that ref as the param held it then, see _ref_written
    self.available_models: list[custom.ModelManagerSP.ModelBundle] = []
    self.source_models: dict[str, list[custom.ModelManagerSP.ModelBundle]] = {}
    self.selected_bundle: custom.ModelManagerSP.ModelBundle = None
    self.active_bundle: custom.ModelManagerSP.ModelBundle = get_active_bundle(self.params, chestnut=self.chestnut_present)
    self._block_size = 128 * 1000  # 128 KB network read blocks
    self._download_start_times: dict[str, float] = {}  # Track start time per model
    self._download_ref: bytes | str | None = None
    self._big_files_checked: set[str] = set()  # refs whose files were looked for with a chestnut fitted
    # the manager stops mid-download when the comma goes onroad, so start with both alerts down
    self._chestnut_alerts: dict[str, bool | None] = dict.fromkeys(CHESTNUT_ALERTS)
    for name in CHESTNUT_ALERTS:
      self._set_chestnut_alert(name, False)

  @property
  def chestnut_owner(self) -> bool:
    return self.chestnut_present or self.chestnut_seen

  def _set_chestnut_alert(self, name: str, show: bool) -> None:
    if self._chestnut_alerts[name] != show:
      self._chestnut_alerts[name] = show
      set_offroad_alert(name, show)

  def _download_interrupted(self) -> bool:
    # only removal cancels: a different ref is a queued selection that
    # _release_download_ref leaves in place for the next tick
    return self.params.get("ModelManager_DownloadRef") is None

  def _release_download_ref(self) -> None:
    if self.params.get("ModelManager_DownloadRef") == self._download_ref:
      self.params.remove("ModelManager_DownloadRef")
    self._download_ref = None

  def _sync_artifact_progress(self, source_artifact) -> None:
    if not self.selected_bundle:
      return
    for model in self.selected_bundle.models:
      artifact = model.artifact
      if artifact is not source_artifact and artifact.fileName == source_artifact.fileName:
        artifact.downloadProgress.status = source_artifact.downloadProgress.status
        artifact.downloadProgress.progress = source_artifact.downloadProgress.progress
        artifact.downloadProgress.eta = source_artifact.downloadProgress.eta
        artifact.downloadProgress.speed = source_artifact.downloadProgress.speed

  def _calculate_eta(self, filename: str, progress: float) -> int:
    if filename not in self._download_start_times or progress <= 0:
      return 60  # Default ETA for new downloads

    elapsed_time = time.monotonic() - self._download_start_times[filename]
    if elapsed_time <= 0:
      return 60

    total_estimated_time = (elapsed_time / progress) * 100
    eta = total_estimated_time - elapsed_time
    return max(1, int(eta))  # Return at least 1 second if download is ongoing

  def _set_progress(self, artifact, status, progress: float, eta: int = 0, speed: float = 0.0) -> None:
    artifact.downloadProgress.status = status
    artifact.downloadProgress.progress = progress
    artifact.downloadProgress.eta = eta
    artifact.downloadProgress.speed = speed
    self._sync_artifact_progress(artifact)
    self._report_status()

  def _publish_progress(self, artifact, done_bytes: int, total: int, speed: float) -> None:
    # held at 99 until the file passes its hash check
    progress = min(99.0, done_bytes / total * 100) if total > 0 else 0.0
    if speed > 0 and total > 0:
      eta = max(1, int((total - done_bytes) / speed))
    else:
      eta = self._calculate_eta(artifact.fileName, progress)
    self._set_progress(artifact, custom.ModelManagerSP.DownloadStatus.downloading, progress, eta, speed)

  async def _report_until_done(self, tasks: list[asyncio.Future], artifact, progress: _Progress, total: int,
                               started: tuple[int, float]) -> None:
    pending = set(tasks)
    last_bytes, last_time = started
    speed = 0.0
    while pending:
      done, pending = await asyncio.wait(pending, timeout=REPORT_INTERVAL)
      for task in done:
        task.result()  # re-raises a worker failure
      if self._download_interrupted():
        raise DownloadCancelled("Download cancelled")
      now = time.monotonic()
      done_bytes = progress.snapshot()
      if (dt := now - last_time) > 0:
        instant = max(0.0, (done_bytes - last_bytes) / dt)  # bytes/s this tick; clamped since retried pieces can lower the byte count
        speed = instant if speed == 0 else SPEED_SMOOTHING * speed + (1 - SPEED_SMOOTHING) * instant
        if speed < SPEED_FLOOR:  # a stall decays toward 0 without reaching it, and a near-0 speed overflows the eta
          speed = 0.0
      last_time, last_bytes = now, done_bytes
      self._publish_progress(artifact, done_bytes, total, speed)

  async def _download_file(self, url: str, path: str, artifact, *, idx=0, short_timeout=False) -> None:
    self._download_start_times[artifact.fileName] = time.monotonic()
    loop = asyncio.get_running_loop()

    total, ranged, use_doh = await loop.run_in_executor(None, _probe_source, url, idx, short_timeout)
    pieces: list[tuple[int, int | None]] = list(_piece_ranges(total, PIECE_SIZE)) if ranged else [(0, None)]
    await loop.run_in_executor(None, _prepare_target, path, total)
    progress = _Progress()
    cancel = threading.Event()
    started = progress.snapshot(), time.monotonic()  # before any worker can land bytes

    with ThreadPoolExecutor(max_workers=MAX_CONCURRENT_PIECES) as pool:
      tasks = [loop.run_in_executor(pool, lambda i=i, s=start, e=end: _fetch_piece(url, path, i, s, e, progress, cancel, self._block_size, use_doh=use_doh))
               for i, (start, end) in enumerate(pieces)]
      try:
        await self._report_until_done(tasks, artifact, progress, total, started)
      except BaseException as e:
        cancel.set()
        if isinstance(e, DownloadCancelled):
          artifact.downloadProgress.canceling = True
          self._set_progress(artifact, custom.ModelManagerSP.DownloadStatus.downloading, artifact.downloadProgress.progress)
        for task in tasks:
          task.cancel()  # drops queued pieces; running ones see the event at their next block
        await asyncio.gather(*tasks, return_exceptions=True)
        raise
    del self._download_start_times[artifact.fileName]

  async def _process_artifact(self, artifact, destination_path: str) -> None:
    if not artifact.downloadUri.uri:
      return None
    if self._download_interrupted():
      raise DownloadCancelled("Download cancelled")

    url = artifact.downloadUri.uri
    expected_hash = artifact.downloadUri.sha256
    filename = artifact.fileName
    full_path = os.path.join(destination_path, filename)
    status = custom.ModelManagerSP.DownloadStatus
    artifact.downloadProgress.canceling = False

    try:
      self._set_progress(artifact, status.verifying, 0)
      if await verify_file(full_path, expected_hash):
        self._set_progress(artifact, status.cached, 100)
        return

      # Keep partial files out of the active slot. Every source starts from
      # byte zero and earns preference only after full manifest verification.
      candidates = candidate_download_urls(url)
      with tempfile.TemporaryDirectory(dir=destination_path, prefix=".model-") as staging:
        partial = os.path.join(staging, "artifact")
        for pos, (idx, source) in enumerate(candidates):
          if self._download_interrupted():
            raise DownloadCancelled("Download cancelled")
          self._set_progress(artifact, status.downloading, 0)
          try:
            await self._download_file(source, partial, artifact, idx=idx, short_timeout=pos == 0 and len(candidates) > 1)
            self._set_progress(artifact, status.verifying, 99)
            if not await verify_file(partial, expected_hash):
              raise ValueError(f"Hash validation failed for {filename}")
          except (requests.RequestException, ValueError) as exc:
            if pos + 1 == len(candidates):
              raise
            cloudlog.warning(f"Model source {idx} failed for {filename} ({type(exc).__name__}), trying next source")
            continue
          if self._download_interrupted():
            raise DownloadCancelled("Download cancelled")
          os.replace(partial, full_path)
          file_matches(full_path, expected_hash)  # remembered, so no other process hashes it in its loop
          if len(candidates) > 1:
            mark_preferred("hf", idx)
          break

      self._set_progress(artifact, status.downloaded, 100)

    except DownloadCancelled:
      self._download_start_times.pop(artifact.fileName, None)
      artifact.downloadProgress.status = status.failed
      artifact.downloadProgress.eta = 0
      artifact.downloadProgress.speed = 0
      self._sync_artifact_progress(artifact)
      if self.selected_bundle:
        self.selected_bundle.status = status.failed
      self._report_status()
      raise

    except Exception as e:
      cloudlog.error(f"Error downloading {filename}: {str(e)}")
      artifact.downloadProgress.status = status.failed
      artifact.downloadProgress.eta = 0
      artifact.downloadProgress.speed = 0
      self._sync_artifact_progress(artifact)
      if self.selected_bundle:
        self.selected_bundle.status = status.failed
      self._report_status()
      self._download_start_times.pop(artifact.fileName, None)
      raise

  async def _process_model(self, model, destination_path: str) -> None:
    """Processes a single model download including verification"""
    await self._process_artifact(model.artifact, destination_path)

  def _report_status(self) -> None:
    """Reports current status through messaging system"""
    msg = messaging.new_message('modelManagerSP', valid=True)
    model_manager_state = msg.modelManagerSP
    if self.selected_bundle:
      model_manager_state.selectedBundle = self.selected_bundle

    if self.active_bundle:
      model_manager_state.activeBundle = self.active_bundle

    model_manager_state.availableBundles = self.available_models
    self.pm.send('modelManagerSP', msg)

  async def _download_bundle(self, model_bundle: custom.ModelManagerSP.ModelBundle, destination_path: str, source: str) -> None:
    self.selected_bundle = model_bundle
    # Allow manually pre-downloading big models even before a chestnut/eGPU is connected;
    # Jetlink catalog entries carry no artifacts (models == []) so they remain metadata-only.
    start_seq = get_choice_seq(source)
    models = self.selected_bundle.models
    if source == "chestnut" and models and self.chestnut_owner:
      self._set_chestnut_alert("Offroad_ChestnutModelMissing", False)
      self._set_chestnut_alert("Offroad_ChestnutModelDownloading", True)
    if models:
      # a bundle with nothing to fetch goes straight to downloaded below: said
      # to be downloading with no files, it would show a download that never
      # runs, and the mici panel would divide its progress by zero
      self.selected_bundle.status = custom.ModelManagerSP.DownloadStatus.downloading
      for model in models:
        model.artifact.downloadProgress.status = custom.ModelManagerSP.DownloadStatus.downloading
      self._report_status()
    os.makedirs(destination_path, exist_ok=True)

    try:
      seen_artifacts: set[str] = set()
      for model in models:
        artifact = model.artifact
        if not artifact.fileName:
          continue
        if artifact.fileName in seen_artifacts:
          artifact.downloadProgress.status = custom.ModelManagerSP.DownloadStatus.cached
          artifact.downloadProgress.progress = 100
          artifact.downloadProgress.eta = 0
          artifact.downloadProgress.speed = 0
        else:
          seen_artifacts.add(artifact.fileName)
          await self._process_artifact(artifact, destination_path)

      if self._download_interrupted():
        raise DownloadCancelled("Download cancelled")
      self.selected_bundle.status = custom.ModelManagerSP.DownloadStatus.downloaded
      entry = model_bundle.to_dict()
      held = self.params.get(ACTIVE_BUNDLE_KEYS[source]) if source == "chestnut" else None
      if (not entry.get("models") and isinstance(held, dict) and held.get("models")
          and held.get("ref") == entry.get("ref")):
        # jetlink's entry of the chestnut's own model (no files: a Jetson holds them): keep the files the
        # slot already has, or modeld starts on the small model (2026-12-15)
        entry["models"] = held["models"]
      self._big_files_checked.discard(model_bundle.ref)  # fetched: damaged later, it is fetched again
      if get_choice_seq(source) != start_seq:
        cloudlog.warning(f"Skipping activation of {model_bundle.ref}: newer user model choice recorded for {source}")
        return
      self.params.put(ACTIVE_BUNDLE_KEYS[source], entry, block=True)
      if model_bundle.ref in self._auto_refs:
        self._auto_refs.discard(model_bundle.ref)
        snapshot_model_choices(self.params)
      else:
        # a ref queued during this download is the user's newer pick, and starts next
        record_manual_choice(self.params, source, clear_download=False)
      self.active_bundle = get_active_bundle(self.params, chestnut=self.chestnut_present)

    except Exception:
      if self.selected_bundle is not None:
        self.selected_bundle.status = custom.ModelManagerSP.DownloadStatus.failed
      raise

    finally:
      self._set_chestnut_alert("Offroad_ChestnutModelDownloading", False)
      self._report_status()

  def download(self, model_bundle: custom.ModelManagerSP.ModelBundle, destination_path: str, source: str) -> None:
    """Main entry point for downloading a model bundle"""
    asyncio.run(self._download_bundle(model_bundle, destination_path, source))

  def _fetch_big_model_files(self) -> None:
    """The big-model slot is a choice for whichever hardware runs it. A chestnut
    needs the bundle's files; an accelerator fetches its own form of the model
    by the bundle's ref. So without a chestnut the pick is stored without its
    files (_download_bundle), validation never resets the slot over missing
    files (helpers.validate_active_bundles), and here they are fetched once a
    chestnut has been fitted (now or on an earlier drive: ChestnutSeen), or
    again if they went missing or were damaged. An empty slot fetches the Default bundle:
    zoompilot installs leave the built-in pkl out (.lfsconfig), so stock modeld
    would drive the small model. Once per ref until it succeeds or the network
    comes back, so a download that keeps failing does not spin; online only, so the once is not spent on a
    comma with no network."""
    if not self.chestnut_owner or not self.online:
      return
    if self.params.get("ModelManager_DownloadRef") is not None:
      return
    pending = self.params.get("ModelManager_CarryOver") or {}
    catalog_pending = saved_bundle("chestnut") is not None and not self.source_models.get("chestnut")
    if self.params.get(ACTIVE_BUNDLE_KEYS["chestnut"]) is None and ("chestnut" in pending or catalog_pending):
      return
    raw = self.params.get(ACTIVE_BUNDLE_KEYS["chestnut"])
    ref = raw.get("ref") if isinstance(raw, dict) else DEFAULT_BIG_MODEL_REF
    if ref in self._big_files_checked:
      return   # the raw ref first: parsing the slot every tick is not worth a set lookup
    if ref == DEFAULT_BIG_MODEL_REF and not isinstance(raw, dict):
      if not any(bundle.ref == ref for bundle in self.source_models.get("chestnut", [])):
        return  # the catalog has not loaded yet
      bundle = None
    elif (bundle := get_selected_bundle(self.params, "chestnut")) is None or not bundle.models:
      return
    if bundle is None or not _bundle_is_valid_locally(bundle):  # intact ones are looked at again: they can still be damaged
      self._big_files_checked.add(ref)
      cloudlog.warning(f"Fetching the files of the big model {bundle.displayName if bundle else 'Default'} for the chestnut")
      self._auto_refs.add(ref)
      self.params.put("ModelManager_DownloadRef", ref)

  def _update_missing_alert(self) -> None:
    # nothing the chestnut can run: offline, or a download that failed until the next drive
    missing = self.chestnut_owner and get_active_bundle(self.params, chestnut=True) is None
    self._set_chestnut_alert("Offroad_ChestnutModelMissing", missing)

  def _ref_written(self) -> tuple[int, int] | None:
    """Tells one write of DownloadRef from the next: picking the model that waits for its retry writes the same
    ref again, in a new file (Params::put renames it into place)."""
    try:
      st = os.stat(self.params.get_param_path("ModelManager_DownloadRef"))
      return st.st_ino, st.st_mtime_ns
    except (OSError, TypeError):
      return None

  def _download_failed(self, ref: str, error: Exception) -> None:
    """Leaves a failed download queued for its next attempt; a cancelled, replaced or hopeless one is dropped."""
    count = self._fail_counts.get(ref, 0) + 1
    dropped = (isinstance(error, DownloadCancelled) or self.params.get("ModelManager_DownloadRef") != ref
               or count > len(DOWNLOAD_BACKOFF_S))
    if dropped:
      self._fail_counts.pop(ref, None)
      self._auto_refs.discard(ref)
      delay = DOWNLOAD_BACKOFF_S[-1]  # for _ensure_backup_small_model, which would queue it again next tick
    else:
      self._fail_counts[ref] = count
      self._retry_ref = ref
      self._retry_written = self._ref_written()
      delay = DOWNLOAD_BACKOFF_S[count - 1]
    self._retry_after[ref] = time.monotonic() + delay

  def _ensure_backup_small_model(self) -> None:
    """modeld_v2 always loads the small slot's model as the big one's fallback and cannot start without it,
    so a chestnut's big pick needs a small bundle even where the user chose the small Default (which only
    stock modeld runs) or their pick is not here. One that is on disk and intact fills the slot at once,
    whatever is being downloaded; else the default is fetched, also between the attempts of a failing pick.
    Either is a stand-in: the saved choice stays what the user made it, and a waiting pick still replaces it."""
    if not self.chestnut_owner:
      return
    if get_selected_bundle(self.params, "chestnut") is None or get_selected_bundle(self.params, "qcom") is not None:
      return
    small_models = self.source_models.get("qcom") or []
    runnable = [b for b in small_models if b.runner == custom.ModelManagerSP.Runner.tinygrad and _bundle_artifacts(b)  # by modeld_v2
                and not is_set_aside("qcom", b.to_dict())]
    defaults = [b for b in (next((b for b in runnable if b.ref == DEFAULT_MODEL_REF), None), find_default_bundle(runnable)) if b is not None]
    # last, any other small model still on disk: the ones most like the pick first, then the newest
    like = _parse_active_bundle(saved_bundle("qcom")) or next(iter(defaults), None)
    others = sorted((b for b in runnable if b not in defaults), reverse=True, key=lambda b: (
      like is not None and b.generation == like.generation, like is not None and b.is20hz == like.is20hz, b.index))
    candidates = itertools.chain(
      runnable_fallbacks("qcom"),
      (b.to_dict() for b in itertools.chain(defaults, others) if _bundle_is_valid_locally(b)),
    )
    for raw in candidates:
      bundle = _parse_active_bundle(raw)
      # one the catalog no longer lists would be cleared again by the next validation
      if (bundle is not None and bundle.runner == custom.ModelManagerSP.Runner.tinygrad
          and not _bundle_needs_reset(bundle, small_models or None, True)):
        cloudlog.warning(f"Using {bundle.displayName} from disk as the small backup model")
        self._mark_stand_in(bundle.ref)
        self.params.put(ACTIVE_BUNDLE_KEYS["qcom"], raw, block=True)
        return

    if not defaults or time.monotonic() < self._retry_after.get(defaults[0].ref, 0.0):
      return
    backup = defaults[0]
    queued = self.params.get("ModelManager_DownloadRef")
    if queued is None:
      self._mark_stand_in(backup.ref)
      self._auto_refs.add(backup.ref)
      self.params.put("ModelManager_DownloadRef", backup.ref)
    elif queued == self._retry_ref and queued != backup.ref:
      # the pick stays queued for its next attempt; cancelling it cancels this too
      self._mark_stand_in(backup.ref)
      self._auto_refs.add(backup.ref)
      try:
        self.download(backup, Paths.model_root(), "qcom")
      except Exception:
        cloudlog.exception("Could not fetch the small backup model")
        self._retry_after[backup.ref] = time.monotonic() + DOWNLOAD_BACKOFF_S[-1]
      finally:
        self._auto_refs.discard(backup.ref)
        self.selected_bundle = None

  def _mark_stand_in(self, ref: str) -> None:
    pending = self.params.get(CARRY_OVER_KEY) or {}
    if "qcom" in pending and pending["qcom"].get("ref") != ref:
      self.params.put(CARRY_OVER_KEY, {**pending, "qcom": {**pending["qcom"], "fallback": ref}}, block=True)

  def _process_download_requests(self) -> None:
    # loops so a ref queued during a download starts in the same tick, without
    # the bar dropping to idle for a tick between the two transfers
    last_ref = None
    if self._retry_ref is not None and (self.params.get("ModelManager_DownloadRef") != self._retry_ref
                                        or self._ref_written() != self._retry_written):
      self._fail_counts.pop(self._retry_ref, None)  # cancelled, replaced or picked again while it waited
      self._auto_refs.discard(self._retry_ref)
      self._retry_ref = None
    while (ref_to_download := self.params.get("ModelManager_DownloadRef")) is not None:
      if ref_to_download == last_ref:  # a repeating ref falls back to the next tick instead of spinning
        return
      last_ref = ref_to_download
      resolved = resolve_bundle_by_ref(ref_to_download, self.source_models)
      if not resolved:
        big_models = self.source_models.get("chestnut", [])
        # A pending pick can outlive a cable change and refer to the other catalog's build.
        other = self.model_fetcher.big_cache.for_hardware(self.chestnut_present) if big_models else {}
        old_pick = next((b for b in other.get("bundles", []) if b.get("ref") == ref_to_download), None)
        if old_pick is None:
          catalogs_ready = bool(self.source_models.get("qcom")) and bool(big_models)
          if catalogs_ready:
            ticks = self._unresolved_ticks.get(ref_to_download, 0) + 1
            self._unresolved_ticks[ref_to_download] = ticks
            if ticks >= 3:
              cloudlog.warning(f"Dropping unresolvable queued model ref {ref_to_download} after {ticks} ticks")
              self._unresolved_ticks.pop(ref_to_download, None)
              self._download_ref = ref_to_download
              self._release_download_ref()
          return
        replacement = max((b for b in big_models if b.internalName == old_pick.get("short_name")
                           or b.displayName == old_pick.get("display_name")), key=lambda b: b.index, default=None)
        if replacement is None:
          cloudlog.warning(f"Queued model {ref_to_download} is unavailable for the current accelerator")
          self._download_ref = ref_to_download
          self._release_download_ref()
          return
        resolved = (replacement, "chestnut")
      self._unresolved_ticks.pop(ref_to_download, None)
      # only a failed attempt still in the queue waits: a new pick, or one picked again, starts at once
      if ref_to_download == self._retry_ref and time.monotonic() < self._retry_after.get(ref_to_download, 0.0):
        return
      self._retry_ref = None
      model_to_download, source = resolved
      self._download_ref = ref_to_download
      try:
        self.download(model_to_download, Paths.model_root(), source)
        self._fail_counts.pop(ref_to_download, None)
        self._retry_after.pop(ref_to_download, None)
        self._auto_refs.discard(ref_to_download)
      except Exception as e:
        cloudlog.exception(e)
        self._download_failed(ref_to_download, e)
      finally:
        if self._retry_ref is None:
          self._release_download_ref()
        self._download_ref = None
        self.selected_bundle = None

  def main_thread(self) -> None:
    """Main thread for model management"""
    rk = Ratekeeper(1, print_delay_threshold=None)
    try:
      from openpilot.sunnypilot.system.opc4_model_choices import restore_model_choices
      restore_model_choices(self.params)
      pending = dict(self.params.get("ModelManager_CarryOver") or {})
      seeded = False
      for source, key in ACTIVE_BUNDLE_KEYS.items():
        if self.params.get(key) is None and source not in pending:
          if (bundle := saved_bundle(source)) is not None and not is_set_aside(source, bundle):
            pending[source] = {"ref": bundle.get("ref", ""), "internalName": bundle.get("internalName", "")}
            seeded = True
      if seeded:
        self.params.put("ModelManager_CarryOver", pending, block=True)
    except Exception:
      cloudlog.exception("Could not restore opc4 model choices")

    while True:
      try:
        self.sm.update(0)
        self.chestnut_present = self.sm['deviceState'].chestnutPresent
        self.chestnut_seen = self.chestnut_seen or self.params.get_bool("ChestnutSeen")  # only ever set
        self.online = self.sm["deviceState"].networkType != log.DeviceState.NetworkType.none and cloud_ready.ready("catalog")
        if self.online and not self._prev_online:
          self._retry_after.clear()
          self._big_files_checked.clear()
        self._prev_online = self.online
        self.source_models = {source: self.model_fetcher.get_bundles_for_source(source) for source in ModelFetcher.MODEL_SOURCES}
        self.available_models = self.source_models[ModelFetcher.active_source(self.chestnut_present)]
        snapshot_model_choices(self.params)
        # Never validate/reset a Chestnut owner's big model against Jetlink's catalog (e.g. during the
        # boot window before Chestnut USB enumerates), which would wipe an intact local big model.
        validation_models = dict(self.source_models)
        if self.chestnut_owner and _is_jetlinks(self.params.get("ModelManager_ModelsCache_Chestnut")):
          validation_models["chestnut"] = []
        cleared = validate_active_bundles(self.params, validation_models)
        stale = frozenset(source for source, cache in self.model_fetcher.model_caches.items() if not cache.fetched)
        carry_over_picks(self.params, validation_models, cleared, stale)
        self.active_bundle = get_active_bundle(self.params, chestnut=self.chestnut_present)
        pending = self.params.get("ModelManager_CarryOver") or {}
        qcom_waiting = "qcom" in pending or (saved_bundle("qcom") is not None and not self.source_models["qcom"])
        if not ((qcom_waiting or is_default_choice("qcom")) and get_selected_bundle(self.params, "qcom") is None):
          if (default_ref := maybe_apply_default_model(self.params, self.source_models["qcom"])) is not None:
            self._auto_refs.add(default_ref)

        self._ensure_backup_small_model()  # after carry_over_picks, so a pick waiting for its files is queued first

        self._fetch_big_model_files()
        if cloud_ready.ready("catalog"):
          self._process_download_requests()
        self._update_missing_alert()

        if self.params.get("ModelManager_ClearCache"):
          self.clear_model_cache()
          self.params.remove("ModelManager_ClearCache")

        self._report_status()
        rk.keep_time()

      except Exception as e:
        cloudlog.exception(f"Error in main thread: {str(e)}")
        rk.keep_time()

  def clear_model_cache(self) -> None:
    """ Clears the model cache directory of all files except those in the active model bundles, the saved picks
    and the last working model before each (the deep clear in the UI forgets those first)."""
    active_files = list(kept_files())
    for source in ACTIVE_BUNDLE_KEYS:
      if selected_bundle := get_selected_bundle(self.params, source):
        for model in selected_bundle.models:
          if model.artifact.fileName:
            active_files.append(model.artifact.fileName)

    model_dir = Paths.model_root()
    try:
      for filename in os.listdir(model_dir):
        if filename not in active_files:
          file_path = os.path.join(model_dir, filename)
          if os.path.isfile(file_path):
            os.remove(file_path)
      cloudlog.info("Model cache cleared, keeping active and fallback model files")
    except Exception as e:
      cloudlog.exception(f"Error clearing model cache: {str(e)}")

def main():
  ModelManagerSP().main_thread()


if __name__ == "__main__":
  main()
