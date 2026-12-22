"""Keep each C4's driving-model picks across branch updates.

Model slots live in Params, not in Git. A software update can still empty a
slot (catalog reset, failed parse, migration). The last explicit pick is
stored under /data (with a verified last-good backup and cross-process flock)
so a later pull of this branch cannot replace it with the author's current
default, and missing model files never crash modeld on boot.
"""
from __future__ import annotations

from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import tempfile
import time

from openpilot.sunnypilot.models.model_files import file_matches

CHOICES_PATH = Path("/data/opc4_model_choices.json")
SCHEMA_VERSION = 2
SAME_CATALOG_MISS_S = 24 * 3600  # the same incomplete list read again is no new evidence that a model is gone
MAX_FAILED_STARTS = 2  # in a row, with nothing better on disk, before a small model is set aside
FAILED_RETRY_S = 24 * 3600  # then it gets one more try; picking it again gives it one at once
_MISS_KEYS = ("missing", "catalog_misses", "miss_catalog", "miss_at", "retired")
ACTIVE_BUNDLE_KEYS = {
  "qcom": "ModelManager_ActiveBundle",
  "chestnut": "ModelManager_ActiveBundleChestnut",
}
CARRY_OVER_KEY = "ModelManager_CarryOver"
DOWNLOAD_REF_KEY = "ModelManager_DownloadRef"
PREVIOUS_KEY = "previous"  # in the last-good file: the runnable pick each source had before its current one
_DEFAULT = {"mode": "default"}


def last_good_path(path: Path = CHOICES_PATH) -> Path:
  return path.with_name(f"{path.stem}.last_good{path.suffix}")


def _default_model_root() -> str:
  try:
    from openpilot.common.hardware.hw import Paths
    return Paths.model_root()
  except Exception:
    return "/data/models"


def _read(path: Path) -> dict:
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return {}
  return data if isinstance(data, dict) else {}


def _write(path: Path, data: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  payload = dict(data)
  payload["schema_version"] = SCHEMA_VERSION
  with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False, encoding="utf-8") as f:
    temp = Path(f.name)
    try:
      json.dump(payload, f, ensure_ascii=False, separators=(",", ":"), sort_keys=True)
      f.flush()
      os.fsync(f.fileno())
      temp.replace(path)
    finally:
      temp.unlink(missing_ok=True)


@contextmanager
def _locked(path: Path):
  path.parent.mkdir(parents=True, exist_ok=True)
  lock_path = path.with_name(f".{path.name}.lock")
  fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o600)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    yield
  finally:
    try:
      fcntl.flock(fd, fcntl.LOCK_UN)
    finally:
      os.close(fd)


def _bundle_files(bundle: dict) -> dict[str, str | None]:
  """Each file a stored bundle needs, with its sha256 where the bundle names one."""
  files: dict[str, str | None] = {}
  for model in bundle.get("models") or ():
    if not isinstance(model, dict):
      continue
    artifact = model.get("artifact")
    artifact = artifact if isinstance(artifact, dict) else {}
    name = artifact.get("fileName") or artifact.get("file_name") or model.get("file_name")
    if isinstance(name, str) and name:
      uri = artifact.get("downloadUri") or artifact.get("download_uri")
      sha256 = uri.get("sha256") if isinstance(uri, dict) else None
      files[name] = sha256 if isinstance(sha256, str) and sha256 else None
  return files


def _bundle_filenames(bundle: dict) -> set[str]:
  return set(_bundle_files(bundle))


def _bundle_files_ready(bundle: dict, model_root: str | Path) -> bool:
  """Every file is there and has the content the bundle names. Hashes a file only when it changed.
  A bundle without files (jetlink's entry of a big model, or a truncated one) has nothing to run here."""
  root = Path(model_root)
  files = _bundle_files(bundle)
  try:
    return bool(files) and all(file_matches(root / name, sha256 or "") for name, sha256 in files.items())
  except OSError:  # unreadable: modeld could not load it either
    return False


def _bundle_entry(raw, *, origin: str = "auto") -> dict | None:
  if not isinstance(raw, dict) or not isinstance(raw.get("ref"), str) or not raw["ref"].strip():
    return None
  # Reject malformed/truncated models lists (e.g. non-list or entries missing artifact filenames).
  if "models" in raw:
    models = raw["models"]
    if not isinstance(models, list) or (models and not _bundle_filenames(raw)):
      return None
  return {"mode": "bundle", "bundle": raw, "origin": origin}


def _should_replace(existing, candidate: dict) -> bool:
  is_manual = candidate.get("origin") == "manual"
  if not isinstance(existing, dict) or existing.get("mode") not in ("bundle", "default"):
    return True
  if not is_manual:
    # Auto snapshots / fallback downloads must never overwrite an existing user pick or explicit Default.
    return False
  if existing.get("mode") == "default":
    return True
  old_bundle = existing.get("bundle")
  new_bundle = candidate.get("bundle")
  if not isinstance(old_bundle, dict) or not isinstance(new_bundle, dict):
    return True
  # Never let a partial/corrupt dict without models overwrite a complete saved bundle.
  if _bundle_filenames(old_bundle) and not _bundle_filenames(new_bundle):
    return False
  return True  # also for the same bundle: picking it again clears its misses and un-retires it


def _seq_map(data: dict) -> dict[str, int]:
  raw = data.get("choice_seq")
  if isinstance(raw, dict):
    return {k: int(v) for k, v in raw.items() if k in ACTIVE_BUNDLE_KEYS and isinstance(v, int)}
  return {}


def get_choice_seq(source: str, path: Path = CHOICES_PATH) -> int:
  return _seq_map(_read(path)).get(source, 0)


def _bump_seq(data: dict, source: str) -> int:
  seqs = _seq_map(data)
  seqs[source] = seqs.get(source, 0) + 1
  data["choice_seq"] = seqs
  return seqs[source]


def _set_last_good(lg: dict, source: str, entry: dict) -> None:
  """Make entry the last-good pick, keeping the different model it replaces: the newest pick is usually
  also the last good one, so on its own it is no fallback when that pick's files go missing."""
  old = lg.get(source)
  if isinstance(old, dict) and isinstance(old.get("bundle"), dict):
    previous = lg.get(PREVIOUS_KEY)
    previous = previous if isinstance(previous, dict) else {}
    if old["bundle"].get("ref") == entry["bundle"]["ref"]:
      # a failure is not kept: picking the model again is how the user asks for another try
      if old.get("ran") is True and _bundle_files(old["bundle"]) == _bundle_files(entry["bundle"]):
        entry = {**entry, "ran": True}
    elif old.get("ran") is not False or source not in previous:  # one that failed to run is no backup
      lg[PREVIOUS_KEY] = {**previous, source: old}
  lg[source] = entry


def _failed_run(lg: dict, source: str, bundle: dict) -> dict | None:
  """The record of this exact bundle (same ref and artifact hashes) when its last run failed."""
  ref = bundle.get("ref")
  if not ref:
    return None
  files = _bundle_files(bundle)
  previous = lg.get(PREVIOUS_KEY)
  for entry in (lg.get(source), previous.get(source) if isinstance(previous, dict) else None):
    if (isinstance(entry, dict) and entry.get("ran") is False and isinstance(entry.get("bundle"), dict)
        and entry["bundle"].get("ref") == ref and _bundle_files(entry["bundle"]) == files):
      return entry
  return None


def _is_set_aside(lg: dict, source: str, bundle: dict) -> bool:
  entry = _failed_run(lg, source, bundle)
  # a clock that went back says nothing about the time since: still too early
  return entry is not None and entry.get("fails", 1) >= MAX_FAILED_STARTS and time.time() - entry.get("failed_at", 0) < FAILED_RETRY_S


def is_set_aside(source: str, bundle: dict, path: Path = CHOICES_PATH) -> bool:
  """This model failed to run several starts in a row and is not to be started or fetched again yet."""
  return _is_set_aside(_read(last_good_path(path)), source, bundle)


def failed_pick(source: str, path: Path = CHOICES_PATH) -> dict | None:
  """The user's saved pick, when its last test run failed: another model stands in, or none could."""
  pick = saved_bundle(source, path)
  return pick if pick is not None and _failed_run(_read(last_good_path(path)), source, pick) is not None else None


def _runnable_fallbacks(lg: dict, source: str, root: str | Path, exclude_ref: str | None = None) -> list[dict]:
  previous = lg.get(PREVIOUS_KEY)
  entries = [e for e in (lg.get(source), previous.get(source) if isinstance(previous, dict) else None)
             if isinstance(e, dict) and e.get("mode") == "bundle" and isinstance(e.get("bundle"), dict) and e.get("ran") is not False]
  entries.sort(key=lambda e: e.get("ran") is not True)  # one modeld has run before goes first
  return [e["bundle"] for e in entries
          if e["bundle"].get("ref") and e["bundle"]["ref"] != exclude_ref and _bundle_files_ready(e["bundle"], root)]


def runnable_fallbacks(source: str, path: Path = CHOICES_PATH, model_root: str | Path | None = None,
                       *, exclude_ref: str | None = None) -> list[dict]:
  """Earlier picks whose files are here and intact, best first: one that has run, then the newest."""
  return _runnable_fallbacks(_read(last_good_path(path)), source, model_root or _default_model_root(), exclude_ref)


def record_run(source: str, ref: str, ok: bool, path: Path = CHOICES_PATH) -> None:
  """Whether modeld could load and run the model: only a run proves one a dependable backup.
  Failures are counted, a run that works clears them."""
  lg_path = last_good_path(path)

  def outdated(lg: dict) -> list[dict]:
    previous = lg.get(PREVIOUS_KEY)
    return [e for e in (lg.get(source), previous.get(source) if isinstance(previous, dict) else None)
            if isinstance(e, dict) and isinstance(e.get("bundle"), dict) and e["bundle"].get("ref") == ref
            and (e.get("ran") is not True or not ok)]

  if not outdated(_read(lg_path)):  # every start of modeld but the first: no lock, no write
    return
  try:
    with _locked(path):
      lg = _read(lg_path)
      for entry in outdated(lg):
        entry["ran"] = ok
        if ok:
          entry.pop("fails", None)
          entry.pop("failed_at", None)
        else:
          entry["fails"] = int(entry.get("fails", 0)) + 1
          entry["failed_at"] = round(time.time(), 1)
      _write(lg_path, lg)
  except OSError:
    pass


def kept_files(path: Path = CHOICES_PATH) -> set[str]:
  """Files of each source's pick and of the last working model before it, which clearing the cache keeps."""
  names: set[str] = set()
  last_good = _read(last_good_path(path))
  previous = last_good.get(PREVIOUS_KEY)
  for entries in (_read(path), last_good, previous if isinstance(previous, dict) else {}):
    for source in ACTIVE_BUNDLE_KEYS:
      entry = entries.get(source)
      if isinstance(entry, dict) and isinstance(entry.get("bundle"), dict):
        names |= _bundle_filenames(entry["bundle"])
  return names


def forget_fallbacks(path: Path = CHOICES_PATH) -> None:
  """Keep no earlier models to fall back on, so that clearing the cache deletes their files too."""
  try:
    with _locked(path):
      data, last_good = _read(path), _read(last_good_path(path))
      kept = {}
      for source in ACTIVE_BUNDLE_KEYS:
        saved, entry = data.get(source), last_good.get(source)
        if (isinstance(saved, dict) and isinstance(entry, dict) and isinstance(saved.get("bundle"), dict)
            and isinstance(entry.get("bundle"), dict) and saved["bundle"].get("ref") == entry["bundle"].get("ref")):
          kept[source] = entry
      _write(last_good_path(path), kept)
  except OSError:
    pass


def record_manual_choice(params, source: str, path: Path = CHOICES_PATH, model_root: str | Path | None = None,
                         *, clear_download: bool = True) -> int:
  """Persist a user's explicit model selection, bump choice_seq, and clear stale carry-over/download state.
  clear_download=False is for the manager finishing a download: a ref queued meanwhile is a newer pick."""
  if source not in ACTIVE_BUNDLE_KEYS:
    raise ValueError("invalid model source")
  seq = 0
  entry = _bundle_entry(params.get(ACTIVE_BUNDLE_KEYS[source]), origin="manual")
  # may hash a file: not under the lock, which the UI thread takes too
  ready = entry is not None and _bundle_files_ready(entry["bundle"], model_root or _default_model_root())
  try:
    with _locked(path):
      data = _read(path)
      if entry is not None and _should_replace(data.get(source), entry):
        entry["updated_at"] = round(time.time(), 1)
        data[source] = entry
      seq = _bump_seq(data, source)
      _write(path, data)
      if ready:
        lg = _read(last_good_path(path))
        _set_last_good(lg, source, entry)
        _write(last_good_path(path), lg)
  except OSError:
    pass
  _clear_pending_for_source(params, source, clear_download=clear_download)
  return seq


def _clear_pending_for_source(params, source: str, *, clear_download: bool = True) -> None:
  if params is None:
    return
  try:
    pending = params.get(CARRY_OVER_KEY)
    if isinstance(pending, dict) and source in pending:
      updated = {k: v for k, v in pending.items() if k != source}
      if updated:
        params.put(CARRY_OVER_KEY, updated, block=True)
      else:
        params.remove(CARRY_OVER_KEY)
  except Exception:
    pass
  if not clear_download:
    return
  try:
    dl_ref = params.get(DOWNLOAD_REF_KEY)
    if isinstance(dl_ref, bytes):
      dl_ref = dl_ref.decode(errors="ignore")
    if isinstance(dl_ref, str) and dl_ref:
      cache_key = "ModelManager_ModelsCache_Chestnut" if source == "chestnut" else "ModelManager_ModelsCache"
      raw = params.get(cache_key)
      in_source = isinstance(raw, dict) and any(b.get("ref") == dl_ref for b in (raw.get("bundles") or []))
      if in_source:
        params.remove(DOWNLOAD_REF_KEY)
  except Exception:
    pass


def snapshot_model_choices(params, path: Path = CHOICES_PATH, model_root: str | Path | None = None) -> dict:
  """Record whatever is currently selected. Empty or partial slots keep the previous record."""
  root = model_root or _default_model_root()
  entries = {source: _bundle_entry(params.get(key)) for source, key in ACTIVE_BUNDLE_KEYS.items()}
  # an automatic record never replaces a last-good one, so only a source without any needs its files checked
  # (which may hash them: not under the lock, which the UI thread takes too)
  known = _read(last_good_path(path))
  lg_updates = {source: entry for source, entry in entries.items()
                if entry is not None and source not in known and _bundle_filenames(entry["bundle"])
                and _bundle_files_ready(entry["bundle"], root)}
  try:
    with _locked(path):
      data = _read(path)
      changed = False
      for source, entry in entries.items():
        if entry is not None and _should_replace(data.get(source), entry):
          entry["updated_at"] = round(time.time(), 1)
          data[source] = entry
          changed = True
      if changed:
        _write(path, data)
      if lg_updates:
        lg_path = last_good_path(path)
        lg = _read(lg_path)
        lg_changed = False
        for source, entry in lg_updates.items():
          if _should_replace(lg.get(source), entry):
            lg[source] = entry
            lg_changed = True
        if lg_changed:
          _write(lg_path, lg)
      return data
  except OSError:
    return _read(path)


def remember_default(source: str, path: Path = CHOICES_PATH, params=None) -> None:
  if source not in ACTIVE_BUNDLE_KEYS:
    raise ValueError("invalid model source")
  try:
    with _locked(path):
      data = _read(path)
      data[source] = {**_DEFAULT, "origin": "manual", "updated_at": round(time.time(), 1)}
      _bump_seq(data, source)
      _write(path, data)
  except OSError:
    pass
  _clear_pending_for_source(params, source)


def forget_file(file_name: str, path: Path = CHOICES_PATH) -> list[str]:
  """Drop any saved bundle referencing a deleted artifact so reboot will not restore a missing file."""
  if not file_name:
    return []
  removed: list[str] = []
  try:
    with _locked(path):
      for target_path in (path, last_good_path(path)):
        data = _read(target_path)
        changed = False
        previous = data.get(PREVIOUS_KEY)
        for entries in (data, previous if isinstance(previous, dict) else {}):
          for source in list(ACTIVE_BUNDLE_KEYS):
            saved = entries.get(source)
            if isinstance(saved, dict) and saved.get("mode") == "bundle" and isinstance(saved.get("bundle"), dict):
              if file_name in _bundle_filenames(saved["bundle"]):
                entries.pop(source, None)
                if target_path == path and source not in removed:
                  removed.append(source)
                changed = True
        if changed:
          _write(target_path, data)
  except OSError:
    pass
  return removed


def mark_catalog_missing(source: str, ref: str, path: Path = CHOICES_PATH, threshold: int = 2, *,
                         catalog_id: str | None = None, count: bool = True) -> bool:
  """Note that the catalog lacks the saved pick, so relist_saved_pick brings it back once it is listed again.
  Repeated misses retire it, which ends restoring a withdrawn model at every start; a single incomplete
  mirror response does not. Only new evidence counts: count=False for a list that was not fetched now, and
  the same list (catalog_id) again counts only a day later."""
  if source not in ACTIVE_BUNDLE_KEYS or not ref:
    return False
  try:
    with _locked(path):
      data = _read(path)
      saved = data.get(source)
      if not (isinstance(saved, dict) and saved.get("mode") == "bundle"
              and isinstance(saved.get("bundle"), dict) and saved["bundle"].get("ref") == ref):
        return False
      saved["missing"] = True
      now = time.time()
      if catalog_id is not None and saved.get("miss_catalog") == catalog_id:
        count = count and now - saved.get("miss_at", now) >= SAME_CATALOG_MISS_S
      if count:
        saved["catalog_misses"] = int(saved.get("catalog_misses", 0)) + 1
        saved["miss_catalog"], saved["miss_at"] = catalog_id, round(now, 1)
        if saved["catalog_misses"] >= threshold:
          saved["retired"] = True
      _write(path, data)
      return saved.get("retired") is True
  except OSError:
    return False


def relist_saved_pick(source: str, refs: set[str], path: Path = CHOICES_PATH) -> dict | None:
  """The catalog lists the saved pick (again): forget its misses, so only consecutive ones retire it, and
  un-retire it. Returns the pick when there was something to forget, for the caller to queue it again."""
  def missed(data: dict) -> dict | None:
    saved = data.get(source)
    if (isinstance(saved, dict) and saved.get("mode") == "bundle" and isinstance(saved.get("bundle"), dict)
        and saved["bundle"].get("ref") in refs and any(saved.get(key) for key in _MISS_KEYS)):
      return saved
    return None

  if source not in ACTIVE_BUNDLE_KEYS or missed(_read(path)) is None:  # asked every manager tick: no lock, no write
    return None
  try:
    with _locked(path):
      data = _read(path)
      if (saved := missed(data)) is None:
        return None
      for key in _MISS_KEYS:
        saved.pop(key, None)
      _write(path, data)
  except OSError:
    return None
  return {"ref": saved["bundle"]["ref"], "internalName": saved["bundle"].get("internalName", "")}


def restore_model_choices(params, path: Path = CHOICES_PATH, model_root: str | Path | None = None) -> list[str]:
  """Refill empty slots from this device's last pick if its files are intact; otherwise queue CarryOver.
  A small slot whose files are missing or damaged counts as empty: modeld would fail to load it.
  The big slot is refilled either way: nothing runs a big pick without its files, the manager fetches them,
  and left empty the slot is seeded with the small model (params_migration._migrate_model_bundle_slots)."""
  root = model_root or _default_model_root()
  data = snapshot_model_choices(params, path, model_root=root)
  lg = _read(last_good_path(path))
  restored = []
  carry_over = dict(params.get(CARRY_OVER_KEY) or {})
  carry_changed = False
  for source in ("chestnut", "qcom"):  # the small slot's need of a backup depends on the big one
    key = ACTIVE_BUNDLE_KEYS[source]
    held = params.get(key)
    if held is not None:
      # asked for the big one too: its files are hashed here once if they changed, and not in the manager's loop
      intact = isinstance(held, dict) and _bundle_files_ready(held, root)
      if intact:
        if _failed_run(lg, source, held) is not None:
          fallback = next(iter(_runnable_fallbacks(lg, source, root, exclude_ref=held.get("ref"))), None)
          if fallback is not None:
            params.put(key, fallback, block=True)
            restored.append(source)
          elif _is_set_aside(lg, source, held):
            # empty, the slot runs the built-in Default, or gets a working backup/default from manager
            params.remove(key)
            carry_changed |= carry_over.pop(source, None) is not None
        continue
      if source == "chestnut":
        continue
    saved = data.get(source)
    saved = saved if isinstance(saved, dict) else {}
    pick = saved.get("bundle") if saved.get("mode") == "bundle" and saved.get("retired") is not True else None
    if not isinstance(pick, dict) or not pick.get("ref"):
      pick = None
    if pick is not None and _bundle_files_ready(pick, root):
      if _failed_run(lg, source, pick) is not None:
        # Keep the user's desired pick in opc4_model_choices.json, but prefer a verified backup over
        # repeatedly booting onto a model whose exact files already failed runtime verification.
        fallback = next(iter(_runnable_fallbacks(lg, source, root, exclude_ref=pick["ref"])), None)
        if fallback is not None:
          params.put(key, fallback, block=True)
          restored.append(source)
          continue
        if _is_set_aside(lg, source, pick):
          carry_changed |= carry_over.pop(source, None) is not None
          continue
      params.put(key, pick, block=True)
      restored.append(source)
      continue
    # The pick's files are missing or damaged: never activate a broken bundle (would crash modeld).
    # Fall back to an earlier model that is intact, and keep the pick in CarryOver to download it again.
    # Without a pick (Default) only a big model needs a small bundle: its fallback, which modeld_v2 requires.
    big_selected = source == "qcom" and params.get(ACTIVE_BUNDLE_KEYS["chestnut"]) is not None
    fallback = next(iter(_runnable_fallbacks(lg, source, root)), None) if pick is not None or big_selected else None
    if fallback is None and source == "chestnut" and pick is not None:
      params.put(key, pick, block=True)
      restored.append(source)
      continue
    if fallback is not None:
      params.put(key, fallback, block=True)
      restored.append(source)
    elif held is not None:
      params.remove(key)
    if pick is None:
      continue
    pending = carry_over.get(source) or {"ref": pick["ref"], "internalName": pick.get("internalName", "")}
    pending = {k: v for k, v in pending.items() if k != "fallback"}
    if fallback is not None:
      pending["fallback"] = fallback["ref"]  # a slot holding this is still waiting for the pick (carry_over_picks)
    if carry_over.get(source) != pending:
      carry_over[source] = pending
      carry_changed = True
  if carry_changed:
    if carry_over:
      params.put(CARRY_OVER_KEY, carry_over, block=True)
    else:
      params.remove(CARRY_OVER_KEY)
  return restored


def saved_bundle(source: str, path: Path = CHOICES_PATH) -> dict | None:
  saved = _read(path).get(source)
  if isinstance(saved, dict) and saved.get("mode") == "bundle" and not saved.get("retired") and isinstance(saved.get("bundle"), dict):
    return saved["bundle"]
  return None


def is_default_choice(source: str, path: Path = CHOICES_PATH) -> bool:
  saved = _read(path).get(source)
  return isinstance(saved, dict) and saved.get("mode") == "default"

