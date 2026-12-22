"""Is a downloaded model file the one its catalog entry names?

Hashing a model takes from tenths of a second to seconds, so a result is kept (across processes and
reboots) for as long as the file's size, times and inode stay the same; any change hashes it again.
Standard library only: the boot path uses this before anything else is up.
"""
from __future__ import annotations

from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

HASHES_PATH = Path("/data/opc4_model_hashes.json")
_hashes: dict[str, list] | None = None  # path -> [signature, sha256]
_SHA256_RE = re.compile(r"[0-9a-f]{64}", re.IGNORECASE)


def is_sha256(value) -> bool:
  """A catalog entry without a real checksum says nothing about its file, so it never matches one."""
  return isinstance(value, str) and _SHA256_RE.fullmatch(value) is not None


def _signature(path: str) -> list[int]:
  st = os.stat(path)
  return [st.st_size, st.st_mtime_ns, st.st_ctime_ns, st.st_ino]


def _load() -> dict[str, list]:
  try:
    data = json.loads(HASHES_PATH.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return {}
  return {k: v for k, v in data.items() if isinstance(v, list) and len(v) == 2} if isinstance(data, dict) else {}


@contextmanager
def _locked():
  fd = os.open(HASHES_PATH.with_name(f".{HASHES_PATH.name}.lock"), os.O_CREAT | os.O_RDWR, 0o600)
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    yield
  finally:
    os.close(fd)  # releases the lock


def _store(path: str, entry: list) -> None:
  """Add one result to those of the other processes (manager, models manager, modeld and companion all check)."""
  global _hashes
  _hashes = {**(_hashes or {}), path: entry}
  temp = None
  try:
    with _locked():
      merged = {k: v for k, v in {**_load(), path: entry}.items() if os.path.exists(k)}  # files that are gone are dropped
      with tempfile.NamedTemporaryFile("w", dir=HASHES_PATH.parent, delete=False, encoding="utf-8") as f:
        temp = f.name
        json.dump(merged, f)
      os.replace(temp, HASHES_PATH)
      _hashes = merged
  except OSError:  # only costs hashing it again in the next process
    if temp is not None:
      Path(temp).unlink(missing_ok=True)


def _known_hash(path: str, signature: list[int]) -> str | None:
  global _hashes
  if _hashes is None or _hashes.get(path, [None])[0] != signature:
    _hashes = {**(_hashes or {}), **_load()}  # another process may have hashed it since
  known = _hashes.get(path)
  return known[1] if known is not None and known[0] == signature else None


def known_match(path: str | os.PathLike, sha256: str) -> bool | None:
  """As file_matches, but never hashes: None for a file not checked since it last changed."""
  path = os.fspath(path)
  try:
    signature = _signature(path)
  except OSError:
    return False
  if signature[0] == 0 or not is_sha256(sha256):
    return False
  known = _known_hash(path, signature)
  return None if known is None else known == sha256.lower()


def file_matches(path: str | os.PathLike, sha256: str) -> bool:
  """False for a missing, empty or different file, or without a checksum. A file that cannot be read raises OSError."""
  if not is_sha256(sha256):
    return False
  path = os.fspath(path)
  try:
    before = _signature(path)
    if before[0] == 0:
      return False
    if (known := _known_hash(path, before)) is not None:
      return known == sha256.lower()
    with open(path, "rb") as f:
      digest = hashlib.file_digest(f, "sha256").hexdigest()
    if _signature(path) == before:  # not replaced while it was read
      _store(path, [before, digest])
  except FileNotFoundError:
    return False
  return digest == sha256.lower()
