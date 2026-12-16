#!/usr/bin/env python3
import hashlib
import json
import logging
import lzma
import os
import struct
import subprocess
import time
from collections.abc import Generator
from pathlib import Path
from urllib.parse import urlparse

import requests

SPARSE_CHUNK_FMT = struct.Struct('H2xI4x')

AGNOS_MANIFEST_FILE = "openpilot/system/hardware/comma/agnos.json"
AGNOS_MIRROR_CONFIG = Path("/data/agnos_mirror")
OFFICIAL_AGNOS_PREFIX = "https://commadist.azureedge.net/agnosupdate"

# Ordered mirror cache populated once per process by probe_mirrors()
_CACHED_MIRROR_ORDER: list[str] | None = None


def _load_configured_mirrors() -> list[str]:
  """Load optional mirror URL prefixes from AGNOS_MIRROR env var and /data/agnos_mirror."""
  mirrors: list[str] = []

  env_val = os.environ.get("AGNOS_MIRROR", "").strip()
  if env_val:
    for item in env_val.split(","):
      item = item.strip().rstrip("/")
      if item and item not in mirrors:
        mirrors.append(item)

  try:
    if AGNOS_MIRROR_CONFIG.exists():
      for raw_line in AGNOS_MIRROR_CONFIG.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip().rstrip("/")
        if line and not line.startswith("#") and line not in mirrors:
          mirrors.append(line)
  except OSError:
    pass

  return mirrors


def _rewrite_url_with_prefix(orig_url: str, prefix: str) -> str:
  """Rewrite an AGNOS partition URL to use a mirror prefix."""
  prefix = prefix.rstrip("/")
  if orig_url.startswith(OFFICIAL_AGNOS_PREFIX):
    suffix = orig_url[len(OFFICIAL_AGNOS_PREFIX):]
    return f"{prefix}{suffix}"
  filename = os.path.basename(urlparse(orig_url).path)
  return f"{prefix}/{filename}"


def resolve_candidate_urls(orig_url: str) -> list[str]:
  """Return ordered candidate URLs (configured mirrors + official fallback)."""
  global _CACHED_MIRROR_ORDER
  mirrors = _load_configured_mirrors()
  if not mirrors:
    return [orig_url]

  if _CACHED_MIRROR_ORDER is None:
    _CACHED_MIRROR_ORDER = probe_mirrors(mirrors, orig_url)

  urls: list[str] = []
  for prefix in _CACHED_MIRROR_ORDER:
    candidate = orig_url if prefix == "__OFFICIAL__" else _rewrite_url_with_prefix(orig_url, prefix)
    if candidate not in urls:
      urls.append(candidate)
  if orig_url not in urls:
    urls.append(orig_url)
  return urls


def probe_mirrors(mirrors: list[str], sample_url: str, timeout: float = 5.0) -> list[str]:
  """Probe configured mirrors and the official source, ranking reachable ones fastest-first."""
  candidates: list[tuple[str, str]] = [(m, _rewrite_url_with_prefix(sample_url, m)) for m in mirrors]
  candidates.append(("__OFFICIAL__", sample_url))

  reachable: list[tuple[float, str]] = []
  unreachable: list[str] = []

  for tag, url in candidates:
    t0 = time.monotonic()
    try:
      r = requests.get(
        url,
        headers={'Accept-Encoding': 'identity', 'Range': 'bytes=0-0'},
        stream=True,
        timeout=timeout,
      )
      status = r.status_code
      r.close()
      if status in (200, 206):
        dt = time.monotonic() - t0
        reachable.append((dt, tag))
        logging.info(f"AGNOS source probe OK ({dt*1000:.0f}ms, HTTP {status}): {url}")
      else:
        unreachable.append(tag)
        logging.warning(f"AGNOS source probe HTTP {status}: {url}")
    except requests.exceptions.RequestException as e:
      unreachable.append(tag)
      logging.warning(f"AGNOS source probe failed ({e}): {url}")

  reachable.sort(key=lambda x: x[0])
  ordered = [tag for _, tag in reachable] + unreachable
  return ordered


class _RangeNotSatisfiableError(requests.exceptions.RequestException):
  """Raised when a mirror returns HTTP 416 before the XZ stream reaches EOF."""


class StreamingDecompressor:
  """Streaming XZ downloader with HTTP Range resume and automatic mirror failover."""

  MAX_RESUME_RETRIES = 30
  FAILOVER_THRESHOLD = 2

  def __init__(self, url: str) -> None:
    self.urls = resolve_candidate_urls(url)
    self.url_idx = 0
    self.buf = b""
    self.bytes_downloaded = 0
    self.req: requests.Response | None = None
    self.it = None
    self.decompressor = lzma.LZMADecompressor(format=lzma.FORMAT_AUTO)
    self.eof = False
    self.sha256 = hashlib.sha256()

  def _close_stream(self) -> None:
    if self.req is not None:
      try:
        self.req.close()
      except Exception:
        pass
      self.req = None
      self.it = None

  def _open_stream(self) -> None:
    self._close_stream()
    url = self.urls[self.url_idx]
    headers = {'Accept-Encoding': 'identity'}
    if self.bytes_downloaded > 0:
      headers['Range'] = f'bytes={self.bytes_downloaded}-'

    req = requests.get(url, stream=True, headers=headers, timeout=(15, 30))
    if self.bytes_downloaded > 0:
      if req.status_code == 206:
        content_range = req.headers.get('Content-Range', '')
        expected_prefix = f'bytes {self.bytes_downloaded}-'
        if content_range and not content_range.startswith(expected_prefix):
          req.close()
          raise requests.exceptions.RequestException(
            f"Unexpected Content-Range '{content_range}', expected '{expected_prefix}...'"
          )
      elif req.status_code == 416:
        content_range = req.headers.get('Content-Range', '')
        req.close()
        if self.decompressor.eof:
          self.eof = True
          return
        raise _RangeNotSatisfiableError(
          f"Server at {url} returned HTTP 416 (Content-Range: '{content_range}') "
          f"at offset {self.bytes_downloaded} before XZ EOF"
        )
      else:
        status = req.status_code
        req.close()
        raise requests.exceptions.RequestException(
          f"Server at {url} did not honor Range request (HTTP {status})"
        )
    else:
      req.raise_for_status()

    self.req = req
    self.it = req.iter_content(chunk_size=64 * 1024)

  def _next_compressed_chunk(self) -> bytes:
    consecutive_url_errors = 0
    for attempt in range(self.MAX_RESUME_RETRIES):
      try:
        if self.req is None or self.it is None:
          self._open_stream()
          if self.eof:
            return b""
        chunk = next(self.it)
        if chunk:
          self.bytes_downloaded += len(chunk)
          return chunk
        # Empty keep-alive chunk, continue loop
      except StopIteration:
        self._close_stream()
        if self.decompressor.eof or not self.decompressor.needs_input:
          self.eof = True
          return b""
        # Stream closed before XZ footer was received: resume or fail over to backup source
        consecutive_url_errors += 1
        cur_url = self.urls[self.url_idx]
        logging.warning(
          f"AGNOS stream ended prematurely at {self.bytes_downloaded} bytes on {cur_url} "
          f"(XZ EOF not reached, attempt {attempt + 1}/{self.MAX_RESUME_RETRIES})"
        )
        if len(self.urls) > 1 and consecutive_url_errors >= self.FAILOVER_THRESHOLD:
          self.url_idx = (self.url_idx + 1) % len(self.urls)
          consecutive_url_errors = 0
          logging.info(f"AGNOS switching download source to: {self.urls[self.url_idx]}")
        time.sleep(min(2 * (attempt + 1), 10))
      except (requests.exceptions.RequestException, OSError) as e:
        self._close_stream()
        immediate_failover = isinstance(e, _RangeNotSatisfiableError)
        consecutive_url_errors = self.FAILOVER_THRESHOLD if immediate_failover else (consecutive_url_errors + 1)
        cur_url = self.urls[self.url_idx]
        logging.warning(
          f"AGNOS stream interrupted at {self.bytes_downloaded} bytes on {cur_url} "
          f"(attempt {attempt + 1}/{self.MAX_RESUME_RETRIES}): {e}"
        )
        if len(self.urls) > 1 and consecutive_url_errors >= self.FAILOVER_THRESHOLD:
          self.url_idx = (self.url_idx + 1) % len(self.urls)
          consecutive_url_errors = 0
          logging.info(f"AGNOS switching download source to: {self.urls[self.url_idx]}")
        if not immediate_failover:
          time.sleep(min(2 * (attempt + 1), 10))

    raise requests.exceptions.RequestException(
      f"Exceeded {self.MAX_RESUME_RETRIES} resume attempts at {self.bytes_downloaded} bytes"
    )

  def read(self, length: int) -> bytes:
    while len(self.buf) < length and not self.eof:
      if self.decompressor.needs_input:
        compressed = self._next_compressed_chunk()
        if not compressed and self.eof:
          break
      else:
        compressed = b''

      self.buf += self.decompressor.decompress(compressed, max_length=length)

      if self.decompressor.eof:
        self.eof = True
        self._close_stream()
        break

    if self.eof and not self.decompressor.eof:
      raise requests.exceptions.RequestException(
        f"AGNOS XZ stream terminated before EOF at {self.bytes_downloaded} bytes"
      )

    result = self.buf[:length]
    self.buf = self.buf[length:]

    self.sha256.update(result)
    return result


def unsparsify(f: StreamingDecompressor) -> Generator[bytes, None, None]:
  # https://source.android.com/devices/bootloader/images#sparse-format
  magic = struct.unpack("I", f.read(4))[0]
  assert(magic == 0xed26ff3a)

  # Version
  major = struct.unpack("H", f.read(2))[0]
  minor = struct.unpack("H", f.read(2))[0]
  assert(major == 1 and minor == 0)

  f.read(2)  # file header size
  f.read(2)  # chunk header size

  block_sz = struct.unpack("I", f.read(4))[0]
  f.read(4)  # total blocks
  num_chunks = struct.unpack("I", f.read(4))[0]
  f.read(4)  # crc checksum

  for _ in range(num_chunks):
    chunk_type, out_blocks = SPARSE_CHUNK_FMT.unpack(f.read(12))

    if chunk_type == 0xcac1:  # Raw
      # TODO: yield in smaller chunks. Yielding only block_sz is too slow. Largest observed data chunk is 252 MB.
      yield f.read(out_blocks * block_sz)
    elif chunk_type == 0xcac2:  # Fill
      filler = f.read(4) * (block_sz // 4)
      for _ in range(out_blocks):
        yield filler
    elif chunk_type == 0xcac3:  # Don't care
      yield b""
    else:
      raise Exception("Unhandled sparse chunk type")


# noop wrapper with same API as unsparsify() for non sparse images
def noop(f: StreamingDecompressor) -> Generator[bytes, None, None]:
  while len(chunk := f.read(1024 * 1024)) > 0:
    yield chunk


def get_target_slot_number() -> int:
  current_slot = subprocess.check_output(["abctl", "--boot_slot"], encoding='utf-8').strip()
  return 1 if current_slot == "_a" else 0


def slot_number_to_suffix(slot_number: int) -> str:
  assert slot_number in (0, 1)
  return '_a' if slot_number == 0 else '_b'


def get_partition_path(target_slot_number: int, partition: dict) -> str:
  path = f"/dev/disk/by-partlabel/{partition['name']}"

  if partition.get('has_ab', True):
    path += slot_number_to_suffix(target_slot_number)

  return path


def get_raw_hash(path: str, partition_size: int) -> str:
  raw_hash = hashlib.sha256()
  pos, chunk_size = 0, 1024 * 1024

  with open(path, 'rb+') as out:
    while pos < partition_size:
      n = min(chunk_size, partition_size - pos)
      raw_hash.update(out.read(n))
      pos += n

  return raw_hash.hexdigest().lower()


def verify_partition(target_slot_number: int, partition: dict[str, str | int], force_full_check: bool = False) -> bool:
  full_check = partition['full_check'] or force_full_check
  path = get_partition_path(target_slot_number, partition)

  if not isinstance(partition['size'], int):
    return False

  partition_size: int = partition['size']

  if not isinstance(partition['hash_raw'], str):
    return False

  partition_hash: str = partition['hash_raw']

  if full_check:
    return get_raw_hash(path, partition_size) == partition_hash.lower()
  else:
    with open(path, 'rb+') as out:
      out.seek(partition_size)
      return out.read(64) == partition_hash.lower().encode()


def clear_partition_hash(target_slot_number: int, partition: dict) -> None:
  path = get_partition_path(target_slot_number, partition)
  with open(path, 'wb+') as out:
    partition_size = partition['size']

    out.seek(partition_size)
    out.write(b"\x00" * 64)
    os.sync()


def extract_compressed_image(target_slot_number: int, partition: dict, cloudlog):
  path = get_partition_path(target_slot_number, partition)
  downloader = StreamingDecompressor(partition['url'])

  with open(path, 'wb+') as out:
    # Flash partition
    last_p = 0
    raw_hash = hashlib.sha256()
    f = unsparsify if partition['sparse'] else noop
    for chunk in f(downloader):
      raw_hash.update(chunk)
      out.write(chunk)
      p = int(out.tell() / partition['size'] * 100)
      if p != last_p:
        last_p = p
        print(f"Installing {partition['name']}: {p}", flush=True)

    if raw_hash.hexdigest().lower() != partition['hash_raw'].lower():
      raise Exception(f"Raw hash mismatch '{raw_hash.hexdigest().lower()}'")

    if downloader.sha256.hexdigest().lower() != partition['hash'].lower():
      raise Exception("Uncompressed hash mismatch")

    if out.tell() != partition['size']:
      raise Exception("Uncompressed size mismatch")

    os.sync()


def flash_partition(target_slot_number: int, partition: dict, cloudlog, standalone=False):
  cloudlog.info(f"Downloading and writing {partition['name']}")

  if verify_partition(target_slot_number, partition):
    cloudlog.info(f"Already flashed {partition['name']}")
    return

  # Clear hash before flashing in case we get interrupted
  full_check = partition['full_check']
  if not full_check:
    clear_partition_hash(target_slot_number, partition)

  path = get_partition_path(target_slot_number, partition)

  extract_compressed_image(target_slot_number, partition, cloudlog)

  # Write hash after successful flash
  if not full_check:
    with open(path, 'wb+') as out:
      out.seek(partition['size'])
      out.write(partition['hash_raw'].lower().encode())


def swap(manifest_path: str, target_slot_number: int, cloudlog) -> None:
  update = json.load(open(manifest_path))
  for partition in update:
    if not partition.get('full_check', False):
      clear_partition_hash(target_slot_number, partition)

  while True:
    out = subprocess.check_output(f"abctl --set_active {target_slot_number}", shell=True, stderr=subprocess.STDOUT, encoding='utf8')
    if ("No such file or directory" not in out) and ("lun as boot lun" in out):
      cloudlog.info(f"Swap successful {out}")
      break
    else:
      cloudlog.error(f"Swap failed {out}")


def flash_agnos_update(manifest_path: str, target_slot_number: int, cloudlog, standalone=False) -> None:
  update = json.load(open(manifest_path))

  cloudlog.info(f"Target slot {target_slot_number}")

  # set target slot as unbootable
  subprocess.run(f"abctl --set_unbootable {target_slot_number}", shell=True)

  for partition in update:
    success = False

    for retries in range(10):
      try:
        flash_partition(target_slot_number, partition, cloudlog, standalone)
        success = True
        break

      except requests.exceptions.RequestException:
        cloudlog.exception("Failed")
        cloudlog.info(f"Failed to download {partition['name']}, retrying ({retries})")
        time.sleep(10)

    if not success:
      cloudlog.info(f"Failed to flash {partition['name']}, aborting")
      raise Exception("Maximum retries exceeded")

  cloudlog.info(f"AGNOS ready on slot {target_slot_number}")


def verify_agnos_update(manifest_path: str, target_slot_number: int) -> bool:
  update = json.load(open(manifest_path))
  return all(verify_partition(target_slot_number, partition) for partition in update)


if __name__ == "__main__":
  import argparse

  parser = argparse.ArgumentParser(description="Flash and verify AGNOS update",
                                   formatter_class=argparse.ArgumentDefaultsHelpFormatter)

  parser.add_argument("--verify", action="store_true", help="Verify and perform swap if update ready")
  parser.add_argument("--swap", action="store_true", help="Verify and perform swap, downloads if necessary")
  parser.add_argument("manifest", help="Manifest json")
  args = parser.parse_args()

  logging.basicConfig(level=logging.INFO)

  target_slot_number = get_target_slot_number()
  if args.verify:
    if verify_agnos_update(args.manifest, target_slot_number):
      swap(args.manifest, target_slot_number, logging)
      exit(0)
    exit(1)
  elif args.swap:
    while not verify_agnos_update(args.manifest, target_slot_number):
      logging.error("Verification failed. Flashing AGNOS")
      flash_agnos_update(args.manifest, target_slot_number, logging, standalone=True)

    logging.warning(f"Verification succeeded. Swapping to slot {target_slot_number}")
    swap(args.manifest, target_slot_number, logging)
  else:
    flash_agnos_update(args.manifest, target_slot_number, logging, standalone=True)
