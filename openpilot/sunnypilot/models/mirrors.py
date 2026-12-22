"""Automatic mirror fallback with preferred-source caching and anti-DNS-pollution DoH fallback.

1. Tries the official origin first (preserving overseas behavior and unit tests), falls back to
   mainland-China-reachable mirrors (fastly/gcore/cdn jsDelivr + ghfast for GitHub manifests,
   hf-mirror.com for HuggingFace weights) on transport errors, timeouts, SSL errors, or DNS-hijacked
   HTML/error responses.
2. Caches the winning source index for 30 minutes so subsequent requests connect immediately.
3. If system UDP-53 DNS is polluted for a mirror host, resolves A records over AliDNS/DNSPod
   DNS-over-HTTPS (pure IP 223.5.5.5 / 1.12.12.12, zero UDP-53 dependency) while keeping full
   TLS SNI + certificate hostname verification.
All downloaded artifacts still undergo strict SHA256 verification against the manifest.
"""
from __future__ import annotations

import ipaddress
import json
import os
import re
import threading
import time
from urllib.parse import urlparse

import requests
from requests.adapters import HTTPAdapter

PREFERRED_TTL_S = 1800.0
PERSIST_PREFERRED_TTL_S = 86400.0
DOH_CACHE_TTL_S = 300.0
DOH_DOWN_S = 30.0  # both endpoints are plain IPs: neither reachable means there is no internet to resolve names for
CUSTOM_HF_MIRROR_PATH = "/data/model_hf_mirror"
CUSTOM_MANIFEST_MIRROR_PATH = "/data/model_manifest_mirror"
PREFERRED_PERSIST_PATH = "/data/model_mirror_pref.json"

DOH_ENDPOINTS = (
  "https://223.5.5.5/resolve",     # AliDNS DoH (direct IP, immune to UDP-53 pollution)
  "https://1.12.12.12/resolve",    # DNSPod DoH (direct IP, backup)
)

_RAW_GH_RE = re.compile(
  r"^https://raw\.githubusercontent\.com/([^/]+)/([^/]+)/(?:refs/heads/)?([^/]+)/(.+)$"
)
_HF_PREFIX = "https://huggingface.co/"

_lock = threading.Lock()
_preferred: dict[str, tuple[int, float]] = {}
_preferred_loaded = False
_doh_cache: dict[str, tuple[str, float]] = {}
_doh_lock = threading.Lock()  # one lookup at a time: a wave of mirrors that all fail asks once
_doh_down_until = 0.0


def reset_preferred_cache() -> None:
  global _preferred_loaded, _doh_down_until
  with _lock:
    _preferred.clear()
    _doh_cache.clear()
    _doh_down_until = 0.0
    _preferred_loaded = True


def _load_persisted_preferred(now: float, persist_path: str = PREFERRED_PERSIST_PATH) -> None:
  global _preferred_loaded
  if _preferred_loaded:
    return
  _preferred_loaded = True
  try:
    with open(persist_path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if not isinstance(data, dict):
      return
    wall_now = time.time()
    for bucket, item in data.items():
      if isinstance(item, dict):
        idx = int(item.get("idx", 0))
        saved_at = float(item.get("ts", 0.0))
        if idx > 0 and 0.0 <= (wall_now - saved_at) < PERSIST_PREFERRED_TTL_S:
          _preferred[bucket] = (idx, now + PREFERRED_TTL_S)
  except (OSError, ValueError, TypeError):
    pass


def _save_persisted_preferred(bucket: str, idx: int, persist_path: str = PREFERRED_PERSIST_PATH) -> None:
  try:
    data: dict = {}
    if os.path.isfile(persist_path):
      with open(persist_path, "r", encoding="utf-8") as f:
        loaded = json.load(f)
        if isinstance(loaded, dict):
          data = loaded
    data[bucket] = {"idx": int(idx), "ts": time.time()}
    tmp = f"{persist_path}.{os.getpid()}.tmp"
    with open(tmp, "w", encoding="utf-8") as f:
      json.dump(data, f)
    os.replace(tmp, persist_path)
  except OSError:
    pass


def _get_preferred(bucket: str, now: float | None = None) -> int:
  ts = time.monotonic() if now is None else now
  with _lock:
    _load_persisted_preferred(ts)
    entry = _preferred.get(bucket)
    if entry is None:
      return 0
    idx, expires_at = entry
    if ts >= expires_at:
      _preferred.pop(bucket, None)
      return 0
    return idx


def mark_preferred(bucket: str, idx: int, now: float | None = None) -> None:
  ts = time.monotonic() if now is None else now
  with _lock:
    _preferred[bucket] = (idx, ts + PREFERRED_TTL_S)
  _save_persisted_preferred(bucket, idx)


def _ordered_indices(count: int, bucket: str, now: float | None = None) -> list[int]:
  pref = _get_preferred(bucket, now=now)
  if not 0 <= pref < count:
    pref = 0
  return [pref] + [i for i in range(count) if i != pref]


def _read_custom_hf_mirror(path: str = CUSTOM_HF_MIRROR_PATH) -> str | None:
  try:
    with open(path, "r", encoding="utf-8") as f:
      val = f.read().strip().rstrip("/")
    if val.startswith(("https://", "http://")):
      return val + "/"
  except OSError:
    pass
  return None


def candidate_manifest_urls(url: str, *, now: float | None = None,
                            custom_mirror_path: str = CUSTOM_MANIFEST_MIRROR_PATH) -> list[tuple[int, str]]:
  """Return ordered (candidate_index, url) pairs for a model manifest URL."""
  m = _RAW_GH_RE.match(url)
  if not m:
    return [(0, url)]
  owner, repo, branch, rel_path = m.groups()
  urls = [
    url,
    f"https://fastly.jsdelivr.net/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://gcore.jsdelivr.net/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://cdn.jsdelivr.net/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://testingcf.jsdelivr.net/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://jsdelivr.b-cdn.net/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://jsd.onmicrosoft.cn/gh/{owner}/{repo}@{branch}/{rel_path}",
    f"https://gh-proxy.com/{url}",
    f"https://edgeone.gh-proxy.com/{url}",
    f"https://hk.gh-proxy.com/{url}",
    f"https://ghfast.top/{url}",
  ]
  custom = _read_custom_hf_mirror(custom_mirror_path)
  if custom:
    urls.append(f"{custom}{url}")
  return [(i, urls[i]) for i in _ordered_indices(len(urls), "manifest", now=now)]


def candidate_download_urls(url: str, *, now: float | None = None,
                            custom_mirror_path: str = CUSTOM_HF_MIRROR_PATH) -> list[tuple[int, str]]:
  """Return ordered (candidate_index, url) pairs for a model artifact download URL."""
  if not url.startswith(_HF_PREFIX):
    return [(0, url)]
  rel = url[len(_HF_PREFIX):]
  urls = [
    url,
    f"https://hf-mirror.com/{rel}",
  ]
  custom = _read_custom_hf_mirror(custom_mirror_path)
  if custom:
    urls.append(f"{custom}{rel}")
  return [(i, urls[i]) for i in _ordered_indices(len(urls), "hf", now=now)]


def _is_ip_or_local(hostname: str) -> bool:
  if not hostname or hostname in ("localhost", "localhost.localdomain"):
    return True
  try:
    ipaddress.ip_address(hostname)
    return True
  except ValueError:
    return False


def resolve_doh(hostname: str, *, now: float | None = None) -> str | None:
  """Resolve an IPv4 A record via AliDNS/DNSPod DoH (direct IP, bypasses UDP-53 DNS pollution)."""
  if _is_ip_or_local(hostname):
    return None
  with _doh_lock:
    return _resolve_doh(hostname, time.monotonic() if now is None else now)


def doh_down(now: float | None = None) -> bool:
  return (time.monotonic() if now is None else now) < _doh_down_until


def _resolve_doh(hostname: str, ts: float) -> str | None:
  global _doh_down_until
  with _lock:
    cached = _doh_cache.get(hostname)
    if cached is not None and ts < cached[1]:
      return cached[0]
  if doh_down(ts):
    return None

  unreachable = 0
  for endpoint in DOH_ENDPOINTS:
    try:
      resp = requests.get(endpoint, params={"name": hostname, "type": "A"}, timeout=(3, 4))
      if resp.status_code != 200:
        continue
      data = resp.json()
      for ans in data.get("Answer") or ():
        if ans.get("type") == 1:
          ip = str(ans.get("data", "")).strip()
          ipaddress.IPv4Address(ip)
          ttl = min(max(float(ans.get("TTL", 60)), 30.0), DOH_CACHE_TTL_S)
          with _lock:
            _doh_cache[hostname] = (ip, ts + ttl)
          return ip
    except requests.RequestException:
      unreachable += 1
    except Exception:
      continue
  if unreachable == len(DOH_ENDPOINTS):
    _doh_down_until = ts + DOH_DOWN_S
  return None


class _PinnedIPHTTPSAdapter(HTTPAdapter):
  """Connects to a DoH-resolved IP while preserving original SNI and TLS certificate verification."""

  def __init__(self, hostname: str, ip: str, **kwargs):
    self._hostname = hostname
    self._ip = ip
    super().__init__(**kwargs)

  def init_poolmanager(self, *args, **kwargs):
    kwargs["assert_hostname"] = self._hostname
    kwargs["server_hostname"] = self._hostname
    return super().init_poolmanager(*args, **kwargs)

  def send(self, request, *args, **kwargs):
    parsed = urlparse(request.url)
    if parsed.hostname == self._hostname:
      port_part = f":{parsed.port}" if parsed.port else ""
      request.url = request.url.replace(f"://{parsed.netloc}", f"://{self._ip}{port_part}", 1)
      request.headers["Host"] = parsed.netloc
    return super().send(request, *args, **kwargs)


def get_via_doh(url: str, *, headers: dict | None = None, timeout: tuple[float, float] | float = 10,
                stream: bool = False) -> requests.Response | None:
  """Attempt an HTTPS GET using a DoH-resolved IP for the URL's host. Returns None if DoH fails."""
  parsed = urlparse(url)
  if parsed.scheme != "https" or not parsed.hostname or _is_ip_or_local(parsed.hostname):
    return None
  ip = resolve_doh(parsed.hostname)
  if not ip:
    return None
  session = requests.Session()
  session.mount("https://", _PinnedIPHTTPSAdapter(parsed.hostname, ip))
  return session.get(url, headers=headers, timeout=timeout, stream=stream)


def is_html_hijack(response: requests.Response) -> bool:
  """Detect carrier/DNS-pollution HTML hijack pages returned in place of JSON or binary weights."""
  ctype = (response.headers.get("Content-Type") or "").lower()
  return "text/html" in ctype
