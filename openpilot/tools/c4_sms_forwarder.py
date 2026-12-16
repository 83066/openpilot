#!/usr/bin/env python3
"""c4 SIM SMS receiver & Bark forwarder for Quectel EG916Q-GL (AGNOS 20.6 / opc4).

- Safely shares /dev/modem_at0 with /usr/comma/modem.py via /dev/shm/modem.lock (fcntl.flock).
- Never touches /dev/modem_at1 (pppd 4G data link).
- Full 3GPP TS 23.040 PDU decoder: GSM-7 (incl. ext), 8-bit, UCS2/UTF-16BE (Chinese),
  alphanumeric sender IDs, SCTS timestamp, and multi-part concatenated (UDH 0x00 / 0x08) SMS.
- Deletes SIM slots only after Bark HTTP 2xx confirms delivery; persists dedup hashes.
- Exponential push backoff; if the SIM backlog grows past SIM_BACKLOG_MAX, the oldest messages are
  moved into a private local spool (PENDING_PATH, mode 0600) so the SIM never fills up.
- Keeps the private Bark endpoint strictly outside Git repos (CONFIG_PATH = /data/c4_sms_config.json).
"""

from __future__ import annotations

import argparse
import contextlib
import fcntl
import hashlib
import json
import logging
import os
import re
import select
import sys
import termios
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any

AT_PORT = "/dev/modem_at0"
AT_LOCK = "/dev/shm/modem.lock"
CONFIG_PATH = "/data/c4_sms_config.json"
STATE_PATH = "/data/c4_sms_state.json"
RECENT_PATH = "/dev/shm/c4_sms_recent.json"
PENDING_PATH = "/data/c4_sms_pending.json"

DEFAULT_BARK_URL = ""  # Configure in /data/c4_sms_config.json: {"bark_url": "http(s)://<host>/<key>/", "group": "UFI-TOOLS_SMS"}
DEFAULT_GROUP = "UFI-TOOLS_SMS"
DEFAULT_POLL_S = 20.0
MAX_DEDUP_HASHES = 200
RECENT_MAX = 10                  # keep at most 10 recent messages; older ones are dropped

# Multi-part assembly: wait at least 2.5 poll intervals before pushing an incomplete message
MULTIPART_MIN_TIMEOUT_S = 45.0
MULTIPART_POLL_FACTOR = 2.5
MULTIPART_MAX_SPAN_S = 300.0     # parts of one message carry SCTS within this span

# Push failure backoff and SIM backlog fallback
BACKOFF_BASE_S = 20.0
BACKOFF_MAX_S = 600.0
SIM_BACKLOG_MAX = 20             # move the oldest unforwarded messages off the SIM above this
PENDING_MAX = 50                 # local spool cap; the oldest spooled messages are dropped beyond it

logging.basicConfig(
  level=logging.INFO,
  format="%(asctime)s %(levelname)s sms: %(message)s",
  datefmt="%Y-%m-%d %H:%M:%S",
)
log = logging.getLogger("c4_sms")

# 3GPP TS 23.038 GSM 7-bit default alphabet
GSM7_BASIC = (
  "@£$¥èéùìòÇ\nØø\rÅåΔ_ΦΓΛΩΠΨΣΘΞ\x1bÆæßÉ !\"#¤%&'()*+,-./0123456789:;<=>?"
  "¡ABCDEFGHIJKLMNOPQRSTUVWXYZÄÖÑÜ§¿abcdefghijklmnopqrstuvwxyzäöñüà"
)
GSM7_EXT = {
  0x0A: "\f", 0x14: "^", 0x28: "{", 0x29: "}", 0x2F: "\\",
  0x3C: "[", 0x3D: "~", 0x3E: "]", 0x40: "|", 0x65: "€",
}


@dataclass
class DecodedSms:
  index: int
  sender: str
  timestamp: str
  text: str
  concat_ref: int | None = None
  concat_total: int = 1
  concat_seq: int = 1


def _swap_semi_octets(data: bytes) -> str:
  out = []
  for b in data:
    lo = b & 0x0F
    hi = (b >> 4) & 0x0F
    out.append(f"{lo:X}")
    if hi != 0x0F:
      out.append(f"{hi:X}")
  return "".join(out)


def _decode_gsm7(data: bytes, septet_count: int, bit_offset: int = 0) -> str:
  # Unpack 7-bit septets starting at bit_offset
  total_bits = len(data) * 8
  septets: list[int] = []
  bit_pos = bit_offset
  while len(septets) < septet_count and (bit_pos + 7) <= total_bits:
    byte_idx = bit_pos // 8
    inner_bit = bit_pos % 8
    val = data[byte_idx] >> inner_bit
    if inner_bit > 1 and (byte_idx + 1) < len(data):
      val |= data[byte_idx + 1] << (8 - inner_bit)
    septets.append(val & 0x7F)
    bit_pos += 7

  out: list[str] = []
  i = 0
  while i < len(septets):
    c = septets[i]
    if c == 0x1B and (i + 1) < len(septets):
      out.append(GSM7_EXT.get(septets[i + 1], ""))
      i += 2
    else:
      out.append(GSM7_BASIC[c] if c < len(GSM7_BASIC) else "?")
      i += 1
  return "".join(out)


def _decode_scts(raw7: bytes) -> str:
  if len(raw7) < 7:
    return time.strftime("%Y-%m-%d %H:%M:%S")
  pairs = []
  for b in raw7[:6]:
    lo = b & 0x0F
    hi = (b >> 4) & 0x0F
    pairs.append(lo * 10 + hi)
  yy, mm, dd, hh, mi, ss = pairs
  year = 2000 + yy if yy < 80 else 1900 + yy
  return f"{year:04d}-{mm:02d}-{dd:02d} {hh:02d}:{mi:02d}:{ss:02d}"


def decode_pdu(pdu_hex: str, index: int = 0) -> DecodedSms:
  raw = bytes.fromhex(pdu_hex.strip())
  pos = 0
  if pos >= len(raw):
    raise ValueError("Empty PDU")

  # 1. SMSC info length (skip)
  smsc_len = raw[pos]
  pos += 1 + smsc_len
  if pos >= len(raw):
    raise ValueError("Truncated PDU after SMSC")

  # 2. First octet of SMS-DELIVER
  pdu_type = raw[pos]
  pos += 1
  mti = pdu_type & 0x03
  if mti != 0x00:
    raise ValueError(f"Not SMS-DELIVER (MTI={mti})")
  udhi = bool(pdu_type & 0x40)

  # 3. Originating Address (OA)
  oa_len = raw[pos]  # number of semi-octets (digits/nibbles)
  pos += 1
  oa_toa = raw[pos]
  pos += 1
  oa_bytes_len = (oa_len + 1) // 2
  oa_raw = raw[pos:pos + oa_bytes_len]
  pos += oa_bytes_len

  ton = (oa_toa >> 4) & 0x07
  if ton == 0x05:  # Alphanumeric sender ID (GSM-7 packed)
    septets = (oa_len * 4) // 7
    sender = _decode_gsm7(oa_raw, septets).rstrip("\x00")
  else:
    digits = _swap_semi_octets(oa_raw)[:oa_len]
    sender = ("+" + digits) if ton == 0x01 else digits

  # 4. PID & DCS & SCTS
  if pos + 9 > len(raw):
    raise ValueError("Truncated PDU before UDL")
  _pid = raw[pos]
  dcs = raw[pos + 1]
  scts = _decode_scts(raw[pos + 2:pos + 9])
  pos += 9

  # 5. User Data Length (UDL) + User Data (UD)
  udl = raw[pos]
  pos += 1
  ud = raw[pos:]

  # Determine alphabet from DCS (3GPP TS 23.038)
  if (dcs & 0x80) == 0x00:
    # 00xx general data coding and 01xx automatic-deletion groups share the alphabet bits
    alphabet = (dcs >> 2) & 0x03  # 0=GSM7, 1=8-bit, 2=UCS2, 3=reserved
    if alphabet == 3:
      alphabet = 0
  elif (dcs & 0xF0) == 0xF0:
    alphabet = 1 if (dcs & 0x04) else 0
  elif (dcs & 0xF0) == 0xE0:
    alphabet = 2  # UCS2 message waiting
  else:
    alphabet = 0

  concat_ref: int | None = None
  concat_total = 1
  concat_seq = 1
  udh_total_bytes = 0

  if udhi and len(ud) > 0:
    udhl = ud[0]
    udh_total_bytes = 1 + udhl
    u = 1
    while u + 2 <= min(udh_total_bytes, len(ud)):
      iei = ud[u]
      ielen = ud[u + 1]
      ied = ud[u + 2:u + 2 + ielen]
      if iei == 0x00 and len(ied) == 3:
        concat_ref, concat_total, concat_seq = ied[0], max(1, ied[1]), max(1, ied[2])
      elif iei == 0x08 and len(ied) == 4:
        concat_ref = (ied[0] << 8) | ied[1]
        concat_total, concat_seq = max(1, ied[2]), max(1, ied[3])
      u += 2 + ielen

  if alphabet == 2:  # UCS2 (UTF-16BE)
    payload = ud[udh_total_bytes:udl] if udl <= len(ud) else ud[udh_total_bytes:]
    if len(payload) % 2 == 1:
      payload = payload[:-1]
    text = payload.decode("utf-16-be", errors="replace")
  elif alphabet == 1:  # 8-bit
    payload = ud[udh_total_bytes:udl] if udl <= len(ud) else ud[udh_total_bytes:]
    text = payload.decode("utf-8", errors="replace")
  else:  # GSM 7-bit
    if udhi and udh_total_bytes > 0:
      udh_bits = udh_total_bytes * 8
      fill_bits = (7 - (udh_bits % 7)) % 7
      udh_septets = (udh_bits + fill_bits) // 7
      msg_septets = max(0, udl - udh_septets)
      text = _decode_gsm7(ud, msg_septets, bit_offset=udh_bits + fill_bits)
    else:
      text = _decode_gsm7(ud, udl, bit_offset=0)

  return DecodedSms(
    index=index,
    sender=sender or "未知号码",
    timestamp=scts,
    text=text,
    concat_ref=concat_ref,
    concat_total=concat_total,
    concat_seq=concat_seq,
  )


def _write_json_private(path: str, data: Any) -> None:
  """Atomically write JSON readable only by the owner (0600), regardless of umask."""
  tmp = path + ".tmp"
  fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
  try:
    os.fchmod(fd, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
      fd = -1
      json.dump(data, f, ensure_ascii=False)
  finally:
    if fd >= 0:
      os.close(fd)
  os.replace(tmp, path)


def _read_json_list(path: str) -> list:
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    return data if isinstance(data, list) else []
  except (OSError, ValueError):
    return []


def _scts_epoch(ts: str) -> float:
  try:
    return time.mktime(time.strptime(ts, "%Y-%m-%d %H:%M:%S"))
  except (ValueError, OverflowError):
    return 0.0


def load_config() -> dict[str, Any]:
  cfg: dict[str, Any] = {
    "bark_url": DEFAULT_BARK_URL,
    "group": DEFAULT_GROUP,
    "poll_s": DEFAULT_POLL_S,
  }
  try:
    with open(CONFIG_PATH, "r", encoding="utf-8") as f:
      user_cfg = json.load(f)
    if isinstance(user_cfg, dict):
      cfg.update({k: v for k, v in user_cfg.items() if v is not None})
  except (OSError, ValueError):
    pass
  return cfg


def build_bark_payload(sender: str, body: str, recv_time: str, group: str = DEFAULT_GROUP) -> dict[str, Any]:
  return {
    "body": f"【发送号码】{sender}\n【短信内容】{body}\n【接收时间】{recv_time}",
    "title": f"📩 收到短信：{sender}",
    "group": group,
    "copy": body,
    "isArchive": 1,
  }


def push_to_bark(url: str, sender: str, body: str, recv_time: str, group: str = DEFAULT_GROUP, timeout_s: float = 10.0) -> bool:
  if not url:
    log.warning("Bark URL not configured in %s", CONFIG_PATH)
    return False
  payload = build_bark_payload(sender, body, recv_time, group=group)
  raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
  req = urllib.request.Request(
    url,
    data=raw,
    headers={"Content-Type": "application/json; charset=utf-8"},
    method="POST",
  )
  try:
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
      code = getattr(resp, "status", 200)
      resp_text = resp.read(256).decode("utf-8", errors="ignore")
      if 200 <= code < 300:
        log.info("Bark push OK (%s): from=%s len=%d resp=%s", code, sender, len(body), resp_text.strip())
        return True
      log.warning("Bark push HTTP %s: %s", code, resp_text.strip())
      return False
  except (urllib.error.URLError, OSError, TimeoutError) as e:
    log.warning("Bark push failed: %s", e)
    return False


@contextlib.contextmanager
def _modem_at_session(port: str = AT_PORT, lock_path: str = AT_LOCK):
  lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o666)
  try:
    fcntl.flock(lock_fd, fcntl.LOCK_EX)
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
      attrs = termios.tcgetattr(fd)
      attrs[0] = 0
      attrs[1] = 0
      attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
      attrs[3] = 0
      attrs[4] = attrs[5] = termios.B115200
      attrs[6][termios.VMIN] = 0
      attrs[6][termios.VTIME] = 0
      termios.tcsetattr(fd, termios.TCSANOW, attrs)
      termios.tcflush(fd, termios.TCIOFLUSH)
      yield fd
    finally:
      os.close(fd)
  finally:
    fcntl.flock(lock_fd, fcntl.LOCK_UN)
    os.close(lock_fd)


def _at_cmd(fd: int, cmd: str, timeout_s: float = 2.0) -> list[str]:
  os.write(fd, (cmd + "\r").encode("ascii"))
  buf = bytearray()
  lines: list[str] = []
  deadline = time.monotonic() + timeout_s
  while time.monotonic() < deadline:
    remaining = max(0.02, deadline - time.monotonic())
    r, _, _ = select.select([fd], [], [], remaining)
    if not r:
      continue
    chunk = os.read(fd, 4096)
    if not chunk:
      continue
    buf.extend(chunk)
    while b"\n" in buf:
      raw_line, _, rest = buf.partition(b"\n")
      buf = bytearray(rest)
      line = raw_line.decode("ascii", errors="ignore").strip()
      if not line or line == cmd:
        continue
      lines.append(line)
      if line == "OK" or line == "ERROR" or line.startswith("+CMS ERROR") or line.startswith("+CME ERROR"):
        return lines
  return lines


def read_all_pdu_from_modem() -> list[DecodedSms]:
  with _modem_at_session() as fd:
    _at_cmd(fd, "AT", 1.0)
    _at_cmd(fd, 'AT+CPMS="ME","ME","ME"', 1.5)
    _at_cmd(fd, "AT+CMGF=0", 1.5)
    lines = _at_cmd(fd, "AT+CMGL=4", 4.0)

  results: list[DecodedSms] = []
  i = 0
  while i < len(lines):
    m = re.match(r"^\+CMGL:\s*(\d+)\s*,\s*(\d+)\s*,", lines[i])
    if m and (i + 1) < len(lines):
      idx = int(m.group(1))
      pdu_hex = lines[i + 1].strip()
      i += 2
      if re.fullmatch(r"[0-9A-Fa-f]+", pdu_hex):
        try:
          results.append(decode_pdu(pdu_hex, index=idx))
        except Exception as e:
          log.warning("Failed to decode PDU idx=%d: %s", idx, e)
      continue
    i += 1
  return results


def delete_sms_indices(indices: list[int]) -> None:
  if not indices:
    return
  with _modem_at_session() as fd:
    _at_cmd(fd, 'AT+CPMS="ME","ME","ME"', 1.5)
    _at_cmd(fd, "AT+CMGF=0", 1.5)
    for idx in sorted(set(indices)):
      _at_cmd(fd, f"AT+CMGD={idx}", 2.0)


class SmsForwarder:
  def __init__(self, cfg: dict[str, Any]):
    self.cfg = cfg
    self.seen_hashes: list[str] = self._load_seen()
    self.multipart_first_seen: dict[tuple[str, int, int, str], float] = {}
    self.fail_count = 0
    self.next_push_ts = 0.0
    self._backlog_warned = False

  @property
  def multipart_timeout_s(self) -> float:
    try:
      poll_s = float(self.cfg.get("poll_s", DEFAULT_POLL_S))
    except (TypeError, ValueError):
      poll_s = DEFAULT_POLL_S
    return max(MULTIPART_MIN_TIMEOUT_S, MULTIPART_POLL_FACTOR * poll_s)

  def _load_seen(self) -> list[str]:
    return [str(x) for x in _read_json_list(STATE_PATH)[-MAX_DEDUP_HASHES:]]

  def _save_seen(self) -> None:
    self.seen_hashes = self.seen_hashes[-MAX_DEDUP_HASHES:]
    try:
      _write_json_private(STATE_PATH, self.seen_hashes)
    except OSError:
      pass

  def _record_recent(self, sender: str, body: str, recv_time: str) -> None:
    recent = [r for r in _read_json_list(RECENT_PATH) if isinstance(r, dict)]
    recent.insert(0, {"from": sender, "body": body, "time": recv_time})
    try:
      _write_json_private(RECENT_PATH, recent[:RECENT_MAX])
    except OSError:
      pass

  def _load_pending(self) -> list[dict[str, str]]:
    return [p for p in _read_json_list(PENDING_PATH) if isinstance(p, dict) and p.get("hash")]

  def _save_pending(self, pending: list[dict[str, str]]) -> bool:
    try:
      if pending:
        _write_json_private(PENDING_PATH, pending)
      elif os.path.exists(PENDING_PATH):
        os.unlink(PENDING_PATH)
      return True
    except OSError as e:
      log.warning("Saving SMS spool failed: %s", e)
      return False

  @staticmethod
  def _msg_hash(sender: str, recv_time: str, body: str) -> str:
    return hashlib.sha1(f"{sender}|{recv_time}|{body}".encode("utf-8")).hexdigest()[:16]

  @staticmethod
  def _cluster_parts(parts: list[DecodedSms]) -> list[list[DecodedSms]]:
    """Split parts sharing (sender, ref, total) into distinct messages: one part per sequence number,
    and all parts within MULTIPART_MAX_SPAN_S of the first part's SCTS."""
    clusters: list[tuple[float, dict[int, DecodedSms]]] = []
    for p in sorted(parts, key=lambda s: (_scts_epoch(s.timestamp), s.index)):
      t = _scts_epoch(p.timestamp)
      for start, by_seq in clusters:
        if p.concat_seq not in by_seq and abs(t - start) <= MULTIPART_MAX_SPAN_S:
          by_seq[p.concat_seq] = p
          break
      else:
        clusters.append((t, {p.concat_seq: p}))
    return [[by_seq[s] for s in sorted(by_seq)] for _, by_seq in clusters]

  def assemble_ready_messages(self, items: list[DecodedSms], now: float | None = None) -> list[tuple[list[int], str, str, str]]:
    """Group multi-part SMS; return list of (sim_indices, sender, body, timestamp) ready to push."""
    now = time.monotonic() if now is None else now
    ready: list[tuple[list[int], str, str, str]] = []
    groups: dict[tuple[str, int, int], list[DecodedSms]] = {}

    for sms in items:
      if sms.concat_ref is not None and sms.concat_total > 1:
        groups.setdefault((sms.sender, sms.concat_ref, sms.concat_total), []).append(sms)
      else:
        ready.append(([sms.index], sms.sender, sms.text, sms.timestamp))

    timeout_s = self.multipart_timeout_s
    active_keys: set[tuple[str, int, int, str]] = set()
    for (sender, ref, total), parts in groups.items():
      for ordered in self._cluster_parts(parts):
        key = (sender, ref, total, ordered[0].timestamp)
        active_keys.add(key)
        first_ts = self.multipart_first_seen.setdefault(key, now)
        complete = len(ordered) >= total
        if not complete and (now - first_ts) < timeout_s:
          continue
        body = "".join(p.text for p in ordered)
        if not complete:
          body += f"\n[长短信不完整：收到 {len(ordered)}/{total} 段]"
        ready.append(([p.index for p in ordered], sender, body, ordered[0].timestamp))
        self.multipart_first_seen.pop(key, None)
        active_keys.discard(key)

    for k in list(self.multipart_first_seen):
      if k not in active_keys:
        self.multipart_first_seen.pop(k, None)
    return ready

  def _push(self, sender: str, body: str, recv_time: str, now: float) -> bool:
    ok = push_to_bark(self.cfg.get("bark_url", ""), sender, body, recv_time, group=self.cfg.get("group", DEFAULT_GROUP))
    if ok:
      self.fail_count = 0
      self.next_push_ts = 0.0
    else:
      self.fail_count += 1
      backoff = min(BACKOFF_MAX_S, BACKOFF_BASE_S * (2 ** (self.fail_count - 1)))
      self.next_push_ts = now + backoff
      log.warning("Bark push failed %d time(s) in a row; next try in %.0fs", self.fail_count, backoff)
    return ok

  def _mark_forwarded(self, h: str, sender: str, body: str, recv_time: str) -> None:
    self.seen_hashes.append(h)
    self._save_seen()
    self._record_recent(sender, body, recv_time)

  def poll_once(self, now: float | None = None) -> int:
    now = time.monotonic() if now is None else now
    forwarded = 0

    # 1. Retry the local spool first (messages moved off a full SIM), oldest first
    pending = self._load_pending()
    if pending and now >= self.next_push_ts:
      remaining: list[dict[str, str]] = []
      for i, p in enumerate(pending):
        if p["hash"] in self.seen_hashes:
          continue
        if not self._push(p.get("from", ""), p.get("body", ""), p.get("time", ""), now):
          remaining.extend(pending[i:])
          break
        self._mark_forwarded(p["hash"], p.get("from", ""), p.get("body", ""), p.get("time", ""))
        forwarded += 1
      if remaining != pending:
        pending = remaining
        self._save_pending(pending)

    if not os.path.exists(AT_PORT):
      return forwarded
    try:
      items = read_all_pdu_from_modem()
    except Exception as e:
      log.warning("Modem SMS read failed: %s", e)
      return forwarded
    if not items:
      return forwarded

    ready = self.assemble_ready_messages(items, now=now)
    to_delete: list[int] = []
    unsent: list[tuple[list[int], str, str, str, str]] = []
    for indices, sender, body, recv_time in sorted(ready, key=lambda r: _scts_epoch(r[3])):
      h = self._msg_hash(sender, recv_time, body)
      if h in self.seen_hashes:
        to_delete.extend(indices)
        continue
      if now >= self.next_push_ts and self._push(sender, body, recv_time, now):
        self._mark_forwarded(h, sender, body, recv_time)
        to_delete.extend(indices)
        forwarded += 1
      else:
        unsent.append((indices, sender, body, recv_time, h))

    # 2. SIM backlog fallback: keep the SIM below SIM_BACKLOG_MAX occupied slots so new SMS still arrive
    sim_used = len(items) - len(set(to_delete))
    if sim_used > SIM_BACKLOG_MAX and unsent:
      if not self._backlog_warned:
        log.warning("SIM SMS backlog %d > %d; spooling oldest messages to %s", sim_used, SIM_BACKLOG_MAX, PENDING_PATH)
        self._backlog_warned = True
      spooled_hashes = {p["hash"] for p in pending}
      spool_delete: list[int] = []
      for indices, sender, body, recv_time, h in unsent:
        if sim_used <= SIM_BACKLOG_MAX:
          break
        if h not in spooled_hashes:
          pending.append({"from": sender, "body": body, "time": recv_time, "hash": h})
          spooled_hashes.add(h)
        spool_delete.extend(indices)
        sim_used -= len(indices)
      if len(pending) > PENDING_MAX:
        log.warning("SMS spool over %d; dropping %d oldest message(s)", PENDING_MAX, len(pending) - PENDING_MAX)
        pending = pending[-PENDING_MAX:]
      # Only free SIM slots once the messages are safely on disk
      if self._save_pending(pending):
        to_delete.extend(spool_delete)
    elif sim_used <= SIM_BACKLOG_MAX:
      self._backlog_warned = False

    if to_delete:
      try:
        delete_sms_indices(to_delete)
      except Exception as e:
        log.warning("Delete SIM slots %s failed: %s", to_delete, e)
    return forwarded


def run_self_test() -> None:
  # 1. UCS2 Chinese SMS test ("验证码：123456" from +8610010)
  smsc = "00"
  pdu_type = "04"  # SMS-DELIVER, no UDHI
  oa = "0791680110F0"  # 7 digits, international (0x91) -> +8610010
  pid = "00"
  dcs = "08"  # UCS2
  scts = "62214100233323"  # 2026-12-14 00:32:33
  text_bytes = "验证码：123456".encode("utf-16-be")
  udl = f"{len(text_bytes):02X}"
  pdu_ucs2 = smsc + pdu_type + oa + pid + dcs + scts + udl + text_bytes.hex().upper()
  sms1 = decode_pdu(pdu_ucs2, index=3)
  assert sms1.sender == "+8610010", sms1.sender
  assert sms1.text == "验证码：123456", sms1.text
  assert sms1.timestamp == "2026-12-14 00:32:33", sms1.timestamp

  # 2. Multi-part UCS2 UDH concatenation test (2 parts)
  udh1 = bytes([0x05, 0x00, 0x03, 0x2A, 0x02, 0x01])
  udh2 = bytes([0x05, 0x00, 0x03, 0x2A, 0x02, 0x02])
  p1 = udh1 + "【中国联通】尊敬的用户，".encode("utf-16-be")
  p2 = udh2 + "本月流量剩余 28.5GB。".encode("utf-16-be")
  pdu_p1 = smsc + "44" + oa + pid + dcs + scts + f"{len(p1):02X}" + p1.hex().upper()
  pdu_p2 = smsc + "44" + oa + pid + dcs + scts + f"{len(p2):02X}" + p2.hex().upper()
  d1 = decode_pdu(pdu_p1, index=4)
  d2 = decode_pdu(pdu_p2, index=5)
  fwd = SmsForwarder({"bark_url": DEFAULT_BARK_URL, "group": DEFAULT_GROUP, "poll_s": 20.0})
  assert fwd.assemble_ready_messages([d1], now=100.0) == []
  merged = fwd.assemble_ready_messages([d1, d2], now=102.0)
  assert len(merged) == 1
  assert merged[0][0] == [4, 5]
  assert merged[0][2] == "【中国联通】尊敬的用户，本月流量剩余 28.5GB。"

  # 3. Verify exact Bark payload format
  bp = build_bark_payload(merged[0][1], merged[0][2], merged[0][3])
  assert bp["title"] == "📩 收到短信：+8610010"
  assert bp["group"] == "UFI-TOOLS_SMS"
  assert bp["copy"] == "【中国联通】尊敬的用户，本月流量剩余 28.5GB。"
  assert bp["isArchive"] == 1
  assert "【发送号码】+8610010\n【短信内容】" in bp["body"]
  print("SMS_FORWARDER_SELF_TEST_OK")


def main() -> int:
  parser = argparse.ArgumentParser(description="c4 SIM SMS receiver & Bark forwarder")
  parser.add_argument("--daemon", action="store_true", help="Run continuously in background")
  parser.add_argument("--once", action="store_true", help="Poll modem once and exit")
  parser.add_argument("--test-push", action="store_true", help="Send a test notification to Bark")
  parser.add_argument("--self-test", action="store_true", help="Run offline PDU & payload unit tests")
  args = parser.parse_args()

  if args.self_test:
    run_self_test()
    return 0

  cfg = load_config()
  if args.test_push:
    ok = push_to_bark(
      cfg["bark_url"],
      "c4-SIM测试",
      "c4 短信转发服务连通性测试成功！",
      time.strftime("%Y-%m-%d %H:%M:%S"),
      group=cfg["group"],
    )
    return 0 if ok else 1

  fwd = SmsForwarder(cfg)
  if args.once:
    fwd.poll_once()
    return 0

  poll_s = max(5.0, float(cfg.get("poll_s", DEFAULT_POLL_S)))
  log.info("Starting c4 SMS forwarder daemon (poll=%.0fs, group=%s)", poll_s, cfg["group"])
  while True:
    try:
      fwd.poll_once()
    except Exception:
      log.exception("Unexpected error in SMS poll loop")
    time.sleep(poll_s)


if __name__ == "__main__":
  sys.exit(main())
