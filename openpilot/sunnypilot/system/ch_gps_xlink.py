"""Tesla CH CAN GPS (0x309 position / 0x2F8 motion) for xlink on the phone.

carStateSP.teslaLaneGate carries the decoded GPS plus true sample ages (card computes them on the can clock).
ChGpsBridge turns that 100 Hz stream into discrete fixes: seq advances only when a new 0x309 frame arrives, and
fix_age_ms is measured from that arrival, never from when carStateSP happened to be read.

Two wire formats:
  http_payload()          "ch-gps-v1", served by phonelinkd GET /gps and GET /gps/stream (SSE)
  companion_gps_message() {"type": "gps", ...}, pushed to xlink's C3CompanionServer at ws://<phone>:7071/v1

XlinkCompanionGpsPusher is a stdlib-only RFC 6455 client that pushes each new fix and backs off (1 s -> 15 s) while
the phone does not expose port 7071.
"""
import base64
import hashlib
import json
import os
import select
import socket
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path

BGM1_PORT = 7070  # bigmodeld's uplink to the phone (server port on the phone)
COMPANION_PORT = 7071
COMPANION_PATH = "/v1"
TCP_ESTABLISHED = "01"
HTTP_MAX_AGE_MS = 1500
COMPANION_MAX_AGE_MS = 500  # the phone drops companion GPS older than this
MAX_ACCURACY_M = 30.0
BACKOFF_MIN_S, BACKOFF_MAX_S = 1.0, 15.0
SOURCE = "tesla_ch_can"
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def find_bgm1_peers(proc_tcp_path: str = "/proc/net/tcp") -> list[str]:
  """IPv4 addresses this device has an ESTABLISHED connection to on BGM1_PORT (bigmodeld -> phone), in table order."""
  try:
    lines = Path(proc_tcp_path).read_text().splitlines()[1:]
  except OSError:  # not Linux / no procfs
    return []
  peers = []
  for line in lines:
    fields = line.split()
    if len(fields) < 4 or fields[3] != TCP_ESTABLISHED:
      continue
    try:
      addr, port = fields[2].split(":")  # rem_address: little-endian hex IPv4 ':' hex port
      ip = socket.inet_ntoa(struct.pack("<I", int(addr, 16)))
    except (ValueError, struct.error):
      continue
    if int(port, 16) == BGM1_PORT and ip not in peers:
      peers.append(ip)
  return peers


def age_ms(stamp_ns: int, now_ns: int) -> int | None:
  """Whole ms since stamp_ns (clamped at 0); None when never stamped."""
  return max(0, (now_ns - stamp_ns) // 1_000_000) if stamp_ns else None


@dataclass(frozen=True)
class ChGpsFix:
  seq: int  # 0: no 0x309 seen yet
  fix_received_ns: int  # bridge monotonic clock: when the 0x309 frame arrived
  motion_received_ns: int
  position_valid: bool
  motion_valid: bool
  lat: float
  lon: float
  acc_m: float
  bearing_deg: float
  speed_kph: float
  hdop: float

  def valid(self, now_ns: int, max_age_ms: int) -> bool:
    age = age_ms(self.fix_received_ns, now_ns)
    return (self.position_valid and age is not None and age <= max_age_ms and abs(self.lat) <= 85.0 and
            abs(self.lon) <= 180.0 and 0.0 < self.acc_m <= MAX_ACCURACY_M)


NO_FIX = ChGpsFix(0, 0, 0, False, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


class ChGpsBridge:
  """Thread-safe: one ingesting thread (carStateSP), any number of readers / waiters."""

  def __init__(self):
    self._cond = threading.Condition()
    self._fix = NO_FIX
    self._position_key = None
    self._position_age_ms = None

  def ingest(self, gate, recv_mono_ns: int) -> bool:
    """Feed one carStateSP.teslaLaneGate received at recv_mono_ns (time.monotonic_ns clock). True on a new 0x309 fix."""
    position_age, motion_age = gate.gpsPositionAgeMs, gate.gpsMotionAgeMs
    fix = self._fix
    motion_received_ns = recv_mono_ns - motion_age * 1_000_000 if motion_age or gate.gpsMotionValid else fix.motion_received_ns
    key = (gate.gpsLatitude, gate.gpsLongitude, gate.gpsAccuracyM)
    # 0 means never seen; a new frame shows as changed content or an age that went down (a fresh 0x309).
    new_fix = position_age > 0 or key != (0.0, 0.0, 0.0)
    new_fix &= key != self._position_key or self._position_age_ms is None or position_age < self._position_age_ms
    self._position_age_ms = position_age
    with self._cond:
      if new_fix:
        self._position_key = key
        fix_received_ns, seq = recv_mono_ns - position_age * 1_000_000, fix.seq + 1
      else:
        fix_received_ns, seq = fix.fix_received_ns, fix.seq
      self._fix = ChGpsFix(seq, fix_received_ns, motion_received_ns, bool(gate.gpsPositionValid), bool(gate.gpsMotionValid),
                           float(gate.gpsLatitude), float(gate.gpsLongitude), float(gate.gpsAccuracyM),
                           float(gate.gpsHeadingDeg), float(gate.gpsSpeedKph), float(gate.gpsHdop))
      if new_fix:
        self._cond.notify_all()
    return new_fix

  def snapshot(self) -> ChGpsFix:
    return self._fix

  def wait_for_update(self, last_seq: int, timeout: float) -> int:
    """Block until seq differs from last_seq (a new fix) or timeout; returns the current seq."""
    with self._cond:
      self._cond.wait_for(lambda: self._fix.seq != last_seq, timeout)
      return self._fix.seq

  def _common(self, fix: ChGpsFix, now_ns: int, max_age_ms: int) -> dict:
    return {"seq": fix.seq, "valid": fix.valid(now_ns, max_age_ms), "lat": round(fix.lat, 7), "lon": round(fix.lon, 7),
            "alt": 0.0, "acc_m": round(fix.acc_m, 2), "bearing_deg": fix.bearing_deg, "speed_mps": round(fix.speed_kph / 3.6, 3),
            "fix_age_ms": age_ms(fix.fix_received_ns, now_ns)}

  def http_payload(self, now_ns: int, peer_match: bool, device: str) -> dict:
    """ch-gps-v1. fix_age_ms / motion_age_ms are None until the first frame."""
    fix = self._fix
    common = self._common(fix, now_ns, HTTP_MAX_AGE_MS)
    return {"schema": "ch-gps-v1", "device": device, "peer_match": peer_match, "seq": fix.seq, "valid": common["valid"],
            "position_valid": fix.position_valid, "motion_valid": fix.motion_valid,
            "lat": common["lat"], "lon": common["lon"], "alt": 0.0, "acc_m": common["acc_m"],
            "bearing_deg": fix.bearing_deg, "speed_mps": common["speed_mps"], "speed_kph": round(fix.speed_kph, 2),
            "hdop": round(fix.hdop, 2), "fix_age_ms": common["fix_age_ms"],
            "motion_age_ms": age_ms(fix.motion_received_ns, now_ns), "sat_used": 0, "source": SOURCE}

  def companion_gps_message(self, now_ns: int) -> dict | None:
    """xlink C3CompanionServer "gps" message; None before the first 0x309."""
    fix = self._fix
    if not fix.seq:
      return None
    return {"type": "gps", **self._common(fix, now_ns, COMPANION_MAX_AGE_MS), "sat_used": 0, "source": SOURCE}


# --- RFC 6455 client ---------------------------------------------------------------------------------------------

class WebSocketError(OSError):
  pass


def ws_frame(payload: bytes, opcode: int = 0x1, mask: bytes | None = None) -> bytes:
  """One FIN client frame; clients must mask (RFC 6455 5.3)."""
  mask = os.urandom(4) if mask is None else mask
  n = len(payload)
  header = bytes((0x80 | opcode,))
  if n < 126:
    header += bytes((0x80 | n,))
  elif n < 1 << 16:
    header += bytes((0x80 | 126,)) + struct.pack("!H", n)
  else:
    header += bytes((0x80 | 127,)) + struct.pack("!Q", n)
  return header + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(payload))


def _recv_exact(sock: socket.socket, n: int) -> bytes:
  data = b""
  while len(data) < n:
    chunk = sock.recv(n - len(data))
    if not chunk:
      raise WebSocketError("connection closed")
    data += chunk
  return data


def ws_read_frame(sock: socket.socket) -> tuple[int, bytes]:
  """(opcode, payload) of one frame; unmasks if masked."""
  b0, b1 = _recv_exact(sock, 2)
  n = b1 & 0x7F
  if n == 126:
    n = struct.unpack("!H", _recv_exact(sock, 2))[0]
  elif n == 127:
    n = struct.unpack("!Q", _recv_exact(sock, 8))[0]
  mask = _recv_exact(sock, 4) if b1 & 0x80 else None
  payload = _recv_exact(sock, n)
  if mask:
    payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
  return b0 & 0x0F, payload


def ws_connect(host: str, port: int = COMPANION_PORT, path: str = COMPANION_PATH, timeout: float = 2.0) -> socket.socket:
  sock = socket.create_connection((host, port), timeout=timeout)
  try:
    key = base64.b64encode(os.urandom(16)).decode()
    request = (f"GET {path} HTTP/1.1", f"Host: {host}:{port}", "Upgrade: websocket", "Connection: Upgrade",
               f"Sec-WebSocket-Key: {key}", "Sec-WebSocket-Version: 13", "", "")
    sock.sendall("\r\n".join(request).encode())
    response = b""
    while not response.endswith(b"\r\n\r\n"):  # byte by byte: a frame sent right after the 101 stays in the socket
      chunk = sock.recv(1)
      if not chunk or len(response) > 8192:
        raise WebSocketError("handshake closed")
      response += chunk
    head = response[:-4].decode("latin-1").split("\r\n")
    headers = {k.strip().lower(): v.strip() for k, _, v in (line.partition(":") for line in head[1:])}
    accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
    if head[0].split()[1:2] != ["101"] or headers.get("sec-websocket-accept") != accept:
      raise WebSocketError(f"handshake rejected: {head[0]}")
    return sock
  except BaseException:
    sock.close()
    raise


def companion_token(params=None) -> str | None:
  """XLINK_COMPANION_TOKEN env, else Param XlinkCompanionToken when this build knows the key."""
  token = os.environ.get("XLINK_COMPANION_TOKEN")
  if token is None and params is not None:
    try:
      token = params.get("XlinkCompanionToken")
    except Exception:  # unknown key on builds without it
      token = None
  if isinstance(token, bytes):
    token = token.decode()
  return (token or "").strip() or None


def companion_peer(params=None, proc_tcp_path: str = "/proc/net/tcp") -> str | None:
  """The phone: bigmodeld's established BGM1 peer, else a manual BigmodelServerHost IP."""
  peers = find_bgm1_peers(proc_tcp_path)
  if peers:
    return peers[0]
  host = params.get("BigmodelServerHost") if params is not None else None
  if isinstance(host, bytes):
    host = host.decode()
  host = (host or "").strip()
  return host if host and host != "auto" else None


class XlinkCompanionGpsPusher:
  def __init__(self, bridge: ChGpsBridge, peer_fn, token_fn=lambda: None, device: str = "", port: int = COMPANION_PORT):
    self.bridge = bridge
    self.peer_fn = peer_fn
    self.token_fn = token_fn
    self.device = device
    self.port = port
    self.sent = 0
    self.connects = 0

  def _session(self, sock: socket.socket, peer: str, stop: threading.Event) -> None:
    token = self.token_fn()
    if token:
      sock.sendall(ws_frame(json.dumps({"type": "hello", "proto": 1, "device": self.device, "token": token}).encode()))
    last_seq = self.bridge.snapshot().seq  # only fixes that arrive while connected
    while not stop.is_set():
      seq = self.bridge.wait_for_update(last_seq, 1.0)
      if seq != last_seq:
        last_seq = seq
        message = self.bridge.companion_gps_message(time.monotonic_ns())
        if message is not None and message["fix_age_ms"] is not None and message["fix_age_ms"] < COMPANION_MAX_AGE_MS:
          sock.sendall(ws_frame(json.dumps(message, separators=(",", ":")).encode()))
          self.sent += 1
      while select.select([sock], [], [], 0)[0]:  # drain: answer pings, leave on close
        opcode, payload = ws_read_frame(sock)
        if opcode == 0x8:
          return
        if opcode == 0x9:
          sock.sendall(ws_frame(payload, 0xA))
      moved = self.peer_fn()
      if moved and moved != peer:
        return  # the phone moved: reconnect to the new peer

  def run(self, stop: threading.Event) -> None:
    delay = BACKOFF_MIN_S
    while not stop.is_set():
      peer = self.peer_fn()
      if not peer:
        stop.wait(delay)
        delay = min(delay * 2, BACKOFF_MAX_S)
        continue
      try:
        sock = ws_connect(peer, self.port)
      except OSError:
        stop.wait(delay)  # 7071 not exposed yet: near-zero CPU
        delay = min(delay * 2, BACKOFF_MAX_S)
        continue
      self.connects += 1
      delay = BACKOFF_MIN_S
      try:
        with sock:
          sock.settimeout(2.0)
          self._session(sock, peer, stop)
      except OSError:
        pass
      stop.wait(delay)
