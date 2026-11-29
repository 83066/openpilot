"""Tesla CH CAN GPS (0x309 position / 0x2F8 motion) for xlink on the phone.

carStateSP.teslaLaneGate carries the decoded GPS, true sample ages, the accepted-0x309 counter gpsPositionSeq and the
0x309 can logMonoTime gpsPositionMonoTime (CLOCK_BOOTTIME). ChGpsBridge turns that 100 Hz stream into discrete fixes: seq
advances once per accepted 0x309 frame (stationary repeats included), and fix_age_ms is measured on CLOCK_BOOTTIME from
the 0x309 arrival on the can bus, so time spent in carStateSP queues counts, never from when carStateSP was read.

Two wire formats:
  http_payload()          "ch-gps-v1", served by phonelinkd GET /gps and GET /gps/stream (SSE)
  companion_gps_message() {"type": "gps", ...}, pushed to xlink's C3CompanionServer at ws://<phone>:7071/v1

XlinkCompanionGpsPusher is a stdlib-only RFC 6455 client that pushes each new fix and backs off (1 s -> 15 s) while
the phone does not expose port 7071.
"""
import base64
import hashlib
import ipaddress
import json
import os
import re
import select
import socket
import struct
import subprocess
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
WS_TIMEOUT_S = 2.0
MAX_WS_FRAME_BYTES = 65536
MAX_HANDSHAKE_BYTES = 8192
WS_OPCODES = (0x0, 0x1, 0x2, 0x8, 0x9, 0xA)


def boottime_ns() -> int:
  """The bridge clock: CLOCK_BOOTTIME, the clock of can logMonoTime (pandad nanos_since_boot()) and gpsPositionMonoTime."""
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic_ns()


DEFAULT_BIGMODELD_EXE = str((Path(__file__).resolve().parents[2] / "selfdrive/bigmodeld/bigmodeld").resolve())


def bigmodeld_socket_inodes(proc_root: str = "/proc", bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> set[str]:
  """Socket inodes owned by the trusted bigmodeld binary, so renamed/unrelated executables never qualify."""
  inodes: set[str] = set()
  expected_exe = os.path.realpath(bigmodeld_exe)
  expected_name = os.path.basename(expected_exe)
  try:
    with os.scandir(proc_root) as entries:
      for entry in entries:
        if not entry.name.isdigit():
          continue
        try:
          exe_target = os.readlink(f"{entry.path}/exe")
        except OSError:
          continue
        if exe_target != expected_exe:
          if os.path.basename(exe_target) != expected_name and exe_target != bigmodeld_exe:
            continue
          if os.path.realpath(exe_target) != expected_exe:
            continue
        try:
          with os.scandir(f"{entry.path}/fd") as fds:
            for fd in fds:
              try:
                target = os.readlink(fd.path)
              except OSError:
                continue
              if target.startswith("socket:[") and target.endswith("]"):
                inodes.add(target[8:-1])
        except OSError:
          continue
  except OSError:
    return inodes
  return inodes


def find_bgm1_peers(proc_tcp_path: str = "/proc/net/tcp", proc_root: str = "/proc",
                    bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> list[str]:
  """IPv4 addresses bigmodeld has an ESTABLISHED connection to on BGM1_PORT (bigmodeld -> phone), in table order."""
  try:
    lines = Path(proc_tcp_path).read_text().splitlines()[1:]
  except OSError:  # not Linux / no procfs
    return []
  candidates: list[tuple[str, str]] = []
  for line in lines:
    fields = line.split()
    if len(fields) < 10 or fields[3] != TCP_ESTABLISHED:
      continue
    try:
      addr, port = fields[2].split(":")  # rem_address: little-endian hex IPv4 ':' hex port
      if int(port, 16) != BGM1_PORT:
        continue
      ip = socket.inet_ntoa(struct.pack("<I", int(addr, 16)))
    except (ValueError, struct.error):
      continue
    candidates.append((fields[9], ip))
  if not candidates:
    return []
  inodes = bigmodeld_socket_inodes(proc_root, bigmodeld_exe)
  if not inodes:
    return []
  peers = []
  for inode, ip in candidates:
    if inode in inodes and ip not in peers:
      peers.append(ip)
  return peers


def age_ms(stamp_ns: int, now_ns: int) -> int | None:
  """Whole ms since stamp_ns (clamped at 0); None when never stamped."""
  return max(0, (now_ns - stamp_ns) // 1_000_000) if stamp_ns else None


@dataclass(frozen=True)
class ChGpsFix:
  seq: int  # 0: no 0x309 seen yet
  fix_received_ns: int  # bridge clock: when the 0x309 frame arrived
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

  def motion_ok(self, now_ns: int) -> bool:
    """0x2F8 valid and still within its 1.5 s window: otherwise heading and speed are never reported."""
    age = age_ms(self.motion_received_ns, now_ns)
    return self.motion_valid and age is not None and age <= HTTP_MAX_AGE_MS


NO_FIX = ChGpsFix(0, 0, 0, False, False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


class ChGpsBridge:
  """Thread-safe: one ingesting thread (carStateSP), any number of readers / waiters."""

  def __init__(self, clock_ns=boottime_ns):
    self.clock_ns = clock_ns  # every now_ns / recv_ns passed in must be on this clock
    self._cond = threading.Condition()
    self._fix = NO_FIX
    self._position_key = None
    self._position_age_ms = None
    self._source_seq = 0

  def ingest(self, gate, recv_ns: int) -> bool:
    """Feed one valid carStateSP.teslaLaneGate received at recv_ns (bridge clock). True on a new 0x309 fix."""
    position_age, motion_age = gate.gpsPositionAgeMs, gate.gpsMotionAgeMs
    source_seq, position_ns = gate.gpsPositionSeq, gate.gpsPositionMonoTime
    fix = self._fix
    motion_seen = motion_age or gate.gpsMotionValid
    if position_ns:
      # True capture times: the 0x309 can logMonoTime, and 0x2F8 relative to it (both ages were taken at one publish).
      position_capture_ns = position_ns
      motion_received_ns = position_ns + (position_age - motion_age) * 1_000_000 if motion_seen else fix.motion_received_ns
    else:  # an older card without gpsPositionMonoTime: assume no transit time
      position_capture_ns = recv_ns - position_age * 1_000_000
      motion_received_ns = recv_ns - motion_age * 1_000_000 if motion_seen else fix.motion_received_ns
    key = (gate.gpsLatitude, gate.gpsLongitude, gate.gpsAccuracyM)
    if source_seq:
      new_fix = source_seq != self._source_seq
    else:
      # No gpsPositionSeq: 0 means never seen; a new frame shows as changed content or an age that went down.
      new_fix = position_age > 0 or key != (0.0, 0.0, 0.0)
      new_fix &= key != self._position_key or self._position_age_ms is None or position_age < self._position_age_ms
    self._source_seq = source_seq
    self._position_age_ms = position_age
    with self._cond:
      if new_fix:
        self._position_key = key
        fix_received_ns, seq = position_capture_ns, fix.seq + 1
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
    motion = fix.motion_ok(now_ns)
    return {"seq": fix.seq, "valid": fix.valid(now_ns, max_age_ms), "lat": round(fix.lat, 7), "lon": round(fix.lon, 7),
            "alt": 0.0, "acc_m": round(fix.acc_m, 2), "bearing_deg": fix.bearing_deg if motion else None,
            "speed_mps": round(fix.speed_kph / 3.6, 3) if motion else None, "fix_age_ms": age_ms(fix.fix_received_ns, now_ns)}

  def http_payload(self, now_ns: int, peer_match: bool, device: str) -> dict:
    """ch-gps-v1. fix_age_ms / motion_age_ms are None until the first frame; heading, speed and HDOP are None
    unless 0x2F8 is valid and fresh."""
    fix = self._fix
    common = self._common(fix, now_ns, HTTP_MAX_AGE_MS)
    motion = fix.motion_ok(now_ns)
    return {"schema": "ch-gps-v1", "device": device, "peer_match": peer_match, "seq": fix.seq, "valid": common["valid"],
            "position_valid": fix.position_valid, "motion_valid": motion,
            "lat": common["lat"], "lon": common["lon"], "alt": 0.0, "acc_m": common["acc_m"],
            "bearing_deg": common["bearing_deg"], "speed_mps": common["speed_mps"],
            "speed_kph": round(fix.speed_kph, 2) if motion else None,
            "hdop": round(fix.hdop, 2) if motion else None, "fix_age_ms": common["fix_age_ms"],
            "motion_age_ms": age_ms(fix.motion_received_ns, now_ns), "sat_used": 0, "source": SOURCE}

  def companion_gps_message(self, now_ns: int) -> dict | None:
    """xlink C3CompanionServer "gps" message; None before the first 0x309."""
    fix = self._fix
    if not fix.seq:
      return None
    return {"type": "gps", **self._common(fix, now_ns, COMPANION_MAX_AGE_MS),
            "motion_valid": fix.motion_ok(now_ns), "sat_used": 0, "source": SOURCE}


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


def _recv_exact(sock: socket.socket, n: int, deadline: float) -> bytes:
  """n bytes before the time.monotonic() deadline, across any number of partial reads."""
  data = b""
  while len(data) < n:
    remaining = deadline - time.monotonic()
    if remaining <= 0:
      raise WebSocketError("read deadline exceeded")
    sock.settimeout(remaining)
    try:
      chunk = sock.recv(n - len(data))
    except TimeoutError as e:
      raise WebSocketError("read deadline exceeded") from e
    if not chunk:
      raise WebSocketError("connection closed")
    data += chunk
  return data


def ws_read_frame(sock: socket.socket, timeout_s: float = WS_TIMEOUT_S, from_server: bool = False) -> tuple[int, bytes]:
  """(opcode, payload) of one whole frame within timeout_s; unmasks if masked. Raises WebSocketError on a malformed or
  oversized frame (and, from_server, on a masked one, RFC 6455 5.1); the caller must then close the socket."""
  previous_timeout, deadline = sock.gettimeout(), time.monotonic() + timeout_s
  try:
    b0, b1 = _recv_exact(sock, 2, deadline)
    opcode, n = b0 & 0x0F, b1 & 0x7F
    if b0 & 0x70 or opcode not in WS_OPCODES or (opcode >= 0x8 and (not b0 & 0x80 or n > 125)) or (from_server and b1 & 0x80):
      raise WebSocketError(f"malformed frame {b0:#04x} {b1:#04x}")
    if n == 126:
      n = struct.unpack("!H", _recv_exact(sock, 2, deadline))[0]
    elif n == 127:
      n = struct.unpack("!Q", _recv_exact(sock, 8, deadline))[0]
    if n > MAX_WS_FRAME_BYTES:
      raise WebSocketError(f"frame too large: {n} bytes")
    mask = _recv_exact(sock, 4, deadline) if b1 & 0x80 else None
    payload = _recv_exact(sock, n, deadline)
  finally:
    sock.settimeout(previous_timeout)
  if mask:
    payload = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
  return opcode, payload


def ws_connect(host: str, port: int = COMPANION_PORT, path: str = COMPANION_PATH, timeout: float = WS_TIMEOUT_S) -> socket.socket:
  """Connect and complete the RFC 6455 opening handshake within timeout seconds in total."""
  deadline = time.monotonic() + timeout
  sock = socket.create_connection((host, port), timeout=timeout)
  try:
    key = base64.b64encode(os.urandom(16)).decode()
    request = (f"GET {path} HTTP/1.1", f"Host: {host}:{port}", "Upgrade: websocket", "Connection: Upgrade",
               f"Sec-WebSocket-Key: {key}", "Sec-WebSocket-Version: 13", "", "")
    sock.sendall("\r\n".join(request).encode())
    response = b""
    while not response.endswith(b"\r\n\r\n"):  # byte by byte: a frame sent right after the 101 stays in the socket
      if len(response) > MAX_HANDSHAKE_BYTES:
        raise WebSocketError("handshake too large")
      response += _recv_exact(sock, 1, deadline)
    sock.settimeout(timeout)
    head = response[:-4].decode("latin-1").split("\r\n")
    headers = {k.strip().lower(): v.strip() for k, _, v in (line.partition(":") for line in head[1:])}
    accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
    status = head[0].split()
    connection = {token.strip().lower() for token in headers.get("connection", "").split(",")}
    if (status[:1] != ["HTTP/1.1"] or status[1:2] != ["101"] or headers.get("upgrade", "").lower() != "websocket" or
        "upgrade" not in connection or headers.get("sec-websocket-accept") != accept):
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


def configured_host(params=None) -> str | None:
  """A manual BigmodelServerHost IP; None when unset or "auto"."""
  host = params.get("BigmodelServerHost") if params is not None else None
  if isinstance(host, bytes):
    host = host.decode()
  host = (host or "").strip()
  return host if host and host != "auto" else None


def companion_peer(params=None, proc_tcp_path: str = "/proc/net/tcp", proc_root: str = "/proc",
                   bigmodeld_exe: str = DEFAULT_BIGMODELD_EXE) -> str | None:
  """The phone: bigmodeld's established BGM1 peer, else a manual BigmodelServerHost IP."""
  peers = find_bgm1_peers(proc_tcp_path, proc_root, bigmodeld_exe)
  return peers[0] if peers else configured_host(params)


class MdnsPhone:
  def __init__(self):
    self.expires = 0.0
    self.host = None

  def __call__(self):
    if time.monotonic() >= self.expires:
      self.expires = time.monotonic() + 15
      self.host = None
      try:
        output = subprocess.run(["avahi-browse", "-rpt", "_bigmodel._tcp"], capture_output=True, timeout=4).stdout
      except (OSError, subprocess.TimeoutExpired):
        return None
      for line in output.decode(errors="replace").splitlines():
        f = line.split(";")
        if len(f) >= 9 and f[0] == "=" and f[2] == "IPv4" and f[4] == "_bigmodel._tcp" and f[8] == str(BGM1_PORT):
          try:
            self.host = str(ipaddress.IPv4Address(f[7]))
          except ValueError:
            continue
          break
    return self.host


class XlinkCompanionGpsPusher:
  def __init__(self, bridge: ChGpsBridge, peer_fn, token_fn=lambda: None, device: str = "", port: int = COMPANION_PORT,
               *, params=None, branch: str = "", discover=None):
    self.bridge = bridge
    self.peer_fn = peer_fn
    self.token_fn = token_fn
    self.port = port
    self.params = params
    self.identity = {"dongle_id": device, "branch": branch}
    self.discover = discover
    self.vehicle = (False, "unknown", 0.0)
    self.status = None
    self.sent = 0
    self.connects = 0
    self._stop = threading.Event()

  def stop(self) -> None:
    self._stop.set()

  def _status(self, value):
    if self.params is not None and value != self.status:
      self.params.put("XlinkCompanionStatus", value, block=True)
    self.status = value

  def _code(self):
    return self.params.get("XlinkCompanionPairCode") if self.params is not None else None

  def _session(self, sock, peer, stop, token, code):
    def send(message):
      sock.sendall(ws_frame(json.dumps(message, separators=(",", ":"), allow_nan=False).encode()))

    last_seq = self.bridge.snapshot().seq
    send({"type": "hello", "proto": 1, **self.identity, "token": "" if code else token, "pair_code": code or ""})
    opcode, payload = ws_read_frame(sock, from_server=True)
    ack = json.loads(payload) if opcode == 1 else None
    if not isinstance(ack, dict) or ack.get("type") != "hello_ack" or type(ack.get("ok")) is not bool:
      raise WebSocketError("invalid hello_ack")
    if not ack["ok"]:
      if code and self._code() == code:
        self.params.remove("XlinkCompanionPairCode")
      error = ack.get("error")
      self._status(error if error in ("ERR_AUTH", "ERR_PROTOCOL", "ERR_TOKEN_SAVE") else "ERR_AUTH")
      return
    issued = ack.get("token", "")
    if issued or code:
      if not isinstance(issued, str) or not re.fullmatch("[0-9a-fA-F]{64}", issued):
        raise WebSocketError("invalid issued token")
      try:
        self.params.put("XlinkCompanionToken", issued, block=True)
      except (OSError, RuntimeError):
        if code and self._code() == code:
          self.params.remove("XlinkCompanionPairCode")
        self._status("ERR_TOKEN_SAVE")
        return
      if code and self._code() == code:
        self.params.remove("XlinkCompanionPairCode")
    self._status("Connected")
    next_status = 0.0
    while not stop.is_set():
      now = time.monotonic()
      if now >= next_status:
        if self._code():
          return
        moved = self.peer_fn()
        if moved and moved != peer:
          return
        onroad, gear, speed = self.vehicle
        send({"type": "device_status", **self.identity, "onroad": onroad, "gear": gear, "v_ego_mps": speed})
        next_status = now + 1
      seq = self.bridge.wait_for_update(last_seq, max(0, next_status - time.monotonic()))
      if seq != last_seq:
        last_seq = seq
        message = self.bridge.companion_gps_message(self.bridge.clock_ns())
        if message is not None and message["fix_age_ms"] is not None and message["fix_age_ms"] < COMPANION_MAX_AGE_MS:
          send(message)
          self.sent += 1
      while select.select([sock], [], [], 0)[0]:  # drain: answer pings, leave on close
        opcode, payload = ws_read_frame(sock, from_server=True)
        if opcode == 0x8:
          sock.sendall(ws_frame(payload[:2], 0x8))  # echo the status code, then close
          return
        if opcode == 0x9:
          sock.sendall(ws_frame(payload, 0xA))

  def run(self, stop: threading.Event | None = None) -> None:
    """Until stop (or self.stop()) is set."""
    if stop is not None:
      self._stop = stop
    stop = self._stop
    delay = BACKOFF_MIN_S
    while not stop.is_set():
      token, code = self.token_fn(), self._code()
      if not (token or code):
        if self.status not in ("ERR_AUTH", "ERR_PROTOCOL", "ERR_TOKEN_SAVE"):
          self._status("Unpaired")
        stop.wait(1)
        continue
      self._status("Pairing" if code else "Connecting")
      peer = self.peer_fn() or (self.discover and self.discover())
      if peer:
        try:
          with ws_connect(peer, self.port) as sock:
            self.connects += 1
            self._session(sock, peer, stop, token, code)
        except (OSError, ValueError):
          self._status("Connection failed")
        if self.status == "Connected":
          self._status("Disconnected")
          delay = BACKOFF_MIN_S
      stop.wait(delay)
      delay = min(delay * 2, BACKOFF_MAX_S)
