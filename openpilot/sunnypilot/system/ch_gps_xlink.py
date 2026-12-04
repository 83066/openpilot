"""Tesla CH CAN GPS (0x309 position / 0x2F8 motion) for xlink on the phone.

carStateSP.teslaLaneGate carries the decoded GPS, true sample ages, the accepted-0x309 counter gpsPositionSeq and the
0x309 can logMonoTime gpsPositionMonoTime (CLOCK_BOOTTIME). ChGpsBridge turns that 100 Hz stream into discrete fixes: seq
advances once per accepted 0x309 frame (stationary repeats included), and fix_age_ms is measured on CLOCK_BOOTTIME from
the 0x309 arrival on the can bus, so time spent in carStateSP queues counts, never from when carStateSP was read.

XlinkCompanionGpsPusher is a websocket-client RFC 6455 client that pushes each new fix and backs off (1 s -> 15 s) while
the phone does not expose port 7071. On the same socket it keeps the phone's latest `nav_state` (parse_nav_state), which
phonelinkd republishes as navStateSP: the single source of phone navigation.
"""
import ipaddress
import json
import math
import os
import re
import select
import subprocess
import threading
import time
from dataclasses import dataclass

import websocket

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.common.clock import boottime_ns
from openpilot.sunnypilot.selfdrive.car.tesla.ch_frames import CH_ADDRESSES
from openpilot.sunnypilot.system.xlink_peer import (BGM1_PORT, DEFAULT_BIGMODELD_EXE, TCP_ESTABLISHED, bigmodeld_socket_inodes,  # noqa: F401
                                                    companion_peer, configured_host, find_bgm1_peers)

COMPANION_PORT = 7071
COMPANION_PATH = "/v1"
MOTION_MAX_AGE_MS = 1500
COMPANION_MAX_AGE_MS = 500  # the phone drops companion GPS older than this
MAX_ACCURACY_M = 30.0
BACKOFF_MIN_S, BACKOFF_MAX_S = 1.0, 15.0
SOURCE = "tesla_ch_can"
WS_TIMEOUT_S = 2.0  # shortcut: websocket-client applies it per socket read, not as a total deadline per frame
MAX_WS_FRAME_BYTES = 65536
DIAG_LOG_INTERVAL_S = 10.0
VALID_FLIP_LOG_INTERVAL_S = 2.0  # valid/invalid flapping must not flood the log


def _gcj_delta(lat: float, lon: float) -> tuple[float, float]:
  """Standard GCJ-02 offset (deg) from WGS-84 inside China's bounding box; (0, 0) outside or non-finite."""
  if not (math.isfinite(lat) and math.isfinite(lon) and 0.8293 <= lat <= 55.8271 and 72.004 <= lon <= 137.8347):
    return 0.0, 0.0
  x, y = lon - 105.0, lat - 35.0
  a, ee = 6378245.0, 0.00669342162296594323
  dlat = (-100.0 + 2.0 * x + 3.0 * y + 0.2 * y * y + 0.1 * x * y + 0.2 * math.sqrt(abs(x)) +
          (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0 +
          (20.0 * math.sin(y * math.pi) + 40.0 * math.sin(y / 3.0 * math.pi)) * 2.0 / 3.0 +
          (160.0 * math.sin(y / 12.0 * math.pi) + 320.0 * math.sin(y * math.pi / 30.0)) * 2.0 / 3.0)
  dlon = (300.0 + x + 2.0 * y + 0.1 * x * x + 0.1 * x * y + 0.1 * math.sqrt(abs(x)) +
          (20.0 * math.sin(6.0 * x * math.pi) + 20.0 * math.sin(2.0 * x * math.pi)) * 2.0 / 3.0 +
          (20.0 * math.sin(x * math.pi) + 40.0 * math.sin(x / 3.0 * math.pi)) * 2.0 / 3.0 +
          (150.0 * math.sin(x / 12.0 * math.pi) + 300.0 * math.sin(x / 30.0 * math.pi)) * 2.0 / 3.0)
  rad_lat = lat / 180.0 * math.pi
  magic = math.sin(rad_lat)
  magic = 1.0 - ee * magic * magic
  sqrt_magic = math.sqrt(magic)
  return ((dlat * 180.0) / ((a * (1.0 - ee)) / (magic * sqrt_magic) * math.pi),
          (dlon * 180.0) / (a / sqrt_magic * math.cos(rad_lat) * math.pi))


def wgs84_to_gcj02(lat: float, lon: float) -> tuple[float, float]:
  dlat, dlon = _gcj_delta(lat, lon)
  return lat + dlat, lon + dlon


def gcj02_to_wgs84(lat: float, lon: float) -> tuple[float, float]:
  # Two iterations of fixed-point inversion achieve <0.5 m accuracy across China.
  w_lat, w_lon = lat, lon
  for _ in range(2):
    dlat, dlon = _gcj_delta(w_lat, w_lon)
    w_lat, w_lon = lat - dlat, lon - dlon
  return w_lat, w_lon


def format_gps_diag(event: str, message: dict, peer: str, sent: int, dropped_stale: int) -> str:
  """One-line coordinate diagnostic for comparing C3 raw 0x309 fixes against xlink/AMap logs."""
  lat, lon = message.get("lat"), message.get("lon")
  finite = isinstance(lat, (int, float)) and isinstance(lon, (int, float)) and math.isfinite(lat) and math.isfinite(lon)
  raw_str = f"{lat:.7f},{lon:.7f}" if finite else f"{lat},{lon}"
  if finite:
    gcj_lat, gcj_lon = wgs84_to_gcj02(lat, lon)
    wgs_lat, wgs_lon = gcj02_to_wgs84(lat, lon)
    datum_str = f"if_wgs_gcj={gcj_lat:.7f},{gcj_lon:.7f} if_gcj_wgs={wgs_lat:.7f},{wgs_lon:.7f}"
  else:
    datum_str = "if_wgs_gcj=none if_gcj_wgs=none"
  brg = f"{message['bearing_deg']:.1f}" if isinstance(message.get("bearing_deg"), (int, float)) else "none"
  spd = f"{message['speed_mps']:.2f}" if isinstance(message.get("speed_mps"), (int, float)) else "none"
  hdop = f"{message['hdop']:.2f}" if isinstance(message.get("hdop"), (int, float)) else "none"
  return " ".join((
    f"{event} peer={peer} seq={message.get('seq')} valid={message.get('valid')}",
    f"raw={raw_str} {datum_str} acc={message.get('acc_m')}m hdop={hdop} age={message.get('fix_age_ms')}ms",
    f"motion={message.get('motion_valid')} brg={brg} spd={spd} sent={sent} stale={dropped_stale}",
  ))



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
    return self.motion_valid and age is not None and age <= MOTION_MAX_AGE_MS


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

  def companion_gps_message(self, now_ns: int) -> dict | None:
    """xlink C3CompanionServer "gps" message; None before the first 0x309."""
    fix = self._fix
    if not fix.seq:
      return None
    motion = fix.motion_ok(now_ns)
    hdop = round(fix.hdop, 2) if motion and math.isfinite(fix.hdop) and 0.0 < fix.hdop < 25.5 else None
    return {"type": "gps", "seq": fix.seq, "valid": fix.valid(now_ns, COMPANION_MAX_AGE_MS), "lat": round(fix.lat, 7), "lon": round(fix.lon, 7),
            "alt": 0.0, "acc_m": round(fix.acc_m, 2), "bearing_deg": fix.bearing_deg if motion else None,
            "speed_mps": round(fix.speed_kph / 3.6, 3) if motion else None, "hdop": hdop,
            "fix_age_ms": age_ms(fix.fix_received_ns, now_ns),
            "motion_valid": motion, "sat_used": 0, "source": SOURCE}

# --- RFC 6455 client (websocket-client) ----------------------------------------------------------------------------

WebSocketError = websocket.WebSocketException


class _CompanionWebSocket(websocket.WebSocket):
  """Rejects an oversized or masked server frame (RFC 6455 5.1) as soon as its header is read; the caller must close."""

  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    buffer = self.frame_buffer
    recv_length = buffer.recv_length

    def bounded_recv_length():
      recv_length()
      if buffer.length > MAX_WS_FRAME_BYTES:
        raise WebSocketError(f"frame too large: {buffer.length} bytes")
      if buffer.has_mask():
        raise WebSocketError("masked server frame")

    buffer.recv_length = bounded_recv_length


def ws_connect(host: str, port: int = COMPANION_PORT, path: str = COMPANION_PATH, timeout: float = WS_TIMEOUT_S):
  """Connect and complete the RFC 6455 opening handshake; the caller must close the returned socket."""
  return websocket.create_connection(f"ws://{host}:{port}{path}", timeout=timeout, class_=_CompanionWebSocket)


def _pending(ws) -> bool:
  """A frame is waiting: bytes on the socket, or already read into websocket-client's buffer."""
  return bool(select.select([ws.sock], [], [], 0)[0]) or any(ws.frame_buffer.recv_buffer)


def parse_ch_can_frames(msg: dict) -> list[dict]:
  """Validate a phone-relayed `ch_can` WebSocket batch into `ch_can_bled`-compatible frame dicts."""
  raw_frames = msg.get("frames")
  if not isinstance(raw_frames, list) or len(raw_frames) > 64:
    return []
  parsed = []
  for item in raw_frames:
    if not isinstance(item, dict):
      continue
    address = item.get("id")
    data_hex = item.get("d")
    flags = item.get("f", 0)
    source_ms = item.get("ms")
    if (type(address) is not int or address not in CH_ADDRESSES or
        type(flags) is not int or flags != 0 or
        not isinstance(data_hex, str) or len(data_hex) > 16 or len(data_hex) % 2 != 0):
      continue
    if source_ms is not None and (type(source_ms) is not int or not 0 <= source_ms <= 0xFFFFFFFF):
      continue
    try:
      data = bytes.fromhex(data_hex)
    except ValueError:
      continue
    parsed.append({"id": address, "dlc": len(data), "flags": flags, "data": data, "source_ms": source_ms})
  return parsed


# Phone nav_state blocks -> navStateSP field: kind. Unsigned kinds take the wire value as is (its invalid sentinel included);
# "m8" is metres as a float rounded into UInt8 (254 max, 255 invalid), "f" a float where null is NaN (the invalid sentinel).
NAV_STATE_FIELDS = {
  "status": ("status", 8), "maneuver_type": ("maneuverType", 8), "next_maneuver_type": ("nextManeuverType", 8),
  "roundabout_exit_index": ("roundaboutExitIndex", 8), "distance_to_maneuver_m": ("distanceToManeuverM", 32),
  "route_remaining_m": ("routeRemainingM", 32), "route_remaining_seconds": ("routeRemainingSeconds", 32),
  "age_ms": ("ageMs", 16), "nav_map_fed": ("navMapFed", bool), "navigation_fed": ("navigationFed", bool),
  "on_route": ("onRoute", bool), "off_route_distance_m": ("offRouteDistanceM", "m8"), "heading_deg": ("headingDeg", "f"),
}
ROAD_ATTRIBUTE_FIELDS = {
  "speed_limit_kph": ("speedLimitKph", 8), "speed_limit_source": ("speedLimitSource", 8),
  "speed_limit_ahead_kph": ("speedLimitAheadKph", 8), "speed_limit_ahead_distance_m": ("speedLimitAheadDistanceM", 16),
  "road_class": ("roadClass", 8), "ramp": ("ramp", bool), "tunnel": ("tunnel", bool), "bridge": ("bridge", bool),
  "roundabout": ("roundabout", bool), "toll": ("toll", bool), "oneway": ("oneway", bool), "lane_count": ("laneCount", 8),
  "match_distance_m": ("matchDistanceM", "f"), "match_trusted": ("matchTrusted", bool), "age_ms": ("ageMs", 16),
}
CURVE_AHEAD_FIELDS = {
  "horizon_distance_m": ("horizonDistanceM", 16), "age_ms": ("ageMs", 16), "along_route": ("alongRoute", bool),
  "road_lookahead": ("roadLookahead", bool), "smoothed": ("smoothed", bool), "spacing_m": ("spacingM", 8),
  "first_offset_m": ("firstOffsetM", "f"),
}
CURVE_MAX_SAMPLES = 120


def _nav_value(value, kind):
  """The wire value as its navStateSP field, or raise ValueError."""
  if kind is bool:
    if type(value) is bool:
      return value
  elif kind == "f":
    if value is None:
      return math.nan
    if type(value) in (int, float) and math.isfinite(value):
      return float(value)
  elif kind == "m8":
    if value is None:
      return 255
    if type(value) in (int, float) and math.isfinite(value) and value >= 0:
      return min(round(value), 254)
  elif type(value) is int and 0 <= value < 1 << kind:
    return value
  raise ValueError(value)


def _nav_block(block, fields):
  """A nav_state sub-block keyed by navStateSP field names; None when absent or any field is missing or malformed."""
  if not isinstance(block, dict):
    return None
  try:
    return {name: _nav_value(block.get(key), kind) for key, (name, kind) in fields.items()}
  except ValueError:
    return None


def parse_nav_state(msg: dict) -> dict | None:
  """Validate a phone `nav_state` message (ws://phone:7071/v1). None for a malformed envelope; a malformed sub-block is
  dropped (its has* flag clears), never guessed."""
  epoch, seq, revoked = msg.get("route_epoch"), msg.get("seq"), msg.get("revoked", False)
  flags = {name: msg.get(key) for key, name in (("phone_location_ok", "phoneLocationOk"), ("route_ok", "routeOk"),
                                                ("nav_ok", "navOk"), ("rerouting", "rerouting"))}
  if (type(epoch) is not int or type(seq) is not int or epoch < 0 or seq < 0 or type(revoked) is not bool or
      not revoked and not all(type(v) is bool for v in flags.values())):
    return None
  curve = _nav_block(msg.get("curve_ahead"), CURVE_AHEAD_FIELDS)
  if curve is not None:
    ks = msg["curve_ahead"].get("curvatures_per_m")
    try:
      if not isinstance(ks, list) or len(ks) > CURVE_MAX_SAMPLES:
        raise ValueError(ks)
      curve["curvaturesPerM"] = [_nav_value(k, "f") for k in ks]
    except ValueError:
      curve = None
  return {"route_epoch": epoch, "seq": seq, "revoked": revoked, **{k: bool(v) for k, v in flags.items()},
          "navState": _nav_block(msg.get("nav_state"), NAV_STATE_FIELDS),
          "roadAttributes": _nav_block(msg.get("road_attributes"), ROAD_ATTRIBUTE_FIELDS), "curveAhead": curve}


def _wait_for_rx_or_gps(ws, bridge: ChGpsBridge, last_seq: int, timeout: float, fast_rx: bool) -> int:
  """Wake immediately when the phone sends CH CAN frames on `ws.sock`, otherwise wake on GPS or timeout."""
  if fast_rx and timeout > 0:
    if any(ws.frame_buffer.recv_buffer):
      return bridge.snapshot().seq
    try:
      ready, _, _ = select.select([ws.sock], [], [], min(0.02, timeout))
      if ready:
        return bridge.snapshot().seq
      return bridge.snapshot().seq
    except (OSError, TypeError, ValueError):
      pass
  return bridge.wait_for_update(last_seq, timeout)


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


class MdnsPhone:
  def __init__(self):
    self.expires = 0.0
    self.host = None

  def __call__(self):
    if time.monotonic() >= self.expires:
      self.expires = time.monotonic() + 15
      self.host = None
      try:
        output = subprocess.run(["timeout", "3", "stdbuf", "-oL", "avahi-browse", "-rp", "_bigmodel._tcp"], capture_output=True, timeout=4).stdout
      except (OSError, subprocess.TimeoutExpired):
        return None
      for line in output.decode(errors="replace").splitlines():
        f = line.split(";")
        if len(f) >= 9 and f[0] == "=" and f[2] == "IPv4" and f[3].startswith(r"OPIF\032Chipmunk") and f[4] == "_bigmodel._tcp" and f[8] == str(BGM1_PORT):
          try:
            self.host = str(ipaddress.IPv4Address(f[7]))
          except ValueError:
            continue
          break
    return self.host


class XlinkCompanionGpsPusher:
  def __init__(self, bridge: ChGpsBridge, peer_fn, token_fn=lambda: None, device: str = "", port: int = COMPANION_PORT,
               *, params=None, branch: str = "", discover=None, on_ch_can=None):
    self.bridge = bridge
    self.peer_fn = peer_fn
    self.token_fn = token_fn
    self.port = port
    self.params = params
    self.identity = {"dongle_id": device, "branch": branch}
    self.discover = discover
    self.on_ch_can = on_ch_can
    self.vehicle = (False, "unknown", 0.0)
    self.status = None
    self._peer = None
    self.lane_observation = None
    self.nav_state = None  # (received_ns, parse_nav_state()) of the latest phone nav_state; lane messages never touch it
    self._nav_order = None  # (route_epoch, seq) of the latest accepted nav_state
    self.sent = 0
    self.dropped_stale = 0
    self.connects = 0
    self._stop = threading.Event()

  def stop(self) -> None:
    self._stop.set()

  def _status(self, value):
    if value != self.status:
      if self.params is not None:
        self.params.put("XlinkCompanionStatus", value, block=True)
      cloudlog.info("xlink companion gps: status=%s peer=%s sent=%d stale=%d", value, self._peer or "-", self.sent, self.dropped_stale)
    self.status = value

  def _code(self):
    return self.params.get("XlinkCompanionPairCode") if self.params is not None else None

  def on_nav_state(self, msg: dict, received_ns: int) -> None:
    """Keep the newest phone nav_state. A revocation clears it at once, whatever its seq; an older or repeated seq of
    the same route_epoch is ignored."""
    parsed = parse_nav_state(msg)
    if parsed is None:
      return
    order = (parsed["route_epoch"], parsed["seq"])
    newer = self._nav_order is None or order[0] != self._nav_order[0] or order[1] > self._nav_order[1]
    if parsed["revoked"]:
      self.nav_state = None
    elif newer:
      self.nav_state = (received_ns, parsed)
    if newer:
      self._nav_order = order

  def _session(self, ws, peer, stop, token, code):
    def send(message):
      ws.send(json.dumps(message, separators=(",", ":"), allow_nan=False))

    last_seq = self.bridge.snapshot().seq
    send({"type": "hello", "proto": 1, **self.identity, "token": "" if code else token, "pair_code": code or ""})
    opcode, ack = ws.recv_data_frame()
    ack = json.loads(ack.data) if opcode == websocket.ABNF.OPCODE_TEXT else None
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
    self._peer = peer
    self._status("Connected")
    next_status = 0.0
    lane_stream = None
    lane_reply_key = None
    last_tx_log = None
    last_tx_valid = None
    last_stale_log = None
    ch_can_seen = False
    try:
      while not stop.is_set():
        now = time.monotonic()
        if now >= next_status:
          if self._code():
            return
          moved = self.peer_fn()
          if moved and moved != peer:
            return
          onroad, gear, speed = self.vehicle
          lane_req = self.bridge.clock_ns()
          send({"type": "device_status", "lane_shadow_req": lane_req, **self.identity, "onroad": onroad, "gear": gear, "v_ego_mps": speed})
          next_status = now + 1
        seq = _wait_for_rx_or_gps(ws, self.bridge, last_seq, min(0.1, max(0, next_status - time.monotonic())), self.on_ch_can is not None)
        if seq != last_seq:
          last_seq = seq
          message = self.bridge.companion_gps_message(self.bridge.clock_ns())
          if message is not None:
            log_now = time.monotonic()
            if message["fix_age_ms"] is not None and message["fix_age_ms"] < COMPANION_MAX_AGE_MS:
              send(message)
              self.sent += 1
              interval = VALID_FLIP_LOG_INTERVAL_S if message["valid"] != last_tx_valid else DIAG_LOG_INTERVAL_S
              if last_tx_log is None or log_now - last_tx_log >= interval:
                cloudlog.info("xlink companion gps: %s", format_gps_diag("tx", message, peer, self.sent, self.dropped_stale))
                last_tx_log, last_tx_valid = log_now, message["valid"]
            else:
              self.dropped_stale += 1
              if last_stale_log is None or log_now - last_stale_log >= DIAG_LOG_INTERVAL_S:
                cloudlog.info("xlink companion gps: %s", format_gps_diag("drop_stale", message, peer, self.sent, self.dropped_stale))
                last_stale_log = log_now
        while _pending(ws):  # drain: websocket-client answers pings and close itself; leave on close
          opcode, frame = ws.recv_data_frame(control_frame=True)
          if opcode == websocket.ABNF.OPCODE_TEXT:
            try:
              msg = json.loads(frame.data)
            except (ValueError, UnicodeError):
              continue
            if not isinstance(msg, dict):
              continue
            msg_type = msg.get("type")
            if msg_type == "ch_can" and self.on_ch_can is not None:
              frames = parse_ch_can_frames(msg)
              if frames:
                ch_can_seen = True
                src = msg.get("src") if isinstance(msg.get("src"), str) and msg.get("src") else "xlink-ble"
                self.on_ch_can(frames, src)
            elif msg_type == "ch_can_reset" and self.on_ch_can is not None:
              src = msg.get("src") if isinstance(msg.get("src"), str) and msg.get("src") else "xlink-ble"
              self.on_ch_can(None, src)
            elif msg_type == "nav_state":
              self.on_nav_state(msg, self.bridge.clock_ns())
            elif msg_type == "lane_shadow" and type(msg.get("req")) is int and msg["req"] == lane_req:
              self.lane_observation = (lane_req, msg)
              available = "path" in msg
              if available != lane_stream:
                cloudlog.info("xlink lane shadow: paired reply, route lane evidence=%s", available)
                lane_stream = available
              front = msg.get("front")
              reply_key = (msg.get("path"), msg.get("group"), msg.get("count"), msg.get("raw"),
                           msg.get("link_lanes"), msg.get("rec_active"), len(front) if isinstance(front, list) else None)
              if reply_key != lane_reply_key:
                cloudlog.info(
                  "xlink lane shadow: rx path=%s group=%s count=%s raw=%s link_lanes=%s front_len=%s rec_active=%s rec_age_ms=%s lane_age_ms=%s",
                  reply_key[0], reply_key[1], reply_key[2], reply_key[3], reply_key[4], reply_key[6],
                  reply_key[5], msg.get("rec_age_ms"), msg.get("lane_age_ms"),
                )
                lane_reply_key = reply_key
          if opcode == websocket.ABNF.OPCODE_CLOSE:
            return
    finally:
      if ch_can_seen and self.on_ch_can is not None:
        self.on_ch_can(None, "disconnect")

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
          ws = ws_connect(peer, self.port)
          try:
            self.connects += 1
            self._session(ws, peer, stop, token, code)
          finally:
            self.lane_observation = self.nav_state = self._nav_order = None
            ws.shutdown()
        except (OSError, ValueError, WebSocketError):
          self._status("Connection failed")
        if self.status == "Connected":
          self._status("Disconnected")
          delay = BACKOFF_MIN_S
      stop.wait(delay)
      delay = min(delay * 2, BACKOFF_MAX_S)
