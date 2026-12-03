"""Bus 1 0x309 / 0x2F8 -> TeslaCardAdapter -> carStateSP -> ChGpsBridge -> ch-gps-v1 / xlink companion WebSocket."""
import base64
import hashlib
import json
import queue
import socket
import struct
import threading
import time

import pytest

from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import CH, make_adapter
from openpilot.sunnypilot.system import ch_gps_xlink
from openpilot.sunnypilot.system.ch_gps_xlink import (COMPANION_MAX_AGE_MS, MAX_WS_FRAME_BYTES, ChGpsBridge, XlinkCompanionGpsPusher,
                                                      companion_peer, companion_token, find_bgm1_peers, ws_connect)

MS = 1_000_000
BASE = 50_000_000_000
LAT, LON = 32.529661, 120.603183
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
PROC_TCP_HEADER = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"


def position_frame(lat=LAT, lon=LON, acc_raw=9):
  lat_raw, lon_raw = round(lat * 1e6) & ((1 << 28) - 1), round(lon * 1e6) & ((1 << 29) - 1)
  return (0x309, (lat_raw | lon_raw << 28 | acc_raw << 57).to_bytes(8, "little"), CH)


def motion_frame(heading=358.28125, kph=2.109375, hdop_raw=6, flags=0):
  return (0x2F8, (hdop_raw | round(heading * 128) << 8 | round(kph * 256) << 24 | flags << 53).to_bytes(8, "little"), CH)


class Car:
  """Real card adapter path: CH frames in, carStateSP.teslaLaneGate out (can clock == bridge clock here)."""

  def __init__(self):
    self.adapter = make_adapter()

  def can(self, now, *frames):
    self.adapter.observe_can([(now, list(frames))])

  def gate(self, now):
    state = messaging.new_message("carStateSP").carStateSP
    self.adapter.publish_state(state, now)
    return state.teslaLaneGate


def test_new_fix_only_on_new_0x309_and_true_age():
  car, bridge = Car(), ChGpsBridge()
  assert not bridge.ingest(car.gate(BASE), BASE)
  assert bridge.companion_gps_message(BASE) is None
  car.can(BASE, position_frame(), motion_frame())
  assert bridge.ingest(car.gate(BASE + 25 * MS), BASE + 25 * MS)
  fix = bridge.snapshot()
  assert (fix.seq, fix.fix_received_ns) == (1, BASE)  # arrival, not read time
  for k in range(1, 50):  # 100 Hz carStateSP with the same 0x309: no new fix
    now = BASE + 25 * MS + k * 10 * MS
    assert not bridge.ingest(car.gate(now), now)
  car.can(BASE + 600 * MS, motion_frame(kph=50.0))  # motion only: never bumps seq
  assert not bridge.ingest(car.gate(BASE + 610 * MS), BASE + 610 * MS)
  assert bridge.snapshot().speed_kph == 50.0 and bridge.snapshot().motion_received_ns == BASE + 600 * MS
  car.can(BASE + 1_000 * MS, position_frame())  # same content, new frame: the age went down
  assert bridge.ingest(car.gate(BASE + 1_004 * MS), BASE + 1_004 * MS)
  assert (bridge.snapshot().seq, bridge.snapshot().fix_received_ns) == (2, BASE + 1_004 * MS - 4 * MS)
  car.can(BASE + 2_000 * MS, position_frame(lat=LAT + 1e-5))
  assert bridge.ingest(car.gate(BASE + 2_000 * MS), BASE + 2_000 * MS) and bridge.snapshot().seq == 3


def test_delayed_consumption_counts_transit_time():
  # card published the 0x309 at once (age 0), but carStateSP sat 800 ms in a queue before phonelinkd read it.
  car, bridge = Car(), ChGpsBridge()
  car.can(BASE, position_frame(), motion_frame())
  gate = car.gate(BASE)
  assert gate.gpsPositionAgeMs == 0 and gate.gpsPositionMonoTime == BASE
  assert bridge.ingest(gate, BASE + 800 * MS)
  assert bridge.snapshot().fix_received_ns == BASE  # the CAN arrival, not the read time
  assert bridge.companion_gps_message(BASE + 800 * MS)["fix_age_ms"] >= 800
  message = bridge.companion_gps_message(BASE + 800 * MS)
  assert message["fix_age_ms"] >= 800 and not message["valid"] and message["fix_age_ms"] >= COMPANION_MAX_AGE_MS


def test_stationary_identical_fixes_each_advance_seq():
  car, bridge = Car(), ChGpsBridge()
  for k in range(3):  # parked: three 0x309 frames with identical coordinates, each read right away (age 0)
    now = BASE + k * 100 * MS
    car.can(now, position_frame())
    gate = car.gate(now)
    assert gate.gpsPositionSeq == k + 1 and gate.gpsPositionAgeMs == 0
    assert bridge.ingest(gate, now), k
    assert not bridge.ingest(car.gate(now + 10 * MS), now + 10 * MS)  # 100 Hz carStateSP between frames: no new fix
  assert bridge.snapshot().seq == 3 and bridge.snapshot().fix_received_ns == BASE + 200 * MS


def test_stale_or_invalid_motion_reports_no_heading_or_speed():
  for name, frames in (("0x2F8 stale", [(BASE, (position_frame(), motion_frame())), (BASE + 1_600 * MS, (position_frame(),))]),
                       ("0x2F8 invalid", [(BASE + 1_600 * MS, (position_frame(), motion_frame(flags=1)))]),
                       ("0x2F8 never seen", [(BASE + 1_600 * MS, (position_frame(),))])):
    car, bridge = Car(), ChGpsBridge()
    for t, batch in frames:
      car.can(t, *batch)
    bridge.ingest(car.gate(BASE + 1_600 * MS), BASE + 1_600 * MS)
    message = bridge.companion_gps_message(BASE + 1_610 * MS)
    assert not message["motion_valid"] and (message["bearing_deg"], message["speed_mps"], message["hdop"]) == (None, None, None), name
  # Fresh motion that ages out after it was read also stops being reported.
  car, bridge = Car(), ChGpsBridge()
  car.can(BASE, position_frame(), motion_frame())
  bridge.ingest(car.gate(BASE), BASE)
  assert bridge.companion_gps_message(BASE + 1_500 * MS)["bearing_deg"] == 358.28125
  assert bridge.companion_gps_message(BASE + 1_500 * MS)["hdop"] == 0.6
  assert bridge.companion_gps_message(BASE + 1_501 * MS)["speed_mps"] is None
  assert bridge.companion_gps_message(BASE + 1_501 * MS)["hdop"] is None
  # Raw 0 or 255 (SNA = 25.5) HDOP is never emitted as a valid HDOP.
  for bad_hdop in (0, 255):
    car, bridge = Car(), ChGpsBridge()
    car.can(BASE, position_frame(), motion_frame(hdop_raw=bad_hdop))
    bridge.ingest(car.gate(BASE), BASE)
    assert bridge.companion_gps_message(BASE)["hdop"] is None, bad_hdop


def test_payload_formats_and_validity():
  car, bridge = Car(), ChGpsBridge()
  car.can(BASE, position_frame(), motion_frame())
  bridge.ingest(car.gate(BASE + 5 * MS), BASE + 5 * MS)
  message = bridge.companion_gps_message(BASE + 25 * MS)
  assert message == {"type": "gps", "seq": 1, "valid": True, "lat": LAT, "lon": LON, "alt": 0.0, "acc_m": 1.8,
                     "bearing_deg": 358.28125, "speed_mps": 0.586, "hdop": 0.6, "fix_age_ms": 25, "motion_valid": True,
                     "sat_used": 0, "source": "tesla_ch_can"}
  assert list(message) == ["type", "seq", "valid", "lat", "lon", "alt", "acc_m", "bearing_deg", "speed_mps", "hdop",
                           "fix_age_ms", "motion_valid", "sat_used", "source"]
  assert bridge.companion_gps_message(BASE + 500 * MS)["valid"] and not bridge.companion_gps_message(BASE + 501 * MS)["valid"]

  for frame in (position_frame(acc_raw=127), position_frame(acc_raw=0), position_frame(lat=85.5),
                position_frame(lat=0.0, lon=0.0)):
    car, bridge = Car(), ChGpsBridge()
    car.can(BASE, frame)
    bridge.ingest(car.gate(BASE), BASE)
    assert not bridge.companion_gps_message(BASE)["valid"], frame[1].hex()


def test_wait_for_update_wakes_within_20ms_and_times_out():
  car, bridge = Car(), ChGpsBridge()
  woke = []

  def waiter():
    seq = bridge.wait_for_update(0, 2.0)
    woke.append((seq, time.monotonic()))

  thread = threading.Thread(target=waiter)
  thread.start()
  time.sleep(0.1)
  car.can(BASE, position_frame())
  start = time.monotonic()
  bridge.ingest(car.gate(BASE), BASE)
  thread.join(2)
  assert woke and woke[0][0] == 1 and woke[0][1] - start < 0.02, woke
  start = time.monotonic()
  assert bridge.wait_for_update(1, 0.05) == 1 and 0.04 < time.monotonic() - start < 0.5


def fake_proc(tmp_path, rows):
  """Create a fake procfs tree with the trusted bigmodeld binary (inode 1001) and a renamed imposter (inode 2002)."""
  trusted = tmp_path / "trusted" / "bigmodeld"
  imposter = tmp_path / "evil" / "bigmodeld"
  for binary in (trusted, imposter):
    binary.parent.mkdir(parents=True, exist_ok=True)
    binary.write_text("")
  proc = tmp_path / "proc"
  for pid, exe, inode in (("101", trusted, "1001"), ("202", imposter, "2002")):
    fd_dir = proc / pid / "fd"
    fd_dir.mkdir(parents=True)
    (proc / pid / "comm").write_text("bigmodeld\n")  # same name on purpose: exe path must distinguish them
    (proc / pid / "exe").symlink_to(exe)
    (fd_dir / "3").symlink_to(f"socket:[{inode}]")
  tcp = tmp_path / "tcp"
  tcp.write_text(PROC_TCP_HEADER + "".join(
    f"   {i}: 0100007F:9C40 {rem} {st} 00000000:00000000 00:00000000 00000000  0 0 {inode}\n"
    for i, (rem, st, inode) in enumerate(rows)))
  return str(tcp), str(proc), str(trusted)


def test_find_bgm1_peers_and_companion_peer_and_token(tmp_path, monkeypatch):
  rows = (("1401A8C0:1B9E", "01", "1001"), ("1401A8C0:1B9E", "01", "1001"), ("1501A8C0:1B9E", "0A", "1001"),
          ("1601A8C0:1F90", "01", "1001"), ("1701A8C0:1B9E", "01", "1001"),
          ("1801A8C0:1B9E", "01", "2002"),  # imposter named bigmodeld on *:7070 must NOT be trusted
          ("garbage", "01", "1001"))
  path, proc, exe = fake_proc(tmp_path, rows)
  assert find_bgm1_peers(path, proc, exe) == ["192.168.1.20", "192.168.1.23"]
  assert find_bgm1_peers(str(tmp_path / "missing"), proc, exe) == []
  assert find_bgm1_peers(path, str(tmp_path / "no_proc"), exe) == []

  class Params(dict):
    def get(self, key):
      if key not in self:
        raise KeyError(key)  # UnknownKeyName on builds without the key
      return self[key]

  assert companion_peer(Params(BigmodelServerHost=b"10.0.0.9"), path, proc, exe) == "192.168.1.20"
  assert companion_peer(Params(BigmodelServerHost=b"10.0.0.9"), str(tmp_path / "missing"), proc, exe) == "10.0.0.9"
  assert companion_peer(Params(BigmodelServerHost="auto"), str(tmp_path / "missing"), proc, exe) is None
  assert companion_peer(Params(BigmodelServerHost=None), str(tmp_path / "missing"), proc, exe) is None
  monkeypatch.delenv("XLINK_COMPANION_TOKEN", raising=False)
  assert companion_token(Params()) is None and companion_token(Params(XlinkCompanionToken=b" t1 ")) == "t1"
  assert companion_token(Params(XlinkCompanionToken="")) is None
  monkeypatch.setenv("XLINK_COMPANION_TOKEN", "env")
  assert companion_token(Params(XlinkCompanionToken="param")) == "env"


def read_client_frame(conn) -> tuple[int, bytes]:
  """(opcode, payload) of one masked client frame, as a server reads it (RFC 6455 5.2)."""
  def exact(n):
    data = b""
    while len(data) < n:
      chunk = conn.recv(n - len(data))
      if not chunk:
        raise OSError("connection closed")
      data += chunk
    return data

  b0, b1 = exact(2)
  n = b1 & 0x7F
  n = struct.unpack("!H", exact(2))[0] if n == 126 else struct.unpack("!Q", exact(8))[0] if n == 127 else n
  mask = exact(4) if b1 & 0x80 else bytes(4)
  return b0 & 0x0F, bytes(b ^ mask[i & 3] for i, b in enumerate(exact(n)))


def server_frame(payload: bytes, opcode: int = 0x1) -> bytes:
  """One unmasked FIN server frame (supports payloads up to 65535 bytes)."""
  n = len(payload)
  if n < 126:
    return bytes((0x80 | opcode, n)) + payload
  return bytes((0x80 | opcode, 126)) + struct.pack("!H", n) + payload


class MockCompanionServer:
  """Minimal RFC 6455 server standing in for xlink's C3CompanionServer at ws://<phone>:7071/v1."""

  def __init__(self, bad_accept=False, ping=False, ack=None, push_after_hello=()):
    self.ack = ack or {"type": "hello_ack", "ok": True}
    self.push_after_hello = list(push_after_hello)
    self.sock = socket.create_server(("127.0.0.1", 0))
    self.port = self.sock.getsockname()[1]
    self.messages: queue.Queue = queue.Queue()
    self.paths, self.masked, self.pongs = [], [], []
    self.bad_accept, self.ping = bad_accept, ping
    self.thread = threading.Thread(target=self.serve, daemon=True)
    self.thread.start()

  def serve(self):
    while True:
      try:
        conn, _ = self.sock.accept()
      except OSError:
        return
      with conn:
        request = b""
        while b"\r\n\r\n" not in request:
          request += conn.recv(1024)
        lines = request.decode().split("\r\n")
        self.paths.append(lines[0].split()[1])
        key = next(line.split(":", 1)[1].strip() for line in lines if line.lower().startswith("sec-websocket-key"))
        accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
        response = ("HTTP/1.1 101 Switching Protocols", "Upgrade: websocket", "Connection: Upgrade",
                    f"Sec-WebSocket-Accept: {'x' if self.bad_accept else accept}", "", "")
        conn.sendall("\r\n".join(response).encode())
        try:
          while True:
            header = conn.recv(2, socket.MSG_PEEK)
            if len(header) < 2:
              break
            self.masked.append(bool(header[1] & 0x80))
            opcode, payload = read_client_frame(conn)
            if opcode == 0xA:
              self.pongs.append(payload)
            else:
              msg = json.loads(payload)
              if msg["type"] == "hello":
                conn.sendall(server_frame(json.dumps(self.ack, separators=(",", ":")).encode()))
                if self.ping:
                  conn.sendall(server_frame(b"hi", 0x9))
                for extra in self.push_after_hello:
                  conn.sendall(server_frame(json.dumps(extra, separators=(",", ":")).encode()))
              self.messages.put(msg)
        except OSError:
          pass

  def close(self):
    self.sock.close()


def run_pusher(server, bridge, token=None):
  stop = threading.Event()
  pusher = XlinkCompanionGpsPusher(bridge, lambda: "127.0.0.1", lambda: token, "c3", server.port)
  thread = threading.Thread(target=pusher.run, args=(stop,), daemon=True)
  thread.start()
  deadline = time.monotonic() + 3
  while not pusher.connects and time.monotonic() < deadline:
    time.sleep(0.01)
  assert pusher.connects == 1
  return pusher, stop, thread


def test_pusher_sends_each_new_fix_to_mock_companion():
  token = "a" * 64
  server, car, bridge = MockCompanionServer(ping=True), Car(), ChGpsBridge(time.monotonic_ns)
  pusher, stop, thread = run_pusher(server, bridge, token)
  try:
    assert server.messages.get(timeout=2) == {"type": "hello", "proto": 1, "dongle_id": "c3", "branch": "", "token": token, "pair_code": ""}
    assert server.messages.get(timeout=2)["type"] == "device_status"
    assert server.messages.get(timeout=2)["type"] == "device_status"
    for k in range(3):
      now = time.monotonic_ns()
      car.can(now, position_frame(lat=LAT + k * 1e-5), motion_frame())
      bridge.ingest(car.gate(now + 3 * MS), now + 3 * MS)
      message = server.messages.get(timeout=1)
      assert message["type"] == "gps" and message["seq"] == k + 1 and message["valid"], message
      assert 0 <= message["fix_age_ms"] < 500 and message["lat"] == round(LAT + k * 1e-5, 7)
    car = Car()  # a fix already older than the phone's 500 ms window is not pushed
    car.can(time.monotonic_ns() - 600 * MS, position_frame(lat=LAT + 1e-3))
    bridge.ingest(car.gate(time.monotonic_ns()), time.monotonic_ns())
    with pytest.raises(queue.Empty):
      server.messages.get(timeout=0.3)
    assert all(server.masked) and server.paths == ["/v1"] and server.pongs == [b"hi"]
    assert pusher.sent == 3
  finally:
    stop.set()
    thread.join(3)
    server.close()
  assert not thread.is_alive()


def test_pusher_rejects_bad_handshake_and_backs_off(monkeypatch):
  server = MockCompanionServer(bad_accept=True)
  with pytest.raises(ch_gps_xlink.WebSocketError):
    ws_connect("127.0.0.1", server.port)
  server.close()

  free = socket.create_server(("127.0.0.1", 0))
  port = free.getsockname()[1]
  free.close()  # nothing listens: 7071 not exposed yet

  class Stop(threading.Event):
    def __init__(self):
      super().__init__()
      self.waits = []

    def wait(self, timeout=None):
      self.waits.append(timeout)
      if len(self.waits) >= 7:
        self.set()
      return self.is_set()

  stop = Stop()
  XlinkCompanionGpsPusher(ChGpsBridge(), lambda: "127.0.0.1", lambda: "a" * 64, port=port).run(stop)
  assert stop.waits == [1.0, 2.0, 4.0, 8.0, 15.0, 15.0, 15.0]
  stop = Stop()
  XlinkCompanionGpsPusher(ChGpsBridge(), lambda: None, lambda: "a" * 64).run(stop)  # no peer known
  assert stop.waits[-1] == 15.0


def test_pusher_reconnects_when_the_peer_moves():
  server, bridge = MockCompanionServer(), ChGpsBridge(time.monotonic_ns)
  peer = ["127.0.0.1"]
  stop = threading.Event()
  pusher = XlinkCompanionGpsPusher(bridge, lambda: peer[0], lambda: "a" * 64, port=server.port)
  thread = threading.Thread(target=pusher.run, args=(stop,), daemon=True)
  thread.start()
  try:
    deadline = time.monotonic() + 3
    while not pusher.connects and time.monotonic() < deadline:
      time.sleep(0.01)
    peer[0] = None  # bigmodeld dropped: keep the session
    time.sleep(1.2)
    assert pusher.connects == 1
    peer[0] = "localhost"  # a different phone address: leave and reconnect
    deadline = time.monotonic() + 4
    while pusher.connects < 2 and time.monotonic() < deadline:
      time.sleep(0.01)
    assert pusher.connects == 2
  finally:
    stop.set()
    thread.join(3)
    server.close()


class RawServer:
  """Replies to the WebSocket upgrade with fixed headers, then answers close / ping like a phone would."""

  def __init__(self, headers=None, after=b""):
    self.sock = socket.create_server(("127.0.0.1", 0))
    self.port, self.headers, self.after, self.received = self.sock.getsockname()[1], headers, after, []
    threading.Thread(target=self.serve, daemon=True).start()

  def serve(self):
    conn, _ = self.sock.accept()
    with conn:
      request = b""
      while b"\r\n\r\n" not in request:
        request += conn.recv(1024)
      key = next(line.split(":", 1)[1].strip() for line in request.decode().split("\r\n") if line.lower().startswith("sec-websocket-key"))
      accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode()).digest()).decode()
      headers = self.headers or ["HTTP/1.1 101 Switching Protocols", "Upgrade: websocket", "Connection: Upgrade",
                                 "Sec-WebSocket-Accept: {accept}"]
      conn.sendall(("\r\n".join(h.format(accept=accept) for h in headers) + "\r\n\r\n").encode() + self.after)
      try:
        while True:
          self.received.append(read_client_frame(conn))
      except OSError:
        pass

  def close(self):
    self.sock.close()


def test_ws_handshake_validation():
  ok = ["HTTP/1.1 101 Switching Protocols", "Upgrade: WebSocket", "Connection: keep-alive, Upgrade", "Sec-WebSocket-Accept: {accept}"]
  server = RawServer(ok)
  ws_connect("127.0.0.1", server.port).shutdown()
  server.close()
  for name, headers in (("status 200", ["HTTP/1.1 200 OK", *ok[1:]]),
                        ("no upgrade", [ok[0], ok[2], ok[3]]),
                        ("upgrade h2c", [ok[0], "Upgrade: h2c", ok[2], ok[3]]),
                        ("no connection upgrade", [ok[0], ok[1], "Connection: keep-alive", ok[3]]),
                        ("bad accept", [*ok[:3], "Sec-WebSocket-Accept: AAAA"])):
    server = RawServer(headers)
    with pytest.raises(ch_gps_xlink.WebSocketError):
      ws_connect("127.0.0.1", server.port)
    server.close()
    assert name
  stalled = socket.create_server(("127.0.0.1", 0))  # accepts, never answers: bounded by the total deadline
  start = time.monotonic()
  with pytest.raises(ch_gps_xlink.WebSocketError):
    ws_connect("127.0.0.1", stalled.getsockname()[1], timeout=0.3)
  assert time.monotonic() - start < 1.0
  stalled.close()


def test_pusher_answers_close_and_leaves_on_oversized_frame():
  for name, after, closes_with in (("close", bytes((0x88, 2)) + struct.pack("!H", 1000), (0x8, struct.pack("!H", 1000))),
                                   ("oversized", bytes((0x81, 127)) + struct.pack("!Q", MAX_WS_FRAME_BYTES + 1), None)):
    server = RawServer(after=server_frame(b'{"type":"hello_ack","ok":true}') + after)
    pusher = XlinkCompanionGpsPusher(ChGpsBridge(time.monotonic_ns), lambda: "127.0.0.1", lambda: "a" * 64, port=server.port)
    thread = threading.Thread(target=pusher.run, daemon=True)
    thread.start()
    deadline = time.monotonic() + 3
    while not pusher.connects and time.monotonic() < deadline:
      time.sleep(0.01)
    time.sleep(1.3)  # the session drains control frames at least once a second
    pusher.stop()
    thread.join(3)
    assert pusher.connects >= 1 and not thread.is_alive(), name
    if closes_with:
      assert closes_with in server.received, (name, server.received)
    server.close()

@pytest.mark.parametrize("ok", [False, True])
def test_pair_once_and_restart_with_saved_token(tmp_path, ok):
  from openpilot.common.params import Params

  params = Params(str(tmp_path))
  params.put("XlinkCompanionPairCode", "012345", block=True)
  token = "a" * 64
  server = MockCompanionServer(ack={"type": "hello_ack", "ok": ok, "token": token} if ok else
                                   {"type": "hello_ack", "ok": False, "error": "ERR_AUTH"})

  def start():
    client = XlinkCompanionGpsPusher(ChGpsBridge(), lambda: None, lambda: params.get("XlinkCompanionToken"),
                                     "c3", server.port, params=params, branch="dev-sp-npu", discover=lambda: "127.0.0.1")
    thread = threading.Thread(target=client.run, daemon=True)
    thread.start()
    return client, thread

  client, thread = start()
  try:
    hello = server.messages.get(timeout=3)
    assert hello["pair_code"] == "012345" and hello["token"] == ""
    if ok:
      status = server.messages.get(timeout=2)
      assert status.pop("lane_shadow_req") > 0
      assert status == {"type": "device_status", "onroad": False, "gear": "unknown",
                                                 "v_ego_mps": 0.0, "dongle_id": "c3", "branch": "dev-sp-npu"}
      assert params.get("XlinkCompanionToken") == token
      client.stop()
      thread.join(3)
      client, thread = start()
      hello = server.messages.get(timeout=3)
      assert hello["pair_code"] == "" and hello["token"] == token
    else:
      with pytest.raises(queue.Empty):
        server.messages.get(timeout=1.5)
      assert params.get("XlinkCompanionStatus") == "ERR_AUTH" and client.connects == 1
    assert not params.get("XlinkCompanionPairCode")
  finally:
    client.stop()
    thread.join(3)
    server.close()


def test_mdns_caches_resolved_phone(monkeypatch):
  from unittest.mock import Mock
  browse = Mock(return_value=Mock(stdout=br"=;wlan0;IPv4;OPIF\032Chipmunk;_bigmodel._tcp;local;x.local;192.168.1.9;7070;txt"))
  monkeypatch.setattr(ch_gps_xlink.subprocess, "run", browse)
  discover = ch_gps_xlink.MdnsPhone()
  assert discover() == discover() == "192.168.1.9"
  browse.assert_called_once()


def test_pusher_leaves_on_malformed_server_frames():
  for name, raw in (("2^63 length", bytes((0x81, 127)) + struct.pack("!Q", 1 << 63)),
                    ("RSV bit", bytes((0xC1, 0))),
                    ("unknown opcode", bytes((0x83, 0))),
                    ("fragmented ping", bytes((0x09, 0))),
                    ("long close", bytes((0x88, 126)) + struct.pack("!H", 200) + b"a" * 200),
                    ("masked server frame", bytes((0x81, 0x81)) + bytes(4) + b"x")):
    server = RawServer(after=server_frame(b'{"type":"hello_ack","ok":true}') + raw)
    pusher = XlinkCompanionGpsPusher(ChGpsBridge(time.monotonic_ns), lambda: "127.0.0.1", lambda: "a" * 64, port=server.port)
    thread = threading.Thread(target=pusher.run, daemon=True)
    thread.start()
    deadline = time.monotonic() + 3
    while pusher.status != "Connection failed" and time.monotonic() < deadline:
      time.sleep(0.01)
    pusher.stop()
    thread.join(3)
    assert pusher.status == "Connection failed", name
    server.close()


def test_gps_diag_format_and_rate_limited_logging(monkeypatch):
  # China coordinates round-trip between WGS-84 and GCJ-02 with the expected ~300-600 m datum shift.
  gcj_lat, gcj_lon = ch_gps_xlink.wgs84_to_gcj02(LAT, LON)
  assert abs(gcj_lon - LON) > 0.002 and abs(gcj_lat - LAT) < 0.01
  back_lat, back_lon = ch_gps_xlink.gcj02_to_wgs84(gcj_lat, gcj_lon)
  assert abs(back_lat - LAT) < 2e-5 and abs(back_lon - LON) < 2e-5

  msg = {"type": "gps", "seq": 7, "valid": True, "lat": LAT, "lon": LON, "acc_m": 1.8,
         "bearing_deg": None, "speed_mps": None, "fix_age_ms": 25, "motion_valid": False}
  line = ch_gps_xlink.format_gps_diag("tx", msg, "192.168.1.9", sent=7, dropped_stale=2)
  assert "tx peer=192.168.1.9 seq=7 valid=True" in line
  assert f"raw={LAT:.7f},{LON:.7f}" in line
  assert "if_wgs_gcj=" in line and "if_gcj_wgs=" in line and "sent=7 stale=2" in line
  # Non-finite coordinates never raise.
  bad = dict(msg, lat=float("nan"), lon=float("inf"))
  assert "raw=nan,inf" in ch_gps_xlink.format_gps_diag("tx", bad, "192.168.1.9", sent=1, dropped_stale=0)

  # Pusher logs status transitions, first pushed fix, rate-limits steady-state fixes, and counts stale drops.
  logs = []
  monkeypatch.setattr(ch_gps_xlink.cloudlog, "info", lambda fmt, *args: logs.append(fmt % args if args else str(fmt)))
  now = [BASE]
  bridge = ChGpsBridge(lambda: now[0])
  car = Car()
  server = MockCompanionServer()
  pusher = XlinkCompanionGpsPusher(bridge, lambda: "127.0.0.1", lambda: "a" * 64, port=server.port)
  thread = threading.Thread(target=pusher.run, daemon=True)
  thread.start()
  try:
    assert server.messages.get(timeout=3)["type"] == "hello"
    assert server.messages.get(timeout=2)["type"] == "device_status"
    # Two rapid fresh fixes -> both sent, only first logged (10 s rate limit).
    for k in range(2):
      now[0] = BASE + k * 100 * MS
      car.can(now[0], position_frame(lat=LAT + k * 1e-5), motion_frame())
      bridge.ingest(car.gate(now[0]), now[0])
      assert server.messages.get(timeout=2)["type"] == "gps"
    # One stale fix (>= 500 ms old) -> dropped, counted, and logged.
    car.can(now[0] + 100 * MS, position_frame(lat=LAT + 3e-5))
    gate = car.gate(now[0] + 100 * MS)
    now[0] += 700 * MS
    bridge.ingest(gate, now[0])
    deadline = time.monotonic() + 2
    while pusher.dropped_stale < 1 and time.monotonic() < deadline:
      time.sleep(0.01)
    assert pusher.sent == 2 and pusher.dropped_stale == 1
    # Rapid valid/invalid flapping (0 m accuracy is never valid) is sent every time but not logged every flip.
    for k in range(6):
      now[0] += 100 * MS
      car.can(now[0], position_frame(lat=LAT + (k + 4) * 1e-5, acc_raw=0 if k % 2 == 0 else 9), motion_frame())
      bridge.ingest(car.gate(now[0]), now[0])
      while (message := server.messages.get(timeout=2))["type"] != "gps":
        pass
      assert message["valid"] == (k % 2 == 1)
  finally:
    pusher.stop()
    thread.join(3)
    server.close()

  tx_logs = [entry for entry in logs if "xlink companion gps: tx " in entry]
  stale_logs = [entry for entry in logs if "xlink companion gps: drop_stale " in entry]
  status_logs = [entry for entry in logs if "xlink companion gps: status=" in entry]
  assert len(tx_logs) == 1 and "if_wgs_gcj=" in tx_logs[0] and "if_gcj_wgs=" in tx_logs[0], tx_logs
  assert len(stale_logs) == 1 and "stale=1" in stale_logs[0], stale_logs
  assert any("status=Connected" in entry for entry in status_logs), status_logs


def test_companion_ch_can_relay_and_disconnect_disarm():
  events: queue.Queue = queue.Queue()
  pushed = [
    {"type": "ch_can", "src": "T2CAN-CH", "frames": [
      {"id": 0x24A, "d": "0000000000000002", "f": 0, "ms": 100},
      {"id": 0x309, "d": "0102030405060708", "f": 0, "ms": 150},
    ]},
    {"type": "ch_can_reset", "src": "T2CAN-CH", "reason": "boot"},
  ]
  server = MockCompanionServer(push_after_hello=pushed)
  bridge = ChGpsBridge(lambda: BASE)
  pusher = XlinkCompanionGpsPusher(bridge, lambda: "127.0.0.1", lambda: "a" * 64, port=server.port,
                                   on_ch_can=lambda frames, src: events.put((frames, src)))
  thread = threading.Thread(target=pusher.run, daemon=True)
  thread.start()
  try:
    frames, src = events.get(timeout=3)
    assert src == "T2CAN-CH" and [f["id"] for f in frames] == [0x24A, 0x309]
    reset_frames, reset_src = events.get(timeout=3)
    assert reset_frames is None and reset_src == "T2CAN-CH"
  finally:
    pusher.stop()
    thread.join(3)
    server.close()
  # Stopping the session after ch_can traffic always emits a disconnect reset so card disarms 0x24A.
  disc_frames, disc_src = events.get(timeout=3)
  assert disc_frames is None and disc_src == "disconnect"
