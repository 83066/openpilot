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
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import make_adapter
from openpilot.sunnypilot.system import ch_gps_xlink
from openpilot.sunnypilot.system.ch_gps_xlink import (WS_GUID, ChGpsBridge, XlinkCompanionGpsPusher, companion_peer,
                                                      companion_token, find_bgm1_peers, ws_connect, ws_frame, ws_read_frame)

MS = 1_000_000
BASE = 50_000_000_000
LAT, LON = 32.529661, 120.603183
PROC_TCP_HEADER = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"


def position_frame(lat=LAT, lon=LON, acc_raw=9):
  lat_raw, lon_raw = round(lat * 1e6) & ((1 << 28) - 1), round(lon * 1e6) & ((1 << 29) - 1)
  return (0x309, (lat_raw | lon_raw << 28 | acc_raw << 57).to_bytes(8, "little"), 1)


def motion_frame(heading=358.28125, kph=2.109375, hdop_raw=6, flags=0):
  return (0x2F8, (hdop_raw | round(heading * 128) << 8 | round(kph * 256) << 24 | flags << 53).to_bytes(8, "little"), 1)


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
  assert bridge.http_payload(BASE, False, "c3")["fix_age_ms"] is None and bridge.companion_gps_message(BASE) is None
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


def test_payload_formats_and_validity():
  car, bridge = Car(), ChGpsBridge()
  car.can(BASE, position_frame(), motion_frame())
  bridge.ingest(car.gate(BASE + 5 * MS), BASE + 5 * MS)
  data = bridge.http_payload(BASE + 25 * MS, True, "c3")
  assert list(data) == ["schema", "device", "peer_match", "seq", "valid", "position_valid", "motion_valid", "lat", "lon", "alt",
                        "acc_m", "bearing_deg", "speed_mps", "speed_kph", "hdop", "fix_age_ms", "motion_age_ms", "sat_used", "source"]
  assert data == {"schema": "ch-gps-v1", "device": "c3", "peer_match": True, "seq": 1, "valid": True, "position_valid": True,
                  "motion_valid": True, "lat": LAT, "lon": LON, "alt": 0.0, "acc_m": 1.8, "bearing_deg": 358.28125,
                  "speed_mps": 0.586, "speed_kph": 2.11, "hdop": 0.6, "fix_age_ms": 25, "motion_age_ms": 25, "sat_used": 0,
                  "source": "tesla_ch_can"}
  message = bridge.companion_gps_message(BASE + 25 * MS)
  assert message == {"type": "gps", "seq": 1, "valid": True, "lat": LAT, "lon": LON, "alt": 0.0, "acc_m": 1.8,
                     "bearing_deg": 358.28125, "speed_mps": 0.586, "fix_age_ms": 25, "sat_used": 0, "source": "tesla_ch_can"}
  assert list(message) == ["type", "seq", "valid", "lat", "lon", "alt", "acc_m", "bearing_deg", "speed_mps", "fix_age_ms",
                           "sat_used", "source"]
  assert bridge.http_payload(BASE + 1_500 * MS, True, "c3")["valid"]
  assert not bridge.http_payload(BASE + 1_501 * MS, True, "c3")["valid"]  # HTTP: stale after 1.5 s
  assert bridge.companion_gps_message(BASE + 500 * MS)["valid"] and not bridge.companion_gps_message(BASE + 501 * MS)["valid"]

  for frame in (position_frame(acc_raw=127), position_frame(acc_raw=0), position_frame(lat=85.5),
                position_frame(lat=0.0, lon=0.0)):
    car, bridge = Car(), ChGpsBridge()
    car.can(BASE, frame)
    bridge.ingest(car.gate(BASE), BASE)
    assert not bridge.http_payload(BASE, True, "c3")["valid"], frame[1].hex()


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


def test_find_bgm1_peers_and_companion_peer_and_token(tmp_path, monkeypatch):
  path = tmp_path / "tcp"
  rows = (("1401A8C0:1B9E", "01"), ("1401A8C0:1B9E", "01"), ("1501A8C0:1B9E", "0A"), ("1601A8C0:1F90", "01"),
          ("1701A8C0:1B9E", "01"), ("garbage", "01"))
  path.write_text(PROC_TCP_HEADER + "".join(f"   {i}: 0100007F:9C40 {rem} {st} 00000000:00000000 00:00000000 00000000  0 0 1\n"
                                            for i, (rem, st) in enumerate(rows)))
  assert find_bgm1_peers(str(path)) == ["192.168.1.20", "192.168.1.23"]
  assert find_bgm1_peers(str(tmp_path / "missing")) == []

  class Params(dict):
    def get(self, key):
      if key not in self:
        raise KeyError(key)  # UnknownKeyName on builds without the key
      return self[key]

  assert companion_peer(Params(BigmodelServerHost=b"10.0.0.9"), str(path)) == "192.168.1.20"
  assert companion_peer(Params(BigmodelServerHost=b"10.0.0.9"), str(tmp_path / "missing")) == "10.0.0.9"
  assert companion_peer(Params(BigmodelServerHost="auto"), str(tmp_path / "missing")) is None
  assert companion_peer(Params(BigmodelServerHost=None), str(tmp_path / "missing")) is None
  monkeypatch.delenv("XLINK_COMPANION_TOKEN", raising=False)
  assert companion_token(Params()) is None and companion_token(Params(XlinkCompanionToken=b" t1 ")) == "t1"
  assert companion_token(Params(XlinkCompanionToken="")) is None
  monkeypatch.setenv("XLINK_COMPANION_TOKEN", "env")
  assert companion_token(Params(XlinkCompanionToken="param")) == "env"


class MockCompanionServer:
  """Minimal RFC 6455 server standing in for xlink's C3CompanionServer at ws://<phone>:7071/v1."""

  def __init__(self, bad_accept=False, ping=False):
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
        if self.ping:
          conn.sendall(bytes((0x89, 2)) + b"hi")  # unmasked server ping, right after the handshake
        try:
          while True:
            header = conn.recv(2, socket.MSG_PEEK)
            if len(header) < 2:
              break
            self.masked.append(bool(header[1] & 0x80))
            opcode, payload = ws_read_frame(conn)
            if opcode == 0xA:
              self.pongs.append(payload)
            else:
              self.messages.put(json.loads(payload))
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


@pytest.mark.parametrize("token", [None, "secret"])
def test_pusher_sends_each_new_fix_to_mock_companion(token):
  server, car, bridge = MockCompanionServer(ping=True), Car(), ChGpsBridge()
  pusher, stop, thread = run_pusher(server, bridge, token)
  try:
    if token:
      assert server.messages.get(timeout=2) == {"type": "hello", "proto": 1, "device": "c3", "token": "secret"}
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
  XlinkCompanionGpsPusher(ChGpsBridge(), lambda: "127.0.0.1", port=port).run(stop)
  assert stop.waits == [1.0, 2.0, 4.0, 8.0, 15.0, 15.0, 15.0]
  stop = Stop()
  XlinkCompanionGpsPusher(ChGpsBridge(), lambda: None).run(stop)  # no peer known
  assert stop.waits[-1] == 15.0


def test_pusher_reconnects_when_the_peer_moves():
  server, bridge = MockCompanionServer(), ChGpsBridge()
  peer = ["127.0.0.1"]
  stop = threading.Event()
  pusher = XlinkCompanionGpsPusher(bridge, lambda: peer[0], port=server.port)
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


def test_ws_frame_encoding_lengths():
  for n in (0, 125, 126, 65535, 65536):
    frame = ws_frame(b"a" * n, mask=b"\x01\x02\x03\x04")
    a, b = socket.socketpair()
    with a, b:
      threading.Thread(target=a.sendall, args=(frame,), daemon=True).start()
      assert ws_read_frame(b) == (1, b"a" * n)
    assert frame[1] & 0x80 and struct.unpack("!B", frame[:1])[0] == 0x81
