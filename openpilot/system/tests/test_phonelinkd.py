import http.client
import json
import socket
import threading
import time
import urllib.error
import urllib.request
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.system import phonelinkd
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge
from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import LAT, LON, Car, motion_frame, position_frame
from openpilot.system.phonelinkd import FRESH_S, WINDOW_S, SampleBuffer, is_bgm1_peer, is_gps_authorized, telemetry

MS = 1_000_000
GPS_NOW_NS = 100_200 * MS

PROC_TCP_HEADER = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"


def proc_tcp(tmp_path, *rows):
  trusted = tmp_path / "trusted" / "bigmodeld"
  imposter = tmp_path / "evil" / "bigmodeld"
  for binary in (trusted, imposter):
    binary.parent.mkdir(parents=True, exist_ok=True)
    binary.write_text("")
  proc = tmp_path / "proc"
  for pid, exe, inode in (("101", trusted, "1001"), ("202", imposter, "2002")):
    fd_dir = proc / pid / "fd"
    fd_dir.mkdir(parents=True, exist_ok=True)
    (proc / pid / "comm").write_text("bigmodeld\n")
    exe_link = proc / pid / "exe"
    if not exe_link.exists() and not exe_link.is_symlink():
      exe_link.symlink_to(exe)
    link = fd_dir / "3"
    if not link.exists() and not link.is_symlink():
      link.symlink_to(f"socket:[{inode}]")
  path = tmp_path / "tcp"
  lines = []
  for i, row in enumerate(rows):
    rem, st = row[0], row[1]
    inode = row[2] if len(row) > 2 else "1001"
    lines.append(f"   {i}: 0100007F:9C40 {rem} {st} 00000000:00000000 00:00000000 00000000  0 0 {inode}\n")
  path.write_text(PROC_TCP_HEADER + "".join(lines))
  return str(path), str(proc), str(trusted)


def test_is_bgm1_peer_parses_established_ipv4_remote(tmp_path):
  path, proc, exe = proc_tcp(tmp_path,
                             ("1401A8C0:1B9E", "01", "1001"),   # 192.168.1.20:7070 ESTABLISHED (trusted bigmodeld)
                             ("1501A8C0:1B9E", "0A", "1001"),   # 192.168.1.21:7070 LISTEN
                             ("1601A8C0:1F90", "01", "1001"),   # 192.168.1.22:8080 ESTABLISHED
                             ("1801A8C0:1B9E", "01", "2002"),   # 192.168.1.24:7070 ESTABLISHED (renamed imposter)
                             ("garbage", "01", "1001"))
  assert is_bgm1_peer("192.168.1.20", path, proc, exe)
  assert not is_bgm1_peer("192.168.1.21", path, proc, exe)
  assert not is_bgm1_peer("192.168.1.22", path, proc, exe)
  assert not is_bgm1_peer("192.168.1.24", path, proc, exe)  # imposter named bigmodeld rejected
  assert not is_bgm1_peer("10.0.0.1", path, proc, exe)


def test_is_bgm1_peer_without_procfs(tmp_path):
  _, proc, exe = proc_tcp(tmp_path)
  assert not is_bgm1_peer("192.168.1.20", str(tmp_path / "missing"), proc, exe)
  (tmp_path / "short").write_text(PROC_TCP_HEADER + "   0: truncated\n")
  assert not is_bgm1_peer("192.168.1.20", str(tmp_path / "short"), proc, exe)


def test_telemetry_adoption_math():
  samples = ((100.0, "big"), (100.05, "small"), (100.1, "big"))
  data = telemetry(samples, 100.2, True, "c3")
  assert list(data) == ["schema", "device", "window_s", "sample_count", "adopted_count", "age_ms", "peer_match", "adoption_pct"]
  assert data["schema"] == "phone-adoption-v1" and data["device"] == "c3" and data["window_s"] == 10
  assert data["sample_count"] == 3 and data["adopted_count"] == 2 and data["peer_match"]
  assert data["age_ms"] == pytest.approx(100.)
  assert data["adoption_pct"] == pytest.approx(200 / 3)
  assert telemetry(samples, 100.2, False, "c3")["adoption_pct"] is None          # not this phone's link
  assert telemetry(samples, 100.1 + FRESH_S, True, "c3")["adoption_pct"] is None  # stale
  empty = telemetry((), 100.0, True, "c3")
  assert empty["sample_count"] == 0 and empty["age_ms"] is None and empty["adoption_pct"] is None


def test_sample_buffer_window_gap_and_staleness():
  buf = SampleBuffer()
  buf.add(100.0, "big", 100.01)
  buf.add(100.05, "big", 100.06)
  buf.add(90.0, "big", 100.06)                              # already stale when received
  assert [t for t, _ in buf.snapshot(100.1)] == [100.0, 100.05]
  assert buf.snapshot(100.0 + WINDOW_S) == ((100.05, "big"),)  # oldest leaves the window
  assert buf.snapshot(100.05 + WINDOW_S) == ()
  buf.add(200.0, "small", 200.0)
  buf.add(202.0, "big", 202.0)                              # > FRESH_S gap: start over
  assert buf.snapshot(202.0) == ((202.0, "big"),)


def test_sample_loop_uses_model_message_clock(monkeypatch):
  service = "modelDataV2SP"
  sm = Mock()
  sm.update.side_effect = [None, StopIteration]
  sm.updated = sm.valid = {service: True}
  sm.logMonoTime = {service: 100_100_000_000}
  sm.__getitem__ = Mock(return_value=SimpleNamespace(bigSource="big"))
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd, "time", SimpleNamespace(monotonic=lambda: 100.2, clock_gettime=lambda _: 110.2, CLOCK_BOOTTIME=7))
  buf = SampleBuffer()
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(buf)
  assert buf.snapshot(100.2) == ((100.1, "big"),)


def test_http_server_settings():
  with phonelinkd.make_server(SampleBuffer(), "127.0.0.1", 0) as srv:
    assert srv.daemon_threads and srv.allow_reuse_address
    assert srv.RequestHandlerClass.timeout == 5.0


@pytest.fixture
def server(monkeypatch):
  buf = SampleBuffer()
  monkeypatch.setattr(phonelinkd, "time", SimpleNamespace(monotonic=lambda: 100.2, monotonic_ns=lambda: GPS_NOW_NS,
                                                          clock_gettime=lambda _: 110.2, CLOCK_BOOTTIME=7))
  monkeypatch.setattr(phonelinkd, "is_bgm1_peer", lambda ip, *_: ip == "127.0.0.1")
  srv = phonelinkd.make_server(buf, "127.0.0.1", 0, ch_gps=ChGpsBridge(lambda: GPS_NOW_NS))
  srv.test_car = Car()
  thread = threading.Thread(target=srv.serve_forever, daemon=True)
  thread.start()
  yield buf, f"http://127.0.0.1:{srv.server_address[1]}", srv
  srv.shutdown()
  srv.server_close()


def get(url):
  with urllib.request.urlopen(url, timeout=5) as r:
    assert r.headers["Content-Type"] == "application/json" and r.headers["Cache-Control"] == "no-store"
    return json.loads(r.read())


def test_http_endpoints(server):
  buf, base, _ = server
  assert get(base + "/") == {"service": "phone-inference-link", "device": socket.gethostname()}
  assert get(base + "/telemetry")["sample_count"] == 0
  buf.add(100.1, "big", 100.1)
  buf.add(100.15, "small", 100.15)
  data = get(base + "/telemetry")
  assert data["peer_match"] and data["sample_count"] == 2 and data["adoption_pct"] == 50.
  with pytest.raises(urllib.error.HTTPError) as e:
    get(base + "/nope")
  assert e.value.code == 404


def test_http_gps(server):
  _, base, srv = server
  data = get(base + "/gps")
  assert data["schema"] == "ch-gps-v1" and data["seq"] == 0 and not data["valid"] and data["fix_age_ms"] is None
  car = srv.test_car
  car.can(GPS_NOW_NS - 30 * MS, position_frame(), motion_frame())
  srv.ch_gps.ingest(car.gate(GPS_NOW_NS - 20 * MS), GPS_NOW_NS - 20 * MS)
  data = get(base + "/gps")
  assert (data["seq"], data["valid"], data["peer_match"], data["device"], data["fix_age_ms"], data["lat"], data["lon"]) == \
         (1, True, True, socket.gethostname(), 30, LAT, LON)
  assert get(base + "/telemetry")["schema"] == "phone-adoption-v1"  # unchanged


@pytest.fixture
def live_server(monkeypatch):
  monkeypatch.setattr(phonelinkd, "is_bgm1_peer", lambda ip, *_: False)
  monkeypatch.setattr(phonelinkd, "SSE_KEEPALIVE_S", 0.3)
  srv = phonelinkd.make_server(SampleBuffer(), "127.0.0.1", 0, ch_gps=ChGpsBridge(time.monotonic_ns))
  thread = threading.Thread(target=srv.serve_forever, daemon=True)
  thread.start()
  yield srv
  srv.shutdown()
  srv.server_close()


def read_event(response):
  lines = []
  while True:
    line = response.fp.readline().decode()
    if not line:
      return None
    if line == "\n" and lines:
      return lines
    if line != "\n":
      lines.append(line.rstrip("\n"))


def test_gps_stream_pushes_each_fix_immediately_and_ends_on_shutdown(live_server):
  srv, car = live_server, Car()
  conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
  conn.request("GET", "/gps/stream")
  response = conn.getresponse()
  assert response.status == 200
  assert response.headers["Content-Type"] == "text/event-stream" and response.headers["Cache-Control"] == "no-cache"
  assert read_event(response) == [": keepalive"]  # no fix yet: only keepalive comments
  for k in range(2):
    now = time.monotonic_ns()
    car.can(now, position_frame(lat=LAT + k * 1e-5), motion_frame())
    start = time.monotonic()
    srv.ch_gps.ingest(car.gate(now + 2 * MS), now + 2 * MS)
    event = read_event(response)
    latency = time.monotonic() - start
    assert event[0] == "event: gps" and event[1].startswith("data: "), event
    data = json.loads(event[1][6:])
    assert data["schema"] == "ch-gps-v1" and data["seq"] == k + 1 and data["valid"] and data["fix_age_ms"] < 100
    assert latency < 0.1, latency
  threading.Thread(target=srv.shutdown, daemon=True).start()
  start = time.monotonic()
  while read_event(response) is not None:  # keepalives may still arrive before the stream closes
    pass
  assert time.monotonic() - start < 2.5
  conn.close()


def test_gps_stream_sends_current_fix_on_connect_and_survives_client_disconnect(live_server):
  srv, car = live_server, Car()
  now = time.monotonic_ns()
  car.can(now, position_frame())
  srv.ch_gps.ingest(car.gate(now), now)
  for _ in range(2):  # the first client disconnects; the server keeps serving
    conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
    conn.request("GET", "/gps/stream")
    event = read_event(conn.getresponse())
    assert event[0] == "event: gps" and json.loads(event[1][6:])["seq"] == 1
    conn.close()
  assert json.loads(urllib.request.urlopen(f"http://127.0.0.1:{srv.server_address[1]}/gps", timeout=5).read())["seq"] == 1


def test_sample_loop_ingests_only_valid_car_state_gps(monkeypatch):
  for valid in (False, True):
    car, bridge = Car(), ChGpsBridge(lambda: GPS_NOW_NS)
    car.can(GPS_NOW_NS - 40 * MS, position_frame())
    gate = car.gate(GPS_NOW_NS - 10 * MS)
    sm = Mock()
    sm.update.side_effect = [None, StopIteration]
    sm.updated = {"modelDataV2SP": False, "carStateSP": True}
    sm.valid = {"modelDataV2SP": False, "carStateSP": valid}
    sm.__getitem__ = Mock(return_value=SimpleNamespace(teslaLaneGate=gate))
    created = {}
    monkeypatch.setattr(phonelinkd.messaging, "SubMaster",
                        lambda *args, created=created, sm=sm, **kwargs: created.update(args=args, kwargs=kwargs) or sm)
    monkeypatch.setattr(phonelinkd, "time", SimpleNamespace(monotonic=lambda: 100.2))
    with pytest.raises(StopIteration):
      phonelinkd.sample_loop(SampleBuffer(), bridge)
    assert created["args"] == (["modelDataV2SP", "carStateSP", "deviceState", "carState"],)
    assert created["kwargs"] == {"ignore_alive": ["carStateSP", "deviceState", "carState"], "ignore_avg_freq": ["carStateSP", "deviceState", "carState"]}
    assert sm.update.call_args.args == (100,)
    if not valid:
      assert bridge.snapshot().seq == 0  # an invalid carStateSP is never a fix
    else:
      # The true 0x309 can arrival 40 ms ago: card's 30 ms plus the 10 ms in transit both count.
      assert (bridge.snapshot().seq, bridge.snapshot().fix_received_ns) == (1, GPS_NOW_NS - 40 * MS)


def test_is_gps_authorized(tmp_path):
  path, proc, exe = proc_tcp(tmp_path, ("1401A8C0:1B9E", "01", "1001"), ("1501A8C0:1B9E", "06", "1001"),
                             ("1801A8C0:1B9E", "01", "2002"))
  assert is_gps_authorized("192.168.1.20", path, proc_root=proc, bigmodeld_exe=exe)  # trusted bigmodeld BGM1 peer
  assert not is_gps_authorized("192.168.1.21", path, proc_root=proc, bigmodeld_exe=exe)  # TIME_WAIT: not an active peer
  assert not is_gps_authorized("192.168.1.24", path, proc_root=proc, bigmodeld_exe=exe)  # imposter named bigmodeld
  assert not is_gps_authorized("192.168.1.99", path, proc_root=proc, bigmodeld_exe=exe)
  assert is_gps_authorized("192.168.1.99", path, configured_host="192.168.1.99", proc_root=proc, bigmodeld_exe=exe)
  assert not is_gps_authorized("192.168.1.99", path, configured_host="192.168.1.98", proc_root=proc, bigmodeld_exe=exe)
  assert is_gps_authorized("127.0.0.1", path, proc_root=proc, bigmodeld_exe=exe)
  assert is_gps_authorized("::1", path, proc_root=proc, bigmodeld_exe=exe)
  assert not is_gps_authorized("not-an-ip", path, configured_host="not-an-ip", proc_root=proc, bigmodeld_exe=exe)


@pytest.mark.parametrize("path", ["/gps", "/gps/stream"])
def test_gps_unauthorized_peer_gets_403_without_coordinates(live_server, monkeypatch, path):
  srv, car = live_server, Car()
  now = time.monotonic_ns()
  car.can(now, position_frame())
  srv.ch_gps.ingest(car.gate(now), now)
  monkeypatch.setattr(phonelinkd, "is_gps_authorized", lambda *_: False)
  conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
  conn.request("GET", path)
  response = conn.getresponse()
  body = response.read()
  assert response.status == 403 and json.loads(body) == {"error": "unauthorized_peer"}
  assert b"lat" not in body and str(LAT).encode() not in body
  conn.close()
  assert get(f"http://127.0.0.1:{srv.server_address[1]}/")["service"] == "phone-inference-link"  # others stay open


def test_gps_stream_closes_when_peer_disconnects(live_server, monkeypatch):
  srv, car = live_server, Car()
  allowed = [True]
  checked = []
  monkeypatch.setattr(phonelinkd, "is_gps_authorized", lambda ip, path, host: checked.append(ip) or allowed[0])
  conn = http.client.HTTPConnection("127.0.0.1", srv.server_address[1], timeout=5)
  conn.request("GET", "/gps/stream")
  response = conn.getresponse()
  now = time.monotonic_ns()
  car.can(now, position_frame())
  srv.ch_gps.ingest(car.gate(now), now)
  assert read_event(response)[0] == "event: gps"
  allowed[0] = False  # bigmodeld's 7070 connection to the phone dropped
  start = time.monotonic()
  car.can(now + 100 * MS, position_frame(lat=LAT + 1e-5))
  srv.ch_gps.ingest(car.gate(now + 100 * MS), now + 100 * MS)
  assert read_event(response) is None  # closed before pushing the next fix
  assert time.monotonic() - start < 1.5 and len(checked) >= 2
  conn.close()


def test_main_stops_pusher_and_server_on_exit(monkeypatch):
  events = []

  class Server:
    stopping = SimpleNamespace(set=lambda: events.append("stopping"))
    def __enter__(self): return self
    def __exit__(self, *_): events.append("close")
    def serve_forever(self): pass
    def shutdown(self): events.append("shutdown")

  class Pusher:
    def __init__(self, *args, **kwargs): pass
    def run(self, stop): pass
    def stop(self): events.append("pusher.stop")

  publisher = Mock()
  monkeypatch.setattr(phonelinkd, "make_server", lambda *args, **kwargs: Server())
  monkeypatch.setattr(phonelinkd, "XlinkCompanionGpsPusher", Pusher)
  monkeypatch.setattr(phonelinkd, "Params", Mock)
  monkeypatch.setattr(phonelinkd.subprocess, "Popen", lambda *args, **kwargs: publisher)
  monkeypatch.setattr(phonelinkd.signal, "signal", lambda *args: None)
  monkeypatch.setattr(phonelinkd, "sample_loop", Mock(side_effect=SystemExit(0)))  # SIGTERM -> sys.exit(0)
  with pytest.raises(SystemExit):
    phonelinkd.main()
  assert events[:2] == ["pusher.stop", "shutdown"] and events[-1] == "close"
  publisher.terminate.assert_called_once()


@pytest.mark.parametrize("started,gear,speed,expected", [
  (True, "drive", 5.0, ("drive", 5.0)),
  (True, "sport", float("nan"), ("unknown", 0.0)),
  (False, "drive", 5.0, ("unknown", 0.0)),
])
def test_companion_vehicle_state(monkeypatch, started, gear, speed, expected):
  sm = Mock()
  sm.update.side_effect = [None, StopIteration]
  sm.updated = {"modelDataV2SP": False, "deviceState": True, "carState": True}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  states = {"deviceState": SimpleNamespace(started=started), "carState": SimpleNamespace(gearShifter=gear, vEgo=speed)}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  pusher = SimpleNamespace()
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(SampleBuffer(), pusher=pusher)
  assert pusher.vehicle == (started, *expected)
