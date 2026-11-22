import json
import socket
import threading
import urllib.error
import urllib.request
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.system import phonelinkd
from openpilot.system.phonelinkd import FRESH_S, WINDOW_S, SampleBuffer, is_bgm1_peer, telemetry

PROC_TCP_HEADER = "  sl  local_address rem_address   st tx_queue rx_queue tr tm->when retrnsmt   uid  timeout inode\n"


def proc_tcp(tmp_path, *rows):
  path = tmp_path / "tcp"
  path.write_text(PROC_TCP_HEADER + "".join(f"   {i}: 0100007F:9C40 {rem} {st} 00000000:00000000 00:00000000 00000000  0 0 1\n"
                                              for i, (rem, st) in enumerate(rows)))
  return str(path)


def test_is_bgm1_peer_parses_established_ipv4_remote(tmp_path):
  path = proc_tcp(tmp_path,
                  ("1401A8C0:1B9E", "01"),   # 192.168.1.20:7070 ESTABLISHED
                  ("1501A8C0:1B9E", "0A"),   # 192.168.1.21:7070 LISTEN
                  ("1601A8C0:1F90", "01"),   # 192.168.1.22:8080 ESTABLISHED
                  ("garbage", "01"))
  assert is_bgm1_peer("192.168.1.20", path)
  assert not is_bgm1_peer("192.168.1.21", path)
  assert not is_bgm1_peer("192.168.1.22", path)
  assert not is_bgm1_peer("10.0.0.1", path)


def test_is_bgm1_peer_without_procfs(tmp_path):
  assert not is_bgm1_peer("192.168.1.20", str(tmp_path / "missing"))
  (tmp_path / "short").write_text(PROC_TCP_HEADER + "   0: truncated\n")
  assert not is_bgm1_peer("192.168.1.20", str(tmp_path / "short"))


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
  monkeypatch.setattr(phonelinkd, "time", SimpleNamespace(monotonic=lambda: 100.2, clock_gettime=lambda _: 110.2, CLOCK_BOOTTIME=7))
  monkeypatch.setattr(phonelinkd, "is_bgm1_peer", lambda ip: ip == "127.0.0.1")
  srv = phonelinkd.make_server(buf, "127.0.0.1", 0)
  thread = threading.Thread(target=srv.serve_forever, daemon=True)
  thread.start()
  yield buf, f"http://127.0.0.1:{srv.server_address[1]}"
  srv.shutdown()
  srv.server_close()


def get(url):
  with urllib.request.urlopen(url, timeout=5) as r:
    assert r.headers["Content-Type"] == "application/json" and r.headers["Cache-Control"] == "no-store"
    return json.loads(r.read())


def test_http_endpoints(server):
  buf, base = server
  assert get(base + "/") == {"service": "phone-inference-link", "device": socket.gethostname()}
  assert get(base + "/telemetry")["sample_count"] == 0
  buf.add(100.1, "big", 100.1)
  buf.add(100.15, "small", 100.15)
  data = get(base + "/telemetry")
  assert data["peer_match"] and data["sample_count"] == 2 and data["adoption_pct"] == 50.
  with pytest.raises(urllib.error.HTTPError) as e:
    get(base + "/nope")
  assert e.value.code == 404
