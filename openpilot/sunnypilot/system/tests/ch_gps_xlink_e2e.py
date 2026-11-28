"""Offline bus 1 0x309/0x2F8 -> card adapter -> carStateSP over msgq -> phonelinkd.sample_loop -> ChGpsBridge ->
GET /gps, GET /gps/stream (SSE) and a mock xlink C3CompanionServer (ws://127.0.0.1:<port>/v1). No vehicle or radio I/O.

1 Hz 0x309 with 100 Hz carStateSP must yield exactly one fix per 0x309 everywhere, each pushed while < 500 ms old; an invalid
carStateSP is never a fix.

python -m openpilot.sunnypilot.system.tests.ch_gps_xlink_e2e
"""
import http.client
import json
import queue
import threading
import time
import urllib.request

from openpilot.cereal import messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, XlinkCompanionGpsPusher
from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import LAT, LON, Car, MockCompanionServer, motion_frame, position_frame
from openpilot.system import phonelinkd

MS = 1_000_000
FIXES = 3


def main():
  with OpenpilotPrefix():
    pm = messaging.PubMaster(["carStateSP"])  # msgq: a publisher created after the subscriber evicts it
    bridge, samples = ChGpsBridge(), phonelinkd.SampleBuffer()
    threading.Thread(target=phonelinkd.sample_loop, args=(samples, bridge), daemon=True).start()
    server = phonelinkd.make_server(samples, "127.0.0.1", 0, ch_gps=bridge)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    port = server.server_address[1]
    companion = MockCompanionServer()
    pusher = XlinkCompanionGpsPusher(bridge, lambda: "127.0.0.1", lambda: "tok", "c3", companion.port)
    threading.Thread(target=pusher.run, args=(server.stopping,), daemon=True).start()

    sse: queue.Queue = queue.Queue()

    def stream():
      conn = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
      conn.request("GET", "/gps/stream")
      response = conn.getresponse()
      assert response.headers["Content-Type"] == "text/event-stream"
      for line in response.fp:
        if line.startswith(b"data: "):
          sse.put((time.monotonic_ns(), json.loads(line[6:])))

    threading.Thread(target=stream, daemon=True).start()
    assert companion.messages.get(timeout=5) == {"type": "hello", "proto": 1, "device": "c3", "token": "tok"}

    car = Car()
    time.sleep(0.3)  # subscriber connected
    car.can(time.monotonic_ns(), position_frame(lat=-LAT))
    for _ in range(20):
      msg = messaging.new_message("carStateSP", valid=False)  # card's canValid is False
      car.adapter.publish_state(msg.carStateSP, time.monotonic_ns())
      pm.send("carStateSP", msg)
      time.sleep(0.01)
    time.sleep(0.1)
    assert bridge.snapshot().seq == 0 and sse.empty(), "an invalid carStateSP was treated as a fix"
    start = time.monotonic_ns()
    fix_ns = []
    while (now := time.monotonic_ns()) - start < (FIXES - 1) * 1_000_000_000 + 500 * MS:
      if len(fix_ns) < FIXES and now - start >= len(fix_ns) * 1_000_000_000:
        fix_ns.append(now)
        car.can(now, position_frame(lat=LAT + len(fix_ns) * 1e-5), motion_frame())
      msg = messaging.new_message("carStateSP", valid=True)
      car.adapter.publish_state(msg.carStateSP, now)
      pm.send("carStateSP", msg)
      time.sleep(0.01)

    pushed = [companion.messages.get(timeout=2) for _ in range(FIXES)]
    events = [sse.get(timeout=2) for _ in range(FIXES)]
    assert companion.messages.empty() and sse.empty(), "a fix per carStateSP instead of per 0x309"
    for k, (message, (received_ns, event)) in enumerate(zip(pushed, events, strict=True)):
      lat = round(LAT + (k + 1) * 1e-5, 7)
      assert message["type"] == "gps" and message["seq"] == k + 1 and message["valid"] and message["motion_valid"] and message["lat"] == lat, message
      assert 0 <= message["fix_age_ms"] < 500, message
      assert event["schema"] == "ch-gps-v1" and event["seq"] == k + 1 and event["lon"] == LON and event["valid"], event
      assert received_ns - fix_ns[k] < 150 * MS, f"SSE fix {k + 1} arrived {(received_ns - fix_ns[k]) / MS:.0f} ms late"
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/gps", timeout=5) as r:
      data = json.loads(r.read())
    assert data["seq"] == FIXES and data["valid"] and data["motion_valid"] and data["fix_age_ms"] < 1500, data
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/telemetry", timeout=5) as r:
      assert json.loads(r.read())["schema"] == "phone-adoption-v1"
    server.shutdown()
    server.server_close()
    companion.close()
    print("CH_GPS_MSGQ_PHONELINKD_HTTP_SSE_XLINK_WS_OK", f"fixes={FIXES}",
          "fix_age_ms=" + ",".join(str(m["fix_age_ms"]) for m in pushed),
          "sse_ms=" + ",".join(f"{(r - f) / MS:.0f}" for (r, _), f in zip(events, fix_ns, strict=True)))


if __name__ == "__main__":
  main()
