"""Offline bus 1 0x309/0x2F8 -> card adapter -> carStateSP over msgq -> phonelinkd.sample_loop -> ChGpsBridge ->
a mock xlink C3CompanionServer (ws://127.0.0.1:<port>/v1). No vehicle or radio I/O.

1 Hz 0x309 with 100 Hz carStateSP must yield exactly one fix per 0x309 everywhere, each pushed while < 500 ms old; an invalid
carStateSP is never a fix.

python -m openpilot.sunnypilot.system.tests.ch_gps_xlink_e2e
"""
import threading
import time

from openpilot.cereal import messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, XlinkCompanionGpsPusher
from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import LAT, Car, MockCompanionServer, motion_frame, position_frame
from openpilot.system import phonelinkd

MS = 1_000_000
FIXES = 3


def main():
  with OpenpilotPrefix():
    pm = messaging.PubMaster(["carStateSP"])  # msgq: a publisher created after the subscriber evicts it
    bridge = ChGpsBridge()
    companion = MockCompanionServer()
    pusher = XlinkCompanionGpsPusher(bridge, lambda: "127.0.0.1", lambda: "a" * 64, "c3", companion.port)
    threading.Thread(target=phonelinkd.sample_loop, args=(bridge, pusher), daemon=True).start()
    threading.Thread(target=pusher.run, daemon=True).start()
    assert companion.messages.get(timeout=5)["type"] == "hello"
    assert companion.messages.get(timeout=5)["type"] == "device_status"

    car = Car()
    time.sleep(0.3)  # subscriber connected
    car.can(time.monotonic_ns(), position_frame(lat=-LAT))
    for _ in range(20):
      msg = messaging.new_message("carStateSP", valid=False)  # card's canValid is False
      car.adapter.publish_state(msg.carStateSP, time.monotonic_ns())
      pm.send("carStateSP", msg)
      time.sleep(0.01)
    time.sleep(0.1)
    assert bridge.snapshot().seq == 0, "an invalid carStateSP was treated as a fix"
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

    pushed = []
    while not companion.messages.empty():
      message = companion.messages.get_nowait()
      if message["type"] == "gps":
        pushed.append(message)
    assert len(pushed) == FIXES
    for k, message in enumerate(pushed):
      lat = round(LAT + (k + 1) * 1e-5, 7)
      assert message["type"] == "gps" and message["seq"] == k + 1 and message["valid"] and message["motion_valid"] and message["lat"] == lat, message
      assert 0 <= message["fix_age_ms"] < 500, message
    pusher.stop()
    companion.close()
    print("CH_GPS_MSGQ_XLINK_WS_OK", f"fixes={FIXES}")


if __name__ == "__main__":
  main()
