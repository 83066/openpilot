import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Level
from openpilot.system import phonelinkd
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge, parse_nav_state
from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import Car, position_frame

MS = 1_000_000
GPS_NOW_NS = 100_200 * MS


class MemParams:
  def __init__(self):
    self.puts = []

  def put(self, key, value):
    self.puts.append((key, value))


@pytest.fixture(autouse=True)
def mem(monkeypatch):
  fake = MemParams()
  monkeypatch.setattr(phonelinkd, "mem_params", lambda: fake)
  return fake


def advice(sent):
  return [m for m in sent if m.which() == "routeLaneAdvice"]

def test_sample_loop_ingests_only_valid_car_state_gps(monkeypatch):
  for valid in (False, True):
    car, bridge = Car(), ChGpsBridge(lambda: GPS_NOW_NS)
    car.can(GPS_NOW_NS - 40 * MS, position_frame())
    gate = car.gate(GPS_NOW_NS - 10 * MS)
    sm = Mock()
    sm.update.side_effect = [None, StopIteration]
    sm.updated = {"modelV2": False, "deviceState": False, "carState": False, "carStateSP": True}
    sm.valid = {"modelDataV2SP": False, "carStateSP": valid}
    sm.__getitem__ = Mock(return_value=SimpleNamespace(teslaLaneGate=gate))
    created = {}
    monkeypatch.setattr(phonelinkd.messaging, "SubMaster",
                        lambda *args, created=created, sm=sm, **kwargs: created.update(args=args, kwargs=kwargs) or sm)
    with pytest.raises(StopIteration):
      phonelinkd.sample_loop(bridge, SimpleNamespace())
    assert created["args"] == (["deviceState", "carState", "carStateSP", "modelV2"],)
    assert created["kwargs"] == {}
    assert sm.update.call_args.args == (50,)  # navStateSP keeps 20 Hz without modelV2
    if not valid:
      assert bridge.snapshot().seq == 0  # an invalid carStateSP is never a fix
    else:
      # The true 0x309 can arrival 40 ms ago: card's 30 ms plus the 10 ms in transit both count.
      assert (bridge.snapshot().seq, bridge.snapshot().fix_received_ns) == (1, GPS_NOW_NS - 40 * MS)


@pytest.mark.parametrize("started,gear,speed,expected", [
  (True, "drive", 5.0, ("drive", 5.0)),
  (True, "sport", float("nan"), ("unknown", 0.0)),
  (False, "drive", 5.0, ("unknown", 0.0)),
])
def test_companion_vehicle_state(monkeypatch, started, gear, speed, expected):
  sm = Mock()
  sm.update.side_effect = [None, StopIteration]
  sm.updated = {"modelV2": False, "carStateSP": False, "deviceState": True, "carState": True}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  states = {"deviceState": SimpleNamespace(started=started), "carState": SimpleNamespace(gearShifter=gear, vEgo=speed)}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  pusher = SimpleNamespace()
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(), pusher)
  assert pusher.vehicle == (started, *expected)


def test_lane_shadow_dropout_keeps_drive_calibration(monkeypatch, tmp_path):
  # Real reports may lack segment/link; a transient None onroad must keep the drive's tracker, offroad starts a new one.
  results = [{"path": 3, "group": -1, "crossed": 0, "crossing_ns": 0, "signal_qualified": True, "source": source, "move": -1}
             for source in ("edges", "tracked", "map")]
  steps = [(True, results[0]), (True, None), (True, results[1]), (True, dict(results[2], signal_qualified=False)), (False, None)]
  trackers, sent = [], []

  class Shadow:
    def __init__(self):
      trackers.append(self)

    def observe(self, *args):
      return steps[sm.step][1]

  sm = Mock()
  sm.step = -1

  def update(_):
    sm.step += 1
    if sm.step == len(steps):
      raise StopIteration
    states["deviceState"].started = steps[sm.step][0]

  sm.update.side_effect = update
  sm.updated = {"modelV2": True, "deviceState": True, "carState": False, "carStateSP": False}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  sm.all_checks.return_value = True
  states = {"deviceState": SimpleNamespace(started=True),
            "carState": SimpleNamespace(canValid=True, leftBlindspot=False, rightBlindspot=False, gearShifter="drive", vEgo=10.0),
            "carStateSP": SimpleNamespace(teslaLaneGate=SimpleNamespace(chEnabled=True, blindSpotClearLeft=True, blindSpotClearRight=True,
                                                                          nearSideTargetLeft=False, nearSideTargetRight=False,
                         sideLevelLeft=Level.CONFIRMED, sideLevelRight=Level.CONFIRMED)),
            "modelV2": None}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda _, msg: sent.append(msg)))
  monkeypatch.setattr(phonelinkd, "LaneShadow", Shadow)
  monkeypatch.setattr(phonelinkd.Paths, "shm_path", lambda: str(tmp_path))
  pusher = SimpleNamespace(lane_observation=(5, {"path": 3, "segment": None}))
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(), pusher)
  sent = advice(sent)
  advice_ = [m.routeLaneAdvice for m in sent]
  assert [m.valid for m in sent] == [True, False, True, True, False]
  assert (advice_[0].segment, advice_[0].link, advice_[0].direction) == (-1, -1, -1)  # qualified SP edges
  assert advice_[2].direction == -1 and advice_[3].direction == 0  # tracked qualifies; unqualified map never does
  assert len(trackers) == 2  # onroad dropout kept the tracker; offroad started a new drive


def test_lane_shadow_resets_on_offroad_without_model_frames(monkeypatch):
  # modeld stops offroad: the deviceState transition alone must start the next drive with a new tracker.
  started = [True, True, False, False, True]
  trackers = []
  sm = Mock()
  sm.step = -1

  def update(_):
    sm.step += 1
    if sm.step == len(started):
      raise StopIteration
    states["deviceState"].started = started[sm.step]

  sm.update.side_effect = update
  sm.updated = {"modelV2": False, "deviceState": True, "carState": False, "carStateSP": False}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  states = {"deviceState": SimpleNamespace(started=True), "carState": SimpleNamespace(gearShifter="drive", vEgo=0.0)}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda *_: None))
  monkeypatch.setattr(phonelinkd, "LaneShadow", lambda: trackers.append(object()) or trackers[-1])
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(), SimpleNamespace())
  assert len(trackers) == 2  # the drive's tracker, then one fresh tracker per offroad transition


def test_lane_shadow_steady_state_logs_once(monkeypatch, tmp_path):
  # Discrete diagnostics must not defeat deduplication: one swaglog line per state change, and a link-lanes-only
  # shadow keeps the file (the AMap strip) instead of unlinking it.
  link_only = {"path": 3, "group": -1, "count": 5, "crossed": 0, "crossing_ns": 0, "signal_qualified": False, "move": 0,
               "reason": "link lanes only", "link_lanes": 5, "link_match": False, "lanes_match": False, "rec_fresh": False}
  steps = [dict(link_only, uncertain_flags=[]) for _ in range(3)] + [dict(link_only, uncertain_flags=["blinker"]) for _ in range(2)]
  sent, logs = [], []

  class Shadow:
    def observe(self, *args):
      return steps[sm.step]

  sm = Mock()
  sm.step = -1

  def update(_):
    sm.step += 1
    if sm.step == len(steps):
      raise StopIteration

  sm.update.side_effect = update
  sm.updated = {"modelV2": True, "deviceState": False, "carState": False, "carStateSP": False}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  sm.all_checks.return_value = True
  states = {"deviceState": SimpleNamespace(started=True), "carState": SimpleNamespace(canValid=True, leftBlindspot=False, rightBlindspot=False),
            "carStateSP": SimpleNamespace(teslaLaneGate=SimpleNamespace(chEnabled=True, blindSpotClearLeft=True, blindSpotClearRight=True,
                                                                          nearSideTargetLeft=False, nearSideTargetRight=False,
                         sideLevelLeft=Level.CONFIRMED, sideLevelRight=Level.CONFIRMED)),
            "modelV2": None}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda _, msg: sent.append(msg)))
  monkeypatch.setattr(phonelinkd, "LaneShadow", Shadow)
  monkeypatch.setattr(phonelinkd.Paths, "shm_path", lambda: str(tmp_path))
  monkeypatch.setattr(phonelinkd.cloudlog, "info", lambda fmt, *args: logs.append(fmt % args if args else fmt))
  pusher = SimpleNamespace(lane_observation=(5, {"path": 3, "segment": 5, "link": 10}))
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(lambda: 10_000_000_000), pusher)
  shadow_logs = [line for line in logs if line.startswith("BYD lane shadow")]
  assert len(shadow_logs) == 2 and all("link_lanes" in line and "uncertain_flags" in line for line in shadow_logs), logs
  assert [line for line in logs if line.startswith("BYD lane raw")] == ["BYD lane raw {'path': 3, 'segment': 5, 'link': 10}"], logs
  assert [m.routeLaneAdvice.direction for m in advice(sent)] == [0] * len(steps)
  data = json.loads((tmp_path / "xlink_lane_shadow.json").read_text())
  assert data["reason"] == "link lanes only" and data["uncertain_flags"] == ["blinker"]


@pytest.mark.parametrize("loss", ["report_missing", "report_empty", "report_expired", "can_invalid", "ch_disabled", "offroad"])
def test_lane_shadow_holds_through_unchecked_model_frame(monkeypatch, tmp_path, loss):
  path = tmp_path / "xlink_lane_shadow.json"
  result = {"path": 3, "group": -1, "crossed": 0, "crossing_ns": 0, "move": 1, "signal_qualified": True}
  tracker = Mock()
  tracker.observe.return_value = result
  pusher = SimpleNamespace(lane_observation=(GPS_NOW_NS, {"path": 3}))
  gate = SimpleNamespace(chEnabled=True, blindSpotClearLeft=True, blindSpotClearRight=True,
                         nearSideTargetLeft=False, nearSideTargetRight=False,
                         sideLevelLeft=Level.CONFIRMED, sideLevelRight=Level.CONFIRMED)
  car = SimpleNamespace(canValid=True, leftBlindspot=False, rightBlindspot=False, gearShifter="drive", vEgo=10.0)
  device = SimpleNamespace(started=True)
  sm = Mock()
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  states = {"deviceState": device, "carState": car, "carStateSP": SimpleNamespace(teslaLaneGate=gate), "modelV2": None}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  sm.step = -1
  now = GPS_NOW_NS
  snapshots = []

  def update(_):
    nonlocal now
    sm.step += 1
    if sm.step:
      snapshots.append(json.loads(path.read_text()) if path.exists() else None)
    if sm.step == 4:
      raise StopIteration
    now = GPS_NOW_NS + sm.step * 50 * MS
    sm.updated = {"modelV2": sm.step < 3, "deviceState": loss == "offroad" and sm.step == 3,
                  "carState": False, "carStateSP": False}
    sm.all_checks.return_value = sm.step != 1
    if sm.step == 3:
      if loss == "report_missing":
        pusher.lane_observation = None
      elif loss == "report_empty":
        pusher.lane_observation = (now, {})
      elif loss == "report_expired":
        now = GPS_NOW_NS + 2_000 * MS
      else:
        state, attr = {"can_invalid": (car, "canValid"), "ch_disabled": (gate, "chEnabled"), "offroad": (device, "started")}[loss]
        setattr(state, attr, False)

  sm.update.side_effect = update
  sent = []
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda _, msg: sent.append(msg)))
  monkeypatch.setattr(phonelinkd, "LaneShadow", lambda: tracker)
  monkeypatch.setattr(phonelinkd.Paths, "shm_path", lambda: str(tmp_path))
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(lambda: now), pusher)
  assert [(m.valid, m.routeLaneAdvice.direction) for m in advice(sent)] == [(True, 1), (False, 0), (True, 1)]
  assert tracker.observe.call_count == 2
  assert snapshots == [dict(result, stamp_ns=GPS_NOW_NS)] * 3 + [None]


def test_lane_raw_logs_on_change_only_and_nav_reaches_the_shadow(monkeypatch, tmp_path):
  # The raw companion report is the shadow's replayable input: one line per change, never for a new request id or age.
  base = {"type": "lane_shadow", "path": 3, "group": -1, "front": [255, 2], "segment": 5, "link": 10}
  reports = [dict(base, req=1, rec_age_ms=10, lane_age_ms=5), dict(base, req=2, rec_age_ms=1010, lane_age_ms=1005),
             dict(base, req=3, rec_age_ms=2010, link=11), dict(base, req=4, rec_age_ms=10, link=11)]
  navs = [True, False, True, True]
  logs, seen = [], []
  clock = [GPS_NOW_NS]

  class Shadow:
    def observe(self, *args):
      seen.append(args[-1].routeOk if args[-1] is not None else None)
      return None

  sm = Mock()
  sm.step = -1
  pusher = SimpleNamespace()

  def update(_):
    sm.step += 1
    if sm.step == len(reports):
      raise StopIteration
    clock[0] += 50 * MS
    pusher.lane_observation = (clock[0], reports[sm.step])
    pusher.nav_state = (clock[0], parse_nav_state(NAV_STATE)) if navs[sm.step] else None

  sm.update.side_effect = update
  sm.updated = {"modelV2": True, "deviceState": False, "carState": False, "carStateSP": False}
  sm.valid = sm.alive = {"deviceState": True, "carState": True}
  sm.all_checks.return_value = True
  states = {"deviceState": SimpleNamespace(started=True), "carState": SimpleNamespace(canValid=True, leftBlindspot=False, rightBlindspot=False),
            "carStateSP": SimpleNamespace(teslaLaneGate=SimpleNamespace(chEnabled=True, blindSpotClearLeft=True, blindSpotClearRight=True,
                                                                          nearSideTargetLeft=False, nearSideTargetRight=False,
                         sideLevelLeft=Level.CONFIRMED, sideLevelRight=Level.CONFIRMED)),
            "modelV2": None}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda *_: None))
  monkeypatch.setattr(phonelinkd, "LaneShadow", Shadow)
  monkeypatch.setattr(phonelinkd.Paths, "shm_path", lambda: str(tmp_path))
  monkeypatch.setattr(phonelinkd.cloudlog, "info", lambda fmt, *args: logs.append(fmt % args if args else fmt))
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(lambda: clock[0]), pusher)
  raw = [line for line in logs if line.startswith("BYD lane raw")]
  assert raw == [f"BYD lane raw {reports[0]}", f"BYD lane raw {reports[2]}"], raw
  assert seen == [True, False, True, True]  # the shadow reads phonelinkd's own navStateSP of that tick


def test_ch_companion_relay_and_process_arbitration():
  from openpilot.sunnypilot.system.ch_gps_xlink import parse_ch_can_frames
  from openpilot.system.manager.process_config import ch_can_ble

  class FakeParams:
    def __init__(self, **values):
      self._values = values
    def get(self, key, return_default=False):
      return self._values.get(key, "" if return_default else None)
    def get_bool(self, key):
      return bool(self._values.get(key, False))

  cp = SimpleNamespace(brand="tesla")
  # Dual-BLE direct mode: when C3 has TeslaChBleDevice configured, ch_can_bled owns bleTurnIntent even if paired with xlink.
  dual_ble = FakeParams(TeslaChCan=True, TeslaChBleDevice="AA:BB:CC:DD:EE:FF", XlinkCompanionToken="a" * 64)
  assert ch_can_ble(True, dual_ble, cp)
  assert not phonelinkd.should_relay_ch_ble(dual_ble)
  # Companion relay fallback: when C3 has no local BLE peer, phonelinkd owns bleTurnIntent with zero msgq collision.
  relay_only = FakeParams(TeslaChCan=True, TeslaChBleDevice="", XlinkCompanionToken="a" * 64)
  assert not ch_can_ble(True, relay_only, cp)
  assert phonelinkd.should_relay_ch_ble(relay_only)

  # Batch parsing + ChCompanionRelay publishes valid bleTurnIntent frames and resets on disconnect/regression.
  batch = {
    "type": "ch_can",
    "src": "T2CAN-CH",
    "frames": [
      {"id": 0x24A, "d": "0000000000000002", "f": 0, "ms": 1000},
      {"id": 0x399, "d": "0102030405060708", "f": 0, "ms": 1100},
      {"id": 0x999, "d": "0102030405060708", "f": 0, "ms": 1200},  # ignored: not in CH_ADDRESSES
      {"id": 0x24A, "d": "zz", "f": 0, "ms": 1250},  # ignored: malformed hex
    ],
  }
  frames = parse_ch_can_frames(batch)
  assert len(frames) == 2 and frames[0]["id"] == 0x24A and frames[1]["id"] == 0x399

  published = []
  ticks = iter([GPS_NOW_NS, GPS_NOW_NS + 100 * MS, GPS_NOW_NS + 150 * MS])
  relay = phonelinkd.ChCompanionRelay(published.append, clock_ns=lambda: next(ticks))
  relay.handle(frames, "T2CAN-CH")
  assert len(published) == 2
  assert all(m.valid for m in published)
  assert published[0].bleTurnIntent.chAddress == 0x24A and bytes(published[0].bleTurnIntent.chData) == bytes.fromhex("0000000000000002")
  assert published[1].bleTurnIntent.chReceivedNanos - published[0].bleTurnIntent.chReceivedNanos == 100 * MS

  # Backwards source_ms publishes an invalid bleTurnIntent reset so card disarms 0x24A.
  relay.handle([{"id": 0x24A, "dlc": 8, "flags": 0, "data": bytes(8), "source_ms": 1050}], "T2CAN-CH")
  assert len(published) == 3 and not published[2].valid

  # Explicit reset (BLE disconnect / WebSocket drop) also publishes invalid bleTurnIntent.
  relay.handle(None, "disconnect")
  assert len(published) == 4 and not published[3].valid and published[3].bleTurnIntent.sourceAddress == "disconnect"


NAV_STATE = {
  "type": "nav_state", "route_epoch": 1, "seq": 42, "revoked": False, "timestamp_ms": 1733286668952,
  "phone_location_ok": True, "route_ok": True, "nav_ok": True, "rerouting": False,
  "nav_state": {"status": 2, "maneuver_type": 10, "next_maneuver_type": 15, "roundabout_exit_index": 0, "distance_to_maneuver_m": 48,
                "route_remaining_m": 2105, "route_remaining_seconds": 310, "age_ms": 313, "nav_map_fed": False,
                "navigation_fed": False, "on_route": True, "off_route_distance_m": 0.0, "heading_deg": 92.5},
  "road_attributes": {"speed_limit_kph": 60, "speed_limit_source": 1, "speed_limit_ahead_kph": 0, "speed_limit_ahead_distance_m": 65535,
                      "road_class": 4, "ramp": False, "tunnel": False, "bridge": False, "roundabout": False, "toll": False,
                      "oneway": False, "lane_count": 3, "match_distance_m": 1.2, "match_trusted": True, "age_ms": 313},
  "curve_ahead": {"horizon_distance_m": 300, "age_ms": 313, "along_route": True, "road_lookahead": False, "smoothed": True,
                  "spacing_m": 10, "first_offset_m": 0, "curvatures_per_m": []},
}


def nav_state(**changes):
  msg = json.loads(json.dumps(NAV_STATE))
  for key, value in changes.items():
    block, _, field = key.partition("__")
    if field:
      msg[block][field] = value
    else:
      msg[block] = value
  return msg


def test_parse_nav_state_schema():
  parsed = parse_nav_state(NAV_STATE)
  assert (parsed["route_epoch"], parsed["seq"], parsed["revoked"], parsed["routeOk"], parsed["rerouting"]) == (1, 42, False, True, False)
  assert parsed["navState"]["distanceToManeuverM"] == 48 and parsed["navState"]["offRouteDistanceM"] == 0
  assert parsed["roadAttributes"]["speedLimitAheadDistanceM"] == 65535 and parsed["curveAhead"]["curvaturesPerM"] == []
  assert parse_nav_state(nav_state(nav_state__heading_deg=None))["navState"]["headingDeg"] != 0  # null is NaN
  # A malformed block is dropped, never guessed; the rest stays.
  for change, block in (({"nav_state__distance_to_maneuver_m": -1}, "navState"), ({"nav_state__age_ms": 70000}, "navState"),
                        ({"road_attributes__ramp": 1}, "roadAttributes"), ({"curve_ahead__curvatures_per_m": [0.0] * 121}, "curveAhead"),
                        ({"curve_ahead__curvatures_per_m": ["x"]}, "curveAhead"), ({"nav_state": None}, "navState")):
    parsed = parse_nav_state(nav_state(**change))
    assert parsed[block] is None and parsed["routeOk"], change
  for change in ({"seq": -1}, {"route_epoch": "1"}, {"route_ok": 1}, {"revoked": "no"}):
    assert parse_nav_state(nav_state(**change)) is None, change
  assert parse_nav_state({"route_epoch": 1, "seq": 43, "revoked": True})["revoked"]  # a bare revoke is enough


def test_pusher_nav_state_order_and_revoke():
  pusher = phonelinkd.XlinkCompanionGpsPusher(ChGpsBridge(), lambda: None)
  pusher.on_nav_state(nav_state(seq=5), 100)
  assert pusher.nav_state[0] == 100
  pusher.on_nav_state(nav_state(seq=5), 200)  # a repeat
  pusher.on_nav_state(nav_state(seq=4), 300)  # out of order in the same route epoch
  assert pusher.nav_state[0] == 100
  pusher.on_nav_state(nav_state(seq=6, nav_state__maneuver_type="x"), 400)  # a malformed block still updates the rest
  assert pusher.nav_state[0] == 400 and pusher.nav_state[1]["navState"] is None
  pusher.on_nav_state({"route_epoch": 1, "seq": 3, "revoked": True}, 500)  # a revocation wins whatever its seq
  assert pusher.nav_state is None
  pusher.on_nav_state(nav_state(seq=6), 600)
  assert pusher.nav_state is None  # still older than the newest seq seen
  pusher.on_nav_state(nav_state(route_epoch=2, seq=1), 700)  # a new route epoch restarts seq
  assert pusher.nav_state[0] == 700


def test_pusher_takes_nav_state_from_the_socket_and_clears_on_disconnect():
  import time
  from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import MockCompanionServer
  server = MockCompanionServer(push_after_hello=[NAV_STATE, {"type": "lane_shadow", "req": 1, "path": 3}])
  pusher = phonelinkd.XlinkCompanionGpsPusher(ChGpsBridge(lambda: GPS_NOW_NS), lambda: "127.0.0.1", lambda: "a" * 64, port=server.port)
  import threading
  thread = threading.Thread(target=pusher.run, daemon=True)
  thread.start()
  try:
    deadline = time.monotonic() + 3
    while pusher.nav_state is None and time.monotonic() < deadline:
      time.sleep(0.01)
    assert pusher.nav_state[0] == GPS_NOW_NS and pusher.nav_state[1]["navState"]["maneuverType"] == 10
  finally:
    pusher.stop()
    thread.join(3)
    server.close()
  assert pusher.nav_state is None  # the session ended: no nav without the phone


def test_nav_state_link_publishes_ages_and_clears(monkeypatch, mem):
  sent, warnings = [], []
  monkeypatch.setattr(phonelinkd.cloudlog, "warning", lambda fmt, *args: warnings.append(fmt % args))
  link = phonelinkd.NavStateLink(SimpleNamespace(send=lambda service, msg: sent.append((service, msg))), mem)
  recv = GPS_NOW_NS
  stored = (recv, parse_nav_state(nav_state(curve_ahead__curvatures_per_m=[0.0, 0.02, 0.02, 0.0])))
  lane = (recv, {"path": 3})
  link.tick(stored, lane, recv + 10 * MS)
  link.tick(stored, lane, recv + 30 * MS)  # not yet due: 20 Hz
  link.tick(stored, lane, recv + 60 * MS)
  assert [service for service, _ in sent] == ["navStateSP", "navStateSP"]
  first, second = (msg.navStateSP for _, msg in sent)
  assert sent[0][1].valid and first.routeOk and first.hasNavState and first.hasRoadAttributes and first.hasCurveAhead
  assert (first.navState.ageMs, second.navState.ageMs, second.roadAttributes.ageMs) == (323, 373, 373)  # aged honestly
  assert (first.frameIndex, first.navState.distanceToManeuverM, first.navState.routeRemainingM, first.curveAhead.pointCount) == (42, 48, 2105, 4)
  key, envelope = mem.puts[-1]
  assert key == "NavMapTargetVelocities" and len(mem.puts) == 1  # one write per new phone sample
  envelope = json.loads(envelope)
  assert envelope == {"sample_time_ns": recv - 313 * MS, "valid_until_ns": recv - 313 * MS + 2_000 * MS, "spacing_m": 10,
                      "first_offset_m": 0, "curvatures": [0.0, 0.02, 0.02, 0.0]}
  link.tick(stored, (recv + 1_700 * MS, {"path": 3}), recv + 1_700 * MS)  # the curve sample's 2 s ran out first
  assert sent[-1][1].valid and mem.puts[-1] == ("NavMapTargetVelocities", "[]")
  link.tick(stored, (recv + 2_187 * MS, {"path": 3}), recv + 2_187 * MS)
  assert sent[-1][1].valid and sent[-1][1].navStateSP.navState.ageMs == 2500
  link.tick(stored, (recv + 2_250 * MS, {"path": 3}), recv + 2_250 * MS)  # 313 ms + 2.25 s is past 2.5 s
  msg = sent[-1][1]
  ns = msg.navStateSP
  assert not msg.valid and not (ns.routeOk or ns.hasNavState or ns.hasRoadAttributes or ns.hasCurveAhead)
  assert len(warnings) == 1 and "path 3" in warnings[0]  # AMap lane observations continue on the path nav just lost
  link.tick(None, (recv + 2_300 * MS, {"path": 3}), recv + 2_300 * MS)  # revoked / disconnected: cleared, warning rate-limited
  assert not sent[-1][1].valid and len(warnings) == 1 and len(mem.puts) == 2
  link.tick(None, (recv + 12_300 * MS, {"path": 3}), recv + 12_300 * MS)
  assert len(warnings) == 2
  # Receipt alone expires a sample whose phone age is unknown-free and small.
  link = phonelinkd.NavStateLink(SimpleNamespace(send=lambda service, msg: sent.append((service, msg))), mem)
  young = (recv, parse_nav_state(nav_state(nav_state=None)))
  link.tick(young, None, recv + 2_500 * MS)
  assert sent[-1][1].valid and sent[-1][1].navStateSP.roadAttributes.ageMs == 2813
  link.tick(young, None, recv + 2_600 * MS)
  assert not sent[-1][1].valid


def test_map_targets_envelope_is_what_map_controller_reads(monkeypatch, tmp_path):
  from openpilot.common.params import Params
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_controller
  params = Params(str(tmp_path / "params"))
  monkeypatch.setattr(map_controller, "Params", lambda *args: params)
  controller = map_controller.SmartCruiseControlMap(clock=lambda: 0)
  recv, now = GPS_NOW_NS, GPS_NOW_NS + 100 * MS
  curve = [0.0, 0.02, 0.02, 0.0]
  live = (recv, parse_nav_state(nav_state(curve_ahead__curvatures_per_m=curve)))
  params.put("NavMapTargetVelocities", phonelinkd.map_targets(live, now), block=True)
  snapshot = controller.read_targets(now)
  assert snapshot is not None and [p["distance_m"] for p in snapshot["points"]] == [10, 20]
  for change in ({"rerouting": True}, {"phone_location_ok": False}, {"route_ok": False}, {"curve_ahead__spacing_m": 5},
                 {"curve_ahead__curvatures_per_m": [0.4]}, {"curve_ahead__age_ms": 65535}, {"nav_state": None}):
    live = (recv, parse_nav_state(nav_state(**{"curve_ahead__curvatures_per_m": curve, **change})))
    assert phonelinkd.map_targets(live, now) == "[]", change
  assert phonelinkd.map_targets(None, now) == "[]"
