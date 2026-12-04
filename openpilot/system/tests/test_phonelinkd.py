import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Level
from openpilot.system import phonelinkd
from openpilot.sunnypilot.system.ch_gps_xlink import ChGpsBridge
from openpilot.sunnypilot.system.tests.test_ch_gps_xlink import Car, position_frame

MS = 1_000_000
GPS_NOW_NS = 100_200 * MS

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
    assert created["args"] == (["deviceState", "carState", "carStateSP", "modelV2", "navStateSP"],)
    assert created["kwargs"] == {}
    assert sm.update.call_args.args == (100,)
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
  advice = [m.routeLaneAdvice for m in sent]
  assert [m.valid for m in sent] == [True, False, True, True, False]
  assert (advice[0].segment, advice[0].link, advice[0].direction) == (-1, -1, -1)  # qualified SP edges
  assert advice[2].direction == -1 and advice[3].direction == 0  # tracked qualifies; unqualified map never does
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
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: None)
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
  assert [m.routeLaneAdvice.direction for m in sent] == [0] * len(steps)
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
  assert [(m.valid, m.routeLaneAdvice.direction) for m in sent] == [(True, 1), (False, 0), (True, 1)]
  assert tracker.observe.call_count == 2
  assert snapshots == [dict(result, stamp_ns=GPS_NOW_NS)] * 3 + [None]


def test_lane_raw_logs_on_change_only_and_nav_reaches_the_shadow(monkeypatch, tmp_path):
  # The raw companion report is the shadow's replayable input: one line per change, never for a new request id or age.
  base = {"type": "lane_shadow", "path": 3, "group": -1, "front": [255, 2], "segment": 5, "link": 10}
  reports = [dict(base, req=1, rec_age_ms=10, lane_age_ms=5), dict(base, req=2, rec_age_ms=1010, lane_age_ms=1005),
             dict(base, req=3, rec_age_ms=2010, link=11), dict(base, req=4, rec_age_ms=10, link=11)]
  navs = [True, False, True, True]
  logs, seen = [], []
  nav = SimpleNamespace(navState=SimpleNamespace(distanceToManeuverM=48))

  class Shadow:
    def observe(self, *args):
      seen.append(args[-1])
      return None

  sm = Mock()
  sm.step = -1
  pusher = SimpleNamespace()

  def update(_):
    sm.step += 1
    if sm.step == len(reports):
      raise StopIteration
    pusher.lane_observation = (GPS_NOW_NS, reports[sm.step])
    sm.valid = {"deviceState": True, "carState": True, "navStateSP": navs[sm.step]}
    sm.alive = {"deviceState": True, "carState": True, "navStateSP": True}

  sm.update.side_effect = update
  sm.updated = {"modelV2": True, "deviceState": False, "carState": False, "carStateSP": False}
  sm.all_checks.return_value = True
  states = {"deviceState": SimpleNamespace(started=True), "carState": SimpleNamespace(canValid=True, leftBlindspot=False, rightBlindspot=False),
            "carStateSP": SimpleNamespace(teslaLaneGate=SimpleNamespace(chEnabled=True, blindSpotClearLeft=True, blindSpotClearRight=True,
                                                                          nearSideTargetLeft=False, nearSideTargetRight=False,
                         sideLevelLeft=Level.CONFIRMED, sideLevelRight=Level.CONFIRMED)),
            "modelV2": None, "navStateSP": nav}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda *_: None))
  monkeypatch.setattr(phonelinkd, "LaneShadow", Shadow)
  monkeypatch.setattr(phonelinkd.Paths, "shm_path", lambda: str(tmp_path))
  monkeypatch.setattr(phonelinkd.cloudlog, "info", lambda fmt, *args: logs.append(fmt % args if args else fmt))
  with pytest.raises(StopIteration):
    phonelinkd.sample_loop(ChGpsBridge(lambda: GPS_NOW_NS), pusher)
  raw = [line for line in logs if line.startswith("BYD lane raw")]
  assert raw == [f"BYD lane raw {reports[0]}", f"BYD lane raw {reports[2]}"], raw
  assert seen == [nav, None, nav, nav]  # an invalid navStateSP never reaches the shadow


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
