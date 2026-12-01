from types import SimpleNamespace
from unittest.mock import Mock

import pytest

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
    assert created["args"] == (["deviceState", "carState", "carStateSP", "modelV2"],)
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
                                                                          nearSideTargetLeft=False, nearSideTargetRight=False)),
            "modelV2": None}
  sm.__getitem__ = Mock(side_effect=states.__getitem__)
  monkeypatch.setattr(phonelinkd.messaging, "SubMaster", lambda *args, **kwargs: sm)
  monkeypatch.setattr(phonelinkd.messaging, "PubMaster", lambda *_: SimpleNamespace(send=lambda _, msg: sent.append(msg)))
  monkeypatch.setattr(phonelinkd, "LaneShadow", Shadow)
  monkeypatch.setattr(phonelinkd, "ch_side_open", lambda *_: True)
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
