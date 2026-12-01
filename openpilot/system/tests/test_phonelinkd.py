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
