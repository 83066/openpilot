from types import SimpleNamespace
from unittest.mock import patch

from openpilot.selfdrive.controls import plannerd


def test_start_and_model_dropout():
  sm = SimpleNamespace(updated={"modelV2": False}, seen={"modelV2": False, "carState": False},
                       valid={"modelV2": False}, logMonoTime={"modelV2": 0})
  with patch.object(plannerd, "time") as clock, patch.object(plannerd, "cloudlog") as log:
    clock.monotonic.return_value = 0.
    inputs = plannerd.PlannerInput()
    clock.monotonic.return_value = 8.
    assert not inputs.ready(sm)
    sm.updated["modelV2"] = sm.seen["modelV2"] = sm.valid["modelV2"] = True
    sm.logMonoTime["modelV2"] = 1
    assert not inputs.ready(sm)
    sm.seen["carState"] = True
    assert inputs.ready(sm)
    clock.monotonic.return_value = 11.
    assert not inputs.ready(sm)
    assert log.warning.call_count == 2
    sm.logMonoTime["modelV2"] = 2
    sm.valid["modelV2"] = False
    assert not inputs.ready(sm)
    sm.valid["modelV2"] = True
    assert inputs.ready(sm)


def test_partial_params_retry():
  data = iter([b"bad", plannerd.car.CarParams.new_message(brand="tesla").to_bytes()])
  params = SimpleNamespace(get=lambda key, block: next(data))
  with patch.object(plannerd, "time"), patch.object(plannerd, "cloudlog"):
    assert plannerd.read_car_params(params, "CarParams", plannerd.car.CarParams).brand == "tesla"
