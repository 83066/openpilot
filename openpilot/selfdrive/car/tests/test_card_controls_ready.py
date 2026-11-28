"""card must not switch panda to car safety under an OEM Tesla cruise/AP session that predates sunnypilot.

Leaving Park offroad restarts onroad; the driver can engage Tesla TACC/Autopilot while processes start
(relay closed, stock car). Setting ControlsReady then flips panda to SAFETY_TESLA mid-session: OEM
0x27D/0x2B9 get blocked and controlsd cancels the cruise it never saw engage.
"""
from types import SimpleNamespace
from unittest.mock import MagicMock

from opendbc.car import structs
from openpilot.selfdrive.car.card import Car
from openpilot.sunnypilot.selfdrive.car.tesla.card_adapter import TeslaCardAdapter


def make_car(brand="tesla", controls_ready_param=False):
  params = MagicMock()
  params.get_bool = MagicMock(side_effect=lambda k: controls_ready_param if k == "ControlsReady" else False)
  car = SimpleNamespace(
    initialized_prev=False, controls_ready=False, controls_ready_deferrable=None,
    CI=MagicMock(), CP=structs.CarParams(), CP_SP=structs.CarParamsSP(), can_callbacks=(None, None),
    params=params, sm=MagicMock(), pm=MagicMock(),
    tesla_adapter=TeslaCardAdapter(brand, None, MagicMock()),
  )
  car.sm.all_alive = MagicMock(return_value=False)
  return car


def car_state(cruise_enabled):
  cs = structs.CarState()
  cs.cruiseState.enabled = cruise_enabled
  return cs


def step(car, cruise_enabled):
  Car.controls_update(car, car_state(cruise_enabled), structs.CarControl(), None)
  car.initialized_prev = True


def ready_calls(car):
  return [c for c in car.params.put_bool.call_args_list if c.args[0] == "ControlsReady"]


def test_defers_until_preexisting_oem_cruise_ends():
  car = make_car()
  for _ in range(5):
    step(car, True)
  assert ready_calls(car) == [] and not car.CI.init.called
  step(car, False)
  assert len(ready_calls(car)) == 1 and car.CI.init.call_count == 1
  # once ready, a later OEM engagement is a normal rising edge and never re-defers
  step(car, True)
  assert len(ready_calls(car)) == 1


def test_no_deferral_when_cruise_off_at_start():
  car = make_car()
  step(car, False)
  assert len(ready_calls(car)) == 1


def test_no_deferral_for_other_brands():
  car = make_car(brand="toyota")
  step(car, True)
  assert len(ready_calls(car)) == 1


def test_card_restart_mid_session_keeps_controlling():
  # ControlsReady already set this onroad session: panda is in car safety, never leave it unowned
  car = make_car(controls_ready_param=True)
  step(car, True)
  assert len(ready_calls(car)) == 1 and car.CI.init.called
