#!/usr/bin/env python3
import time

import capnp

from openpilot.cereal import custom
from opendbc.car.structs import car
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.ldw import LaneDepartureWarning
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
import openpilot.cereal.messaging as messaging


class PlannerInput:
  """Wait for a complete first input, never replay a plan on model silence."""
  def __init__(self):
    self.last = time.monotonic()
    self.stamp = 0
    self.reported = False

  def ready(self, sm):
    now = time.monotonic()
    stamp = sm.logMonoTime["modelV2"]
    if not (sm.updated["modelV2"] and sm.valid["modelV2"] and stamp > self.stamp and sm.seen["carState"]):
      if now - self.last >= (1. if self.stamp else 6.) and not self.reported:
        cloudlog.warning("planner waiting for inputs: model=%s valid=%s car=%s gap=%.2fs",
                         sm.seen["modelV2"], sm.valid["modelV2"], sm.seen["carState"], now - self.last)
        self.reported = True
      return False
    if self.reported or not self.stamp:
      cloudlog.info("planner inputs ready after %.2fs", now - self.last)
    self.reported = False
    self.last, self.stamp = now, stamp
    return True


def read_car_params(params, key, schema):
  # A partial value during startup must never be replaced by guessed defaults.
  for attempt in range(4):
    data = params.get(key, block=True)
    try:
      return messaging.log_from_bytes(data, schema)
    except (capnp.KjException, ValueError):
      if attempt == 3:
        raise
      cloudlog.warning("planner retrying unreadable %s (attempt %d)", key, attempt + 1)
      time.sleep(.1)


def main():
  config_realtime_process(6, Priority.CTRL_LOW)

  cloudlog.info("plannerd is waiting for CarParams")
  params = Params()
  CP = read_car_params(params, "CarParams", car.CarParams)
  cloudlog.info("plannerd got CarParams: %s", CP.brand)

  cloudlog.info("plannerd is waiting for CarParamsSP")
  CP_SP = read_car_params(params, "CarParamsSP", custom.CarParamsSP)
  cloudlog.info("plannerd got CarParamsSP")

  gps_location_service = get_gps_location_service(params)
  ignore_services = ["liveMapDataSP", "carStateSP", "selfdriveStateSP", gps_location_service]

  ldw = LaneDepartureWarning()
  longitudinal_planner = LongitudinalPlanner(CP, CP_SP)
  pm = messaging.PubMaster(['longitudinalPlan', 'driverAssistance', 'longitudinalPlanSP'])
  sm = messaging.SubMaster(['carControl', 'carState', 'controlsState', 'radarState', 'modelV2', 'selfdriveState', 'vehicleParameters',
                            'liveMapDataSP', 'carStateSP', 'selfdriveStateSP', gps_location_service],
                           poll='modelV2', ignore_alive=ignore_services, ignore_avg_freq=ignore_services, ignore_valid=ignore_services)

  inputs = PlannerInput()
  while True:
    sm.update(100)
    longitudinal_planner.sla.update_buttons(sm['selfdriveStateSP'].buttonsReleaseToggle)
    if inputs.ready(sm):
      longitudinal_planner.update(sm)
      longitudinal_planner.publish(sm, pm)

      ldw.update(sm.frame, sm['modelV2'], sm['carState'], sm['carControl'])
      msg = messaging.new_message('driverAssistance')
      msg.valid = sm.all_checks()
      msg.driverAssistance.leftLaneDeparture = ldw.left
      msg.driverAssistance.rightLaneDeparture = ldw.right
      pm.send('driverAssistance', msg)


if __name__ == "__main__":
  main()
