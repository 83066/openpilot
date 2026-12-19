"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import StrEnum

from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS
from opendbc.sunnypilot.car.tesla import map_speed_limit
from opendbc.sunnypilot.car.tesla.values import TeslaFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type


class CarStateExt:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.active_touch_points = 0
    self.map_limit = map_speed_limit.Reader()

  def update(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser]) -> None:
    if self.CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      cp_adas = can_parsers[Bus.adas]

      prev_active_touch_points = self.active_touch_points
      self.active_touch_points = int(cp_adas.vl["UI_status2"]["UI_activeTouchPoints"])

      finger_count = None
      if self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER:
        finger_count = 3
      elif self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER:
        finger_count = 4
      elif self.CP_SP.flags & TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER:
        finger_count = 5

      if finger_count is not None:
        ret.buttonEvents = [*create_button_events(self.active_touch_points, prev_active_touch_points,
                                                  {finger_count: ButtonType.lkas})]
    cp_party = can_parsers[Bus.party]

    cp_ap_party = can_parsers[Bus.ap_party]

    speed_units = self.can_define.dv["DI_state"]["DI_speedUnits"].get(int(cp_party.vl["DI_state"]["DI_speedUnits"]), None)
    speed_limit = cp_ap_party.vl["DAS_status"]["DAS_fusedSpeedLimit"]
    # DBC values are already scaled by five. The raw NONE code 31
    # decodes to 155, which must never be interpreted as a highway limit.
    stamp = cp_ap_party.ts_nanos["DAS_status"]["DAS_fusedSpeedLimit"]
    units_stamp = cp_party.ts_nanos["DI_state"]["DI_speedUnits"]
    now = max(cp_ap_party.last_nonempty_nanos, cp_party.last_nonempty_nanos)
    fresh = (0 < stamp <= now <= stamp + 500_000_000 and
             0 < units_stamp <= now <= units_stamp + 1_000_000_000)
    ret_sp.speedLimit = 0.
    if fresh and 0 < speed_limit <= 150:
      if speed_units == "KPH":
        ret_sp.speedLimit = speed_limit * CV.KPH_TO_MS
      elif speed_units == "MPH" and speed_limit * CV.MPH_TO_MS <= 150 * CV.KPH_TO_MS:
        ret_sp.speedLimit = speed_limit * CV.MPH_TO_MS

    # Only a matched, confirmed map observation may tighten the fused cap.
    map_kph = self.map_limit.get()
    if map_kph > 0.0:
      ret_sp.speedLimit = map_speed_limit.select_kph(ret_sp.speedLimit * CV.MS_TO_KPH, map_kph) * CV.KPH_TO_MS

  @staticmethod
  def get_parser(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
      # COEXIST_STALK: 右拨杆状态（双拉检测） + 可选 0x238 道路属性帧时间戳追踪
      messages[Bus.adas] = CANParser(
        DBC[CP.carFingerprint][Bus.adas],
        [("SCCM_rightStalk", 20), ("UI_driverAssistMapData", float("nan"))],
        CANBUS.vehicle,
      )

    return messages
