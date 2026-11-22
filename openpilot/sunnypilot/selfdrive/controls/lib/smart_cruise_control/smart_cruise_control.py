"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap, TARGET_ACCEL as MAP_TARGET_ACCEL


class SmartCruiseControl:
  def __init__(self):
    self.vision = SmartCruiseControlVision()
    self.map = SmartCruiseControlMap()

  def update(self, sm: messaging.SubMaster, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float, v_cruise: float) -> None:
    motion_valid = sm.all_checks(service_list=['carState']) and sm['carState'].gearShifter != 'reverse'
    self.map.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise, motion_valid=motion_valid)
    self.vision.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

  def cruise_decel_limit(self, a_min: float) -> float:
    """Most negative cruise accel the planner may use; only an active curve controller lowers it."""
    if self.vision.is_active:
      a_min = min(a_min, self.vision.output_a_target)
    if self.map.is_active:
      # SCC-map starts braking at the distance it computes for TARGET_ACCEL; a smaller limit arrives too fast.
      a_min = min(a_min, MAP_TARGET_ACCEL)
    return a_min
