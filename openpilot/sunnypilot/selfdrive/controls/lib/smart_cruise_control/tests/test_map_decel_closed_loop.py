"""Closed loop: phone curve target -> SCC-map -> planner cruise accel -> vehicle speed at the curve.

Failure modes covered:
- the planner keeps its -0.5 m/s^2 cruise limit while SCC-map is active, so the car reaches the curve fast;
- the larger limit leaks into ordinary cruise (no curve, or driver override).
"""
import ast
import json
import platform
from pathlib import Path

import numpy as np
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl

DT = 0.05


def planner_helpers():
  # The planner module needs the platform MPC binary; load only its pure cruise helpers.
  module = ast.parse((Path(BASEDIR) / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text())
  names = ("J_CRUISE_VALS", "J_CRUISE_BP", "A_CRUISE_MIN")
  nodes = [node for node in module.body if
           isinstance(node, ast.FunctionDef) and node.name == "get_cruise_accel" or
           isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in node.targets)]
  scope = {"np": np, "ACCEL_MAX": ACCEL_MAX}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), "longitudinal_planner.py", "exec"), scope)
  return scope["get_cruise_accel"], scope["A_CRUISE_MIN"]


class TestMapDecelClosedLoop:
  def setup_method(self):
    self.params = Params()
    self.mem_params = Params("/dev/shm/params") if platform.system() != "Darwin" else self.params
    self.params.put_bool("SmartCruiseControlMap", True, block=True)
    self.params.put_bool("SmartCruiseControlVision", False, block=True)
    self.mem_params.put("NavMapTargetVelocities", "[]", block=True)
    self.now_ns = 10_000_000_000
    self.scc = SmartCruiseControl()
    self.scc.map.clock = lambda: self.now_ns
    self.get_cruise_accel, self.a_cruise_min = planner_helpers()

  def teardown_method(self):
    self.mem_params.put("NavMapTargetVelocities", "[]", block=True)

  def write_curve(self, distance_m, target_ms):
    self.mem_params.put("NavMapTargetVelocities", json.dumps({
      "sample_time_ns": self.now_ns, "valid_until_ns": self.now_ns + 2_000_000_000,
      "points": [{"latitude": 31.2, "longitude": 121.5, "distance_m": distance_m, "velocity": target_ms}]}), block=True)

  def drive_to_curve(self, v0_kph, target_kph, curve_m=400., override=False):
    v, a, d = v0_kph / 3.6, 0., curve_m
    v_cruise = v0_kph / 3.6
    step = 0
    while d > 0:
      if step % 10 == 0:  # phone refreshes the along-route distance at 2 Hz
        self.write_curve(min(d, 600.), target_kph / 3.6)
      self.scc.map.update(True, override, v, a, v_cruise)
      target = min(v_cruise, self.scc.map.output_v_target)
      a = self.get_cruise_accel(target, v, a, DT, self.scc.cruise_decel_limit(self.a_cruise_min))
      v = max(0., v + a * DT)
      d -= v * DT
      self.now_ns += int(DT * 1e9)
      step += 1
    return v * 3.6

  def test_reaches_curve_target_speed(self):
    for v0, target in ((60, 35), (80, 35), (100, 50)):
      self.setup_method()
      speed = self.drive_to_curve(v0, target)
      assert speed <= target + 3, (v0, target, speed)

  def test_ordinary_cruise_keeps_default_limit(self):
    assert self.scc.cruise_decel_limit(self.a_cruise_min) == self.a_cruise_min
    for _ in range(20):
      self.scc.map.update(True, False, 20., 0., 20.)
    assert self.scc.map.output_v_target == V_CRUISE_UNSET
    assert self.scc.cruise_decel_limit(self.a_cruise_min) == self.a_cruise_min

  def test_driver_override_keeps_default_limit(self):
    self.write_curve(50., 35 / 3.6)
    for _ in range(5):
      self.scc.map.update(True, True, 80 / 3.6, 0., 80 / 3.6)
    assert not self.scc.map.is_active
    assert self.scc.cruise_decel_limit(self.a_cruise_min) == self.a_cruise_min
