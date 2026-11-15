from types import SimpleNamespace as S
from unittest import TestCase
import numpy as np
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision

class TestTurnSpeedPrediction(TestCase):
  def test_planned_slowdown_does_not_hide_curve(self):
    c=SmartCruiseControlVision.__new__(SmartCruiseControlVision)
    c.long_enabled=True;c.v_ego=20.
    # A 50 m radius turn, regardless of the model's planned speed.
    for speed in (5.,10.,20.):
      sm={'modelV2':S(orientationRate=S(z=[speed/50.]*33),velocity=S(x=[speed]*33)),
          'controlsState':S(desiredCurvature=0.)}
      c._update_calculations(sm)
      self.assertAlmostEqual(c.v_target,10.,places=5)
      self.assertAlmostEqual(c.max_pred_lat_acc,8.,places=5)

  def test_curve_deceleration_keeps_jerk_limit(self):
    import ast
    from pathlib import Path
    from opendbc.car.interfaces import ACCEL_MAX
    from openpilot.common.basedir import BASEDIR
    # Exercise the production helper without requiring the platform MPC binary.
    module = ast.parse((Path(BASEDIR) / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text())
    nodes = [node for node in module.body if
             isinstance(node, ast.FunctionDef) and node.name == "get_cruise_accel" or
             isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ("J_CRUISE_VALS", "J_CRUISE_BP") for t in node.targets)]
    scope = {"np": np, "ACCEL_MAX": ACCEL_MAX}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), "longitudinal_planner.py", "exec"), scope)
    get_cruise_accel = scope["get_cruise_accel"]
    acceleration = 0.
    for _ in range(40):
      next_acceleration = get_cruise_accel(10.,20.,acceleration,.05,-1.)
      self.assertLessEqual(abs(next_acceleration-acceleration),.06 + 1e-9)
      acceleration = next_acceleration
    self.assertAlmostEqual(acceleration,-1.)
    self.assertEqual(get_cruise_accel(10.,20.,-.5,.05,-.5),-.5)
