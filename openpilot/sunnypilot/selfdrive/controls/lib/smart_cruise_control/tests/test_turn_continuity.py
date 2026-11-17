from types import SimpleNamespace as S
from unittest import TestCase

from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision, VisionState


class TestTurnContinuity(TestCase):
  def test_map_keeps_present_target_when_speed_undershoots(self):
    c = SmartCruiseControlMap(clock=lambda: 10_000_000_000)
    c.v_ego, c.a_ego = 10.9 / 3.6, -.33
    c.v_target, c.target_lat, c.target_lon = 13 / 3.6, 31.2, 121.5
    snapshot = dict(sample_time_ns=10_000_000_000, valid_until_ns=12_000_000_000,
                    points=[dict(latitude=31.2, longitude=121.5, distance_m=21, velocity=13 / 3.6)])
    c.read_targets = lambda now: snapshot
    c.update_calculations()
    self.assertAlmostEqual(c.v_target, 13 / 3.6)
    # Removal, stale data and updated speed still release the old target.
    snapshot['sample_time_ns'] += 1
    snapshot['points'] = [dict(latitude=31.2, longitude=121.5, distance_m=0, velocity=66 / 3.6)]
    c.update_calculations()
    self.assertEqual(c.v_target, 100.)
    c.read_targets = lambda now: None
    c.update_calculations()
    self.assertEqual(c.v_target, 0.)

  def test_map_releases_reached_target_refreshed_by_phone(self):
    t = [10_000_000_000]
    c = SmartCruiseControlMap(clock=lambda: t[0])
    c.v_ego, c.a_ego = 10.9 / 3.6, 0.
    c.v_target, c.target_lat, c.target_lon = 13 / 3.6, 31.2, 121.5
    for _ in range(150):  # 15 s of fresh snapshots repeating the already reached point
      snapshot = dict(sample_time_ns=t[0], valid_until_ns=t[0] + 2_000_000_000,
                      points=[dict(latitude=31.2, longitude=121.5, distance_m=0, velocity=13 / 3.6)])
      c.read_targets = lambda now, s=snapshot: s
      c.update_calculations()
      t[0] += 100_000_000
    self.assertEqual(c.v_target, 100.)

  def test_vision_speed_drop_does_not_mean_curve_ended(self):
    c = SmartCruiseControlVision()
    c.long_enabled = c.enabled = True
    c.long_override = False
    c.v_cruise_setpoint = 49.5 / 3.6
    c.v_target = 17.4 / 3.6
    c.current_lat_acc = .04
    c.max_pred_lat_acc = .73
    for state in (VisionState.entering, VisionState.leaving):
      c.state = state
      c._update_state_machine()
      self.assertEqual(c.state, state)
      c.v_target = 60 / 3.6
      c._update_state_machine()
      self.assertEqual(c.state, VisionState.enabled)
      c.v_target = 17.4 / 3.6
    c.state = VisionState.entering
    c.long_override = True
    c._update_state_machine()
    self.assertEqual(c.state, VisionState.overriding)
