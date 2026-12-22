from unittest.mock import patch

import itertools
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class

from openpilot.cereal import log

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance, get_stopped_equivalence_factor, get_T_FOLLOW
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver


def desired_follow_distance(v_ego, v_lead, t_follow=None):
  if t_follow is None:
    t_follow = get_T_FOLLOW()
  return get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(v_lead)

def run_following_distance_simulation(v_lead, t_end=100.0, personality=0):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=float(v_lead),
    lead_relevancy=True,
    initial_distance_lead=100,
    speed_lead_values=[v_lead],
    breakpoints=[0.],
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1,2] - output[-1,1]


@parameterized_class(("personality", "speed"), itertools.product(
                      [log.LongitudinalPersonality.relaxed, # personality
                       log.LongitudinalPersonality.standard,
                       log.LongitudinalPersonality.aggressive],
                      [0,10,35])) # speed
class TestFollowingDistance(OpenpilotTestCase):
  def test_following_distance(self):
    v_lead = float(self.speed)
    # Fixed-personality expectations require the automatic city/highway selector to be off.
    with patch("openpilot.selfdrive.controls.lib.tesla_drive_assist.get_auto_personality_enabled", return_value=False):
      simulation_steady_state = run_following_distance_simulation(v_lead, personality=self.personality)
    correct_steady_state = desired_follow_distance(v_lead, v_lead, get_T_FOLLOW(self.personality))
    abs_err_margin = 0.5 if v_lead > 0.0 else 1.15
    self.assertAlmostEqual(simulation_steady_state, correct_steady_state,
                           delta=0.2 * correct_steady_state + abs_err_margin)


def test_auto_following_distance():
  from openpilot.selfdrive.controls.lib.tesla_drive_assist import load_config

  with (patch("openpilot.selfdrive.controls.lib.tesla_drive_assist.get_auto_personality_enabled", return_value=True),
        patch("openpilot.selfdrive.controls.lib.tesla_drive_assist.load_config", return_value=load_config() | {"follow_level": 1})):
    for speed, profile in ((10., log.LongitudinalPersonality.standard), (35., log.LongitudinalPersonality.relaxed)):
      actual = run_following_distance_simulation(speed, personality=log.LongitudinalPersonality.aggressive)
      expected = desired_follow_distance(speed, speed, get_T_FOLLOW(profile))
      assert abs(actual - expected) <= 0.2 * expected + 0.5
