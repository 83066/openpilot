"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom

from openpilot.common.constants import CV
from openpilot.common.params import Params

TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS


class LaneTurnController:
  def __init__(self, desire_helper):
    self.DH = desire_helper
    self.turn_direction = TurnDirection.none
    self.overridden_turn = TurnDirection.none
    self.params = Params()
    self.lane_turn_value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.param_read_counter = 0
    self.enabled = self.params.get_bool("LaneTurnDesire")

  def read_params(self):
    self.enabled = self.params.get_bool("LaneTurnDesire")
    value = float(self.params.get("LaneTurnValue", return_default=True)) * CV.MPH_TO_MS
    self.lane_turn_value = min(float(LANE_CHANGE_SPEED_MIN), value)

  def update_params(self) -> None:
    if self.param_read_counter % 50 == 0:
      self.read_params()
    self.param_read_counter += 1

  def in_turn_band(self, v_ego: float) -> bool:
    """Junction-turn speed band: a blinker here is a turn, never a lane change."""
    return self.enabled and v_ego < self.lane_turn_value

  def update_lane_turn(self, blindspot_left: bool, blindspot_right: bool, left_blinker: bool, right_blinker: bool, v_ego: float,
                       *, active=True, steering_pressed=False, left_blocked=False, right_blocked=False) -> None:
    previous = self.turn_direction
    signal = TurnDirection.none if left_blinker == right_blinker else (TurnDirection.turnLeft if left_blinker else TurnDirection.turnRight)
    # Releasing the wheel must not send a new turn pulse for an already cancelled signal.
    if steering_pressed and previous == signal:
      self.overridden_turn = signal
    elif signal != self.overridden_turn:
      self.overridden_turn = TurnDirection.none

    if not active or steering_pressed or not self.enabled or signal == self.overridden_turn:
      self.turn_direction = TurnDirection.none
    elif signal == TurnDirection.turnLeft and v_ego < self.lane_turn_value and not blindspot_left:
      self.turn_direction = TurnDirection.turnLeft
    elif signal == TurnDirection.turnRight and v_ego < self.lane_turn_value and not blindspot_right:
      self.turn_direction = TurnDirection.turnRight
    else:
      self.turn_direction = TurnDirection.none

    # Veto initiation only: withdrawing a turn already sent to the model creates a path discontinuity.
    if ((self.turn_direction == TurnDirection.turnLeft and left_blocked) or
        (self.turn_direction == TurnDirection.turnRight and right_blocked)) and self.turn_direction != previous:
      self.turn_direction = TurnDirection.none

  def get_turn_direction(self):
    if not self.enabled:
      return TurnDirection.none
    return self.turn_direction
