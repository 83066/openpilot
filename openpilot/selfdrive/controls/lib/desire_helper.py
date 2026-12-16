from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.tesla_custom_config import get_lc_abort_enabled
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 15.0 * CV.KPH_TO_MS  # 15 km/h: allows city pull-away lane change around slow lead
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 0.5

# Mid-lane-change blindspot/side-collision abort thresholds
LANE_CHANGE_ABORT_MAX_TIME = 2.0     # only pull back on BSM during first 2.0s (before crossing halfway)
LANE_CHANGE_ABORT_MIN_PROB = 0.25    # only pull back while model still has >=25% lane-change desire remaining
LANE_CHANGE_BSM_DEBOUNCE_FRAMES = 2  # 2 frames (0.10s at 20Hz) to filter single-frame CAN glitches

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.prev_one_blinker = False
    self.prev_below_lane_change_speed = True
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none
    self._lc_abort_enabled = get_lc_abort_enabled()
    self._lc_abort_cfg_cnt = 0
    self._bsm_abort_frames = 0
    self._bsm_aborted_lock = False

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def _refresh_lc_abort_config(self):
    if self._lc_abort_cfg_cnt % 20 == 0:
      self._lc_abort_enabled = get_lc_abort_enabled()
    self._lc_abort_cfg_cnt += 1

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    self._refresh_lc_abort_config()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    # only count steering presses that start after engaging (commaai/openpilot #39549)
    self.steering_pressed = lateral_active and carstate.steeringPressed and (self.steering_pressed or not self.prev_steering_pressed)
    self.prev_steering_pressed = carstate.steeringPressed

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX + self.alc.lane_change_time_extra or \
       self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self._bsm_abort_frames = 0
      self._bsm_aborted_lock = False
    else:
      blinker_trigger = (not self.prev_one_blinker) or self.prev_below_lane_change_speed
      if self.lane_change_state == LaneChangeState.off and one_blinker and blinker_trigger and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self._bsm_abort_frames = 0
        self._bsm_aborted_lock = False
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = self.steering_pressed and \
                         ((carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
                          (carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.right))

        blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                              (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied)

        if not one_blinker or below_lane_change_speed:
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self._bsm_abort_frames = 0
          self._bsm_aborted_lock = False
        elif not self._bsm_aborted_lock and (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked:
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self._bsm_abort_frames = 0

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        self.lane_change_timer += DT_MDL

        aborted = False
        if self._lc_abort_enabled:
          cur_blinker_dir = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
          blinker_cancelled = not one_blinker
          blinker_reversed = one_blinker and (cur_blinker_dir != self.lane_change_direction)
          counter_steer = self.steering_pressed and \
                          ((carstate.steeringTorque < 0 and self.lane_change_direction == LaneChangeDirection.left) or
                           (carstate.steeringTorque > 0 and self.lane_change_direction == LaneChangeDirection.right))
          blindspot_detected = ((carstate.leftBlindspot and self.lane_change_direction == LaneChangeDirection.left) or
                                (carstate.rightBlindspot and self.lane_change_direction == LaneChangeDirection.right))

          if blindspot_detected:
            self._bsm_abort_frames += 1
          else:
            self._bsm_abort_frames = 0

          if blinker_cancelled or blinker_reversed or counter_steer:
            # Explicit driver cancel (blinker off, opposite blinker, or counter-steer)
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
            self.lane_change_timer = 0.0
            self._bsm_abort_frames = 0
            self._bsm_aborted_lock = False
            aborted = True
          elif self._bsm_abort_frames >= LANE_CHANGE_BSM_DEBOUNCE_FRAMES and \
               self.lane_change_timer <= LANE_CHANGE_ABORT_MAX_TIME and \
               lane_change_prob >= LANE_CHANGE_ABORT_MIN_PROB:
            # Sudden blindspot / side-collision warning during first half of lane change:
            # Drop desire immediately, revert to preLaneChange (triggers laneChangeBlocked alert & chime),
            # and lock this blinker cycle against re-triggering until blinker is turned off.
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_timer = 0.0
            self._bsm_abort_frames = 0
            self._bsm_aborted_lock = True
            self.alc.prev_lane_change = True
            self.alc.lane_change_blocked = True
            aborted = True

        if not aborted and lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          self._bsm_abort_frames = 0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none

    self.prev_one_blinker = one_blinker and lateral_active
    self.prev_below_lane_change_speed = below_lane_change_speed

    if self.lane_turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.lane_turn_direction]
    else:
      self.desire = log.Desire.none
      if self.lane_change_state == LaneChangeState.laneChangeStarting:
        if self.lane_change_direction == LaneChangeDirection.left:
          self.desire = log.Desire.laneChangeLeft
        elif self.lane_change_direction == LaneChangeDirection.right:
          self.desire = log.Desire.laneChangeRight

    self.alc.update_state()
