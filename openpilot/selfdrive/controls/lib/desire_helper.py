from openpilot.cereal import log, custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import ch_side_confirmed
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeController, AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.lane_turn_desire import LaneTurnController

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = custom.ModelDataV2SP.TurnDirection

LANE_CHANGE_SPEED_MIN = 20 * CV.MPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.
LANE_CHANGE_START_TIME = 1.0
# Point of no return: past this much laneChangeStarting the obstacle recheck and the CH phone-model veto stop aborting
# the active side, so the car finishes the lane change instead of reversing mid-straddle.
LANE_CHANGE_RECHECK_TIME_MAX = LANE_CHANGE_START_TIME

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}

def update_desire_helper(DH, sm, brand: str, lane_change_prob: float, left_edge: bool, right_edge: bool) -> None:
  """modeld wiring: Tesla gates lane changes and junction turns on fresh explicit carStateSP CH blocks."""
  tesla = brand == 'tesla'
  permission = sm['carStateSP']
  fresh = sm.all_checks(['carStateSP'])
  # Suppress false-positive model road-edge blocks only when fresh CH affirmatively confirms that side's lane and permission.
  gate = getattr(permission, 'teslaLaneGate', None) if (tesla and fresh) else None
  if left_edge and ch_side_confirmed(gate, 'Left') and permission.laneChangeLeftAllowed:
    left_edge = False
  if right_edge and ch_side_confirmed(gate, 'Right') and permission.laneChangeRightAllowed:
    right_edge = False
  DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge,
            not tesla or not fresh or permission.laneChangeLeftAllowed,
            not tesla or not fresh or permission.laneChangeRightAllowed,
            lane_change_speed_min=0. if tesla else LANE_CHANGE_SPEED_MIN,
            left_obstacle=tesla and fresh and permission.laneChangeLeftObstacle,
            right_obstacle=tesla and fresh and permission.laneChangeRightObstacle,
            left_turn_blocked=tesla and fresh and permission.laneTurnLeftBlocked,
            right_turn_blocked=tesla and fresh and permission.laneTurnRightBlocked)


class DesireHelper:
  def __init__(self):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_prob_seen = False
    self.prev_one_blinker = False
    self.desire = log.Desire.none
    self.alc = AutoLaneChangeController(self)
    self.lane_turn_controller = LaneTurnController(self)
    self.lane_turn_direction = TurnDirection.none

  @property
  def in_committed_lane_change(self) -> bool:
    """laneChangeStarting past the point of no return: finishes even if speed dips into the turn band."""
    return self.lane_change_state == LaneChangeState.laneChangeStarting and self.lane_change_timer >= LANE_CHANGE_RECHECK_TIME_MAX

  @property
  def in_abortable_lane_change(self) -> bool:
    """laneChangeStarting with mid-maneuver recheck enabled and before the point of no return. modeld reads it before
    update(), which evaluates it before advancing lane_change_timer, so both agree on the cutoff frame."""
    return (self.lane_change_state == LaneChangeState.laneChangeStarting and
            self.alc.lane_change_recheck and
            self.lane_change_timer < LANE_CHANGE_RECHECK_TIME_MAX)

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             left_lane_allowed=True, right_lane_allowed=True, lane_change_speed_min=LANE_CHANGE_SPEED_MIN,
             left_obstacle=False, right_obstacle=False, left_turn_blocked=False, right_turn_blocked=False):
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < lane_change_speed_min

    committed = (self.in_committed_lane_change and lateral_active and
                 self.lane_change_timer <= LANE_CHANGE_TIME_MAX and
                 self.alc.lane_change_set_timer != AutoLaneChangeMode.OFF)

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego,
                                               active=lateral_active and not committed, steering_pressed=carstate.steeringPressed,
                                               left_blocked=left_turn_blocked, right_blocked=right_turn_blocked)
    self.lane_turn_direction = self.lane_turn_controller.get_turn_direction()

    # A cancelled or vetoed junction turn must not fall through to a lane change (Tesla passes lane_change_speed_min=0).
    if (not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or self.alc.lane_change_set_timer == AutoLaneChangeMode.OFF or
        (self.lane_turn_controller.in_turn_band(v_ego) and not committed)):
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_timer = 0.0
      self.lane_change_prob_seen = False
    else:
      if self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed:
        self.lane_change_state = LaneChangeState.preLaneChange
        self.lane_change_timer = 0.0
        self.lane_change_prob_seen = False
        # Initialize lane change direction to prevent UI alert flicker
        self.lane_change_direction = self.get_lane_change_direction(carstate)

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        # Update lane change direction
        self.lane_change_direction = self.get_lane_change_direction(carstate)

        torque_applied = carstate.steeringPressed and \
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
          self.lane_change_prob_seen = False
        elif ((left_lane_allowed if carstate.leftBlinker else right_lane_allowed) and
              (torque_applied or self.alc.auto_lane_change_allowed) and not self.alc.lane_change_blocked):
          self.lane_change_state = LaneChangeState.laneChangeStarting
          self.lane_change_timer = 0.0
          self.lane_change_prob_seen = False

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        abortable = self.in_abortable_lane_change
        self.lane_change_timer += DT_MDL
        if lane_change_prob >= 0.02:
          self.lane_change_prob_seen = True
        left = self.lane_change_direction == LaneChangeDirection.left
        blocked = (carstate.leftBlindspot or left_obstacle) if left else (carstate.rightBlindspot or right_obstacle)
        if self.alc.lane_change_recheck and blocked and abortable:
          # Withdraw the lane-change desire; never command a reverse maneuver.
          self.lane_change_state = LaneChangeState.preLaneChange
          self.lane_change_timer = 0.0
          self.lane_change_prob_seen = False
          self.alc.lane_change_wait_timer = 0.0
          self.alc.prev_lane_change = False
        elif lane_change_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME:
          self.lane_change_timer = 0.0
          if one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = self.get_lane_change_direction(carstate)
            if not self.lane_change_prob_seen:
              # Model never acknowledged the pulse (e.g. phone NPU frame drop); allow re-triggering on this blinker.
              self.alc.lane_change_wait_timer = 0.0
              self.alc.prev_lane_change = False
          else:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_prob_seen = False

    self.prev_one_blinker = one_blinker and lateral_active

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
