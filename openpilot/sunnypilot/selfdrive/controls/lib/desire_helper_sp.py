"""sp-npu DesireHelper: the fork lane-change state machine (CH gate vetoes, obstacle recheck, critical blind-spot abort,
origin-lane geometry, unacknowledged-pulse re-arm). Upstream desire_helper.py stays at the sync base; modeld imports
DesireHelperSP as DesireHelper. update() replaces upstream's: test_desire_helper_sp pins upstream's source so a sync
that changes it fails until this copy is reconciled."""
import math

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (DesireHelper, LaneChangeState, LaneChangeDirection, TurnDirection,
                                                            LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX, TURN_DESIRES)
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import Action, published_allows
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode

__all__ = ["DesireHelperSP", "update_desire_helper", "still_in_origin_lane", "LaneChangeState", "LaneChangeDirection",
           "TurnDirection", "LANE_CHANGE_SPEED_MIN", "LANE_CHANGE_TIME_MAX", "LANE_CHANGE_START_TIME",
           "LANE_CHANGE_RECHECK_TIME_MAX", "LANE_CHANGE_RECHECK_TIME_MAX_GEOM"]

LANE_CHANGE_START_TIME = 1.0  # upstream 0.5; the fork uses 1.0 s for every brand
# Point of no return: past this much laneChangeStarting the obstacle recheck stops aborting the active side, so the car
# finishes the lane change instead of reversing mid-straddle. Lane geometry moves it: once ego crosses the target-side
# lane boundary aborts stop at LANE_CHANGE_START_TIME; while geometry shows ego still in it they run to the _GEOM cap.
LANE_CHANGE_RECHECK_TIME_MAX = 1.8  # no usable lane geometry
LANE_CHANGE_RECHECK_TIME_MAX_GEOM = 2.5
LANE_WIDTH_MIN, LANE_WIDTH_MAX = 2.5, 4.5
LANE_LINE_PROB_MIN = 0.4
ORIGIN_LANE_SHIFT_FRAC = 0.35  # fallback Tesla C0 shift fraction when model lane lines are unavailable
ORIGIN_BOUNDARY_MARGIN_M = 0.35  # ego center still at least this far inside the target-side model lane line


def _lane_measurements(model, gate) -> dict:
  """Signed near lane-line bounds from modelV2 and fallback virtualLaneC0 from fresh Tesla 0x239."""
  out = {}
  if (model is not None and len(model.laneLines) == 4 and len(model.laneLineProbs) == 4 and
      len(model.laneLines[1].y) > 0 and len(model.laneLines[2].y) > 0):
    p_left, p_right = float(model.laneLineProbs[1]), float(model.laneLineProbs[2])
    left, right = float(model.laneLines[1].y[0]), float(model.laneLines[2].y[0])
    if (all(math.isfinite(v) for v in (p_left, p_right, left, right)) and
        p_left >= LANE_LINE_PROB_MIN and p_right >= LANE_LINE_PROB_MIN and
        LANE_WIDTH_MIN <= right - left <= LANE_WIDTH_MAX):
      out['model'] = (left, right, right - left)
  if gate is not None and gate.lanesFresh and gate.virtualLaneViewRange > 0:
    c0, width = float(gate.virtualLaneC0), float(gate.virtualLaneWidth)
    if math.isfinite(c0) and math.isfinite(width) and LANE_WIDTH_MIN <= width <= LANE_WIDTH_MAX:
      out['tesla'] = (c0, width)
  return out


def still_in_origin_lane(DH, measurements: dict) -> bool | None:
  """True/False once laneChangeStarting has an entry baseline to compare against; None without geometry.
  Model lane lines give the exact signed distance to the target-side boundary (handles off-center starts cleanly).
  Tesla 0x239 C0 is used only when model lines are absent so a single disagreeing source cannot spuriously latch."""
  if DH.lane_change_state != LaneChangeState.laneChangeStarting:
    DH.origin_lane_centers = {}
    if 'model' in measurements:
      DH.origin_lane_centers['model'] = measurements['model'][:2]
    if 'tesla' in measurements:
      DH.origin_lane_centers['tesla'] = measurements['tesla'][0]
    DH.left_origin_lane = False
    return None
  if DH.left_origin_lane:
    return False
  if 'model' in measurements and 'model' in DH.origin_lane_centers:
    left, right, width = measurements['model']
    orig_left, orig_right = DH.origin_lane_centers['model']
    if DH.lane_change_direction == LaneChangeDirection.left:
      in_origin = left < -ORIGIN_BOUNDARY_MARGIN_M and abs(left - orig_left) < 0.5 * width
    elif DH.lane_change_direction == LaneChangeDirection.right:
      in_origin = right > ORIGIN_BOUNDARY_MARGIN_M and abs(right - orig_right) < 0.5 * width
    else:
      in_origin = abs((left + right) / 2 - (orig_left + orig_right) / 2) < ORIGIN_LANE_SHIFT_FRAC * width
    DH.left_origin_lane = not in_origin
    return in_origin
  if 'tesla' in measurements and 'tesla' in DH.origin_lane_centers:
    c0, width = measurements['tesla']
    in_origin = abs(c0 - DH.origin_lane_centers['tesla']) < ORIGIN_LANE_SHIFT_FRAC * width
    DH.left_origin_lane = not in_origin
    return in_origin
  return None


def update_desire_helper(DH, sm, brand: str, lane_change_prob: float, left_edge: bool, right_edge: bool, model=None,
                         suppress_lane_turn: bool = False) -> None:
  """modeld wiring: Tesla gates lane changes and junction turns on fresh explicit carStateSP CH blocks.
  model: this frame's modelV2 (modeld publishes it, so sm does not carry it) for lane-crossing geometry."""
  tesla = brand == 'tesla'
  permission = sm['carStateSP']
  fresh = sm.all_checks(['carStateSP'])
  in_origin = still_in_origin_lane(DH, _lane_measurements(model, permission.teslaLaneGate if (tesla and fresh) else None))
  # Suppress false-positive model road-edge blocks only when fresh CH affirmatively confirms that side's lane and permission.
  confirmed = permission if (tesla and fresh) else None
  if left_edge and published_allows(Action.CONFIRMED_OPEN, confirmed, 'Left'):
    left_edge = False
  if right_edge and published_allows(Action.CONFIRMED_OPEN, confirmed, 'Right'):
    right_edge = False
  DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob, left_edge, right_edge,
            not tesla or not fresh or permission.laneChangeLeftAllowed,
            not tesla or not fresh or permission.laneChangeRightAllowed,
            lane_change_speed_min=0. if tesla else LANE_CHANGE_SPEED_MIN,
            left_obstacle=tesla and fresh and permission.laneChangeLeftObstacle,
            right_obstacle=tesla and fresh and permission.laneChangeRightObstacle,
            left_turn_blocked=tesla and fresh and permission.laneTurnLeftBlocked,
            right_turn_blocked=tesla and fresh and permission.laneTurnRightBlocked,
            still_in_origin_lane=in_origin, suppress_lane_turn=suppress_lane_turn,
            left_blindspot_critical=tesla and fresh and permission.teslaLaneGate.blindSpotLevelLeft == 2,
            right_blindspot_critical=tesla and fresh and permission.teslaLaneGate.blindSpotLevelRight == 2)


class DesireHelperSP(DesireHelper):
  def __init__(self):
    super().__init__()
    self.lane_change_prob_seen = False
    self.still_in_origin_lane: bool | None = None
    self.origin_lane_centers: dict = {}
    self.left_origin_lane = False
    self.critical_abort_latch = False  # set by a level 2 blind-spot abort, held until the blinker goes off

  @property
  def recheck_time_max(self) -> float:
    if self.still_in_origin_lane is None:
      return LANE_CHANGE_RECHECK_TIME_MAX
    return LANE_CHANGE_RECHECK_TIME_MAX_GEOM if self.still_in_origin_lane else LANE_CHANGE_START_TIME

  @property
  def in_committed_lane_change(self) -> bool:
    """laneChangeStarting past LANE_CHANGE_START_TIME: finishes even if speed dips into the turn band (independent of
    the extended obstacle-recheck window so a low-speed dip never swaps an active lane change into a junction turn)."""
    return (self.lane_change_state == LaneChangeState.laneChangeStarting and
            self.lane_change_timer >= LANE_CHANGE_START_TIME)

  @property
  def in_abortable_lane_change(self) -> bool:
    """laneChangeStarting with mid-maneuver recheck enabled and before the point of no return."""
    return (self.lane_change_state == LaneChangeState.laneChangeStarting and
            self.alc.lane_change_recheck and
            self.lane_change_timer < self.recheck_time_max)

  def update(self, carstate, lateral_active, lane_change_prob, left_edge_detected=False, right_edge_detected=False,
             left_lane_allowed=True, right_lane_allowed=True, lane_change_speed_min=LANE_CHANGE_SPEED_MIN,
             left_obstacle=False, right_obstacle=False, left_turn_blocked=False, right_turn_blocked=False,
             still_in_origin_lane: bool | None = None, suppress_lane_turn: bool = False,
             left_blindspot_critical=False, right_blindspot_critical=False):
    self.still_in_origin_lane = still_in_origin_lane
    self.alc.update_params()
    self.lane_turn_controller.update_params()
    v_ego = carstate.vEgo
    one_blinker = carstate.leftBlinker != carstate.rightBlinker
    below_lane_change_speed = v_ego < lane_change_speed_min
    if not one_blinker:
      self.critical_abort_latch = False

    committed = (self.in_committed_lane_change and lateral_active and
                 self.lane_change_timer <= LANE_CHANGE_TIME_MAX and
                 self.alc.lane_change_set_timer != AutoLaneChangeMode.OFF)

    # Lane turn controller update
    self.lane_turn_controller.update_lane_turn(blindspot_left=carstate.leftBlindspot, blindspot_right=carstate.rightBlindspot,
                                               left_blinker=carstate.leftBlinker, right_blinker=carstate.rightBlinker, v_ego=v_ego,
                                               active=lateral_active and not committed and not suppress_lane_turn,
                                               steering_pressed=carstate.steeringPressed,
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
      if (self.lane_change_state == LaneChangeState.off and one_blinker and not self.prev_one_blinker and not below_lane_change_speed and
          not self.critical_abort_latch):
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
        obstacle_detected = ((left_obstacle and self.lane_change_direction == LaneChangeDirection.left) or
                             (right_obstacle and self.lane_change_direction == LaneChangeDirection.right))

        edge_detected = ((left_edge_detected and self.lane_change_direction == LaneChangeDirection.left) or
                         (right_edge_detected and self.lane_change_direction == LaneChangeDirection.right))

        self.alc.update_lane_change(blindspot_detected, edge_detected, carstate.brakePressed, torque_applied,
                                    obstacle_detected=obstacle_detected, direction=self.lane_change_direction)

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
        critical_blindspot = left_blindspot_critical if left else right_blindspot_critical
        if critical_blindspot:
          # Level 2 on the target side: return to the origin lane now, whatever the recheck switch or point of no return.
          self.lane_change_state = LaneChangeState.off
          self.lane_change_direction = LaneChangeDirection.none
          self.lane_change_timer = 0.0
          self.lane_change_prob_seen = False
          self.critical_abort_latch = True
        elif self.alc.lane_change_recheck and blocked and abortable:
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
