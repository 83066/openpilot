"""Tesla CH veto of a phone big-model frame that steers into a CH-blocked side.

modeld passes ChBigGate.frame(...) to select_frame as reject_big. select_frame calls it after BigReplyLatch.wait_for has
accepted this frame's reply and before a rejection clears the latch's navigation flags, so the nav_active it records is
this frame's real phone navigation state; Blendful reads it there instead of the cleared latch.
"""
from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import lane_change_block_category
from openpilot.sunnypilot.selfdrive.controls.lib.nav_lane_change import category_probs

ENTER_PROB, RELEASE_PROB = 0.6, 0.4
LaneChangeDirection = log.LaneChangeDirection
SIDES = ("Left", "Right")


def ch_blocked_sides(sp_fresh: bool, sp_state, DH, v_ego: float, desire) -> tuple[tuple[bool, bool], object]:
  """modeld's ChBigGate.frame inputs from the DesireHelper state before this frame's update: ((left, right) blocked,
  teslaLaneGate to classify them or None for the strict turn-band / lane-change veto)."""
  in_turn_band = DH.lane_turn_controller.in_turn_band(v_ego)
  if DH.lane_change_state == log.LaneChangeState.laneChangeStarting and (DH.in_committed_lane_change or not in_turn_band):
    # Past the point of no return (or with recheck off) the active side is finished, never vetoed back to the local model;
    # the opposite side stays guarded. Committed lane changes also win if speed dips into the turn band mid-maneuver.
    committed = LaneChangeDirection.none if DH.in_abortable_lane_change else DH.lane_change_direction
    return (sp_fresh and sp_state.laneChangeLeftObstacle and committed != LaneChangeDirection.left,
            sp_fresh and sp_state.laneChangeRightObstacle and committed != LaneChangeDirection.right), None
  if in_turn_band:
    return (sp_fresh and sp_state.laneTurnLeftBlocked and desire != log.Desire.turnLeft,
            sp_fresh and sp_state.laneTurnRightBlocked and desire != log.Desire.turnRight), None
  return (sp_fresh and not sp_state.laneChangeLeftAllowed, sp_fresh and not sp_state.laneChangeRightAllowed), \
    (sp_state.teslaLaneGate if sp_fresh else None)


def ch_obstacle_avoid(gate) -> bool:
  """Tesla CH reports an active side-obstacle offset (visual-debug offset side, or a planner offset >= 0.15 m); gate may be None."""
  return bool(gate is not None and gate.chEnabled and
              ((gate.visualDebugFresh and gate.offsetSide != 0) or
               (gate.status2Fresh and abs(gate.ppOffsetDesiredM) >= 0.15)))


class ChBigGate:
  def __init__(self):
    self.latched = [False, False]  # per-side probability rejection (left, right)
    self.nav_active = False  # this frame's accepted phone navigation-active flag; False until select_frame evaluates
    self._pending = None  # this frame's inputs until select_frame evaluates a big output

  def frame(self, blocked, blinkers, nav_active, gate=None):
    """blocked / blinkers: (left, right). nav_active() reads the latch's navigation-active flag for this frame.
    gate: the fresh teslaLaneGate to classify blockers (above the turn band, no lane change in progress); None keeps the
    strict turn-band / lane-change veto. Returns select_frame's reject_big."""
    if self._pending is not None:  # the last frame had no big output to evaluate
      self.latched = [False, False]
    self._pending = (blocked, blinkers, nav_active, gate)
    self.nav_active = False
    return self._reject

  def _reject(self, big_out) -> bool:
    blocked, blinkers, nav_active, gate = self._pending
    self._pending = None
    self.nav_active = nav_active()
    probs = category_probs(big_out) if self.nav_active and any(blocked) else None
    reject = False
    for i, side in enumerate(SIDES):
      if not blocked[i]:
        self.latched[i] = False
        continue
      category = "obstacle" if gate is None else lane_change_block_category(gate, side)
      # Only a physical obstacle vetoes the driver's own blinker; a solid line or missing lane does not.
      reject |= category == "obstacle" and bool(blinkers[i])
      if probs is None:
        self.latched[i] = False
        continue
      # Obstacle: any intent; solid line: lane change or keep; no lane, slow target, permission: lane change only.
      kinds = ("all",) if category == "obstacle" else ("lane_change", "keep") if category == "solid_line" else ("lane_change",)
      prob = max(max(probs[kind][i]) for kind in kinds)
      if gate is None:
        self.latched[i] = False
        reject |= prob > ENTER_PROB
      else:
        self.latched[i] = prob >= RELEASE_PROB if self.latched[i] else prob > ENTER_PROB
        reject |= self.latched[i]
    return reject
