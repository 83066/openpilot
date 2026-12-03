"""selfdrived preLaneChange verdict for Tesla CH, and the blocked-alert category events.py reads."""
from openpilot.sunnypilot.selfdrive.car.tesla.ch_lane_gate import (SELFDRIVED_SP_FRESH_NS, Action, lane_change_block_category,
                                                                    published_allows)

_block_category: str | None = None


def set_block_category(category: str | None) -> None:
  global _block_category
  _block_category = category


def block_category() -> str | None:
  """Category of the CH blocker behind laneChangeBlocked; None means a plain blind-spot alert."""
  return _block_category


def pre_lane_change_verdict(brand: str, cs_sp, car_state_ns: int, car_state_sp_ns: int, is_left: bool, is_right: bool,
                            left_blindspot: bool, right_blindspot: bool, left_edge_block: bool,
                            right_edge_block: bool) -> tuple[str, str | None]:
  """(verdict, block category) for preLaneChange. verdict: blindspot > ch_blocked > edge_blocked > pre_left/pre_right.
  carStateSP counts only on Tesla and within SELFDRIVED_SP_FRESH_NS of carState."""
  if not (brand == 'tesla' and cs_sp is not None and 0 <= car_state_ns - car_state_sp_ns <= SELFDRIVED_SP_FRESH_NS):
    cs_sp = None
  side = 'Left' if is_left else 'Right' if is_right else None
  if (left_blindspot and is_left) or (right_blindspot and is_right):
    return 'blindspot', None
  if cs_sp is not None and side is not None and not (cs_sp.laneChangeLeftAllowed if is_left else cs_sp.laneChangeRightAllowed):
    return 'ch_blocked', lane_change_block_category(cs_sp.teslaLaneGate, side) or "permission"
  if (left_edge_block and is_left and not published_allows(Action.CONFIRMED_OPEN, cs_sp, 'Left')) or \
     (right_edge_block and is_right and not published_allows(Action.CONFIRMED_OPEN, cs_sp, 'Right')):
    return 'edge_blocked', None
  return ('pre_left' if is_left else 'pre_right'), None
