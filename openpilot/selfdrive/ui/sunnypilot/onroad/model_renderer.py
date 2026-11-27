"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np
import pyray as rl

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.ui.sunnypilot.onroad.blendful import BlendfulRenderer
from openpilot.selfdrive.ui.sunnypilot.onroad.ch_lane_overlay import lane_line_alpha, lane_line_styles
from openpilot.selfdrive.ui.sunnypilot.onroad.chevron_metrics import ChevronMetrics
from openpilot.selfdrive.ui.sunnypilot.onroad.rainbow_path import RainbowPath
from openpilot.selfdrive.ui.sunnypilot.ui_state import UIStateSP
from openpilot.system.ui.lib.application import gui_app


class ModelRendererSP:
  def __init__(self):
    self.rainbow_path = RainbowPath()
    self.chevron_metrics = ChevronMetrics()
    self.blendful = BlendfulRenderer(readout=False)
    self._width_filter = FirstOrderFilter(0.9, 0.1, 1 / gui_app.target_fps)
    self._ch_styles_frame = -1
    self._ch_styles = None

  @property
  def _lateral_active(self) -> bool:
    return UIStateSP.lateral_active(ui_state)

  def _get_path_half_width(self) -> float:
    target = 0.9 if self._lateral_active else 0.40
    return self._width_filter.update(target)

  def _get_ch_lane_styles(self):
    """Tesla CH 0x239 lane-line styles, computed once per SubMaster frame; None keeps the stock look."""
    sm = ui_state.sm
    if self._ch_styles_frame != sm.frame:
      self._ch_styles_frame = sm.frame
      is_tesla = ui_state.CP is not None and ui_state.CP.brand == 'tesla'
      self._ch_styles = lane_line_styles(sm, is_tesla, ui_state.started_frame)
    return self._ch_styles

  def _lane_line_width(self, i: int, prob: float) -> float:
    styles = self._get_ch_lane_styles()
    return (styles[i][0] if styles else 0.025) * prob

  def _lane_line_color(self, i: int, prob: float) -> rl.Color:
    styles = self._get_ch_lane_styles()
    if styles is None:
      return rl.Color(255, 255, 255, int(np.clip(prob, 0.0, 0.7) * 255))
    r, g, b = styles[i][1]
    return rl.Color(r, g, b, lane_line_alpha(prob))
