"""Bottom HUD line: which driving model produced the frames (phone NPU or the local model) and its frame rate.

Replaces the phone NPU icon. The rate comes from modeld's own frameDropPerc, not from UI receive counts: the UI SubMaster
updates at 20 FPS on C3XL, so it conflates the 20 Hz modelV2 stream and would undercount."""
import time
from collections import deque

import pyray as rl

from openpilot.selfdrive.ui.onroad.hud_renderer import COLORS
from openpilot.selfdrive.ui.sunnypilot.model_info import carrying_model
from openpilot.selfdrive.ui.sunnypilot.onroad.developer_ui import get_bottom_dev_ui_offset
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.modeld_v2.constants import ModelConstants
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached

PHONE_HOLD_S = 1.0  # keep the phone label across short Wi-Fi / timeout jitter while SourceBlender transitions
SHARE_WINDOW_S = 2.0  # phone share of the sampled frames over this window scales the model rate to the phone rate
NAME_REFRESH_S = 5.0  # the local model only changes offroad: a slow refresh, never a per-frame Params read
FONT_SIZE = 36


def model_fps(frame_drop_perc: float) -> float:
  """Frames modeld published per second: the camera rate minus modeld's filtered drop share."""
  drop = min(max(frame_drop_perc, 0.0), 100.0) if frame_drop_perc == frame_drop_perc else 0.0  # NaN reads as no drop
  return ModelConstants.MODEL_FREQ * (1.0 - drop / 100.0)


def phone_share(samples, now: float, window_s: float = SHARE_WINDOW_S) -> float:
  """Share of the (time, big) samples inside the window that came from the phone; 0 with no samples."""
  recent = [big for t, big in samples if 0.0 <= now - t <= window_s]
  return sum(recent) / len(recent) if recent else 0.0


def status_text(phone: bool, navigation: bool, local_name: str | None, fps: float) -> str:
  name = (tr("Phone NPU") + (f" · {tr('Navigation')}" if navigation else "")) if phone else (local_name or "-")
  return f"{name} · {fps:.0f} FPS"


class ModelStatusRenderer:
  def __init__(self):
    self._started_frame = -1
    self._last_phone_t: float | None = None
    self._samples: deque = deque(maxlen=int(SHARE_WINDOW_S * ModelConstants.MODEL_FREQ * 2))
    self._last_frame_id = -1
    self._local_name: str | None = None
    self._name_t = -NAME_REFRESH_S
    self._font = gui_app.font(FontWeight.SEMI_BOLD)

  def _reset(self) -> None:
    self._last_phone_t = None
    self._samples.clear()
    self._last_frame_id = -1

  def render(self, rect: rl.Rectangle) -> None:
    if not ui_state.started:
      self._reset()
      return
    if self._started_frame != ui_state.started_frame:
      self._started_frame = ui_state.started_frame
      self._reset()
    sm = ui_state.sm
    if not (sm.alive['modelV2'] and sm.valid['modelV2'] and sm.recv_frame['modelV2'] >= ui_state.started_frame):
      self._last_phone_t = None
      return
    now = time.monotonic()
    model = sm['modelV2']
    if model.frameId != self._last_frame_id:
      self._last_frame_id = model.frameId
      self._samples.append((now, bool(model.big)))
      if model.big:
        self._last_phone_t = now
    phone = self._last_phone_t is not None and 0.0 <= now - self._last_phone_t <= PHONE_HOLD_S
    if now - self._name_t >= NAME_REFRESH_S:
      self._name_t = now
      self._local_name = carrying_model()[2]
    fps = model_fps(model.frameDropPerc)
    if phone:
      fps *= phone_share(self._samples, now)
    navigation = phone and sm.valid['modelDataV2SP'] and sm['modelDataV2SP'].navigationModel
    text = status_text(phone, navigation, self._local_name, fps)
    size = measure_text_cached(self._font, text, FONT_SIZE)
    x, y = rect.x + 30, rect.y + rect.height - size.y - 60 - get_bottom_dev_ui_offset()
    rl.draw_rectangle_rounded(rl.Rectangle(x - 12, y - 6, size.x + 24, size.y + 12), 0.4, 8, COLORS.BLACK_TRANSLUCENT)
    rl.draw_text_ex(self._font, text, rl.Vector2(x, y), FONT_SIZE, 0, COLORS.ENGAGED if phone else COLORS.WHITE)


_renderer: ModelStatusRenderer | None = None


def draw_model_status(rect: rl.Rectangle) -> None:
  """The HUD hook; the renderer is built on first draw, after the window (and its fonts) exist."""
  global _renderer
  if _renderer is None:
    _renderer = ModelStatusRenderer()
  _renderer.render(rect)
