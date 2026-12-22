from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from openpilot.selfdrive.ui.mici.onroad import hud_renderer as hr


class _FakeFilter:
  def __init__(self, x=1.0):
    self.x = x

  def update(self, val):
    self.x = float(val)
    return self.x


class TestHudRendererSetSpeed(unittest.TestCase):
  def _make_hud(self):
    hud = object.__new__(hr.HudRenderer)
    hud.is_cruise_set = True
    hud.set_speed = 80.0
    hud._set_speed_changed_time = 10.0
    hud._set_speed_alpha = 0.0
    hud._set_speed_alpha_filter = _FakeFilter(1.0)
    hud._font_display = "display"
    hud._font_semi_bold = "semi_bold"
    return hud

  def _run_draw(self, raylib_major: int):
    hud = self._make_hud()
    fake_rl = SimpleNamespace(
      RAYLIB_VERSION_MAJOR=raylib_major,
      BLANK="BLANK",
      Vector2=lambda x, y: ("vec2", x, y),
      Color=lambda r, g, b, a: ("color", r, g, b, a),
      get_time=lambda: 10.5,
      draw_circle_gradient=Mock(),
      draw_text_ex=Mock(),
    )
    rect = SimpleNamespace(x=92.0, y=0.0, width=444.0, height=240.0)
    fake_status_fade = SimpleNamespace(weight=lambda *_: 0.0)
    with patch.object(hr, "rl", fake_rl), \
         patch.object(hr, "status_fade", fake_status_fade), \
         patch.object(hr, "ui_state", SimpleNamespace(is_metric=True)), \
         patch.object(hr, "tr", lambda s: "最大" if s == "MAX" else s):
      hud._draw_set_speed(rect)
    return fake_rl

  def test_draw_set_speed_raylib5_uses_int_center(self):
    fake_rl = self._run_draw(raylib_major=5)
    fake_rl.draw_circle_gradient.assert_called_once_with(
      173, 81, 81, ("color", 0, 0, 0, 127), "BLANK"
    )
    self.assertEqual(fake_rl.draw_text_ex.call_count, 2)

  def test_draw_set_speed_raylib6_uses_vector2_center(self):
    fake_rl = self._run_draw(raylib_major=6)
    fake_rl.draw_circle_gradient.assert_called_once_with(
      ("vec2", 173.0, 81.0), 81, ("color", 0, 0, 0, 127), "BLANK"
    )
    self.assertEqual(fake_rl.draw_text_ex.call_count, 2)


if __name__ == "__main__":
  unittest.main()
