"""Telemetry strings (e.g. 6-decimal GPS) change every frame; the text caches must stay bounded on long drives."""
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.system.ui.lib import text_measure, wrap_text


def test_text_caches_are_bounded():
  font = SimpleNamespace(texture=SimpleNamespace(id=1))
  with patch.object(text_measure, 'font_fallback', side_effect=lambda f: f), \
       patch.object(text_measure.rl, 'measure_text_ex', return_value=SimpleNamespace(x=10.0, y=10.0)), \
       patch.object(wrap_text, 'font_fallback', side_effect=lambda f: f):
    text_measure._cache.clear()
    wrap_text._cache.clear()
    for i in range(3 * text_measure._CACHE_MAX):
      line = f"CH GPS: {31 + i * 1e-6:.6f},121.000000"
      assert text_measure.measure_text_cached(font, line, 72).x == 10.0
      assert wrap_text.wrap_text(font, line, 72, 1000) == [line]
      assert len(text_measure._cache) <= text_measure._CACHE_MAX
      assert len(wrap_text._cache) <= wrap_text._CACHE_MAX
