import raylib_nb as rl
from openpilot.system.ui.lib.application import font_fallback, get_font_scale

_cache: dict[int, rl.Vector2] = {}


def measure_text_cached(font: rl.Font, text: str, font_size: int, spacing: float = 0) -> rl.Vector2:
  """Caches text measurements to avoid redundant calculations."""
  font = font_fallback(font, text)
  spacing = round(spacing, 4)
  key = hash((font.texture.id, text, font_size, spacing))
  if key in _cache:
    return _cache[key]

  result = rl.measure_text_ex(font, text, font_size * get_font_scale(), spacing)  # noqa: TID251

  _cache[key] = result
  return result
