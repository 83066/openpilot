import math

from openpilot.selfdrive.ui.sunnypilot.onroad import model_status as ms


def test_model_fps_from_frame_drop():
  assert ms.model_fps(0.0) == 20.0
  assert ms.model_fps(25.0) == 15.0
  assert ms.model_fps(-5.0) == 20.0 and ms.model_fps(150.0) == 0.0
  assert ms.model_fps(math.nan) == 20.0


def test_phone_share_window():
  samples = [(0.0, True), (1.5, True), (2.0, False), (3.0, True)]
  assert ms.phone_share(samples, 3.0) == 2 / 3  # 0.0 is outside the 2 s window
  assert ms.phone_share([], 3.0) == 0.0
  assert ms.phone_share([(5.0, True)], 3.0) == 0.0  # a sample from the future (clock reset) never counts


def test_status_text():
  assert ms.status_text(False, False, "Local Model", 19.6) == "Local Model · 20 FPS"
  assert ms.status_text(False, False, None, 0.0) == "- · 0 FPS"
  assert ms.status_text(True, False, "Local Model", 16.2) == "Phone NPU · 16 FPS"
  assert ms.status_text(True, True, "Local Model", 18.0) == "Phone NPU · Navigation · 18 FPS"
