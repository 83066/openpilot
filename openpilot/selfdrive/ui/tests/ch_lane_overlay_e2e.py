"""Offline bus 1 CH CAN 0x239 / 0x5D9 -> TeslaCardAdapter -> msgq carStateSP -> UI SubMaster -> raylib render -> pixels.

Checks the drawn 3-lane card (green changeable / grey blocked dividers, lead block), the model lane-line styles, and that
the overlay disappears (stock look) once 0x239 and 0x5D9 go stale. No vehicle or radio I/O. Needs a display (Xvfb).
A plain raylib window with raylib's built-in font stands in for gui_app.init_window, which needs the git-lfs Inter / CJK
fonts.

xvfb-run -s "-screen 0 2160x1080x24" python -m openpilot.selfdrive.ui.tests.ch_lane_overlay_e2e [out.png]
"""
import os
import sys
import time
from types import SimpleNamespace

os.environ.setdefault("SCALE", "1")

import pyray as rl

from openpilot.cereal import messaging
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.ui.sunnypilot.onroad import ch_lane_overlay as overlay
from openpilot.selfdrive.ui.sunnypilot.onroad.lane_change_status import draw_lane_change_status
from openpilot.selfdrive.ui.sunnypilot.onroad.model_renderer import ModelRendererSP
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.car.tesla.tests.test_ch_can import CH, lane_frame, make_adapter
from openpilot.system.ui.lib.application import gui_app

BASE = 50_000_000_000
MS = 1_000_000
REAL_0x239 = bytes.fromhex("52225b7e7b7dfab0")  # HW4 capture: right lane only, width raw 5 (3.56 m), view range 34 m


def mux4(lead_m=0.0, second_m=0.0, left_m=0.0, right_m=0.0, vx=None):
  raw = lambda m: int(round(m / 0.0625))  # noqa: E731
  vx_raw = int(round((vx + 51.1) / 0.1)) if vx is not None else 0
  value = 4 | raw(lead_m) << 4 | raw(second_m) << 16 | raw(left_m) << 28 | raw(right_m) << 40 | vx_raw << 52
  return (0x5D9, value.to_bytes(8, "little"), CH)


def near(pixel, rgb, tol=40):
  return all(abs(int(a) - b) <= tol for a, b in zip((pixel.r, pixel.g, pixel.b), rgb, strict=True))


def main(out_path: str) -> None:
  with OpenpilotPrefix():
    adapter = make_adapter()
    pm = messaging.PubMaster(["carState", "carStateSP"])
    sm = messaging.SubMaster(["carState", "carStateSP"])
    ui_state.sm, ui_state.started_frame = sm, 0
    ui_state.CP = SimpleNamespace(brand="tesla")

    def publish(now_ns, blind_left=False, seconds=1.2):
      deadline = time.monotonic() + seconds
      while time.monotonic() < deadline:
        cs = messaging.new_message("carState", valid=True)
        cs.carState.leftBlindspot = blind_left
        msg = messaging.new_message("carStateSP", valid=True)
        adapter.publish_state(msg.carStateSP, now_ns)
        pm.send("carState", cs)
        pm.send("carStateSP", msg)
        time.sleep(0.01)
        sm.update(0)
      assert sm.all_checks(["carStateSP"]), "carStateSP not fresh over msgq"

    rl.init_window(2160, 1080, "ch_lane_overlay_e2e")
    font = rl.get_font_default()
    gui_app.font = lambda *_: font
    rect = rl.Rectangle(0, 0, 2160, 1080)
    renderer = overlay.ChLaneOverlayRenderer()
    card = renderer.card_rect(rect)
    pad, col_w = renderer.PAD, (card.width - 2 * renderer.PAD) / 3
    left_div, right_div, sample_y = int(card.x + pad + col_w), int(card.x + pad + 2 * col_w), int(card.y + pad + 12)

    def frame(path=None):
      rl.begin_drawing()
      rl.clear_background(rl.BLACK)
      renderer.render(rect)
      draw_lane_change_status(rect)
      # Read the current frame before the window swaps its back buffer.
      rl.rl_draw_render_batch_active()
      image = rl.load_image_from_screen()
      rl.end_drawing()
      if path:
        rl.export_image(image, path)
      return image

    model = object.__new__(ModelRendererSP)
    model._ch_styles_frame, model._ch_styles = -1, None

    # 1) Real 0x239 (right lane only), 0x247 allows both sides, 0x5D9 lead 16.5 m closing at 2.3 m/s, 2nd lead 24 m.
    adapter.observe_can([(BASE, [(0x239, REAL_0x239, CH), lane_frame(10), mux4(16.5, 24.0, 45.0, 0.0, vx=-2.3)])])
    publish(BASE)
    gate = sm["carStateSP"].teslaLaneGate
    assert gate.lanesFresh and gate.rightLaneExists and not gate.leftLaneExists and gate.carLogMux4Fresh, gate
    styles = model._get_ch_lane_styles()  # before the PNG export, which can outlast carStateSP's 0.5 s UI freshness
    assert [rgb for _, rgb in styles] == [overlay.OUTER_OFF, overlay.GREY, overlay.GREEN, overlay.OUTER_ON], styles
    image = frame(out_path)
    left, right = rl.get_image_color(image, left_div, sample_y), rl.get_image_color(image, right_div, sample_y)
    assert near(left, overlay.GREY) and near(right, overlay.GREEN), (left, right)
    rl.unload_image(image)

    # C3XL renders at 20 FPS: the 100 Hz carStateSP then fails SubMaster's frequency check, yet the overlay must stay.
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
      for _ in range(5):
        msg = messaging.new_message("carStateSP", valid=True)
        adapter.publish_state(msg.carStateSP, BASE)
        pm.send("carStateSP", msg)
        pm.send("carState", messaging.new_message("carState", valid=True))
        time.sleep(0.01)
      sm.update(0)
      if not sm.all_checks(["carStateSP"]):
        break
    assert not sm.all_checks(["carStateSP"]) and sm.valid["carStateSP"] and sm.alive["carStateSP"], "not a 20 FPS UI condition"
    assert overlay.lane_line_styles(sm, True, 0) is not None and overlay.build_lane_strip_state(sm, True, 0) is not None

    # 2) Both lanes, left blind spot: left divider turns grey, right stays green.
    both = bytes((REAL_0x239[0] | 1,)) + REAL_0x239[1:]
    adapter.observe_can([(BASE + 100 * MS, [(0x239, both, CH), lane_frame(10)])])
    publish(BASE + 100 * MS, blind_left=True)
    image = frame()
    left, right = rl.get_image_color(image, left_div, sample_y), rl.get_image_color(image, right_div, sample_y)
    assert near(left, overlay.GREY) and near(right, overlay.GREEN), (left, right)
    rl.unload_image(image)
    publish(BASE + 100 * MS)
    image = frame()
    assert near(rl.get_image_color(image, left_div, sample_y), overlay.GREEN)
    rl.unload_image(image)

    # 2b) Solid line / AP inactive: right line marking type (requestStatus=16) turns right grey, AP inactive (4) turns both grey.
    adapter.observe_can([(BASE + 120 * MS, [(0x239, both, CH), lane_frame(10, 16)])])
    publish(BASE + 120 * MS)
    image = frame()
    left, right = rl.get_image_color(image, left_div, sample_y), rl.get_image_color(image, right_div, sample_y)
    assert near(left, overlay.GREEN) and near(right, overlay.GREY), (left, right)
    rl.unload_image(image)
    adapter.observe_can([(BASE + 140 * MS, [(0x239, both, CH), lane_frame(4)])])
    publish(BASE + 140 * MS)
    image = frame()
    left, right = rl.get_image_color(image, left_div, sample_y), rl.get_image_color(image, right_div, sample_y)
    assert near(left, overlay.GREY) and near(right, overlay.GREY), (left, right)
    rl.unload_image(image)

    # 3) 0x239 stale (> 750 ms), 0x5D9 still fresh: card stays for targets, both dividers grey, model lines back to stock.
    publish(BASE + 900 * MS)
    image = frame()
    left, right = rl.get_image_color(image, left_div, sample_y), rl.get_image_color(image, right_div, sample_y)
    assert near(left, overlay.GREY) and near(right, overlay.GREY), (left, right)
    assert model._get_ch_lane_styles() is None
    rl.unload_image(image)

    # 4) 0x5D9 stale too (> 2.5 s): nothing is drawn.
    publish(BASE + 2_700 * MS)
    image = frame()
    assert all(near(rl.get_image_color(image, x, y), (0, 0, 0), 2)
               for x in range(int(card.x), int(card.x + card.width), 7) for y in range(int(card.y), int(card.y + card.height), 7))
    rl.unload_image(image)
    rl.close_window()
  print("CH_LANE_OVERLAY_E2E_OK", out_path)


if __name__ == "__main__":
  main(sys.argv[1] if len(sys.argv) > 1 else "ch_lane_overlay_e2e.png")
