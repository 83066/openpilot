import raylib_nb as rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight, get_font_scale
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.confirm_dialog import alert_dialog, ConfirmDialog
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.label import Label


class SetupWidget(Widget):
  def __init__(self):
    super().__init__()
    self._open_settings_callback = None
    self._always_offroad_btn = Button("", self._handle_always_offroad, button_style=ButtonStyle.DANGER, border_radius=40)
    self._always_offroad_prompt_label = Label("点击进入", font_size=60, font_weight=FontWeight.MEDIUM)
    self._always_offroad_mode_label = Label("", font_size=75, font_weight=FontWeight.BOLD)
    self._open_settings_btn = Button(lambda: tr("Open"), lambda: self._open_settings_callback() if self._open_settings_callback else None,
                                     button_style=ButtonStyle.PRIMARY)
    self._firehose_label = Label(lambda: tr("Firehose Mode"), font_weight=FontWeight.MEDIUM, font_size=64)
    self._fire_icon = gui_app.texture("icons/fire.png", 64, 64)

  def set_open_settings_callback(self, callback):
    self._open_settings_callback = callback

  def _render(self, rect: rl.Rectangle):
    if not ui_state.prime_state.is_paired():
      self._render_registration(rect)
    else:
      self._render_firehose_prompt(rect)

  def _render_registration(self, rect: rl.Rectangle):
    """Render the Always Offroad mode switch on the setup card."""

    rl.draw_rectangle_rounded(rl.Rectangle(rect.x, rect.y, rect.width, rect.height), 0.03, 20, rl.Color(51, 51, 51, 255))

    x = rect.x + 80
    w = rect.width - 160
    always_offroad = ui_state.params.get_bool("OffroadMode")
    self._always_offroad_mode_label.set_text("行驶模式" if always_offroad else "设置模式")
    self._always_offroad_btn.set_button_style(ButtonStyle.PRIMARY if always_offroad else ButtonStyle.DANGER)

    button_rect = rl.Rectangle(x, rect.y + 80, w, max(0, rect.height - 160))
    self._always_offroad_btn.render(button_rect)

    # Match the title/description spacing used by the Prime card.
    text_block_height = 230
    text_y = button_rect.y + (button_rect.height - text_block_height) / 2
    self._always_offroad_prompt_label.render(rl.Rectangle(x, text_y, w, 90))
    self._always_offroad_mode_label.render(rl.Rectangle(x, text_y + 140, w, 90))

  def _render_firehose_prompt(self, rect: rl.Rectangle):
    """Render firehose prompt widget."""

    rl.draw_rectangle_rounded(rl.Rectangle(rect.x, rect.y, rect.width, 500), 0.04, 20, rl.Color(51, 51, 51, 255))

    # Content margins (56, 40, 56, 40)
    x = rect.x + 56
    y = rect.y + 40
    w = rect.width - 112
    spacing = 42

    # Title with fire emojis
    self._firehose_label.render(rl.Rectangle(rect.x, y, rect.width, 64))
    rl.draw_texture_ex(self._fire_icon, rl.Vector2(x, y), 0.0, 1.0, rl.WHITE)
    rl.draw_texture_ex(self._fire_icon, rl.Vector2(x + w - 64, y), 0.0, 1.0, rl.WHITE)
    y += 64 + spacing

    # Description
    desc_font = gui_app.font(FontWeight.NORMAL)
    desc_text = tr("Maximize your training data uploads to improve openpilot's driving models.")
    wrapped_desc = wrap_text(desc_font, desc_text, 40, int(w))

    for line in wrapped_desc:
      rl.draw_text_ex(desc_font, line, rl.Vector2(x, y), 40, 0, rl.WHITE)
      y += 40 * get_font_scale()

    y += spacing

    # Open button
    button_height = 48 + 64  # font size + padding
    button_rect = rl.Rectangle(x, y, w, button_height)
    self._open_settings_btn.render(button_rect)

  @staticmethod
  def _handle_always_offroad():
    if ui_state.engaged:
      gui_app.push_widget(alert_dialog(tr("Disengage to Enter Always Offroad Mode")))
      return

    offroad_mode = ui_state.params.get_bool("OffroadMode")
    prompt = tr("Are you sure you want to exit Always Offroad mode?") if offroad_mode else \
             tr("Are you sure you want to enter Always Offroad mode?")

    def set_always_offroad(result: int):
      if result == DialogResult.CONFIRM and not ui_state.engaged:
        ui_state.params.put_bool("OffroadMode", not offroad_mode)

    gui_app.push_widget(ConfirmDialog(prompt, tr("Confirm"), callback=set_always_offroad))
