import subprocess
import threading
import raylib_nb as rl
from enum import IntEnum
from collections.abc import Callable

from openpilot.common.time_helpers import system_time_valid
from openpilot.selfdrive.ui.mici.layouts.settings.device.device_layout import EngagedConfirmationButton
from openpilot.selfdrive.ui.mici.widgets.info import InfoLayoutMici
from openpilot.selfdrive.ui.mici.widgets.button import BigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, MousePos
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets.scroller import NavScroller

UPDATER_TIMEOUT = 10.0  # seconds to wait for updater to respond


def _split_description(desc: str) -> tuple[str, str, str, str] | None:
  # UpdaterCurrentDescription/UpdaterNewDescription format: "version / branch / commit / date"
  parts = [p.strip() for p in desc.split(" / ")]
  if len(parts) != 4:
    return None
  version, branch, commit, date = parts
  return version, branch, commit, date


class UpdaterState(IntEnum):
  IDLE = 0
  WAITING_FOR_UPDATER = 1
  UPDATER_RESPONDING = 2


class SoftwareInfoLayoutMici(InfoLayoutMici):
  def __init__(self):
    super().__init__("当前版本", "", "当前分支", "")

  def _update_state(self):
    super()._update_state()

    desc = _split_description(ui_state.params.get("UpdaterCurrentDescription") or "")
    if desc is not None:
      version, branch, commit, date = desc
      self.subtext1.set_text(f"{version} ({date})")
      self.subtext2.set_text(f"{branch} ({commit})")
    else:
      self.subtext1.set_text(ui_state.params.get("Version") or "N/A")
      self.subtext2.set_text(ui_state.params.get("GitBranch") or "N/A")


class CheckUpdateButton(BigButton):
  UPDATER_PROC = "openpilot.system.updated.updated"
  CHECK_FOR_UPDATE = "SIGUSR1"
  DOWNLOAD_UPDATE = "SIGHUP"

  def __init__(self):
    self._txt_update_icon = gui_app.texture("icons_mici/settings/device/update.png", 64, 75)
    self._txt_up_to_date_icon = gui_app.texture("icons_mici/settings/device/up_to_date.png", 64, 64)
    super().__init__("检查更新", "", self._txt_update_icon)

    self._waiting_for_updater_t: float | None = None
    self._hide_value_t: float | None = None
    self._state: UpdaterState = UpdaterState.IDLE

    ui_state.add_offroad_transition_callback(self.offroad_transition)

  def offroad_transition(self):
    self._state = UpdaterState.IDLE
    self.set_rotate_icon(False)
    if ui_state.is_offroad():
      self.set_enabled(True)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)

    if not system_time_valid():
      dlg = BigDialog("", tr("Please connect to Wi-Fi to update."))
      gui_app.push_widget(dlg)
      return

    self._signal_updater(self.DOWNLOAD_UPDATE if self.get_value() == "下载更新" else self.CHECK_FOR_UPDATE)

  def check_for_update(self):
    self._signal_updater(self.CHECK_FOR_UPDATE)

  def _signal_updater(self, sig: str):
    if ui_state.started or self._state != UpdaterState.IDLE:
      return
    self._last_check = ui_state.params.get("LastUpdateTime")
    self._last_failures = ui_state.params.get("UpdateFailedCount") or 0
    self._waiting_for_updater_t = rl.get_time()
    self.set_enabled(False)
    self._state = UpdaterState.WAITING_FOR_UPDATER
    self._hide_value_t = None
    self.set_value("")
    self.set_icon(self._txt_update_icon)

    def run():
      subprocess.run(["pkill", "-" + sig, "-f", "^" + self.UPDATER_PROC.replace(".", r"\.") + "$"], check=False)

    threading.Thread(target=run, daemon=True).start()

  def set_value(self, value: str):
    super().set_value(value)
    if value:
      self.set_text("")
    else:
      self.set_text("检查更新")

  def _update_state(self):
    super()._update_state()

    if ui_state.started:
      self._state = UpdaterState.IDLE
      self.set_rotate_icon(False)
      self.set_enabled(False)
      return

    updater_state = ui_state.params.get("UpdaterState") or ""
    failed_count = ui_state.params.get("UpdateFailedCount") or 0
    failed = int(failed_count) > 0

    now = rl.get_time()
    # Show background work even if the menu was opened after the request.
    if updater_state in ("", "idle"):
      self._expired_state = None
    elif self._state == UpdaterState.IDLE and updater_state != getattr(self, "_expired_state", None):
      self._waiting_for_updater_t = now
      self._state = UpdaterState.UPDATER_RESPONDING
      self.set_enabled(False)
    if self._state != UpdaterState.IDLE:
      elapsed = now - self._waiting_for_updater_t
      busy = updater_state not in ("", "idle")
      if busy:
        self._state = UpdaterState.UPDATER_RESPONDING
      completed = updater_state == "idle" and (
        self._state == UpdaterState.UPDATER_RESPONDING or
        ui_state.params.get("LastUpdateTime") != self._last_check or failed_count != self._last_failures)
      limit = (35 if updater_state == "checking..." else 1500) if busy else UPDATER_TIMEOUT
      if not completed and elapsed < limit:
        self.set_rotate_icon(True)
        labels = {"checking...": "正在检查", "downloading...": "下载中", "finalizing update...": "正在准备安装"}
        value = labels.get(updater_state, updater_state) if busy else "正在检查"
        if self.get_value() != value:
          self.set_value(value)
        return
      self.set_rotate_icon(False)
      self.set_enabled(True)
      self._state = UpdaterState.IDLE
      self._hide_value_t = now
      if not completed:
        self._expired_state = updater_state
        self.set_value("更新超时，请重试" if busy else "更新器无响应")
        return
      if not failed and not ui_state.params.get_bool("UpdaterFetchAvailable"):
        self.set_value("已是最新")
        self.set_icon(self._txt_up_to_date_icon)

    if self._state == UpdaterState.IDLE:
      if failed:
        self.set_enabled(True)  # allow retry when failure came from updater param
        if self.get_value() != "更新失败":
          self.set_value("更新失败")

      elif ui_state.params.get_bool("UpdaterFetchAvailable"):
        self.set_enabled(True)
        if self.get_value() != "下载更新":
          self.set_value("下载更新")

      elif self._hide_value_t is not None:
        self.set_enabled(True)

        # Hide previous text after short amount of time (up to date or failed)
        if rl.get_time() - self._hide_value_t > 3.0:
          self._hide_value_t = None
          self.set_value("")
          self.set_icon(self._txt_update_icon)
      else:
        if self.get_value() != "":
          self.set_value("")



class InstallUpdateButton(BigButton):
  def __init__(self):
    super().__init__("立即安装", "", gui_app.texture("icons_mici/settings/device/reboot.png", 64, 70))
    self.set_visible(lambda: ui_state.is_offroad() and ui_state.params.get_bool("UpdateAvailable"))

  def _update_state(self):
    super()._update_state()

    desc = _split_description(ui_state.params.get("UpdaterNewDescription") or "")
    value = f"{desc[1]} · {desc[2]}" if desc is not None else ""
    if self.get_value() != value:
      self.set_value(value)

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)

    self.set_enabled(False)

    def run():
      ui_state.params.put_bool("DoReboot", True, block=True)

    threading.Thread(target=run, daemon=True).start()


class BranchSelectPage(NavScroller):
  keep_software_page = True

  def __init__(self, on_select: Callable[[str], None]):
    super().__init__()

    params = ui_state.params
    current_git_branch = params.get("GitBranch") or ""
    branches_str = params.get("UpdaterAvailableBranches") or ""
    branches = [b for b in branches_str.split(",") if b]

    for b in [current_git_branch, "devel-staging", "devel", "nightly", "nightly-dev", "master"]:
      if b in branches:
        branches.remove(b)
        branches.insert(0, b)

    current_target = params.get("UpdaterTargetBranch") or ""
    check_icon = gui_app.texture("icons_mici/settings/device/up_to_date.png", 64, 64)

    buttons = []
    for branch in branches:
      btn = BigButton(branch, "", check_icon if branch == current_target else None, scroll=True)
      btn.set_click_callback(lambda b=branch: self.dismiss(lambda: on_select(b)))
      buttons.append(btn)
    self._scroller.add_widgets(buttons)


class TargetBranchButton(BigButton):
  def __init__(self, check_update_btn: CheckUpdateButton):
    super().__init__("目标分支", ui_state.params.get("UpdaterTargetBranch") or "",
                     description="选择下次检查更新时要下载的软件分支。")
    self._check_update_btn = check_update_btn
    self.set_click_callback(self._on_click)
    self.set_visible(not ui_state.params.get_bool("IsTestedBranch"))
    self.set_enabled(lambda: ui_state.is_offroad())

  def _update_state(self):
    super()._update_state()

    target = ui_state.params.get("UpdaterTargetBranch") or ""
    if self.get_value() != target:
      self.set_value(target)

  def _on_click(self):
    if not ui_state.params.get("UpdaterAvailableBranches"):
      gui_app.push_widget(BigDialog("", tr("Failed to get available branches. Ensure you're connected to the internet and try again.")))
      return
    gui_app.push_widget(BranchSelectPage(self._on_select))

  def _on_select(self, branch: str):
    ui_state.params.put("UpdaterTargetBranch", branch, block=True)
    self.set_value(branch)
    self._check_update_btn.check_for_update()


class SoftwareLayoutMici(NavScroller):
  keep_software_page = True

  def __init__(self):
    super().__init__()

    def uninstall_openpilot_callback():
      ui_state.params.put_bool("DoUninstall", True, block=True)

    uninstall_openpilot_btn = EngagedConfirmationButton("卸载 sunnypilot", "卸载",
                                                        gui_app.texture("icons_mici/settings/device/uninstall.png", 64, 64),
                                                        uninstall_openpilot_callback, exit_on_confirm=False,
                                                        description="从此设备上移除 openpilot。",
                                                        description_icon=gui_app.texture("icons_mici/setup/factory_reset.png", 64, 64))

    check_update_btn = CheckUpdateButton()
    self._scroller.add_widgets([
      SoftwareInfoLayoutMici(),
      check_update_btn,
      InstallUpdateButton(),
      TargetBranchButton(check_update_btn),
      uninstall_openpilot_btn,
    ])
