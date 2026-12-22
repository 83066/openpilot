"""modeld's own loop, on fake cameras and models: what it does with a frame it cannot use."""
from collections import defaultdict
import json
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.cereal import messaging
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.modeld_v2 import chestnut_recovery, modeld
from openpilot.sunnypilot.modeld_v2.constants import Meta, ModelConstants
from openpilot.sunnypilot.modeld_v2.tests import helpers as tests_helpers
from openpilot.sunnypilot.modeld_v2.tests.outputs import model_outputs

tmp_path = tests_helpers.tmp_path
GOOD = model_outputs()
RUNNING_MODEL = modeld.RunningModel


class Done(BaseException):
  pass


class Camera:
  buffer_len, width, height, timestamp_eof = 4, tests_helpers.CAM_W, tests_helpers.CAM_H, 1
  frames = 0

  def __init__(self, *_):
    self.frame_id = self.timestamp_sof = 0

  @staticmethod
  def available_streams(*_, **__):
    return [modeld.VisionStreamType.VISION_STREAM_NARROW_ROAD]

  def connect(self, _):
    return True

  def recv(self):
    if self.frame_id == Camera.frames:
      raise Done
    self.frame_id += 1
    self.timestamp_sof += 50_000_000
    return object()


class FakeModel:
  """Runs a script: one entry per frame, an output or an exception; the last one repeats."""
  get_action_from_model = modeld.ModelState.get_action_from_model
  constants, generation, mlsim, DEV = ModelConstants(), 12, True, "CPU"
  LAT_SMOOTH_SECONDS = LONG_SMOOTH_SECONDS = 0.0
  MIN_LAT_CONTROL_SPEED, PLANPLUS_CONTROL, lat_delay = 0.3, 1.0, 0.2
  vision_input_names, desire_key, numpy_inputs, meta_constants = ["img", "big_img"], "desire", {}, None
  is_fallback = False

  def __init__(self, chestnut, script):
    self.chestnut, self.script, self.runs = chestnut, list(script), 0
    self.model_ref = self.display_name = "big" if chestnut else "small"

  def run(self, *_):
    out = self.script[min(self.runs, len(self.script) - 1)]
    self.runs += 1
    if isinstance(out, Exception):
      raise out
    return out


class FakeSub(defaultdict):
  frame = 1

  def __init__(self, *_):
    super().__init__()
    self.updated = self.seen = defaultdict(bool)

  def __missing__(self, name):
    return getattr(messaging.new_message(name).as_reader(), name)

  def update(self, _):
    pass


class TestModeldLoop(OpenpilotTestCase):
  def drive(self, monkeypatch, tmp_path, frames, small, big=None, ready_after=None):
    """Runs main() for some frames. Returns the frames published (by which model), and what it left behind."""
    sent, failures, params = [], [], mock.MagicMock()
    params.get_bool.return_value = False
    params.get.return_value = b""
    models = {True: big and FakeModel(True, big), False: small and FakeModel(False, small)}
    self.models, self.params, self.state = models, params, Path(tmp_path) / "active.json"

    class Recovery:
      recoveries = 0
      def __init__(self, *_, **__):
        self.failed_model, self.waited = None, 0
      @property
      def busy(self):
        return self.failed_model is not None
      @property
      def has_failed_big(self):
        return self.failed_model is not None
      def failed(self, model):
        failures.append(model.model_ref)
        self.failed_model, self.waited = model, 0
      def restart_if_gave_up(self):
        return False
      def take_ready(self):
        self.waited += 1
        if self.failed_model is None or ready_after is None or self.waited <= ready_after:
          return None
        model, self.failed_model = self.failed_model, None
        return model

    pm = SimpleNamespace(send=lambda name, msg: sent.append((name, msg)))
    monkeypatch.setattr(Camera, "frames", frames)
    for name, value in {
      "Params": lambda: params, "VisionIpcClient": Camera, "SubMaster": FakeSub, "PubMaster": lambda _: pm, "ModelSettings": self._settings,
      "setproctitle": lambda _: None, "config_realtime_process": lambda *_: None, "wait_for_chestnut": lambda: None, "gc": mock.Mock(),
      "chestnut_bootloader_present": lambda: big is not None, "prefetch_model_file": lambda _: None, "usb_host_connected": lambda: False,
      "_find_driving_pkl": lambda bundle: "x.pkl", "get_active_bundle": lambda *_, chestnut=None: None, "verify_runs": lambda *_: None,
      "load_meta_constants": lambda *_: Meta, "ModelState": lambda cam_w, cam_h, chestnut: models[chestnut],
      "load_small_model": lambda *_, **__: models[False], "get_demo_car_params": lambda: SimpleNamespace(brand="tesla", longitudinalActuatorDelay=0.2),
      "ACTIVE_MODEL_STATE_PATH": self.state, "RunningModel": lambda: RUNNING_MODEL(self.state),
      "jetlink_adapter": SimpleNamespace(prepare=lambda _: True, attach=lambda m, *_: m, handed_over=lambda _: False, state=lambda _: "none",
                                         chestnut_cable=lambda: False),
    }.items():
      monkeypatch.setattr(modeld, name, value)
    monkeypatch.setattr(chestnut_recovery, "ChestnutRecovery", Recovery)
    from openpilot.selfdrive.modeld import modeld as stock
    monkeypatch.setattr(stock, "ChestnutGpuState", lambda _pm, big: SimpleNamespace(big=big, send=lambda: None))
    try:
      modeld.main(demo=True)
    except Done:
      pass
    published = defaultdict(list)
    for name, msg in sent:
      published[name].append(msg)
    assert len({len(v) for v in published.values()}) <= 1, "each frame publishes all of its messages or none"
    return [(m.modelV2.frameId, "big" if m.modelV2.big else "small") for m in published["modelV2"]], failures

  @staticmethod
  def _settings():
    return SimpleNamespace(refresh=lambda *_: False, big_lat_smooth=lambda _: 0.0, blendful_callback=lambda *_: None,
                           smooth_curvature=lambda *_: None, blendful=SimpleNamespace(fill=lambda _: None))

  def test_a_bad_output_from_the_big_model_switches_to_the_small_one_and_back(self, tmp_path, monkeypatch):
    nan = {**GOOD, "plan": np.full_like(GOOD["plan"], np.nan)}
    without = {k: v for k, v in GOOD.items() if k != "plan_stds"}
    for bad in (None, RuntimeError("AMD failed"), {**GOOD, "lane_lines": np.zeros((1, 1), np.float32)},
                {**GOOD, "action": np.zeros((1, 2, 2), np.float32)}, without, nan, {}):
      frames, failures = self.drive(monkeypatch, tmp_path, 8, small=[GOOD], big=[GOOD, GOOD, bad, GOOD], ready_after=2)
      assert failures == ["big"], bad
      assert frames == [(1, "big"), (2, "big"), (4, "small"), (5, "small"), (6, "big"), (7, "big"), (8, "big")]
      assert json.loads(self.state.read_text())["ref"] == "big"
      assert [c.args[1] for c in self.params.put_bool.call_args_list if c.args[0] == "ChestnutActive"] == [True, False, True]

  def test_an_error_while_reading_the_output_switches_too(self, tmp_path, monkeypatch):
    calls = []
    fill = modeld.fill_model_msg
    def broken_once(*args):
      calls.append(1)
      if len(calls) == 2:
        raise KeyError("something the check does not know of")
      fill(*args)
    monkeypatch.setattr(modeld, "fill_model_msg", broken_once)
    frames, failures = self.drive(monkeypatch, tmp_path, 4, small=[GOOD], big=[GOOD])
    assert (frames, failures) == ([(1, "big"), (3, "small"), (4, "small")], ["big"])
    assert json.loads(self.state.read_text())["fallback_reason"] == "chestnut_failed"

  def test_a_bad_frame_with_no_other_model_is_left_out(self, tmp_path, monkeypatch):
    bad = {**GOOD, "plan": np.zeros((1, 34, 15), np.float32)}
    assert self.drive(monkeypatch, tmp_path, 5, small=[GOOD, bad, bad, GOOD]) == ([(1, "small"), (4, "small"), (5, "small")], [])
    assert self.drive(monkeypatch, tmp_path, 4, small=None, big=[GOOD, bad, GOOD]) == ([(1, "big"), (3, "big"), (4, "big")], [])

  def test_the_small_model_failing_to_run_still_ends_modeld(self, tmp_path, monkeypatch):
    try:
      self.drive(monkeypatch, tmp_path, 3, small=[GOOD, RuntimeError("QCOM failed")])
      raise AssertionError("went on")
    except RuntimeError as e:
      assert "QCOM" in str(e)

  def test_no_backup_waits_for_verified_gpu_without_reusing_frames(self, tmp_path, monkeypatch):
    for bad in (None, RuntimeError("USB lost")):
      frames, failures = self.drive(monkeypatch, tmp_path, 7, small=None, big=[GOOD, bad, GOOD], ready_after=2)
      assert failures == ["big"]
      assert frames == [(1, "big"), (5, "big"), (6, "big"), (7, "big")]
      assert self.models[True].runs == 5
      assert json.loads(self.state.read_text())["small_backup_ready"] is False

  def test_persistent_gpu_failure_clears_state_and_suppresses_output(self, tmp_path, monkeypatch):
    frames, failures = self.drive(monkeypatch, tmp_path, 12, small=None, big=[GOOD, None])
    assert frames == [(1, "big")] and failures == ["big"]
    assert self.models[True].runs == 2
    assert not self.state.exists()
    assert [c.args[1] for c in self.params.put_bool.call_args_list if c.args[0] == "ChestnutActive"][-1] is False

  def test_repeated_loss_and_recovery_without_backup(self, tmp_path, monkeypatch):
    frames, failures = self.drive(monkeypatch, tmp_path, 8, small=None,
                                  big=[GOOD, None, GOOD, RuntimeError("USB timeout"), GOOD], ready_after=1)
    assert frames == [(1, "big"), (4, "big"), (7, "big"), (8, "big")]
    assert failures == ["big", "big"]

  def test_backup_small_model_exception_does_not_kill_gpu_recovery(self, tmp_path, monkeypatch):
    frames, failures = self.drive(monkeypatch, tmp_path, 7,
                                  small=[RuntimeError("QCOM backup failed")],
                                  big=[GOOD, RuntimeError("AMD USB glitch"), GOOD], ready_after=2)
    assert failures == ["big"]
    assert frames == [(1, "big"), (5, "big"), (6, "big"), (7, "big")]

  def test_consecutive_bad_outputs_without_backup_escalate_to_recovery(self, tmp_path, monkeypatch):
    bad = {**GOOD, "plan": np.zeros((1, 34, 15), np.float32)}
    frames, failures = self.drive(monkeypatch, tmp_path, 10, small=None,
                                  big=[GOOD, bad, bad, bad, bad, bad, GOOD], ready_after=1)
    assert failures == ["big"]
    assert frames[0] == (1, "big")
    assert any(f[1] == "big" and f[0] > 6 for f in frames)
