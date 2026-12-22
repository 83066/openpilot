"""Bring the Chestnut (USB eGPU) driving model back after a mid-drive failure.

A failed big-model run falls back to the on-device small model on the same frame. Before this, the GPU stayed unused
until the next restart. Seen on this car, 2026-12-12..14: six truncated USB transfers ("AMD failed with -1 [USB ...]")
and one non-finite output; each time the USB link itself stayed up.

The failed model is re-tested in a background thread while the small model keeps driving, and handed back the moment
it is healthy. The big model runs only on the AMD device (upload, warp and model; the small model is on QCOM) and
nothing else touches AMD while it is failed, so the thread never shares a device queue with the driving loop. It runs
at normal (not realtime) priority, so even a probe stuck in a GPU wait cannot hold up the small model.
"""
import os
import threading
import time
from collections.abc import Callable

import numpy as np

from openpilot.sunnypilot.modeld_v2.constants import Meta, ModelConstants

BACKOFF_S = (1.0, 3.0, 10.0, 30.0, 60.0)
MAX_ATTEMPTS = 30       # per failure; the last ones a minute apart
PROBE_RUNS = 3
PROBE_MAX_S = 0.25      # a healthy run is 26 ms (max 29.5 ms over 2300 runs, drive 000000d4)
RELAPSE_S = 30.0        # failing again this soon after a recovery carries on the backoff, so the models do not swap every second
RUN_TIMEOUT_MS = 250    # GPU wait limit once loaded: a hung GPU falls back in a quarter second, not 3 s


def all_finite(outputs) -> bool:
  if not isinstance(outputs, dict) or not outputs:
    return False
  for v in outputs.values():
    if isinstance(v, np.ndarray):
      if v.dtype.kind not in "iufc" or not np.isfinite(v).all():
        return False
  return True


_N = ModelConstants.IDX_N
_WITH_STDS = {  # each comes with a <name>_stds of the same shape
  'plan': (1, _N, ModelConstants.PLAN_WIDTH),
  'lane_lines': (1, ModelConstants.NUM_LANE_LINES, _N, ModelConstants.LANE_LINES_WIDTH),
  'road_edges': (1, ModelConstants.NUM_ROAD_EDGES, _N, ModelConstants.ROAD_EDGES_WIDTH),
  'lead': (1, ModelConstants.LEAD_MHP_SELECTION, ModelConstants.LEAD_TRAJ_LEN, ModelConstants.LEAD_WIDTH),
  'pose': (1, ModelConstants.POSE_WIDTH),
  'wide_from_device_euler': (1, ModelConstants.WIDE_FROM_DEVICE_WIDTH),
  'road_transform': (1, ModelConstants.POSE_WIDTH),
}
# What get_action_from_model, fill_model_msg and fill_pose_msg read from every model, in the shape they index it.
REQUIRED_SHAPES = _WITH_STDS | {f'{name}_stds': shape for name, shape in _WITH_STDS.items()} | {
  'lane_lines_prob': (1, 2 * ModelConstants.NUM_LANE_LINES),
  'lead_prob': (1, ModelConstants.LEAD_MHP_SELECTION),
  'desire_state': (1, ModelConstants.DESIRE_PRED_WIDTH),
  'desire_pred': (1, ModelConstants.DESIRE_PRED_LEN, ModelConstants.DESIRE_PRED_WIDTH),
}
# Read only where the model has them.
OPTIONAL_SHAPES = {
  'action': (1, ModelConstants.ACTION_WIDTH),
  'planplus': _WITH_STDS['plan'],
  'desired_curvature': (1, ModelConstants.DESIRED_CURV_WIDTH),
  'sim_pose': (1, ModelConstants.POSE_WIDTH),
}
META_MIN_WIDTH = Meta.HARD_BRAKE_5.stop  # the fields after it are optional: a shorter meta leaves them empty


class BadModelOutput(RuntimeError):
  """The model ran, but its output cannot be driven on or published."""


def _shape_problem(name, arr, shape) -> str | None:
  if not isinstance(arr, np.ndarray):
    return f"{name} is missing"
  if arr.dtype.kind != 'f':
    return f"{name} is {arr.dtype}"
  if arr.shape != shape:
    return f"{name} has shape {arr.shape}, not {shape}"
  return None


def output_problem(outputs) -> str | None:
  """Why this output cannot be used, or None. Cheap enough for every frame."""
  if not isinstance(outputs, dict) or not outputs:
    return "no output"
  for name, shape in REQUIRED_SHAPES.items():
    if (problem := _shape_problem(name, outputs.get(name), shape)) is not None:
      return problem
  for name, shape in OPTIONAL_SHAPES.items():
    if name in outputs and (problem := _shape_problem(name, outputs[name], shape)) is not None:
      return problem
  if 'sim_pose' in outputs:
    if (problem := _shape_problem('sim_pose_stds', outputs.get('sim_pose_stds'), OPTIONAL_SHAPES['sim_pose'])) is not None:
      return problem
  meta = outputs.get('meta')
  if not isinstance(meta, np.ndarray) or meta.dtype.kind != 'f' or meta.ndim != 2 or meta.shape[0] != 1 or meta.shape[1] < META_MIN_WIDTH:
    return "missing or invalid meta"
  return None if all_finite(outputs) else "not finite"


def validate_outputs(outputs) -> bool:
  """The one output check: startup test runs, backup verification, GPU recovery probes and, as output_problem,
  every frame before it is used."""
  return output_problem(outputs) is None


def probe(model, clear_error: Callable[[], None], clock: Callable[[], float]) -> bool:
  """Run the big model on dummy inputs a few times; healthy only if every run is clean, complete, finite and quick.
  Leaves the model's recurrent buffers reset, as after its first warmup."""
  clear_error()
  for _ in range(PROBE_RUNS):
    st = clock()
    frames, transforms, inputs = model.adapter.get_dummy_inputs()
    outputs = model.run(frames, transforms, inputs)  # raises on a GPU error or (supercombo) a non-finite output
    if not validate_outputs(outputs) or clock() - st > PROBE_MAX_S:
      return False
  model.adapter.reset_warmup_buffers()
  model.prev_desire[:] = 0
  return True


def _background_priority() -> None:
  try:
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))  # 0 = this thread; modeld itself is SCHED_FIFO
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)
  except (AttributeError, OSError):
    pass


class ChestnutRecovery:
  def __init__(self, probe_fn: Callable[[object], bool], log: Callable[[str], None] = print,
               sleep: Callable[[float], None] = time.sleep, start_thread: bool = True):
    self._probe = probe_fn          # (big model) -> healthy; may raise
    self._log = log
    self._sleep = sleep
    self._start_thread = start_thread
    self._lock = threading.Lock()
    self._ready = None
    self._thread: threading.Thread | None = None
    self._failed_big = None
    self._gave_up = False
    self.attempts = 0
    self.recoveries = 0
    self._relapses = 0
    self._recovered_at: float | None = None

  @property
  def busy(self) -> bool:
    with self._lock:
      return self._thread is not None and self._thread.is_alive()

  @property
  def has_failed_big(self) -> bool:
    with self._lock:
      return self._failed_big is not None

  def failed(self, big_model) -> None:
    """The driving loop just dropped big_model: start re-testing it."""
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._ready = None
      self._failed_big = big_model
      self._gave_up = False
      self.attempts = 0
      relapsed = self._recovered_at is not None and time.monotonic() - self._recovered_at < RELAPSE_S
      self._relapses = self._relapses + 1 if relapsed else 0
      if not self._start_thread:
        return
      thread = threading.Thread(target=self.run, args=(big_model,), name="chestnut_recovery", daemon=True)
      self._thread = thread
    thread.start()

  def restart_if_gave_up(self) -> bool:
    """Restart background recovery after USB reconnect if an earlier recovery gave up."""
    with self._lock:
      if not self._gave_up or self._failed_big is None or (self._thread is not None and self._thread.is_alive()):
        return False
      big_model = self._failed_big
      self._gave_up = False
      self._relapses = 0
      self._ready = None
      self.attempts = 0
      if not self._start_thread:
        return True
      thread = threading.Thread(target=self.run, args=(big_model,), name="chestnut_recovery", daemon=True)
      self._thread = thread
    self._log("chestnut USB reconnected; restarting recovery probes")
    thread.start()
    return True

  def run(self, big_model) -> None:
    _background_priority()
    with self._lock:
      relapses = self._relapses
    try:
      for i in range(MAX_ATTEMPTS):
        self._sleep(BACKOFF_S[min(i + relapses, len(BACKOFF_S) - 1)])
        with self._lock:
          self.attempts = i + 1
        st = time.monotonic()
        try:
          ok = self._probe(big_model)
        except Exception as e:  # any GPU error is a failed probe
          ok = False
          self._log(f"chestnut recovery probe {i + 1} raised: {e}")
        self._log(f"chestnut recovery probe {i + 1}: {'healthy' if ok else 'failed'} in {time.monotonic() - st:.2f} s")
        if ok:
          with self._lock:
            self._ready = big_model
            self._gave_up = False
          return
      with self._lock:
        self._gave_up = True
      self._log(f"chestnut recovery gave up after {MAX_ATTEMPTS} probes; waiting for USB reconnect or restart")
    finally:
      with self._lock:
        if self._thread is threading.current_thread():
          self._thread = None

  def take_ready(self):
    """Called every frame by the driving loop: the healthy big model once, else None."""
    with self._lock:
      if self._ready is None:
        return None
      big, self._ready = self._ready, None
      self._failed_big = None
      self._gave_up = False
      self.recoveries += 1
      self._recovered_at = time.monotonic()
      return big
