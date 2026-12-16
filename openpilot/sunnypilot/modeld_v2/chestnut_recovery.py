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

BACKOFF_S = (1.0, 3.0, 10.0, 30.0, 60.0)
MAX_ATTEMPTS = 30       # per failure; the last ones a minute apart
PROBE_RUNS = 3
PROBE_MAX_S = 0.25      # a healthy run is 26 ms (max 29.5 ms over 2300 runs, drive 000000d4)
RUN_TIMEOUT_MS = 250    # GPU wait limit once loaded: a hung GPU falls back in a quarter second, not 3 s


def all_finite(outputs) -> bool:
  return outputs is not None and all(np.all(np.isfinite(v)) for v in outputs.values() if isinstance(v, np.ndarray))


def probe(model, clear_error: Callable[[], None], clock: Callable[[], float]) -> bool:
  """Run the big model on dummy inputs a few times; healthy only if every run is clean, finite and quick.
  Leaves the model's recurrent buffers reset, as after its first warmup."""
  clear_error()
  for _ in range(PROBE_RUNS):
    st = clock()
    frames, transforms, inputs = model.adapter.get_dummy_inputs()
    outputs = model.run(frames, transforms, inputs)  # raises on a GPU error or (supercombo) a non-finite output
    if not all_finite(outputs) or clock() - st > PROBE_MAX_S:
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
    self.attempts = 0
    self.recoveries = 0

  @property
  def busy(self) -> bool:
    return self._thread is not None and self._thread.is_alive()

  def failed(self, big_model) -> None:
    """The driving loop just dropped big_model: start re-testing it."""
    if self.busy:
      return
    with self._lock:
      self._ready = None
    self.attempts = 0
    if self._start_thread:
      self._thread = threading.Thread(target=self.run, args=(big_model,), name="chestnut_recovery", daemon=True)
      self._thread.start()

  def run(self, big_model) -> None:
    _background_priority()
    for i in range(MAX_ATTEMPTS):
      self._sleep(BACKOFF_S[min(i, len(BACKOFF_S) - 1)])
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
        return
    self._log(f"chestnut recovery gave up after {MAX_ATTEMPTS} probes; small model until restart")

  def take_ready(self):
    """Called every frame by the driving loop: the healthy big model once, else None."""
    if self._ready is None:
      return None
    with self._lock:
      big, self._ready = self._ready, None
    if big is not None:
      self.recoveries += 1
    return big
