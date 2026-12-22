import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.sunnypilot.modeld_v2 import chestnut_recovery as cr
from openpilot.sunnypilot.modeld_v2.tests.outputs import model_outputs


class FakeModel:
  def __init__(self, outputs):
    self.outputs = list(outputs)  # one entry per run: dict, or an Exception to raise
    self.runs = 0
    self.reset = 0
    self.prev_desire = np.ones(8, dtype=np.float32)
    self.adapter = SimpleNamespace(get_dummy_inputs=lambda: ({}, {}, {}), reset_warmup_buffers=self._reset)

  def _reset(self):
    self.reset += 1

  def run(self, frames, transforms, inputs):
    out = self.outputs[min(self.runs, len(self.outputs) - 1)]
    self.runs += 1
    if isinstance(out, Exception):
      raise out
    return out


GOOD = model_outputs()
NAN = {**GOOD, "plan": np.full((1, 33, 15), np.nan, dtype=np.float32)}


class TestRecovery(unittest.TestCase):
  def make(self, results):
    results = list(results)
    sleeps, logs = [], []
    def probe_fn(big):
      r = results.pop(0)
      if isinstance(r, Exception):
        raise r
      return r
    rec = cr.ChestnutRecovery(probe_fn, log=logs.append, sleep=sleeps.append, start_thread=False)
    return rec, sleeps, logs

  def test_hands_the_big_model_back_as_soon_as_a_probe_passes(self):
    rec, sleeps, _ = self.make([False, RuntimeError("AMD failed with -1 [USB PCIe stream header]"), True])
    big = object()
    rec.failed(big)
    self.assertIsNone(rec.take_ready())
    rec.run(big)
    self.assertEqual(sleeps, list(cr.BACKOFF_S[:3]))
    self.assertIs(rec.take_ready(), big)
    self.assertIsNone(rec.take_ready())     # once
    self.assertEqual(rec.recoveries, 1)

  def test_first_retry_within_a_second(self):
    self.assertLessEqual(cr.BACKOFF_S[0], 1.0)

  def test_failing_again_right_after_a_recovery_waits_longer(self):
    rec, sleeps, _ = self.make([True] * 4)
    big = object()
    for _ in range(3):
      rec.failed(big)
      rec.run(big)
      self.assertIs(rec.take_ready(), big)
    self.assertEqual(sleeps, list(cr.BACKOFF_S[:3]))
    rec._recovered_at -= cr.RELAPSE_S  # it held: the next failure is a new one
    rec.failed(big)
    rec.run(big)
    self.assertEqual(sleeps[-1], cr.BACKOFF_S[0])

  def test_gives_up_after_the_cap(self):
    rec, sleeps, logs = self.make([False] * cr.MAX_ATTEMPTS)
    rec.run(object())
    self.assertIsNone(rec.take_ready())
    self.assertEqual(len(sleeps), cr.MAX_ATTEMPTS)
    self.assertIn("gave up", logs[-1])

  def test_background_thread_does_not_block_the_caller(self):
    import threading
    gate = threading.Event()
    rec = cr.ChestnutRecovery(lambda big: gate.wait(5) or True, log=lambda *_: None, sleep=lambda *_: None)
    big = object()
    rec.failed(big)
    self.assertTrue(rec.busy)
    self.assertIsNone(rec.take_ready())     # the driving loop carries on with the small model meanwhile
    rec.failed(big)                          # a second failure report while busy starts nothing new
    thread = rec._thread
    gate.set()
    thread.join(2)
    self.assertIs(rec.take_ready(), big)

  def test_restart_if_gave_up_after_usb_reconnect(self):
    rec, _, _ = self.make([False] * cr.MAX_ATTEMPTS + [True])
    big = object()
    rec.failed(big)
    rec.run(big)
    self.assertIsNone(rec.take_ready())
    self.assertTrue(rec.restart_if_gave_up())
    rec.run(big)
    self.assertIs(rec.take_ready(), big)
    self.assertFalse(rec.restart_if_gave_up())

  def test_run_timeout_well_above_a_healthy_run(self):
    self.assertGreaterEqual(cr.RUN_TIMEOUT_MS, 5 * 30)


class TestProbe(unittest.TestCase):
  def probe(self, model, times=None):
    cleared = []
    clock = iter(times or [0.0] * 20)
    ok = cr.probe(model, lambda: cleared.append(1), lambda: next(clock))
    self.assertEqual(cleared, [1])
    return ok

  def test_healthy_gpu_passes_and_resets_recurrent_state(self):
    m = FakeModel([GOOD])
    self.assertTrue(self.probe(m))
    self.assertEqual(m.runs, cr.PROBE_RUNS)
    self.assertEqual(m.reset, 1)
    self.assertFalse(m.prev_desire.any())

  def test_non_finite_output_fails(self):
    self.assertFalse(self.probe(FakeModel([GOOD, NAN])))

  def test_incomplete_or_bad_shape_output_fails(self):
    for bad in (None, {}, {"meta": np.zeros(3, dtype=np.float32)}, {"plan": None},
                {"plan": np.array([], dtype=np.float32)}, {"plan": np.zeros(1, dtype=np.float32)},
                {"plan": np.zeros((1, 33, 4), dtype=np.float32)}):
      with self.subTest(bad=bad):
        self.assertFalse(self.probe(FakeModel([bad])))

  def test_gpu_error_raises_to_the_caller(self):
    with self.assertRaises(RuntimeError):
      self.probe(FakeModel([RuntimeError("AMD failed with -1 [USB output bulk IN transferred=8192/74240]")]))

  def test_slow_run_fails(self):
    self.assertFalse(self.probe(FakeModel([GOOD]), times=[0.0, 0.5, 2.0, 2.0]))


if __name__ == "__main__":
  unittest.main()
