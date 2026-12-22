import hashlib
import json
import multiprocessing
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from openpilot.sunnypilot.models import model_files


def _hash_some(hashes_path, paths, start):
  model_files.HASHES_PATH = Path(hashes_path)
  model_files._hashes = None
  start.wait()
  for path in paths:
    assert model_files.file_matches(path, hashlib.sha256(Path(path).read_bytes()).hexdigest())


class TestModelFiles(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)
    for name, value in (("HASHES_PATH", self.root / "hashes.json"), ("_hashes", None)):
      patcher = mock.patch.object(model_files, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)

  def test_only_a_real_checksum_can_match(self):
    path = self.root / "m.pkl"
    path.write_bytes(b"ok")
    good = hashlib.sha256(b"ok").hexdigest()
    self.assertTrue(model_files.file_matches(path, good))
    self.assertTrue(model_files.file_matches(path, good.upper()))
    for bad in ("", None, "abc", good[:-1], good + "0", "z" * 64):
      self.assertFalse(model_files.file_matches(path, bad), bad)
    path.write_bytes(b"")
    self.assertFalse(model_files.file_matches(path, hashlib.sha256(b"").hexdigest()), "an empty file is never a model")

  def test_known_match_never_reads_the_file(self):
    path = self.root / "m.pkl"
    path.write_bytes(b"ok")
    good = hashlib.sha256(b"ok").hexdigest()
    with mock.patch.object(model_files.hashlib, "file_digest", side_effect=AssertionError("hashed")):
      self.assertIsNone(model_files.known_match(path, good))
    model_files.file_matches(path, good)
    model_files._hashes = None  # another process
    self.assertIs(model_files.known_match(path, good), True)
    self.assertIs(model_files.known_match(path, "0" * 64), False)
    self.assertIs(model_files.known_match(self.root / "absent", good), False)
    path.write_bytes(b"other")
    self.assertIsNone(model_files.known_match(path, good), "changed since: not known any more")

  def test_a_file_replaced_while_it_is_read_is_not_remembered(self):
    path = self.root / "m.pkl"
    path.write_bytes(b"old")
    real = hashlib.file_digest
    def digest(f, name):
      result = real(f, name)
      (self.root / "new").write_bytes(b"new")
      os.replace(self.root / "new", path)
      return result
    with mock.patch.object(model_files.hashlib, "file_digest", side_effect=digest):
      model_files.file_matches(path, hashlib.sha256(b"old").hexdigest())
    self.assertFalse(model_files.HASHES_PATH.exists())
    self.assertTrue(model_files.file_matches(path, hashlib.sha256(b"new").hexdigest()))

  def test_processes_do_not_lose_each_others_results(self):
    ctx = multiprocessing.get_context("spawn")
    start = ctx.Event()
    groups = []
    for p in range(4):
      groups.append([])
      for n in range(25):
        path = self.root / f"{p}_{n}.pkl"
        path.write_bytes(f"{p}{n}".encode())
        groups[-1].append(str(path))
    workers = [ctx.Process(target=_hash_some, args=(str(model_files.HASHES_PATH), g, start)) for g in groups]
    for w in workers:
      w.start()
    start.set()
    for w in workers:
      w.join(30)
      self.assertEqual(w.exitcode, 0)
    self.assertEqual(set(json.loads(model_files.HASHES_PATH.read_text())), {p for g in groups for p in g})


if __name__ == "__main__":
  unittest.main()
