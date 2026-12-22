import hashlib
import os
import tempfile
import time
import unittest
from unittest import mock
from pathlib import Path

from openpilot.sunnypilot.models import model_files
from openpilot.sunnypilot.system import opc4_model_choices as choices

ACTIVE_BUNDLE_KEYS = {
  "qcom": "ModelManager_ActiveBundle",
  "chestnut": "ModelManager_ActiveBundleChestnut",
}


class FakeParams:
  def __init__(self, initial=None):
    self._store = dict(initial or {})

  def get(self, key):
    return self._store.get(key)

  def put(self, key, val, block=False):
    self._store[key] = val

  def remove(self, key):
    self._store.pop(key, None)


QCOM = ACTIVE_BUNDLE_KEYS["qcom"]
CHESTNUT = ACTIVE_BUNDLE_KEYS["chestnut"]


class TestOpc4ModelChoices(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.path = Path(tmp.name) / "opc4_model_choices.json"
    for name, value in (("HASHES_PATH", Path(tmp.name) / "hashes.json"), ("_hashes", None)):
      patcher = mock.patch.object(model_files, name, value)
      patcher.start()
      self.addCleanup(patcher.stop)

  def test_snapshot_then_restore_after_slot_cleared(self):
    params = FakeParams({
      QCOM: self._bundle("small-user"),
      CHESTNUT: {"ref": "big-user", "internalName": "MINE"},
    })
    root = self.path.parent / "models"
    choices.snapshot_model_choices(params, self.path, model_root=root)
    params.remove(QCOM)
    params.remove(CHESTNUT)
    restored = choices.restore_model_choices(params, self.path, model_root=root)
    self.assertEqual(sorted(restored), ["chestnut", "qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "small-user")
    self.assertEqual(params.get(CHESTNUT)["ref"], "big-user")

  def test_existing_pick_is_not_replaced_by_saved_or_branch_default(self):
    params = FakeParams({CHESTNUT: {"ref": "big-user", "internalName": "MINE"}})
    choices.snapshot_model_choices(params, self.path)
    # If another/default bundle lands in the slot without an explicit manual pick,
    # auto-snapshot must NOT overwrite the user's saved backup.
    params.put(CHESTNUT, {"ref": "author-big", "internalName": "AUTHOR"})
    self.assertEqual(choices.restore_model_choices(params, self.path), [])
    self.assertEqual(params.get(CHESTNUT)["ref"], "author-big")
    self.assertEqual(choices.saved_bundle("chestnut", self.path)["ref"], "big-user")
    # An explicit manual pick DOES update the saved backup.
    choices.record_manual_choice(params, "chestnut", self.path)
    self.assertEqual(choices.saved_bundle("chestnut", self.path)["ref"], "author-big")

  def test_selecting_default_survives_auto_default_download(self):
    params = FakeParams({CHESTNUT: {"ref": "big-user"}})
    choices.snapshot_model_choices(params, self.path)
    params.remove(CHESTNUT)
    choices.remember_default("chestnut", self.path, params=params)
    # Manager downloads branch default into empty slot and runs auto snapshot:
    # must KEEP mode="default" instead of pinning author-big!
    params.put(CHESTNUT, {"ref": "author-big", "internalName": "AUTHOR"})
    choices.snapshot_model_choices(params, self.path)
    self.assertTrue(choices.is_default_choice("chestnut", self.path))
    self.assertIsNone(choices.saved_bundle("chestnut", self.path))

  def test_selecting_default_stops_restore(self):
    params = FakeParams({CHESTNUT: {"ref": "big-user"}})
    choices.snapshot_model_choices(params, self.path)
    params.remove(CHESTNUT)
    choices.remember_default("chestnut", self.path)
    self.assertEqual(choices.restore_model_choices(params, self.path), [])
    self.assertIsNone(params.get(CHESTNUT))
    self.assertIsNone(choices.saved_bundle("chestnut", self.path))

  def test_missing_file_leaves_empty_slots_for_branch_defaults(self):
    params = FakeParams()
    self.assertEqual(choices.restore_model_choices(params, self.path), [])
    self.assertIsNone(params.get(QCOM))
    self.assertIsNone(params.get(CHESTNUT))

  def test_corrupt_choice_file_is_ignored(self):
    self.path.write_text("{not json", encoding="utf-8")
    params = FakeParams()
    self.assertEqual(choices.restore_model_choices(params, self.path), [])
    self.assertIsNone(params.get(CHESTNUT))

  def test_is_default_choice_and_forget_file(self):
    params = FakeParams({
      CHESTNUT: {
        "ref": "big-user",
        "models": [{"artifact": {"fileName": "big_user.pkl"}}, {"artifact": {"fileName": "big_meta.pkl"}}],
      },
      QCOM: {
        "ref": "small-user",
        "models": [{"artifact": {"fileName": "small_user.onnx"}}],
      },
    })
    choices.snapshot_model_choices(params, self.path)
    self.assertFalse(choices.is_default_choice("qcom", self.path))
    choices.remember_default("qcom", self.path)
    self.assertTrue(choices.is_default_choice("qcom", self.path))
    self.assertEqual(choices.forget_file("big_meta.pkl", self.path), ["chestnut"])
    self.assertIsNone(choices.saved_bundle("chestnut", self.path))
    self.assertTrue(choices.is_default_choice("qcom", self.path))

  def test_missing_files_do_not_activate_and_queue_carry_over(self):
    model_root = self.path.parent / "models"
    model_root.mkdir()
    (model_root / "good_small.pkl").write_bytes(b"ok")
    good_bundle = {
      "ref": "small-good",
      "internalName": "GOOD",
      "models": [{"artifact": {"fileName": "good_small.pkl", "downloadUri": {"sha256": hashlib.sha256(b"ok").hexdigest()}}}],
    }
    missing_bundle = {
      "ref": "small-missing",
      "internalName": "MISS",
      "models": [{"artifact": {"fileName": "missing_small.pkl"}}],
    }
    params = FakeParams({QCOM: good_bundle})
    choices.snapshot_model_choices(params, self.path, model_root=model_root)
    # User manually switches to missing_bundle, then slot is cleared (simulates update where model file disappeared).
    params.put(QCOM, missing_bundle)
    choices.record_manual_choice(params, "qcom", self.path, model_root=model_root)
    params.remove(QCOM)
    restored = choices.restore_model_choices(params, self.path, model_root=model_root)
    # Must NOT activate the missing-file bundle; falls back to runnable last_good and queues CarryOver.
    self.assertEqual(restored, ["qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "small-good")
    self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"]["ref"], "small-missing")

    # If even last_good file is gone, slot stays empty (builtin stock) and CarryOver is queued.
    (model_root / "good_small.pkl").unlink()
    params.remove(QCOM)
    params.remove(choices.CARRY_OVER_KEY)
    restored2 = choices.restore_model_choices(params, self.path, model_root=model_root)
    self.assertEqual(restored2, [])
    self.assertIsNone(params.get(QCOM))
    self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"]["ref"], "small-missing")

  def test_corrupt_partial_slot_cannot_overwrite_good_backup(self):
    model_root = self.path.parent / "models"
    model_root.mkdir()
    (model_root / "big.pkl").write_bytes(b"ok")
    good = {"ref": "big-good", "models": [{"artifact": {"fileName": "big.pkl"}}]}
    params = FakeParams({CHESTNUT: good})
    choices.snapshot_model_choices(params, self.path, model_root=model_root)
    # Corrupt/partial dict without models must NOT overwrite good saved bundle.
    params.put(CHESTNUT, {"ref": "corrupt-only"})
    choices.snapshot_model_choices(params, self.path, model_root=model_root)
    self.assertEqual(choices.saved_bundle("chestnut", self.path)["ref"], "big-good")

  def test_manual_choice_and_default_bump_seq_and_clear_pending(self):
    model_root = self.path.parent / "models"
    model_root.mkdir()
    (model_root / "b.pkl").write_bytes(b"ok")
    params = FakeParams({
      CHESTNUT: {"ref": "big-b", "models": [{"artifact": {"fileName": "b.pkl"}}]},
      choices.CARRY_OVER_KEY: {"chestnut": {"ref": "big-a", "internalName": "A"}},
      choices.DOWNLOAD_REF_KEY: "big-a",
      "ModelManager_ModelsCache_Chestnut": {"bundles": [{"ref": "big-a"}, {"ref": "big-b"}]},
    })
    seq0 = choices.get_choice_seq("chestnut", self.path)
    seq1 = choices.record_manual_choice(params, "chestnut", self.path, model_root=model_root)
    self.assertGreater(seq1, seq0)
    self.assertIsNone(params.get(choices.CARRY_OVER_KEY))
    self.assertIsNone(params.get(choices.DOWNLOAD_REF_KEY))

    # Selecting Default also bumps seq and clears pending CarryOver/DownloadRef.
    params.put(choices.CARRY_OVER_KEY, {"chestnut": {"ref": "big-b", "internalName": "B"}})
    params.put(choices.DOWNLOAD_REF_KEY, "big-b")
    choices.remember_default("chestnut", self.path, params=params)
    self.assertGreater(choices.get_choice_seq("chestnut", self.path), seq1)
    self.assertTrue(choices.is_default_choice("chestnut", self.path))
    self.assertIsNone(params.get(choices.CARRY_OVER_KEY))
    self.assertIsNone(params.get(choices.DOWNLOAD_REF_KEY))

  def test_retired_model_stops_looping_after_two_catalog_misses(self):
    model_root = self.path.parent / "models"
    model_root.mkdir()
    (model_root / "old.pkl").write_bytes(b"ok")
    bundle = {"ref": "retired-ref", "models": [{"artifact": {"fileName": "old.pkl"}}]}
    params = FakeParams({QCOM: bundle})
    choices.record_manual_choice(params, "qcom", self.path, model_root=model_root)
    # 1st miss (e.g. flaky/incomplete mirror): keep saved bundle intact.
    self.assertFalse(choices.mark_catalog_missing("qcom", "retired-ref", self.path))
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "retired-ref")
    # 2nd miss (truly retired): stop restoring on subsequent boots.
    self.assertTrue(choices.mark_catalog_missing("qcom", "retired-ref", self.path))
    self.assertIsNone(choices.saved_bundle("qcom", self.path))
    params.remove(QCOM)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=model_root), [])
    self.assertIsNone(params.get(QCOM))

  def _bundle(self, ref, on_disk=True):
    root = self.path.parent / "models"
    root.mkdir(exist_ok=True)
    if on_disk:
      (root / f"{ref}.pkl").write_bytes(b"ok")
    return {"ref": ref, "internalName": ref.upper(), "models": [
      {"artifact": {"fileName": f"{ref}.pkl", "downloadUri": {"uri": "", "sha256": hashlib.sha256(b"ok").hexdigest()}}}]}

  def test_only_consecutive_catalog_misses_retire_a_pick(self):
    params = FakeParams({QCOM: self._bundle("mine")})
    choices.record_manual_choice(params, "qcom", self.path, model_root=self.path.parent / "models")
    for _ in range(4):
      self.assertFalse(choices.mark_catalog_missing("qcom", "mine", self.path))
      self.assertIsNone(choices.relist_saved_pick("qcom", {"other"}, self.path))
      self.assertEqual(choices.relist_saved_pick("qcom", {"mine", "other"}, self.path), {"ref": "mine", "internalName": "MINE"})
      self.assertIsNone(choices.relist_saved_pick("qcom", {"mine"}, self.path))  # nothing left to forget
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "mine")

  def test_a_retired_pick_listed_again_is_restored(self):
    root = self.path.parent / "models"
    params = FakeParams({QCOM: self._bundle("mine")})
    choices.record_manual_choice(params, "qcom", self.path, model_root=root)
    for _ in range(2):
      choices.mark_catalog_missing("qcom", "mine", self.path)
    self.assertIsNone(choices.saved_bundle("qcom", self.path))
    self.assertIsNotNone(choices.relist_saved_pick("qcom", {"mine"}, self.path))
    params.remove(QCOM)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["qcom"])

  def test_a_big_pick_without_files_keeps_its_slot(self):
    # left empty, params migration would put the small model there; the manager fetches the files instead
    root = self.path.parent / "models"
    params = FakeParams({CHESTNUT: self._bundle("big", on_disk=False)})
    choices.record_manual_choice(params, "chestnut", self.path, model_root=root)
    params.remove(CHESTNUT)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["chestnut"])
    self.assertEqual(params.get(CHESTNUT)["ref"], "big")
    self.assertIsNone(params.get(choices.CARRY_OVER_KEY))

  def test_the_pick_before_a_lost_one_stands_in_for_it(self):
    root = self.path.parent / "models"
    params = FakeParams()
    for ref in ("first", "second"):
      params.put(QCOM, self._bundle(ref))
      choices.record_manual_choice(params, "qcom", self.path, model_root=root)
    params.remove(QCOM)
    (root / "second.pkl").unlink()
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "first")
    self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"], {"ref": "second", "internalName": "SECOND", "fallback": "first"})
    # deleting the stand-in's file forgets it too
    choices.forget_file("first.pkl", self.path)
    params.remove(QCOM)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), [])
    self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"], {"ref": "second", "internalName": "SECOND"})

  def _pick(self, params, source, bundle):
    params.put(ACTIVE_BUNDLE_KEYS[source], bundle)
    choices.record_manual_choice(params, source, self.path, model_root=self.path.parent / "models")

  def test_a_damaged_small_model_is_not_started(self):
    root = self.path.parent / "models"
    for emptied in (True, False):  # also one still in its slot
      for with_backup in (True, False):
        with self.subTest(emptied=emptied, with_backup=with_backup):
          for name in (self.path, choices.last_good_path(self.path)):
            name.unlink(missing_ok=True)
          params = FakeParams()
          if with_backup:
            self._pick(params, "qcom", self._bundle("first"))
          self._pick(params, "qcom", self._bundle("second"))
          (root / "second.pkl").write_bytes(b"KO")  # same size
          if emptied:
            params.remove(QCOM)
          choices.restore_model_choices(params, self.path, model_root=root)
          self.assertEqual((params.get(QCOM) or {}).get("ref"), "first" if with_backup else None)
          self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"]["ref"], "second")
          self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "second")

  def test_a_damaged_backup_is_not_used(self):
    root = self.path.parent / "models"
    params = FakeParams()
    self._pick(params, "qcom", self._bundle("first"))
    self._pick(params, "qcom", self._bundle("second"))
    for name in ("first", "second"):
      (root / f"{name}.pkl").write_bytes(b"KO")
    params.remove(QCOM)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), [])
    self.assertIsNone(params.get(QCOM))

  def test_a_big_pick_gets_an_intact_small_backup_at_boot_with_default_chosen(self):
    root = self.path.parent / "models"
    params = FakeParams()
    self._pick(params, "chestnut", self._bundle("big"))
    self._pick(params, "qcom", self._bundle("small"))
    params.remove(QCOM)
    choices.remember_default("qcom", self.path, params=params)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "small")
    self.assertTrue(choices.is_default_choice("qcom", self.path))
    self.assertIsNone(params.get(choices.CARRY_OVER_KEY))

  def test_files_are_hashed_again_only_when_they_change(self):
    path = self.path.parent / "m.pkl"
    path.write_bytes(b"ok")
    sha = hashlib.sha256(b"ok").hexdigest()
    with mock.patch.object(model_files.hashlib, "file_digest", wraps=hashlib.file_digest) as digest:
      self.assertTrue(model_files.file_matches(path, sha))
      self.assertTrue(model_files.file_matches(path, sha.upper()))
      model_files._hashes = None  # another process
      self.assertTrue(model_files.file_matches(path, sha))
      self.assertEqual(digest.call_count, 1)
      stat = path.stat()
      path.write_bytes(b"KO")
      os.utime(path, ns=(stat.st_atime_ns, stat.st_mtime_ns))  # even with its old size and mtime
      self.assertFalse(model_files.file_matches(path, sha))
      self.assertFalse(model_files.file_matches(path, sha))
      self.assertEqual(digest.call_count, 2)
    path.write_bytes(b"")
    self.assertFalse(model_files.file_matches(path, hashlib.sha256(b"").hexdigest()))
    path.unlink()
    self.assertFalse(model_files.file_matches(path, sha))
    with mock.patch.object(model_files.os, "stat", side_effect=PermissionError):
      with self.assertRaises(PermissionError):
        model_files.file_matches(path, sha)

  def test_the_same_catalog_read_again_is_not_a_second_miss(self):
    params = FakeParams({QCOM: self._bundle("mine")})
    choices.record_manual_choice(params, "qcom", self.path, model_root=self.path.parent / "models")
    def miss(**kw):
      return choices.mark_catalog_missing("qcom", "mine", self.path, **kw)
    self.assertFalse(miss(catalog_id="old", count=False))  # a list left by an earlier process
    self.assertFalse(miss(catalog_id="x"))
    for _ in range(3):
      self.assertFalse(miss(catalog_id="x"))
    now = choices.time.time()
    with mock.patch.object(choices.time, "time", return_value=now + choices.SAME_CATALOG_MISS_S + 1):
      self.assertFalse(miss(catalog_id="x", count=False))
      self.assertTrue(miss(catalog_id="x"))
    # and another list is new evidence at once
    choices.relist_saved_pick("qcom", {"mine"}, self.path)
    self.assertFalse(miss(catalog_id="x"))
    self.assertTrue(miss(catalog_id="y"))

  def test_an_uncounted_miss_still_brings_the_pick_back(self):
    params = FakeParams({QCOM: self._bundle("mine")})
    choices.record_manual_choice(params, "qcom", self.path, model_root=self.path.parent / "models")
    choices.mark_catalog_missing("qcom", "mine", self.path, count=False)
    self.assertEqual(choices.relist_saved_pick("qcom", {"mine"}, self.path)["ref"], "mine")

  def test_picking_a_retired_model_again_revives_it(self):
    params = FakeParams({QCOM: self._bundle("mine")})
    root = self.path.parent / "models"
    choices.record_manual_choice(params, "qcom", self.path, model_root=root)
    for _ in range(2):
      choices.mark_catalog_missing("qcom", "mine", self.path)
    self.assertIsNone(choices.saved_bundle("qcom", self.path))
    choices.record_manual_choice(params, "qcom", self.path, model_root=root)
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "mine")
    self.assertFalse(choices.mark_catalog_missing("qcom", "mine", self.path))  # counted from zero

  def test_deep_clear_forgets_only_the_backups(self):
    params = FakeParams()
    self._pick(params, "qcom", self._bundle("first"))
    self._pick(params, "qcom", self._bundle("second"))
    self.assertEqual(choices.kept_files(self.path), {"first.pkl", "second.pkl"})
    choices.forget_fallbacks(self.path)
    self.assertEqual(choices.kept_files(self.path), {"second.pkl"})
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "second")

  def test_a_bundle_without_files_or_checksums_is_never_ready(self):
    root = self.path.parent / "models"
    root.mkdir()
    (root / "a.pkl").write_bytes(b"ok")
    for bundle in ({"ref": "a"}, {"ref": "a", "models": []},
                   {"ref": "a", "models": [{"artifact": {"fileName": "a.pkl"}}]},
                   {"ref": "a", "models": [{"artifact": {"fileName": "a.pkl", "downloadUri": {"sha256": "abc"}}}]}):
      with self.subTest(bundle=bundle):
        self.assertFalse(choices._bundle_files_ready(bundle, root))
        params = FakeParams({QCOM: bundle})
        choices.record_manual_choice(params, "qcom", self.path, model_root=root)
        params.remove(QCOM)
        self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), [])
        self.assertIsNone(params.get(QCOM))
        self.assertEqual(params.get(choices.CARRY_OVER_KEY)["qcom"]["ref"], "a")  # fetched again by its ref

  def test_a_model_that_ran_is_the_better_backup(self):
    root = self.path.parent / "models"
    params = FakeParams()
    refs = lambda: [b["ref"] for b in choices.runnable_fallbacks("qcom", self.path, root)]
    for ref in ("first", "second"):
      self._pick(params, "qcom", self._bundle(ref))
    self.assertEqual(refs(), ["second", "first"])
    choices.record_run("qcom", "first", True, self.path)
    self.assertEqual(refs(), ["first", "second"])
    choices.record_run("qcom", "second", False, self.path)
    self.assertEqual(refs(), ["first"])
    # it failed: the next pick must not push the good one out
    self._pick(params, "qcom", self._bundle("third"))
    self.assertEqual(refs(), ["first", "third"])
    choices.record_run("qcom", "third", True, self.path)
    self._pick(params, "qcom", self._bundle("third"))
    self.assertEqual(refs(), ["third", "first"], "picking it again keeps what is known")

  def test_a_result_already_known_is_not_written_again(self):
    self._pick(FakeParams(), "qcom", self._bundle("a"))
    choices.record_run("qcom", "a", True, self.path)
    with mock.patch.object(choices, "_write") as write:
      choices.record_run("qcom", "a", True, self.path)
      choices.record_run("qcom", "unknown", False, self.path)
    write.assert_not_called()

  def test_restore_prefers_verified_backup_over_failed_run_pick(self):
    root = self.path.parent / "models"
    params = FakeParams()
    self._pick(params, "qcom", self._bundle("good_a"))
    choices.record_run("qcom", "good_a", True, self.path)
    self._pick(params, "qcom", self._bundle("broken_b"))
    choices.record_run("qcom", "broken_b", False, self.path)
    # Even when the active slot still holds broken_b (not cleared), restore switches to good_a
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "good_a")
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "broken_b")
    # And when the active slot was cleared, it still restores good_a
    params.remove(QCOM)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["qcom"])
    self.assertEqual(params.get(QCOM)["ref"], "good_a")
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "broken_b")

  def test_a_failing_model_without_a_backup_is_set_aside(self):
    root = self.path.parent / "models"
    params = FakeParams()
    restore = lambda: (choices.restore_model_choices(params, self.path, model_root=root), (params.get(QCOM) or {}).get("ref"))[1]
    self._pick(params, "qcom", self._bundle("only"))
    choices.record_run("qcom", "only", False, self.path)
    self.assertEqual(restore(), "only", "one failure can be a passing one")
    self.assertEqual(choices.failed_pick("qcom", self.path)["ref"], "only")
    params.put(choices.CARRY_OVER_KEY, {"qcom": {"ref": "only"}})
    choices.record_run("qcom", "only", False, self.path)
    for _ in range(3):  # and stays out at the next starts, with nothing queued to bring it back
      self.assertIsNone(restore())
      self.assertIsNone(params.get(choices.CARRY_OVER_KEY))
    self.assertEqual(choices.saved_bundle("qcom", self.path)["ref"], "only", "the user's pick is kept")
    # another build under the same name is another model
    self.assertTrue(choices.is_set_aside("qcom", self._bundle("only"), self.path))
    self.assertFalse(choices.is_set_aside("qcom", self._bundle("only") | {"models": [{"artifact": {"fileName": "new.pkl"}}]}, self.path))
    now = time.time()
    with mock.patch.object(choices.time, "time", return_value=now - 1e6):
      self.assertIsNone(restore(), "a clock that went back is no time passed")
    with mock.patch.object(choices.time, "time", return_value=now + choices.FAILED_RETRY_S + 5):
      self.assertEqual(restore(), "only", "one more try a day later")
      choices.record_run("qcom", "only", False, self.path)
      self.assertIsNone(restore(), "which failed")
    choices.record_run("qcom", "only", True, self.path)
    self.assertEqual(restore(), "only")
    choices.record_run("qcom", "only", False, self.path)
    self.assertEqual(restore(), "only", "a run that worked starts the count again")

  def test_picking_a_failed_model_again_gives_it_another_try(self):
    root = self.path.parent / "models"
    params = FakeParams()
    self._pick(params, "qcom", self._bundle("only"))
    for _ in range(2):
      choices.record_run("qcom", "only", False, self.path)
    choices.restore_model_choices(params, self.path, model_root=root)
    self.assertIsNone(params.get(QCOM))
    self._pick(params, "qcom", self._bundle("only"))
    choices.restore_model_choices(params, self.path, model_root=root)
    self.assertEqual(params.get(QCOM)["ref"], "only")
    self.assertIsNone(choices.failed_pick("qcom", self.path))

  def test_chestnut_failed_model_uses_backup_and_quarantine(self):
    root = self.path.parent / "models"
    params = FakeParams()
    self._pick(params, "chestnut", self._bundle("big_ok"))
    choices.record_run("chestnut", "big_ok", True, self.path)
    self._pick(params, "chestnut", self._bundle("big_bad"))
    choices.record_run("chestnut", "big_bad", False, self.path)
    self.assertEqual(choices.restore_model_choices(params, self.path, model_root=root), ["chestnut"])
    self.assertEqual(params.get(CHESTNUT)["ref"], "big_ok")
    self.assertEqual(choices.saved_bundle("chestnut", self.path)["ref"], "big_bad")

    c2 = self.path.parent / "c2.json"
    p2 = FakeParams()
    p2.put(CHESTNUT, self._bundle("big_only"))
    (root / "big_only.pkl").write_bytes(b"ok")
    choices.record_manual_choice(p2, "chestnut", c2, model_root=root)
    choices.record_run("chestnut", "big_only", False, c2)
    choices.record_run("chestnut", "big_only", False, c2)
    choices.restore_model_choices(p2, c2, model_root=root)
    self.assertIsNone(p2.get(CHESTNUT))
    self.assertEqual(choices.saved_bundle("chestnut", c2)["ref"], "big_only")
