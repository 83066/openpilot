"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import pytest

from openpilot.sunnypilot.models import default_bootstrap
from openpilot.sunnypilot.models.default_bootstrap import (CARRY_OVER_KEY, DEFAULT_MODEL_SHORT_NAME, carry_over_picks,
                                                            find_default_bundle, maybe_apply_default_model)
from openpilot.sunnypilot.models.helpers import REQUIRED_JSON_VERSION
from openpilot.sunnypilot.system import opc4_model_choices

FM_REF = "b74f5189a74446015c0cf78a4a9f0134a347ae3b"


class FakeBundle:
  def __init__(self, index, internal_name, ref="", display_name=""):
    self.index = index
    self.internalName = internal_name
    self.ref = ref
    self.displayName = display_name or internal_name

  def to_dict(self):
    return {"ref": self.ref, "internalName": self.internalName}


class FakeParams:
  """dict-backed stand-in for the get/put surface the bootstrap uses"""
  def __init__(self, initial=None):
    self._store = dict(initial or {})

  def get(self, key):
    return self._store.get(key)

  def put(self, key, val):
    self._store[key] = val

  def get_bool(self, key):
    return bool(self._store.get(key, False))

  def put_bool(self, key, val):
    self._store[key] = bool(val)

  def remove(self, key):
    self._store.pop(key, None)


def _available_with_fm():
  return [FakeBundle(0, "C210M", "aaaa"), FakeBundle(28, DEFAULT_MODEL_SHORT_NAME, FM_REF, "Firehose Model"), FakeBundle(5, "NV", "bbbb")]


class TestFindDefaultBundle:
  def test_matches_by_short_name(self):
    assert find_default_bundle(_available_with_fm()).ref == FM_REF

  def test_highest_index_wins_when_rebuilt(self):
    bundles = [FakeBundle(28, "FM", "old"), FakeBundle(61, "FM", "new")]
    assert find_default_bundle(bundles).ref == "new"

  def test_ignores_fm_without_ref(self):
    assert find_default_bundle([FakeBundle(28, "FM", "")]) is None

  def test_none_when_absent(self):
    assert find_default_bundle([FakeBundle(0, "C210M", "aaaa")]) is None


class TestDefaultModelBootstrap:
  def test_queues_firehose_when_nothing_active(self):
    params = FakeParams()
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") == FM_REF
    assert params.get_bool("DefaultModelApplied") is True

  def test_offline_is_noop_and_retries(self):
    params = FakeParams()
    maybe_apply_default_model(params, [FakeBundle(0, "C210M", "aaaa")])
    assert params.get("ModelManager_DownloadRef") is None
    assert params.get_bool("DefaultModelApplied") is False
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") == FM_REF
    assert params.get_bool("DefaultModelApplied") is True

  def test_existing_active_bundle_is_respected(self):
    params = FakeParams({"ModelManager_ActiveBundle": {"ref": "aaaa"}})
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") is None
    assert params.get_bool("DefaultModelApplied") is True

  def test_chestnut_selection_does_not_count(self):
    params = FakeParams({"ModelManager_ActiveBundleChestnut": {"ref": "cccc"}})
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") == FM_REF

  def test_user_queued_download_wins(self):
    params = FakeParams({"ModelManager_DownloadRef": "aaaa"})
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") == "aaaa"
    assert params.get_bool("DefaultModelApplied") is False

  def test_applied_once_then_left_alone(self):
    params = FakeParams({"DefaultModelApplied": True})
    maybe_apply_default_model(params, _available_with_fm())
    assert params.get("ModelManager_DownloadRef") is None


OLD = REQUIRED_JSON_VERSION - 1
QCOM, CHESTNUT = "ModelManager_ActiveBundle", "ModelManager_ActiveBundleChestnut"


def stored(ref, name, version=OLD):
  return {"ref": ref, "internalName": name, "minimumSelectorVersion": version}


@pytest.fixture(autouse=True)
def fresh_process():
  default_bootstrap._carry_over_queued.clear()


def cleared_by_validation(params, source="qcom"):
  """What validate_active_bundles does to a slot it rejects: clears it and hands back the pick."""
  key = QCOM if source == "qcom" else CHESTNUT
  raw = params.get(key)
  params.remove(key)
  return {source: raw}


class TestCarryOverPicks:
  """A selector bump or a rebuilt catalog entry must not drop a device back to the stock model."""

  def test_a_stale_pick_is_requeued_by_its_ref(self):
    params = FakeParams({QCOM: stored(FM_REF, "FM")})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, cleared_by_validation(params))
    assert params.get("ModelManager_DownloadRef") == FM_REF
    assert params.get(CARRY_OVER_KEY) == {"qcom": {"ref": FM_REF, "internalName": "FM"}}

  def test_a_rebuilt_model_is_found_by_its_short_name(self):
    params = FakeParams({QCOM: stored("old-ref", "FM")})
    carry_over_picks(params, {"qcom": [FakeBundle(28, "FM", "new"), FakeBundle(61, "FM", "newer")], "chestnut": []},
                     cleared_by_validation(params))
    assert params.get("ModelManager_DownloadRef") == "newer"

  def test_offline_keeps_the_pick_until_the_catalog_arrives(self):
    params = FakeParams({QCOM: stored(FM_REF, "FM")})
    carry_over_picks(params, {"qcom": [], "chestnut": []}, cleared_by_validation(params))
    assert params.get("ModelManager_DownloadRef") is None
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get("ModelManager_DownloadRef") == FM_REF

  def test_the_pick_is_dropped_once_the_slot_is_filled(self):
    params = FakeParams({QCOM: stored(FM_REF, "FM")})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, cleared_by_validation(params))
    params.put(QCOM, stored(FM_REF, "FM", REQUIRED_JSON_VERSION))
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get(CARRY_OVER_KEY) is None

  def test_a_model_the_new_catalog_lacks_falls_back_to_the_default(self):
    params = FakeParams({QCOM: stored("gone", "GONE")})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, cleared_by_validation(params))
    assert params.get("ModelManager_DownloadRef") is None
    assert params.get(CARRY_OVER_KEY) is None

  def test_a_failed_download_is_not_requeued_in_the_same_process(self):
    params = FakeParams({QCOM: stored(FM_REF, "FM")})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, cleared_by_validation(params))
    params.remove("ModelManager_DownloadRef")
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get("ModelManager_DownloadRef") is None
    assert params.get(CARRY_OVER_KEY) is not None  # retried after a restart

  def test_the_big_model_slot_is_carried_too(self):
    params = FakeParams({CHESTNUT: stored("big", "CTV3M")})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": [FakeBundle(3, "CTV3M", "big")]},
                     cleared_by_validation(params, "chestnut"))
    assert params.get("ModelManager_DownloadRef") == "big"

  def test_a_current_pick_whose_catalog_entry_changed_is_carried(self):
    # a big model picked from jetlink's list, then from sunnypilot's once a chestnut is fitted: the pick parses
    # but no longer matches its entry, so validation clears it at the selector version it already had
    params = FakeParams({CHESTNUT: stored("mdv3", "MDMV3", REQUIRED_JSON_VERSION)})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": [FakeBundle(16, "MDMV3", "mdv3")]},
                     cleared_by_validation(params, "chestnut"))
    assert params.get("ModelManager_DownloadRef") == "mdv3"

  def test_nothing_cleared_is_left_alone(self):
    params = FakeParams({QCOM: stored(FM_REF, "FM", REQUIRED_JSON_VERSION)})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get("ModelManager_DownloadRef") is None
    assert params.get(CARRY_OVER_KEY) is None

  def test_a_stand_in_does_not_end_the_wait_for_the_pick(self):
    slot = stored("stand-in", "NV", REQUIRED_JSON_VERSION)
    params = FakeParams({QCOM: slot, CARRY_OVER_KEY: {"qcom": {"ref": FM_REF, "internalName": "FM", "fallback": "stand-in"}}})
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get("ModelManager_DownloadRef") == FM_REF
    assert params.get(QCOM) == slot
    # any other bundle in the slot is the pick itself or a newer one
    params.put(QCOM, stored("aaaa", "C210M", REQUIRED_JSON_VERSION))
    carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
    assert params.get(CARRY_OVER_KEY) is None

  def test_a_cleared_stand_in_does_not_replace_the_pick(self):
    params = FakeParams({QCOM: stored("stand-in", "NV"),
                         CARRY_OVER_KEY: {"qcom": {"ref": FM_REF, "internalName": "FM", "fallback": "stand-in"}}})
    carry_over_picks(params, {"qcom": [], "chestnut": []}, cleared_by_validation(params))
    assert params.get(CARRY_OVER_KEY) == {"qcom": {"ref": FM_REF, "internalName": "FM"}}

  def test_a_pick_listed_again_is_queued_again(self, monkeypatch):
    monkeypatch.setattr(opc4_model_choices, "relist_saved_pick",
                        lambda source, refs: {"ref": FM_REF, "internalName": "FM"} if source == "qcom" else None)
    for slot, pending in ((None, {}), (stored("stand-in", "NV", REQUIRED_JSON_VERSION), {"fallback": "stand-in"})):
      default_bootstrap._carry_over_queued.clear()
      params = FakeParams({QCOM: slot} if slot else {})
      carry_over_picks(params, {"qcom": _available_with_fm(), "chestnut": []}, {})
      assert params.get("ModelManager_DownloadRef") == FM_REF
      assert params.get(CARRY_OVER_KEY) == {"qcom": {"ref": FM_REF, "internalName": "FM", **pending}}

  def test_a_miss_names_its_list_and_whether_it_is_new(self, monkeypatch):
    calls = []
    monkeypatch.setattr(opc4_model_choices, "mark_catalog_missing", lambda source, ref, **kw: calls.append(kw))
    two, one = [FakeBundle(1, "A", "a"), FakeBundle(2, "B", "b")], [FakeBundle(1, "A", "a")]
    for bundles, stale in ((two, ()), (two[::-1], ("qcom",)), (one, ())):
      params = FakeParams({QCOM: stored("gone", "GONE")})
      carry_over_picks(params, {"qcom": bundles, "chestnut": []}, cleared_by_validation(params), frozenset(stale))
    assert [c["count"] for c in calls] == [True, False, False]
    assert calls[0]["catalog_id"] == calls[1]["catalog_id"] != calls[2]["catalog_id"]


def test_the_queued_default_is_reported_as_automatic():
  params = FakeParams()
  assert maybe_apply_default_model(params, _available_with_fm()) == FM_REF
  assert maybe_apply_default_model(params, _available_with_fm()) is None

def test_isolated_default_is_not_requeued_until_cooldown_ends(monkeypatch):
  params = FakeParams()
  bundles = _available_with_fm()
  monkeypatch.setattr(default_bootstrap, "is_set_aside", lambda source, raw: source == "qcom" and raw["ref"] == FM_REF)
  assert maybe_apply_default_model(params, bundles) is None
  assert not params.get_bool("DefaultModelApplied")
  carry_over_picks(params, {"qcom": bundles}, {"qcom": stored(FM_REF, "FM")})
  assert params.get("ModelManager_DownloadRef") is None
  assert FM_REF not in default_bootstrap._carry_over_queued
  monkeypatch.setattr(default_bootstrap, "is_set_aside", lambda *_: False)
  assert maybe_apply_default_model(params, bundles) == FM_REF
