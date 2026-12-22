"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import pickle
from types import SimpleNamespace

import numpy as np

from openpilot.common.hardware import hw
from openpilot.common.test import OpenpilotTestCase
import openpilot.sunnypilot.modeld_v2.modeld as modeld_module
from openpilot.sunnypilot.modeld_v2.constants import Meta
from openpilot.sunnypilot.modeld_v2.meta_20hz import Meta20hz
from openpilot.sunnypilot.modeld_v2.meta_helper import load_meta_constants, meta_constants_of
from openpilot.sunnypilot.modeld_v2.tests import helpers as tests_helpers
from openpilot.sunnypilot.modeld_v2.tests.outputs import model_outputs
from openpilot.sunnypilot.modeld_v2.tests.helpers import DummyModel, DummyBundle, CAM_W, CAM_H
from openpilot.sunnypilot.models.split_model_constants import SplitModelConstants

tmp_path = tests_helpers.tmp_path


class TestFallback(OpenpilotTestCase):
  def test_find_dual_model_in_bundle(self, tmp_path, monkeypatch):
    lebowski_file = 'driving_lebowski.pkl'
    tsfdo_file = 'driving_tsfdo.pkl'
    (tmp_path / lebowski_file).write_bytes(b'fkasdjfkljf')
    (tmp_path / tsfdo_file).write_bytes(b'dskfajklsdjlsfka')

    monkeypatch.setattr(hw.Paths, 'model_root', staticmethod(lambda: str(tmp_path)))
    big_bundle = DummyBundle(models=[DummyModel('supercombo', lebowski_file)])
    small_bundle = DummyBundle(models=[DummyModel('supercombo', tsfdo_file)])
    big_pkl = modeld_module._find_driving_pkl(big_bundle)
    small_pkl = modeld_module._find_driving_pkl(small_bundle)

    assert big_pkl is not None and lebowski_file in big_pkl
    assert small_pkl is not None and tsfdo_file in small_pkl

  def test_local_models_and_init_modelstate_fallback(self, tmp_path, monkeypatch):
    monkeypatch.setattr(hw.Paths, 'model_root', staticmethod(lambda: str(tmp_path)))
    # Loader behavior must not depend on whichever model a live catalog lists
    # last today. Keep both artifacts local.
    big_bundle = DummyBundle(models=[DummyModel('supercombo', 'driving_test_big_tinygrad.pkl')])
    small_bundle = DummyBundle(models=[DummyModel('supercombo', 'driving_test_small_tinygrad.pkl')])

    oob_bytes = pickle.dumps(tests_helpers.make_pkl_data(tests_helpers.ARCHETYPES['supercombo_non20hz']))
    monkeypatch.setattr(modeld_module, 'load_model', lambda path, **_: pickle.loads(open(path, 'rb').read()))

    for bundle in (big_bundle, small_bundle):
      (tmp_path / bundle.models[0].artifact.fileName).write_bytes(oob_bytes)

    monkeypatch.setattr(modeld_module, 'get_active_bundle', lambda params=None, *, chestnut=None: small_bundle)
    assert modeld_module.ModelState(CAM_W, CAM_H, chestnut=False).chestnut is False

    monkeypatch.setattr(modeld_module, 'get_active_bundle', lambda params=None, *, chestnut=None: big_bundle)
    try:
      assert modeld_module.ModelState(CAM_W, CAM_H, chestnut=True).chestnut is True
    except Exception as e:
      assert "AMD" in str(e) or "device" in str(e).lower()

  def _small_load(self, monkeypatch, *, broken=(), loads_only=(), backups=("one", "two"), big_in_charge=False):
    """Runs load_small_model; returns what it gave, the models tried and what was recorded about them."""
    bundles = {ref: SimpleNamespace(ref=ref, displayName=ref, generation=12, is20hz=True) for ref in ("active", *backups)}
    tried, recorded = [], []

    class Model:
      def __init__(self, cam_w, cam_h, chestnut, bundle=None):
        self.ref = "active" if bundle is None else bundle.ref
        tried.append(self.ref)
        if self.ref in broken:
          raise RuntimeError("does not load")

      def warmup(self):
        if self.ref in loads_only:
          if loads_only[self.ref] is None:
            raise RuntimeError("does not run")
          return loads_only[self.ref]
        return model_outputs()

    monkeypatch.setattr(modeld_module, "ModelState", Model)
    monkeypatch.setattr(modeld_module, "get_active_bundle", lambda params=None, *, chestnut=None: bundles["active"])
    monkeypatch.setattr(modeld_module, "runnable_fallbacks", lambda source, *, exclude_ref: [{"ref": r} for r in backups if r != exclude_ref])
    monkeypatch.setattr(modeld_module, "_parse_active_bundle", lambda raw: bundles[raw["ref"]])
    monkeypatch.setattr(modeld_module, "record_run", lambda source, ref, ok: recorded.append((source, ref, ok)))
    try:
      res = modeld_module.load_small_model(CAM_W, CAM_H, big_in_charge=big_in_charge)
      return (None if res is None else res.ref), tried, recorded
    except RuntimeError as e:
      return str(e), tried, recorded

  def test_a_good_small_model_is_run_once_and_remembered(self, monkeypatch):
    assert self._small_load(monkeypatch) == ("active", ["active"], [("qcom", "active", True)])

  def test_a_small_model_that_does_not_load_gives_way_to_the_earlier_one(self, monkeypatch):
    assert self._small_load(monkeypatch, broken=("active",)) == (
      "one", ["active", "one"], [("qcom", "active", False), ("qcom", "one", True)])

  def test_a_small_model_that_loads_but_does_not_run_gives_way_too(self, monkeypatch):
    for output in (None, {}, {"meta": np.zeros(3)}, {"plan": None}, {"plan": np.array([])},
                   {"plan": np.zeros((1, 33, 15), dtype=np.float32)},
                   {"plan": np.zeros(1, dtype=np.float32)}, {"plan": np.zeros((1, 1, 15), dtype=np.float32)},
                   {"plan": np.zeros((1, 33, 4), dtype=np.float32)},
                   {"plan": np.zeros((1, 33, 15), dtype=np.int32)},
                   {"plan": np.full((1, 33, 15), np.nan, dtype=np.float32)},
                   {"plan": np.full((1, 33, 15), np.inf, dtype=np.float32)}):
      used, tried, _ = self._small_load(monkeypatch, loads_only={"active": output})
      assert (used, tried) == ("one", ["active", "one"]), output

  def test_every_earlier_model_is_tried(self, monkeypatch):
    used, tried, recorded = self._small_load(monkeypatch, broken=("active",), loads_only={"one": None})
    assert (used, tried) == ("two", ["active", "one", "two"])
    assert recorded == [("qcom", "active", False), ("qcom", "one", False), ("qcom", "two", True)]

  def test_without_a_usable_earlier_one(self, monkeypatch):
    # nothing to drive with: load or warmup error stands when no big model is in charge
    assert self._small_load(monkeypatch, broken=("active", "one"), backups=("one",))[:2] == ("does not load", ["active", "one"])
    assert self._small_load(monkeypatch, loads_only={"active": None}, backups=())[:2] == ("does not run", ["active"])
    # with a working big model in charge, a failed small backup returns None instead of an unverified model
    assert self._small_load(monkeypatch, loads_only={"active": None}, backups=(), big_in_charge=True)[:2] == (None, ["active"])

  def test_the_meta_layout_goes_with_the_model_that_made_the_output(self, monkeypatch):
    # the GPU drops while a backup of another kind stands by. The two layouts are equal today; this keeps it right if they part
    big = SimpleNamespace(meta_constants=load_meta_constants(DummyBundle(is_20hz=True)))
    small = SimpleNamespace(meta_constants=load_meta_constants(DummyBundle(is_20hz=False)))
    startup = big.meta_constants
    assert meta_constants_of(big, startup) is Meta20hz
    assert meta_constants_of(small, startup) is Meta
    assert meta_constants_of(SimpleNamespace(), startup) is Meta20hz  # jetlink's wrapper and the built-in model

  def test_a_loaded_model_knows_its_own_meta_layout(self, tmp_path, monkeypatch):
    monkeypatch.setattr(hw.Paths, 'model_root', staticmethod(lambda: str(tmp_path)))
    monkeypatch.setattr(modeld_module, 'load_model', lambda path, **_: pickle.loads(open(path, 'rb').read()))
    # the slot says 20 Hz (a big model, say); the backup handed in does not
    monkeypatch.setattr(modeld_module, 'get_active_bundle', lambda params=None, *, chestnut=None: DummyBundle(is_20hz=True))
    backup = DummyBundle(models=[DummyModel('supercombo', 'backup.pkl')], generation=9)
    (tmp_path / 'backup.pkl').write_bytes(pickle.dumps(tests_helpers.make_pkl_data(tests_helpers.ARCHETYPES['supercombo_non20hz'])))
    model = modeld_module.ModelState(CAM_W, CAM_H, chestnut=False, bundle=backup)
    assert model.meta_constants is Meta
    assert model.constants.MODEL_FREQ == SplitModelConstants.MODEL_FREQ, "a fallback must not change the control rate"
