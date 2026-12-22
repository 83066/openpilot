"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from __future__ import annotations

import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.models.fetcher import ModelCache, ModelFetcher

# stamped on the big-model catalog: it is jetlink's list, not sunnypilot's
JETLINK_KEY = "jetlink"
OTHER_CATALOG_KEY = "other_catalog"


def _is_jetlinks(catalog) -> bool:
  return isinstance(catalog, dict) and catalog.get(JETLINK_KEY) is True


def _use_jetlink_big_catalog(params: Params) -> bool:
  """Always prioritize Chestnut's native catalog whenever Chestnut has been seen or Jetlink is off."""
  if params.get_bool("ChestnutSeen"):
    return False
  return bool(jetlink_adapter.link_on() and jetlink_adapter.lists_big_models())


class BigCatalogCache(ModelCache):
  """Publish the current hardware's catalog and keep the other as an offline fallback."""

  def __init__(self, params: Params, suffix: str, fetcher: ModelFetcherZP):
    super().__init__(params, suffix=suffix)
    self._fetcher = fetcher

  def for_hardware(self, jetlink: bool, cached: dict | None = None) -> dict:
    if cached is None:
      cached, _ = super().get()
    if not isinstance(cached, dict):
      return {}
    for catalog in (cached, cached.get(OTHER_CATALOG_KEY, {})):
      if isinstance(catalog, dict) and catalog.get("bundles") and _is_jetlinks(catalog) == jetlink:
        return {key: value for key, value in catalog.items() if key != OTHER_CATALOG_KEY}
    return {}

  def _with_other(self, catalog: dict, jetlink: bool, cached: dict | None = None) -> dict:
    other = self.for_hardware(not jetlink, cached)
    return {**catalog, OTHER_CATALOG_KEY: other} if other else catalog

  def set(self, data: dict) -> None:
    super().set(self._with_other(data, _is_jetlinks(data)))

  def get(self) -> tuple[dict, bool]:
    cached_data, is_expired = super().get()
    jetlink = _use_jetlink_big_catalog(self.params)
    self._fetcher.show_jetlink_list(jetlink)
    if isinstance(cached_data, dict) and cached_data.get("bundles") and _is_jetlinks(cached_data) == jetlink:
      return cached_data, is_expired
    matching = self.for_hardware(jetlink, cached_data)
    published = self._with_other(matching, jetlink, cached_data)
    if published != cached_data:
      self.params.put(self._CACHE_KEY, published, block=True)
      self.params.put(self._LAST_SYNC_KEY, 0, block=True)
    return matching, True


class ModelFetcherZP(ModelFetcher):
  """sunnypilot's fetcher, with the big-model list jetlink's when no chestnut is fitted: the model
  index, every big model a Jetson can run, in its folders (jetlink_adapter.big_catalog). With a
  chestnut it is sunnypilot's own catalog, as fetched."""

  def __init__(self, params: Params):
    super().__init__(params)
    self.big_cache = BigCatalogCache(params, self.MODEL_SOURCES["chestnut"][1], self)
    self.model_caches["chestnut"] = self.big_cache
    self._retry_catalog_after: dict[tuple[str, bool], float] = {}
    # what the base just put
    self._active_json: dict[str, str] | None = {"qcom": self.MODEL_URL, "chestnut": self.MODEL_URL_CHESTNUT}
    self.show_jetlink_list(_is_jetlinks(params.get(self.big_cache._CACHE_KEY)))

  def show_jetlink_list(self, jetlink: bool) -> None:
    """ModelManager_ActiveJson without the chestnut catalog while jetlink's list stands in for it,
    so sunnylink lists the comma's cached copy rather than sunnypilot's."""
    active = {"qcom": self.MODEL_URL} if jetlink else {"qcom": self.MODEL_URL, "chestnut": self.MODEL_URL_CHESTNUT}
    if active != self._active_json:
      self.params.put("ModelManager_ActiveJson", active, block=True)
      self._active_json = active

  def _fetch_and_cache_models(self, source: str):
    jetlink = source == "chestnut" and _use_jetlink_big_catalog(self.params)
    catalog = (source, jetlink)
    if time.monotonic() < self._retry_catalog_after.get(catalog, 0):
      return None
    parsed = None
    try:
      parsed = self._fetch_jetlink_catalog() if jetlink else super()._fetch_and_cache_models(source)
    finally:  # also when it raises, or the manager would go through every mirror again each second
      if not parsed:
        self._retry_catalog_after[catalog] = time.monotonic() + 30
    return parsed

  def _fetch_jetlink_catalog(self):
    from openpilot.sunnypilot.models.helpers import REQUIRED_JSON_VERSION
    catalog = jetlink_adapter.big_catalog(REQUIRED_JSON_VERSION)
    if catalog is None:  # offline, or no jetlink: the cache stands
      return None
    catalog = {**catalog, JETLINK_KEY: True}
    try:
      parsed = self.model_parser.parse_models(catalog)
    except Exception:
      cloudlog.exception("jetlink's big-model list does not parse")
      return None
    if parsed:
      self.big_cache.set(catalog)
    return parsed
