"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import time
from openpilot.system.hardware import cloud_ready
from concurrent.futures import ThreadPoolExecutor, TimeoutError as FuturesTimeoutError, as_completed
import requests
from requests.exceptions import (SSLError, RequestException, HTTPError)
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.models.helpers import is_bundle_version_compatible
from openpilot.sunnypilot.models.mirrors import candidate_manifest_urls, get_via_doh, is_html_hijack, mark_preferred
from openpilot.cereal import custom


FETCH_BUDGET_S = 20.0  # one refresh over all mirrors; the manager waits for it


class ModelParser:
  """Handles parsing of model data into cereal objects"""

  @staticmethod
  def _parse_download_uri(download_uri_data) -> custom.ModelManagerSP.DownloadUri:
    download_uri = custom.ModelManagerSP.DownloadUri()
    download_uri.uri = download_uri_data.get("url")
    download_uri.sha256 = download_uri_data.get("sha256")
    return download_uri

  @staticmethod
  def _parse_artifact(artifact_data) -> custom.ModelManagerSP.Artifact:
    artifact = custom.ModelManagerSP.Artifact()
    artifact.fileName = artifact_data.get("file_name")
    artifact.downloadUri = ModelParser._parse_download_uri(artifact_data.get("download_uri", {}))
    return artifact

  @staticmethod
  def _parse_model(model_data) -> custom.ModelManagerSP.Model:
    model = custom.ModelManagerSP.Model()

    model.type = model_data.get("type")
    model.artifact = ModelParser._parse_artifact(model_data.get("artifact", {}))
    return model

  @staticmethod
  def _parse_overrides(overrides_data: dict[str, str]) -> list[custom.ModelManagerSP.Override]:
    overrides = []
    for key, value in overrides_data.items():
      override = custom.ModelManagerSP.Override()
      override.key = key
      override.value = value
      overrides.append(override)
    return overrides

  @staticmethod
  def _parse_bundle(bundle) -> custom.ModelManagerSP.ModelBundle:
    model_bundle = custom.ModelManagerSP.ModelBundle()
    model_bundle.index = int(bundle["index"])
    model_bundle.internalName = bundle["short_name"]
    model_bundle.displayName = bundle["display_name"]
    model_bundle.models = [ModelParser._parse_model(model) for model in bundle.get("models",[])]
    model_bundle.status = 0
    model_bundle.generation = int(bundle["generation"])
    model_bundle.environment = bundle["environment"]
    model_bundle.runner = bundle.get("runner", custom.ModelManagerSP.Runner.snpe)
    model_bundle.is20hz = bundle.get("is_20hz", False)
    model_bundle.minimumSelectorVersion = int(bundle["minimum_selector_version"])
    model_bundle.overrides = ModelParser._parse_overrides(bundle.get("overrides", {}))
    model_bundle.ref = bundle.get("ref")

    return model_bundle

  @staticmethod
  def parse_models(json_data: dict) -> list[custom.ModelManagerSP.ModelBundle]:
    found_bundles = [ModelParser._parse_bundle(bundle) for bundle in json_data.get("bundles", [])]
    return [bundle for bundle in found_bundles if is_bundle_version_compatible(bundle.to_dict())]


class ModelCache:
  """Handles caching of model data to avoid frequent remote fetches"""

  def __init__(self, params: Params, cache_timeout: int = int(3600 * 1e9), suffix: str = ""):
    self.params = params
    self.cache_timeout = cache_timeout
    self._LAST_SYNC_KEY = f"ModelManager_LastSyncTime{suffix}"
    self._CACHE_KEY = f"ModelManager_ModelsCache{suffix}"
    self.fetched = False  # by this process: until then the list is whatever an earlier one left

  def _is_expired(self) -> bool:
    """Checks if the cache has expired"""
    current_time = int(time.monotonic() * 1e9)
    last_sync = self.params.get(self._LAST_SYNC_KEY) or 0
    return not last_sync or not 0 <= current_time - last_sync < self.cache_timeout

  def get(self) -> tuple[dict, bool]:
    """
    Retrieves cached model data and expiration status atomically.
    Returns: Tuple of (cached_data, is_expired)
    If no cached data exists or on error, returns an empty dict
    """
    try:
      cached_data = self.params.get(self._CACHE_KEY)
      if not cached_data:
        cloudlog.warning("No cached model data available")
        return {}, True
      return cached_data, self._is_expired()
    except Exception as e:
      cloudlog.exception(f"Error retrieving cached model data: {str(e)}")
      return {}, True

  def set(self, data: dict) -> None:
    """Updates the cache with new model data"""
    self.fetched = True
    self.params.put(self._CACHE_KEY, data, block=True)
    self.params.put(self._LAST_SYNC_KEY, int(time.monotonic() * 1e9), block=True)


class ModelFetcher:
  """Handles fetching and caching of model data from remote source"""
  MODEL_URL = "https://raw.githubusercontent.com/sunnypilot/sunnypilot-models/refs/heads/gh-pages/docs/driving_models_v25.json"
  MODEL_URL_CHESTNUT = "https://raw.githubusercontent.com/sunnypilot/sunnypilot-models/refs/heads/gh-pages/docs/driving_models_chestnut_v28.json"

  MODEL_SOURCES = {
    "qcom": (MODEL_URL, ""),
    "chestnut": (MODEL_URL_CHESTNUT, "_Chestnut"),
  }

  def __init__(self, params: Params):
    self.params = params
    self.model_parser = ModelParser()
    self.model_caches = {
      source: ModelCache(params, suffix=suffix)
      for source, (_, suffix) in self.MODEL_SOURCES.items()
    }
    self._refetched: set[str] = set()
    self.retry_at = {}
    self.failures = {}
    self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix="manifest")
    self.params.put("ModelManager_ActiveJson", {
      "qcom": self.MODEL_URL,
      "chestnut": self.MODEL_URL_CHESTNUT,
    }, block=True)

  @staticmethod
  def active_source(chestnut_present: bool) -> str:
    return "chestnut" if chestnut_present else "qcom"

  def _try_fetch_candidate(self, idx: int, candidate_url: str, timeout: tuple[float, float]) -> tuple[dict, list[custom.ModelManagerSP.ModelBundle]] | None:
    try:
      response = requests.get(candidate_url, timeout=timeout)
    except (ConnectionError, SSLError, RequestException):
      if idx == 0:
        raise
      doh_resp = get_via_doh(candidate_url, timeout=(2.5, 5.0))
      if doh_resp is None:
        raise
      response = doh_resp

    if response.status_code == 404:
      cloudlog.error(f"Models URL returned 404 Not Found: {candidate_url}")
      raise HTTPError(f"404 Not Found: {candidate_url}", response=response)

    response.raise_for_status()

    if is_html_hijack(response):
      cloudlog.warning(f"HTML hijack response while fetching models ({candidate_url}), trying next candidate")
      return None

    json_data = response.json()
    parsed = self.model_parser.parse_models(json_data)
    if parsed:
      return json_data, parsed
    return None

  def _fetch_and_cache_models(self, source: str) -> list[custom.ModelManagerSP.ModelBundle] | None:
    """Fetches fresh model data from remote and updates cache.
    Tries the preferred/origin source first with a tight timeout, then races China mirrors in parallel
    so dead or carrier-blocked mirrors never stall model list updates.
    Returns None on transport errors. Raises on 404 and other fatal HTTP errors when all candidates fail.
    """
    model_url, _ = self.MODEL_SOURCES[source]
    candidates = candidate_manifest_urls(model_url)
    last_http_error: HTTPError | None = None
    deadline = time.monotonic() + FETCH_BUDGET_S

    def _run_one(idx: int, url: str, timeout: tuple[float, float]):
      try:
        res = self._try_fetch_candidate(idx, url, timeout)
        if res is None:
          cloudlog.warning(f"Empty/invalid manifest from {url}, trying next candidate")
        return idx, url, res, None
      except HTTPError as e:
        cloudlog.warning(f"Manifest HTTP error ({url}), trying next candidate")
        return idx, url, None, e
      except ValueError as e:
        cloudlog.warning(f"Invalid JSON manifest ({url}, possible DNS hijack): {e}")
        return idx, url, None, None
      except ConnectionError as e:
        cloudlog.warning(f"DNS/connection error while fetching models ({url}): {e}")
        return idx, url, None, None
      except SSLError as e:
        cloudlog.warning(f"SSL error while fetching models ({url}): {e}")
        return idx, url, None, None
      except RequestException as e:
        cloudlog.warning(f"Request transport error while fetching models ({url}): {e}")
        return idx, url, None, None
      except Exception as e:
        cloudlog.exception(f"Unexpected error fetching models ({url}): {e}")
        return idx, url, None, None

    # 1. Try primary (origin or persisted winning mirror) first with tight connect/read timeout
    first_idx, first_url = candidates[0]
    first_timeout = (3.0, 5.0) if len(candidates) > 1 else (5.0, 10.0)
    first = self.pool.submit(_run_one, first_idx, first_url, first_timeout)
    try:
      idx, url, res, http_err = first.result(timeout=FETCH_BUDGET_S)
    except FuturesTimeoutError:
      first.cancel()
      return None
    if res is not None:
      json_data, parsed = res
      self.model_caches[source].set(json_data)
      if len(candidates) > 1:
        mark_preferred("manifest", idx)
      cloudlog.debug(f"Successfully updated models cache for {source} via {url}")
      return parsed
    if http_err is not None:
      last_http_error = http_err

    # 2. Race remaining mirrors in bounded parallel waves (first valid manifest wins immediately)
    remaining = candidates[1:]
    if remaining:
      wave_size = 2
      for start in range(0, len(remaining), wave_size):
        if time.monotonic() >= deadline:
          cloudlog.warning(f"Giving up on the {source} manifest until the next refresh")
          break
        wave = remaining[start:start + wave_size]
        futs = []
        try:
          futs = [self.pool.submit(_run_one, c_idx, c_url, (3.0, 6.0)) for c_idx, c_url in wave]
          for fut in as_completed(futs, timeout=max(0.1, deadline - time.monotonic())):
            w_idx, w_url, w_res, w_err = fut.result()
            if w_res is not None:
              json_data, parsed = w_res
              self.model_caches[source].set(json_data)
              mark_preferred("manifest", w_idx)
              cloudlog.warning(f"Updated models cache for {source} via mirror #{w_idx} ({w_url})")
              return parsed
            if w_err is not None:
              last_http_error = w_err
        except FuturesTimeoutError:
          pass  # the deadline above ends it
        finally:
          for future in futs:
            future.cancel()

    if last_http_error is not None:
      raise last_http_error
    return None

  @staticmethod
  def _cache_matches_source(source: str, cached_data: dict) -> bool:
    bundles = cached_data.get("bundles", [])
    if source == "chestnut":
      return any(bundle.get("is_big") is True for bundle in bundles)
    return not any(bundle.get("is_big") is True for bundle in bundles)

  def get_bundles_for_source(self, source: str) -> list[custom.ModelManagerSP.ModelBundle]:
    if source not in self.MODEL_SOURCES:
      cloudlog.warning(f"Unknown model source: {source}")
      return []

    cached_data, is_expired = self.model_caches[source].get()

    if cached_data and not is_expired:
      # a source is refetched over a mismatch at most once per process: if the fresh
      # manifest still mismatches, the URL is authoritative and the cache is trusted
      if self._cache_matches_source(source, cached_data) or source in self._refetched:
        try:
          parsed = self.model_parser.parse_models(cached_data)
        except Exception:
          cloudlog.warning(f"Failed to parse cached models for {source}; refetching", exc_info=True)
        else:
          if parsed:
            cloudlog.debug(f"Using valid cached models data for source {source}")
            return parsed
          # a source-matching cache that yields no valid bundles is stale (e.g. an old
          # manifest version) - do not trust it, refetch so the source is repopulated
          cloudlog.warning(f"Cached models for {source} have no valid bundles; refetching")
      else:
        cloudlog.warning(f"Cached models for {source} not valid; refetching once")

    if time.monotonic() >= self.retry_at.get(source, 0) and cloud_ready.ready("catalog"):
      try:
        fetched_bundles = self._fetch_and_cache_models(source)
      except HTTPError:
        fetched_bundles = None
      if fetched_bundles is not None:
        self._refetched.add(source)
        self.failures.pop(source, None)
        self.retry_at.pop(source, None)
        return fetched_bundles
      self.failures[source] = min(6, self.failures.get(source, 0)+1)
      self.retry_at[source] = time.monotonic() + min(120, 2**self.failures[source]*2)
    if not cached_data or (not self._cache_matches_source(source, cached_data) and source not in self._refetched):
      return []


    try:
      return self.model_parser.parse_models(cached_data)
    except Exception:
      return []


def get_cached_bundles(params: Params, source: str) -> list[custom.ModelManagerSP.ModelBundle]:

  if source not in ModelFetcher.MODEL_SOURCES:
    cloudlog.warning(f"Unknown model source: {source}")
    return []
  _, suffix = ModelFetcher.MODEL_SOURCES[source]
  cached_data = params.get(f"ModelManager_ModelsCache{suffix}")
  if not cached_data:
    return []
  try:
    return ModelParser.parse_models(cached_data)
  except Exception as e:
    cloudlog.warning(f"Failed to parse cached models for source {source}: {e}")
    return []


if __name__ == "__main__":
  from openpilot.selfdrive.modeld.helpers import chestnut_present
  params = Params()
  model_fetcher = ModelFetcher(params)
  bundles = model_fetcher.get_bundles_for_source(ModelFetcher.active_source(chestnut_present()))
  for bundle in bundles:
    for model in bundle.models:
      model_overrides = {override.key: override.value for override in bundle.overrides}
      print(f"Bundle: {bundle.internalName}, Type: {model.type}, Status: {bundle.status}, Overrides: {model_overrides}")
      print(f"Artifact: {model.artifact.fileName}, Download URI: {model.artifact.downloadUri.uri}")
