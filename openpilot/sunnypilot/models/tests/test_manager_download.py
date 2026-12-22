"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import asyncio
import concurrent.futures
import contextlib
import dataclasses
import hashlib
import http.server
import math
import os
import pathlib
import random
import re
import requests
import tempfile
import threading
import time
import unittest
from contextlib import contextmanager
from typing import Any
from unittest import mock

from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.models import manager as manager_module
from openpilot.sunnypilot.models.fetcher import ModelFetcher, ModelParser, get_cached_bundles
from openpilot.sunnypilot.models import helpers
from openpilot.sunnypilot.models.helpers import (ACTIVE_BUNDLE_KEYS, get_active_bundle, get_active_source, get_selected_bundle,
                                                  resolve_bundle_by_ref, validate_active_bundles)
from openpilot.sunnypilot.models.model_name import DEFAULT_BIG_MODEL_REF
from openpilot.sunnypilot.models.manager import DownloadCancelled, ModelManagerSP

# the model manager's catalog as fetched, never jetlink's list in its place
# (jetlink_adapter.big_catalog): that depends on the checkout and reaches the network
_catalog_as_fetched = mock.patch("openpilot.sunnypilot.jetlink_adapter.lists_big_models", return_value=False)


def setUpModule():
  _catalog_as_fetched.start()


def tearDownModule():
  _catalog_as_fetched.stop()

FILE_NAME = 'driving_test_tinygrad.pkl'
# fixed-seed random bytes: every piece differs, so a misplaced piece changes the file
WHOLE_BODY = random.Random(0).randbytes(10_240)
PIECE_SIZE = 1000  # bytes per test piece -> 11 pieces, the last one short
NUM_PIECES = math.ceil(len(WHOLE_BODY) / PIECE_SIZE)


def sha256(data: bytes) -> str:
  return hashlib.sha256(data).hexdigest()


def piece_range(index: int) -> tuple[int, int]:
  start = index * PIECE_SIZE
  return start, min(start + PIECE_SIZE, len(WHOLE_BODY)) - 1


@dataclasses.dataclass
class ServerState:
  request_ranges: list[tuple[int, int] | None] = dataclasses.field(default_factory=list)  # None: no (honored) Range header
  request_encodings: list[str | None] = dataclasses.field(default_factory=list)  # Accept-Encoding of every request
  fail_ranges: dict[tuple[int, int], int] = dataclasses.field(default_factory=dict)  # range -> HTTP status, every time
  fail_times: dict[tuple[int, int], int] = dataclasses.field(default_factory=dict)  # range -> how many more requests 503
  short_once: set[tuple[int, int]] = dataclasses.field(default_factory=set)  # ranges whose first answer is cut short
  stall_ranges: set[tuple[int, int]] = dataclasses.field(default_factory=set)
  stall_event: threading.Event | None = None
  stall_released_by_event: bool | None = None
  support_ranges: bool = True
  corrupt: bool = False


class DownloadHandler(http.server.BaseHTTPRequestHandler):
  state = ServerState()

  def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
    pass

  def do_GET(self):
    state = self.state
    body = WHOLE_BODY
    if state.corrupt:
      # flip every bit of one mid-file byte: same size, so only the hash check can catch it
      body = body[:5000] + bytes([body[5000] ^ 0xFF]) + body[5001:]

    rng = None
    match = re.fullmatch(r'bytes=(\d+)-(\d+)', self.headers.get('Range', ''))
    if match and state.support_ranges:
      rng = (int(match.group(1)), int(match.group(2)))
    state.request_ranges.append(rng)
    state.request_encodings.append(self.headers.get('Accept-Encoding'))

    if rng is not None:
      status = state.fail_ranges.get(rng)
      if status is None and state.fail_times.get(rng, 0) > 0:
        state.fail_times[rng] -= 1
        status = 503
      if status is not None:
        self.send_response(status)
        self.end_headers()
        return

    if rng is None:
      payload = body
      self.send_response(200)
    else:
      start, end = rng
      payload = body[start:end + 1]
      self.send_response(206)
      self.send_header('Content-Range', f'bytes {start}-{end}/{len(body)}')
      if rng in state.short_once:
        state.short_once.discard(rng)
        payload = payload[:100]
    self.send_header('Content-Length', str(len(payload)))
    self.end_headers()

    if rng in state.stall_ranges:
      # write a little, then hold the connection until the test releases it
      self.wfile.write(payload[:100])
      self.wfile.flush()
      if state.stall_event is not None:
        state.stall_released_by_event = state.stall_event.wait(timeout=5)
      self.wfile.write(payload[100:])
    else:
      self.wfile.write(payload)


@contextlib.contextmanager
def threaded_server(handler):
  server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), handler)
  thread = threading.Thread(target=server.serve_forever)
  thread.start()
  try:
    yield f'http://127.0.0.1:{server.server_port}'
  finally:
    server.shutdown()
    server.server_close()
    thread.join()


class InlineExecutor(concurrent.futures.Executor):
  def submit(self, fn, /, *args, **kwargs):
    future: concurrent.futures.Future = concurrent.futures.Future()
    future.set_result(fn(*args, **kwargs))  # the piece lands before the reporter starts
    return future


class ManagerDownloadTestBase(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    self.server = DownloadHandler.state = ServerState()
    self.base_url = self.enterContext(threaded_server(DownloadHandler))

    self._tmp = tempfile.TemporaryDirectory()
    self.addCleanup(self._tmp.cleanup)
    self.dest = self._tmp.name

    for name, value in (('PIECE_SIZE', PIECE_SIZE), ('REPORT_INTERVAL', 0.05), ('PIECE_BACKOFF', 0.01), ('SPEED_FLOOR', 100)):
      self.enterContext(mock.patch.object(manager_module, name, value))

    self.reported: list[float] = []
    self.reported_statuses: list[int] = []

    self.manager = ModelManagerSP.__new__(ModelManagerSP)
    self.params = self.manager.params = mock.MagicMock()
    self.params.get.return_value = b'0'  # not cancelled
    self.manager._download_ref = b'0'
    self.pm = self.manager.pm = mock.MagicMock()
    self.pm.send.side_effect = self._record_progress
    self.manager.selected_bundle = None
    self.manager.active_bundle = None
    self.manager.available_models = []
    self.manager.source_models = {}
    self.manager.chestnut_present = False
    self.manager._block_size = 256
    self.manager._download_start_times = {}
    self.manager._big_files_checked = set()
    self.manager._auto_refs = set()
    self.manager._fail_counts, self.manager._retry_after, self.manager._unresolved_ticks = {}, {}, {}
    self.manager._retry_ref = None
    self.manager.chestnut_seen = False
    self.manager.online = True
    self.manager._chestnut_alerts = dict.fromkeys(manager_module.CHESTNUT_ALERTS, False)
    self.alerts = self.enterContext(mock.patch.object(manager_module, 'set_offroad_alert'))

  def _record_progress(self, *args) -> None:
    artifact = getattr(self, 'artifact', None)
    if artifact is not None:
      self.reported.append(float(artifact.downloadProgress.progress))
      status = artifact.downloadProgress.status
      self.reported_statuses.append(getattr(status, 'raw', status))  # .raw: _DynamicEnum equals its int but does not hash like it

  def make_artifact(self):
    bundle = custom.ModelManagerSP.ModelBundle.new_message()
    bundle.init('models', 1)
    artifact = bundle.models[0].artifact
    artifact.fileName = FILE_NAME
    artifact.downloadUri.uri = self.base_url + '/' + FILE_NAME
    artifact.downloadUri.sha256 = sha256(WHOLE_BODY)
    self._bundle = bundle
    self.artifact = artifact
    return artifact

  @property
  def path(self) -> str:
    return os.path.join(self.dest, FILE_NAME)

  def piece_requests(self) -> list[tuple[int, int]]:
    return [r for r in self.server.request_ranges if r is not None and r != (0, 0)]

  def stall(self, index: int) -> threading.Event:
    self.server.stall_ranges = {piece_range(index)}
    self.server.stall_event = threading.Event()
    return self.server.stall_event

  def download_file(self):
    artifact = self.make_artifact()
    asyncio.run(self.manager._download_file(artifact.downloadUri.uri, self.path, artifact))
    return artifact

  def process_artifact(self):
    artifact = self.make_artifact()
    asyncio.run(self.manager._process_artifact(artifact, self.dest))
    return artifact

  def download_bundle(self, source: str):
    asyncio.run(self.manager._download_bundle(self._bundle, self.dest, source))

  def read_path(self) -> bytes:
    with open(self.path, 'rb') as f:
      return f.read()

  def _make_params_with_store(self):
    params = mock.MagicMock()
    store = {}

    def get(key, *args, **kwargs):
      return store.get(key, b"0")  # b"0" -> download not cancelled

    def put(key, value, *args, **kwargs):
      store[key] = value

    params.get.side_effect = get
    params.put.side_effect = put
    return params, store


class TestManagerDownload(ManagerDownloadTestBase):
  def test_download(self):
    artifact = self.download_file()
    assert self.read_path() == WHOLE_BODY
    assert sorted(self.piece_requests()) == [piece_range(i) for i in range(NUM_PIECES)], "pieces must tile the file once"
    assert self.server.request_encodings == ['identity'] * (NUM_PIECES + 1), "ranges count encoded bytes, so ask for none"
    assert self.reported and self.reported == sorted(self.reported), "progress only rises"
    assert max(self.reported) <= 99.0, "progress holds below 100 until the hash check"
    assert artifact.fileName not in self.manager._download_start_times
    assert artifact.downloadProgress.speed > 0, "a running download shows its speed"

  def test_speed_counts_bytes_landed_before_the_first_report(self):
    self.enterContext(mock.patch.object(manager_module, 'ThreadPoolExecutor', lambda max_workers: InlineExecutor()))
    artifact = self.download_file()
    assert artifact.downloadProgress.speed > 0

  def test_eta_comes_from_speed(self):
    artifact = self.make_artifact()
    self.manager._publish_progress(artifact, done_bytes=400, total=1000, speed=100)
    assert artifact.downloadProgress.eta == 6

  def test_stalled_speed_drops_to_zero(self):
    stall_event = self.stall(0)
    seen_speed = threading.Event()

    def release_once_zero(*args):
      if self.artifact.downloadProgress.speed > 0:
        seen_speed.set()
      elif seen_speed.is_set():
        stall_event.set()
    self.pm.send.side_effect = release_once_zero
    self.download_file()
    assert self.server.stall_released_by_event is True, "the stalled speed never reached exactly 0"
    assert self.artifact.downloadProgress.speed > 0, "the speed must recover once data flows again"

  def test_pieces_download_in_parallel(self):
    stall_event = self.stall(0)
    others = {piece_range(i) for i in range(1, NUM_PIECES)}

    def release_when_others_requested():
      deadline = time.monotonic() + 5
      while time.monotonic() < deadline:
        if others <= set(self.piece_requests()):
          stall_event.set()
          return
        time.sleep(0.01)

    threading.Thread(target=release_when_others_requested).start()
    self.download_file()
    assert self.server.stall_released_by_event is True, "other pieces did not download while one was stalled"

  def test_fallback_when_server_ignores_ranges(self):
    self.server.support_ranges = False
    self.download_file()
    assert self.read_path() == WHOLE_BODY
    assert self.server.request_ranges == [None, None], "expected the probe plus one whole-body request"
    assert self.server.request_encodings == ['identity', 'identity']

  def test_transient_failures_are_retried(self):
    self.server.fail_times = {piece_range(2): 1}
    self.server.short_once = {piece_range(4)}
    self.download_file()
    assert self.read_path() == WHOLE_BODY
    assert self.piece_requests().count(piece_range(2)) == 2
    assert self.piece_requests().count(piece_range(4)) == 2

  def test_permanent_failure_is_not_retried(self):
    self.server.fail_ranges = {piece_range(1): 404}
    with self.assertRaises(requests.exceptions.HTTPError):
      self.download_file()
    assert self.piece_requests().count(piece_range(1)) == 1

  def test_removing_download_ref_cancels(self):
    stall_event = self.stall(3)
    refs = iter([b"ref"])
    self.params.get.side_effect = lambda key: next(refs, None)  # removed after the first poll
    self.manager._download_ref = b"ref"

    def release_once_canceling(*args):
      # the "canceling" report comes after the cancel event is set, so the piece can't finish first
      if self.artifact.downloadProgress.canceling:
        stall_event.set()
    self.pm.send.side_effect = release_once_canceling
    with self.assertRaises(DownloadCancelled):
      self.download_file()
    assert self.server.stall_released_by_event is True, "the cancel must have caught the piece mid-transfer"
    end = piece_range(3)[1] + 1
    assert self.read_path()[end - 100:end] == bytes(100), "the cancelled piece must stop before its last bytes land"

  def test_replaced_download_ref_queues_instead_of_canceling(self):
    self.params.get.return_value = b"other-ref"
    self.manager._download_ref = b"ref"
    self.download_file()
    assert self.read_path() == WHOLE_BODY


class TestProcessArtifact(ManagerDownloadTestBase):
  def test_switch_source_only_after_verified_body(self):
    class BadSource(DownloadHandler):
      state = ServerState()

    with threaded_server(BadSource) as bad_url:
      for corrupt in (True, False):
        BadSource.state = ServerState(corrupt=corrupt, fail_ranges={} if corrupt else {piece_range(1): 404})
        sources = [(0, bad_url + "/" + FILE_NAME), (1, self.base_url + "/" + FILE_NAME)]
        with mock.patch.object(manager_module, "candidate_download_urls", return_value=sources), \
             mock.patch.object(manager_module, "mark_preferred") as preferred:
          self.process_artifact()
          preferred.assert_called_once_with("hf", 1)
          self.assertEqual(self.read_path(), WHOLE_BODY)
          os.remove(self.path)

  def test_failed_replacement_keeps_prior_file(self):
    self.server.corrupt = True
    with open(self.path, "wb") as f:
      f.write(b"prior")
    with self.assertRaises(ValueError):
      self.process_artifact()
    self.assertEqual(self.read_path(), b"prior")
    self.assertEqual(os.listdir(self.dest), [FILE_NAME])

  def test_download_writes_only_its_slot(self):
    ds = custom.ModelManagerSP.DownloadStatus
    for source, other in (("qcom", "chestnut"), ("chestnut", "qcom")): # bernoulli
      with self.subTest(source=source):
        self.make_artifact()
        self._bundle.ref = f"{source}-ref"
        self._bundle.minimumSelectorVersion = helpers.REQUIRED_JSON_VERSION
        self.manager.params, store = self._make_params_with_store()
        self.manager.chestnut_present = source == "chestnut"  # without one the big slot is stored without its files
        self.download_bundle(source)
        assert ACTIVE_BUNDLE_KEYS[source] in store and ACTIVE_BUNDLE_KEYS[other] not in store
        assert self.manager.selected_bundle.status == ds.downloaded
        assert self.artifact.downloadProgress.progress == 100
        assert self.artifact.downloadProgress.eta == 0 and self.artifact.downloadProgress.speed == 0
        assert self.read_path() == WHOLE_BODY
        os.remove(self.path)

  def test_hash_mismatch_discards_file(self):
    self.server.corrupt = True
    with self.assertRaises(ValueError):
      self.process_artifact()
    assert not os.path.isfile(self.path)
    assert self.artifact.downloadProgress.status == custom.ModelManagerSP.DownloadStatus.failed

  def test_probe_failure_moves_past_verifying(self):
    self.server.fail_ranges = {(0, 0): 404}  # the size probe
    with self.assertRaises(requests.exceptions.HTTPError):
      self.process_artifact()
    ds = custom.ModelManagerSP.DownloadStatus
    assert self.reported_statuses == [ds.verifying, ds.downloading, ds.failed]

  def test_cached_file_skips_network(self):
    with open(self.path, 'wb') as f:
      f.write(WHOLE_BODY)
    self.process_artifact()
    assert self.server.request_ranges == [], "cached file must not hit the network"
    ds = custom.ModelManagerSP.DownloadStatus
    assert self.reported_statuses == [ds.verifying, ds.cached]

  def test_cached_bundle_cancel_skips_slot_write(self):
    with open(self.path, 'wb') as f:
      f.write(WHOLE_BODY)
    self.make_artifact()
    self.manager.params, store = self._make_params_with_store()
    store["ModelManager_DownloadRef"] = None  # removed -> cancelled
    self.manager._download_ref = b"ref"
    with self.assertRaises(DownloadCancelled):
      self.download_bundle("qcom")
    assert ACTIVE_BUNDLE_KEYS["qcom"] not in store
    assert os.path.isfile(self.path), "cancel must not delete a cached model"

  def test_download_ref_is_released_only_if_unchanged(self):
    for current, removed in ((b"new-ref", False), (b"ref", True)):
      self.params = self.manager.params = mock.MagicMock()
      self.params.get.return_value = current
      self.manager._download_ref = b"ref"
      self.manager._release_download_ref()
      assert self.params.remove.called == removed


def raw_bundle(ref: str, runner: int | None = None) -> dict:
  bundle = custom.ModelManagerSP.ModelBundle.new_message()
  bundle.ref = ref
  bundle.minimumSelectorVersion = helpers.REQUIRED_JSON_VERSION
  if runner is not None:
    bundle.runner = runner
  return bundle.to_dict()


class TestResolveBundleByRef(OpenpilotTestCase):
  def test_ref_resolves_to_its_slot(self):
    small, big = (custom.ModelManagerSP.ModelBundle(**raw_bundle(ref)) for ref in ("small", "big"))
    catalog = {"qcom": [small], "chestnut": [big]}
    assert resolve_bundle_by_ref("small", catalog) == (small, "qcom")
    assert resolve_bundle_by_ref("big", catalog) == (big, "chestnut")
    assert resolve_bundle_by_ref("nope", catalog) is None


def manifest_bundle(short_name: str, ref: str, index: int = 0, is_big: bool = False) -> dict:
  return {
    "index": index,
    "short_name": short_name,
    "display_name": short_name.upper(),
    "generation": 1,
    "environment": "release",
    "runner": "tinygrad",
    "is_big": is_big,
    "minimum_selector_version": str(helpers.REQUIRED_JSON_VERSION),
    "ref": ref,
    "models": [{
      "type": "supercombo",
      "artifact": {
        "file_name": f"{short_name}.pkl",
        "download_uri": {"url": f"https://example.com/{short_name}.pkl", "sha256": "5" * 64},
      },
    }],
  }


def manifest_params(qcom_manifest, chestnut_manifest=None):
  values = {
    "ModelManager_ModelsCache": qcom_manifest,
    "ModelManager_ModelsCache_Chestnut": chestnut_manifest or {"bundles": [manifest_bundle("big", "bbb", is_big=True)]},
    "ModelManager_LastSyncTime": int(time.monotonic() * 1e9),
    "ModelManager_LastSyncTime_Chestnut": int(time.monotonic() * 1e9),
  }
  params = mock.MagicMock()
  params.get.side_effect = values.get
  return params


class TestModelFetcher(OpenpilotTestCase):
  def refetch(self, fetcher, *bundles):
    fetched = fetcher.model_parser.parse_models({"bundles": list(bundles)})
    return mock.patch.object(fetcher, "_fetch_and_cache_models", return_value=fetched)

  def test_active_source_follows_chestnut_presence(self):
    assert ModelFetcher.active_source(False) == "qcom"
    assert ModelFetcher.active_source(True) == "chestnut"

  def test_unknown_source_has_no_bundles(self):
    assert ModelFetcher(mock.MagicMock()).get_bundles_for_source("bogus") == []
    assert get_cached_bundles(mock.MagicMock(), "bogus") == []

  def test_get_cached_bundles_reads_its_source(self):
    params = manifest_params({"bundles": [manifest_bundle("small", "aaa")]})
    assert [b.ref for b in get_cached_bundles(params, "qcom")] == ["aaa"]
    assert [b.ref for b in get_cached_bundles(params, "chestnut")] == ["bbb"]

  def test_active_json_has_both_urls(self):
    params = mock.MagicMock()
    ModelFetcher(params)
    params.put.assert_any_call("ModelManager_ActiveJson", {"qcom": ModelFetcher.MODEL_URL, "chestnut": ModelFetcher.MODEL_URL_CHESTNUT}, block=True)

  def test_matching_caches_are_used_without_fetch(self):
    fetcher = ModelFetcher(manifest_params({"bundles": [manifest_bundle("small", "aaa")]}))
    with mock.patch.object(fetcher, "_fetch_and_cache_models", side_effect=AssertionError("cache should be used")):
      assert [bundle.ref for bundle in fetcher.get_bundles_for_source("qcom")] == ["aaa"]
      assert [bundle.ref for bundle in fetcher.get_bundles_for_source("chestnut")] == ["bbb"]

  def test_unusable_cache_is_refetched(self):
    stale = {**manifest_bundle("small", "aaa"), "minimum_selector_version": "16"}  # parses to zero valid bundles
    corrupt = {"short_name": "broken"}  # missing required fields
    for cached in (stale, corrupt):
      with self.subTest(cached=cached):
        fetcher = ModelFetcher(manifest_params({"bundles": [cached]}))
        with self.refetch(fetcher, manifest_bundle("small2", "ddd")) as fetch:
          assert [bundle.ref for bundle in fetcher.get_bundles_for_source("qcom")] == ["ddd"]
        fetch.assert_called_once_with("qcom")

  def test_mismatched_cache_is_refetched_once(self):
    fetcher = ModelFetcher(manifest_params({"bundles": [manifest_bundle("big", "bbb", is_big=True)]}))
    with self.refetch(fetcher, manifest_bundle("big", "bbb", is_big=True)) as fetch:
      first = fetcher.get_bundles_for_source("qcom")
      second = fetcher.get_bundles_for_source("qcom")
    fetch.assert_called_once_with("qcom")
    assert [bundle.ref for bundle in first] == [bundle.ref for bundle in second] == ["bbb"]


def ref_of(bundle) -> str | None:
  return None if bundle is None else bundle.ref


def slot_params(qcom=None, chestnut=None):
  params = mock.MagicMock()
  params.get.side_effect = {"ModelManager_ActiveBundle": qcom, "ModelManager_ActiveBundleChestnut": chestnut}.get
  return params


class TestActiveBundle(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    helpers._LAST_VALIDATED_RAW.clear()

  def test_active_source(self):
    for gpu, source in ((False, "qcom"), (True, "chestnut")):
      with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=gpu):
        assert get_active_source() == source
    for state, source in (
      ((True, False, False, True), "chestnut"),  # offroad
      ((True, False, True, False), "chestnut"),  # onroad, big model loading
      ((True, True, False, False), "chestnut"),  # onroad, big model running
      ((True, False, False, False), "qcom"),  # onroad, big model idle
      ((True, None, False, False), "qcom"),  # onroad, big model state not known yet
      ((False, False, False, True), "qcom"),  # offroad, no GPU
    ):
      chestnut, active, loading, offroad = state
      assert get_active_source(chestnut=chestnut, chestnut_active=active, chestnut_loading=loading, offroad=offroad) == source, state

  def test_active_bundle_is_the_active_slot(self):
    params = slot_params(qcom=raw_bundle("small"), chestnut=raw_bundle("big"))
    assert ref_of(get_selected_bundle(params, "qcom")) == "small"
    assert ref_of(get_selected_bundle(params, "chestnut")) == "big"
    assert ref_of(get_active_bundle(params, chestnut=False)) == "small"
    assert get_active_bundle(params, chestnut=True) is None
    native = ModelParser.parse_models({"bundles": [manifest_bundle("big", "big", is_big=True)]})[0]
    with mock.patch.object(helpers, "file_matches", return_value=True):
      assert ref_of(get_active_bundle(slot_params(chestnut=native.to_dict()), chestnut=True)) == "big"
    with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=True):
      assert get_active_bundle(slot_params(qcom=raw_bundle("small"))) is None, \
        "an empty chestnut slot must not fall back to the qcom pick"

  def test_empty_catalog_does_not_reset_slot(self):
    params = slot_params(qcom=ModelParser.parse_models({"bundles": [manifest_bundle("small", "small")]})[0].to_dict())
    with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=False), \
         mock.patch.object(helpers, "file_matches", return_value=True):
      validate_active_bundles(params, {"qcom": [], "chestnut": []})
    params.remove.assert_not_called()

  def test_a_small_file_lost_after_validation_is_noticed(self):
    raw = ModelParser.parse_models({"bundles": [manifest_bundle("small", "small")]})[0].to_dict()
    params = slot_params(qcom=raw)
    catalog = {"qcom": [custom.ModelManagerSP.ModelBundle(**raw)], "chestnut": []}
    with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=False), \
         mock.patch.object(helpers, "file_matches", return_value=True) as matches:
      assert validate_active_bundles(params, catalog) == {}
      assert validate_active_bundles(params, catalog) == {}
      matches.return_value = False
      assert validate_active_bundles(params, catalog) == {"qcom": raw}

  def test_a_small_bundle_without_files_or_checksums_is_cleared(self):
    nosum = manifest_bundle("small", "small")
    nosum["models"][0]["artifact"]["download_uri"]["sha256"] = ""
    for raw in (raw_bundle("small"), ModelParser.parse_models({"bundles": [nosum]})[0].to_dict()):
      helpers._LAST_VALIDATED_RAW.clear()
      with tempfile.TemporaryDirectory() as root, mock.patch.object(helpers.Paths, "model_root", return_value=root), \
           mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=False):
        pathlib.Path(root, "small.pkl").write_bytes(b"")
        catalog = {"qcom": [custom.ModelManagerSP.ModelBundle(**raw)], "chestnut": []}
        assert validate_active_bundles(slot_params(qcom=raw), catalog) == {"qcom": raw}

  def test_new_catalog_contents_under_the_same_ref_are_noticed_at_once(self):
    def entry(**changes):
      b = manifest_bundle("small", "small")
      sha = changes.pop("sha256", None)
      b.update(changes)
      if sha:
        b["models"][0]["artifact"]["download_uri"]["sha256"] = sha
      return ModelParser.parse_models({"bundles": [b]})[0]
    raw = entry().to_dict()
    for changed in (entry(sha256="6" * 64), entry(runner="snpe")):
      helpers._LAST_VALIDATED_RAW.clear()
      params = slot_params(qcom=raw)
      with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=False), \
           mock.patch.object(helpers, "file_matches", return_value=True):
        for _ in range(2):
          assert validate_active_bundles(params, {"qcom": [entry()], "chestnut": []}) == {}
        assert validate_active_bundles(params, {"qcom": [changed], "chestnut": []}) == {"qcom": raw}

  def test_a_damaged_big_model_is_not_run(self):
    raw = ModelParser.parse_models({"bundles": [manifest_bundle("big", "big", is_big=True)]})[0].to_dict()
    raw["models"][0]["artifact"]["downloadUri"]["sha256"] = hashlib.sha256(b"good").hexdigest()
    params = slot_params(chestnut=raw)
    with tempfile.TemporaryDirectory() as root, mock.patch.object(helpers.Paths, "model_root", return_value=root):
      path = pathlib.Path(root, "big.pkl")
      assert get_active_bundle(params, chestnut=True) is None
      path.write_bytes(b"baad")
      assert get_active_bundle(params, chestnut=True) is None
      path.write_bytes(b"good again"[:4])
      assert ref_of(get_active_bundle(params, chestnut=True)) == "big"
      with mock.patch.object(helpers, "file_matches", side_effect=OSError(5, "Input/output error")), \
           mock.patch.object(helpers.cloudlog, "exception") as logged:
        for _ in range(3):
          assert get_active_bundle(params, chestnut=True) is None
        logged.assert_called_once()  # asked every tick

  def test_a_big_slot_whose_files_are_missing_is_kept(self):
    # the files are the manager's to fetch (_fetch_big_model_files); the small slot keeps upstream's reset
    big, small = raw_bundle("big"), raw_bundle("small")
    params = slot_params(qcom=small, chestnut=big)
    catalog = {"qcom": [custom.ModelManagerSP.ModelBundle(**small)], "chestnut": [custom.ModelManagerSP.ModelBundle(**big)]}
    with mock.patch("openpilot.sunnypilot.models.helpers._bundle_is_valid_locally", return_value=False), \
         mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=True):
      cleared = validate_active_bundles(params, catalog)
    params.remove.assert_called_once_with("ModelManager_ActiveBundle")
    assert cleared == {"qcom": small}, "the cleared pick goes back to carry_over_picks"

  def test_the_accelerator_link_leaves_the_small_pick_in_charge(self):
    # the small model is the fallback under an accelerator, so it stays the
    # user's: with the link on the stored qcom bundle still decides the runner
    raw = raw_bundle('small', runner=int(custom.ModelManagerSP.Runner.tinygrad))
    params = slot_params(qcom=raw, chestnut=raw_bundle('big'))
    with _jetlink_params({'JetlinkLink': 1}), \
         mock.patch('openpilot.sunnypilot.models.helpers.chestnut_present', return_value=False):
      assert ref_of(get_active_bundle(params)) == 'small'
      assert helpers.get_active_model_runner(params, force_check=True) == custom.ModelManagerSP.Runner.tinygrad
      assert ref_of(get_selected_bundle(params, 'chestnut')) == 'big'
    params.remove.assert_not_called()

  def test_reset_recomputes_runner_from_surviving_slot(self):
    tinygrad = int(custom.ModelManagerSP.Runner.tinygrad)
    big_raw = ModelParser.parse_models({"bundles": [manifest_bundle("big", "big", is_big=True)]})[0].to_dict()
    params = slot_params(qcom=raw_bundle("gone"), chestnut=big_raw)
    catalog = {"qcom": [custom.ModelManagerSP.ModelBundle(**raw_bundle("other"))],
               "chestnut": [custom.ModelManagerSP.ModelBundle(**big_raw)]}
    with mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=True), \
         mock.patch.object(helpers, "file_matches", return_value=True):
      validate_active_bundles(params, catalog)
    params.remove.assert_called_once_with("ModelManager_ActiveBundle")
    params.put.assert_called_once_with("ModelRunnerTypeCache", tinygrad, block=True)


class TestBigModelSlotWithoutChestnut(ManagerDownloadTestBase):
  """The big-model slot is a choice for whichever hardware runs it; see
  ModelManagerSP._fetch_big_model_files for the rule under test."""

  @staticmethod
  def _big_bundle(ref: str = "big") -> custom.ModelManagerSP.ModelBundle:
    return ModelParser.parse_models({"bundles": [manifest_bundle(ref, ref, is_big=True)]})[0]

  def test_no_chestnut_can_still_predownload_big_model_files(self):
    # Users can manually pre-download big models before plugging in the Chestnut eGPU;
    # a file-less bundle (e.g. Jetlink catalog) still completes without fetching.
    self.manager.chestnut_present = False
    self.manager.chestnut_seen = False
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()) as fetch:
      self.manager.download(self._big_bundle(), self.dest, "chestnut")
    fetch.assert_called_once()
    stored = [c for c in self.manager.params.put.call_args_list if c.args[0] == ACTIVE_BUNDLE_KEYS["chestnut"]]
    assert len(stored) == 1 and stored[0].args[1]["ref"] == "big"

  def test_fileless_big_bundle_stores_without_fetching(self):
    self.manager.chestnut_present = False
    statuses = []

    def report():
      statuses.append(self.manager.selected_bundle.status)
    bundle = custom.ModelManagerSP.ModelBundle(**raw_bundle("jetlink-big"))
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()) as fetch, \
         mock.patch.object(self.manager, '_report_status', side_effect=report):
      self.manager.download(bundle, self.dest, "chestnut")
    fetch.assert_not_called()
    assert statuses == [custom.ModelManagerSP.DownloadStatus.downloaded]
    stored = [c for c in self.manager.params.put.call_args_list if c.args[0] == ACTIVE_BUNDLE_KEYS["chestnut"]]
    assert len(stored) == 1 and stored[0].args[1]["ref"] == "jetlink-big"

  def test_a_chestnut_still_fetches_the_files(self):
    self.manager.chestnut_present = True
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()) as fetch:
      self.manager.download(self._big_bundle(), self.dest, "chestnut")
    fetch.assert_called_once()

  def test_the_small_slot_is_untouched_by_the_rule(self):
    self.manager.chestnut_present = False
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()) as fetch:
      self.manager.download(self._big_bundle("small"), self.dest, "qcom")
    fetch.assert_called_once()

  def _slot_stored(self, chestnut_present: bool, queued=None):
    self.manager.chestnut_present = chestnut_present
    raw = self._big_bundle().to_dict()
    self.manager.params.get.side_effect = lambda key, *a, **k: {ACTIVE_BUNDLE_KEYS["chestnut"]: raw,
                                                                 "ModelManager_DownloadRef": queued}.get(key)

  def test_a_chestnut_fitted_later_fetches_the_files_once(self):
    self._slot_stored(chestnut_present=True)
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=False):
      self.manager._fetch_big_model_files()
      self.manager._fetch_big_model_files()
    queued = [c for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]
    assert [c.args[1] for c in queued] == ["big"], "once per ref, so a failing download cannot spin"

  def test_a_big_model_damaged_later_is_fetched_again(self):
    self._slot_stored(chestnut_present=True)
    queued = lambda: [c.args[1] for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=True) as valid, \
         mock.patch.object(self.manager, '_download_interrupted', return_value=False), \
         mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()):
      self.manager._fetch_big_model_files()
      valid.return_value = False
      self.manager._fetch_big_model_files()
      assert queued() == ["big"]
      self.manager.download(self._big_bundle(), self.dest, "chestnut")  # which repairs it
      self.manager._fetch_big_model_files()
    assert queued() == ["big", "big"]

  def test_files_present_queue_nothing(self):
    self._slot_stored(chestnut_present=True)
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=True):
      self.manager._fetch_big_model_files()
    self.manager.params.put.assert_not_called()

  def test_no_chestnut_queues_nothing(self):
    self._slot_stored(chestnut_present=False)
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=False) as check:
      self.manager._fetch_big_model_files()
    check.assert_not_called()
    self.manager.params.put.assert_not_called()

  def test_a_big_pick_without_a_chestnut_does_not_queue_the_default_small_model(self):
    # upstream queues the default small model whenever the big slot is set and the
    # small one empty, for modeld_v2's fallback on a chestnut. An accelerator joins
    # whichever modeld the small pick needs, so the rule is the chestnut's alone
    self._slot_stored(chestnut_present=False)
    self.manager.sm = mock.MagicMock()
    self.manager.sm.__getitem__.return_value.chestnutPresent = False
    self.manager.params.get_bool.return_value = False   # no ChestnutSeen either
    self.manager.model_fetcher = mock.MagicMock()
    self.manager.model_fetcher.get_bundles_for_source.return_value = []
    with mock.patch.object(manager_module, 'Ratekeeper') as rk, \
         mock.patch.object(manager_module, 'maybe_apply_default_model'), \
         mock.patch.object(manager_module, 'validate_active_bundles'):
      rk.return_value.keep_time.side_effect = [None, None, StopIteration]   # two ticks, then out of the loop
      with self.assertRaises(StopIteration):
        self.manager.main_thread()
    queued = [c for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]
    assert queued == []

  def test_a_chestnut_seen_on_an_earlier_drive_fetches_without_it(self):
    # a board powered with the ignition is absent offroad, when the manager runs
    self._slot_stored(chestnut_present=False)
    self.manager.chestnut_seen = True
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=False):
      self.manager._fetch_big_model_files()
    queued = [c for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]
    assert [c.args[1] for c in queued] == ["big"]

  def test_offline_spends_nothing_and_fetches_once_online(self):
    self._slot_stored(chestnut_present=True)
    self.manager.online = False
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=False):
      self.manager._fetch_big_model_files()
      self.manager.params.put.assert_not_called()
      self.manager.online = True
      self.manager._fetch_big_model_files()
    queued = [c for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]
    assert [c.args[1] for c in queued] == ["big"]

  def test_a_download_in_flight_is_not_interrupted(self):
    self._slot_stored(chestnut_present=True, queued="other")
    with mock.patch.object(manager_module, '_bundle_is_valid_locally', return_value=False):
      self.manager._fetch_big_model_files()
    self.manager.params.put.assert_not_called()

  def test_a_pick_downloads_at_once_on_a_chestnut_seen_before(self):
    self.manager.chestnut_seen = True
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()) as fetch:
      self.manager.download(self._big_bundle(), self.dest, "chestnut")
    fetch.assert_called_once()

  def test_a_chestnut_download_shows_while_it_runs(self):
    self.manager.chestnut_present = True
    self.manager._chestnut_alerts["Offroad_ChestnutModelMissing"] = True
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()):
      self.manager.download(self._big_bundle(), self.dest, "chestnut")
    assert self.alerts.call_args_list == [mock.call("Offroad_ChestnutModelMissing", False),
                                          mock.call("Offroad_ChestnutModelDownloading", True),
                                          mock.call("Offroad_ChestnutModelDownloading", False)]


class TestDefaultBigModel(ManagerDownloadTestBase):
  """zoompilot installs leave the built-in big pkl out, so a chestnut with an empty
  big slot downloads the Default bundle (ModelManagerSP._fetch_big_model_files)."""

  def setUp(self):
    super().setUp()
    self.store: dict = {}
    self.manager.params.get.side_effect = lambda key, *a, **k: self.store.get(key)
    self.manager.params.put.side_effect = lambda key, value, *a, **k: self.store.__setitem__(key, value)
    self.reset()

  def reset(self):
    self.store.clear()
    self.manager.params.put.reset_mock()
    self.manager._big_files_checked = set()
    self.manager.chestnut_present, self.manager.chestnut_seen, self.manager.online = True, False, True
    self.manager.source_models = {"chestnut": [ModelParser.parse_models(
      {"bundles": [manifest_bundle("mdmv3", DEFAULT_BIG_MODEL_REF, is_big=True)]})[0]]}

  def queued(self) -> list:
    return [c.args[1] for c in self.manager.params.put.call_args_list if c.args[0] == "ModelManager_DownloadRef"]

  def test_an_empty_slot_queues_the_default_once(self):
    self.manager._fetch_big_model_files()
    self.store.clear()  # the download failed: the slot is still empty
    self.manager._fetch_big_model_files()
    assert self.queued() == [DEFAULT_BIG_MODEL_REF]

  def test_a_chestnut_seen_before_queues_it_too(self):
    self.manager.chestnut_present, self.manager.chestnut_seen = False, True
    self.manager._fetch_big_model_files()
    assert self.queued() == [DEFAULT_BIG_MODEL_REF]

  def test_nothing_is_queued_when_it_should_not_be(self):
    for change in (lambda: setattr(self.manager, 'chestnut_present', False),   # never had a chestnut: Jetlink only
                   lambda: setattr(self.manager, 'online', False),             # the once is not spent offline
                   lambda: self.store.__setitem__(ACTIVE_BUNDLE_KEYS["chestnut"], {"ref": "picked"}),
                   lambda: self.store.__setitem__("ModelManager_DownloadRef", "other"),
                   lambda: self.manager.source_models.__setitem__("chestnut", [])):   # catalog not loaded
      self.reset()
      change()
      self.manager._fetch_big_model_files()
      assert self.queued() == []

  def test_the_missing_alert_follows_what_the_chestnut_can_run(self):
    for owner, runnable, shown in ((True, None, True), (True, object(), False), (False, None, False)):
      self.manager.chestnut_present = owner
      with mock.patch.object(manager_module, 'get_active_bundle', return_value=runnable):
        self.manager._update_missing_alert()
      assert self.manager._chestnut_alerts["Offroad_ChestnutModelMissing"] is shown



@contextmanager
def _jetlink_params(values: dict):
  """jetlink's params as the panels write them, in this test's own store:
  jetlink reads them there, through the adapter and off their files."""
  from openpilot.common.params import Params
  params = Params()
  for key, value in values.items():
    params.put(key, value, block=True)
  try:
    yield
  finally:
    for key in values:
      params.remove(key)


class TestDownloadQueue(ManagerDownloadTestBase):
  """Which queued downloads start, wait or are dropped (ModelManagerSP._process_download_requests)."""
  KEY = "ModelManager_DownloadRef"

  def setUp(self):
    super().setUp()
    self.store: dict = {}
    self.manager.params.get.side_effect = lambda key, *a, **k: self.store.get(key)
    self.manager.params.put.side_effect = lambda key, value, *a, **k: self.store.__setitem__(key, value)
    self.manager.params.remove.side_effect = lambda key: self.store.pop(key, None)
    self.manager.source_models = {
      "qcom": ModelParser.parse_models({"bundles": [manifest_bundle("a", "a"), manifest_bundle("b", "b"),
                                                    manifest_bundle("d", manager_module.DEFAULT_MODEL_REF)]}),
      "chestnut": []}
    self.clock = 1000.
    self.enterContext(mock.patch.object(manager_module.time, 'monotonic', lambda: self.clock))
    self.attempts: list = []
    self.outcome = lambda ref: None
    self.manager.download = self.fake_download

  def fake_download(self, bundle, path, source):
    self.attempts.append(bundle.ref)
    self.outcome(bundle.ref)

  def cancel(self, ref):
    self.store.pop(self.KEY)
    raise DownloadCancelled("cancelled")

  def fail(self, ref):
    raise requests.exceptions.ConnectionError("net")

  def test_a_cancelled_pick_starts_at_once_when_picked_again(self):
    self.outcome = self.cancel
    for n in range(1, 5):
      self.store[self.KEY] = "a"
      self.manager._process_download_requests()
      assert self.attempts == ["a"] * n
      assert self.KEY not in self.store

  def test_a_failed_download_is_retried_and_finally_dropped(self):
    self.outcome = self.fail
    self.store[self.KEY] = "a"
    self.manager._process_download_requests()
    for n, delay in enumerate(manager_module.DOWNLOAD_BACKOFF_S, start=1):
      assert self.store[self.KEY] == "a"
      self.clock += delay - 1
      self.manager._process_download_requests()
      assert len(self.attempts) == n, "started before its wait was over"
      self.clock += 1
      self.manager._process_download_requests()
      assert len(self.attempts) == n + 1
    assert self.KEY not in self.store

  def test_a_failed_download_can_succeed_on_its_retry(self):
    self.outcome = self.fail
    self.store[self.KEY] = "a"
    self.manager._process_download_requests()
    self.outcome = lambda ref: None
    self.clock += manager_module.DOWNLOAD_BACKOFF_S[0]
    self.manager._process_download_requests()
    assert self.attempts == ["a", "a"]
    assert self.KEY not in self.store and self.manager._fail_counts == {}

  def test_a_waiting_retry_yields_to_a_new_pick_and_to_a_cancel(self):
    self.outcome = self.fail
    self.store[self.KEY] = "a"
    self.manager._process_download_requests()
    self.store[self.KEY] = "b"
    self.manager._process_download_requests()
    assert self.attempts == ["a", "b"]
    self.store.pop(self.KEY)  # cancelled while it waits
    self.manager._process_download_requests()
    self.store[self.KEY] = "b"
    self.manager._process_download_requests()
    assert self.attempts == ["a", "b", "b"]

  def test_a_pick_made_during_a_failing_download_starts_next(self):
    def outcome(ref):
      if ref == "a":
        self.store[self.KEY] = "b"
        self.fail(ref)
    self.outcome = outcome
    self.store[self.KEY] = "a"
    self.manager._process_download_requests()
    assert self.attempts == ["a", "b"]

  def test_a_pick_made_during_a_download_survives_its_activation(self):
    self.store["ModelManager_ModelsCache"] = {"bundles": [{"ref": "a"}, {"ref": "b"}]}
    self.store[self.KEY] = "b"  # picked while a was being fetched
    bundle = self.manager.source_models["qcom"][0]
    with mock.patch.object(self.manager, '_process_artifact', new=mock.AsyncMock()):
      asyncio.run(self.manager._download_bundle(bundle, self.dest, "qcom"))
    assert self.store[ACTIVE_BUNDLE_KEYS["qcom"]]["ref"] == bundle.ref
    assert self.store[self.KEY] == "b"

  def test_the_big_pick_always_gets_a_small_backup(self):
    # also with the small Default chosen: modeld_v2 cannot start without a small bundle
    big = raw_bundle("big")
    for present, seen in ((True, False), (False, True)):
      self.store.clear()
      self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = big
      self.manager.chestnut_present, self.manager.chestnut_seen = present, seen
      self.manager._ensure_backup_small_model()
      assert self.store[self.KEY] == manager_module.DEFAULT_MODEL_REF
      assert manager_module.DEFAULT_MODEL_REF in self.manager._auto_refs

  def test_no_small_backup_is_queued_when_none_is_needed(self):
    self.manager.chestnut_present = True
    big, small = ACTIVE_BUNDLE_KEYS["chestnut"], ACTIVE_BUNDLE_KEYS["qcom"]
    for store in ({}, {big: raw_bundle("big"), small: raw_bundle("small")}, {big: raw_bundle("big"), self.KEY: "a"}):
      self.store.clear()
      self.store.update(store)
      self.manager._ensure_backup_small_model()
      assert self.store == store
    self.store.clear()
    self.store[big] = raw_bundle("big")
    self.manager.chestnut_present = False  # never had one
    self.manager._ensure_backup_small_model()
    assert self.KEY not in self.store

  def test_a_cancelled_backup_does_not_restart_every_tick(self):
    self.manager.chestnut_present = True
    self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = raw_bundle("big")
    self.outcome = self.cancel
    for _ in range(3):
      self.manager._ensure_backup_small_model()
      self.manager._process_download_requests()
    assert len(self.attempts) == 1

  def _on_disk(self, bundle):
    """Serve the bundle's file from a model root that holds it, intact."""
    root = self.enterContext(tempfile.TemporaryDirectory())
    self.enterContext(mock.patch.object(manager_module.Paths, "model_root", return_value=root))
    self.enterContext(mock.patch.object(helpers, "file_matches", side_effect=lambda path, sha: os.path.isfile(path)))
    for model in bundle.models:
      pathlib.Path(root, model.artifact.fileName).write_bytes(b"x")
    return root

  def test_a_backup_on_disk_is_used_at_once_while_the_pick_fails(self):
    self.manager.chestnut_present = True
    self.store.update({ACTIVE_BUNDLE_KEYS["chestnut"]: raw_bundle("big"), self.KEY: "a",
                       "ModelManager_CarryOver": {"qcom": {"ref": "a", "internalName": "A"}}})
    self._on_disk(self.manager.source_models["qcom"][2])
    self.outcome = self.fail
    self.manager._ensure_backup_small_model()  # the first tick, before any attempt
    assert self.store[ACTIVE_BUNDLE_KEYS["qcom"]]["ref"] == manager_module.DEFAULT_MODEL_REF
    assert self.store["ModelManager_CarryOver"]["qcom"]["fallback"] == manager_module.DEFAULT_MODEL_REF
    self.manager._process_download_requests()
    assert self.attempts == ["a"] and self.store[self.KEY] == "a", "the pick is still being retried"

  def test_an_earlier_pick_on_disk_is_the_first_backup(self):
    self.manager.chestnut_present = True
    self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = raw_bundle("big")
    earlier = self.manager.source_models["qcom"][1]
    self._on_disk(earlier)
    with mock.patch.object(manager_module, "runnable_fallbacks", return_value=[earlier.to_dict()]):
      self.manager._ensure_backup_small_model()
      assert self.store[ACTIVE_BUNDLE_KEYS["qcom"]]["ref"] == earlier.ref
      # one the catalog dropped would be cleared again every tick
      del self.store[ACTIVE_BUNDLE_KEYS["qcom"]]
      self.manager.source_models["qcom"] = [b for b in self.manager.source_models["qcom"] if b.ref != earlier.ref]
      self.manager._ensure_backup_small_model()
      assert ACTIVE_BUNDLE_KEYS["qcom"] not in self.store

  def test_a_small_model_that_keeps_failing_is_no_backup(self):
    self.manager.chestnut_present = True
    self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = raw_bundle("big")
    self._on_disk(self.manager.source_models["qcom"][2])
    with mock.patch.object(manager_module, "runnable_fallbacks", return_value=[]), \
         mock.patch.object(manager_module, "is_set_aside", side_effect=lambda source, b: b["ref"] == manager_module.DEFAULT_MODEL_REF):
      self.manager._ensure_backup_small_model()
    assert ACTIVE_BUNDLE_KEYS["qcom"] not in self.store
    assert self.store.get(self.KEY) != manager_module.DEFAULT_MODEL_REF

  def test_any_other_intact_small_model_is_the_last_backup(self):
    self.manager.chestnut_present = True
    self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = raw_bundle("big")
    def listed(ref, index, **changes):
      return {**manifest_bundle(ref, ref, index), "generation": 12, "is_20hz": True, **changes}
    self.manager.source_models["qcom"] = ModelParser.parse_models({"bundles": [
      listed("old_kind", 9, generation=9), listed("alike", 3), listed("alike_newer", 5), listed("snpe", 8, runner="snpe"),
      listed("gone", 7), {**listed("d", 1), "ref": manager_module.DEFAULT_MODEL_REF}]})
    root = self._on_disk(self.manager.source_models["qcom"][0])
    for name in ("alike", "alike_newer", "snpe"):
      pathlib.Path(root, f"{name}.pkl").write_bytes(b"x")
    with mock.patch.object(manager_module, "runnable_fallbacks", return_value=[]), \
         mock.patch.object(manager_module, "saved_bundle", return_value=None):
      for expected in ("alike_newer", "alike", "old_kind"):
        self.manager._ensure_backup_small_model()
        assert self.store.pop(ACTIVE_BUNDLE_KEYS["qcom"])["ref"] == expected
        os.unlink(os.path.join(root, f"{expected}.pkl"))
      self.manager._ensure_backup_small_model()
      assert ACTIVE_BUNDLE_KEYS["qcom"] not in self.store, "modeld_v2 cannot run an SNPE model"

  def test_picking_the_waiting_model_again_starts_it_at_once(self):
    # Params::put writes a new file each time, also for the same ref
    slot = pathlib.Path(self.dest, "DownloadRef")
    self.manager.params.get_param_path.side_effect = lambda key: str(slot)
    def pick():
      new = slot.with_suffix(".new")
      new.write_text("a")
      os.replace(new, slot)
      self.store[self.KEY] = "a"
    self.outcome = self.fail
    pick()
    self.manager._process_download_requests()
    self.manager._process_download_requests()
    assert self.attempts == ["a"], "nobody asked again: it waits"
    pick()
    self.manager._process_download_requests()
    assert self.attempts == ["a", "a"]
    self.manager._process_download_requests()
    assert self.attempts == ["a", "a"], "and waits again"

  def test_a_missing_backup_is_fetched_between_the_attempts_of_a_failing_pick(self):
    self.manager.chestnut_present = True
    self.store.update({ACTIVE_BUNDLE_KEYS["chestnut"]: raw_bundle("big"), self.KEY: "a"})
    self.outcome = self.fail
    self.manager._ensure_backup_small_model()
    assert self.attempts == [], "a pick not tried yet goes first"
    self.manager._process_download_requests()
    for _ in range(3):
      self.manager._ensure_backup_small_model()
    assert self.attempts == ["a", manager_module.DEFAULT_MODEL_REF], "a failing backup waits too"
    assert self.store[self.KEY] == "a"

  def test_clearing_the_cache_keeps_the_fallback_files(self):
    root = self._on_disk(self.manager.source_models["qcom"][0])
    for name in ("backup.pkl", "unused.pkl"):
      pathlib.Path(root, name).write_bytes(b"x")
    self.store[ACTIVE_BUNDLE_KEYS["qcom"]] = self.manager.source_models["qcom"][0].to_dict()
    active = self.manager.source_models["qcom"][0].models[0].artifact.fileName
    with mock.patch.object(manager_module, "kept_files", return_value={"backup.pkl"}):
      self.manager.clear_model_cache()
    assert set(os.listdir(root)) == {active, "backup.pkl"}

  def test_the_backup_is_a_stand_in_for_a_pick_still_waiting(self):
    self.manager.chestnut_present = True
    self.store[ACTIVE_BUNDLE_KEYS["chestnut"]] = raw_bundle("big")
    self.store["ModelManager_CarryOver"] = {"qcom": {"ref": "a", "internalName": "A"}}
    self.manager._ensure_backup_small_model()
    assert self.store["ModelManager_CarryOver"]["qcom"] == {"ref": "a", "internalName": "A", "fallback": manager_module.DEFAULT_MODEL_REF}


class TestSmallSlotUnderTheLink(OpenpilotTestCase):
  """The accelerator's fallback is the small model the user picked. The qcom slot
  reads the same with the link on, off or unset, and nothing in the models
  package asks the accelerator which modeld to run."""

  @staticmethod
  def _params(qcom: dict | None) -> mock.MagicMock:
    params = mock.MagicMock()
    params.get.side_effect = lambda key: {"ModelManager_ActiveBundle": qcom}.get(key)
    return params

  @staticmethod
  def _raw_bundle(ref: str) -> dict:
    bundle = custom.ModelManagerSP.ModelBundle.new_message()
    bundle.ref = ref
    bundle.minimumSelectorVersion = helpers.REQUIRED_JSON_VERSION
    bundle.internalName = ref
    bundle.displayName = ref
    bundle.runner = custom.ModelManagerSP.Runner.tinygrad
    return bundle.to_dict()

  def test_the_stored_bundle_reads_the_same_whatever_the_link_says(self):
    params = self._params(self._raw_bundle("custom_small"))
    for values in ({"JetlinkLink": 1}, {}):
      with _jetlink_params(values), mock.patch("openpilot.sunnypilot.models.helpers.chestnut_present", return_value=False):
        assert get_selected_bundle(params, "qcom").ref == "custom_small"
        assert get_active_bundle(params).ref == "custom_small"


@unittest.skipUnless(os.environ.get('RUN_INTEGRATION_TESTS'), 'requires external network')
class TestLiveModelManifest(OpenpilotTestCase):
  def test_all_manifest_urls_available(self):
    from openpilot.sunnypilot.models.fetcher import ModelFetcher

    manifest = requests.get(ModelFetcher.MODEL_URL, timeout=30).json()
    session = requests.Session()
    dead = []

    for bundle in manifest.get('bundles', []):
      for model in bundle.get('models', []):
        artifact = model['artifact']
        url = artifact['download_uri']['url']
        try:
          r = session.head(url, timeout=15, allow_redirects=True)
          if r.status_code != 200:
            dead.append(f"{bundle.get('short_name')}: HTTP {r.status_code} {url}")
        except requests.RequestException as e:
          dead.append(f"{bundle.get('short_name')}: {type(e).__name__} {url}")
    assert not dead, "unreachable model URLs:\n" + "\n".join(dead)


if __name__ == '__main__':
  unittest.main()
