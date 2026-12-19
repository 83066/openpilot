#!/usr/bin/env python3
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import os
os.environ['GMMU'] = '0'
import multiprocessing
import time
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.modeld_v2.helpers import cache_is_fresh, load_model, prefetch_model_file, read_parts
from openpilot.sunnypilot.models.helpers import get_selected_bundle


def main():
  """
  The main entry point for offroad cache creation.
  Runs every 10 seconds and checks for a stale qcom model cache.
  """
  params, failed, native, prefetched, spawn = Params(), set(), set(), set(), multiprocessing.get_context("spawn")
  while True:
    for source in ("chestnut", "qcom"):
      sel = get_selected_bundle(params, source)
      sel_path = os.path.join(Paths.model_root(), sel.models[0].artifact.fileName) if sel and sel.models else ""
      if os.path.isfile(sel_path):
        try:
          key = (sel_path, os.stat(sel_path).st_mtime_ns)
        except OSError:
          key = None
        if key is not None and key not in prefetched:
          prefetch_model_file(sel_path)
          prefetched.add(key)
          cloudlog.info(f"prefetched {source} model into page cache: {sel_path}")

    bundle = get_selected_bundle(params, "qcom")
    path = os.path.join(Paths.model_root(), bundle.models[0].artifact.fileName) if bundle and bundle.models else ""
    if os.path.isfile(path) and not cache_is_fresh(path) and (attempt := (path, os.stat(path).st_mtime_ns)) not in failed | native:
      if "input_specs" in read_parts(path)[1]:  # native models are fused
        native.add(attempt)
      else:
        (worker := spawn.Process(target=load_model, args=(path,), daemon=True)).start()
        worker.join()
        if not cache_is_fresh(path):
          cloudlog.error(f"model cache warmup failed for {path} with exit code {worker.exitcode}")
          failed.add(attempt)
    time.sleep(10)


if __name__ == "__main__":
  main()
