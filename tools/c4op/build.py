#!/usr/bin/env python3
"""Build the c4op checkout without activating it or flashing hardware."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import time
from urllib.parse import urlsplit


ROOT = Path(__file__).resolve().parents[2]


def check_wheel_pair(root):
  # Build provenance only. Permission to transmit always comes from the live health packet.
  images = {"panda/board/obj/panda_h7.bin.signed": b"TESLA_CAPS_V1_TX",
            "openpilot/selfdrive/pandad/pandad": b"TESLA_CAPS_V1_RX"}
  hashes, missing = {}, []
  for path, marker in images.items():
    payload = (root / path).read_bytes()
    if marker not in payload:
      missing.append(path)
    hashes[path] = hashlib.sha256(payload).hexdigest()
  if missing:
    raise RuntimeError("Rebuild Tesla capability pair, stale or unmarked files: " + ", ".join(missing))
  return hashes


def run_build(firmware_only, jobs, proxy, sync_dependencies, wheel_pair=False):
  if sys.version_info[:2] != (3, 12):
    raise RuntimeError("Use Python 3.12 from the AGNOS dependency environment")
  if platform.system() != "Linux" or platform.machine() != "aarch64":
    raise RuntimeError("Native validation targets comma four on Linux aarch64")
  if not Path("/AGNOS").exists() or Path("/VERSION").read_text().strip() != "20.6":
    raise RuntimeError("This build profile targets AGNOS 20.6")

  required = ["SConstruct", "panda/SConstruct", "panda/SConscript", "msgq_repo/SConscript",
              "panda/board/stm32h7/self_test.s", "opendbc_repo/opendbc/safety/modes/tesla.h"]
  missing = [name for name in required if not (ROOT / name).is_file()]
  if missing:
    raise RuntimeError("Missing source files " + ", ".join(missing))

  self_test = (ROOT / "panda/board/drivers/self_test.h").read_text()
  if "CUSTOM_NO_SELFTEST" in self_test or "static inline uint32_t cpu_test" in self_test:
    raise RuntimeError("CPU/FPU self-test implementation has been replaced")
  if "bool ram_ok = (self_test_cookie == SELF_TEST_PASS);" not in self_test:
    raise RuntimeError("Boot RAM self-test cookie check is missing")
  if 'env.Object("./board/stm32h7/self_test.s")' not in (ROOT / "panda/SConscript").read_text():
    raise RuntimeError("Firmware build must link the startup self-test assembly")

  environment = os.environ.copy()
  environment["PYTHONPATH"] = str(ROOT)
  environment["PATH"] = str(Path(sys.executable).parent) + os.pathsep + environment.get("PATH", "")
  output = ROOT / ".c4op"
  output.mkdir(exist_ok=True)
  environment["XDG_CACHE_HOME"] = str(output / "cache")
  environment["CACHEDB"] = str(output / "cache/tinygrad/cache.db")
  environment["UV_CACHE_DIR"] = str(output / "uv-cache")
  if proxy:
    parsed_proxy = urlsplit(proxy)
    if parsed_proxy.scheme not in ("http", "https") or not parsed_proxy.hostname:
      raise RuntimeError("Proxy must be an HTTP or HTTPS proxy URL")
    for name in ("HTTP_PROXY", "HTTPS_PROXY", "http_proxy", "https_proxy"):
      environment[name] = proxy
  if sync_dependencies:
    for variable, executable in (("CC", "clang"), ("CXX", "clang++")):
      if variable not in environment:
        compiler = shutil.which(executable, path=environment["PATH"])
        if compiler is None:
          raise RuntimeError("Missing native dependency compiler " + executable)
        environment[variable] = compiler
    dependency_log = output / "dependency-sync.log"
    print("Installing dependencies from uv.lock into the checkout virtual environment", flush=True)
    command = ["uv", "sync", "--frozen", "--all-extras", "--all-groups", "--python", sys.executable]
    with dependency_log.open("w") as log:
      result = subprocess.run(command, cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT)
    if result.returncode:
      raise RuntimeError("Dependency installation failed, see " + str(dependency_log))
    command = [str(ROOT / ".venv/bin/python3"), str(Path(__file__).resolve()), "--jobs", str(jobs)]
    if firmware_only:
      command.append("--firmware-only")
    if wheel_pair:
      command.append("--wheel-pair")
    if proxy:
      command.extend(["--proxy", proxy])
    subprocess.run(command, cwd=ROOT, env=environment, check=True)
    return
  imports = "import SCons, opendbc" if firmware_only else "import SCons, numpy, nanobind, eigen, opendbc"
  subprocess.run([sys.executable, "-c", imports],
                 cwd=ROOT, env=environment, check=True)
  subprocess.run([sys.executable, "-c",
                  "from openpilot.common.hardware import HARDWARE; "
                  "assert HARDWARE.get_device_type() == 'mici', 'This profile targets comma four (mici)'"],
                 cwd=ROOT, env=environment, check=True)

  model_hashes = {}
  if not firmware_only and not wheel_pair:
    resources = json.loads((ROOT / "tools/c4op/source_pins.json").read_text())["model_resources"]
    pointers = []
    for resource in resources:
      model = ROOT / resource["path"]
      with model.open("rb") as source:
        if source.read(128).startswith(b"version https://git-lfs.github.com/spec/v1"):
          pointers.append(model)
    if pointers:
      print("Fetching and verifying model resources before compilation", flush=True)
      resource_log = output / "resource-download.log"
      with resource_log.open("w") as log:
        result = subprocess.run([sys.executable, "lfs.py", "pull"], cwd=ROOT, env=environment,
                                stdout=log, stderr=subprocess.STDOUT)
      if result.returncode:
        raise RuntimeError("Model resource download failed, see " + str(resource_log))
    for resource in resources:
      model = ROOT / resource["path"]
      with model.open("rb") as source:
        digest = hashlib.file_digest(source, "sha256").hexdigest()
      if digest != resource["sha256"] or model.stat().st_size != resource["size"]:
        raise RuntimeError("Model resource integrity check failed for " + resource["path"])
      model_hashes[resource["path"]] = digest
  scope = "wheel-pair" if wheel_pair else "firmware" if firmware_only else "application"
  log_path = output / (scope + "-build.log")
  command = [sys.executable, "-m", "SCons", "-j", str(jobs)]
  build_directory = ROOT
  if firmware_only:
    build_directory = ROOT / "panda"
    command.append("board/obj/panda_h7.bin.signed")
  else:
    command.append("--minimal")
    if wheel_pair:
      command.extend(["panda/board/obj/panda_h7.bin.signed", "openpilot/selfdrive/pandad/pandad"])

  with log_path.open("w") as log:
    result = subprocess.run(command, cwd=build_directory, env=environment, stdout=log, stderr=subprocess.STDOUT)
  if result.returncode:
    print(log_path.read_text(errors="replace")[-12000:], file=sys.stderr)
    raise RuntimeError("Build failed, see " + str(log_path))

  artifact = ROOT / "panda/board/obj/panda_h7.bin.signed"
  record = {
    "scope": scope,
    "built_at_unix": int(time.time()),
    "commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
    "firmware_sha256": hashlib.sha256(artifact.read_bytes()).hexdigest(),
    "firmware_size": artifact.stat().st_size,
    "source_self_tests": "real CPU/FPU assembly and boot RAM cookie check",
    "model_sha256": model_hashes,
    "hardware_installation_verified": False,
  }
  if not firmware_only:
    record["wheel_pair"] = check_wheel_pair(ROOT)
  (output / (scope + "-build.json")).write_text(json.dumps(record, indent=2) + "\n")
  print(json.dumps(record, indent=2))
  print("Build log", log_path)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  scope = parser.add_mutually_exclusive_group()
  scope.add_argument("--firmware-only", action="store_true")
  scope.add_argument("--wheel-pair", action="store_true", help="Build H7 and pandad together in a full AGNOS source checkout")
  scope.add_argument("--check-wheel-pair", action="store_true", help="Offline prebuilt check, no build or hardware access")
  parser.add_argument("--jobs", type=int, default=2, choices=range(1, 5))
  parser.add_argument("--proxy", help="HTTP proxy URL used only by this build and its resource downloads")
  parser.add_argument("--sync-deps", action="store_true", help="Install uv.lock into .venv before building")
  arguments = parser.parse_args()
  try:
    if arguments.check_wheel_pair:
      print(json.dumps(check_wheel_pair(ROOT), indent=2))
      return 0
    run_build(arguments.firmware_only, arguments.jobs, arguments.proxy, arguments.sync_deps, arguments.wheel_pair)
  except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as error:
    print("c4op build failed", str(error), file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
