"""Preview or export the Tesla menu on a C4. No device writes or Git operations."""
import argparse
import json
from pathlib import Path
import subprocess

from openpilot.sunnypilot.system.tesla_defaults import FLAGS, PROFILE, _atomic, cfg, decode_profile, read_local


def export_local(root):
  _, current = read_local(root)
  levels = {k: current.get(k, default) for k, default in cfg.DEFAULT_CONFIG.items()}
  flags = {k: current.get(k, k not in ("tlssc", "coexist")) for k in FLAGS}
  return {"schema": 1, "levels": levels, "flags": flags}


def export_device(host, identity):
  # Use existing getters so this also works before the defaults feature is installed.
  getters = {k: f"get_{k}_enabled" for k in FLAGS}
  getters["p4_enabled"] = "get_p4_enabled"
  getters["cutin"] = "get_cutin_assist_enabled"
  getters["blinker_pause"] = "get_blinker_pause_lat_enabled"
  script = f"""import json
from openpilot.selfdrive.controls.lib import tesla_custom_config as cfg
levels = cfg.load_config()
flags = {{k: getattr(cfg, name)() for k, name in {getters!r}.items()}}
print(json.dumps({{"schema": 1, "levels": {{k: levels[k] for k in {list(cfg.DEFAULT_CONFIG)!r}}}, "flags": flags}}))
"""
  args = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=6"]
  if identity:
    args += ["-i", str(identity.expanduser())]
  args += ["--", host, "cd /data/openpilot && PYTHONPATH=. /usr/local/venv/bin/python -B -"]
  result = subprocess.run(args, input=script, capture_output=True, text=True, timeout=20, check=True)
  return json.loads(result.stdout)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  source = parser.add_mutually_exclusive_group(required=True)
  source.add_argument("--device", help="SSH destination, e.g. comma@comma.local")
  source.add_argument("--data-dir", type=Path, help="Local copy of /data")
  parser.add_argument("--identity", type=Path, help="SSH private key path")
  parser.add_argument("--write", action="store_true", help="Replace the branch default profile after validation")
  args = parser.parse_args()
  try:
    if args.data_dir and not args.data_dir.is_dir():
      parser.error("Data directory does not exist")
    profile = export_device(args.device, args.identity) if args.device else export_local(args.data_dir)
    decode_profile(profile)
    text = json.dumps(profile, indent=2) + "\n"
    if args.write:
      _atomic(PROFILE, text)
    print(text, end="")
  except (OSError, ValueError, subprocess.SubprocessError) as exc:
    parser.error(str(exc))


if __name__ == "__main__":
  main()
