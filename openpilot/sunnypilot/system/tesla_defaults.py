"""Install Tesla menu defaults on C4. Only manager startup writes branch values."""
import json
import os
from pathlib import Path
import tempfile

from openpilot.selfdrive.controls.lib import tesla_custom_config as cfg

PROFILE = Path(__file__).with_name("opc4_defaults.json")
LEVEL_FILE = Path(cfg.CONFIG_PATH).name
# Only Tesla menu switches. Never copy Params, pairing, upload or preheat settings.
FLAGS = {
  "tlssc": cfg.TLSSC_FLAG_PATH,
  "tlssc_alert": cfg.TLSSC_ALERT_FLAG_PATH,
  "auto_personality": cfg.AUTO_PERS_FLAG_PATH,
  "auto_lc_smooth": cfg.AUTO_LCS_FLAG_PATH,
  "cutin": cfg.CUTIN_FLAG_PATH,
  "lc_abort": cfg.LC_ABORT_FLAG_PATH,
  "side_avoid": cfg.SIDE_AVOID_FLAG_PATH,
  "blinker_pause": cfg.BLINKER_PAUSE_FLAG_PATH,
  "cem": cfg.CEM_FLAG_PATH,
  "coexist": cfg.COEXIST_FLAG_PATH,
  "p4_enabled": cfg.P4_ENABLED_FLAG_PATH,
}


def _atomic(path, text):
  with tempfile.NamedTemporaryFile("w", dir=path.parent, delete=False, encoding="utf-8") as f:
    temp = Path(f.name)
    try:
      f.write(text)
      f.flush()
      os.fsync(f.fileno())
      temp.replace(path)
    finally:
      temp.unlink(missing_ok=True)


def _validate(values):
  if not isinstance(values, dict) or values.keys() - (cfg.CONFIG_VALID_RANGES.keys() | FLAGS.keys()):
    raise ValueError("Unknown Tesla settings")
  for key, value in values.items():
    if key in FLAGS:
      if type(value) is not bool:
        raise ValueError(f"Invalid switch: {key}")
    elif type(value) is not int or value not in cfg.CONFIG_VALID_RANGES[key]:
      raise ValueError(f"Invalid level: {key}")


def decode_profile(profile):
  if not isinstance(profile, dict) or profile.keys() != {"schema", "levels", "flags"} or type(profile["schema"]) is not int or profile["schema"] != 1:
    raise ValueError("Invalid Tesla defaults schema")
  levels, flags = profile["levels"], profile["flags"]
  if not isinstance(levels, dict) or levels.keys() != cfg.CONFIG_VALID_RANGES.keys() or not isinstance(flags, dict) or flags.keys() != FLAGS.keys():
    raise ValueError("Incomplete or unknown Tesla defaults")
  _validate(levels | flags)
  return levels | flags


def read_local(root):
  level_path = root / LEVEL_FILE
  levels = json.loads(level_path.read_text()) if level_path.exists() else {}
  if not isinstance(levels, dict):
    raise ValueError("Invalid Tesla settings file")
  current = {k: levels[k] for k in cfg.CONFIG_VALID_RANGES if k in levels}
  for key, path in FLAGS.items():
    file = root / Path(path).name
    if file.exists():
      if key == "coexist":  # Only file presence matters, even if its contents are '0'.
        current[key] = True
      else:
        raw = file.read_text().strip().lower()
        if raw not in ("1", "true", "on", "yes", "0", "false", "off", "no"):
          raise ValueError(f"Invalid switch file: {key}")
        current[key] = raw in ("1", "true", "on", "yes")
  _validate(current)
  return levels, current


def apply_defaults(root=Path("/data"), profile=PROFILE):
  defaults = decode_profile(json.loads(profile.read_text()))
  levels, current = read_local(root)
  directory = root / cfg.CHOICES_DIR
  state = directory / "baseline.json"
  previous = json.loads(state.read_text()) if state.exists() else {}
  _validate(previous)
  directory.mkdir(mode=0o700, exist_ok=True)
  # Old devices have no baseline. Preserve all existing values, even if equal
  # to the shipped default. Coexist off is represented by an absent file.
  if current or levels or previous:
    current.setdefault("coexist", False)
  updates = {}
  for key, value in defaults.items():
    marker = directory / (Path(FLAGS[key]).name if key in FLAGS else key)
    if marker.exists():
      continue
    if key in current and current[key] != previous.get(key):
      marker.touch()
    elif current.get(key) != value:
      updates[key] = value

  level_changes = {k: v for k, v in updates.items() if k not in FLAGS}
  if level_changes:
    _atomic(root / LEVEL_FILE, json.dumps(levels | level_changes, separators=(",", ":")))
  for key in updates.keys() & FLAGS.keys():
    target = root / Path(FLAGS[key]).name
    if key == "coexist" and not updates[key]:
      target.unlink(missing_ok=True)
    else:
      _atomic(target, "1" if updates[key] else "0")
  if defaults != previous:
    _atomic(state, json.dumps(defaults, sort_keys=True))
  return sorted(updates)
