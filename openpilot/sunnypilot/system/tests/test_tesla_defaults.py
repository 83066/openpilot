import contextlib
import io
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.selfdrive.controls.lib import tesla_custom_config as cfg
from openpilot.sunnypilot.system import tesla_defaults as defaults
from openpilot.tools import export_tesla_defaults as export


class TestTeslaDefaults(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.root = Path(tmp.name)
    self.data = self.root / "data"
    self.data.mkdir()
    self.file = self.data / defaults.LEVEL_FILE
    self.profile = self.root / "defaults.json"
    self.base = export.export_local(self.data)
    self.state = self.data / cfg.CHOICES_DIR / "baseline.json"

  def boot(self):
    self.profile.write_text(json.dumps(self.base))
    return defaults.apply_defaults(self.data, self.profile)

  def flag(self, key):
    return self.data / Path(defaults.FLAGS[key]).name

  def test_shipped_profile_round_trip(self):
    profile = json.loads(defaults.PROFILE.read_text())
    defaults.apply_defaults(self.data)
    self.assertEqual(export.export_local(self.data), profile)
    self.assertEqual(defaults.apply_defaults(self.data), [])

  def test_new_install_and_no_writes_on_reboot(self):
    self.assertEqual(export.export_local(self.data), self.base)
    self.boot()
    self.assertEqual(json.loads(self.file.read_text()), cfg.DEFAULT_CONFIG)
    self.assertEqual(cfg.load_config(self.file)["coop_mode"], 3)
    self.assertEqual(export.export_local(self.data), self.base)
    self.assertFalse(self.flag("coexist").exists())
    with patch.object(defaults, "_atomic", side_effect=AssertionError):
      self.assertEqual(self.boot(), [])

  def test_legacy_equal_values_preserved_missing_filled(self):
    self.file.write_text('{"follow_level":1,"coop_mode":2,"control_mode":1,"future":45}')
    self.flag("cutin").write_text("0")
    self.base["flags"]["coexist"] = True
    self.boot()
    self.base["levels"].update(follow_level=0, coast_level=2)
    self.boot()
    raw = json.loads(self.file.read_text())
    self.assertEqual((raw["follow_level"], raw["coop_mode"], raw["control_mode"], raw["future"], raw["coast_level"]), (1, 2, 1, 45, 2))
    self.assertFalse(cfg.get_cutin_assist_enabled(self.flag("cutin")))
    self.assertFalse(self.flag("coexist").exists())

  def test_user_returns_to_default_then_two_updates(self):
    self.boot()
    cfg.set_level("follow_level", 0, self.file)
    cfg.set_level("follow_level", 1, self.file)
    cfg.set_auto_personality_enabled(True, self.flag("auto_personality"))
    cfg.set_tlssc_enabled(False, self.flag("tlssc"))
    for value in (0, 2):
      self.base["levels"].update(follow_level=value, coast_level=value)
      self.base["flags"].update(auto_personality=False, tlssc=True, cutin=bool(value))
      self.boot()
      result = export.export_local(self.data)
      self.assertEqual(result["levels"]["follow_level"], 1)
      self.assertEqual(result["levels"]["coast_level"], value)
      self.assertTrue(result["flags"]["auto_personality"])
      self.assertFalse(result["flags"]["tlssc"])
      self.assertEqual(result["flags"]["cutin"], bool(value))

  def test_coexist_presence_and_explicit_off(self):
    self.base["flags"]["coexist"] = True
    self.boot()
    file = self.flag("coexist")
    self.assertTrue(cfg.get_coexist_enabled(file))
    cfg.set_coexist_enabled(False, file)
    self.boot()
    self.assertFalse(file.exists())

  def test_external_edits_retained_across_matching_revision(self):
    self.boot()
    self.flag("cem").write_text("0")
    self.base["flags"]["cem"] = False
    self.boot()
    self.base["flags"]["cem"] = True
    self.boot()
    self.assertFalse(cfg.get_cem_enabled(self.flag("cem")))

  def test_preset_pins_only_affected_fields(self):
    self.boot()
    with patch.object(cfg, "_set_flag", side_effect=lambda path, value: None):
      cfg.apply_preset(0, self.file)
    self.base["levels"].update(coop_mode=1, sla_mode=2, launch_level=1)
    self.boot()
    levels = cfg.load_config(self.file)
    self.assertEqual((levels["coop_mode"], levels["sla_mode"], levels["launch_level"]), (3, 2, 2))

  def test_corrupt_state_or_settings_preserved(self):
    self.boot()
    before = self.file.read_bytes()
    self.base["levels"]["brake_level"] = 2
    for target in (self.state, self.file, self.flag("cutin")):
      original = target.read_bytes()
      target.write_text("{")
      with self.assertRaises(ValueError):
        self.boot()
      self.assertEqual(target.read_text(), "{")
      target.write_bytes(original)
      self.assertEqual(before, self.file.read_bytes())

  def test_invalid_profile_never_applied(self):
    for section, key, val in (("flags", "log_upload", True), ("flags", "p4_enabled", 1),
                              ("levels", "control_mode", False), ("levels", "follow_level", 7)):
      self.base = export.export_local(self.data)
      self.base[section][key] = val
      with self.assertRaises(ValueError):
        self.boot()
      self.assertEqual(list(self.data.iterdir()), [])

  def test_local_export_only_whitelisted_values(self):
    self.boot()
    self.file.write_text('{"follow_level":2,"VIN":"secret"}')
    (self.data / "tesla_log_upload_enabled").write_text("1")
    (self.data / "devices.json").write_text("secret")
    output = export.export_local(self.data)
    defaults.decode_profile(output)
    self.assertNotIn("secret", json.dumps(output))
    self.assertNotIn("log_upload", output["flags"])
    self.assertEqual(output["levels"]["follow_level"], 2)

  def test_device_export_script_no_network(self):
    # Run the exact SSH payload against the local configuration module.
    source = dict(cfg.DEFAULT_CONFIG, follow_level=2, coop_mode=1, control_mode=1)
    def local_run(args, **kw):
      self.assertIn("-B", args[-1])
      with (contextlib.redirect_stdout(io.StringIO()) as stdout,
            patch.object(cfg, "load_config", return_value=source),
            patch.object(cfg, "get_p4_enabled", return_value=False),
            patch.object(cfg, "get_coexist_enabled", return_value=True),
            patch("builtins.open", side_effect=FileNotFoundError)):
        exec(kw["input"], {})
      return subprocess.CompletedProcess(args, 0, stdout=stdout.getvalue())
    with patch.object(subprocess, "run", side_effect=local_run):
      data = export.export_device("comma@localhost", None)
    self.assertEqual(data["levels"], source)
    self.assertFalse(data["flags"]["p4_enabled"])
    self.assertTrue(data["flags"]["coexist"])
    self.base = data
    self.boot()
    self.assertEqual(export.export_local(self.data), data)

  def test_new_key_added_on_upgrade(self):
    self.boot()
    for path in (self.state, self.file):
      values = json.loads(path.read_text())
      del values["lead_launch_level"]
      path.write_text(json.dumps(values))
    self.base["levels"]["lead_launch_level"] = 0
    self.assertEqual(self.boot(), ["lead_launch_level"])
    self.assertEqual(cfg.load_config(self.file)["lead_launch_level"], 0)

  def test_export_preview_write_and_reject_invalid_response(self):
    self.boot()
    cfg.set_level("brake_level", 2, self.file)
    args = ["export", "--data-dir", str(self.data)]
    before = self.profile.read_bytes()
    with patch.object(export, "PROFILE", self.profile), patch.object(sys, "argv", args), contextlib.redirect_stdout(io.StringIO()):
      export.main()
      self.assertEqual(before, self.profile.read_bytes())
      args.append("--write")
      export.main()
      self.assertEqual(json.loads(self.profile.read_text())["levels"]["brake_level"], 2)
      good = self.profile.read_bytes()
      with patch.object(export, "export_local", return_value={"bad": True}), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
        export.main()
      self.assertEqual(good, self.profile.read_bytes())
