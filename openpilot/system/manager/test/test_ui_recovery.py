import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from openpilot.system.manager.process import PythonProcess, UIRecovery


class TestUIRecovery(unittest.TestCase):
  def setUp(self):
    self.ui = PythonProcess("ui", "openpilot.selfdrive.ui.ui", lambda *_: True)
    self.ui.proc = Mock(exitcode=1, pid=100)
    self.sm = Mock()
    self.sm.updated = dict.fromkeys(("deviceState", "selfdriveState", "carControl"), True)
    self.sm.all_checks.return_value = True
    self.sm.__getitem__ = Mock(side_effect={
      "deviceState": SimpleNamespace(started=True),
      "selfdriveState": SimpleNamespace(enabled=False, active=False),
      "carControl": SimpleNamespace(latActive=False, longActive=False),
    }.__getitem__)
    self.guard = UIRecovery()

  def test_delayed_until_disengaged(self):
    with patch.object(self.ui, "start") as start:
      for t in (0, 1, 5):
        self.guard.update(self.ui, self.sm, t)
      for service, field in (("selfdriveState", "enabled"), ("selfdriveState", "active"),
                             ("carControl", "longActive"), ("carControl", "latActive")):
        setattr(self.sm[service], field, True)
        self.guard.update(self.ui, self.sm, 7)
        setattr(self.sm[service], field, False)
      self.sm.all_checks.return_value = False
      self.guard.update(self.ui, self.sm, 8)
      start.assert_not_called()
      self.sm.all_checks.return_value = True
      self.guard.update(self.ui, self.sm, 9)
      start.assert_called_once()

  def test_offroad_restart_budget(self):
    self.sm["deviceState"].started = False
    with patch("openpilot.system.manager.process.Process") as spawn:
      spawn.return_value.exitcode = 1
      for t in range(120):
        self.guard.update(self.ui, self.sm, t)
      self.assertEqual(spawn.call_count, 3)

  def test_never_restart_live_stopped_or_other_processes(self):
    with patch.object(self.ui, "start") as start:
      for name, code, stopping in (("ui", None, False), ("ui", 1, True), ("plannerd", 1, False)):
        self.ui.name, self.ui.proc.exitcode, self.ui.shutting_down = name, code, stopping
        for t in (0, 10):
          self.guard.update(self.ui, self.sm, t)
      start.assert_not_called()

  def test_stale_control_and_spawn_failure(self):
    dead = self.ui.proc
    self.sm.updated["carControl"] = False
    with patch.object(self.ui, "start", side_effect=OSError("spawn failed")) as start:
      self.guard.update(self.ui, self.sm, 0)
      self.guard.update(self.ui, self.sm, 6)
      start.assert_not_called()
      self.sm.updated["carControl"] = True
      self.guard.update(self.ui, self.sm, 7)
      self.assertIs(self.ui.proc, dead)
      self.guard.update(self.ui, self.sm, 8)
      self.guard.update(self.ui, self.sm, 22)
      start.assert_called_once()
      self.guard.update(self.ui, self.sm, 23)
      self.assertEqual(start.call_count, 2)
