import datetime
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.system import clock_guard as guard


def test_boot_clock(tmp_path, monkeypatch):
  for key in ("NTP", "GPS", "FLOOR", "FALLBACK"):
    monkeypatch.setattr(guard, key, tmp_path / key)
  monkeypatch.setattr(guard, 'system_time_valid', lambda: True)
  assert not guard.trusted()
  guard.FLOOR.write_text('broken')
  assert guard.read_floor() is None
  with patch.object(guard.time, "time", return_value=1798358400):
    guard.remember()
  assert guard.read_floor().year == 2026
  assert not guard.trusted()
  guard.NTP.touch()
  assert guard.trusted()
  guard.NTP.unlink()
  guard.GPS.touch()
  assert guard.trusted()


def test_fix_validation():
  tracker = guard.FixClock()
  gps = SimpleNamespace(hasFix=True, unixTimestampMillis=1445126400000)
  assert tracker.observe(gps, 1, 1, True) is None
  gps.unixTimestampMillis = 1798358400000
  assert tracker.observe(gps, 2, 2, True) is None
  assert tracker.observe(gps, 2, 2, True) is None
  gps.unixTimestampMillis += 1000
  assert isinstance(tracker.observe(gps, 3, 3, True), datetime.datetime)
  gps.unixTimestampMillis += 86400000
  assert tracker.observe(gps, 4, 4, True) is None
  assert tracker.observe(gps, 5, 8, True) is None
  assert tracker.observe(gps, 8, 8, False) is None
  assert tracker.observe(gps, 10, 9, True) is None


def test_ntp_fallback_once(tmp_path, monkeypatch):
  monkeypatch.setattr(guard, "NTP", tmp_path / "ntp")
  monkeypatch.setattr(guard, "FALLBACK", tmp_path / "fallback.conf")
  with patch.object(guard.subprocess, "run") as run:
    guard.NTP.touch()
    guard.retry_ntp(tmp_path)
    run.assert_not_called()
    guard.NTP.unlink()
    guard.retry_ntp(tmp_path)
    assert run.call_count == 2
    install, restart = run.call_args_list
    assert install.args[0][:3] == ["sudo", "-n", "/usr/bin/install"]
    assert b"ntp.aliyun.com" in install.kwargs["input"]
    assert restart.args[0][-1] == "systemd-timesyncd.service"
    guard.FALLBACK.touch()
    guard.retry_ntp(tmp_path)
    assert run.call_count == 2
