import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.ui.soundd import AudibleAlert as A, Soundd


class TestMadsChime(unittest.TestCase):
  def setUp(self):
    with patch("openpilot.sunnypilot.selfdrive.ui.quiet_mode.Params") as params:
      params.return_value.get_bool.return_value = True
      self.sound = Soundd()
    self.tick(A.none, False)

  def tick(self, alert, enabled):
    sm = {"selfdriveState": SimpleNamespace(alertSound=SimpleNamespace(raw=alert)),
          "selfdriveStateSP": SimpleNamespace(mads=SimpleNamespace(enabled=enabled))}
    class Messages(dict):
      updated = dict.fromkeys(sm, True)
    self.sound.get_audible_alert(Messages(sm))

  def test_quiet_simultaneous_edges_play_once(self):
    for alert, enabled in ((A.engage, True), (A.disengage, False)):
      self.tick(alert, enabled)
      expected = self.sound.loaded_sounds[alert] * self.sound.current_volume
      first = self.sound.get_sound_data(4096)
      self.tick(alert, enabled)
      self.tick(A.none, enabled)
      rest = self.sound.get_sound_data(len(expected) - len(first))
      self.assertTrue(np.any(expected))
      np.testing.assert_array_equal(np.concatenate([first, rest]), expected)
      self.tick(A.none, enabled)
      self.assertFalse(self.sound.get_sound_data(4096).any())

  def test_muted_native_before_or_after_edge(self):
    for first in (True, False):
      self.setUp()
      self.tick(A.prompt, False)
      self.tick(A.none, False)
      self.tick(A.engage if first else A.none, not first)
      if first:
        self.assertFalse(self.sound.get_sound_data(4096).any())
      self.tick(A.engage, True)
      self.assertEqual(self.sound.current_alert, A.engage)
      self.assertTrue(self.sound.get_sound_data(48000).any())

  def test_quiet_without_edge_stays_silent(self):
    self.tick(A.engage, False)
    self.tick(A.none, False)
    self.assertEqual(self.sound.current_alert, A.none)
    self.assertFalse(self.sound.get_sound_data(48000).any())

  def test_warning_takes_priority(self):
    self.tick(A.warningImmediateSystem, True)
    self.assertEqual(self.sound.current_alert, A.warningImmediateSystem)
    self.assertFalse(self.sound._mads_chime_active)

  def test_normal_native_not_restarted(self):
    self.sound.enabled = False
    self.tick(A.engage, False)
    self.sound.get_sound_data(4096)
    self.tick(A.none, True)
    self.assertEqual(self.sound.current_sound_frame, 4096)
    self.assertFalse(self.sound._mads_chime_active)

  def test_short_warning_survives_until_audio_callback(self):
    self.tick(A.warningImmediateSystem, False)
    self.tick(A.none, False)
    size = len(self.sound.loaded_sounds[A.warningImmediateSystem])
    self.assertTrue(self.sound.get_sound_data(size).any())
    self.assertEqual(self.sound.current_alert, A.none)
    self.assertFalse(self.sound.get_sound_data(4096).any())
