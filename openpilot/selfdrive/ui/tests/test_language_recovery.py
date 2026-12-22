import unittest
from unittest.mock import Mock, patch

from openpilot.system.ui.lib.multilang import Multilang


class TestLanguageRecovery(unittest.TestCase):
  def test_corrupt_translation_uses_source_without_changing_user_preference(self):
    lang = Multilang.__new__(Multilang)
    lang._language = "zh-CHS"
    lang._params = Mock()
    lang._translations = {"MAX": "最大"}
    lang._plurals = {"car": ["辆车"]}
    for exc in (ValueError("broken PO"), FileNotFoundError(), UnicodeError()):
      with self.subTest(exc=exc), patch("openpilot.system.ui.lib.multilang.load_translations", side_effect=exc):
        lang.setup()
        self.assertEqual(lang.tr("MAX"), "MAX")
        self.assertEqual(lang.trn("car", "cars", 2), "cars")
        self.assertEqual(lang.language, "zh-CHS")
        lang._params.put.assert_not_called()
