import subprocess
import unittest
from unittest.mock import patch

from openpilot.system.updated import git_transport as gt

SHA = "a" * 40


class TestTransport(unittest.TestCase):
  @patch.object(gt, "command")
  def test_direct(self, cmd):
    cmd.side_effect = ["opc4", SHA + "\trefs/heads/opc4"]
    self.assertEqual(gt.remote_heads(".", "opc4"), {"opc4": SHA})

  @patch.object(gt, "command")
  def test_api_after_timeout(self, cmd):
    cmd.side_effect = ["opc4", subprocess.TimeoutExpired("git", 9), gt.ORIGIN,
                       '{"name":"opc4","commit":{"sha":"' + SHA + '"}}']
    self.assertEqual(gt.remote_heads(".", "opc4"), {"opc4": SHA})

  @patch.object(gt, "command")
  def test_untrusted_head(self, cmd):
    cmd.side_effect = ["opc4", "", gt.ORIGIN, '{"name":"opc4","commit":{"sha":"bad"}}']
    with self.assertRaises(ValueError):
      gt.remote_heads(".", "opc4")

  @patch.object(gt, "command")
  @patch.object(gt, "git_endpoint_ready", return_value=True)
  def test_stale_mirror(self, ready, cmd):
    attempted = []
    cmd.side_effect = ["opc4", gt.ORIGIN, "true", subprocess.TimeoutExpired("git", 300),
                       "", "b" * 40, "", SHA, ""]
    gt.fetch_verified(".", "opc4", SHA, attempted.append)
    self.assertEqual(attempted, [0, 1, 2])
    self.assertEqual(cmd.call_args.args[0][-2:], ["refs/remotes/origin/opc4", SHA])

  @patch.object(gt, "command")
  def test_no_mirror_for_other_origin(self, cmd):
    cmd.side_effect = ["opc4", "private", "true", "", "b" * 40]
    with self.assertRaises(RuntimeError):
      gt.fetch_verified(".", "opc4", SHA, lambda _: None)
    self.assertEqual(cmd.call_count, 5)

  @patch.object(gt, "command")
  @patch.object(gt, "git_endpoint_ready", side_effect=[False, True])
  def test_skip_stalled_origin(self, ready, cmd):
    attempted = []
    cmd.side_effect = ["opc4", gt.ORIGIN, "true", "", SHA, ""]
    gt.fetch_verified(".", "opc4", SHA, attempted.append)
    self.assertEqual(attempted, [0, 1])
    self.assertIn(gt.MIRRORS[0] + gt.ORIGIN, cmd.call_args_list[3].args[0])

  @patch.object(gt, "command", return_value="text/html")
  def test_reject_proxy_landing_page(self, cmd):
    self.assertFalse(gt.git_endpoint_ready(".", gt.ORIGIN))
