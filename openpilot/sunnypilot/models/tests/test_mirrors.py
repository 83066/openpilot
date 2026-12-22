import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import requests

from openpilot.sunnypilot.models import mirrors


class TestModelMirrors(unittest.TestCase):
  def setUp(self):
    mirrors.reset_preferred_cache()

  def test_manifest_candidates_and_preferred_caching(self):
    raw = "https://raw.githubusercontent.com/sunnypilot/sunnypilot-models/refs/heads/gh-pages/docs/driving_models_v25.json"
    cands = mirrors.candidate_manifest_urls(raw, now=100.0)
    self.assertEqual([i for i, _ in cands], list(range(11)))
    self.assertEqual(cands[0][1], raw)
    self.assertEqual(cands[1][1], "https://fastly.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[2][1], "https://gcore.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[3][1], "https://cdn.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[4][1], "https://testingcf.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[5][1], "https://jsdelivr.b-cdn.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[6][1], "https://jsd.onmicrosoft.cn/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[7][1], f"https://gh-proxy.com/{raw}")
    self.assertEqual(cands[8][1], f"https://edgeone.gh-proxy.com/{raw}")
    self.assertEqual(cands[9][1], f"https://hk.gh-proxy.com/{raw}")
    self.assertEqual(cands[10][1], f"https://ghfast.top/{raw}")

    # Mark edgeone gh-proxy (idx=8) preferred -> moves to front until TTL expires
    mirrors.mark_preferred("manifest", 8, now=100.0)
    cands2 = mirrors.candidate_manifest_urls(raw, now=200.0)
    self.assertEqual(cands2[0][0], 8)
    self.assertEqual(len(cands2), 11)

    # After TTL expiry -> resets to official origin first
    cands3 = mirrors.candidate_manifest_urls(raw, now=100.0 + mirrors.PREFERRED_TTL_S + 1.0)
    self.assertEqual([i for i, _ in cands3], list(range(11)))

  def test_html_hijack_detection(self):
    class _Resp:
      def __init__(self, ctype):
        self.headers = {"Content-Type": ctype}
    self.assertTrue(mirrors.is_html_hijack(_Resp("text/html; charset=utf-8")))
    self.assertFalse(mirrors.is_html_hijack(_Resp("application/octet-stream")))
    self.assertFalse(mirrors.is_html_hijack(_Resp("application/json")))

  def test_hf_candidates_preferred_and_custom_mirror(self):
    hf = "https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/a.pkl"
    with tempfile.TemporaryDirectory() as d:
      cfg = Path(d) / "mirror"
      cands = mirrors.candidate_download_urls(hf, now=50.0, custom_mirror_path=str(cfg))
      self.assertEqual(cands, [
        (0, hf),
        (1, "https://hf-mirror.com/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/a.pkl"),
      ])

      mirrors.mark_preferred("hf", 1, now=50.0)
      cands2 = mirrors.candidate_download_urls(hf, now=60.0, custom_mirror_path=str(cfg))
      self.assertEqual([i for i, _ in cands2], [1, 0])

      cfg.write_text("https://oss.example.com/hf/\n", encoding="utf-8")
      cands3 = mirrors.candidate_download_urls(hf, now=60.0, custom_mirror_path=str(cfg))
      self.assertEqual(cands3[2], (2, "https://oss.example.com/hf/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/a.pkl"))

  def test_non_github_or_local_urls_untouched(self):
    local = "http://127.0.0.1:8080/model.pkl"
    self.assertEqual(mirrors.candidate_manifest_urls(local), [(0, local)])
    self.assertEqual(mirrors.candidate_download_urls(local), [(0, local)])

  def test_persisted_preferred_survives_restart(self):
    with tempfile.TemporaryDirectory() as d:
      pref_file = str(Path(d) / "pref.json")
      mirrors._save_persisted_preferred("manifest", 8, persist_path=pref_file)
      mirrors._preferred.clear()
      mirrors._preferred_loaded = False
      mirrors._load_persisted_preferred(100.0, persist_path=pref_file)
      self.assertEqual(mirrors._get_preferred("manifest", now=100.0), 8)

  def test_no_lookups_while_the_dns_servers_are_unreachable(self):
    mirrors.reset_preferred_cache()
    self.addCleanup(mirrors.reset_preferred_cache)
    with patch.object(mirrors.requests, "get", side_effect=requests.ConnectionError("offline")) as get:
      for host in ("a.example.com", "b.example.com", "a.example.com"):
        self.assertIsNone(mirrors.resolve_doh(host, now=100.0))
      self.assertEqual(get.call_count, len(mirrors.DOH_ENDPOINTS))
      self.assertIsNone(mirrors.resolve_doh("a.example.com", now=100.0 + mirrors.DOH_DOWN_S))
      self.assertEqual(get.call_count, 2 * len(mirrors.DOH_ENDPOINTS))

  def test_a_name_that_does_not_exist_is_not_an_outage(self):
    mirrors.reset_preferred_cache()
    self.addCleanup(mirrors.reset_preferred_cache)
    answer = MagicMock(status_code=200)
    answer.json.return_value = {"Status": 3}
    with patch.object(mirrors.requests, "get", return_value=answer):
      self.assertIsNone(mirrors.resolve_doh("nx.example.com", now=100.0))
    self.assertFalse(mirrors.doh_down(100.0))



if __name__ == "__main__":
  unittest.main()
