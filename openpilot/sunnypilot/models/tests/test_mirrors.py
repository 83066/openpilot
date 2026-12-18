import tempfile
import unittest
from pathlib import Path

from openpilot.sunnypilot.models import mirrors


class TestModelMirrors(unittest.TestCase):
  def setUp(self):
    mirrors.reset_preferred_cache()

  def test_manifest_candidates_and_preferred_caching(self):
    raw = "https://raw.githubusercontent.com/sunnypilot/sunnypilot-models/refs/heads/gh-pages/docs/driving_models_v25.json"
    cands = mirrors.candidate_manifest_urls(raw, now=100.0)
    self.assertEqual([i for i, _ in cands], [0, 1, 2, 3, 4])
    self.assertEqual(cands[0][1], raw)
    self.assertEqual(cands[1][1], "https://fastly.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[2][1], "https://gcore.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[3][1], "https://cdn.jsdelivr.net/gh/sunnypilot/sunnypilot-models@gh-pages/docs/driving_models_v25.json")
    self.assertEqual(cands[4][1], f"https://ghfast.top/{raw}")

    # Mark fastly jsDelivr (idx=1) preferred -> moves to front until TTL expires
    mirrors.mark_preferred("manifest", 1, now=100.0)
    cands2 = mirrors.candidate_manifest_urls(raw, now=200.0)
    self.assertEqual([i for i, _ in cands2], [1, 0, 2, 3, 4])

    # After TTL expiry -> resets to official origin first
    cands3 = mirrors.candidate_manifest_urls(raw, now=100.0 + mirrors.PREFERRED_TTL_S + 1.0)
    self.assertEqual([i for i, _ in cands3], [0, 1, 2, 3, 4])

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


if __name__ == "__main__":
  unittest.main()
