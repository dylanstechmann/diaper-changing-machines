"""Stdlib-only unit tests for Wave 17 static web bundle & GitHub Pages workflow verification."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import shutil
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT_PATH = ROOT / "scripts" / "verify_web_bundle.py"


def _load_verifier():
    spec = importlib.util.spec_from_file_location("verify_web_bundle", SCRIPT_PATH)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class WebBundleAndWorkflowTests(unittest.TestCase):
    def test_tracked_web_bundle_and_pinned_workflows_verify_cleanly(self) -> None:
        mod = _load_verifier()
        res = mod.verify_web_bundle(root=ROOT, strict_assets=False, check_workflows=True)
        self.assertEqual(res["status"], "verified")
        self.assertEqual(res["machine_count"], 14)
        self.assertEqual(res["bench_pack_count"], 8)
        self.assertEqual(res["schematic_count"], 8)
        self.assertGreaterEqual(res["pinned_workflow_actions"], 10)

    def test_verifier_rejects_unpinned_workflow_action(self) -> None:
        mod = _load_verifier()
        with tempfile.TemporaryDirectory() as td:
            bad_wf = Path(td) / "bad.yml"
            bad_wf.write_text("steps:\n  - uses: actions/checkout@v4\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                mod.verify_workflow_sha_pinning([bad_wf])

    def test_verifier_rejects_external_cdn_and_missing_strict_assets(self) -> None:
        mod = _load_verifier()
        with tempfile.TemporaryDirectory() as td:
            wdir = Path(td) / "web"
            wdir.mkdir()
            shutil.copy2(ROOT / "web" / "gallery-manifest.json", wdir / "gallery-manifest.json")
            shutil.copytree(ROOT / "web" / "vendor", wdir / "vendor")
            shutil.copytree(ROOT / "web" / "schematics", wdir / "schematics")

            # External CDN script tag must fail closed
            (wdir / "index.html").write_text(
                '<!doctype html><script src="https://cdn.example.com/lib.js"></script>',
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # Valid index.html without materialized web/assets/ must fail under strict_assets=True
            shutil.copy2(ROOT / "web" / "index.html", wdir / "index.html")
            with self.assertRaises(FileNotFoundError):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=True, check_workflows=False)

            # Sibling prefix-bypass path (../web-other/x.js) must fail closed even if file exists
            sibling = Path(td) / "web-other"
            sibling.mkdir()
            (sibling / "leak.js").write_text("console.log(1);", encoding="utf-8")
            (wdir / "index.html").write_text(
                '<!doctype html><script src="../web-other/leak.js"></script>',
                encoding="utf-8",
            )
            with self.assertRaises(FileNotFoundError):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # Missing/incomplete sim_rollouts in gallery-manifest.json must fail closed
            shutil.copy2(ROOT / "web" / "index.html", wdir / "index.html")
            import json
            m_data = json.loads((wdir / "gallery-manifest.json").read_text(encoding="utf-8"))
            m_data["sim_rollouts"] = {"rollouts": []}
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_data), encoding="utf-8")
            with self.assertRaises(ValueError):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)


if __name__ == "__main__":
    unittest.main()
