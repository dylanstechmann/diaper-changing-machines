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
        self.assertEqual(res["bench_pack_count"], 10)
        self.assertEqual(res["schematic_count"], 10)
        self.assertEqual(res["rollout_count"], 30)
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
            shutil.copy2(ROOT / "web" / "favicon.svg", wdir / "favicon.svg")
            shutil.copytree(ROOT / "web" / "vendor", wdir / "vendor")
            shutil.copytree(ROOT / "web" / "schematics", wdir / "schematics")

            # External CDN script tag must fail closed
            (wdir / "index.html").write_text(
                '<!doctype html><script src="https://cdn.example.com/lib.js"></script>',
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "forbidden external src/href"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # Forbidden javascript: URI scheme in asset tag must fail closed
            (wdir / "index.html").write_text(
                '<!doctype html><script src="javascript:alert(1)"></script>',
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "forbidden URI scheme"):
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
            orig_manifest = json.loads((ROOT / "web" / "gallery-manifest.json").read_text(encoding="utf-8"))

            m_data = json.loads(json.dumps(orig_manifest))
            m_data["sim_rollouts"] = {"rollouts": []}
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_data), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "30 OSMesa sim_rollouts"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # External https://, data:, javascript:, leading-slash, and path-traversal asset URLs must fail closed
            for bad_url in (
                "https://evil.example/x.glb",
                "data:image/svg+xml,<svg/>",
                "javascript:alert(1)",
                "../escape.glb",
                "/assets/m01/default.glb",
            ):
                m_bad_url = json.loads(json.dumps(orig_manifest))
                m_bad_url["machines"][0]["assets"]["default_glb"] = bad_url
                (wdir / "gallery-manifest.json").write_text(json.dumps(m_bad_url), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "Unsafe relative asset path"):
                    mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            m_host_leak = json.loads(json.dumps(orig_manifest))
            m_host_leak["machines"][0]["assets"]["default_glb"] = "/etc/passwd"
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_host_leak), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Host path leak"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # Nested software_safety_reliance=True inside closed_loop_sim must fail closed
            m_bad_cl = json.loads(json.dumps(orig_manifest))
            m_bad_cl["closed_loop_sim"]["software_safety_reliance"] = True
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_bad_cl), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "software_safety_reliance"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # Nested rehearsal count & nested hardware_status tampering must fail closed
            m_bad_reh = json.loads(json.dumps(orig_manifest))
            m_bad_reh["safety_wiring_and_test_rig"]["mujoco_virtual_rehearsals"]["passed_checks"] = 29
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_bad_reh), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "30/30"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            m_bad_hw = json.loads(json.dumps(orig_manifest))
            m_bad_hw["safety_wiring_and_test_rig"]["schematics"]["m01"]["single_fault_fmea"][0]["hardware_status"] = "measured"
            (wdir / "gallery-manifest.json").write_text(json.dumps(m_bad_hw), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "hardware_status"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)

            # External CSS url() in index.html must fail closed
            (wdir / "gallery-manifest.json").write_text(json.dumps(orig_manifest), encoding="utf-8")
            (wdir / "index.html").write_text(
                '<!doctype html><style>body{background:url(https://cdn.example.com/bg.png);}</style>',
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "forbidden external CSS"):
                mod.verify_web_bundle(root=ROOT, web_dir=wdir, strict_assets=False, check_workflows=False)


if __name__ == "__main__":
    unittest.main()
