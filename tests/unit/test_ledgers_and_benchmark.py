"""Stdlib-only unit tests for all 14 machine profiles, honest subsystem evidence ledgers,
cross-morphology benchmark scorecards, and zero-host-path-leak hygiene.

Must run cleanly under stock ``python3`` with zero third-party packages installed.
"""

from __future__ import annotations

import copy
import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines.benchmark.compare import (  # noqa: E402
    BENCHMARK_SCHEMA,
    build_benchmark_summary,
    render_benchmark_markdown,
    validate_benchmark_summary,
)
from diaper_machines.ledger import (  # noqa: E402
    COMPILE_AND_SETTLE_ONLY_MACHINE_IDS,
    EXPECTED_MACHINE_IDS,
    FORBIDDEN_PATH_RE,
    GAUNTLET_MACHINE_IDS,
    REQUIRED_PROTECTIVE_FUNCTIONS,
    find_host_path_leaks,
    load_machine_profile,
    load_subsystem_evidence,
    loads_strict_json,
    validate_all_machine_ledgers,
    validate_machine_profile,
    validate_no_host_paths,
    validate_subsystem_evidence,
)
from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError  # noqa: E402
from diaper_machines.sub_bom import (  # noqa: E402
    SUB_BOM_SCHEMA,
    validate_all_sub_boms,
    validate_machine_sub_bom,
)


class StdlibLedgerAndBenchmarkTests(unittest.TestCase):
    def test_ledger_and_benchmark_modules_require_zero_third_party_imports(self):
        for forbidden_pkg in ("cadquery", "OCP", "mujoco", "pydantic", "numpy", "scipy", "trimesh"):
            self.assertNotIn(
                forbidden_pkg,
                sys.modules,
                f"Stdlib unit test unexpectedly imported third-party package {forbidden_pkg!r}",
            )

    def test_all_14_profiles_and_evidence_ledgers_are_valid_and_honest(self):
        bundle = validate_all_machine_ledgers(ROOT)
        self.assertEqual(set(bundle["profiles"].keys()), set(EXPECTED_MACHINE_IDS))
        self.assertEqual(set(bundle["evidences"].keys()), set(EXPECTED_MACHINE_IDS))

        for mid in EXPECTED_MACHINE_IDS:
            prof = bundle["profiles"][mid]
            evid = bundle["evidences"][mid]
            self.assertEqual(prof["status_boundary"], REQUIRED_STATUS_BOUNDARY)
            self.assertEqual(evid["status_boundary"], REQUIRED_STATUS_BOUNDARY)

            sim = prof["simulation_summary"]
            if mid in GAUNTLET_MACHINE_IDS:
                self.assertEqual(sim["gauntlet_scope"], "full_gauntlet_3_phantom_sizes")
                self.assertEqual(sim["gauntlet_passed_runs"], 3)
                self.assertEqual(sim["gauntlet_total_runs"], 3)
                self.assertEqual(sim["gauntlet_passed_scenarios"], 18)
                self.assertEqual(sim["gauntlet_total_scenarios"], 18)
                self.assertIsNotNone(sim["peak_simulated_phantom_contact_force_n"])
            else:
                self.assertIn(mid, COMPILE_AND_SETTLE_ONLY_MACHINE_IDS)
                self.assertEqual(sim["gauntlet_scope"], "compile_and_settle_only")
                self.assertIsNone(sim["gauntlet_passed_runs"])
                self.assertIsNone(sim["peak_simulated_phantom_contact_force_n"])
                self.assertIsNone(sim["power_loss_retraction_sim_verified"])

            prot = evid["protective_functions_and_stopping"]
            self.assertTrue(prot["separate_from_task_benchmarks"])
            self.assertFalse(prot["ordinary_task_benchmarks_accepted_as_proof"])
            self.assertEqual(set(prot["functions"].keys()), set(REQUIRED_PROTECTIVE_FUNCTIONS))
            for fname, fentry in prot["functions"].items():
                self.assertEqual(
                    fentry["hardware_status"],
                    "unmeasured",
                    f"{mid}.{fname} must stay unmeasured on hardware",
                )
                self.assertEqual(fentry["hardware_evidence_source_type"], "none")
                self.assertEqual(fentry["hardware_bench_measurements"], [])

    def test_profile_validator_rejects_boundary_tampering_and_invented_gauntlet_numbers(self):
        # 1. Status boundary flag tampering on a gauntlet machine
        prof_m11 = load_machine_profile(ROOT, "m11")
        for flag, expected_val in REQUIRED_STATUS_BOUNDARY.items():
            bad = copy.deepcopy(prof_m11)
            bad["status_boundary"][flag] = not expected_val
            with self.assertRaises(SchemaValidationError):
                validate_machine_profile(bad)

        # 2. Inventing dynamic gauntlet numbers on a synthetic compile_and_settle_only machine
        prof_m02 = load_machine_profile(ROOT, "m02")
        synth_compile_only = copy.deepcopy(prof_m02)
        synth_sim = synth_compile_only["simulation_summary"]
        synth_sim["gauntlet_scope"] = "compile_and_settle_only"
        synth_sim["gauntlet_phantom_sizes_tested"] = []
        for field_name in (
            "gauntlet_passed_runs",
            "gauntlet_total_runs",
            "gauntlet_passed_scenarios",
            "gauntlet_total_scenarios",
            "peak_simulated_phantom_contact_force_n",
            "peak_simulated_phantom_shear_force_n",
            "peak_simulated_bolster_force_n",
            "peak_simulated_pinch_opposing_force_n",
            "peak_simulated_intrusion_obstacle_force_n",
            "peak_simulated_post_trip_obstacle_force_n",
            "min_simulated_head_clearance_mm",
            "min_simulated_torso_clearance_mm",
            "power_loss_retraction_sim_verified",
            "intrusion_fault_sim_verified",
        ):
            synth_sim[field_name] = None
        validate_machine_profile(synth_compile_only)

        bad_force = copy.deepcopy(synth_compile_only)
        bad_force["simulation_summary"]["peak_simulated_phantom_contact_force_n"] = 4.2
        with self.assertRaises(SchemaValidationError):
            validate_machine_profile(bad_force)

        bad_runs = copy.deepcopy(synth_compile_only)
        bad_runs["simulation_summary"]["gauntlet_passed_runs"] = 3
        with self.assertRaises(SchemaValidationError):
            validate_machine_profile(bad_runs)

        # 3. Host path leak inside profile
        bad_path = copy.deepcopy(prof_m11)
        bad_path["summary"] = "Compiled from /workspace/diaper-changing-machines/builds/m11"
        with self.assertRaises(SchemaValidationError):
            validate_machine_profile(bad_path)

    def test_evidence_validator_enforces_protective_separation_and_rejects_sim_as_hardware(self):
        evid = load_subsystem_evidence(ROOT, "m11")

        # 1. Accepting ordinary task benchmarks as proof must fail
        bad_proof = copy.deepcopy(evid)
        bad_proof["protective_functions_and_stopping"]["ordinary_task_benchmarks_accepted_as_proof"] = True
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_proof)

        # 2. Citing MuJoCo simulation as hardware evidence source must fail
        bad_src = copy.deepcopy(evid)
        bad_src["protective_functions_and_stopping"]["functions"]["pinch_force_limit"][
            "hardware_evidence_source_type"
        ] = "mujoco"
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_src)

        # 3. Fake bench_measured without actual bench measurements must fail
        bad_hw = copy.deepcopy(evid)
        bad_hw["protective_functions_and_stopping"]["functions"]["e_stop_latency"][
            "hardware_status"
        ] = "bench_measured"
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_hw)

        # 4. Fake reviewer sign-off while unmeasured must fail
        bad_rev = copy.deepcopy(evid)
        bad_rev["protective_functions_and_stopping"]["functions"]["power_loss_retraction"]["reviewer"][
            "status"
        ] = "approved_bench_evidence"
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_rev)

        # 5. Missing any required protective function must fail
        bad_missing = copy.deepcopy(evid)
        del bad_missing["protective_functions_and_stopping"]["functions"]["uv_shutter_interlock"]
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_missing)

        # 6. Reviewer gate timestamp while pending_owner_review or approved while agent_run_analyses_only must fail
        bad_gate_ts = copy.deepcopy(evid)
        bad_gate_ts["reviewer_gate"]["reviewed_at"] = "2026-12-14T00:00:00Z"
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_gate_ts)

        bad_gate_agent = copy.deepcopy(evid)
        bad_gate_agent["reviewer_gate"]["owner_review_status"] = "approved_bench_evidence"
        with self.assertRaises(SchemaValidationError):
            validate_subsystem_evidence(bad_gate_agent)

        # 7. Cross-file ledger validation rejects pinch_force_limit simulated_pass on a synthetic compile_and_settle_only profile
        from unittest import mock

        synth_m02_prof = load_machine_profile(ROOT, "m02")
        synth_m02_prof["simulation_summary"]["gauntlet_scope"] = "compile_and_settle_only"
        synth_m02_prof["simulation_summary"]["gauntlet_phantom_sizes_tested"] = []
        for field_name in (
            "gauntlet_passed_runs",
            "gauntlet_total_runs",
            "gauntlet_passed_scenarios",
            "gauntlet_total_scenarios",
            "peak_simulated_phantom_contact_force_n",
            "peak_simulated_phantom_shear_force_n",
            "peak_simulated_bolster_force_n",
            "peak_simulated_pinch_opposing_force_n",
            "peak_simulated_intrusion_obstacle_force_n",
            "peak_simulated_post_trip_obstacle_force_n",
            "min_simulated_head_clearance_mm",
            "min_simulated_torso_clearance_mm",
            "power_loss_retraction_sim_verified",
            "intrusion_fault_sim_verified",
        ):
            synth_m02_prof["simulation_summary"][field_name] = None

        bad_m02_evid = load_subsystem_evidence(ROOT, "m02")
        bad_m02_evid["protective_functions_and_stopping"]["functions"]["pinch_force_limit"]["simulation_check"][
            "status"
        ] = "simulated_pass"
        orig_load_prof = load_machine_profile
        orig_load_evid = load_subsystem_evidence

        def _patched_load_prof(root_path: Path, mid: str):
            return synth_m02_prof if mid == "m02" else orig_load_prof(root_path, mid)

        def _patched_load_evid(root_path: Path, mid: str):
            return bad_m02_evid if mid == "m02" else orig_load_evid(root_path, mid)

        with (
            mock.patch("diaper_machines.ledger.load_machine_profile", side_effect=_patched_load_prof),
            mock.patch("diaper_machines.ledger.load_subsystem_evidence", side_effect=_patched_load_evid),
        ):
            with self.assertRaises(SchemaValidationError):
                validate_all_machine_ledgers(ROOT)

    def test_benchmark_summary_and_markdown_exist_match_ledgers_and_include_humanoid_refs(self):
        json_path = ROOT / "machines" / "benchmark-summary.json"
        md_path = ROOT / "docs" / "NON_HUMANOID_BENCHMARK.md"
        self.assertTrue(json_path.is_file(), "Missing machines/benchmark-summary.json")
        self.assertTrue(md_path.is_file(), "Missing docs/NON_HUMANOID_BENCHMARK.md")

        existing = loads_strict_json(json_path.read_text(encoding="utf-8"), source="benchmark-summary.json")
        validate_benchmark_summary(existing, root=ROOT)

        self.assertEqual(existing["schema"], BENCHMARK_SCHEMA)
        self.assertEqual(existing["catalog_counts"]["total_machines"], 14)
        self.assertEqual(existing["catalog_counts"]["full_gauntlet_machines"], 14)
        self.assertEqual(existing["catalog_counts"]["compile_and_settle_only_machines"], 0)
        self.assertEqual(existing["catalog_counts"]["gauntlet_runs_passed"], 42)
        self.assertEqual(existing["catalog_counts"]["gauntlet_runs_total"], 42)
        self.assertEqual(existing["catalog_counts"]["descriptive_humanoid_references"], 2)

        refs = {r["reference_id"]: r for r in existing["humanoid_reference_rows"]}
        self.assertEqual(set(refs.keys()), {"bare_humanoid", "humanoid_plus_m14_fixture"})
        for ref in refs.values():
            self.assertTrue(ref["reference_only"])
            self.assertFalse(ref["measured_in_this_repo"])
            self.assertFalse(ref["cross_repo_sha_coupled"])
            self.assertIsNone(ref["peak_simulated_phantom_contact_force_n"])

        expected_md = render_benchmark_markdown(build_benchmark_summary(ROOT))
        actual_md = md_path.read_text(encoding="utf-8")
        self.assertEqual(actual_md, expected_md)
        self.assertIn("Bare Humanoid", actual_md)
        self.assertIn("Humanoid + M14 Fixture", actual_md)
        self.assertIn("PYTHONPATH=src python3 -m diaper_machines.benchmark.compare --check", actual_md)

        # Gallery manifest stays aligned with all 14 profiles, Home-Fit, all 7 Tier A bench packs & REF-H1/H2
        gm_path = ROOT / "web" / "gallery-manifest.json"
        if gm_path.is_file():
            gm_text = gm_path.read_text(encoding="utf-8")
            gm = loads_strict_json(gm_text, source="web/gallery-manifest.json")
            validate_no_host_paths(gm, source="web/gallery-manifest.json")
            self.assertEqual(gm["machine_count"], 14)
            self.assertEqual(gm.get("bench_pack_machine_ids"), ["m01", "m02", "m03", "m05", "m06", "m08", "m11", "m12", "m13", "m14"])
            gm_by_id = {m["machine_id"]: m for m in gm["machines"]}
            for row in existing["machines"]:
                mid = row["machine_id"]
                self.assertEqual(
                    gm_by_id[mid]["mass_summary"]["part_count"],
                    row["standard_tabbed"]["bom_part_count"],
                    f"web/gallery-manifest.json part count out of sync for {mid}",
                )
                self.assertIn("home_fit", gm_by_id[mid])
                if mid in ("m01", "m02", "m03", "m05", "m06", "m08", "m11", "m12", "m13", "m14"):
                    bp = gm_by_id[mid].get("bench_pack")
                    self.assertIsInstance(bp, dict, f"Missing bench_pack in gallery manifest for {mid}")
                    self.assertEqual(
                        gm_by_id[mid].get("assets", {}).get("exploded_glb"),
                        f"assets/{mid}/exploded.glb",
                        f"Missing exploded_glb in gallery manifest for {mid}",
                    )
                    for btp in bp["bench_test_protocol"]:
                        self.assertEqual(btp["hardware_status"], "unmeasured")
                        self.assertEqual(btp["bench_measurements"], [])
            hr = gm.get("humanoid_references", {})
            self.assertTrue(hr.get("reference_only"))
            self.assertFalse(hr.get("measured_in_this_repo"))
            self.assertFalse(hr.get("cross_repo_sha_coupled"))
            self.assertEqual({r["code"] for r in hr.get("rows", [])}, {"REF-H1", "REF-H2"})
            self.assertEqual(len(hr.get("comparison_matrix", [])), 8)
            sw_rig = gm.get("safety_wiring_and_test_rig", {})
            self.assertEqual(
                set(sw_rig.get("schematic_machine_ids", [])),
                {"m01", "m02", "m03", "m05", "m06", "m08", "m11", "m12", "m13", "m14"},
            )
            self.assertTrue(sw_rig.get("simulation_rehearsal_only"))
            self.assertEqual(sw_rig.get("hardware_status"), "unmeasured")
            self.assertEqual(sw_rig.get("test_rig", {}).get("assets", {}).get("assembled_glb"), "assets/test_rig/rig_assembled.glb")
            self.assertEqual(sw_rig.get("test_rig", {}).get("assets", {}).get("exploded_glb"), "assets/test_rig/rig_exploded.glb")
            self.assertEqual(sw_rig.get("mujoco_virtual_rehearsals", {}).get("passed_checks"), 30)

    def test_forbidden_path_regex_unit_cases_and_full_repo_scan(self):
        # Negative cases that MUST be caught
        bad_samples = (
            "/workspace/diaper-changing-machines/machines/m11/profile.json",
            "/home/vscode/.gemini/antigravity/plan.md",
            "/Users/alice/projects/diaper/model.xml",
            r"C:\Users\Owner\Documents\test.json",
            r"C:\\Users\\Owner\\Documents\\test.json",
            "C:/Users/Owner/Projects/diaper/model.xml",
            "file:///workspace/diaper-changing-machines/README.md",
            r"\\fileserver\share\model.step",
            "/tmp/scratch_export/mesh.obj",
            "/private/tmp/scratch/mesh.obj",
        )
        for sample in bad_samples:
            self.assertIsNotNone(FORBIDDEN_PATH_RE.search(sample), f"Failed to detect leak: {sample!r}")
            with self.assertRaises(SchemaValidationError):
                validate_no_host_paths({"note": sample}, source="unit_case")

        # Legitimate repo strings that MUST NOT false-positive (including JSON-escaped newlines)
        good_samples = (
            "machines/m11/profile.json",
            "docs/NON_HUMANOID_BENCHMARK.md",
            "https://github.com/CadQuery/cadquery",
            "42/42 phantom runs (252/252 scenarios)",
            "Wash/Wipe/Dry cassette",
            "0.45 N/m, 9.81 m/s^2",
            json.dumps({"note": "check failed:\nsee details\nOption A:\nfirst item"}),
        )
        for sample in good_samples:
            self.assertEqual(find_host_path_leaks(sample), [], f"False positive on {sample!r}")

        # Scan all committed/repo JSON and Markdown artifacts (excluding ignored/legacy tool docs)
        skip_dirs = {".git", ".venv", "builds", ".pytest_cache", "__pycache__", "cad-studies"}
        skip_files = {"AGENT_TOOLS.md"}  # Pre-existing cross-harness doc illustrating Windows key path
        leaks_found: list[str] = []
        for dirpath, dirnames, filenames in os.walk(ROOT):
            rel_dir = Path(dirpath).relative_to(ROOT)
            dirnames[:] = [
                d
                for d in dirnames
                if d not in skip_dirs and not (rel_dir == Path("web") and d == "assets")
            ]
            for fname in filenames:
                if fname in skip_files:
                    continue
                if fname.endswith((".json", ".md")):
                    fpath = Path(dirpath) / fname
                    rel_posix = fpath.relative_to(ROOT).as_posix()
                    text = fpath.read_text(encoding="utf-8")
                    leaks_found.extend(find_host_path_leaks(text, prefix=rel_posix))
        self.assertEqual(leaks_found, [], f"Host path leaks found in repo JSON/MD: {leaks_found}")

    def test_strict_json_rejects_duplicate_keys_and_nan(self):
        with self.assertRaises(SchemaValidationError):
            loads_strict_json('{"a": 1, "a": 2}')
        with self.assertRaises(SchemaValidationError):
            loads_strict_json('{"x": NaN}')
        with self.assertRaises(SchemaValidationError):
            loads_strict_json('{"x": Infinity}')

    def test_all_14_sub_boms_reconcile_with_profiles_and_enforce_honesty(self):
        sub_boms = validate_all_sub_boms(ROOT)
        self.assertEqual(set(sub_boms.keys()), set(EXPECTED_MACHINE_IDS))
        for mid, sb in sub_boms.items():
            self.assertEqual(sb["schema"], SUB_BOM_SCHEMA)
            self.assertEqual(sb["status_boundary"], REQUIRED_STATUS_BOUNDARY)
            self.assertGreater(sb["cad_bom_totals"]["cots_modeled_part_count"], 0, f"{mid} has no modeled COTS parts")
            readme_txt = (ROOT / "machines" / mid / "README.md").read_text(encoding="utf-8")
            self.assertIn("<!-- BEGIN SUB-BOM DOSSIER -->", readme_txt)

        # Negative test: claiming an unmodeled fastener is cad_modeled=True must fail
        bad_sb = copy.deepcopy(sub_boms["m11"])
        bad_sb["cots_fastener_schedule"][0]["cad_modeled"] = True
        with self.assertRaises(SchemaValidationError):
            validate_machine_sub_bom(bad_sb)

        # Negative test: tampering part count out of parity with profile.json must fail
        bad_cnt = copy.deepcopy(sub_boms["m11"])
        bad_cnt["cad_bom_totals"]["part_count"] += 1
        with self.assertRaises(SchemaValidationError):
            validate_machine_sub_bom(bad_cnt, profile=load_machine_profile(ROOT, "m11"))

    def test_stdlib_cli_check_commands_succeed_with_stock_python3(self):
        env = dict(os.environ)
        env["PYTHONPATH"] = str(SRC)
        for mod in (
            "diaper_machines.ledger",
            "diaper_machines.sub_bom",
            "diaper_machines.home_fit",
            "diaper_machines.bench_pack",
            "diaper_machines.safety_wiring",
            "diaper_machines.closed_loop_ledger",
            "diaper_machines.benchmark.compare",
        ):
            proc = subprocess.run(
                [sys.executable, "-m", mod, "--check"],
                cwd=ROOT,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(
                proc.returncode,
                0,
                f"python3 -m {mod} --check failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}",
            )
            if mod != "diaper_machines.closed_loop_ledger":
                parsed = json.loads(proc.stdout)
                self.assertEqual(parsed["status"], "verified")

        # Single-machine bench_pack CLI checks for M01 and M03
        for mid in ("m01", "m03"):
            proc_one = subprocess.run(
                [sys.executable, "-m", "diaper_machines.bench_pack", "--machine", mid, "--check"],
                cwd=ROOT,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc_one.returncode, 0, proc_one.stderr)
            parsed_one = json.loads(proc_one.stdout)
            self.assertEqual(parsed_one["status"], "verified")
            self.assertEqual(parsed_one["machine_id"], mid)

        # Mutually exclusive flags must fail cleanly with exit code 2
        proc_bad = subprocess.run(
            [sys.executable, "-m", "diaper_machines.benchmark.compare", "--write", "--check"],
            cwd=ROOT,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_bad.returncode, 2)

        proc_bp_bad = subprocess.run(
            [sys.executable, "-m", "diaper_machines.bench_pack", "--machine", "m01", "--generate", "--check"],
            cwd=ROOT,
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc_bp_bad.returncode, 2)


if __name__ == "__main__":
    unittest.main()
