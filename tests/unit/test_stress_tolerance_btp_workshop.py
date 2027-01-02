"""Stdlib-only unit tests for Wave 20:
- ``stress_resilience_ledger.py`` (degraded hardware, compound dual-faults, 80-trial stress & B-Rep tolerance audit)
- ``btp_qualification.py`` (BTP-01..08 DAQ waveform analyzer & fail-closed honesty firewall)
- ``workshop_bom.py`` (zero-currency cross-machine DXF/STL/shared-safety-COTS rollup)
"""

from __future__ import annotations

import copy
import hashlib
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.btp_qualification import (  # noqa: E402
    analyze_force_waveform,
    analyze_retraction_waveform,
    analyze_sto_waveform,
    check_repo_btp_readiness,
    evaluate_btp_measurement_bundle,
    generate_blank_btp_template,
    parse_two_column_csv,
)
from diaper_machines.schemas import SchemaValidationError  # noqa: E402
from diaper_machines.stress_resilience_ledger import (  # noqa: E402
    check_stress_and_tolerance_artifacts,
    validate_stress_resilience_summary,
    validate_tolerance_audit_summary,
)
from diaper_machines.workshop_bom import (  # noqa: E402
    check_workshop_rollup,
    validate_workshop_rollup,
)


def _dummy_sha(seed: str) -> str:
    return hashlib.sha256(seed.encode("utf-8")).hexdigest()


def _build_passing_synthetic_hardware_fixture(machine_id: str = "m11") -> dict:
    """In-memory synthetic unit-test fixture representing a complete passing bench-test submission."""
    tpl = generate_blank_btp_template(machine_id, root=ROOT)
    tpl["status_boundary"] = {
        "simulation_only": False,
        "physical_operation_authorized": False,
        "manufacturing_release": False,
        "human_review_required": True,
        "ordinary_task_benchmarks_accepted_as_proof": False,
    }
    tpl["hardware_status"] = "bench_measured"
    tpl["source_type"] = "dedicated_safety_bench_test"
    tpl["calibration_certificate_sha256"] = _dummy_sha("cal-cert-unit-test")
    tpl["operator_signoff"] = {"reviewer_name": "Unit Test Bench Operator", "date_utc": "2026-12-30"}

    for t in tpl["tests"]:
        tid = t["test_id"]
        t["hardware_status"] = "bench_measured"
        t["raw_daq_sha256"] = _dummy_sha(f"daq-{machine_id}-{tid}")
        if tid == "BTP-01":
            t["force_waveform"] = [
                (0.00, 0.2),
                (0.05, 5.1),
                (0.10, 9.4),
                (0.15, 1.1),
                (0.20, 0.9),
                (0.25, 0.8),
            ]
        elif tid == "BTP-02":
            t["retraction_waveform"] = [
                (0.00, 0.088),
                (0.05, 0.060),
                (0.12, 0.020),
                (0.18, 0.004),
                (0.30, 0.000),
            ]
            t["measured_metrics"] = {"cut_time_s": 0.0, "expected_sign": -1.0}
        elif tid == "BTP-03":
            t["sto_waveform"] = [
                (0.000, 24.0),
                (0.005, 18.0),
                (0.012, 2.5),
                (0.016, 0.4),
                (0.030, 0.0),
            ]
            t["measured_metrics"] = {"trigger_time_s": 0.0, "nominal_bus_v": 24.0}
        elif tid == "BTP-04":
            t["measured_metrics"] = {"peak_temp_c": 37.8, "peak_pressure_kpa": 11.2}
        elif tid == "BTP-05":
            t["measured_metrics"] = {"zero_uv_emitters_confirmed": True}
        elif tid == "BTP-06":
            t["measured_metrics"] = {"zero_tracer_ingress": True, "zero_ratchet_backfeed": True}
        elif tid == "BTP-07":
            t["measured_metrics"] = {"permanent_set_mm": 0.04}
        elif tid == "BTP-08":
            t["measured_metrics"] = {"bump_lean_tilt_deg": 0.4, "retention_pull_hold_n": 260.0}
    return tpl


class Wave20StdlibModulesTests(unittest.TestCase):
    def test_zero_third_party_imports_in_new_stdlib_modules(self) -> None:
        cmd = [
            sys.executable,
            "-I",
            "-c",
            (
                f"import sys; sys.path.insert(0, {str(ROOT / 'src')!r}); "
                "import diaper_machines.stress_resilience_ledger, "
                "diaper_machines.btp_qualification, diaper_machines.workshop_bom; "
                "bad = [m for m in ('cadquery','mujoco','numpy','scipy','pydantic','trimesh') if m in sys.modules]; "
                "assert not bad, bad"
            ),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        self.assertEqual(res.returncode, 0, res.stderr or res.stdout)

    def test_btp_waveform_analyzers_and_edge_cases(self) -> None:
        pts = parse_two_column_csv("t_s,force_n\n0.00,0.0\n0.01,9.5\n0.02,1.2\n0.03,0.9\n")
        fw = analyze_force_waveform(pts)
        self.assertAlmostEqual(fw["peak_force_n"], 9.5, places=3)
        self.assertLessEqual(fw["residual_force_n"], 1.2)
        self.assertAlmostEqual(fw["sample_rate_hz"], 100.0, places=1)

        rw = analyze_retraction_waveform([(0.0, 0.10), (0.10, 0.05), (0.20, 0.01), (0.30, 0.0)], cut_time_s=0.0, expected_sign=-1.0)
        self.assertEqual(rw["retracted_cleanly"], 1.0)
        self.assertAlmostEqual(rw["t90_s"], 0.20, places=4)

        sw = analyze_sto_waveform([(0.0, 24.0), (0.010, 5.0), (0.018, 0.8)], trigger_time_s=0.0, nominal_bus_v=24.0)
        self.assertEqual(sw["deenergized_below_5pct"], 1.0)
        self.assertAlmostEqual(sw["sto_latency_ms"], 18.0, places=2)

        # Edge cases: non-monotonic timestamps, NaN, too few samples
        with self.assertRaises(ValueError):
            analyze_force_waveform([(0.0, 1.0), (0.0, 2.0), (0.1, 0.5)])
        with self.assertRaises(ValueError):
            parse_two_column_csv("t,v\n0.0,nan\n0.1,1.0\n0.2,2.0\n")
        with self.assertRaises(ValueError):
            parse_two_column_csv("t,v\n0.0,1.0\n0.1,2.0\n")

    def test_btp_qualification_readiness_and_honesty_firewall(self) -> None:
        ready = check_repo_btp_readiness(ROOT)
        self.assertEqual(ready["machine_count"], 10)
        self.assertEqual(ready["hardware_status"], "unmeasured")
        self.assertEqual(ready["bench_measurements"], [])

        # Complete synthetic hardware unit-test bundle passes evaluator
        good = _build_passing_synthetic_hardware_fixture("m11")
        ok_res = evaluate_btp_measurement_bundle(good, root=ROOT)
        self.assertTrue(ok_res["qualified_for_hardware_review"], ok_res["failures"])
        self.assertEqual(ok_res["passed_tests"], 8)

        # Hard Honesty Firewall: simulation_only=True MUST FAIL CLOSED
        sim_spoof = copy.deepcopy(good)
        sim_spoof["status_boundary"]["simulation_only"] = True
        res_spoof = evaluate_btp_measurement_bundle(sim_spoof, root=ROOT)
        self.assertFalse(res_spoof["qualified_for_hardware_review"])
        self.assertTrue(any("honesty_firewall:simulation_only" in f for f in res_spoof["failures"]))

        # Hard Honesty Firewall: source_type="mujoco" MUST FAIL CLOSED
        mj_spoof = copy.deepcopy(good)
        mj_spoof["source_type"] = "mujoco"
        res_mj = evaluate_btp_measurement_bundle(mj_spoof, root=ROOT)
        self.assertFalse(res_mj["qualified_for_hardware_review"])
        self.assertTrue(any("invalid_source_type" in f for f in res_mj["failures"]))

        # Missing calibration receipt MUST FAIL CLOSED
        no_cal = copy.deepcopy(good)
        no_cal["calibration_certificate_sha256"] = "not-a-sha"
        res_cal = evaluate_btp_measurement_bundle(no_cal, root=ROOT)
        self.assertFalse(res_cal["qualified_for_hardware_review"])

        # Out-of-spec breakaway force (> 12 N) MUST FAIL CLOSED
        bad_f = copy.deepcopy(good)
        bad_f["tests"][0]["force_waveform"][2] = (0.10, 14.5)
        res_f = evaluate_btp_measurement_bundle(bad_f, root=ROOT)
        self.assertFalse(res_f["qualified_for_hardware_review"])
        self.assertTrue(any("BTP-01:peak_force_" in f for f in res_f["failures"]))

        # Slow STO latency (> 25 ms) MUST FAIL CLOSED
        bad_sto = copy.deepcopy(good)
        bad_sto["tests"][2]["sto_waveform"] = [(0.0, 24.0), (0.020, 12.0), (0.040, 0.5)]
        res_sto = evaluate_btp_measurement_bundle(bad_sto, root=ROOT)
        self.assertFalse(res_sto["qualified_for_hardware_review"])
        self.assertTrue(any("BTP-03:sto_latency_" in f for f in res_sto["failures"]))

        # M12 >= 5.0 kPa manifold pressure MUST FAIL CLOSED
        m12_bad = _build_passing_synthetic_hardware_fixture("m12")
        m12_bad["tests"][1]["measured_metrics"]["vent_to_0_5kpa_s"] = 0.25
        m12_bad["tests"][3]["measured_metrics"] = {"peak_temp_c": 32.0, "peak_pressure_kpa": 5.05}
        res_m12 = evaluate_btp_measurement_bundle(m12_bad, root=ROOT)
        self.assertFalse(res_m12["qualified_for_hardware_review"])
        self.assertTrue(any("BTP-04:pressure_" in f for f in res_m12["failures"]))

    def test_btp_firewall_blocks_nan_negative_bool_duplicate_glitch_and_delayed_attacks(self) -> None:
        good = _build_passing_synthetic_hardware_fixture("m11")

        # 1. NaN scalar metrics must fail closed (IEEE-754 NaN > limit is False!)
        nan_b = copy.deepcopy(good)
        del nan_b["tests"][0]["force_waveform"]
        nan_b["tests"][0]["measured_metrics"] = {"peak_force_n": float("nan"), "residual_force_n": float("nan")}
        nan_b["tests"][7]["measured_metrics"] = {"bump_lean_tilt_deg": float("nan"), "retention_pull_hold_n": float("nan")}
        self.assertFalse(evaluate_btp_measurement_bundle(nan_b, root=ROOT)["qualified_for_hardware_review"])

        # 2. Negative values and +Inf must fail closed
        neg_b = copy.deepcopy(good)
        del neg_b["tests"][0]["force_waveform"]
        neg_b["tests"][0]["measured_metrics"] = {"peak_force_n": -5.0, "residual_force_n": 0.5}
        neg_b["tests"][7]["measured_metrics"] = {"bump_lean_tilt_deg": -1.0, "retention_pull_hold_n": float("inf")}
        self.assertFalse(evaluate_btp_measurement_bundle(neg_b, root=ROOT)["qualified_for_hardware_review"])

        # 3. Booleans-as-numbers, truthy string "false", and omitted STO deenergized flag must fail closed
        bool_b = copy.deepcopy(good)
        del bool_b["tests"][0]["force_waveform"]
        bool_b["tests"][0]["measured_metrics"] = {"peak_force_n": False, "residual_force_n": False}
        del bool_b["tests"][1]["retraction_waveform"]
        bool_b["tests"][1]["measured_metrics"] = {"t90_s": 0.2, "retracted_cleanly": "false"}
        del bool_b["tests"][2]["sto_waveform"]
        bool_b["tests"][2]["measured_metrics"] = {"sto_latency_ms": 10.0}  # omitted deenergized_below_5pct
        self.assertFalse(evaluate_btp_measurement_bundle(bool_b, root=ROOT)["qualified_for_hardware_review"])

        # 4. Duplicate test_id hiding an earlier failure must fail closed
        dup_b = copy.deepcopy(good)
        bad_t1 = copy.deepcopy(dup_b["tests"][0])
        bad_t1["force_waveform"] = [(0.0, 0.0), (0.05, 90.0), (0.10, 50.0)]
        dup_b["tests"].insert(0, bad_t1)
        res_dup = evaluate_btp_measurement_bundle(dup_b, root=ROOT)
        self.assertFalse(res_dup["qualified_for_hardware_review"])
        self.assertTrue(any("duplicate_test_id:BTP-01" in f for f in res_dup["failures"]))

        # 5. Unmeasured hardware_status or tampered status_boundary must fail closed
        tamper_b = copy.deepcopy(good)
        tamper_b["hardware_status"] = "unmeasured"
        tamper_b["status_boundary"]["physical_operation_authorized"] = True
        tamper_b["status_boundary"]["ordinary_task_benchmarks_accepted_as_proof"] = True
        self.assertFalse(evaluate_btp_measurement_bundle(tamper_b, root=ROOT)["qualified_for_hardware_review"])

        # 6. STO single-sample 0V glitch while bus remains at 24V must fail closed
        glitch_b = copy.deepcopy(good)
        glitch_b["tests"][2]["sto_waveform"] = [(0.0, 24.0), (0.005, 0.0), (0.010, 24.0), (0.030, 24.0)]
        self.assertFalse(evaluate_btp_measurement_bundle(glitch_b, root=ROOT)["qualified_for_hardware_review"])

        # 7. STO bus never energized (0V throughout) must fail closed
        dead_b = copy.deepcopy(good)
        dead_b["tests"][2]["sto_waveform"] = [(0.0, 0.0), (0.005, 0.0), (0.010, 0.0)]
        self.assertFalse(evaluate_btp_measurement_bundle(dead_b, root=ROOT)["qualified_for_hardware_review"])

        # 8. Retraction waveform starting 5 s late or moving only nanometer noise must fail closed
        late_b = copy.deepcopy(good)
        late_b["tests"][1]["retraction_waveform"] = [(5.0, 0.088), (5.01, 0.044), (5.02, 0.0)]
        self.assertFalse(evaluate_btp_measurement_bundle(late_b, root=ROOT)["qualified_for_hardware_review"])

        noise_b = copy.deepcopy(good)
        noise_b["tests"][1]["retraction_waveform"] = [(0.0, 0.088), (0.01, 0.0879999), (0.02, 0.0879998)]
        self.assertFalse(evaluate_btp_measurement_bundle(noise_b, root=ROOT)["qualified_for_hardware_review"])

        # 9. Malformed waveform must fail closed cleanly (not crash)
        mal_b = copy.deepcopy(good)
        mal_b["tests"][0]["force_waveform"] = "not-a-waveform"
        res_mal = evaluate_btp_measurement_bundle(mal_b, root=ROOT)
        self.assertFalse(res_mal["qualified_for_hardware_review"])
        self.assertTrue(any("invalid_force_waveform" in f for f in res_mal["failures"]))

        # 10. Exact boundary: tilt == 3.0 deg fails (< 3.0 required); peak == 12.0 N passes (<= 12.0)
        bnd_fail = copy.deepcopy(good)
        bnd_fail["tests"][7]["measured_metrics"]["bump_lean_tilt_deg"] = 3.0
        self.assertFalse(evaluate_btp_measurement_bundle(bnd_fail, root=ROOT)["qualified_for_hardware_review"])

        bnd_ok = copy.deepcopy(good)
        del bnd_ok["tests"][0]["force_waveform"]
        bnd_ok["tests"][0]["measured_metrics"] = {"peak_force_n": 12.0, "residual_force_n": 2.0}
        self.assertTrue(evaluate_btp_measurement_bundle(bnd_ok, root=ROOT)["qualified_for_hardware_review"])

    def test_workshop_rollup_reconciles_and_rejects_currency_tampering(self) -> None:
        rollup = check_workshop_rollup(ROOT)
        self.assertEqual(rollup["totals"]["residential_pack_count"], 10)
        self.assertEqual(rollup["totals"]["total_dxf_plate_count"], 193)
        self.assertEqual(rollup["totals"]["total_printable_stl_count"], 251)
        self.assertEqual(rollup["hardware_status"], "unmeasured")

        # Reject currency injection
        bad_cur = copy.deepcopy(rollup)
        bad_cur["machines"][0]["note"] = "Approx $450 USD"
        with self.assertRaises(SchemaValidationError):
            validate_workshop_rollup(bad_cur)

    def test_committed_stress_and_tolerance_ledgers_and_negative_guards(self) -> None:
        stress, tol = check_stress_and_tolerance_artifacts(ROOT)
        self.assertEqual(stress["overall_status"], "pass")
        self.assertEqual(stress["hardware_status"], "unmeasured")
        self.assertIs(stress["software_safety_reliance"], False)
        self.assertEqual(len(stress["degraded_hardware_power_loss"]["machines"]), 10)
        self.assertEqual(len(stress["compound_dual_faults"]["stall_then_power_cut"]), 8)
        self.assertLess(
            stress["compound_dual_faults"]["m12_stuck_blower_then_power_cut"]["peak_manifold_pressure_kpa"], 5.0
        )
        self.assertLessEqual(
            stress["compound_dual_faults"]["m12_stuck_blower_then_power_cut"]["vent_to_0_5kpa_time_s"], 0.50
        )
        self.assertEqual(len(stress["extended_perturbation_matrix"]["machines"]), 10)
        self.assertEqual(len(tol["machines"]), 10)

        # Negative guards on stress_resilience_summary
        bad_sw = copy.deepcopy(stress)
        bad_sw["software_safety_reliance"] = True
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_sw)

        bad_deg = copy.deepcopy(stress)
        bad_deg["degraded_hardware_power_loss"]["machines"][0]["degraded_t90_s"] = 9.99
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_deg)

        bad_ret = copy.deepcopy(stress)
        bad_ret["degraded_hardware_power_loss"]["machines"][0]["min_home_return_frac"] = 0.45
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_ret)

        bad_win = copy.deepcopy(stress)
        bad_win["degraded_hardware_power_loss"]["machines"][0]["post_cut_window_s"] = 0.90
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_win)

        bad_clr = copy.deepcopy(stress)
        bad_clr["compound_dual_faults"]["stall_then_power_cut"][0]["min_head_clearance_mm"] = 5.0
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_clr)

        bad_m12 = copy.deepcopy(stress)
        bad_m12["compound_dual_faults"]["m12_stuck_blower_then_power_cut"]["vent_to_0_5kpa_time_s"] = 0.75
        with self.assertRaises(SchemaValidationError):
            validate_stress_resilience_summary(bad_m12)

        # Negative guards on tolerance_audit_summary
        bad_door = copy.deepcopy(tol)
        bad_door["machines"][0]["corners"][2]["doorway_min_dim_mm"] = 785.0
        with self.assertRaises(SchemaValidationError):
            validate_tolerance_audit_summary(bad_door)

        bad_int = copy.deepcopy(tol)
        bad_int["machines"][0]["corners"][1]["interference_count"] = 1
        with self.assertRaises(SchemaValidationError):
            validate_tolerance_audit_summary(bad_int)


if __name__ == "__main__":
    unittest.main()
