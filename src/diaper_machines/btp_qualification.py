"""Zero-dependency ``BTP-01``–``BTP-08`` Hardware Qualification Gate Registry,
DAQ Waveform Analyzer, Blank Recording Template Generator, and Honesty Firewall.

Runs under stock ``python3`` with ZERO third-party dependencies:
    PYTHONPATH=src python3 -m diaper_machines.btp_qualification --check
    PYTHONPATH=src python3 -m diaper_machines.btp_qualification --template m11
    PYTHONPATH=src python3 -m diaper_machines.btp_qualification --evaluate path/to/bundle.json

Honesty & Safety Firewall:
- Every machine committed in this repository remains strictly ``hardware_status: "unmeasured"``
  with ``bench_measurements: []``.
- Simulation data (``simulation_only: true``, ``source_type`` in MuJoCo/CAD/benchmark)
  is HARD-REJECTED from ever promoting a hardware qualification record to ``bench_measured``.
- Physical qualification evaluation requires explicit instrument calibration receipts,
  SHA-256 raw-trace provenance, operator sign-off, and quantitative pass on all applicable
  ``BTP-01``–``BTP-08`` gates derived from ``machines/<id>/bench-prototype-pack.json``.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
from pathlib import Path
import re
from typing import Any

from diaper_machines.ledger import (
    FORBIDDEN_HARDWARE_SOURCE_TYPES,
    REQUIRED_PROTECTIVE_FUNCTIONS,
    load_subsystem_evidence,
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
)
from diaper_machines.schemas import (
    BENCH_PACK_MACHINES,
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
    validate_status_boundary,
)

BTP_TEMPLATE_SCHEMA = "diaper-changing-machines/btp-qualification-record/1"
SHA256_HEX_RE = re.compile(r"^[0-9a-f]{64}$")

# Quantitative BTP-01..BTP-08 acceptance limits reconciled 1:1 with docs/M*_BENCH_PROTOTYPE.md
BTP_ACCEPTANCE_GATES: dict[str, dict[str, Any]] = {
    "m11": {
        "zero_electronics": False,
        "btp01_max_peak_n": 12.0,
        "btp01_max_residual_n": 2.0,
        "btp02_max_retract_s": 0.50,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": 15.0,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.10,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m12": {
        "zero_electronics": False,
        "btp01_max_peak_n": 10.0,
        "btp01_max_residual_n": 1.5,
        "btp02_max_retract_s": 0.40,
        "btp02_max_vent_s": 0.50,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": 35.0,
        "btp04_max_pressure_kpa": 4.85,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.10,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m14": {
        "zero_electronics": True,
        "btp01_max_peak_n": 12.0,
        "btp01_max_residual_n": 8.5,
        "btp02_max_retract_s": 0.40,
        "btp03_max_sto_ms": None,
        "btp04_max_temp_c": None,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.15,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m05": {
        "zero_electronics": False,
        "btp01_max_peak_n": 12.0,
        "btp01_max_residual_n": 10.0,
        "btp02_max_retract_s": 0.60,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": None,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.15,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m02": {
        "zero_electronics": False,
        "btp01_max_peak_n": 15.0,
        "btp01_max_residual_n": 10.0,
        "btp02_max_retract_s": 0.60,
        "btp03_max_sto_ms": 50.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.15,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 100.0,
    },
    "m08": {
        "zero_electronics": True,
        "btp01_max_peak_n": 25.0,
        "btp01_max_residual_n": 25.0,
        "btp02_max_retract_s": 0.65,
        "btp03_max_sto_ms": None,
        "btp04_max_temp_c": None,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.15,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 150.0,
    },
    "m06": {
        "zero_electronics": False,
        "btp01_max_peak_n": 15.0,
        "btp01_max_residual_n": 10.0,
        "btp02_max_retract_s": 0.60,
        "btp03_max_sto_ms": 50.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.25,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 100.0,
    },
    "m13": {
        "zero_electronics": False,
        "btp01_max_peak_n": 15.0,
        "btp01_max_residual_n": 2.0,
        "btp02_max_retract_s": 0.75,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.10,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m01": {
        "zero_electronics": False,
        "btp01_max_peak_n": 15.0,
        "btp01_max_residual_n": 2.0,
        "btp02_max_retract_s": 0.60,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": 15.0,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.10,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
    "m03": {
        "zero_electronics": False,
        "btp01_max_peak_n": 15.0,
        "btp01_max_residual_n": 2.0,
        "btp02_max_retract_s": 0.65,
        "btp03_max_sto_ms": 25.0,
        "btp04_max_temp_c": 40.0,
        "btp04_max_pressure_kpa": None,
        "btp05_uv_present": False,
        "btp07_max_perm_set_mm": 0.10,
        "btp08_max_tilt_deg": 3.0,
        "btp08_min_pull_hold_n": 250.0,
    },
}


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def parse_two_column_csv(csv_text: str) -> list[tuple[float, float]]:
    """Parse ``t_s,value`` DAQ CSV trace (skipping header row if non-numeric)."""
    rows: list[tuple[float, float]] = []
    reader = csv.reader(io.StringIO(csv_text))
    for idx, row in enumerate(reader):
        if len(row) < 2:
            continue
        try:
            t_val = float(row[0].strip())
            y_val = float(row[1].strip())
        except ValueError:
            if idx == 0:
                continue
            raise ValueError(f"Non-numeric DAQ CSV row {idx + 1}: {row!r}") from None
        if not (math.isfinite(t_val) and math.isfinite(y_val)):
            raise ValueError(f"Non-finite DAQ sample at row {idx + 1}")
        rows.append((t_val, y_val))
    if len(rows) < 3:
        raise ValueError("DAQ trace must contain at least 3 finite samples")
    return rows


def analyze_force_waveform(samples: list[tuple[float, float]]) -> dict[str, float]:
    """Analyze a ``BTP-01`` S-beam load-cell force-time waveform ``[(t_s, force_n), ...]``."""
    if len(samples) < 3:
        raise ValueError("Force waveform requires >= 3 samples")
    ts = [float(t) for t, _ in samples]
    fs = [float(f) for _, f in samples]
    if any(not (math.isfinite(t) and math.isfinite(f)) for t, f in zip(ts, fs)):
        raise ValueError("Force waveform contains non-finite values")
    if any(ts[i] <= ts[i - 1] for i in range(1, len(ts))):
        raise ValueError("Force waveform timestamps must be strictly increasing")
    peak_idx = max(range(len(fs)), key=lambda i: abs(fs[i]))
    peak_n = abs(fs[peak_idx])
    # Post-trip residual measured over the final 25% of samples after peak
    tail = fs[max(peak_idx + 1, int(len(fs) * 0.75)) :]
    residual_n = sum(abs(v) for v in tail) / len(tail) if tail else abs(fs[-1])
    duration_s = ts[-1] - ts[0]
    avg_hz = (len(ts) - 1) / duration_s if duration_s > 0 else 0.0
    return {
        "peak_force_n": round(peak_n, 4),
        "peak_time_s": round(ts[peak_idx], 5),
        "residual_force_n": round(residual_n, 4),
        "sample_rate_hz": round(avg_hz, 2),
        "sample_count": len(ts),
    }


def analyze_retraction_waveform(
    samples: list[tuple[float, float]],
    *,
    cut_time_s: float = 0.0,
    expected_sign: float = 1.0,
) -> dict[str, float]:
    """Analyze a ``BTP-02`` retraction position-time trace ``[(t_s, pos), ...]`` for ``t90``."""
    if len(samples) < 3:
        raise ValueError("Retraction waveform requires >= 3 samples")
    post = [(float(t), float(p)) for t, p in samples if float(t) >= float(cut_time_s) - 1e-9]
    if len(post) < 2:
        raise ValueError("Retraction waveform has fewer than 2 samples at/after cut_time_s")
    t0, p0 = post[0]
    p_final = post[-1][1]
    signed_travel = (p_final - p0) * float(expected_sign)
    if signed_travel <= 0.0:
        return {
            "signed_travel": round(signed_travel, 5),
            "t90_s": round(post[-1][0] - t0, 5),
            "retracted_cleanly": 0.0,
        }
    target_90 = 0.90 * signed_travel
    t90 = post[-1][0] - t0
    for ti, pi in post:
        if (pi - p0) * float(expected_sign) >= target_90:
            t90 = ti - t0
            break
    return {
        "signed_travel": round(signed_travel, 5),
        "t90_s": round(t90, 5),
        "retracted_cleanly": 1.0,
    }


def analyze_sto_waveform(
    samples: list[tuple[float, float]],
    *,
    trigger_time_s: float,
    nominal_bus_v: float,
) -> dict[str, float]:
    """Analyze a ``BTP-03`` oscilloscope trace ``[(t_s, bus_v), ...]`` for `< 5%` STO latency."""
    if nominal_bus_v <= 0.0:
        raise ValueError("nominal_bus_v must be positive")
    post = [(float(t), float(v)) for t, v in samples if float(t) >= float(trigger_time_s) - 1e-9]
    if len(post) < 2:
        raise ValueError("STO waveform has fewer than 2 samples at/after trigger_time_s")
    thresh = 0.05 * float(nominal_bus_v)
    sto_s: float | None = None
    for ti, vi in post:
        if abs(vi) <= thresh:
            sto_s = ti - float(trigger_time_s)
            break
    return {
        "sto_latency_ms": round((sto_s if sto_s is not None else (post[-1][0] - float(trigger_time_s))) * 1000.0, 3),
        "deenergized_below_5pct": 1.0 if sto_s is not None else 0.0,
        "final_bus_v": round(abs(post[-1][1]), 4),
    }


def generate_blank_btp_template(machine_id: str, root: Path | None = None) -> dict[str, Any]:
    """Generate a blank unmeasured BTP-01..BTP-08 hardware recording template for ``machine_id``."""
    base = root or _repo_root()
    mid = machine_id.strip().lower()
    if mid not in BTP_ACCEPTANCE_GATES:
        raise KeyError(f"Unknown residential bench-pack machine {machine_id!r}")
    pack = loads_strict_json(
        (base / "machines" / mid / "bench-prototype-pack.json").read_text(encoding="utf-8"),
        source=f"machines/{mid}/bench-prototype-pack.json",
    )
    gates = BTP_ACCEPTANCE_GATES[mid]
    tests: list[dict[str, Any]] = []
    for item in pack["bench_test_protocol"]:
        tests.append(
            {
                "test_id": item["test_id"],
                "title": item["title"],
                "maps_to_protective_function": item["maps_to_protective_function"],
                "hardware_status": "unmeasured",
                "acceptance_criteria": item["acceptance_criteria"],
                "raw_daq_sha256": None,
                "measured_metrics": {},
                "bench_measurements": [],
            }
        )
    tpl: dict[str, Any] = {
        "schema": BTP_TEMPLATE_SCHEMA,
        "schema_version": 1,
        "machine_id": mid,
        "code": mid.upper(),
        "display_name": pack["display_name"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "source_type": "none",
        "calibration_certificate_sha256": None,
        "operator_signoff": None,
        "bench_measurements": [],
        "quantitative_gates": dict(gates),
        "tests": tests,
    }
    validate_no_host_paths(tpl, source=f"btp_template[{mid}]")
    validate_no_currency(tpl, source=f"btp_template[{mid}]")
    return tpl


def evaluate_btp_measurement_bundle(
    bundle: dict[str, Any],
    *,
    root: Path | None = None,
) -> dict[str, Any]:
    """Fail-closed evaluator for a candidate BTP-01..BTP-08 hardware bench-test bundle.

    Enforces strict provenance and quantitative acceptance bounds:
    - Simulation sources (``simulation_only=True`` or forbidden ``source_type``) are
      immediately rejected from ever earning ``qualified_for_hardware_review=True``.
    - Missing calibration certificate SHA-256, missing operator sign-off, missing
      raw DAQ SHA-256 hashes, or any out-of-spec BTP-01..BTP-08 metric fails closed.
    """
    del root
    if not isinstance(bundle, dict):
        raise SchemaValidationError("BTP bundle must be a JSON object")
    validate_no_host_paths(bundle, source="btp_bundle")
    validate_no_currency(bundle, source="btp_bundle")

    mid = str(bundle.get("machine_id", "")).strip().lower()
    if mid not in BTP_ACCEPTANCE_GATES:
        raise SchemaValidationError(f"Unsupported machine_id {mid!r} for BTP qualification")
    gates = BTP_ACCEPTANCE_GATES[mid]

    failures: list[str] = []
    # Hard Honesty Firewall: simulation artifacts can NEVER pass as physical hardware measurements
    sb = bundle.get("status_boundary") or {}
    if sb.get("simulation_only") is True:
        failures.append("honesty_firewall:simulation_only_cannot_qualify_as_hardware")
    src_type = str(bundle.get("source_type", "none")).strip().lower()
    if src_type in FORBIDDEN_HARDWARE_SOURCE_TYPES or src_type not in (
        "dedicated_safety_bench_test",
        "certified_safety_test_stand",
    ):
        failures.append(f"honesty_firewall:invalid_source_type:{src_type!r}")
    cal_sha = str(bundle.get("calibration_certificate_sha256") or "")
    if not SHA256_HEX_RE.fullmatch(cal_sha):
        failures.append("missing_or_invalid_calibration_certificate_sha256")
    signoff = bundle.get("operator_signoff")
    if not isinstance(signoff, dict) or not str(signoff.get("reviewer_name", "")).strip() or not str(signoff.get("date_utc", "")).strip():
        failures.append("missing_operator_signoff")

    raw_tests = bundle.get("tests")
    if not isinstance(raw_tests, list):
        raise SchemaValidationError("BTP bundle missing 'tests' list")
    by_id = {str(t.get("test_id")): t for t in raw_tests if isinstance(t, dict)}
    expected_ids = tuple(f"BTP-0{i}" for i in range(1, 9))
    per_test_results: dict[str, dict[str, Any]] = {}

    for tid in expected_ids:
        trec = by_id.get(tid)
        t_fails: list[str] = []
        derived: dict[str, Any] = {}
        if trec is None:
            t_fails.append("missing_test_record")
            per_test_results[tid] = {"status": "fail", "failures": t_fails, "derived": derived}
            failures.append(f"{tid}:missing")
            continue

        daq_sha = str(trec.get("raw_daq_sha256") or "")
        if not SHA256_HEX_RE.fullmatch(daq_sha):
            t_fails.append("missing_or_invalid_raw_daq_sha256")
        metrics = dict(trec.get("measured_metrics") or {})

        if tid == "BTP-01":
            if "force_waveform" in trec and trec["force_waveform"]:
                derived.update(analyze_force_waveform(trec["force_waveform"]))
                peak_n = derived["peak_force_n"]
                res_n = derived["residual_force_n"]
            else:
                peak_n = metrics.get("peak_force_n")
                res_n = metrics.get("residual_force_n")
            if peak_n is None or float(peak_n) > float(gates["btp01_max_peak_n"]):
                t_fails.append(f"peak_force_exceeded:{peak_n}>{gates['btp01_max_peak_n']}")
            if res_n is None or float(res_n) > float(gates["btp01_max_residual_n"]):
                t_fails.append(f"residual_force_exceeded:{res_n}>{gates['btp01_max_residual_n']}")
        elif tid == "BTP-02":
            if "retraction_waveform" in trec and trec["retraction_waveform"]:
                derived.update(
                    analyze_retraction_waveform(
                        trec["retraction_waveform"],
                        cut_time_s=float(metrics.get("cut_time_s", 0.0)),
                        expected_sign=float(metrics.get("expected_sign", 1.0)),
                    )
                )
                t90 = derived["t90_s"]
                retracted = derived["retracted_cleanly"] > 0.5
            else:
                t90 = metrics.get("t90_s")
                retracted = bool(metrics.get("retracted_cleanly", False))
            if not retracted:
                t_fails.append("did_not_retract_cleanly")
            if t90 is None or float(t90) > float(gates["btp02_max_retract_s"]):
                t_fails.append(f"retract_t90_exceeded:{t90}>{gates['btp02_max_retract_s']}")
            if gates.get("btp02_max_vent_s") is not None:
                vs = metrics.get("vent_to_0_5kpa_s")
                if vs is None or float(vs) > float(gates["btp02_max_vent_s"]):
                    t_fails.append(f"bladder_vent_slow:{vs}>{gates['btp02_max_vent_s']}")
        elif tid == "BTP-03":
            if gates["zero_electronics"]:
                if metrics.get("zero_electronics_confirmed") is not True:
                    t_fails.append("zero_electronics_confirmation_missing")
            else:
                if "sto_waveform" in trec and trec["sto_waveform"]:
                    derived.update(
                        analyze_sto_waveform(
                            trec["sto_waveform"],
                            trigger_time_s=float(metrics.get("trigger_time_s", 0.0)),
                            nominal_bus_v=float(metrics.get("nominal_bus_v", 24.0)),
                        )
                    )
                    sto_ms = derived["sto_latency_ms"]
                    deenergized = derived["deenergized_below_5pct"] > 0.5
                else:
                    sto_ms = metrics.get("sto_latency_ms")
                    deenergized = bool(metrics.get("deenergized_below_5pct", True))
                if not deenergized:
                    t_fails.append("bus_did_not_deenergize_below_5pct")
                if sto_ms is None or float(sto_ms) > float(gates["btp03_max_sto_ms"]):
                    t_fails.append(f"sto_latency_exceeded:{sto_ms}>{gates['btp03_max_sto_ms']}")
        elif tid == "BTP-04":
            if gates["btp04_max_temp_c"] is not None:
                temp_c = metrics.get("peak_temp_c")
                if temp_c is None or float(temp_c) > float(gates["btp04_max_temp_c"]):
                    t_fails.append(f"temp_exceeded:{temp_c}>{gates['btp04_max_temp_c']}")
            if gates["btp04_max_pressure_kpa"] is not None:
                pkpa = metrics.get("peak_pressure_kpa")
                if pkpa is None or float(pkpa) > float(gates["btp04_max_pressure_kpa"]):
                    t_fails.append(f"pressure_exceeded:{pkpa}>{gates['btp04_max_pressure_kpa']}")
            if gates["btp04_max_temp_c"] is None and gates["btp04_max_pressure_kpa"] is None:
                if metrics.get("thermal_pressure_na_confirmed") is not True:
                    t_fails.append("thermal_pressure_na_confirmation_missing")
        elif tid == "BTP-05":
            if metrics.get("zero_uv_emitters_confirmed") is not True:
                t_fails.append("zero_uv_confirmation_missing")
        elif tid == "BTP-06":
            if metrics.get("zero_tracer_ingress") is not True:
                t_fails.append("tracer_ingress_detected_or_missing")
            if metrics.get("zero_ratchet_backfeed") is not True:
                t_fails.append("ratchet_backfeed_detected_or_missing")
        elif tid == "BTP-07":
            pset = metrics.get("permanent_set_mm")
            if pset is None or float(pset) > float(gates["btp07_max_perm_set_mm"]):
                t_fails.append(f"permanent_set_exceeded:{pset}>{gates['btp07_max_perm_set_mm']}")
        elif tid == "BTP-08":
            tilt = metrics.get("bump_lean_tilt_deg")
            pull = metrics.get("retention_pull_hold_n")
            if tilt is None or float(tilt) >= float(gates["btp08_max_tilt_deg"]):
                t_fails.append(f"tilt_exceeded:{tilt}>={gates['btp08_max_tilt_deg']}")
            if pull is None or float(pull) < float(gates["btp08_min_pull_hold_n"]):
                t_fails.append(f"pull_hold_below_target:{pull}<{gates['btp08_min_pull_hold_n']}")

        if t_fails:
            failures.extend(f"{tid}:{f}" for f in t_fails)
        per_test_results[tid] = {
            "status": "pass" if not t_fails else "fail",
            "failures": t_fails,
            "derived": derived,
        }

    qualified = len(failures) == 0
    return {
        "machine_id": mid,
        "code": mid.upper(),
        "qualified_for_hardware_review": qualified,
        "verdict": "PASS_PENDING_OWNER_REVIEW" if qualified else "FAIL_CLOSED",
        "passed_tests": sum(1 for r in per_test_results.values() if r["status"] == "pass"),
        "total_tests": len(expected_ids),
        "failures": failures,
        "tests": per_test_results,
    }


def check_repo_btp_readiness(root: Path | None = None) -> dict[str, Any]:
    """Verify all 10 residential machines have complete BTP acceptance gates AND remain
    strictly ``hardware_status='unmeasured'`` with ``bench_measurements=[]``."""
    base = root or _repo_root()
    if set(BTP_ACCEPTANCE_GATES.keys()) != set(BENCH_PACK_MACHINES):
        raise SchemaValidationError("BTP_ACCEPTANCE_GATES machine set does not match BENCH_PACK_MACHINES")

    summary_rows: list[dict[str, Any]] = []
    for mid in BENCH_PACK_MACHINES:
        pack = loads_strict_json(
            (base / "machines" / mid / "bench-prototype-pack.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/bench-prototype-pack.json",
        )
        validate_status_boundary(pack.get("status_boundary", {}), require_all=True)
        ev = load_subsystem_evidence(base, mid)
        prot = ev["protective_functions_and_stopping"]["functions"]
        for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
            if prot[fn]["hardware_status"] != "unmeasured":
                raise SchemaValidationError(f"{mid}: {fn} unexpectedly not 'unmeasured'")
        btp_ids = [b["test_id"] for b in pack["bench_test_protocol"]]
        expected_ids = [f"BTP-0{i}" for i in range(1, 9)]
        if btp_ids != expected_ids:
            raise SchemaValidationError(f"{mid}: expected {expected_ids}, got {btp_ids}")
        for b in pack["bench_test_protocol"]:
            if b.get("hardware_status") != "unmeasured" or b.get("bench_measurements") != []:
                raise SchemaValidationError(f"{mid}: {b.get('test_id')} must stay unmeasured with []")
        tpl = generate_blank_btp_template(mid, root=base)
        # Blank unmeasured template MUST fail closed if submitted to physical qualification evaluator
        eval_res = evaluate_btp_measurement_bundle(tpl, root=base)
        if eval_res["qualified_for_hardware_review"] is not False:
            raise SchemaValidationError(f"{mid}: blank template unexpectedly passed physical qualification!")
        summary_rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "hardware_status": "unmeasured",
                "bench_measurements": [],
                "gates": dict(BTP_ACCEPTANCE_GATES[mid]),
            }
        )

    return {
        "schema": "diaper-changing-machines/btp-qualification-readiness/1",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "machine_count": len(summary_rows),
        "machines": summary_rows,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Zero-dependency BTP-01..BTP-08 qualification & DAQ evaluator.")
    parser.add_argument("--check", action="store_true", help="Verify 10/10 BTP gate parity & unmeasured firewall.")
    parser.add_argument("--template", default=None, help="Print blank unmeasured BTP template JSON for <machine_id>.")
    parser.add_argument("--evaluate", type=Path, default=None, help="Evaluate a candidate BTP JSON bundle fail-closed.")
    args = parser.parse_args(argv)

    if args.check:
        res = check_repo_btp_readiness()
        print(
            f"[btp_qualification] Verified {res['machine_count']}/{res['machine_count']} residential BTP-01..08 "
            f"acceptance gate registries & fail-closed honesty firewall (hardware_status=unmeasured)"
        )
        return 0
    if args.template:
        tpl = generate_blank_btp_template(args.template)
        print(json.dumps(tpl, indent=2, allow_nan=False))
        return 0
    if args.evaluate:
        raw = loads_strict_json(args.evaluate.read_text(encoding="utf-8"), source=str(args.evaluate))
        res = evaluate_btp_measurement_bundle(raw)
        print(json.dumps(res, indent=2, allow_nan=False))
        return 0 if res["qualified_for_hardware_review"] else 1
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
