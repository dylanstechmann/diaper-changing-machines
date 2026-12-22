"""Zero-dependency stdlib validator & CLI for Wave 16 closed-loop impedance,
active fault-injection, and MuJoCo 4.1.0 ``<flexcomp>`` deformable cloth summary.

Run via stock ``python3`` with zero third-party dependencies:
    PYTHONPATH=src python3 -m diaper_machines.closed_loop_ledger --check

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.home_fit import FORBIDDEN_CURRENCY_RE
from diaper_machines.ledger import (
    loads_strict_json,
    validate_no_host_paths,
    validate_status_boundary,
)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]

CLOSED_LOOP_SUMMARY_SCHEMA = "diaper-changing-machines/closed-loop-sim-summary/1"
IMPEDANCE_MACHINES: tuple[str, ...] = ("m11", "m12", "m13", "m02", "m05", "m06")
FLEXCOMP_MACHINES: tuple[str, ...] = ("m11", "m12", "m13", "m14", "m02", "m05")


def _assert_no_currency(obj: Any, source: str) -> None:
    if isinstance(obj, str):
        m = FORBIDDEN_CURRENCY_RE.search(obj)
        if m:
            raise ValueError(f"{source}: forbidden currency/pricing string {m.group(0)!r}")
    elif isinstance(obj, dict):
        for k, v in obj.items():
            _assert_no_currency(v, f"{source}.{k}")
    elif isinstance(obj, list):
        for i, item in enumerate(obj):
            _assert_no_currency(item, f"{source}[{i}]")


def validate_closed_loop_sim_summary(data: dict[str, Any]) -> None:
    """Strictly validate ``machines/closed-loop-sim-summary.json`` without MuJoCo."""
    if not isinstance(data, dict):
        raise ValueError("closed-loop-sim-summary must be a JSON object")
    if data.get("schema") != CLOSED_LOOP_SUMMARY_SCHEMA:
        raise ValueError(
            f"Unexpected schema {data.get('schema')!r}; expected {CLOSED_LOOP_SUMMARY_SCHEMA!r}"
        )
    validate_status_boundary(data.get("status_boundary", {}))
    validate_no_host_paths(data, source="closed-loop-sim-summary")
    _assert_no_currency(data, source="closed-loop-sim-summary")

    if data.get("hardware_status") != "unmeasured":
        raise ValueError("closed-loop-sim-summary must declare hardware_status='unmeasured'")
    if data.get("software_safety_reliance") is not False:
        raise ValueError("closed-loop-sim-summary must declare software_safety_reliance=False")
    if data.get("bench_measurements") != []:
        raise ValueError("closed-loop-sim-summary must keep bench_measurements=[] until physical tests exist")
    if data.get("overall_status") != "pass":
        raise ValueError(f"closed-loop-sim-summary overall_status must be 'pass', got {data.get('overall_status')!r}")

    # 1. Impedance benchmark entries
    imp = data.get("impedance_benchmark")
    if not isinstance(imp, dict):
        raise ValueError("Missing impedance_benchmark section")
    imp_rows = imp.get("machines")
    if not isinstance(imp_rows, list) or len(imp_rows) != len(IMPEDANCE_MACHINES):
        raise ValueError(f"impedance_benchmark.machines must contain {len(IMPEDANCE_MACHINES)} entries")
    seen_imp = {r.get("machine_id") for r in imp_rows}
    if seen_imp != set(IMPEDANCE_MACHINES):
        raise ValueError(f"impedance_benchmark machine set mismatch: {seen_imp!r} vs {set(IMPEDANCE_MACHINES)!r}")
    for r in imp_rows:
        mid = r["machine_id"]
        if r.get("status") != "pass" or not r.get("nan_free"):
            raise ValueError(f"impedance_benchmark[{mid}] failed or non-finite")
        if float(r["impedance_peak_contact_n"]) >= float(r["open_loop_peak_contact_n"]):
            raise ValueError(
                f"impedance_benchmark[{mid}] did not attenuate peak contact force: "
                f"{r['impedance_peak_contact_n']} >= {r['open_loop_peak_contact_n']}"
            )
        if float(r["max_yield_mm"]) <= 0.0:
            raise ValueError(f"impedance_benchmark[{mid}] reported zero admittance yield")

    # 2. Active fault-injection scenarios (stuck blower on M12 + motor stall on all 6 automated flagships)
    faults = data.get("active_faults")
    if not isinstance(faults, dict):
        raise ValueError("Missing active_faults section")
    sb = faults.get("fault_stuck_blower_on")
    if not isinstance(sb, dict) or sb.get("machine_id") != "m12":
        raise ValueError("Missing m12 fault_stuck_blower_on record")
    if sb.get("status") != "pass" or not sb.get("nan_free"):
        raise ValueError("m12 fault_stuck_blower_on failed")
    if float(sb["peak_manifold_pressure_kpa"]) >= 5.0:
        raise ValueError(
            f"m12 stuck blower exceeded < 5 kPa cap: {sb['peak_manifold_pressure_kpa']} kPa"
        )
    if not sb.get("relief_valve_vented"):
        raise ValueError("m12 stuck blower must verify mechanical relief valve venting")

    stalls = faults.get("fault_motor_stall")
    if not isinstance(stalls, list) or len(stalls) != len(IMPEDANCE_MACHINES):
        raise ValueError(f"fault_motor_stall must contain {len(IMPEDANCE_MACHINES)} entries")
    seen_stalls = {r.get("machine_id") for r in stalls}
    if seen_stalls != set(IMPEDANCE_MACHINES):
        raise ValueError(f"fault_motor_stall machine set mismatch: {seen_stalls!r}")
    for r in stalls:
        mid = r["machine_id"]
        if r.get("status") != "pass" or not r.get("nan_free"):
            raise ValueError(f"fault_motor_stall[{mid}] failed or non-finite")
        if not r.get("stall_detected"):
            raise ValueError(f"fault_motor_stall[{mid}] did not trigger stall condition")

    # 3. <flexcomp> deformable cloth suite
    flex = data.get("flexcomp_cloth_suite")
    if not isinstance(flex, dict):
        raise ValueError("Missing flexcomp_cloth_suite section")
    flex_rows = flex.get("machines")
    if not isinstance(flex_rows, list) or len(flex_rows) != len(FLEXCOMP_MACHINES):
        raise ValueError(f"flexcomp_cloth_suite.machines must contain {len(FLEXCOMP_MACHINES)} entries")
    seen_flex = {r.get("machine_id") for r in flex_rows}
    if seen_flex != set(FLEXCOMP_MACHINES):
        raise ValueError(f"flexcomp_cloth_suite machine set mismatch: {seen_flex!r}")
    for r in flex_rows:
        mid = r["machine_id"]
        if r.get("status") != "pass" or not r.get("nan_free"):
            raise ValueError(f"flexcomp_cloth_suite[{mid}] failed or non-finite")
        if int(r.get("flex_vertex_count", 0)) < 16:
            raise ValueError(f"flexcomp_cloth_suite[{mid}] missing <flexcomp> vertices")
        if float(r.get("peak_cloth_vertex_disp_mm", 0.0)) <= 0.1:
            raise ValueError(f"flexcomp_cloth_suite[{mid}] showed zero cloth compliance displacement")


def check_closed_loop_sim_summary(root: Path | None = None) -> dict[str, Any]:
    """Load and validate ``machines/closed-loop-sim-summary.json`` from disk."""
    base_root = root or _repo_root()
    path = base_root / "machines" / "closed-loop-sim-summary.json"
    if not path.is_file():
        raise FileNotFoundError(f"Missing {path}")
    data = loads_strict_json(path.read_text(encoding="utf-8"), source=str(path.relative_to(base_root)))
    validate_closed_loop_sim_summary(data)
    return data


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate machines/closed-loop-sim-summary.json (stdlib only).")
    parser.add_argument("--check", action="store_true", help="Validate committed summary JSON.")
    args = parser.parse_args(argv)
    if args.check:
        data = check_closed_loop_sim_summary()
        imp_n = len(data["impedance_benchmark"]["machines"])
        stall_n = len(data["active_faults"]["fault_motor_stall"])
        flex_n = len(data["flexcomp_cloth_suite"]["machines"])
        p_kpa = data["active_faults"]["fault_stuck_blower_on"]["peak_manifold_pressure_kpa"]
        print(
            f"[closed_loop_ledger] Verified machines/closed-loop-sim-summary.json "
            f"(impedance={imp_n}/{imp_n} PASS, stuck_blower={p_kpa:.2f} kPa < 5.0, "
            f"motor_stall={stall_n}/{stall_n} PASS, flexcomp={flex_n}/{flex_n} PASS, hardware=unmeasured)"
        )
        return 0
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
