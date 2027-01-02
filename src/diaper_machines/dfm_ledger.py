"""Zero-dependency stdlib validator, Markdown renderer, and CLI for Wave 21 DFM & Structural FEA:
1. ``machines/sheet-nesting-summary.json`` + ``docs/SHEET_NESTING_AND_DFM.md``
2. ``machines/structural-fea-summary.json`` + ``docs/STRUCTURAL_FEA_AND_DFM.md``

Runs under stock ``python3`` with zero third-party dependencies:
    PYTHONPATH=src python3 -m diaper_machines.dfm_ledger --check

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``bench_measurements: []``).
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

from diaper_machines.bench_pack_common import _verify_nested_unmeasured
from diaper_machines.ledger import (
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
    validate_status_boundary,
)
from diaper_machines.schemas import BENCH_PACK_MACHINES, SchemaValidationError

SHEET_NESTING_SCHEMA = "diaper-changing-machines/sheet-nesting-summary/1"
STRUCTURAL_FEA_SCHEMA = "diaper-changing-machines/structural-fea-summary/1"
MIN_PROOF_YIELD_SF = 3.0


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def validate_sheet_nesting_summary(data: dict[str, Any], *, root: Path | None = None) -> dict[str, Any]:
    """Strictly validate ``machines/sheet-nesting-summary.json`` with zero external imports."""
    source = "machines/sheet-nesting-summary.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{source}: must be a JSON object")
    if data.get("schema") != SHEET_NESTING_SCHEMA:
        raise SchemaValidationError(f"{source}: unexpected schema {data.get('schema')!r}")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    _verify_nested_unmeasured(data, mid="sheet-nesting-summary")

    if data.get("hardware_status") != "unmeasured" or data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: must stay unmeasured with bench_measurements=[]")
    if data.get("overall_status") != "pass":
        raise SchemaValidationError(f"{source}: overall_status must be 'pass'")

    machines = data.get("machines")
    if not isinstance(machines, list) or len(machines) != len(BENCH_PACK_MACHINES):
        raise SchemaValidationError(f"{source}: expected {len(BENCH_PACK_MACHINES)} residential machines")
    if [m.get("machine_id") for m in machines] != list(BENCH_PACK_MACHINES):
        if {m.get("machine_id") for m in machines} != set(BENCH_PACK_MACHINES):
            raise SchemaValidationError(f"{source}: machine set mismatch vs BENCH_PACK_MACHINES")

    rig = data.get("btp_test_rig")
    if not isinstance(rig, dict) or rig.get("machine_id") != "btp_test_rig":
        raise SchemaValidationError(f"{source}: missing btp_test_rig nesting record")

    all_rows = [*machines, rig]
    for row in all_rows:
        mid = str(row.get("machine_id"))
        if row.get("status") != "pass" or row.get("zero_overlap_verified") is not True:
            raise SchemaValidationError(f"{source}[{mid}]: status must be pass with zero_overlap_verified=True")
        sheets = row.get("cnc_sheets") or []
        if not sheets:
            raise SchemaValidationError(f"{source}[{mid}]: empty cnc_sheets")
        placed_total = 0
        for s in sheets:
            if int(s.get("overlap_count", 1)) != 0:
                raise SchemaValidationError(f"{source}[{mid}].{s.get('sheet_id')}: non-zero overlap_count")
            if float(s.get("utilization_pct", 0.0)) <= 0.0 or float(s.get("utilization_pct", 101.0)) > 100.0:
                raise SchemaValidationError(f"{source}[{mid}].{s.get('sheet_id')}: invalid utilization_pct")
            placed_total += int(s.get("part_count", 0))
        if placed_total != int(row.get("dxf_plate_count", -1)):
            raise SchemaValidationError(
                f"{source}[{mid}]: placed DXF parts ({placed_total}) != dxf_plate_count ({row.get('dxf_plate_count')})"
            )
        fdm_plates = row.get("fdm_plates") or []
        fdm_placed = sum(int(p.get("part_count", 0)) for p in fdm_plates)
        if fdm_placed != int(row.get("fdm_printable_placed_count", -1)):
            raise SchemaValidationError(f"{source}[{mid}]: FDM placed parts mismatch")

        # Optional cross-check against committed bench-prototype-pack.json DXF counts
        if root is not None and mid != "btp_test_rig":
            pack_p = root / "machines" / mid / "bench-prototype-pack.json"
            if pack_p.is_file():
                pack = loads_strict_json(pack_p.read_text(encoding="utf-8"), source=str(pack_p))
                exp_dxfs = len(pack.get("dxf_plate_catalog", []))
                if int(row["dxf_plate_count"]) != exp_dxfs:
                    raise SchemaValidationError(
                        f"{source}[{mid}]: dxf_plate_count ({row['dxf_plate_count']}) != bench pack catalog ({exp_dxfs})"
                    )

    totals = data.get("totals") or {}
    if int(totals.get("total_dxf_plates_nested", -1)) != sum(int(r["dxf_plate_count"]) for r in all_rows):
        raise SchemaValidationError(f"{source}: totals.total_dxf_plates_nested mismatch")
    if int(totals.get("total_cnc_sheets", -1)) != sum(int(r["cnc_sheet_count"]) for r in all_rows):
        raise SchemaValidationError(f"{source}: totals.total_cnc_sheets mismatch")
    if totals.get("zero_overlap_verified_all") is not True:
        raise SchemaValidationError(f"{source}: totals.zero_overlap_verified_all must be True")
    return data


def validate_structural_fea_summary(data: dict[str, Any], *, root: Path | None = None) -> dict[str, Any]:
    """Strictly validate ``machines/structural-fea-summary.json`` with zero external imports."""
    del root
    source = "machines/structural-fea-summary.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{source}: must be a JSON object")
    if data.get("schema") != STRUCTURAL_FEA_SCHEMA:
        raise SchemaValidationError(f"{source}: unexpected schema {data.get('schema')!r}")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    _verify_nested_unmeasured(data, mid="structural-fea-summary")

    if data.get("hardware_status") != "unmeasured" or data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: must stay unmeasured with bench_measurements=[]")
    if data.get("overall_status") != "pass":
        raise SchemaValidationError(f"{source}: overall_status must be 'pass'")

    bench = data.get("analytical_solver_verification") or {}
    if bench.get("status") != "pass" or float(bench.get("max_relative_error", 1.0)) >= 1e-4:
        raise SchemaValidationError(f"{source}: analytical solver verification missing or > 1e-4 error")

    machines = data.get("machines")
    if not isinstance(machines, list) or len(machines) != len(BENCH_PACK_MACHINES):
        raise SchemaValidationError(f"{source}: expected {len(BENCH_PACK_MACHINES)} residential machines")
    if {m.get("machine_id") for m in machines} != set(BENCH_PACK_MACHINES):
        raise SchemaValidationError(f"{source}: machine set mismatch vs BENCH_PACK_MACHINES")

    for row in machines:
        mid = str(row.get("machine_id"))
        if row.get("status") != "pass":
            raise SchemaValidationError(f"{source}[{mid}]: status must be 'pass'")
        lcs = row.get("load_cases") or {}
        for lc_name in ("LC1_working", "LC2_proof_2_5x", "LC3_lateral_bump"):
            lc = lcs.get(lc_name)
            if not isinstance(lc, dict):
                raise SchemaValidationError(f"{source}[{mid}]: missing load case {lc_name}")
            if float(lc.get("equilibrium_residual_n", 1.0)) > 1e-2:
                raise SchemaValidationError(f"{source}[{mid}].{lc_name}: equilibrium residual > 1e-2 N")
            if float(lc.get("max_nodal_deflection_mm", -1.0)) < 0.0:
                raise SchemaValidationError(f"{source}[{mid}].{lc_name}: invalid deflection")
        if float(lcs["LC2_proof_2_5x"].get("min_yield_sf", 0.0)) < MIN_PROOF_YIELD_SF:
            raise SchemaValidationError(
                f"{source}[{mid}].LC2_proof_2_5x: yield SF < {MIN_PROOF_YIELD_SF}x"
            )
    return data


def render_sheet_nesting_markdown(data: dict[str, Any]) -> str:
    t = data["totals"]
    lines = [
        "# 2D True-Polygon CNC/Laser Sheet Nesting & FDM Build-Plate DFM Rollup (`10/10` Residential + `BTP-RIG`)",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. Every cut-sheet nest and FDM build-plate layout below is a **deterministic Shapely true-polygon simulation/DFM study pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: \"unmeasured\"`, `bench_measurements: []`, zero currency/pricing).",
        "",
        "## 1. Portfolio Nesting Totals",
        "",
        f"- **Packs Nested:** `{t['residential_pack_count']}/10` Residential Bench Packs + Universal `BTP-RIG`",
        f"- **Total CNC/Laser DXF Plates Nested:** **`{t['total_dxf_plates_nested']}`** onto **`{t['total_cnc_sheets']}`** standard workshop stock blanks (`0` overlaps verified, `{t['total_blank_area_m2']:.3f} m^2` raw blank area, `{t['portfolio_mean_utilization_pct']:.1f}%` mean true-polygon utilization)",
        f"- **Total `<= 250 mm` Printable STLs Packed:** **`{t['total_fdm_parts_packed']}`** onto **`{t['total_fdm_plates_250x210']}`** Prusa-class `250 x 210 mm` FDM build plates (`5.0 mm` brim clearance, `2.0 mm` border)",
        "- **Kerf & Process Rules:** `4.0 mm` CNC/waterjet kerf + `6.0 mm` edge border (metals, birch ply, POM, thick gauges); `2.5 mm` laser/knife kerf + `5.0 mm` edge border (`<= 4.0 mm` PETG/silicone).",
        "",
        "## 2. Per-Machine Sheet Nesting & FDM Build-Plate Matrix",
        "",
        "| Pack | DXF Plates | Material Gauges | CNC/Laser Stock Sheets | Sheet Utilization (%) | Raw Blank Area (m^2) | FDM Parts Packed | `250x210` FDM Plates | Overlaps | Status |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in [*data["machines"], data["btp_test_rig"]]:
        lines.append(
            f"| **{r['code']}** | `{r['dxf_plate_count']}` | `{r['material_gauge_count']}` | `{r['cnc_sheet_count']}` | "
            f"`{r['overall_sheet_utilization_pct']:.1f}%` | `{r['total_blank_area_m2']:.3f}` | "
            f"`{r['fdm_printable_placed_count']}` | `{r['fdm_plate_count']}` | `0` | `{r['status'].upper()}` |"
        )
    lines.extend([
        "",
        "## 3. Reproduction & Zero-Dependency Verification",
        "",
        "```bash",
        "# Verify committed nesting summary & Markdown parity (zero third-party deps):",
        "PYTHONPATH=src python3 -m diaper_machines.dfm_ledger --check",
        "",
        "# Export nested multi-layer R2010 cut-sheet DXFs for one machine (e.g. M11):",
        "uv run --extra cad --extra geom diaper-cad nest --machine m11",
        "```",
        "",
    ])
    return "\n".join(lines)


def render_structural_fea_markdown(data: dict[str, Any]) -> str:
    b = data["analytical_solver_verification"]
    lines = [
        "# Open-Source 3D Direct-Stiffness Frame FEA Verification (`10/10` Residential Frames)",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All 3D direct-stiffness Euler-Bernoulli frame FEA results below are **computational pre-fabrication studies pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: \"unmeasured\"`, `bench_measurements: []`). Physical structural qualification strictly requires `BTP-07` (`557 N` static proof deadweight + dial indicator) and `BTP-08` (tip/wall-pull) bench measurements.",
        "",
        "## 1. Solver Verification Against Exact Analytical Benchmarks",
        "",
        f"- **Solver Engine:** 6-DOF/node 3D Euler-Bernoulli direct-stiffness FEM (`scipy.sparse.linalg.spsolve`), global force equilibrium checked `< 1e-2 N` on every run.",
        f"- **Closed-Form Benchmark Parity:** **`{b['status'].upper()}`** (max relative error **`{b['max_relative_error']:.2e}`** across 3D axial/biaxial cantilever, simply-supported mid-span `PL^3/48EI`, and fixed-base portal sway `PH^3/24EI`).",
        f"- **Proof-Load Gate (`LC2`, `557 N` = `2.5x` Working):** All `10/10` residential frames achieve minimum combined von Mises yield safety factor **`>= {data['min_proof_yield_sf_requirement']:.1f}x`**.",
        "",
        "## 2. Coupled 3D Load-Case Matrix (`LC1` Working · `LC2` 557 N Proof · `LC3` 150 N Bump)",
        "",
        "| Machine | Nodes / Beams | `LC1` Defl (mm) / `L/δ` | `LC2` (557 N) Defl (mm) | `LC2` Peak σ_vM (MPa) | `LC2` Min Yield SF | `LC3` (150 N) Drift (mm) | Max Support Rxn (N) | Governing Member (`LC2`) | Status |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---|---|",
    ]
    for r in data["machines"]:
        lc1 = r["load_cases"]["LC1_working"]
        lc2 = r["load_cases"]["LC2_proof_2_5x"]
        lc3 = r["load_cases"]["LC3_lateral_bump"]
        max_rxn = max(lc1["max_support_reaction_n"], lc2["max_support_reaction_n"], lc3["max_support_reaction_n"])
        lines.append(
            f"| **{r['code']}** | `{r['node_count']} / {r['member_count']}` | "
            f"`{lc1['max_nodal_deflection_mm']:.3f}` (`L/{lc1['span_over_deflection']:.0f}`) | "
            f"`{lc2['max_nodal_deflection_mm']:.3f}` | `{lc2['max_von_mises_mpa']:.2f}` | "
            f"**`{lc2['min_yield_sf']:.1f}x`** | `{lc3['max_nodal_deflection_mm']:.3f}` | "
            f"`{max_rxn:.1f}` | `{lc2['governing_member']}` | `{r['status'].upper()}` |"
        )
    lines.extend([
        "",
        "## 3. Reproduction & Zero-Dependency Verification",
        "",
        "```bash",
        "# Verify committed 3D FEA summary & Markdown parity (zero third-party deps):",
        "PYTHONPATH=src python3 -m diaper_machines.dfm_ledger --check",
        "",
        "# Re-run 3D SciPy sparse frame FEA across all 10 residential frames:",
        "uv run --extra cad --extra geom diaper-cad fea --machine all --write",
        "```",
        "",
    ])
    return "\n".join(lines)


def write_sheet_nesting_markdown(root: Path | None = None) -> Path:
    base = root or _repo_root()
    data = loads_strict_json(
        (base / "machines" / "sheet-nesting-summary.json").read_text(encoding="utf-8"),
        source="machines/sheet-nesting-summary.json",
    )
    validate_sheet_nesting_summary(data, root=base)
    out = base / "docs" / "SHEET_NESTING_AND_DFM.md"
    out.write_text(render_sheet_nesting_markdown(data), encoding="utf-8")
    return out


def write_structural_fea_markdown(root: Path | None = None) -> Path:
    base = root or _repo_root()
    data = loads_strict_json(
        (base / "machines" / "structural-fea-summary.json").read_text(encoding="utf-8"),
        source="machines/structural-fea-summary.json",
    )
    validate_structural_fea_summary(data, root=base)
    out = base / "docs" / "STRUCTURAL_FEA_AND_DFM.md"
    out.write_text(render_structural_fea_markdown(data), encoding="utf-8")
    return out


def check_dfm_ledgers(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    nest_p = base / "machines" / "sheet-nesting-summary.json"
    nest_md = base / "docs" / "SHEET_NESTING_AND_DFM.md"
    fea_p = base / "machines" / "structural-fea-summary.json"
    fea_md = base / "docs" / "STRUCTURAL_FEA_AND_DFM.md"

    nest_data = loads_strict_json(nest_p.read_text(encoding="utf-8"), source="machines/sheet-nesting-summary.json")
    validate_sheet_nesting_summary(nest_data, root=base)
    if nest_md.read_text(encoding="utf-8") != render_sheet_nesting_markdown(nest_data):
        raise SchemaValidationError("docs/SHEET_NESTING_AND_DFM.md is out of sync with machines/sheet-nesting-summary.json")

    fea_data = loads_strict_json(fea_p.read_text(encoding="utf-8"), source="machines/structural-fea-summary.json")
    validate_structural_fea_summary(fea_data, root=base)
    if fea_md.read_text(encoding="utf-8") != render_structural_fea_markdown(fea_data):
        raise SchemaValidationError("docs/STRUCTURAL_FEA_AND_DFM.md is out of sync with machines/structural-fea-summary.json")

    return {
        "status": "verified",
        "dxf_plates_nested": nest_data["totals"]["total_dxf_plates_nested"],
        "cnc_sheets": nest_data["totals"]["total_cnc_sheets"],
        "fdm_plates": nest_data["totals"]["total_fdm_plates_250x210"],
        "fea_machines_verified": len(fea_data["machines"]),
        "solver_max_rel_err": fea_data["analytical_solver_verification"]["max_relative_error"],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Zero-dependency Wave 21 DFM sheet-nesting & 3D FEA ledger verifier.")
    parser.add_argument("--check", action="store_true", help="Verify committed nesting & FEA summaries + Markdown parity.")
    parser.add_argument("--write-docs", action="store_true", help="Regenerate Markdown reports from committed JSON summaries.")
    args = parser.parse_args(argv)
    if args.write_docs:
        write_sheet_nesting_markdown()
        write_structural_fea_markdown()
        print("[dfm_ledger] Regenerated docs/SHEET_NESTING_AND_DFM.md and docs/STRUCTURAL_FEA_AND_DFM.md")
        return 0
    if args.check:
        res = check_dfm_ledgers()
        print(
            f"[dfm_ledger] Verified nesting ({res['dxf_plates_nested']} DXFs -> {res['cnc_sheets']} sheets, "
            f"{res['fdm_plates']} FDM plates) & 3D FEA ({res['fea_machines_verified']}/10 frames, "
            f"benchmark err={res['solver_max_rel_err']:.2e}, hardware=unmeasured)"
        )
        return 0
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
