"""Shared zero-dependency stdlib primitives for all bench-prototype engineering packs.

Centralizes the duplicated boilerplate across ``bench_pack*.py`` modules:
- Canonical schema constant (``BENCH_PACK_SCHEMA``) and repo-root resolver.
- 1D Worst-Case (WC) and 3-sigma Root-Sum-Square (RSS) tolerance stack-up calculator.
- Checked input loading from ``configs/<id>.json``, ``machines/<id>/{profile,sub-bom,subsystem-evidence}.json``,
  and ``machines/home-fit-summary.json``.
- Common honesty, currency, host-path, protective-function coverage, unmeasured-joint,
  and stale-pack validation.
- Deterministic JSON + Markdown dossier writers and composable Markdown table helpers.

Zero third-party imports; runs cleanly under stock ``python3``.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from pathlib import Path
from typing import Any

from diaper_machines.home_fit import validate_home_fit_summary
from diaper_machines.ledger import (
    REQUIRED_PROTECTIVE_FUNCTIONS,
    load_machine_profile,
    load_subsystem_evidence,
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
    write_json_clean,
)
from diaper_machines.schemas import (
    BENCH_PACK_MACHINES,
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
    validate_status_boundary,
)
from diaper_machines.sub_bom import validate_machine_sub_bom

BENCH_PACK_SCHEMA = "diaper-changing-machines/bench-prototype-pack/1"


def repo_root() -> Path:
    """Return the repository root directory without importing third-party packages."""
    return Path(__file__).resolve().parents[2]


def compute_stackup_stats(
    stack_id: str,
    title: str,
    contributors: list[dict[str, Any]],
    *,
    min_acceptable_mm: float | None = None,
    max_acceptable_mm: float | None = None,
    mitigation: str,
) -> dict[str, Any]:
    """Compute exact 1D Worst-Case (WC) and Root-Sum-Square (RSS, 3-sigma) tolerance stack-up."""
    nominal = sum(float(c["sign"]) * float(c["nominal_mm"]) for c in contributors)
    wc_tol = sum(abs(float(c["tol_plus_minus_mm"])) for c in contributors)
    rss_tol = math.sqrt(sum(float(c["tol_plus_minus_mm"]) ** 2 for c in contributors))
    wc_min = nominal - wc_tol
    wc_max = nominal + wc_tol
    rss_min = nominal - rss_tol
    rss_max = nominal + rss_tol

    status = "pass"
    if min_acceptable_mm is not None and wc_min < min_acceptable_mm - 1e-9:
        status = "requires_adjustment_feature"
    if max_acceptable_mm is not None and wc_max > max_acceptable_mm + 1e-9:
        status = "requires_adjustment_feature"

    return {
        "stack_id": stack_id,
        "title": title,
        "nominal_mm": round(nominal, 4),
        "wc_plus_minus_mm": round(wc_tol, 4),
        "rss_plus_minus_mm": round(rss_tol, 4),
        "wc_range_mm": [round(wc_min, 4), round(wc_max, 4)],
        "rss_range_mm": [round(rss_min, 4), round(rss_max, 4)],
        "min_acceptable_mm": min_acceptable_mm,
        "max_acceptable_mm": max_acceptable_mm,
        "analytical_status": status,
        "design_mitigation": mitigation,
        "contributors": contributors,
    }


def load_pack_inputs(
    root: Path,
    machine_id: str,
) -> tuple[dict[str, Any], dict[str, Any], dict[str, Any], dict[str, Any], dict[str, Any]]:
    """Load and validate config, profile, evidence, sub-BOM, and home-fit row for one machine."""
    mid = machine_id.strip().lower()
    cfg = loads_strict_json(
        (root / "configs" / f"{mid}.json").read_text(encoding="utf-8"),
        source=f"configs/{mid}.json",
    )
    profile = load_machine_profile(root, mid)
    evidence = load_subsystem_evidence(root, mid)
    sub_bom = validate_machine_sub_bom(
        loads_strict_json(
            (root / "machines" / mid / "sub-bom.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/sub-bom.json",
        ),
        profile=profile,
    )
    home_fit = validate_home_fit_summary(
        loads_strict_json(
            (root / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"),
            source="machines/home-fit-summary.json",
        ),
        root=root,
    )
    home_fit_row = next(m for m in home_fit["machines"] if m["machine_id"] == mid)
    return cfg, profile, evidence, sub_bom, home_fit_row


def assemble_bench_pack_payload(
    *,
    machine_id: str,
    code: str,
    profile: dict[str, Any],
    home_fit_row: dict[str, Any],
    reconciled_bom_snapshot: dict[str, Any],
    subassembly_groups: tuple[dict[str, Any], ...] | list[dict[str, Any]],
    dxf_plate_catalog: list[dict[str, Any]],
    tolerance_stackups: list[dict[str, Any]],
    structural_and_drive_calculations: dict[str, Any],
    bench_test_protocol: list[dict[str, Any]],
) -> dict[str, Any]:
    """Assemble and hygiene-check the canonical bench-prototype-pack JSON payload."""
    mid = machine_id.strip().lower()
    pack: dict[str, Any] = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": mid,
        "code": code.upper(),
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_row["home_tier"],
        "home_track": home_fit_row["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": f"configs/{mid}.json",
            "source_profile": f"machines/{mid}/profile.json",
            "source_sub_bom": f"machines/{mid}/sub-bom.json",
            "source_evidence": f"machines/{mid}/subsystem-evidence.json",
        },
        "reconciled_bom_snapshot": reconciled_bom_snapshot,
        "subassembly_groups": list(subassembly_groups),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": tolerance_stackups,
        "structural_and_drive_calculations": structural_and_drive_calculations,
        "bench_test_protocol": bench_test_protocol,
    }
    source = f"machines/{mid}/bench-prototype-pack.json"
    validate_no_host_paths(pack, source=source)
    validate_no_currency(pack, source=source)
    return pack


def build_base_bom_snapshot(
    profile: dict[str, Any],
    sub_bom: dict[str, Any],
    home_fit_row: dict[str, Any],
    *,
    include_deployed_footprint: bool = True,
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Construct the reconciled CAD BOM & Home-Fit snapshot block."""
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    totals = sub_bom["cad_bom_totals"]
    snap: dict[str, Any] = {
        "total_parts": int(totals["part_count"]),
        "fabricated_parts": int(totals["fabricated_part_count"]),
        "printable_parts": int(totals["printable_part_count"]),
        "printable_stl_export_count": int(std["printable_part_count"]),
        "cots_modeled_parts": int(totals["cots_modeled_part_count"]),
        "soft_consumable_parts": int(totals["soft_consumable_part_count"]),
        "total_estimated_mass_kg": float(std["total_estimated_mass_kg"]),
        "overhead_moving_mass_kg": float(std["moving_mass_in_occupant_zone_kg"]),
        "stowed_footprint_mm": list(std["stowed_footprint_mm"]),
    }
    if include_deployed_footprint:
        snap["deployed_footprint_mm"] = list(std["deployed_footprint_mm"])
    snap["doorway_pass"] = bool(home_fit_row["gates"]["doorway_pass"])
    if extra:
        snap.update(extra)
    return snap


def _verify_nested_unmeasured(obj: Any, *, mid: str, path: str = "$") -> None:
    """Recursively verify every nested ``hardware_status`` stays ``'unmeasured'`` and ``bench_measurements`` stays ``[]``."""
    if isinstance(obj, dict):
        if "hardware_status" in obj and obj["hardware_status"] != "unmeasured":
            raise SchemaValidationError(
                f"{mid}: {path}.hardware_status must remain 'unmeasured', got {obj['hardware_status']!r}"
            )
        if "bench_measurements" in obj and obj["bench_measurements"] != []:
            raise SchemaValidationError(
                f"{mid}: {path}.bench_measurements must remain empty until physical bench test"
            )
        for key, val in obj.items():
            _verify_nested_unmeasured(val, mid=mid, path=f"{path}.{key}")
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            _verify_nested_unmeasured(item, mid=mid, path=f"{path}[{idx}]")


def validate_bench_pack_common(
    data: dict[str, Any],
    *,
    machine_id: str,
    root: Path | None = None,
    builder: Callable[[Path | None], dict[str, Any]] | None = None,
    extra_checks: Callable[[dict[str, Any]], None] | None = None,
) -> dict[str, Any]:
    """Validate common schema, status-boundary, honesty, and parity invariants for any bench pack."""
    mid = machine_id.strip().lower()
    source = f"machines/{mid}/bench-prototype-pack.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{mid}: bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"{mid}: bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError(f"{mid}: bench_pack.schema_version must be 1")
    if data.get("machine_id") != mid:
        raise SchemaValidationError(f"{mid}: bench_pack.machine_id must be {mid!r}")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError(f"{mid}: bench_test_protocol must contain at least 6 procedures")
    mapped_funcs: set[str] = set()
    for btp in protocol:
        if btp.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{mid}: {btp.get('test_id')}: hardware_status must remain 'unmeasured'")
        if btp.get("bench_measurements") != []:
            raise SchemaValidationError(f"{mid}: {btp.get('test_id')}: bench_measurements must remain empty until physical test")
        if btp.get("maps_to_protective_function"):
            mapped_funcs.add(str(btp["maps_to_protective_function"]))
    if mapped_funcs != set(REQUIRED_PROTECTIVE_FUNCTIONS):
        raise SchemaValidationError(
            f"{mid}: bench_test_protocol must map all 6 protective functions; missing {sorted(set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs)}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError(f"{mid}: structural_and_drive_calculations.fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{mid}: {j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    _verify_nested_unmeasured(data, mid=mid)

    if extra_checks is not None:
        extra_checks(data)

    if root is not None and builder is not None:
        fresh = builder(root)
        if data != fresh:
            diff_keys = sorted({k for k in set(data) | set(fresh) if data.get(k) != fresh.get(k)})
            raise SchemaValidationError(
                f"{mid}: {source} is stale (differing sections: {diff_keys}); "
                f"run `PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine {mid} --generate`"
            )
    return data


def finalize_bench_pack_markdown(lines: list[str], *, code: str) -> str:
    """Join rendered dossier lines and enforce zero host-path and zero currency hygiene."""
    md_rel = f"docs/{code.upper()}_BENCH_PROTOTYPE.md"
    md_text = "\n".join(lines)
    validate_no_host_paths(md_text, source=md_rel)
    validate_no_currency(md_text, source=md_rel)
    return md_text


def write_bench_pack_files(
    *,
    machine_id: str,
    code: str,
    builder: Callable[[Path | None], dict[str, Any]],
    validator: Callable[[dict[str, Any], Path | None], dict[str, Any]],
    renderer: Callable[[dict[str, Any]], str],
    root: Path | None = None,
) -> dict[str, Any]:
    """Generate, validate, and write ``machines/<id>/bench-prototype-pack.json`` and ``docs/<CODE>_BENCH_PROTOTYPE.md``."""
    base = root or repo_root()
    mid = machine_id.strip().lower()
    pack = builder(base)
    validator(pack, None)
    md_rel = f"docs/{code.upper()}_BENCH_PROTOTYPE.md"
    md_text = renderer(pack)
    validate_no_host_paths(md_text, source=md_rel)
    validate_no_currency(md_text, source=md_rel)
    json_path = base / "machines" / mid / "bench-prototype-pack.json"
    md_path = base / md_rel
    write_json_clean(json_path, pack)
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md_text, encoding="utf-8")
    return pack


# --- Composable Markdown table helpers for bench-prototype dossiers ---


def render_subassembly_table_lines(groups: list[dict[str, Any]]) -> list[str]:
    lines = [
        "| Group | Subassembly | Explode Offset (mm) | Engineering Scope |",
        "| --- | --- | --- | --- |",
    ]
    for gspec in groups:
        off = ", ".join(f"{v:+.0f}" for v in gspec["explode_offset_mm"])
        lines.append(f"| `{gspec['group_id']}` | {gspec['title']} | `({off})` | {gspec['notes']} |")
    return lines


def render_stackup_table_lines(stackups: list[dict[str, Any]]) -> list[str]:
    lines = [
        "| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |",
        "| --- | --- | ---: | --- | --- | --- | --- | --- |",
    ]
    for ts in stackups:
        lo = f"{ts['min_acceptable_mm']:.2f}" if ts["min_acceptable_mm"] is not None else "-inf"
        hi = f"{ts['max_acceptable_mm']:.2f}" if ts["max_acceptable_mm"] is not None else "+inf"
        lines.append(
            f"| `{ts['stack_id']}` | {ts['title']} | `{ts['nominal_mm']:.3f}` | "
            f"`[{ts['wc_range_mm'][0]:.3f}, {ts['wc_range_mm'][1]:.3f}]` | "
            f"`[{ts['rss_range_mm'][0]:.3f}, {ts['rss_range_mm'][1]:.3f}]` | "
            f"`[{lo}, {hi}]` | `{ts['analytical_status']}` | {ts['design_mitigation']} |"
        )
    return lines


def render_fastener_table_lines(joints: list[dict[str, Any]]) -> list[str]:
    lines = [
        "| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ]
    for fj in joints:
        lines.append(
            f"| `{fj['joint_id']}` | {fj['location']} | {fj['fastener']} | `{fj['qty']}` | "
            f"`{fj['governing_load_n']:.1f}` | `{fj['per_bolt_working_shear_n']:.1f}` | "
            f"`{fj['analytical_safety_factor']:.1f}` | `{fj['recommended_torque_nm']:.1f}` | `{fj['hardware_status']}` |"
        )
    return lines


def render_dxf_table_lines(catalog: list[dict[str, Any]]) -> list[str]:
    lines = [
        "| DXF File | Material | Thickness (mm) | Recommended Process |",
        "| --- | --- | ---: | --- |",
    ]
    for row in catalog:
        lines.append(f"| `{row['dxf_name']}.dxf` | `{row['material']}` | `{row['thickness_mm']:.1f}` | {row['process']} |")
    return lines


def render_btp_table_lines(
    protocol: list[dict[str, Any]],
    *,
    default_fn_label: str = "structural_bench",
) -> list[str]:
    lines = [
        "| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |",
        "| --- | --- | --- | --- | --- |",
    ]
    for btp in protocol:
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else f"`{default_fn_label}`"
        lines.append(
            f"| `{btp['test_id']}` | {fn} | {btp['title']} | `{btp['hardware_status']}` | {btp['acceptance_criteria']} |"
        )
    return lines


__all__ = [
    "BENCH_PACK_MACHINES",
    "BENCH_PACK_SCHEMA",
    "REQUIRED_PROTECTIVE_FUNCTIONS",
    "SchemaValidationError",
    "assemble_bench_pack_payload",
    "build_base_bom_snapshot",
    "compute_stackup_stats",
    "finalize_bench_pack_markdown",
    "load_pack_inputs",
    "render_btp_table_lines",
    "render_dxf_table_lines",
    "render_fastener_table_lines",
    "render_stackup_table_lines",
    "render_subassembly_table_lines",
    "repo_root",
    "validate_bench_pack_common",
    "validate_no_currency",
    "validate_no_host_paths",
    "write_bench_pack_files",
]
