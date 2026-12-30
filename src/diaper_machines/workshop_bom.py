"""Zero-dependency Cross-Machine Workshop Fabrication & Shared Safety-COTS Rollup.

Aggregates exact reconciled fabrication totals, multi-layer R2010 CNC/laser DXF
sheet-stock gauges, PrusaSlicer-verified printable STL counts, and shared
zero-software safety hardware families across all 10 residential bench-prototype
packs (7 Tier A + 3 Tier B) plus the universal ``BTP-01``–``BTP-08`` test rig.

Writes / Validates:
- ``machines/workshop-rollup.json``
- ``docs/WORKSHOP_FABRICATION_ROLLUP.md``

Zero third-party imports; runs cleanly under stock ``python3`` with ZERO
invented pricing or currency strings.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path
from typing import Any

from diaper_machines.ledger import (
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

WORKSHOP_ROLLUP_SCHEMA = "diaper-changing-machines/workshop-fabrication-rollup/1"

# Canonical shared safety/drive COTS families extracted from structured safety-wiring.json & pack metadata
def _match_safety_families(
    pack: dict[str, Any],
    sw: dict[str, Any],
) -> set[str]:
    matched: set[str] = set()
    arch = str(sw.get("architecture_class", "")).lower()
    comp_text = " | ".join(
        f"{c.get('id', '')} {c.get('label', '')} {c.get('spec', '')} {c.get('safety_role', '')}"
        for c in sw.get("components", [])
    ).lower()
    fmea_text = " | ".join(
        f"{f.get('hardware_mitigation', '')} {f.get('safe_state', '')}" for f in sw.get("single_fault_fmea", [])
    ).lower()
    dxf_text = " | ".join(
        f"{d.get('dxf_name', '')} {d.get('process', '')}" for d in pack.get("dxf_plate_catalog", [])
    ).lower()
    btp_text = " | ".join(
        f"{b.get('title', '')} {b.get('acceptance_criteria', '')}" for b in pack.get("bench_test_protocol", [])
    ).lower()

    if "ksafe1" in comp_text or "force-guided" in comp_text or "safety relay" in comp_text:
        matched.add("dual_channel_sto_relay")
    if "estop1" in comp_text or "mushroom e-stop" in comp_text:
        matched.add("dual_nc_mushroom_estop")
    if (
        "breakaway" in comp_text
        or "mag1" in comp_text
        or "mag12" in comp_text
        or "mag_2w" in comp_text
        or "head8n" in comp_text
    ):
        matched.add("magnetic_breakaway_n52")
    if "bimetallic" in comp_text or "wax thermostatic" in comp_text or "tmv1" in comp_text or "thrm1" in comp_text:
        matched.add("thermal_fuse_40c")
    if "4.5 kpa" in comp_text and "relief" in comp_text:
        matched.add("mechanical_relief_4_5kpa")
    if "lifepo4" in comp_text or "lifepo4" in arch:
        matched.add("lifepo4_bms_pack")
    if pack.get("home_track") == "zero_electronics_home":
        matched.add("zero_electronics_0w")
    if "astm-f2057" in fmea_text or "french cleat" in fmea_text or "french cleat" in comp_text or "antip2" in comp_text:
        matched.add("wall_antitip_or_cleat")
    if "ratchet" in dxf_text or "ratchet" in comp_text or "ratchet" in btp_text:
        matched.add("one_way_pom_ratchet")
    if "backdrivable" in comp_text or "backdrivable" in fmea_text or "non-self-locking htd" in fmea_text:
        matched.add("backdrivable_passive_retract_drive")
    return matched


_SAFETY_FAMILY_LABELS: tuple[tuple[str, str], ...] = (
    ("dual_channel_sto_relay", "Dual-Channel Force-Guided Safety Relay (PNOZ-class STO)"),
    ("dual_nc_mushroom_estop", "Dual-NC Positive-Opening Mushroom E-Stop"),
    ("magnetic_breakaway_n52", "Calibrated N52 Non-Shunted Magnetic Breakaway Collar/Wrist"),
    ("thermal_fuse_40c", "Series 40 C Bimetallic Thermal Cutoff + 38 C Wax TMV"),
    ("mechanical_relief_4_5kpa", "4.5 kPa Mechanical Brass Poppet Relief Valve (< 5 kPa)"),
    ("lifepo4_bms_pack", "Steel-Can LiFePO4 Pack + Independent 45 C NTC Hardware BMS"),
    ("zero_electronics_0w", "0 W Zero-Electronics Purely Mechanical Guarantee"),
    ("wall_antitip_or_cleat", "ASTM-F2057 Wall Anti-Tip Brackets or Stud French Cleat"),
    ("one_way_pom_ratchet", "CNC/FDM POM One-Way Anti-Reverse Wipe/Belt Ratchet"),
    ("backdrivable_passive_retract_drive", "Backdrivable Passive-Retract Linear/Belt Drive (SFU1204 / TR8x8 / HTD)"),
)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def build_workshop_rollup(root: Path | None = None) -> dict[str, Any]:
    """Reconcile all 10 residential bench packs + BTP-01..08 test rig into a workshop rollup."""
    base = root or _repo_root()
    rig = loads_strict_json(
        (base / "machines" / "btp-test-rig-summary.json").read_text(encoding="utf-8"),
        source="machines/btp-test-rig-summary.json",
    )
    rig_cad = rig["rig_cad_summary"]

    machine_rows: list[dict[str, Any]] = []
    stock_map: dict[tuple[str, float], dict[str, Any]] = {}
    material_dxf_totals: dict[str, int] = defaultdict(int)
    printable_mat_totals: dict[str, int] = defaultdict(int)
    family_machines: dict[str, list[str]] = {fid: [] for fid, _ in _SAFETY_FAMILY_LABELS}

    def _record_dxf(owner_code: str, material: str, thickness_mm: float) -> None:
        key = (str(material), round(float(thickness_mm), 2))
        if key not in stock_map:
            stock_map[key] = {
                "material": key[0],
                "thickness_mm": key[1],
                "plate_count": 0,
                "used_by": [],
            }
        stock_map[key]["plate_count"] += 1
        if owner_code not in stock_map[key]["used_by"]:
            stock_map[key]["used_by"].append(owner_code)
        material_dxf_totals[key[0]] += 1

    for mid in BENCH_PACK_MACHINES:
        code = mid.upper()
        pack = loads_strict_json(
            (base / "machines" / mid / "bench-prototype-pack.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/bench-prototype-pack.json",
        )
        sub_bom = loads_strict_json(
            (base / "machines" / mid / "sub-bom.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/sub-bom.json",
        )
        sw = loads_strict_json(
            (base / "machines" / mid / "safety-wiring.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/safety-wiring.json",
        )

        bom_snap = pack["reconciled_bom_snapshot"]
        dxfs = pack["dxf_plate_catalog"]
        for d in dxfs:
            _record_dxf(code, d["material"], float(d["thickness_mm"]))

        # Count printable parts by material from sub-bom
        for gval in sub_bom["groups"].values():
            for part in gval.get("parts", []):
                if part.get("printable"):
                    printable_mat_totals[str(part["material"])] += 1

        # Match shared safety-COTS families from structured safety-wiring components & pack metadata
        for fid in _match_safety_families(pack, sw):
            family_machines[fid].append(code)

        fastener_qty = sum(
            int(j.get("qty", 0))
            for j in pack.get("structural_and_drive_calculations", {}).get("fastener_joints", [])
        )
        machine_rows.append(
            {
                "id": mid,
                "code": code,
                "kind": "residential_machine",
                "tier": pack["home_fit_tier"],
                "track": pack["home_track"],
                "total_parts": int(bom_snap["total_parts"]),
                "dxf_plate_count": len(dxfs),
                "printable_stl_count": int(bom_snap["printable_stl_export_count"]),
                "cots_modeled_parts": int(bom_snap["cots_modeled_parts"]),
                "fastener_schedule_qty": fastener_qty,
                "total_mass_kg": round(float(bom_snap["total_estimated_mass_kg"]), 3),
                "overhead_moving_mass_kg": round(float(bom_snap["overhead_moving_mass_kg"]), 3),
                "hardware_status": "unmeasured",
            }
        )

    # Include universal BTP-01..08 test rig in stock rollup
    for d in rig_cad["dxf_plate_catalog"]:
        _record_dxf("BTP-RIG", d["material"], float(d["thickness_mm"]))

    rig_row = {
        "id": "btp_test_rig",
        "code": "BTP-RIG",
        "kind": "universal_test_rig",
        "tier": "Universal (10/10 Fit)",
        "track": "bench_qualification_fixture",
        "total_parts": int(rig_cad["part_count"]),
        "dxf_plate_count": int(rig_cad["dxf_plate_count"]),
        "printable_stl_count": int(rig_cad["printable_stl_count"]),
        "cots_modeled_parts": 0,
        "fastener_schedule_qty": 0,
        "total_mass_kg": round(float(rig_cad["portable_rig_mass_kg"]), 3),
        "overhead_moving_mass_kg": 0.0,
        "hardware_status": "unmeasured",
    }

    stock_gauges = sorted(
        stock_map.values(),
        key=lambda x: (x["material"], float(x["thickness_mm"])),
    )
    shared_gauges = [g for g in stock_gauges if len(g["used_by"]) >= 2]
    safety_commonality = [
        {
            "family_id": fid,
            "label": label,
            "machine_count": len(family_machines[fid]),
            "machines": family_machines[fid],
            "hardware_status": "unmeasured",
        }
        for fid, label in _SAFETY_FAMILY_LABELS
    ]

    totals = {
        "residential_pack_count": len(machine_rows),
        "machine_dxf_plate_count": sum(r["dxf_plate_count"] for r in machine_rows),
        "rig_dxf_plate_count": rig_row["dxf_plate_count"],
        "total_dxf_plate_count": sum(r["dxf_plate_count"] for r in machine_rows) + rig_row["dxf_plate_count"],
        "machine_printable_stl_count": sum(r["printable_stl_count"] for r in machine_rows),
        "machine_printable_cad_part_count": sum(printable_mat_totals.values()),
        "rig_printable_stl_count": rig_row["printable_stl_count"],
        "total_printable_stl_count": sum(r["printable_stl_count"] for r in machine_rows) + rig_row["printable_stl_count"],
        "total_modeled_solids_with_rig": sum(r["total_parts"] for r in machine_rows) + rig_row["total_parts"],
        "unique_material_thickness_gauges": len(stock_gauges),
        "shared_multi_machine_gauges": len(shared_gauges),
    }

    payload: dict[str, Any] = {
        "schema": WORKSHOP_ROLLUP_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "totals": totals,
        "machines": machine_rows,
        "btp_test_rig": rig_row,
        "dxf_material_totals": dict(sorted(material_dxf_totals.items())),
        "printable_material_totals": dict(sorted(printable_mat_totals.items())),
        "dxf_stock_gauges": stock_gauges,
        "shared_safety_cots_commonality": safety_commonality,
    }
    validate_no_host_paths(payload, source="machines/workshop-rollup.json")
    validate_no_currency(payload, source="machines/workshop-rollup.json")
    return payload


def validate_workshop_rollup(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    source = "machines/workshop-rollup.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{source}: must be a JSON object")
    if data.get("schema") != WORKSHOP_ROLLUP_SCHEMA:
        raise SchemaValidationError(f"{source}: unexpected schema {data.get('schema')!r}")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    if data.get("hardware_status") != "unmeasured" or data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: must remain hardware_status='unmeasured' and bench_measurements=[]")
    if root is not None:
        expected = build_workshop_rollup(root)
        if data != expected:
            raise SchemaValidationError(
                f"{source}: committed rollup is out of sync with bench packs / BTP test rig"
            )
    return data


def render_workshop_rollup_markdown(rollup: dict[str, Any]) -> str:
    t = rollup["totals"]
    lines: list[str] = [
        "# Workshop Fabrication Stock & Shared Safety-COTS Rollup (`10/10` Residential + `BTP-01`–`BTP-08` Rig)",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "This rollup aggregates parametric CAD BOMs, CNC/laser DXF cut lists, printable STL counts, and conceptual "
        "safety-hardware commonality strictly for digital comparison and workshop planning (**zero invented pricing or currency**).",
        ">",
        "> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`",
        "> - `hardware_status: \"unmeasured\"` | `bench_measurements: []`",
        "",
        "## 1. Portfolio Fabrication Totals",
        "",
        f"- **Residential Bench Packs Included:** `{t['residential_pack_count']}/10` (`7` Tier A + `3` Tier B) + `1` Universal `BTP-01`–`BTP-08` Qualification Rig",
        f"- **Multi-Layer R2010 CNC/Laser DXF Plates:** **`{t['total_dxf_plate_count']}`** (`{t['machine_dxf_plate_count']}` machine plates + `{t['rig_dxf_plate_count']}` test-rig plates across `{t['unique_material_thickness_gauges']}` material/thickness gauges; `{t['shared_multi_machine_gauges']}` shared by `>= 2` packs)",
        f"- **PrusaSlicer-Verified Printable STLs (`<= 250 mm` bed):** **`{t['total_printable_stl_count']}`** (`{t['machine_printable_stl_count']}` machine STLs out of `{t['machine_printable_cad_part_count']}` printable-flagged CAD parts + `{t['rig_printable_stl_count']}` rig fixtures; oversized `> 250 mm` pads/liners stay excluded from desktop FDM bed export)",
        f"- **Total Modeled B-Rep Solids (10 Machines + Rig):** **`{t['total_modeled_solids_with_rig']}`**",
        "",
        "## 2. Per-Machine Fabrication Profile (`10/10` Residential + Universal Test Rig)",
        "",
        "| Pack | Tier / Track | B-Rep Solids | CNC/Laser DXFs | Printable STLs | Modeled COTS | Fastener Qty | Est. Mass (kg) | OH Moving Mass (kg) |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in [*rollup["machines"], rollup["btp_test_rig"]]:
        lines.append(
            f"| **{r['code']}** | {r['tier']} (`{r['track']}`) | `{r['total_parts']}` | "
            f"`{r['dxf_plate_count']}` | `{r['printable_stl_count']}` | `{r['cots_modeled_parts']}` | "
            f"`{r['fastener_schedule_qty']}` | `{r['total_mass_kg']:.2f}` | `{r['overhead_moving_mass_kg']:.3f}` |"
        )

    lines.extend(
        [
            "",
            "## 3. Shared Multi-Machine DXF Sheet & Plate Stock Gauges (`>= 2` Packs)",
            "",
            "Ordering or nesting common stock thicknesses minimizes setup waste if prototyping multiple concepts alongside the universal `BTP-RIG`:",
            "",
            "| Material | Thickness (mm) | Total Plates | Shared Across Packs |",
            "|---|---:|---:|---|",
        ]
    )
    for g in rollup["dxf_stock_gauges"]:
        if len(g["used_by"]) >= 2:
            lines.append(
                f"| `{g['material']}` | `{g['thickness_mm']:.1f}` | `{g['plate_count']}` | {', '.join(g['used_by'])} |"
            )

    lines.extend(
        [
            "",
            "### 3b. Total DXF Plates by Material Family",
            "",
            "| Material | Total DXF Plates |",
            "|---|---:|",
        ]
    )
    for mat, cnt in rollup["dxf_material_totals"].items():
        lines.append(f"| `{mat}` | `{cnt}` |")

    lines.extend(
        [
            "",
            "## 4. Shared Zero-Software Safety & Mechanical COTS Hardware Commonality",
            "",
            "| Hardware Family | Machine Count | Machines | Hardware Status |",
            "|---|---:|---|---|",
        ]
    )
    for fam in rollup["shared_safety_cots_commonality"]:
        m_str = ", ".join(fam["machines"]) if fam["machines"] else "None"
        lines.append(
            f"| {fam['label']} | `{fam['machine_count']}/10` | {m_str} | `{fam['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 5. Verification Command (Zero Third-Party Dependencies)",
            "",
            "```bash",
            "PYTHONPATH=src python3 -m diaper_machines.workshop_bom --check",
            "```",
            "",
        ]
    )
    rendered = "\n".join(lines)
    validate_no_host_paths(rendered, source="docs/WORKSHOP_FABRICATION_ROLLUP.md")
    validate_no_currency(rendered, source="docs/WORKSHOP_FABRICATION_ROLLUP.md")
    return rendered


def write_workshop_rollup(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    rollup = build_workshop_rollup(base)
    validate_workshop_rollup(rollup, root=base)
    write_json_clean(base / "machines" / "workshop-rollup.json", rollup)
    (base / "docs" / "WORKSHOP_FABRICATION_ROLLUP.md").write_text(
        render_workshop_rollup_markdown(rollup), encoding="utf-8"
    )
    return rollup


def check_workshop_rollup(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    json_p = base / "machines" / "workshop-rollup.json"
    md_p = base / "docs" / "WORKSHOP_FABRICATION_ROLLUP.md"
    for p in (json_p, md_p):
        if not p.is_file():
            raise FileNotFoundError(f"Missing {p}")
    data = loads_strict_json(json_p.read_text(encoding="utf-8"), source="machines/workshop-rollup.json")
    validate_workshop_rollup(data, root=base)
    actual_md = md_p.read_text(encoding="utf-8")
    if actual_md != render_workshop_rollup_markdown(data):
        raise SchemaValidationError("docs/WORKSHOP_FABRICATION_ROLLUP.md is out of sync with machines/workshop-rollup.json")
    return data


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Generate or verify cross-machine workshop fabrication rollup (stdlib only).")
    parser.add_argument("--write", action="store_true", help="Write machines/workshop-rollup.json & docs/WORKSHOP_FABRICATION_ROLLUP.md")
    parser.add_argument("--check", action="store_true", help="Verify committed workshop rollup & Markdown parity.")
    args = parser.parse_args(argv)
    if args.write and args.check:
        raise ValueError("Pass either --write or --check, not both")
    if args.write:
        res = write_workshop_rollup()
        t = res["totals"]
        print(
            f"[workshop_bom] Wrote machines/workshop-rollup.json & docs/WORKSHOP_FABRICATION_ROLLUP.md "
            f"(dxf={t['total_dxf_plate_count']}, stls={t['total_printable_stl_count']}, solids={t['total_modeled_solids_with_rig']})"
        )
        return 0
    if args.check:
        res = check_workshop_rollup()
        t = res["totals"]
        print(
            f"[workshop_bom] Verified workshop rollup "
            f"(packs={t['residential_pack_count']}+rig, dxf={t['total_dxf_plate_count']}, "
            f"stls={t['total_printable_stl_count']}, shared_gauges={t['shared_multi_machine_gauges']}, hardware=unmeasured)"
        )
        return 0
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
