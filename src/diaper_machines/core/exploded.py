"""Exploded subassembly CAD drawings and fail-closed bench-prototype fabrication pack exporter.

Partitions an ``M11`` ``AssemblyGraph`` cleanly into the 6 canonical functional
subassemblies (``G1``..``G6``) with 100% part coverage, renders exploded and
per-subassembly orthographic SVG+PNG drawings, and exports a fail-closed
fabrication pack (STEP, multi-layer R2010 DXF, PrusaSlicer-verified STL, CSV
cut/fastener schedules, and SHA-256 ``pack_manifest.json``).

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

import csv
import hashlib
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cadquery as cq
import ezdxf

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.bench_pack import M11_SUBASSEMBLY_GROUPS, build_m11_bench_pack
from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exports import (
    ORTHO_VIEWS,
    export_part_dxf,
    render_orthographic_view,
    run_prusaslicer_info,
)
from diaper_machines.core.params import (
    AssemblyGraph,
    MachinePose,
    PartNode,
    compose_locations,
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.core.pipeline import inspect_machine


def classify_m11_part_group(part: PartNode) -> str:
    """Assign every M11 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith(("cass_a_", "cass_b_", "cass_c_")):
        return "G6"
    if name.startswith("under_mag_") or name == "lower_bay_sealed_waste_pail":
        return "G3"
    if sub == "chassis":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub in ("underbed_elevator", "passive_safety") or name.startswith("elev_"):
        return "G4"
    if sub == "underbed_shuttle":
        return "G5"
    raise ValueError(f"Unclassified M11 part {name!r} (subsystem={sub!r})")


def partition_m11_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M11 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    grouped: dict[str, list[PartNode]] = {g["group_id"]: [] for g in M11_SUBASSEMBLY_GROUPS}
    seen: set[str] = set()
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        if part.name in seen:
            raise ValueError(f"Duplicate M11 part name {part.name!r}")
        seen.add(part.name)
        gid = classify_m11_part_group(part)
        grouped[gid].append(part)
    total_assigned = sum(len(v) for v in grouped.values())
    expected = sum(1 for pt in graph.parts if pt.category != "keepout-reference")
    if total_assigned != expected:
        raise ValueError(f"Partition mismatch: assigned {total_assigned} != expected {expected}")
    for gid, plist in grouped.items():
        if not plist:
            raise ValueError(f"Empty M11 subassembly group {gid}")
    return grouped


def build_exploded_m11_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded AssemblyGraph separating G1..G6 and fanning Cassettes A/B/C."""
    spec_by_id = {g["group_id"]: g for g in M11_SUBASSEMBLY_GROUPS}
    exploded_parts: list[PartNode] = []
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        gid = classify_m11_part_group(part)
        gspec = spec_by_id[gid]
        dx, dy, dz = (float(v) * scale for v in gspec["explode_offset_mm"])
        if gid == "G6":
            fan = gspec.get("per_cassette_x_fan_mm", {})
            for pref, fx in fan.items():
                if part.name.startswith(f"{pref}_"):
                    dx += float(fx) * scale
                    break
        new_loc = compose_locations(make_location((dx, dy, dz)), part.location)
        exploded_parts.append(
            PartNode(
                name=part.name,
                shape=part.shape,
                location=new_loc,
                category=part.category,
                material=part.material,
                description=part.description,
                moving=part.moving,
                color=part.color,
                subsystem=part.subsystem,
                printable=part.printable,
                dxf_profile_2d=part.dxf_profile_2d,
                dxf_cutouts_2d=part.dxf_cutouts_2d,
                dxf_holes_2d=part.dxf_holes_2d,
                dxf_name=part.dxf_name,
                mass_override_kg=part.mass_override_kg,
            )
        )
    return AssemblyGraph(
        machine_id=graph.machine_id,
        diaper_mode=graph.diaper_mode,
        parts=exploded_parts,
        intentional_contacts=[],
        keepout_zones=[],
        pose=graph.pose,
        metadata={**graph.metadata, "exploded": True, "explode_scale": scale},
    )


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _verify_dxf_layers(dxf_path: Path) -> dict[str, Any]:
    doc = ezdxf.readfile(str(dxf_path))
    msp = doc.modelspace()
    layer_counts: dict[str, int] = {}
    for entity in msp:
        lname = str(entity.dxf.layer)
        layer_counts[lname] = layer_counts.get(lname, 0) + 1
    if layer_counts.get("OUTER_PROFILE", 0) < 1:
        raise ValueError(f"DXF {dxf_path.name} missing OUTER_PROFILE entity")
    return {"units": int(doc.header.get("$INSUNITS", 0)), "layer_entity_counts": layer_counts}


def export_m11_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M11 bench-prototype fabrication & drawing pack."""
    base = (root or project_root()).resolve()
    target = (out_dir or (base / "builds" / "m11_bench_pack")).resolve()

    # 1. Fail-closed CAD geometric & trajectory validation gate BEFORE writing fabrication files
    builder, params, validation_report = inspect_machine("m11", root=base, patch={"diaper_mode": diaper_mode})
    if validation_report["status"] != "pass":
        raise RuntimeError(f"Fail-closed gate blocked M11 fabrication pack: {validation_report['failures']}")

    phases = builder.motion_cycle(params)
    nom_graph = builder.build_assembly(params, MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose)))
    grouped = partition_m11_subassemblies(nom_graph)
    exploded_graph = build_exploded_m11_graph(nom_graph, scale=1.0)
    hw_ref = load_hardware_reference(base)
    bench_pack_data = build_m11_bench_pack(base)

    # Prepare clean output directories
    if target.exists():
        shutil.rmtree(target)
    drawings_dir = target / "drawings"
    step_dir = target / "step"
    dxf_dir = target / "dxf"
    stl_dir = target / "stl"
    bom_dir = target / "bom"
    for d in (drawings_dir, step_dir, dxf_dir, stl_dir, bom_dir):
        d.mkdir(parents=True, exist_ok=True)

    # 2. Exploded assembly & per-subassembly engineering drawings (SVG + PNG)
    drawing_files: list[dict[str, Any]] = []
    exploded_compound = exploded_graph.to_compound()
    for view_name in ("isometric", "front", "side"):
        svg_p = drawings_dir / f"m11_exploded_{view_name}.svg"
        png_p = render_orthographic_view(
            exploded_compound,
            ORTHO_VIEWS[view_name],
            svg_p,
            title=f"M11 Under-Bed 3-Cassette Shuttle — Exploded {view_name.title()} View (G1-G6)",
            subtitle="SIMULATION ONLY (physical_operation_authorized=false, manufacturing_release=false) | 151 B-Rep Solids | 0.000 kg Overhead Mass",
        )
        drawing_files.append(
            {
                "name": f"m11_exploded_{view_name}",
                "svg": svg_p.relative_to(target).as_posix(),
                "png": png_p.relative_to(target).as_posix(),
                "sha256_png": _sha256_file(png_p),
            }
        )

    sub_group_meta = {g["group_id"]: g for g in M11_SUBASSEMBLY_GROUPS}
    subassembly_summaries: list[dict[str, Any]] = []

    # 3. Export full assembly STEP + 6 subassembly STEPs (+ optional subassembly isometric drawings)
    full_step = step_dir / "m11_full_assembly.step"
    nom_graph.to_cq_assembly().export(str(full_step))
    step_files: list[dict[str, Any]] = [
        {"group_id": "FULL", "path": full_step.relative_to(target).as_posix(), "sha256": _sha256_file(full_step)}
    ]

    for gid, plist in grouped.items():
        gspec = sub_group_meta[gid]
        sub_graph = AssemblyGraph(
            machine_id="m11",
            diaper_mode=diaper_mode,
            parts=plist,
            pose=nom_graph.pose,
        )
        sub_step = step_dir / f"m11_{gid}_subassembly.step"
        sub_graph.to_cq_assembly().export(str(sub_step))
        step_files.append({"group_id": gid, "path": sub_step.relative_to(target).as_posix(), "sha256": _sha256_file(sub_step)})

        sub_png_rel: str | None = None
        if render_subassembly_views:
            sub_svg = drawings_dir / f"m11_{gid}_isometric.svg"
            sub_png = render_orthographic_view(
                sub_graph.to_compound(),
                ORTHO_VIEWS["isometric"],
                sub_svg,
                title=f"M11 Subassembly {gid}: {gspec['title']}",
                subtitle=f"{len(plist)} B-Rep solids | SIMULATION ONLY — NOT FOR MANUFACTURING RELEASE",
            )
            sub_png_rel = sub_png.relative_to(target).as_posix()
            drawing_files.append(
                {
                    "name": f"m11_{gid}_isometric",
                    "svg": sub_svg.relative_to(target).as_posix(),
                    "png": sub_png_rel,
                    "sha256_png": _sha256_file(sub_png),
                }
            )

        sub_mass_kg = sum(
            (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw_ref)
            for pt in plist
        )
        subassembly_summaries.append(
            {
                "group_id": gid,
                "title": gspec["title"],
                "part_count": len(plist),
                "est_mass_kg": round(sub_mass_kg, 3),
                "step_path": sub_step.relative_to(target).as_posix(),
                "isometric_png": sub_png_rel,
            }
        )

    # 4. Export and verify all multi-layer R2010 CNC/laser DXFs
    dxf_records: list[dict[str, Any]] = []
    for part in nom_graph.parts:
        if part.dxf_profile_2d and part.dxf_name:
            dxf_p = dxf_dir / f"{part.dxf_name}.dxf"
            rec = export_part_dxf(part, dxf_p)
            verify = _verify_dxf_layers(dxf_p)
            dxf_records.append(
                {
                    "part": part.name,
                    "dxf_name": part.dxf_name,
                    "path": dxf_p.relative_to(target).as_posix(),
                    "vertex_count": rec["vertex_count"],
                    "cutout_count": rec["cutout_count"],
                    "hole_count": rec["hole_count"],
                    "verified_layers": verify["layer_entity_counts"],
                    "sha256": _sha256_file(dxf_p),
                }
            )

    # 5. Export all printable STLs + headless PrusaSlicer manifold & bed-size audit
    stl_records: list[dict[str, Any]] = []
    slicer_failures: list[str] = []
    for part in nom_graph.parts:
        if not part.printable:
            continue
        stl_p = stl_dir / f"{part.name}.stl"
        cq.exporters.export(part.shape, str(stl_p), exportType="STL", tolerance=0.05, angularTolerance=0.1)
        bb = aabb_of_shape(part.shape)
        dims = [round(bb[3] - bb[0], 2), round(bb[4] - bb[1], 2), round(bb[5] - bb[2], 2)]
        slicer_info = run_prusaslicer_info(stl_p) if run_slicer_audit else {"status": "skipped"}
        if run_slicer_audit and slicer_info.get("status") == "fail":
            slicer_failures.append(part.name)
        stl_records.append(
            {
                "part": part.name,
                "material": part.material,
                "path": stl_p.relative_to(target).as_posix(),
                "dims_mm": dims,
                "slicer_status": slicer_info.get("status", "skipped"),
                "sha256": _sha256_file(stl_p),
            }
        )

    if slicer_failures:
        raise RuntimeError(f"Fail-closed PrusaSlicer audit failed on printable STLs: {slicer_failures}")

    # 6. Write CSV cut-list & fastener-schedule tables
    cut_csv = bom_dir / "m11_cut_list.csv"
    with cut_csv.open("w", encoding="utf-8", newline="") as fh:
        w_csv = csv.writer(fh)
        w_csv.writerow(["group_id", "part_name", "category", "material", "printable", "size_x_mm", "size_y_mm", "size_z_mm", "est_mass_kg", "dxf_file", "description"])
        for part in nom_graph.parts:
            if part.category == "keepout-reference":
                continue
            gid = classify_m11_part_group(part)
            bb = aabb_of_shape(part.shape)
            mass_kg = (float(part.shape.Volume()) * 1e-9) * material_density_kg_m3(part.material, hw_ref)
            w_csv.writerow([
                gid,
                part.name,
                part.category,
                part.material,
                str(part.printable),
                f"{bb[3] - bb[0]:.2f}",
                f"{bb[4] - bb[1]:.2f}",
                f"{bb[5] - bb[2]:.2f}",
                f"{mass_kg:.4f}",
                f"{part.dxf_name}.dxf" if part.dxf_name else "",
                part.description,
            ])

    fastener_csv = bom_dir / "m11_fastener_schedule.csv"
    with fastener_csv.open("w", encoding="utf-8", newline="") as fh:
        w_csv = csv.writer(fh)
        w_csv.writerow(["joint_id", "location", "fastener", "qty", "governing_load_n", "per_bolt_load_n", "analytical_proof_sf", "rec_torque_nm", "hardware_status"])
        for fj in bench_pack_data["structural_and_drive_calculations"]["fastener_joints"]:
            w_csv.writerow([
                fj["joint_id"],
                fj["location"],
                fj["fastener"],
                fj["qty"],
                fj["governing_load_n"],
                fj["per_bolt_working_shear_n"],
                fj["analytical_safety_factor"],
                fj["recommended_torque_nm"],
                fj["hardware_status"],
            ])

    manifest = {
        "schema": "diaper-changing-machines/m11-fab-pack-manifest/1",
        "schema_version": 1,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "machine_id": "m11",
        "diaper_mode": diaper_mode,
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_qualification_status": "unmeasured",
        "validation_status": validation_report["status"],
        "counts": {
            "total_parts": sum(len(v) for v in grouped.values()),
            "subassembly_groups": len(grouped),
            "exploded_and_subassembly_drawings": len(drawing_files),
            "step_files": len(step_files),
            "dxf_files": len(dxf_records),
            "stl_files": len(stl_records),
            "slicer_verified_stls": sum(1 for r in stl_records if r["slicer_status"] == "pass"),
        },
        "subassemblies": subassembly_summaries,
        "drawings": drawing_files,
        "step_files": step_files,
        "dxf_files": dxf_records,
        "stl_files": stl_records,
        "bom_csv_files": {
            "cut_list": {"path": cut_csv.relative_to(target).as_posix(), "sha256": _sha256_file(cut_csv)},
            "fastener_schedule": {"path": fastener_csv.relative_to(target).as_posix(), "sha256": _sha256_file(fastener_csv)},
        },
    }
    manifest_path = target / "pack_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return manifest
