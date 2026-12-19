#!/usr/bin/env python3
"""Generate the static interactive 3D browser gallery for all 14 machines (M01..M14).

Exports lightweight multi-phase GLB previews, keep-out envelope GLBs, orthographic
CAD engineering PNGs, and ``web/gallery-manifest.json`` so ``web/index.html`` works
identically via ``python3 -m http.server`` or static GitHub Pages hosting.

Status boundary: Personal hobby & AI-assisted parametric CAD concept studies
(simulation_only=True, physical_operation_authorized=False, manufacturing_release=False).
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

# Allow running directly as ``python3 scripts/build_gallery.py`` without editable install
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines import STATUS_BOUNDARY  # noqa: E402
from diaper_machines.core.collisions import (  # noqa: E402
    aabb_of_shape,
    bounds_dict,
    check_assembly_connectivity,
)
from diaper_machines.core.exports import ORTHO_VIEWS, render_orthographic_view  # noqa: E402
from diaper_machines.core.params import (  # noqa: E402
    AssemblyGraph,
    MachinePose,
    load_hardware_reference,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.core.pipeline import inspect_machine  # noqa: E402
from diaper_machines.core.registry import list_machine_ids  # noqa: E402

MACHINE_METADATA: dict[str, dict[str, str]] = {
    "m01": {
        "archetype": "normalized-catalog",
        "archetype_label": "Overhead Gantry",
        "short_name": "Gantry-Changer",
        "tagline": "Normalized full-bed 3-axis Cartesian gantry with dual-rail stiffness, magnetic breakaway wrist, and quick-release wipe-web cartridge.",
    },
    "m02": {
        "archetype": "portable-clamshell",
        "archetype_label": "Portable Clamshell",
        "short_name": "ChangePod",
        "tagline": "Portable clamshell tabletop pod with telescoping head extension leaf, locking lid stays, and a 3-link telescoping rear-track wipe arm.",
    },
    "m03": {
        "archetype": "normalized-catalog",
        "archetype_label": "Dual Bench Arms",
        "short_name": "RoboNanny Bench",
        "tagline": "Normalized stationary nursery bench with dual 5-DOF planar-plus-wrist arms, analytic IK, anti-collision clearance, and magnetic tool dock.",
    },
    "m04": {
        "archetype": "clean-sheet-non-humanoid",
        "archetype_label": "Geneva Rotary Indexer",
        "short_name": "Diaper Carousel",
        "tagline": "Commercial 4-station rotary table driven by a parametric 4-slot Geneva wheel + crescent locking cam (75% dwell) with radial sanitization baffles.",
    },
    "m05": {
        "archetype": "clean-sheet-non-humanoid",
        "archetype_label": "Wall-Mount Foldaway",
        "short_name": "WallMount Foldaway",
        "tagline": "Slim <= 165 mm stowed depth fold-down wall changer with SciPy-balanced dual gas struts, over-center stow detent, and stowed SCARA assist arm.",
    },
    "m06": {
        "archetype": "portable-clamshell",
        "archetype_label": "Portable Clamshell",
        "short_name": "TravelSuitcase",
        "tagline": "IATA carry-on hard-shell suitcase (<= 560 x 360 x 230 mm stowed) with folding telescoping legs, diagonal locking struts, and fold-out assist arm.",
    },
    "m07": {
        "archetype": "normalized-catalog",
        "archetype_label": "Multi-Bay Facility",
        "short_name": "MultiBay Station",
        "tagline": "Modular 2-to-4 bay commercial rack served by one shared overhead carriage with physical mechanical bay-door rail interlocks.",
    },
    "m08": {
        "archetype": "zero-electronics-mechanical",
        "archetype_label": "Zero-Electronics",
        "short_name": "Semi-Auto Mechanical",
        "tagline": "Zero-motor, zero-electronics foot-pedal changer with Grashof 4-bar linkage, machined clevis rod-ends, 16-tooth ratchet wipe web, bell-crank bolster, and drop chute.",
    },
    "m09": {
        "archetype": "normalized-catalog",
        "archetype_label": "Continuum Pod",
        "short_name": "NeoPod Continuum",
        "tagline": "Circular nursery pod with twin 3-tendon constant-curvature continuum arms, balanced canopy, and dual mechanical UV shutter interlocks.",
    },
    "m10": {
        "archetype": "normalized-catalog",
        "archetype_label": "Linear Conveyor Tunnel",
        "short_name": "Conveyor Tunnel",
        "tagline": "Modular 4-arch linear pallet-transfer roller tunnel with indexed cradle pallet, front perineal service arches, and mechanical safety-gate stop.",
    },
    "m11": {
        "archetype": "clean-sheet-non-humanoid",
        "archetype_label": "Clean-Sheet Flagship",
        "short_name": "Under-Bed 3-Cassette Shuttle",
        "tagline": "Clean-sheet flagship with 0 kg overhead moving mass, seamless open-aperture cradle, under-bed 3-cassette linear shuttle, and gravity retract.",
    },
    "m12": {
        "archetype": "clean-sheet-non-humanoid",
        "archetype_label": "Soft-Pneumatic + 5-Bar",
        "short_name": "Pneumatic Parallel Frame",
        "tagline": "Low-pressure (< 5 kPa relief) silicone hip-lift bladders paired with base-mounted 5-bar parallel linkage driving a < 150 g ultra-light head.",
    },
    "m13": {
        "archetype": "clean-sheet-non-humanoid",
        "archetype_label": "2-DOF Orbital C-Arm",
        "short_name": "Counterbalanced C-Arm",
        "tagline": "Single stationary pedestal bearing supporting a counterbalanced curved orbital rail (2 primary DOF) that passively swings clear on power loss.",
    },
    "m14": {
        "archetype": "zero-electronics-mechanical",
        "archetype_label": "Zero-Electronics",
        "short_name": "Mechanical Assist Cradle",
        "tagline": "Compact tabletop zero-electronics mechanical cradle with spring-loaded wrap-wings, foot-actuated wipe-web roller, and sealed drop chute.",
    },
}


def _extract_highlights(mid: str, report: dict[str, Any]) -> list[dict[str, str]]:
    """Produce concise, verified engineering highlights for the sidebar metrics card."""
    kin = report.get("kinematic_analysis", {})
    out: list[dict[str, str]] = []
    if mid == "m11":
        out.append({"label": "Overhead Moving Mass", "value": f"{kin.get('overhead_moving_mass_kg', 0.0):.2f} kg"})
        out.append({"label": "Passive Downward Retract", "value": f"{kin.get('net_passive_downward_retract_force_n', 0.0):.1f} N"})
        out.append({"label": "Shuttle Rail Deflection", "value": f"{kin.get('shuttle_rail_deflection_mm', 0.0):.3f} mm"})
        out.append({"label": "Apply Force Ceiling", "value": f"<= {kin.get('apply_stage_force_ceiling_n', 0.0):.1f} N"})
    elif mid == "m01":
        out.append({"label": "Bridge Rail Deflection", "value": f"{kin.get('euler_bernoulli_deflection_mm', 0.0):.3f} mm"})
        xr = kin.get("x_reserve_mm", {})
        out.append({"label": "X Travel Reserve", "value": f"{xr.get('left', 0.0):.0f} / {xr.get('right', 0.0):.0f} mm"})
    elif mid == "m08":
        fb = kin.get("four_bar_synthesis", {})
        out.append({"label": "Electronics / Motors", "value": "0 / 0 (purely mechanical)"})
        out.append({"label": "4-Bar Grashof", "value": str(fb.get("grashof", {}).get("is_grashof", False))})
        out.append({"label": "Min Transmission Angle", "value": f"{fb.get('min_transmission_angle_deg', 0.0):.1f} deg"})
    elif mid == "m05":
        gs = kin.get("gas_strut_balance", {})
        out.append({"label": "Stowed Wall Depth", "value": f"{kin.get('stowed_wall_depth_mm', 0.0):.1f} mm (<= 165)"})
        out.append({"label": "Max Handle Effort", "value": f"{gs.get('max_handle_effort_n', 0.0):.1f} N"})
        out.append({"label": "Over-Center Stow Detent", "value": "Verified" if gs.get("has_overcenter_stow_detent") else "No"})
    elif mid == "m04":
        gv = kin.get("geneva_indexer", {})
        out.append({"label": "Geneva Dwell Ratio", "value": f"{gv.get('dwell_ratio', 0.0) * 100:.0f}% (4-slot)"})
        out.append({"label": "Pin / Crescent Clearance", "value": f"{gv.get('pin_radial_clearance_mm', 0.0):.2f} / {gv.get('crescent_clearance_mm', 0.0):.2f} mm"})
        out.append({"label": "Isolated Stations", "value": f"{kin.get('station_count', 4)} (radial baffles)"})
    elif mid == "m12":
        pb = kin.get("five_bar_parallel", {})
        out.append({"label": "Bladder Relief Valve", "value": f"{kin.get('bladder_relief_pressure_kpa', 0.0):.1f} kPa (<= 5.0)"})
        out.append({"label": "Ultra-Light Head (B-Rep)", "value": f"{kin.get('ultra_light_head_brep_mass_g', 0.0):.1f} g (< 150 g)"})
        out.append({"label": "5-Bar Max Cond. Number", "value": f"{pb.get('max_jacobian_condition_number', 0.0):.2f}"})
    elif mid == "m13":
        cb = kin.get("counterbalance", {})
        t_rng = cb.get("net_gravity_torque_range_nm", [0.0, 0.0])
        out.append({"label": "Primary Actuated DOF", "value": f"{kin.get('primary_dof', 2)} (orbital + radial)"})
        out.append({"label": "Passive Rear Return", "value": "Verified" if cb.get("passive_rear_return_verified") else "No"})
        out.append({"label": "Net Gravity Torque", "value": f"{t_rng[0]:.1f} to {t_rng[1]:.1f} N·m"})
    elif mid == "m14":
        out.append({"label": "Electronics / Motors", "value": "0 / 0 (tabletop aid)"})
        out.append({"label": "Tabletop Height", "value": f"{kin.get('tabletop_height_mm', 0.0):.0f} mm"})
        out.append({"label": "Wrap-Wing Spring Limit", "value": f"{kin.get('wrap_wing_spring_force_n', 0.0):.1f} N (<= 12 N)"})
    elif mid == "m06":
        ss = kin.get("stowed_size_mm", [0, 0, 0])
        out.append({"label": "Stowed Carry-On Box", "value": f"{ss[0]:.0f} x {ss[1]:.0f} x {ss[2]:.0f} mm"})
        out.append({"label": "Deployed Floor Zmin", "value": f"{kin.get('deployed_zmin_mm', 0.0):.1f} mm (>= 0)"})
        out.append({"label": "Leg Strut Lock Angle", "value": f"{kin.get('leg_locking_strut_angle_deg', 0.0):.1f} deg"})
    elif mid == "m02":
        ss = kin.get("stowed_size_mm", [0, 0, 0])
        out.append({"label": "Stowed Pod Envelope", "value": f"{ss[0]:.0f} x {ss[1]:.0f} x {ss[2]:.0f} mm"})
        out.append({"label": "3-Link Telescoping Reach", "value": f"{kin.get('max_telescoping_arm_reach_mm', 0.0):.0f} mm (+{kin.get('reach_margin_mm', 0.0):.0f})"})
    elif mid == "m03":
        out.append({"label": "Analytic 5-DOF IK Err", "value": f"{kin.get('max_analytic_ik_residual_mm', 0.0):.5f} mm"})
        out.append({"label": "Min Arm-Arm Separation", "value": f"{kin.get('min_arm_to_arm_separation_mm', 0.0):.1f} mm"})
        out.append({"label": "Magnetic Dock Stations", "value": str(kin.get("magnetic_tool_dock_stations", 3))})
    elif mid == "m07":
        out.append({"label": "Modular Bay Count", "value": f"{kin.get('num_bays', 4)} bays (2–4 supported)"})
        out.append({"label": "Shared Rail Span / Defl.", "value": f"{kin.get('rack_width_mm', 0.0):.0f} mm / {kin.get('overhead_rail_deflection_mm', 0.0):.2f} mm"})
        out.append({"label": "Bay-Door Rail Interlock", "value": "Fail-closed mechanical"})
    elif mid == "m09":
        ca = kin.get("continuum_arms", {})
        gs = kin.get("canopy_gas_strut_balance", {})
        out.append({"label": "Continuum Min Bend R", "value": f"{ca.get('min_bend_radius_mm', 0.0):.1f} mm"})
        out.append({"label": "Canopy Handle Effort", "value": f"{gs.get('max_handle_effort_n', 0.0):.1f} N"})
        out.append({"label": "UV Shutter Interlocks", "value": "Canopy + 0 kg Weight"})
    elif mid == "m10":
        ax = kin.get("arch_positions_x_mm", [0.0, 0.0])
        span = (ax[-1] - ax[0]) if len(ax) >= 2 else 0.0
        out.append({"label": "Modular Station Arches", "value": str(kin.get("arch_count", 4))})
        out.append({"label": "Pallet Transfer Span", "value": f"{span:.0f} mm"})
        out.append({"label": "Gate & E-Stop Interlock", "value": "Mechanical pallet stop"})
    return out


def _select_phase_poses(builder: Any, params: Any, max_phases: int = 5) -> list[tuple[str, str, MachinePose]]:
    """Choose representative distinct poses across the machine's motion cycle."""
    phases = builder.motion_cycle(params)
    candidates: list[tuple[str, str, MachinePose]] = [
        (
            f"00_{phases[0].name}_start",
            f"Start — {phases[0].name.replace('_', ' ')}",
            MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose)),
        )
    ]
    for idx, ph in enumerate(phases):
        candidates.append(
            (
                f"{idx + 1:02d}_{ph.name}",
                ph.name.replace("_", " ").title(),
                MachinePose(phase=ph.name, t=1.0, dof_values=dict(ph.end_pose)),
            )
        )

    # Deduplicate consecutive identical poses while preserving start + distinct milestones
    deduped: list[tuple[str, str, MachinePose]] = []
    seen_dofs: list[dict[str, float]] = []
    for slug, label, pose in candidates:
        is_dup = any(
            d.keys() == pose.dof_values.keys()
            and all(abs(float(d[k]) - float(pose.dof_values[k])) < 1e-3 for k in d)
            for d in seen_dofs
        )
        if not is_dup:
            deduped.append((slug, label, pose))
            seen_dofs.append(dict(pose.dof_values))

    if len(deduped) <= max_phases:
        return deduped
    # Always keep first, last, and evenly spaced middle poses
    chosen_idx = sorted(
        {
            0,
            len(deduped) - 1,
            *[round(i * (len(deduped) - 1) / (max_phases - 1)) for i in range(max_phases)],
        }
    )
    return [deduped[i] for i in chosen_idx[:max_phases]]


def _export_glb(graph: AssemblyGraph, out_path: Path, *, include_keepout: bool, tolerance: float) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    assy = graph.to_cq_assembly(include_keepout_preview=include_keepout)
    assy.export(
        str(out_path),
        exportType="GLTF",
        tolerance=tolerance,
        angularTolerance=0.2,
    )


def _bom_rows(graph: AssemblyGraph, hw: dict[str, Any]) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    total_mass = 0.0
    moving_mass = 0.0
    printable_count = 0
    for part in graph.parts:
        vol = float(part.shape.Volume()) if (not part.shape.isNull() and part.shape.isValid()) else 0.0
        dens = material_density_kg_m3(part.material, hw)
        m_kg = float(part.mass_override_kg) if part.mass_override_kg is not None else (vol * 1e-9) * dens
        total_mass += m_kg
        if part.moving:
            moving_mass += m_kg
        is_print = bool(part.printable or part.category == "printable-study")
        if is_print:
            printable_count += 1
        rows.append(
            {
                "name": part.name,
                "subsystem": part.subsystem,
                "category": part.category,
                "material": part.material,
                "moving": part.moving,
                "printable": is_print,
                "volume_mm3": round(vol, 2),
                "est_mass_kg": round(m_kg, 4),
                "description": part.description,
            }
        )
    rows.sort(key=lambda r: (r["subsystem"], r["name"]))
    summary = {
        "part_count": len(rows),
        "printable_part_count": printable_count,
        "total_estimated_mass_kg": round(total_mass, 3),
        "moving_estimated_mass_kg": round(moving_mass, 3),
    }
    return rows, summary


def build_gallery(
    *,
    root: Path,
    out_dir: Path,
    machine_ids: list[str],
    tolerance: float = 0.25,
    max_phases: int = 5,
    max_samples: int = 16,
    merge_existing: bool = False,
) -> dict[str, Any]:
    hw = load_hardware_reference(root)
    assets_root = out_dir / "assets"
    assets_root.mkdir(parents=True, exist_ok=True)

    # Ensure vendored model-viewer is present under web/vendor/
    vendor_dir = out_dir / "vendor"
    if not (vendor_dir / "model-viewer.min.js").is_file():
        src_vendor = root / "cad-studies" / "m01-gantry" / "web" / "vendor"
        if src_vendor.is_dir():
            vendor_dir.mkdir(parents=True, exist_ok=True)
            for fname in ("LICENSE-model-viewer", "model-viewer.min.js", "source.json"):
                if (src_vendor / fname).is_file():
                    shutil.copy2(src_vendor / fname, vendor_dir / fname)

    entries: list[dict[str, Any]] = []
    for mid in machine_ids:
        t0 = time.time()
        builder, params, report = inspect_machine(mid, root=root, patch={"max_trajectory_samples": max_samples})
        m_dir = assets_root / mid
        m_dir.mkdir(parents=True, exist_ok=True)

        selected = _select_phase_poses(builder, params, max_phases=max_phases)
        # Nominal pose (phase 0 start)
        nom_slug, nom_label, nom_pose = selected[0]
        nom_graph = builder.build_assembly(params, nom_pose)
        conn = check_assembly_connectivity(nom_graph, max_gap_mm=2.5)
        nom_compound = nom_graph.to_compound()
        nom_bounds = bounds_dict(aabb_of_shape(nom_compound))

        # Pick default active phase index (deployed working pose for folding/clamshell machines so first impression is open & legible)
        default_phase_idx = 0
        if mid in ("m05", "m06", "m02") and len(selected) >= 2:
            # Prefer a swept/working deployed pose over an intermediate rise/fold pose
            sweep_idx = next(
                (
                    i
                    for i, (slug, _, pose) in enumerate(selected)
                    if any(tok in slug for tok in ("sweep", "clean_across", "clean_dry"))
                    or float(pose.dof_values.get("arm_yaw_deg", 0.0)) > 1.0
                ),
                min(2, len(selected) - 1),
            )
            default_phase_idx = sweep_idx

        # Render 4 orthographic views for the default display pose (deployed working silhouette for M05/M06/M02)
        view_graph = nom_graph if default_phase_idx == 0 else builder.build_assembly(params, selected[default_phase_idx][2])
        view_compound = view_graph.to_compound()
        view_bounds = bounds_dict(aabb_of_shape(view_compound))
        size_str = " x ".join(f"{v:.0f}" for v in view_bounds["size_mm"]) + " mm"

        views_rel: dict[str, str] = {}
        for vname, direction in ORTHO_VIEWS.items():
            svg_path = m_dir / f"{vname}.svg"
            png_path = render_orthographic_view(
                view_compound,
                direction,
                svg_path,
                title=f"{mid.upper()} — {vname} ({params.diaper_mode})",
                subtitle=f"Bounds: {size_str} | Parts: {len(view_graph.parts)} | Status: {report['status'].upper()}",
            )
            # Remove intermediate SVG to keep web/assets lean
            if svg_path.is_file():
                svg_path.unlink()
            views_rel[vname] = png_path.relative_to(out_dir).as_posix()

        # Export phase GLBs
        phase_records: list[dict[str, Any]] = []
        keepout_graph: AssemblyGraph | None = None
        keepout_label = nom_label
        keepout_dofs = {k: round(float(v), 3) for k, v in nom_pose.dof_values.items()}
        for idx, (slug, label, pose) in enumerate(selected):
            g = nom_graph if idx == 0 else builder.build_assembly(params, pose)
            if keepout_graph is None and g.keepout_zones:
                keepout_graph = g
                keepout_label = label
                keepout_dofs = {k: round(float(v), 3) for k, v in pose.dof_values.items()}
            glb_path = m_dir / f"phase_{idx:02d}.glb"
            _export_glb(g, glb_path, include_keepout=False, tolerance=tolerance)
            phase_records.append(
                {
                    "index": idx,
                    "slug": slug,
                    "label": label,
                    "phase": pose.phase,
                    "glb": glb_path.relative_to(out_dir).as_posix(),
                    "dof_values": {k: round(float(v), 3) for k, v in pose.dof_values.items()},
                }
            )

        # Prefer the default display pose (or first working phase) with keep-out volumes visible for keepout.glb
        preferred_ko_order = [selected[default_phase_idx]] + list(selected[1:])
        for _, label, pose in preferred_ko_order:
            g_cand = builder.build_assembly(params, pose)
            if g_cand.keepout_zones:
                keepout_graph = g_cand
                keepout_label = label
                keepout_dofs = {k: round(float(v), 3) for k, v in pose.dof_values.items()}
                break
        if keepout_graph is None:
            keepout_graph = nom_graph

        keepout_glb = m_dir / "keepout.glb"
        _export_glb(keepout_graph, keepout_glb, include_keepout=True, tolerance=tolerance)

        bom_rows, bom_summary = _bom_rows(nom_graph, hw)
        meta = MACHINE_METADATA.get(
            mid,
            {
                "archetype": "normalized-catalog",
                "archetype_label": "Concept Machine",
                "short_name": builder.display_name,
                "tagline": builder.display_name,
            },
        )
        mj = report["mjcf_interface"]
        traj = report["trajectory"]
        worst_ko = traj.get("worst_keepout_clearances", [])
        min_ko_margin = min(
            (float(k["min_clearance_mm"]) - float(k["required_mm"]) for k in worst_ko),
            default=0.0,
        )

        entries.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "display_name": builder.display_name,
                "short_name": meta["short_name"],
                "archetype": meta["archetype"],
                "archetype_label": meta["archetype_label"],
                "tagline": meta["tagline"],
                "status": report["status"],
                "diaper_mode": params.diaper_mode,
                "supported_diaper_modes": list(builder.diaper_modes),
                "connectivity_components": conn["component_count"],
                "floor_clip_count": len(conn["floor_clips"]),
                "bounds_mm": view_bounds,
                "nominal_bounds_mm": nom_bounds,
                "mass_summary": {
                    **bom_summary,
                    "overhead_moving_mass_kg": mj["overhead_moving_mass_kg"],
                    "mjcf_total_estimated_mass_kg": mj["total_estimated_mass_kg"],
                },
                "dof": {
                    "active_dof": mj["active_dof"],
                    "manual_dof": mj["manual_dof"],
                    "joint_count": mj["joint_count"],
                    "actuator_count": mj["actuator_count"],
                },
                "keepout": {
                    "samples_evaluated": traj["samples_evaluated"],
                    "min_moving_clearance_mm": traj["min_moving_clearance_mm"],
                    "min_keepout_margin_mm": round(min_ko_margin, 2),
                    "worst_clearances": worst_ko,
                },
                "passive_safety_features": mj["passive_safety_features"],
                "kinematic_highlights": _extract_highlights(mid, report),
                "default_phase_index": default_phase_idx,
                "phases": phase_records,
                "assets": {
                    "default_glb": phase_records[default_phase_idx]["glb"],
                    "keepout_glb": keepout_glb.relative_to(out_dir).as_posix(),
                    "keepout_phase_label": keepout_label,
                    "keepout_dof_values": keepout_dofs,
                    "views": views_rel,
                },
                "bom": bom_rows,
            }
        )
        print(
            f"[gallery] {mid.upper()} status={report['status']} phases={len(phase_records)} "
            f"parts={bom_summary['part_count']} conn={conn['component_count']} ({time.time() - t0:.1f}s)",
            flush=True,
        )

    manifest_path = out_dir / "gallery-manifest.json"
    final_entries = entries
    if merge_existing and manifest_path.is_file():
        existing_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        merged_by_id: dict[str, dict[str, Any]] = {
            m["machine_id"]: m for m in existing_manifest.get("machines", [])
        }
        for entry in entries:
            merged_by_id[entry["machine_id"]] = entry
        final_entries = [merged_by_id[k] for k in sorted(merged_by_id)]

    manifest = {
        "schema_version": 1,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "status_boundary": dict(STATUS_BOUNDARY),
        "machine_count": len(final_entries),
        "machines": final_entries,
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"[gallery] Wrote {manifest_path} ({len(final_entries)} machines)", flush=True)
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description="Build interactive 3D browser gallery assets & manifest for M01..M14.")
    parser.add_argument("--machines", nargs="*", default=None, help="Subset of machine IDs (default: all 14)")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory (default: <repo>/web)")
    parser.add_argument("--tolerance", type=float, default=0.25, help="GLB mesh tessellation tolerance in mm")
    parser.add_argument("--max-phases", type=int, default=5, help="Max motion phases exported per machine")
    parser.add_argument("--max-samples", type=int, default=16, help="Adaptive trajectory sample budget per machine")
    args = parser.parse_args()

    root = project_root()
    out_dir = args.out_dir or (root / "web")
    mids = [m.lower() for m in args.machines] if args.machines else list_machine_ids()
    build_gallery(
        root=root,
        out_dir=out_dir,
        machine_ids=mids,
        tolerance=args.tolerance,
        max_phases=args.max_phases,
        max_samples=args.max_samples,
        merge_existing=bool(args.machines),
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
