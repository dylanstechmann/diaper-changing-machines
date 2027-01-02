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
from diaper_machines.ledger import (  # noqa: E402
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
)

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
        "tagline": "IATA carry-on hard-shell suitcase (<= 560 x 360 x 230 mm, 12.4 kg) with -14 deg splayed legs, fold-out Y-stabilizer outriggers, slotted bed wings, and corner wipe arm.",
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
        "tagline": "Low-pressure (< 5 kPa relief) silicone hip-lift bladders paired with rear hollow 6061-T6 torque tubes driving a base-mounted 5-bar parallel linkage and 73 g breakaway head.",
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


def _select_phase_poses(builder: Any, params: Any, max_phases: int = 5) -> list[tuple[str, str, Any]]:
    """Choose representative distinct poses across the machine's motion cycle."""
    from diaper_machines.core.params import MachinePose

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


def _export_glb(graph: Any, out_path: Path, *, include_keepout: bool, tolerance: float) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    assy = graph.to_cq_assembly(include_keepout_preview=include_keepout)
    assy.export(
        str(out_path),
        exportType="GLTF",
        tolerance=tolerance,
        angularTolerance=0.2,
    )


def _pose_dof_key(dof_values: dict[str, Any]) -> tuple[tuple[str, float], ...]:
    """Canonical rounded DOF-value signature for safe phase AssemblyGraph caching."""
    return tuple(sorted((str(k), round(float(v), 4)) for k, v in (dof_values or {}).items()))


def _export_exploded_glb(
    mid: str,
    builder: Any,
    params: Any,
    m_dir: Path,
    *,
    root: Path,
    tolerance: float,
    cached_graphs: dict[tuple[tuple[str, float], ...], Any] | None = None,
) -> Path | None:
    """Export interactive G1–G6 exploded 3D GLB and ensure bench-pack PNGs exist even on clean checkouts."""
    from diaper_machines.core.exploded import EXPLODED_PACK_SPECS
    from diaper_machines.core.exports import ORTHO_VIEWS, render_orthographic_view
    from diaper_machines.core.params import AssemblyGraph, MachinePose

    spec = EXPLODED_PACK_SPECS.get(mid)
    if spec is None:
        return None
    explode_fn = spec["explode_fn"]
    partition_fn = spec["partition_fn"]
    groups_spec = spec["groups_spec"]
    phase_idx = int(spec["nominal_phase_idx"])

    phases = builder.motion_cycle(params)
    idx_clamped = min(phase_idx, len(phases) - 1)
    ph = phases[idx_clamped]
    base_pose = MachinePose(phase=ph.name, t=0.0, dof_values=dict(ph.start_pose))
    pose_key = _pose_dof_key(base_pose.dof_values)
    if cached_graphs is not None and pose_key in cached_graphs:
        base_graph = cached_graphs[pose_key]
    else:
        base_graph = builder.build_assembly(params, base_pose)
    exploded_graph = explode_fn(base_graph, scale=1.0)
    out_path = m_dir / "exploded.glb"
    _export_glb(exploded_graph, out_path, include_keepout=False, tolerance=tolerance)

    # Ensure all 3 exploded views + 6 subassembly G1..G6 PNGs exist in web/assets/<mid>/
    # even on clean checkouts (such as GitHub Pages CI) where builds/<mid>_bench_pack/ is absent.
    drawings_src = root / "builds" / f"{mid}_bench_pack" / "drawings"
    exploded_compound: Any | None = None
    for vname in ("isometric", "front", "side"):
        dst_png = m_dir / f"exploded_{vname}.png"
        src_png = drawings_src / f"{mid}_exploded_{vname}.png"
        if src_png.is_file():
            shutil.copy2(src_png, dst_png)
        else:
            if exploded_compound is None:
                exploded_compound = exploded_graph.to_compound()
            svg_p = m_dir / f"exploded_{vname}.svg"
            render_orthographic_view(
                exploded_compound,
                ORTHO_VIEWS[vname],
                svg_p,
                title=f"{mid.upper()} Exploded (G1-G6) - {vname}",
                subtitle="SIMULATION ONLY - NOT FOR MANUFACTURING RELEASE",
            )
            if svg_p.is_file():
                svg_p.unlink()

    grouped: dict[str, list[Any]] | None = None
    group_titles = {g["group_id"]: g["title"] for g in groups_spec}
    for gid in ("G1", "G2", "G3", "G4", "G5", "G6"):
        dst_png = m_dir / f"{gid}_isometric.png"
        src_png = drawings_src / f"{mid}_{gid}_isometric.png"
        if src_png.is_file():
            shutil.copy2(src_png, dst_png)
        else:
            if grouped is None:
                grouped = partition_fn(base_graph)
            plist = grouped.get(gid) or []
            if plist:
                sub_graph = AssemblyGraph(
                    machine_id=mid,
                    diaper_mode=base_graph.diaper_mode,
                    parts=plist,
                    pose=base_graph.pose,
                )
                svg_p = m_dir / f"{gid}_isometric.svg"
                render_orthographic_view(
                    sub_graph.to_compound(),
                    ORTHO_VIEWS["isometric"],
                    svg_p,
                    title=f"{mid.upper()} {gid}: {group_titles.get(gid, gid)}",
                    subtitle=f"{len(plist)} B-Rep solids | SIMULATION ONLY",
                )
                if svg_p.is_file():
                    svg_p.unlink()

    from diaper_machines.core.frame_fea import run_machine_frame_fea
    from diaper_machines.core.sheet_nesting import run_machine_sheet_nesting

    run_machine_sheet_nesting(mid, root=root, export_svg_path=m_dir / "sheet_nesting.svg", graph=base_graph)
    run_machine_frame_fea(mid, root=root, export_svg_path=m_dir / "frame_fea.svg")

    return out_path


def _export_test_rig_assets(root: Path, out_dir: Path, *, tolerance: float = 0.25) -> dict[str, Any]:
    """Export interactive assembled & exploded (R1-R6) 3D GLBs and drawings for the BTP-01..08 test rig."""
    from diaper_machines.core.exports import ORTHO_VIEWS, render_orthographic_view
    from diaper_machines.test_rig.btp_rig_cad import (
        build_btp_test_rig,
        build_exploded_btp_rig_graph,
        load_btp_rig_params,
    )

    rig_dir = out_dir / "assets" / "test_rig"
    rig_dir.mkdir(parents=True, exist_ok=True)
    params = load_btp_rig_params(root)
    nom_graph = build_btp_test_rig(params)
    exp_graph = build_exploded_btp_rig_graph(nom_graph, scale=1.0)

    asm_glb = rig_dir / "rig_assembled.glb"
    exp_glb = rig_dir / "rig_exploded.glb"
    _export_glb(nom_graph, asm_glb, include_keepout=False, tolerance=tolerance)
    _export_glb(exp_graph, exp_glb, include_keepout=False, tolerance=tolerance)

    # Mirror pre-built drawings when present, otherwise render isometric & exploded previews directly
    drawings_src = root / "builds" / "btp_test_rig" / "drawings"
    view_map = {
        "isometric": "btp_rig_isometric.png",
        "exploded_isometric": "btp_rig_exploded_isometric.png",
        "exploded_front": "btp_rig_exploded_front.png",
        "exploded_side": "btp_rig_exploded_side.png",
    }
    views_rel: dict[str, str] = {}
    for key, src_name in view_map.items():
        dst = rig_dir / f"{key}.png"
        src = drawings_src / src_name
        if src.is_file():
            shutil.copy2(src, dst)
        else:
            comp = nom_graph.to_compound() if key == "isometric" else exp_graph.to_compound()
            vdir = ORTHO_VIEWS["isometric"] if "isometric" in key else ORTHO_VIEWS[key.replace("exploded_", "")]
            svg_p = rig_dir / f"{key}.svg"
            render_orthographic_view(comp, vdir, svg_p, title=f"BTP-01..08 Test Rig — {key.replace('_', ' ').title()}", subtitle="SIMULATION ONLY")
            if svg_p.is_file():
                svg_p.unlink()
        views_rel[key] = dst.relative_to(out_dir).as_posix()

    from diaper_machines.core.sheet_nesting import run_machine_sheet_nesting

    nest_svg = rig_dir / "sheet_nesting.svg"
    run_machine_sheet_nesting("btp_test_rig", root=root, export_svg_path=nest_svg, graph=nom_graph)

    return {
        "assembled_glb": asm_glb.relative_to(out_dir).as_posix(),
        "exploded_glb": exp_glb.relative_to(out_dir).as_posix(),
        "sheet_nesting_svg": nest_svg.relative_to(out_dir).as_posix(),
        "views": views_rel,
    }


def _bom_rows(graph: Any, hw: dict[str, Any]) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    from diaper_machines.core.params import material_density_kg_m3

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


def _extract_safety_screenings(loads: dict[str, Any]) -> list[dict[str, Any]]:
    """Harvest REJECTED vs. RECOMMENDED analytical safety screening options from any Tier A bench pack."""
    screenings: list[dict[str, Any]] = []
    for section_key, section_val in loads.items():
        if not isinstance(section_val, dict):
            continue
        for sub_key, sub_val in section_val.items():
            if not (sub_key.endswith("_options") and isinstance(sub_val, dict)):
                continue
            category_label = section_key.replace("_", " ").title()
            for opt_id, opt in sub_val.items():
                if not isinstance(opt, dict):
                    continue
                verdict = str(opt.get("verdict", "")).strip()
                up = verdict.upper()
                if "REJECTED" in up or "UNSAFE" in up:
                    status = "rejected"
                elif "RECOMMENDED" in up:
                    status = "recommended"
                else:
                    status = "candidate"
                metrics = {
                    k: v
                    for k, v in opt.items()
                    if k != "verdict" and isinstance(v, (int, float, bool, str))
                }
                screenings.append(
                    {
                        "category": category_label,
                        "option_id": opt_id,
                        "status": status,
                        "verdict": verdict,
                        "metrics": metrics,
                    }
                )
    return screenings


def _load_bench_pack_summary(root: Path, mid: str, out_dir: Path) -> dict[str, Any] | None:
    pack_path = root / "machines" / mid / "bench-prototype-pack.json"
    if not pack_path.is_file():
        return None
    pack = loads_strict_json(pack_path.read_text(encoding="utf-8"), source=f"machines/{mid}/bench-prototype-pack.json")

    # Mirror local exploded drawings into gitignored web/assets/<mid>/ when available
    drawings_src = root / "builds" / f"{mid}_bench_pack" / "drawings"
    m_assets_dir = out_dir / "assets" / mid
    exploded_views: dict[str, str] = {}
    for vname in ("isometric", "front", "side"):
        rel = f"assets/{mid}/exploded_{vname}.png"
        exploded_views[vname] = rel
        src_png = drawings_src / f"{mid}_exploded_{vname}.png"
        if src_png.is_file():
            m_assets_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src_png, m_assets_dir / f"exploded_{vname}.png")

    subassembly_views: dict[str, str] = {}
    for gid in ("G1", "G2", "G3", "G4", "G5", "G6"):
        rel = f"assets/{mid}/{gid}_isometric.png"
        subassembly_views[gid] = rel
        src_png = drawings_src / f"{mid}_{gid}_isometric.png"
        if src_png.is_file():
            m_assets_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src_png, m_assets_dir / f"{gid}_isometric.png")

    loads = pack.get("structural_and_drive_calculations", {})
    return {
        "has_bench_pack": True,
        "code": pack["code"],
        "doc_path": f"docs/{pack['code']}_BENCH_PROTOTYPE.md",
        "json_path": f"machines/{mid}/bench-prototype-pack.json",
        "reconciled_bom_snapshot": pack["reconciled_bom_snapshot"],
        "subassembly_groups": [
            {
                "group_id": g["group_id"],
                "title": g["title"],
                "explode_offset_mm": g["explode_offset_mm"],
                "notes": g["notes"],
            }
            for g in pack["subassembly_groups"]
        ],
        "dxf_plate_count": len(pack["dxf_plate_catalog"]),
        "dxf_plate_catalog": pack["dxf_plate_catalog"],
        "tolerance_stackups": [
            {
                "stack_id": ts["stack_id"],
                "title": ts["title"],
                "nominal_mm": ts["nominal_mm"],
                "wc_range_mm": ts["wc_range_mm"],
                "rss_range_mm": ts["rss_range_mm"],
                "min_acceptable_mm": ts["min_acceptable_mm"],
                "max_acceptable_mm": ts["max_acceptable_mm"],
                "analytical_status": ts["analytical_status"],
                "design_mitigation": ts["design_mitigation"],
            }
            for ts in pack["tolerance_stackups"]
        ],
        "safety_screenings": _extract_safety_screenings(loads),
        "fastener_joints": loads.get("fastener_joints", []),
        "bench_test_protocol": [
            {
                "test_id": btp["test_id"],
                "title": btp["title"],
                "maps_to_protective_function": btp["maps_to_protective_function"],
                "hardware_status": btp["hardware_status"],
                "bench_measurements": btp["bench_measurements"],
                "acceptance_criteria": btp["acceptance_criteria"],
            }
            for btp in pack["bench_test_protocol"]
        ],
        "exploded_views": exploded_views,
        "subassembly_views": subassembly_views,
    }


def _load_safety_wiring_and_test_rig_summary(root: Path, out_dir: Path) -> dict[str, Any] | None:
    """Load all 10 residential bench-pack hardware safety wiring netlists, SVG paths, and BTP-01..08 rig summary (stdlib only)."""
    rig_path = root / "machines" / "btp-test-rig-summary.json"
    if not rig_path.is_file():
        return None
    rig_summary = loads_strict_json(rig_path.read_text(encoding="utf-8"), source="machines/btp-test-rig-summary.json")

    # Mirror local rig drawings into gitignored web/assets/test_rig/ when present
    drawings_src = root / "builds" / "btp_test_rig" / "drawings"
    rig_assets_dir = out_dir / "assets" / "test_rig"
    views_rel: dict[str, str] = {}
    for key, src_name in (
        ("isometric", "btp_rig_isometric.png"),
        ("exploded_isometric", "btp_rig_exploded_isometric.png"),
        ("exploded_front", "btp_rig_exploded_front.png"),
        ("exploded_side", "btp_rig_exploded_side.png"),
    ):
        views_rel[key] = f"assets/test_rig/{key}.png"
        src = drawings_src / src_name
        if src.is_file():
            rig_assets_dir.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, rig_assets_dir / f"{key}.png")

    from diaper_machines.schemas import BENCH_PACK_MACHINES

    schematics: dict[str, Any] = {}
    for mid in BENCH_PACK_MACHINES:
        sw_path = root / "machines" / mid / "safety-wiring.json"
        if not sw_path.is_file():
            continue
        nl = loads_strict_json(sw_path.read_text(encoding="utf-8"), source=f"machines/{mid}/safety-wiring.json")
        schematics[mid] = {
            "machine_id": nl["machine_id"],
            "code": nl["code"],
            "display_name": nl["display_name"],
            "architecture_class": nl["architecture_class"],
            "svg_path": f"schematics/{mid}_safety_schematic.svg",
            "json_path": f"machines/{mid}/safety-wiring.json",
            "hardware_status": nl["hardware_status"],
            "power_domains": nl["power_domains"],
            "components": nl["components"],
            "nets": nl["nets"],
            "test_points": nl["test_points"],
            "single_fault_fmea": nl["single_fault_fmea"],
            "rejected_safety_antipatterns": nl["rejected_safety_antipatterns"],
            "btp_traceability": nl["btp_traceability"],
        }

    return {
        "doc_path": "docs/SAFETY_WIRING_AND_TEST_RIG.md",
        "status_boundary": dict(STATUS_BOUNDARY),
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "schematic_machine_ids": sorted(schematics.keys()),
        "schematics": schematics,
        "test_rig": {
            **rig_summary["rig_cad_summary"],
            "assets": {
                "assembled_glb": "assets/test_rig/rig_assembled.glb",
                "exploded_glb": "assets/test_rig/rig_exploded.glb",
                "sheet_nesting_svg": "assets/test_rig/sheet_nesting.svg",
                "views": views_rel,
            },
        },
        "mujoco_virtual_rehearsals": rig_summary["mujoco_virtual_rehearsals"],
    }


def enrich_gallery_manifest(root: Path, out_dir: Path, manifest: dict[str, Any]) -> dict[str, Any]:
    """Attach Home-Fit tiers, MuJoCo stability, all 10 residential bench packs (7 Tier A + 3 Tier B), safety schematics, closed-loop sim, and REF-H1/REF-H2 references."""
    hf_path = root / "machines" / "home-fit-summary.json"
    bm_path = root / "machines" / "benchmark-summary.json"
    hf = loads_strict_json(hf_path.read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    bm = loads_strict_json(bm_path.read_text(encoding="utf-8"), source="machines/benchmark-summary.json")

    hf_by_id = {m["machine_id"]: m for m in hf["machines"]}
    bm_by_id = {m["machine_id"]: m for m in bm["machines"]}
    bm_ref_by_id = {r["reference_id"]: r for r in bm.get("humanoid_reference_rows", [])}
    hf_ref_by_id = {r["reference_id"]: r for r in hf.get("humanoid_reference_rows", [])}

    bench_pack_ids: list[str] = []
    for entry in manifest.get("machines", []):
        mid = entry["machine_id"]
        if mid in MACHINE_METADATA:
            entry["tagline"] = MACHINE_METADATA[mid]["tagline"]
        hf_m = hf_by_id.get(mid)
        if hf_m:
            entry["home_fit"] = {
                "home_tier": hf_m["home_tier"],
                "home_track": hf_m["home_track"],
                "failed_tier_a_gates": hf_m["failed_tier_a_gates"],
                "gates": hf_m["gates"],
                "operation": hf_m["operation"],
                "home_stability_sim": hf_m["home_stability_sim"],
            }
        bm_m = bm_by_id.get(mid)
        if bm_m:
            entry["gauntlet_summary"] = {
                **bm_m["simulation_gauntlet"],
                "washdown_and_cassette_modularity": bm_m["washdown_and_cassette_modularity"],
                "protective_hardware_all_unmeasured": bm_m["protective_hardware_all_unmeasured"],
            }
        bp = _load_bench_pack_summary(root, mid, out_dir)
        entry["bench_pack"] = bp
        if bp is not None:
            bench_pack_ids.append(mid)
            entry.setdefault("assets", {})["exploded_glb"] = f"assets/{mid}/exploded.glb"
        elif "assets" in entry and "exploded_glb" in entry["assets"]:
            del entry["assets"]["exploded_glb"]

    merged_ref_rows: list[dict[str, Any]] = []
    for ref_id in ("bare_humanoid", "humanoid_plus_m14_fixture"):
        bm_r = bm_ref_by_id.get(ref_id, {})
        hf_r = hf_ref_by_id.get(ref_id, {})
        if bm_r or hf_r:
            merged_ref_rows.append(
                {
                    "reference_id": ref_id,
                    "code": bm_r.get("code") or hf_r.get("code"),
                    "display_name": bm_r.get("display_name") or hf_r.get("short_name"),
                    "short_name": bm_r.get("short_name") or hf_r.get("short_name"),
                    "home_tier": hf_r.get("home_tier", "Tier C"),
                    "home_track": hf_r.get("home_track", "humanoid_reference"),
                    "reference_only": True,
                    "measured_in_this_repo": False,
                    "cross_repo_sha_coupled": False,
                    "status_boundary": dict(STATUS_BOUNDARY),
                    "cited_snapshot_date_utc": bm_r.get("cited_snapshot_date_utc", hf["provenance"]["humanoid_snapshot_date_utc"]),
                    "failed_tier_a_gates": hf_r.get("failed_tier_a_gates", []),
                    "summary_metrics": hf_r.get("summary_metrics", {}),
                    "active_dof_description": bm_r.get("active_dof_description", ""),
                    "moving_mass_in_occupant_zone_description": bm_r.get("moving_mass_in_occupant_zone_description", ""),
                    "power_loss_retraction_direction": bm_r.get("power_loss_retraction_direction", ""),
                    "washdown_and_cassette_modularity": bm_r.get("washdown_and_cassette_modularity", {}),
                    "notes": bm_r.get("notes", ""),
                }
            )

    snap = hf["humanoid_analytical_snapshot"]
    manifest["bench_pack_machine_ids"] = sorted(bench_pack_ids)
    manifest["home_fit_overview"] = {
        "gate_thresholds": hf["gate_thresholds"],
        "track_summary": hf["track_summary"],
        "catalog_counts": bm["catalog_counts"],
    }
    manifest["humanoid_references"] = {
        "schema": snap["schema"],
        "snapshot_date_utc": snap["snapshot_date_utc"],
        "reference_only": True,
        "measured_in_this_repo": False,
        "cross_repo_sha_coupled": False,
        "status_boundary": dict(STATUS_BOUNDARY),
        "provenance_note": snap["provenance_note"],
        "anthro_01": snap["anthro_01"],
        "rows": merged_ref_rows,
        "comparison_matrix": bm.get("humanoid_failure_mode_matrix", []),
    }
    sw_rig = _load_safety_wiring_and_test_rig_summary(root, out_dir)
    if sw_rig is not None:
        manifest["safety_wiring_and_test_rig"] = sw_rig

    cl_path = root / "machines" / "closed-loop-sim-summary.json"
    if cl_path.is_file():
        manifest["closed_loop_sim"] = loads_strict_json(
            cl_path.read_text(encoding="utf-8"), source="machines/closed-loop-sim-summary.json"
        )
    sr_path = root / "machines" / "stress-resilience-summary.json"
    if sr_path.is_file():
        manifest["stress_resilience"] = loads_strict_json(
            sr_path.read_text(encoding="utf-8"), source="machines/stress-resilience-summary.json"
        )
    tol_path = root / "machines" / "tolerance-audit-summary.json"
    if tol_path.is_file():
        tol_data = loads_strict_json(
            tol_path.read_text(encoding="utf-8"), source="machines/tolerance-audit-summary.json"
        )
        manifest["tolerance_audit"] = tol_data
        tol_by_id = {r["machine_id"]: r for r in tol_data.get("machines", [])}
        for entry in manifest.get("machines", []):
            bp = entry.get("bench_pack")
            if isinstance(bp, dict) and entry["machine_id"] in tol_by_id:
                bp["tolerance_corners"] = tol_by_id[entry["machine_id"]]
    wr_path = root / "machines" / "workshop-rollup.json"
    if wr_path.is_file():
        manifest["workshop_rollup"] = loads_strict_json(
            wr_path.read_text(encoding="utf-8"), source="machines/workshop-rollup.json"
        )
    nest_path = root / "machines" / "sheet-nesting-summary.json"
    if nest_path.is_file():
        nest_data = loads_strict_json(
            nest_path.read_text(encoding="utf-8"), source="machines/sheet-nesting-summary.json"
        )
        manifest["sheet_nesting"] = nest_data
        nest_ids = {r["machine_id"] for r in nest_data.get("machines", [])}
        for entry in manifest.get("machines", []):
            bp = entry.get("bench_pack")
            if isinstance(bp, dict):
                bp.pop("sheet_nesting", None)
                if entry["machine_id"] in nest_ids:
                    bp["sheet_nesting_svg"] = f"assets/{entry['machine_id']}/sheet_nesting.svg"
    fea_path = root / "machines" / "structural-fea-summary.json"
    if fea_path.is_file():
        fea_data = loads_strict_json(
            fea_path.read_text(encoding="utf-8"), source="machines/structural-fea-summary.json"
        )
        manifest["structural_fea"] = fea_data
        fea_ids = {r["machine_id"] for r in fea_data.get("machines", [])}
        for entry in manifest.get("machines", []):
            bp = entry.get("bench_pack")
            if isinstance(bp, dict):
                bp.pop("structural_fea", None)
                if entry["machine_id"] in fea_ids:
                    bp["frame_fea_svg"] = f"assets/{entry['machine_id']}/frame_fea.svg"
    asm_path = root / "machines" / "assembly-guides-summary.json"
    if asm_path.is_file():
        asm_data = loads_strict_json(
            asm_path.read_text(encoding="utf-8"), source="machines/assembly-guides-summary.json"
        )
        manifest["assembly_guides"] = asm_data
        for entry in manifest.get("machines", []):
            bp = entry.get("bench_pack")
            if isinstance(bp, dict):
                bp.pop("assembly_guide", None)
    from diaper_machines.btp_qualification import check_repo_btp_readiness

    manifest["btp_qualification"] = check_repo_btp_readiness(root)

    rollout_idx_path = out_dir / "assets" / "rollouts" / "rollouts-index.json"
    if rollout_idx_path.is_file():
        manifest["sim_rollouts"] = loads_strict_json(
            rollout_idx_path.read_text(encoding="utf-8"), source="web/assets/rollouts/rollouts-index.json"
        )

    validate_no_host_paths(manifest, source="web/gallery-manifest.json")
    validate_no_currency(manifest, source="web/gallery-manifest.json")
    return manifest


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
    from diaper_machines.core.collisions import (
        aabb_of_shape,
        bounds_dict,
        check_assembly_connectivity,
    )
    from diaper_machines.core.exports import ORTHO_VIEWS, render_orthographic_view
    from diaper_machines.core.params import MachinePose, load_hardware_reference
    from diaper_machines.core.pipeline import inspect_machine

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
        # Nominal pose (phase 0 start) — cache graphs by canonical rounded DOF signature
        _, nom_label, nom_pose = selected[0]
        phase_graphs_by_dof: dict[tuple[tuple[str, float], ...], Any] = {}

        def _get_phase_graph(idx: int) -> Any:
            pose = selected[idx][2]
            key = _pose_dof_key(pose.dof_values)
            if key not in phase_graphs_by_dof:
                phase_graphs_by_dof[key] = builder.build_assembly(params, pose)
            return phase_graphs_by_dof[key]

        nom_graph = _get_phase_graph(0)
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
        view_graph = _get_phase_graph(default_phase_idx)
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
            g = _get_phase_graph(idx)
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
        preferred_ko_indices = [default_phase_idx] + [i for i in range(1, len(selected)) if i != default_phase_idx]
        for idx in preferred_ko_indices:
            _, label, pose = selected[idx]
            g_cand = _get_phase_graph(idx)
            if g_cand.keepout_zones:
                keepout_graph = g_cand
                keepout_label = label
                keepout_dofs = {k: round(float(v), 3) for k, v in pose.dof_values.items()}
                break
        if keepout_graph is None:
            keepout_graph = nom_graph

        keepout_glb = m_dir / "keepout.glb"
        _export_glb(keepout_graph, keepout_glb, include_keepout=True, tolerance=tolerance)

        exploded_glb = _export_exploded_glb(
            mid,
            builder,
            params,
            m_dir,
            root=root,
            tolerance=tolerance,
            cached_graphs=phase_graphs_by_dof,
        )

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
                    **({"exploded_glb": exploded_glb.relative_to(out_dir).as_posix()} if exploded_glb is not None else {}),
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
    manifest = enrich_gallery_manifest(root, out_dir, manifest)
    manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"[gallery] Wrote {manifest_path} ({len(final_entries)} machines, {len(manifest['bench_pack_machine_ids'])} bench packs)", flush=True)
    return manifest


def main() -> int:
    parser = argparse.ArgumentParser(description="Build interactive 3D browser gallery assets & manifest for M01..M14.")
    parser.add_argument("--machines", nargs="*", default=None, help="Subset of machine IDs (default: all 14)")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory (default: <repo>/web)")
    parser.add_argument("--tolerance", type=float, default=0.25, help="GLB mesh tessellation tolerance in mm")
    parser.add_argument("--max-phases", type=int, default=5, help="Max motion phases exported per machine")
    parser.add_argument("--max-samples", type=int, default=16, help="Adaptive trajectory sample budget per machine")
    parser.add_argument(
        "--sync-metadata-only",
        action="store_true",
        help="Refresh Home-Fit, all 10 residential bench packs (7 Tier A + 3 Tier B), safety wiring/rig summary, closed-loop sim, and humanoid references in existing web/gallery-manifest.json without re-tessellating GLBs (stdlib only).",
    )
    parser.add_argument(
        "--test-rig-only",
        action="store_true",
        help="Export BTP-01..08 test-rig GLBs (rig_assembled.glb & rig_exploded.glb) and refresh gallery-manifest.json without re-tessellating M01..M14.",
    )
    args = parser.parse_args()

    root = ROOT
    out_dir = args.out_dir or (root / "web")
    if args.test_rig_only:
        t0 = time.time()
        _export_test_rig_assets(root, out_dir, tolerance=args.tolerance)
        manifest_path = out_dir / "gallery-manifest.json"
        if manifest_path.is_file():
            manifest = loads_strict_json(manifest_path.read_text(encoding="utf-8"), source="web/gallery-manifest.json")
            manifest["generated_at_utc"] = datetime.now(timezone.utc).isoformat()
            manifest["status_boundary"] = dict(STATUS_BOUNDARY)
            manifest = enrich_gallery_manifest(root, out_dir, manifest)
            manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"[gallery] Exported BTP-01..08 test-rig GLBs & refreshed manifest ({time.time() - t0:.1f}s)", flush=True)
        return 0
    if args.sync_metadata_only:
        manifest_path = out_dir / "gallery-manifest.json"
        if not manifest_path.is_file():
            raise FileNotFoundError(f"Missing {manifest_path}; run full build_gallery.py first")
        manifest = loads_strict_json(manifest_path.read_text(encoding="utf-8"), source="web/gallery-manifest.json")
        manifest["generated_at_utc"] = datetime.now(timezone.utc).isoformat()
        manifest["status_boundary"] = dict(STATUS_BOUNDARY)
        manifest = enrich_gallery_manifest(root, out_dir, manifest)
        manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(
            f"[gallery] Synced metadata in {manifest_path} "
            f"({manifest['machine_count']} machines, {len(manifest['bench_pack_machine_ids'])} bench packs)",
            flush=True,
        )
        return 0

    from diaper_machines.core.registry import list_machine_ids

    mids = [m.lower() for m in args.machines] if args.machines else list_machine_ids()
    if not args.machines:
        _export_test_rig_assets(root, out_dir, tolerance=args.tolerance)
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
