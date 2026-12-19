#!/usr/bin/env python3
"""Collect fresh CAD (dual-mode) + MuJoCo 4.1.0 compilation, audit, settle, and
3-phantom 6-scenario gauntlet telemetry across all 14 machines (M01..M14) in ONE
Python process, then regenerate:

- ``machines/<id>/profile.json``
- ``machines/<id>/subsystem-evidence.json``
- ``machines/benchmark-summary.json``
- ``docs/NON_HUMANOID_BENCHMARK.md``

Status boundary: strictly simulation-only agent-run analyses pending owner review.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.benchmark.compare import write_benchmark_artifacts  # noqa: E402
from diaper_machines.core.collisions import aabb_of_shape, check_assembly_connectivity  # noqa: E402
from diaper_machines.core.params import MachinePose, estimate_assembly_masses  # noqa: E402
from diaper_machines.core.pipeline import inspect_machine  # noqa: E402
from diaper_machines.ledger import (  # noqa: E402
    EXPECTED_MACHINE_IDS,
    generate_ledgers_from_telemetry,
)
from diaper_machines.schemas import VALID_DIAPER_MODES, VALID_PHANTOM_PROFILES  # noqa: E402
from diaper_machines.sim.cad_to_mjcf import (  # noqa: E402
    compile_machine_mjcf,
    verify_motors_off_static_settle,
)
from diaper_machines.sim.gauntlets import GAUNTLET_MACHINES, run_machine_gauntlet  # noqa: E402
from diaper_machines.sim.renders_and_audit import (  # noqa: E402
    FLAGSHIP_RENDER_MACHINES,
    audit_mjcf_static_and_physical,
    render_machine_keyframe_sheet,
)


def _pose_bbox_dims_mm(builder: Any, params: Any, dof: dict[str, float], phase_name: str) -> list[float]:
    graph = builder.build_assembly(params, MachinePose(phase=phase_name, t=0.0, dof_values=dict(dof)))
    bb = aabb_of_shape(graph.to_compound())
    return [round(bb[3] - bb[0], 1), round(bb[4] - bb[1], 1), round(bb[5] - bb[2], 1)]


def _deployed_pose_for_footprint(mid: str, phases: list[Any]) -> tuple[str, dict[str, float]]:
    if mid == "m02":
        return phases[2].name, dict(phases[2].end_pose)
    if mid == "m05":
        return phases[1].name, dict(phases[1].end_pose)
    if mid == "m06":
        return phases[3].name, dict(phases[3].end_pose)
    return phases[0].name, dict(phases[0].start_pose)


def _summarize_gauntlet_run(rep: dict[str, Any]) -> dict[str, Any]:
    scens = rep["scenarios"]
    scen_statuses: dict[str, str] = {}
    peak_eff = 0.0
    peak_shear = 0.0
    peak_bol = 0.0
    peak_pinch = 0.0
    min_head = 1e9
    min_torso = 1e9

    def _consume_summary(s: dict[str, Any]) -> None:
        nonlocal peak_eff, peak_shear, peak_bol, peak_pinch, min_head, min_torso
        peak_eff = max(peak_eff, float(s.get("peak_moving_to_phantom_normal_n", 0.0)))
        peak_shear = max(peak_shear, float(s.get("peak_moving_to_phantom_shear_n", 0.0)))
        peak_bol = max(peak_bol, float(s.get("peak_bolster_to_phantom_normal_n", 0.0)))
        peak_pinch = max(peak_pinch, float(s.get("peak_pinch_opposing_force_n", 0.0)))
        if s.get("min_head_clearance_mm") is not None:
            min_head = min(min_head, float(s["min_head_clearance_mm"]))
        if s.get("min_torso_clearance_mm") is not None:
            min_torso = min(min_torso, float(s["min_torso_clearance_mm"]))

    for sname, sres in scens.items():
        scen_statuses[sname] = str(sres["status"])
        if sname == "perturbed_cycle":
            for run in sres.get("runs", []):
                _consume_summary(run["summary"])
        else:
            _consume_summary(sres["summary"])

    pl = scens["fault_mid_cycle_power_loss"]
    intr = scens["fault_workspace_intrusion"]
    return {
        "status": rep["status"],
        "scenario_statuses": scen_statuses,
        "peak_effector_phantom_normal_n": round(peak_eff, 4),
        "peak_effector_phantom_shear_n": round(peak_shear, 4),
        "peak_bolster_phantom_normal_n": round(peak_bol, 4),
        "peak_pinch_opposing_force_n": round(peak_pinch, 4),
        "intrusion_peak_obstacle_n": round(float(intr["summary"]["peak_obstacle_contact_normal_n"]), 4),
        "intrusion_post_trip_obstacle_n": round(float(intr["summary"]["post_trip_peak_obstacle_normal_n"]), 4),
        "intrusion_breakaway_tripped": bool(intr["summary"]["breakaway_tripped"]),
        "post_cut_peak_moving_contact_n": round(float(pl["details"].get("post_cut_peak_moving_contact_n", 0.0)), 4),
        "post_cut_impulse_ns": round(float(pl["details"].get("post_cut_impulse_ns", 0.0)), 5),
        "min_head_clearance_mm": round(min_head if min_head < 1e8 else 0.0, 2),
        "min_torso_clearance_mm": round(min_torso if min_torso < 1e8 else 0.0, 2),
    }


def collect_all_telemetry(
    root: Path,
    *,
    render_keyframes: bool = False,
    render_machines: tuple[str, ...] = FLAGSHIP_RENDER_MACHINES,
) -> dict[str, Any]:
    machines_out: dict[str, Any] = {}
    t_start = time.perf_counter()

    for mid in EXPECTED_MACHINE_IDS:
        t0 = time.perf_counter()
        modes_data: dict[str, Any] = {}
        display_name = ""

        for mode in VALID_DIAPER_MODES:
            builder, params, rep = inspect_machine(mid, root=root, patch={"diaper_mode": mode})
            display_name = rep["display_name"]
            phases = builder.motion_cycle(params)
            stowed_graph = builder.build_assembly(
                params, MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose))
            )
            conn = check_assembly_connectivity(stowed_graph, max_gap_mm=2.5)
            masses = estimate_assembly_masses(stowed_graph)
            stowed_dims = _pose_bbox_dims_mm(builder, params, phases[0].start_pose, phases[0].name)
            dep_name, dep_dof = _deployed_pose_for_footprint(mid, phases)
            dep_dims = _pose_bbox_dims_mm(builder, params, dep_dof, dep_name)
            printable_count = sum(1 for pt in stowed_graph.parts if pt.printable)
            mji = rep["mjcf_interface"]
            traj = rep["trajectory"]
            modes_data[mode] = {
                "status": rep["status"],
                "active_dof": mji["active_dof"],
                "manual_dof": mji["manual_dof"],
                "joint_count": mji["joint_count"],
                "actuator_count": mji["actuator_count"],
                "part_count": rep["part_count"],
                "printable_part_count": printable_count,
                "connectivity_components": conn["component_count"],
                "floor_clip_count": len(conn["floor_clips"]),
                "stowed_footprint_mm": stowed_dims,
                "deployed_footprint_mm": dep_dims,
                "total_estimated_mass_kg": masses["total_estimated_mass_kg"],
                "moving_estimated_mass_kg": masses["moving_estimated_mass_kg"],
                "overhead_moving_mass_kg": mji["overhead_moving_mass_kg"],
                "min_moving_clearance_mm": traj["min_moving_clearance_mm"],
                "worst_keepout_clearances": traj["worst_keepout_clearances"],
                "passive_safety_features": mji["passive_safety_features"],
            }

        asset = compile_machine_mjcf(mid, root=root, diaper_mode="standard_tabbed")
        settle = verify_motors_off_static_settle(asset)
        audit = audit_mjcf_static_and_physical(asset)

        render_dir = root / "builds" / "mjcf" / "renders"
        rendered = (render_dir / f"{mid}_turntable_keyframes.png").is_file()
        if render_keyframes and mid in render_machines:
            render_machine_keyframe_sheet(asset, out_dir=render_dir, render_mp4=False, root=root)
            rendered = True

        if mid in GAUNTLET_MACHINES:
            per_sz: dict[str, Any] = {}
            passed_runs = 0
            passed_scens = 0
            total_scens = 0
            for psize in VALID_PHANTOM_PROFILES:
                rep = run_machine_gauntlet(
                    mid,
                    asset=asset,
                    phantom_size=psize,
                    perturbation_seeds=(1, 2),
                    root=root,
                )
                summ = _summarize_gauntlet_run(rep)
                per_sz[psize] = summ
                if rep["status"] == "pass":
                    passed_runs += 1
                total_scens += len(summ["scenario_statuses"])
                passed_scens += sum(1 for st in summ["scenario_statuses"].values() if st == "pass")
            gauntlet_payload = {
                "scope": "full_gauntlet_3_phantom_sizes",
                "passed_gauntlets": passed_runs,
                "total_gauntlets": len(VALID_PHANTOM_PROFILES),
                "passed_scenarios": passed_scens,
                "total_scenarios": total_scens,
                "per_phantom_size": per_sz,
            }
        else:
            gauntlet_payload = {
                "scope": "compile_and_settle_only",
                "passed_gauntlets": 0,
                "total_gauntlets": 0,
                "passed_scenarios": 0,
                "total_scenarios": 0,
                "per_phantom_size": {},
            }

        machines_out[mid] = {
            "display_name": display_name,
            "modes": modes_data,
            "mjcf_compile": {
                "bom_total_mass_kg": asset.bom_total_mass_kg,
                "compiled_total_mass_kg": asset.compiled_total_mass_kg,
                "visual_geom_count": asset.visual_geom_count,
                "collision_geom_count": asset.collision_geom_count,
                "max_collision_hull_verts": asset.max_collision_hull_verts,
                "breakaway_welds": asset.breakaway_welds,
                "power_loss_retract_joints": [[jn, sgn] for jn, sgn in asset.power_loss_retract_joints],
                "has_spatial_tendons": asset.has_spatial_tendons,
                "bladder_pressure_cap_kpa": asset.bladder_pressure_cap_kpa,
            },
            "motors_off_settle": {"status": settle["status"]},
            "mjcf_audit": {"status": audit["status"], "errors": audit["errors"]},
            "flagship_osmesa_rendered": rendered,
            "gauntlet": gauntlet_payload,
        }
        dt = time.perf_counter() - t0
        g_info = f"{gauntlet_payload['passed_gauntlets']}/{gauntlet_payload['total_gauntlets']}"
        print(
            f"{mid.upper()}: cad={modes_data['standard_tabbed']['status']}/{modes_data['indexed_cassette']['status']} "
            f"mass={modes_data['standard_tabbed']['total_estimated_mass_kg']:.2f}kg "
            f"audit={audit['status']} settle={settle['status']} gauntlet={g_info} ({dt:.1f}s)",
            flush=True,
        )

    print(f"Collected all 14 machines in {time.perf_counter() - t_start:.1f}s", flush=True)
    return {"machines": machines_out}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Collect all 14 machine telemetry and regenerate ledgers + benchmark.")
    parser.add_argument("--telemetry-out", type=Path, default=ROOT / "builds" / "telemetry_all_14.json")
    parser.add_argument("--render-keyframes", action="store_true", help="Render OSMesa 6-panel turntable keyframes")
    parser.add_argument(
        "--render-all",
        action="store_true",
        help="Render OSMesa 6-panel turntable keyframes for ALL 14 machines instead of only the 6 flagships",
    )
    args = parser.parse_args(argv)

    render_list = EXPECTED_MACHINE_IDS if args.render_all else FLAGSHIP_RENDER_MACHINES
    payload = collect_all_telemetry(
        ROOT,
        render_keyframes=(args.render_keyframes or args.render_all),
        render_machines=render_list,
    )
    args.telemetry_out.parent.mkdir(parents=True, exist_ok=True)
    args.telemetry_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    generate_ledgers_from_telemetry(args.telemetry_out, ROOT)
    write_benchmark_artifacts(ROOT)
    print("Regenerated and verified all 14 profiles, subsystem evidence ledgers, and benchmark artifacts.", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
