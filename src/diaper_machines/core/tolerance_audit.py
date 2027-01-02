"""3D CadQuery B-Rep Parametric Tolerance-Corner & Doorway-Envelope Verifier.

Bridges closed-form 1D analytical tolerance stack-ups (``TS-01..TS-06`` in
``bench_pack*.py``) with full 3D CadQuery B-Rep solid reconstruction across all
10 residential bench-pack machines (7 Tier A + 3 Tier B):

For each machine, evaluates three deterministic corners:
1. ``nominal`` — baseline ``configs/<id>.json`` parameters.
2. ``tight_clearance_corner`` — realistic worst-case CNC/FDM tight-fit & stroke
   overtravel drift (tighter shaft/bearing clearance, slightly smaller apertures,
   +1..+2 mm stroke advance toward changing deck) verifying zero B-Rep interference,
   valid mechanism synthesis, and positive head/torso keep-out margins.
3. ``loose_envelope_corner`` — realistic worst-case structural/outer-envelope
   growth (+1.5..+2.0 mm cut frame/shell growth, looser clearance/linkage tolerances)
   verifying single-component connectivity, zero interference, and preserved
   ``<= 760 mm`` residential interior doorway clearance.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``bench_measurements: []``).
"""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import json
import multiprocessing
from pathlib import Path
from typing import Any

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.collisions import aabb_of_shape, check_assembly_connectivity
from diaper_machines.core.params import MachinePose, project_root
from diaper_machines.core.pipeline import inspect_machine
from diaper_machines.home_fit import DOORWAY_MIN_DIM_LIMIT_MM
from diaper_machines.stress_resilience_ledger import (
    RESIDENTIAL_STRESS_MACHINES,
    TOLERANCE_AUDIT_SCHEMA,
    validate_tolerance_audit_summary,
    write_stress_resilience_markdown,
)

# Machine-specific realistic CNC/FDM fabrication & assembly drift deltas (mm / deg)
# relative to configs/<mid>.json: {"tight_clearance_corner": {...}, "loose_envelope_corner": {...}}
TOLERANCE_CORNER_DELTAS: dict[str, dict[str, dict[str, float]]] = {
    "m11": {
        "tight_clearance_corner": {
            "rail_radial_clearance_mm": -0.08,
            "aperture_length_mm": -1.0,
            "aperture_width_mm": -1.0,
            "lift_stroke_mm": +1.5,
        },
        "loose_envelope_corner": {
            "rail_radial_clearance_mm": +0.08,
            "cabinet_width_mm": +2.0,
            "cabinet_depth_mm": +2.0,
            "cassette_pitch_mm": +0.5,
        },
    },
    "m12": {
        "tight_clearance_corner": {
            "parallel_l1_mm": -0.5,
            "parallel_l2_mm": -0.5,
            "head_plunge_max_mm": +1.5,
            "bladder_max_inflation_mm": +1.0,
        },
        "loose_envelope_corner": {
            "parallel_l1_mm": +0.5,
            "parallel_l2_mm": +0.5,
            "cabinet_width_mm": +2.0,
            "cabinet_depth_mm": +2.0,
        },
    },
    "m13": {
        "tight_clearance_corner": {
            "arc_radius_mm": -0.5,
            "radial_stroke_max_mm": +0.5,
            "counterweight_thickness_mm": -0.5,
        },
        "loose_envelope_corner": {
            "arc_radius_mm": +1.0,
            "cabinet_width_mm": +2.0,
            "cabinet_depth_mm": +2.0,
            "counterweight_thickness_mm": +1.0,
        },
    },
    "m14": {
        "tight_clearance_corner": {
            "cradle_width_mm": -1.5,
            "deck_height_mm": -1.0,
            "wrap_wing_max_fold_deg": +1.5,
        },
        "loose_envelope_corner": {
            "cradle_length_mm": +2.0,
            "cradle_width_mm": +2.0,
            "deck_height_mm": +1.5,
        },
    },
    "m05": {
        "tight_clearance_corner": {
            "arm_link1_mm": -0.5,
            "arm_link2_mm": -0.5,
            "arm_work_z_mm": -1.5,
            "strut_table_r_mm": -1.0,
        },
        "loose_envelope_corner": {
            "cabinet_width_mm": +2.0,
            "table_depth_mm": +2.0,
            "arm_link1_mm": +0.5,
            "arm_link2_mm": +0.5,
        },
    },
    "m02": {
        "tight_clearance_corner": {
            "arm_link1_mm": -0.5,
            "arm_link2_mm": -0.5,
            "arm_deploy_rise_mm": -1.5,
            "head_leaf_ext_mm": -1.0,
        },
        "loose_envelope_corner": {
            "pod_length_mm": +2.0,
            "pod_width_mm": +2.0,
            "lower_height_mm": +1.0,
            "lid_height_mm": +1.0,
        },
    },
    "m08": {
        "tight_clearance_corner": {
            "l1_ground_mm": -0.5,
            "l2_crank_mm": +0.5,
            "l3_coupler_mm": -0.5,
            "l4_rocker_mm": -0.5,
        },
        "loose_envelope_corner": {
            "table_length_mm": +2.0,
            "table_width_mm": +2.0,
            "l1_ground_mm": +0.5,
            "l3_coupler_mm": +0.5,
        },
    },
    "m06": {
        "tight_clearance_corner": {
            "arm_link1_mm": -0.5,
            "arm_link2_mm": -0.5,
            "arm_deploy_rise_mm": -1.5,
            "leg_splay_x_deg": -0.5,
        },
        "loose_envelope_corner": {
            "shell_length_mm": +1.5,
            "shell_width_mm": +0.4,
            "lower_shell_height_mm": +1.0,
            "lid_shell_height_mm": +1.0,
        },
    },
    "m01": {
        "tight_clearance_corner": {
            "rail_radial_clearance_mm": -0.08,
            "z_plunge_max_mm": +1.5,
            "bridge_rail_spacing_y_mm": -0.5,
        },
        "loose_envelope_corner": {
            "rail_radial_clearance_mm": +0.08,
            "cabinet_width_mm": +2.0,
            "cabinet_depth_mm": +2.0,
            "bridge_rail_spacing_y_mm": +0.5,
        },
    },
    "m03": {
        "tight_clearance_corner": {
            "arm_link1_mm": -0.5,
            "arm_link2_mm": -0.5,
            "arm_work_z_mm": -1.5,
            "arm_base_y_half_mm": -0.5,
        },
        "loose_envelope_corner": {
            "cabinet_width_mm": +2.0,
            "cabinet_depth_mm": +2.0,
            "arm_link1_mm": +0.5,
            "arm_link2_mm": +0.5,
        },
    },
}


def _evaluate_corner(
    machine_id: str,
    corner_id: str,
    base_cfg: dict[str, Any],
    deltas: dict[str, float],
    *,
    root: Path,
    max_samples: int = 12,
) -> dict[str, Any]:
    patch: dict[str, Any] = {k: round(float(base_cfg[k]) + float(dv), 4) for k, dv in deltas.items()}
    patch["max_trajectory_samples"] = int(max_samples)
    builder, params, report = inspect_machine(machine_id, root=root, patch=patch)
    reported_patch = {k: patch[k] for k in deltas}
    phases = builder.motion_cycle(params)
    stowed_pose = MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose))
    stowed_graph = builder.build_assembly(params, stowed_pose)
    bb = aabb_of_shape(stowed_graph.to_compound())
    stowed_size = [round(bb[3] - bb[0], 2), round(bb[4] - bb[1], 2), round(bb[5] - bb[2], 2)]
    doorway_min_dim = round(min(stowed_size), 2)
    conn = check_assembly_connectivity(stowed_graph)

    interferences = [f for f in report["failures"] if "interference" in str(f.get("check", "")).lower()]
    wk = report["trajectory"]["worst_keepout_clearances"]
    head_clrs = [float(k["min_clearance_mm"]) for k in wk if k.get("zone_type") == "head"]
    torso_clrs = [float(k["min_clearance_mm"]) for k in wk if k.get("zone_type") == "torso"]
    min_head = round(min(head_clrs), 2) if head_clrs else 500.0
    min_torso = round(min(torso_clrs), 2) if torso_clrs else 500.0
    min_moving = report["trajectory"]["min_moving_clearance_mm"]

    corner_failures: list[str] = []
    if report["status"] != "pass":
        corner_failures.extend(str(f.get("message") or f.get("check")) for f in report["failures"][:4])
    if len(interferences) != 0:
        corner_failures.append(f"interference_count:{len(interferences)}")
    if int(conn["component_count"]) != 1:
        corner_failures.append(f"disconnected_components:{conn['component_count']}")
    if doorway_min_dim > DOORWAY_MIN_DIM_LIMIT_MM + 1e-6:
        corner_failures.append(f"doorway_exceeded:{doorway_min_dim:.1f}mm>{DOORWAY_MIN_DIM_LIMIT_MM:.0f}mm")

    return {
        "corner_id": corner_id,
        "deltas": deltas,
        "patch": reported_patch,
        "part_count": int(report["part_count"]),
        "samples_evaluated": int(report["trajectory"]["samples_evaluated"]),
        "interference_count": len(interferences),
        "connectivity_components": int(conn["component_count"]),
        "stowed_size_mm": stowed_size,
        "doorway_min_dim_mm": doorway_min_dim,
        "doorway_pass": doorway_min_dim <= DOORWAY_MIN_DIM_LIMIT_MM + 1e-6,
        "min_moving_clearance_mm": round(float(min_moving), 3) if min_moving is not None else 0.0,
        "min_head_keepout_mm": min_head,
        "min_torso_keepout_mm": min_torso,
        "status": "pass" if not corner_failures else "fail",
        "failures": corner_failures,
    }


def run_machine_tolerance_audit(
    machine_id: str,
    *,
    root: Path | None = None,
) -> dict[str, Any]:
    """Run nominal + tight_clearance_corner + loose_envelope_corner 3D B-Rep audit for one machine."""
    base_root = root or project_root()
    mid = machine_id.strip().lower()
    if mid not in TOLERANCE_CORNER_DELTAS:
        raise KeyError(f"No residential tolerance corners defined for {machine_id!r}")
    base_cfg = json.loads((base_root / "configs" / f"{mid}.json").read_text(encoding="utf-8"))
    cdef = TOLERANCE_CORNER_DELTAS[mid]

    corners = [
        _evaluate_corner(mid, "nominal", base_cfg, {}, root=base_root),
        _evaluate_corner(mid, "tight_clearance_corner", base_cfg, cdef["tight_clearance_corner"], root=base_root),
        _evaluate_corner(mid, "loose_envelope_corner", base_cfg, cdef["loose_envelope_corner"], root=base_root),
    ]
    all_pass = all(c["status"] == "pass" for c in corners)
    all_doorway = all(c["doorway_pass"] for c in corners)
    nom_clr = float(corners[0]["min_moving_clearance_mm"])
    worst_clr = min(float(c["min_moving_clearance_mm"]) for c in corners)

    return {
        "machine_id": mid,
        "code": mid.upper(),
        "nominal_min_moving_clearance_mm": round(nom_clr, 3),
        "worst_min_moving_clearance_mm": round(worst_clr, 3),
        "clearance_delta_mm": round(worst_clr - nom_clr, 3),
        "worst_doorway_min_dim_mm": round(max(float(c["doorway_min_dim_mm"]) for c in corners), 2),
        "all_corners_doorway_pass": all_doorway,
        "corners": corners,
        "status": "pass" if (all_pass and all_doorway) else "fail",
    }


def _run_machine_worker(args: tuple[str, str]) -> dict[str, Any]:
    mid, root_str = args
    return run_machine_tolerance_audit(mid, root=Path(root_str))


def build_and_write_tolerance_audit_summary(
    *,
    machine_ids: tuple[str, ...] = RESIDENTIAL_STRESS_MACHINES,
    root: Path | None = None,
    write: bool = True,
    max_workers: int = 1,
) -> dict[str, Any]:
    """Run full 3D B-Rep tolerance-corner audit across all 10 residential machines."""
    base_root = root or project_root()
    if int(max_workers) > 1 and len(machine_ids) > 1:
        ctx = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(max_workers=int(max_workers), mp_context=ctx) as pool:
            rows = list(pool.map(_run_machine_worker, [(mid, str(base_root)) for mid in machine_ids]))
    else:
        rows = [run_machine_tolerance_audit(mid, root=base_root) for mid in machine_ids]
    all_ok = all(r["status"] == "pass" for r in rows)

    payload: dict[str, Any] = {
        "schema": TOLERANCE_AUDIT_SCHEMA,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "overall_status": "pass" if all_ok else "fail",
        "doorway_limit_mm": DOORWAY_MIN_DIM_LIMIT_MM,
        "notes": [
            "Every residential bench-pack machine is rebuilt as full 3D CadQuery B-Rep solids at nominal, tight_clearance_corner, and loose_envelope_corner parameter drift corners.",
            "Verifies zero solid interferences, single connected component, valid analytical kinematics, positive head/torso keep-out margins, and <= 760 mm interior doorway clearance across realistic CNC/FDM tolerance envelopes.",
        ],
        "machines": rows,
    }
    if not all_ok:
        bad = [f"{r['machine_id']}: {[c['failures'] for c in r['corners'] if c['failures']]}" for r in rows if r["status"] != "pass"]
        raise RuntimeError("Tolerance-corner B-Rep audit failed (not written): " + "; ".join(bad))

    validate_tolerance_audit_summary(payload)
    if write:
        out_path = base_root / "machines" / "tolerance-audit-summary.json"
        out_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        if (base_root / "machines" / "stress-resilience-summary.json").is_file():
            write_stress_resilience_markdown(base_root)
    return payload
