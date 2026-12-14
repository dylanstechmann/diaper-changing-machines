"""Adaptive multi-phase motion-cycle subdivision and swept-envelope validation."""

from __future__ import annotations

import math
from typing import Any

from .collisions import ShapeCache, bounds_dict, validate_assembly_pose
from .params import BaseMachineParams, MachineBuilder, MachinePose, MotionPhase


def _step_threshold(dof_name: str, max_translation_mm: float, max_rotation_deg: float, max_linear_slide_mm: float) -> float:
    if dof_name.endswith("_deg"):
        return max_rotation_deg
    if "slide" in dof_name or "plunge" in dof_name or "lift" in dof_name:
        return max_linear_slide_mm
    return max_translation_mm


def _poses_equal(a: dict[str, float], b: dict[str, float], tol: float = 1e-7) -> bool:
    keys = set(a) | set(b)
    return all(abs(float(a.get(k, 0.0)) - float(b.get(k, 0.0))) <= tol for k in keys)


def subdivide_motion_cycle(
    phases: list[MotionPhase],
    *,
    max_translation_mm: float = 20.0,
    max_rotation_deg: float = 15.0,
    max_linear_slide_mm: float = 5.0,
    max_samples: int = 36,
) -> tuple[list[MachinePose], dict[str, Any]]:
    """Dynamically subdivide multi-phase trajectories within a deterministic sample budget.

    Every phase start and end boundary is guaranteed to be sampled (including
    across discontinuous jumps where ``phases[i].start_pose != phases[i-1].end_pose``).
    Interior subdivisions scale by translation (<=20 mm), rotation (<=15 deg), and
    precision linear slide (<=5 mm) up to ``max_samples``.
    """
    if not phases:
        return [MachinePose(phase="nominal", t=0.0, dof_values={})], {
            "requested_steps": 1,
            "emitted_samples": 1,
            "budget_capped": False,
            "per_phase_steps": {},
        }

    raw_steps: list[int] = []
    emit_start: list[bool] = []
    for p_idx, ph in enumerate(phases):
        if p_idx == 0:
            emit_start.append(True)
        else:
            emit_start.append(not _poses_equal(phases[p_idx - 1].end_pose, ph.start_pose))
        all_keys = set(ph.start_pose) | set(ph.end_pose)
        needed = 1
        for k in all_keys:
            delta = abs(float(ph.end_pose.get(k, 0.0)) - float(ph.start_pose.get(k, 0.0)))
            thresh = _step_threshold(k, max_translation_mm, max_rotation_deg, max_linear_slide_mm)
            if delta > 1e-9:
                needed = max(needed, int(math.ceil(delta / thresh)))
        raw_steps.append(needed)

    # Extra boundary samples occur at p_idx == 0 and any discontinuous phase junction
    extra_starts = sum(1 for flag in emit_start if flag)
    total_raw_intervals = sum(raw_steps)
    min_intervals = len(phases)  # at least 1 interval per phase so every boundary is evaluated
    budget_intervals = max(min_intervals, max_samples - extra_starts)
    budget_capped = total_raw_intervals > budget_intervals

    if budget_capped:
        alloc = [1] * len(phases)
        remaining = budget_intervals - min_intervals
        excess = [max(0, s - 1) for s in raw_steps]
        total_excess = sum(excess)
        if total_excess > 0 and remaining > 0:
            # Largest-remainder proportional allocation (100% deterministic)
            quotas = [remaining * e / total_excess for e in excess]
            floors = [int(math.floor(q)) for q in quotas]
            for idx, fl in enumerate(floors):
                alloc[idx] += fl
            leftover = remaining - sum(floors)
            order = sorted(range(len(phases)), key=lambda i: (-(quotas[i] - floors[i]), i))
            for idx in order[:leftover]:
                alloc[idx] += 1
        steps_per_phase = alloc
    else:
        steps_per_phase = raw_steps

    poses: list[MachinePose] = []
    for ph, n_steps, include_start in zip(phases, steps_per_phase, emit_start):
        all_keys = sorted(set(ph.start_pose) | set(ph.end_pose))
        start_i = 0 if include_start else 1
        for step_i in range(start_i, n_steps + 1):
            t = step_i / float(n_steps)
            dofs = {
                k: round(
                    float(ph.start_pose.get(k, 0.0))
                    + t * (float(ph.end_pose.get(k, 0.0)) - float(ph.start_pose.get(k, 0.0))),
                    6,
                )
                for k in all_keys
            }
            poses.append(MachinePose(phase=ph.name, t=round(t, 4), dof_values=dofs))

    meta = {
        "thresholds": {
            "max_translation_mm": max_translation_mm,
            "max_rotation_deg": max_rotation_deg,
            "max_linear_slide_mm": max_linear_slide_mm,
        },
        "requested_samples": total_raw_intervals + extra_starts,
        "max_samples_budget": max_samples,
        "emitted_samples": len(poses),
        "budget_capped": budget_capped,
        "discontinuous_phase_junctions": extra_starts - 1,
        "per_phase_intervals": {ph.name: int(st) for ph, st in zip(phases, steps_per_phase)},
    }
    return poses, meta


def validate_trajectory(
    builder: MachineBuilder,
    params: BaseMachineParams,
    *,
    cache: ShapeCache | None = None,
    overlap_tolerance_mm3: float = 1e-2,
) -> dict[str, Any]:
    """Validate an entire adaptive multi-phase motion cycle with cached B-Rep checks."""
    sc = cache if cache is not None else ShapeCache()
    phases = builder.motion_cycle(params)
    poses, sub_meta = subdivide_motion_cycle(phases, max_samples=params.max_trajectory_samples)

    all_failures: list[dict[str, Any]] = []
    sample_summaries: list[dict[str, Any]] = []
    moving_min = [float("inf"), float("inf"), float("inf")]
    moving_max = [float("-inf"), float("-inf"), float("-inf")]
    overall_min_clearance = float("inf")
    worst_keepout: dict[str, dict[str, Any]] = {}
    nominal_parts: list[dict[str, Any]] = []
    static_checked = False

    for idx, pose in enumerate(poses):
        try:
            graph = builder.build_assembly(params, pose)
        except ValueError as exc:
            all_failures.append(
                {
                    "check": "mechanism_assembly_error",
                    "pose": pose.phase,
                    "t": pose.t,
                    "dof_values": pose.dof_values,
                    "message": str(exc),
                }
            )
            sample_summaries.append(
                {
                    "index": idx,
                    "phase": pose.phase,
                    "t": pose.t,
                    "dof_values": pose.dof_values,
                    "status": "fail",
                    "failure_count": 1,
                    "min_moving_clearance_mm": None,
                    "checked_pairs": 0,
                    "pruned_pairs": 0,
                }
            )
            continue
        res = validate_assembly_pose(
            graph,
            min_clearance_mm=params.minimum_clearance_mm,
            overlap_tolerance_mm3=overlap_tolerance_mm3,
            cache=sc,
            check_static_static_overlap=(not static_checked),
        )
        if not static_checked:
            nominal_parts = res["parts"]
            static_checked = True

        for pm in res["parts"]:
            if pm["moving"]:
                wb = pm["world_bounds"]
                for ax in range(3):
                    moving_min[ax] = min(moving_min[ax], wb["min_mm"][ax])
                    moving_max[ax] = max(moving_max[ax], wb["max_mm"][ax])

        mc = res["min_moving_clearance_mm"]
        if mc is not None and mc < overall_min_clearance:
            overall_min_clearance = mc

        for kc in res["keepout_clearances"]:
            zname = kc["zone"]
            cval = kc["min_clearance_mm"]
            if cval is not None:
                prev = worst_keepout.get(zname)
                if prev is None or cval < prev["min_clearance_mm"]:
                    worst_keepout[zname] = {
                        "zone": zname,
                        "zone_type": kc["zone_type"],
                        "min_clearance_mm": cval,
                        "required_mm": kc["required_mm"],
                        "nearest_part": kc["nearest_part"],
                        "worst_phase": pose.phase,
                        "worst_t": pose.t,
                    }

        all_failures.extend(res["failures"])
        sample_summaries.append(
            {
                "index": idx,
                "phase": pose.phase,
                "t": pose.t,
                "dof_values": pose.dof_values,
                "status": res["status"],
                "failure_count": len(res["failures"]),
                "min_moving_clearance_mm": mc,
                "checked_pairs": res["checked_pairs"],
                "pruned_pairs": res["pruned_pairs"],
            }
        )

    swept_envelope = (
        bounds_dict((moving_min[0], moving_min[1], moving_min[2], moving_max[0], moving_max[1], moving_max[2]))
        if math.isfinite(moving_min[0])
        else {"min_mm": [0.0, 0.0, 0.0], "max_mm": [0.0, 0.0, 0.0], "size_mm": [0.0, 0.0, 0.0]}
    )

    return {
        "status": "pass" if not all_failures else "fail",
        "subdivision": sub_meta,
        "samples_evaluated": len(poses),
        "failures": all_failures,
        "min_moving_clearance_mm": round(overall_min_clearance, 4) if math.isfinite(overall_min_clearance) else None,
        "worst_keepout_clearances": list(worst_keepout.values()),
        "swept_moving_envelope": swept_envelope,
        "nominal_parts": nominal_parts,
        "samples": sample_summaries,
        "cache_stats": sc.stats(),
    }
