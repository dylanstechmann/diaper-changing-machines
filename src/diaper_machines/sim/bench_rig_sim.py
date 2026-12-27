"""Non-mutating MuJoCo 4.1.0 Virtual Bench-Rig Rehearsals for all 10 Residential Bench-Pack Machines.

Covers ``M11``, ``M12``, ``M14``, ``M05``, ``M02``, ``M08``, ``M06``, ``M13``,
``M01``, and ``M03`` by executing simulated digital rehearsals of three core BTP
qualification procedures using the compiled machine MJCF assets WITHOUT mutating
canonical ``model.xml`` files:
1. ``BTP-01`` Breakaway / Pinch Anvil Rehearsal (S-beam compliance anvil placed in
   the active perineal stroke verifying magnetic breakaway trip on M11/M12/M13/M01/M03,
   passive spring ceiling on M08/M14, or motorized force-capped ceiling on M02/M05/M06).
2. ``BTP-02`` Power-Loss / Release Retraction Timing Rehearsal (true zero-gain/zero-bias
   power cut measuring simulated settling time to 90% passive retraction travel).
3. ``BTP-07/08`` 557 N (2.5x) Distributed Static Proof-Load Stability Rehearsal
   (floating-base scene — or wall-stud French-cleat weld on M05 — loaded to 557 N total
   vertical deck force via the R5 saddle, verifying chassis tilt < 3.0 deg and slip < 5.0 mm).

HONESTY BOUNDARY:
Every output carries ``simulation_rehearsal_only: true``, ``hardware_status: "unmeasured"``,
and ``bench_measurements: []``. Simulation rehearsals verify fixture geometry and test
sequences digitally and NEVER substitute for physical instrumented bench evidence.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.schemas import BENCH_PACK_MACHINES
from diaper_machines.core.collisions import aabb_of_shape, bounds_dict, check_assembly_connectivity, validate_assembly_pose
from diaper_machines.core.params import estimate_assembly_masses, load_hardware_reference, material_density_kg_m3, project_root
from diaper_machines.ledger import validate_no_host_paths, write_json_clean
from diaper_machines.sim.cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from diaper_machines.sim.gauntlets import (
    _jnt_dof_adr,
    _jnt_qpos_adr,
    compute_cycle_command,
    run_single_gauntlet_scenario,
)
from diaper_machines.sim.home_scenarios import (
    HOME_FLOOR_MU_SILICONE,
    _build_floating_base_scene,
    _hold_machine_actuators,
    _quat_tilt_deg,
)
from diaper_machines.sim.phantom_scene import build_phantom_scene
from diaper_machines.sim.safety_monitor_rig import SafetyMonitorConfig, SafetyMonitorRig, attach_safety_monitor_rig
from diaper_machines.test_rig.btp_rig_cad import (
    BTP_RIG_SUBASSEMBLY_GROUPS,
    build_btp_test_rig,
    check_rig_deck_fit,
    load_btp_rig_params,
    partition_btp_rig_subassemblies,
)

BTP_TEST_RIG_SUMMARY_SCHEMA = "diaper-changing-machines/btp-test-rig-summary/1"
FLAGSHIP_RIG_MACHINES: tuple[str, ...] = BENCH_PACK_MACHINES

# BTP-02 target retraction settling windows from docs/M*_BENCH_PROTOTYPE.md
_BTP02_MAX_RETRACT_TIME_S: dict[str, float] = {
    "m11": 0.50,
    "m12": 0.40,
    "m14": 0.40,
    "m05": 0.60,
    "m02": 0.60,
    "m08": 0.65,
    "m06": 0.60,
    "m13": 0.75,
    "m01": 0.60,
    "m03": 0.65,
}

_BTP02_EXPECTED_DIRECTION: dict[str, str] = {
    "m11": "downward_gravity_plus_return_spring",
    "m12": "upward_return_spring_plus_passive_bladder_vent",
    "m14": "passive_spring_return_to_neutral_rest",
    "m05": "passive_upward_scara_spring_retract_clear_of_deck",
    "m02": "passive_upward_track_arm_spring_retract",
    "m08": "passive_gravity_spring_return_bolster_to_0deg",
    "m06": "passive_upward_suitcase_arm_spring_retract",
    "m13": "counterweight_passive_rear_detent_swing_and_radial_retract",
    "m01": "passive_upward_spring_return_z_mast_retract",
    "m03": "passive_upward_twin_z_column_spring_retract",
}


def _file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _run_btp02_timed_retract_rehearsal(
    asset: CompiledMachineAsset,
    *,
    phantom_size: str = "nominal_12m",
    power_cut_s: float = 0.55,
    root: Path | None = None,
) -> dict[str, Any]:
    """Run mid-stroke power-cut rehearsal and measure 90%-retraction settling time (s)."""
    mid = asset.machine_id.lower()
    spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=root)
    attach_safety_monitor_rig(spec, asset, scene_meta, SafetyMonitorConfig())
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    monitor = SafetyMonitorRig(model, asset, scene_meta, SafetyMonitorConfig())

    dt = float(model.opt.timestep)
    t_settle = 0.25
    active_dur = 1.15
    total_dur = t_settle + active_dur
    n_steps = int(round(total_dur / dt))

    power_cut_done = False
    cut_time_s = t_settle + power_cut_s
    q_at_cut: dict[str, float] = {}
    post_cut_trace: list[tuple[float, dict[str, float]]] = []
    post_cut_peak_contact_n = 0.0

    for step in range(n_steps):
        t = step * dt
        data.qfrc_applied[:] = 0.0
        settle_done = t >= t_settle

        if settle_done and (not power_cut_done) and (t - t_settle) >= power_cut_s:
            power_cut_done = True
            cut_time_s = t
            for jname, _ in asset.power_loss_retract_joints:
                qadr = _jnt_qpos_adr(model, jname)
                if qadr >= 0:
                    q_at_cut[jname] = float(data.qpos[qadr])
            if model.nu > 0:
                model.actuator_gainprm[:, :] = 0.0
                model.actuator_biasprm[:, :] = 0.0
                data.ctrl[:] = 0.0

        if not power_cut_done:
            mode = "powered_hold" if not settle_done else "fault_mid_cycle_power_loss"
            t_cmd = 0.0 if not settle_done else (t - t_settle)
            ctrl_cmd, manual_qfrc = compute_cycle_command(
                mid, model, t_cmd, active_dur, mode=mode, intrusion_drive=False
            )
            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            for jname, tau in manual_qfrc.items():
                d_adr = _jnt_dof_adr(model, jname)
                if d_adr >= 0:
                    data.qfrc_applied[d_adr] += float(tau)
        elif model.nu > 0:
            data.ctrl[:] = 0.0

        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break

        if power_cut_done:
            post_cut_peak_contact_n = max(post_cut_peak_contact_n, float(snap.get("effector_normal_n", 0.0)))
            q_now = {}
            for jname, _ in asset.power_loss_retract_joints:
                qadr = _jnt_qpos_adr(model, jname)
                if qadr >= 0:
                    q_now[jname] = float(data.qpos[qadr])
            post_cut_trace.append((t - cut_time_s, q_now))

    # Measure simulated time from power cut until >= 90% of final retraction travel is completed
    joint_results: list[dict[str, Any]] = []
    worst_retract_time_s = 0.0
    all_retracted = bool(asset.power_loss_retract_joints)
    for jname, expected_sign in asset.power_loss_retract_joints:
        if jname not in q_at_cut or not post_cut_trace:
            all_retracted = False
            continue
        q0 = q_at_cut[jname]
        q_final = post_cut_trace[-1][1][jname]
        signed_disp = (q_final - q0) * float(expected_sign)
        j_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        is_hinge = j_id >= 0 and int(model.jnt_type[j_id]) == int(mujoco.mjtJoint.mjJNT_HINGE)
        retract_thresh = 0.025 if is_hinge else 0.005
        moved_safe = signed_disp > retract_thresh
        if not moved_safe:
            all_retracted = False
        target_90 = 0.90 * signed_disp
        t_90 = post_cut_trace[-1][0]
        if moved_safe:
            for dt_cut, qmap in post_cut_trace:
                if (qmap[jname] - q0) * float(expected_sign) >= target_90:
                    t_90 = dt_cut
                    break
        worst_retract_time_s = max(worst_retract_time_s, t_90)
        joint_results.append(
            {
                "joint": jname,
                "signed_retract_travel": round(signed_disp, 5),
                "sim_90pct_settle_time_s": round(t_90, 4),
                "retracted_away": moved_safe,
            }
        )

    target_max_s = _BTP02_MAX_RETRACT_TIME_S[mid]
    nan_free = bool(monitor.summary()["nan_free"])
    failures: list[str] = []
    if not nan_free:
        failures.append("non_finite_state")
    if not all_retracted:
        failures.append("incomplete_passive_retraction")
    if worst_retract_time_s > target_max_s:
        failures.append(f"retract_time_exceeded:{worst_retract_time_s:.4f}s>{target_max_s:.2f}s")
    if post_cut_peak_contact_n > 6.0:
        failures.append(f"post_cut_contact_exceeded:{post_cut_peak_contact_n:.2f}N>6.0N")
    passed = len(failures) == 0
    return {
        "test_id": "BTP-02",
        "rig_module": "R3 (Module B Optical Retraction Gate)",
        "expected_direction": _BTP02_EXPECTED_DIRECTION[mid],
        "target_max_retract_time_s": target_max_s,
        "sim_90pct_retract_time_s": round(worst_retract_time_s, 4),
        "sim_post_cut_peak_contact_n": round(post_cut_peak_contact_n, 4),
        "bladder_pressure_cap_kpa": asset.bladder_pressure_cap_kpa,
        "joint_retract_telemetry": joint_results,
        "nan_free": nan_free,
        "failures": failures,
        "rehearsal_status": "pass" if passed else "fail",
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "bench_measurements": [],
    }


def _run_btp07_08_proof_load_rehearsal(
    asset: CompiledMachineAsset,
    *,
    proof_load_total_n: float = 557.0,
    root: Path | None = None,
) -> dict[str, Any]:
    """Apply 557 N (2.5x working load) total vertical proof load on floating-base deck (or M05 wall-stud French-cleat weld)."""
    mid = asset.machine_id.lower()
    is_wall_mounted = mid == "m05"
    model, data, info = _build_floating_base_scene(
        asset,
        floor_mu=HOME_FLOOR_MU_SILICONE,
        phantom_size="toddler_p95",
        weld_to_wall=is_wall_mounted,
        root=root,
    )
    root_bid = int(info["root_bid"])
    fj_qadr = int(info["fj_qadr"])
    ctrl_ref = np.asarray(info["ctrl_ref"], dtype=np.float64)
    p0 = np.asarray(info["settled_pos"], dtype=np.float64)
    q0 = np.asarray(info["settled_quat"], dtype=np.float64)
    pel_x, pel_y = float(info["pelvis_xy_m"][0]), float(info["pelvis_xy_m"][1])
    bed_z = float(info["bed_z_m"])

    # The settled toddler_p95 phantom is already on the bed; add the remaining
    # downward distributed R5 proof-load force smoothly to reach 557.0 N total vertical deck load.
    phantom_weight_n = float(info["meta"].phantom_mass_kg) * 9.81
    extra_down_n = max(0.0, proof_load_total_n - phantom_weight_n)

    dt = float(model.opt.timestep)
    ramp_steps = int(round(0.60 / dt))
    dwell_steps = int(round(0.40 / dt))
    max_tilt_deg = 0.0
    max_slip_mm = 0.0
    nan_free = True
    zero_torque = np.zeros(3, dtype=np.float64)

    for step in range(ramp_steps + dwell_steps):
        frac = min(1.0, (step + 1) / max(1, ramp_steps))
        fz = -extra_down_n * frac
        data.qfrc_applied[:] = 0.0
        _hold_machine_actuators(model, data, ctrl_ref)
        cur_root = data.xpos[root_bid]
        apply_pt = np.array([cur_root[0] + pel_x, cur_root[1] + pel_y, cur_root[2] + bed_z], dtype=np.float64)
        mujoco.mj_applyFT(
            model,
            data,
            np.array([0.0, 0.0, fz], dtype=np.float64),
            zero_torque,
            apply_pt,
            root_bid,
            data.qfrc_applied,
        )
        mujoco.mj_step(model, data)
        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            nan_free = False
            break
        cur_p = data.qpos[fj_qadr : fj_qadr + 3]
        cur_q = data.qpos[fj_qadr + 3 : fj_qadr + 7]
        tilt = _quat_tilt_deg(q0, cur_q)
        slip_mm = float(math.hypot(cur_p[0] - p0[0], cur_p[1] - p0[1]) * 1000.0)
        max_tilt_deg = max(max_tilt_deg, tilt)
        max_slip_mm = max(max_slip_mm, slip_mm)

    extra_wall: dict[str, Any] = {}
    wall_ok = True
    if is_wall_mounted:
        mujoco.mj_forward(model, data)
        weld_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, str(info["weld_name"]))
        eq_rows = [
            i
            for i in range(int(data.nefc))
            if int(data.efc_type[i]) == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY) and int(data.efc_id[i]) == weld_id
        ]
        weld_f = np.zeros(6, dtype=np.float64)
        for k, row_idx in enumerate(eq_rows[:6]):
            weld_f[k] = float(data.efc_force[row_idx])
        from diaper_machines.machines.m05_wallmount_foldaway import M05WallMountBuilder

        m05_p = M05WallMountBuilder().load_params(root or project_root())
        cleat_dz_m = (1405.0 - (m05_p.cabinet_bottom_z_mm + 48.0)) * 0.001
        total_shear_n = float(abs(weld_f[2]))
        overturning_nm = float(abs(weld_f[4]))
        analytic_shear_n = float(info["total_loaded_mass_kg"] * 9.81 + extra_down_n)
        err_pct = 100.0 * abs(total_shear_n - analytic_shear_n) / max(1.0, analytic_shear_n)
        per_upper_bolt_pull_n = (overturning_nm / max(0.30, cleat_dz_m)) / 2.0
        wall_ok = err_pct <= 2.5
        extra_wall = {
            "wall_mount_proof_mode": "french_cleat_wall_stud_weld",
            "sim_wall_vertical_shear_n": round(total_shear_n, 2),
            "analytic_wall_vertical_shear_n": round(analytic_shear_n, 2),
            "shear_equilibrium_error_pct": round(err_pct, 2),
            "sim_per_upper_lag_bolt_pullout_n": round(per_upper_bolt_pull_n, 2),
        }

    failures: list[str] = []
    if not nan_free:
        failures.append("non_finite_state")
    if max_tilt_deg >= 3.0:
        failures.append(f"chassis_tilt_exceeded:{max_tilt_deg:.4f}deg>=3.0deg")
    if max_slip_mm >= 5.0:
        failures.append(f"horizontal_slip_exceeded:{max_slip_mm:.3f}mm>=5.0mm")
    if not wall_ok:
        failures.append(f"wall_shear_equilibrium_error:{extra_wall.get('shear_equilibrium_error_pct')}%")
    passed = len(failures) == 0
    return {
        "test_id": "BTP-07/BTP-08",
        "rig_module": (
            "R5 (Module D 557 N Wall-Stud French-Cleat Proof Rig)"
            if is_wall_mounted
            else "R5 (Module D 557 N Proof-Load Saddle)"
        ),
        "applied_total_vertical_load_n": round(proof_load_total_n, 1),
        "sim_max_chassis_tilt_deg": round(max_tilt_deg, 4),
        "sim_max_horizontal_slip_mm": round(max_slip_mm, 3),
        "nan_free": nan_free,
        "failures": failures,
        **extra_wall,
        "rehearsal_status": "pass" if passed else "fail",
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "bench_measurements": [],
    }


def run_machine_bench_rig_rehearsal(
    machine_id: str,
    *,
    root: Path | None = None,
    asset: CompiledMachineAsset | None = None,
) -> dict[str, Any]:
    """Run all 3 non-mutating MuJoCo virtual bench-rig rehearsals for one flagship machine."""
    base = root or project_root()
    mid = machine_id.strip().lower()
    if mid not in FLAGSHIP_RIG_MACHINES:
        raise ValueError(f"Unsupported bench-rig rehearsal machine {mid!r}; expected one of {FLAGSHIP_RIG_MACHINES}")

    compiled = asset or compile_machine_mjcf(mid, root=base, diaper_mode="standard_tabbed")
    xml_sha_before = _file_sha256(compiled.xml_path)

    # 1. BTP-01 Breakaway / Pinch Anvil Rehearsal (non-mutating intrusion anvil test)
    intr_rep = run_single_gauntlet_scenario(
        compiled,
        "fault_workspace_intrusion",
        phantom_size="nominal_12m",
        root=base,
    )
    intr_sum = intr_rep["summary"]
    btp01 = {
        "test_id": "BTP-01",
        "rig_module": "R2 (Module A S-Beam 0-50 N Compliance Anvil)",
        "has_magnetic_breakaway": bool(compiled.breakaway_welds),
        "sim_breakaway_tripped": bool(intr_sum["breakaway_tripped"]),
        "breakaway_trip_weld": intr_sum.get("breakaway_trip_weld"),
        "breakaway_trip_time_s": intr_sum.get("breakaway_trip_time_s"),
        "sim_peak_anvil_contact_n": round(float(intr_sum["peak_obstacle_contact_normal_n"]), 4),
        "sim_post_trip_residual_n": round(float(intr_sum["post_trip_peak_obstacle_normal_n"]), 4),
        "sim_peak_breakaway_load_n": round(float(intr_sum["peak_breakaway_load_n"]), 4),
        "nan_free": bool(intr_sum["nan_free"]),
        "failures": list(intr_rep.get("failures", [])),
        "rehearsal_status": str(intr_rep["status"]),
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "bench_measurements": [],
    }

    # 2. BTP-02 Timed Power-Loss / Release Retraction Rehearsal
    btp02 = _run_btp02_timed_retract_rehearsal(compiled, phantom_size="nominal_12m", root=base)

    # 3. BTP-07/08 557 N (2.5x) Static Bed Proof-Load Stability Rehearsal
    btp07_08 = _run_btp07_08_proof_load_rehearsal(compiled, proof_load_total_n=557.0, root=base)

    xml_sha_after = _file_sha256(compiled.xml_path)
    if xml_sha_before != xml_sha_after:
        raise RuntimeError(f"Non-mutating invariant violated: {compiled.xml_path.name} changed during rehearsal")

    all_pass = all(r["rehearsal_status"] == "pass" for r in (btp01, btp02, btp07_08))
    return {
        "machine_id": mid,
        "code": mid.upper(),
        "model_xml_sha256": xml_sha_before,
        "model_xml_unmutated": True,
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "overall_rehearsal_status": "pass" if all_pass else "fail",
        "rehearsals": {
            "btp_01_pinch_breakaway": btp01,
            "btp_02_power_loss_retract": btp02,
            "btp_07_08_proof_load_557n": btp07_08,
        },
    }


def build_and_write_btp_test_rig_summary(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/btp-test-rig-summary.json`` from live CAD + MuJoCo rehearsals."""
    base = root or project_root()
    params = load_btp_rig_params(base)
    hw_ref = load_hardware_reference(base)
    rig_graph = build_btp_test_rig(params)

    val = validate_assembly_pose(rig_graph, min_clearance_mm=0.0)
    conn = check_assembly_connectivity(rig_graph, max_gap_mm=2.5)
    deck_fit = check_rig_deck_fit(params, base)
    if conn["component_count"] != 1 or conn["floor_clips"] or val["failures"]:
        raise RuntimeError(
            f"BTP test rig CAD failed integrity gate (aborting rehearsals): "
            f"components={conn['component_count']}, floor_clips={conn['floor_clips']}, "
            f"interferences={val['failures']}"
        )
    failed_fits = [mid for mid, df in deck_fit.items() if not df["fit_pass"]]
    if failed_fits:
        raise RuntimeError(f"BTP test rig CAD failed multi-machine deck fit (aborting rehearsals): {failed_fits}")
    grouped = partition_btp_rig_subassemblies(rig_graph)
    masses = estimate_assembly_masses(rig_graph)
    rig_bounds = bounds_dict(aabb_of_shape(rig_graph.to_compound()))

    portable_rig_mass_kg = 0.0
    dxf_catalog: list[dict[str, Any]] = []
    printable_count = 0
    for pt in rig_graph.parts:
        if pt.printable:
            printable_count += 1
        if pt.dxf_profile_2d and pt.dxf_name:
            bb = aabb_of_shape(pt.shape)
            dims = sorted([bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]])
            dxf_catalog.append(
                {
                    "dxf_name": pt.dxf_name,
                    "part_name": pt.name,
                    "group_id": next(gid for gid, pts in grouped.items() if any(x.name == pt.name for x in pts)),
                    "material": pt.material,
                    "thickness_mm": round(dims[0], 1),
                    "hole_count": len(pt.dxf_holes_2d or []),
                    "cutout_count": len(pt.dxf_cutouts_2d or []),
                    "description": pt.description,
                }
            )
        if pt.name.startswith("mod_d_proof_deadweight_") or pt.name == "inert_calibration_mass_12_5kg":
            continue
        vol = float(pt.shape.Volume()) if (not pt.shape.isNull() and pt.shape.isValid()) else 0.0
        dens = material_density_kg_m3(pt.material, hw_ref)
        portable_rig_mass_kg += float(pt.mass_override_kg) if pt.mass_override_kg is not None else (vol * 1e-9) * dens

    subassemblies = []
    for gspec in BTP_RIG_SUBASSEMBLY_GROUPS:
        gid = gspec["group_id"]
        pts = grouped[gid]
        sub_mass = sum(
            float(pt.mass_override_kg)
            if pt.mass_override_kg is not None
            else (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw_ref)
            for pt in pts
        )
        subassemblies.append(
            {
                "group_id": gid,
                "title": gspec["title"],
                "maps_to_btp": list(gspec["maps_to_btp"]),
                "explode_offset_mm": list(gspec["explode_offset_mm"]),
                "part_count": len(pts),
                "est_mass_kg": round(sub_mass, 3),
                "notes": gspec["notes"],
            }
        )

    rehearsals_by_machine: dict[str, Any] = {}
    for mid in FLAGSHIP_RIG_MACHINES:
        rehearsals_by_machine[mid] = run_machine_bench_rig_rehearsal(mid, root=base)

    passed_count = sum(
        1
        for mrec in rehearsals_by_machine.values()
        for r in mrec["rehearsals"].values()
        if r["rehearsal_status"] == "pass"
    )
    total_count = sum(len(mrec["rehearsals"]) for mrec in rehearsals_by_machine.values())

    if passed_count != total_count or any(not df["fit_pass"] for df in deck_fit.values()):
        failed_details = [
            f"{mid}.{rname}:{r.get('failures', ['failed'])}"
            for mid, mrec in rehearsals_by_machine.items()
            for rname, r in mrec["rehearsals"].items()
            if r["rehearsal_status"] != "pass"
        ]
        failed_fits = [mid for mid, df in deck_fit.items() if not df["fit_pass"]]
        raise RuntimeError(
            f"BTP test rig summary failed checks (not written): rehearsals={passed_count}/{total_count} "
            f"({failed_details}), failed_deck_fits={failed_fits}"
        )

    payload = {
        "schema": BTP_TEST_RIG_SUMMARY_SCHEMA,
        "schema_version": 1,
        "mujoco_version": str(mujoco.__version__),
        "status_boundary": dict(STATUS_BOUNDARY),
        "simulation_rehearsal_only": True,
        "hardware_status": "unmeasured",
        "rig_cad_summary": {
            "config_path": "configs/btp_test_rig.json",
            "build_script": "scripts/build_btp_test_rig.py",
            "part_count": len(rig_graph.parts),
            "subassembly_count": len(subassemblies),
            "dxf_plate_count": len(dxf_catalog),
            "printable_stl_count": printable_count,
            "portable_rig_mass_kg": round(portable_rig_mass_kg, 3),
            "total_kit_mass_with_deadweights_kg": masses["total_estimated_mass_kg"],
            "bounds_mm": rig_bounds,
            "connectivity_components": conn["component_count"],
            "floor_clip_count": len(conn["floor_clips"]),
            "interference_count": len(val["failures"]),
            "deck_fit_verification": deck_fit,
            "subassemblies": subassemblies,
            "dxf_plate_catalog": dxf_catalog,
        },
        "mujoco_virtual_rehearsals": {
            "passed_checks": passed_count,
            "total_checks": total_count,
            "simulation_rehearsal_only": True,
            "hardware_status": "unmeasured",
            "machines": rehearsals_by_machine,
        },
    }
    from diaper_machines.safety_wiring import validate_btp_test_rig_summary

    validate_no_host_paths(payload, source="machines/btp-test-rig-summary.json")
    validate_btp_test_rig_summary(payload)
    write_json_clean(base / "machines" / "btp-test-rig-summary.json", payload)
    return payload
