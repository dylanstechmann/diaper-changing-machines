"""Wave 20 MuJoCo 4.1.0 Degraded-Hardware Resilience, Compound Dual-Fault Injection,
and 8-Seed Extended Corner-Case Perturbation Matrix across all 10 Residential Machines.

Zero-software fail-safe invariant:
- Every degraded-hardware and compound-fault test runs with software impedance/compliance
  STRICTLY DISABLED (``software_safety_reliance: false``) so passive return springs,
  counterweights, mechanical relief poppets, magnetic breakaways, and STO relays are
  proven standalone under wear, friction growth, soiled-stage mass gain, and frozen firmware.
- Canonical ``model.xml`` files on disk are NEVER mutated; all degradation and fault
  modifications happen purely in memory on compiled ``MjSpec`` / ``MjModel`` instances.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``bench_measurements: []``).
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.params import project_root
from diaper_machines.sim.bench_rig_sim import _BTP02_MAX_RETRACT_TIME_S
from diaper_machines.sim.cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from diaper_machines.sim.closed_loop_control import (
    M12_BLADDER_EFFECTIVE_AREA_M2,
    M12_RELIEF_CRACK_KPA,
    M12_UNREGULATED_BLOWER_STALL_KPA,
    PRIMARY_APPROACH_ACTUATOR,
    PneumaticReliefManifoldModel,
)
from diaper_machines.sim.gauntlets import (
    _apply_leg_wiggle_disturbance,
    _compute_dynamic_intrusion_obstacle_pos,
    compute_cycle_command,
    get_intrusion_obstacle_half_extents,
)
from diaper_machines.sim.phantom_scene import (
    DiaperVariation,
    PhantomPosePerturbation,
    PhantomSceneMetadata,
    build_phantom_scene,
)
from diaper_machines.sim.safety_monitor_rig import (
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
    audit_non_masked_bitmasks,
)
from diaper_machines.stress_resilience_ledger import (
    AUTOMATED_STRESS_MACHINES,
    RESIDENTIAL_STRESS_MACHINES,
    STRESS_PERTURBATION_SEEDS,
    STRESS_RESILIENCE_SCHEMA,
    validate_stress_resilience_summary,
    write_stress_resilience_markdown,
)

# Canonical hardware-degradation stress factors (applied strictly in memory)
DEGRADED_SPRING_STIFFNESS_SCALE = 0.80  # -20% spring/tendon relaxation from fatigue
DEGRADED_DAMPING_SCALE = 2.00           # 2.0x viscous rail/bearing drag from wear
DEGRADED_FRICTION_SCALE = 2.00          # 2.0x dry Coulomb joint friction
DEGRADED_SLIDE_FRICTION_ADD_N = 0.05    # Minimum added slide drag (N)
DEGRADED_HINGE_FRICTION_ADD_NM = 0.005  # Minimum added hinge drag (N*m)
DEGRADED_MOVING_MASS_SCALE = 1.25       # +25% soiled-stage / debris mass burden

# 8 deterministic corner-case perturbation profiles spanning newborn_p05, nominal_12m, toddler_p95
# (exceeds base gauntlet +-15 mm / +-10 deg / +-25% to +-20 mm / +-12 deg / +-30%!)
_EXTENDED_CORNER_PROFILES: tuple[dict[str, Any], ...] = (
    {"seed": 1, "phantom_size": "nominal_12m", "dx_mm": +20.0, "dy_mm": +18.0, "yaw_deg": +12.0, "mass_scale": 1.30, "friction_scale": 1.30, "tab_peel_scale": 1.30},
    {"seed": 2, "phantom_size": "nominal_12m", "dx_mm": -20.0, "dy_mm": -18.0, "yaw_deg": -12.0, "mass_scale": 0.70, "friction_scale": 0.70, "tab_peel_scale": 0.70},
    {"seed": 3, "phantom_size": "toddler_p95", "dx_mm": +18.0, "dy_mm": -16.0, "yaw_deg": +11.0, "mass_scale": 1.30, "friction_scale": 1.25, "tab_peel_scale": 1.30},
    {"seed": 4, "phantom_size": "toddler_p95", "dx_mm": -18.0, "dy_mm": +16.0, "yaw_deg": -11.0, "mass_scale": 0.75, "friction_scale": 1.30, "tab_peel_scale": 0.75},
    {"seed": 5, "phantom_size": "newborn_p05", "dx_mm": +20.0, "dy_mm": -20.0, "yaw_deg": -12.0, "mass_scale": 1.25, "friction_scale": 0.70, "tab_peel_scale": 1.25},
    {"seed": 6, "phantom_size": "newborn_p05", "dx_mm": -20.0, "dy_mm": +20.0, "yaw_deg": +12.0, "mass_scale": 0.70, "friction_scale": 1.25, "tab_peel_scale": 0.70},
    {"seed": 7, "phantom_size": "toddler_p95", "dx_mm": +15.0, "dy_mm": +20.0, "yaw_deg": -10.0, "mass_scale": 1.30, "friction_scale": 0.75, "tab_peel_scale": 1.30},
    {"seed": 8, "phantom_size": "nominal_12m", "dx_mm": -15.0, "dy_mm": -20.0, "yaw_deg": +12.0, "mass_scale": 1.20, "friction_scale": 1.30, "tab_peel_scale": 0.70},
)


def _named_joint_id(model: mujoco.MjModel, name: str) -> int:
    try:
        return int(model.joint(name).id)
    except KeyError:
        return -1


def _named_actuator_id(model: mujoco.MjModel, name: str) -> int:
    try:
        return int(model.actuator(name).id)
    except KeyError:
        return -1


def _named_body_id(model: mujoco.MjModel, name: str) -> int:
    try:
        return int(model.body(name).id)
    except KeyError:
        return -1


def apply_hardware_degradation(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    asset: CompiledMachineAsset,
    scene_meta: PhantomSceneMetadata,
    *,
    spring_stiffness_scale: float = DEGRADED_SPRING_STIFFNESS_SCALE,
    damping_scale: float = DEGRADED_DAMPING_SCALE,
    friction_scale: float = DEGRADED_FRICTION_SCALE,
    moving_mass_scale: float = DEGRADED_MOVING_MASS_SCALE,
) -> dict[str, int]:
    """Degrade machine-only return springs, passive tendons, joint damping/friction,
    and moving-stage masses in memory without touching phantom/diaper dynamics."""
    excluded_bodies = set(scene_meta.phantom_body_names) | set(scene_meta.diaper_body_names)
    retract_joint_names = {jn for jn, _ in asset.power_loss_retract_joints}

    springs_degraded = 0
    dofs_degraded = 0
    tendons_degraded = 0
    bodies_weighted = 0

    # 1. Degrade machine joints (return springs -20%, damping 2x, friction 2x + wear floor)
    for jid in range(int(model.njnt)):
        jtype = int(model.jnt_type[jid])
        if jtype not in (int(mujoco.mjtJoint.mjJNT_SLIDE), int(mujoco.mjtJoint.mjJNT_HINGE)):
            continue
        bid = int(model.jnt_bodyid[jid])
        bname = model.body(bid).name
        if bname in excluded_bodies:
            continue
        jname = model.joint(jid).name
        if jname in retract_joint_names or float(model.jnt_stiffness[jid]) > 0.0:
            model.jnt_stiffness[jid] *= float(spring_stiffness_scale)
            springs_degraded += 1
        dof_adr = int(model.jnt_dofadr[jid])
        if dof_adr >= 0:
            model.dof_damping[dof_adr] *= float(damping_scale)
            add_f = (
                DEGRADED_SLIDE_FRICTION_ADD_N
                if jtype == int(mujoco.mjtJoint.mjJNT_SLIDE)
                else DEGRADED_HINGE_FRICTION_ADD_NM
            )
            model.dof_frictionloss[dof_adr] = (
                float(model.dof_frictionloss[dof_adr]) * float(friction_scale) + add_f
            )
            dofs_degraded += 1

    # 2. Degrade passive tendons (e.g. M05/M09 gas-strut counterbalances)
    for tid in range(int(model.ntendon)):
        if float(model.tendon_stiffness[tid]) > 0.0:
            model.tendon_stiffness[tid] *= float(spring_stiffness_scale)
            tendons_degraded += 1
        if float(model.tendon_damping[tid]) > 0.0:
            model.tendon_damping[tid] *= float(damping_scale)

    # 3. Add +25% soiled-stage / debris mass & proportional inertia to moving machine bodies
    for bname in asset.moving_body_names:
        if bname in excluded_bodies:
            continue
        bid = _named_body_id(model, bname)
        if bid <= 0:
            continue
        model.body_mass[bid] *= float(moving_mass_scale)
        model.body_inertia[bid, :] *= float(moving_mass_scale)
        bodies_weighted += 1

    saved_qpos = data.qpos.copy()
    saved_qvel = data.qvel.copy()
    saved_act = data.act.copy() if model.na > 0 else None
    saved_ctrl = data.ctrl.copy() if model.nu > 0 else None
    saved_time = float(data.time)
    mujoco.mj_setConst(model, data)
    # MuJoCo mj_setConst leaves data.qpos at model.qpos_spring (often outside joint limits);
    # restore the exact caller state before recomputing kinematics/dynamics.
    data.qpos[:] = saved_qpos
    data.qvel[:] = saved_qvel
    if saved_act is not None:
        data.act[:] = saved_act
    if saved_ctrl is not None:
        data.ctrl[:] = saved_ctrl
    data.time = saved_time
    mujoco.mj_forward(model, data)
    return {
        "springs_degraded": springs_degraded,
        "dofs_degraded": dofs_degraded,
        "tendons_degraded": tendons_degraded,
        "bodies_weighted": bodies_weighted,
    }


def _run_power_loss_retract_probe(
    asset: CompiledMachineAsset,
    *,
    degraded: bool,
    phantom_size: str = "nominal_12m",
    power_cut_s: float = 0.70,
    root: Path | None = None,
) -> dict[str, Any]:
    """Run mid-stroke power-cut retraction probe (nominal or degraded hardware)."""
    mid = asset.machine_id.lower()
    spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=root)
    attach_safety_monitor_rig(spec, asset, scene_meta, SafetyMonitorConfig(enforce_non_masked_bitmasks=True))
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
    deg_counts = (
        apply_hardware_degradation(model, data, asset, scene_meta)
        if degraded
        else {"springs_degraded": 0, "dofs_degraded": 0, "tendons_degraded": 0, "bodies_weighted": 0}
    )
    monitor = SafetyMonitorRig(model, asset, scene_meta, SafetyMonitorConfig())

    dt = float(model.opt.timestep)
    t_settle = 0.25
    cmd_cycle_dur = 1.60
    post_cut_window_s = 2.20
    active_dur = power_cut_s + post_cut_window_s
    total_steps = int(round((t_settle + active_dur) / dt))
    power_cut_done = False
    cut_time_s = t_settle + power_cut_s
    q_home: dict[str, float] = {}
    for jname, _ in asset.power_loss_retract_joints:
        jid = _named_joint_id(model, jname)
        if jid >= 0:
            q_home[jname] = float(data.qpos[int(model.jnt_qposadr[jid])])
    q_at_cut: dict[str, float] = {}
    post_cut_trace: list[tuple[float, dict[str, float]]] = []
    post_cut_peak_contact_n = 0.0

    for step in range(total_steps):
        t = step * dt
        data.qfrc_applied[:] = 0.0
        settle_done = t >= t_settle

        if settle_done and (not power_cut_done) and (t - t_settle) >= power_cut_s:
            power_cut_done = True
            cut_time_s = t
            for jname, _ in asset.power_loss_retract_joints:
                jid = _named_joint_id(model, jname)
                if jid >= 0:
                    q_at_cut[jname] = float(data.qpos[int(model.jnt_qposadr[jid])])
            if model.nu > 0:
                model.actuator_gainprm[:, :] = 0.0
                model.actuator_biasprm[:, :] = 0.0
                data.ctrl[:] = 0.0

        if not power_cut_done:
            mode = "powered_hold" if not settle_done else "fault_mid_cycle_power_loss"
            t_cmd = 0.0 if not settle_done else (t - t_settle)
            ctrl_cmd, manual_qfrc = compute_cycle_command(
                mid, model, t_cmd, cmd_cycle_dur, mode=mode, intrusion_drive=False
            )
            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            for jname, tau in manual_qfrc.items():
                jid = _named_joint_id(model, jname)
                if jid >= 0:
                    data.qfrc_applied[int(model.jnt_dofadr[jid])] += float(tau)
        elif model.nu > 0:
            data.ctrl[:] = 0.0

        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break
        if power_cut_done:
            post_cut_peak_contact_n = max(post_cut_peak_contact_n, float(snap.get("effector_normal_n", 0.0)))
            q_now: dict[str, float] = {}
            for jname, _ in asset.power_loss_retract_joints:
                jid = _named_joint_id(model, jname)
                if jid >= 0:
                    q_now[jname] = float(data.qpos[int(model.jnt_qposadr[jid])])
            post_cut_trace.append((t - cut_time_s, q_now))

    worst_t90 = 0.0
    min_home_return_frac = 1.0
    all_retracted = bool(asset.power_loss_retract_joints)
    joint_rows: list[dict[str, Any]] = []
    for jname, expected_sign in asset.power_loss_retract_joints:
        if jname not in q_at_cut or not post_cut_trace:
            all_retracted = False
            min_home_return_frac = 0.0
            continue
        q0 = q_at_cut[jname]
        q_final = post_cut_trace[-1][1][jname]
        signed_disp = (q_final - q0) * float(expected_sign)
        dist_to_home = (q_home.get(jname, q0) - q0) * float(expected_sign)
        home_return_frac = (signed_disp / dist_to_home) if dist_to_home > 1e-6 else (1.0 if signed_disp > 0 else 0.0)
        min_home_return_frac = min(min_home_return_frac, home_return_frac)
        jid = _named_joint_id(model, jname)
        is_hinge = jid >= 0 and int(model.jnt_type[jid]) == int(mujoco.mjtJoint.mjJNT_HINGE)
        thresh = 0.025 if is_hinge else 0.005
        moved_safe = (signed_disp > thresh) and (home_return_frac >= 0.85)
        if not moved_safe:
            all_retracted = False
        target_90 = 0.90 * signed_disp
        t90 = post_cut_trace[-1][0]
        if signed_disp > thresh:
            for dt_c, qmap in post_cut_trace:
                if (qmap[jname] - q0) * float(expected_sign) >= target_90:
                    t90 = dt_c
                    break
        worst_t90 = max(worst_t90, t90)
        joint_rows.append(
            {
                "joint": jname,
                "signed_retract_travel": round(signed_disp, 5),
                "home_return_frac": round(home_return_frac, 4),
                "t90_s": round(t90, 4),
                "retracted_away": moved_safe,
            }
        )

    return {
        "bitmask_passed": bool(bitmask_audit["passed"]),
        "nan_free": bool(monitor.summary()["nan_free"]),
        "all_joints_retracted": bool(all_retracted),
        "t90_s": round(worst_t90, 4),
        "min_home_return_frac": round(min_home_return_frac, 4),
        "post_cut_window_s": post_cut_window_s,
        "post_cut_peak_contact_n": round(post_cut_peak_contact_n, 4),
        "joints": joint_rows,
        "degradation_applied": deg_counts,
    }


def run_degraded_hardware_power_loss(
    machine_ids: tuple[str, ...] = RESIDENTIAL_STRESS_MACHINES,
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Verify passive power-loss retraction under -20% spring relaxation, 2x damping/friction,
    and +25% moving-stage mass across all 10 residential bench-pack machines."""
    base_root = root or project_root()
    rows: list[dict[str, Any]] = []
    all_pass = True

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        nom = _run_power_loss_retract_probe(asset, degraded=False, phantom_size=phantom_size, root=base_root)
        deg = _run_power_loss_retract_probe(asset, degraded=True, phantom_size=phantom_size, root=base_root)
        nominal_limit = float(_BTP02_MAX_RETRACT_TIME_S[mid])
        # Under 0.80x spring + 2.0x damping, analytical overdamped tau=c/k scales by 2.50x;
        # enforce a stricter <= 1.75x nominal BTP-02 ceiling (capped at <= 1.00 s absolute).
        degraded_limit = min(1.0, round(nominal_limit * 1.75, 3))

        failures: list[str] = []
        if not (nom["bitmask_passed"] and deg["bitmask_passed"]):
            failures.append("bitmask_audit_failed")
        if not (nom["nan_free"] and deg["nan_free"]):
            failures.append("non_finite_state")
        if not nom["all_joints_retracted"]:
            failures.append("nominal_retraction_incomplete")
        if nom["t90_s"] > nominal_limit:
            failures.append(f"nominal_t90_exceeded:{nom['t90_s']:.4f}s>{nominal_limit:.3f}s")
        if not deg["all_joints_retracted"]:
            failures.append("degraded_retraction_incomplete")
        if deg["min_home_return_frac"] < 0.85:
            failures.append(f"degraded_return_incomplete:{deg['min_home_return_frac']:.3f}<0.85")
        if deg["t90_s"] > degraded_limit:
            failures.append(f"degraded_t90_exceeded:{deg['t90_s']:.4f}s>{degraded_limit:.3f}s")
        if deg["post_cut_peak_contact_n"] > 6.0:
            failures.append(f"degraded_post_cut_contact:{deg['post_cut_peak_contact_n']:.2f}N>6.0N")

        passed = len(failures) == 0
        if not passed:
            all_pass = False
        rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "nominal_t90_s": nom["t90_s"],
                "degraded_t90_s": deg["t90_s"],
                "nominal_btp02_limit_s": nominal_limit,
                "max_allowed_degraded_t90_s": degraded_limit,
                "min_home_return_frac": deg["min_home_return_frac"],
                "post_cut_window_s": deg["post_cut_window_s"],
                "post_cut_peak_contact_n": deg["post_cut_peak_contact_n"],
                "all_joints_retracted": deg["all_joints_retracted"],
                "degraded_joint_count": deg["degradation_applied"]["dofs_degraded"],
                "weighted_body_count": deg["degradation_applied"]["bodies_weighted"],
                "nan_free": bool(nom["nan_free"] and deg["nan_free"]),
                "status": "pass" if passed else "fail",
                "failures": failures,
            }
        )

    return {
        "status": "pass" if all_pass else "fail",
        "degradation_factors": {
            "spring_stiffness_scale": DEGRADED_SPRING_STIFFNESS_SCALE,
            "damping_scale": DEGRADED_DAMPING_SCALE,
            "friction_scale": DEGRADED_FRICTION_SCALE,
            "moving_mass_scale": DEGRADED_MOVING_MASS_SCALE,
        },
        "machines": rows,
    }


def run_compound_stall_then_power_cut(
    machine_ids: tuple[str, ...] = AUTOMATED_STRESS_MACHINES,
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> list[dict[str, Any]]:
    """Compound dual-fault: frozen-firmware saturated drive stall INTO non-masked obstacle,
    followed mid-jam by sudden 100% power cut (hardware STO relay opening)."""
    base_root = root or project_root()
    rows: list[dict[str, Any]] = []

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        obs_pos = _compute_dynamic_intrusion_obstacle_pos(asset, phantom_size=phantom_size, root=base_root)
        spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=base_root)
        rig_cfg = SafetyMonitorConfig(
            enforce_non_masked_bitmasks=True,
            enable_intrusion_obstacle=True,
            intrusion_obstacle_pos_m=obs_pos,
            intrusion_obstacle_half_extents_m=get_intrusion_obstacle_half_extents(mid),
            enable_breakaway_trip=True,
        )
        attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
        monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)

        act_name, _, _, stall_target = PRIMARY_APPROACH_ACTUATOR[mid]
        aid = _named_actuator_id(model, act_name)
        if aid < 0:
            raise RuntimeError(f"{mid} missing primary actuator {act_name!r}")

        dt = float(model.opt.timestep)
        t_settle = 0.25
        stall_cut_offset_s = 0.95
        post_cut_dur_s = 0.80
        total_steps = int(round((t_settle + stall_cut_offset_s + post_cut_dur_s) / dt))

        settle_done = False
        power_cut_done = False
        pre_cut_peak_obs_n = 0.0
        post_cut_peak_obs_n = 0.0
        post_cut_peak_phantom_n = 0.0
        post_cut_peak_act_force_n = 0.0
        q_at_cut: dict[str, float] = {}
        q_initial: dict[str, float] = {}

        for jname, _ in asset.power_loss_retract_joints:
            jid = _named_joint_id(model, jname)
            if jid >= 0:
                q_initial[jname] = float(data.qpos[int(model.jnt_qposadr[jid])])

        for _ in range(total_steps):
            t = float(data.time)
            data.qfrc_applied[:] = 0.0
            if not settle_done and t >= t_settle:
                settle_done = True
                monitor.begin_active_cycle()

            if settle_done and (not power_cut_done) and (t - t_settle) >= stall_cut_offset_s:
                power_cut_done = True
                for jname, _ in asset.power_loss_retract_joints:
                    jid = _named_joint_id(model, jname)
                    if jid >= 0:
                        q_at_cut[jname] = float(data.qpos[int(model.jnt_qposadr[jid])])
                if model.nu > 0:
                    model.actuator_gainprm[:, :] = 0.0
                    model.actuator_biasprm[:, :] = 0.0
                    data.ctrl[:] = 0.0

            if not power_cut_done:
                if not settle_done:
                    ctrl_cmd, _ = compute_cycle_command(
                        mid, model, 0.0, 1.40, mode="powered_hold", intrusion_drive=False
                    )
                else:
                    t_act = t - t_settle
                    ctrl_cmd, _ = compute_cycle_command(
                        mid,
                        model,
                        min(t_act, 0.42) if mid in ("m13", "m02", "m06") else t_act,
                        1.40,
                        mode="fault_workspace_intrusion",
                        intrusion_drive=True,
                    )
                    t_ramp_start = 0.36 if mid in ("m13", "m02", "m06") else 0.08
                    t_ramp_end = t_ramp_start + 0.46
                    if t_act >= t_ramp_start:
                        alpha = min(1.0, (t_act - t_ramp_start) / max(t_ramp_end - t_ramp_start, 1e-6))
                        lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
                        ctrl_cmd[aid] = max(lo, min(hi, stall_target * alpha))
                if model.nu > 0:
                    data.ctrl[:] = ctrl_cmd
            elif model.nu > 0:
                data.ctrl[:] = 0.0

            mujoco.mj_step(model, data)
            snap = monitor.sample_substep(model, data)
            if not snap["nan_free"]:
                break

            obs_n = float(snap.get("obstacle_normal_n", 0.0))
            eff_n = float(snap.get("effector_normal_n", 0.0))
            if not power_cut_done:
                pre_cut_peak_obs_n = max(pre_cut_peak_obs_n, obs_n)
            else:
                post_cut_peak_obs_n = max(post_cut_peak_obs_n, obs_n)
                post_cut_peak_phantom_n = max(post_cut_peak_phantom_n, eff_n)
                if model.nu > 0:
                    post_cut_peak_act_force_n = max(
                        post_cut_peak_act_force_n, float(np.max(np.abs(data.actuator_force)))
                    )

        # Verify primary retracting joints moved away from stroke/obstacle after STO power cut
        retracted_after_cut = bool(asset.power_loss_retract_joints)
        retract_disp_summary: dict[str, float] = {}
        for jname, expected_sign in asset.power_loss_retract_joints:
            jid = _named_joint_id(model, jname)
            if jid < 0 or jname not in q_at_cut:
                retracted_after_cut = False
                continue
            q_fin = float(data.qpos[int(model.jnt_qposadr[jid])])
            disp = (q_fin - q_at_cut[jname]) * float(expected_sign)
            retract_disp_summary[jname] = round(disp, 5)
            is_hinge = int(model.jnt_type[jid]) == int(mujoco.mjtJoint.mjJNT_HINGE)
            thresh = 0.015 if is_hinge else 0.003
            # Also accept if the joint was never extended off its safe home stop (e.g., passive secondary axis)
            dist_from_home = abs(q_fin - q_initial.get(jname, q_fin))
            if disp <= thresh and dist_from_home > thresh:
                retracted_after_cut = False

        summary = monitor.summary()
        stall_engaged = bool(summary["obstacle_contact_steps"] > 0 and pre_cut_peak_obs_n > 1.0)
        power_cut_unloaded = bool(power_cut_done and post_cut_peak_act_force_n <= 1e-3)

        failures: list[str] = []
        if not bitmask_audit["passed"]:
            failures.append("bitmask_audit_failed")
        if not summary["nan_free"]:
            failures.append("non_finite_state")
        if not stall_engaged:
            failures.append("stall_never_engaged_pre_cut")
        if not power_cut_unloaded:
            failures.append(f"actuators_not_unloaded_after_cut:{post_cut_peak_act_force_n:.3f}N")
        if not retracted_after_cut:
            failures.append(f"failed_retract_after_cut:{retract_disp_summary}")
        if post_cut_peak_phantom_n > 6.0:
            failures.append(f"post_cut_phantom_contact_high:{post_cut_peak_phantom_n:.2f}N")
        if summary["min_head_clearance_mm"] is not None and float(summary["min_head_clearance_mm"]) < 12.0:
            failures.append(f"head_clearance_violated:{summary['min_head_clearance_mm']:.1f}mm<12.0mm")
        if summary["min_torso_clearance_mm"] is not None and float(summary["min_torso_clearance_mm"]) < 10.0:
            failures.append(f"torso_clearance_violated:{summary['min_torso_clearance_mm']:.1f}mm<10.0mm")
        if asset.breakaway_welds:
            if not summary["breakaway_tripped"]:
                failures.append("breakaway_did_not_trip")
            if post_cut_peak_obs_n > 35.0:
                failures.append(f"post_cut_obs_force_high:{post_cut_peak_obs_n:.2f}N")
        else:
            if pre_cut_peak_obs_n > 65.0:
                failures.append(f"pre_cut_force_cap_exceeded:{pre_cut_peak_obs_n:.2f}N")
            if post_cut_peak_obs_n > max(12.0, pre_cut_peak_obs_n * 0.75):
                failures.append(f"post_cut_obs_did_not_unload:{post_cut_peak_obs_n:.2f}N")

        rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "scenario": "compound_stall_then_power_cut",
                "stalled_actuator": act_name,
                "has_magnetic_breakaway": bool(asset.breakaway_welds),
                "breakaway_tripped": bool(summary["breakaway_tripped"]),
                "stall_engaged": stall_engaged,
                "power_cut_unloaded": power_cut_unloaded,
                "retracted_after_cut": retracted_after_cut,
                "pre_cut_peak_obstacle_n": round(pre_cut_peak_obs_n, 2),
                "post_cut_peak_obstacle_n": round(post_cut_peak_obs_n, 2),
                "post_cut_peak_phantom_contact_n": round(post_cut_peak_phantom_n, 2),
                "post_cut_retract_disp": retract_disp_summary,
                "min_head_clearance_mm": summary["min_head_clearance_mm"],
                "min_torso_clearance_mm": summary["min_torso_clearance_mm"],
                "nan_free": bool(summary["nan_free"]),
                "status": "pass" if not failures else "fail",
                "failures": failures,
            }
        )

    return rows


def run_m12_stuck_blower_then_power_cut(
    *,
    root: Path | None = None,
    asset: CompiledMachineAsset | None = None,
) -> dict[str, Any]:
    """Compound M12 fault: 100% stuck-ON blower + extended 5-bar head -> sudden 12 V STO cut."""
    base_root = root or project_root()
    compiled = asset or compile_machine_mjcf("m12", root=base_root, diaper_mode="standard_tabbed")
    spec, scene_meta = build_phantom_scene(compiled, phantom_size="toddler_p95", root=base_root)
    rig_cfg = SafetyMonitorConfig(enforce_non_masked_bitmasks=True, enable_breakaway_trip=True)
    attach_safety_monitor_rig(spec, compiled, scene_meta, rig_cfg)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
    monitor = SafetyMonitorRig(model, compiled, scene_meta, rig_cfg, record_trace=False)
    manifold = PneumaticReliefManifoldModel(
        crack_pressure_kpa=float(compiled.bladder_pressure_cap_kpa or M12_RELIEF_CRACK_KPA)
    )

    blower_aid = _named_actuator_id(model, "low_pressure_blower")
    head_aid = _named_actuator_id(model, "head_plunge_drive")
    if blower_aid < 0 or head_aid < 0:
        raise RuntimeError("M12 MJCF missing 'low_pressure_blower' or 'head_plunge_drive'")
    blower_hi = float(model.actuator_ctrlrange[blower_aid, 1])
    model.actuator_forcelimited[blower_aid] = 1

    dt = float(model.opt.timestep)
    t_settle = 0.25
    t_cut_rel = 0.90
    post_cut_dur = 0.85
    total_steps = int(round((t_settle + t_cut_rel + post_cut_dur) / dt))

    settle_done = False
    power_cut_done = False
    cut_time_s = t_settle + t_cut_rel
    vent_to_0_5_s: float | None = None
    q_head_at_cut: float | None = None
    head_trace: list[tuple[float, float]] = []
    head_jname, head_sign = compiled.power_loss_retract_joints[0]
    head_jid = _named_joint_id(model, head_jname)

    for _ in range(total_steps):
        t = float(data.time)
        data.qfrc_applied[:] = 0.0
        if not settle_done and t >= t_settle:
            settle_done = True
            monitor.begin_active_cycle()

        if settle_done and (not power_cut_done) and (t - t_settle) >= t_cut_rel:
            power_cut_done = True
            cut_time_s = t
            if head_jid >= 0:
                q_head_at_cut = float(data.qpos[int(model.jnt_qposadr[head_jid])])
            model.actuator_gainprm[:, :] = 0.0
            model.actuator_biasprm[:, :] = 0.0
            data.ctrl[:] = 0.0

        if not settle_done:
            data.ctrl[:] = 0.0
            p_kpa = manifold.step(blower_duty=0.0, stuck_on=False, power_cut=False, dt=dt)
        elif not power_cut_done:
            data.ctrl[:] = 0.0
            data.ctrl[blower_aid] = blower_hi
            data.ctrl[head_aid] = 0.055
            p_kpa = manifold.step(blower_duty=1.0, stuck_on=True, power_cut=False, dt=dt)
        else:
            data.ctrl[:] = 0.0
            p_kpa = manifold.step(blower_duty=0.0, stuck_on=False, power_cut=True, dt=dt)
            if vent_to_0_5_s is None and p_kpa <= 0.5:
                vent_to_0_5_s = t - cut_time_s

        coupled_cap_n = max(0.5, p_kpa * 1000.0 * M12_BLADDER_EFFECTIVE_AREA_M2)
        model.actuator_forcerange[blower_aid, 0] = 0.0
        model.actuator_forcerange[blower_aid, 1] = coupled_cap_n

        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break
        if power_cut_done and head_jid >= 0:
            head_trace.append((t - cut_time_s, float(data.qpos[int(model.jnt_qposadr[head_jid])])))

    summary = monitor.summary()
    head_retracted = False
    head_t90 = post_cut_dur
    if q_head_at_cut is not None and head_trace:
        disp = (head_trace[-1][1] - q_head_at_cut) * float(head_sign)
        head_retracted = disp > 0.005
        if head_retracted:
            t90_target = 0.90 * disp
            for dt_c, qv in head_trace:
                if (qv - q_head_at_cut) * float(head_sign) >= t90_target:
                    head_t90 = dt_c
                    break

    vent_time = round(vent_to_0_5_s if vent_to_0_5_s is not None else post_cut_dur, 4)
    failures: list[str] = []
    if not bitmask_audit["passed"]:
        failures.append("bitmask_audit_failed")
    if not summary["nan_free"]:
        failures.append("non_finite_state")
    if manifold.peak_pressure_kpa >= 5.0:
        failures.append(f"manifold_pressure_exceeded_5kpa:{manifold.peak_pressure_kpa:.3f}")
    if not manifold.relief_vented:
        failures.append("relief_valve_never_vented")
    if vent_to_0_5_s is None or vent_time > 0.50:
        failures.append(f"vent_depressurization_slow:{vent_time:.4f}s>0.50s")
    if not head_retracted:
        failures.append("head_did_not_retract_after_cut")
    if summary["min_pelvis_z_m"] is not None and summary["min_pelvis_z_m"] < compiled.bed_top_z_m - 0.12:
        failures.append("phantom_dropped_below_bed")

    return {
        "machine_id": "m12",
        "code": "M12",
        "scenario": "m12_stuck_blower_then_power_cut",
        "unregulated_blower_stall_kpa": M12_UNREGULATED_BLOWER_STALL_KPA,
        "relief_crack_kpa": manifold.crack_pressure_kpa,
        "peak_manifold_pressure_kpa": round(manifold.peak_pressure_kpa, 3),
        "final_manifold_pressure_kpa": round(manifold.pressure_kpa, 3),
        "vent_to_0_5kpa_time_s": vent_time,
        "relief_valve_vented": bool(manifold.relief_vented),
        "head_retracted_away": bool(head_retracted),
        "head_retract_t90_s": round(head_t90, 4),
        "peak_bladder_to_phantom_normal_n": summary["peak_bolster_to_phantom_normal_n"],
        "nan_free": bool(summary["nan_free"]),
        "status": "pass" if not failures else "fail",
        "failures": failures,
    }


def run_extended_perturbation_matrix(
    machine_ids: tuple[str, ...] = RESIDENTIAL_STRESS_MACHINES,
    *,
    seeds: tuple[int, ...] = STRESS_PERTURBATION_SEEDS,
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Run an 8-seed extreme corner-case perturbation matrix (+-20 mm, +-12 deg,
    +-30% diaper properties, multi-phase leg-wiggle across newborn_p05/nominal_12m/toddler_p95)
    for all 10 residential bench-pack machines and report exact tail statistics."""
    base_root = root or project_root()
    profile_by_seed = {p["seed"]: p for p in _EXTENDED_CORNER_PROFILES}
    rows: list[dict[str, Any]] = []
    all_pass = True

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        eff_peaks: list[float] = []
        bol_peaks: list[float] = []
        head_clrs: list[float] = []
        torso_clrs: list[float] = []
        seeds_passed = 0
        all_nan_free = True
        worst_score = -1.0
        worst_seed_rec: dict[str, Any] = {}
        machine_failures: list[str] = []

        for seed in seeds:
            prof = profile_by_seed[int(seed)]
            pose_p = PhantomPosePerturbation(
                dx_mm=float(prof["dx_mm"]),
                dy_mm=float(prof["dy_mm"]),
                yaw_deg=float(prof["yaw_deg"]),
            )
            diap_v = DiaperVariation(
                mass_scale=float(prof["mass_scale"]),
                friction_scale=float(prof["friction_scale"]),
                tab_peel_scale=float(prof["tab_peel_scale"]),
            )
            spec, scene_meta = build_phantom_scene(
                asset,
                phantom_size=str(prof["phantom_size"]),
                pose_perturbation=pose_p,
                diaper_variation=diap_v,
                root=base_root,
            )
            rig_cfg = SafetyMonitorConfig(
                enforce_non_masked_bitmasks=True,
                enable_breakaway_trip=True,
                min_head_clearance_mm=12.0,
                min_torso_clearance_mm=10.0,
            )
            attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
            model = spec.compile()
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)

            bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
            monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)

            dt = float(model.opt.timestep)
            t_settle = 0.25
            active_dur = 1.10
            total_steps = int(round((t_settle + active_dur) / dt))
            settle_done = False

            for _ in range(total_steps):
                t = float(data.time)
                data.qfrc_applied[:] = 0.0
                if not settle_done and t >= t_settle:
                    settle_done = True
                    monitor.begin_active_cycle()

                if not settle_done:
                    ctrl_cmd, manual_qfrc = compute_cycle_command(
                        mid, model, 0.0, active_dur, mode="powered_hold"
                    )
                else:
                    t_act = t - t_settle
                    ctrl_cmd, manual_qfrc = compute_cycle_command(
                        mid, model, t_act, active_dur, mode="nominal_cycle"
                    )
                    _apply_leg_wiggle_disturbance(
                        model, data, scene_meta.wiggle_joint_names, t_act, seed=int(seed) + 100
                    )

                if model.nu > 0:
                    data.ctrl[:] = ctrl_cmd
                for jname, tau in manual_qfrc.items():
                    jid = _named_joint_id(model, jname)
                    if jid >= 0:
                        data.qfrc_applied[int(model.jnt_dofadr[jid])] += float(tau)

                mujoco.mj_step(model, data)
                snap = monitor.sample_substep(model, data)
                if not snap["nan_free"]:
                    break

            s = monitor.summary()
            eff_n = float(s["peak_moving_to_phantom_normal_n"])
            bol_n = float(s["peak_bolster_to_phantom_normal_n"])
            h_clr = float(s["min_head_clearance_mm"]) if s["min_head_clearance_mm"] is not None else 500.0
            t_clr = float(s["min_torso_clearance_mm"]) if s["min_torso_clearance_mm"] is not None else 500.0

            seed_fail: list[str] = []
            if not bitmask_audit["passed"]:
                seed_fail.append("bitmask_audit_failed")
            if not s["nan_free"]:
                all_nan_free = False
                seed_fail.append("non_finite_state")
            if eff_n > 35.0:
                seed_fail.append(f"effector_force:{eff_n:.1f}N>35N")
            if s["peak_pinch_opposing_force_n"] > 15.0:
                seed_fail.append(f"pinch_force:{s['peak_pinch_opposing_force_n']:.1f}N>15N")
            if h_clr < 12.0:
                seed_fail.append(f"head_clr:{h_clr:.1f}mm<12mm")
            if t_clr < 10.0:
                seed_fail.append(f"torso_clr:{t_clr:.1f}mm<10mm")
            if s["min_pelvis_z_m"] is not None and s["min_pelvis_z_m"] < asset.bed_top_z_m - 0.12:
                seed_fail.append("phantom_dropped_below_bed")

            if not seed_fail:
                seeds_passed += 1
            else:
                machine_failures.append(f"seed{seed}({prof['phantom_size']}):{','.join(seed_fail)}")

            eff_peaks.append(eff_n)
            bol_peaks.append(bol_n)
            head_clrs.append(h_clr)
            torso_clrs.append(t_clr)

            # Rank worst seed by highest effector contact, bolster load, or tightest keep-out margin (strictly monotonic)
            score = eff_n * 10.0 + bol_n * 0.25 + 1000.0 / max(min(h_clr, t_clr), 1.0)
            if score > worst_score:
                worst_score = score
                worst_seed_rec = {
                    "seed": int(seed),
                    "phantom_size": str(prof["phantom_size"]),
                    "dx_mm": float(prof["dx_mm"]),
                    "dy_mm": float(prof["dy_mm"]),
                    "yaw_deg": float(prof["yaw_deg"]),
                    "mass_scale": float(prof["mass_scale"]),
                    "friction_scale": float(prof["friction_scale"]),
                    "tab_peel_scale": float(prof["tab_peel_scale"]),
                    "peak_effector_normal_n": round(eff_n, 2),
                    "peak_bolster_normal_n": round(bol_n, 2),
                    "min_head_clearance_mm": round(h_clr, 2),
                    "min_torso_clearance_mm": round(t_clr, 2),
                }

        passed = (seeds_passed == len(seeds)) and all_nan_free
        if not passed:
            all_pass = False
        rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "seeds_total": len(seeds),
                "seeds_passed": seeds_passed,
                "all_nan_free": all_nan_free,
                "p50_effector_normal_n": round(float(np.percentile(eff_peaks, 50)), 2),
                "p95_effector_normal_n": round(float(np.percentile(eff_peaks, 95)), 2),
                "max_effector_normal_n": round(float(np.max(eff_peaks)), 2),
                "p95_bolster_normal_n": round(float(np.percentile(bol_peaks, 95)), 2),
                "max_bolster_normal_n": round(float(np.max(bol_peaks)), 2),
                "min_head_clearance_mm": round(float(np.min(head_clrs)), 2),
                "min_torso_clearance_mm": round(float(np.min(torso_clrs)), 2),
                "worst_seed": worst_seed_rec,
                "status": "pass" if passed else "fail",
                "failures": machine_failures,
            }
        )

    return {
        "status": "pass" if all_pass else "fail",
        "pose_envelope_mm": 20.0,
        "yaw_envelope_deg": 12.0,
        "diaper_variation_pct": 30.0,
        "machines": rows,
    }


def build_and_write_stress_resilience_summary(
    *,
    root: Path | None = None,
    write: bool = True,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Run all Wave 20 degraded-hardware, compound dual-fault, and 8-seed perturbation suites
    and write ``machines/stress-resilience-summary.json``."""
    base_root = root or project_root()
    compiled_cache: dict[str, CompiledMachineAsset] = dict(assets or {})
    for mid in RESIDENTIAL_STRESS_MACHINES:
        if mid not in compiled_cache:
            compiled_cache[mid] = compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")

    degraded = run_degraded_hardware_power_loss(root=base_root, assets=compiled_cache)
    stall_cut = run_compound_stall_then_power_cut(root=base_root, assets=compiled_cache)
    m12_comp = run_m12_stuck_blower_then_power_cut(root=base_root, asset=compiled_cache["m12"])
    pert_matrix = run_extended_perturbation_matrix(root=base_root, assets=compiled_cache)

    all_ok = (
        degraded["status"] == "pass"
        and all(r["status"] == "pass" for r in stall_cut)
        and m12_comp["status"] == "pass"
        and pert_matrix["status"] == "pass"
    )
    payload: dict[str, Any] = {
        "schema": STRESS_RESILIENCE_SCHEMA,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "mujoco_version": str(mujoco.__version__),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "software_safety_reliance": False,
        "bench_measurements": [],
        "overall_status": "pass" if all_ok else "fail",
        "notes": [
            "All degraded-hardware and compound dual-fault rollouts run with software impedance disabled (software_safety_reliance: false) to prove passive mechanical fail-safe margins standalone.",
            "Degraded-hardware power-loss retraction relaxes return springs/tendons to 80%, doubles joint damping and Coulomb friction (with a wear drag floor), and adds +25% soiled-stage moving mass in memory without mutating canonical model.xml files.",
            "Extended 8-seed perturbation sweeps test +-20 mm pose offsets, +-12 deg yaw, +-30% diaper variance, and multi-phase leg-wiggle impulses across newborn_p05, nominal_12m, and toddler_p95 in float64 CPU MuJoCo.",
        ],
        "degraded_hardware_power_loss": degraded,
        "compound_dual_faults": {
            "stall_then_power_cut": stall_cut,
            "m12_stuck_blower_then_power_cut": m12_comp,
        },
        "extended_perturbation_matrix": pert_matrix,
    }
    if not all_ok:
        detail_lines: list[str] = []
        for r in degraded["machines"]:
            if r["status"] != "pass":
                detail_lines.append(f"degraded[{r['machine_id']}]: {r['failures']}")
        for r in stall_cut:
            if r["status"] != "pass":
                detail_lines.append(f"stall_cut[{r['machine_id']}]: {r['failures']}")
        if m12_comp["status"] != "pass":
            detail_lines.append(f"m12_comp: {m12_comp['failures']}")
        for r in pert_matrix["machines"]:
            if r["status"] != "pass":
                detail_lines.append(f"pert[{r['machine_id']}]: {r['failures']}")
        raise RuntimeError("Stress resilience suite failed (not written): " + "; ".join(detail_lines))

    validate_stress_resilience_summary(payload)
    if write:
        out_path = base_root / "machines" / "stress-resilience-summary.json"
        out_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        if (base_root / "machines" / "tolerance-audit-summary.json").is_file():
            write_stress_resilience_markdown(base_root)
    return payload


if __name__ == "__main__":
    res = build_and_write_stress_resilience_summary(write=True)
    deg_ok = sum(r["status"] == "pass" for r in res["degraded_hardware_power_loss"]["machines"])
    sc_ok = sum(r["status"] == "pass" for r in res["compound_dual_faults"]["stall_then_power_cut"])
    m12_v = res["compound_dual_faults"]["m12_stuck_blower_then_power_cut"]["vent_to_0_5kpa_time_s"]
    p_ok = sum(int(r["seeds_passed"]) for r in res["extended_perturbation_matrix"]["machines"])
    p_tot = sum(int(r["seeds_total"]) for r in res["extended_perturbation_matrix"]["machines"])
    print(
        f"[stress_resilience] overall={res['overall_status']} "
        f"degraded={deg_ok}/10 compound_stall_cut={sc_ok}/8 "
        f"m12_vent={m12_v:.3f}s pert_trials={p_ok}/{p_tot}"
    )
