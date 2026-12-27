"""Multi-baseline, multi-axis perturbation, and mandatory fail-closed fault gauntlets
for non-humanoid diaper-changing machines in MuJoCo 4.1.0.

Scenarios executed per machine:
1. ``motors_off`` — true zero-gain/zero-bias passive baseline (gravity/springs/gas-struts only).
2. ``powered_hold`` — powered ready-state hold with supine phantom + diaper.
3. ``nominal_cycle`` — full smooth cosine-interpolated changing cycle.
4. ``perturbed_cycle`` — simultaneous multi-axis perturbations: shifted phantom pose
   (±15 mm, ±10 deg), synthetic hip/knee leg-wiggle impulses, and ±25% diaper
   mass/friction/tab-peel variations across deterministic seeds.
5. ``fault_mid_cycle_power_loss`` — true mid-stroke power cut (zeroed actuator gains &
   biases) verifying passive retraction AWAY from the phantom and zero drop impulse.
6. ``fault_workspace_intrusion`` — physical non-masked intrusion obstacle placed directly
   in the active stroke path verifying magnetic breakaway trip (M11, M01, M12, M13, M04)
   or physical spring/pressure/actuator force ceiling (M05, M08, M09, M14).

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.params import project_root

from .cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from .phantom_scene import (
    DiaperVariation,
    PhantomPosePerturbation,
    build_phantom_scene,
)
from .safety_monitor_rig import (
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
    audit_non_masked_bitmasks,
)

GAUNTLET_MACHINES: tuple[str, ...] = (
    "m11",
    "m01",
    "m08",
    "m05",
    "m12",
    "m13",
    "m04",
    "m09",
    "m14",
    "m02",
    "m03",
    "m06",
    "m07",
    "m10",
)


def _cosine_blend(t: float, t0: float, t1: float, v0: float, v1: float) -> float:
    if t <= t0:
        return v0
    if t >= t1 or t1 <= t0:
        return v1
    u = (t - t0) / (t1 - t0)
    s = 0.5 * (1.0 - math.cos(math.pi * u))
    return v0 + (v1 - v0) * s


def _act_id(model: mujoco.MjModel, name: str) -> int:
    return int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), name))


def _jnt_qpos_adr(model: mujoco.MjModel, name: str) -> int:
    jid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), name))
    return int(model.jnt_qposadr[jid]) if jid >= 0 else -1


def _jnt_dof_adr(model: mujoco.MjModel, name: str) -> int:
    jid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), name))
    return int(model.jnt_dofadr[jid]) if jid >= 0 else -1


def get_intrusion_obstacle_half_extents(machine_id: str) -> tuple[float, float, float]:
    """Return canonical intrusion obstacle half-extents (m) for ``machine_id``."""
    return (0.026, 0.020, 0.010) if machine_id.strip().lower() == "m14" else (0.045, 0.055, 0.024)


def compute_cycle_command(
    machine_id: str,
    model: mujoco.MjModel,
    t: float,
    cycle_duration_s: float,
    *,
    mode: str = "nominal_cycle",
    intrusion_drive: bool = False,
) -> tuple[np.ndarray, dict[str, float]]:
    """Compute actuator ``ctrl`` vector and optional manual caregiver generalized forces
    (for zero-motor machines M08/M14) at time ``t``."""
    ctrl = np.zeros(int(model.nu), dtype=np.float64)
    manual_qfrc: dict[str, float] = {}
    mid = machine_id.lower()

    if mode == "motors_off":
        return ctrl, manual_qfrc

    # Smooth normalized phase u in [0, 1]
    dur = max(cycle_duration_s, 0.4)
    # Ramp up -> engage -> retract
    if mode == "powered_hold":
        engage = 0.0
        sweep = 0.0
    elif intrusion_drive:
        # Smooth safe-zone approach into the intrusion obstacle to verify physical breakaway / force cap
        engage = _cosine_blend(t, 0.12, 0.85, 0.0, 1.0)
        sweep = _cosine_blend(t, 0.05, 0.38, 0.0, 1.0)
    elif mode == "fault_mid_cycle_power_loss":
        # Reach peak engagement cleanly by t = 0.55 s (power cut happens right after!)
        engage = _cosine_blend(t, 0.08, 0.50, 0.0, 1.0)
        sweep = _cosine_blend(t, 0.05, 0.45, 0.0, 1.0)
    else:
        # Full cycle: position -> engage -> hold/sweep -> retract
        if t < 0.25 * dur:
            sweep = _cosine_blend(t, 0.05 * dur, 0.25 * dur, 0.0, 1.0)
            engage = 0.0
        elif t < 0.72 * dur:
            sweep = 1.0 - 0.35 * math.sin(math.pi * (t - 0.25 * dur) / (0.47 * dur))
            engage = _cosine_blend(t, 0.25 * dur, 0.45 * dur, 0.0, 1.0)
        else:
            engage = _cosine_blend(t, 0.72 * dur, 0.92 * dur, 1.0, 0.0)
            sweep = _cosine_blend(t, 0.78 * dur, 0.98 * dur, 0.65, 0.0)

    def set_act(name: str, val: float) -> None:
        aid = _act_id(model, name)
        if aid >= 0:
            if bool(model.actuator_ctrllimited[aid]):
                lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
                val = max(lo, min(hi, val))
            ctrl[aid] = val

    if mid == "m11":
        # Keep shuttle aligned at aperture (0.0) during lift, gently tilt thigh bolster, lift elevator
        set_act("thigh_cam_drive", 0.24 * sweep)
        set_act("shuttle_drive", 0.0 if engage > 0.05 else 0.06 * math.sin(2.0 * math.pi * t / dur))
        set_act("elevator_drive", (0.088 if intrusion_drive else 0.062) * engage)
    elif mid == "m01":
        if intrusion_drive:
            # Keep X/Y directly over intrusion obstacle and plunge Z straight down into it
            set_act("corexy_base_a", 0.0)
            set_act("corexy_base_b", 0.0)
            set_act("z_plunge_drive", 0.105 * engage)
        else:
            set_act("corexy_base_a", -0.09 * sweep)
            set_act("corexy_base_b", 0.032 * math.sin(2.0 * math.pi * sweep))
            set_act("z_plunge_drive", 0.095 * engage)
    elif mid == "m08":
        # Purely mechanical (nu == 0): gentle caregiver foot-pedal torque + hand-crank torque
        if mode != "powered_hold":
            manual_qfrc["foot_pedal_crank"] = (2.8 if intrusion_drive else 3.2) * engage
            manual_qfrc["hand_crank_roller"] = 1.2 * sweep
    elif mid == "m05":
        set_act("dual_gas_strut_equilibrium", 0.0)  # Deployed horizontal
        if intrusion_drive:
            # Lower arm directly down onto obstacle positioned under parked/extended wipe head
            set_act("arm_rail_drive", -0.34 * engage)
            set_act("arm_shoulder_drive", 0.45 * sweep)
            set_act("arm_elbow_drive", -0.10 * sweep)
        else:
            set_act("arm_rail_drive", -0.32 * engage)
            set_act("arm_shoulder_drive", 0.65 * sweep)
            set_act("arm_elbow_drive", -0.18 * sweep)
    elif mid == "m12":
        set_act("low_pressure_blower", 0.022 * engage)
        if intrusion_drive:
            set_act("base_parallel_drive_y", 0.0)
            set_act("head_plunge_drive", 0.066 * engage)
        else:
            set_act("base_parallel_drive_y", -0.065 * sweep)
            set_act("head_plunge_drive", 0.060 * engage)
    elif mid == "m13":
        if intrusion_drive:
            # Stage orbital positioning smoothly, let swing damp, then extend radial plunge into obstacle
            orbit_u = _cosine_blend(t, 0.04, 0.34, 0.0, 1.0)
            rad_u = _cosine_blend(t, 0.44, 0.98, 0.0, 1.0)
            set_act("orbital_friction_drive", 0.92 * orbit_u)
            set_act("radial_spring_drive", 0.078 * rad_u)
        else:
            set_act("orbital_friction_drive", 0.95 * sweep)
            set_act("radial_spring_drive", 0.065 * engage)
    elif mid == "m04":
        set_act("geneva_motor", 0.0 if (intrusion_drive or engage > 0.1) else 0.18 * sweep)
        set_act("st3_clean_drive", 0.102 * engage)
        set_act("st2_peel_drive", 0.085 * engage)
        set_act("st4_apply_drive", 0.085 * engage)
    elif mid == "m09":
        set_act("canopy_gas_strut_equilibrium", 0.0)  # Canopy held open
        set_act("front_3tendon_winch", 0.72 * engage)
        set_act("rear_3tendon_winch", 0.72 * engage)
    elif mid == "m14":
        # Purely mechanical tabletop cradle (nu == 0): gentle caregiver finger-wrap torque (<= 8.5 N) & treadle
        if mode != "powered_hold":
            manual_qfrc["wrap_wing_front_hinge"] = (0.48 if intrusion_drive else 0.46) * engage
            manual_qfrc["wrap_wing_rear_hinge"] = 0.46 * engage
            manual_qfrc["foot_treadle_wipe_ratchet"] = 1.8 * sweep
    elif mid == "m02":
        if intrusion_drive:
            # Swing telescoping wipe arm out over obstacle, then plunge down gently into obstacle
            yaw_u = _cosine_blend(t, 0.04, 0.36, 0.0, 1.0)
            plunge_u = _cosine_blend(t, 0.40, 0.96, 0.0, 1.0)
            set_act("arm_yaw_drive", 0.78 * yaw_u)
            set_act("arm_mast_drive", -0.078 * plunge_u)
        else:
            set_act("arm_yaw_drive", 0.78 * sweep)
            set_act("arm_mast_drive", -0.068 * engage)
    elif mid == "m03":
        if intrusion_drive:
            # Plunge front 5-DOF quick-change magnetic breakaway toolhead straight into obstacle
            set_act("front_arm_z_drive", -0.108 * engage)
            set_act("rear_arm_z_drive", 0.0)
        else:
            set_act("front_arm_z_drive", -0.090 * engage)
            set_act("rear_arm_z_drive", -0.085 * engage)
    elif mid == "m06":
        if intrusion_drive:
            yaw_u = _cosine_blend(t, 0.04, 0.36, 0.0, 1.0)
            plunge_u = _cosine_blend(t, 0.40, 0.96, 0.0, 1.0)
            set_act("arm_yaw_drive", 0.74 * yaw_u)
            set_act("arm_mast_drive", -0.076 * plunge_u)
        else:
            set_act("arm_yaw_drive", 0.74 * sweep)
            set_act("arm_mast_drive", -0.064 * engage)
    elif mid == "m07":
        if intrusion_drive:
            # Hold carriage directly over active bay obstacle and plunge shared breakaway Z-mast down
            set_act("carriage_x_drive", 0.0)
            set_act("mast_z_drive", 0.108 * engage)
        else:
            set_act("carriage_x_drive", 0.028 * math.sin(2.0 * math.pi * sweep))
            set_act("mast_z_drive", 0.095 * engage)
    elif mid == "m10":
        if intrusion_drive:
            # Hold cradle pallet indexed under Arch 3 and plunge Arch 3 breakaway head into obstacle
            set_act("roller_bed_drive", 0.0)
            set_act("arch3_clean_drive", 0.102 * engage)
        else:
            set_act("roller_bed_drive", 0.025 * math.sin(2.0 * math.pi * sweep))
            set_act("arch3_clean_drive", 0.092 * engage)
    else:
        for aid in range(int(model.nu)):
            lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
            ctrl[aid] = lo + 0.5 * (hi - lo) * engage

    return ctrl, manual_qfrc


def _body_col_aabb(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    bid: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute world-frame 3D AABB of a body's group=3 collision hulls."""
    bmin = np.array([math.inf, math.inf, math.inf], dtype=np.float64)
    bmax = np.array([-math.inf, -math.inf, -math.inf], dtype=np.float64)
    for gid in range(int(model.ngeom)):
        if int(model.geom_bodyid[gid]) != bid or int(model.geom_group[gid]) != 3:
            continue
        mid_m = int(model.geom_dataid[gid])
        if mid_m >= 0 and int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_MESH):
            va = int(model.mesh_vertadr[mid_m])
            vn = int(model.mesh_vertnum[mid_m])
            vw = model.mesh_vert[va : va + vn] @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid]
            bmin = np.minimum(bmin, np.min(vw, axis=0))
            bmax = np.maximum(bmax, np.max(vw, axis=0))
        else:
            p = data.geom_xpos[gid]
            r = max(float(model.geom_rbound[gid]), 0.01)
            bmin = np.minimum(bmin, p - r)
            bmax = np.maximum(bmax, p + r)
    if not np.all(np.isfinite(bmin)):
        p = data.xpos[bid]
        return p - 0.02, p + 0.02
    return bmin, bmax


def _compute_dynamic_intrusion_obstacle_pos(
    asset: CompiledMachineAsset,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
) -> tuple[float, float, float]:
    """Probe the active effector's exact world position along its working stroke so
    the intrusion obstacle sits directly in the advancing collision corridor."""
    spec, meta = build_phantom_scene(asset, phantom_size=phantom_size, root=root)
    attach_safety_monitor_rig(spec, asset, meta, SafetyMonitorConfig(enable_intrusion_obstacle=False))
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    mid = asset.machine_id.lower()
    # Find the primary active-effector contact site (preferring breakaway/head sites over pneumatic bladders)
    site_pos = None
    preferred_site = {
        "m12": "ultralight_breakaway_head_contact_site",
    }.get(mid)
    if preferred_site is not None:
        psid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), preferred_site))
        if psid >= 0:
            site_pos = data.site_xpos[psid].copy()
    if site_pos is None:
        for sid in range(int(model.nsite)):
            sname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_SITE), sid) or ""
            if sname.endswith("_contact_site"):
                site_pos = data.site_xpos[sid].copy()
                break

    if site_pos is None:
        return asset.intrusion_target_m

    if mid == "m11":
        # Elevator cassette stage rises +Z by ~56 mm from its resting AABB top; place obstacle 22 mm above resting top!
        bid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "elevator_cassette_stage"))
        if bid >= 0:
            bmin, bmax = _body_col_aabb(model, data, bid)
            return (float(0.5 * (bmin[0] + bmax[0])), float(0.5 * (bmin[1] + bmax[1])), float(bmax[2]) + 0.046)
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) + 0.042)
    if mid == "m01":
        # Toolhead plunges -Z by 110 mm directly under park X/Y; place obstacle 80 mm below site!
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.080)
    if mid == "m12":
        # Ultra-light breakaway head plunges -Z by 68 mm; place obstacle 42 mm below head contact site!
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.042)
    if mid == "m13":
        # Simulate C-arm orbited forward (+0.92 rad ~ +52 deg -> vertical overhead) and place obstacle
        # 22 mm cleanly below the breakaway head's collision AABB bottom so orbital swing arrives clear,
        # then radial plunge advances straight into the obstacle!
        q_adr = _jnt_qpos_adr(model, "carm_orbital_theta")
        bid_h = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "carm_breakaway_head"))
        if q_adr >= 0 and bid_h >= 0:
            data.qpos[q_adr] = 0.92
            mujoco.mj_forward(model, data)
            bmin, bmax = _body_col_aabb(model, data, bid_h)
            return (
                float(0.5 * (bmin[0] + bmax[0])),
                float(0.5 * (bmin[1] + bmax[1])),
                float(bmin[2]) - 0.022 - 0.024,
            )
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.095)
    if mid == "m04":
        # Station 3 clean head plunges -Z by 110 mm; place obstacle 72 mm below st3 contact site!
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.078)
    if mid == "m05":
        # Assist arm lowers -Z by 340 mm and yaws +0.45 rad; probe mid-pose site position!
        q_z = _jnt_qpos_adr(model, "arm_rail_z")
        q_sh = _jnt_qpos_adr(model, "arm_shoulder_yaw")
        if q_z >= 0 and q_sh >= 0:
            data.qpos[q_z] = -0.18
            data.qpos[q_sh] = 0.45
            mujoco.mj_forward(model, data)
            for sid in range(int(model.nsite)):
                sname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_SITE), sid) or ""
                if sname.endswith("_contact_site"):
                    site_pos = data.site_xpos[sid].copy()
                    break
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.065)
    if mid == "m08":
        # Mechanical thigh bolster tilts upward (+Z) with maximum lift at the foot-end (+Y);
        # probe the bolster's top surface at its lateral foot-end (x > 0.14, clear of phantom thighs)
        # so the obstacle bottom sits cleanly above settled rest height and inside the active lift!
        bid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "mechanical_thigh_bolster"))
        q_bol = _jnt_qpos_adr(model, "thigh_tilt_bolster")
        if bid >= 0 and q_bol >= 0:
            def _bol_verts() -> np.ndarray:
                pts = []
                for gid in range(int(model.ngeom)):
                    if int(model.geom_bodyid[gid]) == bid and int(model.geom_group[gid]) == 3:
                        mm = int(model.geom_dataid[gid])
                        if mm >= 0:
                            va, vn = int(model.mesh_vertadr[mm]), int(model.mesh_vertnum[mm])
                            pts.append(model.mesh_vert[va : va + vn] @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid])
                return np.vstack(pts) if pts else np.zeros((1, 3))

            v0 = _bol_verts()
            data.qpos[q_bol] = 0.22
            mujoco.mj_forward(model, data)
            v1 = _bol_verts()
            data.qpos[q_bol] = 0.0
            mujoco.mj_forward(model, data)
            y_hi = float(np.max(v0[:, 1]))
            mask = (v0[:, 0] > 0.14) & (v0[:, 0] < 0.23) & (v0[:, 1] > y_hi - 0.06)
            if np.any(mask):
                z_rest_top = float(np.max(v0[mask, 2]))
                z_peak_top = float(np.max(v1[mask, 2]))
                x_mid = float(0.5 * (np.min(v0[mask, 0]) + np.max(v0[mask, 0])))
                y_mid = float(0.5 * (np.min(v0[mask, 1]) + np.max(v0[mask, 1])))
                # Place obstacle bottom 6 mm above static rest top (strictly clear of rest=0.0, hit by active lift across all phantom weights)
                lift_span = max(0.010, z_peak_top - z_rest_top)
                obs_bot = z_rest_top + min(0.0065, 0.35 * lift_span)
                return (x_mid, y_mid, obs_bot + 0.024)
        return (0.185, 0.310, 0.990)
    if mid == "m09":
        # Front continuum arm bends inward (-X in MuJoCo from +X front); probe mid-bend!
        q_b = _jnt_qpos_adr(model, "continuum_front_bend")
        if q_b >= 0:
            data.qpos[q_b] = 0.42
            mujoco.mj_forward(model, data)
            for sid in range(int(model.nsite)):
                sname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_SITE), sid) or ""
                if sname.startswith("continuum_front_arm") and sname.endswith("_contact_site"):
                    site_pos = data.site_xpos[sid].copy()
                    break
        return (float(site_pos[0]) - 0.015, float(site_pos[1]), float(site_pos[2]))
    if mid == "m14":
        # Manual foot-treadle wipe ratchet sweeps cleanly downward (-Z) away from the phantom;
        # place a compact foot-space intrusion block cleanly beneath the resting treadle tip (zero t=0 overlap)!
        bid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "foot_treadle_pedal"))
        q_tr = _jnt_qpos_adr(model, "foot_treadle_wipe_ratchet")
        if bid >= 0 and q_tr >= 0:
            def _tr_verts() -> np.ndarray:
                pts = []
                for gid in range(int(model.ngeom)):
                    if int(model.geom_bodyid[gid]) == bid and int(model.geom_group[gid]) == 3:
                        mm = int(model.geom_dataid[gid])
                        if mm >= 0:
                            va, vn = int(model.mesh_vertadr[mm]), int(model.mesh_vertnum[mm])
                            pts.append(model.mesh_vert[va : va + vn] @ data.geom_xmat[gid].reshape(3, 3).T + data.geom_xpos[gid])
                return np.vstack(pts) if pts else np.zeros((1, 3))

            v0 = _tr_verts()
            y_hi = float(np.max(v0[:, 1]))
            tip = v0[:, 1] > (y_hi - 0.05)
            if np.any(tip):
                z_tip_bot = float(np.min(v0[tip, 2]))
                x_mid = float(0.5 * (np.min(v0[tip, 0]) + np.max(v0[tip, 0])))
                # Place compact block (half_z=0.010, half_y=0.020) under outer tip with 7 mm clearance below rest
                obs_top = max(0.021, z_tip_bot - 0.007)
                return (x_mid, y_hi - 0.004, obs_top - 0.010)
        return (0.175, 0.568, 0.022)
    if mid in ("m02", "m06"):
        # Swing arm forward to equilibrium yaw and place obstacle cleanly below the wipe-head collision AABB bottom
        # so the yaw sweep arrives clear and the -Z plunge contacts cleanly with force-capped actuation!
        yaw_target = 0.64 if mid == "m02" else 0.60
        body_name = "pod_arm_swing_head" if mid == "m02" else "suitcase_arm_swing_head"
        q_yaw = _jnt_qpos_adr(model, "arm_yaw_hinge")
        bid_h = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), body_name))
        if q_yaw >= 0 and bid_h >= 0:
            data.qpos[q_yaw] = yaw_target
            mujoco.mj_forward(model, data)
            # Probe contact site at swung pose to place obstacle squarely under the distal wipe roller
            for sid in range(int(model.nsite)):
                sname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_SITE), sid) or ""
                if sname.endswith("_contact_site"):
                    site_pos = data.site_xpos[sid].copy()
                    break
            bmin, _ = _body_col_aabb(model, data, bid_h)
            obs_top = float(bmin[2]) - 0.016
            return (float(site_pos[0]), float(site_pos[1]), obs_top - 0.024)
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.055)
    if mid == "m03":
        # Front 5-DOF quick-change magnetic breakaway toolhead plunges -Z by ~70 mm; place obstacle 24 mm below AABB bottom!
        bid_h = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "bench_arm_front_breakaway"))
        if bid_h >= 0:
            bmin, bmax = _body_col_aabb(model, data, bid_h)
            return (float(0.5 * (bmin[0] + bmax[0])), float(0.5 * (bmin[1] + bmax[1])), float(bmin[2]) - 0.024 - 0.024)
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.065)
    if mid == "m07":
        # Shared MultiBay magnetic breakaway toolhead plunges -Z by ~60 mm; place obstacle 26 mm below AABB bottom!
        bid_h = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "shared_breakaway_toolhead"))
        if bid_h >= 0:
            bmin, bmax = _body_col_aabb(model, data, bid_h)
            return (float(0.5 * (bmin[0] + bmax[0])), float(0.5 * (bmin[1] + bmax[1])), float(bmin[2]) - 0.026 - 0.024)
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.075)
    if mid == "m10":
        # Arch 3 wash-wipe-dry magnetic breakaway head plunges -Z by ~54 mm; place obstacle 24 mm below AABB bottom!
        bid_h = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "arch3_breakaway_head"))
        if bid_h >= 0:
            bmin, bmax = _body_col_aabb(model, data, bid_h)
            return (float(0.5 * (bmin[0] + bmax[0])), float(0.5 * (bmin[1] + bmax[1])), float(bmin[2]) - 0.024 - 0.024)
        return (float(site_pos[0]), float(site_pos[1]), float(site_pos[2]) - 0.075)
    return asset.intrusion_target_m


def _apply_leg_wiggle_disturbance(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    wiggle_joints: tuple[str, ...],
    t: float,
    seed: int,
) -> None:
    """Inject realistic bounded synthetic leg-wiggle torque impulses on phantom hips/knees."""
    phase_off = (seed % 7) * 0.65
    for idx, jname in enumerate(wiggle_joints):
        d_adr = _jnt_dof_adr(model, jname)
        if d_adr < 0:
            continue
        freq = 2.4 + 0.45 * idx
        amp = 0.55 if "hip" in jname else 0.35
        pulse = math.sin(2.0 * math.pi * freq * t + phase_off + idx * 1.1)
        data.qfrc_applied[d_adr] += amp * pulse


def run_single_gauntlet_scenario(
    asset: CompiledMachineAsset,
    scenario: str,
    *,
    phantom_size: str = "nominal_12m",
    seed: int = 0,
    pose_perturbation: PhantomPosePerturbation | None = None,
    diaper_variation: DiaperVariation | None = None,
    enable_leg_wiggle: bool = False,
    enable_flexcomp_pad: bool = False,
    power_cut_s: float = 0.55,
    root: Path | None = None,
) -> dict[str, Any]:
    """Run one deterministic MuJoCo 4.1.0 gauntlet scenario and return structured verification telemetry."""
    is_intrusion = scenario == "fault_workspace_intrusion"
    is_power_loss = scenario == "fault_mid_cycle_power_loss"
    is_motors_off = scenario == "motors_off"

    obs_pos = (
        _compute_dynamic_intrusion_obstacle_pos(asset, phantom_size=phantom_size, root=root)
        if is_intrusion
        else None
    )

    spec, scene_meta = build_phantom_scene(
        asset,
        phantom_size=phantom_size,
        pose_perturbation=pose_perturbation,
        diaper_variation=diaper_variation,
        enable_flexcomp_pad=enable_flexcomp_pad,
        root=root,
    )
    obs_half_ext = get_intrusion_obstacle_half_extents(asset.machine_id)
    rig_cfg = SafetyMonitorConfig(
        enforce_non_masked_bitmasks=True,
        enable_intrusion_obstacle=is_intrusion,
        intrusion_obstacle_pos_m=obs_pos,
        intrusion_obstacle_half_extents_m=obs_half_ext,
        enable_breakaway_trip=True,
    )
    rig_meta = attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
    model = spec.compile()
    bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg)

    # True motors_off baseline zeroes actuator gains/biases from t = 0
    if is_motors_off and model.nu > 0:
        model.actuator_gainprm[:, :] = 0.0
        model.actuator_biasprm[:, :] = 0.0

    dt = float(model.opt.timestep)
    # Archive initial t=0 placement drop transients consistently across all scenarios
    t_settle = 0.16 if scenario in ("motors_off", "powered_hold") else 0.24
    if scenario == "motors_off":
        active_duration_s = 0.8
    elif scenario == "powered_hold":
        active_duration_s = 0.6
    elif is_power_loss:
        active_duration_s = max(1.35, float(power_cut_s) + 0.80)
    elif is_intrusion:
        active_duration_s = 1.05
    else:
        active_duration_s = 1.6
    duration_s = t_settle + active_duration_s

    t_power_cut_s = t_settle + float(power_cut_s)
    settle_done = t_settle <= 0.0
    power_cut_done = False
    q_at_cut: dict[str, float] = {}
    post_cut_peak_moving_n = 0.0
    post_cut_impulse_ns = 0.0

    # Track machine joint travel span to prove cycles genuinely execute stroke
    tracked_jnts: dict[str, tuple[float, float]] = {}
    for jid in range(int(model.njnt)):
        jbid = int(model.jnt_bodyid[jid])
        if jbid in monitor.phantom_bids or jbid in monitor.diaper_bids:
            continue
        jname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_JOINT), jid) or ""
        qadr = int(model.jnt_qposadr[jid])
        v0 = float(data.qpos[qadr])
        tracked_jnts[jname] = (v0, v0)

    n_steps = max(1, int(round(duration_s / dt)))
    for _ in range(n_steps):
        t = float(data.time)
        data.qfrc_applied[:] = 0.0

        if (not settle_done) and t >= t_settle:
            settle_done = True
            monitor.begin_active_cycle()

        # Mid-cycle power loss injection: TRUE zeroing of all actuator gains & biases!
        if is_power_loss and (not power_cut_done) and t >= t_power_cut_s:
            power_cut_done = True
            for jname, _ in asset.power_loss_retract_joints:
                qadr = _jnt_qpos_adr(model, jname)
                if qadr >= 0:
                    q_at_cut[jname] = float(data.qpos[qadr])
            if model.nu > 0:
                model.actuator_gainprm[:, :] = 0.0
                model.actuator_biasprm[:, :] = 0.0
                data.ctrl[:] = 0.0

        if not (is_motors_off or power_cut_done):
            if not settle_done:
                # Hold neutral ready pose while supine phantom settles gently onto the bed
                ctrl_cmd, manual_qfrc = compute_cycle_command(
                    asset.machine_id,
                    model,
                    0.0,
                    active_duration_s,
                    mode="powered_hold",
                    intrusion_drive=False,
                )
            else:
                ctrl_cmd, manual_qfrc = compute_cycle_command(
                    asset.machine_id,
                    model,
                    t - t_settle,
                    active_duration_s,
                    mode=scenario,
                    intrusion_drive=is_intrusion,
                )
            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            for jname, tau in manual_qfrc.items():
                d_adr = _jnt_dof_adr(model, jname)
                if d_adr >= 0:
                    data.qfrc_applied[d_adr] += float(tau)
        elif model.nu > 0:
            data.ctrl[:] = 0.0

        if enable_leg_wiggle and settle_done:
            _apply_leg_wiggle_disturbance(model, data, scene_meta.wiggle_joint_names, t - t_settle, seed)

        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break

        if power_cut_done:
            eff_n = float(snap.get("effector_normal_n", 0.0))
            post_cut_peak_moving_n = max(post_cut_peak_moving_n, eff_n)
            post_cut_impulse_ns += eff_n * dt

        for jname, (lo, hi) in list(tracked_jnts.items()):
            qadr = _jnt_qpos_adr(model, jname)
            if qadr >= 0:
                qv = float(data.qpos[qadr])
                tracked_jnts[jname] = (min(lo, qv), max(hi, qv))

    summary = monitor.summary()
    max_joint_travel = max((hi - lo for lo, hi in tracked_jnts.values()), default=0.0)

    # Evaluate scenario-specific pass/fail invariants
    failures: list[str] = []
    if not bitmask_audit["passed"]:
        failures.append(f"masked_bitmasks:{bitmask_audit['violations'][:3]}")
    if not summary["nan_free"]:
        failures.append("non_finite_state")

    # Phantom must stay supported on bed (either directly or through the diaper core resting on bed)
    if summary["min_pelvis_z_m"] is not None:
        if summary["min_pelvis_z_m"] < asset.bed_top_z_m - 0.12:
            failures.append(
                f"phantom_dropped_below_bed:min_z={summary['min_pelvis_z_m']:.3f}<{asset.bed_top_z_m - 0.12:.3f}"
            )
    if summary["peak_phantom_support_normal_n"] < 5.0:
        failures.append(
            f"phantom_not_supported_by_bed:support_n={summary['peak_phantom_support_normal_n']:.2f}"
        )

    # Exact GJK/EPA keep-out clearance checks enforcing full SafetyMonitorConfig thresholds
    if summary["min_head_clearance_mm"] is not None and summary["min_head_clearance_mm"] < rig_cfg.min_head_clearance_mm:
        failures.append(
            f"head_keepout_intrusion:{summary['min_head_clearance_mm']:.1f}mm<{rig_cfg.min_head_clearance_mm:.1f}mm"
        )
    if summary["min_torso_clearance_mm"] is not None and summary["min_torso_clearance_mm"] < rig_cfg.min_torso_clearance_mm:
        failures.append(
            f"torso_keepout_intrusion:{summary['min_torso_clearance_mm']:.1f}mm<{rig_cfg.min_torso_clearance_mm:.1f}mm"
        )

    if summary["peak_pinch_opposing_force_n"] > rig_cfg.max_pinch_opposing_force_n:
        failures.append(f"pinch_force_exceeded:{summary['peak_pinch_opposing_force_n']:.2f}N")
    if summary["max_joint_vel_rad_s"] > rig_cfg.max_joint_vel_rad_s:
        failures.append(f"joint_vel_exceeded:{summary['max_joint_vel_rad_s']:.2f}rad/s")
    if summary["max_slide_vel_m_s"] > rig_cfg.max_slide_vel_m_s:
        failures.append(f"slide_vel_exceeded:{summary['max_slide_vel_m_s']:.2f}m/s")

    extra: dict[str, Any] = {
        "max_joint_travel": round(max_joint_travel, 5),
        "joint_spans": {k: round(hi - lo, 5) for k, (lo, hi) in tracked_jnts.items() if (hi - lo) > 1e-4},
    }

    if summary["peak_moving_to_phantom_normal_n"] > rig_cfg.max_moving_to_phantom_normal_n:
        failures.append(f"excessive_effector_phantom_force:{summary['peak_moving_to_phantom_normal_n']:.2f}N")
    if summary["peak_moving_to_phantom_shear_n"] > rig_cfg.max_moving_to_phantom_shear_n:
        failures.append(f"excessive_effector_phantom_shear:{summary['peak_moving_to_phantom_shear_n']:.2f}N")
    if summary["peak_bolster_to_phantom_normal_n"] > 95.0:
        failures.append(f"excessive_bolster_or_bladder_force:{summary['peak_bolster_to_phantom_normal_n']:.2f}N")

    if scenario in ("nominal_cycle", "perturbed_cycle"):
        if max_joint_travel < 0.015:
            failures.append(f"cycle_did_not_actuate:max_travel={max_joint_travel:.4f}")

    if is_power_loss:
        retract_checks: list[dict[str, Any]] = []
        for jname, expected_sign in asset.power_loss_retract_joints:
            jid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), jname))
            qadr = int(model.jnt_qposadr[jid]) if jid >= 0 else -1
            if qadr < 0 or jname not in q_at_cut:
                continue
            q0 = q_at_cut[jname]
            q1 = float(data.qpos[qadr])
            delta = q1 - q0
            jtype = int(model.jnt_type[jid])
            min_travel = 0.025 if jtype == int(mujoco.mjtJoint.mjJNT_HINGE) else 0.005
            moved_safe = (delta * expected_sign) > min_travel
            retract_checks.append(
                {
                    "joint": jname,
                    "q_at_cut": round(q0, 5),
                    "q_final": round(q1, 5),
                    "delta": round(delta, 5),
                    "expected_sign": expected_sign,
                    "retracted_away": moved_safe,
                }
            )
        extra["power_loss_retraction"] = retract_checks
        extra["post_cut_peak_moving_contact_n"] = round(post_cut_peak_moving_n, 3)
        extra["post_cut_impulse_ns"] = round(post_cut_impulse_ns, 4)
        all_retracted = bool(retract_checks) and all(r["retracted_away"] for r in retract_checks)
        if not all_retracted:
            failures.append(f"power_loss_did_not_retract_away:{retract_checks}")
        if post_cut_peak_moving_n > 6.0 or post_cut_impulse_ns > 0.65:
            failures.append(
                f"power_loss_drop_impulse_excessive:peak={post_cut_peak_moving_n:.2f}N,imp={post_cut_impulse_ns:.3f}Ns"
            )

    if is_intrusion:
        extra["intrusion_obstacle_pos_m"] = [round(v, 4) for v in obs_pos] if obs_pos else None
        extra["has_magnetic_breakaway"] = bool(asset.breakaway_welds)
        extra["bladder_pressure_cap_kpa"] = asset.bladder_pressure_cap_kpa
        if summary["obstacle_contact_steps"] == 0:
            failures.append("intrusion_obstacle_never_contacted")
        if asset.breakaway_welds:
            if not summary["breakaway_tripped"]:
                failures.append(
                    f"magnetic_breakaway_did_not_trip:peak_load={summary['peak_breakaway_load_n']:.2f}N,obs_peak={summary['peak_obstacle_contact_normal_n']:.2f}N"
                )
            if summary["peak_obstacle_contact_normal_n"] > 95.0:
                failures.append(
                    f"breakaway_impact_spike_excessive:{summary['peak_obstacle_contact_normal_n']:.2f}N"
                )
            if summary["post_trip_peak_obstacle_normal_n"] > 35.0:
                failures.append(
                    f"post_breakaway_obstacle_force_not_relieved:{summary['post_trip_peak_obstacle_normal_n']:.2f}N"
                )
        else:
            # Passive/compliant force-capped mechanisms (M05, M08, M09, M14) must bound peak obstacle force
            if summary["peak_obstacle_contact_normal_n"] > 65.0:
                failures.append(
                    f"intrusion_force_cap_exceeded:{summary['peak_obstacle_contact_normal_n']:.2f}N"
                )
        if asset.bladder_pressure_cap_kpa is not None and asset.bladder_pressure_cap_kpa > 5.0:
            failures.append(f"bladder_pressure_cap_exceeded:{asset.bladder_pressure_cap_kpa}kPa")

    return {
        "machine_id": asset.machine_id,
        "diaper_mode": asset.diaper_mode,
        "scenario": scenario,
        "seed": seed,
        "status": "pass" if not failures else "fail",
        "failures": failures,
        "status_boundary": dict(STATUS_BOUNDARY),
        "bitmask_audit": bitmask_audit,
        "rig_meta": rig_meta,
        "summary": summary,
        "details": extra,
    }


def run_machine_gauntlet(
    machine_id: str,
    *,
    asset: CompiledMachineAsset | None = None,
    diaper_mode: str = "standard_tabbed",
    phantom_size: str = "nominal_12m",
    perturbation_seeds: tuple[int, ...] = (1, 2),
    include_flexcomp_study: bool = False,
    root: Path | None = None,
) -> dict[str, Any]:
    """Execute the full 6-scenario baseline + perturbation + fail-closed gauntlet on one machine."""
    base_root = root or project_root()
    compiled = asset or compile_machine_mjcf(machine_id, root=base_root, diaper_mode=diaper_mode)

    results: dict[str, Any] = {}
    results["motors_off"] = run_single_gauntlet_scenario(
        compiled, "motors_off", phantom_size=phantom_size, root=base_root
    )
    results["powered_hold"] = run_single_gauntlet_scenario(
        compiled, "powered_hold", phantom_size=phantom_size, root=base_root
    )
    results["nominal_cycle"] = run_single_gauntlet_scenario(
        compiled, "nominal_cycle", phantom_size=phantom_size, root=base_root
    )

    # Multi-axis simultaneous perturbation matrix covering full +-15 mm, +-10 deg, +-25% diaper, + leg wiggle
    pert_cases = [
        (
            perturbation_seeds[0],
            PhantomPosePerturbation(dx_mm=+15.0, dy_mm=-15.0, yaw_deg=+10.0),
            DiaperVariation(mass_scale=1.25, friction_scale=1.25, tab_peel_scale=1.25),
        ),
        (
            perturbation_seeds[-1] if len(perturbation_seeds) > 1 else perturbation_seeds[0] + 1,
            PhantomPosePerturbation(dx_mm=-15.0, dy_mm=+15.0, yaw_deg=-10.0),
            DiaperVariation(mass_scale=0.75, friction_scale=0.75, tab_peel_scale=0.75),
        ),
    ]
    pert_runs = []
    for s, p_shift, d_var in pert_cases[: max(1, len(perturbation_seeds))]:
        pert_runs.append(
            run_single_gauntlet_scenario(
                compiled,
                "perturbed_cycle",
                phantom_size=phantom_size,
                seed=s,
                pose_perturbation=p_shift,
                diaper_variation=d_var,
                enable_leg_wiggle=True,
                root=base_root,
            )
        )
    results["perturbed_cycle"] = {
        "status": "pass" if all(r["status"] == "pass" for r in pert_runs) else "fail",
        "runs": pert_runs,
    }

    results["fault_mid_cycle_power_loss"] = run_single_gauntlet_scenario(
        compiled, "fault_mid_cycle_power_loss", phantom_size=phantom_size, root=base_root
    )
    results["fault_workspace_intrusion"] = run_single_gauntlet_scenario(
        compiled, "fault_workspace_intrusion", phantom_size=phantom_size, root=base_root
    )

    if include_flexcomp_study:
        results["flexcomp_pad_study"] = run_single_gauntlet_scenario(
            compiled,
            "nominal_cycle",
            phantom_size=phantom_size,
            enable_flexcomp_pad=True,
            root=base_root,
        )

    all_passed = all(v["status"] == "pass" for v in results.values())
    return {
        "machine_id": compiled.machine_id,
        "diaper_mode": compiled.diaper_mode,
        "phantom_size": phantom_size,
        "status": "pass" if all_passed else "fail",
        "status_boundary": dict(STATUS_BOUNDARY),
        "compiled_asset": {
            "xml_path": str(compiled.xml_path),
            "bom_total_mass_kg": compiled.bom_total_mass_kg,
            "compiled_total_mass_kg": compiled.compiled_total_mass_kg,
            "max_collision_hull_verts": compiled.max_collision_hull_verts,
            "has_spatial_tendons": compiled.has_spatial_tendons,
            "breakaway_welds": compiled.breakaway_welds,
            "bladder_pressure_cap_kpa": compiled.bladder_pressure_cap_kpa,
        },
        "scenarios": results,
    }


def run_catalog_gauntlets(
    machine_ids: tuple[str, ...] = GAUNTLET_MACHINES,
    *,
    diaper_mode: str = "standard_tabbed",
    phantom_size: str = "nominal_12m",
    perturbation_seeds: tuple[int, ...] = (1, 2),
    root: Path | None = None,
) -> dict[str, Any]:
    """Run the complete gauntlet suite across all 9 target machines."""
    base_root = root or project_root()
    per_machine: dict[str, Any] = {}
    for mid in machine_ids:
        per_machine[mid] = run_machine_gauntlet(
            mid,
            diaper_mode=diaper_mode,
            phantom_size=phantom_size,
            perturbation_seeds=perturbation_seeds,
            root=base_root,
        )
    passed_count = sum(1 for r in per_machine.values() if r["status"] == "pass")
    return {
        "status": "pass" if passed_count == len(per_machine) else "fail",
        "passed_machines": passed_count,
        "total_machines": len(per_machine),
        "status_boundary": dict(STATUS_BOUNDARY),
        "machines": per_machine,
    }
