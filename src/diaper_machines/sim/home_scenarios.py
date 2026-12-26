"""Floating-base MuJoCo 4.1.0 Home-Use Stability & Wall-Anchor Simulation Suite.

Evaluates home/nursery-plausible diaper-changing machines (M01, M02, M03, M05,
M06, M08, M09, M11, M12, M13, M14) under quasi-static residential bump, slide,
tip-over, caregiver edge-lean, and wall-stud French-cleat anchor loads WITHOUT
modifying the standalone compiled MJCF files or the 6-scenario safety gauntlets.

All results are strictly simulation-only (``simulation_only: true``,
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
from diaper_machines.sim.cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from diaper_machines.sim.phantom_scene import build_phantom_scene

HOME_SCENARIOS_SCHEMA = "diaper-changing-machines/home-use-stability/1"

HOME_PLAUSIBLE_MACHINES: tuple[str, ...] = (
    "m01",
    "m02",
    "m03",
    "m05",
    "m06",
    "m08",
    "m09",
    "m11",
    "m12",
    "m13",
    "m14",
)
COMMERCIAL_ONLY_MACHINES: tuple[str, ...] = ("m04", "m07", "m10")

# Published reference assumptions (editable constants)
HOME_FLOOR_MU_SMOOTH = 0.40       # Dry finished hardwood / tile floor (slide probe)
HOME_FLOOR_MU_HIGH_GRIP = 2.50    # Anti-slide / toe-caught floor stop (pure geometric tip probe)
HOME_FLOOR_MU_SILICONE = 0.85     # Silicone rubber feet on residential floor (edge-lean probe)
CAREGIVER_BUMP_REFERENCE_N = 100.0
CAREGIVER_LEAN_DOWN_N = 100.0
CAREGIVER_LEAN_LATERAL_N = 50.0
SLIDE_DISPLACEMENT_THRESHOLD_MM = 10.0
TIP_TILT_THRESHOLD_DEG = 3.0
EDGE_LEAN_MAX_TILT_DEG = 3.0


def _quat_tilt_deg(q0: np.ndarray, q1: np.ndarray) -> float:
    """Angle (deg) between the local +Z axis of q0 and q1."""
    r0 = np.zeros(9, dtype=np.float64)
    r1 = np.zeros(9, dtype=np.float64)
    mujoco.mju_quat2Mat(r0, np.asarray(q0, dtype=np.float64))
    mujoco.mju_quat2Mat(r1, np.asarray(q1, dtype=np.float64))
    z0 = r0.reshape(3, 3)[:, 2]
    z1 = r1.reshape(3, 3)[:, 2]
    cos_a = float(np.clip(np.dot(z0, z1), -1.0, 1.0))
    return float(math.degrees(math.acos(cos_a)))


def _hold_machine_actuators(model: mujoco.MjModel, data: mujoco.MjData, ctrl_ref: np.ndarray) -> None:
    if model.nu > 0:
        data.ctrl[:] = ctrl_ref


def _geom_world_aabb(model: mujoco.MjModel, data: mujoco.MjData, gid: int) -> tuple[np.ndarray, np.ndarray]:
    """Exact world-space AABB for a mesh or primitive geom."""
    gpos = data.geom_xpos[gid]
    gmat = data.geom_xmat[gid].reshape(3, 3)
    if int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_MESH):
        mid = int(model.geom_dataid[gid])
        vadr = int(model.mesh_vertadr[mid])
        vnum = int(model.mesh_vertnum[mid])
        verts_local = model.mesh_vert[vadr : vadr + vnum]
        verts_world = verts_local @ gmat.T + gpos
        return verts_world.min(axis=0), verts_world.max(axis=0)
    r = float(model.geom_rbound[gid])
    return gpos - r, gpos + r


def _build_floating_base_scene(
    asset: CompiledMachineAsset,
    *,
    floor_mu: float,
    phantom_size: str = "toddler_p95",
    weld_to_wall: bool = False,
    root: Path | None = None,
) -> tuple[mujoco.MjModel, mujoco.MjData, dict[str, Any]]:
    """Compose a non-mutating floating-base home stability scene around ``asset``."""
    scene, meta = build_phantom_scene(
        asset,
        phantom_size=phantom_size,
        timestep=0.002,
        root=root,
    )
    scene.modelname = f"{asset.model_name}_home_stability"

    for geom in scene.worldbody.geoms:
        if geom.name == "floor":
            if weld_to_wall:
                # Wall-mounted units (M05) hang off the floor; disable floor contact so 100% of
                # gravity + occupant + caregiver lean flows purely through the French-cleat wall weld.
                geom.pos = [0.0, 0.0, -1.0]
                geom.contype = 0
                geom.conaffinity = 0
            else:
                geom.priority = 1
                geom.friction = [float(floor_mu), 0.005, 0.0005]
                geom.solref = [0.008, 1.0]
                geom.solimp = [0.92, 0.96, 0.001, 0.5, 2.0]
            break

    root_body = scene.body(asset.root_body_name)
    root_body.add_freejoint(name="chassis_freejoint")

    weld_name: str | None = None
    if weld_to_wall:
        weld_name = f"{asset.machine_id}_wall_stud_weld"
        eq = scene.add_equality()
        eq.name = weld_name
        eq.type = mujoco.mjtEq.mjEQ_WELD
        eq.objtype = mujoco.mjtObj.mjOBJ_BODY
        eq.name1 = "world"
        eq.name2 = asset.root_body_name
        eq.data[:7] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        eq.solref = [0.004, 1.0]
        eq.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]

    model = scene.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)

    ctrl_ref = np.zeros(model.nu, dtype=np.float64)
    for aid in range(model.nu):
        jid = int(model.actuator_trnid[aid, 0])
        if jid >= 0 and model.actuator_trntype[aid] == mujoco.mjtTrn.mjTRN_JOINT:
            qadr = int(model.jnt_qposadr[jid])
            lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
            q0_val = float(data.qpos[qadr])
            ctrl_ref[aid] = float(np.clip(q0_val, lo, hi)) if hi > lo else q0_val

    for _ in range(250):  # 0.50 s settle
        _hold_machine_actuators(model, data, ctrl_ref)
        mujoco.mj_step(model, data)

    root_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, asset.root_body_name)
    fj_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "chassis_freejoint")
    fj_qadr = int(model.jnt_qposadr[fj_id])

    # Exact world-space support polygon (geoms touching z <= 0.025 m) and deck-height front edge (+X)
    foot_xmin, foot_xmax = 1e9, -1e9
    foot_ymin, foot_ymax = 1e9, -1e9
    deck_xmax = -1e9
    pel_x, pel_y = float(asset.pelvis_pos_m[0]), float(asset.pelvis_pos_m[1])
    bed_z = max(0.18, float(asset.bed_top_z_m))

    for gid in range(model.ngeom):
        if model.geom_group[gid] != 3:
            continue
        bid = int(model.geom_bodyid[gid])
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
        if bname.startswith("phantom_") or bname.startswith("diaper_"):
            continue
        lo_aabb, hi_aabb = _geom_world_aabb(model, data, gid)
        if lo_aabb[2] <= 0.025:
            foot_xmin = min(foot_xmin, float(lo_aabb[0]))
            foot_xmax = max(foot_xmax, float(hi_aabb[0]))
            foot_ymin = min(foot_ymin, float(lo_aabb[1]))
            foot_ymax = max(foot_ymax, float(hi_aabb[1]))
        if hi_aabb[2] >= bed_z - 0.12 and lo_aabb[2] <= bed_z + 0.08:
            deck_xmax = max(deck_xmax, float(hi_aabb[0]))

    front_x = deck_xmax if deck_xmax > -1e8 else (pel_x + 0.25)
    front_x = min(front_x, pel_x + 0.36)

    total_mass_kg = float(np.sum(model.body_mass[1:]))
    com_world = np.asarray(data.subtree_com[0], dtype=np.float64).copy()

    if foot_xmax > foot_xmin and foot_ymax > foot_ymin:
        d_px = max(0.04, foot_xmax - float(com_world[0]))
        d_nx = max(0.04, float(com_world[0]) - foot_xmin)
        d_py = max(0.04, foot_ymax - float(com_world[1]))
        d_ny = max(0.04, float(com_world[1]) - foot_ymin)
        min_half_stance_m = min(d_px, d_nx, d_py, d_ny)
    else:
        min_half_stance_m = 0.20

    analytic_min_tip_n = (total_mass_kg * 9.81 * min_half_stance_m) / max(bed_z, 0.15)
    analytic_slide_n = total_mass_kg * 9.81 * HOME_FLOOR_MU_SMOOTH

    info = {
        "root_bid": root_bid,
        "fj_qadr": fj_qadr,
        "ctrl_ref": ctrl_ref,
        "weld_name": weld_name,
        "settled_qpos": data.qpos.copy(),
        "settled_pos": data.qpos[fj_qadr : fj_qadr + 3].copy(),
        "settled_quat": data.qpos[fj_qadr + 3 : fj_qadr + 7].copy(),
        "bed_z_m": bed_z,
        "pelvis_xy_m": [pel_x, pel_y],
        "front_edge_xyz_m": [front_x, pel_y, bed_z],
        "support_span_x_m": round(max(0.0, foot_xmax - foot_xmin), 3) if foot_xmax > foot_xmin else 0.0,
        "support_span_y_m": round(max(0.0, foot_ymax - foot_ymin), 3) if foot_ymax > foot_ymin else 0.0,
        "total_loaded_mass_kg": round(total_mass_kg, 3),
        "loaded_com_z_m": round(float(com_world[2]), 4),
        "analytic_min_tip_n": round(float(analytic_min_tip_n), 2),
        "analytic_smooth_slide_n": round(float(analytic_slide_n), 2),
        "phantom_size": phantom_size,
        "meta": meta,
    }
    return model, data, info


def _reset_to_settled(model: mujoco.MjModel, data: mujoco.MjData, info: dict[str, Any]) -> None:
    data.qpos[:] = info["settled_qpos"]
    data.qvel[:] = 0.0
    data.qfrc_applied[:] = 0.0
    _hold_machine_actuators(model, data, info["ctrl_ref"])
    mujoco.mj_forward(model, data)


def _eval_steady_horizontal_push(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    info: dict[str, Any],
    *,
    direction: tuple[float, float, float],
    force_n: float,
    duration_s: float = 0.60,
) -> dict[str, Any]:
    """Apply a constant horizontal force at deck height for ``duration_s`` (0.08 s smooth onset)."""
    _reset_to_settled(model, data, info)
    root_bid = int(info["root_bid"])
    fj_qadr = int(info["fj_qadr"])
    p0 = info["settled_pos"]
    q0 = info["settled_quat"]
    push_pt_local = np.array([info["pelvis_xy_m"][0], info["pelvis_xy_m"][1], info["bed_z_m"]], dtype=np.float64)
    dvec = np.asarray(direction, dtype=np.float64)
    dvec = dvec / max(1e-9, float(np.linalg.norm(dvec)))
    zero_torque = np.zeros(3, dtype=np.float64)

    dt = float(model.opt.timestep)
    n_steps = int(round(duration_s / dt))
    onset_steps = max(1, int(round(0.08 / dt)))
    max_disp_mm = 0.0
    max_tilt_deg = 0.0
    finite_ok = True

    for step in range(1, n_steps + 1):
        scale = min(1.0, step / onset_steps)
        f_world = dvec * (force_n * scale)
        pos_now = data.qpos[fj_qadr : fj_qadr + 3]
        quat_now = data.qpos[fj_qadr + 3 : fj_qadr + 7]
        push_pt_world = push_pt_local + (pos_now - p0)

        data.qfrc_applied[:] = 0.0
        mujoco.mj_applyFT(model, data, f_world, zero_torque, push_pt_world, root_bid, data.qfrc_applied)
        _hold_machine_actuators(model, data, info["ctrl_ref"])
        mujoco.mj_step(model, data)

        if not (np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.qvel))):
            finite_ok = False
            break

        disp_mm = float(math.hypot(float(pos_now[0] - p0[0]), float(pos_now[1] - p0[1])) * 1000.0)
        tilt_deg = _quat_tilt_deg(q0, quat_now)
        max_disp_mm = max(max_disp_mm, disp_mm)
        max_tilt_deg = max(max_tilt_deg, tilt_deg)
        if max_tilt_deg >= 25.0 or max_disp_mm >= 120.0:
            break

    data.qfrc_applied[:] = 0.0
    return {
        "finite": finite_ok,
        "max_disp_mm": round(max_disp_mm, 3),
        "max_tilt_deg": round(max_tilt_deg, 3),
    }


def _binary_search_threshold(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    info: dict[str, Any],
    *,
    direction: tuple[float, float, float],
    metric: str,
    threshold: float,
    max_force_n: float = 450.0,
    iterations: int = 7,
) -> dict[str, Any]:
    """Quasi-static binary search for exact steady-state slide or tip threshold (~3.5 N resolution)."""
    hi_eval = _eval_steady_horizontal_push(model, data, info, direction=direction, force_n=max_force_n)
    if not hi_eval["finite"]:
        return {"finite": False, "threshold_n": max_force_n, "triggered": True}
    if float(hi_eval[metric]) < threshold:
        return {"finite": True, "threshold_n": round(max_force_n, 2), "triggered": False}

    lo, hi = 0.0, max_force_n
    all_finite = True
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        ev = _eval_steady_horizontal_push(model, data, info, direction=direction, force_n=mid)
        all_finite = all_finite and ev["finite"]
        if (not ev["finite"]) or float(ev[metric]) >= threshold:
            hi = mid
        else:
            lo = mid
    return {"finite": all_finite, "threshold_n": round(hi, 2), "triggered": True}


def run_wall_anchor_probe_m05(
    *,
    asset: CompiledMachineAsset | None = None,
    phantom_size: str = "toddler_p95",
    root: Path | None = None,
) -> dict[str, Any]:
    """Measure M05 French-cleat wall-stud vertical shear & upper-cleat pull-out reaction under load."""
    base = root or project_root()
    compiled = asset or compile_machine_mjcf("m05", root=base)
    model, data, info = _build_floating_base_scene(
        compiled,
        floor_mu=HOME_FLOOR_MU_SILICONE,
        phantom_size=phantom_size,
        weld_to_wall=True,
        root=base,
    )
    root_bid = int(info["root_bid"])
    weld_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, str(info["weld_name"]))
    lean_pt = np.asarray(info["front_edge_xyz_m"], dtype=np.float64)
    lean_force = np.array([CAREGIVER_LEAN_LATERAL_N, 0.0, -CAREGIVER_LEAN_DOWN_N], dtype=np.float64)
    zero_torque = np.zeros(3, dtype=np.float64)

    for _ in range(350):  # 0.70 s steady equilibrium
        data.qfrc_applied[:] = 0.0
        mujoco.mj_applyFT(model, data, lean_force, zero_torque, lean_pt, root_bid, data.qfrc_applied)
        _hold_machine_actuators(model, data, info["ctrl_ref"])
        mujoco.mj_step(model, data)

    mujoco.mj_forward(model, data)
    finite_ok = bool(np.all(np.isfinite(data.qpos)) and np.all(np.isfinite(data.efc_force)))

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
    outward_pull_n = float(abs(weld_f[0]))
    overturning_moment_nm = float(abs(weld_f[4]))
    analytic_shear_n = float(info["total_loaded_mass_kg"] * 9.81 + CAREGIVER_LEAN_DOWN_N)
    upper_cleat_pullout_n = (overturning_moment_nm / max(0.30, cleat_dz_m)) + 0.5 * outward_pull_n
    per_upper_lag_bolt_pullout_n = upper_cleat_pullout_n / 2.0
    per_bolt_shear_n = total_shear_n / 4.0

    fj_qadr = int(info["fj_qadr"])
    tilt_deg = _quat_tilt_deg(info["settled_quat"], data.qpos[fj_qadr + 3 : fj_qadr + 7])

    return {
        "machine_id": "m05",
        "stability_scope": "wall_stud_french_cleat_sim",
        "phantom_size": phantom_size,
        "finite": finite_ok,
        "loaded_total_mass_kg": info["total_loaded_mass_kg"],
        "cleat_vertical_spacing_m": round(cleat_dz_m, 3),
        "total_vertical_shear_n": round(total_shear_n, 2),
        "analytic_vertical_shear_n": round(analytic_shear_n, 2),
        "shear_equilibrium_error_pct": round(100.0 * abs(total_shear_n - analytic_shear_n) / max(1.0, analytic_shear_n), 2),
        "overturning_moment_nm": round(overturning_moment_nm, 2),
        "upper_cleat_pullout_n": round(upper_cleat_pullout_n, 2),
        "per_upper_lag_bolt_pullout_n": round(per_upper_lag_bolt_pullout_n, 2),
        "per_bolt_vertical_shear_n": round(per_bolt_shear_n, 2),
        "edge_lean_max_tilt_deg": round(tilt_deg, 3),
        "edge_lean_pass": bool(finite_ok and tilt_deg < EDGE_LEAN_MAX_TILT_DEG),
        "slide_threshold_n": None,
        "tip_threshold_n": None,
        "weakest_tip_direction": "wall_stud_anchored",
        "notes": (
            "Wall-mounted Murphy cabinet suspended off floor on static wall-stud weld in MuJoCo under "
            "toddler_p95 + 100 N down / 50 N outward front-edge caregiver lean. Lag-bolt pull-out assumes "
            "4 bolts across 2 studs (16 in OC); physical wall fastener strength remains unmeasured on hardware."
        ),
    }


def run_floating_base_stability_probe(
    machine_id: str,
    *,
    asset: CompiledMachineAsset | None = None,
    phantom_size: str = "toddler_p95",
    root: Path | None = None,
) -> dict[str, Any]:
    """Run quasi-static floating-base slide, tip-over, and caregiver edge-lean simulation."""
    mid = machine_id.lower()
    if mid in COMMERCIAL_ONLY_MACHINES:
        return {
            "machine_id": mid,
            "stability_scope": "not_home_class",
            "phantom_size": None,
            "finite": True,
            "slide_threshold_n": None,
            "tip_threshold_n": None,
            "weakest_tip_direction": None,
            "edge_lean_max_tilt_deg": None,
            "edge_lean_pass": None,
            "notes": "Commercial multi-bay/carousel/tunnel architecture outside residential home-stability scope.",
        }

    if mid == "m05":
        return run_wall_anchor_probe_m05(asset=asset, phantom_size=phantom_size, root=root)

    base = root or project_root()
    compiled = asset or compile_machine_mjcf(mid, root=base)
    dirs: tuple[tuple[str, tuple[float, float, float]], ...] = (
        ("+X_front", (1.0, 0.0, 0.0)),
        ("-X_rear", (-1.0, 0.0, 0.0)),
        ("+Y_foot", (0.0, 1.0, 0.0)),
        ("-Y_head", (0.0, -1.0, 0.0)),
    )

    # 1. Smooth wood/tile floor slide probe (mu = 0.40) via quasi-static binary search
    m_slide, d_slide, info_slide = _build_floating_base_scene(
        compiled,
        floor_mu=HOME_FLOOR_MU_SMOOTH,
        phantom_size=phantom_size,
        root=base,
    )
    slide_results: dict[str, dict[str, Any]] = {}
    for dname, dvec in dirs:
        slide_results[dname] = _binary_search_threshold(
            m_slide,
            d_slide,
            info_slide,
            direction=dvec,
            metric="max_disp_mm",
            threshold=SLIDE_DISPLACEMENT_THRESHOLD_MM,
            max_force_n=450.0,
            iterations=7,
        )
    min_slide_dir = min(slide_results, key=lambda k: slide_results[k]["threshold_n"])
    min_slide_n = float(slide_results[min_slide_dir]["threshold_n"])

    # 2. High-grip anti-slide pure geometric tip-over probe (mu = 2.50) via quasi-static binary search
    m_tip, d_tip, info_tip = _build_floating_base_scene(
        compiled,
        floor_mu=HOME_FLOOR_MU_HIGH_GRIP,
        phantom_size=phantom_size,
        root=base,
    )
    tip_results: dict[str, dict[str, Any]] = {}
    tilt_100n_per_dir: dict[str, float] = {}
    for dname, dvec in dirs:
        tip_results[dname] = _binary_search_threshold(
            m_tip,
            d_tip,
            info_tip,
            direction=dvec,
            metric="max_tilt_deg",
            threshold=TIP_TILT_THRESHOLD_DEG,
            max_force_n=500.0,
            iterations=7,
        )
        ev100 = _eval_steady_horizontal_push(
            m_tip,
            d_tip,
            info_tip,
            direction=dvec,
            force_n=CAREGIVER_BUMP_REFERENCE_N,
            duration_s=0.50,
        )
        tilt_100n_per_dir[dname] = float(ev100["max_tilt_deg"])
    min_tip_dir = min(tip_results, key=lambda k: tip_results[k]["threshold_n"])
    min_tip_n = float(tip_results[min_tip_dir]["threshold_n"])
    worst_tilt_100n = max(tilt_100n_per_dir.values())

    # 3. Caregiver front-edge lean margin (100 N down + 50 N toward caregiver front +X, mu = 0.85 silicone feet)
    m_lean, d_lean, info_lean = _build_floating_base_scene(
        compiled,
        floor_mu=HOME_FLOOR_MU_SILICONE,
        phantom_size=phantom_size,
        root=base,
    )
    _reset_to_settled(m_lean, d_lean, info_lean)
    root_bid = int(info_lean["root_bid"])
    fj_qadr = int(info_lean["fj_qadr"])
    p0 = info_lean["settled_pos"]
    q0 = info_lean["settled_quat"]
    lean_pt_local = np.asarray(info_lean["front_edge_xyz_m"], dtype=np.float64)
    lean_force = np.array([CAREGIVER_LEAN_LATERAL_N, 0.0, -CAREGIVER_LEAN_DOWN_N], dtype=np.float64)
    zero_torque = np.zeros(3, dtype=np.float64)

    lean_max_tilt = 0.0
    lean_max_slide_mm = 0.0
    lean_finite = True
    for step in range(1, 401):  # 0.80 s with smooth 0.08 s onset
        scale = min(1.0, step / 40.0)
        pos_now = d_lean.qpos[fj_qadr : fj_qadr + 3]
        quat_now = d_lean.qpos[fj_qadr + 3 : fj_qadr + 7]
        lean_pt_world = lean_pt_local + (pos_now - p0)
        d_lean.qfrc_applied[:] = 0.0
        mujoco.mj_applyFT(m_lean, d_lean, lean_force * scale, zero_torque, lean_pt_world, root_bid, d_lean.qfrc_applied)
        _hold_machine_actuators(m_lean, d_lean, info_lean["ctrl_ref"])
        mujoco.mj_step(m_lean, d_lean)
        if not (np.all(np.isfinite(d_lean.qpos)) and np.all(np.isfinite(d_lean.qvel))):
            lean_finite = False
            break
        lean_max_tilt = max(lean_max_tilt, _quat_tilt_deg(q0, quat_now))
        lean_max_slide_mm = max(
            lean_max_slide_mm,
            float(math.hypot(float(pos_now[0] - p0[0]), float(pos_now[1] - p0[1])) * 1000.0),
        )
    d_lean.qfrc_applied[:] = 0.0

    all_finite = (
        lean_finite
        and all(v["finite"] for v in slide_results.values())
        and all(v["finite"] for v in tip_results.values())
    )
    return {
        "machine_id": mid,
        "stability_scope": "floating_base_home_sim",
        "phantom_size": phantom_size,
        "finite": all_finite,
        "loaded_total_mass_kg": info_tip["total_loaded_mass_kg"],
        "loaded_com_z_m": info_tip["loaded_com_z_m"],
        "push_height_z_m": round(float(info_tip["bed_z_m"]), 3),
        "support_span_x_m": info_tip["support_span_x_m"],
        "support_span_y_m": info_tip["support_span_y_m"],
        "analytic_smooth_slide_n": info_tip["analytic_smooth_slide_n"],
        "analytic_min_tip_n": info_tip["analytic_min_tip_n"],
        "slide_threshold_n": round(min_slide_n, 2),
        "weakest_slide_direction": min_slide_dir,
        "tip_threshold_n": round(min_tip_n, 2),
        "weakest_tip_direction": min_tip_dir,
        "max_tilt_at_100n_bump_deg": round(worst_tilt_100n, 3),
        "edge_lean_max_tilt_deg": round(lean_max_tilt, 3),
        "edge_lean_max_slide_mm": round(lean_max_slide_mm, 2),
        "edge_lean_pass": bool(all_finite and lean_max_tilt < EDGE_LEAN_MAX_TILT_DEG),
        "per_direction_slide_n": {k: v["threshold_n"] for k, v in slide_results.items()},
        "per_direction_tip_n": {k: v["threshold_n"] for k, v in tip_results.items()},
    }


def run_all_home_stability_scenarios(
    *,
    machine_ids: tuple[str, ...] = HOME_PLAUSIBLE_MACHINES + COMMERCIAL_ONLY_MACHINES,
    phantom_size: str = "toddler_p95",
    root: Path | None = None,
) -> dict[str, Any]:
    """Run the home stability suite across all requested machines in a single process."""
    base = root or project_root()
    results: dict[str, dict[str, Any]] = {}
    for mid in sorted(machine_ids):
        results[mid] = run_floating_base_stability_probe(mid, phantom_size=phantom_size, root=base)
    return {
        "schema": HOME_SCENARIOS_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(STATUS_BOUNDARY),
        "assumptions": {
            "phantom_size": phantom_size,
            "smooth_floor_mu": HOME_FLOOR_MU_SMOOTH,
            "high_grip_tip_mu": HOME_FLOOR_MU_HIGH_GRIP,
            "silicone_feet_mu": HOME_FLOOR_MU_SILICONE,
            "caregiver_bump_reference_n": CAREGIVER_BUMP_REFERENCE_N,
            "caregiver_lean_down_n": CAREGIVER_LEAN_DOWN_N,
            "caregiver_lean_lateral_n": CAREGIVER_LEAN_LATERAL_N,
            "slide_threshold_mm": SLIDE_DISPLACEMENT_THRESHOLD_MM,
            "tip_threshold_deg": TIP_TILT_THRESHOLD_DEG,
            "edge_lean_max_tilt_deg": EDGE_LEAN_MAX_TILT_DEG,
        },
        "machines": results,
    }
