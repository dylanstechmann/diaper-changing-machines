"""Composable non-mutating MuJoCo ``MjSpec`` safety-monitor rig.

Read-only inspired by the composable non-mutating safety-rig pattern:
- Never mutates canonical machine ``model.xml`` files on disk.
- Enforces and audits strict non-masked collision bitmasks across floor,
  machine, nonliving phantom, compliant diaper proxy, and workspace intrusion
  obstacles so machine-to-phantom and machine-to-obstacle contacts are always
  physically simulated.
- Samples every physics substep for peak normal contact force, tangential
  shear, opposing-normal pinch force, head/torso keep-out clearance, joint
  velocities, actuator effort, NaN/Inf stability, and real-time magnetic
  breakaway equality trips (``data.eq_active``).

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY

from .cad_to_mjcf import CompiledMachineAsset
from .phantom_scene import PhantomSceneMetadata

INTRUSION_OBSTACLE_BODY = "safety_intrusion_obstacle"  # SECRETS-GUARD-IGNORE
INTRUSION_OBSTACLE_COL_GEOM = "safety_intrusion_obstacle_col"  # SECRETS-GUARD-IGNORE


@dataclass(frozen=True)
class SafetyMonitorConfig:
    """Configuration for the composable non-mutating safety-monitor rig."""

    enforce_non_masked_bitmasks: bool = True
    enable_intrusion_obstacle: bool = False
    intrusion_obstacle_pos_m: tuple[float, float, float] | None = None
    intrusion_obstacle_half_extents_m: tuple[float, float, float] = (0.060, 0.060, 0.030)
    max_moving_to_phantom_normal_n: float = 35.0
    max_moving_to_phantom_shear_n: float = 18.0
    max_pinch_opposing_force_n: float = 15.0
    max_joint_vel_rad_s: float = 25.0
    max_slide_vel_m_s: float = 4.5
    min_head_clearance_mm: float = 15.0
    min_torso_clearance_mm: float = 12.0
    enable_breakaway_trip: bool = True


def _iter_spec_bodies(body: Any) -> list[Any]:
    out = [body]
    for child in body.bodies:
        out.extend(_iter_spec_bodies(child))
    return out


def attach_safety_monitor_rig(
    spec: mujoco.MjSpec,
    asset: CompiledMachineAsset,
    scene_meta: PhantomSceneMetadata,
    config: SafetyMonitorConfig | None = None,
) -> dict[str, Any]:
    """Attach non-masked bitmask enforcement and optional intrusion obstacle to ``spec`` in memory."""
    cfg = config or SafetyMonitorConfig()
    phantom_names = set(scene_meta.phantom_body_names)
    diaper_names = set(scene_meta.diaper_body_names)

    bitmasks_updated = 0
    if cfg.enforce_non_masked_bitmasks:
        for g in spec.worldbody.geoms:
            if g.name == "floor":
                g.contype = 1
                g.conaffinity = 7
                bitmasks_updated += 1
        for body in _iter_spec_bodies(spec.worldbody):
            bname = body.name or ""
            for g in body.geoms:
                if int(g.group) == 2:
                    g.contype = 0
                    g.conaffinity = 0
                    g.mass = 0.0
                    g.density = 0.0
                elif int(g.group) == 3:
                    if bname in phantom_names:
                        g.contype = 2
                        g.conaffinity = 7
                    elif bname in diaper_names or bname == INTRUSION_OBSTACLE_BODY:
                        g.contype = 4
                        g.conaffinity = 7
                    else:
                        g.contype = 1
                        g.conaffinity = 7
                    bitmasks_updated += 1

    obstacle_pos: tuple[float, float, float] | None = None
    if cfg.enable_intrusion_obstacle:
        pos = cfg.intrusion_obstacle_pos_m or asset.intrusion_target_m
        obstacle_pos = (float(pos[0]), float(pos[1]), float(pos[2]))
        he = cfg.intrusion_obstacle_half_extents_m
        ob = spec.worldbody.add_body(
            name=INTRUSION_OBSTACLE_BODY,
            pos=list(obstacle_pos),
        )
        gv = ob.add_geom(name="safety_intrusion_obstacle_vis")
        gv.type = mujoco.mjtGeom.mjGEOM_BOX
        gv.size = [float(he[0]), float(he[1]), float(he[2])]
        gv.group = 2
        gv.contype = 0
        gv.conaffinity = 0
        gv.density = 0.0
        gv.mass = 0.0
        gv.rgba = [0.92, 0.22, 0.16, 0.88]

        gc = ob.add_geom(name=INTRUSION_OBSTACLE_COL_GEOM)
        gc.type = mujoco.mjtGeom.mjGEOM_BOX
        gc.size = [float(he[0]), float(he[1]), float(he[2])]
        gc.group = 3
        gc.contype = 4
        gc.conaffinity = 7
        gc.condim = 4
        gc.mass = 0.50
        gc.friction = [0.70, 0.02, 0.003]
        # Compliant soft-tissue caregiver-hand/forearm intrusion block stiffness
        gc.solref = [0.022, 1.0]
        gc.solimp = [0.85, 0.95, 0.004, 0.5, 2.0]
        gc.rgba = [0.92, 0.22, 0.16, 0.48]

    return {
        "status_boundary": dict(STATUS_BOUNDARY),
        "non_masked_bitmasks_enforced": bool(cfg.enforce_non_masked_bitmasks),
        "bitmasks_updated": bitmasks_updated,
        "intrusion_obstacle_enabled": bool(cfg.enable_intrusion_obstacle),
        "intrusion_obstacle_pos_m": list(obstacle_pos) if obstacle_pos is not None else None,
        "breakaway_trip_enabled": bool(cfg.enable_breakaway_trip),
    }


def audit_non_masked_bitmasks(
    model: mujoco.MjModel,
    scene_meta: PhantomSceneMetadata,
) -> dict[str, Any]:
    """Audit a compiled ``MjModel`` to prove zero masked machine-to-phantom/diaper/obstacle contacts."""
    phantom_bids = {
        int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bn))
        for bn in scene_meta.phantom_body_names
    } - {-1}
    diaper_bids = {
        int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bn))
        for bn in scene_meta.diaper_body_names
    } - {-1}
    obs_bid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), INTRUSION_OBSTACLE_BODY))
    protected_bids = phantom_bids | diaper_bids | ({obs_bid} if obs_bid >= 0 else set())

    violations: list[str] = []
    machine_col_count = 0
    phantom_col_count = 0
    diaper_col_count = 0
    visual_geom_count = 0

    for gid in range(int(model.ngeom)):
        grp = int(model.geom_group[gid])
        ct = int(model.geom_contype[gid])
        ca = int(model.geom_conaffinity[gid])
        bid = int(model.geom_bodyid[gid])
        gname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_GEOM), gid) or f"geom_{gid}"

        if grp == 2:
            visual_geom_count += 1
            if ct != 0 or ca != 0:
                violations.append(f"visual_geom_colliding:{gname}")
        elif grp == 3:
            if bid in phantom_bids:
                phantom_col_count += 1
                if not ((ct & 2) and (ca & 1) and (ca & 4)):
                    violations.append(f"phantom_bitmask_masked:{gname}:ct={ct}:ca={ca}")
            elif bid in diaper_bids or (obs_bid >= 0 and bid == obs_bid):
                diaper_col_count += 1
                if not ((ct & 4) and (ca & 1) and (ca & 2)):
                    violations.append(f"diaper_or_obstacle_bitmask_masked:{gname}:ct={ct}:ca={ca}")
            else:
                machine_col_count += 1
                if not ((ct & 1) and (ca & 2) and (ca & 4)):
                    violations.append(f"machine_bitmask_masked:{gname}:ct={ct}:ca={ca}")
        elif gname == "floor" or ct != 0 or ca != 0:
            if not ((ct & 1) and (ca & 2) and (ca & 4)):
                violations.append(f"world_or_other_bitmask_masked:{gname}:ct={ct}:ca={ca}")

    # Verify ZERO <contact><exclude> entries suppress machine <-> phantom/diaper/obstacle contact!
    for ex_i in range(int(model.nexclude)):
        sig = int(model.exclude_signature[ex_i])
        b1 = sig >> 16
        b2 = sig & 0xFFFF
        b1_prot = b1 in protected_bids
        b2_prot = b2 in protected_bids
        if b1_prot != b2_prot:
            n1 = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_BODY), b1) or str(b1)
            n2 = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_BODY), b2) or str(b2)
            violations.append(f"forbidden_contact_exclude:{n1}<->{n2}")

    return {
        "passed": len(violations) == 0 and machine_col_count > 0 and phantom_col_count > 0,
        "violations": violations,
        "machine_col_geoms": machine_col_count,
        "phantom_col_geoms": phantom_col_count,
        "diaper_and_obstacle_col_geoms": diaper_col_count,
        "visual_geoms": visual_geom_count,
    }


def state_is_finite(data: mujoco.MjData) -> bool:
    return bool(
        np.all(np.isfinite(data.qpos))
        and np.all(np.isfinite(data.qvel))
        and np.all(np.isfinite(data.qacc))
        and np.all(np.isfinite(data.xpos))
        and np.all(np.isfinite(data.ctrl))
    )


class SafetyMonitorRig:
    """Real-time per-substep physics safety monitor and magnetic breakaway trip controller."""

    def __init__(
        self,
        model: mujoco.MjModel,
        asset: CompiledMachineAsset,
        scene_meta: PhantomSceneMetadata,
        config: SafetyMonitorConfig | None = None,
        *,
        record_trace: bool = False,
        max_trace_points: int = 2000,
    ) -> None:
        self.model = model
        self.asset = asset
        self.scene_meta = scene_meta
        self.config = config or SafetyMonitorConfig()
        self.record_trace = bool(record_trace)
        self.max_trace_points = int(max_trace_points)

        self.phantom_bids: frozenset[int] = frozenset(
            int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bn))
            for bn in scene_meta.phantom_body_names
        ) - {-1}
        self.diaper_bids: frozenset[int] = frozenset(
            int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bn))
            for bn in scene_meta.diaper_body_names
        ) - {-1}
        self.obs_bid: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), INTRUSION_OBSTACLE_BODY)
        )
        self.moving_machine_bids: frozenset[int] = frozenset(
            int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bn))
            for bn in asset.moving_body_names
        ) - {-1}
        self.root_machine_bid: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), asset.root_body_name)
        )
        # Moving bed-support bodies (e.g. M05 murphy_fold_table, M04 carousel_rotor, M09 occupancy_scale_bed,
        # M10 pallet, M11/M08 contoured thigh support bolsters) carry static supine gravity weight just like
        # static beds; separate them from active end-effectors while still monitoring bed support & obstacles!
        bed_body_tokens = (
            "murphy_fold_table",
            "carousel_rotor",
            "occupancy_scale_bed",
            "indexed_cradle_pallet",
            "thigh_tilt_bolster",
            "mechanical_thigh_bolster",
            "pneumatic_hip_bladders",
            "wrap_wing_front",
            "wrap_wing_rear",
        )
        self.bed_support_bids: frozenset[int] = frozenset(
            bid
            for bid in ({self.root_machine_bid} | self.moving_machine_bids)
            if bid >= 0
            and (
                bid == self.root_machine_bid
                or any(
                    tok in (mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_BODY), bid) or "")
                    for tok in bed_body_tokens
                )
            )
        )
        self.active_effector_bids: frozenset[int] = self.moving_machine_bids - self.bed_support_bids
        moving_bolster_tokens = (
            "thigh_tilt_bolster",
            "mechanical_thigh_bolster",
            "pneumatic_hip_bladders",
            "wrap_wing_front",
            "wrap_wing_rear",
        )
        self.moving_bolster_bids: frozenset[int] = frozenset(
            bid
            for bid in self.moving_machine_bids
            if any(
                tok in (mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_BODY), bid) or "")
                for tok in moving_bolster_tokens
            )
        )

        self.head_site_id: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), "phantom_head_keepout_site")
        )
        self.torso_site_id: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_SITE), "phantom_torso_keepout_site")
        )
        self.head_col_gid: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "phantom_head_col")
        )
        self.torso_col_gid: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_GEOM), "phantom_torso_col")
        )
        self.pelvis_bid: int = int(
            mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), "phantom_pelvis")
        )

        # Active effector collision geom IDs for exact GJK/EPA keep-out distance checks
        self.effector_col_gids: tuple[int, ...] = tuple(
            gid
            for gid in range(int(model.ngeom))
            if int(model.geom_group[gid]) == 3 and int(model.geom_bodyid[gid]) in self.active_effector_bids
        )

        # Machine DOF indices (separating revolute rad/s vs prismatic m/s)
        self._machine_hinge_dofs: list[int] = []
        self._machine_slide_dofs: list[int] = []
        for jid in range(int(model.njnt)):
            jbid = int(model.jnt_bodyid[jid])
            if jbid in self.phantom_bids or jbid in self.diaper_bids:
                continue
            jtype = int(model.jnt_type[jid])
            d_adr = int(model.jnt_dofadr[jid])
            if jtype == int(mujoco.mjtJoint.mjJNT_HINGE):
                self._machine_hinge_dofs.append(d_adr)
            elif jtype == int(mujoco.mjtJoint.mjJNT_SLIDE):
                self._machine_slide_dofs.append(d_adr)

        # Resolve magnetic breakaway equality constraints, precompute kinematic subtrees
        # below body2, and compute unloaded static translational tare so gravity-holding
        # static reaction does not falsely trip the collar at rest or mix N with N*m!
        self._breakaway_entries: list[dict[str, Any]] = []
        if asset.breakaway_welds:
            tare_data = mujoco.MjData(model)
            mujoco.mj_forward(model, tare_data)
            for bw in asset.breakaway_welds:
                eq_id = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_EQUALITY), bw["name"]))
                b2_id = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), bw["body2"]))
                if eq_id >= 0:
                    subtree: set[int] = {b2_id} if b2_id >= 0 else set()
                    if b2_id >= 0:
                        for cand_bid in range(1, int(model.nbody)):
                            cur = cand_bid
                            while cur > 0:
                                if cur == b2_id:
                                    subtree.add(cand_bid)
                                    break
                                cur = int(model.body_parentid[cur])
                    eq_rows = [
                        float(tare_data.efc_force[idx])
                        for idx in range(int(tare_data.nefc))
                        if int(tare_data.efc_type[idx]) == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
                        and int(tare_data.efc_id[idx]) == eq_id
                    ]
                    tare_vec = np.array(eq_rows[:3], dtype=np.float64) if len(eq_rows) >= 3 else np.zeros(3, dtype=np.float64)
                    self._breakaway_entries.append(
                        {
                            "name": bw["name"],
                            "eq_id": eq_id,
                            "body2_id": b2_id,
                            "subtree_bids": frozenset(subtree),
                            "threshold_n": float(bw["threshold_n"]),
                            "tare_vec": tare_vec,
                        }
                    )

        self._fbuf = np.zeros(6, dtype=np.float64)
        self.reset()

    def reset(self) -> None:
        self.nan_free: bool = True
        self.substep_count: int = 0
        self.peak_moving_to_phantom_normal_n: float = 0.0
        self.peak_moving_to_phantom_shear_n: float = 0.0
        self.moving_to_phantom_impulse_ns: float = 0.0
        self.pre_settle_peak_moving_normal_n: float = 0.0
        self.peak_bed_support_normal_n: float = 0.0
        self.peak_diaper_support_normal_n: float = 0.0
        self.peak_phantom_support_normal_n: float = 0.0
        self.peak_bolster_to_phantom_normal_n: float = 0.0
        self.peak_obstacle_contact_normal_n: float = 0.0
        self.peak_obstacle_contact_shear_n: float = 0.0
        self.post_trip_peak_obstacle_normal_n: float = 0.0
        self.obstacle_contact_steps: int = 0
        self.peak_pinch_opposing_force_n: float = 0.0
        self.min_head_clearance_mm: float = math.inf
        self.min_torso_clearance_mm: float = math.inf
        self.max_joint_vel_rad_s: float = 0.0
        self.max_slide_vel_m_s: float = 0.0
        self.max_actuator_force_n: float = 0.0
        self.peak_breakaway_load_n: float = 0.0
        self.breakaway_tripped: bool = False
        self.breakaway_trip_time_s: float | None = None
        self.breakaway_trip_substep: int | None = None
        self.breakaway_trip_force_n: float = 0.0
        self.breakaway_trip_weld: str | None = None
        self.min_pelvis_z_m: float = math.inf
        self.max_pelvis_z_m: float = -math.inf
        self.last_step: dict[str, Any] = {}
        self.trace_time: deque[float] = deque(maxlen=self.max_trace_points)
        self.trace_effector_force_n: deque[float] = deque(maxlen=self.max_trace_points)
        self.trace_obstacle_force_n: deque[float] = deque(maxlen=self.max_trace_points)
        self.trace_head_clearance_mm: deque[float] = deque(maxlen=self.max_trace_points)
        self.trace_torso_clearance_mm: deque[float] = deque(maxlen=self.max_trace_points)

    def begin_active_cycle(self) -> None:
        """Archive passive placement-settle contact transient and start active-cycle peak tracking."""
        self.pre_settle_peak_moving_normal_n = max(
            self.pre_settle_peak_moving_normal_n, self.peak_moving_to_phantom_normal_n
        )
        self.peak_moving_to_phantom_normal_n = 0.0
        self.peak_moving_to_phantom_shear_n = 0.0
        self.moving_to_phantom_impulse_ns = 0.0
        self.peak_pinch_opposing_force_n = 0.0
        self.peak_bolster_to_phantom_normal_n = 0.0

    def sample_substep(self, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Any]:
        """Record all physical safety metrics on one MuJoCo physics substep."""
        self.substep_count += 1
        dt = float(model.opt.timestep)
        if not state_is_finite(data):
            self.nan_free = False
            snap = {"nan_free": False, "sim_time_s": float(data.time)}
            self.last_step = snap
            return snap

        # 1. Phantom pelvis height stability tracking
        if self.pelvis_bid >= 0:
            pz = float(data.xpos[self.pelvis_bid, 2])
            self.min_pelvis_z_m = min(self.min_pelvis_z_m, pz)
            self.max_pelvis_z_m = max(self.max_pelvis_z_m, pz)

        # 2. Machine joint velocities & actuator effort
        hinge_v = (
            float(np.max(np.abs(data.qvel[self._machine_hinge_dofs])))
            if self._machine_hinge_dofs
            else 0.0
        )
        slide_v = (
            float(np.max(np.abs(data.qvel[self._machine_slide_dofs])))
            if self._machine_slide_dofs
            else 0.0
        )
        self.max_joint_vel_rad_s = max(self.max_joint_vel_rad_s, hinge_v)
        self.max_slide_vel_m_s = max(self.max_slide_vel_m_s, slide_v)
        if model.nu > 0:
            act_f = float(np.max(np.abs(data.actuator_force)))
            self.max_actuator_force_n = max(self.max_actuator_force_n, act_f)

        # 3. Exact contact force decomposition via mj_contactForce
        eff_norm_now = 0.0
        eff_shear_now = 0.0
        bed_norm_now = 0.0
        diaper_norm_now = 0.0
        bolster_norm_now = 0.0
        obs_norm_now = 0.0
        obs_shear_now = 0.0
        body_contact_load: dict[int, float] = {}
        # Track contact normals & magnitudes per phantom body for true opposing-normal pinch detection
        phantom_contacts: dict[int, list[tuple[np.ndarray, float, int]]] = {}

        for cid in range(int(data.ncon)):
            con = data.contact[cid]
            g1, g2 = int(con.geom1), int(con.geom2)
            # MuJoCo 4.1 <flexcomp> contacts set one geom index to -1 and populate con.flex[0/1] >= 0.
            # Guard against negative indexing into model.geom_bodyid[-1]!
            if g1 < 0 or g2 < 0:
                valid_g = g1 if g1 >= 0 else g2
                if valid_g >= 0:
                    other_b = int(model.geom_bodyid[valid_g])
                    if other_b in self.phantom_bids:
                        self._fbuf.fill(0.0)
                        mujoco.mj_contactForce(model, data, cid, self._fbuf)
                        diaper_norm_now += abs(float(self._fbuf[0]))
                continue
            b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
            self._fbuf.fill(0.0)
            mujoco.mj_contactForce(model, data, cid, self._fbuf)
            fn = abs(float(self._fbuf[0]))
            ft = math.sqrt(float(self._fbuf[1]) ** 2 + float(self._fbuf[2]) ** 2)
            f_tot = math.hypot(fn, ft)

            # Machine/Diaper <-> Phantom
            if (b1 in self.phantom_bids) != (b2 in self.phantom_bids):
                p_bid = b1 if b1 in self.phantom_bids else b2
                m_bid = b2 if b1 in self.phantom_bids else b1
                # Contact frame normal points from geom1 -> geom2
                n_vec = np.array(con.frame[:3], dtype=np.float64)
                if b2 == p_bid:
                    n_vec = -n_vec  # normal pointing outward from phantom toward contacting body
                if m_bid in self.active_effector_bids:
                    eff_norm_now += fn
                    eff_shear_now += ft
                    body_contact_load[m_bid] = body_contact_load.get(m_bid, 0.0) + f_tot
                    phantom_contacts.setdefault(p_bid, []).append((n_vec, fn, m_bid))
                elif m_bid in self.bed_support_bids:
                    bed_norm_now += fn
                    if m_bid in self.moving_bolster_bids:
                        bolster_norm_now += fn
                    phantom_contacts.setdefault(p_bid, []).append((n_vec, fn, m_bid))
                elif m_bid in self.diaper_bids:
                    diaper_norm_now += fn

            # Active effector <-> Workspace intrusion obstacle
            if self.obs_bid >= 0 and (b1 == self.obs_bid or b2 == self.obs_bid):
                other_b = b2 if b1 == self.obs_bid else b1
                if other_b in self.active_effector_bids or other_b in self.moving_machine_bids:
                    obs_norm_now += fn
                    obs_shear_now += ft
                    body_contact_load[other_b] = body_contact_load.get(other_b, 0.0) + f_tot

        self.peak_moving_to_phantom_normal_n = max(self.peak_moving_to_phantom_normal_n, eff_norm_now)
        self.peak_moving_to_phantom_shear_n = max(self.peak_moving_to_phantom_shear_n, eff_shear_now)
        self.moving_to_phantom_impulse_ns += eff_norm_now * dt
        self.peak_bed_support_normal_n = max(self.peak_bed_support_normal_n, bed_norm_now)
        self.peak_diaper_support_normal_n = max(self.peak_diaper_support_normal_n, diaper_norm_now)
        self.peak_phantom_support_normal_n = max(
            self.peak_phantom_support_normal_n, bed_norm_now + diaper_norm_now
        )
        self.peak_bolster_to_phantom_normal_n = max(
            self.peak_bolster_to_phantom_normal_n, bolster_norm_now
        )
        self.peak_obstacle_contact_normal_n = max(self.peak_obstacle_contact_normal_n, obs_norm_now)
        self.peak_obstacle_contact_shear_n = max(self.peak_obstacle_contact_shear_n, obs_shear_now)
        # Physical 15 ms post-trip separation window (timestep-independent across 1 ms and 2 ms runs)
        if self.breakaway_trip_time_s is not None and (float(data.time) - self.breakaway_trip_time_s) >= 0.015:
            self.post_trip_peak_obstacle_normal_n = max(self.post_trip_peak_obstacle_normal_n, obs_norm_now)
        if obs_norm_now > 0.25:
            self.obstacle_contact_steps += 1

        # True opposing-normal pinch detector: two distinct machine bodies pressing opposite sides (dot < -0.5)
        pinch_now = 0.0
        for p_bid, clist in phantom_contacts.items():
            del p_bid
            if len(clist) < 2:
                continue
            for i in range(len(clist)):
                ni, fi, bi = clist[i]
                for j in range(i + 1, len(clist)):
                    nj, fj, bj = clist[j]
                    if bi == bj:
                        continue
                    # At least one must be an active moving effector
                    if bi not in self.active_effector_bids and bj not in self.active_effector_bids:
                        continue
                    if float(np.dot(ni, nj)) < -0.5:
                        pinch_now = max(pinch_now, min(fi, fj))
        self.peak_pinch_opposing_force_n = max(self.peak_pinch_opposing_force_n, pinch_now)

        # 4. Real-time magnetic breakaway equality load monitor (tared translational force in N) + physical trip!
        for bw in self._breakaway_entries:
            eq_id = bw["eq_id"]
            if not bool(data.eq_active[eq_id]):
                continue
            eq_rows = [
                float(data.efc_force[idx])
                for idx in range(int(data.nefc))
                if int(data.efc_type[idx]) == int(mujoco.mjtConstraint.mjCNSTR_EQUALITY)
                and int(data.efc_id[idx]) == eq_id
            ]
            if len(eq_rows) >= 3:
                dyn_eq_force = float(np.linalg.norm(np.array(eq_rows[:3], dtype=np.float64) - bw["tare_vec"]))
            else:
                dyn_eq_force = 0.0
            # Combine tared dynamic translational weld load and external contact load across breakaway subtree
            ext_load = sum(body_contact_load.get(bid, 0.0) for bid in bw["subtree_bids"])
            eff_load = max(dyn_eq_force, ext_load) if ext_load > 0.0 else dyn_eq_force
            if ext_load > 0.5:
                self.peak_breakaway_load_n = max(self.peak_breakaway_load_n, eff_load)
            if self.config.enable_breakaway_trip and ext_load > 0.5 and eff_load >= bw["threshold_n"]:
                data.eq_active[eq_id] = 0
                self.breakaway_tripped = True
                if self.breakaway_trip_time_s is None:
                    self.breakaway_trip_time_s = float(data.time)
                    self.breakaway_trip_substep = int(self.substep_count)
                    self.breakaway_trip_force_n = float(eff_load)
                    self.breakaway_trip_weld = str(bw["name"])

        # 5. Exact GJK/EPA surface-to-surface keep-out clearance from active effectors to phantom head/torso
        head_clr_mm = math.inf
        torso_clr_mm = math.inf
        if self.effector_col_gids and self.head_col_gid >= 0 and self.torso_col_gid >= 0:
            for gid in self.effector_col_gids:
                dh = float(mujoco.mj_geomDistance(model, data, gid, self.head_col_gid, 2.0, None)) * 1000.0
                dt_c = float(mujoco.mj_geomDistance(model, data, gid, self.torso_col_gid, 2.0, None)) * 1000.0
                if dh < head_clr_mm:
                    head_clr_mm = dh
                if dt_c < torso_clr_mm:
                    torso_clr_mm = dt_c
        self.min_head_clearance_mm = min(self.min_head_clearance_mm, head_clr_mm)
        self.min_torso_clearance_mm = min(self.min_torso_clearance_mm, torso_clr_mm)

        if self.record_trace:
            self.trace_time.append(float(data.time))
            self.trace_effector_force_n.append(float(eff_norm_now))
            self.trace_obstacle_force_n.append(float(obs_norm_now))
            self.trace_head_clearance_mm.append(float(head_clr_mm) if math.isfinite(head_clr_mm) else 500.0)
            self.trace_torso_clearance_mm.append(float(torso_clr_mm) if math.isfinite(torso_clr_mm) else 500.0)

        snap = {
            "sim_time_s": round(float(data.time), 4),
            "nan_free": True,
            "effector_normal_n": round(eff_norm_now, 3),
            "effector_shear_n": round(eff_shear_now, 3),
            "bed_support_normal_n": round(bed_norm_now, 3),
            "diaper_support_normal_n": round(diaper_norm_now, 3),
            "phantom_support_normal_n": round(bed_norm_now + diaper_norm_now, 3),
            "bolster_normal_n": round(bolster_norm_now, 3),
            "obstacle_normal_n": round(obs_norm_now, 3),
            "pinch_force_n": round(pinch_now, 3),
            "head_clearance_mm": round(head_clr_mm, 2) if math.isfinite(head_clr_mm) else None,
            "torso_clearance_mm": round(torso_clr_mm, 2) if math.isfinite(torso_clr_mm) else None,
            "breakaway_tripped": bool(self.breakaway_tripped),
        }
        self.last_step = snap
        return snap

    def summary(self) -> dict[str, Any]:
        return {
            "nan_free": bool(self.nan_free),
            "substep_count": int(self.substep_count),
            "peak_moving_to_phantom_normal_n": round(float(self.peak_moving_to_phantom_normal_n), 3),
            "peak_moving_to_phantom_shear_n": round(float(self.peak_moving_to_phantom_shear_n), 3),
            "moving_to_phantom_impulse_ns": round(float(self.moving_to_phantom_impulse_ns), 4),
            "pre_settle_peak_moving_normal_n": round(float(self.pre_settle_peak_moving_normal_n), 3),
            "peak_bed_support_normal_n": round(float(self.peak_bed_support_normal_n), 3),
            "peak_diaper_support_normal_n": round(float(self.peak_diaper_support_normal_n), 3),
            "peak_phantom_support_normal_n": round(float(self.peak_phantom_support_normal_n), 3),
            "peak_bolster_to_phantom_normal_n": round(float(self.peak_bolster_to_phantom_normal_n), 3),
            "peak_obstacle_contact_normal_n": round(float(self.peak_obstacle_contact_normal_n), 3),
            "peak_obstacle_contact_shear_n": round(float(self.peak_obstacle_contact_shear_n), 3),
            "post_trip_peak_obstacle_normal_n": round(float(self.post_trip_peak_obstacle_normal_n), 3),
            "obstacle_contact_steps": int(self.obstacle_contact_steps),
            "peak_pinch_opposing_force_n": round(float(self.peak_pinch_opposing_force_n), 3),
            "min_head_clearance_mm": round(float(self.min_head_clearance_mm), 2)
            if math.isfinite(self.min_head_clearance_mm)
            else None,
            "min_torso_clearance_mm": round(float(self.min_torso_clearance_mm), 2)
            if math.isfinite(self.min_torso_clearance_mm)
            else None,
            "max_joint_vel_rad_s": round(float(self.max_joint_vel_rad_s), 3),
            "max_slide_vel_m_s": round(float(self.max_slide_vel_m_s), 4),
            "max_actuator_force_n": round(float(self.max_actuator_force_n), 3),
            "peak_breakaway_load_n": round(float(self.peak_breakaway_load_n), 3),
            "breakaway_tripped": bool(self.breakaway_tripped),
            "breakaway_trip_time_s": round(float(self.breakaway_trip_time_s), 4)
            if self.breakaway_trip_time_s is not None
            else None,
            "breakaway_trip_force_n": round(float(self.breakaway_trip_force_n), 3),
            "breakaway_trip_weld": self.breakaway_trip_weld,
            "min_pelvis_z_m": round(float(self.min_pelvis_z_m), 4)
            if math.isfinite(self.min_pelvis_z_m)
            else None,
            "max_pelvis_z_m": round(float(self.max_pelvis_z_m), 4)
            if math.isfinite(self.max_pelvis_z_m)
            else None,
        }
