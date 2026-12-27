"""Canonical nonliving articulated test phantom + compliant hinged-flap/tab-peel
diaper proxy (+ optional MuJoCo 4.1.0 ``flexcomp`` deformable cloth/pad study variant).

Parameterized transparently from ``configs/phantom_nominal.json`` and composed
non-mutatingly onto any compiled machine ``MjSpec`` asset.

Status boundary: strictly simulation-only nominal test mannequin inputs; NOT a
clinical or anthropometric safety specification.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.params import load_phantom_config, project_root

from .cad_to_mjcf import CompiledMachineAsset


@dataclass(frozen=True)
class PhantomPosePerturbation:
    """Simultaneous pose shift applied to the supine phantom on the changing bed."""

    dx_mm: float = 0.0  # Along MuJoCo +X (front/back across bed width)
    dy_mm: float = 0.0  # Along MuJoCo +Y (head-to-foot along bed length)
    yaw_deg: float = 0.0  # Rotation about +Z


@dataclass(frozen=True)
class DiaperVariation:
    """Perturbation multipliers for diaper mass, friction, and tab-peel resistance."""

    mass_scale: float = 1.0
    friction_scale: float = 1.0
    tab_peel_scale: float = 1.0


@dataclass(frozen=True)
class PhantomSceneMetadata:
    """Structured metadata describing a composed machine + phantom + diaper scene."""

    machine_id: str
    diaper_mode: str
    phantom_size: str
    phantom_mass_kg: float
    diaper_mass_kg: float
    pelvis_spawn_m: tuple[float, float, float]
    head_keepout_radius_m: float
    torso_keepout_radius_m: float
    pose_perturbation: PhantomPosePerturbation
    diaper_variation: DiaperVariation
    flexcomp_pad_enabled: bool
    phantom_body_names: tuple[str, ...]
    diaper_body_names: tuple[str, ...]
    wiggle_joint_names: tuple[str, ...]


def _add_dual_geom(
    body: Any,
    *,
    name: str,
    geom_type: int,
    size: list[float],
    pos: list[float] | None = None,
    quat: list[float] | None = None,
    fromto: list[float] | None = None,
    mass: float,
    vis_rgba: list[float],
    col_rgba: list[float],
    contype: int,
    conaffinity: int,
    friction: list[float],
    solref: list[float],
    solimp: list[float],
) -> None:
    """Emit strictly separated visual (group=2, mass=0) and collision (group=3) geoms."""
    gv = body.add_geom(name=f"{name}_vis")
    gv.type = geom_type
    gv.size = list(size)
    if pos is not None:
        gv.pos = list(pos)
    if quat is not None:
        gv.quat = list(quat)
    if fromto is not None:
        gv.fromto = list(fromto)
    gv.group = 2
    gv.contype = 0
    gv.conaffinity = 0
    gv.density = 0.0
    gv.mass = 0.0
    gv.rgba = list(vis_rgba)

    gc = body.add_geom(name=f"{name}_col")
    gc.type = geom_type
    gc.size = list(size)
    if pos is not None:
        gc.pos = list(pos)
    if quat is not None:
        gc.quat = list(quat)
    if fromto is not None:
        gc.fromto = list(fromto)
    gc.group = 3
    gc.contype = int(contype)
    gc.conaffinity = int(conaffinity)
    gc.condim = 4
    gc.mass = float(mass)
    gc.friction = list(friction)
    gc.solref = list(solref)
    gc.solimp = list(solimp)
    gc.rgba = list(col_rgba)


def build_phantom_subspec(
    *,
    phantom_size: str = "nominal_12m",
    hip_init_flex_rad: float = 0.0,
    root: Path | None = None,
) -> tuple[mujoco.MjSpec, dict[str, Any]]:
    """Build the articulated nonliving test mannequin as a standalone attachable MjSpec.

    Local frame: pelvis centered at (0, 0, 0); torso & head extend toward -Y;
    thighs & shins extend toward +Y; supine face-up toward +Z; dorsal surfaces of
    pelvis, torso, and head all lie flush in the supine plane ``z = -pel_d / 2``.
    """
    cfg = load_phantom_config(root or project_root())
    prof = cfg["profiles"][phantom_size]
    margins = cfg["keepout_margins_mm"]

    total_m = float(prof["total_mass_kg"])
    pel_l = float(prof["pelvis_length_mm"]) * 0.001
    pel_w = float(prof["pelvis_width_mm"]) * 0.001
    pel_d = float(prof["pelvis_depth_mm"]) * 0.001
    tor_l = float(prof["torso_length_mm"]) * 0.001
    tor_w = float(prof["torso_width_mm"]) * 0.001
    tor_d = float(prof["torso_depth_mm"]) * 0.001
    neck_l = float(prof["neck_length_mm"]) * 0.001
    head_l = float(prof["head_length_mm"]) * 0.001
    head_d = float(prof["head_diameter_mm"]) * 0.001
    thigh_l = float(prof["thigh_length_mm"]) * 0.001
    thigh_r = float(prof["thigh_diameter_mm"]) * 0.0005
    shin_l = float(prof["shin_length_mm"]) * 0.001
    shin_r = float(prof["shin_diameter_mm"]) * 0.0005
    arm_l = float(prof["arm_length_mm"]) * 0.001
    arm_r = float(prof["arm_diameter_mm"]) * 0.0005

    # Supine dorsal-plane alignment: back of torso & head lie flush with back of pelvis (-pel_d / 2)
    torso_z_off = max(0.0, 0.5 * (tor_d - pel_d))
    head_z_off = max(0.0, 0.5 * (head_d - pel_d))
    hip_flex_0 = max(0.0, min(0.65, float(hip_init_flex_rad)))
    knee_flex_0 = -0.55 * hip_flex_0

    spec = mujoco.MjSpec()
    spec.modelname = f"nonliving_phantom_{phantom_size}"
    spec.compiler.degree = False
    spec.compiler.autolimits = True

    vis_skin = [0.88, 0.78, 0.72, 1.0]
    vis_suit = [0.76, 0.84, 0.90, 1.0]
    col_rgba = [0.18, 0.66, 0.90, 0.45]
    skin_fric = [0.68, 0.02, 0.003]
    skin_solref = [0.012, 1.0]
    skin_solimp = [0.90, 0.98, 0.002, 0.5, 2.0]

    # Root pelvis body with 6-DOF freejoint (contype=2, conaffinity=7: collides with machine=1, phantom=2, diaper/obstacle=4)
    # Internal names omit the ``phantom_`` prefix because build_phantom_scene attaches with prefix="phantom_".
    pelvis = spec.worldbody.add_body(name="pelvis")
    pelvis.add_freejoint(name="freejoint")
    _add_dual_geom(
        pelvis,
        name="pelvis",
        geom_type=mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        size=[pel_w * 0.5, pel_l * 0.5, pel_d * 0.5],
        mass=total_m * 0.22,
        vis_rgba=vis_skin,
        col_rgba=col_rgba,
        contype=2,
        conaffinity=7,
        friction=skin_fric,
        solref=skin_solref,
        solimp=skin_solimp,
    )
    pel_site = pelvis.add_site(name="pelvis_site")
    pel_site.type = mujoco.mjtGeom.mjGEOM_SPHERE
    pel_site.size = [0.014, 0.014, 0.014]
    pel_site.group = 4
    pel_site.rgba = [0.15, 0.85, 0.85, 0.40]

    # Articulated torso extending toward -Y
    torso = pelvis.add_body(name="torso", pos=[0.0, -(pel_l * 0.5), 0.0])
    j_lp = torso.add_joint(name="lumbar_pitch")
    j_lp.type = mujoco.mjtJoint.mjJNT_HINGE
    j_lp.axis = [1.0, 0.0, 0.0]
    j_lp.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j_lp.range = [-0.35, 0.35]
    j_lp.stiffness = [14.0, 0.0, 0.0]
    j_lp.damping = [2.5, 0.0, 0.0]
    j_lp.armature = 0.01

    j_lr = torso.add_joint(name="lumbar_roll")
    j_lr.type = mujoco.mjtJoint.mjJNT_HINGE
    j_lr.axis = [0.0, 1.0, 0.0]
    j_lr.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j_lr.range = [-0.25, 0.25]
    j_lr.stiffness = [14.0, 0.0, 0.0]
    j_lr.damping = [2.5, 0.0, 0.0]
    j_lr.armature = 0.01

    _add_dual_geom(
        torso,
        name="torso",
        geom_type=mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        pos=[0.0, -tor_l * 0.5, torso_z_off],
        size=[tor_w * 0.5, tor_l * 0.5, tor_d * 0.5],
        mass=total_m * 0.34,
        vis_rgba=vis_suit,
        col_rgba=col_rgba,
        contype=2,
        conaffinity=7,
        friction=skin_fric,
        solref=skin_solref,
        solimp=skin_solimp,
    )
    tor_site = torso.add_site(name="torso_keepout_site")
    tor_site.type = mujoco.mjtGeom.mjGEOM_ELLIPSOID
    tor_site.pos = [0.0, -tor_l * 0.5, torso_z_off]
    tor_site.size = [tor_w * 0.5, tor_l * 0.5, tor_d * 0.5]
    tor_site.group = 4
    tor_site.rgba = [0.95, 0.45, 0.20, 0.28]

    # Articulated head extending further toward -Y
    head = torso.add_body(name="head", pos=[0.0, -(tor_l + neck_l * 0.5), 0.0])
    j_np = head.add_joint(name="neck_pitch")
    j_np.type = mujoco.mjtJoint.mjJNT_HINGE
    j_np.axis = [1.0, 0.0, 0.0]
    j_np.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j_np.range = [-0.35, 0.35]
    j_np.stiffness = [8.0, 0.0, 0.0]
    j_np.damping = [1.6, 0.0, 0.0]
    j_np.armature = 0.008

    j_ny = head.add_joint(name="neck_yaw")
    j_ny.type = mujoco.mjtJoint.mjJNT_HINGE
    j_ny.axis = [0.0, 0.0, 1.0]
    j_ny.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j_ny.range = [-0.6, 0.6]
    j_ny.stiffness = [6.0, 0.0, 0.0]
    j_ny.damping = [1.4, 0.0, 0.0]
    j_ny.armature = 0.008

    _add_dual_geom(
        head,
        name="head",
        geom_type=mujoco.mjtGeom.mjGEOM_ELLIPSOID,
        pos=[0.0, -(neck_l * 0.5 + head_l * 0.5), head_z_off],
        size=[head_d * 0.5, head_l * 0.5, head_d * 0.5],
        mass=total_m * 0.20,
        vis_rgba=vis_skin,
        col_rgba=col_rgba,
        contype=2,
        conaffinity=7,
        friction=skin_fric,
        solref=skin_solref,
        solimp=skin_solimp,
    )
    head_site = head.add_site(name="head_keepout_site")
    head_site.type = mujoco.mjtGeom.mjGEOM_SPHERE
    head_site.pos = [0.0, -(neck_l * 0.5 + head_l * 0.5), head_z_off]
    head_site.size = [head_d * 0.5, head_d * 0.5, head_d * 0.5]
    head_site.group = 4
    head_site.rgba = [0.95, 0.22, 0.22, 0.30]

    # Bilateral arms along torso flanks
    for side, sx in (("left", -1.0), ("right", 1.0)):
        arm = torso.add_body(name=f"arm_{side}", pos=[sx * (tor_w * 0.52), -tor_l * 0.78, 0.0])
        ja = arm.add_joint(name=f"shoulder_{side}")
        ja.type = mujoco.mjtJoint.mjJNT_HINGE
        ja.axis = [0.0, 0.0, 1.0]
        ja.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        ja.range = [-0.45, 0.45]
        ja.stiffness = [3.0, 0.0, 0.0]
        ja.damping = [0.8, 0.0, 0.0]
        ja.armature = 0.004
        _add_dual_geom(
            arm,
            name=f"arm_{side}",
            geom_type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            fromto=[0.0, 0.0, 0.0, sx * 0.022, arm_l * 0.62, 0.022],
            size=[arm_r, 0.0, 0.0],
            mass=total_m * 0.02,
            vis_rgba=vis_suit,
            col_rgba=col_rgba,
            contype=2,
            conaffinity=7,
            friction=skin_fric,
            solref=skin_solref,
            solimp=skin_solimp,
        )

    # Articulated hips + thighs + knees + shins extending toward +Y (disturbed during leg-wiggle gauntlets!)
    wiggle_joints: list[str] = []
    q_hip_init = [math.cos(0.5 * hip_flex_0), math.sin(0.5 * hip_flex_0), 0.0, 0.0]
    q_knee_init = [math.cos(0.5 * knee_flex_0), math.sin(0.5 * knee_flex_0), 0.0, 0.0]
    for side, sx in (("left", -1.0), ("right", 1.0)):
        thigh = pelvis.add_body(
            name=f"thigh_{side}",
            pos=[sx * (pel_w * 0.28), pel_l * 0.48, 0.0],
            quat=q_hip_init,
        )
        j_flex = thigh.add_joint(name=f"hip_{side}_flex")
        j_flex.type = mujoco.mjtJoint.mjJNT_HINGE
        j_flex.axis = [1.0, 0.0, 0.0]
        j_flex.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j_flex.range = [-0.15 - hip_flex_0, 1.15 - hip_flex_0]
        j_flex.stiffness = [4.5, 0.0, 0.0]
        j_flex.springref = 0.12 - hip_flex_0
        j_flex.damping = [1.1, 0.0, 0.0]
        j_flex.armature = 0.008
        wiggle_joints.append(f"phantom_{j_flex.name}")

        j_abd = thigh.add_joint(name=f"hip_{side}_abd")
        j_abd.type = mujoco.mjtJoint.mjJNT_HINGE
        j_abd.axis = [0.0, 0.0, 1.0]
        j_abd.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j_abd.range = [-0.35, 0.35]
        j_abd.stiffness = [4.0, 0.0, 0.0]
        j_abd.damping = [1.0, 0.0, 0.0]
        j_abd.armature = 0.006

        _add_dual_geom(
            thigh,
            name=f"thigh_{side}",
            geom_type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            fromto=[0.0, 0.015, 0.0, 0.0, thigh_l, 0.0],
            size=[thigh_r, 0.0, 0.0],
            mass=total_m * 0.065,
            vis_rgba=vis_skin,
            col_rgba=col_rgba,
            contype=2,
            conaffinity=7,
            friction=skin_fric,
            solref=skin_solref,
            solimp=skin_solimp,
        )

        shin = thigh.add_body(name=f"shin_{side}", pos=[0.0, thigh_l, 0.0], quat=q_knee_init)
        j_knee = shin.add_joint(name=f"knee_{side}")
        j_knee.type = mujoco.mjtJoint.mjJNT_HINGE
        j_knee.axis = [1.0, 0.0, 0.0]
        j_knee.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j_knee.range = [-1.15 - knee_flex_0, 0.10 - knee_flex_0]
        j_knee.stiffness = [3.2, 0.0, 0.0]
        j_knee.springref = -0.10 - knee_flex_0
        j_knee.damping = [0.8, 0.0, 0.0]
        j_knee.armature = 0.005
        wiggle_joints.append(f"phantom_{j_knee.name}")

        _add_dual_geom(
            shin,
            name=f"shin_{side}",
            geom_type=mujoco.mjtGeom.mjGEOM_CAPSULE,
            fromto=[0.0, 0.015, 0.0, 0.0, shin_l, 0.0],
            size=[shin_r, 0.0, 0.0],
            mass=total_m * 0.035,
            vis_rgba=vis_skin,
            col_rgba=col_rgba,
            contype=2,
            conaffinity=7,
            friction=skin_fric,
            solref=skin_solref,
            solimp=skin_solimp,
        )

    # Exclude internal adjacent phantom self-contacts where hip/torso capsules overlap at rest
    for idx, (b1, b2) in enumerate(
        (
            ("thigh_left", "thigh_right"),
            ("shin_left", "shin_right"),
            ("arm_left", "pelvis"),
            ("arm_right", "pelvis"),
        )
    ):
        ex = spec.add_exclude(name=f"self_ex_{idx}")
        ex.bodyname1 = b1
        ex.bodyname2 = b2

    info = {
        "phantom_size": phantom_size,
        "total_mass_kg": total_m,
        "pelvis_half_depth_m": pel_d * 0.5,
        "head_keepout_radius_m": (head_d * 0.5) + float(margins["head_min_clearance_mm"]) * 0.001,
        "torso_keepout_radius_m": (tor_d * 0.5) + float(margins["torso_min_clearance_mm"]) * 0.001,
        "body_names": (
            "phantom_pelvis",
            "phantom_torso",
            "phantom_head",
            "phantom_arm_left",
            "phantom_arm_right",
            "phantom_thigh_left",
            "phantom_thigh_right",
            "phantom_shin_left",
            "phantom_shin_right",
        ),
        "wiggle_joints": tuple(wiggle_joints),
    }
    return spec, info


def build_diaper_subspec(
    *,
    diaper_mode: str = "standard_tabbed",
    variation: DiaperVariation | None = None,
    root: Path | None = None,
) -> tuple[mujoco.MjSpec, dict[str, Any]]:
    """Build the compliant hinged-flap & tab-peel diaper proxy as an attachable MjSpec."""
    cfg = load_phantom_config(root or project_root())
    d_cfg = cfg["diaper_proxy"][diaper_mode]
    var = variation or DiaperVariation()

    core_l = float(d_cfg["core_length_mm"]) * 0.001
    core_w = float(d_cfg["core_width_mm"]) * 0.001
    core_t = float(d_cfg["core_thickness_mm"]) * 0.001
    wing_w = float(d_cfg["wing_width_mm"]) * 0.001
    tab_l = float(d_cfg["tab_length_mm"]) * 0.001
    tab_w = float(d_cfg["tab_width_mm"]) * 0.001

    base_mass = 0.085 * float(var.mass_scale)
    fric_mu = max(0.15, min(1.5, 0.55 * float(var.friction_scale)))
    diaper_fric = [fric_mu, 0.015, 0.002]
    diaper_solref = [0.014, 1.0]
    diaper_solimp = [0.88, 0.96, 0.002, 0.5, 2.0]
    vis_col = [0.96, 0.96, 0.92, 1.0]
    tab_col = [0.24, 0.72, 0.64, 1.0] if diaper_mode == "indexed_cassette" else [0.88, 0.42, 0.52, 1.0]
    col_rgba = [0.95, 0.85, 0.25, 0.45]

    spec = mujoco.MjSpec()
    spec.modelname = f"compliant_diaper_{diaper_mode}"
    spec.compiler.degree = False
    spec.compiler.autolimits = True

    # Internal names omit ``diaper_`` because build_phantom_scene attaches with prefix="diaper_".
    core = spec.worldbody.add_body(name="core")
    core.add_freejoint(name="freejoint")
    _add_dual_geom(
        core,
        name="core_pad",
        geom_type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[core_w * 0.5, core_l * 0.5, core_t * 0.5],
        mass=base_mass * 0.64,
        vis_rgba=vis_col,
        col_rgba=col_rgba,
        contype=4,
        conaffinity=7,
        friction=diaper_fric,
        solref=diaper_solref,
        solimp=diaper_solimp,
    )

    # Bilateral compliant hinged wrap-wings (+X front, -X rear) + peelable fastener tabs
    # Gently pre-cupped upward (24 deg wing + 37 deg tab) so wings stay below supine arms AND
    # nest cleanly inside narrow side bolsters (M04 318 mm inner span) even under +-15 mm shift!
    wing_cup_rad = 0.42
    tab_cup_rad = 0.65
    for side, sx in (("front", 1.0), ("rear", -1.0)):
        q_cup = [math.cos(0.5 * wing_cup_rad), 0.0, -sx * math.sin(0.5 * wing_cup_rad), 0.0]
        wing = core.add_body(name=f"wing_{side}", pos=[sx * (core_w * 0.5), 0.0, 0.0], quat=q_cup)
        jw = wing.add_joint(name=f"wing_{side}_hinge")
        jw.type = mujoco.mjtJoint.mjJNT_HINGE
        jw.axis = [0.0, -sx, 0.0]  # Positive angle wraps upward around pelvis!
        jw.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        jw.range = [-0.15 - wing_cup_rad, 1.35 - wing_cup_rad]
        jw.stiffness = [0.25, 0.0, 0.0]
        jw.springref = 0.22 - wing_cup_rad
        jw.damping = [0.08, 0.0, 0.0]
        jw.armature = 0.002

        _add_dual_geom(
            wing,
            name=f"wing_{side}",
            geom_type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sx * (wing_w * 0.5), 0.0, 0.0],
            size=[wing_w * 0.5, core_l * 0.36, core_t * 0.30],
            mass=base_mass * 0.14,
            vis_rgba=vis_col,
            col_rgba=col_rgba,
            contype=4,
            conaffinity=7,
            friction=diaper_fric,
            solref=diaper_solref,
            solimp=diaper_solimp,
        )

        # Peelable fastener tab on wing outer edge with calibrated peel frictionloss
        q_tab = [math.cos(0.5 * tab_cup_rad), 0.0, -sx * math.sin(0.5 * tab_cup_rad), 0.0]
        tab = wing.add_body(name=f"tab_{side}", pos=[sx * wing_w, 0.0, 0.0], quat=q_tab)
        jt = tab.add_joint(name=f"tab_{side}_peel")
        jt.type = mujoco.mjtJoint.mjJNT_HINGE
        jt.axis = [0.0, -sx, 0.0]
        jt.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        jt.range = [-1.4 - tab_cup_rad, 1.4 - tab_cup_rad]
        jt.stiffness = [0.05, 0.0, 0.0]
        jt.damping = [0.04, 0.0, 0.0]
        jt.frictionloss = 0.12 * float(var.tab_peel_scale)
        jt.armature = 0.001

        _add_dual_geom(
            tab,
            name=f"tab_{side}",
            geom_type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[sx * (tab_l * 0.5), 0.0, 0.0],
            size=[tab_l * 0.5, tab_w * 0.5, core_t * 0.22],
            mass=base_mass * 0.04,
            vis_rgba=tab_col,
            col_rgba=col_rgba,
            contype=4,
            conaffinity=7,
            friction=diaper_fric,
            solref=diaper_solref,
            solimp=diaper_solimp,
        )

    info = {
        "diaper_mode": diaper_mode,
        "total_mass_kg": round(base_mass, 4),
        "core_thickness_m": core_t,
        "body_names": (
            "diaper_core",
            "diaper_wing_front",
            "diaper_wing_rear",
            "diaper_tab_front",
            "diaper_tab_rear",
        ),
    }
    return spec, info


def _attach_flexcomp_cloth_pad(
    scene_spec: mujoco.MjSpec,
    pos_m: tuple[float, float, float],
    quat: list[float] | None = None,
) -> None:
    """Attach an optional MuJoCo 4.1.0 deformable 2D ``<flexcomp>`` cloth/pad layer
    for soft-contact compliance studies (uses ``integrator="discrete"`` per MuJoCo rules)."""
    scene_spec.option.integrator = mujoco.mjtIntegrator.mjINT_DISCRETE
    scene_spec.option.timestep = min(float(scene_spec.option.timestep), 0.001)
    flex_xml = """
    <mujoco model="deformable_diaper_cloth_pad">
      <worldbody>
        <flexcomp name="diaper_flex_cloth" type="grid" count="5 6 1"
                  spacing="0.030 0.036 0.012" pos="0 0 0" mass="0.042"
                  radius="0.004" dim="2" rgba="0.95 0.94 0.88 0.95">
          <contact contype="4" conaffinity="7" condim="3"
                   solref="0.015 1" solimp="0.88 0.96 0.002"/>
          <edge equality="true"/>
        </flexcomp>
      </worldbody>
    </mujoco>
    """
    flex_spec = mujoco.MjSpec.from_string(flex_xml)
    # Attach to a static worldbody frame (zero joints on parent body per MuJoCo flexcomp rule!)
    frame_kwargs: dict[str, Any] = {
        "name": "flexcomp_pad_frame",
        "pos": [float(pos_m[0]), float(pos_m[1]), float(pos_m[2])],
    }
    if quat is not None:
        frame_kwargs["quat"] = [float(v) for v in quat]
    frame = scene_spec.worldbody.add_frame(**frame_kwargs)
    scene_spec.attach(flex_spec, frame=frame, prefix="flex_")


def _probe_bed_and_leg_surfaces(
    asset: CompiledMachineAsset,
    px: float,
    py: float,
    yaw_rad: float,
    bed_z: float,
    pel_l: float,
    thigh_l: float,
    shin_l: float,
) -> tuple[float, float]:
    """Cast downward collision rays over the diaper core and leg footprints to find
    the exact highest bed/saddle/bladder/bolster surface so spawn penetration is 0.0 mm."""
    m = mujoco.MjModel.from_xml_path(str(asset.xml_path))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    geomgroup = np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8)
    gid_out = np.array([-1], dtype=np.int32)
    ray_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    def _probe_max_z(xs_loc: np.ndarray, ys_loc: np.ndarray, z_ceiling: float) -> float:
        z_hi = bed_z
        for xl in xs_loc:
            for yl in ys_loc:
                wx = px + cy * float(xl) - sy * float(yl)
                wy = py + sy * float(xl) + cy * float(yl)
                orig = np.array([wx, wy, z_ceiling], dtype=np.float64)
                dist = float(mujoco.mj_ray(m, d, orig, ray_dir, geomgroup, 1, -1, gid_out))
                if dist > 1e-4 and gid_out[0] >= 0:
                    hz = z_ceiling - dist
                    if bed_z - 0.01 <= hz <= z_ceiling - 0.002:
                        z_hi = max(z_hi, hz)
        return z_hi

    # Probe diaper core footprint (strictly inside side bolsters, ceiling 55 mm above mattress)
    diaper_surface_z = _probe_max_z(
        np.linspace(-0.065, 0.065, 5),
        np.linspace(-0.125, 0.125, 7),
        bed_z + 0.055,
    )
    # Probe thigh & shin corridor (ceiling 68 mm above mattress to catch thigh tilt bolsters)
    leg_surface_z = _probe_max_z(
        np.linspace(-0.085, 0.085, 5),
        np.linspace(pel_l * 0.45, pel_l * 0.48 + thigh_l + shin_l * 0.85, 7),
        bed_z + 0.068,
    )
    return diaper_surface_z, leg_surface_z


def build_phantom_scene(
    asset: CompiledMachineAsset,
    *,
    phantom_size: str = "nominal_12m",
    pose_perturbation: PhantomPosePerturbation | None = None,
    diaper_variation: DiaperVariation | None = None,
    enable_flexcomp_pad: bool = False,
    timestep: float = 0.002,
    root: Path | None = None,
) -> tuple[mujoco.MjSpec, PhantomSceneMetadata]:
    """Compose a standalone compiled machine asset with the canonical nonliving
    articulated phantom, compliant diaper proxy, and studio lighting/floor in memory
    without mutating the machine's ``model.xml`` on disk."""
    pose_p = pose_perturbation or PhantomPosePerturbation()
    diap_v = diaper_variation or DiaperVariation()

    # Load a fresh in-memory copy of the standalone compiled machine asset (never mutates model.xml on disk).
    # Keeping the machine as the root spec allows attaching diaper/phantom with explicit non-empty prefixes
    # (zero MuJoCo empty-prefix warnings) while preserving all unprefixed machine body/joint/site names.
    scene = mujoco.MjSpec.from_file(str(asset.xml_path))
    scene.modelname = f"{asset.model_name}_phantom_scene"
    scene.compiler.degree = False
    scene.compiler.autolimits = True

    scene.option.timestep = float(timestep)
    scene.option.integrator = (
        mujoco.mjtIntegrator.mjINT_DISCRETE
        if enable_flexcomp_pad
        else mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    )
    scene.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    scene.option.impratio = 10.0
    scene.option.gravity = [0.0, 0.0, -9.81]

    # Single consolidated <visual> block with generous offscreen resolution
    scene.visual.global_.offwidth = 1280
    scene.visual.global_.offheight = 960
    scene.visual.global_.azimuth = 38.0
    scene.visual.global_.elevation = -22.0
    scene.visual.headlight.diffuse = [0.65, 0.65, 0.65]
    scene.visual.headlight.ambient = [0.35, 0.35, 0.35]
    scene.visual.headlight.specular = [0.15, 0.15, 0.15]

    scene.add_texture(
        name="studio_skybox",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.90, 0.93, 0.97],
        rgb2=[0.74, 0.80, 0.88],
        width=256,
        height=1024,
    )
    scene.add_texture(
        name="studio_floor_tex",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.84, 0.87, 0.90],
        rgb2=[0.78, 0.82, 0.86],
        markrgb=[0.66, 0.70, 0.75],
        width=256,
        height=256,
    )
    fl_mat = scene.add_material(name="studio_floor_mat", texrepeat=[8, 8], texuniform=True, reflectance=0.06)
    fl_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "studio_floor_tex"

    scene.worldbody.add_light(
        name="key_light",
        pos=[2.0, -1.6, 3.2],
        dir=[-0.5, 0.4, -0.8],
        diffuse=[0.75, 0.75, 0.74],
        specular=[0.20, 0.20, 0.20],
        castshadow=True,
    )
    scene.worldbody.add_light(
        name="fill_light",
        pos=[-2.2, 1.8, 2.4],
        dir=[0.6, -0.5, -0.6],
        diffuse=[0.35, 0.38, 0.42],
        specular=[0.05, 0.05, 0.05],
        castshadow=False,
    )

    floor = scene.worldbody.add_geom(name="floor")
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [6.0, 6.0, 0.05]
    floor.material = "studio_floor_mat"
    floor.contype = 1
    floor.conaffinity = 7
    floor.condim = 4
    floor.friction = [0.80, 0.02, 0.004]

    # 2. Compute perturbed supine spawn pose cleanly above the machine's bed/saddle/bladder/bolster surface
    cfg_all = load_phantom_config(root or project_root())
    prof = cfg_all["profiles"][phantom_size]
    pel_l = float(prof["pelvis_length_mm"]) * 0.001
    pel_d = float(prof["pelvis_depth_mm"]) * 0.001
    thigh_l = float(prof["thigh_length_mm"]) * 0.001
    thigh_r = float(prof["thigh_diameter_mm"]) * 0.0005
    shin_l = float(prof["shin_length_mm"]) * 0.001

    base_yaw_deg = float(asset.phantom_yaw_deg)
    base_yaw_rad = math.radians(base_yaw_deg)
    cb, sb = math.cos(base_yaw_rad), math.sin(base_yaw_rad)
    dx_m = float(pose_p.dx_mm) * 0.001
    dy_m = float(pose_p.dy_mm) * 0.001
    px = float(asset.pelvis_pos_m[0]) + (cb * dx_m - sb * dy_m)
    py = float(asset.pelvis_pos_m[1]) + (sb * dx_m + cb * dy_m)
    bed_z = float(asset.bed_top_z_m)
    yaw_rad = math.radians(base_yaw_deg + float(pose_p.yaw_deg))
    yaw_quat = [math.cos(0.5 * yaw_rad), 0.0, 0.0, math.sin(0.5 * yaw_rad)]

    diaper_surface_z, leg_surface_z = _probe_bed_and_leg_surfaces(
        asset, px, py, yaw_rad, bed_z, pel_l, thigh_l, shin_l
    )

    # 3. Attach compliant diaper proxy cleanly above highest bed/saddle/bladder surface
    diaper_spec, d_info = build_diaper_subspec(
        diaper_mode=asset.diaper_mode,
        variation=diap_v,
        root=root,
    )
    diaper_z = diaper_surface_z + float(d_info["core_thickness_m"]) * 0.5 + 0.0015
    d_frame = scene.worldbody.add_frame(
        name="diaper_spawn_frame",
        pos=[px, py, diaper_z],
        quat=yaw_quat,
    )
    scene.attach(diaper_spec, frame=d_frame, prefix="diaper_")

    # 4. Attach optional MuJoCo 4.1.0 deformable flexcomp cloth pad study variant
    flex_extra_z = 0.0
    if enable_flexcomp_pad:
        _attach_flexcomp_cloth_pad(
            scene,
            (px, py, diaper_z + float(d_info["core_thickness_m"]) * 0.5 + 0.006),
            quat=yaw_quat,
        )
        flex_extra_z = 0.010

    # 5. Compute natural hip flexion if a thigh bolster rises above resting supine thigh bottom
    pelvis_z = diaper_z + float(d_info["core_thickness_m"]) * 0.5 + pel_d * 0.5 + 0.0015 + flex_extra_z
    leg_clearance_needed = (leg_surface_z + thigh_r + 0.003) - pelvis_z
    hip_init_flex_rad = 0.0
    if leg_clearance_needed > 0.0:
        # Angle thighs naturally upward over contoured thigh-tilt bolster so t=0 penetration is 0.0 mm
        sin_a = min(0.55, leg_clearance_needed / max(0.35 * thigh_l, 0.04))
        hip_init_flex_rad = math.asin(sin_a) + 0.06

    # Attach canonical nonliving articulated test phantom directly above diaper core
    phantom_spec, p_info = build_phantom_subspec(
        phantom_size=phantom_size,
        hip_init_flex_rad=hip_init_flex_rad,
        root=root,
    )
    p_frame = scene.worldbody.add_frame(
        name="phantom_spawn_frame",
        pos=[px, py, pelvis_z],
        quat=yaw_quat,
    )
    scene.attach(phantom_spec, frame=p_frame, prefix="phantom_")

    # Add convenient named studio inspection cameras
    cx, cy, cz = px, py, bed_z + 0.15
    cam_iso = scene.worldbody.add_camera(name="studio_iso")
    cam_iso.pos = [cx + 1.55, cy - 1.15, cz + 0.95]
    cam_iso.mode = mujoco.mjtCamLight.mjCAMLIGHT_FIXED
    # Point camera toward (cx, cy, cz): MuJoCo cameras look along -Z_cam with +X_cam=right, +Y_cam=up
    fwd = np.array([cx - (cx + 1.55), cy - (cy - 1.15), cz - (cz + 0.95)], dtype=np.float64)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    rot_mat = np.column_stack([right, up, -fwd]).astype(np.float64)
    q_cam = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q_cam, rot_mat.ravel())
    cam_iso.quat = [float(v) for v in q_cam]
    cam_iso.fovy = 42.0

    scene.add_text(
        name="phantom_scene_status_boundary",
        data=f"simulation_only={STATUS_BOUNDARY['simulation_only']};physical_operation_authorized=false",
    )

    meta = PhantomSceneMetadata(
        machine_id=asset.machine_id,
        diaper_mode=asset.diaper_mode,
        phantom_size=phantom_size,
        phantom_mass_kg=float(p_info["total_mass_kg"]),
        diaper_mass_kg=float(d_info["total_mass_kg"]),
        pelvis_spawn_m=(round(px, 5), round(py, 5), round(pelvis_z, 5)),
        head_keepout_radius_m=float(p_info["head_keepout_radius_m"]),
        torso_keepout_radius_m=float(p_info["torso_keepout_radius_m"]),
        pose_perturbation=pose_p,
        diaper_variation=diap_v,
        flexcomp_pad_enabled=bool(enable_flexcomp_pad),
        phantom_body_names=tuple(p_info["body_names"]),
        diaper_body_names=tuple(d_info["body_names"]),
        wiggle_joint_names=tuple(p_info["wiggle_joints"]),
    )
    return scene, meta
