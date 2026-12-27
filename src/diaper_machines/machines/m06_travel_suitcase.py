"""Wave 2 — M06: Portable Carry-On TravelSuitcase Changer (Dual-State Stowed/Deployed).

Key engineering upgrades fixing M06_travelsuitcase.blend defects (oversized 900x600 mm shell
and -25 mm floor-clipping leg):
- Stowed 3D B-Rep outer envelope verified strictly <= 560 x 360 x 230 mm (IATA carry-on size)
- Zero floor clipping (zmin >= 0.0 mm) across stowed, fold, extension, and deployed states via
  two-stage folding + telescoping legs with diagonal mechanical locking struts
- Dual telescoping head/foot bed extension wings sliding cleanly through slotted shell end walls
  from the 540 mm carry-on case out to an 810 mm padded surface clearing newborn_p05..toddler_p95
- Hinged clamshell lid (0 -> 95 deg) on an exterior rear barrel hinge with twin mechanical
  locking lid stays, slim dual-mode organizer liner, and fold-out corner wipe-web assist arm
  verified for zero self-collision in BOTH stowed and deployed states.
"""

from __future__ import annotations

import json
import math
from functools import lru_cache
from pathlib import Path
from typing import Any

import cadquery as cq
from pydantic import Field, model_validator

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.params import (
    AssemblyGraph,
    BaseMachineParams,
    ContactRule,
    KeepOutZone,
    MachinePose,
    MjSpecBundle,
    MotionPhase,
    PartNode,
    compose_locations,
    estimate_assembly_masses,
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
)
from diaper_machines.subsystems import build_phantom_keepouts
from diaper_machines.subsystems._geom import (
    box_solid,
    cylinder_along,
    dogbone_link_profile,
    extruded_polygon,
    hollow_cabinet_box,
    hollow_cylinder_along,
    pocketed_plate,
    rounded_plate,
)


def _rect_2d(w: float, h: float) -> list[tuple[float, float]]:
    hw, hh = w / 2.0, h / 2.0
    return [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]


def _rect_at_2d(cx: float, cy: float, w: float, h: float) -> list[tuple[float, float]]:
    hw, hh = w / 2.0, h / 2.0
    return [(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]


def _rounded_rect_2d(w: float, h: float, r: float, arc_steps: int = 5) -> list[tuple[float, float]]:
    hw, hh = w / 2.0, h / 2.0
    rr = min(r, hw * 0.45, hh * 0.45)
    corners = [
        (hw - rr, -hh + rr, -math.pi / 2.0, 0.0),
        (hw - rr, hh - rr, 0.0, math.pi / 2.0),
        (-hw + rr, hh - rr, math.pi / 2.0, math.pi),
        (-hw + rr, -hh + rr, math.pi, 1.5 * math.pi),
    ]
    pts: list[tuple[float, float]] = []
    for cx, cy, a0, a1 in corners:
        for i in range(arc_steps + 1):
            ang = a0 + (a1 - a0) * (i / arc_steps)
            pts.append((round(cx + rr * math.cos(ang), 4), round(cy + rr * math.sin(ang), 4)))
    return pts


@lru_cache(maxsize=32)
def _m06_lower_shell_solid(L: float, W: float, h_low: float, wall: float, slot_y: float, slot_w: float, slot_z: float) -> cq.Shape:
    """Cached lower carry-on suitcase hardshell with clean side pass-through slots for telescoping wings."""
    outer = rounded_plate(L, W, h_low, corner_r_mm=16.0)
    inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, wall)).box(L - 2.0 * wall, W - 2.0 * wall, h_low)
    slot = cq.Workplane("XY").transformed(offset=(0.0, slot_y, slot_z)).box(L + 8.0, slot_w, 24.0)
    return cq.Workplane("XY").add(outer).cut(inner).cut(slot).val()


@lru_cache(maxsize=32)
def _m06_lid_shell_solid(L: float, W: float, h_lid: float, wall: float) -> cq.Shape:
    outer = rounded_plate(L, W, h_lid, corner_r_mm=16.0)
    inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -wall)).box(L - 2.0 * wall, W - 2.0 * wall, h_lid)
    return cq.Workplane("XY").add(outer).cut(inner).val()


@lru_cache(maxsize=8)
def _m06_outrigger_clevis_solid(sy: float, out_piv_y: float) -> cq.Shape:
    """Cached lower-leg outrigger pivot clevis arm + cylindrical hinge trunnion."""
    arm_w = out_piv_y - 7.4
    oclev_arm = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, sy * (7.4 + arm_w / 2.0), 2.0))
        .box(14.0, arm_w, 6.0)
    )
    oclev_trun = (
        cq.Workplane("YZ")
        .center(sy * out_piv_y, 0.0)
        .circle(5.4)
        .extrude(7.0, both=True)
    )
    return oclev_arm.union(oclev_trun).val()


class M06Params(BaseMachineParams):
    shell_length_mm: float = Field(default=538.0, ge=460.0, le=920.0)
    shell_width_mm: float = Field(default=342.0, ge=300.0, le=620.0)
    lower_shell_height_mm: float = Field(default=112.0, ge=90.0, le=180.0)
    lid_shell_height_mm: float = Field(default=74.0, ge=55.0, le=130.0)
    # Airline carry-on envelope verification ceilings (mm)
    max_stowed_length_mm: float = Field(default=560.0, ge=480.0, le=650.0)
    max_stowed_width_mm: float = Field(default=360.0, ge=320.0, le=450.0)
    max_stowed_height_mm: float = Field(default=230.0, ge=180.0, le=280.0)
    deployed_leg_height_mm: float = Field(default=680.0, ge=540.0, le=780.0)
    leg_splay_x_deg: float = Field(default=14.0, ge=0.0, le=20.0)
    outrigger_reach_mm: float = Field(default=255.0, ge=150.0, le=300.0)
    bed_wing_extension_mm: float = Field(default=155.0, ge=100.0, le=210.0)
    lid_open_angle_deg: float = Field(default=95.0, ge=85.0, le=110.0)
    arm_link1_mm: float = Field(default=155.0, ge=110.0, le=210.0)
    arm_link2_mm: float = Field(default=145.0, ge=100.0, le=200.0)
    arm_deploy_rise_mm: float = Field(default=265.0, ge=210.0, le=320.0)

    @model_validator(mode="after")
    def check_m06_params(self) -> "M06Params":
        if self.arm_link1_mm + self.arm_link2_mm < 240.0:
            raise ValueError("Deployable wipe arm must provide >= 240 mm combined reach")
        return self


class M06TravelSuitcaseBuilder:
    machine_id = "m06"
    display_name = "M06 Portable Carry-On TravelSuitcase Changer"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M06Params:
        return M06Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M06Params:
        cfg_path = root / "configs" / "m06.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M06Params.model_validate(data)

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M06Params)
        lid = params.lid_open_angle_deg
        wext = params.bed_wing_extension_mm
        rise = params.arm_deploy_rise_mm
        splay = -params.leg_splay_x_deg
        return [
            MotionPhase(
                name="unfold_legs",
                start_pose={"leg_fold_deg": 90.0, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Swing collapsed telescoping legs down and out to splayed stance from carry-on underside channels",
            ),
            MotionPhase(
                name="extend_legs_open_lid",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Extend splayed telescoping legs & fold-out Y-stabilizer outriggers, latch lid at 95 deg, and slide bed wings out",
            ),
            MotionPhase(
                name="rise_assist_arm",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Elevate corner telescoping wipe-web arm straight up above occupant keep-out ceiling",
            ),
            MotionPhase(
                name="sweep_perineal_clean",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 66.0, "arm_elbow_deg": 24.0},
                description="Swing fold-out wipe-web arm across perineal zone strictly clear of head/torso",
            ),
            MotionPhase(
                name="fold_arm_down",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 66.0, "arm_elbow_deg": 24.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Swing assist arm cleanly back to rear park alignment before lowering",
            ),
            MotionPhase(
                name="lower_arm_retract_wings",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": wext, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Lower assist arm cleanly into rear suitcase recess and retract wings before closing lid",
            ),
            MotionPhase(
                name="close_lid_collapse_legs",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 1.0, "outrigger_frac": 1.0, "lid_deg": lid, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": splay, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Close clamshell lid over stowed arm and collapse telescoping leg shafts & stabilizer outriggers",
            ),
            MotionPhase(
                name="fold_legs_stow",
                start_pose={"leg_fold_deg": splay, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                end_pose={"leg_fold_deg": 90.0, "leg_ext_frac": 0.0, "outrigger_frac": 0.0, "lid_deg": 0.0, "wing_ext_mm": 0.0, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
                description="Fold collapsed legs & stowed outriggers flat beneath suitcase to compact IATA carry-on envelope",
            ),
        ]

    def _tray_base_z(self, p: M06Params, leg_fold_deg: float, leg_ext_frac: float) -> float:
        """Exact lower-shell underside Z guaranteeing zero floor clipping (zmin >= 0) across all splayed/stowed poses."""
        leg_len = 178.0 + (p.deployed_leg_height_mm - 28.0 - 178.0) * leg_ext_frac
        rad = math.radians(leg_fold_deg)
        # Cylindrical pivot sits at z_tray - 16.5; tilted cylindrical foot R=12 mm drops to (leg_len + 10.2)*cos + 12*|sin|
        foot_bottom_drop = (leg_len + 10.2) * max(0.0, math.cos(rad)) + 12.0 * abs(math.sin(rad))
        return max(33.5, foot_bottom_drop + 16.8)

    def keepout_zones(self, params: BaseMachineParams, *, deployed: bool = True) -> list[KeepOutZone]:
        assert isinstance(params, M06Params)
        if not deployed:
            return []
        z_tray = self._tray_base_z(params, -params.leg_splay_x_deg, 1.0)
        pad_top_z = z_tray + params.lower_shell_height_mm - 12.0 + 11.0
        bed_origin = make_location((0.0, -34.0, pad_top_z - 40.0))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=155.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M06Params)
        failures: list[dict[str, Any]] = []

        # 1. Exact 3D B-Rep STOWED IATA carry-on envelope verification
        ph0 = self.motion_cycle(params)[0]
        g_stowed = self.build_assembly(params, MachinePose(phase="stowed_check", t=0.0, dof_values=dict(ph0.start_pose)))
        bb_s = aabb_of_shape(g_stowed.to_compound())
        stowed_dims = [round(bb_s[3] - bb_s[0], 2), round(bb_s[4] - bb_s[1], 2), round(bb_s[5] - bb_s[2], 2)]
        limits = [params.max_stowed_length_mm, params.max_stowed_width_mm, params.max_stowed_height_mm]
        if any(s > lim + 1e-3 for s, lim in zip(stowed_dims, limits)):
            failures.append(
                {
                    "check": "m06_carryon_envelope",
                    "stowed_size_mm": stowed_dims,
                    "carryon_limit_mm": limits,
                    "message": "Stowed TravelSuitcase exceeds IATA portable carry-on envelope.",
                }
            )
        if bb_s[2] < -0.5:
            failures.append({"check": "m06_stowed_floor_clip", "zmin_mm": round(bb_s[2], 3)})

        # 2. Exact 3D B-Rep DEPLOYED zmin & reach check
        ph_dep = self.motion_cycle(params)[3]
        g_dep = self.build_assembly(params, MachinePose(phase="deployed_check", t=1.0, dof_values=dict(ph_dep.end_pose)))
        bb_d = aabb_of_shape(g_dep.to_compound())
        if bb_d[2] < -0.5:
            failures.append({"check": "m06_deployed_floor_clip", "zmin_mm": round(bb_d[2], 3)})

        # Exact deployed diagonal leg-locking strut angle computed from actual 3D splayed leg geometry
        z_tray_dep = self._tray_base_z(params, -params.leg_splay_x_deg, 1.0)
        piv_z_dep = z_tray_dep - 16.5
        strut_r = 3.2
        rad_splay = math.radians(-params.leg_splay_x_deg)
        leg_x = params.shell_length_mm / 2.0 - 44.0
        p2x_dep = leg_x - 140.0 * math.sin(rad_splay)
        p2z_dep = piv_z_dep - 140.0 * math.cos(rad_splay)
        p1x_dep = leg_x - 126.0
        dx_est, dz_est = p2x_dep - p1x_dep, p2z_dep - (z_tray_dep - 5.6)
        ang_est = math.atan2(dx_est, dz_est)
        p1z_dep = z_tray_dep - 0.5 - strut_r * abs(math.sin(ang_est))
        strut_angle_deg = math.degrees(math.atan2(abs(p2x_dep - p1x_dep), abs(p2z_dep - p1z_dep)))
        if strut_angle_deg < 25.0:
            failures.append({"check": "m06_leg_strut_lock_angle", "angle_deg": round(strut_angle_deg, 2), "min_deg": 25.0})

        # Verify deployed splayed + outrigger foot stance widens base well beyond narrow shell width
        leg_len_dep = params.deployed_leg_height_mm - 28.0
        deployed_foot_span_x = 2.0 * (leg_x + (leg_len_dep + 5.2) * math.sin(math.radians(params.leg_splay_x_deg)))
        deployed_foot_span_y = 2.0 * ((params.shell_width_mm / 2.0 - 42.0) + params.outrigger_reach_mm)
        if deployed_foot_span_x < 650.0 or deployed_foot_span_y < 680.0:
            failures.append(
                {
                    "check": "m06_deployed_outrigger_stance",
                    "deployed_foot_span_x_mm": round(deployed_foot_span_x, 1),
                    "deployed_foot_span_y_mm": round(deployed_foot_span_y, 1),
                }
            )

        turret_x = params.shell_length_mm / 2.0 - 44.0
        turret_y = params.shell_width_mm / 2.0 - 38.0
        th1 = math.radians(180.0 + 66.0)
        th2 = th1 + math.radians(24.0)
        ee_x = turret_x + params.arm_link1_mm * math.cos(th1) + params.arm_link2_mm * math.cos(th2)
        ee_y = turret_y + params.arm_link1_mm * math.sin(th1) + params.arm_link2_mm * math.sin(th2)
        dist_to_pelvis = math.hypot(ee_x - 155.0, ee_y - (-34.0))
        if dist_to_pelvis > 140.0:
            failures.append(
                {
                    "check": "m06_arm_perineal_reach",
                    "tip_xy_mm": [round(ee_x, 2), round(ee_y, 2)],
                    "distance_to_pelvis_mm": round(dist_to_pelvis, 2),
                }
            )

        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "manual_dof": 3,
            "stowed_size_mm": stowed_dims,
            "carryon_limit_mm": limits,
            "deployed_size_mm": [round(bb_d[3] - bb_d[0], 2), round(bb_d[4] - bb_d[1], 2), round(bb_d[5] - bb_d[2], 2)],
            "deployed_zmin_mm": round(bb_d[2], 3),
            "leg_locking_strut_angle_deg": round(strut_angle_deg, 2),
            "deployed_foot_span_xy_mm": [round(deployed_foot_span_x, 1), round(deployed_foot_span_y, 1)],
            "deployed_arm_tip_xy_mm": [round(ee_x, 2), round(ee_y, 2)],
            "power_loss_retraction_direction": "mechanical_leg_and_lid_stay_locks_with_lightweight_arm_brake",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M06Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        L, W = p.shell_length_mm, p.shell_width_mm
        h_low = p.lower_shell_height_mm
        h_lid = p.lid_shell_height_mm
        wall = 8.0

        fold_deg = max(-25.0, min(90.0, pose.get("leg_fold_deg", 90.0)))
        ext_frac = max(0.0, min(1.0, pose.get("leg_ext_frac", 0.0)))
        outrigger_frac = max(0.0, min(1.0, pose.get("outrigger_frac", ext_frac)))
        lid_deg = pose.get("lid_deg", 0.0)
        wing_ext = pose.get("wing_ext_mm", 0.0)
        arm_rise = pose.get("arm_rise_mm", 0.0)
        arm_yaw = pose.get("arm_yaw_deg", 0.0)
        arm_elbow = pose.get("arm_elbow_deg", 0.0)

        z_tray = self._tray_base_z(p, fold_deg, ext_frac)
        leg_total_len = 178.0 + (p.deployed_leg_height_mm - 28.0 - 178.0) * ext_frac

        # Dedicated pad zone in front (-Y: y in [-155, +85], width 240), dedicated rear arm stow channel (y in [+98, +163])
        pad_cy = -34.0
        pad_w = W - 110.0  # 232 mm (y in [-150, +82], 100% clear of rear arm channel at y = +133!)
        pad_z = z_tray + h_low - 12.0
        wing_z_rel = (pad_z - 22.0) - (z_tray + h_low / 2.0)

        # --- 1. Hard-Shell Lower Suitcase Body with Slotted Wing Pass-Throughs ---
        lower_n = "suitcase_lower_shell"
        parts.append(
            PartNode(
                name=lower_n,
                shape=_m06_lower_shell_solid(L, W, h_low, wall, pad_cy, pad_w - 6.0, wing_z_rel),
                location=make_location((0.0, 0.0, z_tray + h_low / 2.0)),
                category="fabricated-study",
                material="petg",
                description=f"Carry-on hard-shell lower suitcase body ({L:.0f}x{W:.0f}x{h_low:.0f} mm)",
                moving=True,
                color=(0.90, 0.78, 0.62),
                subsystem="suitcase_shell",
            )
        )

        # Flush front carry handle & latches (total Y depth stays strictly <= 360 mm!)
        handle_n = "suitcase_front_carry_handle"
        parts.append(
            PartNode(
                name=handle_n,
                shape=rounded_plate(112.0, 8.0, 24.0, corner_r_mm=4.0),
                location=make_location((0.0, -(W / 2.0 + 4.2), z_tray + h_low * 0.52)),
                category="printable-study",
                material="pom_acetal",
                description="Low-profile flush luggage carry handle on front shell wall",
                moving=True,
                color=(0.36, 0.40, 0.46),
                subsystem="suitcase_shell",
                printable=True,
            )
        )
        contacts.append(ContactRule(handle_n, lower_n, "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            lat_n = f"suitcase_front_latch_{side}"
            parts.append(
                PartNode(
                    name=lat_n,
                    shape=box_solid(34.0, 7.0, 22.0),
                    location=make_location((sx * 145.0, -(W / 2.0 + 3.7), z_tray + h_low - 14.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Suitcase clamshell snap latch ({side})",
                    moving=True,
                    color=(0.56, 0.60, 0.66),
                    subsystem="suitcase_shell",
                    printable=True,
                )
            )
            contacts.append(ContactRule(lat_n, lower_n, "mating"))

        # Low-profile right-end telescoping luggage pull handle (below wing pass-through slot) & left-end carry-on roller wheels (within <=560x360x230 IATA!)
        for hside, hsy in (("front", -48.0), ("rear", 48.0)):
            hr_n = f"suitcase_pull_handle_rail_{hside}"
            parts.append(
                PartNode(
                    name=hr_n,
                    shape=box_solid(7.0, 12.0, 30.0),
                    location=make_location((L / 2.0 + 3.7, hsy, z_tray + 22.0)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Retractable carry-on luggage handle side rail ({hside})",
                    moving=True,
                    color=(0.48, 0.52, 0.58),
                    subsystem="suitcase_shell",
                )
            )
            contacts.append(ContactRule(hr_n, lower_n, "mating"))
        hgrip_n = "suitcase_pull_handle_grip"
        parts.append(
            PartNode(
                name=hgrip_n,
                shape=rounded_plate(7.0, 110.0, 12.0, corner_r_mm=3.0),
                location=make_location((L / 2.0 + 3.7, 0.0, z_tray + 43.2)),
                category="printable-study",
                material="pom_acetal",
                description="Flush retractable carry-on luggage pull-handle grip bar",
                moving=True,
                color=(0.30, 0.34, 0.40),
                subsystem="suitcase_shell",
                printable=True,
            )
        )
        contacts.append(ContactRule(hgrip_n, "suitcase_pull_handle_rail_front", "mating"))
        contacts.append(ContactRule(hgrip_n, "suitcase_pull_handle_rail_rear", "mating"))
        contacts.append(ContactRule(hgrip_n, lower_n, "mating"))

        for wside, wsy in (("front", -152.0), ("rear", 126.0)):
            whl_n = f"suitcase_luggage_wheel_{wside}"
            parts.append(
                PartNode(
                    name=whl_n,
                    shape=cylinder_along(10.0, 16.0, axis="x"),
                    location=make_location((-(L / 2.0 + 5.2), wsy, z_tray + 24.0)),
                    category="cots-hardware",
                    material="pom_acetal",
                    description=f"Flush carry-on luggage rolling caster wheel ({wside}, clear of wing slot)",
                    moving=True,
                    color=(0.24, 0.27, 0.30),
                    subsystem="suitcase_shell",
                )
            )
            contacts.append(ContactRule(whl_n, lower_n, "mating"))

        # --- 2. Four Splayed Two-Stage Folding + Telescoping Legs + Fold-Out Y-Stabilizer Outriggers ---
        leg_x = L / 2.0 - 44.0
        leg_y = W / 2.0 - 42.0
        piv_z = z_tray - 16.5
        out_piv_y = 27.0
        out_sleeve_len = 128.0
        out_rod_len = 120.0
        out_foot_r = 14.1
        out_slide_max = max(10.0, p.outrigger_reach_mm - out_piv_y - (5.9 + out_sleeve_len + 8.0))
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                pad_m_n = f"leg_pivot_pad_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=pad_m_n,
                        shape=box_solid(18.0, 24.0, 5.6),
                        location=make_location((sx * leg_x, sy * leg_y, z_tray - 3.0)),
                        category="fabricated-study",
                        material="aluminum_6061",
                        description=f"Under-chassis folding leg mounting boss ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.45, 0.50, 0.56),
                        subsystem="telescoping_legs",
                        dxf_profile_2d=_rect_2d(18.0, 24.0),
                        dxf_holes_2d=[(0.0, -7.0, 4.5), (0.0, 7.0, 4.5)],
                        dxf_name=f"m06_leg_pivot_pad_{sx_n}_{sy_n}",
                    )
                )
                contacts.append(ContactRule(pad_m_n, lower_n, "mating"))
                piv_n = f"leg_pivot_clevis_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=piv_n,
                        shape=cylinder_along(24.0, 10.5, axis="y"),
                        location=make_location((sx * leg_x, sy * leg_y, piv_z)),
                        category="fabricated-study",
                        material="aluminum_6061",
                        description=f"Folding leg cylindrical pivot trunnion ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.45, 0.50, 0.56),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(piv_n, pad_m_n, "mating"))
                contacts.append(ContactRule(piv_n, lower_n, "mating"))

                # Left legs fold inward (+X via -fold_deg around Y) and splay outward (-X via +splay); right legs mirror
                rot_y = sx * fold_deg
                leg_origin = make_location((sx * leg_x, sy * leg_y, piv_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=rot_y)

                # Upper outer telescoping tube starts cleanly 11.2 mm from cylindrical trunnion (constant 0.7 mm gap at ALL angles!)
                up_len = 148.0
                up_n = f"leg_upper_tube_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=up_n,
                        shape=hollow_cylinder_along(up_len, 10.5, 7.8, axis="z"),
                        location=compose_locations(leg_origin, make_location((0.0, 0.0, -(11.2 + up_len / 2.0)))),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Upper telescoping leg outer tube ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.64, 0.68, 0.74),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(up_n, piv_n, "mating"))

                lcol_n = f"leg_telescoping_lock_collar_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=lcol_n,
                        shape=hollow_cylinder_along(14.0, 12.4, 10.7, axis="z"),
                        location=compose_locations(leg_origin, make_location((0.0, 0.0, -(11.2 + up_len - 7.0)))),
                        category="cots-hardware",
                        material="pom_acetal",
                        description=f"Spring-detent telescoping leg twist-lock collar ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.24, 0.28, 0.34),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(lcol_n, up_n, "sliding", min_clearance_mm=0.15))

                # Inner sliding extension shaft cleanly concentric inside upper tube
                in_len = max(110.0, leg_total_len - 22.0)
                in_n = f"leg_inner_rod_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=in_n,
                        shape=cylinder_along(in_len, 7.2, axis="z"),
                        location=compose_locations(leg_origin, make_location((0.0, 0.0, -(leg_total_len - in_len / 2.0)))),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Telescoping inner leg extension shaft ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.74, 0.78, 0.82),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(in_n, up_n, "sliding", min_clearance_mm=0.3))
                contacts.append(ContactRule(in_n, piv_n, "mating"))

                foot_n = f"leg_rubber_foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=foot_n,
                        shape=cylinder_along(10.0, 12.0, axis="z"),
                        location=compose_locations(leg_origin, make_location((0.0, 0.0, -(leg_total_len + 5.2)))),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Non-slip telescoping leg foot pad ({sx_n}_{sy_n}, zero floor clipping)",
                        moving=True,
                        color=(0.24, 0.27, 0.30),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(foot_n, in_n, "mating"))

                # 2-Stage Fold-Out Telescoping Y-Stabilizer Outrigger (tucks 100% inside IATA carry-on shadow when stowed;
                # deploys horizontally along +-Y to +-384 mm coplanar with main foot when deployed!)
                out_z_local = -(leg_total_len - 1.5)
                oclev_n = f"leg_outrigger_clevis_{sx_n}_{sy_n}"
                oclev_shape = _m06_outrigger_clevis_solid(sy, out_piv_y)
                parts.append(
                    PartNode(
                        name=oclev_n,
                        shape=oclev_shape,
                        location=compose_locations(leg_origin, make_location((0.0, 0.0, out_z_local))),
                        category="fabricated-study",
                        material="aluminum_6061",
                        description=f"Lower leg fold-out stabilizer outrigger pivot clevis ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.45, 0.50, 0.56),
                        subsystem="telescoping_legs",
                        dxf_profile_2d=_rounded_rect_2d(out_piv_y - 2.0, 14.0, 3.0),
                        dxf_holes_2d=[(-6.5, 0.0, 4.5), (7.5, 0.0, 5.2)],
                        dxf_name=f"m06_leg_outrigger_clevis_{sx_n}_{sy_n}",
                    )
                )
                contacts.append(ContactRule(oclev_n, in_n, "mating"))
                contacts.append(ContactRule(oclev_n, foot_n, "mating"))

                out_rot_x = -sy * 90.0 * outrigger_frac
                out_origin = compose_locations(
                    leg_origin,
                    make_location((0.0, sy * out_piv_y, out_z_local), rot_axis=(1.0, 0.0, 0.0), rot_deg=out_rot_x),
                )
                osleeve_n = f"leg_outrigger_sleeve_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=osleeve_n,
                        shape=hollow_cylinder_along(out_sleeve_len, 6.2, 4.4, axis="z"),
                        location=compose_locations(out_origin, make_location((0.0, 0.0, 5.9 + out_sleeve_len / 2.0))),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Fold-out stabilizer outrigger outer telescoping sleeve ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.56, 0.62, 0.68),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(osleeve_n, oclev_n, "mating"))

                out_slide = out_slide_max * outrigger_frac
                orod_n = f"leg_outrigger_rod_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=orod_n,
                        shape=cylinder_along(out_rod_len, 4.0, axis="z"),
                        location=compose_locations(
                            out_origin,
                            make_location((0.0, 0.0, 5.9 + out_sleeve_len + out_slide - out_rod_len / 2.0)),
                        ),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Fold-out stabilizer outrigger inner telescoping rod ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.74, 0.78, 0.82),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(orod_n, osleeve_n, "sliding", min_clearance_mm=0.25))

                ofoot_n = f"leg_outrigger_foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=ofoot_n,
                        shape=cylinder_along(16.0, out_foot_r, axis="z"),
                        location=compose_locations(
                            out_origin,
                            make_location((0.0, 0.0, 5.9 + out_sleeve_len + out_slide + 8.2)),
                        ),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Wide-stance outrigger non-slip silicone floor foot ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.24, 0.27, 0.30),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(ofoot_n, orod_n, "mating"))
                contacts.append(ContactRule(ofoot_n, osleeve_n, "mating"))

                # Diagonal mechanical locking strut cleanly offset in Y (-18 mm inward) with exact analytic flush clearance!
                rad_f = math.radians(rot_y)
                strut_r = 3.2
                p2x = sx * leg_x - 140.0 * math.sin(rad_f)
                p2z = piv_z - 140.0 * math.cos(rad_f)
                p1x = sx * (leg_x - 126.0)
                dx_est, dz_est = p2x - p1x, p2z - (z_tray - 3.6)
                ang_est = math.atan2(dx_est, dz_est)
                # Highest point of tilted circular end face sits at z_top + strut_r * |sin(ang)| -> keep at exact z_tray - 0.5 mm!
                p1z = z_tray - 0.5 - strut_r * abs(math.sin(ang_est))
                dx_s, dz_s = p2x - p1x, p2z - p1z
                s_len = max(32.0, math.hypot(dx_s, dz_s) - 6.0)
                s_ang = math.degrees(math.atan2(dx_s, dz_s))
                u_x, u_z = dx_s / max(1e-6, math.hypot(dx_s, dz_s)), dz_s / max(1e-6, math.hypot(dx_s, dz_s))
                mid_x = p1x + (s_len / 2.0) * u_x
                mid_z = p1z + (s_len / 2.0) * u_z
                strut_n = f"leg_locking_strut_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=strut_n,
                        shape=cylinder_along(round(s_len * 2.0) / 2.0, strut_r, axis="z"),
                        location=make_location((mid_x, sy * (leg_y - 18.0), mid_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=s_ang),
                        category="stock",
                        material="steel",
                        description=f"Mechanical folding diagonal leg-locking strut ({sx_n}_{sy_n})",
                        moving=True,
                        color=(0.48, 0.54, 0.60),
                        subsystem="telescoping_legs",
                    )
                )
                contacts.append(ContactRule(strut_n, lower_n, "mating"))
                contacts.append(ContactRule(strut_n, up_n, "mating"))

        # --- 3. Center Changing Pad + Internal Central Riser + Dual Slotted Telescoping Bed Extension Wings ---
        center_pad_n = "suitcase_center_pad"
        parts.append(
            PartNode(
                name=center_pad_n,
                shape=rounded_plate(L - 54.0, pad_w, 22.0, corner_r_mm=10.0),
                location=make_location((0.0, pad_cy, pad_z)),
                category="elastomer-study",
                material="pu_foam",
                description="Washdown center closed-cell PU changing pad seated forward of rear arm bay",
                moving=True,
                color=(0.86, 0.92, 0.96),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(center_pad_n, lower_n, "mating"))

        # Hollow structural floor riser sitting cleanly in the 60 mm gap between the two retracted wings (x in [-30, +30])
        pad_riser_n = "suitcase_center_pad_riser"
        riser_h = (pad_z - 11.2) - (z_tray + wall + 0.2)
        riser_w_y = pad_w - 20.0
        parts.append(
            PartNode(
                name=pad_riser_n,
                shape=hollow_cabinet_box(52.0, riser_w_y, riser_h, wall_mm=3.0, corner_r_mm=4.0, open_face="bottom", flange_mm=10.0),
                location=make_location((0.0, pad_cy, z_tray + wall + 0.2 + riser_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow lightweight floor riser anchoring center changing pad cleanly between retracted wings",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="bed_and_bolsters",
                dxf_profile_2d=_rounded_rect_2d(52.0, riser_w_y, 4.0),
                dxf_cutouts_2d=[_rect_2d(32.0, riser_w_y - 20.0)],
                dxf_holes_2d=[
                    (sx * 21.0, sy * (riser_w_y / 2.0 - 5.0), 4.5) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)
                ],
                dxf_name="m06_center_pad_riser_blank",
            )
        )
        contacts.append(ContactRule(pad_riser_n, lower_n, "mating"))
        contacts.append(ContactRule(pad_riser_n, center_pad_n, "mating"))

        # Twin lightweight pocketed telescoping head/foot wings slide cleanly OUT through side slots in lower_shell!
        wing_w_y = pad_w - 14.0
        wing_pw = (210.0 - 40.0 - 10.0) / 2.0
        wing_ph = (wing_w_y - 40.0 - 10.0) / 2.0
        wing_cutouts = [
            _rect_at_2d(sx * (wing_pw / 2.0 + 5.0), sy * (wing_ph / 2.0 + 5.0), wing_pw, wing_ph)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ]
        wing_holes = [
            (sx * 82.0, sy * (wing_w_y / 2.0 - 10.0), 4.5) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)
        ]
        for side, sx in (("head", -1.0), ("foot", 1.0)):
            wn = f"telescoping_bed_wing_{side}"
            wing_len = 210.0
            wx = sx * (135.0 + wing_ext)
            parts.append(
                PartNode(
                    name=wn,
                    shape=pocketed_plate(wing_len, wing_w_y, 18.0, corner_r_mm=8.0, rim_mm=20.0, skin_t_mm=3.5, n_x=2, n_y=2, rib_mm=10.0),
                    location=make_location((wx, pad_cy, pad_z - 22.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Pocketed lightweight telescoping fold-out bed wing ({side}, ext={wing_ext:.0f} mm)",
                    moving=True,
                    color=(0.78, 0.86, 0.92),
                    subsystem="bed_and_bolsters",
                    dxf_profile_2d=_rounded_rect_2d(wing_len, wing_w_y, 8.0),
                    dxf_cutouts_2d=wing_cutouts,
                    dxf_holes_2d=wing_holes,
                    dxf_name=f"m06_bed_wing_{side}",
                )
            )
            contacts.append(ContactRule(wn, lower_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(wn, center_pad_n, "sliding", min_clearance_mm=0.2))

        # --- 4. Exterior Rear-Hinged Clamshell Lid + Side-Channel Mechanical Locking Lid Stays ---
        hinge_y = W / 2.0 + 4.8
        hinge_z = z_tray + h_low + 0.4
        hinge_origin = make_location((0.0, hinge_y, hinge_z))

        hpin_n = "clamshell_rear_hinge_pin"
        parts.append(
            PartNode(
                name=hpin_n,
                shape=cylinder_along(L - 50.0, 4.4, axis="x"),
                location=hinge_origin,
                category="stock",
                material="steel",
                description="Exterior rear full-width clamshell lid stainless hinge rod",
                moving=True,
                color=(0.72, 0.76, 0.80),
                subsystem="suitcase_lid",
            )
        )
        contacts.append(ContactRule(hpin_n, lower_n, "mating"))

        lid_frame = compose_locations(hinge_origin, make_location((0.0, 0.0, 0.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=-lid_deg))
        lid_n = "suitcase_clamshell_lid"
        parts.append(
            PartNode(
                name=lid_n,
                shape=_m06_lid_shell_solid(L, W, h_lid, wall),
                location=compose_locations(lid_frame, make_location((0.0, -hinge_y, h_lid / 2.0 + 0.4))),
                category="fabricated-study",
                material="petg",
                description=f"Hinged carry-on clamshell upper lid (open={lid_deg:.1f} deg)",
                moving=True,
                color=(0.92, 0.80, 0.64),
                subsystem="suitcase_lid",
            )
        )
        contacts.append(ContactRule(lid_n, lower_n, "mating"))
        contacts.append(ContactRule(lid_n, hpin_n, "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            lkp_n = f"suitcase_lid_latch_keeper_{side}"
            parts.append(
                PartNode(
                    name=lkp_n,
                    shape=box_solid(34.0, 7.0, 12.0),
                    location=compose_locations(lid_frame, make_location((sx * 145.0, -(hinge_y + W / 2.0 + 3.7), 10.0))),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Suitcase lid front latch catch keeper ({side})",
                    moving=True,
                    color=(0.44, 0.48, 0.54),
                    subsystem="suitcase_lid",
                    printable=True,
                )
            )
            contacts.append(ContactRule(lkp_n, lid_n, "mating"))

        org_n = "lid_organizer_panel"
        org_l = L - 56.0
        org_w = W - 70.0
        parts.append(
            PartNode(
                name=org_n,
                shape=rounded_plate(org_l, org_w, 8.0, corner_r_mm=8.0),
                location=compose_locations(lid_frame, make_location((0.0, -hinge_y, h_lid - wall - 4.2))),
                category="fabricated-study",
                material="petg",
                description=f"Inside-lid slim supply organizer backing ({p.diaper_mode})",
                moving=True,
                color=(0.94, 0.96, 0.98),
                subsystem="suitcase_lid",
                dxf_profile_2d=_rounded_rect_2d(org_l, org_w, 8.0),
                dxf_holes_2d=[
                    (sx * (org_l / 2.0 - 16.0), sy * (org_w / 2.0 - 16.0), 4.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m06_lid_organizer_panel",
            )
        )
        contacts.append(ContactRule(org_n, lid_n, "mating"))

        if p.diaper_mode == "indexed_cassette":
            rail_n = "lid_indexed_cassette_rail"
            parts.append(
                PartNode(
                    name=rail_n,
                    shape=box_solid(240.0, 14.0, 8.0),
                    location=compose_locations(lid_frame, make_location((-40.0, -hinge_y, h_lid - wall - 12.6))),
                    category="printable-study",
                    material="pom_acetal",
                    description="Lid-mounted indexed-cassette slim diaper cartridge guide rail",
                    moving=True,
                    color=(0.18, 0.56, 0.80),
                    subsystem="suitcase_lid",
                    printable=True,
                )
            )
            contacts.append(ContactRule(rail_n, org_n, "mating"))
        else:
            for idx, dx in enumerate((-100.0, 20.0)):
                pock_n = f"lid_std_diaper_pocket_{idx + 1}"
                parts.append(
                    PartNode(
                        name=pock_n,
                        shape=box_solid(78.0, 14.0, 8.0),
                        location=compose_locations(lid_frame, make_location((dx, -hinge_y, h_lid - wall - 12.6))),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Lid elastic retention pocket for standard tabbed diapers #{idx + 1}",
                        moving=True,
                        color=(0.82, 0.44, 0.52),
                        subsystem="suitcase_lid",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(pock_n, org_n, "mating"))

        # Twin mechanical locking lid stays mounted flush inside outer side walls (|x| = L/2 - wall - 3.6 -> 0.6 mm from wall!)
        rad_l = math.radians(-lid_deg)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            lx_s = sx * (L / 2.0 - wall - 3.6)
            a1y, a1z = hinge_y - 104.0, hinge_z - 14.0
            a2y = hinge_y + (-104.0 * math.cos(rad_l) - 18.0 * math.sin(rad_l))
            a2z = hinge_z + (-104.0 * math.sin(rad_l) + 18.0 * math.cos(rad_l))
            dy_st, dz_st = a2y - a1y, a2z - a1z
            st_len = max(14.0, math.hypot(dy_st, dz_st) - 6.0)
            st_ang = math.degrees(math.atan2(-dy_st, dz_st))
            stay_n = f"lid_locking_stay_{side}"
            parts.append(
                PartNode(
                    name=stay_n,
                    shape=cylinder_along(round(st_len * 2.0) / 2.0, 3.0, axis="z"),
                    location=make_location((lx_s, 0.5 * (a1y + a2y), 0.5 * (a1z + a2z)), rot_axis=(1.0, 0.0, 0.0), rot_deg=st_ang),
                    category="stock",
                    material="steel",
                    description=f"Mechanical locking clamshell lid stay ({side})",
                    moving=True,
                    color=(0.50, 0.56, 0.62),
                    subsystem="suitcase_lid",
                    dxf_profile_2d=_rounded_rect_2d(148.0, 12.0, 4.0),
                    dxf_holes_2d=[(-66.0, 0.0, 5.2), (66.0, 0.0, 5.2)],
                    dxf_name=f"m06_lid_locking_stay_{side}",
                )
            )
            contacts.append(ContactRule(stay_n, lower_n, "mating"))
            contacts.append(ContactRule(stay_n, lid_n, "mating"))

        # --- 5. Fold-Out Corner 2-Link Wipe-Web Assist Arm (Nests 100% Inside Dedicated Rear Stow Channel!) ---
        turret_x = L / 2.0 - 44.0
        turret_y = W / 2.0 - 38.0  # +133 mm (51 mm clear behind pad edge at +82 mm!)
        post_base_z = z_tray + wall + 0.4
        post_h = 80.0
        turret_n = "assist_arm_corner_turret"
        parts.append(
            PartNode(
                name=turret_n,
                shape=hollow_cylinder_along(post_h, 15.0, 8.8, axis="z"),
                location=make_location((turret_x, turret_y, post_base_z + post_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Corner telescoping wipe-arm turret housing in rear suitcase bay",
                moving=True,
                color=(0.38, 0.44, 0.50),
                subsystem="assist_arm",
            )
        )
        contacts.append(ContactRule(turret_n, lower_n, "mating"))

        mast_z_top = post_base_z + post_h + 12.0 + arm_rise
        mast_len = 80.0 + arm_rise
        mast_n = "assist_arm_telescoping_mast"
        parts.append(
            PartNode(
                name=mast_n,
                shape=cylinder_along(mast_len, 8.2, axis="z"),
                location=make_location((turret_x, turret_y, mast_z_top - mast_len / 2.0)),
                category="stock",
                material="steel",
                description="Telescoping corner assist-arm elevation mast",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="assist_arm",
            )
        )
        contacts.append(ContactRule(mast_n, turret_n, "sliding", min_clearance_mm=0.3))

        th1_deg = 180.0 + arm_yaw
        th1_rad = math.radians(th1_deg)
        el_x = turret_x + p.arm_link1_mm * math.cos(th1_rad)
        el_y = turret_y + p.arm_link1_mm * math.sin(th1_rad)

        l1_poly = dogbone_link_profile(p.arm_link1_mm, 12.0, 7.5)
        l1_holes = [(0.0, 0.0, 16.8), (p.arm_link1_mm, 0.0, 8.5)]
        l1_z = mast_z_top + 6.0
        l1_n = "assist_arm_link1"
        parts.append(
            PartNode(
                name=l1_n,
                shape=extruded_polygon(l1_poly, 9.0, plane="XY", centered=True, holes_2d=l1_holes),
                location=make_location((turret_x, turret_y, l1_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th1_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Fold-out travel assist arm Link 1 (L={p.arm_link1_mm:.0f} mm)",
                moving=True,
                color=(0.92, 0.94, 0.96),
                subsystem="assist_arm",
                dxf_profile_2d=l1_poly,
                dxf_holes_2d=l1_holes,
                dxf_name="m06_assist_arm_link1",
            )
        )
        contacts.append(ContactRule(l1_n, mast_n, "mating"))

        th2_deg = th1_deg + arm_elbow
        th2_rad = math.radians(th2_deg)
        ee_x = el_x + p.arm_link2_mm * math.cos(th2_rad)
        ee_y = el_y + p.arm_link2_mm * math.sin(th2_rad)

        l2_poly = dogbone_link_profile(p.arm_link2_mm, 11.0, 6.8)
        l2_holes = [(0.0, 0.0, 8.5), (p.arm_link2_mm, 0.0, 6.5)]
        l2_z = l1_z + 12.5
        l2_n = "assist_arm_link2"
        parts.append(
            PartNode(
                name=l2_n,
                shape=extruded_polygon(l2_poly, 8.0, plane="XY", centered=True, holes_2d=l2_holes),
                location=make_location((el_x, el_y, l2_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th2_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Fold-out travel assist arm Link 2 (L={p.arm_link2_mm:.0f} mm)",
                moving=True,
                color=(0.90, 0.92, 0.95),
                subsystem="assist_arm",
                dxf_profile_2d=l2_poly,
                dxf_holes_2d=l2_holes,
                dxf_name="m06_assist_arm_link2",
            )
        )
        epin_n = "assist_arm_elbow_pin"
        parts.append(
            PartNode(
                name=epin_n,
                shape=cylinder_along(25.0, 4.0, axis="z"),
                location=make_location((el_x, el_y, l1_z + 6.2)),
                category="stock",
                material="steel",
                description="8 mm fold-out assist arm elbow hinge pin",
                moving=True,
                color=(0.90, 0.72, 0.46),
                subsystem="assist_arm",
            )
        )
        contacts.append(ContactRule(epin_n, l1_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(epin_n, l2_n, "sliding", min_clearance_mm=0.2))

        # Compact downward-facing micro wipe-web pod seated FLUSH beneath Link 2 wrist with roller facing changing pad!
        head_n = "assist_arm_compact_wipe_head"
        parts.append(
            PartNode(
                name=head_n,
                shape=rounded_plate(64.0, 40.0, 20.0, corner_r_mm=8.0),
                location=make_location((ee_x, ee_y, l2_z - 14.4)),
                category="printable-study",
                material="petg",
                description=f"Compact downward-facing travel wipe-web & tab-assist wrist head ({p.diaper_mode})",
                moving=True,
                color=(0.24, 0.72, 0.72),
                subsystem="assist_arm",
                printable=True,
            )
        )
        contacts.append(ContactRule(head_n, l2_n, "mating"))

        roller_n = "assist_arm_wipe_roller"
        parts.append(
            PartNode(
                name=roller_n,
                shape=cylinder_along(46.0, 6.5, axis="x"),
                location=make_location((ee_x, ee_y, l2_z - 24.4 - 6.7)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Downward-facing compact compliant silicone wiping roller on travel arm head",
                moving=True,
                color=(0.36, 0.80, 0.86),
                subsystem="assist_arm",
            )
        )
        contacts.append(ContactRule(roller_n, head_n, "mating"))

        for sp_name, sy_sp in (("supply", -14.2), ("takeup", 14.2)):
            sp_n = f"assist_arm_wipe_spool_{sp_name}"
            parts.append(
                PartNode(
                    name=sp_n,
                    shape=cylinder_along(42.0, 4.8, axis="x"),
                    location=make_location((ee_x, ee_y + sy_sp, l2_z - 24.4 - 5.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Compact travel wipe-web cartridge {sp_name} spool",
                    moving=True,
                    color=(0.88, 0.90, 0.92),
                    subsystem="assist_arm",
                    printable=True,
                )
            )
            contacts.append(ContactRule(sp_n, head_n, "mating"))

        is_deployed = (fold_deg <= -p.leg_splay_x_deg + 1.0) and (ext_frac >= 0.99) and (lid_deg >= 85.0) and (wing_ext >= p.bed_wing_extension_mm - 5.0)
        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p, deployed=is_deployed),
            pose=pose,
            metadata={"leg_fold_deg": fold_deg, "leg_ext_frac": ext_frac, "lid_deg": lid_deg, "deployed": is_deployed},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M06Params)
        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        # Exact B-Rep volumetric overhead moving mass = active fold-out assist arm assembly (matches M05 convention)
        hw = load_hardware_reference()
        arm_mass_kg = sum(
            (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            for pt in nom_graph.parts
            if pt.moving and pt.subsystem == "assist_arm"
        )
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=3,
            joints=[
                {"name": "telescoping_legs_fold", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, 90.0]},
                {"name": "clamshell_lid_hinge", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.lid_open_angle_deg]},
                {"name": "arm_mast_z", "type": "slide", "axis": [0, 0, 1], "range_mm": [0.0, params.arm_deploy_rise_mm]},
                {"name": "arm_yaw", "type": "hinge", "axis": [0, 0, 1], "range_deg": [0.0, 70.0]},
            ],
            actuators=[
                {"name": "arm_mast_drive", "joint": "arm_mast_z"},
                {"name": "arm_yaw_drive", "joint": "arm_yaw"},
            ],
            passive_safety_features=[
                "iata_carryon_stowed_envelope_le_560x360x230mm",
                "splayed_telescoping_legs_with_foldout_y_stabilizer_outriggers",
                "twin_mechanical_clamshell_lid_stays",
                "compact_low_mass_foldout_wipe_arm",
            ],
            overhead_moving_mass_kg=round(arm_mass_kg, 3),
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
