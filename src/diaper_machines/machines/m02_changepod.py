"""Wave 2 — M02: Portable Clamshell ChangePod with 3-Link Telescoping Track Wipe-Web Arm.

Key engineering upgrades fixing M02_changepod.blend's under-reaching arm defect:
- Realistic portable tabletop clamshell pod (stowed B-Rep outer envelope <= 720 x 490 x 250 mm,
  resting on 4 rubber tabletop feet at z = 0 with zero floor clipping)
- Replaces the under-reaching corner arm with a 3-link telescoping + rear traverse-track
  wipe-web arm (track carriage + Link 1 + Link 2 barrel + telescoping Link 3 wrist slide)
  verified analytically and via 3D B-Rep poses to reach cleanly across the full perineal width
- Dual-state verification: stowed closed clamshell packing (zero interference, compact carry
  envelope) vs. deployed 95 deg lid on exterior barrel hinge with twin mechanical locking lid
  stays, slotted telescoping head bed extension leaf (clearing newborn_p05..toddler_p95),
  and sequential rise-then-sweep arm trajectory strictly clear of occupant keep-out.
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
    bored_block,
    box_solid,
    cylinder_along,
    dogbone_link_profile,
    extruded_polygon,
    flanged_motor_mount,
    hollow_cabinet_box,
    hollow_cylinder_along,
    pocketed_plate,
    rounded_plate,
    timing_pulley,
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
def _m02_lower_base_solid(L: float, W: float, h_low: float, wall: float, slot_y: float, slot_w: float, slot_z: float) -> cq.Shape:
    """Cached lower ChangePod clamshell with clean left-end pass-through slot for telescoping head leaf."""
    outer = rounded_plate(L, W, h_low, corner_r_mm=22.0)
    inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, wall)).box(L - 2.0 * wall, W - 2.0 * wall, h_low)
    slot = cq.Workplane("XY").transformed(offset=(-L / 2.0, slot_y, slot_z)).box(40.0, slot_w, 24.0)
    return cq.Workplane("XY").add(outer).cut(inner).cut(slot).val()


@lru_cache(maxsize=32)
def _m02_lid_solid(L: float, W: float, h_lid: float, wall: float) -> cq.Shape:
    outer = rounded_plate(L, W, h_lid, corner_r_mm=22.0)
    inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -wall)).box(L - 2.0 * wall, W - 2.0 * wall, h_lid)
    return cq.Workplane("XY").add(outer).cut(inner).val()


class M02Params(BaseMachineParams):
    pod_length_mm: float = Field(default=680.0, ge=580.0, le=960.0)
    pod_width_mm: float = Field(default=440.0, ge=380.0, le=580.0)
    lower_height_mm: float = Field(default=124.0, ge=96.0, le=170.0)
    lid_height_mm: float = Field(default=88.0, ge=64.0, le=130.0)
    max_stowed_length_mm: float = Field(default=720.0, ge=620.0, le=980.0)
    max_stowed_width_mm: float = Field(default=490.0, ge=420.0, le=620.0)
    max_stowed_height_mm: float = Field(default=250.0, ge=200.0, le=320.0)
    lid_open_angle_deg: float = Field(default=95.0, ge=85.0, le=110.0)
    head_leaf_ext_mm: float = Field(default=165.0, ge=110.0, le=220.0)
    # 3-link telescoping + rear traverse track arm
    track_x_min_mm: float = Field(default=125.0, ge=-80.0, le=200.0)
    track_x_max_mm: float = Field(default=245.0, ge=140.0, le=310.0)
    arm_link1_mm: float = Field(default=155.0, ge=60.0, le=220.0)
    arm_link2_mm: float = Field(default=145.0, ge=60.0, le=210.0)
    arm_telescope_ext_mm: float = Field(default=95.0, ge=0.0, le=140.0)
    arm_deploy_rise_mm: float = Field(default=260.0, ge=210.0, le=320.0)

    @model_validator(mode="after")
    def check_m02_params(self) -> "M02Params":
        if self.track_x_max_mm < self.track_x_min_mm:
            raise ValueError("track_x_max_mm must be >= track_x_min_mm")
        max_single_stage_ext = max(0.0, self.arm_link2_mm - 45.0)
        if self.arm_telescope_ext_mm > max_single_stage_ext + 1e-6:
            raise ValueError(
                f"arm_telescope_ext_mm ({self.arm_telescope_ext_mm:.1f}) exceeds single-stage barrel stroke "
                f"limit ({max_single_stage_ext:.1f} mm = arm_link2_mm - 45 mm for >= 16 mm engagement overlap)"
            )
        return self


class M02ChangePodBuilder:
    machine_id = "m02"
    display_name = "M02 Portable Clamshell ChangePod (3-Link Telescoping Track Arm)"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M02Params:
        return M02Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M02Params:
        cfg_path = root / "configs" / "m02.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M02Params.model_validate(data)

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M02Params)
        lid = params.lid_open_angle_deg
        hext = params.head_leaf_ext_mm
        rise = params.arm_deploy_rise_mm
        tele = params.arm_telescope_ext_mm
        tx_park = params.track_x_max_mm
        tx_work = params.track_x_min_mm + 45.0
        return [
            MotionPhase(
                name="open_pod",
                start_pose={"lid_deg": 0.0, "head_ext_mm": 0.0, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                end_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                description="Unlatch clamshell pod, open mint canopy lid to 95 deg stays, and extend head leaf",
            ),
            MotionPhase(
                name="rise_track_arm",
                start_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                end_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_work, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                description="Elevate telescoping arm mast cleanly above occupant keep-out ceiling before swinging",
            ),
            MotionPhase(
                name="clean_across_pad",
                start_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_work, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                end_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_work + 50.0, "arm_rise_mm": rise, "arm_yaw_deg": 74.0, "arm_elbow_deg": 16.0, "tele_ext_mm": tele},
                description="Swing 3-link arm and extend telescoping wrist link across full perineal pad width",
            ),
            MotionPhase(
                name="fold_arm_back",
                start_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_work + 50.0, "arm_rise_mm": rise, "arm_yaw_deg": 74.0, "arm_elbow_deg": 16.0, "tele_ext_mm": tele},
                end_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_park, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                description="Collapse telescoping wrist link and fold 3-link arm back over rear track channel",
            ),
            MotionPhase(
                name="lower_arm_retract_leaf",
                start_pose={"lid_deg": lid, "head_ext_mm": hext, "track_x_mm": tx_park, "arm_rise_mm": rise, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                end_pose={"lid_deg": lid, "head_ext_mm": 0.0, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                description="Lower arm cleanly into rear stow channel and retract head leaf before closing canopy lid",
            ),
            MotionPhase(
                name="close_pod_lid",
                start_pose={"lid_deg": lid, "head_ext_mm": 0.0, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                end_pose={"lid_deg": 0.0, "head_ext_mm": 0.0, "track_x_mm": tx_park, "arm_rise_mm": 0.0, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
                description="Close mint-teal clamshell canopy lid over stowed arm and latch shut",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams, *, deployed: bool = True) -> list[KeepOutZone]:
        assert isinstance(params, M02Params)
        if not deployed:
            return []
        pad_top_z = 20.0 + params.lower_height_mm - 12.0 + 11.0
        bed_origin = make_location((0.0, -36.0, pad_top_z - 40.0))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=155.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M02Params)
        failures: list[dict[str, Any]] = []

        ph0 = self.motion_cycle(params)[0]
        g_stow = self.build_assembly(params, MachinePose(phase="stowed_check", t=0.0, dof_values=dict(ph0.start_pose)))
        bb = aabb_of_shape(g_stow.to_compound())
        stowed_dims = [round(bb[3] - bb[0], 2), round(bb[4] - bb[1], 2), round(bb[5] - bb[2], 2)]
        limits = [params.max_stowed_length_mm, params.max_stowed_width_mm, params.max_stowed_height_mm]
        if any(s > lim + 1e-3 for s, lim in zip(stowed_dims, limits)):
            failures.append(
                {
                    "check": "m02_stowed_pod_envelope",
                    "stowed_size_mm": stowed_dims,
                    "limit_mm": limits,
                }
            )

        y_track = params.pod_width_mm / 2.0 - 48.0
        max_reach_y = params.arm_link1_mm + params.arm_link2_mm + params.arm_telescope_ext_mm
        required_reach_y = y_track + 150.0
        reach_margin_mm = max_reach_y - required_reach_y
        if reach_margin_mm < 20.0:
            failures.append(
                {
                    "check": "m02_arm_reach_coverage",
                    "max_telescoping_reach_mm": round(max_reach_y, 2),
                    "required_reach_mm": round(required_reach_y, 2),
                    "reach_margin_mm": round(reach_margin_mm, 2),
                    "message": "3-link telescoping arm cannot reach across full perineal pad width.",
                }
            )

        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "manual_dof": 2,
            "stowed_size_mm": stowed_dims,
            "stowed_limit_mm": limits,
            "max_telescoping_arm_reach_mm": round(max_reach_y, 2),
            "required_pad_reach_mm": round(required_reach_y, 2),
            "reach_margin_mm": round(reach_margin_mm, 2),
            "power_loss_retraction_direction": "mechanical_lid_stay_locks_and_arm_brake",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M02Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        L, W = p.pod_length_mm, p.pod_width_mm
        h_low = p.lower_height_mm
        h_lid = p.lid_height_mm
        foot_h = 20.0
        wall = 10.0

        lid_deg = pose.get("lid_deg", 0.0)
        head_ext = pose.get("head_ext_mm", 0.0)
        track_x = pose.get("track_x_mm", p.track_x_max_mm)
        arm_rise = pose.get("arm_rise_mm", 0.0)
        arm_yaw = pose.get("arm_yaw_deg", 0.0)
        arm_elbow = pose.get("arm_elbow_deg", 0.0)
        tele_ext = pose.get("tele_ext_mm", 0.0)

        pad_cy = -36.0
        pad_w = W - 124.0
        pad_z = foot_h + h_low - 12.0
        leaf_z_rel = (pad_z - 22.0) - (foot_h + h_low / 2.0)

        # --- 1. Four Rubber Tabletop Feet + White Lower Clamshell Pod Base (Slotted Head End) ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"pod_rubber_foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 22.0, axis="z"),
                        location=make_location((sx * (L / 2.0 - 68.0), sy * (W / 2.0 - 54.0), foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Non-slip tabletop pod foot ({sx_n}_{sy_n})",
                        color=(0.30, 0.34, 0.38),
                        subsystem="pod_shell",
                    )
                )

        lower_n = "changepod_lower_base"
        parts.append(
            PartNode(
                name=lower_n,
                shape=_m02_lower_base_solid(L, W, h_low, wall, pad_cy, pad_w - 6.0, leaf_z_rel),
                location=make_location((0.0, 0.0, foot_h + h_low / 2.0)),
                category="fabricated-study",
                material="petg",
                description=f"Portable clamshell ChangePod white lower shell ({L:.0f}x{W:.0f} mm)",
                color=(0.94, 0.95, 0.96),
                subsystem="pod_shell",
            )
        )
        for sx_n in ("left", "right"):
            for sy_n in ("front", "rear"):
                contacts.append(ContactRule(lower_n, f"pod_rubber_foot_{sx_n}_{sy_n}", "mating"))

        ring_n = "pod_front_carry_ring"
        parts.append(
            PartNode(
                name=ring_n,
                shape=hollow_cylinder_along(12.0, 40.0, 28.0, axis="y"),
                location=make_location((0.0, -(W / 2.0 + 6.2), foot_h + h_low * 0.44)),
                category="printable-study",
                material="pom_acetal",
                description="Front circular ergonomic carry ring handle",
                color=(0.34, 0.38, 0.42),
                subsystem="pod_shell",
                printable=True,
            )
        )
        contacts.append(ContactRule(ring_n, lower_n, "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            lat_n = f"pod_front_latch_{side}"
            parts.append(
                PartNode(
                    name=lat_n,
                    shape=box_solid(36.0, 9.0, 24.0),
                    location=make_location((sx * 195.0, -(W / 2.0 + 4.7), foot_h + h_low - 14.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Clamshell front locking latch ({side})",
                    color=(0.66, 0.70, 0.74),
                    subsystem="pod_shell",
                    printable=True,
                )
            )
            contacts.append(ContactRule(lat_n, lower_n, "mating"))

        # --- 2. Contoured Changing Pad (Seated on Side Support Rails) + Slotted Telescoping Head Leaf ---
        pad_n = "pod_changing_pad"
        parts.append(
            PartNode(
                name=pad_n,
                shape=rounded_plate(L - 62.0, pad_w, 22.0, corner_r_mm=12.0),
                location=make_location((0.0, pad_cy, pad_z)),
                category="elastomer-study",
                material="pu_foam",
                description="Washdown contoured ChangePod changing pad",
                color=(0.94, 0.90, 0.91),
                subsystem="bed_and_bolsters",
            )
        )
        # Hollow flanged support cradle riser tying changing pad solidly down to lower pod base floor
        pad_sup_n = "pod_pad_support_pedestal"
        sup_h = (pad_z - 11.2) - (foot_h + wall + 0.2)
        sup_w_y = pad_w - 20.0
        parts.append(
            PartNode(
                name=pad_sup_n,
                shape=hollow_cabinet_box(180.0, sup_w_y, sup_h, wall_mm=3.5, corner_r_mm=6.0, open_face="bottom", flange_mm=18.0),
                location=make_location((180.0, pad_cy, foot_h + wall + 0.2 + sup_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow flanged pod structural floor riser supporting changing pad",
                color=(0.76, 0.80, 0.84),
                subsystem="bed_and_bolsters",
                dxf_profile_2d=_rounded_rect_2d(180.0, sup_w_y, 6.0),
                dxf_cutouts_2d=[_rect_2d(180.0 - 36.0, sup_w_y - 36.0)],
                dxf_holes_2d=[
                    (sx * 81.0, sy * (sup_w_y / 2.0 - 9.0), 4.5) for sx in (-1.0, 1.0) for sy in (-1.0, 0.0, 1.0)
                ],
                dxf_name="m02_pad_support_pedestal_blank",
            )
        )
        contacts.append(ContactRule(pad_sup_n, lower_n, "mating"))
        contacts.append(ContactRule(pad_sup_n, pad_n, "mating"))

        leaf_n = "pod_head_extension_leaf"
        leaf_w_y = pad_w - 14.0
        leaf_pw = (260.0 - 48.0 - 12.0) / 2.0
        leaf_ph = (leaf_w_y - 48.0 - 12.0) / 2.0
        leaf_cutouts = [
            _rect_at_2d(sx * (leaf_pw / 2.0 + 6.0), sy * (leaf_ph / 2.0 + 6.0), leaf_pw, leaf_ph)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ]
        parts.append(
            PartNode(
                name=leaf_n,
                shape=pocketed_plate(260.0, leaf_w_y, 18.0, corner_r_mm=10.0, rim_mm=24.0, skin_t_mm=4.0, n_x=2, n_y=2, rib_mm=12.0),
                location=make_location((-180.0 - head_ext, pad_cy, pad_z - 22.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Slide-out telescoping head extension leaf (ext={head_ext:.0f} mm)",
                moving=True,
                color=(0.86, 0.92, 0.95),
                subsystem="bed_and_bolsters",
                dxf_profile_2d=_rounded_rect_2d(260.0, leaf_w_y, 10.0),
                dxf_cutouts_2d=leaf_cutouts,
                dxf_holes_2d=[
                    (sx * 95.0, sy * (leaf_w_y / 2.0 - 12.0), 4.5) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)
                ],
                dxf_name="m02_head_extension_leaf",
            )
        )
        contacts.append(ContactRule(leaf_n, lower_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(leaf_n, pad_n, "sliding", min_clearance_mm=0.2))

        # Twin internal aluminum drawer slide rails & floor risers guiding the telescoping head extension leaf
        slide_riser_h = (pad_z - 29.2) - (foot_h + wall + 0.2)
        slide_y_half = leaf_w_y / 2.0 + 6.0
        for s_side, s_y in (("front", pad_cy - slide_y_half), ("rear", pad_cy + slide_y_half)):
            sl_n = f"pod_head_leaf_slide_{s_side}"
            parts.append(
                PartNode(
                    name=sl_n,
                    shape=box_solid(240.0, 8.0, 14.0),
                    location=make_location((-180.0, s_y, pad_z - 22.0)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Telescoping head extension leaf linear slide guide rail ({s_side})",
                    color=(0.64, 0.68, 0.74),
                    subsystem="bed_and_bolsters",
                )
            )
            sr_n = f"pod_head_leaf_slide_riser_{s_side}"
            parts.append(
                PartNode(
                    name=sr_n,
                    shape=box_solid(240.0, 8.0, slide_riser_h),
                    location=make_location((-180.0, s_y, foot_h + wall + 0.2 + slide_riser_h / 2.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Lower shell slide-rail support web ({s_side})",
                    color=(0.72, 0.76, 0.80),
                    subsystem="pod_shell",
                    dxf_profile_2d=_rect_2d(240.0, slide_riser_h),
                    dxf_holes_2d=[(-96.0, 0.0, 4.5), (0.0, 0.0, 4.5), (96.0, 0.0, 4.5)],
                    dxf_name=f"m02_head_leaf_slide_riser_{s_side}",
                )
            )
            contacts.append(ContactRule(sl_n, sr_n, "mating"))
            contacts.append(ContactRule(sr_n, lower_n, "mating"))
            contacts.append(ContactRule(sl_n, leaf_n, "sliding", min_clearance_mm=1.0))

        # --- 3. Exterior Rear-Hinged Mint-Teal Clamshell Lid + Side-Channel Locking Lid Stays ---
        hinge_y = W / 2.0 + 5.2
        hinge_z = foot_h + h_low + 0.4
        hinge_origin = make_location((0.0, hinge_y, hinge_z))

        hpin_n = "pod_lid_hinge_shaft"
        parts.append(
            PartNode(
                name=hpin_n,
                shape=cylinder_along(L - 60.0, 4.8, axis="x"),
                location=hinge_origin,
                category="stock",
                material="steel",
                description="Exterior rear clamshell pod full-width stainless hinge rod",
                color=(0.72, 0.76, 0.80),
                subsystem="pod_lid",
            )
        )
        contacts.append(ContactRule(hpin_n, lower_n, "mating"))

        for kn_name, kx in (("left", -230.0), ("center", 0.0), ("right", 230.0)):
            kn_n = f"pod_hinge_knuckle_{kn_name}"
            parts.append(
                PartNode(
                    name=kn_n,
                    shape=box_solid(28.0, 9.6, 15.0),
                    location=make_location((kx, W / 2.0 + 5.0, hinge_z - 12.5)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Rear clamshell barrel hinge strap knuckle ({kn_name})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="pod_shell",
                    dxf_profile_2d=_rect_2d(28.0, 15.0),
                    dxf_holes_2d=[(-8.0, 0.0, 4.5), (8.0, 0.0, 4.5)],
                    dxf_name=f"m02_hinge_knuckle_{kn_name}",
                )
            )
            contacts.append(ContactRule(kn_n, hpin_n, "mating"))
            contacts.append(ContactRule(kn_n, lower_n, "mating"))

        lid_frame = compose_locations(hinge_origin, make_location((0.0, 0.0, 0.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=-lid_deg))
        lid_n = "changepod_clamshell_lid"
        parts.append(
            PartNode(
                name=lid_n,
                shape=_m02_lid_solid(L, W, h_lid, wall),
                location=compose_locations(lid_frame, make_location((0.0, -hinge_y, h_lid / 2.0 + 0.4))),
                category="fabricated-study",
                material="petg",
                description=f"Mint-teal hinged clamshell canopy lid (open={lid_deg:.1f} deg)",
                moving=True,
                color=(0.54, 0.84, 0.80),
                subsystem="pod_lid",
            )
        )
        contacts.append(ContactRule(lid_n, lower_n, "mating"))
        contacts.append(ContactRule(lid_n, hpin_n, "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            kp_n = f"pod_front_latch_keeper_{side}"
            parts.append(
                PartNode(
                    name=kp_n,
                    shape=box_solid(36.0, 9.0, 14.0),
                    location=compose_locations(lid_frame, make_location((sx * 195.0, -(hinge_y + W / 2.0 + 4.7), 12.0))),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Clamshell lid front toggle-latch keeper hook ({side})",
                    moving=True,
                    color=(0.48, 0.54, 0.60),
                    subsystem="pod_lid",
                    printable=True,
                )
            )
            contacts.append(ContactRule(kp_n, lid_n, "mating"))

        tray_n = "pod_lid_supply_liner"
        liner_l, liner_w = L - 76.0, W - 92.0
        parts.append(
            PartNode(
                name=tray_n,
                shape=rounded_plate(liner_l, liner_w, 8.0, corner_r_mm=10.0),
                location=compose_locations(lid_frame, make_location((0.0, -hinge_y, h_lid - wall - 4.2))),
                category="fabricated-study",
                material="petg",
                description=f"Clamshell lid interior supply holder ({p.diaper_mode})",
                moving=True,
                color=(0.90, 0.92, 0.94),
                subsystem="pod_lid",
                dxf_profile_2d=_rounded_rect_2d(liner_l, liner_w, 10.0),
                dxf_holes_2d=[
                    (sx * (liner_l / 2.0 - 22.0), sy * (liner_w / 2.0 - 20.0), 4.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m02_lid_supply_liner",
            )
        )
        contacts.append(ContactRule(tray_n, lid_n, "mating"))

        if p.diaper_mode == "indexed_cassette":
            g_n = "pod_lid_indexed_cassette_track"
            parts.append(
                PartNode(
                    name=g_n,
                    shape=box_solid(240.0, 16.0, 10.0),
                    location=compose_locations(lid_frame, make_location((-40.0, -hinge_y, h_lid - wall - 13.6))),
                    category="printable-study",
                    material="pom_acetal",
                    description="Lid-mounted indexed-cassette diaper alignment channel",
                    moving=True,
                    color=(0.18, 0.56, 0.80),
                    subsystem="pod_lid",
                    printable=True,
                )
            )
            contacts.append(ContactRule(g_n, tray_n, "mating"))
        else:
            for idx, dx in enumerate((-120.0, 10.0)):
                p_n = f"pod_lid_standard_tab_clip_{idx + 1}"
                parts.append(
                    PartNode(
                        name=p_n,
                        shape=box_solid(88.0, 16.0, 10.0),
                        location=compose_locations(lid_frame, make_location((dx, -hinge_y, h_lid - wall - 13.6))),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Lid-mounted compliant standard diaper retention clip #{idx + 1}",
                        moving=True,
                        color=(0.86, 0.44, 0.52),
                        subsystem="pod_lid",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(p_n, tray_n, "mating"))

        # Twin mechanical locking lid stays mounted flush inside outer side walls (|x| = L/2 - wall - 3.8 -> 0.6 mm from wall!)
        rad_l = math.radians(-lid_deg)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            lx_s = sx * (L / 2.0 - wall - 3.8)
            a1y, a1z = hinge_y - 115.0, hinge_z - 16.0
            a2y = hinge_y + (-115.0 * math.cos(rad_l) - 18.0 * math.sin(rad_l))
            a2z = hinge_z + (-115.0 * math.sin(rad_l) + 18.0 * math.cos(rad_l))
            dy_st, dz_st = a2y - a1y, a2z - a1z
            st_len = max(16.0, math.hypot(dy_st, dz_st) - 6.0)
            st_ang = math.degrees(math.atan2(-dy_st, dz_st))
            stay_n = f"pod_lid_locking_stay_{side}"
            stay_nom_l = 165.0
            parts.append(
                PartNode(
                    name=stay_n,
                    shape=cylinder_along(round(st_len * 2.0) / 2.0, 3.2, axis="z"),
                    location=make_location((lx_s, 0.5 * (a1y + a2y), 0.5 * (a1z + a2z)), rot_axis=(1.0, 0.0, 0.0), rot_deg=st_ang),
                    category="stock",
                    material="steel",
                    description=f"Mechanical locking clamshell lid stay ({side})",
                    moving=True,
                    color=(0.48, 0.54, 0.60),
                    subsystem="pod_lid",
                    dxf_profile_2d=_rounded_rect_2d(stay_nom_l, 12.0, 5.0),
                    dxf_holes_2d=[(-(stay_nom_l / 2.0 - 8.0), 0.0, 5.2), (stay_nom_l / 2.0 - 8.0, 0.0, 5.2)],
                    dxf_name=f"m02_lid_locking_stay_{side}",
                )
            )
            contacts.append(ContactRule(stay_n, lower_n, "mating"))
            contacts.append(ContactRule(stay_n, lid_n, "mating"))

        # --- 4. Rear Traverse Rail + 3-Link Telescoping Wipe-Web Arm (Dedicated Rear Bay y = +172 mm!) ---
        y_track = W / 2.0 - 48.0  # +172 mm (50 mm behind pad rear edge +122 mm!)
        track_z = foot_h + wall + 32.0
        track_len = (p.track_x_max_mm - p.track_x_min_mm) + 120.0
        track_cx = 0.5 * (p.track_x_min_mm + p.track_x_max_mm)

        rail_n = "pod_rear_traverse_rail"
        parts.append(
            PartNode(
                name=rail_n,
                shape=cylinder_along(track_len, 7.0, axis="x"),
                location=make_location((track_cx, y_track, track_z)),
                category="stock",
                material="steel",
                description="14 mm hardened rear arm traverse track inside pod rim",
                color=(0.74, 0.78, 0.82),
                subsystem="telescoping_arm",
            )
        )
        for end_n, ex in (("left", track_cx - track_len / 2.0 - 9.0), ("right", track_cx + track_len / 2.0 + 9.0)):
            sup_n = f"pod_track_end_mount_{end_n}"
            # Bore centered exactly at track_z (block center at foot_h + wall + 28.2 -> offset = +3.8 mm, dia = 14.5 mm!)
            parts.append(
                PartNode(
                    name=sup_n,
                    shape=bored_block(20.0, 34.0, 56.0, 14.5, bore_axis="x", bore_offset=(0.0, 3.8)),
                    location=make_location((ex, y_track, foot_h + wall + 28.2)),
                    category="printable-study",
                    material="petg",
                    description=f"Rear arm traverse rail end support block ({end_n})",
                    color=(0.34, 0.40, 0.46),
                    subsystem="telescoping_arm",
                    printable=True,
                    dxf_profile_2d=_rect_2d(34.0, 56.0),
                    dxf_holes_2d=[(0.0, 3.8, 14.5), (-10.0, -22.0, 4.5), (10.0, -22.0, 4.5)],
                    dxf_name=f"m02_track_end_mount_{end_n}",
                )
            )
            contacts.append(ContactRule(sup_n, lower_n, "mating"))
            contacts.append(ContactRule(sup_n, rail_n, "sliding", min_clearance_mm=0.2))

        # Compact rear-bay NEMA-17 traverse drive motor, timing pulley, and 12V battery housing
        batt_n = "pod_battery_pack_housing"
        parts.append(
            PartNode(
                name=batt_n,
                shape=hollow_cabinet_box(160.0, 62.0, 48.0, wall_mm=3.0, corner_r_mm=5.0, open_face="bottom", flange_mm=10.0),
                location=make_location((-140.0, y_track, foot_h + wall + 24.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Rear-bay shielded 12V battery & BMS controller enclosure",
                color=(0.30, 0.36, 0.42),
                subsystem="pod_shell",
                dxf_profile_2d=_rounded_rect_2d(160.0, 62.0, 5.0),
                dxf_cutouts_2d=[_rect_2d(140.0, 42.0)],
                dxf_holes_2d=[(-75.0, -26.0, 4.5), (75.0, -26.0, 4.5), (-75.0, 26.0, 4.5), (75.0, 26.0, 4.5)],
                dxf_name="m02_battery_enclosure_blank",
            )
        )
        contacts.append(ContactRule(batt_n, lower_n, "mating"))

        tmot_n = "pod_track_nema17_motor"
        parts.append(
            PartNode(
                name=tmot_n,
                shape=flanged_motor_mount(38.0, 40.0, 6.0, 18.0, axis="z"),
                location=make_location((18.0, y_track, foot_h + wall + 46.2)),
                category="cots-hardware",
                material="steel",
                description="Rear-channel NEMA-17 track traverse drive stepper motor",
                color=(0.22, 0.26, 0.32),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(tmot_n, lower_n, "mating"))

        tpul_n = "pod_track_drive_pulley"
        parts.append(
            PartNode(
                name=tpul_n,
                shape=timing_pulley(22.0, 10.0, 6.2, axis="z"),
                location=make_location((18.0, y_track, foot_h + wall + 56.2)),
                category="cots-hardware",
                material="aluminum_6061",
                description="GT2 track belt drive timing pulley on NEMA-17 shaft",
                color=(0.76, 0.80, 0.84),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(tpul_n, tmot_n, "sliding", min_clearance_mm=0.05))

        carr_n = "pod_track_arm_carriage"
        parts.append(
            PartNode(
                name=carr_n,
                shape=bored_block(40.0, 38.0, 38.0, 14.5, bore_axis="x"),
                location=make_location((track_x, y_track, track_z)),
                category="printable-study",
                material="pom_acetal",
                description="Sliding rear-track carriage carrying 3-link telescoping wipe arm",
                moving=True,
                color=(0.24, 0.56, 0.78),
                subsystem="telescoping_arm",
                printable=True,
            )
        )
        contacts.append(ContactRule(carr_n, rail_n, "sliding", min_clearance_mm=0.2))

        # Elevation mast seats FLUSH atop track carriage (track_z + 19.2) with ZERO overlap!
        mast_bot = track_z + 19.2
        mast_len = 56.0 + arm_rise
        mast_z_top = mast_bot + mast_len
        mast_n = "pod_arm_elevation_mast"
        parts.append(
            PartNode(
                name=mast_n,
                shape=cylinder_along(mast_len, 8.0, axis="z"),
                location=make_location((track_x, y_track, mast_bot + mast_len / 2.0)),
                category="stock",
                material="steel",
                description="Telescoping vertical arm mast rising out of pod track carriage",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(mast_n, carr_n, "mating"))

        # Link 1 (proximal), Link 2 (outer telescoping barrel with clevis collar), Link 3 (inner telescoping wrist slide)
        th1_deg = 180.0 + arm_yaw
        th1_rad = math.radians(th1_deg)
        el_x = track_x + p.arm_link1_mm * math.cos(th1_rad)
        el_y = y_track + p.arm_link1_mm * math.sin(th1_rad)

        l1_poly = dogbone_link_profile(p.arm_link1_mm, 12.0, 7.5)
        l1_holes = [(0.0, 0.0, 16.5), (p.arm_link1_mm, 0.0, 8.5)]
        l1_z = mast_z_top + 5.2
        l1_n = "pod_arm_link1"
        parts.append(
            PartNode(
                name=l1_n,
                shape=extruded_polygon(l1_poly, 10.0, plane="XY", centered=True, holes_2d=l1_holes),
                location=make_location((track_x, y_track, l1_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th1_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"ChangePod 3-link arm Link 1 (L={p.arm_link1_mm:.0f} mm)",
                moving=True,
                color=(0.90, 0.92, 0.95),
                subsystem="telescoping_arm",
                dxf_profile_2d=l1_poly,
                dxf_holes_2d=l1_holes,
                dxf_name="m02_arm_link1",
            )
        )
        contacts.append(ContactRule(l1_n, mast_n, "mating"))

        # Link 2 stepped cleanly ABOVE Link 1 (z_l2 = l1_z + 16.0 -> bottom l1_z+7.5, 2.5 mm clear above l1 top l1_z+5.0!)
        th2_deg = th1_deg + arm_elbow
        th2_rad = math.radians(th2_deg)
        l2_z = l1_z + 16.0
        # Link 2 starts 12 mm past elbow pin center so elbow pin & Link 2 barrel never collide!
        el_hub_n = "pod_arm_link2_elbow_collar"
        parts.append(
            PartNode(
                name=el_hub_n,
                shape=bored_block(22.0, 22.0, 17.0, 8.5, bore_axis="z"),
                location=make_location((el_x, el_y, l2_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th2_deg),
                category="printable-study",
                material="pom_acetal",
                description="Link 2 bored elbow pivot collar coupling Link 2 telescoping barrel",
                moving=True,
                color=(0.48, 0.56, 0.64),
                subsystem="telescoping_arm",
                printable=True,
            )
        )

        barrel_len = max(28.0, p.arm_link2_mm - 31.6)
        l2_n = "pod_arm_link2_barrel"
        parts.append(
            PartNode(
                name=l2_n,
                shape=hollow_cylinder_along(barrel_len, 8.2, 5.9, axis="x"),
                location=compose_locations(
                    make_location((el_x, el_y, l2_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th2_deg),
                    make_location((11.2 + barrel_len / 2.0, 0.0, 0.0)),
                ),
                category="stock",
                material="aluminum_6061",
                description=f"ChangePod 3-link arm Link 2 hollow telescoping barrel (L={barrel_len:.0f} mm)",
                moving=True,
                color=(0.76, 0.80, 0.86),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(l2_n, el_hub_n, "mating"))

        epin_n = "pod_arm_elbow_pin"
        parts.append(
            PartNode(
                name=epin_n,
                shape=cylinder_along(32.0, 4.0, axis="z"),
                location=make_location((el_x, el_y, 0.5 * (l1_z + l2_z))),
                category="stock",
                material="steel",
                description="8 mm elbow hinge pin coupling Link 1 and Link 2 collar",
                moving=True,
                color=(0.56, 0.62, 0.68),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(epin_n, l1_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(epin_n, el_hub_n, "sliding", min_clearance_mm=0.2))

        # Link 3: Inner telescoping extension slide + OD-matched distal wrist collar!
        # Sized analytically so at tele_ext=0 it stays 2.4 mm clear of elbow collar and at max stroke keeps >= 16 mm barrel overlap!
        l3_len = max(24.0, barrel_len - 2.0)
        total_distal = p.arm_link2_mm + tele_ext
        ee_x = el_x + total_distal * math.cos(th2_rad)
        ee_y = el_y + total_distal * math.sin(th2_rad)
        l3_n = "pod_arm_link3_telescoping_rod"
        parts.append(
            PartNode(
                name=l3_n,
                shape=cylinder_along(l3_len, 5.4, axis="x"),
                location=compose_locations(
                    make_location((el_x, el_y, l2_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th2_deg),
                    make_location((total_distal - 20.2 - l3_len / 2.0, 0.0, 0.0)),
                ),
                category="stock",
                material="steel",
                description=f"Telescoping Link 3 wrist extension shaft (ext={tele_ext:.0f} mm)",
                moving=True,
                color=(0.68, 0.74, 0.80),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(l3_n, l2_n, "sliding", min_clearance_mm=0.3))
        contacts.append(ContactRule(l3_n, el_hub_n, "mating"))

        tip_col_n = "pod_arm_link3_wrist_collar"
        parts.append(
            PartNode(
                name=tip_col_n,
                shape=cylinder_along(20.0, 8.2, axis="x"),
                location=compose_locations(
                    make_location((el_x, el_y, l2_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=th2_deg),
                    make_location((total_distal - 10.0, 0.0, 0.0)),
                ),
                category="printable-study",
                material="pom_acetal",
                description="Distal telescoping Link 3 wrist mounting collar",
                moving=True,
                color=(0.48, 0.56, 0.64),
                subsystem="telescoping_arm",
                printable=True,
            )
        )
        contacts.append(ContactRule(tip_col_n, l3_n, "mating"))
        contacts.append(ContactRule(tip_col_n, l2_n, "mating"))

        # Compact downward-facing wipe-web head seated FLUSH beneath Link 3 wrist collar with compliant roller facing pad!
        head_n = "pod_arm_wipe_web_head"
        parts.append(
            PartNode(
                name=head_n,
                shape=rounded_plate(68.0, 44.0, 20.0, corner_r_mm=8.0),
                location=make_location((ee_x, ee_y, l2_z - 18.6)),
                category="printable-study",
                material="petg",
                description=f"Compact ChangePod downward-facing continuous wipe-web wrist cartridge ({p.diaper_mode})",
                moving=True,
                color=(0.24, 0.76, 0.72),
                subsystem="telescoping_arm",
                printable=True,
            )
        )
        contacts.append(ContactRule(head_n, tip_col_n, "mating"))
        contacts.append(ContactRule(head_n, l3_n, "mating"))
        contacts.append(ContactRule(head_n, l2_n, "mating"))

        roller_n = "pod_arm_compliant_wipe_roller"
        parts.append(
            PartNode(
                name=roller_n,
                shape=cylinder_along(50.0, 6.8, axis="x"),
                location=make_location((ee_x, ee_y, l2_z - 28.8 - 7.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Downward-facing compliant silicone wiping roller on 3-link telescoping ChangePod arm",
                moving=True,
                color=(0.36, 0.80, 0.86),
                subsystem="telescoping_arm",
            )
        )
        contacts.append(ContactRule(roller_n, head_n, "mating"))

        for sp_name, sy_sp in (("supply", -15.6), ("takeup", 15.6)):
            sp_n = f"pod_arm_wipe_spool_{sp_name}"
            parts.append(
                PartNode(
                    name=sp_n,
                    shape=cylinder_along(46.0, 5.2, axis="x"),
                    location=make_location((ee_x, ee_y + sy_sp, l2_z - 28.8 - 5.4)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Compact ChangePod wipe-web cartridge {sp_name} spool",
                    moving=True,
                    color=(0.88, 0.90, 0.92),
                    subsystem="telescoping_arm",
                    printable=True,
                )
            )
            contacts.append(ContactRule(sp_n, head_n, "mating"))

        is_deployed = lid_deg >= 85.0 and head_ext >= p.head_leaf_ext_mm - 5.0
        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p, deployed=is_deployed),
            pose=pose,
            metadata={"lid_deg": lid_deg, "deployed": is_deployed, "tip_xy_mm": [round(ee_x, 2), round(ee_y, 2)]},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M02Params)
        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        # Exact B-Rep volumetric overhead moving mass = active 3-link telescoping arm assembly (matches M05 convention)
        hw = load_hardware_reference()
        arm_mass_kg = sum(
            (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            for pt in nom_graph.parts
            if pt.moving and pt.subsystem == "telescoping_arm"
        )
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=2,
            joints=[
                {"name": "pod_lid_hinge", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.lid_open_angle_deg]},
                {"name": "rear_track_x", "type": "slide", "axis": [1, 0, 0], "range_mm": [params.track_x_min_mm, params.track_x_max_mm]},
                {"name": "arm_mast_z", "type": "slide", "axis": [0, 0, 1], "range_mm": [0.0, params.arm_deploy_rise_mm]},
                {"name": "arm_shoulder_yaw", "type": "hinge", "axis": [0, 0, 1], "range_deg": [0.0, 90.0]},
                {"name": "arm_telescoping_slide", "type": "slide", "axis": [1, 0, 0], "range_mm": [0.0, params.arm_telescope_ext_mm]},
            ],
            actuators=[
                {"name": "track_drive", "joint": "rear_track_x"},
                {"name": "arm_shoulder_drive", "joint": "arm_shoulder_yaw"},
                {"name": "arm_telescope_drive", "joint": "arm_telescoping_slide"},
            ],
            passive_safety_features=[
                "compact_portable_clamshell_stowed_envelope",
                "twin_mechanical_locking_lid_stays",
                "full_pad_reach_3link_telescoping_wipe_arm",
                "zero_floor_clipping_tabletop_rubber_feet",
            ],
            overhead_moving_mass_kg=round(arm_mass_kg, 3),
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
