"""Flagship M08: 100% Purely Mechanical SemiAuto Budget Table (ZERO Motors / ZERO Electronics).

Key engineering upgrades fixing the Blender concept blockout's floating ClampPad
(380 mm above belt) and clipping linkage rod:
- ZERO active motors, ZERO electronics (``active_dof = 0``, ``manual_dof = 3``)
- Replaces floating overhead clamp with a ``FourBarSynthesizer``-verified
  Grashof crank-rocker foot-pedal linkage (transmission angle >= 40 deg across
  full stroke, DXF-exported dog-bone links) actuating a force-limited soft
  under-thigh pelvic tilt bolster
- Hand-cranked conveyor belt with real 16-tooth one-way ratchet wheel & pawl
  (preventing soiled liner back-feed) + integrated tabletop continuous wipe-web
  cassette
- Inclined gravity pre-spread diaper magazine supporting both ``standard_tabbed``
  and ``indexed_cassette`` guides
- Under-table sealed waste bin with mechanical cam chute interlock.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import cadquery as cq
from pydantic import Field, model_validator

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
    make_location,
)
from diaper_machines.subsystems import (
    FourBarSynthesizer,
    build_bay_interlock_latch,
    build_diaper_magazine,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    clevis_yoke,
    cylinder_along,
    dogbone_link_profile,
    extruded_polygon,
    hollow_cabinet_box,
    hollow_cylinder_along,
    ratchet_wheel_profile,
    rounded_plate,
)


def _rect_2d(w: float, h: float) -> list[tuple[float, float]]:
    hw, hh = w / 2.0, h / 2.0
    return [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]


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


class M08Params(BaseMachineParams):
    table_length_mm: float = Field(default=1020.0, ge=880.0, le=1280.0)
    table_width_mm: float = Field(default=580.0, ge=500.0, le=700.0)
    table_height_mm: float = Field(default=880.0, ge=800.0, le=960.0)
    leg_size_mm: float = Field(default=44.0, ge=32.0, le=60.0)
    belt_length_mm: float = Field(default=720.0, ge=620.0, le=900.0)
    belt_width_mm: float = Field(default=390.0, ge=340.0, le=460.0)
    roller_diameter_mm: float = Field(default=28.0, ge=20.0, le=40.0)
    # 4-bar foot-pedal linkage lengths (Grashof crank-rocker verified by FourBarSynthesizer; all printable links <= 235 mm)
    l1_ground_mm: float = Field(default=240.0, ge=180.0, le=420.0)
    l2_crank_mm: float = Field(default=72.0, ge=45.0, le=150.0)
    l3_coupler_mm: float = Field(default=205.0, ge=140.0, le=380.0)
    l4_rocker_mm: float = Field(default=155.0, ge=110.0, le=280.0)
    pedal_theta2_start_deg: float = Field(default=40.0, ge=5.0, le=60.0)
    pedal_theta2_end_deg: float = Field(default=95.0, ge=35.0, le=130.0)
    min_transmission_angle_deg: float = Field(default=40.0, ge=30.0, le=60.0)
    thigh_tilt_max_deg: float = Field(default=18.0, ge=5.0, le=25.0)
    crank_advance_deg: float = Field(default=120.0, ge=30.0, le=360.0)

    @model_validator(mode="after")
    def check_m08_params(self) -> "M08Params":
        if self.pedal_theta2_end_deg <= self.pedal_theta2_start_deg:
            raise ValueError("pedal_theta2_end_deg must be > pedal_theta2_start_deg")
        return self


class M08SemiAutoMechanicalBuilder:
    machine_id = "m08"
    display_name = "M08 100% Mechanical SemiAuto Budget Table"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M08Params:
        return M08Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M08Params:
        cfg_path = root / "configs" / "m08.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M08Params.model_validate(data)

    def _synthesizer(self, p: M08Params) -> FourBarSynthesizer:
        return FourBarSynthesizer(
            p.l1_ground_mm,
            p.l2_crank_mm,
            p.l3_coupler_mm,
            p.l4_rocker_mm,
            branch=1,
        )

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M08Params)
        th0 = params.pedal_theta2_start_deg
        th1 = params.pedal_theta2_end_deg
        crk = params.crank_advance_deg
        return [
            MotionPhase(
                name="load",
                start_pose={"pedal_theta2_deg": th0, "crank_deg": 0.0, "interlock_open": 0.0},
                end_pose={"pedal_theta2_deg": th1, "crank_deg": 0.0, "interlock_open": 1.0},
                description="Depress foot pedal through 4-bar linkage to elevate soft thigh-tilt bolster and engage cradle detent",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"pedal_theta2_deg": th1, "crank_deg": 0.0, "interlock_open": 1.0},
                end_pose={"pedal_theta2_deg": th1, "crank_deg": crk * 0.5, "interlock_open": 1.0},
                description="Turn one-way ratcheted hand crank to advance soiled liner toward sealed chute (pawl blocks reverse)",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"pedal_theta2_deg": th1, "crank_deg": crk * 0.5, "interlock_open": 1.0},
                end_pose={"pedal_theta2_deg": th1, "crank_deg": crk * 0.8, "interlock_open": 1.0},
                description="Draw fresh wipe web from integrated one-way tabletop wipe-web cassette",
            ),
            MotionPhase(
                name="apply",
                start_pose={"pedal_theta2_deg": th1, "crank_deg": crk * 0.8, "interlock_open": 1.0},
                end_pose={"pedal_theta2_deg": 0.5 * (th0 + th1), "crank_deg": crk, "interlock_open": 0.0},
                description="Slide pre-spread diaper from inclined gravity magazine and fasten tabs",
            ),
            MotionPhase(
                name="retract_stow",
                start_pose={"pedal_theta2_deg": 0.5 * (th0 + th1), "crank_deg": crk, "interlock_open": 0.0},
                end_pose={"pedal_theta2_deg": th0, "crank_deg": crk, "interlock_open": 0.0},
                description="Release foot pedal so spring-balanced thigh bolster lowers smoothly and cam interlock locks waste chute",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M08Params)
        # Belt top surface sits at table_height_mm + roller_diameter_mm + 9.0 mm (~917 mm)
        belt_top_rel_z = params.roller_diameter_mm + 9.0
        bed_origin = make_location((0.0, 0.0, params.table_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=belt_top_rel_z,
            pelvis_center_x_mm=95.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M08Params)
        synth = self._synthesizer(params)
        fb_report = synth.analyze_stroke(
            params.pedal_theta2_start_deg,
            params.pedal_theta2_end_deg,
            min_transmission_deg=params.min_transmission_angle_deg,
        )
        failures = list(fb_report["failures"])
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": 0,
            "manual_dof": 3,
            "motors_count": 0,
            "electronics_count": 0,
            "four_bar_synthesis": fb_report,
            "ratchet_teeth": 16,
            "anti_backfeed_pawl": True,
            "mechanical_waste_chute_interlock": True,
            "power_loss_retraction_direction": "inherently_unpowered_spring_return_to_rest",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M08Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        L, W, H = p.table_length_mm, p.table_width_mm, p.table_height_mm
        leg = p.leg_size_mm
        top_t = 24.0
        foot_h = 12.0
        leg_h = H - top_t - foot_h
        lx = L / 2.0 - leg / 2.0 - 18.0
        ly = W / 2.0 - leg / 2.0 - 14.0

        # --- 1. Four-Legged Birch Hardwood Budget Table Frame (Z = 0 .. H) ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"glide_foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 24.0, axis="z"),
                        location=make_location((sx * lx, sy * ly, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Non-slip floor glide ({sx_n}_{sy_n})",
                        color=(0.24, 0.26, 0.28),
                        subsystem="table_frame",
                    )
                )
                ln = f"table_leg_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=ln,
                        shape=cq.Workplane("XY").box(leg, leg, leg_h).val(),
                        location=make_location((sx * lx, sy * ly, foot_h + leg_h / 2.0)),
                        category="stock",
                        material="birch_ply",
                        description=f"Hardwood table leg {leg:.0f}x{leg:.0f} mm ({sx_n}_{sy_n})",
                        color=(0.82, 0.72, 0.58),
                        subsystem="table_frame",
                    )
                )
                contacts.append(ContactRule(fn, ln, "mating"))

        # Upper apron rails (Z = H - top_t - 68 .. H - top_t)
        apron_h = 68.0
        apron_t = 26.0
        apron_z = H - top_t - apron_h / 2.0
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            an = f"apron_long_{side}"
            parts.append(
                PartNode(
                    name=an,
                    shape=cq.Workplane("XY").box(2.0 * lx - leg, apron_t, apron_h).val(),
                    location=make_location((0.0, sy * ly, apron_z)),
                    category="stock",
                    material="birch_ply",
                    description=f"Upper longitudinal table apron ({side})",
                    color=(0.80, 0.70, 0.56),
                    subsystem="table_frame",
                )
            )
            contacts.append(ContactRule(an, f"table_leg_left_{side}", "mating"))
            contacts.append(ContactRule(an, f"table_leg_right_{side}", "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            cn = f"apron_cross_{side}"
            parts.append(
                PartNode(
                    name=cn,
                    shape=cq.Workplane("XY").box(apron_t, 2.0 * ly - leg, apron_h).val(),
                    location=make_location((sx * lx, 0.0, apron_z)),
                    category="stock",
                    material="birch_ply",
                    description=f"Upper cross table apron ({side})",
                    color=(0.80, 0.70, 0.56),
                    subsystem="table_frame",
                )
            )
            contacts.append(ContactRule(cn, f"table_leg_{side}_front", "mating"))
            contacts.append(ContactRule(cn, f"table_leg_{side}_rear", "mating"))

        # Lower stretcher rails (left/right/rear — front stays open for caregiver foot & pedal)
        st_z = 155.0
        for side, sx in (("left", -1.0), ("right", 1.0)):
            sn = f"lower_stretcher_{side}"
            parts.append(
                PartNode(
                    name=sn,
                    shape=cq.Workplane("XY").box(26.0, 2.0 * ly - leg, 34.0).val(),
                    location=make_location((sx * lx, 0.0, st_z)),
                    category="stock",
                    material="birch_ply",
                    description=f"Lower cross stretcher ({side})",
                    color=(0.80, 0.70, 0.56),
                    subsystem="table_frame",
                )
            )
            contacts.append(ContactRule(sn, f"table_leg_{side}_front", "mating"))
            contacts.append(ContactRule(sn, f"table_leg_{side}_rear", "mating"))

        rear_st = "lower_stretcher_rear"
        parts.append(
            PartNode(
                name=rear_st,
                shape=cq.Workplane("XY").box(2.0 * lx - leg, 26.0, 34.0).val(),
                location=make_location((0.0, ly, st_z)),
                category="stock",
                material="birch_ply",
                description="Lower rear structural stretcher",
                color=(0.80, 0.70, 0.56),
                subsystem="table_frame",
            )
        )
        contacts.append(ContactRule(rear_st, "table_leg_left_rear", "mating"))
        contacts.append(ContactRule(rear_st, "table_leg_right_rear", "mating"))

        # Floor-level front tie rail (Z = 12.2..24.2) anchoring pedal heel base & waste plinth to table legs
        floor_tie_n = "lower_frame_floor_tie_front"
        parts.append(
            PartNode(
                name=floor_tie_n,
                shape=cq.Workplane("XY").box(2.0 * lx - leg, 22.0, 12.0).val(),
                location=make_location((0.0, -ly, foot_h + 6.2)),
                category="stock",
                material="birch_ply",
                description="Low-profile floor-level front tie rail anchoring pedal base and waste shelf to legs",
                color=(0.76, 0.66, 0.52),
                subsystem="table_frame",
            )
        )
        contacts.append(ContactRule(floor_tie_n, "table_leg_left_front", "mating"))
        contacts.append(ContactRule(floor_tie_n, "table_leg_right_front", "mating"))

        # Side linkage mounting beam connecting front legs at Z = 430 mm (holds 4-bar ground pivots O2 & O4!)
        link_rail_z = 430.0
        link_rail_len = 2.0 * lx - leg
        link_rail_n = "linkage_ground_beam_front"
        parts.append(
            PartNode(
                name=link_rail_n,
                shape=cq.Workplane("XY").box(link_rail_len, 26.0, 36.0).val(),
                location=make_location((0.0, -ly, link_rail_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Front rigid ground-link mounting beam for 4-bar foot-pedal mechanism",
                color=(0.54, 0.60, 0.66),
                subsystem="mechanisms",
                dxf_profile_2d=_rect_2d(link_rail_len, 36.0),
                dxf_holes_2d=[
                    (-35.0, -10.0, 6.4),
                    (-35.0, 10.0, 6.4),
                    (-35.0 + p.l1_ground_mm, -10.0, 6.4),
                    (-35.0 + p.l1_ground_mm, 10.0, 6.4),
                    (-(link_rail_len / 2.0 - 18.0), 0.0, 6.4),
                    (link_rail_len / 2.0 - 18.0, 0.0, 6.4),
                ],
                dxf_name="m08_linkage_ground_beam",
            )
        )
        contacts.append(ContactRule(link_rail_n, "table_leg_left_front", "mating"))
        contacts.append(ContactRule(link_rail_n, "table_leg_right_front", "mating"))

        # Solid tabletop deck (Z = H - top_t .. H)
        top_n = "tabletop_deck"
        rail_y_preview = p.belt_width_mm / 2.0 + 30.0
        parts.append(
            PartNode(
                name=top_n,
                shape=rounded_plate(L, W, top_t, corner_r_mm=14.0),
                location=make_location((0.0, 0.0, H - top_t / 2.0)),
                category="fabricated-study",
                material="birch_ply",
                description=f"Solid birch tabletop deck ({L:.0f}x{W:.0f}x{top_t:.0f} mm)",
                color=(0.86, 0.76, 0.62),
                subsystem="table_frame",
                dxf_profile_2d=_rounded_rect_2d(L, W, 14.0),
                dxf_holes_2d=[
                    (sx * lx, sy * ly, 6.6) for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)
                ] + [
                    (sx * 320.0, sy * rail_y_preview, 6.4) for sx in (-1.0, 0.0, 1.0) for sy in (-1.0, 1.0)
                ],
                dxf_name="m08_tabletop_deck",
            )
        )
        for ln in ("table_leg_left_front", "table_leg_left_rear", "table_leg_right_front", "table_leg_right_rear"):
            contacts.append(ContactRule(top_n, ln, "mating"))
        for an in ("apron_long_front", "apron_long_rear", "apron_cross_left", "apron_cross_right"):
            contacts.append(ContactRule(top_n, an, "mating"))

        # --- 2. Side Containment Rails (bored for conveyor & bolster shafts) + One-Way Ratchet Conveyor Bed ---
        rail_h = 94.0
        rail_t = 24.0
        rail_y = p.belt_width_mm / 2.0 + 30.0
        roller_r = p.roller_diameter_mm / 2.0
        roller_z = H + roller_r + 0.5
        belt_top_z = H + 2.0 * roller_r + 1.0
        bolster_piv_x = 215.0
        bolster_piv_z = belt_top_z + 18.5
        rail_len_x = p.belt_length_mm + 90.0
        rail_poly_xz = [
            (-rail_len_x / 2.0, 0.0),
            (rail_len_x / 2.0, 0.0),
            (rail_len_x / 2.0, rail_h),
            (-rail_len_x / 2.0, rail_h),
        ]
        rail_holes_xz = [
            (-p.belt_length_mm / 2.0, roller_r + 0.5, 12.6),
            (p.belt_length_mm / 2.0, roller_r + 0.5, 12.6),
            (bolster_piv_x, bolster_piv_z - H, 10.6),
        ]
        rail_shape = extruded_polygon(rail_poly_xz, rail_t, plane="XZ", centered=True, holes_2d=rail_holes_xz)
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            gr = f"containment_rail_{side}"
            parts.append(
                PartNode(
                    name=gr,
                    shape=rail_shape,
                    location=make_location((0.0, sy * rail_y, H)),
                    category="fabricated-study",
                    material="birch_ply",
                    description=f"Bored side containment rail ({rail_h:.0f} mm high, {side})",
                    color=(0.84, 0.74, 0.60),
                    subsystem="conveyor_bed",
                    dxf_profile_2d=rail_poly_xz,
                    dxf_holes_2d=rail_holes_xz,
                    dxf_name=f"m08_containment_rail_{side}",
                )
            )
            contacts.append(ContactRule(gr, top_n, "mating"))

        # Hollow flanged conveyor bed support pan nestled between rollers + top belt run tangent over rollers
        platen_n = "conveyor_bed_platen"
        platen_h = 2.0 * roller_r - 0.5
        platen_l = p.belt_length_mm - 2.0 * roller_r - 8.0
        parts.append(
            PartNode(
                name=platen_n,
                shape=hollow_cabinet_box(
                    platen_l,
                    p.belt_width_mm,
                    platen_h,
                    wall_mm=4.0,
                    corner_r_mm=4.0,
                    open_face="bottom",
                    flange_mm=22.0,
                ),
                location=make_location((0.0, 0.0, H + platen_h / 2.0 + 0.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow flanged low-friction conveyor belt support pan",
                color=(0.70, 0.74, 0.78),
                subsystem="conveyor_bed",
                dxf_profile_2d=_rounded_rect_2d(platen_l, p.belt_width_mm, 4.0),
                dxf_cutouts_2d=[_rect_2d(platen_l - 44.0, p.belt_width_mm - 44.0)],
                dxf_holes_2d=[
                    (sx * (platen_l / 2.0 - 11.0), sy * (p.belt_width_mm / 2.0 - 11.0), 5.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m08_conveyor_bed_platen_blank",
            )
        )
        contacts.append(ContactRule(platen_n, top_n, "mating"))

        belt_n = "conveyor_wipe_clean_belt"
        parts.append(
            PartNode(
                name=belt_n,
                shape=rounded_plate(p.belt_length_mm, p.belt_width_mm - 6.0, 8.0, corner_r_mm=4.0),
                location=make_location((0.0, 0.0, belt_top_z + 4.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Washdown continuous advancing conveyor liner belt riding over rollers",
                color=(0.64, 0.68, 0.74),
                subsystem="conveyor_bed",
            )
        )
        contacts.append(ContactRule(belt_n, platen_n, "mating"))

        # Left (idler) and Right (drive) hollow conveyor roller drums + axles
        crank_deg = pose.get("crank_deg", 0.0)
        for end_n, rx in (("left_idler", -p.belt_length_mm / 2.0), ("right_drive", p.belt_length_mm / 2.0)):
            rn = f"conveyor_roller_{end_n}"
            parts.append(
                PartNode(
                    name=rn,
                    shape=hollow_cylinder_along(p.belt_width_mm, roller_r, 6.3, axis="y"),
                    location=make_location((rx, 0.0, roller_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=crank_deg),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Hollow conveyor belt roller drum ({end_n}, D={p.roller_diameter_mm:.0f} mm)",
                    moving=True,
                    color=(0.56, 0.62, 0.68),
                    subsystem="conveyor_bed",
                )
            )
            contacts.append(ContactRule(rn, top_n, "mating"))
            contacts.append(ContactRule(rn, belt_n, "mating"))

            if end_n == "right_drive":
                # Extends cleanly past front tabletop edge (-W/2) to y = -(W/2 + 46) for external ratchet + hand crank
                sh_y0, sh_y1 = -(W / 2.0 + 46.0), rail_y + 16.0
            else:
                sh_y0, sh_y1 = -(rail_y + 16.0), rail_y + 16.0
            sh_n = f"conveyor_shaft_{end_n}"
            parts.append(
                PartNode(
                    name=sh_n,
                    shape=cylinder_along(sh_y1 - sh_y0, 6.0, axis="y"),
                    location=make_location((rx, 0.5 * (sh_y0 + sh_y1), roller_z)),
                    category="stock",
                    material="steel",
                    description=f"12 mm conveyor roller axle ({end_n})",
                    moving=False,
                    color=(0.72, 0.76, 0.80),
                    subsystem="conveyor_bed",
                )
            )
            contacts.append(ContactRule(sh_n, rn, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(sh_n, "containment_rail_front", "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(sh_n, "containment_rail_rear", "sliding", min_clearance_mm=0.2))

            for rside, rsy in (("front", -1.0), ("rear", 1.0)):
                cap_n = f"conveyor_roller_pillow_cap_{end_n}_{rside}"
                parts.append(
                    PartNode(
                        name=cap_n,
                        shape=hollow_cylinder_along(8.0, 11.5, 6.25, axis="y"),
                        location=make_location((rx, rsy * (rail_y + rail_t / 2.0 + 4.2), roller_z)),
                        category="cots-hardware",
                        material="steel",
                        description=f"Flanged bronze/steel conveyor axle bearing cap ({end_n}_{rside})",
                        color=(0.76, 0.62, 0.28),
                        subsystem="conveyor_bed",
                    )
                )
                contacts.append(ContactRule(cap_n, sh_n, "sliding", min_clearance_mm=0.2))
                contacts.append(ContactRule(cap_n, f"containment_rail_{rside}", "mating"))

        # Hand-crank one-way 16-tooth ratchet wheel + anti-reverse pawl + crank handle OUTSIDE tabletop edge
        rx_drive = p.belt_length_mm / 2.0
        ratchet_y = -(W / 2.0 + 14.0)
        ratchet_poly = ratchet_wheel_profile(26.0, 20.5, teeth=16)
        ratchet_n = "conveyor_oneway_ratchet_wheel"
        parts.append(
            PartNode(
                name=ratchet_n,
                shape=extruded_polygon(ratchet_poly, 10.0, plane="XZ", centered=True, holes_2d=[(0.0, 0.0, 12.5)]),
                location=make_location((rx_drive, ratchet_y, roller_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=crank_deg),
                category="printable-study",
                material="pom_acetal",
                description="16-tooth one-way conveyor ratchet wheel blocking soiled liner back-feed",
                moving=True,
                color=(0.90, 0.42, 0.18),
                subsystem="conveyor_ratchet",
                printable=True,
                dxf_profile_2d=ratchet_poly,
                dxf_holes_2d=[(0.0, 0.0, 12.5)],
                dxf_name="m08_conveyor_ratchet_wheel",
            )
        )
        contacts.append(ContactRule(ratchet_n, "conveyor_shaft_right_drive", "sliding", min_clearance_mm=0.2))

        pawl_poly = [(0.0, -4.5), (28.0, -3.0), (30.0, 2.0), (5.0, 4.5), (0.0, 3.0)]
        pawl_n = "conveyor_anti_reverse_pawl"
        parts.append(
            PartNode(
                name=pawl_n,
                shape=extruded_polygon(pawl_poly, 9.0, plane="XZ", centered=True, holes_2d=[(4.5, 0.0, 5.2)]),
                location=make_location((rx_drive - 46.0, ratchet_y, roller_z + 23.0)),
                category="printable-study",
                material="pom_acetal",
                description="Spring-biased anti-reverse ratchet pawl",
                color=(0.24, 0.28, 0.34),
                subsystem="conveyor_ratchet",
                printable=True,
                dxf_profile_2d=pawl_poly,
                dxf_holes_2d=[(4.5, 0.0, 5.2)],
                dxf_name="m08_conveyor_pawl",
            )
        )
        pawl_post_n = "conveyor_pawl_pivot_post"
        pawl_y_back = -(rail_y + rail_t / 2.0)  # -237.0 (front face of containment_rail_front)
        pawl_y_front = ratchet_y - 10.0  # -314.0
        parts.append(
            PartNode(
                name=pawl_post_n,
                shape=cylinder_along(pawl_y_back - pawl_y_front - 0.2, 2.3, axis="y"),
                location=make_location((rx_drive - 41.5, 0.5 * (pawl_y_back + pawl_y_front) - 0.1, roller_z + 23.0)),
                category="stock",
                material="steel",
                description="4.6 mm steel pivot stud anchoring anti-reverse pawl into front containment rail",
                color=(0.72, 0.76, 0.80),
                subsystem="conveyor_ratchet",
            )
        )
        contacts.append(ContactRule(pawl_n, ratchet_n, "mating"))
        contacts.append(ContactRule(pawl_n, pawl_post_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pawl_post_n, "containment_rail_front", "mating"))

        pawl_spr_n = "conveyor_pawl_torsion_spring"
        parts.append(
            PartNode(
                name=pawl_spr_n,
                shape=hollow_cylinder_along(8.0, 6.8, 2.5, axis="y"),
                location=make_location((rx_drive - 41.5, ratchet_y + 9.2, roller_z + 23.0)),
                category="cots-hardware",
                material="steel",
                description="Coaxial torsion return spring biasing anti-reverse ratchet pawl onto teeth",
                color=(0.82, 0.64, 0.26),
                subsystem="conveyor_bed",
            )
        )
        contacts.append(ContactRule(pawl_spr_n, pawl_post_n, "sliding", min_clearance_mm=0.15))
        contacts.append(ContactRule(pawl_spr_n, pawl_n, "mating"))

        # Hand crank arm + ergonomic grip knob cleanly forward of tabletop edge for full 360-deg swing
        crank_arm_y = ratchet_y - 22.0
        arm_poly = [(-10.0, -10.0), (76.0, -7.0), (76.0, 7.0), (-10.0, 10.0)]
        crank_arm_n = "manual_hand_crank_arm"
        parts.append(
            PartNode(
                name=crank_arm_n,
                shape=extruded_polygon(arm_poly, 10.0, plane="XZ", centered=True, holes_2d=[(0.0, 0.0, 12.5), (66.0, 0.0, 8.2)]),
                location=make_location((rx_drive, crank_arm_y, roller_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=crank_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description="Manual hand crank lever arm (zero motor drive)",
                moving=True,
                color=(0.24, 0.52, 0.78),
                subsystem="conveyor_ratchet",
                dxf_profile_2d=arm_poly,
                dxf_holes_2d=[(0.0, 0.0, 12.5), (66.0, 0.0, 8.2)],
                dxf_name="m08_hand_crank_arm",
            )
        )
        crank_rad = math.radians(-crank_deg)
        gx = rx_drive + 66.0 * math.cos(crank_rad)
        gz = roller_z + 66.0 * math.sin(crank_rad)
        grip_n = "manual_hand_crank_grip"
        parts.append(
            PartNode(
                name=grip_n,
                shape=cylinder_along(36.0, 11.0, axis="y"),
                location=make_location((gx, crank_arm_y - 23.2, gz)),
                category="printable-study",
                material="petg",
                description="Compact ergonomic rotating manual hand-crank grip (tucked within 760 mm doorway depth)",
                moving=True,
                color=(0.18, 0.62, 0.62),
                subsystem="conveyor_ratchet",
                printable=True,
            )
        )
        contacts.append(ContactRule(crank_arm_n, "conveyor_shaft_right_drive", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(crank_arm_n, grip_n, "mating"))

        # --- 3. Integrated Tabletop Continuous Wipe-Web Roller Cassette (Seated Flush on Right Rear Corner) ---
        wipe_parts, wipe_contacts = build_wipe_web_cassette(
            prefix="table_wipe",
            origin=make_location((L / 2.0 - 75.0, 95.0, H + 20.36)),
            web_width_mm=96.0,
            compact=True,
            moving=False,
        )
        parts.extend(wipe_parts)
        contacts.extend(wipe_contacts)
        contacts.append(ContactRule("table_wipe_cassette_housing", top_n, "mating"))

        # --- 4. Tucked Rear Gravity Pre-Spread Diaper Magazine (<= 745 mm Total Depth -> Fits 760 mm Interior Doorway!) ---
        # Flush rear deck extension shelf (y in [290.2, 376.2], z in [H - top_t, H]) letting magazine overlap unused rear deck behind rail (y=237)
        mag_shelf_n = "gravity_mag_rear_shelf"
        parts.append(
            PartNode(
                name=mag_shelf_n,
                shape=cq.Workplane("XY").box(212.0, 86.0, top_t).val(),
                location=make_location((110.0, W / 2.0 + 43.2, H - top_t / 2.0)),
                category="fabricated-study",
                material="birch_ply",
                description="Compact flush rear supply extension keeping total Y-depth <= 750 mm for standard 760 mm home doorways",
                color=(0.76, 0.66, 0.52),
                subsystem="diaper_magazine_and_cradle",
                dxf_profile_2d=_rect_2d(212.0, 86.0),
                dxf_holes_2d=[(-84.0, -24.0, 6.4), (84.0, -24.0, 6.4), (-84.0, 24.0, 6.4), (84.0, 24.0, 6.4)],
                dxf_name="m08_gravity_mag_rear_shelf",
            )
        )
        contacts.append(ContactRule(mag_shelf_n, top_n, "mating"))

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="gravity_mag",
            origin=make_location((110.0, W / 2.0 + 18.0, H + 0.2)),
            stack_width_x_mm=184.0,
            stack_depth_y_mm=132.0,
            stack_height_z_mm=210.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("gravity_mag_magazine_housing", top_n, "mating"))
        contacts.append(ContactRule("gravity_mag_magazine_housing", mag_shelf_n, "mating"))

        # --- 5. Foot-Pedal 4-Bar Linkage + Physical Pushrod/Bell-Crank + Soft Under-Thigh Tilt Bolster ---
        theta2 = pose.get("pedal_theta2_deg", p.pedal_theta2_start_deg)
        synth = self._synthesizer(p)
        fb_ox = -35.0
        fb_oy = -(ly + 50.0)  # -304.0 (rocker at -293.5, coupler at -304.0, crank at -314.5)
        fb_origin = make_location((fb_ox, fb_oy, link_rail_z))
        # Extend ground pins O2 and O4 backward (+Y) to world Y = -268.0 straight through ground brackets!
        fb_parts, fb_contacts, fb_pose = synth.build_3d_links(
            prefix="pedal_4bar",
            plane_origin=fb_origin,
            theta2_deg=theta2,
            link_thickness_mm=8.0,
            end_radius_mm=13.0,
            waist_half_width_mm=8.5,
            pin_diameter_mm=8.0,
            layer_gap_mm=2.5,
            ground_pin_back_y_mm=36.0,
        )
        parts.extend(fb_parts)
        contacts.extend(fb_contacts)

        # Ground clevis brackets flush on front face of linkage_ground_beam_front (-ly - 13.0 = -267.0)
        for bname, bx in (("o2", fb_ox), ("o4", fb_ox + p.l1_ground_mm)):
            bn = f"pedal_4bar_ground_bracket_{bname}"
            parts.append(
                PartNode(
                    name=bn,
                    shape=bored_block(34.0, 20.0, 44.0, 8.5, bore_axis="y"),
                    location=make_location((bx, -(ly + 23.2), link_rail_z)),
                    category="printable-study",
                    material="petg",
                    description=f"4-bar ground pivot clevis bracket ({bname.upper()})",
                    color=(0.32, 0.36, 0.42),
                    subsystem="mechanisms",
                    printable=True,
                )
            )
            contacts.append(ContactRule(bn, link_rail_n, "mating"))
            contacts.append(ContactRule(bn, f"pedal_4bar_pin_{bname}", "sliding", min_clearance_mm=0.2))

        # Hinged floor-anchored foot pedal + angled pull-rod driving moving 4-bar crank pin A!
        pedal_frac = (theta2 - p.pedal_theta2_start_deg) / max(1.0, (p.pedal_theta2_end_deg - p.pedal_theta2_start_deg))
        pedal_hinge_x = fb_ox - 20.0
        pedal_hinge_y = fb_oy - 16.0
        pedal_hinge_z = 32.0
        pedal_base_n = "foot_pedal_floor_pivot_base"
        parts.append(
            PartNode(
                name=pedal_base_n,
                shape=rounded_plate(156.0, 96.0, 14.0, corner_r_mm=8.0),
                location=make_location((pedal_hinge_x + 48.0, pedal_hinge_y, 7.0)),
                category="fabricated-study",
                material="steel",
                description="Floor-grounded weighted heel base for mechanical foot pedal",
                color=(0.24, 0.27, 0.30),
                subsystem="mechanisms",
                dxf_profile_2d=_rounded_rect_2d(156.0, 96.0, 8.0),
                dxf_holes_2d=[
                    (-48.0, -36.0, 6.4),
                    (-48.0, 36.0, 6.4),
                    (0.0, 41.0, 6.4),
                    (20.0, 41.0, 6.4),
                    (-20.0, 41.0, 6.4),
                    (58.0, 0.0, 6.4),
                ],
                dxf_name="m08_foot_pedal_floor_base",
            )
        )
        # Floor anchor tie connecting pedal heel base cleanly to lower_frame_floor_tie_front
        pedal_tie_n = "foot_pedal_frame_anchor_strap"
        parts.append(
            PartNode(
                name=pedal_tie_n,
                shape=cq.Workplane("XY").box(56.0, 26.0, 8.0).val(),
                location=make_location((pedal_hinge_x + 48.0, -(ly + 18.0), foot_h + 16.4)),
                category="fabricated-study",
                material="steel",
                description="Anchor strap tying foot-pedal base cleanly to front floor tie rail",
                color=(0.34, 0.38, 0.44),
                subsystem="mechanisms",
            )
        )
        # Drop cleat from strap down onto pedal base top (Z=14.2..24.2)
        pedal_tie_drop_n = "foot_pedal_anchor_riser"
        parts.append(
            PartNode(
                name=pedal_tie_drop_n,
                shape=cq.Workplane("XY").box(56.0, 14.0, 10.0).val(),
                location=make_location((pedal_hinge_x + 48.0, pedal_hinge_y + 41.0, 19.2)),
                category="fabricated-study",
                material="steel",
                description="Pedal base rear anchor riser mating with frame anchor strap",
                color=(0.34, 0.38, 0.44),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(pedal_tie_n, floor_tie_n, "mating"))
        contacts.append(ContactRule(pedal_tie_n, pedal_tie_drop_n, "mating"))
        contacts.append(ContactRule(pedal_tie_drop_n, pedal_base_n, "mating"))

        # Twin bored floor-base clevis ears + steel hinge pin pivoting foot_pedal_pad directly on base!
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            pcn = f"foot_pedal_base_clevis_{side}"
            parts.append(
                PartNode(
                    name=pcn,
                    shape=bored_block(26.0, 10.0, 28.0, 8.5, bore_axis="y", bore_offset=(0.0, 3.8)),
                    location=make_location((pedal_hinge_x, pedal_hinge_y + sy * 36.0, 28.2)),
                    category="fabricated-study",
                    material="steel",
                    description=f"Foot pedal floor heel clevis ear ({side})",
                    color=(0.34, 0.38, 0.44),
                    subsystem="mechanisms",
                )
            )
            contacts.append(ContactRule(pcn, pedal_base_n, "mating"))

        pedal_pin_n = "foot_pedal_hinge_pin"
        parts.append(
            PartNode(
                name=pedal_pin_n,
                shape=cylinder_along(90.0, 4.0, axis="y"),
                location=make_location((pedal_hinge_x, pedal_hinge_y, pedal_hinge_z)),
                category="stock",
                material="steel",
                description="8 mm foot pedal heel hinge pin",
                color=(0.72, 0.76, 0.80),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(pedal_pin_n, "foot_pedal_base_clevis_front", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pedal_pin_n, "foot_pedal_base_clevis_rear", "sliding", min_clearance_mm=0.2))

        pedal_tilt_deg = 12.0 * (1.0 - max(0.0, min(1.0, pedal_frac)))  # +12 deg toe-up at rest -> 0 deg flat depressed
        pedal_poly = [(-10.0, -7.0), (118.0, -7.0), (118.0, 7.0), (-10.0, 7.0)]
        pedal_n = "foot_pedal_pad"
        parts.append(
            PartNode(
                name=pedal_n,
                shape=extruded_polygon(pedal_poly, 58.0, plane="XZ", centered=True, holes_2d=[(0.0, 0.0, 8.5)]),
                location=make_location((pedal_hinge_x, pedal_hinge_y, pedal_hinge_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=-pedal_tilt_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hinged non-slip mechanical foot pedal actuating 4-bar crank pin A",
                moving=True,
                color=(0.34, 0.40, 0.48),
                subsystem="mechanisms",
                dxf_profile_2d=pedal_poly,
                dxf_holes_2d=[(0.0, 0.0, 8.5), (96.0, 0.0, 6.4)],
                dxf_name="m08_foot_pedal_pad",
            )
        )
        contacts.append(ContactRule(pedal_n, pedal_pin_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pedal_n, "foot_pedal_base_clevis_front", "mating"))
        contacts.append(ContactRule(pedal_n, "foot_pedal_base_clevis_rear", "mating"))

        # Mechanical pull-rod with machined clevis yoke rod-ends coupling hinged foot pedal toe to crank pin A!
        # Placed cleanly at Y = -333.5 (depth 12.6 -> [-339.8, -327.2], >= 2.7 mm clear of pushrod plane!)
        prad = math.radians(pedal_tilt_deg)
        y_pull = fb_oy - 29.5
        pedal_loc = make_location(
            (pedal_hinge_x, pedal_hinge_y, pedal_hinge_z),
            rot_axis=(0.0, 1.0, 0.0),
            rot_deg=-pedal_tilt_deg,
        )
        toe_lug_n = "foot_pedal_toe_clevis_lug"
        parts.append(
            PartNode(
                name=toe_lug_n,
                shape=bored_block(18.0, 5.2, 16.0, 6.4, bore_axis="y", bore_offset=(0.0, 2.0)),
                location=compose_locations(pedal_loc, make_location((96.0, y_pull - pedal_hinge_y, 15.2))),
                category="fabricated-study",
                material="steel",
                description="Pedal toe clevis lug welded to hinged foot pedal pad",
                moving=True,
                color=(0.34, 0.38, 0.44),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(toe_lug_n, pedal_n, "mating"))

        lug_pin_x = pedal_hinge_x + 96.0 * math.cos(prad) - 17.2 * math.sin(prad)
        lug_pin_z = pedal_hinge_z + 96.0 * math.sin(prad) + 17.2 * math.cos(prad)
        toe_pin_n = "foot_pedal_toe_clevis_pin"
        parts.append(
            PartNode(
                name=toe_pin_n,
                shape=cylinder_along(15.0, 3.0, axis="y"),
                location=make_location((lug_pin_x, y_pull, lug_pin_z)),
                category="stock",
                material="steel",
                description="6 mm steel clevis pivot pin coupling foot pedal toe lug to pull-rod clevis",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(toe_pin_n, toe_lug_n, "sliding", min_clearance_mm=0.2))

        ax_w = fb_ox + fb_pose.a_xy[0]
        az_w = link_rail_z + fb_pose.a_xy[1]
        pin_a_ext_n = "pedal_4bar_pin_a_clevis_boss"
        parts.append(
            PartNode(
                name=pin_a_ext_n,
                shape=cylinder_along(16.8, 4.0, axis="y"),
                location=make_location((ax_w, fb_oy - 27.1, az_w)),
                category="stock",
                material="steel",
                description="Crank pin A front clevis extension engaging foot-pedal pull-rod clevis",
                moving=True,
                color=(0.70, 0.74, 0.78),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(pin_a_ext_n, "pedal_4bar_pin_a", "mating"))
        contacts.append(ContactRule(pin_a_ext_n, "pedal_4bar_crank_link", "mating"))

        dx_p = ax_w - lug_pin_x
        dz_p = az_w - lug_pin_z
        dist_p = max(40.0, math.hypot(dx_p, dz_p))
        ux_p, uz_p = dx_p / dist_p, dz_p / dist_p
        rod_ang_y = math.degrees(math.atan2(dx_p, dz_p))

        pull_clev_lo = "foot_pedal_pull_rod_clevis_lower"
        parts.append(
            PartNode(
                name=pull_clev_lo,
                shape=clevis_yoke(14.0, 12.6, 22.0, slot_y_mm=6.0, pin_dia_mm=6.4, slot_depth_z_mm=12.5, pin_z_offset_mm=5.5),
                location=make_location(
                    (lug_pin_x + 5.5 * ux_p, y_pull, lug_pin_z + 5.5 * uz_p),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=rod_ang_y + 180.0,
                ),
                category="fabricated-study",
                material="steel",
                description="Machined forked clevis rod-end on lower end of foot-pedal pull-rod",
                moving=True,
                color=(0.46, 0.52, 0.58),
                subsystem="mechanisms",
            )
        )
        pull_clev_hi = "foot_pedal_pull_rod_clevis_upper"
        parts.append(
            PartNode(
                name=pull_clev_hi,
                shape=clevis_yoke(15.0, 12.6, 22.0, slot_y_mm=5.2, pin_dia_mm=8.5, slot_depth_z_mm=12.5, pin_z_offset_mm=5.5),
                location=make_location(
                    (ax_w - 5.5 * ux_p, y_pull, az_w - 5.5 * uz_p),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=rod_ang_y,
                ),
                category="fabricated-study",
                material="steel",
                description="Machined forked clevis rod-end on upper end of foot-pedal pull-rod at crank pin A",
                moving=True,
                color=(0.46, 0.52, 0.58),
                subsystem="mechanisms",
            )
        )
        pull_rod_n = "foot_pedal_pull_rod"
        parts.append(
            PartNode(
                name=pull_rod_n,
                shape=cylinder_along(max(40.0, dist_p - 33.4), 3.5, axis="z"),
                location=make_location(
                    (0.5 * (lug_pin_x + ax_w), y_pull, 0.5 * (lug_pin_z + az_w)),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=rod_ang_y,
                ),
                category="stock",
                material="steel",
                description="7 mm steel pull-rod threaded between machined clevis rod-ends",
                moving=True,
                color=(0.68, 0.72, 0.76),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(pull_clev_lo, toe_pin_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pull_clev_lo, toe_lug_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pull_clev_hi, pin_a_ext_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pull_rod_n, pull_clev_lo, "mating"))
        contacts.append(ContactRule(pull_rod_n, pull_clev_hi, "mating"))

        # Soft contoured under-thigh pelvic tilt bolster with circular heel relief clearing conveyor belt across full tilt
        thigh_tilt = p.thigh_tilt_max_deg * max(0.0, min(1.0, pedal_frac))
        tb_poly = [(0.0, -9.5), (120.0, -9.5), (112.0, 18.5), (4.0, 24.5), (-8.5, 4.0), (-6.5, -5.5)]
        tb_n = "mechanical_thigh_tilt_bolster"
        parts.append(
            PartNode(
                name=tb_n,
                shape=extruded_polygon(tb_poly, p.belt_width_mm - 46.0, plane="XZ", centered=True, holes_2d=[(0.0, 0.0, 10.6)]),
                location=make_location((bolster_piv_x, 0.0, bolster_piv_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=-thigh_tilt),
                category="elastomer-study",
                material="pu_foam",
                description=f"Spring-limited soft under-thigh pelvic tilt bolster (replaces floating ClampPad; tilt={thigh_tilt:.1f} deg)",
                moving=True,
                color=(0.56, 0.78, 0.86),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(tb_n, belt_n, "mating"))

        # Steel bolster pivot shaft spanning rear containment rail -> bolster -> front rail -> external bell-crank lever!
        lever_y = fb_oy - 14.5  # Strictly >= 2.3 mm clear of pin_b, coupler, and pull-rod clevis (-318.5 at nominal)
        bsh_y0 = lever_y - 6.0
        bsh_y1 = rail_y + rail_t / 2.0 + 4.0
        bsh_n = "bolster_pivot_shaft"
        parts.append(
            PartNode(
                name=bsh_n,
                shape=cylinder_along(bsh_y1 - bsh_y0, 5.0, axis="y"),
                location=make_location((bolster_piv_x, 0.5 * (bsh_y0 + bsh_y1), bolster_piv_z)),
                category="stock",
                material="steel",
                description="10 mm steel bolster actuation shaft journaled through both containment rails",
                moving=True,
                color=(0.72, 0.76, 0.80),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(bsh_n, tb_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(bsh_n, "containment_rail_front", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(bsh_n, "containment_rail_rear", "sliding", min_clearance_mm=0.2))

        # External bell-crank actuation lever on front end of bolster shaft (Y = -314.0, thickness 6 -> [-317, -311])
        lever_len = 52.0
        lever_poly = dogbone_link_profile(lever_len, 10.0, 7.0)
        lever_holes = [(0.0, 0.0, 10.5), (lever_len, 0.0, 6.5)]
        lever_n = "bolster_actuation_bell_crank"
        parts.append(
            PartNode(
                name=lever_n,
                shape=extruded_polygon(lever_poly, 6.0, plane="XZ", centered=True, holes_2d=lever_holes),
                location=make_location((bolster_piv_x, lever_y, bolster_piv_z), rot_axis=(0.0, 1.0, 0.0), rot_deg=-(180.0 + thigh_tilt)),
                category="fabricated-study",
                material="aluminum_6061",
                description="External bell-crank lever converting 4-bar pushrod lift into bolster pelvic tilt",
                moving=True,
                color=(0.24, 0.62, 0.56),
                subsystem="mechanisms",
                printable=True,
                dxf_profile_2d=lever_poly,
                dxf_holes_2d=lever_holes,
                dxf_name="m08_bolster_bell_crank",
            )
        )
        contacts.append(ContactRule(lever_n, bsh_n, "sliding", min_clearance_mm=0.2))

        # Joint B front extension boss carrying pushrod cleanly in front of pin_b (-310.2) to lever_y = -318.5!
        bx_w = fb_ox + fb_pose.b_xy[0]
        bz_w = link_rail_z + fb_pose.b_xy[1]
        pin_b_ext_n = "pedal_4bar_pin_b_clevis_boss"
        parts.append(
            PartNode(
                name=pin_b_ext_n,
                shape=cylinder_along(14.1, 4.0, axis="y"),
                location=make_location((bx_w, fb_oy - 13.45, bz_w)),
                category="stock",
                material="steel",
                description="Rocker joint B front clevis extension carrying vertical bolster pushrod",
                moving=True,
                color=(0.70, 0.74, 0.78),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(pin_b_ext_n, "pedal_4bar_pin_b", "mating"))
        contacts.append(ContactRule(pin_b_ext_n, "pedal_4bar_coupler_link", "mating"))

        # Physical vertical pushrod with machined forked clevis rod-ends & bell-crank clevis pin!
        lrad = math.radians(180.0 + thigh_tilt)
        ltip_x = bolster_piv_x + lever_len * math.cos(lrad)
        ltip_z = bolster_piv_z + lever_len * math.sin(lrad)

        bc_pin_n = "bolster_bell_crank_clevis_pin"
        parts.append(
            PartNode(
                name=bc_pin_n,
                shape=cylinder_along(14.0, 3.0, axis="y"),
                location=make_location((ltip_x, lever_y, ltip_z)),
                category="stock",
                material="steel",
                description="6 mm steel clevis pivot pin joining bolster bell-crank tip to pushrod upper clevis",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(bc_pin_n, lever_n, "sliding", min_clearance_mm=0.2))

        dx_r = ltip_x - bx_w
        dz_r = ltip_z - bz_w
        dist_r = max(60.0, math.hypot(dx_r, dz_r))
        ux_r, uz_r = dx_r / dist_r, dz_r / dist_r
        push_ang_y = math.degrees(math.atan2(dx_r, dz_r))

        push_clev_lo = "rocker_pushrod_clevis_lower"
        parts.append(
            PartNode(
                name=push_clev_lo,
                shape=clevis_yoke(15.0, 12.0, 22.0, slot_y_mm=5.0, pin_dia_mm=8.5, slot_depth_z_mm=12.5, pin_z_offset_mm=5.5),
                location=make_location(
                    (bx_w + 5.5 * ux_r, lever_y, bz_w + 5.5 * uz_r),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=push_ang_y + 180.0,
                ),
                category="fabricated-study",
                material="steel",
                description="Machined forked clevis rod-end on lower end of bolster pushrod at rocker pin B",
                moving=True,
                color=(0.46, 0.52, 0.58),
                subsystem="mechanisms",
            )
        )
        # Upper clevis slot bottom sits 12.5 mm below pin center, cleanly clearing R=10 mm bell-crank tip across full tilt!
        push_clev_hi = "rocker_pushrod_clevis_upper"
        parts.append(
            PartNode(
                name=push_clev_hi,
                shape=clevis_yoke(14.5, 12.0, 28.0, slot_y_mm=6.8, pin_dia_mm=6.4, slot_depth_z_mm=19.0, pin_z_offset_mm=7.5),
                location=make_location(
                    (ltip_x - 7.5 * ux_r, lever_y, ltip_z - 7.5 * uz_r),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=push_ang_y,
                ),
                category="fabricated-study",
                material="steel",
                description="Machined forked clevis rod-end straddling bolster bell-crank tip",
                moving=True,
                color=(0.46, 0.52, 0.58),
                subsystem="mechanisms",
            )
        )
        rod_p0_x, rod_p0_z = bx_w + 16.7 * ux_r, bz_w + 16.7 * uz_r
        rod_p1_x, rod_p1_z = ltip_x - 21.7 * ux_r, ltip_z - 21.7 * uz_r
        pushrod_n = "rocker_to_bolster_pushrod"
        parts.append(
            PartNode(
                name=pushrod_n,
                shape=cylinder_along(max(60.0, dist_r - 38.4), 3.5, axis="z"),
                location=make_location(
                    (0.5 * (rod_p0_x + rod_p1_x), lever_y, 0.5 * (rod_p0_z + rod_p1_z)),
                    rot_axis=(0.0, 1.0, 0.0),
                    rot_deg=push_ang_y,
                ),
                category="stock",
                material="steel",
                description="7 mm steel pushrod threaded between rocker pin B and bell-crank clevis rod-ends",
                moving=True,
                color=(0.68, 0.72, 0.76),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(push_clev_lo, pin_b_ext_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(push_clev_hi, bc_pin_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(push_clev_hi, lever_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(pushrod_n, push_clev_lo, "mating"))
        contacts.append(ContactRule(pushrod_n, push_clev_hi, "mating"))

        # --- 6. Floor-Grounded Under-Table Sealed Waste Bin + Mechanical Cam Chute Interlock ---
        shelf_n = "waste_bin_lower_shelf"
        parts.append(
            PartNode(
                name=shelf_n,
                shape=cq.Workplane("XY").box(250.0, 250.0, 14.0).val(),
                location=make_location((-235.0, 20.0, 7.0)),
                category="fabricated-study",
                material="birch_ply",
                description="Floor-grounded under-table waste bin base plinth",
                color=(0.76, 0.66, 0.52),
                subsystem="peel_and_waste_bagger",
            )
        )
        # Clean non-overlapping locator rail tying waste plinth (-105.0) to front floor tie rail (-243.0)
        waste_tie_n = "waste_shelf_floor_tie"
        parts.append(
            PartNode(
                name=waste_tie_n,
                shape=cq.Workplane("XY").box(48.0, 137.4, 10.0).val(),
                location=make_location((-235.0, -174.0, 19.2)),
                category="stock",
                material="birch_ply",
                description="Locator rail anchoring waste bin base plinth to front floor tie rail",
                color=(0.76, 0.66, 0.52),
                subsystem="peel_and_waste_bagger",
            )
        )
        contacts.append(ContactRule(waste_tie_n, shelf_n, "mating"))
        contacts.append(ContactRule(waste_tie_n, floor_tie_n, "mating"))

        waste_parts, waste_contacts = build_peel_and_waste_bagger(
            prefix="under_waste",
            origin=make_location((-235.0, 20.0, 344.0)),
            peel_angle_deg=0.0,
            flap_open_deg=35.0 if pose.get("interlock_open", 0.0) > 0.5 else 0.0,
            include_bin=True,
            bin_height_mm=330.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(waste_parts)
        contacts.extend(waste_contacts)
        contacts.append(ContactRule("under_waste_sealed_waste_pail", shelf_n, "mating"))

        # Mechanical cam interlock latch seated FLUSH on chute right wall (-160.0), bolt oriented INWARD!
        lock_parts, lock_contacts = build_bay_interlock_latch(
            prefix="chute_cam_interlock",
            origin=make_location((-143.8, 20.0, 322.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=180.0),
            engaged=(pose.get("interlock_open", 0.0) <= 0.5),
            moving=False,
        )
        # Shift bolt so when engaged it abuts chute wall cleanly (0.4 mm) without penetrating solid wall
        for lp in lock_parts:
            if lp.name == "chute_cam_interlock_cam_latch_bolt":
                engaged_now = pose.get("interlock_open", 0.0) <= 0.5
                bx_bolt = -141.6 if engaged_now else -128.0
                lp.location = make_location((bx_bolt, 20.0, 322.0))
        parts.extend(lock_parts)
        contacts.extend(lock_contacts)
        contacts.append(ContactRule("chute_cam_interlock_keeper_block", "under_waste_drop_chute_throat", "mating"))
        contacts.append(ContactRule("chute_cam_interlock_cam_latch_bolt", "under_waste_drop_chute_throat", "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={
                "four_bar_pose": {
                    "theta2_deg": fb_pose.theta2_deg,
                    "theta4_deg": fb_pose.theta4_deg,
                    "transmission_angle_deg": fb_pose.transmission_angle_deg,
                }
            },
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M08Params)
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=0,
            manual_dof=3,
            joints=[
                {"name": "foot_pedal_crank", "type": "hinge", "axis": [0, 1, 0], "range_deg": [params.pedal_theta2_start_deg, params.pedal_theta2_end_deg]},
                {"name": "thigh_tilt_bolster", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, params.thigh_tilt_max_deg]},
                {"name": "hand_crank_roller", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, 360.0]},
            ],
            actuators=[],
            passive_safety_features=[
                "zero_motors_zero_electronics",
                "grashof_4bar_linkage_transmission_ge_40deg",
                "one_way_ratchet_pawl_prevents_soiled_backfeed",
                "mechanical_cam_waste_chute_interlock",
                "spring_limited_soft_thigh_bolster_replaces_overhead_clamp",
            ],
            overhead_moving_mass_kg=0.0,
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
