"""Flagship M01: Full Normalized 3-DOF Gantry Changer (separate from preserved
``cad-studies/m01-gantry`` 21-solid 1-DOF pilot).

Key upgrades over the oversized 3.29 m Blender concept & 1-DOF pilot:
- Normalized realistic footprint (~1,469 x 643 x 1,687 mm including side magazine/waste chute,
  pad top at 900 mm, <= 760 mm residential doorway depth with rear ASTM-F2057 anti-tip brackets
  and left-end doorway tilt-and-roll wheels)
- Base-driven CoreXY/Cartesian motors anchored in lower cabinet (minimizing
  overhead moving mass)
- 3-DOF moving X-Y bridge + spring-retracted Z-plunge mast with pinch-guard
  accordion bellows shroud and mechanical travel hard stops
- Calibrated magnetic breakaway tool collar (nominal 12 N assumption) carrying
  continuous wipe-web cassette, warm-mist/air-knife manifold, and dual-mode
  diaper tab-handling effector (``standard_tabbed`` vs ``indexed_cassette``)
- Side supply magazine, sealed twist-bagger waste chute, operator display mast,
  and analytical Euler-Bernoulli bridge rail deflection verification.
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
    estimate_assembly_masses,
    make_location,
)
from diaper_machines.subsystems import (
    build_bellows_shroud,
    build_changing_bed,
    build_diaper_magazine,
    build_magnetic_breakaway_collar,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_spring_retract_stop,
    build_wash_dry_manifold,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    cylinder_along,
    flanged_motor_mount,
    hollow_tube,
    pocket_grid_2d as _pocket_grid_2d,
    pocketed_plate,
    rect_2d as _rect_2d,
    rounded_plate,
    rounded_rect_2d as _rounded_rect_2d,
    timing_pulley,
)


class M01Params(BaseMachineParams):
    cabinet_width_mm: float = Field(default=1040.0, ge=880.0, le=1350.0)
    cabinet_depth_mm: float = Field(default=620.0, ge=540.0, le=780.0)
    deck_height_mm: float = Field(default=860.0, ge=780.0, le=950.0)
    gantry_height_mm: float = Field(default=1540.0, ge=1400.0, le=1750.0)
    frame_tube_mm: float = Field(default=35.0, ge=25.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    pad_length_mm: float = Field(default=820.0, ge=760.0, le=960.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=540.0)
    bridge_rail_dia_mm: float = Field(default=16.0, ge=12.0, le=24.0)
    bridge_rail_spacing_y_mm: float = Field(default=110.0, ge=80.0, le=180.0)
    y_rail_spacing_x_mm: float = Field(default=960.0, ge=820.0, le=1260.0)
    rail_radial_clearance_mm: float = Field(default=0.25, ge=0.1, le=0.6)
    x_work_min_mm: float = Field(default=110.0, ge=-350.0, le=300.0)
    x_work_max_mm: float = Field(default=270.0, ge=80.0, le=420.0)
    y_travel_mm: float = Field(default=90.0, ge=0.0, le=220.0)
    z_plunge_max_mm: float = Field(default=110.0, ge=20.0, le=220.0)
    breakaway_force_ceiling_n: float = Field(default=12.0, ge=6.0, le=18.0)

    @model_validator(mode="after")
    def check_m01_layout(self) -> "M01Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if self.x_work_max_mm < self.x_work_min_mm:
            raise ValueError("x_work_max_mm must be >= x_work_min_mm")
        if self.gantry_height_mm - self.deck_height_mm < 560.0:
            raise ValueError("gantry_height_mm must leave >= 560 mm vertical headroom above deck")
        return self


class M01GantryFullBuilder:
    machine_id = "m01"
    display_name = "M01 Full Normalized 3-DOF Gantry Changer"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M01Params:
        return M01Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M01Params:
        cfg_path = root / "configs" / "m01.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M01Params.model_validate(data)

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M01Params)
        x_park = params.x_work_max_mm
        x_mid = 0.5 * (params.x_work_min_mm + params.x_work_max_mm)
        y_half = params.y_travel_mm / 2.0
        z_act = params.z_plunge_max_mm
        return [
            MotionPhase(
                name="load",
                start_pose={"x_mm": x_park, "y_mm": 0.0, "z_plunge_mm": 0.0},
                end_pose={"x_mm": x_mid, "y_mm": -y_half * 0.5, "z_plunge_mm": 0.0},
                description="Park toolhead away from occupant, then position over perineal service zone",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"x_mm": x_mid, "y_mm": -y_half * 0.5, "z_plunge_mm": 0.0},
                end_pose={"x_mm": x_mid, "y_mm": y_half * 0.5, "z_plunge_mm": z_act * 0.85},
                description="Lower magnetic-breakaway toolhead and sweep compliant tab-peel pass",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"x_mm": x_mid, "y_mm": y_half * 0.5, "z_plunge_mm": z_act * 0.85},
                end_pose={"x_mm": params.x_work_min_mm, "y_mm": -y_half * 0.5, "z_plunge_mm": z_act},
                description="Execute warm-mist, continuous wipe-web roller, and laminar air-knife drying sweep",
            ),
            MotionPhase(
                name="apply",
                start_pose={"x_mm": params.x_work_min_mm, "y_mm": -y_half * 0.5, "z_plunge_mm": z_act},
                end_pose={"x_mm": x_mid, "y_mm": 0.0, "z_plunge_mm": z_act * 0.9},
                description="Position and press pre-spread diaper tabs inside perineal workzone",
            ),
            MotionPhase(
                name="retract_stow",
                start_pose={"x_mm": x_mid, "y_mm": 0.0, "z_plunge_mm": z_act * 0.9},
                end_pose={"x_mm": x_park, "y_mm": 0.0, "z_plunge_mm": 0.0},
                description="Spring-assist upward Z retract and park toolhead at right-side home stop",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M01Params)
        bed_origin = make_location((0.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=95.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M01Params)
        # Analytical Euler-Bernoulli deflection of twin hardened steel bridge rails
        span_mm = params.y_rail_spacing_x_mm - 40.0
        e_mpa = 200_000.0
        i_single = math.pi * (params.bridge_rail_dia_mm**4) / 64.0
        i_twin = 2.0 * i_single
        moving_head_mass_kg = 3.2 if params.diaper_mode == "standard_tabbed" else 2.6
        load_n = moving_head_mass_kg * 9.81
        delta_max_mm = (load_n * (span_mm**3)) / (48.0 * e_mpa * i_twin)
        # Max bending stress at midspan M = F*L/4, sigma = M * (d/2) / I_twin
        max_moment_nmm = load_n * span_mm / 4.0
        max_bending_stress_mpa = max_moment_nmm * (params.bridge_rail_dia_mm / 2.0) / i_twin

        # Check X carriage travel envelope inside bridge uprights
        half_span = params.y_rail_spacing_x_mm / 2.0 - 45.0
        carriage_half_x = 92.0
        x_left_reserve = (params.x_work_min_mm - carriage_half_x) - (-half_span)
        x_right_reserve = half_span - (params.x_work_max_mm + carriage_half_x)

        failures: list[dict[str, Any]] = []
        if delta_max_mm > 0.5:
            failures.append(
                {
                    "check": "m01_bridge_beam_deflection",
                    "delta_max_mm": round(delta_max_mm, 5),
                    "limit_mm": 0.5,
                }
            )
        if min(x_left_reserve, x_right_reserve) < params.minimum_clearance_mm:
            failures.append(
                {
                    "check": "m01_x_travel_envelope",
                    "x_left_reserve_mm": round(x_left_reserve, 4),
                    "x_right_reserve_mm": round(x_right_reserve, 4),
                    "required_mm": params.minimum_clearance_mm,
                }
            )

        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "bridge_span_mm": round(span_mm, 2),
            "moving_toolhead_mass_kg": moving_head_mass_kg,
            "euler_bernoulli_deflection_mm": round(delta_max_mm, 5),
            "max_deflection_limit_mm": 0.5,
            "max_rail_bending_stress_mpa": round(max_bending_stress_mpa, 3),
            "x_reserve_mm": {"left": round(x_left_reserve, 3), "right": round(x_right_reserve, 3)},
            "breakaway_force_ceiling_n": params.breakaway_force_ceiling_n,
            "power_loss_retraction_direction": "upward_spring_retract_z_mast",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M01Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        w, d, h = p.cabinet_width_mm, p.cabinet_depth_mm, p.deck_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        subdeck_t = 12.0
        post_h = h - foot_h - subdeck_t

        # --- 1. Lower Cabinet Base + Base-Driven CoreXY Motors (Z = 0 .. 860 mm) ---
        px = w / 2.0 - f / 2.0
        py = d / 2.0 - f / 2.0
        for sx_name, sx in (("left", -1.0), ("right", 1.0)):
            for sy_name, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"foot_{sx_name}_{sy_name}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 28.0, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Leveling foot ({sx_name}_{sy_name})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="cabinet_base",
                    )
                )
                pn = f"base_post_{sx_name}_{sy_name}"
                parts.append(
                    PartNode(
                        name=pn,
                        shape=hollow_tube(post_h, f, wall, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h + post_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Cabinet base post ({sx_name}_{sy_name})",
                        color=(0.52, 0.56, 0.60),
                        subsystem="cabinet_base",
                    )
                )
                contacts.append(ContactRule(fn, pn, "mating"))

        for level, z_c in (("bottom", foot_h + f / 2.0), ("top", h - subdeck_t - f / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                bn = f"base_beam_{level}_long_{side}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                        location=make_location((0.0, sy * py, z_c)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Cabinet {level} longitudinal tube ({side})",
                        color=(0.52, 0.56, 0.60),
                        subsystem="cabinet_base",
                    )
                )
                contacts.append(ContactRule(bn, f"base_post_left_{side}", "mating"))
                contacts.append(ContactRule(bn, f"base_post_right_{side}", "mating"))
            for side, sx in (("left", -1.0), ("right", 1.0)):
                cn = f"base_beam_{level}_cross_{side}"
                parts.append(
                    PartNode(
                        name=cn,
                        shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                        location=make_location((sx * px, 0.0, z_c)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Cabinet {level} cross tube ({side})",
                        color=(0.52, 0.56, 0.60),
                        subsystem="cabinet_base",
                    )
                )
                contacts.append(ContactRule(cn, f"base_post_{side}_front", "mating"))
                contacts.append(ContactRule(cn, f"base_post_{side}_rear", "mating"))

        # Rear ASTM-F2057 wall anti-tip tether brackets & left-end recessed tilt-and-roll nursery transport wheels
        # (Left-end wheels allow lengthwise rolling through 760 mm interior doorways with <= 654 mm Y-depth!)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            at_n = f"wall_antitip_bracket_{side}"
            parts.append(
                PartNode(
                    name=at_n,
                    shape=box_solid(30.0, 12.0, 48.0),
                    location=make_location((sx * px, d / 2.0 + 6.2, h - 55.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Rear ASTM-F2057-style home nursery wall anti-tip tether bracket ({side})",
                    color=(0.40, 0.44, 0.50),
                    subsystem="cabinet_base",
                    dxf_profile_2d=_rect_2d(30.0, 48.0),
                    dxf_holes_2d=[(0.0, -14.0, 6.5), (0.0, 14.0, 6.5)],
                    dxf_name=f"m01_wall_antitip_bracket_{side}",
                )
            )
            contacts.append(ContactRule(at_n, f"base_post_{side}_rear", "mating"))

        for side_y, sy in (("front", -1.0), ("rear", 1.0)):
            wb_n = f"transport_wheel_bracket_{side_y}"
            parts.append(
                PartNode(
                    name=wb_n,
                    shape=box_solid(12.0, 24.0, 36.0),
                    location=make_location((-w / 2.0 - 6.2, sy * py, foot_h + 20.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Left-end tilt-and-roll nursery transport wheel mounting plate ({side_y})",
                    color=(0.44, 0.48, 0.54),
                    subsystem="cabinet_base",
                    dxf_profile_2d=_rect_2d(24.0, 36.0),
                    dxf_holes_2d=[(0.0, 10.0, 6.5), (0.0, -9.0, 8.2)],
                    dxf_name=f"m01_transport_wheel_bracket_{side_y}",
                )
            )
            tw_n = f"transport_wheel_{side_y}"
            parts.append(
                PartNode(
                    name=tw_n,
                    shape=cylinder_along(16.0, 18.0, axis="y"),
                    location=make_location((-w / 2.0 - 31.0, sy * py, 20.5)),
                    category="cots-hardware",
                    material="pom_acetal",
                    description=f"Recessed left-end tilt-and-roll doorway transport wheel ({side_y}, 2.5 mm floor clearance at rest)",
                    color=(0.24, 0.27, 0.30),
                    subsystem="cabinet_base",
                )
            )
            contacts.append(ContactRule(wb_n, f"base_post_left_{side_y}", "mating"))
            contacts.append(ContactRule(tw_n, wb_n, "mating"))

        # Full structural cabinet top sub-deck supporting both changing bed & all 4 gantry uprights
        subdeck_n = "cabinet_top_subdeck"
        parts.append(
            PartNode(
                name=subdeck_n,
                shape=pocketed_plate(w, d, subdeck_t, corner_r_mm=10.0, rim_mm=42.0, skin_t_mm=4.0, n_x=3, n_y=2, rib_mm=18.0),
                location=make_location((0.0, 0.0, h - subdeck_t / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Pocketed lightweight cabinet structural top sub-deck anchoring bed and overhead gantry uprights",
                color=(0.74, 0.78, 0.82),
                subsystem="cabinet_base",
                dxf_profile_2d=_rounded_rect_2d(w, d, 10.0),
                dxf_cutouts_2d=_pocket_grid_2d(w, d, rim=42.0, rib=18.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (w / 2.0 - 21.0), sy * (d / 2.0 - 21.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m01_cabinet_top_subdeck",
            )
        )
        for bn in ("base_beam_top_long_front", "base_beam_top_long_rear", "base_beam_top_cross_left", "base_beam_top_cross_right"):
            contacts.append(ContactRule(subdeck_n, bn, "mating"))
        for pn in ("base_post_left_front", "base_post_left_rear", "base_post_right_front", "base_post_right_rear"):
            contacts.append(ContactRule(subdeck_n, pn, "mating"))

        # Lower cabinet structural base shelf seated directly atop bottom beams (supports CoreXY motors!)
        ls_w = w - 2.0 * f - 2.0
        ls_d = d - 2.0 * f + 24.0
        lower_shelf_n = "cabinet_lower_motor_shelf"
        parts.append(
            PartNode(
                name=lower_shelf_n,
                shape=pocketed_plate(ls_w, ls_d, 6.0, corner_r_mm=8.0, rim_mm=36.0, skin_t_mm=2.5, n_x=3, n_y=2, rib_mm=16.0),
                location=make_location((0.0, 0.0, foot_h + f + 3.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Ribbed lower cabinet motor mounting deck seated on bottom frame beams",
                color=(0.70, 0.74, 0.78),
                subsystem="cabinet_base",
                dxf_profile_2d=_rounded_rect_2d(ls_w, ls_d, 8.0),
                dxf_cutouts_2d=_pocket_grid_2d(ls_w, ls_d, rim=36.0, rib=16.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (ls_w / 2.0 - 18.0), sy * (ls_d / 2.0 - 18.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ]
                + [
                    (mx + dx, 140.0 + dy, 5.5)
                    for mx in (-240.0, 240.0)
                    for dx in (-23.57, 23.57)
                    for dy in (-23.57, 23.57)
                ],
                dxf_name="m01_cabinet_lower_motor_shelf",
            )
        )
        contacts.append(ContactRule(lower_shelf_n, "base_beam_bottom_long_front", "mating"))
        contacts.append(ContactRule(lower_shelf_n, "base_beam_bottom_long_rear", "mating"))

        # Recessed cabinet front panels seated flush (0.2 mm) on front cabinet frame
        cab_h = post_h - 2.0 * f - 6.0
        cab_z = foot_h + f + cab_h / 2.0 + 3.0
        door_w = w / 2.0 - f - 10.0
        for side, sx in (("left", -1.0), ("right", 1.0)):
            fp = f"cabinet_front_door_{side}"
            parts.append(
                PartNode(
                    name=fp,
                    shape=rounded_plate(door_w, 5.0, cab_h, corner_r_mm=6.0),
                    location=make_location((sx * (w / 4.0 - 4.0), -(py + f / 2.0 + 2.7), cab_z)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Cabinet front access door ({side})",
                    color=(0.86, 0.88, 0.90),
                    subsystem="cabinet_base",
                    dxf_profile_2d=_rounded_rect_2d(door_w, cab_h, 6.0),
                    dxf_holes_2d=[
                        (hx * (door_w / 2.0 - 20.0), hy * (cab_h / 2.0 - 28.0), 5.5)
                        for hx in (-1.0, 1.0)
                        for hy in (-1.0, 1.0)
                    ],
                    dxf_name=f"m01_cabinet_front_door_{side}",
                )
            )
            contacts.append(ContactRule(fp, f"base_post_{side}_front", "mating"))
            contacts.append(ContactRule(fp, "base_beam_bottom_long_front", "mating"))
            contacts.append(ContactRule(fp, "base_beam_top_long_front", "mating"))

        # Base-anchored CoreXY drive motors bolted directly atop lower motor shelf (keeps actuator weight in base!)
        motor_base_z = foot_h + f + 6.4
        for idx, (mname, mx) in enumerate((("corexy_motor_a", -240.0), ("corexy_motor_b", 240.0))):
            parts.append(
                PartNode(
                    name=mname,
                    shape=flanged_motor_mount(57.0, 64.0, 8.0, 22.0, axis="z"),
                    location=make_location((mx, 140.0, motor_base_z + 70.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Base-mounted NEMA-23 CoreXY drive motor #{idx + 1} (bolted to lower shelf)",
                    color=(0.24, 0.28, 0.34),
                    subsystem="cabinet_base",
                )
            )
            contacts.append(ContactRule(mname, lower_shelf_n, "mating"))
            pul_n = f"{mname}_pulley"
            parts.append(
                PartNode(
                    name=pul_n,
                    shape=timing_pulley(28.0, 14.0, 8.2, axis="z"),
                    location=make_location((mx, 140.0, motor_base_z + 82.0)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Flanged GT2 CoreXY drive timing pulley #{idx + 1}",
                    color=(0.76, 0.80, 0.84),
                    subsystem="cabinet_base",
                )
            )
            contacts.append(ContactRule(pul_n, mname, "sliding", min_clearance_mm=0.05))

        # --- 2. Normalized Changing Bed (Z = 860..992 mm, pad top at 900 mm) ---
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((0.0, 0.0, h)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            include_perineal_aperture=False,
            include_thigh_tilt_bolster=False,
            deck_dxf_name="m01_bed_structural_deck",
        )
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        contacts.append(ContactRule("bed_structural_deck", subdeck_n, "mating"))

        # --- 3. Side Supply Magazine (Left, bolted to rail) & Sealed Waste Chute Bin (Right, floor-grounded) ---
        mag_x = -(w / 2.0 + 112.0)
        mag_z0 = h - 180.0
        # Structural left-side mounting rail bolted between left front and rear cabinet posts
        mag_rail_n = "side_mag_wall_rail"
        parts.append(
            PartNode(
                name=mag_rail_n,
                shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                location=make_location((-px, 0.0, mag_z0 - 17.5)),
                category="stock",
                material="aluminum_6061",
                description="Left-side cabinet mounting crossbeam carrying side diaper magazine",
                color=(0.52, 0.56, 0.60),
                subsystem="cabinet_base",
            )
        )
        contacts.append(ContactRule(mag_rail_n, "base_post_left_front", "mating"))
        contacts.append(ContactRule(mag_rail_n, "base_post_left_rear", "mating"))

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="side_mag",
            origin=make_location((mag_x, 0.0, mag_z0)),
            stack_width_x_mm=195.0,
            stack_depth_y_mm=240.0,
            stack_height_z_mm=250.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        # Twin structural mounting brackets bolting side magazine cleanly onto side_mag_wall_rail
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            mb = f"side_mag_mount_bracket_{side}"
            parts.append(
                PartNode(
                    name=mb,
                    shape=box_solid(198.0, 18.0, 14.0),
                    location=make_location((-(w / 2.0 + 99.2), sy * 86.0, mag_z0 - 7.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Side diaper magazine cantilevered support bracket ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="cabinet_base",
                    dxf_profile_2d=_rect_2d(198.0, 18.0),
                    dxf_holes_2d=[(-74.0, 0.0, 6.5), (0.0, 0.0, 6.5), (74.0, 0.0, 6.5)],
                    dxf_name=f"m01_side_mag_mount_bracket_{side}",
                )
            )
            contacts.append(ContactRule(mb, "side_mag_magazine_housing", "mating"))
            contacts.append(ContactRule(mb, mag_rail_n, "mating"))

        # Right side waste chute + bin grounded cleanly on floor plinth (Z = 0 .. 16 mm)
        waste_x = w / 2.0 + 115.0
        waste_plinth_n = "side_waste_floor_plinth"
        parts.append(
            PartNode(
                name=waste_plinth_n,
                shape=rounded_plate(218.0, 224.0, 16.0, corner_r_mm=10.0),
                location=make_location((w / 2.0 + 110.0, 0.0, 8.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Floor-grounded waste pail base plinth tying cleanly to cabinet frame",
                color=(0.34, 0.38, 0.44),
                subsystem="peel_and_waste_bagger",
                dxf_profile_2d=_rounded_rect_2d(218.0, 224.0, 10.0),
                dxf_holes_2d=[
                    (sx * 86.0, sy * 88.0, 6.5)
                    for sx in (-1.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m01_side_waste_floor_plinth",
            )
        )
        waste_tie_n = "side_waste_frame_tie"
        parts.append(
            PartNode(
                name=waste_tie_n,
                shape=box_solid(20.0, 160.0, 14.0),
                location=make_location((w / 2.0 + 10.2, 0.0, 23.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Structural floor tie bar joining waste plinth to main cabinet",
                color=(0.48, 0.54, 0.60),
                subsystem="peel_and_waste_bagger",
                dxf_profile_2d=_rect_2d(20.0, 160.0),
                dxf_holes_2d=[(0.0, -56.0, 6.5), (0.0, 56.0, 6.5)],
                dxf_name="m01_side_waste_frame_tie",
            )
        )
        contacts.append(ContactRule(waste_tie_n, waste_plinth_n, "mating"))
        contacts.append(ContactRule(waste_tie_n, "base_beam_bottom_cross_right", "mating"))

        waste_parts, waste_contacts = build_peel_and_waste_bagger(
            prefix="side_waste",
            origin=make_location((waste_x, 0.0, 356.0)),
            peel_angle_deg=0.0,
            flap_open_deg=0.0,
            include_bin=True,
            bin_height_mm=340.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(waste_parts)
        contacts.extend(waste_contacts)
        contacts.append(ContactRule("side_waste_sealed_waste_pail", waste_plinth_n, "mating"))

        # --- 4. Overhead Gantry Uprights & Y-Side Rails (Z = 860 .. gantry_height_mm) ---
        up_h = p.gantry_height_mm - h
        up_x = p.y_rail_spacing_x_mm / 2.0
        y_rail_len = p.y_travel_mm + 240.0
        y_up_span = y_rail_len / 2.0 + f / 2.0

        for sx_name, sx in (("left", -1.0), ("right", 1.0)):
            for sy_name, sy in (("front", -1.0), ("rear", 1.0)):
                un = f"gantry_upright_{sx_name}_{sy_name}"
                parts.append(
                    PartNode(
                        name=un,
                        shape=hollow_tube(up_h, f, wall, axis="z"),
                        location=make_location((sx * up_x, sy * y_up_span, h + up_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Overhead gantry upright column ({sx_name}_{sy_name})",
                        color=(0.56, 0.62, 0.68),
                        subsystem="gantry_frame",
                    )
                )
                contacts.append(ContactRule(un, subdeck_n, "mating"))
                contacts.append(ContactRule(un, "bed_structural_deck", "mating"))

            # Fixed Y-side tie beam + hardened Y-guide rail
            tie_n = f"gantry_y_tie_{sx_name}"
            parts.append(
                PartNode(
                    name=tie_n,
                    shape=hollow_tube(y_rail_len, f, wall, axis="y"),
                    location=make_location((sx * up_x, 0.0, p.gantry_height_mm - f / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Gantry Y-axis side beam ({sx_name})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="gantry_frame",
                )
            )
            contacts.append(ContactRule(tie_n, f"gantry_upright_{sx_name}_front", "mating"))
            contacts.append(ContactRule(tie_n, f"gantry_upright_{sx_name}_rear", "mating"))

            y_rail_z = p.gantry_height_mm + 18.0
            yr_n = f"gantry_y_rail_{sx_name}"
            parts.append(
                PartNode(
                    name=yr_n,
                    shape=cylinder_along(y_rail_len, p.bridge_rail_dia_mm / 2.0, axis="y"),
                    location=make_location((sx * up_x, 0.0, y_rail_z)),
                    category="stock",
                    material="steel",
                    description=f"Hardened Y-axis guide shaft ({sx_name})",
                    color=(0.74, 0.78, 0.82),
                    subsystem="gantry_frame",
                )
            )
            for end_n, sy in (("front", -1.0), ("rear", 1.0)):
                ysup = f"gantry_y_support_{sx_name}_{end_n}"
                parts.append(
                    PartNode(
                        name=ysup,
                        shape=bored_block(32.0, 26.0, 36.0, p.bridge_rail_dia_mm + 0.4, bore_axis="y"),
                        location=make_location((sx * up_x, sy * (y_rail_len / 2.0 + 13.0), y_rail_z)),
                        category="printable-study",
                        material="petg",
                        description=f"Y-rail end support block ({sx_name}_{end_n})",
                        color=(0.16, 0.58, 0.56),
                        subsystem="gantry_frame",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(ysup, yr_n, "sliding", min_clearance_mm=0.15))
                contacts.append(ContactRule(ysup, f"gantry_upright_{sx_name}_{end_n}", "mating"))
                contacts.append(ContactRule(ysup, tie_n, "mating"))

                idl_z = p.gantry_height_mm - f - 7.2
                idl_y = sy * (y_rail_len / 2.0 - 18.0)
                ipin_n = f"gantry_corner_idler_pin_{sx_name}_{end_n}"
                parts.append(
                    PartNode(
                        name=ipin_n,
                        shape=cylinder_along(14.0, 4.0, axis="z"),
                        location=make_location((sx * up_x, idl_y, idl_z)),
                        category="cots-hardware",
                        material="steel",
                        description=f"CoreXY corner belt idler axle stud ({sx_name}_{end_n})",
                        color=(0.72, 0.76, 0.80),
                        subsystem="gantry_frame",
                    )
                )
                contacts.append(ContactRule(ipin_n, tie_n, "mating"))
                ipul_n = f"gantry_corner_idler_{sx_name}_{end_n}"
                parts.append(
                    PartNode(
                        name=ipul_n,
                        shape=timing_pulley(24.0, 12.0, 8.2, axis="z"),
                        location=make_location((sx * up_x, idl_y, idl_z)),
                        category="cots-hardware",
                        material="aluminum_6061",
                        description=f"Flanged GT2 CoreXY corner belt idler pulley ({sx_name}_{end_n})",
                        color=(0.76, 0.80, 0.84),
                        subsystem="gantry_frame",
                    )
                )
                contacts.append(ContactRule(ipul_n, ipin_n, "sliding", min_clearance_mm=0.05))
                contacts.append(ContactRule(ipul_n, tie_n, "mating"))

        # Status beacon mast seated cleanly atop left rear Y-rail support
        beacon_n = "status_beacon_mast"
        parts.append(
            PartNode(
                name=beacon_n,
                shape=cylinder_along(110.0, 11.0, axis="z"),
                location=make_location((-up_x, y_rail_len / 2.0 + 13.0, p.gantry_height_mm + 36.5 + 55.0)),
                category="purchased-envelope",
                material="petg",
                description="Visual status indicator mast envelope (no electronics claimed)",
                color=(0.56, 0.82, 0.56),
                subsystem="gantry_frame",
            )
        )
        contacts.append(ContactRule(beacon_n, "gantry_y_support_left_rear", "mating"))

        panel_n = "operator_console_housing"
        parts.append(
            PartNode(
                name=panel_n,
                shape=rounded_plate(180.0, 22.0, 130.0, corner_r_mm=10.0),
                location=make_location((up_x + 40.0, -(y_up_span + 36.0), h + 310.0)),
                category="purchased-envelope",
                material="petg",
                description="Caregiver operator control panel housing envelope",
                color=(0.74, 0.90, 0.94),
                subsystem="gantry_frame",
            )
        )
        console_arm_n = "operator_console_mount_arm"
        parts.append(
            PartNode(
                name=console_arm_n,
                shape=box_solid(24.0, 7.1, 44.0),
                location=make_location((up_x, -(y_up_span + f / 2.0 + 3.75), h + 310.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Operator console mounting bracket bolted to right front gantry upright",
                color=(0.48, 0.54, 0.60),
                subsystem="gantry_frame",
                dxf_profile_2d=_rect_2d(24.0, 44.0),
                dxf_holes_2d=[(0.0, -13.0, 5.5), (0.0, 13.0, 5.5)],
                dxf_name="m01_operator_console_mount_arm",
            )
        )
        contacts.append(ContactRule(console_arm_n, "gantry_upright_right_front", "mating"))
        contacts.append(ContactRule(console_arm_n, panel_n, "mating"))

        # --- 5. Moving Y-Bridge + Twin Hardened X-Bridge Rails ---
        pos_x = pose.get("x_mm", p.x_work_max_mm)
        pos_y = pose.get("y_mm", 0.0)
        z_plunge = pose.get("z_plunge_mm", 0.0)

        y_rail_z = p.gantry_height_mm + 18.0
        bearing_bore = p.bridge_rail_dia_mm + 2.0 * p.rail_radial_clearance_mm
        bridge_rail_z = y_rail_z + 36.0
        bridge_span_x = p.y_rail_spacing_x_mm - 24.8

        for sx_name, sx in (("left", -1.0), ("right", 1.0)):
            yb_n = f"bridge_y_truck_{sx_name}"
            parts.append(
                PartNode(
                    name=yb_n,
                    shape=bored_block(36.0, p.bridge_rail_spacing_y_mm + 46.0, 32.0, bearing_bore, bore_axis="y"),
                    location=make_location((sx * up_x, pos_y, y_rail_z)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Moving Y-bridge linear truck ({sx_name})",
                    moving=True,
                    color=(0.94, 0.62, 0.18),
                    subsystem="gantry_bridge",
                    printable=True,
                )
            )
            contacts.append(ContactRule(yb_n, f"gantry_y_rail_{sx_name}", "sliding", min_clearance_mm=p.rail_radial_clearance_mm - 0.03))

            end_plate_n = f"bridge_end_plate_{sx_name}"
            ep_y = p.bridge_rail_spacing_y_mm + 46.0
            parts.append(
                PartNode(
                    name=end_plate_n,
                    shape=box_solid(24.0, ep_y, 34.0),
                    location=make_location((sx * up_x, pos_y, y_rail_z + 33.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"X-bridge end riser plate ({sx_name})",
                    moving=True,
                    color=(0.24, 0.50, 0.78),
                    subsystem="gantry_bridge",
                    dxf_profile_2d=_rect_2d(ep_y, 34.0),
                    dxf_holes_2d=[
                        (-p.bridge_rail_spacing_y_mm / 2.0, 2.8, p.bridge_rail_dia_mm + 0.2),
                        (p.bridge_rail_spacing_y_mm / 2.0, 2.8, p.bridge_rail_dia_mm + 0.2),
                        (-30.0, -8.0, 6.5),
                        (30.0, -8.0, 6.5),
                    ],
                    dxf_name=f"m01_bridge_end_plate_{sx_name}",
                )
            )
            contacts.append(ContactRule(end_plate_n, yb_n, "mating"))

        for side, sy in (("front", -1.0), ("rear", 1.0)):
            ry = pos_y + sy * p.bridge_rail_spacing_y_mm / 2.0
            xrail_n = f"bridge_x_rail_{side}"
            parts.append(
                PartNode(
                    name=xrail_n,
                    shape=cylinder_along(bridge_span_x, p.bridge_rail_dia_mm / 2.0, axis="x"),
                    location=make_location((0.0, ry, bridge_rail_z)),
                    category="stock",
                    material="steel",
                    description=f"Hardened {p.bridge_rail_dia_mm:.0f} mm X-bridge shaft ({side})",
                    moving=True,
                    color=(0.74, 0.78, 0.82),
                    subsystem="gantry_bridge",
                )
            )
            contacts.append(ContactRule(xrail_n, "bridge_end_plate_left", "mating"))
            contacts.append(ContactRule(xrail_n, "bridge_end_plate_right", "mating"))
            contacts.append(ContactRule(xrail_n, "bridge_y_truck_left", "mating"))
            contacts.append(ContactRule(xrail_n, "bridge_y_truck_right", "mating"))

            xb_n = f"x_carriage_bearing_{side}"
            parts.append(
                PartNode(
                    name=xb_n,
                    shape=bored_block(48.0, 32.0, 30.0, bearing_bore, bore_axis="x"),
                    location=make_location((pos_x, ry, bridge_rail_z)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"X-carriage linear bearing block ({side})",
                    moving=True,
                    color=(0.94, 0.62, 0.18),
                    subsystem="gantry_carriage",
                    printable=True,
                )
            )
            contacts.append(ContactRule(xb_n, xrail_n, "sliding", min_clearance_mm=p.rail_radial_clearance_mm - 0.03))

        # --- 6. X-Carriage Plate, Spring-Retracted Z-Mast, Accordion Bellows & Breakaway Toolhead ---
        cplate_z = bridge_rail_z + 20.0
        cplate_n = "x_carriage_top_plate"
        cw, cd = 136.0, p.bridge_rail_spacing_y_mm + 44.0
        cplate_poly = [(-cw / 2.0, -cd / 2.0), (cw / 2.0, -cd / 2.0), (cw / 2.0, cd / 2.0), (-cw / 2.0, cd / 2.0)]
        cplate_holes = [
            (sx * 44.0, sy * (p.bridge_rail_spacing_y_mm / 2.0), 5.5)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ]
        parts.append(
            PartNode(
                name=cplate_n,
                shape=box_solid(cw, cd, 10.0),
                location=make_location((pos_x, pos_y, cplate_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description="X-carriage mounting plate carrying spring-retracted Z-mast",
                moving=True,
                color=(0.18, 0.46, 0.76),
                subsystem="gantry_carriage",
                dxf_profile_2d=cplate_poly,
                dxf_holes_2d=cplate_holes,
                dxf_name="m01_x_carriage_plate",
            )
        )
        contacts.append(ContactRule(cplate_n, "x_carriage_bearing_front", "mating"))
        contacts.append(ContactRule(cplate_n, "x_carriage_bearing_rear", "mating"))

        # Passive upward return spring stop on top of carriage plate
        sp_parts, sp_contacts = build_spring_retract_stop(
            prefix="z_retract",
            origin=make_location((pos_x, pos_y, cplate_z + 5.0)),
            spring_height_mm=42.0,
            outer_radius_mm=18.0,
            moving=True,
        )
        parts.extend(sp_parts)
        contacts.extend(sp_contacts)
        contacts.append(ContactRule("z_retract_hard_stop_collar", cplate_n, "mating"))

        # Z-plunge mast descending from carriage plate (bottom at z_mast_bot = cplate_z - 220 - z_plunge)
        # Check Z clearances:
        # cplate_z = 1540 + 18 + 24 + 20 = 1602 mm
        # At z_plunge = 0: mast bottom at 1382, breakaway 1346..1382, toolhead 1246..1346 (346 mm above pad 900!)
        # At z_plunge = 110: mast bottom at 1272, breakaway 1236..1272, toolhead 1136..1236 (236 mm above pad!)
        mast_len = 220.0 + z_plunge
        z_mast_bot = cplate_z - 5.0 - mast_len
        mast_n = "z_plunge_mast_tube"
        parts.append(
            PartNode(
                name=mast_n,
                shape=hollow_tube(mast_len, 36.0, 3.0, axis="z"),
                location=make_location((pos_x, pos_y, z_mast_bot + mast_len / 2.0)),
                category="stock",
                material="aluminum_6061",
                description="Spring-retracted lightweight Z-plunge mast",
                moving=True,
                color=(0.64, 0.70, 0.76),
                subsystem="gantry_z_mast",
            )
        )
        contacts.append(ContactRule(mast_n, cplate_n, "mating"))
        contacts.append(ContactRule(mast_n, "bridge_x_rail_front", "mating"))
        contacts.append(ContactRule(mast_n, "bridge_x_rail_rear", "mating"))

        # Pinch-guard accordion bellows shroud around Z-mast seated directly atop breakaway upper flange
        bellows_len = max(90.0, (bridge_rail_z - 22.0) - (z_mast_bot + 0.3))
        bel_parts, bel_contacts = build_bellows_shroud(
            prefix="z_bellows",
            origin=make_location((pos_x, pos_y, z_mast_bot + 0.3)),
            length_mm=bellows_len,
            outer_width_mm=66.0,
            inner_width_mm=44.0,
            pleats=4,
            moving=True,
        )
        parts.extend(bel_parts)
        contacts.extend(bel_contacts)
        for bp in bel_parts:
            contacts.append(ContactRule(bp.name, mast_n, "mating"))
        contacts.append(ContactRule("z_bellows_pleat_1", "tool_breakaway_upper_flange", "mating"))

        # Magnetic breakaway tool collar at bottom of Z-mast
        bc_z = z_mast_bot - 18.0
        bc_parts, bc_contacts = build_magnetic_breakaway_collar(
            prefix="tool_breakaway",
            origin=make_location((pos_x, pos_y, bc_z)),
            outer_radius_mm=34.0,
            moving=True,
        )
        parts.extend(bc_parts)
        contacts.extend(bc_contacts)
        contacts.append(ContactRule(mast_n, "tool_breakaway_upper_flange", "mating"))

        # Multi-function toolhead carrier plate below magnetic breakaway collar
        th_plate_z = bc_z - 24.5
        th_plate_n = "toolhead_carrier_plate"
        parts.append(
            PartNode(
                name=th_plate_n,
                shape=rounded_plate(224.0, 148.0, 12.0, corner_r_mm=12.0),
                location=make_location((pos_x, pos_y, th_plate_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Breakaway multi-function toolhead carrier ({p.diaper_mode})",
                moving=True,
                color=(0.88, 0.90, 0.93),
                subsystem="toolhead",
                dxf_profile_2d=_rounded_rect_2d(224.0, 148.0, 12.0),
                dxf_holes_2d=[
                    (-22.0, -22.0, 5.5),
                    (22.0, -22.0, 5.5),
                    (22.0, 22.0, 5.5),
                    (-22.0, 22.0, 5.5),
                    (-86.0, -44.0, 5.5),
                    (-86.0, 44.0, 5.5),
                    (74.0, -34.0, 5.5),
                    (74.0, 34.0, 5.5),
                ],
                dxf_name="m01_toolhead_carrier_plate",
            )
        )
        contacts.append(ContactRule(th_plate_n, "tool_breakaway_lower_seat_collar", "mating"))

        # Downward-facing compact continuous wipe-web cassette mounted cleanly beneath carrier
        wipe_parts, wipe_contacts = build_wipe_web_cassette(
            prefix="th_wipe",
            origin=make_location((pos_x - 16.0, pos_y, th_plate_z - 26.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
            web_width_mm=80.0,
            compact=True,
            moving=True,
        )
        parts.extend(wipe_parts)
        contacts.extend(wipe_contacts)
        contacts.append(ContactRule("th_wipe_cassette_housing", th_plate_n, "mating"))

        # Downward-facing warm-mist + laminar air-knife manifold seated cleanly beside wipe cassette
        wd_parts, wd_contacts = build_wash_dry_manifold(
            prefix="th_washdry",
            origin=make_location((pos_x + 74.0, pos_y, th_plate_z - 28.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
            bar_width_y_mm=84.0,
            include_mixing_valve=False,
            moving=True,
        )
        parts.extend(wd_parts)
        contacts.extend(wd_contacts)
        contacts.append(ContactRule("th_washdry_manifold_bridge", th_plate_n, "mating"))

        # Dual-mode tab-handling effector on left side of toolhead carrier (well clear of wipe cassette)
        if p.diaper_mode == "indexed_cassette":
            yoke_n = "th_indexed_cam_yoke"
            parts.append(
                PartNode(
                    name=yoke_n,
                    shape=box_solid(22.0, 120.0, 38.0),
                    location=make_location((pos_x - 86.0, pos_y, th_plate_z - 25.5)),
                    category="printable-study",
                    material="pom_acetal",
                    description="Single-cam indexed-cassette wing press yoke (indexed_cassette mode)",
                    moving=True,
                    color=(0.24, 0.72, 0.64),
                    subsystem="toolhead",
                    printable=True,
                )
            )
            contacts.append(ContactRule(yoke_n, th_plate_n, "mating"))
        else:
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                gn = f"th_tab_peel_gripper_{side}"
                parts.append(
                    PartNode(
                        name=gn,
                        shape=box_solid(22.0, 26.0, 44.0),
                        location=make_location((pos_x - 86.0, pos_y + sy * 44.0, th_plate_z - 28.5)),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Articulated compliant tab gripper finger ({side}, standard_tabbed mode)",
                        moving=True,
                        color=(0.88, 0.38, 0.46),
                        subsystem="toolhead",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(gn, th_plate_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"gantry_workzone_x_mm": [p.x_work_min_mm, p.x_work_max_mm]},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M01Params)
        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.deck_height_mm + 40.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": "gantry_y", "type": "slide", "axis": [0, 1, 0], "range_mm": [-params.y_travel_mm / 2.0, params.y_travel_mm / 2.0]},
                {"name": "gantry_x", "type": "slide", "axis": [1, 0, 0], "range_mm": [params.x_work_min_mm, params.x_work_max_mm]},
                {"name": "gantry_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.z_plunge_max_mm]},
            ],
            actuators=[
                {"name": "corexy_base_a", "joint": "gantry_x", "location": "lower_cabinet"},
                {"name": "corexy_base_b", "joint": "gantry_y", "location": "lower_cabinet"},
                {"name": "z_plunge_drive", "joint": "gantry_z", "breakaway_ceiling_n": params.breakaway_force_ceiling_n},
            ],
            passive_safety_features=[
                "base_mounted_motors_low_overhead_mass",
                "calibrated_magnetic_breakaway_tool_collar",
                "upward_spring_retract_z_mast_hard_stops",
                "pinch_guard_accordion_bellows",
                "strict_head_torso_keepout_exclusion",
                "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
