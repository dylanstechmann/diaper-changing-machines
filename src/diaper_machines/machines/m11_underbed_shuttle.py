"""Flagship M11: Seamless Contoured Cradle + Under-Bed 3-Cassette Lift-Shuttle.

Clean-sheet non-humanoid flagship:
- ZERO overhead mechanism (0.0 kg moving mass above changing pad)
- Anti-pinch seamless contoured elastomer bed with already-open perineal
  service window and soft cam-elevated under-thigh pelvic tilt bolster
  (zero closing rigid shear edges near skin)
- 100% under-deck dual-rail linear shuttle indexing 3 quick-release washdown
  cassettes (A: Peel & Twist-Seal, B: Wash-Wipe-Dry, C: Pre-Spread Apply)
- Dedicated under-aperture central lift elevator with calibrated magnetic/spring
  force ceiling (<= 10 N nominal simulation assumption) that passively retracts
  DOWNWARD away from the occupant on power loss.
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
    build_changing_bed,
    build_diaper_cradle,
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
    cylinder_along,
    flanged_motor_mount,
    hollow_cylinder_along,
    hollow_tube,
    rounded_plate,
    timing_pulley,
)


class M11Params(BaseMachineParams):
    cabinet_width_mm: float = Field(default=1280.0, ge=980.0, le=1500.0)
    cabinet_depth_mm: float = Field(default=620.0, ge=520.0, le=800.0)
    deck_height_mm: float = Field(default=860.0, ge=760.0, le=960.0)
    frame_tube_mm: float = Field(default=35.0, ge=25.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    pad_length_mm: float = Field(default=860.0, ge=780.0, le=1000.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=540.0)
    aperture_center_x_mm: float = Field(default=60.0, ge=-40.0, le=140.0)
    aperture_length_mm: float = Field(default=165.0, ge=140.0, le=200.0)
    aperture_width_mm: float = Field(default=175.0, ge=150.0, le=210.0)
    cassette_pitch_mm: float = Field(default=198.0, ge=175.0, le=240.0)
    rail_diameter_mm: float = Field(default=22.0, ge=16.0, le=28.0)
    rail_spacing_y_mm: float = Field(default=390.0, ge=320.0, le=480.0)
    rail_radial_clearance_mm: float = Field(default=0.25, ge=0.1, le=0.6)
    lift_stroke_mm: float = Field(default=90.0, ge=30.0, le=160.0)
    thigh_tilt_max_deg: float = Field(default=18.0, ge=5.0, le=25.0)
    apply_force_ceiling_n: float = Field(default=10.0, ge=4.0, le=15.0)
    return_spring_preload_n: float = Field(default=14.0, ge=4.0, le=40.0)

    @model_validator(mode="after")
    def check_m11_geometry(self) -> "M11Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if self.rail_spacing_y_mm + 80.0 >= self.cabinet_depth_mm:
            raise ValueError("rail_spacing_y_mm must fit inside cabinet_depth_mm")
        return self


class M11UnderbedShuttleBuilder:
    machine_id = "m11"
    display_name = "M11 Seamless Contoured Cradle + Under-Bed Lift-Shuttle"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M11Params:
        return M11Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M11Params:
        cfg_path = root / "configs" / "m11.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M11Params.model_validate(data)

    def _shuttle_positions(self, p: M11Params) -> dict[str, float]:
        # Cassette A at -pitch, Cassette B at 0, Cassette C at +pitch
        # Align cassette dx under aperture_center_x_mm -> x_shuttle = aperture_center_x_mm - dx
        return {
            "park": 0.0,
            "cassette_a": p.aperture_center_x_mm + p.cassette_pitch_mm,
            "cassette_b": p.aperture_center_x_mm,
            "cassette_c": p.aperture_center_x_mm - p.cassette_pitch_mm,
        }

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M11Params)
        pos = self._shuttle_positions(params)
        lift = params.lift_stroke_mm
        tilt = params.thigh_tilt_max_deg
        return [
            MotionPhase(
                name="load",
                start_pose={"shuttle_x_mm": pos["park"], "lift_z_mm": 0.0, "thigh_tilt_deg": 0.0, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Position occupant, gently elevate under-thigh pelvic tilt bolster, index Cassette A below aperture",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 24.0, "wing_fold_deg": 0.0},
                description="Lift Cassette A force-limited stage, actuate compliant side tab-peel rockers and drop chute",
            ),
            MotionPhase(
                name="retract_peel",
                start_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 24.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Smoothly lower Cassette A back onto under-deck shuttle before horizontal indexing",
            ),
            MotionPhase(
                name="index_clean",
                start_pose={"shuttle_x_mm": pos["cassette_a"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Index Cassette B (Wash-Wipe-Dry) under perineal aperture",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Lift Cassette B: warm mist, compliant continuous wipe-web roller, laminar air-knife dry",
            ),
            MotionPhase(
                name="retract_clean",
                start_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Lower Cassette B smoothly back onto under-deck shuttle",
            ),
            MotionPhase(
                name="index_apply",
                start_pose={"shuttle_x_mm": pos["cassette_b"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Index Cassette C (Pre-Spread Apply) under perineal aperture",
            ),
            MotionPhase(
                name="apply",
                start_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 28.0},
                description="Lift Cassette C on calibrated force-limited stage and fold compliant wrap-wings",
            ),
            MotionPhase(
                name="retract_apply",
                start_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": lift, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 28.0},
                end_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Lower Cassette C smoothly back onto under-deck shuttle",
            ),
            MotionPhase(
                name="retract_stow",
                start_pose={"shuttle_x_mm": pos["cassette_c"], "lift_z_mm": 0.0, "thigh_tilt_deg": tilt, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                end_pose={"shuttle_x_mm": pos["park"], "lift_z_mm": 0.0, "thigh_tilt_deg": 0.0, "peel_deg": 0.0, "wing_fold_deg": 0.0},
                description="Lower thigh bolster and return shuttle to center park",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M11Params)
        bed_origin = make_location((0.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=params.aperture_center_x_mm,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M11Params)
        pos = self._shuttle_positions(params)
        inner_half_x = params.cabinet_width_mm / 2.0 - params.frame_tube_mm - 26.2
        carriage_half_x = params.cassette_pitch_mm + 99.0
        max_abs_x = max(abs(pos["cassette_a"]) + carriage_half_x, abs(pos["cassette_c"]) + carriage_half_x)
        shuttle_reserve_mm = inner_half_x - max_abs_x

        # Under-deck passive downward retraction check on power loss
        est_lift_stage_mass_kg = 2.4
        gravity_retract_n = est_lift_stage_mass_kg * 9.81
        net_downward_retract_n = gravity_retract_n + params.return_spring_preload_n

        # Euler-Bernoulli deflection of twin 16 mm shuttle rails under 8.5 kg moving shuttle
        rail_span_mm = params.cabinet_width_mm - 2.0 * params.frame_tube_mm
        e_mpa = 200_000.0
        i_mm4 = 2.0 * (math.pi * (params.rail_diameter_mm**4) / 64.0)
        load_n = 8.5 * 9.81
        rail_deflection_mm = (load_n * (rail_span_mm**3)) / (48.0 * e_mpa * i_mm4)

        failures: list[dict[str, Any]] = []
        if shuttle_reserve_mm < params.minimum_clearance_mm:
            failures.append(
                {
                    "check": "m11_shuttle_travel_envelope",
                    "shuttle_reserve_mm": round(shuttle_reserve_mm, 4),
                    "required_mm": params.minimum_clearance_mm,
                    "message": "3-cassette shuttle exceeds interior cabinet width.",
                }
            )
        if rail_deflection_mm > 0.8:
            failures.append(
                {
                    "check": "m11_rail_deflection",
                    "rail_deflection_mm": round(rail_deflection_mm, 4),
                    "limit_mm": 0.8,
                }
            )
        # Honest aperture clearance ceiling: Cassette A rocker top sits at Z=745 mm at rest;
        # keeping rocker tip & rotating base >= 2 mm clear of bed_aperture_soft_collar (Z=858 mm) caps safe lift
        max_safe_stroke_mm = round(max(60.0, params.deck_height_mm - 760.0), 2)
        if params.lift_stroke_mm > max_safe_stroke_mm + 1e-6:
            failures.append(
                {
                    "check": "m11_lift_stroke_aperture_limit",
                    "lift_stroke_mm": params.lift_stroke_mm,
                    "max_safe_stroke_mm": max_safe_stroke_mm,
                }
            )

        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "overhead_moving_mass_kg": 0.0,
            "power_loss_retraction_direction": "downward_away_from_occupant",
            "net_passive_downward_retract_force_n": round(net_downward_retract_n, 3),
            "apply_stage_force_ceiling_n": params.apply_force_ceiling_n,
            "shuttle_positions_mm": {k: round(v, 2) for k, v in pos.items()},
            "shuttle_end_reserve_mm": round(shuttle_reserve_mm, 3),
            "shuttle_rail_deflection_mm": round(rail_deflection_mm, 5),
            "thigh_tilt_range_deg": [0.0, params.thigh_tilt_max_deg],
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M11Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        w, d, h = p.cabinet_width_mm, p.cabinet_depth_mm, p.deck_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        post_h = h - foot_h

        # --- 1. Structural Pedestal Chassis (Z = 0 .. deck_height_mm) ---
        px = w / 2.0 - f / 2.0
        py = d / 2.0 - f / 2.0
        for sx_name, sx in (("left", -1.0), ("right", 1.0)):
            for sy_name, sy in (("front", -1.0), ("rear", 1.0)):
                foot_n = f"foot_{sx_name}_{sy_name}"
                parts.append(
                    PartNode(
                        name=foot_n,
                        shape=cylinder_along(foot_h, 28.0, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Anti-slip leveling foot ({sx_name}_{sy_name})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="chassis",
                    )
                )
                post_n = f"post_{sx_name}_{sy_name}"
                parts.append(
                    PartNode(
                        name=post_n,
                        shape=hollow_tube(post_h, f, wall, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h + post_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Pedestal corner post {f:.0f}x{f:.0f} mm ({sx_name}_{sy_name})",
                        color=(0.48, 0.54, 0.60),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(foot_n, post_n, "mating"))

        # Bottom, mid-shelf, and top frame beams
        for level, z_c in (("bottom", foot_h + f / 2.0), ("mid", 265.0), ("top", h - f / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                lname = f"beam_{level}_long_{side}"
                parts.append(
                    PartNode(
                        name=lname,
                        shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                        location=make_location((0.0, sy * py, z_c)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Longitudinal {level} frame tube ({side})",
                        color=(0.48, 0.54, 0.60),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(lname, f"post_left_{side}", "mating"))
                contacts.append(ContactRule(lname, f"post_right_{side}", "mating"))
            for side, sx in (("left", -1.0), ("right", 1.0)):
                cname = f"beam_{level}_cross_{side}"
                parts.append(
                    PartNode(
                        name=cname,
                        shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                        location=make_location((sx * px, 0.0, z_c)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Cross {level} frame tube ({side})",
                        color=(0.48, 0.54, 0.60),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(cname, f"post_{side}_front", "mating"))
                contacts.append(ContactRule(cname, f"post_{side}_rear", "mating"))

        # Rail-height left/right crossbeams (Z = 560) solidly anchoring shuttle rail end supports
        rail_z = 560.0
        for side, sx in (("left", -1.0), ("right", 1.0)):
            rcn = f"beam_rail_cross_{side}"
            parts.append(
                PartNode(
                    name=rcn,
                    shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                    location=make_location((sx * px, 0.0, rail_z)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Shuttle rail-height structural crossbeam ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="chassis",
                )
            )
            contacts.append(ContactRule(rcn, f"post_{side}_front", "mating"))
            contacts.append(ContactRule(rcn, f"post_{side}_rear", "mating"))

        # Top longitudinal bed-support rails spanning crossbeams directly beneath bed_structural_deck
        # Placed at Y = +-220 mm, leaving a 405 mm wide clear corridor for the under-bed cassette lift!
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            bsn = f"bed_support_rail_{side}"
            parts.append(
                PartNode(
                    name=bsn,
                    shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                    location=make_location((0.0, sy * 220.0, h - f / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Longitudinal bed-deck structural support rail ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="chassis",
                )
            )
            contacts.append(ContactRule(bsn, "beam_top_cross_left", "mating"))
            contacts.append(ContactRule(bsn, "beam_top_cross_right", "mating"))

        # Exterior 2 mm washdown PETG nursery rear & side cladding panels seated flush (0.2 mm) onto outer frame faces
        panel_t = 2.0
        panel_h = h - foot_h - 2.0 * f - 8.0
        panel_z = foot_h + f + panel_h / 2.0 + 4.0
        rear_panel_n = "panel_rear_cladding"
        rp_w = w - 2.0 * f - 4.0
        parts.append(
            PartNode(
                name=rear_panel_n,
                shape=cq.Workplane("XY").box(rp_w, panel_t, panel_h).val(),
                location=make_location((0.0, py + f / 2.0 + panel_t / 2.0 + 0.2, panel_z)),
                category="fabricated-study",
                material="petg",
                description="2 mm washdown PETG nursery rear enclosure panel",
                color=(0.88, 0.91, 0.94),
                subsystem="chassis",
                dxf_profile_2d=[(-rp_w / 2.0, -panel_h / 2.0), (rp_w / 2.0, -panel_h / 2.0), (rp_w / 2.0, panel_h / 2.0), (-rp_w / 2.0, panel_h / 2.0)],
                dxf_holes_2d=[
                    (-rp_w / 2.0 + 18.0, -panel_h / 2.0 + 18.0, 5.5),
                    (rp_w / 2.0 - 18.0, -panel_h / 2.0 + 18.0, 5.5),
                    (rp_w / 2.0 - 18.0, panel_h / 2.0 - 18.0, 5.5),
                    (-rp_w / 2.0 + 18.0, panel_h / 2.0 - 18.0, 5.5),
                    (0.0, -panel_h / 2.0 + 18.0, 5.5),
                    (0.0, panel_h / 2.0 - 18.0, 5.5),
                ],
                dxf_name="m11_panel_rear_cladding",
            )
        )
        contacts.append(ContactRule(rear_panel_n, "beam_mid_long_rear", "mating"))
        contacts.append(ContactRule(rear_panel_n, "post_left_rear", "mating"))
        contacts.append(ContactRule(rear_panel_n, "post_right_rear", "mating"))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            sname = f"panel_side_{side}"
            sp_w = d - 2.0 * f - 4.0
            parts.append(
                PartNode(
                    name=sname,
                    shape=cq.Workplane("XY").box(panel_t, sp_w, panel_h).val(),
                    location=make_location((sx * (px + f / 2.0 + panel_t / 2.0 + 0.2), 0.0, panel_z)),
                    category="fabricated-study",
                    material="petg",
                    description=f"2 mm washdown PETG nursery side enclosure panel ({side})",
                    color=(0.88, 0.91, 0.94),
                    subsystem="chassis",
                    dxf_profile_2d=[(-sp_w / 2.0, -panel_h / 2.0), (sp_w / 2.0, -panel_h / 2.0), (sp_w / 2.0, panel_h / 2.0), (-sp_w / 2.0, panel_h / 2.0)],
                    dxf_holes_2d=[
                        (-sp_w / 2.0 + 18.0, -panel_h / 2.0 + 18.0, 5.5),
                        (sp_w / 2.0 - 18.0, -panel_h / 2.0 + 18.0, 5.5),
                        (sp_w / 2.0 - 18.0, panel_h / 2.0 - 18.0, 5.5),
                        (-sp_w / 2.0 + 18.0, panel_h / 2.0 - 18.0, 5.5),
                    ],
                    dxf_name=f"m11_panel_side_{side}",
                )
            )
            contacts.append(ContactRule(sname, f"beam_mid_cross_{side}", "mating"))
            contacts.append(ContactRule(sname, f"beam_rail_cross_{side}", "mating"))
            contacts.append(ContactRule(sname, f"post_{side}_front", "mating"))
            contacts.append(ContactRule(sname, f"post_{side}_rear", "mating"))

            # ASTM-F2057-style rear wall anti-tip tether bracket bolted to upper rear corner post
            at_n = f"wall_antitip_bracket_{side}"
            parts.append(
                PartNode(
                    name=at_n,
                    shape=cq.Workplane("XY").box(30.0, 12.0, 48.0).val(),
                    location=make_location((sx * px, d / 2.0 + 6.2, h - 55.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Rear ASTM-F2057-style home nursery wall anti-tip tether bracket ({side})",
                    color=(0.40, 0.44, 0.50),
                    subsystem="chassis",
                )
            )
            contacts.append(ContactRule(at_n, f"post_{side}_rear", "mating"))

            # Recessed rear tilt-and-roll nursery transport wheel (2.5 mm off floor when level so anti-slip feet carry static load)
            wb_n = f"transport_wheel_bracket_{side}"
            parts.append(
                PartNode(
                    name=wb_n,
                    shape=cq.Workplane("XY").box(24.0, 12.0, 36.0).val(),
                    location=make_location((sx * px, d / 2.0 + 6.2, foot_h + 20.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Lower rear tilt-and-roll nursery transport wheel mounting plate ({side})",
                    color=(0.44, 0.48, 0.54),
                    subsystem="chassis",
                )
            )
            tw_n = f"transport_wheel_{side}"
            parts.append(
                PartNode(
                    name=tw_n,
                    shape=cylinder_along(16.0, 18.0, axis="x"),
                    location=make_location((sx * px, d / 2.0 + 31.0, 20.5)),
                    category="cots-hardware",
                    material="pom_acetal",
                    description=f"Recessed rear tilt-and-roll nursery transport wheel ({side}, 2.5 mm floor clearance at rest)",
                    color=(0.24, 0.27, 0.30),
                    subsystem="chassis",
                )
            )
            contacts.append(ContactRule(wb_n, f"post_{side}_rear", "mating"))
            contacts.append(ContactRule(tw_n, wb_n, "mating"))

        # Lower service drip pan seated directly atop bottom longitudinal frame beams (Z = 51.2..53.2)
        base_tray_n = "lower_bay_drip_tray"
        dt_w, dt_d = w - 2.0 * f - 2.0, d - 2.0 * f + 24.0
        parts.append(
            PartNode(
                name=base_tray_n,
                shape=rounded_plate(dt_w, dt_d, 2.0, corner_r_mm=8.0),
                location=make_location((0.0, 0.0, foot_h + f + 1.2)),
                category="fabricated-study",
                material="petg",
                description="Removable 2 mm washdown PETG lower service drip pan seated on bottom beams",
                color=(0.76, 0.80, 0.84),
                subsystem="chassis",
                dxf_profile_2d=[(-dt_w / 2.0, -dt_d / 2.0), (dt_w / 2.0, -dt_d / 2.0), (dt_w / 2.0, dt_d / 2.0), (-dt_w / 2.0, dt_d / 2.0)],
                dxf_holes_2d=[
                    (-dt_w / 2.0 + 24.0, -dt_d / 2.0 + 24.0, 6.5),
                    (dt_w / 2.0 - 24.0, -dt_d / 2.0 + 24.0, 6.5),
                    (dt_w / 2.0 - 24.0, dt_d / 2.0 - 24.0, 6.5),
                    (-dt_w / 2.0 + 24.0, dt_d / 2.0 - 24.0, 6.5),
                ],
                dxf_name="m11_lower_bay_drip_tray",
            )
        )
        contacts.append(ContactRule(base_tray_n, "beam_bottom_long_front", "mating"))
        contacts.append(ContactRule(base_tray_n, "beam_bottom_long_rear", "mating"))

        # --- 2. Seamless Contoured Changing Bed (Z = deck_height_mm .. +132 mm) ---
        thigh_tilt = pose.get("thigh_tilt_deg", 0.0)
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((0.0, 0.0, h)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            include_perineal_aperture=True,
            aperture_center_x_mm=p.aperture_center_x_mm,
            aperture_length_mm=p.aperture_length_mm,
            aperture_width_mm=p.aperture_width_mm,
            include_thigh_tilt_bolster=True,
            thigh_bolster_x_mm=p.aperture_center_x_mm + 145.0,
            thigh_tilt_deg=thigh_tilt,
        )
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        for bname in (
            "bed_support_rail_front",
            "bed_support_rail_rear",
            "beam_top_long_front",
            "beam_top_long_rear",
            "beam_top_cross_left",
            "beam_top_cross_right",
        ):
            contacts.append(ContactRule("bed_structural_deck", bname, "mating"))

        # --- 3. Lower Bay Supply Magazine (Left) & Fixed Sealed Waste Pail (Under Aperture) ---
        drip_top_z = foot_h + f + 4.2
        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="under_mag",
            origin=make_location((-370.0, 0.0, drip_top_z + 0.2)),
            stack_width_x_mm=195.0,
            stack_depth_y_mm=240.0,
            stack_height_z_mm=195.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("under_mag_magazine_housing", base_tray_n, "mating"))

        # Lower-bay waste catch pail seated flush on drip tray directly below perineal drop chute
        waste_pail_h = 185.0
        wp_outer = cq.Workplane("XY").box(190.0, 190.0, waste_pail_h)
        wp_inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, 8.0)).box(174.0, 174.0, waste_pail_h)
        waste_pail_n = "lower_bay_sealed_waste_pail"
        parts.append(
            PartNode(
                name=waste_pail_n,
                shape=wp_outer.cut(wp_inner).val(),
                location=make_location((p.aperture_center_x_mm, 0.0, drip_top_z + 0.2 + waste_pail_h / 2.0)),
                category="fabricated-study",
                material="petg",
                description="Removable sealed soiled-diaper collection pail below unobstructed perineal drop corridor",
                color=(0.38, 0.42, 0.46),
                subsystem="peel_and_waste_bagger",
            )
        )
        contacts.append(ContactRule(waste_pail_n, base_tray_n, "mating"))

        # --- 4. Twin Synchronized Under-Aperture Force-Limited Elevator Columns ---
        # Twin side columns at Y = +-130 mm straddle the waste pail so soiled drops fall straight down
        # unobstructed through an open-center lifting fork positioned directly beneath the cassette trays!
        lift_z = pose.get("lift_z_mm", 0.0)
        elev_base_z = 291.2
        for side, sx in (("left", -1.0), ("right", 1.0)):
            eb = f"elevator_mount_beam_{side}"
            parts.append(
                PartNode(
                    name=eb,
                    shape=hollow_tube(d - 2.0 * f, 28.0, 3.0, axis="y"),
                    location=make_location((p.aperture_center_x_mm + sx * 55.0, 0.0, 265.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Under-aperture elevator cross support ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="underbed_elevator",
                )
            )
            contacts.append(ContactRule(eb, "beam_mid_long_front", "mating"))
            contacts.append(ContactRule(eb, "beam_mid_long_rear", "mating"))

        plunger_len = 234.0
        plunger_z_base = elev_base_z + 12.2 + lift_z
        mag_col_z = plunger_z_base + plunger_len + 18.2

        for side, sy in (("front", -1.0), ("rear", 1.0)):
            ey = sy * 130.0
            elev_ped_n = f"elevator_base_pedestal_{side}"
            parts.append(
                PartNode(
                    name=elev_ped_n,
                    shape=bored_block(144.0, 56.0, 24.0, 28.0, bore_axis="z"),
                    location=make_location((p.aperture_center_x_mm, ey, elev_base_z)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Bored under-aperture vertical lift actuator housing ({side})",
                    color=(0.34, 0.40, 0.48),
                    subsystem="underbed_elevator",
                    dxf_profile_2d=[(-72.0, -28.0), (72.0, -28.0), (72.0, 28.0), (-72.0, 28.0)],
                    dxf_holes_2d=[
                        (0.0, 0.0, 28.0),       # NEMA-17 pilot bore + leadscrew pass-through
                        (-15.5, -15.5, 3.4),    # NEMA-17 M3 31 mm square pattern
                        (15.5, -15.5, 3.4),
                        (15.5, 15.5, 3.4),
                        (-15.5, 15.5, 3.4),
                        (-55.0, -14.0, 6.5),    # M6 mount into elevator_mount_beam_left/right
                        (-55.0, 14.0, 6.5),
                        (55.0, -14.0, 6.5),
                        (55.0, 14.0, 6.5),
                    ],
                    dxf_name=f"m11_elevator_base_pedestal_{side}",
                )
            )
            contacts.append(ContactRule(elev_ped_n, "elevator_mount_beam_left", "mating"))
            contacts.append(ContactRule(elev_ped_n, "elevator_mount_beam_right", "mating"))

            elev_mot_n = f"elevator_nema17_drive_{side}"
            parts.append(
                PartNode(
                    name=elev_mot_n,
                    shape=flanged_motor_mount(42.0, 44.0, 6.0, 22.0, axis="z"),
                    location=make_location((p.aperture_center_x_mm, ey, elev_base_z - 12.2)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Under-pedestal NEMA-17 lift drive motor coupled into bored actuator housing ({side})",
                    color=(0.22, 0.26, 0.32),
                    subsystem="underbed_elevator",
                )
            )
            contacts.append(ContactRule(elev_mot_n, elev_ped_n, "mating"))

            sp_parts, sp_contacts = build_spring_retract_stop(
                prefix=f"elev_retract_{side}",
                origin=make_location((p.aperture_center_x_mm + 44.0, ey, elev_base_z + 12.2)),
                spring_height_mm=54.0,
                outer_radius_mm=13.0,
                moving=False,
            )
            parts.extend(sp_parts)
            contacts.extend(sp_contacts)
            contacts.append(ContactRule(f"elev_retract_{side}_hard_stop_collar", elev_ped_n, "mating"))

            guide_cyl_h = 160.0
            guide_cyl_n = f"elevator_guide_cylinder_{side}"
            parts.append(
                PartNode(
                    name=guide_cyl_n,
                    shape=hollow_cylinder_along(guide_cyl_h, 19.0, 14.3, axis="z"),
                    location=make_location((p.aperture_center_x_mm, ey, elev_base_z + 12.2 + guide_cyl_h / 2.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Stationary telescoping elevator guide barrel keeping plunger continuously engaged ({side})",
                    moving=False,
                    color=(0.42, 0.48, 0.56),
                    subsystem="underbed_elevator",
                )
            )
            contacts.append(ContactRule(guide_cyl_n, elev_ped_n, "mating"))

            guide_bush_n = f"elevator_guide_flange_bushing_{side}"
            parts.append(
                PartNode(
                    name=guide_bush_n,
                    shape=hollow_cylinder_along(10.0, 24.0, 14.3, axis="z"),
                    location=make_location((p.aperture_center_x_mm, ey, elev_base_z + 12.2 + guide_cyl_h + 5.2)),
                    category="cots-hardware",
                    material="pom_acetal",
                    description=f"Top flanged linear guide bushing collar on elevator barrel ({side})",
                    color=(0.82, 0.62, 0.24),
                    subsystem="underbed_elevator",
                )
            )
            contacts.append(ContactRule(guide_bush_n, guide_cyl_n, "mating"))
            contacts.append(ContactRule(guide_bush_n, f"elevator_lift_column_{side}", "sliding", min_clearance_mm=0.2))

            plunger_n = f"elevator_lift_column_{side}"
            parts.append(
                PartNode(
                    name=plunger_n,
                    shape=cylinder_along(plunger_len, 14.0, axis="z"),
                    location=make_location((p.aperture_center_x_mm, ey, plunger_z_base + plunger_len / 2.0)),
                    category="stock",
                    material="steel",
                    description=f"Under-aperture synchronized lift plunger column ({side}, retracts downward on power loss)",
                    moving=True,
                    color=(0.72, 0.76, 0.80),
                    subsystem="underbed_elevator",
                )
            )
            contacts.append(ContactRule(plunger_n, elev_ped_n, "mating"))
            contacts.append(ContactRule(plunger_n, guide_cyl_n, "sliding", min_clearance_mm=0.2))

            bc_parts, bc_contacts = build_magnetic_breakaway_collar(
                prefix=f"elev_force_limiter_{side}",
                origin=make_location((p.aperture_center_x_mm, ey, mag_col_z)),
                outer_radius_mm=24.0,
                moving=True,
            )
            parts.extend(bc_parts)
            contacts.extend(bc_contacts)
            contacts.append(ContactRule(plunger_n, f"elev_force_limiter_{side}_lower_seat_collar", "mating"))

        # Open-center lifting fork platen seated directly beneath cassette carrier trays (top at Z = 591.9 + lift_z!)
        platen_h = 18.0
        platen_z = mag_col_z + 18.2 + platen_h / 2.0  # 574.0 + 9.0 = 583.0 -> top at 592.0 + lift_z!
        platen_outer = cq.Workplane("XY").box(144.0, 304.0, platen_h)
        platen_hole = cq.Workplane("XY").box(118.0, 178.0, platen_h + 4.0)
        platen_n = "elevator_lift_platen"
        parts.append(
            PartNode(
                name=platen_n,
                shape=platen_outer.cut(platen_hole).val(),
                location=make_location((p.aperture_center_x_mm, 0.0, platen_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Open-center force-limited cassette lift fork (nominal <= {p.apply_force_ceiling_n:.0f} N ceiling)",
                moving=True,
                color=(0.24, 0.56, 0.78),
                subsystem="underbed_elevator",
                dxf_profile_2d=[(-72.0, -152.0), (72.0, -152.0), (72.0, 152.0), (-72.0, 152.0)],
                dxf_cutouts_2d=[[(-59.0, -89.0), (59.0, -89.0), (59.0, 89.0), (-59.0, 89.0)]],
                dxf_holes_2d=[
                    (-14.0, -130.0, 4.5), (14.0, -130.0, 4.5), (0.0, -116.0, 4.5), (0.0, -144.0, 4.5),
                    (-14.0, 130.0, 4.5), (14.0, 130.0, 4.5), (0.0, 116.0, 4.5), (0.0, 144.0, 4.5),
                ],
                dxf_name="m11_elevator_lift_platen",
            )
        )
        contacts.append(ContactRule(platen_n, "elev_force_limiter_front_upper_flange", "mating"))
        contacts.append(ContactRule(platen_n, "elev_force_limiter_rear_upper_flange", "mating"))

        # --- 5. Under-Deck Dual-Rail Linear Shuttle (Z = 560 mm) ---
        rail_len = w - 2.0 * f - 4.0
        rail_y_half = p.rail_spacing_y_mm / 2.0
        shuttle_x = pose.get("shuttle_x_mm", 0.0)
        bearing_bore = p.rail_diameter_mm + 2.0 * p.rail_radial_clearance_mm

        for side, sy in (("front", -1.0), ("rear", 1.0)):
            ry = sy * rail_y_half
            rname = f"shuttle_rail_{side}"
            parts.append(
                PartNode(
                    name=rname,
                    shape=cylinder_along(rail_len, p.rail_diameter_mm / 2.0, axis="x"),
                    location=make_location((0.0, ry, rail_z)),
                    category="stock",
                    material="steel",
                    description=f"Hardened {p.rail_diameter_mm:.0f} mm under-deck shuttle guide shaft ({side})",
                    color=(0.74, 0.78, 0.82),
                    subsystem="underbed_shuttle",
                )
            )
            for end, sx in (("left", -1.0), ("right", 1.0)):
                sup_n = f"shuttle_rail_support_{side}_{end}"
                parts.append(
                    PartNode(
                        name=sup_n,
                        shape=bored_block(26.0, 42.0, 46.0, p.rail_diameter_mm + 0.4, bore_axis="x"),
                        location=make_location((sx * (w / 2.0 - f - 13.2), ry, rail_z)),
                        category="printable-study",
                        material="petg",
                        description=f"Bored shuttle rail end block bolted to rail crossbeam ({side}_{end})",
                        color=(0.16, 0.58, 0.56),
                        subsystem="underbed_shuttle",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(sup_n, rname, "sliding", min_clearance_mm=0.15))
                contacts.append(ContactRule(sup_n, f"beam_rail_cross_{end}", "mating"))

                collar_n = f"shuttle_rail_stop_collar_{side}_{end}"
                parts.append(
                    PartNode(
                        name=collar_n,
                        shape=hollow_cylinder_along(10.0, p.rail_diameter_mm / 2.0 + 6.5, p.rail_diameter_mm / 2.0 + 0.2, axis="x"),
                        location=make_location((sx * (w / 2.0 - f - 31.6), ry, rail_z)),
                        category="cots-hardware",
                        material="steel",
                        description=f"Clamped shaft end-stop retaining collar ({side}_{end})",
                        color=(0.30, 0.34, 0.40),
                        subsystem="underbed_shuttle",
                    )
                )
                contacts.append(ContactRule(collar_n, sup_n, "mating"))
                contacts.append(ContactRule(collar_n, rname, "sliding", min_clearance_mm=0.15))

            # Twin sliding bearing blocks per rail carrying the 3-cassette shuttle frame
            for b_end, bx_off in (("left", -p.cassette_pitch_mm), ("right", p.cassette_pitch_mm)):
                bn = f"shuttle_bearing_{side}_{b_end}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=bored_block(42.0, 38.0, 36.0, bearing_bore, bore_axis="x"),
                        location=make_location((shuttle_x + bx_off, ry, rail_z)),
                        category="printable-study",
                        material="pom_acetal",
                        description=f"Low-friction POM linear bearing block ({side}_{b_end})",
                        moving=True,
                        color=(0.94, 0.62, 0.18),
                        subsystem="underbed_shuttle",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(bn, rname, "sliding", min_clearance_mm=p.rail_radial_clearance_mm - 0.03))

        # Rear-corridor shuttle NEMA-23 belt drive + idler pulley assembly (Y = 246 mm, clear of shuttle & rear beams)
        drv_y = 246.0
        drv_x_l = -(w / 2.0 - f - 28.2)
        drv_x_r = w / 2.0 - f - 25.2
        drv_brk_n = "shuttle_drive_motor_bracket"
        parts.append(
            PartNode(
                name=drv_brk_n,
                shape=bored_block(56.0, 54.0, 10.0, 31.0, bore_axis="z"),
                location=make_location((drv_x_l, drv_y, rail_z - 12.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Shuttle NEMA-23 drive motor mounting bracket bolted to left rail crossbeam",
                color=(0.42, 0.48, 0.56),
                subsystem="underbed_shuttle",
                dxf_profile_2d=[(-28.0, -27.0), (28.0, -27.0), (28.0, 27.0), (-28.0, 27.0)],
                dxf_holes_2d=[
                    (0.0, 0.0, 31.0),
                    (-23.57, -23.57, 5.5),
                    (23.57, -23.57, 5.5),
                    (23.57, 23.57, 5.5),
                    (-23.57, 23.57, 5.5),
                ],
                dxf_name="m11_shuttle_drive_motor_bracket",
            )
        )
        contacts.append(ContactRule(drv_brk_n, "beam_rail_cross_left", "mating"))

        drv_mot_n = "shuttle_drive_nema23_motor"
        parts.append(
            PartNode(
                name=drv_mot_n,
                shape=flanged_motor_mount(46.0, 48.0, 8.0, 24.0, axis="z"),
                location=make_location((drv_x_l, drv_y, rail_z - 17.2)),
                category="cots-hardware",
                material="steel",
                description="Base-corridor NEMA-23 shuttle linear drive motor",
                color=(0.22, 0.26, 0.32),
                subsystem="underbed_shuttle",
            )
        )
        contacts.append(ContactRule(drv_mot_n, drv_brk_n, "mating"))

        drv_pul_n = "shuttle_drive_timing_pulley"
        parts.append(
            PartNode(
                name=drv_pul_n,
                shape=timing_pulley(26.0, 12.0, 8.2, axis="z"),
                location=make_location((drv_x_l, drv_y, rail_z + 1.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged GT2 shuttle drive timing pulley on NEMA-23 shaft",
                color=(0.76, 0.80, 0.84),
                subsystem="underbed_shuttle",
            )
        )
        contacts.append(ContactRule(drv_pul_n, drv_mot_n, "sliding", min_clearance_mm=0.05))
        contacts.append(ContactRule(drv_pul_n, drv_brk_n, "mating"))

        idl_brk_n = "shuttle_idler_bracket"
        parts.append(
            PartNode(
                name=idl_brk_n,
                shape=bored_block(50.0, 50.0, 10.0, 8.4, bore_axis="z"),
                location=make_location((drv_x_r, drv_y, rail_z - 12.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Shuttle return belt idler tension bracket bolted to right rail crossbeam",
                color=(0.42, 0.48, 0.56),
                subsystem="underbed_shuttle",
                dxf_profile_2d=[(-25.0, -25.0), (25.0, -25.0), (25.0, 25.0), (-25.0, 25.0)],
                dxf_holes_2d=[
                    (0.0, 0.0, 8.4),
                    (-18.0, -18.0, 5.5),
                    (18.0, -18.0, 5.5),
                    (18.0, 18.0, 5.5),
                    (-18.0, 18.0, 5.5),
                ],
                dxf_name="m11_shuttle_idler_bracket",
            )
        )
        contacts.append(ContactRule(idl_brk_n, "beam_rail_cross_right", "mating"))

        idl_pin_n = "shuttle_idler_axle_pin"
        parts.append(
            PartNode(
                name=idl_pin_n,
                shape=cylinder_along(28.0, 4.0, axis="z"),
                location=make_location((drv_x_r, drv_y, rail_z - 3.0)),
                category="cots-hardware",
                material="steel",
                description="8 mm steel axle pin for shuttle belt return idler pulley",
                color=(0.74, 0.78, 0.82),
                subsystem="underbed_shuttle",
            )
        )
        contacts.append(ContactRule(idl_pin_n, idl_brk_n, "sliding", min_clearance_mm=0.1))

        idl_pul_n = "shuttle_idler_timing_pulley"
        parts.append(
            PartNode(
                name=idl_pul_n,
                shape=timing_pulley(26.0, 12.0, 8.2, axis="z"),
                location=make_location((drv_x_r, drv_y, rail_z + 1.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged GT2 shuttle belt return idler pulley",
                color=(0.76, 0.80, 0.84),
                subsystem="underbed_shuttle",
            )
        )
        contacts.append(ContactRule(idl_pul_n, idl_pin_n, "sliding", min_clearance_mm=0.05))
        contacts.append(ContactRule(idl_pul_n, idl_brk_n, "mating"))

        # Shuttle side stringers (front/rear beams supporting all 3 cassette trays at Z_top = 592.2 mm)
        shuttle_span_x = 2.0 * p.cassette_pitch_mm + 198.0
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            str_n = f"shuttle_stringer_{side}"
            parts.append(
                PartNode(
                    name=str_n,
                    shape=cq.Workplane("XY").box(shuttle_span_x, 38.0, 14.0).val(),
                    location=make_location((shuttle_x, sy * rail_y_half, rail_z + 25.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Under-deck shuttle carrier stringer ({side})",
                    moving=True,
                    color=(0.20, 0.48, 0.76),
                    subsystem="underbed_shuttle",
                    dxf_profile_2d=[
                        (-shuttle_span_x / 2.0, -19.0),
                        (shuttle_span_x / 2.0, -19.0),
                        (shuttle_span_x / 2.0, 19.0),
                        (-shuttle_span_x / 2.0, 19.0),
                    ],
                    dxf_holes_2d=[(-p.cassette_pitch_mm, 0.0, 5.5), (p.cassette_pitch_mm, 0.0, 5.5)],
                    dxf_name=f"m11_shuttle_stringer_{side}",
                )
            )
            contacts.append(ContactRule(str_n, f"shuttle_bearing_{side}_left", "mating"))
            contacts.append(ContactRule(str_n, f"shuttle_bearing_{side}_right", "mating"))

        # Outer shuttle end tie-bars (strictly outboard of Cassette A/C trays by >= 3 mm) + interior bay cleats
        for idx, dx_bar in enumerate((-p.cassette_pitch_mm - 94.0, p.cassette_pitch_mm + 94.0)):
            bar_n = f"shuttle_end_tie_{idx + 1}"
            parts.append(
                PartNode(
                    name=bar_n,
                    shape=cq.Workplane("XY").box(10.0, p.rail_spacing_y_mm - 38.4, 14.0).val(),
                    location=make_location((shuttle_x + dx_bar, 0.0, rail_z + 25.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Shuttle outer structural end tie bar #{idx + 1}",
                    moving=True,
                    color=(0.30, 0.54, 0.78),
                    subsystem="underbed_shuttle",
                )
            )
            contacts.append(ContactRule(bar_n, "shuttle_stringer_front", "mating"))
            contacts.append(ContactRule(bar_n, "shuttle_stringer_rear", "mating"))

        for idx, dx_c in enumerate((-p.cassette_pitch_mm / 2.0, p.cassette_pitch_mm / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                cl_n = f"shuttle_bay_cleat_{idx + 1}_{side}"
                parts.append(
                    PartNode(
                        name=cl_n,
                        shape=cq.Workplane("XY").box(10.0, 34.0, 10.0).val(),
                        location=make_location((shuttle_x + dx_c, sy * rail_y_half, rail_z + 37.4)),
                        category="printable-study",
                        material="pom_acetal",
                        description=f"Cassette pocket indexing cleat #{idx + 1} ({side})",
                        moving=True,
                        color=(0.30, 0.54, 0.78),
                        subsystem="underbed_shuttle",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(cl_n, f"shuttle_stringer_{side}", "mating"))

        # --- 6. Three Removable Quick-Release Washdown Cassettes ---
        # All 3 carrier trays rest directly on shuttle_stringer_front/rear (Z_bot = 592.4 mm) at lift_z = 0
        # and engage elevator_lift_platen (Z_top = 592.0 mm, 0.4 mm clean sliding clearance) when indexed!
        base_cassette_z = 592.4
        pos_map = self._shuttle_positions(p)

        def cassette_z(dx_local: float) -> float:
            world_x = shuttle_x + dx_local
            return base_cassette_z + (lift_z if abs(world_x - p.aperture_center_x_mm) < 6.0 else 0.0)

        # Cassette A (dx = -pitch): Peel & Twist-Seal mounted on open-center carrier ring resting on stringers
        ca_x = shuttle_x - p.cassette_pitch_mm
        ca_z = cassette_z(-p.cassette_pitch_mm)
        ca_tray_n = "cass_a_carrier_frame"
        ca_outer = cq.Workplane("XY").box(172.0, 388.0, 8.0)
        ca_hole = cq.Workplane("XY").box(128.0, 128.0, 12.0)
        parts.append(
            PartNode(
                name=ca_tray_n,
                shape=ca_outer.cut(ca_hole).val(),
                location=make_location((ca_x, 0.0, ca_z + 4.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Open-center Peel & Twist-Seal cassette carrier frame seated on shuttle stringers",
                moving=True,
                color=(0.42, 0.50, 0.58),
                subsystem="peel_and_waste_bagger",
                dxf_profile_2d=[(-86.0, -194.0), (86.0, -194.0), (86.0, 194.0), (-86.0, 194.0)],
                dxf_cutouts_2d=[[(-64.0, -64.0), (64.0, -64.0), (64.0, 64.0), (-64.0, 64.0)]],
                dxf_holes_2d=[(-68.0, -172.0, 5.5), (68.0, -172.0, 5.5), (68.0, 172.0, 5.5), (-68.0, 172.0, 5.5)],
                dxf_name="m11_cass_a_carrier_frame",
            )
        )
        ca_parts, ca_contacts = build_peel_and_waste_bagger(
            prefix="cass_a_peel",
            origin=make_location((ca_x, 0.0, ca_z + 116.4)),
            peel_angle_deg=pose.get("peel_deg", 0.0),
            flap_open_deg=pose.get("peel_deg", 0.0) * 1.4,
            include_bin=False,
            moving_rockers=True,
            moving_chute=True,
        )
        parts.extend(ca_parts)
        contacts.extend(ca_contacts)
        contacts.append(ContactRule(ca_tray_n, "cass_a_peel_twist_seal_liner_ring", "mating"))

        # Cassette B (dx = 0): Wash-Wipe-Dry seated flush on full-span carrier tray
        cb_x = shuttle_x
        cb_z = cassette_z(0.0)
        cb_tray_n = "cass_b_carrier_tray"
        parts.append(
            PartNode(
                name=cb_tray_n,
                shape=rounded_plate(176.0, 388.0, 8.0, corner_r_mm=8.0),
                location=make_location((cb_x, 0.0, cb_z + 4.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Wash-Wipe-Dry cassette carrier tray seated on shuttle stringers",
                moving=True,
                color=(0.42, 0.50, 0.58),
                subsystem="wash_dry_manifold",
                dxf_profile_2d=[(-88.0, -194.0), (88.0, -194.0), (88.0, 194.0), (-88.0, 194.0)],
                dxf_holes_2d=[
                    (-68.0, -172.0, 5.5), (68.0, -172.0, 5.5), (68.0, 172.0, 5.5), (-68.0, 172.0, 5.5),
                    (-36.0, -45.0, 4.5), (-36.0, 45.0, 4.5), (53.0, -45.0, 4.5), (53.0, 45.0, 4.5),
                ],
                dxf_name="m11_cass_b_carrier_tray",
            )
        )
        wipe_parts, wipe_contacts = build_wipe_web_cassette(
            prefix="cass_b_wipe",
            origin=make_location((cb_x - 36.0, 0.0, cb_z + 28.4)),
            web_width_mm=86.0,
            compact=True,
            moving=True,
        )
        parts.extend(wipe_parts)
        contacts.extend(wipe_contacts)
        wd_parts, wd_contacts = build_wash_dry_manifold(
            prefix="cass_b_washdry",
            origin=make_location((cb_x + 53.0, 0.0, cb_z + 30.2)),
            bar_width_y_mm=86.0,
            include_mixing_valve=False,
            moving=True,
        )
        parts.extend(wd_parts)
        contacts.extend(wd_contacts)
        contacts.append(ContactRule(cb_tray_n, "cass_b_wipe_cassette_housing", "mating"))
        contacts.append(ContactRule(cb_tray_n, "cass_b_washdry_manifold_bridge", "mating"))

        # Cassette C (dx = +pitch): Pre-Spread Diaper Apply Cradle seated flush on full-span carrier tray
        cc_x = shuttle_x + p.cassette_pitch_mm
        cc_z = cassette_z(+p.cassette_pitch_mm)
        cc_tray_n = "cass_c_carrier_tray"
        parts.append(
            PartNode(
                name=cc_tray_n,
                shape=rounded_plate(172.0, 388.0, 8.0, corner_r_mm=8.0),
                location=make_location((cc_x, 0.0, cc_z + 4.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Pre-spread diaper apply cassette carrier tray seated on shuttle stringers",
                moving=True,
                color=(0.42, 0.50, 0.58),
                subsystem="diaper_magazine_and_cradle",
                dxf_profile_2d=[(-86.0, -194.0), (86.0, -194.0), (86.0, 194.0), (-86.0, 194.0)],
                dxf_holes_2d=[
                    (-68.0, -172.0, 5.5), (68.0, -172.0, 5.5), (68.0, 172.0, 5.5), (-68.0, 172.0, 5.5),
                    (-45.0, 0.0, 4.5), (45.0, 0.0, 4.5),
                ],
                dxf_name="m11_cass_c_carrier_tray",
            )
        )
        cc_parts, cc_contacts = build_diaper_cradle(
            prefix="cass_c_apply",
            origin=make_location((cc_x, 0.0, cc_z + 8.2)),
            diaper_mode=p.diaper_mode,
            wing_fold_deg=pose.get("wing_fold_deg", 0.0),
            moving=True,
        )
        parts.extend(cc_parts)
        contacts.extend(cc_contacts)
        contacts.append(ContactRule(cc_tray_n, "cass_c_apply_contoured_saddle", "mating"))

        # Register intentional mating between shuttle stringers, elevator platen, and cassette carrier trays
        for cname in (ca_tray_n, cb_tray_n, cc_tray_n):
            contacts.append(ContactRule(cname, "shuttle_stringer_front", "mating", note="Cassette tray rests on front stringer"))
            contacts.append(ContactRule(cname, "shuttle_stringer_rear", "mating", note="Cassette tray rests on rear stringer"))
            contacts.append(ContactRule(platen_n, cname, "sliding", min_clearance_mm=0.2, note="Elevator fork engages active cassette tray underside"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"shuttle_positions_mm": pos_map},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M11Params)
        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": "shuttle_x", "type": "slide", "axis": [1, 0, 0], "range_mm": [-180.0, 260.0]},
                {"name": "elevator_z", "type": "slide", "axis": [0, 0, 1], "range_mm": [0.0, params.lift_stroke_mm]},
                {"name": "thigh_bolster_tilt", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, params.thigh_tilt_max_deg]},
                {"name": "cassette_actuation", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, 28.0]},
            ],
            actuators=[
                {"name": "shuttle_drive", "joint": "shuttle_x", "location": "under_deck"},
                {"name": "elevator_drive", "joint": "elevator_z", "force_limit_n": params.apply_force_ceiling_n},
                {"name": "thigh_cam_drive", "joint": "thigh_bolster_tilt", "location": "under_deck"},
            ],
            passive_safety_features=[
                "zero_overhead_mechanism",
                "seamless_open_perineal_window_no_closing_slats",
                "downward_gravity_plus_spring_power_loss_retraction",
                "calibrated_magnetic_force_limiter_10n_assumption",
                "one_way_ratchet_wipe_web_cassette",
            ],
            overhead_moving_mass_kg=0.0,
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
