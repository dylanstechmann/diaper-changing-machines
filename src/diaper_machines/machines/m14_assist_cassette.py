"""Wave 2 — M14: Co-Designed Mechanical Assist Cassette Cradle (Zero-Electronics Tabletop Aid & Shared Fixture).

Clean-sheet non-humanoid tabletop concept serving BOTH as a standalone zero-electronics
caregiver aid AND as the shared co-designed benchmark fixture (bare humanoid vs.
humanoid + M14 fixture vs. purpose-built non-humanoids):
- ZERO motors, ZERO electronics (``active_dof = 0``, ``manual_dof = 3``)
- Compact low-profile tabletop cradle (~880 x 540 x 330 mm overall height) resting at z = 0
  with normalized washdown elastomer bed, tapered side bolsters, and open perineal service window
- Curved spring-loaded diaper wrap-wings with calibrated torsion-spring force cap (<= 12 N)
  and oversized high-contrast parallel-jaw / hand ergonomic release handles
- Foot-actuated continuous wipe-web roller: compact hinged foot treadle coupled via arched
  Bowden cable conduit to a one-way ratcheted continuous wipe-web cassette (fresh web per press)
- Under-window baffled sealed drop chute with hinged odor-flap interlock draining into a
  compact front-removable sealed soiled waste drawer.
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
    build_bay_interlock_latch,
    build_changing_bed,
    build_diaper_cradle,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    cylinder_along,
    extruded_polygon,
    hollow_cylinder_along,
    rounded_plate,
    stadium_2d,
    torsion_spring_barrel,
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


class M14Params(BaseMachineParams):
    cradle_length_mm: float = Field(default=880.0, ge=820.0, le=1000.0)
    cradle_width_mm: float = Field(default=500.0, ge=460.0, le=580.0)
    deck_height_mm: float = Field(default=228.0, ge=195.0, le=270.0)
    pad_length_mm: float = Field(default=820.0, ge=780.0, le=920.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=520.0)
    aperture_center_x_mm: float = Field(default=95.0, ge=40.0, le=150.0)
    wrap_wing_max_fold_deg: float = Field(default=26.0, ge=10.0, le=45.0)
    wrap_spring_force_n: float = Field(default=8.5, ge=2.0, le=20.0)
    treadle_max_angle_deg: float = Field(default=16.0, ge=6.0, le=26.0)
    wipe_advance_per_press_mm: float = Field(default=38.0, ge=10.0, le=80.0)
    max_tabletop_height_mm: float = Field(default=360.0, ge=300.0, le=440.0)

    @model_validator(mode="after")
    def check_m14_params(self) -> "M14Params":
        if self.pad_length_mm > self.cradle_length_mm - 20.0:
            raise ValueError("cradle_length_mm must exceed pad_length_mm + 20 mm")
        if self.pad_width_mm > self.cradle_width_mm - 20.0:
            raise ValueError("cradle_width_mm must exceed pad_width_mm + 20 mm")
        return self


class M14AssistCassetteBuilder:
    machine_id = "m14"
    display_name = "M14 Co-Designed Mechanical Assist Cassette Cradle (Zero-Electronics)"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M14Params:
        return M14Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M14Params:
        cfg_path = root / "configs" / "m14.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M14Params.model_validate(data)

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M14Params)
        wmax = params.wrap_wing_max_fold_deg
        tmax = params.treadle_max_angle_deg
        return [
            MotionPhase(
                name="load_clip",
                start_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                end_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 20.0, "drawer_pull_mm": 0.0},
                description="Place occupant on tabletop cradle and actuate side tab-peel rockers to drop soiled diaper into chute",
            ),
            MotionPhase(
                name="foot_wipe_advance",
                start_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 20.0, "drawer_pull_mm": 0.0},
                end_pose={"wing_fold_deg": 0.0, "treadle_deg": 0.0, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                description="Depress foot treadle via Bowden cable to ratchet fresh clean wipe web over compliant roller",
            ),
            MotionPhase(
                name="spring_wing_wrap",
                start_pose={"wing_fold_deg": 0.0, "treadle_deg": 0.0, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                end_pose={"wing_fold_deg": wmax, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                description="Release curved spring-loaded wrap-wings (<= 12 N cap) to fold pre-clipped diaper cleanly around waist",
            ),
            MotionPhase(
                name="service_drawer_check",
                start_pose={"wing_fold_deg": wmax, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                end_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 65.0},
                description="Reset spring wrap-wings and unlatch front sealed soiled waste drawer for empty",
            ),
            MotionPhase(
                name="retract_stow",
                start_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 65.0},
                end_pose={"wing_fold_deg": 0.0, "treadle_deg": tmax, "peel_deg": 0.0, "drawer_pull_mm": 0.0},
                description="Seat sealed waste drawer flush against mechanical odor-flap interlock",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M14Params)
        bed_origin = make_location((0.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=params.aperture_center_x_mm,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M14Params)
        failures: list[dict[str, Any]] = []
        # Check spring-loaded wrap-wing closing force safety ceiling (<= 12 N nominal assumption)
        if params.wrap_spring_force_n > 12.0 + 1e-9:
            failures.append(
                {
                    "check": "m14_wrap_wing_spring_force_ceiling",
                    "wrap_spring_force_n": params.wrap_spring_force_n,
                    "max_allowed_n": 12.0,
                    "message": "Spring-loaded wrap-wing closure force exceeds 12 N safe tactile cap.",
                }
            )
        # Compact tabletop height check (deck + bolster height = deck_height_mm + 16 + 92)
        est_height_mm = params.deck_height_mm + 108.0
        if est_height_mm > params.max_tabletop_height_mm + 1e-6:
            failures.append(
                {
                    "check": "m14_tabletop_height_limit",
                    "estimated_height_mm": round(est_height_mm, 2),
                    "limit_mm": params.max_tabletop_height_mm,
                }
            )
        # Wipe roller circumference advance verification (R_roller=11.5 mm -> 1 ratchet stroke >= 25 mm fresh web)
        roller_rot_deg = math.degrees(params.wipe_advance_per_press_mm / 11.5)
        if params.wipe_advance_per_press_mm < 25.0:
            failures.append(
                {
                    "check": "m14_wipe_web_advance",
                    "wipe_advance_per_press_mm": params.wipe_advance_per_press_mm,
                    "required_min_mm": 25.0,
                }
            )

        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": 0,
            "manual_dof": 3,
            "motors_count": 0,
            "electronics_count": 0,
            "tabletop_height_mm": round(est_height_mm, 2),
            "wrap_wing_spring_force_n": params.wrap_spring_force_n,
            "wipe_advance_per_press_mm": params.wipe_advance_per_press_mm,
            "wipe_roller_advance_deg": round(roller_rot_deg, 2),
            "humanoid_fixture_interface": {
                "parallel_jaw_handle_width_mm": 22.0,
                "single_stroke_wing_release": (params.diaper_mode == "indexed_cassette"),
                "deterministic_registration_pins": (params.diaper_mode == "indexed_cassette"),
            },
            "home_ergonomics": {
                "dresser_edge_retention_clamps_mm": [18.0, 38.0],
                "single_person_carryable_target_kg": 23.0,
            },
            "power_loss_retraction_direction": "inherently_unpowered_zero_electronics_tabletop_cradle",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M14Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        L, W, H = p.cradle_length_mm, p.cradle_width_mm, p.deck_height_mm
        foot_h = 10.0
        base_t = 12.0
        wall_t = 16.0
        side_h = H - foot_h - base_t

        # --- 1. Compact Low-Profile Tabletop Cradle Chassis (Z = 0 .. deck_height_mm) ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"tabletop_pad_{sx_n}_{sy_n}"
                fx = sx * (L / 2.0 - 46.0)
                fy = sy * (W / 2.0 - 42.0)
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 24.0, axis="z"),
                        location=make_location((fx, fy, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Non-slip silicone tabletop grip foot ({sx_n}_{sy_n})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="tabletop_chassis",
                    )
                )
                fc_n = f"tabletop_foot_collar_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fc_n,
                        shape=hollow_cylinder_along(6.0, 28.0, 24.2, axis="z"),
                        location=make_location((fx, fy, foot_h - 3.0)),
                        category="cots-hardware",
                        material="steel",
                        description=f"Stainless tabletop grip-foot retention collar ({sx_n}_{sy_n})",
                        color=(0.70, 0.74, 0.78),
                        subsystem="tabletop_chassis",
                    )
                )
                contacts.append(ContactRule(fc_n, fn, "sliding", min_clearance_mm=0.1))
                contacts.append(ContactRule(fc_n, "cradle_base_plinth", "mating"))

        base_n = "cradle_base_plinth"
        ap_x = p.aperture_center_x_mm
        plinth_holes = [
            (sx * (L / 2.0 - 46.0), sy * (W / 2.0 - 42.0), 6.4)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ] + [
            (sx * 260.0 + ox, W / 2.0 - 14.0, 5.5)
            for sx in (-1.0, 1.0)
            for ox in (-10.0, 10.0)
        ] + [
            (ap_x + sx * 109.0, -118.6 + oy, 5.5)
            for sx in (-1.0, 1.0)
            for oy in (-80.0, 80.0)
        ]
        parts.append(
            PartNode(
                name=base_n,
                shape=rounded_plate(L, W, base_t, corner_r_mm=16.0),
                location=make_location((0.0, 0.0, foot_h + base_t / 2.0)),
                category="fabricated-study",
                material="birch_ply",
                description=f"Compact tabletop cradle baseplate ({L:.0f}x{W:.0f} mm)",
                color=(0.86, 0.78, 0.66),
                subsystem="tabletop_chassis",
                dxf_profile_2d=_rounded_rect_2d(L, W, 16.0),
                dxf_holes_2d=plinth_holes,
                dxf_name="m14_cradle_base_plinth",
            )
        )
        for sx_n in ("left", "right"):
            for sy_n in ("front", "rear"):
                contacts.append(ContactRule(base_n, f"tabletop_pad_{sx_n}_{sy_n}", "mating"))

        # Twin rear dresser-edge anti-slide retention C-clamp brackets + silicone lip pads (18-38 mm home dresser lip)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            cl_n = f"dresser_edge_clamp_{side}"
            parts.append(
                PartNode(
                    name=cl_n,
                    shape=cq.Workplane("XY").box(36.0, 14.0, 22.0).val(),
                    location=make_location((sx * 260.0, W / 2.0 + 7.2, 11.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Rear home dresser-edge anti-slide retention C-clamp bracket ({side}, 18-38 mm lip)",
                    color=(0.42, 0.46, 0.52),
                    subsystem="tabletop_chassis",
                )
            )
            cp_n = f"dresser_clamp_pad_{side}"
            parts.append(
                PartNode(
                    name=cp_n,
                    shape=cq.Workplane("XY").box(30.0, 8.0, 9.6).val(),
                    location=make_location((sx * 260.0, W / 2.0 - 4.0, 4.9)),
                    category="elastomer-study",
                    material="silicone_shore30a",
                    description=f"Non-marring silicone dresser-edge anti-slide bumper pad ({side})",
                    color=(0.24, 0.27, 0.30),
                    subsystem="tabletop_chassis",
                )
            )
            contacts.append(ContactRule(cl_n, base_n, "mating"))
            contacts.append(ContactRule(cp_n, base_n, "mating"))
            contacts.append(ContactRule(cp_n, cl_n, "mating"))

        # Left, right, and rear structural enclosure walls (front center stays open for slide-out waste drawer!)
        end_w_y = W - 28.0
        for side, sx in (("left", -1.0), ("right", 1.0)):
            wn = f"cradle_end_wall_{side}"
            ew_holes = [
                (hy, hz, 5.5)
                for hy in (-180.0, 0.0, 180.0)
                for hz in (-(side_h / 2.0 - 18.0), side_h / 2.0 - 18.0)
            ]
            if side == "right":
                ew_holes.extend([(-48.0, side_h / 2.0 - 22.0, 5.5), (48.0, side_h / 2.0 - 22.0, 5.5)])
            parts.append(
                PartNode(
                    name=wn,
                    shape=cq.Workplane("XY").box(wall_t, end_w_y, side_h).val(),
                    location=make_location((sx * (L / 2.0 - wall_t / 2.0 - 12.0), 0.0, foot_h + base_t + side_h / 2.0)),
                    category="fabricated-study",
                    material="birch_ply",
                    description=f"Tabletop cradle structural end wall ({side})",
                    color=(0.84, 0.76, 0.64),
                    subsystem="tabletop_chassis",
                    dxf_profile_2d=_rect_2d(end_w_y, side_h),
                    dxf_holes_2d=ew_holes,
                    dxf_name=f"m14_cradle_end_wall_{side}",
                )
            )
            contacts.append(ContactRule(wn, base_n, "mating"))

        rear_w_n = "cradle_rear_wall"
        rear_w_x = L - 2.0 * wall_t - 26.0
        cradle_x = ap_x + 158.0  # 253 mm (strictly clear of perineal aperture [15..175] and head/torso!)
        rear_holes = [
            (hx, hz, 5.5)
            for hx in (-350.0, 0.0, 350.0)
            for hz in (-(side_h / 2.0 - 18.0), side_h / 2.0 - 18.0)
        ] + [(cradle_x, side_h / 2.0 - 10.0, 5.5)]
        parts.append(
            PartNode(
                name=rear_w_n,
                shape=cq.Workplane("XY").box(rear_w_x, wall_t, side_h).val(),
                location=make_location((0.0, W / 2.0 - wall_t / 2.0 - 10.0, foot_h + base_t + side_h / 2.0)),
                category="fabricated-study",
                material="birch_ply",
                description="Tabletop cradle rear enclosure wall",
                color=(0.84, 0.76, 0.64),
                subsystem="tabletop_chassis",
                dxf_profile_2d=_rect_2d(rear_w_x, side_h),
                dxf_holes_2d=rear_holes,
                dxf_name="m14_cradle_rear_wall",
            )
        )
        contacts.append(ContactRule(rear_w_n, base_n, "mating"))
        contacts.append(ContactRule(rear_w_n, "cradle_end_wall_left", "mating"))
        contacts.append(ContactRule(rear_w_n, "cradle_end_wall_right", "mating"))

        # Front split cheek walls framing the slide-out waste drawer opening around X = aperture_center_x_mm +- 110 mm
        left_front_x0 = -(L / 2.0 - wall_t - 13.0)
        left_front_x1 = ap_x - 114.0
        right_front_x0 = ap_x + 114.0
        right_front_x1 = L / 2.0 - wall_t - 13.0
        for side, x0, x1 in (("left", left_front_x0, left_front_x1), ("right", right_front_x0, right_front_x1)):
            fw_n = f"cradle_front_wall_{side}"
            fw_span = x1 - x0
            fw_holes = [
                (hx, hz, 5.5)
                for hx in (-(fw_span / 2.0 - 24.0), fw_span / 2.0 - 24.0)
                for hz in (-(side_h / 2.0 - 18.0), side_h / 2.0 - 18.0)
            ]
            if side == "left":
                fw_holes.extend(
                    [
                        (fw_span / 2.0 - 16.0, -(side_h / 2.0) + 18.0, 5.5),
                        (fw_span / 2.0 - 16.0, -(side_h / 2.0) + 34.0, 5.5),
                    ]
                )
            parts.append(
                PartNode(
                    name=fw_n,
                    shape=cq.Workplane("XY").box(fw_span, wall_t, side_h).val(),
                    location=make_location((0.5 * (x0 + x1), -(W / 2.0 - wall_t / 2.0 - 10.0), foot_h + base_t + side_h / 2.0)),
                    category="fabricated-study",
                    material="birch_ply",
                    description=f"Tabletop cradle front wall framing waste drawer bay ({side})",
                    color=(0.84, 0.76, 0.64),
                    subsystem="tabletop_chassis",
                    dxf_profile_2d=_rect_2d(fw_span, side_h),
                    dxf_holes_2d=fw_holes,
                    dxf_name=f"m14_cradle_front_wall_{side}",
                )
            )
            contacts.append(ContactRule(fw_n, base_n, "mating"))
            contacts.append(ContactRule(fw_n, f"cradle_end_wall_{side}", "mating"))

        # --- 2. Normalized Seamless Changing Bed with Open Perineal Window ---
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((0.0, 0.0, H)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            deck_material="birch_ply",
            include_perineal_aperture=True,
            aperture_center_x_mm=ap_x,
            aperture_length_mm=160.0,
            aperture_width_mm=168.0,
            include_thigh_tilt_bolster=False,
        )
        # Attach multi-layer CNC birch deck DXF (OUTER_PROFILE + rounded-stadium INNER_CUTOUTS + HOLES)
        deck_x = p.pad_length_mm + 24.0
        deck_y = p.pad_width_mm + 24.0
        ap_cutout_2d = [(round(x + ap_x, 4), round(y, 4)) for x, y in stadium_2d(176.0, 184.0, segments=10)]
        deck_holes = [
            (hx, hy, 5.5)
            for hx in (-394.0, 0.0, 394.0)
            for hy in (-220.0, 220.0)
        ] + [
            (ap_x + sx * 98.0, sy * 16.0, 5.5)
            for sx in (-1.0, 1.0)
            for sy in (-1.0, 1.0)
        ] + [
            (cradle_x, hy, 5.5)
            for hy in (-195.0, -65.0, 65.0, 195.0)
        ]
        for bp in bed_parts:
            if bp.name == "bed_structural_deck":
                bp.dxf_profile_2d = _rounded_rect_2d(deck_x, deck_y, 14.0)
                bp.dxf_cutouts_2d = [ap_cutout_2d]
                bp.dxf_holes_2d = deck_holes
                bp.dxf_name = "m14_bed_structural_deck"
                break
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        for wn in ("cradle_end_wall_left", "cradle_end_wall_right", "cradle_rear_wall", "cradle_front_wall_left", "cradle_front_wall_right"):
            contacts.append(ContactRule("bed_structural_deck", wn, "mating"))

        # --- 3. Curved Spring-Loaded Diaper Wrap-Wings & Co-Designed Ergonomic Pull Handles ---
        wing_fold = pose.get("wing_fold_deg", 0.0)
        bridge_n = "wrap_cradle_support_bar"
        bridge_len = W - 2.0 * wall_t - 26.0
        parts.append(
            PartNode(
                name=bridge_n,
                shape=cq.Workplane("XY").box(24.0, bridge_len, 12.0).val(),
                location=make_location((cradle_x, 0.0, H - 6.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Under-deck stiffening rib beneath spring-loaded diaper wrap-wing cradle",
                color=(0.56, 0.62, 0.68),
                subsystem="diaper_magazine_and_cradle",
                dxf_profile_2d=_rect_2d(24.0, bridge_len),
                dxf_holes_2d=[(0.0, hy, 5.5) for hy in (-195.0, -65.0, 65.0, 195.0)],
                dxf_name="m14_wrap_cradle_support_bar",
            )
        )
        contacts.append(ContactRule(bridge_n, rear_w_n, "mating"))
        contacts.append(ContactRule(bridge_n, "cradle_front_wall_right", "mating"))
        contacts.append(ContactRule(bridge_n, "bed_structural_deck", "mating"))

        cradle_parts, cradle_contacts = build_diaper_cradle(
            prefix="assist_cradle",
            origin=make_location((cradle_x, 0.0, H + 40.4)),
            diaper_mode=p.diaper_mode,
            wing_fold_deg=wing_fold,
            moving=True,
        )
        parts.extend(cradle_parts)
        contacts.extend(cradle_contacts)
        contacts.append(ContactRule("assist_cradle_contoured_saddle", "bed_elastomer_mattress", "mating"))

        # High-contrast ergonomic parallel-jaw / hand release grip bars seated FLUSH atop deck & outside drain rim
        rim_outer_y = (p.pad_width_mm + 20.0) / 2.0  # 240.0 mm
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            hn = f"fixture_grip_handle_{side}"
            parts.append(
                PartNode(
                    name=hn,
                    shape=rounded_plate(84.0, 22.0, 24.0, corner_r_mm=6.0),
                    location=make_location((cradle_x, sy * (rim_outer_y + 11.2), H + 16.2 + 12.0)),
                    category="printable-study",
                    material="petg",
                    description=f"High-contrast 22 mm ergonomic / parallel-jaw wing release grip handle ({side})",
                    color=(0.94, 0.56, 0.16),
                    subsystem="humanoid_fixture",
                    printable=True,
                )
            )
            contacts.append(ContactRule(hn, "bed_structural_deck", "mating"))
            contacts.append(ContactRule(hn, f"bed_drain_rim_{side}", "mating"))
            contacts.append(ContactRule(hn, f"bed_containment_bolster_{side}", "mating"))

            ts_n = f"wrap_wing_torsion_spring_{side}"
            parts.append(
                PartNode(
                    name=ts_n,
                    shape=torsion_spring_barrel(18.0, 8.0, 26.0, tang_len_mm=8.0, axis="x"),
                    location=make_location(
                        (cradle_x - 62.0, sy * (rim_outer_y + 11.2), H + 16.2 + 10.5),
                        rot_axis=(1.0, 0.0, 0.0),
                        rot_deg=135.0,
                    ),
                    category="cots-hardware",
                    material="steel",
                    description=f"Calibrated <= {p.wrap_spring_force_n:.1f} N wrap-wing torsion spring barrel ({side})",
                    color=(0.72, 0.76, 0.80),
                    subsystem="diaper_magazine_and_cradle",
                )
            )
            contacts.append(ContactRule(ts_n, "bed_structural_deck", "mating"))
            contacts.append(ContactRule(ts_n, f"bed_drain_rim_{side}", "mating"))
            contacts.append(ContactRule(ts_n, f"bed_containment_bolster_{side}", "mating"))

        # --- 4. Sealed Gravity Drop Chute + Slide-Out Soiled Waste Cassette Drawer (Under Aperture) ---
        peel_deg = pose.get("peel_deg", 0.0)
        drawer_pull = pose.get("drawer_pull_mm", 0.0)
        # Seat drop chute throat cleanly below aperture collar (collar bottom at H - 2.0; rockers rise +48 mm above chute origin!)
        chute_origin_z = H - 54.0
        chute_parts, chute_contacts = build_peel_and_waste_bagger(
            prefix="cradle_chute",
            origin=make_location((ap_x, 0.0, chute_origin_z)),
            peel_angle_deg=peel_deg,
            flap_open_deg=peel_deg * 1.4,
            include_bin=False,
            moving_rockers=True,
            moving_chute=False,
        )
        parts.extend(chute_parts)
        contacts.extend(chute_contacts)

        # Twin structural drop-chute hanger brackets bolting chute throat cleanly up to aperture collar & deck underside
        for side, sx in (("left", -1.0), ("right", 1.0)):
            hng_n = f"cradle_chute_deck_hanger_{side}"
            hng_z0 = chute_origin_z - 42.0
            hng_z1 = H - 2.2  # flush 0.2 mm below bed_aperture_soft_collar bottom (H - 2.0)
            hng_h = hng_z1 - hng_z0
            parts.append(
                PartNode(
                    name=hng_n,
                    shape=cq.Workplane("XY").box(10.0, 48.0, hng_h).val(),
                    location=make_location((ap_x + sx * 80.2, 0.0, hng_z0 + hng_h / 2.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Drop chute structural hanger bracket mated under aperture collar ({side})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="peel_and_waste_bagger",
                    dxf_profile_2d=_rect_2d(48.0, hng_h),
                    dxf_holes_2d=[(hy, hz, 5.5) for hy in (-16.0, 16.0) for hz in (-(hng_h / 2.0 - 12.0), hng_h / 2.0 - 12.0)],
                    dxf_name=f"m14_cradle_chute_deck_hanger_{side}",
                )
            )
            contacts.append(ContactRule(hng_n, "bed_aperture_soft_collar", "mating"))
            contacts.append(ContactRule(hng_n, "bed_structural_deck", "mating"))
            contacts.append(ContactRule(hng_n, "cradle_chute_drop_chute_throat", "mating"))

        # Compact removable slide-out waste drawer directly beneath twist-seal liner ring (Z = 22.4 .. 62.4 mm)
        drw_h = 40.0
        drw_outer = cq.Workplane("XY").box(204.0, 224.0, drw_h)
        drw_inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, 6.0)).box(188.0, 208.0, drw_h)
        drw_n = "sealed_waste_slideout_drawer"
        parts.append(
            PartNode(
                name=drw_n,
                shape=drw_outer.cut(drw_inner).val(),
                location=make_location((ap_x, -110.0 - drawer_pull, foot_h + base_t + drw_h / 2.0 + 0.4)),
                category="printable-study",
                material="petg",
                description="Compact removable sealed soiled-diaper waste drawer beneath drop chute",
                moving=True,
                color=(0.38, 0.44, 0.50),
                subsystem="peel_and_waste_bagger",
                printable=True,
            )
        )
        contacts.append(ContactRule(drw_n, base_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(drw_n, "cradle_chute_twist_seal_liner_ring", "sliding", min_clearance_mm=1.0))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            rail_n = f"waste_drawer_slide_rail_{side}"
            parts.append(
                PartNode(
                    name=rail_n,
                    shape=cq.Workplane("XY").box(9.0, 210.0, 14.0).val(),
                    location=make_location((ap_x + sx * 109.0, -118.6, foot_h + base_t + 7.2)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Slide-out waste drawer lateral alignment guide rail ({side})",
                    color=(0.64, 0.68, 0.74),
                    subsystem="peel_and_waste_bagger",
                )
            )
            contacts.append(ContactRule(rail_n, base_n, "mating"))
            contacts.append(ContactRule(rail_n, f"cradle_front_wall_{side}", "mating"))
            contacts.append(ContactRule(rail_n, drw_n, "sliding", min_clearance_mm=1.5))

        drw_handle_n = "waste_drawer_grip_handle"
        parts.append(
            PartNode(
                name=drw_handle_n,
                shape=rounded_plate(92.0, 20.0, 22.0, corner_r_mm=5.0),
                location=make_location((ap_x, -222.2 - drawer_pull - 10.0, foot_h + base_t + drw_h / 2.0 + 0.4)),
                category="printable-study",
                material="petg",
                description="Ergonomic front pull handle for sealed waste drawer",
                moving=True,
                color=(0.90, 0.42, 0.18),
                subsystem="humanoid_fixture",
                printable=True,
            )
        )
        contacts.append(ContactRule(drw_handle_n, drw_n, "mating"))

        # Mechanical latch seated FLUSH on front outer face right at the drawer bay edge (x = ap_x - 130.0 ->
        # keeper spans [ap_x - 146, ap_x - 114]; when engaged=True the cam bolt protrudes to ap_x - 94, physically
        # blocking sealed_waste_slideout_drawer [ap_x - 102, ap_x + 102] from sliding out while latched!)
        latch_engaged = bool(pose.get("drawer_latched", 1.0 if drawer_pull < 2.0 else 0.0) >= 0.5)
        latch_parts, latch_contacts = build_bay_interlock_latch(
            prefix="drawer_interlock",
            origin=make_location((ap_x - 130.0, -(W / 2.0 - 10.0) - 11.2, foot_h + base_t + 26.0)),
            engaged=latch_engaged,
            moving=False,
        )
        parts.extend(latch_parts)
        contacts.extend(latch_contacts)
        contacts.append(ContactRule("drawer_interlock_keeper_block", "cradle_front_wall_left", "mating"))

        # --- 5. Foot-Actuated Continuous Wipe-Web Roller + Bowden Cable Conduit + Companion Treadle (z = 0) ---
        wipe_shelf_n = "wipe_cassette_side_tray"
        parts.append(
            PartNode(
                name=wipe_shelf_n,
                shape=rounded_plate(128.0, 152.0, 14.0, corner_r_mm=8.0),
                location=make_location((L / 2.0 + 54.0, 0.0, H - 7.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Foot-end side tray holding quick-release foot-actuated continuous wipe-web cassette",
                color=(0.64, 0.70, 0.76),
                subsystem="wipe_web_cassette",
                dxf_profile_2d=_rounded_rect_2d(128.0, 152.0, 8.0),
                dxf_holes_2d=[(14.0, -68.0, 10.4)] + [(hx, hy, 5.5) for hx in (-44.0, 44.0) for hy in (-52.0, 52.0)],
                dxf_name="m14_wipe_cassette_side_tray",
            )
        )
        contacts.append(ContactRule(wipe_shelf_n, "cradle_end_wall_right", "mating"))
        contacts.append(ContactRule(wipe_shelf_n, "bed_structural_deck", "mating"))

        wipe_parts, wipe_contacts = build_wipe_web_cassette(
            prefix="foot_wipe",
            origin=make_location((L / 2.0 + 62.0, 0.0, H + 20.4)),
            web_width_mm=96.0,
            compact=True,
            moving=False,
        )
        parts.extend(wipe_parts)
        contacts.extend(wipe_contacts)
        contacts.append(ContactRule("foot_wipe_cassette_housing", wipe_shelf_n, "mating"))

        # Companion mechanical foot treadle parked at z=0 beside right front of cradle, coupled via clean butt-joint Bowden conduit
        treadle_deg = pose.get("treadle_deg", p.treadle_max_angle_deg)
        tr_x = L / 2.0 + 82.0
        tr_y = -175.0
        tr_base_n = "foot_treadle_baseplate"
        parts.append(
            PartNode(
                name=tr_base_n,
                shape=rounded_plate(134.0, 88.0, 12.0, corner_r_mm=8.0),
                location=make_location((tr_x, tr_y, 6.0)),
                category="fabricated-study",
                material="steel",
                description="Non-slip mechanical foot-treadle actuator base (Bowden-linked to wipe-web ratchet)",
                color=(0.28, 0.32, 0.38),
                subsystem="foot_treadle",
                dxf_profile_2d=_rounded_rect_2d(134.0, 88.0, 8.0),
                dxf_holes_2d=[(-48.0, -32.0, 5.5), (-36.0, -32.0, 5.5), (-48.0, 32.0, 5.5), (-36.0, 32.0, 5.5), (52.0, -32.0, 5.5), (52.0, 32.0, 5.5)],
                dxf_name="m14_foot_treadle_baseplate",
            )
        )
        # Clean 90-deg corner junction block at (L/2 + 68, -68, 6) tying base runner & riser conduit with ZERO overlap!
        elbow_n = "bowden_conduit_corner_block"
        parts.append(
            PartNode(
                name=elbow_n,
                shape=cq.Workplane("XY").box(18.0, 18.0, 12.0).val(),
                location=make_location((L / 2.0 + 68.0, -68.0, 6.0)),
                category="printable-study",
                material="pom_acetal",
                description="90-degree Bowden cable conduit anchor elbow block",
                color=(0.30, 0.34, 0.40),
                subsystem="foot_treadle",
                printable=True,
            )
        )
        conduit_v_h = (H - 14.2) - 12.2
        conduit_v_n = "bowden_cable_riser_conduit"
        parts.append(
            PartNode(
                name=conduit_v_n,
                shape=cylinder_along(conduit_v_h, 5.5, axis="z"),
                location=make_location((L / 2.0 + 68.0, -68.0, 12.2 + conduit_v_h / 2.0)),
                category="stock",
                material="steel",
                description="Armored mechanical Bowden cable sheath routing foot treadle stroke to wipe-web ratchet",
                color=(0.24, 0.28, 0.34),
                subsystem="foot_treadle",
            )
        )
        # Runner spans cleanly from treadle rear face (tr_y + 44.2 = -130.8) to elbow front face (-77.2)
        run_y0 = tr_y + 44.2
        run_y1 = -77.2
        conduit_h_n = "bowden_cable_base_runner"
        parts.append(
            PartNode(
                name=conduit_h_n,
                shape=cylinder_along(run_y1 - run_y0, 5.5, axis="y"),
                location=make_location((L / 2.0 + 68.0, 0.5 * (run_y0 + run_y1), 6.0)),
                category="stock",
                material="steel",
                description="Lower mechanical Bowden cable conduit runner tying foot treadle base to cradle",
                color=(0.24, 0.28, 0.34),
                subsystem="foot_treadle",
            )
        )
        contacts.append(ContactRule(conduit_v_n, wipe_shelf_n, "mating"))
        contacts.append(ContactRule(conduit_v_n, elbow_n, "mating"))
        contacts.append(ContactRule(conduit_h_n, elbow_n, "mating"))
        contacts.append(ContactRule(conduit_h_n, tr_base_n, "mating"))

        for pos_name, fz, mate_part in (
            ("upper", H - 14.2 - 8.2, wipe_shelf_n),
            ("lower", 12.2 + 8.2, elbow_n),
        ):
            fer_n = f"bowden_bulkhead_ferrule_{pos_name}"
            parts.append(
                PartNode(
                    name=fer_n,
                    shape=hollow_cylinder_along(16.0, 10.0, 5.7, axis="z"),
                    location=make_location((L / 2.0 + 68.0, -68.0, fz)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Machined Bowden cable bulkhead retention ferrule ({pos_name})",
                    color=(0.76, 0.64, 0.28),
                    subsystem="foot_treadle",
                )
            )
            contacts.append(ContactRule(fer_n, mate_part, "mating"))
            contacts.append(ContactRule(fer_n, conduit_v_n, "sliding", min_clearance_mm=0.1))

        # Twin heel clevis blocks + hinge pin + hinged treadle pedal pad
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            cn = f"foot_treadle_clevis_{side}"
            parts.append(
                PartNode(
                    name=cn,
                    shape=bored_block(22.0, 10.0, 26.0, 8.5, bore_axis="y", bore_offset=(0.0, 3.0)),
                    location=make_location((tr_x - 42.0, tr_y + sy * 32.0, 25.2)),
                    category="fabricated-study",
                    material="steel",
                    description=f"Foot treadle hinge clevis ({side})",
                    color=(0.36, 0.40, 0.46),
                    subsystem="foot_treadle",
                    dxf_profile_2d=_rect_2d(22.0, 26.0),
                    dxf_holes_2d=[(0.0, 3.0, 8.5)],
                    dxf_name=f"m14_foot_treadle_clevis_{side}",
                )
            )
            contacts.append(ContactRule(cn, tr_base_n, "mating"))

        tr_pin_n = "foot_treadle_hinge_pin"
        parts.append(
            PartNode(
                name=tr_pin_n,
                shape=cylinder_along(96.0, 4.0, axis="y"),
                location=make_location((tr_x - 42.0, tr_y + 5.0, 28.2)),
                category="stock",
                material="steel",
                description="8 mm foot treadle hinge shaft with extended return-spring arbor",
                color=(0.72, 0.76, 0.80),
                subsystem="foot_treadle",
            )
        )
        contacts.append(ContactRule(tr_pin_n, "foot_treadle_clevis_front", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(tr_pin_n, "foot_treadle_clevis_rear", "sliding", min_clearance_mm=0.2))

        tr_spr_n = "treadle_return_spring_barrel"
        parts.append(
            PartNode(
                name=tr_spr_n,
                shape=hollow_cylinder_along(10.0, 10.5, 4.25, axis="y"),
                location=make_location((tr_x - 42.0, tr_y + 42.2, 28.2)),
                category="cots-hardware",
                material="steel",
                description="Coaxial foot-treadle passive return torsion spring barrel",
                color=(0.82, 0.62, 0.24),
                subsystem="foot_treadle",
            )
        )
        contacts.append(ContactRule(tr_spr_n, tr_pin_n, "sliding", min_clearance_mm=0.15))
        contacts.append(ContactRule(tr_spr_n, "foot_treadle_clevis_rear", "mating"))

        tr_poly = [(-10.0, -6.5), (104.0, -6.5), (104.0, 6.5), (-10.0, 6.5)]
        tr_pad_n = "foot_treadle_pedal_pad"
        parts.append(
            PartNode(
                name=tr_pad_n,
                shape=extruded_polygon(tr_poly, 50.0, plane="XZ", centered=True, holes_2d=[(0.0, 0.0, 8.5)]),
                location=make_location((tr_x - 42.0, tr_y, 28.2), rot_axis=(0.0, 1.0, 0.0), rot_deg=-treadle_deg),
                category="fabricated-study",
                material="aluminum_6061",
                description="Foot-actuated wipe-web ratchet treadle pedal (zero electronics)",
                moving=True,
                color=(0.24, 0.56, 0.78),
                subsystem="foot_treadle",
                dxf_profile_2d=tr_poly,
                dxf_holes_2d=[(0.0, 0.0, 8.5)],
                dxf_name="m14_foot_treadle_pedal",
            )
        )
        contacts.append(ContactRule(tr_pad_n, tr_pin_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(tr_pad_n, "foot_treadle_clevis_front", "mating"))
        contacts.append(ContactRule(tr_pad_n, "foot_treadle_clevis_rear", "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"wing_fold_deg": wing_fold, "treadle_deg": treadle_deg},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M14Params)
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=0,
            manual_dof=3,
            joints=[
                {"name": "wrap_wing_fold", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.wrap_wing_max_fold_deg]},
                {"name": "foot_treadle_wipe_ratchet", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, params.treadle_max_angle_deg]},
                {"name": "sealed_waste_drawer", "type": "slide", "axis": [0, -1, 0], "range_mm": [0.0, 65.0]},
            ],
            actuators=[],
            passive_safety_features=[
                "zero_motors_zero_electronics_tabletop_cradle",
                f"spring_loaded_wrap_wings_capped_le_{params.wrap_spring_force_n:.1f}n",
                "foot_actuated_one_way_ratchet_wipe_web_cassette",
                "sealed_gravity_drop_chute_with_drawer_interlock",
                "co_designed_parallel_jaw_handles_for_humanoid_benchmark_fixture",
            ],
            overhead_moving_mass_kg=0.0,
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
