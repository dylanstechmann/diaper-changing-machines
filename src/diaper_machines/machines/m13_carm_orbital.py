"""Wave 2 — M13: Counterbalanced 2-DOF C-Arm Orbital Arc Changer.

Clean-sheet non-humanoid inspired by medical C-arm orbital geometry:
- Single stationary floor-grounded rear pedestal bearing housing supporting a curved
  structural C-arm rail arc (``OrbitalCArmDrive``, DXF-exported curved arc profile)
- Only 2 primary active DOF (``orbital_deg`` theta sweep along curved body contour +
  spring-limited radial plunge ``radial_stroke_mm``) eliminating bulky overhead X-Y-Z masts
- Exact B-Rep volumetric mass counterbalance verification: weighted steel tail counterweight
  guarantees strictly negative (rearward-retracting) gravitational torque across the entire
  orbital sweep so power loss passively swings the C-arm clear into its rear park detent
- Front caregiver side (-Y) stays 100% open; C-arm plane stays strictly in perineal X zone,
  clearing newborn_p05, nominal_12m, and toddler_p95 head/torso keep-out zones.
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
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
)
from diaper_machines.subsystems import (
    OrbitalCArmDrive,
    build_changing_bed,
    build_diaper_magazine,
    build_magnetic_breakaway_collar,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_spring_retract_stop,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    cylinder_along,
    flanged_motor_mount,
    hollow_tube,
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


def _pocket_grid_2d(
    w: float,
    h: float,
    *,
    rim: float,
    rib: float,
    n_x: int = 3,
    n_y: int = 2,
) -> list[list[tuple[float, float]]]:
    inner_x = w - 2.0 * rim
    inner_y = h - 2.0 * rim
    cx_w = (inner_x - (n_x - 1) * rib) / n_x
    cy_h = (inner_y - (n_y - 1) * rib) / n_y
    x0 = -inner_x / 2.0
    y0 = -inner_y / 2.0
    out: list[list[tuple[float, float]]] = []
    for ix in range(n_x):
        for iy in range(n_y):
            pcx = x0 + ix * (cx_w + rib) + cx_w / 2.0
            pcy = y0 + iy * (cy_h + rib) + cy_h / 2.0
            out.append(_rect_at_2d(pcx, pcy, cx_w, cy_h))
    return out


class M13Params(BaseMachineParams):
    cabinet_width_mm: float = Field(default=1020.0, ge=900.0, le=1260.0)
    cabinet_depth_mm: float = Field(default=530.0, ge=520.0, le=740.0)
    deck_height_mm: float = Field(default=860.0, ge=780.0, le=940.0)
    frame_tube_mm: float = Field(default=35.0, ge=25.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    pad_length_mm: float = Field(default=820.0, ge=760.0, le=940.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=540.0)
    carm_plane_x_mm: float = Field(default=175.0, ge=115.0, le=260.0)
    arc_radius_mm: float = Field(default=365.0, ge=350.0, le=520.0)
    arc_span_deg: float = Field(default=140.0, ge=115.0, le=160.0)
    orbital_park_deg: float = Field(default=-52.0, ge=-65.0, le=-35.0)
    orbital_work_max_deg: float = Field(default=20.0, ge=5.0, le=35.0)
    radial_stroke_max_mm: float = Field(default=56.0, ge=20.0, le=120.0)
    counterweight_thickness_mm: float = Field(default=68.0, ge=10.0, le=120.0)
    max_motor_torque_nm: float = Field(default=28.0, ge=8.0, le=45.0)

    @model_validator(mode="after")
    def check_m13_params(self) -> "M13Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if self.orbital_work_max_deg <= self.orbital_park_deg:
            raise ValueError("orbital_work_max_deg must be > orbital_park_deg")
        return self


class M13CArmOrbitalBuilder:
    machine_id = "m13"
    display_name = "M13 Counterbalanced 2-DOF C-Arm Orbital Arc Changer"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M13Params:
        return M13Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M13Params:
        cfg_path = root / "configs" / "m13.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M13Params.model_validate(data)

    def _drive(self, p: M13Params) -> OrbitalCArmDrive:
        return OrbitalCArmDrive(
            arc_radius_mm=p.arc_radius_mm,
            arc_span_deg=p.arc_span_deg,
            rail_radial_width_mm=36.0,
        )

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M13Params)
        park = params.orbital_park_deg
        wmax = params.orbital_work_max_deg
        rmax = params.radial_stroke_max_mm
        return [
            MotionPhase(
                name="load_parked",
                start_pose={"orbital_deg": park, "radial_stroke_mm": 0.0},
                end_pose={"orbital_deg": -10.0, "radial_stroke_mm": 0.0},
                description="Orbit counterbalanced C-arm smoothly from rear park detent over perineal contour",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"orbital_deg": -10.0, "radial_stroke_mm": 0.0},
                end_pose={"orbital_deg": wmax * 0.6, "radial_stroke_mm": rmax * 0.85},
                description="Extend spring-limited radial head along body contour for tab-peel sweep",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"orbital_deg": wmax * 0.6, "radial_stroke_mm": rmax * 0.85},
                end_pose={"orbital_deg": -16.0, "radial_stroke_mm": rmax},
                description="Track curved orbital arc across perineal contour with continuous wipe-web roller",
            ),
            MotionPhase(
                name="apply",
                start_pose={"orbital_deg": -16.0, "radial_stroke_mm": rmax},
                end_pose={"orbital_deg": wmax, "radial_stroke_mm": rmax * 0.75},
                description="Contour-follow orbital sweep assisting diaper wrap-wing seating",
            ),
            MotionPhase(
                name="retract_rear_detent",
                start_pose={"orbital_deg": wmax, "radial_stroke_mm": rmax * 0.75},
                end_pose={"orbital_deg": park, "radial_stroke_mm": 0.0},
                description="Spring-retract radial head and return C-arm smoothly to rear counterweight park detent",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M13Params)
        bed_origin = make_location((0.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=95.0,
        )
        return zones

    def _carm_component_masses(self, p: M13Params) -> dict[str, float]:
        ph0 = self.motion_cycle(p)[0]
        g = self.build_assembly(p, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        hw = load_hardware_reference()
        arc_m = 0.0
        cw_m = 0.0
        head_m = 0.0
        for pt in g.parts:
            if not pt.moving:
                continue
            m = (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            if pt.name == "carm_rear_counterweight":
                cw_m += m
            elif pt.name == "carm_curved_orbital_rail":
                arc_m += m
            else:
                head_m += m
        return {
            "arc_rail_mass_kg": round(arc_m, 4),
            "counterweight_mass_kg": round(cw_m, 4),
            "radial_head_mass_kg": round(head_m, 4),
        }

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M13Params)
        drv = self._drive(params)
        masses = self._carm_component_masses(params)
        cb = drv.analyze_counterbalance(
            theta_park_deg=params.orbital_park_deg,
            theta_max_deg=params.orbital_work_max_deg,
            toolhead_mass_kg=masses["radial_head_mass_kg"],
            toolhead_radius_mm=params.arc_radius_mm - 90.0,
            arc_mass_kg=masses["arc_rail_mass_kg"],
            counterweight_mass_kg=masses["counterweight_mass_kg"],
            max_motor_torque_nm=params.max_motor_torque_nm,
        )
        failures = list(cb["failures"])

        # Verify stationary rear trunnion bearing at phi=-95 deg remains engaged with arc across entire sweep
        bearing_phi = -95.0
        arc_end_at_park = params.orbital_park_deg
        arc_tail_at_max = params.orbital_work_max_deg - params.arc_span_deg
        engagement_margin_deg = min(arc_end_at_park - bearing_phi, bearing_phi - arc_tail_at_max)
        if engagement_margin_deg < 10.0:
            failures.append(
                {
                    "check": "carm_trunnion_engagement_margin",
                    "engagement_margin_deg": round(engagement_margin_deg, 3),
                    "required_min_deg": 10.0,
                }
            )

        active_dof = 3 if params.diaper_mode == "standard_tabbed" else 2
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "primary_dof": 2,
            "active_dof": active_dof,
            "carm_brep_masses_kg": masses,
            "counterbalance": cb,
            "trunnion_engagement_margin_deg": round(engagement_margin_deg, 3),
            "power_loss_retraction_direction": "passive_rear_counterweight_detent_swing",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M13Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        w, d, h = p.cabinet_width_mm, p.cabinet_depth_mm, p.deck_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        subdeck_t = 12.0
        post_h = h - foot_h - subdeck_t
        px = w / 2.0 - f / 2.0
        py = d / 2.0 - f / 2.0

        # --- 1. Stationary Changing Table Pedestal (with open right-rear counterweight pocket!) ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 24.0, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Anti-slip leveling foot ({sx_n}_{sy_n})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="chassis",
                    )
                )
                pn = f"post_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=pn,
                        shape=hollow_tube(post_h, f, wall, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h + post_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Table pedestal corner post ({sx_n}_{sy_n})",
                        color=(0.50, 0.56, 0.62),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(fn, pn, "mating"))

        for level, zc in (("bottom", foot_h + f / 2.0), ("top", h - subdeck_t - f / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                bn = f"beam_{level}_long_{side}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                        location=make_location((0.0, sy * py, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Pedestal {level} longitudinal tube ({side})",
                        color=(0.50, 0.56, 0.62),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(bn, f"post_left_{side}", "mating"))
                contacts.append(ContactRule(bn, f"post_right_{side}", "mating"))
            for side, sx in (("left", -1.0), ("right", 1.0)):
                cn = f"beam_{level}_cross_{side}"
                parts.append(
                    PartNode(
                        name=cn,
                        shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                        location=make_location((sx * px, 0.0, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Pedestal {level} cross tube ({side})",
                        color=(0.50, 0.56, 0.62),
                        subsystem="chassis",
                    )
                )
                contacts.append(ContactRule(cn, f"post_{side}_front", "mating"))
                contacts.append(ContactRule(cn, f"post_{side}_rear", "mating"))

        # Rear ASTM-F2057 wall anti-tip tether brackets & left-end recessed tilt-and-roll nursery transport wheels
        # (Wheels on left end allow lengthwise rolling through 760 mm interior doorways with zero Y-depth growth!)
        for side, sx in (("left", -1.0), ("right", 1.0)):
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
                    dxf_profile_2d=_rect_2d(30.0, 48.0),
                    dxf_holes_2d=[(0.0, -14.0, 6.5), (0.0, 14.0, 6.5)],
                    dxf_name=f"m13_wall_antitip_bracket_{side}",
                )
            )
            contacts.append(ContactRule(at_n, f"post_{side}_rear", "mating"))

        for side_y, sy in (("front", -1.0), ("rear", 1.0)):
            wb_n = f"transport_wheel_bracket_{side_y}"
            parts.append(
                PartNode(
                    name=wb_n,
                    shape=cq.Workplane("XY").box(12.0, 24.0, 36.0).val(),
                    location=make_location((-w / 2.0 - 6.2, sy * py, foot_h + 20.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Left-end tilt-and-roll nursery transport wheel mounting plate ({side_y})",
                    color=(0.44, 0.48, 0.54),
                    subsystem="chassis",
                    dxf_profile_2d=_rect_2d(24.0, 36.0),
                    dxf_holes_2d=[(0.0, 10.0, 6.5), (0.0, -9.0, 8.2)],
                    dxf_name=f"m13_transport_wheel_bracket_{side_y}",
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
                    subsystem="chassis",
                )
            )
            contacts.append(ContactRule(wb_n, f"post_left_{side_y}", "mating"))
            contacts.append(ContactRule(tw_n, wb_n, "mating"))

        subdeck_n = "cabinet_top_subdeck"
        parts.append(
            PartNode(
                name=subdeck_n,
                shape=pocketed_plate(w, d, subdeck_t, corner_r_mm=10.0, rim_mm=42.0, skin_t_mm=4.0, n_x=3, n_y=2, rib_mm=18.0),
                location=make_location((0.0, 0.0, h - subdeck_t / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Pocketed lightweight pedestal top sub-deck supporting normalized changing bed",
                color=(0.76, 0.80, 0.84),
                subsystem="chassis",
                dxf_profile_2d=_rounded_rect_2d(w, d, 10.0),
                dxf_cutouts_2d=_pocket_grid_2d(w, d, rim=42.0, rib=18.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (w / 2.0 - 21.0), sy * (d / 2.0 - 21.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m13_cabinet_top_subdeck",
            )
        )
        for bn in ("beam_top_long_front", "beam_top_long_rear", "beam_top_cross_left", "beam_top_cross_right"):
            contacts.append(ContactRule(subdeck_n, bn, "mating"))
        for pn in ("post_left_front", "post_left_rear", "post_right_front", "post_right_rear"):
            contacts.append(ContactRule(subdeck_n, pn, "mating"))

        # Left-bay lower service shelf (X in [-470, +30] -> leaves X = 175 mm counterweight pocket 100% unobstructed!)
        shelf_z = foot_h + f + 3.2
        shelf_d = d - 2.0 * f + 24.0
        shelf_n = "lower_left_service_shelf"
        parts.append(
            PartNode(
                name=shelf_n,
                shape=pocketed_plate(500.0, shelf_d, 6.0, corner_r_mm=8.0, rim_mm=34.0, skin_t_mm=2.5, n_x=2, n_y=2, rib_mm=16.0),
                location=make_location((-220.0, 0.0, shelf_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Ribbed left lower cabinet shelf keeping right-rear C-arm counterweight arc clear",
                color=(0.70, 0.74, 0.78),
                subsystem="chassis",
                dxf_profile_2d=_rounded_rect_2d(500.0, shelf_d, 8.0),
                dxf_cutouts_2d=_pocket_grid_2d(500.0, shelf_d, rim=34.0, rib=16.0, n_x=2, n_y=2),
                dxf_holes_2d=[
                    (sx * 225.0, sy * (shelf_d / 2.0 - 16.0), 6.5)
                    for sx in (-1.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m13_lower_left_service_shelf",
            )
        )
        contacts.append(ContactRule(shelf_n, "beam_bottom_long_front", "mating"))
        contacts.append(ContactRule(shelf_n, "beam_bottom_long_rear", "mating"))
        shelf_top = shelf_z + 3.2

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="m13_mag",
            origin=make_location((-345.0, 0.0, shelf_top + 0.2)),
            stack_width_x_mm=185.0,
            stack_depth_y_mm=220.0,
            stack_height_z_mm=220.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("m13_mag_magazine_housing", shelf_n, "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="m13_waste",
            origin=make_location((-115.0, 0.0, shelf_top + 310.0)),
            include_bin=True,
            bin_height_mm=310.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("m13_waste_sealed_waste_pail", shelf_n, "mating"))

        # Normalized changing bed (Z = 860..992 mm, pad top at 900 mm)
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((0.0, 0.0, h)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            include_perineal_aperture=False,
            include_thigh_tilt_bolster=False,
        )
        deck_x = p.pad_length_mm + 44.0
        deck_y = p.pad_width_mm + 44.0
        for idx_bp, bpt in enumerate(bed_parts):
            if bpt.name == "bed_structural_deck":
                bed_parts[idx_bp] = PartNode(
                    name=bpt.name,
                    shape=bpt.shape,
                    location=bpt.location,
                    category=bpt.category,
                    material=bpt.material,
                    description=bpt.description,
                    moving=bpt.moving,
                    color=bpt.color,
                    subsystem=bpt.subsystem,
                    printable=bpt.printable,
                    dxf_profile_2d=_rounded_rect_2d(deck_x, deck_y, 14.0),
                    dxf_cutouts_2d=_pocket_grid_2d(deck_x, deck_y, rim=44.0, rib=16.0, n_x=3, n_y=2),
                    dxf_holes_2d=[
                        (sx * (deck_x / 2.0 - 22.0), sy * (deck_y / 2.0 - 22.0), 6.5)
                        for sx in (-1.0, 0.0, 1.0)
                        for sy in (-1.0, 1.0)
                    ],
                    dxf_name="m13_bed_structural_deck",
                )
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        contacts.append(ContactRule("bed_structural_deck", subdeck_n, "mating"))

        # --- 2. Compact Doorway-Passing Rear Orbital Pedestal Bearing Stanchion ---
        drv = self._drive(p)
        cx = p.carm_plane_x_mm
        cz = h + 85.0  # 945 mm (pelvis orbital axis)
        bearing_phi = -95.0
        by, bz = drv.yz_point(bearing_phi, p.arc_radius_mm)
        bearing_y = by
        bearing_z = cz + bz

        # Compact 60x60x5 steel stanchion sits behind outer rail (R+18) and sweeping counterweight
        # while keeping total stowed & operational Y depth <= 740 mm (< 760 mm residential doorway!)
        col_w = 60.0
        ped_y_col = bearing_y + 72.0
        ped_tie_n = "carm_pedestal_floor_plinth"
        tie_y0 = py - f / 2.0
        tie_y1 = ped_y_col + 34.0
        plinth_len_y = tie_y1 - tie_y0
        parts.append(
            PartNode(
                name=ped_tie_n,
                shape=rounded_plate(180.0, plinth_len_y, foot_h, corner_r_mm=10.0),
                location=make_location((cx, 0.5 * (tie_y0 + tie_y1), foot_h / 2.0)),
                category="fabricated-study",
                material="steel",
                description="Compact weighted floor plinth tying stationary rear C-arm pedestal to table frame (<=760 mm doorway envelope)",
                color=(0.30, 0.34, 0.40),
                subsystem="carm_pedestal",
                dxf_profile_2d=_rounded_rect_2d(180.0, plinth_len_y, 10.0),
                dxf_holes_2d=[
                    (-65.0, -plinth_len_y / 2.0 + 18.0, 8.5),
                    (65.0, -plinth_len_y / 2.0 + 18.0, 8.5),
                    (-65.0, plinth_len_y / 2.0 - 28.0, 8.5),
                    (65.0, plinth_len_y / 2.0 - 28.0, 8.5),
                ],
                dxf_name="m13_pedestal_floor_plinth",
            )
        )
        contacts.append(ContactRule(ped_tie_n, "beam_bottom_long_rear", "mating"))

        # Single stationary rear C-arm pedestal stanchion column (60x60x5 mm structural steel tube)
        col_h = bearing_z + 55.0 - foot_h
        col_n = "carm_rear_pedestal_column"
        parts.append(
            PartNode(
                name=col_n,
                shape=hollow_tube(col_h, col_w, 5.0, axis="z"),
                location=make_location((cx, ped_y_col, foot_h + col_h / 2.0)),
                category="stock",
                material="steel",
                description="Compact stationary 60x60x5 mm rear pedestal column supporting orbital C-arm bearing",
                color=(0.40, 0.46, 0.54),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(col_n, ped_tie_n, "mating"))

        # Base gusset ribs + rear orbital NEMA-23 drive motor and flanged timing pulleys
        for side, sx in (("left", -1.0), ("right", 1.0)):
            gus_n = f"carm_pedestal_gusset_{side}"
            parts.append(
                PartNode(
                    name=gus_n,
                    shape=box_solid(14.0, col_w, 90.0),
                    location=make_location((cx + sx * (col_w / 2.0 + 7.2), ped_y_col, foot_h + 45.2)),
                    category="fabricated-study",
                    material="steel",
                    description=f"Pedestal column floor-plinth reinforcement gusset ({side})",
                    color=(0.36, 0.42, 0.48),
                    subsystem="carm_pedestal",
                    dxf_profile_2d=_rect_2d(col_w, 90.0),
                    dxf_holes_2d=[(0.0, -25.0, 8.5), (0.0, 25.0, 8.5)],
                    dxf_name=f"m13_pedestal_gusset_{side}",
                )
            )
            contacts.append(ContactRule(gus_n, col_n, "mating"))
            contacts.append(ContactRule(gus_n, ped_tie_n, "mating"))

        mot_z = bearing_z - 115.0
        mot_brk_n = "carm_orbital_motor_bracket"
        parts.append(
            PartNode(
                name=mot_brk_n,
                shape=box_solid(30.0, 68.0, 10.0),
                location=make_location((cx - (col_w / 2.0 + 15.2), ped_y_col, mot_z - 37.8)),
                category="fabricated-study",
                material="steel",
                description="Left-side pedestal NEMA-23 orbital drive motor mounting bracket",
                color=(0.36, 0.42, 0.48),
                subsystem="carm_pedestal",
                dxf_profile_2d=_rect_2d(68.0, 68.0),
                dxf_holes_2d=[
                    (0.0, 0.0, 38.2),
                    (-23.57, -23.57, 5.5),
                    (23.57, -23.57, 5.5),
                    (23.57, 23.57, 5.5),
                    (-23.57, 23.57, 5.5),
                ],
                dxf_name="m13_orbital_motor_bracket",
            )
        )
        contacts.append(ContactRule(mot_brk_n, col_n, "mating"))

        mot_n = "carm_orbital_drive_motor"
        parts.append(
            PartNode(
                name=mot_n,
                shape=flanged_motor_mount(57.0, 56.0, 8.0, 22.0, axis="x"),
                location=make_location((cx - (col_w / 2.0 + 27.0), ped_y_col, mot_z)),
                category="cots-hardware",
                material="steel",
                description="Rear pedestal NEMA-23 orbital belt drive motor",
                color=(0.22, 0.26, 0.32),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(mot_n, mot_brk_n, "mating"))

        mpul_n = "carm_orbital_drive_pulley"
        parts.append(
            PartNode(
                name=mpul_n,
                shape=timing_pulley(32.0, 14.0, 8.2, axis="x"),
                location=make_location((cx - (col_w / 2.0 + 15.0), ped_y_col, mot_z)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged HTD drive timing pulley on pedestal orbital motor shaft",
                color=(0.76, 0.80, 0.84),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(mpul_n, mot_n, "sliding", min_clearance_mm=0.05))

        # Twin side cheek plates of the stationary C-arm orbital trunnion bearing butted flush onto front face of column!
        cheek_y0 = bearing_y - 36.0
        cheek_y1 = ped_y_col - col_w / 2.0 - 0.4
        cheek_len_y = cheek_y1 - cheek_y0
        cheek_yc = 0.5 * (cheek_y0 + cheek_y1)
        cheek_holes_2d: list[tuple[float, float, float]] = []
        for r_off, dphi in ((-28.0, -4.5), (-28.0, 4.5), (28.0, -4.5), (28.0, 4.5)):
            ry_h, rz_h = drv.yz_point(bearing_phi + dphi, p.arc_radius_mm + r_off)
            cheek_holes_2d.append((round(ry_h - cheek_yc, 3), round(cz + rz_h - bearing_z, 3), 8.2))
        for side, sx in (("left", -1.0), ("right", 1.0)):
            chk_n = f"carm_trunnion_cheek_{side}"
            parts.append(
                PartNode(
                    name=chk_n,
                    shape=rounded_plate(10.0, cheek_len_y, 114.0, corner_r_mm=10.0),
                    location=make_location((cx + sx * 20.0, cheek_yc, bearing_z)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Stationary orbital C-arm roller bearing trunnion cheek ({side})",
                    color=(0.24, 0.52, 0.78),
                    subsystem="carm_pedestal",
                    dxf_profile_2d=_rounded_rect_2d(cheek_len_y, 114.0, 10.0),
                    dxf_holes_2d=cheek_holes_2d,
                    dxf_name=f"m13_trunnion_cheek_{side}",
                )
            )
            contacts.append(ContactRule(chk_n, col_n, "mating"))

        # 4 precision POM guide roller wheels spanning cleanly between trunnion cheeks (radial clearance >= 0.6 mm)
        for r_idx, (r_off, dphi) in enumerate(((-28.0, -4.5), (-28.0, 4.5), (28.0, -4.5), (28.0, 4.5))):
            ry, rz = drv.yz_point(bearing_phi + dphi, p.arc_radius_mm + r_off)
            rn = f"carm_trunnion_roller_{r_idx + 1}"
            parts.append(
                PartNode(
                    name=rn,
                    shape=cylinder_along(29.0, 8.0, axis="x"),
                    location=make_location((cx, ry, cz + rz)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Stationary C-arm curved-rail guide roller #{r_idx + 1}",
                    color=(0.94, 0.62, 0.18),
                    subsystem="carm_pedestal",
                    printable=True,
                )
            )
            contacts.append(ContactRule(rn, "carm_trunnion_cheek_left", "mating"))
            contacts.append(ContactRule(rn, "carm_trunnion_cheek_right", "mating"))
            contacts.append(ContactRule(rn, "carm_curved_orbital_rail", "sliding", min_clearance_mm=0.3))
            for c_side, c_sx in (("left", -1.0), ("right", 1.0)):
                cap_n = f"carm_trunnion_bearing_cap_{r_idx + 1}_{c_side}"
                parts.append(
                    PartNode(
                        name=cap_n,
                        shape=cylinder_along(6.0, 8.5, axis="x"),
                        location=make_location((cx + c_sx * 28.2, ry, cz + rz)),
                        category="cots-hardware",
                        material="steel",
                        description=f"Trunnion guide roller outer bearing retaining cap #{r_idx + 1} ({c_side})",
                        color=(0.70, 0.74, 0.78),
                        subsystem="carm_pedestal",
                    )
                )
                contacts.append(ContactRule(cap_n, f"carm_trunnion_cheek_{c_side}", "mating"))

        tpul_boss_n = "carm_trunnion_pulley_boss"
        parts.append(
            PartNode(
                name=tpul_boss_n,
                shape=cylinder_along(16.0, 5.0, axis="x"),
                location=make_location((cx - 33.2, bearing_y, bearing_z)),
                category="cots-hardware",
                material="steel",
                description="Trunnion orbital driven pulley stub shaft",
                color=(0.72, 0.76, 0.80),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(tpul_boss_n, "carm_trunnion_cheek_left", "mating"))

        tpul_n = "carm_trunnion_driven_pulley"
        parts.append(
            PartNode(
                name=tpul_n,
                shape=timing_pulley(44.0, 14.0, 10.2, axis="x"),
                location=make_location((cx - 34.0, bearing_y, bearing_z)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged HTD driven timing pulley on C-arm trunnion housing",
                color=(0.76, 0.80, 0.84),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(tpul_n, tpul_boss_n, "sliding", min_clearance_mm=0.05))
        contacts.append(ContactRule(tpul_n, "carm_trunnion_cheek_left", "mating"))

        # Rear elastomer park detent bumper cap seated flush atop 60x60 pedestal column walls
        det_n = "carm_rear_park_detent_bumper"
        parts.append(
            PartNode(
                name=det_n,
                shape=rounded_plate(col_w, col_w, 20.0, corner_r_mm=8.0),
                location=make_location((cx, ped_y_col, bearing_z + 55.2 + 10.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Passive rear park detent elastomer bumper cap stopping power-loss return swing",
                color=(0.86, 0.28, 0.22),
                subsystem="carm_pedestal",
            )
        )
        contacts.append(ContactRule(det_n, col_n, "mating"))

        # --- 3. Moving Counterbalanced Curved C-Arm Rail + Weighted Rear Counterweight + 2-DOF Radial Head ---
        theta_deg = pose.get("orbital_deg", p.orbital_park_deg)
        r_stroke = pose.get("radial_stroke_mm", 0.0)
        # Note: Positive rotation about +X rotates +Z toward -Y -> matches yz_point(phi) = (-R sin(phi), R cos(phi))!
        carm_origin = make_location((cx, 0.0, cz), rot_axis=(1.0, 0.0, 0.0), rot_deg=theta_deg)

        arc_shape, arc_poly = drv.build_arc_rail_solid(thickness_x_mm=28.0, start_phi_deg=-p.arc_span_deg, end_phi_deg=0.0)
        arc_tip_h = drv.yz_point(-3.5, p.arc_radius_mm)
        arc_tail_h = drv.yz_point(-p.arc_span_deg + 3.5, p.arc_radius_mm)
        arc_mid_h = drv.yz_point(-p.arc_span_deg * 0.5, p.arc_radius_mm)
        arc_n = "carm_curved_orbital_rail"
        parts.append(
            PartNode(
                name=arc_n,
                shape=arc_shape,
                location=carm_origin,
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Counterbalanced curved C-arm orbital arc rail (R={p.arc_radius_mm:.0f} mm, span={p.arc_span_deg:.0f} deg)",
                moving=True,
                color=(0.86, 0.90, 0.94),
                subsystem="carm_orbital",
                dxf_profile_2d=arc_poly,
                dxf_holes_2d=[
                    (round(arc_tip_h[0], 3), round(arc_tip_h[1], 3), 6.5),
                    (round(arc_mid_h[0], 3), round(arc_mid_h[1], 3), 6.5),
                    (round(arc_tail_h[0], 3), round(arc_tail_h[1], 3), 8.5),
                ],
                dxf_name="m13_carm_curved_rail",
            )
        )
        contacts.append(ContactRule(arc_n, "carm_trunnion_cheek_left", "sliding", min_clearance_mm=0.5))
        contacts.append(ContactRule(arc_n, "carm_trunnion_cheek_right", "sliding", min_clearance_mm=0.5))

        # Weighted steel rear counterweight bolted FLUSH onto the tail face of the curved C-arm (zero overlap!)
        cw_phi = -p.arc_span_deg
        cw_y, cw_z = drv.yz_point(cw_phi, p.arc_radius_mm)
        cw_loc = compose_locations(
            carm_origin,
            make_location((0.0, cw_y, cw_z), rot_axis=(1.0, 0.0, 0.0), rot_deg=cw_phi),
            make_location((0.0, 40.4, 0.0)),
        )
        cw_n = "carm_rear_counterweight"
        parts.append(
            PartNode(
                name=cw_n,
                shape=rounded_plate(p.counterweight_thickness_mm, 80.0, 90.0, corner_r_mm=10.0),
                location=cw_loc,
                category="fabricated-study",
                material="steel",
                description="Steel rear orbital counterweight ensuring passive rear-detent retraction on power loss",
                moving=True,
                color=(0.24, 0.28, 0.34),
                subsystem="carm_orbital",
                dxf_profile_2d=_rounded_rect_2d(80.0, 90.0, 10.0),
                dxf_holes_2d=[(-20.0, -24.0, 8.5), (20.0, -24.0, 8.5), (-20.0, 24.0, 8.5), (20.0, 24.0, 8.5)],
                dxf_name="m13_rear_counterweight_plate",
            )
        )
        contacts.append(ContactRule(cw_n, arc_n, "mating"))

        # Radial plunge guide housing bolted FLUSH onto the front tip face of C-arm (local y = -24.4, z = arc_radius)
        # Note: C-arm arc spans phi in [-arc_span, 0] -> lies strictly in local y >= 0, so y = -24.4 has ZERO overlap!
        head_y_off = -24.4
        rguide_n = "carm_radial_plunge_guide"
        parts.append(
            PartNode(
                name=rguide_n,
                shape=bored_block(48.0, 48.0, 56.0, 20.5, bore_axis="z"),
                location=compose_locations(carm_origin, make_location((0.0, head_y_off, p.arc_radius_mm))),
                category="printable-study",
                material="pom_acetal",
                description="Bored radial stroke linear guide housing bolted flush to C-arm tip",
                moving=True,
                color=(0.22, 0.56, 0.78),
                subsystem="carm_radial_head",
                printable=True,
            )
        )
        contacts.append(ContactRule(rguide_n, arc_n, "mating"))

        sp_parts, sp_contacts = build_spring_retract_stop(
            prefix="carm_radial_retract",
            origin=compose_locations(carm_origin, make_location((0.0, head_y_off, p.arc_radius_mm + 28.2))),
            spring_height_mm=32.0,
            outer_radius_mm=14.0,
            moving=True,
        )
        parts.extend(sp_parts)
        contacts.extend(sp_contacts)
        contacts.append(ContactRule("carm_radial_retract_hard_stop_collar", rguide_n, "mating"))

        # Radial spring-limited plunge shaft (DOF #2) stays continuously engaged inside guide bore across full stroke
        # (top stays at arc_radius_mm + 26.0, 2.2 mm below hard-stop collar and 54 mm inside guide!)
        r_top_z = p.arc_radius_mm + 26.0
        r_tip_z = p.arc_radius_mm - 86.0 - r_stroke
        r_shaft_len = round((r_top_z - r_tip_z) * 2.0) / 2.0
        rshaft_n = "carm_radial_plunge_shaft"
        parts.append(
            PartNode(
                name=rshaft_n,
                shape=cylinder_along(r_shaft_len, 10.0, axis="z"),
                location=compose_locations(carm_origin, make_location((0.0, head_y_off, r_tip_z + r_shaft_len / 2.0))),
                category="stock",
                material="steel",
                description=f"20 mm spring-limited radial plunge shaft (DOF #2, L={r_shaft_len:.1f} mm)",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="carm_radial_head",
            )
        )
        contacts.append(ContactRule(rshaft_n, rguide_n, "sliding", min_clearance_mm=0.2))

        # Magnetic breakaway collar + compact contour-following wipe-web cassette & mode effector
        bc_z = r_tip_z - 18.2
        bc_parts, bc_contacts = build_magnetic_breakaway_collar(
            prefix="carm_breakaway",
            origin=compose_locations(carm_origin, make_location((0.0, head_y_off, bc_z))),
            outer_radius_mm=28.0,
            moving=True,
        )
        parts.extend(bc_parts)
        contacts.extend(bc_contacts)
        contacts.append(ContactRule(rshaft_n, "carm_breakaway_upper_flange", "mating"))

        head_z = bc_z - 23.2
        head_plate_n = "carm_head_carrier_plate"
        parts.append(
            PartNode(
                name=head_plate_n,
                shape=rounded_plate(144.0, 108.0, 10.0, corner_r_mm=10.0),
                location=compose_locations(carm_origin, make_location((0.0, head_y_off, head_z))),
                category="fabricated-study",
                material="aluminum_6061",
                description="C-arm radial breakaway toolhead mounting plate",
                moving=True,
                color=(0.88, 0.90, 0.94),
                subsystem="carm_radial_head",
                dxf_profile_2d=_rounded_rect_2d(144.0, 108.0, 10.0),
                dxf_holes_2d=[(-48.0, -34.0, 5.5), (48.0, -34.0, 5.5), (48.0, 34.0, 5.5), (-48.0, 34.0, 5.5)],
                dxf_name="m13_head_carrier_plate",
            )
        )
        contacts.append(ContactRule(head_plate_n, "carm_breakaway_lower_seat_collar", "mating"))

        # Inward-facing compact continuous wipe-web cassette (pointing radially inward toward pelvis!)
        wipe_origin = compose_locations(
            carm_origin,
            make_location((-6.0, head_y_off, head_z - 25.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
        )
        w_parts, w_contacts = build_wipe_web_cassette(
            prefix="carm_wipe",
            origin=wipe_origin,
            web_width_mm=66.0,
            compact=True,
            moving=True,
        )
        parts.extend(w_parts)
        contacts.extend(w_contacts)
        contacts.append(ContactRule("carm_wipe_cassette_housing", head_plate_n, "mating"))

        if p.diaper_mode == "indexed_cassette":
            tab_n = "carm_indexed_cam_bar"
            parts.append(
                PartNode(
                    name=tab_n,
                    shape=box_solid(18.0, 64.0, 22.0),
                    location=compose_locations(carm_origin, make_location((58.0, head_y_off, head_z - 16.2))),
                    category="printable-study",
                    material="pom_acetal",
                    description="Indexed-cassette single-cam contour wing presser bar",
                    moving=True,
                    color=(0.24, 0.72, 0.64),
                    subsystem="carm_radial_head",
                    printable=True,
                )
            )
            contacts.append(ContactRule(tab_n, head_plate_n, "mating"))
        else:
            for side, sy in (("a", -1.0), ("b", 1.0)):
                fn = f"carm_std_tab_finger_{side}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=box_solid(16.0, 14.0, 26.0),
                        location=compose_locations(carm_origin, make_location((58.0, head_y_off + sy * 26.0, head_z - 18.2))),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Standard-tabbed compliant contour peeler/presser finger ({side})",
                        moving=True,
                        color=(0.88, 0.38, 0.46),
                        subsystem="carm_radial_head",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(fn, head_plate_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"orbital_deg": theta_deg, "radial_stroke_mm": r_stroke},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M13Params)
        active_dof = 3 if params.diaper_mode == "standard_tabbed" else 2
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.deck_height_mm + 40.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": "carm_orbital_theta", "type": "hinge", "axis": [1, 0, 0], "range_deg": [params.orbital_park_deg, params.orbital_work_max_deg]},
                {"name": "carm_radial_r", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.radial_stroke_max_mm]},
            ],
            actuators=[
                {"name": "orbital_friction_drive", "joint": "carm_orbital_theta", "location": "rear_pedestal"},
                {"name": "radial_spring_drive", "joint": "carm_radial_r", "force_limit_n": 12.0},
            ],
            passive_safety_features=[
                "counterweighted_passive_rear_detent_swing_on_power_loss",
                "two_primary_dof_curved_contour_tracking",
                "spring_limited_radial_plunge_with_magnetic_breakaway",
                "open_front_caregiver_access_no_overhead_gantry",
                "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
