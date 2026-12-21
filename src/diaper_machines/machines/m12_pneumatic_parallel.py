"""Wave 2 — M12: Soft-Pneumatic Bladder Lifter + Base-Driven Parallel/Tendon Frame.

Clean-sheet non-humanoid architecture:
- Zero-rigid-joint 3-chamber silicone pneumatic hip-lift bladders beneath the pelvis/thigh zone,
  physically pressure-capped by a mechanical < 5 kPa relief valve envelope (no rigid under-skin pinch)
- Heavy drive actuators and low-pressure blower anchored strictly in the lower base cabinet
- Planar 5-bar parallel linkage with tensioned parallel drive cables (``FiveBarParallelKinematics``,
  verified Jacobian conditioning & singularity margin) positioning an ultra-lightweight (< 150 g
  actual volumetric B-Rep mass) foam-shrouded continuous wipe-web / peeler head via a compact
  magnetic breakaway wrist
- Passive safety: < 5 kPa relief ceiling vents bladder pressure, upward return spring retracts the
  < 150 g head away from the occupant on power loss, and dual diaper mode switches between
  ``standard_tabbed`` and ``indexed_cassette`` effectors and magazines.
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
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
)
from diaper_machines.subsystems import (
    FiveBarParallelKinematics,
    build_changing_bed,
    build_diaper_magazine,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_spring_retract_stop,
)
from diaper_machines.subsystems._geom import (
    cylinder_along,
    dogbone_link_profile,
    extruded_polygon,
    flanged_motor_mount,
    hollow_cylinder_along,
    hollow_tube,
    pocketed_plate,
    relief_valve_body,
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
        cx = x0 + ix * (cx_w + rib) + cx_w / 2.0
        for iy in range(n_y):
            cy = y0 + iy * (cy_h + rib) + cy_h / 2.0
            out.append(_rect_at_2d(cx, cy, cx_w, cy_h))
    return out


class M12Params(BaseMachineParams):
    cabinet_width_mm: float = Field(default=1060.0, ge=920.0, le=1320.0)
    cabinet_depth_mm: float = Field(default=660.0, ge=580.0, le=800.0)
    deck_height_mm: float = Field(default=860.0, ge=780.0, le=940.0)
    frame_tube_mm: float = Field(default=35.0, ge=25.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    pad_length_mm: float = Field(default=840.0, ge=780.0, le=960.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=540.0)
    # Soft-pneumatic silicone hip-lift bladder limits
    bladder_relief_pressure_kpa: float = Field(default=4.5, ge=1.0, le=12.0)
    bladder_max_inflation_mm: float = Field(default=24.0, ge=8.0, le=38.0)
    # Base-driven planar 5-bar parallel linkage parameters
    parallel_center_x_mm: float = Field(default=165.0, ge=80.0, le=260.0)
    parallel_base_y_mm: float = Field(default=305.0, ge=245.0, le=360.0)
    parallel_base_spacing_mm: float = Field(default=280.0, ge=200.0, le=380.0)
    parallel_l1_mm: float = Field(default=215.0, ge=160.0, le=320.0)
    parallel_l2_mm: float = Field(default=265.0, ge=180.0, le=360.0)
    parallel_plane_z_mm: float = Field(default=1215.0, ge=1160.0, le=1320.0)
    head_plunge_max_mm: float = Field(default=68.0, ge=20.0, le=110.0)
    work_target_x_min_mm: float = Field(default=145.0, ge=-120.0, le=240.0)
    work_target_x_max_mm: float = Field(default=215.0, ge=120.0, le=340.0)
    work_target_y_span_mm: float = Field(default=104.0, ge=40.0, le=220.0)
    max_moving_head_mass_g: float = Field(default=150.0, ge=50.0, le=250.0)

    @model_validator(mode="after")
    def check_m12_params(self) -> "M12Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if self.work_target_x_max_mm < self.work_target_x_min_mm:
            raise ValueError("work_target_x_max_mm must be >= work_target_x_min_mm")
        return self


class M12PneumaticParallelBuilder:
    machine_id = "m12"
    display_name = "M12 Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel Frame"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M12Params:
        return M12Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M12Params:
        cfg_path = root / "configs" / "m12.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M12Params.model_validate(data)

    def _kinematics(self, p: M12Params) -> FiveBarParallelKinematics:
        return FiveBarParallelKinematics(
            base_spacing_mm=p.parallel_base_spacing_mm,
            l1_proximal_mm=p.parallel_l1_mm,
            l2_distal_mm=p.parallel_l2_mm,
        )

    def _to_local_5bar(self, p: M12Params, world_x: float, world_y: float) -> tuple[float, float]:
        return (world_x - p.parallel_center_x_mm, world_y - p.parallel_base_y_mm)

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M12Params)
        x_mid = 0.5 * (params.work_target_x_min_mm + params.work_target_x_max_mm)
        y_half = params.work_target_y_span_mm / 2.0
        inf_max = params.bladder_max_inflation_mm
        dz = params.head_plunge_max_mm
        park_x = params.parallel_center_x_mm
        park_y = 55.0
        return [
            MotionPhase(
                name="load_inflate",
                start_pose={"head_x_mm": park_x, "head_y_mm": park_y, "head_plunge_mm": 0.0, "bladder_lift_mm": 0.0},
                end_pose={"head_x_mm": x_mid, "head_y_mm": -y_half, "head_plunge_mm": 0.0, "bladder_lift_mm": inf_max},
                description="Inflate <5 kPa soft silicone hip-lift bladders and position 5-bar head over perineal zone",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"head_x_mm": x_mid, "head_y_mm": -y_half, "head_plunge_mm": 0.0, "bladder_lift_mm": inf_max},
                end_pose={"head_x_mm": params.work_target_x_max_mm, "head_y_mm": y_half, "head_plunge_mm": dz * 0.85, "bladder_lift_mm": inf_max},
                description="Lower ultra-light foam-shrouded breakaway head and sweep compliant tab-peel path",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"head_x_mm": params.work_target_x_max_mm, "head_y_mm": y_half, "head_plunge_mm": dz * 0.85, "bladder_lift_mm": inf_max},
                end_pose={"head_x_mm": params.work_target_x_min_mm, "head_y_mm": -y_half, "head_plunge_mm": dz, "bladder_lift_mm": inf_max},
                description="Execute planar parallel continuous wipe-web sweep over perineal zone",
            ),
            MotionPhase(
                name="apply",
                start_pose={"head_x_mm": params.work_target_x_min_mm, "head_y_mm": -y_half, "head_plunge_mm": dz, "bladder_lift_mm": inf_max},
                end_pose={"head_x_mm": x_mid, "head_y_mm": 0.0, "head_plunge_mm": dz * 0.75, "bladder_lift_mm": inf_max * 0.5},
                description="Assist pre-spread diaper wing alignment and begin controlled bladder deflation",
            ),
            MotionPhase(
                name="retract_deflate",
                start_pose={"head_x_mm": x_mid, "head_y_mm": 0.0, "head_plunge_mm": dz * 0.75, "bladder_lift_mm": inf_max * 0.5},
                end_pose={"head_x_mm": park_x, "head_y_mm": park_y, "head_plunge_mm": 0.0, "bladder_lift_mm": 0.0},
                description="Vent bladders to ambient and retract <150 g parallel head to rear park",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M12Params)
        bed_origin = make_location((0.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=95.0,
        )
        return zones

    def _compute_ultra_light_head_mass_g(self, p: M12Params) -> float:
        """Compute exact B-Rep volumetric mass (grams) of the foam-shrouded moving wipe/peeler head."""
        ph0 = self.motion_cycle(p)[0]
        g = self.build_assembly(p, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        hw = load_hardware_reference()
        mass_kg = sum(
            (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            for pt in g.parts
            if pt.subsystem == "ultra_light_head"
        )
        return round(mass_kg * 1000.0, 2)

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M12Params)
        kin = self._kinematics(params)
        phases = self.motion_cycle(params)
        waypoints_local: list[tuple[float, float]] = []
        for ph in phases:
            for d in (ph.start_pose, ph.end_pose):
                waypoints_local.append(self._to_local_5bar(params, d["head_x_mm"], d["head_y_mm"]))
        ws_rep = kin.analyze_workspace(waypoints_local)
        failures = list(ws_rep["failures"])

        # Physical < 5 kPa mechanical pressure-relief valve ceiling check
        if params.bladder_relief_pressure_kpa > 5.0 + 1e-9:
            failures.append(
                {
                    "check": "m12_bladder_relief_pressure_ceiling",
                    "relief_pressure_kpa": params.bladder_relief_pressure_kpa,
                    "max_allowed_kpa": 5.0,
                    "message": "Soft-pneumatic bladder relief valve exceeds 5.0 kPa hardware pressure cap.",
                }
            )

        # Peak pneumatic upward lift force over 3 chambers (area ~ 0.022 m^2 -> at 4.5 kPa = ~99 N distributed soft support;
        # localized contact pressure strictly bounded <= relief_pressure_kpa!)
        chamber_area_m2 = 3.0 * (0.052 * 0.140)
        max_distributed_lift_n = params.bladder_relief_pressure_kpa * 1000.0 * chamber_area_m2

        # Exact B-Rep volumetric moving-head mass (< 150 g target)
        head_mass_g = self._compute_ultra_light_head_mass_g(params)
        if head_mass_g >= params.max_moving_head_mass_g:
            failures.append(
                {
                    "check": "m12_ultra_light_head_mass",
                    "measured_brep_head_mass_g": head_mass_g,
                    "limit_g": params.max_moving_head_mass_g,
                }
            )

        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "bladder_relief_pressure_kpa": params.bladder_relief_pressure_kpa,
            "bladder_max_pressure_limit_kpa": 5.0,
            "bladder_distributed_lift_cap_n": round(max_distributed_lift_n, 2),
            "ultra_light_head_brep_mass_g": head_mass_g,
            "ultra_light_head_mass_limit_g": params.max_moving_head_mass_g,
            "five_bar_parallel": ws_rep,
            "power_loss_retraction_direction": "passive_bladder_vent_and_spring_upward_head_retract",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M12Params)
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

        # --- 1. Base-Anchored Pedestal Frame + Base Motors + Low-Pressure Blower & <5 kPa Relief Valve ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 28.0, axis="z"),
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
                        description=f"Pedestal corner post ({sx_n}_{sy_n})",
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

        # Rear ASTM-F2057 wall anti-tip tether brackets & recessed tilt-and-roll nursery transport wheels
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
                    dxf_name=f"m12_wall_antitip_bracket_{side}",
                )
            )
            contacts.append(ContactRule(at_n, f"post_{side}_rear", "mating"))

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
                    dxf_profile_2d=_rect_2d(24.0, 36.0),
                    dxf_holes_2d=[(0.0, 10.0, 6.5), (0.0, -9.0, 8.2)],
                    dxf_name=f"m12_transport_wheel_bracket_{side}",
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

        subdeck_n = "cabinet_top_subdeck"
        parts.append(
            PartNode(
                name=subdeck_n,
                shape=pocketed_plate(w, d, subdeck_t, corner_r_mm=10.0, rim_mm=42.0, skin_t_mm=4.0, n_x=3, n_y=2, rib_mm=18.0),
                location=make_location((0.0, 0.0, h - subdeck_t / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Pocketed lightweight pedestal top deck carrying bed, bladders, and rear 5-bar tower",
                color=(0.76, 0.80, 0.84),
                subsystem="chassis",
                dxf_profile_2d=_rounded_rect_2d(w, d, 10.0),
                dxf_cutouts_2d=_pocket_grid_2d(w, d, rim=42.0, rib=18.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (w / 2.0 - 21.0), sy * (d / 2.0 - 21.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m12_cabinet_top_subdeck",
            )
        )
        for bn in ("beam_top_long_front", "beam_top_long_rear", "beam_top_cross_left", "beam_top_cross_right"):
            contacts.append(ContactRule(subdeck_n, bn, "mating"))
        for pn in ("post_left_front", "post_left_rear", "post_right_front", "post_right_rear"):
            contacts.append(ContactRule(subdeck_n, pn, "mating"))

        lower_shelf_n = "lower_actuator_shelf"
        shelf_z = foot_h + f + 3.2
        sh_w = w - 2.0 * f - 2.0
        sh_d = d - 2.0 * f + 24.0
        parts.append(
            PartNode(
                name=lower_shelf_n,
                shape=pocketed_plate(sh_w, sh_d, 6.0, corner_r_mm=8.0, rim_mm=36.0, skin_t_mm=2.5, n_x=3, n_y=2, rib_mm=16.0),
                location=make_location((0.0, 0.0, shelf_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Ribbed lower cabinet base plate anchoring motors, blower, and <5 kPa relief manifold",
                color=(0.70, 0.74, 0.78),
                subsystem="chassis",
                dxf_profile_2d=_rounded_rect_2d(sh_w, sh_d, 8.0),
                dxf_cutouts_2d=_pocket_grid_2d(sh_w, sh_d, rim=36.0, rib=16.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (sh_w / 2.0 - 18.0), sy * (sh_d / 2.0 - 18.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m12_lower_actuator_shelf",
            )
        )
        contacts.append(ContactRule(lower_shelf_n, "beam_bottom_long_front", "mating"))
        contacts.append(ContactRule(lower_shelf_n, "beam_bottom_long_rear", "mating"))
        shelf_top = shelf_z + 3.2

        # Twin base-anchored 5-bar parallel drive motors in lower cabinet (zero motor mass overhead!)
        ol_x = p.parallel_center_x_mm - p.parallel_base_spacing_mm / 2.0
        or_x = p.parallel_center_x_mm + p.parallel_base_spacing_mm / 2.0
        for side, mx in (("left", ol_x), ("right", or_x)):
            mn = f"base_5bar_motor_{side}"
            parts.append(
                PartNode(
                    name=mn,
                    shape=flanged_motor_mount(57.0, 68.0, 10.0, 24.0, axis="z"),
                    location=make_location((mx, py - 70.0, shelf_top + 74.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Base-mounted NEMA-23 5-bar parallel drive motor ({side}, anchored on lower shelf)",
                    color=(0.24, 0.28, 0.34),
                    subsystem="parallel_drive_base",
                    dxf_profile_2d=_rounded_rect_2d(57.0, 57.0, 4.0),
                    dxf_holes_2d=[
                        (0.0, 0.0, 38.1),
                        (-23.57, -23.57, 5.5),
                        (23.57, -23.57, 5.5),
                        (23.57, 23.57, 5.5),
                        (-23.57, 23.57, 5.5),
                    ],
                    dxf_name=f"m12_base_motor_mount_{side}",
                )
            )
            contacts.append(ContactRule(mn, lower_shelf_n, "mating"))

            mpul_n = f"base_5bar_motor_pulley_{side}"
            parts.append(
                PartNode(
                    name=mpul_n,
                    shape=timing_pulley(32.0, 16.0, 10.2, axis="z"),
                    location=make_location((mx, py - 70.0, shelf_top + 86.0)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Flanged base drive timing pulley on NEMA-23 shaft ({side})",
                    color=(0.76, 0.80, 0.84),
                    subsystem="parallel_drive_base",
                )
            )
            contacts.append(ContactRule(mpul_n, mn, "sliding", min_clearance_mm=0.05))

        # Low-pressure pneumatic blower + mechanical <5 kPa dead-weight/spring relief valve manifold
        blower_n = "pneumatic_low_pressure_blower"
        parts.append(
            PartNode(
                name=blower_n,
                shape=cylinder_along(110.0, 64.0, axis="x"),
                location=make_location((-205.0, 100.0, shelf_top + 64.0)),
                category="purchased-envelope",
                material="petg",
                description="Low-pressure centrifugal air blower envelope for soft silicone hip-lift bladders",
                color=(0.26, 0.56, 0.74),
                subsystem="pneumatic_bladders",
            )
        )
        contacts.append(ContactRule(blower_n, lower_shelf_n, "mating"))

        relief_body_n = "mechanical_5kpa_relief_valve"
        parts.append(
            PartNode(
                name=relief_body_n,
                shape=cq.Workplane("XY").box(114.0, 66.0, 78.0).val(),
                location=make_location((-92.0, 100.0, shelf_top + 39.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Physical mechanical pressure-relief manifold capped at <= {p.bladder_relief_pressure_kpa:.1f} kPa (unmeasured hardware)",
                color=(0.86, 0.30, 0.24),
                subsystem="pneumatic_bladders",
                dxf_profile_2d=_rect_2d(114.0, 66.0),
                dxf_holes_2d=[
                    (-20.0, 0.0, 16.0),
                    (36.0, 0.0, 22.4),
                    (-48.0, -24.0, 5.5),
                    (48.0, -24.0, 5.5),
                    (48.0, 24.0, 5.5),
                    (-48.0, 24.0, 5.5),
                ],
                dxf_name="m12_mechanical_5kpa_relief_manifold",
            )
        )
        contacts.append(ContactRule(relief_body_n, lower_shelf_n, "mating"))
        contacts.append(ContactRule(relief_body_n, blower_n, "mating"))

        relief_cap_n = "relief_valve_calibrated_spring_cap"
        parts.append(
            PartNode(
                name=relief_cap_n,
                shape=relief_valve_body(34.0, 48.0, 12.0),
                location=make_location((-112.0, 100.0, shelf_top + 78.2)),
                category="cots-hardware",
                material="pom_acetal",
                description="Calibrated mechanical dead-weight / spring relief valve body with hex cap and vent port (<5 kPa)",
                color=(0.92, 0.58, 0.18),
                subsystem="pneumatic_bladders",
                printable=True,
            )
        )
        contacts.append(ContactRule(relief_cap_n, relief_body_n, "mating"))

        qc_n = "pneumatic_manifold_quick_connect"
        parts.append(
            PartNode(
                name=qc_n,
                shape=hollow_cylinder_along(18.0, 15.0, 11.2, axis="z"),
                location=make_location((-56.0, 100.0, shelf_top + 78.2 + 9.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Quick-disconnect pneumatic riser manifold coupler collar",
                color=(0.76, 0.80, 0.84),
                subsystem="pneumatic_bladders",
            )
        )
        contacts.append(ContactRule(qc_n, relief_body_n, "mating"))
        contacts.append(ContactRule(qc_n, "pneumatic_bladder_riser_tube", "sliding", min_clearance_mm=0.1))

        # Vertical air supply riser tube from relief manifold up into underside of structural deck
        riser_h = (h - subdeck_t) - (shelf_top + 78.2) - 0.4
        riser_n = "pneumatic_bladder_riser_tube"
        parts.append(
            PartNode(
                name=riser_n,
                shape=hollow_cylinder_along(riser_h, 11.0, 8.0, axis="z"),
                location=make_location((-56.0, 100.0, shelf_top + 78.2 + riser_h / 2.0)),
                category="stock",
                material="silicone_shore30a",
                description="Low-pressure pneumatic feed manifold tube rising to soft bladder chambers",
                color=(0.24, 0.72, 0.74),
                subsystem="pneumatic_bladders",
            )
        )
        contacts.append(ContactRule(riser_n, relief_body_n, "mating"))
        contacts.append(ContactRule(riser_n, subdeck_n, "mating"))

        # Lower-bay dual-mode diaper magazine & waste bin seated on lower shelf
        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="m12_mag",
            origin=make_location((-370.0, -90.0, shelf_top + 0.2)),
            stack_width_x_mm=185.0,
            stack_depth_y_mm=220.0,
            stack_height_z_mm=210.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("m12_mag_magazine_housing", lower_shelf_n, "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="m12_waste",
            origin=make_location((330.0, -90.0, shelf_top + 310.0)),
            include_bin=True,
            bin_height_mm=310.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("m12_waste_sealed_waste_pail", lower_shelf_n, "mating"))

        # --- 2. Normalized Changing Bed + 3-Chamber Soft-Pneumatic Silicone Hip-Lift Bladders ---
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((0.0, 0.0, h)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            include_perineal_aperture=False,
            include_thigh_tilt_bolster=False,
        )
        # Attach M12 CNC DXF profile onto M12's pocketed changing deck pan without affecting other machines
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
                    dxf_name="m12_bed_structural_deck",
                )
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        contacts.append(ContactRule("bed_structural_deck", subdeck_n, "mating"))

        # 3 soft ribbed silicone hip-lift bladders seated cleanly atop mattress under thighs/pelvis (X = 165..345 mm)
        # Strictly clear of newborn/toddler torso keepout (X <= 75 mm) and side bolsters (|Y| >= 176 mm)!
        bladder_lift = pose.get("bladder_lift_mm", 0.0)
        pad_top_z = h + 40.0
        for idx, bx in enumerate((175.0, 232.0, 289.0)):
            bh = 12.0 + bladder_lift * (0.7 + 0.15 * idx)
            bn = f"soft_pneumatic_hip_bladder_{idx + 1}"
            parts.append(
                PartNode(
                    name=bn,
                    shape=rounded_plate(46.0, 260.0, bh, corner_r_mm=12.0),
                    location=make_location((bx, 0.0, pad_top_z + bh / 2.0 + 0.2)),
                    category="elastomer-study",
                    material="silicone_shore30a",
                    description=f"Soft zero-rigid-joint silicone hip-lift bladder chamber #{idx + 1} (lift={bh:.1f} mm, <= {p.bladder_relief_pressure_kpa:.1f} kPa)",
                    moving=True,
                    color=(0.28, 0.78, 0.80),
                    subsystem="pneumatic_bladders",
                )
            )
            contacts.append(ContactRule(bn, "bed_elastomer_mattress", "mating"))

        # --- 3. Rear Stationary 5-Bar Drive Mast + Vertical Torque Shafts from Base Motors ---
        z_plane = p.parallel_plane_z_mm
        tower_top_z = z_plane - 19.6  # leaves room for 12 mm flanged shoulder bearing housing 2.4 mm clear below proximal link!
        tower_h = tower_top_z - (h + 0.2)
        for side, mx in (("left", ol_x), ("right", or_x)):
            tn = f"parallel_rear_tower_post_{side}"
            parts.append(
                PartNode(
                    name=tn,
                    shape=hollow_tube(tower_h, 36.0, 3.0, axis="z"),
                    location=make_location((mx, p.parallel_base_y_mm, h + 0.2 + tower_h / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Rear 5-bar parallel vertical drive mast ({side})",
                    color=(0.54, 0.60, 0.66),
                    subsystem="parallel_frame",
                )
            )
            contacts.append(ContactRule(tn, subdeck_n, "mating"))

            brg_n = f"parallel_shoulder_bearing_housing_{side}"
            parts.append(
                PartNode(
                    name=brg_n,
                    shape=hollow_cylinder_along(12.0, 18.0, 6.3, axis="z"),
                    location=make_location((mx, p.parallel_base_y_mm, tower_top_z + 6.2)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Flanged shoulder bearing housing seated atop rear drive mast ({side})",
                    color=(0.76, 0.80, 0.84),
                    subsystem="parallel_frame",
                    dxf_profile_2d=_rounded_rect_2d(36.0, 36.0, 8.0),
                    dxf_holes_2d=[
                        (0.0, 0.0, 12.6),
                        (-12.5, -12.5, 4.5),
                        (12.5, -12.5, 4.5),
                        (12.5, 12.5, 4.5),
                        (-12.5, 12.5, 4.5),
                    ],
                    dxf_name=f"m12_shoulder_bearing_housing_{side}",
                )
            )
            contacts.append(ContactRule(brg_n, tn, "mating"))
            contacts.append(ContactRule(brg_n, f"parallel_base_torque_shaft_{side}", "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(brg_n, f"five_bar_proximal_{side}", "mating"))

            # Lightweight hollow 12x8 mm 6061-T6 vertical torque tube enclosed inside hollow rear mast (81% lighter than solid steel!)
            sh_z0 = h + 0.4
            sh_z1 = z_plane + 10.0
            sh_len = sh_z1 - sh_z0
            sh_n = f"parallel_base_torque_shaft_{side}"
            parts.append(
                PartNode(
                    name=sh_n,
                    shape=hollow_cylinder_along(sh_len, 6.0, 4.0, axis="z"),
                    location=make_location((mx, p.parallel_base_y_mm, sh_z0 + sh_len / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Hollow 12x8 mm 6061-T6 vertical torque tube coupling base motor to 5-bar proximal arm ({side})",
                    moving=True,
                    color=(0.74, 0.78, 0.82),
                    subsystem="parallel_frame",
                )
            )
            contacts.append(ContactRule(sh_n, tn, "sliding", min_clearance_mm=2.0))
            contacts.append(ContactRule(sh_n, subdeck_n, "mating"))

        # Rear cross tie bridge connecting left & right parallel masts cleanly BETWEEN posts (zero overlap!)
        bridge_n = "parallel_rear_tower_tie_beam"
        parts.append(
            PartNode(
                name=bridge_n,
                shape=hollow_tube(p.parallel_base_spacing_mm - 36.4, 34.0, 3.0, axis="x"),
                location=make_location((p.parallel_center_x_mm, p.parallel_base_y_mm, tower_top_z - 34.0)),
                category="stock",
                material="aluminum_6061",
                description="Rear 5-bar parallel structural tie bridge between drive masts",
                color=(0.54, 0.60, 0.66),
                subsystem="parallel_frame",
            )
        )
        contacts.append(ContactRule(bridge_n, "parallel_rear_tower_post_left", "mating"))
        contacts.append(ContactRule(bridge_n, "parallel_rear_tower_post_right", "mating"))

        # --- 4. Solved 5-Bar Parallel Linkage + Parallel Tensioned Tendon Cables ---
        hx = pose.get("head_x_mm", p.parallel_center_x_mm)
        hy = pose.get("head_y_mm", 55.0)
        h_plunge = pose.get("head_plunge_mm", 0.0)
        lx_t, ly_t = self._to_local_5bar(p, hx, hy)
        sol = self._kinematics(p).solve_ik(lx_t, ly_t)

        z_l1 = z_plane
        z_l2_l = z_plane - 16.0
        z_l2_r = z_plane - 32.0

        l1_poly = dogbone_link_profile(p.parallel_l1_mm, 13.0, 7.5)
        l1_holes = [(0.0, 0.0, 12.5), (p.parallel_l1_mm, 0.0, 8.5)]
        l2_poly = dogbone_link_profile(p.parallel_l2_mm, 11.0, 6.0)
        l2_holes = [(0.0, 0.0, 8.5), (p.parallel_l2_mm, 0.0, 8.5)]

        el_l_w = (p.parallel_center_x_mm + sol["elbow_left_xy_mm"][0], p.parallel_base_y_mm + sol["elbow_left_xy_mm"][1])
        el_r_w = (p.parallel_center_x_mm + sol["elbow_right_xy_mm"][0], p.parallel_base_y_mm + sol["elbow_right_xy_mm"][1])

        arm_configs = [
            ("left", (ol_x, p.parallel_base_y_mm), el_l_w, sol["theta_left_deg"], sol["distal_left_deg"], z_l2_l),
            ("right", (or_x, p.parallel_base_y_mm), el_r_w, sol["theta_right_deg"], sol["distal_right_deg"], z_l2_r),
        ]
        for side, base_xy, el_xy, th_prox, th_dist, z_l2 in arm_configs:
            l1_n = f"five_bar_proximal_{side}"
            parts.append(
                PartNode(
                    name=l1_n,
                    shape=extruded_polygon(l1_poly, 10.0, plane="XY", centered=True, holes_2d=l1_holes),
                    location=make_location((base_xy[0], base_xy[1], z_l1), rot_axis=(0.0, 0.0, 1.0), rot_deg=th_prox),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Base-driven 5-bar proximal link ({side}, L={p.parallel_l1_mm:.0f} mm)",
                    moving=True,
                    color=(0.24, 0.56, 0.78),
                    subsystem="parallel_frame",
                    dxf_profile_2d=l1_poly,
                    dxf_holes_2d=l1_holes,
                    dxf_name=f"m12_5bar_proximal_{side}",
                )
            )
            contacts.append(ContactRule(l1_n, f"parallel_base_torque_shaft_{side}", "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(l1_n, f"parallel_rear_tower_post_{side}", "mating"))

            l2_n = f"five_bar_distal_{side}"
            parts.append(
                PartNode(
                    name=l2_n,
                    shape=extruded_polygon(l2_poly, 8.0, plane="XY", centered=True, holes_2d=l2_holes),
                    location=make_location((el_xy[0], el_xy[1], z_l2), rot_axis=(0.0, 0.0, 1.0), rot_deg=th_dist),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Lightweight 5-bar distal link ({side}, L={p.parallel_l2_mm:.0f} mm)",
                    moving=True,
                    color=(0.30, 0.68, 0.74),
                    subsystem="parallel_frame",
                    dxf_profile_2d=l2_poly,
                    dxf_holes_2d=l2_holes,
                    dxf_name=f"m12_5bar_distal_{side}",
                )
            )

            # Elbow pin coupling proximal and distal link
            epin_h = (z_l1 - z_l2) + 14.0
            epin_n = f"five_bar_elbow_pin_{side}"
            parts.append(
                PartNode(
                    name=epin_n,
                    shape=cylinder_along(epin_h, 4.0, axis="z"),
                    location=make_location((el_xy[0], el_xy[1], 0.5 * (z_l1 + z_l2))),
                    category="stock",
                    material="steel",
                    description=f"8 mm 5-bar elbow pivot pin ({side})",
                    moving=True,
                    color=(0.74, 0.78, 0.82),
                    subsystem="parallel_frame",
                )
            )
            contacts.append(ContactRule(epin_n, l1_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(epin_n, l2_n, "sliding", min_clearance_mm=0.2))

            # Parallel tensioned tendon cable running cleanly above distal link to drive head roller/peel from base!
            cab_n = f"five_bar_tendon_cable_{side}"
            cab_mid_x = 0.5 * (el_xy[0] + hx)
            cab_mid_y = 0.5 * (el_xy[1] + hy)
            parts.append(
                PartNode(
                    name=cab_n,
                    shape=cylinder_along(p.parallel_l2_mm - 20.0, 1.6, axis="x"),
                    location=make_location((cab_mid_x, cab_mid_y, z_l2 + 7.2), rot_axis=(0.0, 0.0, 1.0), rot_deg=th_dist),
                    category="stock",
                    material="steel",
                    description=f"Tensioned remote tendon drive cable routing actuation from base ({side})",
                    moving=True,
                    color=(0.24, 0.28, 0.34),
                    subsystem="parallel_frame",
                )
            )
            contacts.append(ContactRule(cab_n, l2_n, "mating"))
            contacts.append(ContactRule(cab_n, epin_n, "mating"))

        # Common 5-bar end-effector wrist pin + spring-retracted vertical compliance sleeve
        wpin_n = "five_bar_wrist_hub_pin"
        parts.append(
            PartNode(
                name=wpin_n,
                shape=cylinder_along(46.0 + h_plunge, 4.0, axis="z"),
                location=make_location((hx, hy, z_l2_l - 8.0 - h_plunge / 2.0)),
                category="stock",
                material="steel",
                description="5-bar common wrist pin with passive upward spring-return travel",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="parallel_frame",
            )
        )
        contacts.append(ContactRule(wpin_n, "five_bar_distal_left", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(wpin_n, "five_bar_distal_right", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(wpin_n, "five_bar_tendon_cable_left", "mating"))
        contacts.append(ContactRule(wpin_n, "five_bar_tendon_cable_right", "mating"))

        sp_parts, sp_contacts = build_spring_retract_stop(
            prefix="head_retract",
            origin=make_location((hx, hy, z_l2_l + 9.4)),
            spring_height_mm=28.0,
            outer_radius_mm=10.0,
            moving=True,
        )
        parts.extend(sp_parts)
        contacts.extend(sp_contacts)
        contacts.append(ContactRule("head_retract_hard_stop_collar", "five_bar_distal_left", "mating"))
        contacts.append(ContactRule("head_retract_hard_stop_collar", wpin_n, "mating"))
        contacts.append(ContactRule("head_retract_hard_stop_collar", "five_bar_tendon_cable_left", "mating"))

        # --- 5. Ultra-Lightweight (< 150 g B-Rep Volumetric Mass!) Foam-Shrouded Wipe-Web / Peeler Head ---
        # Mounted below compact magnetic breakaway wrist with tight 0.25 mm pin bore (single connected component!)
        wrist_z = z_l2_l - 38.0 - h_plunge
        bw_up_n = "ultralight_breakaway_upper"
        parts.append(
            PartNode(
                name=bw_up_n,
                shape=hollow_cylinder_along(7.0, 12.0, 4.25, axis="z"),
                location=make_location((hx, hy, wrist_z + 3.6)),
                category="printable-study",
                material="pom_acetal",
                description="Ultra-lightweight POM magnetic breakaway upper wrist collar",
                moving=True,
                color=(0.45, 0.52, 0.60),
                subsystem="ultra_light_head",
                printable=True,
            )
        )
        bw_mag_n = "ultralight_breakaway_magnet_ring"
        parts.append(
            PartNode(
                name=bw_mag_n,
                shape=hollow_cylinder_along(4.0, 10.5, 8.0, axis="z"),
                location=make_location((hx, hy, wrist_z - 2.0)),
                category="purchased-envelope",
                material="steel",
                description="Calibrated micro magnetic breakaway ring (nominal 8 N assumption; unmeasured hardware)",
                moving=True,
                color=(0.88, 0.24, 0.22),
                subsystem="ultra_light_head",
            )
        )
        bw_lo_n = "ultralight_breakaway_lower"
        parts.append(
            PartNode(
                name=bw_lo_n,
                shape=hollow_cylinder_along(7.0, 12.0, 6.5, axis="z"),
                location=make_location((hx, hy, wrist_z - 7.6)),
                category="printable-study",
                material="pom_acetal",
                description="Ultra-lightweight POM magnetic breakaway lower seat collar",
                moving=True,
                color=(0.94, 0.64, 0.18),
                subsystem="ultra_light_head",
                printable=True,
            )
        )
        contacts.append(ContactRule(bw_up_n, wpin_n, "mating"))
        contacts.append(ContactRule(bw_up_n, bw_mag_n, "mating"))
        contacts.append(ContactRule(bw_mag_n, bw_lo_n, "mating"))

        # Soft closed-cell PU foam protective bumper shroud enveloping the micro wipe-web cartridge
        head_z = wrist_z - 29.0
        shroud_outer = rounded_plate(114.0, 76.0, 34.0, corner_r_mm=14.0)
        shroud_inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -5.0)).box(98.0, 60.0, 28.0).val()
        shroud_n = "ultralight_foam_shroud"
        parts.append(
            PartNode(
                name=shroud_n,
                shape=cq.Workplane("XY").add(shroud_outer).cut(shroud_inner).val(),
                location=make_location((hx, hy, head_z)),
                category="elastomer-study",
                material="pu_foam",
                description="Soft closed-cell PU foam protective shroud encasing ultra-light head",
                moving=True,
                color=(0.74, 0.90, 0.94),
                subsystem="ultra_light_head",
            )
        )
        contacts.append(ContactRule(shroud_n, bw_lo_n, "mating"))

        # Thin-wall 1.8 mm PETG micro wipe-web cassette frame nested inside foam shroud
        tray_outer = cq.Workplane("XY").box(94.0, 56.0, 22.0)
        tray_inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -2.0)).box(90.0, 52.0, 22.0)
        tray_n = "ultralight_wipe_web_tray"
        parts.append(
            PartNode(
                name=tray_n,
                shape=tray_outer.cut(tray_inner).val(),
                location=make_location((hx, hy, head_z - 4.0)),
                category="printable-study",
                material="petg",
                description="Thin-wall PETG ultra-light continuous wipe-web cartridge tray",
                moving=True,
                color=(0.18, 0.62, 0.62),
                subsystem="ultra_light_head",
                printable=True,
            )
        )
        contacts.append(ContactRule(tray_n, shroud_n, "mating"))

        # Hollow POM micro supply & ratcheted take-up spools + hollow silicone wiping roller protruding downward
        for s_name, dx_s, col in (("supply", -28.0, (0.94, 0.96, 0.98)), ("takeup", 28.0, (0.60, 0.64, 0.68))):
            sp_n = f"ultralight_wipe_{s_name}_spool"
            parts.append(
                PartNode(
                    name=sp_n,
                    shape=hollow_cylinder_along(48.0, 8.0, 6.2, axis="y"),
                    location=make_location((hx + dx_s, hy, head_z - 5.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Ultra-light hollow POM wipe-web {s_name} micro-spool",
                    moving=True,
                    color=col,
                    subsystem="ultra_light_head",
                    printable=True,
                )
            )
            contacts.append(ContactRule(sp_n, tray_n, "mating"))

        roller_n = "ultralight_silicone_wipe_roller"
        parts.append(
            PartNode(
                name=roller_n,
                shape=hollow_cylinder_along(48.0, 8.5, 6.2, axis="y"),
                location=make_location((hx, hy, head_z - 19.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Ultra-light hollow Shore-30A compliant wiping roller",
                moving=True,
                color=(0.36, 0.80, 0.86),
                subsystem="ultra_light_head",
            )
        )
        contacts.append(ContactRule(roller_n, tray_n, "mating"))

        # Dual-mode lightweight tab/peeler attachment on front face of head
        if p.diaper_mode == "indexed_cassette":
            cam_n = "ultralight_indexed_wing_presser"
            parts.append(
                PartNode(
                    name=cam_n,
                    shape=cq.Workplane("XY").box(40.0, 5.5, 16.0).val(),
                    location=make_location((hx, hy - 41.2, head_z - 12.0)),
                    category="printable-study",
                    material="petg",
                    description="Ultra-light indexed-cassette wing alignment presser blade",
                    moving=True,
                    color=(0.24, 0.72, 0.64),
                    subsystem="ultra_light_head",
                    printable=True,
                )
            )
            contacts.append(ContactRule(cam_n, shroud_n, "mating"))
        else:
            for side, sx in (("a", -1.0), ("b", 1.0)):
                fn = f"ultralight_std_peel_finger_{side}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cq.Workplane("XY").box(10.0, 6.0, 18.0).val(),
                        location=make_location((hx + sx * 18.0, hy - 41.4, head_z - 13.0)),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Ultra-light compliant standard-tab peeler finger ({side})",
                        moving=True,
                        color=(0.88, 0.38, 0.46),
                        subsystem="ultra_light_head",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(fn, shroud_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"five_bar_ik": sol, "bladder_lift_mm": bladder_lift},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M12Params)
        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph)
        head_mass_kg = self._compute_ultra_light_head_mass_g(params) / 1000.0
        # Exact B-Rep volumetric overhead moving mass = exposed 5-bar linkage + retract wrist + breakaway head above bed
        # (excludes bed-plane soft silicone hip-lift bladders & stationary-axis hollow torque tubes enclosed inside rear masts)
        hw = load_hardware_reference()
        overhead_mass_kg = sum(
            (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            for pt in nom_graph.parts
            if pt.moving
            and pt.subsystem in ("parallel_frame", "passive_safety", "ultra_light_head")
            and not pt.name.startswith("parallel_base_torque_shaft_")
        )
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": "five_bar_left_theta", "type": "hinge", "axis": [0, 0, 1], "range_deg": [-155.0, -25.0]},
                {"name": "five_bar_right_theta", "type": "hinge", "axis": [0, 0, 1], "range_deg": [-155.0, -25.0]},
                {"name": "head_compliance_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.head_plunge_max_mm]},
                {"name": "pneumatic_bladder_lift", "type": "slide", "axis": [0, 0, 1], "range_mm": [0.0, params.bladder_max_inflation_mm]},
            ],
            actuators=[
                {"name": "base_motor_left", "joint": "five_bar_left_theta", "location": "lower_cabinet"},
                {"name": "base_motor_right", "joint": "five_bar_right_theta", "location": "lower_cabinet"},
                {"name": "low_pressure_blower", "joint": "pneumatic_bladder_lift", "pressure_cap_kpa": params.bladder_relief_pressure_kpa},
            ],
            passive_safety_features=[
                f"mechanical_pneumatic_relief_valve_le_{params.bladder_relief_pressure_kpa:.1f}kpa",
                "zero_rigid_joint_silicone_hip_lift_bladders",
                f"ultra_light_foam_shrouded_head_{round(head_mass_kg * 1000.0, 1)}g_lt_150g",
                "base_mounted_motors_and_hollow_al_torque_tubes",
                "magnetic_breakaway_micro_wrist_and_upward_return_spring",
                "rear_astm_f2057_wall_antitip_brackets_and_tilt_wheels",
            ],
            overhead_moving_mass_kg=round(overhead_mass_kg, 3),
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
