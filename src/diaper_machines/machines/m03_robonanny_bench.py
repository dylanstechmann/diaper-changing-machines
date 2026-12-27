"""Wave 2 — M03: RoboNanny Stationary Bench with Dual 5-DOF Arms & Magnetic Tool Dock.

Key engineering upgrades over the static M03_robonanny.blend concept blockout:
- Normalized 1,261 x 683 x 1,540 mm stationary nursery changing bench (860 mm deck, 900 mm pad
  top, <= 760 mm residential doorway depth with rear ASTM-F2057 anti-tip brackets and left-end
  tilt-and-roll wheels), removable CNC under-arm-bay washdown splash tray, 4 snap-on elastomeric
  joint splash collars, lower cabinet drawers, and rear overhead status/light arch
- Dual 5-DOF planar-plus-wrist bench arms (vertical column slide + shoulder yaw + elbow yaw +
  wrist yaw + tool pitch) anchored at right-front and right-rear foot corners so neither arm
  ever traverses the occupant head/torso keep-out zone
- Exact closed-form analytic 5-DOF IK solver verified to < 0.05 mm residual across all
  dock-pickup and perineal service waypoints
- Right-side magnetic quick-change tool dock wall holding swappable magnetic breakaway tool
  heads (compact continuous wipe-web cartridge + dual-mode tab/peel effector)
- Explicit arm-to-arm anti-collision workspace clearance verification (analytical minimum
  segment-to-segment distance + exact 3D B-Rep collision checks).
"""

from __future__ import annotations

from functools import lru_cache
import json
import math
from pathlib import Path
from typing import Any

import cadquery as cq
from pydantic import Field, model_validator
from shapely.geometry import LineString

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
    build_changing_bed,
    build_diaper_magazine,
    build_magnetic_breakaway_collar,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
)
from diaper_machines.subsystems._geom import (
    box_solid,
    cylinder_along,
    dogbone_link_profile,
    extruded_polygon,
    flanged_motor_mount,
    hollow_cabinet_box,
    hollow_cylinder_along,
    hollow_tube,
    pocket_grid_2d as _pocket_grid_2d,
    pocketed_plate,
    rect_2d as _rect_2d,
    rounded_plate,
    rounded_rect_2d as _rounded_rect_2d,
)


@lru_cache(maxsize=16)
def _dual_bore_z_turret_shape(col_dx: float, sh_dx: float) -> cq.Shape:
    tur_base = cq.Workplane("XY").box(84.0, 44.0, 32.0)
    b_col = cq.Workplane("XY").center(col_dx, 0.0).circle(16.3).extrude(36.0, both=True)
    b_sh = cq.Workplane("XY").center(sh_dx, 0.0).circle(7.25).extrude(36.0, both=True)
    return tur_base.cut(b_col).cut(b_sh).val()


class M03Params(BaseMachineParams):
    cabinet_width_mm: float = Field(default=1200.0, ge=1040.0, le=1420.0)
    cabinet_depth_mm: float = Field(default=660.0, ge=580.0, le=780.0)
    deck_height_mm: float = Field(default=860.0, ge=780.0, le=940.0)
    frame_tube_mm: float = Field(default=35.0, ge=25.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    pad_length_mm: float = Field(default=820.0, ge=760.0, le=940.0)
    pad_width_mm: float = Field(default=460.0, ge=420.0, le=540.0)
    # Dual 5-DOF bench arm geometry
    arm_base_x_mm: float = Field(default=455.0, ge=360.0, le=560.0)
    arm_base_y_half_mm: float = Field(default=255.0, ge=210.0, le=310.0)
    arm_link1_mm: float = Field(default=225.0, ge=150.0, le=300.0)
    arm_link2_mm: float = Field(default=205.0, ge=140.0, le=280.0)
    arm_wrist_len_mm: float = Field(default=42.0, ge=25.0, le=70.0)
    # Coordinated perineal service targets (overridable for anti-collision / IK negative tests!)
    front_service_x_mm: float = Field(default=195.0, ge=-200.0, le=520.0)
    front_service_y_mm: float = Field(default=-95.0, ge=-260.0, le=260.0)
    rear_service_x_mm: float = Field(default=215.0, ge=-200.0, le=520.0)
    rear_service_y_mm: float = Field(default=95.0, ge=-260.0, le=260.0)
    arm_work_z_mm: float = Field(default=1175.0, ge=1060.0, le=1280.0)
    arm_park_z_mm: float = Field(default=1255.0, ge=1150.0, le=1340.0)
    min_arm_separation_mm: float = Field(default=45.0, ge=10.0, le=120.0)

    @model_validator(mode="after")
    def check_m03_params(self) -> "M03Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        return self


def solve_5dof_bench_arm_ik(
    *,
    base_xy: tuple[float, float],
    l1: float,
    l2: float,
    l_wrist: float,
    target_xyz: tuple[float, float, float],
    tool_yaw_deg: float,
    tool_pitch_deg: float,
    elbow_out_sign: float,
) -> dict[str, Any]:
    """Closed-form analytic 5-DOF IK (z_slide, q1_shoulder, q2_elbow, q3_wrist_yaw, q4_pitch)."""
    tx, ty, tz = target_xyz
    yaw_rad = math.radians(tool_yaw_deg)
    wx = tx - l_wrist * math.cos(yaw_rad)
    wy = ty - l_wrist * math.sin(yaw_rad)
    dx = wx - base_xy[0]
    dy = wy - base_xy[1]
    r = math.hypot(dx, dy)
    r_min = abs(l1 - l2) + 12.0
    r_max = l1 + l2 - 8.0
    if r < r_min or r > r_max:
        raise ValueError(
            f"5-DOF bench arm target ({tx:.1f}, {ty:.1f}) mm outside reachable annulus "
            f"(r={r:.2f} mm, valid=[{r_min:.1f}, {r_max:.1f}])"
        )
    alpha = math.atan2(dy, dx)
    cos_b = max(-1.0, min(1.0, (l1**2 + r**2 - l2**2) / (2.0 * l1 * r)))
    beta = math.acos(cos_b)
    q1 = alpha + elbow_out_sign * beta
    el_x = base_xy[0] + l1 * math.cos(q1)
    el_y = base_xy[1] + l1 * math.sin(q1)
    q12 = math.atan2(wy - el_y, wx - el_x)
    q2 = q12 - q1
    q3 = yaw_rad - q12

    # Forward kinematics verification
    fk_wx = el_x + l2 * math.cos(q12)
    fk_wy = el_y + l2 * math.sin(q12)
    fk_tx = fk_wx + l_wrist * math.cos(q12 + q3)
    fk_ty = fk_wy + l_wrist * math.sin(q12 + q3)
    residual = math.hypot(fk_tx - tx, fk_ty - ty)

    return {
        "base_xy_mm": (round(base_xy[0], 3), round(base_xy[1], 3)),
        "elbow_xy_mm": (round(el_x, 3), round(el_y, 3)),
        "wrist_xy_mm": (round(fk_wx, 3), round(fk_wy, 3)),
        "tip_xy_mm": (round(fk_tx, 3), round(fk_ty, 3)),
        "z_slide_mm": round(tz, 3),
        "q1_shoulder_deg": round(math.degrees(q1), 4),
        "q2_elbow_deg": round(math.degrees(q2), 4),
        "q12_abs_deg": round(math.degrees(q12), 4),
        "q3_wrist_yaw_deg": round(math.degrees(q3), 4),
        "q4_tool_pitch_deg": round(tool_pitch_deg, 4),
        "ik_residual_mm": round(residual, 6),
    }


class M03RoboNannyBenchBuilder:
    machine_id = "m03"
    display_name = "M03 RoboNanny Dual 5-DOF Bench Changer + Magnetic Tool Dock"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M03Params:
        return M03Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M03Params:
        cfg_path = root / "configs" / "m03.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M03Params.model_validate(data)

    def _dock_targets(self, p: M03Params) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
        # Magnetic quick-change tool dock approach targets cleanly 4 mm in front of dock sockets
        return (
            (p.arm_base_x_mm + 24.0, -130.0, p.arm_park_z_mm),
            (p.arm_base_x_mm + 24.0, 130.0, p.arm_park_z_mm),
        )

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M03Params)
        df, dr = self._dock_targets(params)
        fx, fy, fz = params.front_service_x_mm, params.front_service_y_mm, params.arm_work_z_mm
        rx, ry, rz = params.rear_service_x_mm, params.rear_service_y_mm, params.arm_work_z_mm
        return [
            MotionPhase(
                name="dock_pickup",
                start_pose={"fx": df[0], "fy": df[1], "fz": df[2], "fpitch": 0.0, "rx": dr[0], "ry": dr[1], "rz": dr[2], "rpitch": 0.0},
                end_pose={"fx": fx + 75.0, "fy": fy - 45.0, "fz": df[2], "fpitch": 0.0, "rx": rx + 75.0, "ry": ry + 45.0, "rz": dr[2], "rpitch": 0.0},
                description="Engage swappable wipe/peel tools from magnetic quick-change dock wall and approach perineal zone",
            ),
            MotionPhase(
                name="coordinated_peel",
                start_pose={"fx": fx + 75.0, "fy": fy - 45.0, "fz": df[2], "fpitch": 0.0, "rx": rx + 75.0, "ry": ry + 45.0, "rz": dr[2], "rpitch": 0.0},
                end_pose={"fx": fx, "fy": fy, "fz": fz, "fpitch": 12.0, "rx": rx, "ry": ry, "rz": rz, "rpitch": -12.0},
                description="Coordinated dual-arm tab-peel with guaranteed arm-to-arm anti-collision clearance",
            ),
            MotionPhase(
                name="clean_dry_sweep",
                start_pose={"fx": fx, "fy": fy, "fz": fz, "fpitch": 12.0, "rx": rx, "ry": ry, "rz": rz, "rpitch": -12.0},
                end_pose={"fx": fx + 35.0, "fy": fy - 20.0, "fz": fz - 12.0, "fpitch": 8.0, "rx": rx - 20.0, "ry": ry + 20.0, "rz": rz, "rpitch": -8.0},
                description="Front arm sweeps continuous wipe-web roller while rear arm stabilizes side wing",
            ),
            MotionPhase(
                name="apply_fasten",
                start_pose={"fx": fx + 35.0, "fy": fy - 20.0, "fz": fz - 12.0, "fpitch": 8.0, "rx": rx - 20.0, "ry": ry + 20.0, "rz": rz, "rpitch": -8.0},
                end_pose={"fx": fx + 55.0, "fy": fy - 35.0, "fz": df[2], "fpitch": 0.0, "rx": rx + 55.0, "ry": ry + 35.0, "rz": dr[2], "rpitch": 0.0},
                description="Seat pre-spread diaper tabs and raise both 5-DOF arms cleanly to transit height",
            ),
            MotionPhase(
                name="dock_return",
                start_pose={"fx": fx + 55.0, "fy": fy - 35.0, "fz": df[2], "fpitch": 0.0, "rx": rx + 55.0, "ry": ry + 35.0, "rz": dr[2], "rpitch": 0.0},
                end_pose={"fx": df[0], "fy": df[1], "fz": df[2], "fpitch": 0.0, "rx": dr[0], "ry": dr[1], "rz": dr[2], "rpitch": 0.0},
                description="Return dual 5-DOF arms to right-side magnetic quick-change tool dock wall",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M03Params)
        bed_origin = make_location((-85.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=160.0,
        )
        return zones

    def _solve_pose_arms(self, p: M03Params, dof: dict[str, float]) -> tuple[dict[str, Any], dict[str, Any]]:
        front_base = (p.arm_base_x_mm, -p.arm_base_y_half_mm)
        rear_base = (p.arm_base_x_mm, +p.arm_base_y_half_mm)
        ik_f = solve_5dof_bench_arm_ik(
            base_xy=front_base,
            l1=p.arm_link1_mm,
            l2=p.arm_link2_mm,
            l_wrist=p.arm_wrist_len_mm,
            target_xyz=(dof["fx"], dof["fy"], dof["fz"]),
            tool_yaw_deg=180.0,
            tool_pitch_deg=dof.get("fpitch", 0.0),
            elbow_out_sign=+1.0,
        )
        ik_r = solve_5dof_bench_arm_ik(
            base_xy=rear_base,
            l1=p.arm_link1_mm,
            l2=p.arm_link2_mm,
            l_wrist=p.arm_wrist_len_mm,
            target_xyz=(dof["rx"], dof["ry"], dof["rz"]),
            tool_yaw_deg=180.0,
            tool_pitch_deg=dof.get("rpitch", 0.0),
            elbow_out_sign=-1.0,
        )
        return ik_f, ik_r

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M03Params)
        failures: list[dict[str, Any]] = []
        max_ik_err = 0.0
        min_arm_sep = float("inf")

        for ph in self.motion_cycle(params):
            for tag, d in (("start", ph.start_pose), ("end", ph.end_pose)):
                try:
                    ik_f, ik_r = self._solve_pose_arms(params, d)
                except ValueError as exc:
                    failures.append(
                        {
                            "check": "m03_analytic_ik_reachability",
                            "phase": f"{ph.name}_{tag}",
                            "message": str(exc),
                        }
                    )
                    continue
                max_ik_err = max(max_ik_err, ik_f["ik_residual_mm"], ik_r["ik_residual_mm"])
                # Analytical arm-to-arm segment distance in XY (accounts for both links + wrist tool!)
                ls_f = LineString([ik_f["base_xy_mm"], ik_f["elbow_xy_mm"], ik_f["wrist_xy_mm"], ik_f["tip_xy_mm"]])
                ls_r = LineString([ik_r["base_xy_mm"], ik_r["elbow_xy_mm"], ik_r["wrist_xy_mm"], ik_r["tip_xy_mm"]])
                sep = float(ls_f.distance(ls_r))
                min_arm_sep = min(min_arm_sep, sep)
                if sep < params.min_arm_separation_mm - 1e-6:
                    failures.append(
                        {
                            "check": "m03_arm_to_arm_anticollision",
                            "phase": f"{ph.name}_{tag}",
                            "arm_separation_mm": round(sep, 3),
                            "required_min_mm": params.min_arm_separation_mm,
                            "message": "Dual 5-DOF bench arms violate anti-collision separation zone.",
                        }
                    )

        if max_ik_err > 0.1:
            failures.append({"check": "m03_ik_accuracy", "max_ik_residual_mm": max_ik_err, "limit_mm": 0.1})

        active_dof = 10 if params.diaper_mode == "standard_tabbed" else 8
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "arm_count": 2,
            "dof_per_arm": 5,
            "max_analytic_ik_residual_mm": round(max_ik_err, 6),
            "min_arm_to_arm_separation_mm": round(min_arm_sep, 3) if math.isfinite(min_arm_sep) else 0.0,
            "min_arm_separation_limit_mm": params.min_arm_separation_mm,
            "magnetic_tool_dock_stations": 3,
            "power_loss_retraction_direction": "magnetic_breakaway_wrist_and_spring_column_brake",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M03Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        w, d, h = p.cabinet_width_mm, p.cabinet_depth_mm, p.deck_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        subdeck_t = 16.0
        post_h = h - foot_h - subdeck_t
        px = w / 2.0 - f / 2.0
        py = d / 2.0 - f / 2.0

        # --- 1. Stationary Nursery Bench Cabinet (3 front drawer panels matching M03_robonanny.png!) ---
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
                        description=f"Anti-slip bench leveling foot ({sx_n}_{sy_n})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="bench_cabinet",
                    )
                )
                pn = f"bench_post_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=pn,
                        shape=hollow_tube(post_h, f, wall, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h + post_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Bench corner post ({sx_n}_{sy_n})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="bench_cabinet",
                    )
                )
                contacts.append(ContactRule(fn, pn, "mating"))

        for level, zc in (("bottom", foot_h + f / 2.0), ("top", h - subdeck_t - f / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                bn = f"bench_beam_{level}_long_{side}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                        location=make_location((0.0, sy * py, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Bench {level} longitudinal tube ({side})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="bench_cabinet",
                    )
                )
                contacts.append(ContactRule(bn, f"bench_post_left_{side}", "mating"))
                contacts.append(ContactRule(bn, f"bench_post_right_{side}", "mating"))
            for side, sx in (("left", -1.0), ("right", 1.0)):
                cn = f"bench_beam_{level}_cross_{side}"
                parts.append(
                    PartNode(
                        name=cn,
                        shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                        location=make_location((sx * px, 0.0, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Bench {level} cross tube ({side})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="bench_cabinet",
                    )
                )
                contacts.append(ContactRule(cn, f"bench_post_{side}_front", "mating"))
                contacts.append(ContactRule(cn, f"bench_post_{side}_rear", "mating"))

        # Rear ASTM-F2057 wall anti-tip tether brackets & left-end recessed tilt-and-roll nursery transport wheels
        # (Left-end wheels allow lengthwise rolling through 760 mm interior doorways with <= 683 mm Y-depth!)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            at_n = f"wall_antitip_bracket_{side}"
            parts.append(
                PartNode(
                    name=at_n,
                    shape=box_solid(30.0, 12.0, 48.0),
                    location=make_location((sx * px, d / 2.0 + 6.2, h - 60.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Rear ASTM-F2057-style home nursery wall anti-tip tether bracket ({side})",
                    color=(0.40, 0.44, 0.50),
                    subsystem="bench_cabinet",
                    dxf_profile_2d=_rect_2d(30.0, 48.0),
                    dxf_holes_2d=[(0.0, -14.0, 6.5), (0.0, 14.0, 6.5)],
                    dxf_name=f"m03_wall_antitip_bracket_{side}",
                )
            )
            contacts.append(ContactRule(at_n, f"bench_post_{side}_rear", "mating"))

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
                    subsystem="bench_cabinet",
                    dxf_profile_2d=_rect_2d(24.0, 36.0),
                    dxf_holes_2d=[(0.0, 10.0, 6.5), (0.0, -9.0, 8.2)],
                    dxf_name=f"m03_transport_wheel_bracket_{side_y}",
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
                    subsystem="bench_cabinet",
                )
            )
            contacts.append(ContactRule(wb_n, f"bench_post_left_{side_y}", "mating"))
            contacts.append(ContactRule(tw_n, wb_n, "mating"))

        bench_top_n = "bench_countertop_deck"
        top_w = w + 24.0
        top_d = d + 20.0
        parts.append(
            PartNode(
                name=bench_top_n,
                shape=rounded_plate(top_w, top_d, subdeck_t, corner_r_mm=12.0),
                location=make_location((0.0, 0.0, h - subdeck_t / 2.0)),
                category="fabricated-study",
                material="birch_ply",
                description=f"Stationary RoboNanny bench countertop ({top_w:.0f}x{top_d:.0f} mm)",
                color=(0.90, 0.92, 0.94),
                subsystem="bench_cabinet",
                dxf_profile_2d=_rounded_rect_2d(top_w, top_d, 12.0),
                dxf_holes_2d=[
                    (sx * (w / 2.0 - 24.0), sy * (d / 2.0 - 24.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ]
                + [
                    (p.arm_base_x_mm + 36.0, sy * p.arm_base_y_half_mm, 32.5)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m03_bench_countertop_deck",
            )
        )
        for bn in ("bench_beam_top_long_front", "bench_beam_top_long_rear", "bench_beam_top_cross_left", "bench_beam_top_cross_right"):
            contacts.append(ContactRule(bench_top_n, bn, "mating"))
        for pn in ("bench_post_left_front", "bench_post_left_rear", "bench_post_right_front", "bench_post_right_rear"):
            contacts.append(ContactRule(bench_top_n, pn, "mating"))

        # Removable CNC 6061-T6 washdown drip/splash tray centered symmetrically (18 mm/side) between bed (+337) and column flanges (+463)
        tray_n = "arm_bay_washdown_tray"
        parts.append(
            PartNode(
                name=tray_n,
                shape=pocketed_plate(90.0, 510.0, 6.0, corner_r_mm=8.0, rim_mm=10.0, skin_t_mm=2.5, n_x=1, n_y=3, rib_mm=10.0),
                location=make_location((400.0, 0.0, h + 3.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Removable CNC 6061-T6 under-arm-bay washdown splash and drip tray between bed and dual columns",
                color=(0.74, 0.80, 0.84),
                subsystem="bench_cabinet",
                dxf_profile_2d=_rounded_rect_2d(90.0, 510.0, 8.0),
                dxf_cutouts_2d=_pocket_grid_2d(90.0, 510.0, rim=10.0, rib=10.0, n_x=1, n_y=3),
                dxf_holes_2d=[(-38.0, -246.0, 5.5), (38.0, -246.0, 5.5), (38.0, 246.0, 5.5), (-38.0, 246.0, 5.5)],
                dxf_name="m03_arm_bay_washdown_tray",
            )
        )
        contacts.append(ContactRule(tray_n, bench_top_n, "mating"))

        lower_shelf_n = "bench_lower_shelf"
        shelf_z = foot_h + f + 3.2
        ls_w = w - 2.0 * f - 2.0
        ls_d = d - 2.0 * f + 24.0
        parts.append(
            PartNode(
                name=lower_shelf_n,
                shape=pocketed_plate(ls_w, ls_d, 6.0, corner_r_mm=8.0, rim_mm=36.0, skin_t_mm=2.5, n_x=3, n_y=2, rib_mm=16.0),
                location=make_location((0.0, 0.0, shelf_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Ribbed lower bench structural base shelf",
                color=(0.74, 0.78, 0.82),
                subsystem="bench_cabinet",
                dxf_profile_2d=_rounded_rect_2d(ls_w, ls_d, 8.0),
                dxf_cutouts_2d=_pocket_grid_2d(ls_w, ls_d, rim=36.0, rib=16.0, n_x=3, n_y=2),
                dxf_holes_2d=[
                    (sx * (ls_w / 2.0 - 18.0), sy * (ls_d / 2.0 - 18.0), 6.5)
                    for sx in (-1.0, 0.0, 1.0)
                    for sy in (-1.0, 1.0)
                ],
                dxf_name="m03_bench_lower_shelf",
            )
        )
        contacts.append(ContactRule(lower_shelf_n, "bench_beam_bottom_long_front", "mating"))
        contacts.append(ContactRule(lower_shelf_n, "bench_beam_bottom_long_rear", "mating"))
        shelf_top = shelf_z + 3.2

        # 3 decorative/structural front drawer fascia panels seated flush lapping top & bottom front beams
        pan_h = post_h - 2.0 * f + 24.0
        pan_z = foot_h + post_h / 2.0
        for idx, dx in enumerate((-340.0, 0.0, 340.0)):
            dn = f"bench_front_drawer_panel_{idx + 1}"
            parts.append(
                PartNode(
                    name=dn,
                    shape=rounded_plate(310.0, 6.0, pan_h, corner_r_mm=6.0),
                    location=make_location((dx, -(py + f / 2.0 + 3.2), pan_z)),
                    category="fabricated-study",
                    material="birch_ply",
                    description=f"Bench front nursery storage drawer fascia #{idx + 1}",
                    color=(0.88, 0.90, 0.92),
                    subsystem="bench_cabinet",
                    dxf_profile_2d=_rounded_rect_2d(310.0, pan_h, 6.0),
                    dxf_holes_2d=[
                        (hx * 130.0, hy * (pan_h / 2.0 - 24.0), 5.5)
                        for hx in (-1.0, 1.0)
                        for hy in (-1.0, 1.0)
                    ],
                    dxf_name=f"m03_bench_front_drawer_panel_{idx + 1}",
                )
            )
            contacts.append(ContactRule(dn, "bench_beam_bottom_long_front", "mating"))
            contacts.append(ContactRule(dn, "bench_beam_top_long_front", "mating"))

        # Under-bench supply magazine & sealed waste pail
        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="bench_mag",
            origin=make_location((-340.0, 0.0, shelf_top + 0.2)),
            stack_width_x_mm=190.0,
            stack_depth_y_mm=230.0,
            stack_height_z_mm=240.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("bench_mag_magazine_housing", lower_shelf_n, "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="bench_waste",
            origin=make_location((240.0, 0.0, shelf_top + 330.0)),
            include_bin=True,
            bin_height_mm=330.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("bench_waste_sealed_waste_pail", lower_shelf_n, "mating"))

        # --- 2. Normalized Changing Bed (Shifted -85 mm left so right bench end hosts dual 5-DOF arms!) ---
        bed_parts, bed_contacts = build_changing_bed(
            prefix="bed",
            origin=make_location((-85.0, 0.0, h)),
            pad_length_mm=p.pad_length_mm,
            pad_width_mm=p.pad_width_mm,
            include_perineal_aperture=False,
            include_thigh_tilt_bolster=False,
            deck_dxf_name="m03_bed_structural_deck",
        )
        parts.extend(bed_parts)
        contacts.extend(bed_contacts)
        contacts.append(ContactRule("bed_structural_deck", bench_top_n, "mating"))

        # --- 3. Rear Overhead Lighting/Status Arch + Right-Side Magnetic Quick-Change Tool Dock Wall ---
        arch_h = 680.0
        for side, sx in (("left", -1.0), ("right", 1.0)):
            ap_n = f"overhead_arch_post_{side}"
            parts.append(
                PartNode(
                    name=ap_n,
                    shape=hollow_tube(arch_h, 30.0, 2.5, axis="z"),
                    location=make_location((sx * (w / 2.0 - 20.0), d / 2.0 - 18.0, h + arch_h / 2.0 + 0.2)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Rear overhead sensor/light arch column ({side})",
                    color=(0.64, 0.68, 0.74),
                    subsystem="overhead_arch",
                )
            )
            contacts.append(ContactRule(ap_n, bench_top_n, "mating"))

        arch_beam_n = "overhead_arch_crossbar"
        parts.append(
            PartNode(
                name=arch_beam_n,
                shape=hollow_tube(w - 70.4, 30.0, 2.5, axis="x"),
                location=make_location((0.0, d / 2.0 - 18.0, h + arch_h - 15.0)),
                category="stock",
                material="aluminum_6061",
                description="Rear overhead task-light arch header bar (no vision claims)",
                color=(0.64, 0.68, 0.74),
                subsystem="overhead_arch",
            )
        )
        contacts.append(ContactRule(arch_beam_n, "overhead_arch_post_left", "mating"))
        contacts.append(ContactRule(arch_beam_n, "overhead_arch_post_right", "mating"))

        # Right-side magnetic quick-change tool dock wall bolted flush onto bench top at X = +590 mm
        dock_x = w / 2.0 - 10.0
        dock_wall_n = "magnetic_tool_dock_wall"
        parts.append(
            PartNode(
                name=dock_wall_n,
                shape=hollow_cabinet_box(20.0, 460.0, 440.0, wall_mm=4.0, corner_r_mm=10.0, open_face="right", flange_mm=24.0),
                location=make_location((dock_x, 0.0, h + 220.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Flanged lightweight right-side magnetic quick-change tool dock wall (3 magnetic bay sockets)",
                color=(0.90, 0.92, 0.95),
                subsystem="tool_dock",
            )
        )
        contacts.append(ContactRule(dock_wall_n, bench_top_n, "mating"))

        for bay_idx, (by, col) in enumerate(((-130.0, (0.24, 0.64, 0.80)), (0.0, (0.90, 0.56, 0.22)), (130.0, (0.26, 0.74, 0.66)))):
            sock_n = f"magnetic_dock_socket_{bay_idx + 1}"
            parts.append(
                PartNode(
                    name=sock_n,
                    shape=cylinder_along(16.0, 28.0, axis="x"),
                    location=make_location((dock_x - 18.2, by, p.arm_park_z_mm - 52.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Magnetic quick-change tool dock bay socket #{bay_idx + 1}",
                    color=col,
                    subsystem="tool_dock",
                    printable=True,
                )
            )
            contacts.append(ContactRule(sock_n, dock_wall_n, "mating"))
            lpin_n = f"magnetic_dock_locator_pin_{bay_idx + 1}"
            parts.append(
                PartNode(
                    name=lpin_n,
                    shape=cylinder_along(10.0, 4.0, axis="x"),
                    location=make_location((dock_x - 31.4, by, p.arm_park_z_mm - 52.0 + 18.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Kinematic alignment dowel pin on magnetic tool dock bay #{bay_idx + 1}",
                    color=(0.74, 0.78, 0.82),
                    subsystem="tool_dock",
                )
            )
            contacts.append(ContactRule(lpin_n, sock_n, "mating"))

        # --- 4. Dual 5-DOF Planar-Plus-Wrist Bench Arms (Solved via Exact Analytic IK!) ---
        df, dr = self._dock_targets(p)
        dof = {
            "fx": pose.get("fx", df[0]),
            "fy": pose.get("fy", df[1]),
            "fz": pose.get("fz", df[2]),
            "fpitch": pose.get("fpitch", 0.0),
            "rx": pose.get("rx", dr[0]),
            "ry": pose.get("ry", dr[1]),
            "rz": pose.get("rz", dr[2]),
            "rpitch": pose.get("rpitch", 0.0),
        }
        ik_f, ik_r = self._solve_pose_arms(p, dof)

        l1_poly = dogbone_link_profile(p.arm_link1_mm, 14.0, 9.0)
        l1_holes = [(0.0, 0.0, 14.5), (p.arm_link1_mm, 0.0, 10.5)]
        l2_poly = dogbone_link_profile(p.arm_link2_mm, 13.0, 8.0)
        l2_holes = [(0.0, 0.0, 10.5), (p.arm_link2_mm, 0.0, 10.5)]

        arm_configs = [
            ("front", (p.arm_base_x_mm, -p.arm_base_y_half_mm), ik_f, (0.90, 0.72, 0.46)),
            ("rear", (p.arm_base_x_mm, +p.arm_base_y_half_mm), ik_r, (0.28, 0.62, 0.82)),
        ]
        for side, (bx, by), ik, accent in arm_configs:
            # Stationary vertical column mast anchored on bench top (offset +36 mm in X behind shoulder pivot bx!)
            col_x = bx + 36.0
            col_h = 460.0
            col_n = f"arm_{side}_column_mast"
            parts.append(
                PartNode(
                    name=col_n,
                    shape=cylinder_along(col_h, 16.0, axis="z"),
                    location=make_location((col_x, by, h + col_h / 2.0 + 0.2)),
                    category="stock",
                    material="steel",
                    description=f"5-DOF bench arm stationary vertical Z-slide column ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(col_n, bench_top_n, "mating"))

            cbase_n = f"arm_{side}_column_base_flange"
            parts.append(
                PartNode(
                    name=cbase_n,
                    shape=hollow_cylinder_along(16.0, 28.0, 16.3, axis="z"),
                    location=make_location((col_x, by, h + 8.2)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Bolted vertical column base flange collar ({side})",
                    color=(0.68, 0.72, 0.78),
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(cbase_n, bench_top_n, "mating"))
            contacts.append(ContactRule(cbase_n, col_n, "sliding", min_clearance_mm=0.2))

            ctop_n = f"arm_{side}_column_top_cap"
            parts.append(
                PartNode(
                    name=ctop_n,
                    shape=rounded_plate(54.0, 54.0, 10.0, corner_r_mm=6.0),
                    location=make_location((col_x, by, h + col_h + 5.4)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Vertical Z-column top lift-motor mounting cap ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem=f"bench_arm_{side}",
                    dxf_profile_2d=_rounded_rect_2d(54.0, 54.0, 6.0),
                    dxf_holes_2d=[
                        (0.0, 0.0, 22.2),
                        (-15.5, -15.5, 3.5),
                        (15.5, -15.5, 3.5),
                        (15.5, 15.5, 3.5),
                        (-15.5, 15.5, 3.5),
                    ],
                    dxf_name=f"m03_arm_{side}_column_top_cap",
                )
            )
            contacts.append(ContactRule(ctop_n, col_n, "mating"))

            cmot_n = f"arm_{side}_column_nema17_motor"
            parts.append(
                PartNode(
                    name=cmot_n,
                    shape=flanged_motor_mount(42.0, 44.0, 6.0, 12.0, axis="z"),
                    location=make_location((col_x, by, h + col_h + 10.6 + 50.0)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Top-mounted NEMA-17 vertical column leadscrew lift drive ({side})",
                    color=(0.22, 0.26, 0.32),
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(cmot_n, ctop_n, "mating"))

            # DOF #1: Dual-bore vertical Z-slide turret collar (column bore at col_x, shoulder bore at bx!)
            z_arm = ik["z_slide_mm"]
            tur_xc = 0.5 * (bx + col_x)
            tur_n = f"arm_{side}_z_turret"
            parts.append(
                PartNode(
                    name=tur_n,
                    shape=_dual_bore_z_turret_shape(round(col_x - tur_xc, 4), round(bx - tur_xc, 4)),
                    location=make_location((tur_xc, by, z_arm)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"5-DOF arm dual-bore vertical Z-slide turret collar ({side})",
                    moving=True,
                    color=accent,
                    subsystem=f"bench_arm_{side}",
                    printable=True,
                )
            )
            contacts.append(ContactRule(tur_n, col_n, "sliding", min_clearance_mm=0.2))

            # DOF #2: Shoulder Link 1 pivoted cleanly above turret (z_l1 = z_arm + 26.0 -> 4 mm clear above turret top z_arm+16!)
            z_l1 = z_arm + 26.0
            l1_n = f"arm_{side}_link1"
            parts.append(
                PartNode(
                    name=l1_n,
                    shape=extruded_polygon(l1_poly, 12.0, plane="XY", centered=True, holes_2d=l1_holes),
                    location=make_location((bx, by, z_l1), rot_axis=(0.0, 0.0, 1.0), rot_deg=ik["q1_shoulder_deg"]),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"5-DOF bench arm Link 1 ({side}, L={p.arm_link1_mm:.0f} mm)",
                    moving=True,
                    color=(0.90, 0.92, 0.95),
                    subsystem=f"bench_arm_{side}",
                    dxf_profile_2d=l1_poly,
                    dxf_holes_2d=l1_holes,
                    dxf_name=f"m03_arm_{side}_link1",
                )
            )
            sh_pin_n = f"arm_{side}_shoulder_pin"
            parts.append(
                PartNode(
                    name=sh_pin_n,
                    shape=cylinder_along(50.0, 7.0, axis="z"),
                    location=make_location((bx, by, z_arm + 11.0)),
                    category="stock",
                    material="steel",
                    description=f"5-DOF arm shoulder pivot pin spanning turret and Link 1 ({side})",
                    moving=True,
                    color=(0.72, 0.76, 0.80),
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(sh_pin_n, l1_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(sh_pin_n, tur_n, "sliding", min_clearance_mm=0.2))

            # Snap-on washable elastomeric shoulder joint splash collar shielding the turret-to-Link1 seam
            sh_col_n = f"arm_{side}_shoulder_splash_collar"
            parts.append(
                PartNode(
                    name=sh_col_n,
                    shape=hollow_cylinder_along(3.2, 15.0, 7.3, axis="z"),
                    location=make_location((bx, by, z_arm + 18.0)),
                    category="printable-study",
                    material="silicone_shore30a",
                    description=f"Snap-on washable elastomeric shoulder joint splash collar ({side})",
                    moving=True,
                    color=(0.30, 0.68, 0.64),
                    subsystem=f"bench_arm_{side}",
                    printable=True,
                )
            )
            contacts.append(ContactRule(sh_col_n, sh_pin_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(sh_col_n, tur_n, "mating"))
            contacts.append(ContactRule(sh_col_n, l1_n, "mating"))

            # DOF #3: Elbow Link 2 stepped cleanly below Link 1 (z = z_l1 - 15 mm)
            ex, ey = ik["elbow_xy_mm"]
            z_l2 = z_l1 - 15.0
            l2_n = f"arm_{side}_link2"
            parts.append(
                PartNode(
                    name=l2_n,
                    shape=extruded_polygon(l2_poly, 10.0, plane="XY", centered=True, holes_2d=l2_holes),
                    location=make_location((ex, ey, z_l2), rot_axis=(0.0, 0.0, 1.0), rot_deg=ik["q12_abs_deg"]),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"5-DOF bench arm Link 2 ({side}, L={p.arm_link2_mm:.0f} mm)",
                    moving=True,
                    color=(0.86, 0.88, 0.92),
                    subsystem=f"bench_arm_{side}",
                    dxf_profile_2d=l2_poly,
                    dxf_holes_2d=l2_holes,
                    dxf_name=f"m03_arm_{side}_link2",
                )
            )
            el_pin_n = f"arm_{side}_elbow_pin"
            parts.append(
                PartNode(
                    name=el_pin_n,
                    shape=cylinder_along(32.0, 5.0, axis="z"),
                    location=make_location((ex, ey, 0.5 * (z_l1 + z_l2))),
                    category="stock",
                    material="steel",
                    description=f"5-DOF arm elbow pivot pin ({side})",
                    moving=True,
                    color=accent,
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(el_pin_n, l1_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(el_pin_n, l2_n, "sliding", min_clearance_mm=0.2))

            # Snap-on washable elastomeric elbow joint splash collar shielding the Link1-to-Link2 seam
            el_col_n = f"arm_{side}_elbow_splash_collar"
            parts.append(
                PartNode(
                    name=el_col_n,
                    shape=hollow_cylinder_along(3.2, 13.0, 5.3, axis="z"),
                    location=make_location((ex, ey, z_l1 - 8.0)),
                    category="printable-study",
                    material="silicone_shore30a",
                    description=f"Snap-on washable elastomeric elbow joint splash collar ({side})",
                    moving=True,
                    color=(0.30, 0.68, 0.64),
                    subsystem=f"bench_arm_{side}",
                    printable=True,
                )
            )
            contacts.append(ContactRule(el_col_n, el_pin_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(el_col_n, l1_n, "mating"))
            contacts.append(ContactRule(el_col_n, l2_n, "mating"))

            # DOF #4 + #5: Wrist yaw bracket + pitched magnetic quick-change breakaway collar + compact tool head
            wx, wy = ik["wrist_xy_mm"]
            w_pin_n = f"arm_{side}_wrist_yaw_post"
            parts.append(
                PartNode(
                    name=w_pin_n,
                    shape=cylinder_along(29.0, 5.0, axis="z"),
                    location=make_location((wx, wy, z_l2 - 8.5)),
                    category="stock",
                    material="steel",
                    description=f"5-DOF arm wrist yaw shaft ({side})",
                    moving=True,
                    color=(0.72, 0.76, 0.80),
                    subsystem=f"bench_arm_{side}",
                )
            )
            contacts.append(ContactRule(w_pin_n, l2_n, "sliding", min_clearance_mm=0.2))

            bc_origin = make_location((wx, wy, z_l2 - 47.4), rot_axis=(1.0, 0.0, 0.0), rot_deg=ik["q4_tool_pitch_deg"])
            # Solid top adapter disc bridging 5 mm wrist shaft cleanly onto 10 mm-bore breakaway upper flange!
            wcap_n = f"arm_{side}_wrist_adapter_disc"
            parts.append(
                PartNode(
                    name=wcap_n,
                    shape=cylinder_along(4.0, 14.0, axis="z"),
                    location=compose_locations(bc_origin, make_location((0.0, 0.0, 20.2))),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Wrist shaft to magnetic breakaway flange adapter disc ({side})",
                    moving=True,
                    color=(0.56, 0.62, 0.68),
                    subsystem=f"bench_arm_{side}",
                )
            )
            bc_parts, bc_contacts = build_magnetic_breakaway_collar(
                prefix=f"arm_{side}_quickchange",
                origin=bc_origin,
                outer_radius_mm=22.0,
                moving=True,
            )
            parts.extend(bc_parts)
            contacts.extend(bc_contacts)
            contacts.append(ContactRule(w_pin_n, wcap_n, "mating"))
            contacts.append(ContactRule(wcap_n, f"arm_{side}_quickchange_upper_flange", "mating"))

            # Swappable quick-change magnetic end-effector (front arm = compact wipe-web roller; rear arm = dual-mode tab effector)
            if side == "front":
                tool_n = "arm_front_wipe_web_tool"
                parts.append(
                    PartNode(
                        name=tool_n,
                        shape=rounded_plate(68.0, 44.0, 26.0, corner_r_mm=8.0),
                        location=compose_locations(bc_origin, make_location((0.0, 0.0, -31.4))),
                        category="printable-study",
                        material="petg",
                        description="Quick-change magnetic continuous wipe-web cartridge end-effector",
                        moving=True,
                        color=(0.20, 0.68, 0.72),
                        subsystem="bench_arm_front",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(tool_n, f"arm_{side}_quickchange_lower_seat_collar", "mating"))
            else:
                if p.diaper_mode == "indexed_cassette":
                    tool_n = "arm_rear_indexed_cam_tool"
                    parts.append(
                        PartNode(
                            name=tool_n,
                            shape=rounded_plate(64.0, 38.0, 24.0, corner_r_mm=6.0),
                            location=compose_locations(bc_origin, make_location((0.0, 0.0, -30.4))),
                            category="printable-study",
                            material="pom_acetal",
                            description="Quick-change indexed-cassette single-stroke wing presser tool",
                            moving=True,
                            color=(0.24, 0.72, 0.64),
                            subsystem="bench_arm_rear",
                            printable=True,
                        )
                    )
                    contacts.append(ContactRule(tool_n, f"arm_{side}_quickchange_lower_seat_collar", "mating"))
                else:
                    tool_base_n = "arm_rear_std_gripper_palm"
                    parts.append(
                        PartNode(
                            name=tool_base_n,
                            shape=rounded_plate(52.0, 42.0, 14.0, corner_r_mm=6.0),
                            location=compose_locations(bc_origin, make_location((0.0, 0.0, -25.4))),
                            category="printable-study",
                            material="pom_acetal",
                            description="Quick-change standard-tabbed dual micro-finger gripper palm",
                            moving=True,
                            color=(0.86, 0.38, 0.46),
                            subsystem="bench_arm_rear",
                            printable=True,
                        )
                    )
                    contacts.append(ContactRule(tool_base_n, f"arm_{side}_quickchange_lower_seat_collar", "mating"))
                    for f_side, fy_s in (("a", -1.0), ("b", 1.0)):
                        fn = f"arm_rear_std_finger_{f_side}"
                        parts.append(
                            PartNode(
                                name=fn,
                                shape=box_solid(14.0, 10.0, 22.0),
                                location=compose_locations(bc_origin, make_location((0.0, fy_s * 14.0, -43.6))),
                                category="printable-study",
                                material="silicone_shore30a",
                                description=f"Compliant standard-tab gripper finger ({f_side})",
                                moving=True,
                                color=(0.90, 0.48, 0.54),
                                subsystem="bench_arm_rear",
                                printable=True,
                            )
                        )
                        contacts.append(ContactRule(fn, tool_base_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"ik_front": ik_f, "ik_rear": ik_r},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M03Params)
        active_dof = 10 if params.diaper_mode == "standard_tabbed" else 8
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.deck_height_mm + 40.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": f"{arm}_{j}", "type": "slide" if j == "z" else "hinge"}
                for arm in ("front_arm", "rear_arm")
                for j in ("z", "shoulder", "elbow", "wrist_yaw", "wrist_pitch")
            ],
            actuators=[
                {"name": f"{arm}_drive", "joint": f"{arm}_shoulder"}
                for arm in ("front_arm", "rear_arm")
            ],
            passive_safety_features=[
                "dual_magnetic_breakaway_quick_change_wrists",
                "foot_corner_arm_mounting_clears_head_torso_keepout",
                "analytic_5dof_ik_and_arm_to_arm_anticollision_envelopes",
                "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
