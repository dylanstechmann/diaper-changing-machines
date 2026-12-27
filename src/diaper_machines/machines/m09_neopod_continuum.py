"""Wave 2 — M09: NeoPod Continuum-Arm Pod with Counterbalanced Canopy & Mechanical UV Shutter Interlock.

Key engineering upgrades over the static M09_neopod.blend concept blockout:
- Circular/ovoid nursery pod pedestal (D = 1,060 mm, deck height 780 mm) with stepped base
  collar, internal dual-mode diaper magazine & waste bin, and counterbalanced hinged clamshell
  canopy (verified via SciPy ``GasStrutBalancer`` for <= 25 N handle effort)
- Twin constant-curvature segmented continuum arms (``ContinuumTendonSegment``) with 5 discrete
  spacer discs, compliant central backbone segments, and 3-channel antagonistic tendon routing
  (verified minimum bend radius > 3x pitch radius to prevent tendon kinking)
- Dual fail-closed MECHANICAL UV sanitization shutter interlock:
  1. Canopy-hinge mechanical cam locks UV shutter CLOSED whenever ``canopy_open_deg > 0.5 deg``
  2. Spring-loaded under-bed weight-scale lever locks UV shutter CLOSED whenever
     ``bed_occupancy_kg > 0.0``
  Both interlocks are enforced kinematically AND physically via 3D B-Rep blocking cams inside
  the canopy crown shutter track (commanding UV shutter open with open canopy or occupied bed
  causes physical B-Rep interference).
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
    ContinuumTendonSegment,
    GasStrutBalancer,
    build_diaper_magazine,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    cylinder_along,
    extruded_polygon,
    flanged_motor_mount,
    hollow_cylinder_along,
    pocketed_disc,
    rounded_plate,
)


class M09Params(BaseMachineParams):
    pedestal_diameter_mm: float = Field(default=1060.0, ge=960.0, le=1240.0)
    deck_height_mm: float = Field(default=780.0, ge=720.0, le=880.0)
    pad_length_mm: float = Field(default=800.0, ge=740.0, le=880.0)
    pad_width_mm: float = Field(default=430.0, ge=390.0, le=490.0)
    canopy_open_angle_deg: float = Field(default=64.0, ge=45.0, le=85.0)
    # Constant-curvature segmented continuum arm parameters
    continuum_length_mm: float = Field(default=195.0, ge=140.0, le=260.0)
    continuum_pitch_radius_mm: float = Field(default=14.0, ge=10.0, le=22.0)
    continuum_max_bend_deg: float = Field(default=62.0, ge=20.0, le=125.0)
    continuum_disc_count: int = Field(default=5, ge=4, le=7)
    # Fail-closed UV sanitization shutter interlock parameters (normal operation keeps both False!)
    force_uv_open_while_canopy_open: bool = Field(default=False)
    force_uv_open_while_occupied: bool = Field(default=False)
    canopy_wall_thickness_mm: float = Field(default=6.0, ge=3.0, le=16.0)

    @model_validator(mode="after")
    def check_m09_params(self) -> "M09Params":
        if self.pad_length_mm + 120.0 > self.pedestal_diameter_mm:
            raise ValueError("pedestal_diameter_mm must enclose contoured changing pad")
        return self


class M09NeoPodContinuumBuilder:
    machine_id = "m09"
    display_name = "M09 NeoPod Segmented Continuum Arms + Mechanical UV Interlock"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M09Params:
        return M09Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M09Params:
        cfg_path = root / "configs" / "m09.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M09Params.model_validate(data)

    def _continuum(self, p: M09Params) -> ContinuumTendonSegment:
        return ContinuumTendonSegment(
            length_mm=p.continuum_length_mm,
            tendon_pitch_radius_mm=p.continuum_pitch_radius_mm,
        )

    def _canopy_anchor_geometry(self, p: M09Params) -> dict[str, Any]:
        """Single source of truth for NeoPod canopy hinge & dual gas-strut anchor geometry."""
        r_ped = p.pedestal_diameter_mm / 2.0
        h = p.deck_height_mm
        hinge_y = r_ped - 58.0
        hinge_z = h + 18.2
        arch_r_out = hinge_y - 26.0
        arch_h = 335.0
        canopy_z_off = 19.0
        wall = p.canopy_wall_thickness_mm
        wy_w = 260.0
        wz_w = h - 170.0
        a_can = math.radians(32.0)
        y_c_loc = -hinge_y + (arch_r_out - wall / 2.0) * math.cos(a_can)
        z_c_loc = canopy_z_off + (arch_h - wall / 2.0) * math.sin(a_can)
        return {
            "hinge_y": hinge_y,
            "hinge_z": hinge_z,
            "arch_r_out": arch_r_out,
            "arch_r_in": arch_r_out - wall,
            "arch_h": arch_h,
            "canopy_z_off": canopy_z_off,
            "wy_w": wy_w,
            "wz_w": wz_w,
            "y_c_loc": y_c_loc,
            "z_c_loc": z_c_loc,
        }

    def _compute_canopy_mass_properties(self, p: M09Params) -> dict[str, float]:
        """Compute exact B-Rep volumetric mass & CG (relative to hinge at closed pose) of moving canopy + UV bay."""
        hw = load_hardware_reference()
        geom = self._canopy_anchor_geometry(p)
        closed_pose = MachinePose(
            phase="canopy_mass_ref",
            t=0.0,
            dof_values={"canopy_open_deg": 0.0, "arm_bend_deg": 10.0, "bed_occupancy_kg": 0.0, "uv_shutter_open": 0.0},
        )
        g = self.build_assembly(p, closed_pose)
        canopy_parts = [
            pt
            for pt in g.parts
            if pt.moving
            and (
                pt.subsystem == "canopy"
                or (pt.subsystem == "uv_interlock" and not pt.name.startswith("occupancy_"))
            )
            and "_strut_barrel" not in pt.name
            and "_strut_rod" not in pt.name
        ]
        tot_m = 0.0
        wy = 0.0
        wz = 0.0
        for pt in canopy_parts:
            m = (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw)
            com = pt.world_shape().Center()
            tot_m += m
            wy += m * (float(com.y) - geom["hinge_y"])
            wz += m * (float(com.z) - geom["hinge_z"])
        # At closed canopy (canopy_open_deg=0 -> GasStrutBalancer theta=90): y_rel = -cg_r, z_rel = +cg_h
        cg_r = -(wy / tot_m) if tot_m > 0.0 else 440.0
        cg_h = (wz / tot_m) if tot_m > 0.0 else 200.0
        return {
            "brep_canopy_mass_kg": round(tot_m, 4),
            "cg_radius_mm": round(cg_r, 3),
            "cg_normal_mm": round(cg_h, 3),
        }

    def _canopy_balancer(self, p: M09Params, mass_props: dict[str, float] | None = None) -> GasStrutBalancer:
        geom = self._canopy_anchor_geometry(p)
        mp = mass_props or self._compute_canopy_mass_properties(p)
        return GasStrutBalancer(
            table_mass_kg=mp["brep_canopy_mass_kg"],
            cg_radius_mm=mp["cg_radius_mm"],
            cg_normal_mm=mp["cg_normal_mm"],
            handle_radius_mm=2.0 * geom["arch_r_out"],
            wall_anchor_yz_mm=(geom["wy_w"] - geom["hinge_y"], geom["wz_w"] - geom["hinge_z"]),
            table_anchor_rh_mm=(-geom["y_c_loc"], geom["z_c_loc"]),
            num_struts=2,
            strut_min_length_mm=250.0,
            strut_max_length_mm=640.0,
        )

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M09Params)
        open_deg = params.canopy_open_angle_deg
        bend = params.continuum_max_bend_deg
        uv_open_fault = 1.0 if params.force_uv_open_while_canopy_open else 0.0
        uv_occ_fault = 1.0 if params.force_uv_open_while_occupied else 0.0
        return [
            MotionPhase(
                name="open_canopy_load",
                start_pose={"canopy_open_deg": open_deg, "arm_bend_deg": 10.0, "bed_occupancy_kg": 10.0, "uv_shutter_open": uv_open_fault},
                end_pose={"canopy_open_deg": open_deg, "arm_bend_deg": bend * 0.7, "bed_occupancy_kg": 10.0, "uv_shutter_open": uv_open_fault},
                description="Counterbalanced canopy open for caregiver access; mechanical UV shutter locked closed while continuum arms approach",
            ),
            MotionPhase(
                name="continuum_clean_apply",
                start_pose={"canopy_open_deg": open_deg, "arm_bend_deg": bend * 0.7, "bed_occupancy_kg": 10.0, "uv_shutter_open": uv_open_fault},
                end_pose={"canopy_open_deg": open_deg, "arm_bend_deg": bend, "bed_occupancy_kg": 10.0, "uv_shutter_open": uv_open_fault},
                description="3-tendon constant-curvature continuum arms bend smoothly over perineal zone clear of head/torso",
            ),
            MotionPhase(
                name="continuum_retract_unload",
                start_pose={"canopy_open_deg": open_deg, "arm_bend_deg": bend, "bed_occupancy_kg": 10.0, "uv_shutter_open": 0.0},
                end_pose={"canopy_open_deg": open_deg, "arm_bend_deg": 10.0, "bed_occupancy_kg": 0.0, "uv_shutter_open": 0.0},
                description="Straighten continuum arms to park and caregiver removes occupant (weight scale returns to 0 kg)",
            ),
            MotionPhase(
                name="close_canopy_empty",
                start_pose={"canopy_open_deg": open_deg, "arm_bend_deg": 10.0, "bed_occupancy_kg": 0.0, "uv_shutter_open": 0.0},
                end_pose={"canopy_open_deg": 0.0, "arm_bend_deg": 10.0, "bed_occupancy_kg": 10.0 if params.force_uv_open_while_occupied else 0.0, "uv_shutter_open": 0.0},
                description="Latch counterbalanced canopy closed over EMPTY bed so both mechanical UV cams prepare to clear",
            ),
            MotionPhase(
                name="empty_uv_sanitize",
                start_pose={"canopy_open_deg": 0.0, "arm_bend_deg": 10.0, "bed_occupancy_kg": 10.0 if params.force_uv_open_while_occupied else 0.0, "uv_shutter_open": uv_occ_fault},
                end_pose={"canopy_open_deg": 0.0, "arm_bend_deg": 10.0, "bed_occupancy_kg": 10.0 if params.force_uv_open_while_occupied else 0.0, "uv_shutter_open": 1.0},
                description="Both canopy-closed and 0 kg occupancy interlocks clear -> UV sanitization shutter opens safely",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams, *, occupied: bool = True) -> list[KeepOutZone]:
        assert isinstance(params, M09Params)
        if not occupied:
            return []
        bed_origin = make_location((-40.0, 0.0, params.deck_height_mm))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=32.6,
            pelvis_center_x_mm=195.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M09Params)
        seg = self._continuum(params)
        curv_rep = seg.analyze_curvature(params.continuum_max_bend_deg)
        canopy_mp = self._compute_canopy_mass_properties(params)
        bal_rep = self._canopy_balancer(params, mass_props=canopy_mp).solve_and_verify(max_handle_effort_n=25.0)
        failures = list(curv_rep["failures"]) + list(bal_rep["failures"])

        # Explicit mechanical UV sanitization shutter dual-interlock audit across all cycle poses
        for ph in self.motion_cycle(params):
            for tag, d in (("start", ph.start_pose), ("end", ph.end_pose)):
                uv = float(d.get("uv_shutter_open", 0.0))
                canopy = float(d.get("canopy_open_deg", 0.0))
                occ = float(d.get("bed_occupancy_kg", 0.0))
                if uv > 1e-3 and canopy > 0.5:
                    failures.append(
                        {
                            "check": "m09_uv_shutter_canopy_interlock",
                            "phase": f"{ph.name}_{tag}",
                            "canopy_open_deg": canopy,
                            "uv_shutter_open": uv,
                            "message": "Mechanical canopy interlock forbids opening UV shutter while canopy is open.",
                        }
                    )
                if uv > 1e-3 and occ > 0.0:
                    failures.append(
                        {
                            "check": "m09_uv_shutter_occupancy_interlock",
                            "phase": f"{ph.name}_{tag}",
                            "bed_occupancy_kg": occ,
                            "uv_shutter_open": uv,
                            "message": "Mechanical bed-weight interlock forbids opening UV shutter while bed occupancy > 0 kg.",
                        }
                    )

        active_dof = 6 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "manual_dof": 1,
            "continuum_arms": curv_rep,
            "canopy_brep_mass_properties": canopy_mp,
            "canopy_gas_strut_balance": bal_rep,
            "uv_dual_mechanical_interlocks": {
                "canopy_closed_required": True,
                "zero_occupancy_weight_required": True,
                "canopy_fault_injected": params.force_uv_open_while_canopy_open,
                "occupancy_fault_injected": params.force_uv_open_while_occupied,
            },
            "power_loss_retraction_direction": "spring_closed_uv_shutter_and_compliant_continuum_relaxation",
            "failures": failures,
        }

    def _build_continuum_arm(
        self,
        *,
        prefix: str,
        base_loc: cq.Location,
        seg: ContinuumTendonSegment,
        bend_deg: float,
        plane_deg: float,
        disc_count: int,
        is_front: bool,
        diaper_mode: str,
    ) -> tuple[list[PartNode], list[ContactRule]]:
        """Build constant-curvature segmented continuum arm with 5 spacer discs & 3 antagonistic tendons."""
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        # Base tendon winch housing seated on pod deck
        base_n = f"{prefix}_tendon_winch_base"
        parts.append(
            PartNode(
                name=base_n,
                shape=cylinder_along(40.0, 26.0, axis="z"),
                location=compose_locations(base_loc, make_location((0.0, 0.0, 20.0))),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"3-channel antagonistic tendon winch base ({prefix})",
                color=(0.44, 0.50, 0.56),
                subsystem="continuum_arms",
            )
        )

        arm_root = compose_locations(base_loc, make_location((0.0, 0.0, 40.2)))
        prev_disc_n: str | None = None
        prev_pt = (0.0, 0.0, 0.0)
        prev_ang = 0.0
        prev_tendon_pts: list[tuple[float, float, float]] = []

        for idx in range(disc_count):
            s = (idx + 1) / float(disc_count)
            pt, axis, ang = seg.backbone_frame(s, bend_deg, plane_deg)
            disc_loc = compose_locations(arm_root, make_location(pt, rot_axis=axis, rot_deg=ang))
            disc_n = f"{prefix}_spacer_disc_{idx + 1}"
            parts.append(
                PartNode(
                    name=disc_n,
                    shape=cylinder_along(7.0, seg.pitch_r + 4.5, axis="z"),
                    location=disc_loc,
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Constant-curvature continuum tendon spacer disc #{idx + 1} ({prefix})",
                    moving=True,
                    color=(0.90, 0.92, 0.95) if idx % 2 == 0 else (0.74, 0.88, 0.92),
                    subsystem="continuum_arms",
                    printable=True,
                )
            )

            # Central compliant elastic backbone segment connecting previous disc (or base) to this disc.
            # Exact analytic end-cut clearances prevent cylinder corner dipping into tilted discs or flat base up to 125 deg!
            dx = pt[0] - prev_pt[0]
            dy = pt[1] - prev_pt[1]
            dz = pt[2] - prev_pt[2]
            v_norm = max(1e-6, math.sqrt(dx * dx + dy * dy + dz * dz))
            ux, uy, uz = dx / v_norm, dy / v_norm, dz / v_norm
            tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, uz))))
            bb_r = 4.5
            rel_start = abs(tilt_deg - prev_ang)
            rel_end = abs(ang - tilt_deg)
            cut_start = (bb_r * math.sin(math.radians(tilt_deg)) + 0.6) if idx == 0 else (3.5 + bb_r * math.sin(math.radians(rel_start)) + 0.6)
            cut_end = 3.5 + bb_r * math.sin(math.radians(rel_end)) + 0.6
            seg_len = max(6.0, v_norm - cut_start - cut_end)
            s_mid = 0.5 * (cut_start + (v_norm - cut_end))
            mid = (prev_pt[0] + s_mid * ux, prev_pt[1] + s_mid * uy, prev_pt[2] + s_mid * uz)
            rot_ax = (-uy, ux, 0.0) if math.hypot(ux, uy) > 1e-6 else (1.0, 0.0, 0.0)
            bb_n = f"{prefix}_backbone_seg_{idx + 1}"
            parts.append(
                PartNode(
                    name=bb_n,
                    shape=cylinder_along(round(seg_len * 2.0) / 2.0, bb_r, axis="z"),
                    location=compose_locations(arm_root, make_location(mid, rot_axis=rot_ax, rot_deg=tilt_deg)),
                    category="elastomer-study",
                    material="silicone_shore30a",
                    description=f"Compliant continuum central backbone segment #{idx + 1} ({prefix})",
                    moving=True,
                    color=(0.30, 0.66, 0.76),
                    subsystem="continuum_arms",
                )
            )
            contacts.append(ContactRule(bb_n, disc_n, "mating"))
            contacts.append(ContactRule(bb_n, prev_disc_n or base_n, "mating"))

            # Compute 3 antagonistic tendon anchor points at 0, 120, 240 deg on disc perimeter
            cur_tpts: list[tuple[float, float, float]] = []
            for k in range(3):
                ka = k * 2.0 * math.pi / 3.0
                p_loc = cq.Vector(seg.pitch_r * math.cos(ka), seg.pitch_r * math.sin(ka), 0.0)
                p_w = make_location(pt, rot_axis=axis, rot_deg=ang).wrapped.Transformation()
                tx = p_loc.x * p_w.Value(1, 1) + p_loc.y * p_w.Value(1, 2) + p_w.Value(1, 4)
                ty = p_loc.x * p_w.Value(2, 1) + p_loc.y * p_w.Value(2, 2) + p_w.Value(2, 4)
                tz = p_loc.x * p_w.Value(3, 1) + p_loc.y * p_w.Value(3, 2) + p_w.Value(3, 4)
                cur_tpts.append((float(tx), float(ty), float(tz)))

            if idx == 0:
                prev_tendon_pts = [(seg.pitch_r * math.cos(k * 2.0 * math.pi / 3.0), seg.pitch_r * math.sin(k * 2.0 * math.pi / 3.0), 0.0) for k in range(3)]

            for k in range(3):
                p0, p1 = prev_tendon_pts[k], cur_tpts[k]
                tdx, tdy, tdz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
                tn = max(1e-6, math.sqrt(tdx * tdx + tdy * tdy + tdz * tdz))
                tux, tuy, tuz = tdx / tn, tdy / tn, tdz / tn
                ttilt = math.degrees(math.acos(max(-1.0, min(1.0, tuz))))
                tr = 1.3
                tcut0 = (tr * math.sin(math.radians(ttilt)) + 0.6) if idx == 0 else (3.5 + tr * math.sin(math.radians(abs(ttilt - prev_ang))) + 0.6)
                tcut1 = 3.5 + tr * math.sin(math.radians(abs(ang - ttilt))) + 0.6
                tlen = max(5.0, tn - tcut0 - tcut1)
                ts_mid = 0.5 * (tcut0 + (tn - tcut1))
                tmid = (p0[0] + ts_mid * tux, p0[1] + ts_mid * tuy, p0[2] + ts_mid * tuz)
                tax = (-tuy, tux, 0.0) if math.hypot(tux, tuy) > 1e-6 else (1.0, 0.0, 0.0)
                tend_n = f"{prefix}_tendon_{k + 1}_seg_{idx + 1}"
                parts.append(
                    PartNode(
                        name=tend_n,
                        shape=cylinder_along(round(tlen * 2.0) / 2.0, tr, axis="z"),
                        location=compose_locations(arm_root, make_location(tmid, rot_axis=tax, rot_deg=ttilt)),
                        category="stock",
                        material="steel",
                        description=f"Antagonistic tendon #{k + 1} channel segment #{idx + 1} ({prefix})",
                        moving=True,
                        color=(0.90, 0.48, 0.56),
                        subsystem="continuum_arms",
                    )
                )
                contacts.append(ContactRule(tend_n, disc_n, "mating"))
                contacts.append(ContactRule(tend_n, prev_disc_n or base_n, "mating"))

            prev_disc_n = disc_n
            prev_pt = pt
            prev_ang = ang
            prev_tendon_pts = cur_tpts

        # Compact compliant distal end-effector seated on final spacer disc
        tip_loc = compose_locations(arm_root, make_location(prev_pt, rot_axis=axis, rot_deg=ang))
        if is_front:
            tip_n = f"{prefix}_compliant_wipe_tip"
            parts.append(
                PartNode(
                    name=tip_n,
                    shape=cylinder_along(46.0, 10.0, axis="x"),
                    location=compose_locations(tip_loc, make_location((0.0, 0.0, 14.0))),
                    category="elastomer-study",
                    material="silicone_shore30a",
                    description="Compliant soft continuum wipe-web roller tip",
                    moving=True,
                    color=(0.28, 0.78, 0.80),
                    subsystem="continuum_arms",
                )
            )
            contacts.append(ContactRule(tip_n, prev_disc_n, "mating"))
        else:
            if diaper_mode == "indexed_cassette":
                tip_n = f"{prefix}_indexed_cam_tip"
                parts.append(
                    PartNode(
                        name=tip_n,
                        shape=rounded_plate(38.0, 20.0, 16.0, corner_r_mm=5.0),
                        location=compose_locations(tip_loc, make_location((0.0, 0.0, 12.0))),
                        category="printable-study",
                        material="pom_acetal",
                        description="Continuum indexed-cassette single-cam wing presser tip",
                        moving=True,
                        color=(0.24, 0.72, 0.64),
                        subsystem="continuum_arms",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(tip_n, prev_disc_n, "mating"))
            else:
                tip_n = f"{prefix}_std_tab_pinch_tip"
                parts.append(
                    PartNode(
                        name=tip_n,
                        shape=rounded_plate(34.0, 26.0, 18.0, corner_r_mm=5.0),
                        location=compose_locations(tip_loc, make_location((0.0, 0.0, 13.0))),
                        category="printable-study",
                        material="silicone_shore30a",
                        description="Continuum compliant standard-tabbed micro-gripper tip",
                        moving=True,
                        color=(0.88, 0.38, 0.46),
                        subsystem="continuum_arms",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(tip_n, prev_disc_n, "mating"))

        return parts, contacts

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M09Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        canopy_deg = pose.get("canopy_open_deg", p.canopy_open_angle_deg)
        arm_bend = pose.get("arm_bend_deg", 10.0)
        occ_kg = pose.get("bed_occupancy_kg", 10.0)
        uv_open = pose.get("uv_shutter_open", 0.0)

        r_ped = p.pedestal_diameter_mm / 2.0
        h = p.deck_height_mm
        foot_h = 20.0

        # --- 1. Circular NeoPod Pedestal Base with Stepped Collar Ring (Realistic Thin-Wall Shell!) ---
        base_pad_n = "neopod_floor_base_ring"
        parts.append(
            PartNode(
                name=base_pad_n,
                shape=hollow_cylinder_along(foot_h, r_ped, r_ped - 85.0, axis="z"),
                location=make_location((0.0, 0.0, foot_h / 2.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Anti-slip circular NeoPod perimeter floor ring",
                color=(0.30, 0.34, 0.38),
                subsystem="pod_pedestal",
            )
        )
        base_pan_n = "neopod_floor_inner_pan"
        parts.append(
            PartNode(
                name=base_pan_n,
                shape=cylinder_along(3.5, r_ped - 85.2, axis="z"),
                location=make_location((0.0, 0.0, foot_h - 1.75)),
                category="fabricated-study",
                material="aluminum_6061",
                description="3.5 mm sheet-aluminum lower pedestal internal equipment floor pan",
                color=(0.60, 0.64, 0.68),
                subsystem="pod_pedestal",
            )
        )
        contacts.append(ContactRule(base_pan_n, base_pad_n, "mating"))

        # Lower pedestal cylinder housing internal magazine & sealed waste bin (realistic 3.5 mm rolled aluminum wall)
        cyl_h = h - foot_h - 28.0
        ped_cyl_n = "neopod_pedestal_drum"
        parts.append(
            PartNode(
                name=ped_cyl_n,
                shape=hollow_cylinder_along(cyl_h, r_ped - 14.0, r_ped - 17.5, axis="z"),
                location=make_location((0.0, 0.0, foot_h + cyl_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Rolled 3.5 mm aluminum NeoPod pedestal shell (D={p.pedestal_diameter_mm:.0f} mm)",
                color=(0.70, 0.74, 0.78),
                subsystem="pod_pedestal",
            )
        )
        contacts.append(ContactRule(ped_cyl_n, base_pad_n, "mating"))

        accent_ring_n = "neopod_collar_accent_ring"
        parts.append(
            PartNode(
                name=accent_ring_n,
                shape=hollow_cylinder_along(18.0, r_ped + 4.0, r_ped - 34.0, axis="z"),
                location=make_location((0.0, 0.0, h - 19.0)),
                category="fabricated-study",
                material="petg",
                description="NeoPod stepped cyan perimeter collar ring",
                color=(0.72, 0.92, 0.96),
                subsystem="pod_pedestal",
            )
        )
        contacts.append(ContactRule(accent_ring_n, ped_cyl_n, "mating"))

        deck_n = "neopod_upper_deck"
        parts.append(
            PartNode(
                name=deck_n,
                shape=pocketed_disc(r_ped - 10.0, 10.0, skin_t_mm=4.0, rim_mm=65.0, hub_r_mm=130.0, n_sectors=6, spoke_w_mm=34.0),
                location=make_location((0.0, 0.0, h - 5.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Ribbed underside-pocketed aluminum NeoPod structural upper changing deck plate",
                color=(0.90, 0.92, 0.95),
                subsystem="pod_pedestal",
            )
        )
        contacts.append(ContactRule(deck_n, accent_ring_n, "mating"))
        contacts.append(ContactRule(deck_n, ped_cyl_n, "mating"))

        # Internal lower pedestal dual-mode magazine & waste pail seated cleanly on internal floor pan
        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="neopod_mag",
            origin=make_location((-190.0, 0.0, foot_h + 0.2)),
            stack_width_x_mm=185.0,
            stack_depth_y_mm=220.0,
            stack_height_z_mm=220.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("neopod_mag_magazine_housing", base_pan_n, "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="neopod_waste",
            origin=make_location((180.0, 0.0, foot_h + 300.0)),
            include_bin=True,
            bin_height_mm=300.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("neopod_waste_sealed_waste_pail", base_pan_n, "mating"))

        # --- 2. Spring-Loaded Occupancy Weight-Scale Bed Plate + 4 Corner Scale Compression Posts + Mattress ---
        # Four physical spring-scale guide posts keep the plate 100% connected in BOTH empty (0 kg) and occupied poses!
        scale_drop = 4.0 if occ_kg > 0.0 else 0.0
        sp_h = round(8.2 - scale_drop, 2)  # 8.2 mm unloaded, 4.2 mm loaded
        scale_n = "occupancy_weight_scale_plate"
        for idx_s, (sx_s, sy_s) in enumerate(((-310.0, -150.0), (-310.0, 150.0), (230.0, -150.0), (230.0, 150.0))):
            sp_n = f"occupancy_scale_spring_post_{idx_s + 1}"
            parts.append(
                PartNode(
                    name=sp_n,
                    shape=cylinder_along(sp_h, 14.0, axis="z"),
                    location=make_location((sx_s, sy_s, h + 0.1 + sp_h / 2.0)),
                    category="purchased-envelope",
                    material="steel",
                    description=f"Mechanical occupancy weight-scale compression spring guide #{idx_s + 1} (h={sp_h:.1f} mm)",
                    moving=True,
                    color=(0.45, 0.52, 0.60),
                    subsystem="uv_interlock",
                )
            )
            contacts.append(ContactRule(sp_n, deck_n, "mating"))
            contacts.append(ContactRule(sp_n, scale_n, "mating"))

        parts.append(
            PartNode(
                name=scale_n,
                shape=rounded_plate(p.pad_length_mm, p.pad_width_mm, 6.0, corner_r_mm=18.0),
                location=make_location((-40.0, 0.0, h + 11.4 - scale_drop)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Spring-loaded 6 mm bed occupancy weight-scale plate (occ={occ_kg:.1f} kg)",
                moving=True,
                color=(0.76, 0.80, 0.84),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(scale_n, deck_n, "mating"))

        pad_n = "neopod_contoured_mattress"
        parts.append(
            PartNode(
                name=pad_n,
                shape=rounded_plate(p.pad_length_mm - 16.0, p.pad_width_mm - 18.0, 22.0, corner_r_mm=18.0),
                location=make_location((-40.0, 0.0, h + 25.6 - scale_drop)),
                category="elastomer-study",
                material="pu_foam",
                description="Washdown contoured closed-cell PU foam NeoPod mattress",
                moving=True,
                color=(0.94, 0.90, 0.92),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(pad_n, scale_n, "mating"))

        # --- 3. Twin Constant-Curvature 3-Tendon Segmented Continuum Arms (Perineal X Zone) ---
        seg = self._continuum(p)
        arm_x = 185.0
        for prefix, sy, plane_deg, is_f in (
            ("cont_front", -1.0, 90.0, True),    # front arm bends inward toward +Y (90 deg)
            ("cont_rear", +1.0, -90.0, False),   # rear arm bends inward toward -Y (-90 deg)
        ):
            base_loc = make_location((arm_x, sy * (p.pad_width_mm / 2.0 + 48.0), h + 0.2))
            c_parts, c_contacts = self._build_continuum_arm(
                prefix=prefix,
                base_loc=base_loc,
                seg=seg,
                bend_deg=arm_bend,
                plane_deg=plane_deg,
                disc_count=p.continuum_disc_count,
                is_front=is_f,
                diaper_mode=p.diaper_mode,
            )
            parts.extend(c_parts)
            contacts.extend(c_contacts)
            contacts.append(ContactRule(f"{prefix}_tendon_winch_base", deck_n, "mating"))

            # Under-deck continuum tendon winch drive motor + pilot-bored mounting plate inside hollow pedestal
            wy_m = sy * (p.pad_width_mm / 2.0 + 48.0)
            wplt_n = f"{prefix}_winch_motor_plate"
            parts.append(
                PartNode(
                    name=wplt_n,
                    shape=bored_block(56.0, 56.0, 12.0, 28.0, bore_axis="z"),
                    location=make_location((arm_x, wy_m, h - 10.2 - 6.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Under-deck pilot-bored continuum tendon winch motor flange ({prefix})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="pod_pedestal",
                )
            )
            contacts.append(ContactRule(wplt_n, deck_n, "mating"))

            wmot_n = f"{prefix}_winch_nema17_motor"
            parts.append(
                PartNode(
                    name=wmot_n,
                    shape=flanged_motor_mount(42.0, 44.0, 6.0, 10.0, axis="z"),
                    location=make_location((arm_x, wy_m, h - 22.4)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Under-deck NEMA-17 antagonistic tendon winch drive motor ({prefix})",
                    color=(0.22, 0.26, 0.32),
                    subsystem="pod_pedestal",
                )
            )
            contacts.append(ContactRule(wmot_n, wplt_n, "mating"))

        # --- 4. Counterbalanced Hinged Clamshell Canopy + Dual Mechanical UV Sanitization Shutter Interlock ---
        # Hinge sits cleanly atop rear perimeter deck; anchor coordinates shared verbatim with GasStrutBalancer!
        geom = self._canopy_anchor_geometry(p)
        hinge_y = geom["hinge_y"]
        hinge_z = geom["hinge_z"]
        hinge_origin = make_location((0.0, hinge_y, hinge_z))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            hbrk_n = f"canopy_hinge_bracket_{side}"
            # Seat inboard enough to rest on circular deck (sqrt(424^2 + 472^2) > 520 -> mount at x = +-240, notch canopy rear)
            parts.append(
                PartNode(
                    name=hbrk_n,
                    shape=bored_block(24.0, 32.0, 36.0, 12.5, bore_axis="x"),
                    location=make_location((sx * 240.0, hinge_y, h + 18.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Rear counterbalanced canopy hinge pillow block ({side})",
                    color=(0.45, 0.50, 0.56),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(hbrk_n, deck_n, "mating"))

        hpin_n = "canopy_hinge_shaft"
        parts.append(
            PartNode(
                name=hpin_n,
                shape=cylinder_along(520.0, 6.0, axis="x"),
                location=hinge_origin,
                category="stock",
                material="steel",
                description="12 mm stainless canopy hinge axle",
                color=(0.72, 0.76, 0.80),
                subsystem="canopy",
            )
        )
        contacts.append(ContactRule(hpin_n, "canopy_hinge_bracket_left", "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(hpin_n, "canopy_hinge_bracket_right", "sliding", min_clearance_mm=0.2))

        for side, sx in (("left", -1.0), ("right", 1.0)):
            hbush_n = f"canopy_hinge_bushing_{side}"
            parts.append(
                PartNode(
                    name=hbush_n,
                    shape=hollow_cylinder_along(8.0, 11.5, 6.25, axis="x"),
                    location=make_location((sx * 256.2, hinge_y, hinge_z)),
                    category="cots-hardware",
                    material="steel",
                    description=f"Outboard flanged bronze canopy hinge sleeve bushing ({side})",
                    color=(0.76, 0.62, 0.28),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(hbush_n, hpin_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(hbush_n, f"canopy_hinge_bracket_{side}", "mating"))

        # Canopy opens UPWARD and REARWARD by rotating -canopy_deg around +X!
        canopy_frame = compose_locations(hinge_origin, make_location((0.0, 0.0, 0.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=-canopy_deg))

        # Smooth thermoformed arched clamshell dome shell (realistic wall thickness, flat crown facet for UV bay)
        arch_r_out = geom["arch_r_out"]
        arch_r_in = geom["arch_r_in"]
        arch_h = geom["arch_h"]
        wall_c = p.canopy_wall_thickness_mm
        arch_pts: list[tuple[float, float]] = []
        n_seg = 9
        for i in range(n_seg + 1):
            a = math.pi * i / n_seg
            arch_pts.append((round(arch_r_out * math.cos(a), 3), round(arch_h * math.sin(a), 3)))
        for i in range(n_seg, -1, -1):
            a = math.pi * i / n_seg
            arch_pts.append((round(arch_r_in * math.cos(a), 3), round((arch_h - wall_c) * math.sin(a), 3)))

        canopy_z_off = geom["canopy_z_off"]
        canopy_n = "neopod_arched_canopy_shell"
        parts.append(
            PartNode(
                name=canopy_n,
                shape=extruded_polygon(arch_pts, 840.0, plane="YZ", centered=True),
                location=compose_locations(canopy_frame, make_location((0.0, -hinge_y, canopy_z_off))),
                category="fabricated-study",
                material="petg",
                description=f"Counterbalanced {wall_c:.0f} mm thermoformed arched NeoPod canopy (open={canopy_deg:.1f} deg)",
                moving=True,
                color=(0.94, 0.95, 0.97),
                subsystem="canopy",
            )
        )
        # Twin bored canopy hinge arms linking canopy rear arch rim cleanly down onto canopy_hinge_shaft (top z=18.8 < 19.0!)
        for side, sx in (("left", -1.0), ("right", 1.0)):
            ear_n = f"canopy_hinge_arm_{side}"
            parts.append(
                PartNode(
                    name=ear_n,
                    shape=bored_block(18.0, 44.0, 29.6, 12.5, bore_axis="x", bore_offset=(12.0, -4.0)),
                    location=compose_locations(canopy_frame, make_location((sx * 214.0, -12.0, 4.0))),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Canopy rear hinge knuckle arm ({side})",
                    moving=True,
                    color=(0.56, 0.62, 0.68),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(ear_n, hpin_n, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(ear_n, canopy_n, "mating"))
            contacts.append(ContactRule(ear_n, f"canopy_hinge_bracket_{side}", "mating"))

        # Dual counterbalance gas struts mounted cleanly OUTSIDE pedestal & directly onto transformed canopy arch rim!
        strut_x = 468.0
        drum_r_out = r_ped - 14.0
        wy_w = geom["wy_w"]
        wz_w = geom["wz_w"]
        # Evaluate drum outer X at (wy_w - 6.0) where circular drum bulges furthest toward the r=6.0 standoff!
        drum_x_at_wy = math.sqrt(max(100.0, drum_r_out**2 - (wy_w - 6.0) ** 2))

        # Exact canopy side-rim anchor shared with _canopy_balancer(), transformed by canopy_frame!
        y_c_loc = geom["y_c_loc"]
        z_c_loc = geom["z_c_loc"]
        rad_c = math.radians(-canopy_deg)
        ty_w = hinge_y + y_c_loc * math.cos(rad_c) - z_c_loc * math.sin(rad_c)
        tz_w = hinge_z + y_c_loc * math.sin(rad_c) + z_c_loc * math.cos(rad_c)

        dy_st, dz_st = ty_w - wy_w, tz_w - wz_w
        st_dist = math.hypot(dy_st, dz_st)
        st_ang = math.degrees(math.atan2(-dy_st, dz_st))
        uy_st, uz_st = dy_st / max(1e-6, st_dist), dz_st / max(1e-6, st_dist)
        barrel_len = 230.0
        rod_len = max(120.0, st_dist - 120.0)

        for side, sx in (("left", -1.0), ("right", 1.0)):
            # Pedestal-side horizontal standoff & lower stud
            w_stud_n = f"canopy_strut_{side}_wall_stud"
            parts.append(
                PartNode(
                    name=w_stud_n,
                    shape=cylinder_along(16.0, 6.5, axis="x"),
                    location=make_location((sx * strut_x, wy_w, wz_w)),
                    category="stock",
                    material="steel",
                    description=f"Gas strut lower pedestal anchor stud ({side})",
                    color=(0.45, 0.50, 0.56),
                    subsystem="canopy",
                )
            )
            p_len = max(8.0, (strut_x - 8.4) - (drum_x_at_wy + 0.6))
            wst_n = f"canopy_strut_pedestal_bracket_{side}"
            parts.append(
                PartNode(
                    name=wst_n,
                    shape=cylinder_along(round(p_len * 2.0) / 2.0, 6.0, axis="x"),
                    location=make_location((sx * (drum_x_at_wy + 0.6 + p_len / 2.0), wy_w, wz_w)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Gas strut pedestal-side anchor standoff ({side})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(wst_n, ped_cyl_n, "mating"))
            contacts.append(ContactRule(wst_n, w_stud_n, "mating"))

            # Canopy-side upper stud & horizontal standoff straight onto canopy outer side face (x = +-420 mm)
            t_stud_n = f"canopy_strut_{side}_table_stud"
            parts.append(
                PartNode(
                    name=t_stud_n,
                    shape=cylinder_along(16.0, 6.5, axis="x"),
                    location=make_location((sx * strut_x, ty_w, tz_w)),
                    category="stock",
                    material="steel",
                    description=f"Gas strut upper canopy anchor stud ({side})",
                    moving=True,
                    color=(0.45, 0.50, 0.56),
                    subsystem="canopy",
                )
            )
            c_len = (strut_x - 8.4) - 420.4
            cst_n = f"canopy_strut_shell_standoff_{side}"
            parts.append(
                PartNode(
                    name=cst_n,
                    shape=cylinder_along(round(c_len * 2.0) / 2.0, 6.0, axis="x"),
                    location=make_location((sx * (420.4 + c_len / 2.0), ty_w, tz_w)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Gas strut canopy-side anchor standoff ({side})",
                    moving=True,
                    color=(0.56, 0.62, 0.68),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(cst_n, canopy_n, "mating"))
            contacts.append(ContactRule(cst_n, t_stud_n, "mating"))

            # Telescoping outer barrel & inner piston rod spanning cleanly between lower and upper studs!
            bar_n = f"canopy_strut_{side}_strut_barrel"
            parts.append(
                PartNode(
                    name=bar_n,
                    shape=hollow_cylinder_along(barrel_len, 9.5, 6.2, axis="z"),
                    location=make_location(
                        (sx * strut_x, wy_w + (7.2 + barrel_len / 2.0) * uy_st, wz_w + (7.2 + barrel_len / 2.0) * uz_st),
                        rot_axis=(1.0, 0.0, 0.0),
                        rot_deg=st_ang,
                    ),
                    category="purchased-envelope",
                    material="steel",
                    description=f"Counterbalance gas strut cylinder barrel ({side})",
                    moving=True,
                    color=(0.22, 0.26, 0.30),
                    subsystem="canopy",
                )
            )
            rod_n = f"canopy_strut_{side}_strut_rod"
            parts.append(
                PartNode(
                    name=rod_n,
                    shape=cylinder_along(round(rod_len * 2.0) / 2.0, 5.4, axis="z"),
                    location=make_location(
                        (sx * strut_x, ty_w - (7.2 + rod_len / 2.0) * uy_st, tz_w - (7.2 + rod_len / 2.0) * uz_st),
                        rot_axis=(1.0, 0.0, 0.0),
                        rot_deg=st_ang,
                    ),
                    category="stock",
                    material="steel",
                    description=f"Counterbalance gas strut piston rod ({side})",
                    moving=True,
                    color=(0.76, 0.80, 0.84),
                    subsystem="canopy",
                )
            )
            contacts.append(ContactRule(bar_n, w_stud_n, "mating"))
            contacts.append(ContactRule(rod_n, t_stud_n, "mating"))
            contacts.append(ContactRule(rod_n, bar_n, "sliding", min_clearance_mm=0.3))
            contacts.append(ContactRule(wst_n, bar_n, "sliding", min_clearance_mm=0.5))
            contacts.append(ContactRule(cst_n, rod_n, "sliding", min_clearance_mm=0.5))

        # --- 5. Recessed UV Sanitization Bay + PHYSICAL DUAL MECHANICAL INTERLOCK SHUTTER ---
        # Flat horizontal inner crown facet (n_seg=9 -> a=4*pi/9=80 deg) sits at z = canopy_z_off + (arch_h - wall_c)*sin(80 deg)!
        flat_crown_z = canopy_z_off + (arch_h - wall_c) * math.sin(4.0 * math.pi / n_seg)
        uv_crown_z = flat_crown_z - 13.4
        uv_crown_loc = compose_locations(canopy_frame, make_location((0.0, -hinge_y, uv_crown_z)))
        uv_bay_n = "uv_sanitization_lamp_bay"
        parts.append(
            PartNode(
                name=uv_bay_n,
                shape=rounded_plate(210.0, 96.0, 26.0, corner_r_mm=8.0),
                location=uv_crown_loc,
                category="purchased-envelope",
                material="aluminum_6061",
                description="Recessed empty-cycle UV sanitization lamp bay envelope (bioburden reduction unmeasured)",
                moving=True,
                color=(0.52, 0.42, 0.78),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(uv_bay_n, canopy_n, "mating"))

        # Structural UV shutter track housing plate mounted flush beneath lamp bay (anchors BOTH mechanical interlock cams!)
        track_n = "uv_shutter_interlock_track_plate"
        parts.append(
            PartNode(
                name=track_n,
                shape=box_solid(340.0, 178.0, 8.0),
                location=compose_locations(uv_crown_loc, make_location((48.0, 0.0, -17.2))),
                category="fabricated-study",
                material="aluminum_6061",
                description="Mechanical UV shutter guide & dual-interlock cam carrier plate",
                moving=True,
                color=(0.44, 0.50, 0.56),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(track_n, uv_bay_n, "mating"))

        # Opaque sliding mechanical UV shutter directly beneath track plate (slides +X by 115 mm when open!)
        shutter_dx = 115.0 * uv_open
        shutter_n = "uv_mechanical_shutter"
        parts.append(
            PartNode(
                name=shutter_n,
                shape=box_solid(190.0, 86.0, 12.0),
                location=compose_locations(uv_crown_loc, make_location((shutter_dx, 0.0, -27.4))),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Spring-closed opaque mechanical UV sanitization shutter (open_frac={uv_open:.2f})",
                moving=True,
                color=(0.24, 0.72, 0.46) if uv_open < 0.05 else (0.94, 0.58, 0.16),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(shutter_n, track_n, "sliding", min_clearance_mm=0.2))

        # PHYSICAL INTERLOCK CAM #1 (Canopy-Hinge Mechanical Blocker) seated flush beneath track plate
        canopy_cam_blocking = canopy_deg > 0.5
        cam1_y = 0.0 if canopy_cam_blocking else 68.0
        cam1_n = "uv_canopy_interlock_cam"
        parts.append(
            PartNode(
                name=cam1_n,
                shape=box_solid(24.0, 34.0, 14.0),
                location=compose_locations(uv_crown_loc, make_location((132.0, cam1_y, -28.4))),
                category="fabricated-study",
                material="steel",
                description=f"Mechanical canopy-hinge UV shutter stop cam (blocking={canopy_cam_blocking})",
                moving=True,
                color=(0.90, 0.24, 0.20) if canopy_cam_blocking else (0.24, 0.72, 0.46),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(cam1_n, track_n, "mating"))

        # PHYSICAL INTERLOCK CAM #2 (Bed-Occupancy Weight-Scale Mechanical Blocker) seated flush beneath track plate
        weight_cam_blocking = occ_kg > 0.0
        cam2_y = 0.0 if weight_cam_blocking else -68.0
        cam2_n = "uv_weight_interlock_cam"
        parts.append(
            PartNode(
                name=cam2_n,
                shape=box_solid(24.0, 34.0, 14.0),
                location=compose_locations(uv_crown_loc, make_location((168.0, cam2_y, -28.4))),
                category="fabricated-study",
                material="steel",
                description=f"Mechanical bed-occupancy weight UV shutter stop cam (blocking={weight_cam_blocking})",
                moving=True,
                color=(0.90, 0.24, 0.20) if weight_cam_blocking else (0.24, 0.72, 0.46),
                subsystem="uv_interlock",
            )
        )
        contacts.append(ContactRule(cam2_n, track_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p, occupied=(occ_kg > 0.0)),
            pose=pose,
            metadata={
                "canopy_open_deg": canopy_deg,
                "bed_occupancy_kg": occ_kg,
                "uv_shutter_open": uv_open,
                "canopy_interlock_blocking": canopy_cam_blocking,
                "weight_interlock_blocking": weight_cam_blocking,
            },
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M09Params)
        active_dof = 6 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.deck_height_mm + 34.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=1,
            joints=[
                {"name": "canopy_hinge", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.canopy_open_angle_deg]},
                {"name": "uv_mechanical_shutter", "type": "slide", "axis": [1, 0, 0], "range_mm": [0.0, 115.0]},
                {"name": "continuum_front_bend", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.continuum_max_bend_deg]},
                {"name": "continuum_rear_bend", "type": "hinge", "axis": [1, 0, 0], "range_deg": [0.0, params.continuum_max_bend_deg]},
            ],
            actuators=[
                {"name": "front_3tendon_winch", "joint": "continuum_front_bend"},
                {"name": "rear_3tendon_winch", "joint": "continuum_rear_bend"},
            ],
            passive_safety_features=[
                "dual_mechanical_uv_shutter_interlock_canopy_and_zero_weight",
                "constant_curvature_soft_compliant_continuum_arms",
                "gas_strut_counterbalanced_clamshell_canopy",
                "spring_closed_uv_sanitization_shutter_fail_closed",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
