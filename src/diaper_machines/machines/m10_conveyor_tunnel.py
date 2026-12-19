"""Wave 2 — M10: Modular 4-Arch Linear Pallet-Transfer Conveyor Tunnel.

Key engineering upgrades over the static M10_conveyor.blend concept blockout:
- Normalized ~3,200 x 920 mm 4-arch modular linear pallet-transfer tunnel resting on 8
  floor-grounded legs (zero floor clipping, single connected structural assembly)
- Continuous roller-bed conveyor advancing an indexed contoured cradle pallet (occupant
  oriented front-to-back along Y so head/torso stay strictly protected at rear +Y while
  all 4 modular arches process the front -Y perineal corridor across newborn_p05..toddler_p95)
- 4 color-coded modular process arches matching M10_conveyor.png cues:
  * Arch 1 (Mint): Load & physical hinged entry safety gate
  * Arch 2 (Amber): Compliant tab-peel head + under-tunnel floor-grounded sealed waste bin
  * Arch 3 (Teal): Wash-Wipe-Dry arch (continuous wipe-web cassette + warm-mist/air-knife)
  * Arch 4 (Sky Blue): Dual-mode Pre-Spread Apply arch + integrated side diaper magazine
- Operator control pedestal at exit with physical E-Stop mushroom actuator & beacon mast
- Physical mechanical safety-gate & E-Stop pallet-stop blocker pin: opening entry gate or
  engaging E-Stop raises a solid steel stop-pin directly into the pallet transfer lane.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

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
    build_diaper_magazine,
    build_magnetic_breakaway_collar,
    build_peel_and_waste_bagger,
    build_phantom_keepouts,
    build_wash_dry_manifold,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    cylinder_along,
    flanged_motor_mount,
    hollow_cabinet_box,
    hollow_tube,
    pocketed_plate,
    rounded_plate,
    timing_pulley,
)


class M10Params(BaseMachineParams):
    tunnel_length_mm: float = Field(default=3120.0, ge=2800.0, le=3600.0)
    tunnel_width_mm: float = Field(default=950.0, ge=860.0, le=1040.0)
    roller_bed_height_mm: float = Field(default=840.0, ge=760.0, le=920.0)
    arch_height_mm: float = Field(default=1540.0, ge=1460.0, le=1680.0)
    arch_pitch_mm: float = Field(default=740.0, ge=660.0, le=840.0)
    frame_tube_mm: float = Field(default=44.0, ge=35.0, le=56.0)
    frame_wall_mm: float = Field(default=3.5, ge=2.0, le=6.0)
    roller_diameter_mm: float = Field(default=34.0, ge=24.0, le=44.0)
    head_plunge_max_mm: float = Field(default=105.0, ge=40.0, le=170.0)
    # Physical mechanical safety-gate & E-stop interlock states (normal operation: gate latched, E-stop released!)
    entry_gate_latched: bool = Field(default=True)
    estop_engaged: bool = Field(default=False)

    @model_validator(mode="after")
    def check_m10_params(self) -> "M10Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if 3.0 * self.arch_pitch_mm + 640.0 > self.tunnel_length_mm:
            raise ValueError("tunnel_length_mm must accommodate all 4 modular station arches")
        return self


class M10ConveyorTunnelBuilder:
    machine_id = "m10"
    display_name = "M10 Modular 4-Arch Linear Pallet-Transfer Conveyor Tunnel"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M10Params:
        return M10Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M10Params:
        cfg_path = root / "configs" / "m10.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M10Params.model_validate(data)

    def _arch_xs(self, p: M10Params) -> list[float]:
        return [round((i - 1.5) * p.arch_pitch_mm, 2) for i in range(4)]

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M10Params)
        ax = self._arch_xs(params)
        pl = params.head_plunge_max_mm
        return [
            MotionPhase(
                name="arch1_load_transit",
                start_pose={"pallet_x_mm": ax[0], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[1], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                description="Latch entry safety gate, verify E-stop clear, and advance indexed cradle pallet from Arch 1 to Arch 2",
            ),
            MotionPhase(
                name="arch2_peel",
                start_pose={"pallet_x_mm": ax[1], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[1], "st2_plunge_mm": pl, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                description="Actuate Arch 2 (Amber) breakaway peel fingers over perineal zone above under-tunnel waste bin",
            ),
            MotionPhase(
                name="transit_to_arch3",
                start_pose={"pallet_x_mm": ax[1], "st2_plunge_mm": pl, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[2], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                description="Retract Arch 2 peel head and index cradle pallet smoothly along roller bed to Arch 3",
            ),
            MotionPhase(
                name="arch3_wash_wipe_dry",
                start_pose={"pallet_x_mm": ax[2], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[2], "st2_plunge_mm": 0.0, "st3_plunge_mm": pl, "st4_plunge_mm": 0.0},
                description="Actuate Arch 3 (Teal) continuous wipe-web & warm-mist/air-knife wash-dry head",
            ),
            MotionPhase(
                name="transit_to_arch4",
                start_pose={"pallet_x_mm": ax[2], "st2_plunge_mm": 0.0, "st3_plunge_mm": pl, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[3], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                description="Retract Arch 3 wash-dry head and advance cradle pallet to Arch 4 (Sky Blue)",
            ),
            MotionPhase(
                name="arch4_apply_unload",
                start_pose={"pallet_x_mm": ax[3], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                end_pose={"pallet_x_mm": ax[3], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": pl},
                description="Actuate Arch 4 dual-mode pre-spread diaper apply head over perineal zone",
            ),
            MotionPhase(
                name="arch4_retract",
                start_pose={"pallet_x_mm": ax[3], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": pl},
                end_pose={"pallet_x_mm": ax[3], "st2_plunge_mm": 0.0, "st3_plunge_mm": 0.0, "st4_plunge_mm": 0.0},
                description="Retract Arch 4 apply head cleanly for caregiver unload at tunnel exit",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams, *, pallet_x_mm: float = 0.0) -> list[KeepOutZone]:
        assert isinstance(params, M10Params)
        # Dynamic occupant keep-out travels WITH the indexed cradle pallet through ALL 4 arches!
        # Pallet top sits at roller_bed_height_mm + roller_dia/2 + 16 (pallet) + 28 (pad)
        pad_top_z = params.roller_bed_height_mm + params.roller_diameter_mm / 2.0 + 44.6
        bed_origin = make_location((pallet_x_mm, 0.0, pad_top_z - 40.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=-90.0)
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=40.0,
            pelvis_center_x_mm=155.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M10Params)
        failures: list[dict[str, Any]] = []

        # Physical safety-gate & E-Stop pallet transfer interlock invariant
        if not params.entry_gate_latched or params.estop_engaged:
            failures.append(
                {
                    "check": "m10_safety_gate_estop_interlock",
                    "entry_gate_latched": params.entry_gate_latched,
                    "estop_engaged": params.estop_engaged,
                    "message": "Entry safety gate open or E-Stop engaged: mechanical pallet stop-pin blocks tunnel transfer.",
                }
            )

        # Arch overhead clearance above tallest toddler_p95 head keep-out during pallet transit
        pad_top_z = params.roller_bed_height_mm + params.roller_diameter_mm / 2.0 + 44.6
        toddler_head_ceiling_z = pad_top_z + 219.0
        arch_clear_bot_z = params.arch_height_mm - 265.0  # lowest retracted station head underside
        transit_clearance_mm = arch_clear_bot_z - toddler_head_ceiling_z
        if transit_clearance_mm < 15.0:
            failures.append(
                {
                    "check": "m10_arch_head_transit_clearance",
                    "transit_clearance_mm": round(transit_clearance_mm, 2),
                    "required_min_mm": 15.0,
                }
            )

        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "arch_count": 4,
            "arch_positions_x_mm": self._arch_xs(params),
            "tunnel_footprint_mm": [params.tunnel_length_mm, params.tunnel_width_mm, params.arch_height_mm + 44.0],
            "entry_gate_latched": params.entry_gate_latched,
            "estop_engaged": params.estop_engaged,
            "arch_transit_head_clearance_mm": round(transit_clearance_mm, 2),
            "power_loss_retraction_direction": "spring_upward_arch_head_retract_and_mechanical_pallet_stop",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M10Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        L, W, H = p.tunnel_length_mm, p.tunnel_width_mm, p.roller_bed_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        rail_y = W / 2.0 - f / 2.0
        ax = self._arch_xs(p)

        pallet_x = pose.get("pallet_x_mm", ax[0])
        st2_pl = pose.get("st2_plunge_mm", 0.0)
        st3_pl = pose.get("st3_plunge_mm", 0.0)
        st4_pl = pose.get("st4_plunge_mm", 0.0)

        # --- 1. Modular Linear Conveyor Bed Frame on 8 Floor-Grounded Legs (Z = 0 .. H) ---
        leg_h = H - f - foot_h
        for a_idx, lx in enumerate(ax):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"tunnel_foot_{a_idx + 1}_{side}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 28.0, axis="z"),
                        location=make_location((lx, sy * rail_y, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Tunnel leg leveling foot #{a_idx + 1} ({side})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="conveyor_frame",
                    )
                )
                ln = f"tunnel_leg_{a_idx + 1}_{side}"
                parts.append(
                    PartNode(
                        name=ln,
                        shape=hollow_tube(leg_h, f, wall, axis="z"),
                        location=make_location((lx, sy * rail_y, foot_h + leg_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Conveyor tunnel support leg #{a_idx + 1} ({side})",
                        color=(0.56, 0.62, 0.68),
                        subsystem="conveyor_frame",
                    )
                )
                contacts.append(ContactRule(fn, ln, "mating"))

            # Lower cross tie bar between front/rear legs at each arch bay (except Arch 2 where waste bin sits underneath!)
            if a_idx != 1:
                ct_n = f"tunnel_lower_cross_{a_idx + 1}"
                parts.append(
                    PartNode(
                        name=ct_n,
                        shape=hollow_tube(W - 2.0 * f, 32.0, 3.0, axis="y"),
                        location=make_location((lx, 0.0, 140.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Lower conveyor leg cross stretcher #{a_idx + 1}",
                        color=(0.54, 0.60, 0.66),
                        subsystem="conveyor_frame",
                    )
                )
                contacts.append(ContactRule(ct_n, f"tunnel_leg_{a_idx + 1}_front", "mating"))
                contacts.append(ContactRule(ct_n, f"tunnel_leg_{a_idx + 1}_rear", "mating"))

        # Full-length front & rear longitudinal conveyor side frame rails (Z = H - f .. H)
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            sr_n = f"conveyor_side_rail_{side}"
            parts.append(
                PartNode(
                    name=sr_n,
                    shape=hollow_tube(L, f, wall, axis="x"),
                    location=make_location((0.0, sy * rail_y, H - f / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Full-length {L:.0f} mm conveyor side bed rail ({side})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="conveyor_frame",
                )
            )
            for a_idx in range(4):
                contacts.append(ContactRule(sr_n, f"tunnel_leg_{a_idx + 1}_{side}", "mating"))

            bst_n = f"conveyor_roller_bearing_strip_{side}"
            parts.append(
                PartNode(
                    name=bst_n,
                    shape=box_solid(L - 120.0, 8.0, 26.0),
                    location=make_location((0.0, sy * (rail_y + f / 2.0 + 4.2), H - 1.0)),
                    category="cots-hardware",
                    material="aluminum_6061",
                    description=f"Conveyor roller-axle outer bearing retainer strip ({side})",
                    color=(0.44, 0.48, 0.54),
                    subsystem="conveyor_frame",
                )
            )
            contacts.append(ContactRule(bst_n, sr_n, "mating"))

        # Under-rail conveyor roller drive NEMA-23 motor + timing pulley anchored beneath rear side rail near Arch 1
        cmot_x = ax[0] + 90.0
        cmot_brk_n = "conveyor_drive_motor_bracket"
        parts.append(
            PartNode(
                name=cmot_brk_n,
                shape=box_solid(66.0, 60.0, 8.0),
                location=make_location((cmot_x, rail_y, H - f - 4.2)),
                category="fabricated-study",
                material="steel",
                description="Conveyor roller drive motor mounting plate bolted under rear side rail",
                color=(0.36, 0.40, 0.46),
                subsystem="conveyor_frame",
            )
        )
        contacts.append(ContactRule(cmot_brk_n, "conveyor_side_rail_rear", "mating"))

        cmot_n = "conveyor_drive_nema23_motor"
        parts.append(
            PartNode(
                name=cmot_n,
                shape=flanged_motor_mount(57.0, 56.0, 8.0, 22.0, axis="y"),
                location=make_location((cmot_x, rail_y + 38.0, H - f - 41.0)),
                category="cots-hardware",
                material="steel",
                description="Conveyor roller-bed NEMA-23 transfer drive motor",
                color=(0.22, 0.26, 0.32),
                subsystem="conveyor_frame",
            )
        )
        contacts.append(ContactRule(cmot_n, cmot_brk_n, "mating"))

        cpul_n = "conveyor_drive_timing_pulley"
        parts.append(
            PartNode(
                name=cpul_n,
                shape=timing_pulley(30.0, 14.0, 8.2, axis="y"),
                location=make_location((cmot_x, rail_y + 49.0, H - f - 41.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged HTD conveyor roller drive timing pulley",
                color=(0.76, 0.80, 0.84),
                subsystem="conveyor_frame",
            )
        )
        contacts.append(ContactRule(cpul_n, cmot_n, "sliding", min_clearance_mm=0.05))

        # Continuous roller-bed array spanning between front and rear side rails (17 aluminum rollers!)
        roller_r = p.roller_diameter_mm / 2.0
        roller_len = W - 2.0 * f - 4.0
        n_rollers = 17
        roller_xs = [-L / 2.0 + 95.0 + r_idx * ((L - 190.0) / (n_rollers - 1)) for r_idx in range(n_rollers)]
        for r_idx, rx in enumerate(roller_xs):
            rn = f"conveyor_bed_roller_{r_idx + 1}"
            parts.append(
                PartNode(
                    name=rn,
                    shape=cylinder_along(roller_len, roller_r, axis="y"),
                    location=make_location((rx, 0.0, H - 1.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Conveyor pallet-transfer roller #{r_idx + 1} (D={p.roller_diameter_mm:.0f} mm)",
                    color=(0.74, 0.78, 0.82),
                    subsystem="conveyor_rollers",
                )
            )
            contacts.append(ContactRule(rn, "conveyor_side_rail_front", "mating"))
            contacts.append(ContactRule(rn, "conveyor_side_rail_rear", "mating"))

        # --- 2. Indexed Contoured Cradle Pallet Traveling Along Roller Bed ---
        roller_top_z = H - 1.0 + roller_r
        pal_t = 16.0
        pal_n = "indexed_cradle_pallet"
        parts.append(
            PartNode(
                name=pal_n,
                shape=pocketed_plate(500.0, W - 2.0 * f - 18.0, pal_t, corner_r_mm=12.0, rim_mm=38.0, skin_t_mm=4.5, n_x=2, n_y=3, rib_mm=18.0),
                location=make_location((pallet_x, 0.0, roller_top_z + pal_t / 2.0 + 0.4)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Pocketed lightweight linear-transfer cradle pallet riding along conveyor roller bed",
                moving=True,
                color=(0.76, 0.82, 0.88),
                subsystem="cradle_pallet",
            )
        )
        for r_idx in range(n_rollers):
            contacts.append(ContactRule(pal_n, f"conveyor_bed_roller_{r_idx + 1}", "sliding", min_clearance_mm=0.2))

        # Low-friction POM lateral pallet tracking guide strips mounted atop side rails clear of arch columns & rollers
        guide_xs = (0.5 * (ax[0] + ax[1]) + 110.0, 0.5 * (ax[2] + ax[3]) - 110.0)
        for gside, gsy in (("front", -1.0), ("rear", 1.0)):
            for gidx, gx in enumerate(guide_xs):
                gd_n = f"pallet_lateral_guide_{gside}_{gidx + 1}"
                parts.append(
                    PartNode(
                        name=gd_n,
                        shape=box_solid(180.0, 12.0, 34.0),
                        location=make_location((gx, gsy * (W / 2.0 - f + 6.0), H + 17.2)),
                        category="cots-hardware",
                        material="pom_acetal",
                        description=f"POM lateral pallet tracking guide rail mounted on conveyor side beam ({gside}_{gidx + 1})",
                        color=(0.94, 0.62, 0.18),
                        subsystem="conveyor_frame",
                    )
                )
                contacts.append(ContactRule(gd_n, f"conveyor_side_rail_{gside}", "mating"))
                contacts.append(ContactRule(gd_n, pal_n, "sliding", min_clearance_mm=1.5))

        pal_pad_n = "indexed_pallet_changing_pad"
        parts.append(
            PartNode(
                name=pal_pad_n,
                shape=rounded_plate(450.0, W - 2.0 * f - 44.0, 28.0, corner_r_mm=14.0),
                location=make_location((pallet_x, 0.0, roller_top_z + pal_t + 14.6)),
                category="elastomer-study",
                material="pu_foam",
                description="Washdown contoured closed-cell PU changing pad on indexed transfer pallet",
                moving=True,
                color=(0.94, 0.90, 0.92),
                subsystem="cradle_pallet",
            )
        )
        contacts.append(ContactRule(pal_pad_n, pal_n, "mating"))

        # --- 3. Physical Entry Safety Gate + Mechanical Pallet Stop-Pin Interlock (Fail-Closed!) ---
        gate_x = ax[0] - 280.0
        gate_closed_ok = p.entry_gate_latched and (not p.estop_engaged)
        gate_rot = 0.0 if p.entry_gate_latched else 75.0
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            gh_n = f"tunnel_entry_gate_hinge_{side}"
            parts.append(
                PartNode(
                    name=gh_n,
                    shape=box_solid(24.0, 20.0, 68.0),
                    location=make_location((gate_x, sy * (rail_y - 12.0), H + 34.2)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Entry safety gate hinge stanchion bolted to conveyor side rail ({side})",
                    color=(0.48, 0.54, 0.60),
                    subsystem="safety_interlock",
                )
            )
            contacts.append(ContactRule(gh_n, f"conveyor_side_rail_{side}", "mating"))

        gate_n = "tunnel_entry_safety_gate"
        parts.append(
            PartNode(
                name=gate_n,
                shape=rounded_plate(20.0, W - f - 44.8, 42.0, corner_r_mm=6.0),
                location=make_location((gate_x, 0.0, H + 68.0), rot_axis=(0.0, 1.0, 0.0), rot_deg=gate_rot),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Physical entry hinged safety gate (latched={p.entry_gate_latched})",
                moving=True,
                color=(0.92, 0.82, 0.44) if p.entry_gate_latched else (0.90, 0.28, 0.22),
                subsystem="safety_interlock",
            )
        )
        contacts.append(ContactRule(gate_n, "tunnel_entry_gate_hinge_front", "mating"))
        contacts.append(ContactRule(gate_n, "tunnel_entry_gate_hinge_rear", "mating"))

        # Twin cross guide beams straddling mechanical pallet stop-pin housing (clear slot for vertical blocker slide!)
        # Align stop_x to the EXACT midpoint between adjacent conveyor rollers nearest (ax[0]+ax[1])/2 so the raised
        # stop blocker rises cleanly through the inter-roller gap with zero roller overlap!
        target_stop_x = 0.5 * (ax[0] + ax[1])
        gap_mids = [0.5 * (roller_xs[i] + roller_xs[i + 1]) for i in range(n_rollers - 1)]
        stop_x = min(gap_mids, key=lambda gx: abs(gx - target_stop_x))
        for bside, sdx in (("in", -22.0), ("out", 22.0)):
            stop_bar_n = f"pallet_stop_interlock_beam_{bside}"
            parts.append(
                PartNode(
                    name=stop_bar_n,
                    shape=box_solid(18.0, W - 2.0 * f - 0.4, 24.0),
                    location=make_location((stop_x + sdx, 0.0, H - f - 12.2)),
                    category="fabricated-study",
                    material="steel",
                    description=f"Cross guide beam framing mechanical pallet-transfer stop-pin ({bside})",
                    color=(0.36, 0.40, 0.46),
                    subsystem="safety_interlock",
                )
            )
            contacts.append(ContactRule(stop_bar_n, "conveyor_side_rail_front", "mating"))
            contacts.append(ContactRule(stop_bar_n, "conveyor_side_rail_rear", "mating"))

        # PHYSICAL MECHANICAL PALLET STOP BLOCKER:
        # Slides cleanly between twin cross beams (gap = 26 mm, blocker X = 24 mm -> 1.0 mm clearance each side!)
        # and cleanly through the inter-roller gap (zero roller overlap!)
        # Retracted cleanly BELOW rollers when gate latched & E-stop clear; rises INTO pallet lane on fault!
        blk_z = (H - f - 18.0) if gate_closed_ok else (roller_top_z + 16.0)
        blk_n = "mechanical_pallet_stop_blocker"
        parts.append(
            PartNode(
                name=blk_n,
                shape=box_solid(24.0, 120.0, 38.0),
                location=make_location((stop_x, 0.0, blk_z)),
                category="fabricated-study",
                material="steel",
                description=f"Mechanical pallet-transfer stop blocker (retracted={gate_closed_ok})",
                moving=True,
                color=(0.24, 0.72, 0.46) if gate_closed_ok else (0.92, 0.22, 0.18),
                subsystem="safety_interlock",
            )
        )
        contacts.append(ContactRule(blk_n, "pallet_stop_interlock_beam_in", "sliding", min_clearance_mm=0.5))
        contacts.append(ContactRule(blk_n, "pallet_stop_interlock_beam_out", "sliding", min_clearance_mm=0.5))

        # --- 4. Four Color-Coded Modular Process Station Arches (Mint, Amber, Teal, Sky Blue) ---
        arch_specs = [
            ("arch1_load", ax[0], (0.66, 0.90, 0.74), 0.0),
            ("arch2_peel", ax[1], (0.94, 0.76, 0.52), st2_pl),
            ("arch3_clean", ax[2], (0.56, 0.88, 0.84), st3_pl),
            ("arch4_apply", ax[3], (0.56, 0.80, 0.96), st4_pl),
        ]
        work_y = -155.0  # front perineal service lane (rear +Y stays 100% clear above head/torso!)
        arch_top_z = p.arch_height_mm
        col_h = arch_top_z - H - 0.2

        for a_name, ax_pos, col, plunge in arch_specs:
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                cn = f"{a_name}_column_{side}"
                parts.append(
                    PartNode(
                        name=cn,
                        shape=hollow_tube(col_h, 40.0, 3.0, axis="z"),
                        location=make_location((ax_pos, sy * rail_y, H + 0.2 + col_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"Modular tunnel {a_name} upright column ({side})",
                        color=(0.64, 0.68, 0.74),
                        subsystem=a_name,
                    )
                )
                contacts.append(ContactRule(cn, f"conveyor_side_rail_{side}", "mating"))

            cap_n = f"{a_name}_overhead_header"
            parts.append(
                PartNode(
                    name=cap_n,
                    shape=rounded_plate(128.0, W + 24.0, 46.0, corner_r_mm=14.0),
                    location=make_location((ax_pos, 0.0, arch_top_z + 23.2)),
                    category="fabricated-study",
                    material="petg",
                    description=f"Color-coded modular station arch overhead header ({a_name})",
                    color=col,
                    subsystem=a_name,
                )
            )
            contacts.append(ContactRule(cap_n, f"{a_name}_column_front", "mating"))
            contacts.append(ContactRule(cap_n, f"{a_name}_column_rear", "mating"))

            if a_name in ("arch2_peel", "arch3_clean", "arch4_apply"):
                # Bored vertical slide guide under header aligned strictly over front perineal lane (work_y = -155)
                gd_n = f"{a_name}_plunge_guide"
                parts.append(
                    PartNode(
                        name=gd_n,
                        shape=bored_block(52.0, 52.0, 62.0, 20.5, bore_axis="z"),
                        location=make_location((ax_pos, work_y, arch_top_z - 31.2)),
                        category="printable-study",
                        material="pom_acetal",
                        description=f"Vertical plunge linear guide housing ({a_name})",
                        color=(0.34, 0.40, 0.46),
                        subsystem=a_name,
                        printable=True,
                    )
                )
                contacts.append(ContactRule(gd_n, cap_n, "mating"))

                # Vertical plunge rod stays continuously engaged inside guide bore across full stroke
                # (rod top stays at arch_top_z - 6.0, 6.2 mm clear below arch header and 56.2 mm inside guide!)
                rod_top = arch_top_z - 6.0
                rod_bot = arch_top_z - 134.0 - plunge
                rod_len = round((rod_top - rod_bot) * 2.0) / 2.0
                rd_n = f"{a_name}_plunge_rod"
                parts.append(
                    PartNode(
                        name=rd_n,
                        shape=cylinder_along(rod_len, 10.0, axis="z"),
                        location=make_location((ax_pos, work_y, rod_bot + rod_len / 2.0)),
                        category="stock",
                        material="steel",
                        description=f"20 mm station vertical plunge shaft ({a_name}, L={rod_len:.1f} mm)",
                        moving=True,
                        color=(0.74, 0.78, 0.82),
                        subsystem=a_name,
                    )
                )
                contacts.append(ContactRule(rd_n, gd_n, "sliding", min_clearance_mm=0.2))

                bc_z = rod_bot - 18.2
                bc_parts, bc_contacts = build_magnetic_breakaway_collar(
                    prefix=f"{a_name}_breakaway",
                    origin=make_location((ax_pos, work_y, bc_z)),
                    outer_radius_mm=28.0,
                    moving=True,
                )
                parts.extend(bc_parts)
                contacts.extend(bc_contacts)
                contacts.append(ContactRule(rd_n, f"{a_name}_breakaway_upper_flange", "mating"))

                hd_z = bc_z - 23.2
                hp_n = f"{a_name}_head_plate"
                parts.append(
                    PartNode(
                        name=hp_n,
                        shape=rounded_plate(184.0, 118.0, 10.0, corner_r_mm=10.0),
                        location=make_location((ax_pos, work_y, hd_z)),
                        category="fabricated-study",
                        material="aluminum_6061",
                        description=f"Station breakaway process head carrier ({a_name})",
                        moving=True,
                        color=(0.88, 0.90, 0.94),
                        subsystem=a_name,
                    )
                )
                contacts.append(ContactRule(hp_n, f"{a_name}_breakaway_lower_seat_collar", "mating"))

                if a_name == "arch2_peel":
                    for side, sx in (("a", -1.0), ("b", 1.0)):
                        fn = f"arch2_peel_finger_{side}"
                        parts.append(
                            PartNode(
                                name=fn,
                                shape=box_solid(18.0, 32.0, 48.0),
                                location=make_location((ax_pos + sx * 44.0, work_y, hd_z - 29.2)),
                                category="printable-study",
                                material="silicone_shore30a",
                                description=f"Arch 2 compliant tab-peeler finger ({side})",
                                moving=True,
                                color=(0.90, 0.52, 0.24),
                                subsystem=a_name,
                                printable=True,
                            )
                        )
                        contacts.append(ContactRule(fn, hp_n, "mating"))
                elif a_name == "arch3_clean":
                    w_parts, w_contacts = build_wipe_web_cassette(
                        prefix="arch3_wipe",
                        origin=make_location((ax_pos - 34.0, work_y, hd_z - 25.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
                        web_width_mm=66.0,
                        compact=True,
                        moving=True,
                    )
                    parts.extend(w_parts)
                    contacts.extend(w_contacts)
                    contacts.append(ContactRule("arch3_wipe_cassette_housing", hp_n, "mating"))

                    wd_parts, wd_contacts = build_wash_dry_manifold(
                        prefix="arch3_washdry",
                        origin=make_location((ax_pos + 54.0, work_y, hd_z - 27.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
                        bar_width_y_mm=68.0,
                        include_mixing_valve=False,
                        moving=True,
                    )
                    parts.extend(wd_parts)
                    contacts.extend(wd_contacts)
                    contacts.append(ContactRule("arch3_washdry_manifold_bridge", hp_n, "mating"))
                else:
                    if p.diaper_mode == "indexed_cassette":
                        bar_n = "arch4_indexed_cam_presser"
                        parts.append(
                            PartNode(
                                name=bar_n,
                                shape=rounded_plate(112.0, 74.0, 28.0, corner_r_mm=8.0),
                                location=make_location((ax_pos, work_y, hd_z - 19.2)),
                                category="printable-study",
                                material="pom_acetal",
                                description="Arch 4 single-stroke indexed-cassette wing presser",
                                moving=True,
                                color=(0.24, 0.72, 0.64),
                                subsystem=a_name,
                                printable=True,
                            )
                        )
                        contacts.append(ContactRule(bar_n, hp_n, "mating"))
                    else:
                        for side, sx in (("a", -1.0), ("b", 1.0)):
                            cn = f"arch4_std_tab_clamp_{side}"
                            parts.append(
                                PartNode(
                                    name=cn,
                                    shape=box_solid(24.0, 22.0, 38.0),
                                    location=make_location((ax_pos + sx * 42.0, work_y, hd_z - 24.2)),
                                    category="printable-study",
                                    material="silicone_shore30a",
                                    description=f"Arch 4 standard-tabbed compliant clamp ({side})",
                                    moving=True,
                                    color=(0.88, 0.38, 0.46),
                                    subsystem=a_name,
                                    printable=True,
                                )
                            )
                            contacts.append(ContactRule(cn, hp_n, "mating"))

        # --- 5. Under-Arch-2 Sealed Waste Bin, Arch-4 Side Magazine, & Exit Operator E-Stop Pedestal ---
        # Floor plinth under Arch 2 butted 0.2 mm flush between Arch 2 front & rear cylindrical feet (r = 28 mm)!
        wst_plinth_n = "arch2_waste_floor_plinth"
        parts.append(
            PartNode(
                name=wst_plinth_n,
                shape=rounded_plate(260.0, 2.0 * (rail_y - 28.2), foot_h, corner_r_mm=10.0),
                location=make_location((ax[1], 0.0, foot_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Under-tunnel floor baseplate tying Arch 2 sealed waste bin to legs",
                color=(0.44, 0.48, 0.54),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(wst_plinth_n, "tunnel_foot_2_front", "mating"))
        contacts.append(ContactRule(wst_plinth_n, "tunnel_foot_2_rear", "mating"))
        contacts.append(ContactRule(wst_plinth_n, "tunnel_leg_2_front", "mating"))
        contacts.append(ContactRule(wst_plinth_n, "tunnel_leg_2_rear", "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="tunnel_waste",
            origin=make_location((ax[1], 0.0, foot_h + 390.2)),
            include_bin=True,
            bin_height_mm=390.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("tunnel_waste_sealed_waste_pail", wst_plinth_n, "mating"))

        # Arch 4 pre-spread diaper magazine mounted on rear cantilevered shelf bolted to Arch 4 rear column
        mag_shelf_n = "arch4_magazine_shelf"
        parts.append(
            PartNode(
                name=mag_shelf_n,
                shape=rounded_plate(210.0, 250.0, 14.0, corner_r_mm=8.0),
                location=make_location((ax[3], rail_y + f / 2.0 + 125.2, H + 120.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Arch 4 rear diaper supply magazine support shelf",
                color=(0.64, 0.70, 0.76),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(mag_shelf_n, "arch4_apply_column_rear", "mating"))

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="tunnel_mag",
            origin=make_location((ax[3], rail_y + f / 2.0 + 125.2, H + 127.2)),
            stack_width_x_mm=195.0,
            stack_depth_y_mm=235.0,
            stack_height_z_mm=240.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("tunnel_mag_magazine_housing", mag_shelf_n, "mating"))

        # Operator control pedestal at exit end (+X) with physical red E-Stop mushroom button & beacon mast
        ped_x = L / 2.0 + 185.0
        ped_plinth_n = "operator_pedestal_tie_plinth"
        tie_x0 = ax[3] + 28.4  # flush 0.4 mm outboard of tunnel_foot_4_front (r=28.0)
        tie_x1 = ped_x + 125.0
        parts.append(
            PartNode(
                name=ped_plinth_n,
                shape=rounded_plate(tie_x1 - tie_x0, 280.0, foot_h, corner_r_mm=10.0),
                location=make_location((0.5 * (tie_x0 + tie_x1), -rail_y, foot_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Floor baseplate structurally tying exit E-Stop control pedestal to tunnel frame",
                color=(0.44, 0.48, 0.54),
                subsystem="operator_console",
            )
        )
        contacts.append(ContactRule(ped_plinth_n, "tunnel_foot_4_front", "mating"))
        contacts.append(ContactRule(ped_plinth_n, "tunnel_leg_4_front", "mating"))

        ped_cab_n = "operator_estop_pedestal"
        parts.append(
            PartNode(
                name=ped_cab_n,
                shape=hollow_cabinet_box(240.0, 260.0, 1020.0, wall_mm=4.0, corner_r_mm=14.0, open_face="bottom", flange_mm=24.0),
                location=make_location((ped_x, -rail_y, foot_h + 510.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow sheet-aluminum tunnel exit operator control pedestal cabinet",
                color=(0.90, 0.92, 0.95),
                subsystem="operator_console",
            )
        )
        contacts.append(ContactRule(ped_cab_n, ped_plinth_n, "mating"))

        # High-visibility yellow E-stop shroud bezel flush on front face of pedestal + depressed-safe red mushroom head
        from diaper_machines.subsystems._geom import hollow_cylinder_along

        bezel_n = "physical_estop_bezel_collar"
        parts.append(
            PartNode(
                name=bezel_n,
                shape=hollow_cylinder_along(16.0, 28.0, 12.6, axis="y"),
                location=make_location((ped_x - 45.0, -rail_y - 130.0 - 8.2, 845.0)),
                category="printable-study",
                material="petg",
                description="High-visibility yellow E-Stop collar housing mounted flush on pedestal",
                color=(0.94, 0.80, 0.16),
                subsystem="operator_console",
                printable=True,
            )
        )
        contacts.append(ContactRule(bezel_n, ped_cab_n, "mating"))

        estop_press = 7.0 if p.estop_engaged else 0.0
        stem_n = "physical_estop_plunger_stem"
        parts.append(
            PartNode(
                name=stem_n,
                shape=cylinder_along(16.0, 12.0, axis="y"),
                location=make_location((ped_x - 45.0, -rail_y - 130.0 - 16.0 + estop_press, 845.0)),
                category="stock",
                material="steel",
                description="E-Stop actuator sliding plunger stem inside bezel bore",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="operator_console",
            )
        )
        contacts.append(ContactRule(stem_n, bezel_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(stem_n, ped_cab_n, "mating"))

        estop_n = "physical_estop_mushroom_button"
        parts.append(
            PartNode(
                name=estop_n,
                shape=cylinder_along(14.0, 24.0, axis="y"),
                location=make_location((ped_x - 45.0, -rail_y - 130.0 - 31.2 + estop_press, 845.0)),
                category="purchased-envelope",
                material="petg",
                description=f"Physical E-Stop mushroom actuator (engaged={p.estop_engaged}; latency unmeasured)",
                moving=True,
                color=(0.92, 0.20, 0.18),
                subsystem="operator_console",
            )
        )
        contacts.append(ContactRule(estop_n, stem_n, "mating"))
        contacts.append(ContactRule(estop_n, bezel_n, "mating"))

        beacon_n = "tunnel_status_beacon_mast"
        parts.append(
            PartNode(
                name=beacon_n,
                shape=cylinder_along(240.0, 14.0, axis="z"),
                location=make_location((ped_x, -rail_y, foot_h + 1020.4 + 120.0)),
                category="purchased-envelope",
                material="petg",
                description="Visual status indicator beacon stack envelope (no electronics claimed)",
                color=(0.64, 0.86, 0.64) if gate_closed_ok else (0.92, 0.24, 0.20),
                subsystem="operator_console",
            )
        )
        contacts.append(ContactRule(beacon_n, ped_cab_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p, pallet_x_mm=pallet_x),
            pose=pose,
            metadata={"pallet_x_mm": pallet_x, "entry_gate_latched": p.entry_gate_latched, "estop_engaged": p.estop_engaged},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M10Params)
        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.roller_bed_height_mm + 60.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=1,
            joints=[
                {"name": "pallet_transfer_x", "type": "slide", "axis": [1, 0, 0]},
                {"name": "arch2_peel_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.head_plunge_max_mm]},
                {"name": "arch3_clean_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.head_plunge_max_mm]},
                {"name": "arch4_apply_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.head_plunge_max_mm]},
                {"name": "entry_safety_gate", "type": "hinge", "axis": [0, 1, 0], "range_deg": [0.0, 75.0]},
            ],
            actuators=[
                {"name": "roller_bed_drive", "joint": "pallet_transfer_x"},
                {"name": "arch_head_plunges", "joint": "arch3_clean_z"},
            ],
            passive_safety_features=[
                "physical_entry_gate_and_estop_mechanical_pallet_stop_blocker",
                "magnetic_breakaway_collars_on_all_process_arches",
                "front_perineal_service_lane_clears_rear_head_torso_during_transit",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
