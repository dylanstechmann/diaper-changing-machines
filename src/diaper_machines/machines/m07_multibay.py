"""Wave 2 — M07: Modular 2-to-4 Bay MultiBay Station with Physical Bay-Door Interlocks.

Key engineering upgrades over the static M07_multibay.blend concept blockout:
- Configurable modular 2-to-4 bay commercial/daycare rack (default 4 bays at ~2,560 mm width)
  with full-length front-to-back bay pads clearing newborn_p05, nominal_12m, and toddler_p95
- Single shared overhead rail carriage carrying a spring-retracted Z-plunge mast, magnetic
  breakaway collar, compact continuous wipe-web cassette, and dual-mode tab effector
- Physical mechanical bay-door interlocks on EVERY bay: an unlatched front bay safety gate
  mechanically drops a solid steel blocker arm directly into the overhead carriage rail lane,
  preventing carriage entry both kinematically and via physical B-Rep hard-stop geometry
- Structurally tied left diaper supply tower (dual-mode) and right sealed waste bin pail
  maintaining single-component connectivity and zero floor clipping.
"""

from __future__ import annotations

import json
import math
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
    build_spring_retract_stop,
    build_wipe_web_cassette,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    cylinder_along,
    flanged_motor_mount,
    hollow_cabinet_box,
    hollow_cylinder_along,
    hollow_tube,
    pocketed_plate,
    rounded_plate,
    timing_pulley,
)


class M07Params(BaseMachineParams):
    num_bays: int = Field(default=4, ge=2, le=4)
    bay_pitch_mm: float = Field(default=600.0, ge=540.0, le=680.0)
    cabinet_depth_mm: float = Field(default=920.0, ge=860.0, le=1040.0)
    deck_height_mm: float = Field(default=860.0, ge=780.0, le=940.0)
    rail_height_mm: float = Field(default=1580.0, ge=1480.0, le=1720.0)
    frame_tube_mm: float = Field(default=40.0, ge=30.0, le=50.0)
    frame_wall_mm: float = Field(default=3.0, ge=2.0, le=6.0)
    rail_dia_mm: float = Field(default=22.0, ge=16.0, le=28.0)
    z_plunge_max_mm: float = Field(default=115.0, ge=40.0, le=190.0)
    active_bay_index: int = Field(default=1, ge=0, le=3)
    # Physical mechanical bay safety gate interlock state for the active bay (False triggers fail-closed block!)
    active_bay_gate_latched: bool = Field(default=True)

    @model_validator(mode="after")
    def check_m07_params(self) -> "M07Params":
        if 2.0 * self.frame_wall_mm >= self.frame_tube_mm:
            raise ValueError("frame_wall_mm must leave hollow tube interior")
        if self.active_bay_index >= self.num_bays:
            raise ValueError(f"active_bay_index ({self.active_bay_index}) must be < num_bays ({self.num_bays})")
        return self


class M07MultiBayBuilder:
    machine_id = "m07"
    display_name = "M07 Modular 2-to-4 Bay MultiBay Station (Mechanical Door Interlocks)"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M07Params:
        return M07Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M07Params:
        cfg_path = root / "configs" / "m07.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M07Params.model_validate(data)

    def _rack_width_mm(self, p: M07Params) -> float:
        return p.num_bays * p.bay_pitch_mm + 160.0

    def _bay_center_x(self, p: M07Params, bay_idx: int) -> float:
        return (bay_idx - (p.num_bays - 1) / 2.0) * p.bay_pitch_mm

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M07Params)
        bx_home = self._bay_center_x(params, 0)
        bx_act = self._bay_center_x(params, params.active_bay_index)
        z_max = params.z_plunge_max_mm
        return [
            MotionPhase(
                name="home_transit",
                start_pose={"carriage_x_mm": bx_home, "z_plunge_mm": 0.0},
                end_pose={"carriage_x_mm": bx_act, "z_plunge_mm": 0.0},
                description="Verify bay safety gate latch retracted overhead blocker, then traverse shared carriage to active bay",
            ),
            MotionPhase(
                name="remove_peel",
                start_pose={"carriage_x_mm": bx_act, "z_plunge_mm": 0.0},
                end_pose={"carriage_x_mm": bx_act, "z_plunge_mm": z_max * 0.8},
                description="Plunge magnetic breakaway toolhead over active bay perineal service zone",
            ),
            MotionPhase(
                name="clean_dry",
                start_pose={"carriage_x_mm": bx_act, "z_plunge_mm": z_max * 0.8},
                end_pose={"carriage_x_mm": bx_act + 24.0, "z_plunge_mm": z_max},
                description="Sweep compact continuous wipe-web cassette across perineal zone clear of head/torso",
            ),
            MotionPhase(
                name="apply_retract",
                start_pose={"carriage_x_mm": bx_act + 24.0, "z_plunge_mm": z_max},
                end_pose={"carriage_x_mm": bx_act, "z_plunge_mm": 0.0},
                description="Assist diaper fastening and spring-retract Z-mast cleanly above bay partitions",
            ),
            MotionPhase(
                name="return_park",
                start_pose={"carriage_x_mm": bx_act, "z_plunge_mm": 0.0},
                end_pose={"carriage_x_mm": bx_home, "z_plunge_mm": 0.0},
                description="Return shared overhead carriage to Bay 1 park position",
            ),
        ]

    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]:
        assert isinstance(params, M07Params)
        # Active bay pad oriented front-to-back (rot -90 deg Z -> head/torso at rear +Y, pelvis at front -Y = -140 mm!)
        bx = self._bay_center_x(params, params.active_bay_index)
        bed_origin = make_location((bx, 0.0, params.deck_height_mm), rot_axis=(0.0, 0.0, 1.0), rot_deg=-90.0)
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=38.0,
            pelvis_center_x_mm=155.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M07Params)
        failures: list[dict[str, Any]] = []

        # 1. Physical mechanical bay-door interlock invariant:
        # Carriage CANNOT enter active bay unless its safety gate is latched (which retracts the overhead blocker!)
        if not params.active_bay_gate_latched:
            failures.append(
                {
                    "check": "m07_bay_door_interlock",
                    "active_bay_index": params.active_bay_index,
                    "gate_latched": False,
                    "message": "Mechanical bay safety gate is unlatched; overhead rail blocker physically bars carriage entry.",
                }
            )

        # 2. Overhead rail Euler-Bernoulli deflection across multi-bay span
        span_mm = self._rack_width_mm(params) - 80.0
        e_mpa = 200_000.0
        # Twin hardened steel rails + hollow aluminum header box beam share stiffness
        i_rails = 2.0 * (math.pi * (params.rail_dia_mm**4) / 64.0)
        i_beam_eq = (68.9 / 200.0) * ((60.0**4 - 52.0**4) / 12.0)  # transformed aluminum header beam
        load_n = 3.8 * 9.81
        deflection_mm = (load_n * (span_mm**3)) / (48.0 * e_mpa * (i_rails + i_beam_eq))
        if deflection_mm > 1.5:
            failures.append(
                {
                    "check": "m07_overhead_rail_deflection",
                    "deflection_mm": round(deflection_mm, 4),
                    "limit_mm": 1.5,
                }
            )

        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "num_bays": params.num_bays,
            "rack_width_mm": round(self._rack_width_mm(params), 2),
            "active_bay_index": params.active_bay_index,
            "active_bay_gate_latched": params.active_bay_gate_latched,
            "active_dof": active_dof,
            "overhead_rail_deflection_mm": round(deflection_mm, 5),
            "bay_centers_x_mm": [round(self._bay_center_x(params, i), 2) for i in range(params.num_bays)],
            "power_loss_retraction_direction": "spring_upward_z_retract_and_mechanical_bay_door_interlocks",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M07Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        w = self._rack_width_mm(p)
        d = p.cabinet_depth_mm
        h = p.deck_height_mm
        f, wall = p.frame_tube_mm, p.frame_wall_mm
        foot_h = 16.0
        subdeck_t = 16.0
        post_h = h - foot_h - subdeck_t
        px = w / 2.0 - f / 2.0
        py = d / 2.0 - f / 2.0

        # --- 1. Modular Multi-Bay Lower Cabinet Rack (2 to 4 Bays) ---
        for sx_n, sx in (("left", -1.0), ("right", 1.0)):
            for sy_n, sy in (("front", -1.0), ("rear", 1.0)):
                fn = f"foot_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=cylinder_along(foot_h, 30.0, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h / 2.0)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"MultiBay rack corner leveling foot ({sx_n}_{sy_n})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="multibay_rack",
                    )
                )
                pn = f"rack_post_{sx_n}_{sy_n}"
                parts.append(
                    PartNode(
                        name=pn,
                        shape=hollow_tube(post_h, f, wall, axis="z"),
                        location=make_location((sx * px, sy * py, foot_h + post_h / 2.0)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"MultiBay rack vertical corner column ({sx_n}_{sy_n})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="multibay_rack",
                    )
                )
                contacts.append(ContactRule(fn, pn, "mating"))

        for level, zc in (("bottom", foot_h + f / 2.0), ("top", h - subdeck_t - f / 2.0)):
            for side, sy in (("front", -1.0), ("rear", 1.0)):
                bn = f"rack_beam_{level}_long_{side}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=hollow_tube(w - 2.0 * f, f, wall, axis="x"),
                        location=make_location((0.0, sy * py, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"MultiBay {level} longitudinal frame tube ({side})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="multibay_rack",
                    )
                )
                contacts.append(ContactRule(bn, f"rack_post_left_{side}", "mating"))
                contacts.append(ContactRule(bn, f"rack_post_right_{side}", "mating"))
            for side, sx in (("left", -1.0), ("right", 1.0)):
                cn = f"rack_beam_{level}_cross_{side}"
                parts.append(
                    PartNode(
                        name=cn,
                        shape=hollow_tube(d - 2.0 * f, f, wall, axis="y"),
                        location=make_location((sx * px, 0.0, zc)),
                        category="stock",
                        material="aluminum_6061",
                        description=f"MultiBay {level} cross tube ({side})",
                        color=(0.54, 0.58, 0.64),
                        subsystem="multibay_rack",
                    )
                )
                contacts.append(ContactRule(cn, f"rack_post_{side}_front", "mating"))
                contacts.append(ContactRule(cn, f"rack_post_{side}_rear", "mating"))

        deck_n = "multibay_structural_deck"
        parts.append(
            PartNode(
                name=deck_n,
                shape=pocketed_plate(w, d, subdeck_t, corner_r_mm=12.0, rim_mm=46.0, skin_t_mm=4.5, n_x=p.num_bays, n_y=2, rib_mm=22.0),
                location=make_location((0.0, 0.0, h - subdeck_t / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Ribbed lightweight MultiBay washdown deck ({p.num_bays} bays, {w:.0f}x{d:.0f} mm)",
                color=(0.88, 0.90, 0.93),
                subsystem="multibay_rack",
            )
        )
        for bn in ("rack_beam_top_long_front", "rack_beam_top_long_rear", "rack_beam_top_cross_left", "rack_beam_top_cross_right"):
            contacts.append(ContactRule(deck_n, bn, "mating"))
        for pn in ("rack_post_left_front", "rack_post_left_rear", "rack_post_right_front", "rack_post_right_rear"):
            contacts.append(ContactRule(deck_n, pn, "mating"))

        # --- 2. Overhead Shared Rail Gantry Frame (Spanning All Bays Along Front Perineal Corridor y = -155 mm) ---
        work_y = -155.0
        rail_z = p.rail_height_mm
        up_h = rail_z - h - 0.2
        for side, sx in (("left", -1.0), ("right", 1.0)):
            up_n = f"overhead_gantry_upright_{side}"
            parts.append(
                PartNode(
                    name=up_n,
                    shape=hollow_tube(up_h, 48.0, 4.0, axis="z"),
                    location=make_location((sx * (w / 2.0 - 30.0), work_y, h + 0.2 + up_h / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"MultiBay shared overhead gantry column ({side})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="overhead_rail",
                )
            )
            contacts.append(ContactRule(up_n, deck_n, "mating"))

        header_n = "overhead_gantry_header_beam"
        parts.append(
            PartNode(
                name=header_n,
                shape=hollow_tube(w - 12.0, 60.0, 4.0, axis="x"),
                location=make_location((0.0, work_y, rail_z + 30.2)),
                category="stock",
                material="aluminum_6061",
                description="MultiBay full-span overhead structural box header beam",
                color=(0.56, 0.62, 0.68),
                subsystem="overhead_rail",
            )
        )
        contacts.append(ContactRule(header_n, "overhead_gantry_upright_left", "mating"))
        contacts.append(ContactRule(header_n, "overhead_gantry_upright_right", "mating"))

        # Top-end NEMA-23 overhead rail belt drive motor + flanged GT2 drive & idler pulleys
        dmot_x = -(w / 2.0 - 48.0)
        dmot_n = "overhead_rail_drive_motor"
        parts.append(
            PartNode(
                name=dmot_n,
                shape=flanged_motor_mount(52.0, 50.0, 8.0, 20.0, axis="z"),
                location=make_location((dmot_x, work_y, rail_z + 60.4 + 56.0)),
                category="cots-hardware",
                material="steel",
                description="Shared overhead linear rail NEMA-23 belt transfer drive motor",
                color=(0.22, 0.26, 0.32),
                subsystem="overhead_rail",
            )
        )
        contacts.append(ContactRule(dmot_n, header_n, "mating"))

        dpul_n = "overhead_rail_drive_pulley"
        parts.append(
            PartNode(
                name=dpul_n,
                shape=timing_pulley(28.0, 12.0, 8.2, axis="z"),
                location=make_location((dmot_x, work_y, rail_z + 60.4 + 67.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged GT2 overhead rail belt drive timing pulley",
                color=(0.76, 0.80, 0.84),
                subsystem="overhead_rail",
            )
        )
        contacts.append(ContactRule(dpul_n, dmot_n, "sliding", min_clearance_mm=0.05))

        ipul_x = w / 2.0 - 48.0
        ipin_n = "overhead_rail_idler_pin"
        parts.append(
            PartNode(
                name=ipin_n,
                shape=cylinder_along(22.0, 4.0, axis="z"),
                location=make_location((ipul_x, work_y, rail_z + 60.4 + 11.0)),
                category="cots-hardware",
                material="steel",
                description="Overhead rail return idler pulley steel axle stud",
                color=(0.72, 0.76, 0.80),
                subsystem="overhead_rail",
            )
        )
        contacts.append(ContactRule(ipin_n, header_n, "mating"))

        ipul_n = "overhead_rail_idler_pulley"
        parts.append(
            PartNode(
                name=ipul_n,
                shape=timing_pulley(28.0, 12.0, 8.2, axis="z"),
                location=make_location((ipul_x, work_y, rail_z + 60.4 + 11.0)),
                category="cots-hardware",
                material="aluminum_6061",
                description="Flanged GT2 overhead rail belt return idler pulley",
                color=(0.76, 0.80, 0.84),
                subsystem="overhead_rail",
            )
        )
        contacts.append(ContactRule(ipul_n, ipin_n, "sliding", min_clearance_mm=0.05))
        contacts.append(ContactRule(ipul_n, header_n, "mating"))

        # Twin hardened X guide rails mounted beneath header beam at y = work_y +- 42 mm
        rail_span = w - 108.4
        rail_shaft_z = rail_z - 22.0
        for rside, sy in (("front", -1.0), ("rear", 1.0)):
            rn = f"shared_overhead_rail_{rside}"
            parts.append(
                PartNode(
                    name=rn,
                    shape=cylinder_along(rail_span, p.rail_dia_mm / 2.0, axis="x"),
                    location=make_location((0.0, work_y + sy * 42.0, rail_shaft_z)),
                    category="stock",
                    material="steel",
                    description=f"Hardened {p.rail_dia_mm:.0f} mm shared multi-bay overhead shaft ({rside})",
                    color=(0.74, 0.78, 0.82),
                    subsystem="overhead_rail",
                )
            )
            for end_n, sx in (("left", -1.0), ("right", 1.0)):
                sup_n = f"overhead_rail_endblock_{rside}_{end_n}"
                parts.append(
                    PartNode(
                        name=sup_n,
                        shape=bored_block(24.0, 36.0, 44.0, p.rail_dia_mm + 0.4, bore_axis="x"),
                        location=make_location((sx * (w / 2.0 - 66.4), work_y + sy * 42.0, rail_shaft_z)),
                        category="printable-study",
                        material="petg",
                        description=f"Overhead rail end support block ({rside}_{end_n})",
                        color=(0.24, 0.56, 0.78),
                        subsystem="overhead_rail",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(sup_n, rn, "sliding", min_clearance_mm=0.15))
                contacts.append(ContactRule(sup_n, f"overhead_gantry_upright_{end_n}", "mating"))
                contacts.append(ContactRule(sup_n, header_n, "mating"))

                bmp_n = f"overhead_rail_end_bumper_{rside}_{end_n}"
                parts.append(
                    PartNode(
                        name=bmp_n,
                        shape=hollow_cylinder_along(10.0, p.rail_dia_mm / 2.0 + 6.0, p.rail_dia_mm / 2.0 + 0.2, axis="x"),
                        location=make_location((sx * (w / 2.0 - 83.8), work_y + sy * 42.0, rail_shaft_z)),
                        category="elastomer-study",
                        material="silicone_shore30a",
                        description=f"Elastomer carriage travel end-stop bumper collar ({rside}_{end_n})",
                        color=(0.24, 0.27, 0.30),
                        subsystem="overhead_rail",
                    )
                )
                contacts.append(ContactRule(bmp_n, sup_n, "mating"))
                contacts.append(ContactRule(bmp_n, rn, "sliding", min_clearance_mm=0.15))

        # --- 3. Individual Changing Bays, Sanitization Partitions & Physical Mechanical Bay-Door Interlocks ---
        for b_idx in range(p.num_bays):
            bx = self._bay_center_x(p, b_idx)
            is_latched = p.active_bay_gate_latched if (b_idx == p.active_bay_index) else True

            # Bay front cabinet fascia panel (laps front faces of top & bottom beams by 12 mm for solid connectivity!)
            fas_n = f"bay_{b_idx + 1}_front_panel"
            fas_h = post_h - 2.0 * f + 24.0
            parts.append(
                PartNode(
                    name=fas_n,
                    shape=rounded_plate(p.bay_pitch_mm - 34.0, 6.0, fas_h, corner_r_mm=6.0),
                    location=make_location((bx, -(py + f / 2.0 + 3.2), foot_h + post_h / 2.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Bay {b_idx + 1} front cabinet access door",
                    color=(0.86, 0.88, 0.91),
                    subsystem="multibay_rack",
                )
            )
            contacts.append(ContactRule(fas_n, "rack_beam_bottom_long_front", "mating"))
            contacts.append(ContactRule(fas_n, "rack_beam_top_long_front", "mating"))

            # Bay contoured changing pad (front-to-back along Y: 440 wide in X x 820 long in Y!)
            pad_n = f"bay_{b_idx + 1}_changing_pad"
            parts.append(
                PartNode(
                    name=pad_n,
                    shape=rounded_plate(440.0, 820.0, 38.0, corner_r_mm=14.0),
                    location=make_location((bx, 0.0, h + 19.2)),
                    category="elastomer-study",
                    material="pu_foam",
                    description=f"Bay {b_idx + 1} washdown contoured changing pad (front-to-back orientation)",
                    color=(0.94, 0.88, 0.90) if b_idx % 2 == 0 else (0.84, 0.92, 0.96),
                    subsystem="multibay_bays",
                )
            )
            contacts.append(ContactRule(pad_n, deck_n, "mating"))

            # Twin front safety gate hinge stanchions seated flush atop deck supporting safety gate bar & linkage rod
            for gside, gsx in (("left", -1.0), ("right", 1.0)):
                gh_n = f"bay_{b_idx + 1}_gate_hinge_{gside}"
                parts.append(
                    PartNode(
                        name=gh_n,
                        shape=box_solid(18.0, 22.0, 74.0),
                        location=make_location((bx + gsx * 240.0, -(d / 2.0 - 24.0), h + 37.2)),
                        category="fabricated-study",
                        material="aluminum_6061",
                        description=f"Bay {b_idx + 1} front safety gate hinge post ({gside})",
                        color=(0.48, 0.54, 0.60),
                        subsystem="bay_interlocks",
                    )
                )
                contacts.append(ContactRule(gh_n, deck_n, "mating"))

            # Front mechanical safety gate bar (closed horizontal when latched, swung down/open when unlatched!)
            gate_rot = 0.0 if is_latched else -75.0
            gate_n = f"bay_{b_idx + 1}_safety_gate_bar"
            parts.append(
                PartNode(
                    name=gate_n,
                    shape=rounded_plate(460.0, 18.0, 32.0, corner_r_mm=5.0),
                    location=make_location((bx, -(d / 2.0 - 24.0), h + 74.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=gate_rot),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Bay {b_idx + 1} mechanical front safety gate (latched={is_latched})",
                    moving=True,
                    color=(0.24, 0.72, 0.46) if is_latched else (0.90, 0.28, 0.22),
                    subsystem="bay_interlocks",
                )
            )
            contacts.append(ContactRule(gate_n, deck_n, "mating"))
            contacts.append(ContactRule(gate_n, f"bay_{b_idx + 1}_gate_hinge_left", "mating"))
            contacts.append(ContactRule(gate_n, f"bay_{b_idx + 1}_gate_hinge_right", "mating"))

            # Vertical mechanical interlock linkage rod rising from left gate hinge up to overhead interlock bracket!
            rod_x = bx - 240.0
            rod_z0 = h + 74.6
            rod_z1 = rail_z + 1.8
            rod_h = rod_z1 - rod_z0
            lrod_n = f"bay_{b_idx + 1}_interlock_link_rod"
            parts.append(
                PartNode(
                    name=lrod_n,
                    shape=cylinder_along(rod_h, 5.0, axis="z"),
                    location=make_location((rod_x, -(d / 2.0 - 24.0), rod_z0 + rod_h / 2.0)),
                    category="stock",
                    material="steel",
                    description=f"Bay {b_idx + 1} mechanical gate-to-rail interlock linkage rod",
                    color=(0.64, 0.68, 0.74),
                    subsystem="bay_interlocks",
                )
            )
            contacts.append(ContactRule(lrod_n, f"bay_{b_idx + 1}_gate_hinge_left", "mating"))
            contacts.append(ContactRule(lrod_n, gate_n, "mating"))

            # Overhead interlock bridge bracket tying linkage rod into header beam
            ib_y0 = -(d / 2.0 - 24.0)
            ib_y1 = work_y - 30.2
            ibrk_n = f"bay_{b_idx + 1}_interlock_header_bracket"
            parts.append(
                PartNode(
                    name=ibrk_n,
                    shape=box_solid(24.0, ib_y1 - ib_y0, 16.0),
                    location=make_location((rod_x, 0.5 * (ib_y0 + ib_y1), rail_z + 10.0)),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Bay {b_idx + 1} mechanical interlock pivot bracket bolted to overhead header",
                    color=(0.44, 0.50, 0.56),
                    subsystem="bay_interlocks",
                )
            )
            contacts.append(ContactRule(ibrk_n, header_n, "mating"))
            contacts.append(ContactRule(ibrk_n, lrod_n, "mating"))

            # PHYSICAL MECHANICAL OVERHEAD RAIL BLOCKER ARM:
            # Sized to Y = 44 mm so it drops CLEANLY BETWEEN the twin stationary steel rails (clear gap >= 56 mm even at 28 mm rail!)
            # Height 50 mm keeps it continuously connected to header_n even when dropped!
            # When gate is LATCHED: retracted UP cleanly above header top (Z_bot = rail_z + 61.0 vs header top rail_z + 60.2!)
            # When gate is UNLATCHED: dropped DOWN strictly between the twin rails (Z_top = rail_z - 1.0, Z_bot = rail_shaft_z - 29.0),
            # physically blocking shared_overhead_carriage & z-retract collar with ZERO overlap against stationary steel rails!
            blk_z = (rail_z + 86.0) if is_latched else (rail_z - 26.0)
            blk_n = f"bay_{b_idx + 1}_rail_interlock_blocker"
            parts.append(
                PartNode(
                    name=blk_n,
                    shape=box_solid(26.0, 44.0, 50.0),
                    location=make_location((bx, work_y, blk_z)),
                    category="fabricated-study",
                    material="steel",
                    description=f"Bay {b_idx + 1} physical mechanical overhead rail stop-cam blocker (retracted={is_latched})",
                    moving=True,
                    color=(0.24, 0.72, 0.46) if is_latched else (0.92, 0.22, 0.18),
                    subsystem="bay_interlocks",
                )
            )
            contacts.append(ContactRule(blk_n, header_n, "mating"))

        # Solid sanitization partition walls separating adjacent bays (and outer ends)
        for div_idx in range(p.num_bays + 1):
            div_x = (div_idx - p.num_bays / 2.0) * p.bay_pitch_mm
            div_n = f"bay_sanitization_divider_{div_idx + 1}"
            parts.append(
                PartNode(
                    name=div_n,
                    shape=rounded_plate(20.0, 840.0, 210.0, corner_r_mm=8.0),
                    location=make_location((div_x, 0.0, h + 105.2)),
                    category="fabricated-study",
                    material="petg",
                    description=f"Washdown bay isolation partition wall #{div_idx + 1}",
                    color=(0.90, 0.92, 0.95),
                    subsystem="multibay_bays",
                )
            )
            contacts.append(ContactRule(div_n, deck_n, "mating"))
            if div_idx < p.num_bays:
                contacts.append(ContactRule(div_n, f"bay_{div_idx + 1}_safety_gate_bar", "mating"))
                contacts.append(ContactRule(div_n, f"bay_{div_idx + 1}_interlock_link_rod", "mating"))

        # --- 4. Shared Overhead Rail Carriage + Spring-Retracted Z-Mast + Breakaway Toolhead ---
        cx = pose.get("carriage_x_mm", self._bay_center_x(p, 0))
        z_plunge = pose.get("z_plunge_mm", 0.0)

        for rside, sy in (("front", -1.0), ("rear", 1.0)):
            bn = f"shared_carriage_bearing_{rside}"
            parts.append(
                PartNode(
                    name=bn,
                    shape=bored_block(56.0, 38.0, 36.0, p.rail_dia_mm + 0.5, bore_axis="x"),
                    location=make_location((cx, work_y + sy * 42.0, rail_shaft_z)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Shared overhead carriage linear bearing block ({rside})",
                    moving=True,
                    color=(0.24, 0.62, 0.88),
                    subsystem="shared_carriage",
                    printable=True,
                )
            )
            contacts.append(ContactRule(bn, f"shared_overhead_rail_{rside}", "sliding", min_clearance_mm=0.2))

        carr_n = "shared_overhead_carriage"
        parts.append(
            PartNode(
                name=carr_n,
                shape=rounded_plate(138.0, 126.0, 14.0, corner_r_mm=10.0),
                location=make_location((cx, work_y, rail_shaft_z - 25.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Shared multi-bay overhead carriage chassis plate",
                moving=True,
                color=(0.36, 0.70, 0.90),
                subsystem="shared_carriage",
            )
        )
        contacts.append(ContactRule(carr_n, "shared_carriage_bearing_front", "mating"))
        contacts.append(ContactRule(carr_n, "shared_carriage_bearing_rear", "mating"))

        sp_parts, sp_contacts = build_spring_retract_stop(
            prefix="shared_z_retract",
            origin=make_location((cx, work_y, rail_shaft_z - 18.0)),
            spring_height_mm=14.0,
            outer_radius_mm=14.0,
            moving=True,
        )
        parts.extend(sp_parts)
        contacts.extend(sp_contacts)
        contacts.append(ContactRule("shared_z_retract_hard_stop_collar", carr_n, "mating"))
        contacts.append(ContactRule("shared_z_retract_hard_stop_collar", "shared_overhead_rail_front", "mating"))
        contacts.append(ContactRule("shared_z_retract_hard_stop_collar", "shared_overhead_rail_rear", "mating"))

        mast_len = 160.0 + z_plunge
        mast_bot = (rail_shaft_z - 32.4) - mast_len
        mast_n = "shared_z_plunge_mast"
        parts.append(
            PartNode(
                name=mast_n,
                shape=hollow_tube(mast_len, 32.0, 3.0, axis="z"),
                location=make_location((cx, work_y, mast_bot + mast_len / 2.0)),
                category="stock",
                material="aluminum_6061",
                description="Spring-retracted shared Z-plunge mast servicing latched bays",
                moving=True,
                color=(0.64, 0.70, 0.76),
                subsystem="shared_carriage",
            )
        )
        contacts.append(ContactRule(mast_n, carr_n, "mating"))

        bc_z = mast_bot - 18.2
        bc_parts, bc_contacts = build_magnetic_breakaway_collar(
            prefix="shared_breakaway",
            origin=make_location((cx, work_y, bc_z)),
            outer_radius_mm=30.0,
            moving=True,
        )
        parts.extend(bc_parts)
        contacts.extend(bc_contacts)
        contacts.append(ContactRule(mast_n, "shared_breakaway_upper_flange", "mating"))

        th_z = bc_z - 23.2
        th_n = "shared_toolhead_plate"
        parts.append(
            PartNode(
                name=th_n,
                shape=rounded_plate(176.0, 124.0, 10.0, corner_r_mm=10.0),
                location=make_location((cx, work_y, th_z)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Shared MultiBay breakaway toolhead plate ({p.diaper_mode})",
                moving=True,
                color=(0.90, 0.92, 0.95),
                subsystem="shared_toolhead",
            )
        )
        contacts.append(ContactRule(th_n, "shared_breakaway_lower_seat_collar", "mating"))

        w_parts, w_contacts = build_wipe_web_cassette(
            prefix="shared_wipe",
            origin=make_location((cx - 24.0, work_y, th_z - 25.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
            web_width_mm=68.0,
            compact=True,
            moving=True,
        )
        parts.extend(w_parts)
        contacts.extend(w_contacts)
        contacts.append(ContactRule("shared_wipe_cassette_housing", th_n, "mating"))

        if p.diaper_mode == "indexed_cassette":
            eff_n = "shared_indexed_cam_bar"
            parts.append(
                PartNode(
                    name=eff_n,
                    shape=box_solid(24.0, 84.0, 32.0),
                    location=make_location((cx + 66.0, work_y, th_z - 21.2)),
                    category="printable-study",
                    material="pom_acetal",
                    description="Shared indexed-cassette single-stroke wing presser bar",
                    moving=True,
                    color=(0.24, 0.72, 0.64),
                    subsystem="shared_toolhead",
                    printable=True,
                )
            )
            contacts.append(ContactRule(eff_n, th_n, "mating"))
        else:
            for side, sy in (("a", -1.0), ("b", 1.0)):
                fn = f"shared_std_tab_clamp_{side}"
                parts.append(
                    PartNode(
                        name=fn,
                        shape=box_solid(20.0, 18.0, 36.0),
                        location=make_location((cx + 66.0, work_y + sy * 32.0, th_z - 23.2)),
                        category="printable-study",
                        material="silicone_shore30a",
                        description=f"Shared standard-tabbed compliant tab clamp ({side})",
                        moving=True,
                        color=(0.88, 0.38, 0.46),
                        subsystem="shared_toolhead",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(fn, th_n, "mating"))

        # --- 5. Structurally Tied Left Supply Tower & Right Sealed Waste Bin (Mirroring M07_multibay.png) ---
        # Left supply tower base tied flush onto rack via floor baseplate; cabinet sits outboard of tie bar (no overlap!)
        sup_plinth_n = "multibay_supply_plinth"
        parts.append(
            PartNode(
                name=sup_plinth_n,
                shape=rounded_plate(260.0, 280.0, foot_h, corner_r_mm=10.0),
                location=make_location((-(w / 2.0 + 130.2), 0.0, foot_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Floor baseplate structurally tying left supply tower to MultiBay rack",
                color=(0.44, 0.48, 0.54),
                subsystem="supply_and_waste",
            )
        )
        sup_tie_n = "multibay_supply_tie_bar"
        parts.append(
            PartNode(
                name=sup_tie_n,
                shape=box_solid(28.0, 160.0, 14.0),
                location=make_location((-(w / 2.0 + 14.2), 0.0, foot_h + 7.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Tie bracket anchoring supply tower plinth to left rack bottom crossbeam",
                color=(0.50, 0.56, 0.62),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(sup_tie_n, sup_plinth_n, "mating"))
        contacts.append(ContactRule(sup_tie_n, "rack_beam_bottom_cross_left", "mating"))

        sup_cab_n = "multibay_supply_tower_cabinet"
        parts.append(
            PartNode(
                name=sup_cab_n,
                shape=hollow_cabinet_box(210.0, 250.0, 740.0, wall_mm=4.0, corner_r_mm=12.0, open_face="bottom", flange_mm=24.0),
                location=make_location((-(w / 2.0 + 142.0), 0.0, foot_h + 370.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow sheet-aluminum MultiBay left commercial diaper supply tower cabinet",
                color=(0.90, 0.92, 0.95),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(sup_cab_n, sup_plinth_n, "mating"))

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="multibay_mag",
            origin=make_location((-(w / 2.0 + 142.0), 0.0, foot_h + 740.4)),
            stack_width_x_mm=195.0,
            stack_depth_y_mm=235.0,
            stack_height_z_mm=250.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("multibay_mag_magazine_housing", sup_cab_n, "mating"))

        # Right sealed waste pail tied flush onto right rack bottom crossbeam (pail outboard of tie bar!)
        wst_plinth_n = "multibay_waste_plinth"
        parts.append(
            PartNode(
                name=wst_plinth_n,
                shape=rounded_plate(260.0, 240.0, foot_h, corner_r_mm=10.0),
                location=make_location((w / 2.0 + 130.2, 0.0, foot_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Floor baseplate structurally tying right waste bin to MultiBay rack",
                color=(0.44, 0.48, 0.54),
                subsystem="supply_and_waste",
            )
        )
        wst_tie_n = "multibay_waste_tie_bar"
        parts.append(
            PartNode(
                name=wst_tie_n,
                shape=box_solid(28.0, 160.0, 14.0),
                location=make_location((w / 2.0 + 14.2, 0.0, foot_h + 7.2)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Tie bracket anchoring waste bin plinth to right rack bottom crossbeam",
                color=(0.50, 0.56, 0.62),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(wst_tie_n, wst_plinth_n, "mating"))
        contacts.append(ContactRule(wst_tie_n, "rack_beam_bottom_cross_right", "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="multibay_waste",
            origin=make_location((w / 2.0 + 136.0, 0.0, foot_h + 380.2)),
            include_bin=True,
            bin_height_mm=380.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("multibay_waste_sealed_waste_pail", wst_plinth_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p),
            pose=pose,
            metadata={"num_bays": p.num_bays, "active_bay_index": p.active_bay_index, "gate_latched": p.active_bay_gate_latched},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M07Params)
        active_dof = 4 if params.diaper_mode == "standard_tabbed" else 3
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.deck_height_mm + 38.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=params.num_bays,
            joints=[
                {"name": "shared_carriage_x", "type": "slide", "axis": [1, 0, 0]},
                {"name": "shared_mast_z", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.z_plunge_max_mm]},
                *[
                    {"name": f"bay_{i + 1}_safety_gate", "type": "hinge", "axis": [1, 0, 0], "range_deg": [-75.0, 0.0]}
                    for i in range(params.num_bays)
                ],
            ],
            actuators=[
                {"name": "carriage_x_drive", "joint": "shared_carriage_x"},
                {"name": "mast_z_drive", "joint": "shared_mast_z"},
            ],
            passive_safety_features=[
                "physical_mechanical_bay_door_to_overhead_rail_interlock_blockers",
                "isolated_sanitization_partition_walls_between_bays",
                "magnetic_breakaway_shared_toolhead_collar",
                "spring_upward_z_retract_on_power_loss",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
