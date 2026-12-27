"""Wave 2 — M04: Commercial 4-Station Diaper Carousel with Parametric 4-Slot Geneva Indexer.

Key engineering upgrades over the static M04_carousel.blend concept blockout:
- Normalized ~2,180 mm diameter commercial 4-station rotary table on a heavy circular plinth
- Exact parametric 4-slot Geneva wheel + offset crank drive pin + crescent locking cam
  (``GenevaIndexer``, 75% dwell ratio, verified pin/slot and locking crescent clearances,
  DXF-exported Geneva wheel and locking crescent profiles)
- 4 isolated quadrants separated by sealed radial sanitization baffles (Station 1 Load/Unload,
  Station 2 Peel & Twist-Seal, Station 3 Wash-Wipe-Dry, Station 4 Pre-Spread Apply)
- Stationary outer 4-post overhead ring frame with vertically retracting process heads
  (always retracted above baffle height during the 25% Geneva index phase and actuated only
  during the 75% crescent-locked dwell phase)
- Structurally tied external diaper supply tower (dual-mode) and sealed waste bin pail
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
    compose_locations,
    estimate_assembly_masses,
    make_location,
)
from diaper_machines.subsystems import (
    GenevaIndexer,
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
    extruded_polygon,
    hollow_cabinet_box,
    hollow_cylinder_along,
    hollow_tube,
    pocketed_disc,
    rounded_plate,
)


class M04Params(BaseMachineParams):
    plinth_diameter_mm: float = Field(default=2240.0, ge=1900.0, le=2500.0)
    turntable_diameter_mm: float = Field(default=1980.0, ge=1750.0, le=2200.0)
    table_height_mm: float = Field(default=840.0, ge=780.0, le=940.0)
    ring_height_mm: float = Field(default=1540.0, ge=1460.0, le=1720.0)
    pad_orbit_radius_mm: float = Field(default=660.0, ge=580.0, le=740.0)
    pad_length_mm: float = Field(default=780.0, ge=720.0, le=860.0)
    pad_width_mm: float = Field(default=390.0, ge=350.0, le=450.0)
    geneva_slots: int = Field(default=4, ge=4, le=4)
    geneva_center_distance_mm: float = Field(default=190.0, ge=150.0, le=240.0)
    geneva_pin_diameter_mm: float = Field(default=16.0, ge=10.0, le=22.0)
    geneva_slot_clearance_mm: float = Field(default=0.45, ge=0.02, le=2.5)
    geneva_crescent_clearance_mm: float = Field(default=0.60, ge=0.05, le=2.5)
    station_plunge_mm: float = Field(default=110.0, ge=40.0, le=170.0)
    baffle_height_mm: float = Field(default=340.0, ge=240.0, le=420.0)

    @model_validator(mode="after")
    def check_m04_envelope(self) -> "M04Params":
        if self.turntable_diameter_mm + 160.0 > self.plinth_diameter_mm:
            raise ValueError("plinth_diameter_mm must leave perimeter margin for outer ring columns")
        if self.pad_orbit_radius_mm + self.pad_width_mm / 2.0 + 30.0 > self.turntable_diameter_mm / 2.0:
            raise ValueError("Changing pads must remain inside turntable perimeter")
        return self


class M04CarouselGenevaBuilder:
    machine_id = "m04"
    display_name = "M04 Commercial 4-Station Diaper Carousel (Geneva Indexer)"
    diaper_modes = ("standard_tabbed", "indexed_cassette")

    def default_params(self) -> M04Params:
        return M04Params()

    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> M04Params:
        cfg_path = root / "configs" / "m04.json"
        data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else self.default_params().model_dump()
        data.update(patch or {})
        return M04Params.model_validate(data)

    def _indexer(self, p: M04Params) -> GenevaIndexer:
        return GenevaIndexer(
            slots=p.geneva_slots,
            center_distance_mm=p.geneva_center_distance_mm,
            pin_diameter_mm=p.geneva_pin_diameter_mm,
            slot_clearance_mm=p.geneva_slot_clearance_mm,
            crescent_clearance_mm=p.geneva_crescent_clearance_mm,
        )

    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]:
        assert isinstance(params, M04Params)
        plunge = params.station_plunge_mm
        # Start at locked dwell crank_deg = -180 (wheel = -45 deg -> station pads aligned cleanly at 0/90/180/270!)
        # Wait: add +45 deg fixed phase offset to turntable relative to Geneva wheel so dwell aligns stations to cardinal axes!
        return [
            MotionPhase(
                name="dwell_load_service",
                start_pose={"crank_deg": -180.0, "station_plunge_mm": 0.0},
                end_pose={"crank_deg": -90.0, "station_plunge_mm": plunge},
                description="Crescent-locked 75% dwell: caregiver loads Station 1 while Stations 2-4 plunge to process",
            ),
            MotionPhase(
                name="dwell_retract",
                start_pose={"crank_deg": -90.0, "station_plunge_mm": plunge},
                end_pose={"crank_deg": -50.0, "station_plunge_mm": 0.0},
                description="Retract all station heads above sanitization baffles prior to Geneva pin engagement",
            ),
            MotionPhase(
                name="geneva_index_90",
                start_pose={"crank_deg": -50.0, "station_plunge_mm": 0.0},
                end_pose={"crank_deg": 50.0, "station_plunge_mm": 0.0},
                description="Drive pin engages Geneva slot across [-45, +45] deg crank sweep, indexing turntable 90 deg",
            ),
            MotionPhase(
                name="dwell_lock_next",
                start_pose={"crank_deg": 50.0, "station_plunge_mm": 0.0},
                end_pose={"crank_deg": 180.0, "station_plunge_mm": plunge * 0.85},
                description="Crescent cam re-locks turntable at next station dwell and station heads actuate",
            ),
            MotionPhase(
                name="retract_stow",
                start_pose={"crank_deg": 180.0, "station_plunge_mm": plunge * 0.85},
                end_pose={"crank_deg": 180.0, "station_plunge_mm": 0.0},
                description="Retract station heads cleanly to upper park clearance",
            ),
        ]

    def _turntable_angle_deg(self, p: M04Params, crank_deg: float) -> tuple[float, dict[str, Any]]:
        gen = self._indexer(p)
        gpose = gen.solve_pose(crank_deg)
        # Offset +45 deg so dwell at wheel_deg=-45 aligns stations to cardinal angles (0, 90, 180, 270 deg)
        return float(gpose["wheel_deg"]) + 45.0, gpose

    def keepout_zones(self, params: BaseMachineParams, *, crank_deg: float = -180.0) -> list[KeepOutZone]:
        assert isinstance(params, M04Params)
        table_deg, _ = self._turntable_angle_deg(params, crank_deg)
        # Active occupant cradle starts at Station 1 (-Y front: angle 0 deg -> local bed at (0, -pad_orbit_radius))
        # Pad top sits at table_height_mm + 24 (platter) + 22 (pad) = table_height_mm + 46 mm
        rot_table = make_location((0.0, 0.0, params.table_height_mm + 24.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=table_deg)
        bed_origin = compose_locations(rot_table, make_location((0.0, -params.pad_orbit_radius_mm, 0.0)))
        zones, _ = build_phantom_keepouts(
            phantom_size=params.phantom_size,
            bed_origin=bed_origin,
            pad_top_z_mm=22.0,
            pelvis_center_x_mm=195.0,
        )
        return zones

    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]:
        assert isinstance(params, M04Params)
        gen = self._indexer(params)
        gprof = gen.kinematic_profile()
        failures = list(gprof["failures"])

        # Verify retracted station head clears radial sanitization baffle tops by >= 15 mm during index
        baffle_top_z = params.table_height_mm + 24.0 + params.baffle_height_mm
        head_retracted_bot_z = params.ring_height_mm - 260.0
        baffle_clearance_mm = head_retracted_bot_z - baffle_top_z
        if baffle_clearance_mm < 15.0:
            failures.append(
                {
                    "check": "m04_baffle_overhead_clearance",
                    "baffle_clearance_mm": round(baffle_clearance_mm, 3),
                    "required_mm": 15.0,
                }
            )

        # Verify Geneva dwell ratio is exactly 75% for 4-station indexer
        if abs(gprof["dwell_ratio"] - 0.75) > 1e-6:
            failures.append(
                {
                    "check": "m04_geneva_dwell_ratio",
                    "dwell_ratio": gprof["dwell_ratio"],
                    "expected": 0.75,
                }
            )

        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        return {
            "status": "pass" if not failures else "fail",
            "diaper_mode": params.diaper_mode,
            "active_dof": active_dof,
            "station_count": params.geneva_slots,
            "geneva_indexer": gprof,
            "baffle_retract_clearance_mm": round(baffle_clearance_mm, 3),
            "power_loss_retraction_direction": "crescent_cam_mechanical_lock_and_upward_head_spring_retract",
            "failures": failures,
        }

    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph:
        assert isinstance(params, M04Params)
        p = params
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        crank_deg = pose.get("crank_deg", -180.0)
        plunge = pose.get("station_plunge_mm", 0.0)
        gen = self._indexer(p)
        table_deg, gpose = self._turntable_angle_deg(p, crank_deg)
        wheel_deg = float(gpose["wheel_deg"])
        alpha_deg = float(gpose["alpha_deg"])

        plinth_r = p.plinth_diameter_mm / 2.0
        table_r = p.turntable_diameter_mm / 2.0
        plinth_h = 150.0
        geneva_z = 420.0
        table_z = p.table_height_mm
        ring_z = p.ring_height_mm

        # --- 1. Circular Commercial Plinth Base & Central Bearing Pedestal (Z = 0 .. 820 mm) ---
        plinth_pad_n = "plinth_floor_ring"
        parts.append(
            PartNode(
                name=plinth_pad_n,
                shape=hollow_cylinder_along(16.0, plinth_r, plinth_r - 120.0, axis="z"),
                location=make_location((0.0, 0.0, 8.0)),
                category="elastomer-study",
                material="silicone_shore30a",
                description="Anti-slip circular commercial carousel perimeter floor base ring",
                color=(0.26, 0.29, 0.33),
                subsystem="carousel_base",
            )
        )
        plinth_skirt_n = "carousel_base_plinth_skirt"
        skirt_h = plinth_h - 16.0 - 16.2
        parts.append(
            PartNode(
                name=plinth_skirt_n,
                shape=hollow_cylinder_along(skirt_h, plinth_r - 12.0, plinth_r - 20.0, axis="z"),
                location=make_location((0.0, 0.0, 16.0 + skirt_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Rolled 8 mm aluminum carousel plinth outer skirt (D={p.plinth_diameter_mm:.0f} mm)",
                color=(0.48, 0.52, 0.56),
                subsystem="carousel_base",
            )
        )
        contacts.append(ContactRule(plinth_pad_n, plinth_skirt_n, "mating"))
        plinth_n = "carousel_base_plinth"
        parts.append(
            PartNode(
                name=plinth_n,
                shape=pocketed_disc(plinth_r - 12.0, 16.0, skin_t_mm=5.0, rim_mm=140.0, hub_r_mm=240.0, n_sectors=6, spoke_w_mm=52.0),
                location=make_location((0.0, 0.0, plinth_h - 8.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Ribbed underside-pocketed carousel top mounting deck plate (D={p.plinth_diameter_mm:.0f} mm)",
                color=(0.52, 0.56, 0.60),
                subsystem="carousel_base",
            )
        )
        contacts.append(ContactRule(plinth_skirt_n, plinth_n, "mating"))
        contacts.append(ContactRule(plinth_pad_n, plinth_n, "mating"))

        # Central hollow bearing pedestal sleeve (Z = 150 .. 388 mm, supports shaft below Geneva wheel)
        ped_h = geneva_z - 32.0 - plinth_h
        ped_n = "central_shaft_pedestal"
        parts.append(
            PartNode(
                name=ped_n,
                shape=hollow_cylinder_along(ped_h, 76.0, 16.4, axis="z"),
                location=make_location((0.0, 0.0, plinth_h + ped_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Central turntable main thrust bearing housing",
                color=(0.64, 0.68, 0.72),
                subsystem="carousel_base",
            )
        )
        contacts.append(ContactRule(ped_n, plinth_n, "mating"))

        # Upper thrust collar pedestal bridged from 4 stationary radial legs above Geneva mechanism
        upper_ped_z0 = geneva_z + 44.0
        upper_ped_h = table_z - 12.0 - upper_ped_z0
        upper_ped_n = "upper_turntable_bearing_hub"
        parts.append(
            PartNode(
                name=upper_ped_n,
                shape=hollow_cylinder_along(upper_ped_h, 88.0, 16.4, axis="z"),
                location=make_location((0.0, 0.0, upper_ped_z0 + upper_ped_h / 2.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Upper slewing bearing support hub beneath rotary deck",
                color=(0.74, 0.78, 0.82),
                subsystem="carousel_base",
            )
        )
        # 3 stationary tripod support struts (at 90, 180, 270 deg — clear of Geneva crank at 0 deg!) tying upper hub to plinth
        for idx, ang in enumerate((90.0, 180.0, 270.0)):
            rad = math.radians(ang)
            sx, sy = 340.0 * math.cos(rad), 340.0 * math.sin(rad)
            leg_h = upper_ped_z0 + 36.0 - plinth_h
            leg_n = f"slewing_support_leg_{idx + 1}"
            parts.append(
                PartNode(
                    name=leg_n,
                    shape=hollow_tube(leg_h, 40.0, 3.0, axis="z"),
                    location=make_location((sx, sy, plinth_h + leg_h / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Stationary slewing-hub support column #{idx + 1}",
                    color=(0.52, 0.56, 0.62),
                    subsystem="carousel_base",
                )
            )
            contacts.append(ContactRule(leg_n, plinth_n, "mating"))
            brace_n = f"slewing_support_arm_{idx + 1}"
            # Span cleanly between hub outer wall (88 mm) and tripod leg inner face (320 mm): [88.4, 319.6]
            bx, by = 204.0 * math.cos(rad), 204.0 * math.sin(rad)
            parts.append(
                PartNode(
                    name=brace_n,
                    shape=box_solid(231.2, 36.0, 32.0),
                    location=make_location((bx, by, upper_ped_z0 + 20.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=ang),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Radial slewing-hub tie arm #{idx + 1}",
                    color=(0.56, 0.62, 0.68),
                    subsystem="carousel_base",
                )
            )
            contacts.append(ContactRule(brace_n, leg_n, "mating"))
            contacts.append(ContactRule(brace_n, upper_ped_n, "mating"))

        # 8 peripheral rotary table thrust support rollers at R = 740 mm (between Geneva drive & outer columns)
        roller_r_orb = 740.0
        roller_wheel_r = 17.0
        roller_ped_h = table_z - plinth_h - (2.0 * roller_wheel_r + 0.6)
        for r_idx in range(8):
            rang = 22.5 + r_idx * 45.0
            rrad = math.radians(rang)
            rx, ry = roller_r_orb * math.cos(rrad), roller_r_orb * math.sin(rrad)
            rped_n = f"rotary_thrust_pedestal_{r_idx + 1}"
            parts.append(
                PartNode(
                    name=rped_n,
                    shape=hollow_tube(roller_ped_h, 34.0, 3.0, axis="z"),
                    location=make_location((rx, ry, plinth_h + 0.2 + roller_ped_h / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Peripheral rotary deck thrust-roller support stanchion #{r_idx + 1}",
                    color=(0.52, 0.56, 0.62),
                    subsystem="carousel_base",
                )
            )
            contacts.append(ContactRule(rped_n, plinth_n, "mating"))
            rwhl_n = f"rotary_thrust_roller_{r_idx + 1}"
            parts.append(
                PartNode(
                    name=rwhl_n,
                    shape=cylinder_along(28.0, roller_wheel_r, axis="x"),
                    location=make_location((rx, ry, table_z - roller_wheel_r - 0.3), rot_axis=(0.0, 0.0, 1.0), rot_deg=rang),
                    category="cots-hardware",
                    material="pom_acetal",
                    description=f"Peripheral POM thrust support caster roller under rotary table #{r_idx + 1}",
                    color=(0.94, 0.62, 0.18),
                    subsystem="carousel_base",
                )
            )
            contacts.append(ContactRule(rwhl_n, rped_n, "mating"))
            contacts.append(ContactRule(rwhl_n, "carousel_rotary_deck", "sliding", min_clearance_mm=0.2))

        # --- 2. Parametric 4-Slot Geneva Wheel + Offset Drive Crank + Locking Crescent Cam ---
        center_shaft_n = "carousel_center_shaft"
        shaft_len = (table_z - 0.2) - (plinth_h + 0.2)
        parts.append(
            PartNode(
                name=center_shaft_n,
                shape=cylinder_along(shaft_len, 16.0, axis="z"),
                location=make_location((0.0, 0.0, plinth_h + 0.2 + shaft_len / 2.0)),
                category="stock",
                material="steel",
                description="32 mm hardened central carousel drive shaft keyed to Geneva wheel",
                moving=True,
                color=(0.72, 0.76, 0.80),
                subsystem="geneva_drive",
            )
        )
        contacts.append(ContactRule(center_shaft_n, ped_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(center_shaft_n, upper_ped_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(center_shaft_n, plinth_n, "mating"))

        wheel_n = "geneva_4slot_wheel"
        wheel_poly = gen.wheel_profile_2d()
        wheel_shape = gen.build_wheel_solid(thickness_mm=18.0, hub_bore_mm=32.5, include_locking_arcs=True)
        parts.append(
            PartNode(
                name=wheel_n,
                shape=wheel_shape,
                location=make_location((0.0, 0.0, geneva_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=wheel_deg),
                category="fabricated-study",
                material="pom_acetal",
                description=f"4-slot Geneva indexing wheel (C={p.geneva_center_distance_mm:.0f} mm, 75% dwell)",
                moving=True,
                color=(0.20, 0.54, 0.78),
                subsystem="geneva_drive",
                dxf_profile_2d=wheel_poly,
                dxf_holes_2d=[(0.0, 0.0, 32.5)],
                dxf_name="m04_geneva_4slot_wheel",
            )
        )
        contacts.append(ContactRule(wheel_n, center_shaft_n, "sliding", min_clearance_mm=0.2))

        # Offset drive motor gearbox housing at (C, 0) seated on plinth
        cx = p.geneva_center_distance_mm
        drv_h = geneva_z - 36.0 - plinth_h
        drv_ped_n = "geneva_drive_motor_housing"
        parts.append(
            PartNode(
                name=drv_ped_n,
                shape=hollow_cylinder_along(drv_h, 48.0, 10.4, axis="z"),
                location=make_location((cx, 0.0, plinth_h + drv_h / 2.0)),
                category="purchased-envelope",
                material="steel",
                description="Offset Geneva drive motor & gearbox housing anchored on plinth",
                color=(0.28, 0.32, 0.38),
                subsystem="geneva_drive",
            )
        )
        contacts.append(ContactRule(drv_ped_n, plinth_n, "mating"))

        drv_flg_n = "geneva_drive_base_flange"
        parts.append(
            PartNode(
                name=drv_flg_n,
                shape=hollow_cylinder_along(14.0, 62.0, 48.3, axis="z"),
                location=make_location((cx, 0.0, plinth_h + 7.2)),
                category="cots-hardware",
                material="steel",
                description="Bolted Geneva gearbox mounting flange ring anchored to base plinth",
                color=(0.44, 0.48, 0.54),
                subsystem="geneva_drive",
            )
        )
        contacts.append(ContactRule(drv_flg_n, plinth_n, "mating"))
        contacts.append(ContactRule(drv_flg_n, drv_ped_n, "sliding", min_clearance_mm=0.2))

        drv_shaft_n = "geneva_drive_crank_shaft"
        drv_sh_len = geneva_z + 10.0 - (plinth_h + 12.0)
        parts.append(
            PartNode(
                name=drv_shaft_n,
                shape=cylinder_along(drv_sh_len, 10.0, axis="z"),
                location=make_location((cx, 0.0, plinth_h + 12.0 + drv_sh_len / 2.0)),
                category="stock",
                material="steel",
                description="20 mm Geneva input crank shaft",
                moving=True,
                color=(0.74, 0.78, 0.82),
                subsystem="geneva_drive",
            )
        )
        contacts.append(ContactRule(drv_shaft_n, drv_ped_n, "sliding", min_clearance_mm=0.2))

        # Rotating crank carrier plate below Geneva wheel (Z = geneva_z - 25 .. geneva_z - 13)
        crank_rot = make_location((cx, 0.0, geneva_z - 19.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=-alpha_deg)
        crank_disc_n = "geneva_drive_crank_arm"
        crank_poly = [
            (-gen.crank_radius - 18.0, -18.0),
            (32.0, -24.0),
            (32.0, 24.0),
            (-gen.crank_radius - 18.0, 18.0),
        ]
        parts.append(
            PartNode(
                name=crank_disc_n,
                shape=extruded_polygon(crank_poly, 12.0, plane="XY", centered=True, holes_2d=[(0.0, 0.0, 20.5)]),
                location=crank_rot,
                category="fabricated-study",
                material="aluminum_6061",
                description="Geneva drive crank carrier arm holding hardened drive pin",
                moving=True,
                color=(0.90, 0.56, 0.20),
                subsystem="geneva_drive",
                dxf_profile_2d=crank_poly,
                dxf_holes_2d=[(0.0, 0.0, 20.5)],
                dxf_name="m04_geneva_crank_arm",
            )
        )
        contacts.append(ContactRule(crank_disc_n, drv_shaft_n, "sliding", min_clearance_mm=0.2))

        # Hardened steel drive pin rising cleanly into Geneva wheel slot (Z = geneva_z - 13 .. geneva_z + 10)
        pin_x, pin_y = gpose["pin_xy_mm"]
        drive_pin_n = "geneva_drive_pin"
        parts.append(
            PartNode(
                name=drive_pin_n,
                shape=cylinder_along(23.0, p.geneva_pin_diameter_mm / 2.0, axis="z"),
                location=make_location((pin_x, pin_y, geneva_z - 1.5)),
                category="stock",
                material="steel",
                description=f"Hardened {p.geneva_pin_diameter_mm:.0f} mm Geneva indexing drive pin",
                moving=True,
                color=(0.86, 0.28, 0.22),
                subsystem="geneva_drive",
            )
        )
        contacts.append(ContactRule(drive_pin_n, crank_disc_n, "mating"))
        contacts.append(ContactRule(drive_pin_n, wheel_n, "sliding", min_clearance_mm=max(0.05, p.geneva_slot_clearance_mm - 0.25)))

        # Crescent locking cam coplanar with Geneva wheel (Z = geneva_z, thickness 15 mm)
        cresc_n = "geneva_locking_crescent"
        cresc_poly = gen.crescent_profile_2d()
        parts.append(
            PartNode(
                name=cresc_n,
                shape=gen.build_crescent_solid(thickness_mm=15.0, shaft_bore_mm=20.5),
                location=make_location((cx, 0.0, geneva_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=-alpha_deg),
                category="printable-study",
                material="pom_acetal",
                description="Crescent dwell-locking cam engaging Geneva wheel concave cutouts across 75% dwell",
                moving=True,
                color=(0.88, 0.44, 0.18),
                subsystem="geneva_drive",
                printable=True,
                dxf_profile_2d=cresc_poly,
                dxf_holes_2d=[(0.0, 0.0, 20.5)],
                dxf_name="m04_geneva_locking_crescent",
            )
        )
        contacts.append(ContactRule(cresc_n, drv_shaft_n, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(cresc_n, crank_disc_n, "mating"))
        contacts.append(ContactRule(cresc_n, wheel_n, "sliding", min_clearance_mm=max(0.1, p.geneva_crescent_clearance_mm - 0.25)))

        # --- 3. Rotating 4-Station Carousel Deck, Central Drum, 4 Pads & Sealed Radial Sanitization Baffles ---
        rot_table = make_location((0.0, 0.0, table_z), rot_axis=(0.0, 0.0, 1.0), rot_deg=table_deg)

        deck_n = "carousel_rotary_deck"
        parts.append(
            PartNode(
                name=deck_n,
                shape=cylinder_along(24.0, table_r, axis="z"),
                location=compose_locations(rot_table, make_location((0.0, 0.0, 12.0))),
                category="fabricated-study",
                material="birch_ply",
                description=f"4-station laminated composite/birch rotating carousel deck (D={p.turntable_diameter_mm:.0f} mm)",
                moving=True,
                color=(0.68, 0.84, 0.94),
                subsystem="carousel_rotor",
            )
        )
        contacts.append(ContactRule(deck_n, center_shaft_n, "mating"))
        contacts.append(ContactRule(deck_n, upper_ped_n, "sliding", min_clearance_mm=0.5))

        drum_h = p.baffle_height_mm + 80.0
        drum_n = "carousel_central_hub_drum"
        parts.append(
            PartNode(
                name=drum_n,
                shape=hollow_cylinder_along(drum_h, 190.0, 174.0, axis="z"),
                location=compose_locations(rot_table, make_location((0.0, 0.0, 24.0 + drum_h / 2.0))),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow central washdown rotary hub column sealing radial sanitization baffles",
                moving=True,
                color=(0.90, 0.92, 0.95),
                subsystem="carousel_rotor",
            )
        )
        contacts.append(ContactRule(drum_n, deck_n, "mating"))

        # 4 isolated station changing cradles (at 0=-Y front, 90=+X right, 180=+Y rear, 270=-X left)
        for st_idx in range(4):
            st_ang = st_idx * 90.0
            st_loc = compose_locations(
                rot_table,
                make_location((0.0, 0.0, 24.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=st_ang),
                make_location((0.0, -p.pad_orbit_radius_mm, 0.0)),
            )
            pad_n = f"station_{st_idx + 1}_changing_pad"
            parts.append(
                PartNode(
                    name=pad_n,
                    shape=rounded_plate(p.pad_length_mm, p.pad_width_mm, 22.0, corner_r_mm=16.0),
                    location=compose_locations(st_loc, make_location((0.0, 0.0, 11.0))),
                    category="elastomer-study",
                    material="pu_foam",
                    description=f"Station {st_idx + 1} contoured washdown changing pad",
                    moving=True,
                    color=(0.94, 0.88, 0.90) if st_idx % 2 == 0 else (0.86, 0.92, 0.96),
                    subsystem="carousel_rotor",
                )
            )
            contacts.append(ContactRule(pad_n, deck_n, "mating"))
            # Twin low contoured side bolsters on each station pad (strictly clear of head/torso Y <= +-123 mm)
            for side, sy in (("in", 1.0), ("out", -1.0)):
                bn = f"station_{st_idx + 1}_bolster_{side}"
                parts.append(
                    PartNode(
                        name=bn,
                        shape=rounded_plate(p.pad_length_mm - 20.0, 36.0, 62.0, corner_r_mm=8.0),
                        location=compose_locations(st_loc, make_location((0.0, sy * (p.pad_width_mm / 2.0 - 18.0), 22.0 + 31.0))),
                        category="elastomer-study",
                        material="pu_foam",
                        description=f"Station {st_idx + 1} side containment bolster ({side})",
                        moving=True,
                        color=(0.76, 0.86, 0.92),
                        subsystem="carousel_rotor",
                    )
                )
                contacts.append(ContactRule(bn, pad_n, "mating"))

        # 4 sealed radial sanitization baffles dividing the 4 quadrants (at 45, 135, 225, 315 deg)
        baf_len = table_r - 190.0 - 24.0
        baf_r_mid = 190.0 + baf_len / 2.0 + 2.0
        for b_idx, bang in enumerate((45.0, 135.0, 225.0, 315.0)):
            bn = f"radial_sanitization_baffle_{b_idx + 1}"
            parts.append(
                PartNode(
                    name=bn,
                    shape=rounded_plate(baf_len, 18.0, p.baffle_height_mm, corner_r_mm=6.0),
                    location=compose_locations(
                        rot_table,
                        make_location((0.0, 0.0, 24.0 + p.baffle_height_mm / 2.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=bang),
                        make_location((baf_r_mid, 0.0, 0.0)),
                    ),
                    category="fabricated-study",
                    material="petg",
                    description=f"Sealed radial quadrant sanitization divider baffle #{b_idx + 1}",
                    moving=True,
                    color=(0.36, 0.78, 0.76),
                    subsystem="carousel_rotor",
                )
            )
            contacts.append(ContactRule(bn, deck_n, "mating"))
            contacts.append(ContactRule(bn, drum_n, "mating"))

        # --- 4. Stationary Outer 4-Post Overhead Ring Frame + Isolated Station Process Heads ---
        col_r = plinth_r - 58.0
        col_h = ring_z - plinth_h
        for c_idx, cang in enumerate((45.0, 135.0, 225.0, 315.0)):
            rad = math.radians(cang)
            cn = f"outer_ring_column_{c_idx + 1}"
            parts.append(
                PartNode(
                    name=cn,
                    shape=cylinder_along(col_h, 24.0, axis="z"),
                    location=make_location((col_r * math.cos(rad), col_r * math.sin(rad), plinth_h + col_h / 2.0)),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Stationary outer overhead ring support column #{c_idx + 1}",
                    color=(0.56, 0.62, 0.68),
                    subsystem="overhead_ring",
                )
            )
            contacts.append(ContactRule(cn, plinth_n, "mating"))

        ring_n = "stationary_overhead_ring"
        parts.append(
            PartNode(
                name=ring_n,
                shape=hollow_cylinder_along(44.0, col_r + 36.0, col_r - 36.0, axis="z"),
                location=make_location((0.0, 0.0, ring_z + 22.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Stationary overhead structural process ring carrying isolated station heads",
                color=(0.64, 0.70, 0.76),
                subsystem="overhead_ring",
            )
        )
        for c_idx in range(4):
            contacts.append(ContactRule(ring_n, f"outer_ring_column_{c_idx + 1}", "mating"))

        # Caregiver operator console on front (-Y) outer rim of plinth (Station 1 Load/Unload)
        con_post_n = "operator_console_post"
        parts.append(
            PartNode(
                name=con_post_n,
                shape=cylinder_along(1020.0, 20.0, axis="z"),
                location=make_location((0.0, -(plinth_r - 45.0), plinth_h + 510.0)),
                category="stock",
                material="aluminum_6061",
                description="Station 1 Load/Unload caregiver operator console mast",
                color=(0.56, 0.62, 0.68),
                subsystem="overhead_ring",
            )
        )
        contacts.append(ContactRule(con_post_n, plinth_n, "mating"))
        con_panel_n = "operator_console_panel"
        parts.append(
            PartNode(
                name=con_panel_n,
                shape=rounded_plate(240.0, 24.0, 160.0, corner_r_mm=12.0),
                location=make_location((0.0, -(plinth_r - 45.0) - 20.2 - 12.0, plinth_h + 1020.0)),
                category="purchased-envelope",
                material="petg",
                description="Station 1 operator status panel envelope (no electronics claimed)",
                color=(0.74, 0.90, 0.94),
                subsystem="overhead_ring",
            )
        )
        contacts.append(ContactRule(con_panel_n, con_post_n, "mating"))

        # Helper to build overhead radial cantilever beam + plunging vertical slide at Stations 2 (+X), 3 (+Y), 4 (-X)
        station_specs = [
            ("st2_peel", 90.0),   # Station 2 (+X): Peel & Seal
            ("st3_clean", 180.0), # Station 3 (+Y): Wash-Wipe-Dry
            ("st4_apply", 270.0), # Station 4 (-X): Pre-Spread Apply
        ]
        for st_prefix, st_ang in station_specs:
            st_frame = make_location((0.0, 0.0, 0.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=st_ang)
            # Radial cantilever arm seated flush UNDER stationary_overhead_ring (Z = ring_z - 42.2 .. ring_z - 0.2)
            # Note: at x = 195 mm, ring outer/inner circle sits at y_ring = -sqrt(col_r^2 - 195^2)
            ring_y_at_195 = math.sqrt(max(100.0, col_r**2 - 195.0**2))
            arm_len = (ring_y_at_195 + 10.0) - (p.pad_orbit_radius_mm - 28.0)
            arm_yc = -(p.pad_orbit_radius_mm - 28.0 + arm_len / 2.0)
            arm_n = f"{st_prefix}_cantilever_arm"
            parts.append(
                PartNode(
                    name=arm_n,
                    shape=hollow_tube(arm_len, 42.0, 3.0, axis="y"),
                    location=compose_locations(st_frame, make_location((195.0, arm_yc, ring_z - 21.2))),
                    category="stock",
                    material="aluminum_6061",
                    description=f"Station cantilever support beam ({st_prefix})",
                    color=(0.56, 0.62, 0.68),
                    subsystem="station_heads",
                )
            )
            contacts.append(ContactRule(arm_n, ring_n, "mating"))

            # Bored vertical slide guide housing seated flush beneath cantilever arm (top at ring_z - 42.4)
            guide_n = f"{st_prefix}_plunge_guide"
            parts.append(
                PartNode(
                    name=guide_n,
                    shape=bored_block(56.0, 56.0, 68.0, 22.5, bore_axis="z"),
                    location=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm, ring_z - 42.4 - 34.0))),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Vertical plunge linear guide housing ({st_prefix})",
                    color=(0.30, 0.36, 0.42),
                    subsystem="station_heads",
                    printable=True,
                )
            )
            contacts.append(ContactRule(guide_n, arm_n, "mating"))

            # Moving vertical plunge rod stays continuously engaged inside guide bore across full stroke
            # (rod top stays at ring_z - 45.0, 2.6 mm below cantilever arm and 65.4 mm inside guide!)
            rod_top_z = ring_z - 45.0
            rod_bot_z = ring_z - 157.0 - plunge
            rod_len = round((rod_top_z - rod_bot_z) * 2.0) / 2.0
            rod_n = f"{st_prefix}_plunge_rod"
            parts.append(
                PartNode(
                    name=rod_n,
                    shape=cylinder_along(rod_len, 11.0, axis="z"),
                    location=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm, rod_bot_z + rod_len / 2.0))),
                    category="stock",
                    material="steel",
                    description=f"22 mm vertical station plunge shaft ({st_prefix}, L={rod_len:.1f} mm)",
                    moving=True,
                    color=(0.74, 0.78, 0.82),
                    subsystem="station_heads",
                )
            )
            contacts.append(ContactRule(rod_n, guide_n, "sliding", min_clearance_mm=0.2))

            bc_z = rod_bot_z - 18.2
            bc_parts, bc_contacts = build_magnetic_breakaway_collar(
                prefix=f"{st_prefix}_breakaway",
                origin=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm, bc_z))),
                outer_radius_mm=30.0,
                moving=True,
            )
            parts.extend(bc_parts)
            contacts.extend(bc_contacts)
            contacts.append(ContactRule(rod_n, f"{st_prefix}_breakaway_upper_flange", "mating"))

            head_z = bc_z - 23.2
            plate_n = f"{st_prefix}_head_plate"
            parts.append(
                PartNode(
                    name=plate_n,
                    shape=rounded_plate(160.0, 150.0, 10.0, corner_r_mm=10.0),
                    location=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm, head_z))),
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"Station breakaway process head carrier ({st_prefix})",
                    moving=True,
                    color=(0.88, 0.90, 0.94),
                    subsystem="station_heads",
                )
            )
            contacts.append(ContactRule(plate_n, f"{st_prefix}_breakaway_lower_seat_collar", "mating"))

            if st_prefix == "st2_peel":
                # Dual compliant side tab-peel fingers facing downward
                for side, sy in (("a", -1.0), ("b", 1.0)):
                    fn = f"st2_peel_finger_{side}"
                    parts.append(
                        PartNode(
                            name=fn,
                            shape=rounded_plate(34.0, 18.0, 56.0, corner_r_mm=6.0),
                            location=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm + sy * 48.0, head_z - 33.0))),
                            category="printable-study",
                            material="silicone_shore30a",
                            description=f"Station 2 compliant tab-peeler gripper finger ({side})",
                            moving=True,
                            color=(0.90, 0.52, 0.24),
                            subsystem="station_heads",
                            printable=True,
                        )
                    )
                    contacts.append(ContactRule(fn, plate_n, "mating"))
            elif st_prefix == "st3_clean":
                # Downward-facing compact continuous wipe-web cassette + warm-mist/air-knife manifold
                w_parts, w_contacts = build_wipe_web_cassette(
                    prefix="st3_wipe",
                    origin=compose_locations(
                        st_frame,
                        make_location((168.0, -p.pad_orbit_radius_mm, head_z - 25.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
                    ),
                    web_width_mm=72.0,
                    compact=True,
                    moving=True,
                )
                parts.extend(w_parts)
                contacts.extend(w_contacts)
                contacts.append(ContactRule("st3_wipe_cassette_housing", plate_n, "mating"))

                wd_parts, wd_contacts = build_wash_dry_manifold(
                    prefix="st3_washdry",
                    origin=compose_locations(
                        st_frame,
                        make_location((255.0, -p.pad_orbit_radius_mm, head_z - 27.5), rot_axis=(1.0, 0.0, 0.0), rot_deg=180.0),
                    ),
                    bar_width_y_mm=74.0,
                    include_mixing_valve=False,
                    moving=True,
                )
                parts.extend(wd_parts)
                contacts.extend(wd_contacts)
                contacts.append(ContactRule("st3_washdry_manifold_bridge", plate_n, "mating"))
            else:
                # Station 4: Dual-mode diaper apply head (indexed_cassette cam press vs standard_tabbed micro-clamps)
                if p.diaper_mode == "indexed_cassette":
                    bar_n = "st4_indexed_cam_presser"
                    parts.append(
                        PartNode(
                            name=bar_n,
                            shape=rounded_plate(118.0, 94.0, 32.0, corner_r_mm=8.0),
                            location=compose_locations(st_frame, make_location((195.0, -p.pad_orbit_radius_mm, head_z - 21.0))),
                            category="printable-study",
                            material="pom_acetal",
                            description="Station 4 single-stroke indexed-cassette wing presser",
                            moving=True,
                            color=(0.24, 0.72, 0.64),
                            subsystem="station_heads",
                            printable=True,
                        )
                    )
                    contacts.append(ContactRule(bar_n, plate_n, "mating"))
                else:
                    for side, sy in (("in", 1.0), ("out", -1.0)):
                        for end, sx in (("a", -1.0), ("b", 1.0)):
                            cn = f"st4_std_tab_clamp_{side}_{end}"
                            parts.append(
                                PartNode(
                                    name=cn,
                                    shape=box_solid(24.0, 18.0, 44.0),
                                    location=compose_locations(
                                        st_frame,
                                        make_location((195.0 + sx * 36.0, -p.pad_orbit_radius_mm + sy * 44.0, head_z - 27.0)),
                                    ),
                                    category="printable-study",
                                    material="silicone_shore30a",
                                    description=f"Station 4 articulated standard-tabbed clamp ({side}_{end})",
                                    moving=True,
                                    color=(0.86, 0.36, 0.44),
                                    subsystem="station_heads",
                                    printable=True,
                                )
                            )
                            contacts.append(ContactRule(cn, plate_n, "mating"))

        # --- 5. External Diaper Supply Tower & Sealed Waste Bin Tied Radially to Circular Plinth ---
        # Radial floor tie plates butt flush (+0.4 mm) outside plinth_floor_ring (R = plinth_r) with ZERO overlap!
        sup_ang = 18.0
        sup_rad = math.radians(sup_ang)
        sup_r = plinth_r + 145.0
        sup_x, sup_y = sup_r * math.cos(sup_rad), sup_r * math.sin(sup_rad)
        sup_tie_len = 270.0
        sup_tie_r = plinth_r + 0.4 + sup_tie_len / 2.0
        sup_tie_n = "supply_tower_plinth_tie"
        parts.append(
            PartNode(
                name=sup_tie_n,
                shape=box_solid(sup_tie_len, 240.0, 16.0),
                location=make_location((sup_tie_r * math.cos(sup_rad), sup_tie_r * math.sin(sup_rad), 8.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=sup_ang),
                category="fabricated-study",
                material="aluminum_6061",
                description="Radial floor baseplate structurally tying external supply tower to carousel plinth",
                color=(0.44, 0.48, 0.54),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(sup_tie_n, plinth_pad_n, "mating"))

        sup_stand_n = "supply_tower_pedestal"
        parts.append(
            PartNode(
                name=sup_stand_n,
                shape=hollow_cabinet_box(210.0, 250.0, 620.0, wall_mm=4.0, corner_r_mm=12.0, open_face="bottom", flange_mm=24.0),
                location=make_location((sup_x, sup_y, 16.2 + 310.0)),
                category="fabricated-study",
                material="aluminum_6061",
                description="Hollow sheet-aluminum commercial carousel diaper supply tower cabinet",
                color=(0.90, 0.92, 0.95),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(sup_stand_n, sup_tie_n, "mating"))

        mag_parts, mag_contacts = build_diaper_magazine(
            prefix="carousel_mag",
            origin=make_location((sup_x, sup_y, 636.4)),
            stack_width_x_mm=195.0,
            stack_depth_y_mm=235.0,
            stack_height_z_mm=260.0,
            diaper_mode=p.diaper_mode,
            moving=False,
        )
        parts.extend(mag_parts)
        contacts.extend(mag_contacts)
        contacts.append(ContactRule("carousel_mag_magazine_housing", sup_stand_n, "mating"))

        # Sealed waste bin pail on right-front radial flank tied flush (+0.4 mm) to plinth
        wst_ang = -18.0
        wst_rad = math.radians(wst_ang)
        wst_r = plinth_r + 145.0
        wst_x, wst_y = wst_r * math.cos(wst_rad), wst_r * math.sin(wst_rad)
        wst_tie_n = "waste_bin_plinth_tie"
        parts.append(
            PartNode(
                name=wst_tie_n,
                shape=box_solid(sup_tie_len, 240.0, 16.0),
                location=make_location((sup_tie_r * math.cos(wst_rad), sup_tie_r * math.sin(wst_rad), 8.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=wst_ang),
                category="fabricated-study",
                material="aluminum_6061",
                description="Radial floor baseplate structurally tying sealed waste bin to carousel plinth",
                color=(0.44, 0.48, 0.54),
                subsystem="supply_and_waste",
            )
        )
        contacts.append(ContactRule(wst_tie_n, plinth_pad_n, "mating"))

        wst_parts, wst_contacts = build_peel_and_waste_bagger(
            prefix="carousel_waste",
            origin=make_location((wst_x, wst_y, 396.2)),
            peel_angle_deg=0.0,
            flap_open_deg=0.0,
            include_bin=True,
            bin_height_mm=380.0,
            moving_rockers=False,
            moving_chute=False,
        )
        parts.extend(wst_parts)
        contacts.extend(wst_contacts)
        contacts.append(ContactRule("carousel_waste_sealed_waste_pail", wst_tie_n, "mating"))

        return AssemblyGraph(
            machine_id=self.machine_id,
            diaper_mode=p.diaper_mode,
            parts=parts,
            intentional_contacts=contacts,
            keepout_zones=self.keepout_zones(p, crank_deg=crank_deg),
            pose=pose,
            metadata={"geneva_pose": gpose, "turntable_deg": round(table_deg, 4)},
        )

    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle:
        assert isinstance(params, M04Params)
        active_dof = 5 if params.diaper_mode == "standard_tabbed" else 4
        ph0 = self.motion_cycle(params)[0]
        nom_graph = self.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
        masses = estimate_assembly_masses(nom_graph, overhead_z_threshold_mm=params.table_height_mm + 46.0)
        return MjSpecBundle(
            machine_id=self.machine_id,
            diaper_mode=params.diaper_mode,
            active_dof=active_dof,
            manual_dof=0,
            joints=[
                {"name": "geneva_crank", "type": "hinge", "axis": [0, 0, 1], "range_deg": [-180.0, 180.0]},
                {"name": "carousel_turntable", "type": "hinge", "axis": [0, 0, 1], "range_deg": [0.0, 360.0]},
                {"name": "st2_peel_plunge", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.station_plunge_mm]},
                {"name": "st3_clean_plunge", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.station_plunge_mm]},
                {"name": "st4_apply_plunge", "type": "slide", "axis": [0, 0, -1], "range_mm": [0.0, params.station_plunge_mm]},
            ],
            actuators=[
                {"name": "geneva_motor", "joint": "geneva_crank", "location": "under_plinth"},
                {"name": "station_head_plunges", "joint": "st3_clean_plunge"},
            ],
            passive_safety_features=[
                "geneva_crescent_cam_75pct_mechanical_dwell_lock",
                "sealed_radial_quadrant_sanitization_baffles",
                "magnetic_breakaway_station_collars",
                "baffle_clearance_retract_interlock_before_index",
            ],
            overhead_moving_mass_kg=masses["overhead_moving_mass_kg"],
            total_estimated_mass_kg=masses["total_estimated_mass_kg"],
        )
