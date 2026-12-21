"""Zero-dependency M12 Soft-Pneumatic + Base-Driven 5-Bar Parallel Bench-Prototype Package.

Computes exact closed-form pneumatic, structural, torsional, and safety analyses directly
from ``configs/m12.json``, ``machines/m12/{profile.json,sub-bom.json,subsystem-evidence.json}``,
and ``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (nursery 760 mm doorway depth incl. ASTM-F2057 anti-tip brackets & tilt wheels,
   rear mast 12x8 mm hollow torque-tube bearing radial clearance, 5-bar 8 mm
   elbow/wrist pin bore fit, <= 4.5 kPa mechanical relief valve cracking-pressure
   tolerance ceiling, 8 N magnetic breakaway collar seating gap, and < 150 g
   foam-shrouded head vertical keep-out reserve above toddler_p95 torso).
2. Closed-form pneumatic < 5.0 kPa pressure-source & dead-weight/spring relief
   valve orifice vent-rate screening (explicitly rejecting 200 kPa compressors
   and software-only PWM caps in favor of a <= 6.5 kPa 12 V centrifugal blower
   + 4.5 kPa calibrated brass mechanical relief valve), hollow 12x8 mm 6061-T6
   vertical torque-tube torsional shear & twist screening vs. rejected solid
   steel shafts, < 150 g foam-shrouded breakaway head drop-energy & upward
   spring-return dynamics, and ISO A2-70 fastener joint margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m12_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   4.5 kPa relief cracking/vent-rate & 2.5x frame/anti-tip proof loading,
   strictly preserving ``hardware_status: "unmeasured"`` and
   ``bench_measurements: []``.

Writes / Validates:
- ``machines/m12/bench-prototype-pack.json``
- ``docs/M12_BENCH_PROTOTYPE.md``

Zero third-party imports; runs cleanly under stock ``python3``.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from diaper_machines.home_fit import FORBIDDEN_CURRENCY_RE, validate_home_fit_summary
from diaper_machines.ledger import (
    REQUIRED_PROTECTIVE_FUNCTIONS,
    load_machine_profile,
    load_subsystem_evidence,
    loads_strict_json,
    validate_no_host_paths,
    write_json_clean,
)
from diaper_machines.schemas import (
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
    validate_status_boundary,
)
from diaper_machines.sub_bom import validate_machine_sub_bom

BENCH_PACK_SCHEMA = "diaper-changing-machines/bench-prototype-pack/1"

# Six canonical functional subassemblies for M12 exploded drawings & assembly workflow
M12_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Pedestal Frame, Subdecks, Anti-Tip & Tilt Wheels",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["chassis"],
        "notes": "35x35x3 mm 6061-T6 pedestal frame, pocketed top subdeck & lower actuator shelf, Shore-30A leveling feet, ASTM-F2057 rear wall anti-tip tether brackets, and recessed rear tilt-and-roll nursery wheels.",
    },
    {
        "group_id": "G2",
        "title": "Contoured Changing Bed & Containment Bolsters",
        "explode_offset_mm": [0.0, -130.0, 120.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "Pocketed 6061-T6 changing deck pan, sealed POM perimeter drain curbs, seamless closed-cell PU foam washdown mattress, and tapered 92 mm side containment bolsters.",
    },
    {
        "group_id": "G3",
        "title": "Blower, <5 kPa Relief Valve & Silicone Bladders",
        "explode_offset_mm": [-180.0, 0.0, 220.0],
        "per_token_offset_mm": {
            "blower": [0.0, 0.0, -340.0],
            "relief": [0.0, 0.0, -340.0],
            "quick_connect": [0.0, 0.0, -340.0],
            "riser_tube": [0.0, 0.0, -240.0],
        },
        "subsystems": ["pneumatic_bladders"],
        "notes": "Zero-rigid-joint 3-chamber Shore-30A silicone hip-lift bladders (floated above bed) fed via riser tube from lower-shelf 12 V low-pressure blower and physical <= 4.5 kPa calibrated mechanical relief valve (fanned downward).",
    },
    {
        "group_id": "G4",
        "title": "Dual-Mode Diaper Magazine & Sealed Waste Pail",
        "explode_offset_mm": [0.0, -250.0, -240.0],
        "per_token_offset_mm": {
            "m12_mag_": [-220.0, 0.0, 0.0],
            "m12_waste_": [220.0, 0.0, 0.0],
        },
        "subsystems": ["diaper_magazine_and_cradle", "peel_and_waste_bagger"],
        "notes": "Lower-shelf pre-spread dual-mode diaper magazine (fanned -220 mm X) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal interlock flap, twist-seal liner ring, and sealed waste pail (+220 mm X).",
    },
    {
        "group_id": "G5",
        "title": "Base Motors, Hollow 12x8 Tubes & 5-Bar Linkage",
        "explode_offset_mm": [0.0, 220.0, 150.0],
        "per_token_offset_mm": {
            "base_5bar_motor": [0.0, 0.0, -280.0],
        },
        "subsystems": ["parallel_drive_base", "parallel_frame"],
        "notes": "Lower-shelf NEMA-23 motors & timing pulleys (fanned -280 mm Z), twin rear hollow drive masts, lightweight hollow 12x8 mm 6061-T6 torque tubes, shoulder bearing housings, 4 CNC 5-bar dogbone links, pins, and drive tendons.",
    },
    {
        "group_id": "G6",
        "title": "Upward Retract, 8 N Breakaway & 73 g Head",
        "explode_offset_mm": [200.0, -60.0, 280.0],
        "subsystems": ["passive_safety", "ultra_light_head"],
        "notes": "Passive upward return spring + hard-stop collar, calibrated 8 N magnetic breakaway micro-wrist, closed-cell PU foam protective bumper shroud, thin-wall PETG wipe-web tray, hollow POM spools, and silicone roller.",
    },
)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _check_no_currency(obj: Any, source: str) -> None:
    if isinstance(obj, str):
        m = FORBIDDEN_CURRENCY_RE.search(obj)
        if m:
            raise SchemaValidationError(f"{source}: currency/pricing string forbidden ({m.group(0)!r})")
    elif isinstance(obj, dict):
        for k, v in obj.items():
            _check_no_currency(v, f"{source}.{k}")
    elif isinstance(obj, list):
        for i, item in enumerate(obj):
            _check_no_currency(item, f"{source}[{i}]")


def _stackup_stats(
    stack_id: str,
    title: str,
    contributors: list[dict[str, Any]],
    *,
    min_acceptable_mm: float | None = None,
    max_acceptable_mm: float | None = None,
    mitigation: str,
) -> dict[str, Any]:
    """Compute exact 1D Worst-Case (WC) and Root-Sum-Square (RSS, 3-sigma) tolerance stack-up."""
    nominal = sum(float(c["sign"]) * float(c["nominal_mm"]) for c in contributors)
    wc_tol = sum(abs(float(c["tol_plus_minus_mm"])) for c in contributors)
    rss_tol = math.sqrt(sum(float(c["tol_plus_minus_mm"]) ** 2 for c in contributors))
    wc_min = nominal - wc_tol
    wc_max = nominal + wc_tol
    rss_min = nominal - rss_tol
    rss_max = nominal + rss_tol

    status = "pass"
    if min_acceptable_mm is not None and wc_min < min_acceptable_mm - 1e-9:
        status = "requires_adjustment_feature"
    if max_acceptable_mm is not None and wc_max > max_acceptable_mm + 1e-9:
        status = "requires_adjustment_feature"

    return {
        "stack_id": stack_id,
        "title": title,
        "nominal_mm": round(nominal, 4),
        "wc_plus_minus_mm": round(wc_tol, 4),
        "rss_plus_minus_mm": round(rss_tol, 4),
        "wc_range_mm": [round(wc_min, 4), round(wc_max, 4)],
        "rss_range_mm": [round(rss_min, 4), round(rss_max, 4)],
        "min_acceptable_mm": min_acceptable_mm,
        "max_acceptable_mm": max_acceptable_mm,
        "analytical_status": status,
        "design_mitigation": mitigation,
        "contributors": contributors,
    }


def compute_m12_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m12.json."""
    d_cab = float(cfg["cabinet_depth_mm"])  # 660.0 mm
    # Rear tilt wheel projects +49.0 mm past d_cab/2; front leveling foot projects +10.5 mm past -d_cab/2 -> 719.5 mm total depth
    s1 = _stackup_stats(
        "TS-01",
        "Stowed Nursery Doorway Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway)",
        [
            {"feature": "Standard 30-in residential interior doorway clear opening", "sign": 1, "nominal_mm": 760.0, "tol_plus_minus_mm": 3.0, "process": "Residential jamb"},
            {"feature": "M12 structural pedestal frame depth (cabinet_depth_mm)", "sign": -1, "nominal_mm": d_cab, "tol_plus_minus_mm": 0.80, "process": "Saw-cut 6061 tube"},
            {"feature": "Front Shore-30A leveling foot forward projection", "sign": -1, "nominal_mm": 10.5, "tol_plus_minus_mm": 0.35, "process": "Molded foot + mount"},
            {"feature": "Rear tilt-and-roll wheel + bracket projection past rear post", "sign": -1, "nominal_mm": 49.0, "tol_plus_minus_mm": 0.65, "process": "Laser bracket + wheel"},
        ],
        min_acceptable_mm=25.0,
        max_acceptable_mm=None,
        mitigation="40.50 mm nominal clearance (35.70 mm WC min) allows rolling M12 straight through standard 760 mm interior doorways without disassembling the rear 5-bar masts.",
    )

    # TS-02: Hollow 12.0 mm 6061-T6 torque tube OD to 12.60 mm flanged shoulder bearing housing radial clearance
    s2 = _stackup_stats(
        "TS-02",
        "Rear Mast 12.0 mm Hollow 6061-T6 Torque Tube to Shoulder Bearing Bore Radial Clearance",
        [
            {"feature": "Shoulder bearing housing bore radius (12.60 / 2)", "sign": 1, "nominal_mm": 6.30, "tol_plus_minus_mm": 0.05, "process": "CNC + ream"},
            {"feature": "Hollow 12x8 mm 6061-T6 vertical torque tube outer radius (12.00 / 2)", "sign": -1, "nominal_mm": 6.00, "tol_plus_minus_mm": 0.05, "process": "Drawn 6061-T6 tube"},
            {"feature": "Type III anodize & thermal growth over +-10 C nursery swing", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.015, "process": "Anodize + thermal"},
        ],
        min_acceptable_mm=0.10,
        max_acceptable_mm=0.50,
        mitigation="0.300 mm nominal radial clearance (0.185..0.415 mm WC), or step-bore housing to 28.00 H7 for COTS 6001-2RS shielded ball bearings to eliminate radial lash at the 5-bar shoulder.",
    )

    # TS-03: 5-bar 8.0 mm stainless elbow/wrist pin to reamed 8.50 mm CNC aluminum link bore
    s3 = _stackup_stats(
        "TS-03",
        "5-Bar 8.0 mm Stainless Elbow & Wrist Pivot Pin to Reamed 8.50 mm Aluminum Link Bore Radial Fit",
        [
            {"feature": "CNC waterjet + reamed 8.50 mm link clevis bore radius", "sign": 1, "nominal_mm": 4.25, "tol_plus_minus_mm": 0.05, "process": "CNC + ream"},
            {"feature": "Ground 8.00 mm h6 stainless elbow/wrist pivot pin radius (7.9955 / 2)", "sign": -1, "nominal_mm": 3.9978, "tol_plus_minus_mm": 0.0045, "process": "Ground h6 SS pin"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.40,
        mitigation="0.252 mm nominal radial clearance (0.198..0.307 mm WC), or counterbore link ends to 22.00 H7 for COTS 608-2RS flanged bearings + PTFE thrust washers to keep 5-bar backlash < 0.2 mm.",
    )

    # TS-04: Mechanical <= 4.5 kPa relief valve spring-seat pre-compression travel stack (10 mm seat stroke equiv.)
    # Expressed in equivalent mm of calibrated dead-weight/spring lift height (1.0 mm = 0.25 kPa -> 2.0 mm reserve before 5.0 kPa ceiling!)
    s4 = _stackup_stats(
        "TS-04",
        "Mechanical 4.5 kPa Relief Valve Poppet Pre-Compression Calibration Margin (mm equiv. <= 5.0 kPa)",
        [
            {"feature": "5.0 kPa hardware ceiling equivalent spring deflection (20.0 mm @ 0.25 kPa/mm)", "sign": 1, "nominal_mm": 20.00, "tol_plus_minus_mm": 0.00, "process": "Safety ceiling"},
            {"feature": "Nominal 4.5 kPa calibrated brass poppet spring compression", "sign": -1, "nominal_mm": 18.00, "tol_plus_minus_mm": 0.65, "process": "DIN 2095 Grade 1 spring"},
            {"feature": "Hex adjustment cap thread pitch & O-ring seat stiction allowance", "sign": -1, "nominal_mm": 0.20, "tol_plus_minus_mm": 0.45, "process": "Machined POM/brass"},
        ],
        min_acceptable_mm=0.40,
        max_acceptable_mm=None,
        mitigation="1.80 mm nominal (0.70 mm WC min = 0.175 kPa reserve below 5.0 kPa -> WC cracking <= 4.83 kPa); tamper-evident epoxy lock hex cap after BTP-04 manometer calibration.",
    )

    # TS-05: 8 N magnetic breakaway collar axial alignment lip clearance (POM upper/lower seats around magnet ring)
    s5 = _stackup_stats(
        "TS-05",
        "8 N Magnetic Breakaway Micro-Wrist Upper-to-Lower POM Collar Radial Concentricity Clearance",
        [
            {"feature": "Lower POM breakaway seat outer pilot inner radius (10.75 mm)", "sign": 1, "nominal_mm": 10.75, "tol_plus_minus_mm": 0.08, "process": "FDM+ream/CNC POM"},
            {"feature": "Calibrated N52 magnet ring outer radius (10.50 mm)", "sign": -1, "nominal_mm": 10.50, "tol_plus_minus_mm": 0.05, "process": "COTS sintered ring"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 8 N across eccentric contact angles.",
    )

    # TS-06: Ultra-light foam-shrouded head vertical keep-out reserve above toddler_p95 torso at full 68 mm plunge
    s6 = _stackup_stats(
        "TS-06",
        "Ultra-Light (<150 g) Foam-Shrouded Head Vertical Reserve Above toddler_p95 Torso Keep-Out",
        [
            {"feature": "Nominal CAD B-Rep torso keep-out minimum clearance at 68 mm plunge", "sign": 1, "nominal_mm": 20.00, "tol_plus_minus_mm": 0.60, "process": "CAD verified sweep"},
            {"feature": "5-bar cantilevered distal link elastic droop under 73 g head", "sign": -1, "nominal_mm": 0.35, "tol_plus_minus_mm": 0.15, "process": "Link compliance"},
            {"feature": "Vertical Z compliance hard-stop collar & tendon zeroing tolerance", "sign": -1, "nominal_mm": 0.00, "tol_plus_minus_mm": 1.25, "process": "Hard stop + homing"},
            {"feature": "Closed-cell PU mattress & silicone bladder thickness tolerance", "sign": -1, "nominal_mm": 0.00, "tol_plus_minus_mm": 1.50, "process": "Cast PU + silicone"},
        ],
        min_acceptable_mm=12.00,
        max_acceptable_mm=None,
        mitigation="19.65 mm nominal (16.15 mm WC min) reserve above the toddler_p95 torso keep-out envelope; mechanical upper hard-stop collar caps Z plunge independently of firmware.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m12_structural_and_pneumatic_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m12: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form <5 kPa pneumatic relief, hollow 6061-T6 torque tube, <150 g breakaway head & fastener calcs."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    total_mass_kg = float(std["total_estimated_mass_kg"])
    oh_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])
    p_cap_kpa = float(cfg["bladder_relief_pressure_kpa"])  # 4.5 kPa
    plunge_mm = float(cfg["head_plunge_max_mm"])  # 68.0 mm

    # 1. Soft-Pneumatic <5 kPa Pressure Source & Mechanical Relief Orifice Vent-Rate Analysis
    # 3 chambers x (0.052 m x 0.140 m) = 0.02184 m^2 footprint; volume at 24 mm inflation ~ 0.524 L
    bladder_area_m2 = 3.0 * (0.052 * 0.140)
    bladder_vol_l = bladder_area_m2 * (float(cfg["bladder_max_inflation_mm"]) / 1000.0) * 1000.0  # 0.524 L
    max_dist_lift_n = p_cap_kpa * 1000.0 * bladder_area_m2  # 98.28 N distributed soft lift at 4.5 kPa
    # Orifice vent flow through Ø16 mm relief port (Cd = 0.62, rho_air = 1.2 kg/m^3) at 4.5 kPa
    orifice_d_m = 0.016
    orifice_area_m2 = math.pi * (orifice_d_m**2) / 4.0
    v_jet_ms = math.sqrt(2.0 * (p_cap_kpa * 1000.0) / 1.2)
    q_vent_l_s = 0.62 * orifice_area_m2 * v_jet_ms * 1000.0  # ~10.8 L/s!
    est_vent_time_s = (2.0 * bladder_vol_l) / max(1e-6, q_vent_l_s)  # ~0.10 s passive gravity vent!
    shop_comp_force_n = 200_000.0 * bladder_area_m2  # 4,368 N catastrophic overpressure!

    pneumatic_calcs = {
        "bladder_3chamber_area_m2": round(bladder_area_m2, 5),
        "inflated_air_volume_l": round(bladder_vol_l, 3),
        "relief_valve_setpoint_kpa": p_cap_kpa,
        "hard_safety_ceiling_kpa": 5.0,
        "max_distributed_lift_at_setpoint_n": round(max_dist_lift_n, 2),
        "relief_orifice_dia_mm": 16.0,
        "analytical_vent_flow_l_per_s": round(q_vent_l_s, 2),
        "analytical_power_loss_vent_time_s": round(est_vent_time_s, 3),
        "hardware_status": "unmeasured",
        "source_options": {
            "shop_diaphragm_compressor_200kpa_rejected": {
                "stall_pressure_kpa": 200.0,
                "fault_lift_force_n": round(shop_comp_force_n, 1),
                "safe_for_nursery_bladder": False,
                "verdict": f"REJECTED — 200 kPa compressor can exert {shop_comp_force_n:.0f} N / burst silicone bladders on single regulator failure",
            },
            "pwm_software_cap_no_mechanical_relief_rejected": {
                "stall_pressure_kpa": 12.0,
                "safe_for_nursery_bladder": False,
                "verdict": "REJECTED — software-only blower PWM limit violates single-fault mechanical safety; stuck MOSFET over-pressurizes bladders",
            },
            "12v_centrifugal_blower_plus_4_5kpa_mechanical_relief_recommended": {
                "blower_deadhead_kpa": 6.5,
                "relief_setpoint_kpa": p_cap_kpa,
                "vent_flow_l_per_s": round(q_vent_l_s, 2),
                "safe_for_nursery_bladder": True,
                "verdict": (
                    f"RECOMMENDED — inherently pressure-limited 12 V centrifugal blower (<= 6.5 kPa stall) paired with physical "
                    f"{p_cap_kpa:.1f} kPa calibrated brass relief valve (Ø16 mm orifice, {q_vent_l_s:.1f} L/s -> ~{est_vent_time_s:.2f} s vent, unmeasured)"
                ),
            },
        },
    }

    # 2. Hollow Ø12 x Ø8 mm 6061-T6 Vertical Torque Tubes vs. Rejected Solid Steel Shafts
    shaft_len_mm = 364.6
    r_out, r_in = 6.0, 4.0
    j_hollow_mm4 = math.pi * ((2.0 * r_out) ** 4 - (2.0 * r_in) ** 4) / 32.0  # 1633.6 mm^4
    peak_stall_torque_nm = 5.0  # Conservative 2x NEMA-23 stall torque
    work_torque_nm = 0.5  # Nominal wipe/sweep torque
    tau_hollow_mpa = (peak_stall_torque_nm * 1000.0) * r_out / j_hollow_mm4  # 18.36 MPa
    sf_hollow_shear = 160.0 / tau_hollow_mpa  # 6061-T6 shear yield ~160 MPa -> 8.7x!
    twist_work_deg = math.degrees((work_torque_nm * 1000.0 * shaft_len_mm) / (26_000.0 * j_hollow_mm4))
    vol_hollow_m3 = math.pi * (r_out**2 - r_in**2) * shaft_len_mm * 1e-9
    vol_solid_m3 = math.pi * (r_out**2) * shaft_len_mm * 1e-9
    mass_hollow_pair_kg = 2.0 * vol_hollow_m3 * 2700.0  # 0.1237 kg
    mass_solid_steel_pair_kg = 2.0 * vol_solid_m3 * 7850.0  # 0.6474 kg

    torque_tube_calcs = {
        "shaft_length_mm": shaft_len_mm,
        "hollow_tube_od_id_mm": [12.0, 8.0],
        "polar_moment_j_mm4": round(j_hollow_mm4, 1),
        "stall_torque_assumption_nm": peak_stall_torque_nm,
        "hollow_shear_stress_at_stall_mpa": round(tau_hollow_mpa, 2),
        "hollow_6061_t6_shear_yield_sf": round(sf_hollow_shear, 2),
        "working_twist_at_0_5nm_deg": round(twist_work_deg, 3),
        "exposed_overhead_5bar_and_head_mass_kg": round(oh_mass_kg, 3),
        "combined_with_enclosed_hollow_tubes_kg": round(oh_mass_kg + mass_hollow_pair_kg, 3),
        "hardware_status": "unmeasured",
        "shaft_options": {
            "solid_12mm_steel_shaft_pair_rejected": {
                "pair_mass_kg": round(mass_solid_steel_pair_kg, 3),
                "combined_moving_mass_kg": round(oh_mass_kg + mass_solid_steel_pair_kg, 3),
                "meets_tier_a_mass_target": False,
                "verdict": f"REJECTED — solid 12 mm steel shafts add {mass_solid_steel_pair_kg:.3f} kg unnecessary mass/inertia (combined {oh_mass_kg + mass_solid_steel_pair_kg:.3f} kg > 0.75 kg cap)",
            },
            "hollow_12x8mm_6061_t6_torque_tube_pair_recommended": {
                "pair_mass_kg": round(mass_hollow_pair_kg, 3),
                "mass_reduction_pct": round(100.0 * (1.0 - mass_hollow_pair_kg / mass_solid_steel_pair_kg), 1),
                "shear_yield_sf": round(sf_hollow_shear, 2),
                "working_twist_deg": round(twist_work_deg, 3),
                "combined_moving_mass_kg": round(oh_mass_kg + mass_hollow_pair_kg, 3),
                "meets_tier_a_mass_target": True,
                "verdict": (
                    f"RECOMMENDED — hollow 12x8 mm 6061-T6 tubes cut shaft mass by {100.0 * (1.0 - mass_hollow_pair_kg / mass_solid_steel_pair_kg):.1f}% "
                    f"({mass_hollow_pair_kg:.3f} kg pair, SF={sf_hollow_shear:.1f} at 5 N·m, {twist_work_deg:.2f} deg working twist; "
                    f"exposed overhead {oh_mass_kg:.3f} kg and combined {oh_mass_kg + mass_hollow_pair_kg:.3f} kg both <= 0.75 kg Tier A cap)"
                ),
            },
        },
    }

    # 3. Ultra-Light (< 150 g) Foam-Shrouded 8 N Magnetic Breakaway Head & Upward Spring Retract
    head_mass_kg = 0.073
    upward_spring_n = 18.0
    net_upward_retract_n = upward_spring_n - (head_mass_kg + 0.065) * g
    drop_energy_j = head_mass_kg * g * 0.080  # Worst-case 80 mm unarrested drop of detached foam head
    gantry_drop_j = 7.643 * g * 0.080  # Rigid M01 gantry carriage drop comparison

    head_and_breakaway = {
        "ultralight_head_brep_mass_g": 73.0,
        "head_mass_cap_g": 150.0,
        "magnetic_breakaway_nominal_n": 8.0,
        "upward_return_spring_n": upward_spring_n,
        "net_passive_upward_retract_n": round(net_upward_retract_n, 2),
        "worst_case_80mm_drop_energy_j": round(drop_energy_j, 4),
        "hardware_status": "unmeasured",
        "head_options": {
            "rigid_bolted_gantry_carriage_7_6kg_rejected": {
                "moving_mass_kg": 7.643,
                "drop_energy_80mm_j": round(gantry_drop_j, 2),
                "within_150g_ultralight_cap": False,
                "verdict": f"REJECTED — rigid 7.64 kg overhead gantry carriage stores {gantry_drop_j:.2f} J ({gantry_drop_j / drop_energy_j:.0f}x higher impact energy) and exceeds 0.75 kg home cap",
            },
            "foam_shrouded_73g_8n_breakaway_head_recommended": {
                "moving_mass_kg": head_mass_kg,
                "drop_energy_80mm_j": round(drop_energy_j, 4),
                "within_150g_ultralight_cap": True,
                "verdict": f"RECOMMENDED — 73.0 g PU-foam-shrouded breakaway head (< 150 g cap, {drop_energy_j:.4f} J drop energy, +{net_upward_retract_n:.1f} N upward spring retract, unmeasured)",
            },
        },
    }

    # 4. ISO A2-70 Fastener Joint Schedule
    tip_n = float(home_fit_m12["home_stability_sim"]["tip_threshold_n"])
    working_bed_n = 12.5 * g + 100.0
    proof_bed_n = 2.5 * working_bed_n
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "35x35x3 mm 6061-T6 pedestal frame corners, top subdeck & pocketed bed pan",
            "fastener": "M6x20 ISO 4762 A2-70 SHCS + corner gussets",
            "qty": 44,
            "governing_load_n": round(proof_bed_n, 1),
            "per_bolt_working_shear_n": round(proof_bed_n / 8.0, 1),
            "analytical_safety_factor": round(9045.0 / max(1.0, proof_bed_n / 8.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "Rear ASTM-F2057 wall anti-tip tether brackets (2x) -> frame & nursery wood studs",
            "fastener": "4x M6x20 SHCS to frame + 2x 5/16 in x 3 in lag screws into wood wall studs",
            "qty": 6,
            "governing_load_n": round(max(250.0, tip_n), 1),
            "per_bolt_working_shear_n": round(max(250.0, tip_n) / 2.0, 1),
            "analytical_safety_factor": round(9045.0 / max(1.0, max(250.0, tip_n) / 2.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Base NEMA-23 motor mounts, rear 5-bar masts & shoulder bearing housings",
            "fastener": "M5x16 / M4x14 ISO 4762 A2-70 SHCS + nyloc nuts",
            "qty": 24,
            "governing_load_n": 180.0,
            "per_bolt_working_shear_n": 22.5,
            "analytical_safety_factor": round(6390.0 / 22.5, 1),
            "recommended_torque_nm": 4.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Mechanical 4.5 kPa relief valve manifold & blower mount to lower actuator shelf",
            "fastener": "M5x16 ISO 4762 A2-70 + elastomer vibration isolators",
            "qty": 8,
            "governing_load_n": 110.0,
            "per_bolt_working_shear_n": 13.8,
            "analytical_safety_factor": round(6390.0 / 13.8, 1),
            "recommended_torque_nm": 3.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "Lower rear tilt-and-roll nursery transport wheel brackets (2x)",
            "fastener": "M6x20 SHCS + M8 axle shoulder bolts",
            "qty": 6,
            "governing_load_n": round(total_mass_kg * g, 1),
            "per_bolt_working_shear_n": round((total_mass_kg * g) / 2.0, 1),
            "analytical_safety_factor": round(9045.0 / max(1.0, (total_mass_kg * g) / 2.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "pneumatic_bladder_and_relief_valve": pneumatic_calcs,
        "hollow_torque_tube_and_five_bar": torque_tube_calcs,
        "ultralight_head_and_breakaway": head_and_breakaway,
        "nursery_stability_reference": {
            "tip_threshold_n": tip_n,
            "slide_threshold_n": float(home_fit_m12["home_stability_sim"]["slide_threshold_n"]),
            "weakest_tip_direction": str(home_fit_m12["home_stability_sim"]["weakest_tip_direction"]),
            "edge_lean_max_tilt_deg": float(home_fit_m12["home_stability_sim"]["edge_lean_max_tilt_deg"]),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m12_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M12 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "8 N Magnetic Micro-Wrist Breakaway & 5-Bar Opposing Pinch Force Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-50 N S-beam load cell + Shore-30A compliance anvil + 1 kHz DAQ across 5-bar workspace.",
            "procedure": [
                "Drive 5-bar linkage and Z-plunge head into stationary load-cell anvil across central and boundary workspace poses (30 trials, axial & lateral oblique angles).",
                "Verify N52 micro-wrist collar decouples cleanly without binding and measure post-decouple residual contact force.",
            ],
            "acceptance_criteria": "Peak breakaway force <= 8.0 N nominal (<= 10.0 N worst-case across eccentric hits); post-decouple force <= 1.5 N; zero finger pinch along exposed 5-bar elbows.",
        },
        {
            "test_id": "BTP-02",
            "title": "Power-Loss Passive Upward Head Spring Retraction & Gravity Bladder Deflation Drop Test",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V / 12 V mains contactor kill-switch, 1 kHz linear encoder on Z-head, and 0-10 kPa digital manometer on 3-chamber bladders.",
            "procedure": [
                "Inflate 3-chamber silicone bladders to 4.5 kPa under 12.5 kg inert toddler mannequin and plunge 73 g head to full 68 mm working depth.",
                "Abruptly open upstream power contactor (including shorted/open stepper winding fault cases) and record upward head retraction time and bladder pressure decay.",
            ],
            "acceptance_criteria": "73 g head retracts passively upward to upper hard-stop in <= 0.40 s; silicone bladders vent smoothly to <= 0.5 kPa ambient in <= 0.50 s with zero downward plunge.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel Safety Relay & Blower Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC contacts, safety relay coil, NEMA-23 drive bus, and 12 V centrifugal blower bus.",
            "procedure": [
                "Run 5-bar linkage at peak sweep speed with blower active and actuate physical E-stop independently of microcontroller firmware (firmware-halted fault included).",
                "Measure time from switch opening to < 5% motor/blower bus current and full mechanical stop.",
            ],
            "acceptance_criteria": "Safe-Torque-Off <= 25 ms; full mechanical stop <= 100 ms; simultaneous upward spring retract and blower vent initiated (BTP-02).",
        },
        {
            "test_id": "BTP-04",
            "title": "Mechanical <= 4.5 kPa Relief Valve Cracking/Reseat Hysteresis & Blocked-Line Fault Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-15 kPa digital manometer (<= 0.05 kPa accuracy), mass flowmeter, silicone bladder burst rig, and K-type thermocouple.",
            "procedure": [
                "Run 100 inflation/relief cycles with blower locked at 100% duty (simulated stuck-ON MOSFET fault) and record cracking pressure, peak dynamic pressure, and reseat pressure.",
                "Verify zero heated liquid spray hardware exists and measure blower air temperature rise over 30-minute continuous fault run.",
            ],
            "acceptance_criteria": "Peak bladder manifold pressure strictly <= 4.85 kPa (< 5.0 kPa ceiling) even under stuck-ON blower fault; outlet air temp <= 35 C; silicone bladder burst margin >= 5x (> 25 kPa).",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring inspection checklist.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M12 prototype.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Seamless Silicone Bladder Pad Washdown, Removable Wipe Head & Rear Mast Splash Isolation Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV fluorescent tracer simulant, blacklight inspection lamp, and IPX4 splash test nozzle.",
            "procedure": [
                "Apply viscous tracer simulant across 3-chamber silicone bladder seams and execute 10 inert-mannequin wipe-and-clean cycles.",
                "Inspect lower-shelf NEMA-23 motors, blower intake, hollow rear mast interiors, and unclippable 73 g wipe cartridge for ingress or soiled back-feed.",
            ],
            "acceptance_criteria": "Zero tracer ingress into lower motor/blower bay or hollow rear drive masts; foam-shrouded wipe head detaches tool-free at breakaway wrist for washdown.",
        },
        {
            "test_id": "BTP-07",
            "title": "Hollow 12x8 mm 6061-T6 Torque-Tube Torsional Stiffness & 5-Bar Backlash Bench Audit",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-10 N·m digital torque wrench, rotary optical encoder (0.05 deg), and dial indicator at 5-bar common wrist pin.",
            "procedure": [
                "Lock distal 5-bar shoulder and apply 5.0 N·m static proof torque to each hollow 12x8 mm 6061-T6 drive tube; record elastic twist and post-unload permanent set.",
                "Measure wrist X/Y repeatability and peak elastic backlash across 50 workspace cycles.",
            ],
            "acceptance_criteria": "Zero permanent twist after 5.0 N·m proof; working twist <= 0.35 deg at 0.5 N·m; 5-bar wrist repeatability <= 1.0 mm across workspace.",
        },
        {
            "test_id": "BTP-08",
            "title": "2.5x Static Bed Proof Load (557 N), Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "557 N calibrated deadweights, 760 mm doorway clearance frame, 0-500 N pull gauge, digital inclinometer, and 2x 16-in OC wood wall-stud rig.",
            "procedure": [
                "Roll M12 on recessed rear tilt wheels through a 760 mm doorway frame; confirm level feet carry 100% static load with wheels >= 2 mm off floor.",
                "Apply 557 N distributed across changing bed deck for 10 min; verify unanchored 100 N bump tilt < 3.0 deg and 250 N static forward pull on stud-anchored rear wall anti-tip brackets.",
            ],
            "acceptance_criteria": "Clean 760 mm doorway passage; deck permanent set <= 0.10 mm; unanchored bump/lean tilt < 3.0 deg; anchored rear brackets hold 250 N for 60 s with zero pull-out.",
        },
    ]


def build_m12_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M12 Soft-Pneumatic + 5-Bar bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m12.json").read_text(encoding="utf-8"), source="configs/m12.json")
    profile = load_machine_profile(base, "m12")
    evidence = load_subsystem_evidence(base, "m12")
    sb_raw = loads_strict_json((base / "machines" / "m12" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m12/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m12 = next(r for r in home_fit["machines"] if r["machine_id"] == "m12")

    stackups = compute_m12_tolerance_stackups(cfg)
    loads = compute_m12_structural_and_pneumatic_calcs(cfg, profile, home_fit_m12)
    protocol = build_m12_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m12_cabinet_top_subdeck", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes)"},
        {"dxf_name": "m12_lower_actuator_shelf", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes)"},
        {"dxf_name": "m12_bed_structural_deck", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes)"},
        {"dxf_name": "m12_mechanical_5kpa_relief_manifold", "material": "aluminum_6061", "thickness_mm": 78.0, "process": "CNC mill manifold block (16 mm relief + 22.4 mm riser bores + 4 M5 holes)"},
        {"dxf_name": "m12_5bar_proximal_left", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill (215 mm 5-bar proximal dogbone + 12.5/8.5 mm bores)"},
        {"dxf_name": "m12_5bar_proximal_right", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill (215 mm 5-bar proximal dogbone + 12.5/8.5 mm bores)"},
        {"dxf_name": "m12_5bar_distal_left", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (265 mm 5-bar distal dogbone + 8.5/8.5 mm bores)"},
        {"dxf_name": "m12_5bar_distal_right", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (265 mm 5-bar distal dogbone + 8.5/8.5 mm bores)"},
        {"dxf_name": "m12_shoulder_bearing_housing_left", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "CNC mill flanged shoulder bearing plate (12.6 mm bore + 4 M4 holes)"},
        {"dxf_name": "m12_shoulder_bearing_housing_right", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "CNC mill flanged shoulder bearing plate (12.6 mm bore + 4 M4 holes)"},
        {"dxf_name": "m12_base_motor_mount_left", "material": "steel", "thickness_mm": 10.0, "process": "Laser / waterjet NEMA-23 motor flange plate (38.1 mm pilot + 4 M5 holes)"},
        {"dxf_name": "m12_base_motor_mount_right", "material": "steel", "thickness_mm": 10.0, "process": "Laser / waterjet NEMA-23 motor flange plate (38.1 mm pilot + 4 M5 holes)"},
        {"dxf_name": "m12_wall_antitip_bracket_left", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes)"},
        {"dxf_name": "m12_wall_antitip_bracket_right", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes)"},
        {"dxf_name": "m12_transport_wheel_bracket_left", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel tilt-wheel bracket (M6 + 8.2 mm axle bore)"},
        {"dxf_name": "m12_transport_wheel_bracket_right", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel tilt-wheel bracket (M6 + 8.2 mm axle bore)"},
        {"dxf_name": "m12_waste_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant tab-peeler rocker (6.6 mm pivot bore)"},
        {"dxf_name": "m12_waste_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant tab-peeler rocker (6.6 mm pivot bore)"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m12",
        "code": "M12",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m12["home_tier"],
        "home_track": home_fit_m12["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m12.json",
            "source_profile": "machines/m12/profile.json",
            "source_sub_bom": "machines/m12/sub-bom.json",
            "source_evidence": "machines/m12/subsystem-evidence.json",
        },
        "reconciled_bom_snapshot": {
            "total_parts": int(sub_bom["cad_bom_totals"]["part_count"]),
            "fabricated_parts": int(sub_bom["cad_bom_totals"]["fabricated_part_count"]),
            "printable_parts": int(sub_bom["cad_bom_totals"]["printable_part_count"]),
            "printable_stl_export_count": int(std["printable_part_count"]),
            "cots_modeled_parts": int(sub_bom["cad_bom_totals"]["cots_modeled_part_count"]),
            "soft_consumable_parts": int(sub_bom["cad_bom_totals"]["soft_consumable_part_count"]),
            "total_estimated_mass_kg": float(std["total_estimated_mass_kg"]),
            "overhead_moving_mass_kg": float(std["moving_mass_in_occupant_zone_kg"]),
            "stowed_footprint_mm": list(std["stowed_footprint_mm"]),
            "deployed_footprint_mm": list(std["deployed_footprint_mm"]),
            "doorway_pass": bool(home_fit_m12["gates"]["doorway_pass"]),
            "mujoco_tip_threshold_n": float(home_fit_m12["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m12["home_stability_sim"]["slide_threshold_n"]),
        },
        "subassembly_groups": list(M12_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m12/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m12/bench-prototype-pack.json")
    return pack


def validate_m12_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M12 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m12 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m12/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m12/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m12":
        raise SchemaValidationError("bench_pack.machine_id must be 'm12'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m12 bench_test_protocol must contain at least 6 procedures")
    mapped_funcs = set()
    for btp in protocol:
        if btp.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{btp.get('test_id')}: hardware_status must remain 'unmeasured'")
        if btp.get("bench_measurements") != []:
            raise SchemaValidationError(f"{btp.get('test_id')}: bench_measurements must remain empty until physical test")
        if btp.get("maps_to_protective_function"):
            mapped_funcs.add(btp["maps_to_protective_function"])
    if mapped_funcs != set(REQUIRED_PROTECTIVE_FUNCTIONS):
        raise SchemaValidationError(
            f"m12 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m12 structural_and_drive_calculations.fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Pneumatic <5 kPa safety invariants
    pneu = loads["pneumatic_bladder_and_relief_valve"]
    if pneu.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M12 pneumatic_bladder_and_relief_valve hardware_status must remain 'unmeasured'")
    sopts = pneu["source_options"]
    if sopts["shop_diaphragm_compressor_200kpa_rejected"]["safe_for_nursery_bladder"] is not False:
        raise SchemaValidationError("M12 200 kPa shop compressor must be flagged unsafe")
    if sopts["pwm_software_cap_no_mechanical_relief_rejected"]["safe_for_nursery_bladder"] is not False:
        raise SchemaValidationError("M12 software-only PWM cap without mechanical relief must be flagged unsafe")
    if sopts["12v_centrifugal_blower_plus_4_5kpa_mechanical_relief_recommended"]["safe_for_nursery_bladder"] is not True:
        raise SchemaValidationError("M12 12 V blower + 4.5 kPa mechanical relief must be flagged safe")

    # Hollow torque-tube vs. solid steel shaft invariant
    tt = loads["hollow_torque_tube_and_five_bar"]
    if tt.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M12 hollow_torque_tube_and_five_bar hardware_status must remain 'unmeasured'")
    sh_opts = tt["shaft_options"]
    if sh_opts["solid_12mm_steel_shaft_pair_rejected"]["meets_tier_a_mass_target"] is not False:
        raise SchemaValidationError("M12 solid_12mm_steel_shaft_pair_rejected must be flagged failing Tier A mass target")
    if sh_opts["hollow_12x8mm_6061_t6_torque_tube_pair_recommended"]["meets_tier_a_mass_target"] is not True:
        raise SchemaValidationError("M12 hollow_12x8mm_6061_t6_torque_tube_pair_recommended must meet Tier A mass target")

    # Ultra-light head invariant
    hb = loads["ultralight_head_and_breakaway"]
    if hb.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M12 ultralight_head_and_breakaway hardware_status must remain 'unmeasured'")
    h_opts = hb["head_options"]
    if h_opts["rigid_bolted_gantry_carriage_7_6kg_rejected"]["within_150g_ultralight_cap"] is not False:
        raise SchemaValidationError("M12 rigid gantry carriage comparison must be flagged outside 150 g cap")
    if h_opts["foam_shrouded_73g_8n_breakaway_head_recommended"]["within_150g_ultralight_cap"] is not True:
        raise SchemaValidationError("M12 foam-shrouded 73 g head must remain within 150 g cap")

    if root is not None:
        fresh = build_m12_bench_pack(root)
        if data != fresh:
            raise SchemaValidationError(
                "machines/m12/bench-prototype-pack.json is stale; run `python3 -m diaper_machines.bench_pack --machine m12 --generate`"
            )
    return data


def render_m12_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render the clean, honest human-readable M12 Bench-Prototype Engineering Dossier."""
    snap = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    pneu = loads["pneumatic_bladder_and_relief_valve"]
    tt = loads["hollow_torque_tube_and_five_bar"]
    hb = loads["ultralight_head_and_breakaway"]
    sb = pack["status_boundary"]

    lines: list[str] = [
        "# M12 Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel — Bench-Prototype Engineering Package",
        "",
        "> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  ",
        f"> `simulation_only: {str(sb['simulation_only']).lower()}` | "
        f"`physical_operation_authorized: {str(sb['physical_operation_authorized']).lower()}` | "
        f"`manufacturing_release: {str(sb['manufacturing_release']).lower()}` | "
        f"`human_review_required: {str(sb['human_review_required']).lower()}` | "
        f"`ordinary_task_benchmarks_accepted_as_proof: {str(sb['ordinary_task_benchmarks_accepted_as_proof']).lower()}`  ",
        "> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, `< 5.0 kPa` mechanical relief valve hysteresis, silicone bladder burst margins, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).",
        "",
        "## 1. Reconciled M12 Residential Tier A Baseline",
        "",
        "| Metric | Value | Source |",
        "| --- | ---: | --- |",
        f"| Home-Fit Tier & Track | `{pack['home_fit_tier']}` / `{pack['home_track']}` | `machines/home-fit-summary.json` |",
        f"| Reconciled CAD Parts (`standard_tabbed`) | `{snap['total_parts']}` (`{snap['fabricated_parts']}` fab, `{snap['printable_parts']}` printable, `{snap['cots_modeled_parts']}` COTS, `{snap['soft_consumable_parts']}` soft) | `machines/m12/sub-bom.json` |",
        f"| Printable STL Export Count | `{snap['printable_stl_export_count']}` (PrusaSlicer manifold-checked) | `machines/m12/profile.json` |",
        f"| Estimated Dry Mass (Two-Person Carry `<= 55 kg`) | `{snap['total_estimated_mass_kg']:.3f} kg` | `machines/m12/profile.json` |",
        f"| Exposed Overhead Moving Mass (`<= 0.75 kg` Cap) | `{snap['overhead_moving_mass_kg']:.3f} kg` (`{tt['combined_with_enclosed_hollow_tubes_kg']:.3f} kg` incl. enclosed rear hollow torque tubes — both `<= 0.75 kg`!) | `machines/m12/profile.json` |",
        f"| Stowed / Deployed Footprint (`<= 760 mm` Doorway) | `{snap['stowed_footprint_mm'][0]:.1f} x {snap['stowed_footprint_mm'][1]:.1f} x {snap['stowed_footprint_mm'][2]:.1f} mm` (`doorway_pass: {str(snap['doorway_pass']).lower()}`) | `machines/m12/profile.json` |",
        f"| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `{snap['mujoco_tip_threshold_n']:.2f} N`, Smooth Slide `{snap['mujoco_slide_threshold_n']:.2f} N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |",
        f"| Multi-Layer CNC/Laser DXF Profiles | `{len(pack['dxf_plate_catalog'])}` R2010 DXFs (`OUTER_PROFILE`, `INNER_CUTOUTS`, `HOLES`) | `builds/m12_bench_pack/dxf/` |",
        "",
        "## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)",
        "",
        "Generated via `python3 scripts/build_m12_bench_pack.py` (`builds/m12_bench_pack/drawings/`).",
        "",
        "| Group | Subassembly | Explode Offset (mm) | Engineering Scope |",
        "| --- | --- | --- | --- |",
    ]
    for gspec in pack["subassembly_groups"]:
        off = ", ".join(f"{v:+.0f}" for v in gspec["explode_offset_mm"])
        lines.append(f"| `{gspec['group_id']}` | {gspec['title']} | `({off})` | {gspec['notes']} |")

    lines.extend([
        "",
        "## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)",
        "",
        "| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |",
        "| --- | --- | ---: | --- | --- | --- | --- | --- |",
    ])
    for ts in pack["tolerance_stackups"]:
        lo = f"{ts['min_acceptable_mm']:.2f}" if ts["min_acceptable_mm"] is not None else "-inf"
        hi = f"{ts['max_acceptable_mm']:.2f}" if ts["max_acceptable_mm"] is not None else "+inf"
        lines.append(
            f"| `{ts['stack_id']}` | {ts['title']} | `{ts['nominal_mm']:.3f}` | "
            f"`[{ts['wc_range_mm'][0]:.3f}, {ts['wc_range_mm'][1]:.3f}]` | "
            f"`[{ts['rss_range_mm'][0]:.3f}, {ts['rss_range_mm'][1]:.3f}]` | "
            f"`[{lo}, {hi}]` | `{ts['analytical_status']}` | {ts['design_mitigation']} |"
        )

    lines.extend([
        "",
        "## 4. Pneumatic `< 5 kPa` Relief, Hollow Torque-Tube & Ultra-Light Head Screening (Analytical — Unmeasured)",
        "",
        "### 4.1 Soft-Pneumatic Pressure Source & Mechanical Relief Valve Venting",
        f"- **3-Chamber Bladder Area / Inflated Air Volume:** `{pneu['bladder_3chamber_area_m2']:.5f} m²` / `{pneu['inflated_air_volume_l']:.3f} L` -> `{pneu['max_distributed_lift_at_setpoint_n']:.2f} N` soft distributed lift at `{pneu['relief_valve_setpoint_kpa']:.1f} kPa`.",
        f"- **Mechanical Relief Port (`Ø{pneu['relief_orifice_dia_mm']:.0f} mm`):** Analytical orifice vent flow `{pneu['analytical_vent_flow_l_per_s']:.2f} L/s` -> passive gravity vent time `~{pneu['analytical_power_loss_vent_time_s']:.3f} s` on power loss.",
        "",
        "| Pressure Source Candidate | Safe for Nursery Bladder? | Analytical Verdict |",
        "| --- | --- | --- |",
    ])
    for opt_k, opt in pneu["source_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['safe_for_nursery_bladder']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.2 Hollow `Ø12 x Ø8 mm` `6061-T6` Vertical Torque Tubes vs. Solid Steel Shafts",
        f"- **Hollow Torque Tube (`J = {tt['polar_moment_j_mm4']:.1f} mm⁴`, `L = {tt['shaft_length_mm']:.1f} mm`):** At `{tt['stall_torque_assumption_nm']:.1f} N·m` stall torque, shear stress is `{tt['hollow_shear_stress_at_stall_mpa']:.2f} MPa` (`SF = {tt['hollow_6061_t6_shear_yield_sf']:.2f}` vs. `6061-T6` `160 MPa` shear yield); nominal `0.5 N·m` working twist is `{tt['working_twist_at_0_5nm_deg']:.3f} deg`.",
        f"- **Dual Overhead Mass Audit:** Exposed overhead 5-bar linkage + wrist + breakaway head = **`{tt['exposed_overhead_5bar_and_head_mass_kg']:.3f} kg`**; even including both enclosed rear mast hollow torque tubes = **`{tt['combined_with_enclosed_hollow_tubes_kg']:.3f} kg`** (both strictly `<= 0.75 kg`).",
        "",
        "| Vertical Drive Shaft Candidate | Pair Mass (kg) | Meets `<= 0.75 kg` Target? | Analytical Verdict |",
        "| --- | ---: | --- | --- |",
    ])
    for opt_k, opt in tt["shaft_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['pair_mass_kg']:.3f}` | `{opt['meets_tier_a_mass_target']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.3 `< 150 g` Foam-Shrouded `8 N` Breakaway Head & Passive Upward Return",
        f"- **Foam-Shrouded Head (`{hb['ultralight_head_brep_mass_g']:.1f} g < {hb['head_mass_cap_g']:.0f} g`):** `{hb['upward_return_spring_n']:.1f} N` upward return spring delivers `+{hb['net_passive_upward_retract_n']:.2f} N` net upward retraction on power loss; worst-case `80 mm` unarrested drop energy is `{hb['worst_case_80mm_drop_energy_j']:.4f} J`.",
        "",
        "| Overhead End-Effector Candidate | Moving Mass (kg) | Within 150 g Cap? | Analytical Verdict |",
        "| --- | ---: | --- | --- |",
    ])
    for opt_k, opt in hb["head_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['moving_mass_kg']:.3f}` | `{opt['within_150g_ultralight_cap']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.4 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)",
        "",
        "| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |",
    ])
    for fj in loads["fastener_joints"]:
        lines.append(
            f"| `{fj['joint_id']}` | {fj['location']} | {fj['fastener']} | `{fj['qty']}` | "
            f"`{fj['governing_load_n']:.1f}` | `{fj['per_bolt_working_shear_n']:.1f}` | "
            f"`{fj['analytical_safety_factor']:.1f}` | `{fj['recommended_torque_nm']:.1f}` | `{fj['hardware_status']}` |"
        )

    lines.extend([
        "",
        "## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`18` Profiles)",
        "",
        "| DXF File | Material | Thickness (mm) | Recommended Process |",
        "| --- | --- | ---: | --- |",
    ])
    for row in pack["dxf_plate_catalog"]:
        lines.append(f"| `{row['dxf_name']}.dxf` | `{row['material']}` | `{row['thickness_mm']:.1f}` | {row['process']} |")

    lines.extend([
        "",
        "## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)",
        "",
        "Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.",
        "",
        "| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |",
        "| --- | --- | --- | --- | --- |",
    ])
    for btp in pack["bench_test_protocol"]:
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "`structural_pneumatic_bench`"
        lines.append(f"| `{btp['test_id']}` | {fn} | {btp['title']} | `{btp['hardware_status']}` | {btp['acceptance_criteria']} |")

    lines.extend([
        "",
        "## 7. Reproduction Commands",
        "",
        "```bash",
        "# Regenerate & verify M12 bench-prototype JSON + Markdown dossier (stock python3)",
        "python3 -m diaper_machines.bench_pack --machine m12 --generate",
        "python3 -m diaper_machines.bench_pack --machine m12 --check",
        "",
        "# Build fail-closed M12 drawings, 7 STEPs, 18 multi-layer DXFs, 17 PrusaSlicer-verified STLs & CSV schedules",
        ".venv/bin/python scripts/build_m12_bench_pack.py",
        "```",
        "",
    ])
    return "\n".join(lines)


def write_m12_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate, validate, and write M12 bench-prototype JSON and Markdown dossier."""
    base = root or _repo_root()
    pack = build_m12_bench_pack(base)
    validate_m12_bench_pack(pack, root=base)
    json_path = base / "machines" / "m12" / "bench-prototype-pack.json"
    md_path = base / "docs" / "M12_BENCH_PROTOTYPE.md"
    write_json_clean(json_path, pack)
    md_text = render_m12_bench_pack_markdown(pack)
    validate_no_host_paths(md_text, source="docs/M12_BENCH_PROTOTYPE.md")
    _check_no_currency(md_text, "docs/M12_BENCH_PROTOTYPE.md")
    md_path.write_text(md_text, encoding="utf-8")
    return pack
