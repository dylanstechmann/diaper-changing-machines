"""Zero-dependency M01 Full Normalized 3-DOF Gantry Bench-Prototype Package.

Computes exact closed-form twin-shaft Euler-Bernoulli bridge deflection, CoreXY
base-motor drive sizing, passive upward Z-mast spring retraction, thermal
gravity-mist screening, and safety analyses directly from ``configs/m01.json``,
``machines/m01/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (760 mm residential doorway Y-depth margin with rear ASTM-F2057 anti-tip
   brackets & left-end tilt wheels, twin 16 mm X-bridge shaft-to-POM bearing
   clearance, CoreXY Y-bridge span parallelism, X-carriage workzone reserve,
   12 N magnetic breakaway pilot concentricity, and Z-plunge toolhead keep-out
   clearance above toddler_p95 torso).
2. Closed-form twin 16 mm hardened steel X-bridge Euler-Bernoulli deflection
   (<= 0.50 mm limit) and bending stress, base-mounted CoreXY NEMA-23 torque
   margin, passive upward spring-return Z-mast screening (rejecting self-locking
   Z leadscrews and heavy overhead gantry motors), honest Tier B overhead moving
   mass accounting (> 0.75 kg Tier A cap), and ISO A2-70 fastener joint margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m01_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   X-bridge deflection/belt endurance and 557 N proof / 760 mm doorway / 250 N
   wall anti-tip pull loading, strictly preserving ``hardware_status: "unmeasured"``
   and ``bench_measurements: []``.

Writes / Validates:
- ``machines/m01/bench-prototype-pack.json``
- ``docs/M01_BENCH_PROTOTYPE.md``

Zero third-party imports; runs cleanly under stock ``python3``.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from diaper_machines.bench_pack_common import (
    REQUIRED_PROTECTIVE_FUNCTIONS,
    SchemaValidationError,
    assemble_bench_pack_payload,
    build_base_bom_snapshot,
    compute_stackup_stats as _stackup_stats,
    finalize_bench_pack_markdown,
    load_pack_inputs,
    render_btp_table_lines,
    render_dxf_table_lines,
    render_fastener_table_lines,
    render_stackup_table_lines,
    render_subassembly_table_lines,
    repo_root as _repo_root,
    validate_bench_pack_common,
    write_bench_pack_files,
)

M01_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Cabinet Frame, Subdecks, Base CoreXY Drives, Anti-Tip & Tilt Wheels",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["cabinet_base"],
        "notes": "35x35x3 mm 6061-T6 cabinet frame, pocketed structural top subdeck & lower motor shelf, base-mounted NEMA-23 CoreXY drives + GT2 pulleys, front doors, Shore-30A feet, rear ASTM-F2057 wall anti-tip brackets, and left-end doorway tilt wheels.",
    },
    {
        "group_id": "G2",
        "title": "Seamless Contoured Changing Bed & Containment Bolsters",
        "explode_offset_mm": [0.0, -140.0, 120.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "Pocketed 6061-T6 bed structural deck pan, sealed perimeter drain curbs, contoured closed-cell PU washdown mattress (900 mm top), and 92 mm tapered side containment bolsters.",
    },
    {
        "group_id": "G3",
        "title": "Left Diaper Magazine & Right Sealed Twist-Bagger Waste Chute",
        "explode_offset_mm": [0.0, 0.0, -180.0],
        "per_token_offset_mm": {
            "side_mag_": [-180.0, 0.0, 0.0],
            "side_waste_": [180.0, 0.0, 0.0],
        },
        "subsystems": ["diaper_magazine_and_cradle", "peel_and_waste_bagger"],
        "notes": "Left cantilevered dual-mode supply magazine on cabinet wall rail (-180 mm X fan) and right floor-grounded sealed waste pail plinth, frame tie bar, peel rockers, odor-seal flap, and drop chute (+180 mm X fan).",
    },
    {
        "group_id": "G4",
        "title": "Overhead Gantry Uprights, Y-Rails, Corner Idlers & Console",
        "explode_offset_mm": [0.0, 140.0, 160.0],
        "subsystems": ["gantry_frame"],
        "notes": "Four 35x35x3 mm 6061-T6 gantry columns, Y-side tie beams, twin 16 mm hardened steel Y-guide shafts with printable PETG end supports, 4 flanged GT2 CoreXY corner idlers, status beacon mast, and caregiver console.",
    },
    {
        "group_id": "G5",
        "title": "Moving X-Y Bridge, Carriage, Spring-Retract Z-Mast & Bellows",
        "explode_offset_mm": [0.0, 0.0, 260.0],
        "subsystems": ["gantry_bridge", "gantry_carriage", "gantry_z_mast", "passive_safety"],
        "notes": "Moving POM Y-trucks, CNC bridge end riser plates, twin 16 mm hardened steel X-bridge shafts, CNC X-carriage plate + bearings, passive upward return spring stop, Z-plunge mast, and 4-pleat pinch-guard accordion bellows.",
    },
    {
        "group_id": "G6",
        "title": "12 N Breakaway Collar, Wipe-Web Cassette, Mist/Air Manifold & Gripper",
        "explode_offset_mm": [140.0, -140.0, 220.0],
        "subsystems": ["toolhead", "wipe_web_cassette", "wash_dry_manifold"],
        "notes": "Calibrated 12 N N52 magnetic breakaway tool collar, CNC 6061-T6 toolhead carrier plate, quick-release compact wipe-web cassette (one-way ratchet), warm-mist/laminar air-knife manifold, and dual-mode tab effector.",
    },
)


def compute_m01_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups from configs/m01.json."""
    d_cab = float(cfg["cabinet_depth_mm"])  # 620.0 mm
    rail_d = float(cfg["bridge_rail_dia_mm"])  # 16.0 mm
    rad_clr = float(cfg["rail_radial_clearance_mm"])  # 0.25 mm
    y_span_x = float(cfg["y_rail_spacing_x_mm"])  # 960.0 mm
    x_max = float(cfg["x_work_max_mm"])  # 270.0 mm
    deck_h = float(cfg["deck_height_mm"])  # 860.0 mm
    gantry_h = float(cfg["gantry_height_mm"])  # 1540.0 mm
    z_plunge = float(cfg["z_plunge_max_mm"])  # 110.0 mm

    # TS-01: Residential doorway Y-depth margin (760 mm doorway vs governing front leveling foot -320.5 mm and rear anti-tip +322.2 mm)
    frame_tube = float(cfg["frame_tube_mm"])  # 35.0 mm
    front_y = (d_cab / 2.0 - frame_tube / 2.0) + 28.0  # 320.5 mm (front leveling foot outer Y)
    rear_y = d_cab / 2.0 + 12.2  # 322.2 mm (rear ASTM-F2057 anti-tip bracket outer Y)
    s1 = _stackup_stats(
        "TS-01",
        "Residential Doorway Y-Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway)",
        [
            {"feature": "Standard 30-in residential interior doorway clear opening", "sign": 1, "nominal_mm": 760.0, "tol_plus_minus_mm": 3.0, "process": "Residential jamb"},
            {"feature": "Front leveling foot outer Y projection (-Y from center)", "sign": -1, "nominal_mm": round(front_y, 2), "tol_plus_minus_mm": 0.85, "process": "Frame + leveling foot"},
            {"feature": "Rear ASTM-F2057 wall anti-tip bracket outer Y projection (+Y)", "sign": -1, "nominal_mm": round(rear_y, 2), "tol_plus_minus_mm": 0.90, "process": "Extrusion + steel bracket"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="117.30 mm nominal doorway clearance (112.55 mm WC min; exact 642.7 mm full B-Rep Y envelope) enables rolling M01 lengthwise on left-end tilt wheels through 760 mm interior doorways.",
    )

    # TS-02: Twin 16 mm hardened steel X-bridge shaft to POM linear bearing radial clearance
    s2 = _stackup_stats(
        "TS-02",
        "Twin 16.0 mm Hardened Steel X-Bridge Shaft to POM Bearing Bore Radial Clearance",
        [
            {"feature": f"POM X-carriage bearing bore radius ({(rail_d + 2.0 * rad_clr) / 2.0:.3f} mm)", "sign": 1, "nominal_mm": round((rail_d + 2.0 * rad_clr) / 2.0, 4), "tol_plus_minus_mm": 0.05, "process": "FDM+ream / CNC POM"},
            {"feature": f"Hardened {rail_d:.1f} mm h6 bridge shaft radius", "sign": -1, "nominal_mm": round((rail_d - 0.006) / 2.0, 4), "tol_plus_minus_mm": 0.0055, "process": "Precision ground h6"},
            {"feature": "POM radial thermal swing over +-10 C nursery range", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.010, "process": "Thermal"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.253 mm nominal radial clearance (0.188..0.319 mm WC), or press-fit COTS LM16UU linear ball bearings into the POM housing for low-friction CoreXY motion.",
    )

    # TS-03: Y-bridge rail parallelism & floating right Y-truck axial compliance across 960 mm span
    s3 = _stackup_stats(
        "TS-03",
        "Overhead Y-Rail Span Parallelism Across 960.0 mm Gantry Uprights (Fixed-Left / Floating-Right)",
        [
            {"feature": "Right Y-truck slotted mounting hole float allowance", "sign": 1, "nominal_mm": 1.60, "tol_plus_minus_mm": 0.15, "process": "CNC end riser plate"},
            {"feature": "Gantry upright X-spacing build tolerance across 960 mm subdeck", "sign": -1, "nominal_mm": 0.40, "tol_plus_minus_mm": 0.35, "process": "Subdeck CNC + 35x35x3 mm frame"},
            {"feature": "Twin X-bridge shaft cut-length variation", "sign": -1, "nominal_mm": 0.25, "tol_plus_minus_mm": 0.20, "process": "Cold-saw + face mill"},
        ],
        min_acceptable_mm=0.20,
        max_acceptable_mm=2.40,
        mitigation="0.95 mm nominal float reserve (0.25..1.65 mm WC); tighten right Y-truck bolts only after sweeping Y-bridge end-to-end so the bridge cannot bind.",
    )

    # TS-04: X-carriage right-end travel reserve inside gantry uprights
    half_span = y_span_x / 2.0 - 45.0  # 435.0 mm
    carriage_half_x = 92.0
    s4 = _stackup_stats(
        "TS-04",
        "X-Carriage Right-End Travel Envelope Reserve Inside Gantry Uprights",
        [
            {"feature": "Clear inner X half-span between gantry bridge end plates", "sign": 1, "nominal_mm": round(half_span, 2), "tol_plus_minus_mm": 0.80, "process": "Gantry frame"},
            {"feature": "Maximum commanded X carriage center (x_work_max_mm)", "sign": -1, "nominal_mm": round(x_max, 2), "tol_plus_minus_mm": 0.50, "process": "Hard stop + home switch"},
            {"feature": "X-carriage + side toolhead half-width", "sign": -1, "nominal_mm": carriage_half_x, "tol_plus_minus_mm": 0.35, "process": "CNC carriage plate"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="73.00 mm nominal reserve (71.35 mm WC min) accommodates physical elastomer end bumpers ahead of the gantry uprights.",
    )

    # TS-05: 12 N Magnetic breakaway collar concentricity clearance (68 mm OD collar)
    s5 = _stackup_stats(
        "TS-05",
        "12 N Z-Mast Magnetic Breakaway Collar Upper-to-Lower Seat Concentricity Clearance",
        [
            {"feature": "Lower POM breakaway seat pilot inner radius (30.25 mm)", "sign": 1, "nominal_mm": 30.25, "tol_plus_minus_mm": 0.08, "process": "CNC/FDM+ream POM"},
            {"feature": "Upper aluminum flange detent spigot radius (30.00 mm)", "sign": -1, "nominal_mm": 30.00, "tol_plus_minus_mm": 0.05, "process": "CNC 6061-T6"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 12 N across oblique X-Y-Z contacts.",
    )

    # TS-06: Vertical Z-plunge toolhead wipe-roller clearance above toddler_p95 torso keep-out at full 110 mm plunge
    cplate_z = gantry_h + 18.0 + 36.0 + 20.0  # 1614.0 mm
    tool_bottom_at_max_z = cplate_z - 5.0 - (220.0 + z_plunge) - 18.0 - 24.5 - 66.22  # 1170.28 mm (wipe silicone roller bottom)
    pad_plus_torso_z = deck_h + 40.0 + 190.0  # 1090.0 mm (toddler_p95 occupant_torso_keepout top)
    s6 = _stackup_stats(
        "TS-06",
        "Full-Plunge Toolhead Wipe-Roller Clearance Above toddler_p95 Torso Envelope (110 mm Mechanical Hard Stop)",
        [
            {"feature": "Wipe-roller lowest tip height at 110 mm mechanical Z hard stop", "sign": 1, "nominal_mm": round(tool_bottom_at_max_z, 2), "tol_plus_minus_mm": 1.60, "process": "Gantry stack + hard stop"},
            {"feature": "Changing pad top (900 mm) + toddler_p95 torso keep-out envelope (+190 mm -> Z=1090 mm)", "sign": -1, "nominal_mm": round(pad_plus_torso_z, 2), "tol_plus_minus_mm": 2.00, "process": "Pad + phantom datum"},
        ],
        min_acceptable_mm=40.0,
        max_acceptable_mm=None,
        mitigation="80.28 mm nominal vertical clearance above toddler_p95 torso datum at mechanical Z hard stop (76.68 mm WC min) while X workzone remains confined to perineal zone [110, 270] mm.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m01_structural_and_drive_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m01: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form twin-shaft bridge deflection, CoreXY base drive, Z-retract & Tier B audit."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    total_mass_kg = float(std["total_estimated_mass_kg"])
    oh_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])

    span_mm = float(cfg["y_rail_spacing_x_mm"]) - 40.0  # 920.0 mm
    rail_d = float(cfg["bridge_rail_dia_mm"])  # 16.0 mm
    e_steel = 200_000.0
    i_twin = 2.0 * math.pi * (rail_d**4) / 64.0
    head_mass_kg = 3.2
    head_load_n = head_mass_kg * g
    delta_mm = (head_load_n * (span_mm**3)) / (48.0 * e_steel * i_twin)
    max_moment_nmm = head_load_n * span_mm / 4.0
    sigma_rail_mpa = max_moment_nmm * (rail_d / 2.0) / i_twin
    sf_rail = 500.0 / max(0.1, sigma_rail_mpa)

    # CoreXY base-mounted NEMA-23 drive torque (28 mm OD pulley -> r = 14 mm)
    accel_ms2 = 1.5
    f_peak_xy = head_mass_kg * accel_ms2 + 18.0  # inertia + belt/bushing drag
    pulley_r_m = 0.014
    req_torque_nm = (f_peak_xy * pulley_r_m) / 0.85
    nema23_hold_nm = 1.26

    # Passive upward Z-mast spring retraction screening (mast + toolhead ~ 3.2 kg -> 31.4 N downward gravity)
    spring_up_n = 72.0  # > 2.2x gravity -> +40.6 N net upward retract force on power cut
    net_up_n = spring_up_n - head_load_n

    bridge_and_corexy = {
        "twin_x_rail_diameter_mm": rail_d,
        "bridge_span_mm": round(span_mm, 1),
        "moving_toolhead_mass_kg": head_mass_kg,
        "euler_bernoulli_deflection_mm": round(delta_mm, 4),
        "deflection_limit_mm": 0.50,
        "rail_bending_stress_mpa": round(sigma_rail_mpa, 2),
        "hardened_shaft_yield_sf": round(sf_rail, 1),
        "corexy_base_motor_peak_force_n": round(f_peak_xy, 2),
        "corexy_required_torque_nm": round(req_torque_nm, 3),
        "nema23_holding_torque_nm": nema23_hold_nm,
        "corexy_torque_safety_factor": round(nema23_hold_nm / max(0.01, req_torque_nm), 2),
        "passive_z_return_spring_force_n": spring_up_n,
        "net_passive_upward_retract_force_n": round(net_up_n, 2),
        "hardware_status": "unmeasured",
        "z_mast_retraction_options": {
            "self_locking_tr8x2_z_screw_rejected": {
                "passive_upward_retract_safe": False,
                "verdict": "REJECTED — self-locking TR8x2 screw jams Z-mast downward over bed on AC mains loss",
            },
            "overhead_carriage_mounted_motors_rejected": {
                "passive_upward_retract_safe": False,
                "verdict": "REJECTED — mounting NEMA-23 motors on the moving X-bridge adds >2.2 kg unnecessary overhead inertia",
            },
            "base_corexy_plus_spring_return_z_mast_recommended": {
                "passive_upward_retract_safe": True,
                "verdict": (
                    f"RECOMMENDED — lower-cabinet CoreXY NEMA-23 drives (SF={nema23_hold_nm / req_torque_nm:.2f}) + "
                    f"backdrivable belt/spring Z-mast delivers +{net_up_n:.1f} N net upward passive retract on STO cut (unmeasured)"
                ),
            },
        },
    }

    # Cabinet frame 35x35x3 mm 6061-T6 557 N proof-load bending + honest Tier B overhead audit
    working_bed_n = 12.5 * g + 100.0
    proof_bed_n = 2.5 * working_bed_n
    outer_t, inner_t = 35.0, 29.0
    i_tube = (outer_t**4 - inner_t**4) / 12.0
    bed_span_mm = float(cfg["cabinet_width_mm"]) - 70.0
    m_proof_per_rail = (proof_bed_n / 2.0) * bed_span_mm / 4.0
    sigma_frame_mpa = m_proof_per_rail * (outer_t / 2.0) / i_tube

    frame_and_tier_audit = {
        "cabinet_tube_section_mm": "35x35x3",
        "proof_load_2_5x_n": round(proof_bed_n, 1),
        "frame_bending_stress_at_proof_mpa": round(sigma_frame_mpa, 2),
        "frame_6061_t6_yield_sf": round(276.0 / max(0.1, sigma_frame_mpa), 1),
        "honest_overhead_moving_mass_kg": round(oh_mass_kg, 3),
        "tier_a_overhead_mass_cap_kg": 0.75,
        "honest_home_fit_tier": str(home_fit_m01["home_tier"]),
        "tier_classification_note": (
            f"Honest Tier B classification: M01 passes the <= 760 mm residential doorway gate ({std['stowed_footprint_mm'][1]:.1f} mm) "
            f"and >= 100 N stability gate, while its overhead moving X-Y gantry bridge + Z-mast ({oh_mass_kg:.3f} kg) "
            f"exceeds the strict 0.75 kg Tier A overhead moving mass ceiling."
        ),
        "hardware_status": "unmeasured",
    }

    tip_n = float(home_fit_m01["home_stability_sim"]["tip_threshold_n"])
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "35x35x3 mm 6061-T6 cabinet base, top subdeck & 4 overhead gantry uprights",
            "fastener": "M6x20 ISO 4762 A2-70 SHCS + corner gussets",
            "qty": 48,
            "governing_load_n": round(proof_bed_n, 1),
            "per_bolt_working_shear_n": round(proof_bed_n / 8.0, 1),
            "analytical_safety_factor": round(9045.0 / max(1.0, proof_bed_n / 8.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "Lower-cabinet CoreXY NEMA-23 drive motor flanges (2x) & corner GT2 idlers (4x)",
            "fastener": "M5x16 ISO 4762 A2-70 SHCS + M8 idler shoulder studs",
            "qty": 12,
            "governing_load_n": 180.0,
            "per_bolt_working_shear_n": 22.5,
            "analytical_safety_factor": round(6400.0 / 22.5, 1),
            "recommended_torque_nm": 5.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "X-bridge end riser plates (2x), 16 mm shaft clamps & X-carriage bearing blocks",
            "fastener": "M6x25 ISO 4762 A2-70 SHCS + nyloc nuts",
            "qty": 16,
            "governing_load_n": 140.0,
            "per_bolt_working_shear_n": 17.5,
            "analytical_safety_factor": round(9045.0 / 17.5, 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Z-mast magnetic breakaway upper flange & toolhead carrier plate",
            "fastener": "M5x14 ISO 4762 A2-70 SHCS + medium threadlocker",
            "qty": 12,
            "governing_load_n": 60.0,
            "per_bolt_working_shear_n": 15.0,
            "analytical_safety_factor": round(6400.0 / 15.0, 1),
            "recommended_torque_nm": 4.2,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "Rear ASTM-F2057 wall anti-tip brackets (2x) & left-end doorway tilt-wheel brackets (2x)",
            "fastener": "8x M6x20 SHCS + 2x 5/16 in x 3 in wood-stud lag screws + 2x M8 wheel axles",
            "qty": 12,
            "governing_load_n": round(max(250.0, total_mass_kg * g), 1),
            "per_bolt_working_shear_n": round(max(250.0, total_mass_kg * g) / 2.0, 1),
            "analytical_safety_factor": round(9045.0 / max(1.0, max(250.0, total_mass_kg * g) / 2.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "bridge_rails_and_corexy_drive": bridge_and_corexy,
        "gantry_frame_and_honest_tier_audit": frame_and_tier_audit,
        "nursery_stability_reference": {
            "tip_threshold_n": tip_n,
            "slide_threshold_n": float(home_fit_m01["home_stability_sim"]["slide_threshold_n"]),
            "weakest_tip_direction": str(home_fit_m01["home_stability_sim"]["weakest_tip_direction"]),
            "edge_lean_max_tilt_deg": float(home_fit_m01["home_stability_sim"]["edge_lean_max_tilt_deg"]),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m01_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M01 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "12 N Magnetic Breakaway Toolhead Collar & Pinch-Guard Accordion Bellows Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-50 N S-beam load cell + Shore-30A compliance anvil + 10 mm articulated finger probe + 1 kHz DAQ.",
            "procedure": [
                "Drive Z-plunge mast into stationary load-cell anvil across X=[110, 270] mm and Y=[-45, +45] mm (30 trials including oblique lateral hits).",
                "Verify N52 magnetic breakaway collar decouples cleanly and check 4-pleat bellows shroud with 10 mm finger probe.",
            ],
            "acceptance_criteria": "Peak breakaway force <= 12.0 N nominal (<= 15.0 N worst-case eccentric); post-decouple residual <= 2.0 N; zero 10 mm finger pinch gap.",
        },
        {
            "test_id": "BTP-02",
            "title": "Power-Loss Upward Spring-Return Z-Mast Retraction Timing Verification",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V mains contactor kill-switch, R3 dual optical timing gate (200 mm vertical span), and inert 12.5 kg mannequin.",
            "procedure": [
                "Lower Z-mast to full 110 mm working plunge above inert mannequin and abruptly open the 24 V motor bus contactor (including shorted motor phase fault).",
                "Record elapsed time until Z-mast passively returns upward to >= 90% home stop travel.",
            ],
            "acceptance_criteria": "Z-mast retracts passively upward away from occupant in <= 0.60 s with zero downward creep or post-cut contact.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel 24 V STO Safety Relay & CoreXY/Z Bus Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC1/NC2 contacts, KSAFE1 force-guided relay coil, and switched 24 V CoreXY/Z bus.",
            "procedure": [
                "Actuate mushroom E-stop mid-sweep while MCU is frozen emitting continuous step pulses.",
                "Measure contact-open to < 5% motor current latency and verify automatic upward Z-mast spring retraction.",
            ],
            "acceptance_criteria": "Electrical STO <= 25 ms completely independent of MCU firmware; single welded relay contact locks out restart.",
        },
        {
            "test_id": "BTP-04",
            "title": "Warm-Mist Gravity Tank, 40 C Bimetallic Thermal Fuse & 38 C Mechanical Mixing Valve Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "R4 inline 0-15 kPa digital manometer, calibrated Type-K nozzle thermocouple, and simulated shorted-ON heater FET fault.",
            "procedure": [
                "Force heater MOSFET shorted-ON with gravity tank full; confirm series 40 C bimetallic thermal cutoff opens upstream of water heater.",
                "Verify mechanical wax thermostatic mixing valve caps warm-mist nozzle temperature <= 38 C and gravity head <= 15 kPa.",
            ],
            "acceptance_criteria": "Outlet mist <= 38.0 C and <= 15.0 kPa under normal and shorted-FET fault; warm air-knife <= 40.0 C.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring inspection checklist.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M01 prototype.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Washdown Bed, Quick-Release Wipe Cassette, Sealed Waste Chute & Lower-Cabinet Splash Isolation",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV fluorescent tracer simulant, blacklight lamp, and IPX4 splash spray nozzle.",
            "procedure": [
                "Run 10 inert-mannequin wipe/mist cycles with tracer simulant and inspect lower-cabinet NEMA-23 CoreXY motors, bed perimeter curbs, and one-way wipe ratchet.",
                "Verify tool-free removal of wipe-web cassette and right-side sealed waste pail.",
            ],
            "acceptance_criteria": "Zero tracer ingress into lower-cabinet CoreXY motor bay; zero soiled wipe back-feed across ratchet pawl.",
        },
        {
            "test_id": "BTP-07",
            "title": "Twin 16 mm X-Bridge Static Deflection & CoreXY Belt Tension / Idler Endurance Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0.01 mm dial indicator at X-bridge mid-span, sonic belt tension meter, and 1,000-cycle unloaded gantry sweep.",
            "procedure": [
                "Measure mid-span deflection of twin 16 mm X-bridge shafts under 3.2 kg toolhead + 12 N vertical probe load.",
                "Verify CoreXY belt tracking and POM bearing temperature/play across 1,000 continuous X-Y sweeps.",
            ],
            "acceptance_criteria": "Measured mid-span deflection <= 0.50 mm; zero belt derailment, bearing binding, or shaft scoring.",
        },
        {
            "test_id": "BTP-08",
            "title": "2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "557 N calibrated deadweights, 760 mm interior doorway frame, 0-500 N pull gauge, digital inclinometer, and 16-in OC stud rig.",
            "procedure": [
                "Tilt M01 onto left-end recessed transport wheels and roll lengthwise straight through a 760 mm interior doorway frame.",
                "Apply 557 N distributed across changing bed for 10 min; verify unanchored 100 N bump tilt < 3.0 deg and 250 N static pull on stud-anchored rear ASTM-F2057 brackets.",
            ],
            "acceptance_criteria": "Clean 760 mm doorway passage (642.7 mm Y depth); deck permanent set <= 0.10 mm; bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s.",
        },
    ]


def build_m01_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M01 Full Normalized 3-DOF Gantry bench-prototype package JSON."""
    base = root or _repo_root()
    cfg, profile, evidence, sub_bom, home_fit_m01 = load_pack_inputs(base, "m01")

    stackups = compute_m01_tolerance_stackups(cfg)
    loads = compute_m01_structural_and_drive_calcs(cfg, profile, home_fit_m01)
    protocol = build_m01_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m01_cabinet_top_subdeck", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 M6 bolt holes)"},
        {"dxf_name": "m01_cabinet_lower_motor_shelf", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "3-axis CNC mill (6 pockets + dual NEMA-23 CoreXY base motor bolt patterns)"},
        {"dxf_name": "m01_cabinet_front_door_left", "material": "aluminum_6061", "thickness_mm": 5.0, "process": "Laser / router front access door panel (left, 4x M5 hinge/latch holes)"},
        {"dxf_name": "m01_cabinet_front_door_right", "material": "aluminum_6061", "thickness_mm": 5.0, "process": "Laser / router front access door panel (right, 4x M5 hinge/latch holes)"},
        {"dxf_name": "m01_bed_structural_deck", "material": "aluminum_6061", "thickness_mm": 16.0, "process": "3-axis CNC mill changing bed pan (844x484x16 mm, 6 weight-relief pockets + 6 M6 mount holes)"},
        {"dxf_name": "m01_side_mag_mount_bracket_front", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "CNC / waterjet left diaper magazine cantilevered bracket (front, 3x M6 holes)"},
        {"dxf_name": "m01_side_mag_mount_bracket_rear", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "CNC / waterjet left diaper magazine cantilevered bracket (rear, 3x M6 holes)"},
        {"dxf_name": "m01_side_waste_floor_plinth", "material": "aluminum_6061", "thickness_mm": 16.0, "process": "Waterjet / CNC right-side waste pail floor plinth (4x M6 anchor holes)"},
        {"dxf_name": "m01_side_waste_frame_tie", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "CNC / laser structural tie bar joining waste plinth to cabinet (2x M6 holes)"},
        {"dxf_name": "m01_operator_console_mount_arm", "material": "aluminum_6061", "thickness_mm": 7.1, "process": "Laser / CNC operator display console mounting bracket (2x M5 holes)"},
        {"dxf_name": "m01_bridge_end_plate_left", "material": "aluminum_6061", "thickness_mm": 24.0, "process": "3-axis CNC mill X-bridge end riser plate (left, twin 16.2 mm shaft bores + 2x M6)"},
        {"dxf_name": "m01_bridge_end_plate_right", "material": "aluminum_6061", "thickness_mm": 24.0, "process": "3-axis CNC mill X-bridge end riser plate (right, twin 16.2 mm shaft bores + 2x M6)"},
        {"dxf_name": "m01_x_carriage_plate", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "3-axis CNC mill X-carriage top plate carrying spring-return Z-mast (4x M5 holes)"},
        {"dxf_name": "m01_toolhead_carrier_plate", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "3-axis CNC mill breakaway multi-function toolhead carrier plate (8x M5 holes)"},
        {"dxf_name": "m01_wall_antitip_bracket_left", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (left, 2x M6 holes)"},
        {"dxf_name": "m01_wall_antitip_bracket_right", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (right, 2x M6 holes)"},
        {"dxf_name": "m01_transport_wheel_bracket_front", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle hole)"},
        {"dxf_name": "m01_transport_wheel_bracket_rear", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle hole)"},
        {"dxf_name": "side_waste_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant waste chute peel rocker (front, 6.6 mm pivot bore)"},
        {"dxf_name": "side_waste_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant waste chute peel rocker (rear, 6.6 mm pivot bore)"},
        {"dxf_name": "th_wipe_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 5.6, "process": "CNC / laser 14-tooth one-way anti-backfeed wipe-web ratchet wheel"},
        {"dxf_name": "th_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 5.2, "process": "CNC / laser anti-reverse wipe-web ratchet pawl"},
    ]

    snapshot = build_base_bom_snapshot(
        profile,
        sub_bom,
        home_fit_m01,
        include_deployed_footprint=True,
        extra={
            "mujoco_tip_threshold_n": float(home_fit_m01["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m01["home_stability_sim"]["slide_threshold_n"]),
        },
    )
    return assemble_bench_pack_payload(
        machine_id="m01",
        code="M01",
        profile=profile,
        home_fit_row=home_fit_m01,
        reconciled_bom_snapshot=snapshot,
        subassembly_groups=M01_SUBASSEMBLY_GROUPS,
        dxf_plate_catalog=dxf_plate_catalog,
        tolerance_stackups=stackups,
        structural_and_drive_calculations=loads,
        bench_test_protocol=protocol,
    )


def _validate_m01_specific(data: dict[str, Any]) -> None:
    loads = data["structural_and_drive_calculations"]
    br = loads["bridge_rails_and_corexy_drive"]
    if br.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M01 bridge_rails_and_corexy_drive hardware_status must remain 'unmeasured'")
    if float(br.get("euler_bernoulli_deflection_mm", 99.0)) > float(br.get("deflection_limit_mm", 0.50)):
        raise SchemaValidationError("M01 twin X-bridge deflection exceeds 0.50 mm analytical limit")
    zopts = br["z_mast_retraction_options"]
    if zopts["self_locking_tr8x2_z_screw_rejected"]["passive_upward_retract_safe"] is not False:
        raise SchemaValidationError("M01 self-locking TR8x2 Z screw must be flagged unsafe")
    if zopts["base_corexy_plus_spring_return_z_mast_recommended"]["passive_upward_retract_safe"] is not True:
        raise SchemaValidationError("M01 base CoreXY + spring-return Z-mast must be flagged safe")

    audit = loads["gantry_frame_and_honest_tier_audit"]
    if audit.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M01 gantry_frame_and_honest_tier_audit hardware_status must remain 'unmeasured'")
    snap_oh = float(data.get("reconciled_bom_snapshot", {}).get("overhead_moving_mass_kg", 0.0))
    audit_oh = float(audit.get("honest_overhead_moving_mass_kg", 0.0))
    if abs(audit_oh - snap_oh) > 0.005:
        raise SchemaValidationError(
            f"M01 honest_overhead_moving_mass_kg ({audit_oh}) diverges from reconciled_bom_snapshot ({snap_oh})"
        )
    if max(audit_oh, snap_oh) > 0.75:
        if data.get("home_fit_tier") == "Tier A" or audit.get("honest_home_fit_tier") == "Tier A":
            raise SchemaValidationError("M01 cannot claim Tier A while overhead moving mass exceeds 0.75 kg")


def validate_m01_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M01 bench-prototype pack schema, honesty invariants, and bridge/retract checks."""
    return validate_bench_pack_common(
        data,
        machine_id="m01",
        root=root,
        builder=build_m01_bench_pack,
        extra_checks=_validate_m01_specific,
    )


def render_m01_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render the clean, honest human-readable M01 Bench-Prototype Engineering Dossier."""
    snap = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    br = loads["bridge_rails_and_corexy_drive"]
    audit = loads["gantry_frame_and_honest_tier_audit"]
    sb = pack["status_boundary"]

    lines: list[str] = [
        "# M01 Full Normalized 3-DOF Gantry Changer — Bench-Prototype Engineering Package",
        "",
        "> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  ",
        f"> `simulation_only: {str(sb['simulation_only']).lower()}` | "
        f"`physical_operation_authorized: {str(sb['physical_operation_authorized']).lower()}` | "
        f"`manufacturing_release: {str(sb['manufacturing_release']).lower()}` | "
        f"`human_review_required: {str(sb['human_review_required']).lower()}` | "
        f"`ordinary_task_benchmarks_accepted_as_proof: {str(sb['ordinary_task_benchmarks_accepted_as_proof']).lower()}`  ",
        "> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, CoreXY belt dynamics, warm-mist thermal limits, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).",
        "",
        "## 1. Reconciled M01 Doorway-Passing Tier B Baseline (10/10 Residential Complete)",
        "",
        "| Metric | Value | Source |",
        "| --- | ---: | --- |",
        f"| Home-Fit Tier & Track | `{pack['home_fit_tier']}` / `{pack['home_track']}` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |",
        f"| Reconciled CAD Parts (`standard_tabbed`) | `{snap['total_parts']}` (`{snap['fabricated_parts']}` fab, `{snap['printable_parts']}` printable, `{snap['cots_modeled_parts']}` COTS, `{snap['soft_consumable_parts']}` soft) | `machines/m01/sub-bom.json` |",
        f"| Printable STL Export Count | `{snap['printable_stl_export_count']}` (PrusaSlicer manifold-checked) | `machines/m01/profile.json` |",
        f"| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `{snap['total_estimated_mass_kg']:.3f} kg` | `machines/m01/profile.json` |",
        f"| Honest Overhead Moving Mass (Bridge + Carriage + Z-Mast) | `{snap['overhead_moving_mass_kg']:.3f} kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m01/profile.json` |",
        f"| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `{snap['stowed_footprint_mm'][0]:.1f} x {snap['stowed_footprint_mm'][1]:.1f} x {snap['stowed_footprint_mm'][2]:.1f} mm` (`doorway_pass: {str(snap['doorway_pass']).lower()}`) | `machines/m01/profile.json` |",
        f"| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `{snap['mujoco_tip_threshold_n']:.2f} N`, Smooth Slide `{snap['mujoco_slide_threshold_n']:.2f} N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |",
        f"| Multi-Layer CNC/Laser DXF Profiles | `{len(pack['dxf_plate_catalog'])}` R2010 DXFs | `builds/m01_bench_pack/dxf/` |",
        "",
        "## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)",
        "",
        "Generated via `uv run --extra cad --extra geom python scripts/build_m01_bench_pack.py` (`builds/m01_bench_pack/drawings/`).",
        "",
        *render_subassembly_table_lines(pack["subassembly_groups"]),
        "",
        "## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)",
        "",
        *render_stackup_table_lines(pack["tolerance_stackups"]),
        "",
        "## 4. Twin X-Bridge Deflection, Base CoreXY Drive & Honest Tier B Audit (Analytical — Unmeasured)",
        "",
        "### 4.1 Twin `16 mm` Hardened Steel Bridge Shafts & Passive Upward Z-Retract Screening",
        f"- **Euler-Bernoulli Bridge Deflection (`{br['bridge_span_mm']:.0f} mm` span, `{br['moving_toolhead_mass_kg']:.1f} kg` carriage):** `{br['euler_bernoulli_deflection_mm']:.4f} mm` (limit `{br['deflection_limit_mm']:.2f} mm`); peak rail bending stress `{br['rail_bending_stress_mpa']:.2f} MPa` (`SF = {br['hardened_shaft_yield_sf']:.1f}x`).",
        f"- **Base-Mounted CoreXY NEMA-23 Sizing:** Peak drive force `{br['corexy_base_motor_peak_force_n']:.1f} N` -> `{br['corexy_required_torque_nm']:.3f} N·m` vs. `{br['nema23_holding_torque_nm']:.2f} N·m` holding torque (`SF = {br['corexy_torque_safety_factor']:.2f}x`); passive upward Z-return spring `{br['passive_z_return_spring_force_n']:.0f} N` yields `+{br['net_passive_upward_retract_force_n']:.1f} N` net upward retract on STO cut.",
        "",
        "| Z-Mast & Drive Architecture | Passive Upward Retract Safe? | Analytical Verdict |",
        "| --- | --- | --- |",
    ]
    for opt_k, opt in br["z_mast_retraction_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['passive_upward_retract_safe']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.2 Cabinet Frame Proof Stress & Honest Tier B Classification",
        f"- **Cabinet Support Beams (`{audit['cabinet_tube_section_mm']} mm` 6061-T6 at `{audit['proof_load_2_5x_n']:.1f} N` `2.5x` Proof):** `{audit['frame_bending_stress_at_proof_mpa']:.2f} MPa` (`SF = {audit['frame_6061_t6_yield_sf']:.1f}x` vs. `276 MPa` yield).",
        f"- **Honest Home-Fit Tier:** {audit['tier_classification_note']}",
        "",
        "### 4.3 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)",
        "",
        *render_fastener_table_lines(loads["fastener_joints"]),
        "",
        f"## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`{len(pack['dxf_plate_catalog'])}` Profiles)",
        "",
        *render_dxf_table_lines(pack["dxf_plate_catalog"]),
        "",
        "## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)",
        "",
        "Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.",
        "",
        *render_btp_table_lines(pack["bench_test_protocol"], default_fn_label="structural_gantry_bench"),
        "",
        "## 7. Reproduction Commands",
        "",
        "```bash",
        "# Regenerate & verify M01 bench-prototype JSON + Markdown dossier (stock python3)",
        "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m01 --generate",
        "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m01 --check",
        "",
        "# Build fail-closed M01 drawings, 7 STEPs, 22 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules",
        "uv run --extra cad --extra geom python scripts/build_m01_bench_pack.py",
        "```",
        "",
    ])
    return finalize_bench_pack_markdown(lines, code="M01")


def write_m01_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate, validate, and write M01 bench-prototype JSON and Markdown dossier."""
    return write_bench_pack_files(
        machine_id="m01",
        code="M01",
        builder=build_m01_bench_pack,
        validator=validate_m01_bench_pack,
        renderer=render_m01_bench_pack_markdown,
        root=root,
    )
