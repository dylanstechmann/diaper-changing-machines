"""Zero-dependency M03 RoboNanny Dual 5-DOF Bench Changer Bench-Prototype Package.

Computes exact closed-form dual-arm workspace separation, SCARA link bending,
backdrivable column-lift retraction, washdown splash-collar clearances, and
safety analyses directly from ``configs/m03.json``,
``machines/m03/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (760 mm residential doorway Y-depth margin with rear ASTM-F2057 anti-tip
   brackets & left-end tilt wheels, dual 5-DOF arm-to-arm anti-collision
   separation envelope, 32 mm Z-column steel mast-to-POM turret bore clearance,
   4.0 mm shoulder/elbow joint seam splash-collar axial running clearance,
   12 N magnetic quick-change wrist & dock pilot clearance, and removable
   under-arm-bay washdown splash tray bilateral bed/flange clearance).
2. Closed-form dual 5-DOF SCARA reach annulus, 6061-T6 Link 1 cantilever
   bending stress, backdrivable TR8x8 column-lift spring-return screening
   (explicitly rejecting self-locking TR8x2 screws and rigid non-breakaway
   wrists), medium-tier washdown upgrade audit (removable drip tray + 4 snap-on
   elastomeric joint splash collars), honest Tier B overhead moving mass
   accounting (> 0.75 kg Tier A cap), and ISO A2-70 fastener joint margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m03_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   3-station magnetic tool-dock repeatability/collar endurance and 557 N proof /
   760 mm doorway / 250 N wall anti-tip pull loading, strictly preserving
   ``hardware_status: "unmeasured"`` and ``bench_measurements: []``.

Writes / Validates:
- ``machines/m03/bench-prototype-pack.json``
- ``docs/M03_BENCH_PROTOTYPE.md``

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

M03_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Bench Cabinet, Countertop, Washdown Drip Tray, Anti-Tip & Tilt Wheels",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["bench_cabinet"],
        "notes": "35x35x3 mm 6061-T6 stationary nursery bench frame, birch-ply countertop & 3 front drawer fascia panels, ribbed lower shelf, removable CNC 6061-T6 under-arm-bay washdown splash tray, rear ASTM-F2057 anti-tip brackets, and left-end doorway tilt wheels.",
    },
    {
        "group_id": "G2",
        "title": "Seamless Contoured Changing Bed & Containment Bolsters",
        "explode_offset_mm": [-120.0, -140.0, 120.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "Pocketed 6061-T6 bed structural deck shifted -85 mm left for dual-arm work bay, sealed perimeter drain curbs, contoured closed-cell PU washdown pad (900 mm top), and 92 mm containment bolsters.",
    },
    {
        "group_id": "G3",
        "title": "Under-Bench Diaper Magazine & Sealed Twist-Bagger Waste Pail",
        "explode_offset_mm": [0.0, -200.0, -230.0],
        "per_token_offset_mm": {
            "bench_mag_": [-160.0, 0.0, 0.0],
            "bench_waste_": [160.0, 0.0, 0.0],
        },
        "subsystems": ["diaper_magazine_and_cradle", "peel_and_waste_bagger"],
        "notes": "Under-bench dual-mode supply magazine (-160 mm X fan) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal flap, and sealed waste pail (+160 mm X fan).",
    },
    {
        "group_id": "G4",
        "title": "Rear Overhead Lighting Arch & 3-Station Magnetic Tool Dock Wall",
        "explode_offset_mm": [160.0, 180.0, 180.0],
        "subsystems": ["overhead_arch", "tool_dock"],
        "notes": "30x30x2.5 mm aluminum rear task-light arch plus flanged right-side magnetic quick-change tool dock wall with 3 POM bay sockets and steel kinematic alignment dowel pins.",
    },
    {
        "group_id": "G5",
        "title": "Front 5-DOF Bench Arm, Column Lift, Splash Collars & Wipe-Web Wrist",
        "explode_offset_mm": [180.0, -180.0, 160.0],
        "subsystems": ["bench_arm_front"],
        "notes": "Front Ø32 mm vertical Z-column, top NEMA-17 lift drive, dual-bore POM turret, DXF-cut 6061-T6 SCARA Link 1 & Link 2, 2 snap-on Shore-30A joint splash collars, 12 N magnetic quick-change breakaway wrist, and wipe-web roller tool.",
    },
    {
        "group_id": "G6",
        "title": "Rear 5-DOF Bench Arm, Column Lift, Splash Collars & Dual-Mode Tab Wrist",
        "explode_offset_mm": [180.0, 180.0, 200.0],
        "subsystems": ["bench_arm_rear"],
        "notes": "Rear Ø32 mm vertical Z-column, top NEMA-17 lift drive, dual-bore POM turret, DXF-cut 6061-T6 SCARA Link 1 & Link 2, 2 snap-on Shore-30A joint splash collars, 12 N magnetic quick-change breakaway wrist, and dual-mode tab effector.",
    },
)


def compute_m03_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups from configs/m03.json."""
    d_cab = float(cfg["cabinet_depth_mm"])  # 660.0 mm
    y_front_srv = abs(float(cfg["front_service_y_mm"]))  # 95.0 mm
    y_rear_srv = abs(float(cfg["rear_service_y_mm"]))  # 95.0 mm
    min_sep_policy = float(cfg["min_arm_separation_mm"])  # 45.0 mm
    arm_base_x = float(cfg["arm_base_x_mm"])  # 455.0 mm
    pad_l = float(cfg["pad_length_mm"])  # 820.0 mm

    # TS-01: Residential doorway Y-depth margin (760 mm doorway vs governing front leveling foot -340.5 mm and rear anti-tip +342.2 mm)
    frame_tube = float(cfg["frame_tube_mm"])  # 35.0 mm
    front_y = (d_cab / 2.0 - frame_tube / 2.0) + 28.0  # 340.5 mm (front leveling foot outer Y, 0.5 mm proud of countertop)
    rear_y = d_cab / 2.0 + 12.2  # 342.2 mm rear ASTM-F2057 anti-tip bracket
    s1 = _stackup_stats(
        "TS-01",
        "Residential Doorway Y-Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway)",
        [
            {"feature": "Standard 30-in residential interior doorway clear opening", "sign": 1, "nominal_mm": 760.0, "tol_plus_minus_mm": 3.0, "process": "Residential jamb"},
            {"feature": "Front leveling foot outer Y projection (-Y from center)", "sign": -1, "nominal_mm": round(front_y, 2), "tol_plus_minus_mm": 0.90, "process": "Frame + leveling foot"},
            {"feature": "Rear ASTM-F2057 wall anti-tip bracket outer projection (+Y)", "sign": -1, "nominal_mm": round(rear_y, 2), "tol_plus_minus_mm": 0.90, "process": "Frame + steel bracket"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="77.30 mm nominal doorway clearance (72.50 mm WC min; exact 682.7 mm full B-Rep Y envelope) allows rolling M03 lengthwise on left-end tilt wheels straight through 760 mm interior doorways.",
    )

    # TS-02: Dual 5-DOF arm-to-arm XY anti-collision separation reserve above 45 mm policy
    nom_sep = y_front_srv + y_rear_srv  # 190.0 mm between coordinated service waypoints
    s2 = _stackup_stats(
        "TS-02",
        "Dual 5-DOF Arm-to-Arm XY Anti-Collision Separation Reserve Above 45.0 mm Minimum Policy",
        [
            {"feature": "Coordinated front-to-rear service waypoint Y separation", "sign": 1, "nominal_mm": round(nom_sep, 2), "tol_plus_minus_mm": 1.20, "process": "Analytic 5-DOF IK"},
            {"feature": "Mandatory anti-collision minimum separation policy", "sign": -1, "nominal_mm": round(min_sep_policy, 2), "tol_plus_minus_mm": 0.0, "process": "Safety policy"},
            {"feature": "Combined dual-arm radial link/toolhead backlash envelope", "sign": -1, "nominal_mm": 4.00, "tol_plus_minus_mm": 1.40, "process": "Bearings + belts"},
        ],
        min_acceptable_mm=40.0,
        max_acceptable_mm=None,
        mitigation="141.00 mm nominal reserve above the 45.0 mm policy floor (138.40 mm WC min) prevents front and rear 5-DOF SCARA arms from colliding during coordinated peel/wipe passes.",
    )

    # TS-03: Vertical Z-column 32.0 mm steel mast to 32.6 mm POM turret bore radial clearance
    s3 = _stackup_stats(
        "TS-03",
        "Vertical Z-Column 32.0 mm Steel Mast to Dual-Bore 32.6 mm POM Turret Radial Clearance",
        [
            {"feature": "POM turret column bore radius (16.30 mm)", "sign": 1, "nominal_mm": 16.30, "tol_plus_minus_mm": 0.06, "process": "CNC / FDM+ream POM"},
            {"feature": "Ground 32.0 mm h6 steel Z-column mast radius", "sign": -1, "nominal_mm": 15.995, "tol_plus_minus_mm": 0.008, "process": "Precision ground h6"},
            {"feature": "POM thermal expansion over +-10 C nursery swing", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.014, "process": "Thermal"},
        ],
        min_acceptable_mm=0.10,
        max_acceptable_mm=0.50,
        mitigation="0.305 mm nominal radial clearance (0.223..0.387 mm WC), or press-fit COTS Ø32 mm ID flanged polymer/bronze sleeve bushings to guarantee low-drag passive upward spring lift.",
    )

    # TS-04: Shoulder/elbow 4.0 mm joint seam axial clearance around 3.2 mm elastomeric splash collar
    s4 = _stackup_stats(
        "TS-04",
        "Shoulder & Elbow 4.0 mm Joint Seam Axial Running Clearance Around 3.2 mm Elastomeric Splash Collar",
        [
            {"feature": "Nominal vertical seam gap between turret/Link 1 or Link 1/Link 2", "sign": 1, "nominal_mm": 4.00, "tol_plus_minus_mm": 0.18, "process": "Machined step pins"},
            {"feature": "Snap-on Shore-30A elastomeric joint splash collar height", "sign": -1, "nominal_mm": 3.20, "tol_plus_minus_mm": 0.16, "process": "Printed/cast TPU/silicone"},
        ],
        min_acceptable_mm=0.15,
        max_acceptable_mm=1.40,
        mitigation="0.80 mm total nominal axial play (0.40 mm/side; 0.46..1.14 mm WC) shields shoulder/elbow bearing seams from washdown spray without adding rotational drag.",
    )

    # TS-05: 12 N Magnetic quick-change breakaway wrist collar pilot clearance (44 mm OD)
    s5 = _stackup_stats(
        "TS-05",
        "12 N Quick-Change Magnetic Breakaway Wrist Upper-to-Lower Seat Concentricity Clearance",
        [
            {"feature": "Lower POM quick-change seat pilot inner radius (18.25 mm)", "sign": 1, "nominal_mm": 18.25, "tol_plus_minus_mm": 0.07, "process": "CNC/FDM+ream POM"},
            {"feature": "Upper aluminum wrist flange spigot radius (18.00 mm)", "sign": -1, "nominal_mm": 18.00, "tol_plus_minus_mm": 0.05, "process": "CNC 6061-T6"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.250 mm nominal radial clearance (0.13..0.37 mm WC) allows crisp magnetic redocking at the 3-station dock wall and snag-free <= 12 N decouple on impact.",
    )

    # TS-06: Removable CNC under-arm-bay washdown splash tray (90 mm wide at X=400 mm) bilateral clearance to bed (+337 mm) and column flanges (+463 mm)
    bed_right_x = -85.0 + (pad_l + 24.0) / 2.0  # +337.0 mm (actual build_changing_bed deck width pad+24)
    flange_left_x = arm_base_x + 36.0 - 28.0  # +463.0 mm
    s6 = _stackup_stats(
        "TS-06",
        "Removable 90.0 mm CNC Under-Arm-Bay Washdown Splash Tray Total Bilateral Clearance (Bed to Column Flanges)",
        [
            {"feature": "Clear countertop strip between bed deck (+337 mm) and column flanges (+463 mm)", "sign": 1, "nominal_mm": round(flange_left_x - bed_right_x, 2), "tol_plus_minus_mm": 0.90, "process": "Countertop CNC"},
            {"feature": "Removable 6061-T6 under-arm-bay washdown splash tray X width", "sign": -1, "nominal_mm": 90.0, "tol_plus_minus_mm": 0.25, "process": "CNC 6061-T6"},
        ],
        min_acceptable_mm=12.0,
        max_acceptable_mm=None,
        mitigation="36.00 mm total nominal bilateral gap (symmetric 18.0 mm per side at X=400 mm; 34.85 mm WC min) allows effortless tool-free lift-out cleaning of the washdown drip tray between changes.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m03_structural_and_arm_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m03: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form dual 5-DOF SCARA reach/bending, column lift backdrivability & Tier B audit."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    total_mass_kg = float(std["total_estimated_mass_kg"])
    oh_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])

    l1 = float(cfg["arm_link1_mm"])  # 225.0 mm
    l2 = float(cfg["arm_link2_mm"])  # 205.0 mm
    r_min = abs(l1 - l2) + 12.0  # 32.0 mm
    r_max = l1 + l2 - 8.0  # 422.0 mm

    # Link 1 6061-T6 vertical cantilever bending stress (28 mm nominal web x 12 mm height, 12 N vertical hit + 0.65 kg outer link/tool at 360 mm)
    b_w, h_t = 28.0, 12.0
    ix_l1 = b_w * (h_t**3) / 12.0  # 4,032 mm^4
    f_tip = 12.0 + 0.65 * g  # 18.38 N
    m_l1_nmm = f_tip * 360.0  # 6,615 N·mm
    sigma_l1_mpa = m_l1_nmm * (h_t / 2.0) / ix_l1  # ~9.84 MPa!
    sf_l1 = 276.0 / max(0.1, sigma_l1_mpa)

    # Backdrivable TR8x8 column lift leadscrew vs self-locking TR8x2
    lead_mm = 8.0
    pitch_d = 7.0
    tan_lam = lead_mm / (math.pi * pitch_d)  # 0.3638 > mu=0.14 (POM nut) -> backdrivable!
    mu_pom = 0.14
    arm_mass_each_kg = 0.68
    spring_up_n = 26.0
    net_up_n = spring_up_n - arm_mass_each_kg * g

    arm_and_drive = {
        "arm_count": 2,
        "dof_per_arm": 5,
        "reach_annulus_mm": [round(r_min, 1), round(r_max, 1)],
        "link1_bending_stress_mpa": round(sigma_l1_mpa, 2),
        "link1_6061_t6_yield_sf": round(sf_l1, 1),
        "column_tr8x8_tan_lambda": round(tan_lam, 4),
        "pom_nut_assumed_mu": mu_pom,
        "passive_column_spring_up_n": spring_up_n,
        "net_passive_upward_retract_per_arm_n": round(net_up_n, 2),
        "hardware_status": "unmeasured",
        "column_lift_and_wrist_options": {
            "self_locking_tr8x2_column_screw_rejected": {
                "passive_upward_retract_safe": False,
                "verdict": "REJECTED — single-start TR8x2 screw is self-locking and stalls both 5-DOF arms over the changing pad on AC power loss",
            },
            "rigid_bolted_tool_no_breakaway_rejected": {
                "passive_upward_retract_safe": False,
                "verdict": "REJECTED — removing the 12 N magnetic quick-change wrist collar allows rigid SCARA contact spikes on motor stall",
            },
            "backdrivable_tr8x8_plus_upward_spring_and_12n_magnetic_dock_recommended": {
                "passive_upward_retract_safe": True,
                "verdict": (
                    f"RECOMMENDED — 4-start TR8x8 leadscrew (tan(lambda)={tan_lam:.3f} > mu={mu_pom}) + upward return spring "
                    f"(+{net_up_n:.1f} N net lift/arm) + 12 N magnetic quick-change wrists guarantee passive upward clear on STO cut (unmeasured)"
                ),
            },
        },
    }

    # Washdown medium-tier upgrade + honest Tier B audit
    working_bed_n = 12.5 * g + 100.0
    proof_bed_n = 2.5 * working_bed_n
    washdown_and_tier_audit = {
        "washdown_tier": str(profile["safety_architecture"]["washdown_and_cassette_modularity"]["tier"]),
        "washdown_upgrade_hardware": [
            "Removable CNC 6061-T6 under-arm-bay washdown splash tray (90 x 510 x 6 mm, m03_arm_bay_washdown_tray.dxf)",
            "4x printable snap-on Shore-30A elastomeric joint splash collars covering front/rear shoulder and elbow pivot seams",
        ],
        "proof_load_2_5x_n": round(proof_bed_n, 1),
        "honest_overhead_moving_mass_kg": round(oh_mass_kg, 3),
        "tier_a_overhead_mass_cap_kg": 0.75,
        "honest_home_fit_tier": str(home_fit_m03["home_tier"]),
        "tier_classification_note": (
            f"Honest Tier B classification: M03 passes the <= 760 mm residential doorway gate ({std['stowed_footprint_mm'][1]:.1f} mm), "
            f">= 100 N stability gate, and medium washdown tier, while its twin articulated 5-DOF bench arms ({oh_mass_kg:.3f} kg) "
            f"exceed the strict 0.75 kg Tier A overhead moving mass cap."
        ),
        "hardware_status": "unmeasured",
    }

    tip_n = float(home_fit_m03["home_stability_sim"]["tip_threshold_n"])
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "35x35x3 mm 6061-T6 bench cabinet frame, birch countertop & pocketed bed pan",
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
            "location": "Twin Ø32 mm Z-column base flanges (2x) & top NEMA-17 lift-motor caps (2x)",
            "fastener": "M6x20 SHCS (flanges) + M3x10 SHCS (NEMA-17 caps)",
            "qty": 16,
            "governing_load_n": 220.0,
            "per_bolt_working_shear_n": 27.5,
            "analytical_safety_factor": round(9045.0 / 27.5, 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Front & rear SCARA shoulder/elbow pivot pins, 608-2RS retainers & wrist adapter discs",
            "fastener": "M5 shoulder lock screws + hardened steel dowel pins",
            "qty": 12,
            "governing_load_n": 90.0,
            "per_bolt_working_shear_n": 15.0,
            "analytical_safety_factor": round(6400.0 / 15.0, 1),
            "recommended_torque_nm": 4.2,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Right-side 3-station magnetic tool dock wall & rear overhead task-light arch",
            "fastener": "M6x20 ISO 4762 A2-70 SHCS + flanged locknuts",
            "qty": 12,
            "governing_load_n": 120.0,
            "per_bolt_working_shear_n": 20.0,
            "analytical_safety_factor": round(9045.0 / 20.0, 1),
            "recommended_torque_nm": 6.5,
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
        "dual_5dof_arm_kinematics_and_drive": arm_and_drive,
        "washdown_upgrade_and_honest_tier_audit": washdown_and_tier_audit,
        "nursery_stability_reference": {
            "tip_threshold_n": tip_n,
            "slide_threshold_n": float(home_fit_m03["home_stability_sim"]["slide_threshold_n"]),
            "weakest_tip_direction": str(home_fit_m03["home_stability_sim"]["weakest_tip_direction"]),
            "edge_lean_max_tilt_deg": float(home_fit_m03["home_stability_sim"]["edge_lean_max_tilt_deg"]),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m03_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M03 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "Dual 12 N Magnetic Quick-Change Breakaway Wrists & SCARA Pinch Force Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-50 N S-beam load cell + Shore-30A compliance anvil + 1 kHz DAQ across front and rear arm trajectories.",
            "procedure": [
                "Drive both front wipe-web wrist and rear tab-effector wrist into stationary load-cell anvil across vertical and lateral approaches (30 trials/arm).",
                "Verify both 12 N N52 magnetic quick-change collars decouple cleanly and record post-decouple residual load.",
            ],
            "acceptance_criteria": "Peak breakaway force <= 12.0 N nominal (<= 15.0 N eccentric worst-case); post-decouple residual <= 2.0 N on both arms.",
        },
        {
            "test_id": "BTP-02",
            "title": "Power-Loss Passive Upward Twin Z-Column Spring Retraction Timing",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V mains contactor kill-switch, R3 dual optical timing gate, and inert 12.5 kg mannequin.",
            "procedure": [
                "Position both 5-DOF arms at lowest working height (Z = 1,175 mm) over inert mannequin and abruptly cut 24 V bus power (including shorted phase fault).",
                "Record passive upward retraction time across both backdrivable TR8x8 Z-columns.",
            ],
            "acceptance_criteria": "Both front and rear Z-columns passively retract upward >= 90% travel in <= 0.65 s with zero downward fall onto pad.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel 24 V STO Safety Relay & Dual-Arm Drive Bus Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC1/NC2 contacts, KSAFE1 relay coil, and switched 24 V front/rear arm bus.",
            "procedure": [
                "Press physical mushroom E-stop mid-coordinated-sweep while MCU is locked emitting continuous step pulses.",
                "Measure switch-open to < 5% motor current latency across both arm drive buses.",
            ],
            "acceptance_criteria": "Electrical STO <= 25 ms completely independent of firmware; single welded relay contact prevents restart.",
        },
        {
            "test_id": "BTP-04",
            "title": "Zero-Heater / Non-Pressurized Damp Wipe Confirmation & Column Motor Thermal Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM audit + Type-K thermocouple on twin top-mounted NEMA-17 column motors after 30-min duty cycle.",
            "procedure": [
                "Confirm zero heated water reservoirs or pressurized fluid nozzles exist on M03.",
                "Measure accessible column motor and arm joint surface temperatures after 30 min of continuous cycling.",
            ],
            "acceptance_criteria": "Confirmed zero scald/pressurized-spray paths; accessible touch surfaces <= 40.0 C.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring inspection checklist.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M03 prototype.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Medium-Tier Washdown Audit: Removable Drip Tray, 4 Joint Splash Collars & Sealed Waste Pail",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV fluorescent tracer simulant, blacklight inspection lamp, and IPX4 splash nozzle.",
            "procedure": [
                "Run 10 inert-mannequin dual-arm cycles with tracer simulant and inspect all 4 snap-on elastomeric joint splash collars, bearing bores, and CNC under-arm-bay washdown tray.",
                "Verify tool-free removal of washdown splash tray, magnetic docked toolheads, and under-bench sealed waste pail.",
            ],
            "acceptance_criteria": "Zero tracer ingress inside shoulder/elbow 608-2RS bearings or column base flanges; splash tray and waste pail detach cleanly tool-free.",
        },
        {
            "test_id": "BTP-07",
            "title": "3-Station Magnetic Tool-Dock Repeatability, Arm Anti-Collision & Splash-Collar Endurance",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Dial test indicator at dock sockets, feeler gauge checking >= 45 mm inter-arm clearance, and 1,000-cycle dock/undock counter.",
            "procedure": [
                "Execute 1,000 magnetic toolhead dock/undock cycles across all 3 stations and verify kinematic alignment dowel seating repeatability.",
                "Inspect snap-on Shore-30A joint splash collars for cracking or drag rise across 1,000 joint sweeps.",
            ],
            "acceptance_criteria": "Dock seating repeatability <= 0.30 mm; zero accidental undock during sweep; >= 45 mm arm separation maintained; zero collar tearing.",
        },
        {
            "test_id": "BTP-08",
            "title": "2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "557 N calibrated deadweights, 760 mm interior doorway frame, 0-500 N pull gauge, digital inclinometer, and 16-in OC stud rig.",
            "procedure": [
                "Tilt M03 onto left-end recessed transport wheels and roll lengthwise straight through a 760 mm interior doorway frame.",
                "Apply 557 N distributed across changing bed for 10 min; verify unanchored 100 N bump tilt < 3.0 deg and 250 N static pull on stud-anchored rear ASTM-F2057 brackets.",
            ],
            "acceptance_criteria": "Clean 760 mm doorway passage (682.7 mm Y depth); deck permanent set <= 0.10 mm; bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s.",
        },
    ]


def build_m03_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M03 RoboNanny Dual 5-DOF Bench bench-prototype package JSON."""
    base = root or _repo_root()
    cfg, profile, evidence, sub_bom, home_fit_m03 = load_pack_inputs(base, "m03")

    stackups = compute_m03_tolerance_stackups(cfg)
    loads = compute_m03_structural_and_arm_calcs(cfg, profile, home_fit_m03)
    protocol = build_m03_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m03_bench_countertop_deck", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router birch-ply nursery bench countertop (6 frame holes + 2x 32.5 mm Z-column bores)"},
        {"dxf_name": "m03_arm_bay_washdown_tray", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "3-axis CNC mill removable under-arm-bay washdown splash tray (3 drip pockets + 4 locator holes)"},
        {"dxf_name": "m03_bench_lower_shelf", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "3-axis CNC mill ribbed lower bench shelf (6 weight-relief pockets + 6 M6 holes)"},
        {"dxf_name": "m03_bench_front_drawer_panel_1", "material": "birch_ply", "thickness_mm": 6.0, "process": "CNC router front storage drawer fascia #1 (4x M5 mount holes)"},
        {"dxf_name": "m03_bench_front_drawer_panel_2", "material": "birch_ply", "thickness_mm": 6.0, "process": "CNC router front storage drawer fascia #2 (4x M5 mount holes)"},
        {"dxf_name": "m03_bench_front_drawer_panel_3", "material": "birch_ply", "thickness_mm": 6.0, "process": "CNC router front storage drawer fascia #3 (4x M5 mount holes)"},
        {"dxf_name": "m03_bed_structural_deck", "material": "aluminum_6061", "thickness_mm": 16.0, "process": "3-axis CNC mill changing bed structural deck pan (844x484x16 mm, 6 pockets + 6 M6 holes)"},
        {"dxf_name": "m03_arm_front_column_top_cap", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "CNC mill front Z-column NEMA-17 lift-motor top cap (22.2 mm pilot + 4x M3)"},
        {"dxf_name": "m03_arm_rear_column_top_cap", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "CNC mill rear Z-column NEMA-17 lift-motor top cap (22.2 mm pilot + 4x M3)"},
        {"dxf_name": "m03_arm_front_link1", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / 3-axis CNC mill front 5-DOF SCARA Link 1 (L=225 mm, 14.5 & 10.5 mm bores)"},
        {"dxf_name": "m03_arm_front_link2", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / 3-axis CNC mill front 5-DOF SCARA Link 2 (L=205 mm, twin 10.5 mm bores)"},
        {"dxf_name": "m03_arm_rear_link1", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / 3-axis CNC mill rear 5-DOF SCARA Link 1 (L=225 mm, 14.5 & 10.5 mm bores)"},
        {"dxf_name": "m03_arm_rear_link2", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / 3-axis CNC mill rear 5-DOF SCARA Link 2 (L=205 mm, twin 10.5 mm bores)"},
        {"dxf_name": "m03_wall_antitip_bracket_left", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (left, 2x M6 holes)"},
        {"dxf_name": "m03_wall_antitip_bracket_right", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (right, 2x M6 holes)"},
        {"dxf_name": "m03_transport_wheel_bracket_front", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle hole)"},
        {"dxf_name": "m03_transport_wheel_bracket_rear", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle hole)"},
        {"dxf_name": "bench_waste_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant under-bench waste peel rocker (front, 6.6 mm pivot bore)"},
        {"dxf_name": "bench_waste_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant under-bench waste peel rocker (rear, 6.6 mm pivot bore)"},
    ]

    snapshot = build_base_bom_snapshot(
        profile,
        sub_bom,
        home_fit_m03,
        include_deployed_footprint=True,
        extra={
            "mujoco_tip_threshold_n": float(home_fit_m03["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m03["home_stability_sim"]["slide_threshold_n"]),
        },
    )
    return assemble_bench_pack_payload(
        machine_id="m03",
        code="M03",
        profile=profile,
        home_fit_row=home_fit_m03,
        reconciled_bom_snapshot=snapshot,
        subassembly_groups=M03_SUBASSEMBLY_GROUPS,
        dxf_plate_catalog=dxf_plate_catalog,
        tolerance_stackups=stackups,
        structural_and_drive_calculations=loads,
        bench_test_protocol=protocol,
    )


def _validate_m03_specific(data: dict[str, Any]) -> None:
    loads = data["structural_and_drive_calculations"]
    arm = loads["dual_5dof_arm_kinematics_and_drive"]
    if arm.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M03 dual_5dof_arm_kinematics_and_drive hardware_status must remain 'unmeasured'")
    opts = arm["column_lift_and_wrist_options"]
    if opts["self_locking_tr8x2_column_screw_rejected"]["passive_upward_retract_safe"] is not False:
        raise SchemaValidationError("M03 self-locking TR8x2 column screw must be flagged unsafe")
    if opts["rigid_bolted_tool_no_breakaway_rejected"]["passive_upward_retract_safe"] is not False:
        raise SchemaValidationError("M03 rigid non-breakaway tool option must be flagged unsafe")
    if opts["backdrivable_tr8x8_plus_upward_spring_and_12n_magnetic_dock_recommended"]["passive_upward_retract_safe"] is not True:
        raise SchemaValidationError("M03 backdrivable TR8x8 + 12 N magnetic dock must be flagged safe")

    audit = loads["washdown_upgrade_and_honest_tier_audit"]
    if audit.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M03 washdown_upgrade_and_honest_tier_audit hardware_status must remain 'unmeasured'")
    if audit.get("washdown_tier") != "medium":
        raise SchemaValidationError(f"M03 washdown_tier must be 'medium' after drip-tray & splash-collar upgrade, got {audit.get('washdown_tier')!r}")
    snap_oh = float(data.get("reconciled_bom_snapshot", {}).get("overhead_moving_mass_kg", 0.0))
    audit_oh = float(audit.get("honest_overhead_moving_mass_kg", 0.0))
    if abs(audit_oh - snap_oh) > 0.005:
        raise SchemaValidationError(
            f"M03 honest_overhead_moving_mass_kg ({audit_oh}) diverges from reconciled_bom_snapshot ({snap_oh})"
        )
    if max(audit_oh, snap_oh) > 0.75:
        if data.get("home_fit_tier") == "Tier A" or audit.get("honest_home_fit_tier") == "Tier A":
            raise SchemaValidationError("M03 cannot claim Tier A while overhead moving mass exceeds 0.75 kg")


def validate_m03_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M03 bench-prototype pack schema, honesty invariants, and arm/washdown checks."""
    return validate_bench_pack_common(
        data,
        machine_id="m03",
        root=root,
        builder=build_m03_bench_pack,
        extra_checks=_validate_m03_specific,
    )


def render_m03_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render the clean, honest human-readable M03 Bench-Prototype Engineering Dossier."""
    snap = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    arm = loads["dual_5dof_arm_kinematics_and_drive"]
    audit = loads["washdown_upgrade_and_honest_tier_audit"]
    sb = pack["status_boundary"]

    lines: list[str] = [
        "# M03 RoboNanny Dual 5-DOF Bench Changer — Bench-Prototype Engineering Package",
        "",
        "> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  ",
        f"> `simulation_only: {str(sb['simulation_only']).lower()}` | "
        f"`physical_operation_authorized: {str(sb['physical_operation_authorized']).lower()}` | "
        f"`manufacturing_release: {str(sb['manufacturing_release']).lower()}` | "
        f"`human_review_required: {str(sb['human_review_required']).lower()}` | "
        f"`ordinary_task_benchmarks_accepted_as_proof: {str(sb['ordinary_task_benchmarks_accepted_as_proof']).lower()}`  ",
        "> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, magnetic tool-dock repeatability, splash-collar wear, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).",
        "",
        "## 1. Reconciled M03 Doorway-Passing Tier B Baseline (10/10 Residential Complete)",
        "",
        "| Metric | Value | Source |",
        "| --- | ---: | --- |",
        f"| Home-Fit Tier & Track | `{pack['home_fit_tier']}` / `{pack['home_track']}` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |",
        f"| Washdown Tier (Upgraded) | `{audit['washdown_tier']}` (removable CNC splash tray + 4 snap-on elastomeric joint collars) | `machines/m03/profile.json` |",
        f"| Reconciled CAD Parts (`standard_tabbed`) | `{snap['total_parts']}` (`{snap['fabricated_parts']}` fab, `{snap['printable_parts']}` printable, `{snap['cots_modeled_parts']}` COTS, `{snap['soft_consumable_parts']}` soft) | `machines/m03/sub-bom.json` |",
        f"| Printable STL Export Count | `{snap['printable_stl_export_count']}` (PrusaSlicer manifold-checked) | `machines/m03/profile.json` |",
        f"| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `{snap['total_estimated_mass_kg']:.3f} kg` | `machines/m03/profile.json` |",
        f"| Honest Overhead Moving Mass (Dual 5-DOF Arms) | `{snap['overhead_moving_mass_kg']:.3f} kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m03/profile.json` |",
        f"| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `{snap['stowed_footprint_mm'][0]:.1f} x {snap['stowed_footprint_mm'][1]:.1f} x {snap['stowed_footprint_mm'][2]:.1f} mm` (`doorway_pass: {str(snap['doorway_pass']).lower()}`) | `machines/m03/profile.json` |",
        f"| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `{snap['mujoco_tip_threshold_n']:.2f} N`, Smooth Slide `{snap['mujoco_slide_threshold_n']:.2f} N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |",
        f"| Multi-Layer CNC/Laser DXF Profiles | `{len(pack['dxf_plate_catalog'])}` R2010 DXFs (incl. 4 SCARA links & washdown tray) | `builds/m03_bench_pack/dxf/` |",
        "",
        "## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)",
        "",
        "Generated via `uv run --extra cad --extra geom python scripts/build_m03_bench_pack.py` (`builds/m03_bench_pack/drawings/`).",
        "",
        *render_subassembly_table_lines(pack["subassembly_groups"]),
        "",
        "## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)",
        "",
        *render_stackup_table_lines(pack["tolerance_stackups"]),
        "",
        "## 4. Dual 5-DOF SCARA Kinematics, Column Lift & Medium Washdown Audit (Analytical — Unmeasured)",
        "",
        "### 4.1 SCARA Link Bending & Backdrivable Z-Column Retraction Screening",
        f"- **Analytic 5-DOF Reach Annulus:** `[{arm['reach_annulus_mm'][0]:.1f}, {arm['reach_annulus_mm'][1]:.1f}] mm`; `6061-T6` Link 1 cantilever stress under `12 N` breakaway hit is `{arm['link1_bending_stress_mpa']:.2f} MPa` (`SF = {arm['link1_6061_t6_yield_sf']:.1f}x`).",
        f"- **Backdrivable `TR8x8` Z-Columns:** `tan(lambda) = {arm['column_tr8x8_tan_lambda']:.4f} > mu = {arm['pom_nut_assumed_mu']}`; `{arm['passive_column_spring_up_n']:.0f} N` return spring yields `+{arm['net_passive_upward_retract_per_arm_n']:.1f} N`/arm net passive upward retract on STO cut.",
        "",
        "| Column Lift & Wrist Architecture | Passive Upward Retract Safe? | Analytical Verdict |",
        "| --- | --- | --- |",
    ]
    for opt_k, opt in arm["column_lift_and_wrist_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['passive_upward_retract_safe']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.2 Medium-Tier Washdown Upgrade & Honest Tier B Classification",
        f"- **Washdown Upgrade (`low -> {audit['washdown_tier']}`):** " + "; ".join(audit["washdown_upgrade_hardware"]) + ".",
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
        *render_btp_table_lines(pack["bench_test_protocol"], default_fn_label="structural_bench_arm"),
        "",
        "## 7. Reproduction Commands",
        "",
        "```bash",
        "# Regenerate & verify M03 bench-prototype JSON + Markdown dossier (stock python3)",
        "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m03 --generate",
        "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m03 --check",
        "",
        "# Build fail-closed M03 drawings, 7 STEPs, 19 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules",
        "uv run --extra cad --extra geom python scripts/build_m03_bench_pack.py",
        "```",
        "",
    ])
    return finalize_bench_pack_markdown(lines, code="M03")


def write_m03_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate, validate, and write M03 bench-prototype JSON and Markdown dossier."""
    return write_bench_pack_files(
        machine_id="m03",
        code="M03",
        builder=build_m03_bench_pack,
        validator=validate_m03_bench_pack,
        renderer=render_m03_bench_pack_markdown,
        root=root,
    )
