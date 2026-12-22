"""Zero-dependency M13 Counterbalanced 2-DOF C-Arm Bench-Prototype Package.

Computes exact closed-form orbital counterbalance, trunnion roller preload,
structural, and safety analyses directly from ``configs/m13.json``,
``machines/m13/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (760 mm residential doorway depth with compact rear pedestal, curved orbital
   rail-to-trunnion-roller radial clearance, steel counterweight CG torque
   margin, radial plunge shaft-to-POM guide bore clearance, 12 N magnetic
   breakaway collar seating gap, and radial head keep-out reserve above
   toddler_p95 torso).
2. Closed-form Orbital C-Arm counterbalance gravity-return torque verification
   (explicitly rejecting uncounterweighted active-brake arms and self-locking
   worm drives in favor of a weighted steel tail counterweight + backdrivable
   HTD belt drive), 6061-T6 curved orbital rail bending/deflection screening,
   honest Tier B overhead moving mass accounting (> 0.75 kg Tier A cap), and
   ISO A2-70 fastener joint load margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m13_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   trunnion friction/counterweight endurance & 2.5x frame/anti-tip proof
   loading, strictly preserving ``hardware_status: "unmeasured"`` and
   ``bench_measurements: []``.

Writes / Validates:
- ``machines/m13/bench-prototype-pack.json``
- ``docs/M13_BENCH_PROTOTYPE.md``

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

M13_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Pedestal Frame, Subdecks, Anti-Tip & Doorway Tilt Wheels",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["chassis"],
        "notes": "35x35x3 mm 6061-T6 compact 530 mm pedestal frame, pocketed top subdeck & left service shelf, Shore-30A feet, rear ASTM-F2057 wall anti-tip brackets, and left-end lengthwise doorway tilt wheels.",
    },
    {
        "group_id": "G2",
        "title": "Seamless Contoured Changing Bed & Containment Bolsters",
        "explode_offset_mm": [0.0, -140.0, 130.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "Pocketed 6061-T6 changing deck pan, sealed POM perimeter drain curbs, seamless closed-cell PU foam washdown mattress, and tapered 92 mm side containment bolsters.",
    },
    {
        "group_id": "G3",
        "title": "Lower-Bay Diaper Magazine & Removable Sealed Waste Pail",
        "explode_offset_mm": [-120.0, -220.0, -230.0],
        "per_token_offset_mm": {
            "m13_mag_": [-160.0, 0.0, 0.0],
            "m13_waste_": [160.0, 0.0, 0.0],
        },
        "subsystems": ["diaper_magazine_and_cradle", "peel_and_waste_bagger"],
        "notes": "Left-bay pre-spread dual-mode diaper magazine (-160 mm X fan) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal interlock flap, twist-seal liner ring, and sealed waste pail (+160 mm X fan), keeping right-bay counterweight pocket open.",
    },
    {
        "group_id": "G4",
        "title": "Compact Rear Orbital Pedestal, HTD Drive & Trunnion Rollers",
        "explode_offset_mm": [0.0, 220.0, 0.0],
        "subsystems": ["carm_pedestal"],
        "notes": "Compact 60x60x5 mm steel rear stanchion + weighted floor plinth (<=760 mm total depth), NEMA-23 backdrivable HTD belt drive, twin CNC aluminum trunnion cheeks, 4 POM guide rollers, and Shore-30A rear park detent bumper.",
    },
    {
        "group_id": "G5",
        "title": "Curved 6061-T6 Orbital C-Arm Rail & Steel Counterweight",
        "explode_offset_mm": [180.0, 140.0, 220.0],
        "subsystems": ["carm_orbital"],
        "notes": "Constant-curvature R=365 mm (140 deg span) 6061-T6 curved orbital rail (DXF-exported profile) mated flush to laminated steel rear counterweight guaranteeing strictly negative passive gravity return torque.",
    },
    {
        "group_id": "G6",
        "title": "Radial Plunge Head, 12 N Breakaway & Wipe-Web Cassette",
        "explode_offset_mm": [220.0, -140.0, 240.0],
        "subsystems": ["carm_radial_head", "passive_safety", "wipe_web_cassette"],
        "notes": "Bored POM radial linear guide, outward passive return spring + hard-stop collar, 20 mm radial shaft, calibrated 12 N N52 magnetic breakaway collar, quick-release compact wipe-web cassette, and dual-mode tab effector.",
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


def compute_m13_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups from configs/m13.json."""
    d_cab = float(cfg["cabinet_depth_mm"])  # 530.0 mm
    r_arc = float(cfg["arc_radius_mm"])  # 365.0 mm
    bearing_y = r_arc * math.sin(math.radians(95.0))  # 363.61 mm
    rear_plinth_y = bearing_y + 72.0 + 34.0  # 469.61 mm
    front_foot_y = d_cab / 2.0 - 17.5 + 24.0  # 271.50 mm

    s1 = _stackup_stats(
        "TS-01",
        "Compact Doorway Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway)",
        [
            {"feature": "Standard 30-in residential interior doorway clear opening", "sign": 1, "nominal_mm": 760.0, "tol_plus_minus_mm": 3.0, "process": "Residential jamb"},
            {"feature": "Front leveling foot outer Y projection (-Y from deck center)", "sign": -1, "nominal_mm": round(front_foot_y, 2), "tol_plus_minus_mm": 0.65, "process": "Frame + leveling foot"},
            {"feature": "Compact rear orbital pedestal plinth outer Y projection (+Y)", "sign": -1, "nominal_mm": round(rear_plinth_y, 2), "tol_plus_minus_mm": 1.10, "process": "Laser plinth + stanchion"},
        ],
        min_acceptable_mm=10.0,
        max_acceptable_mm=None,
        mitigation="18.89 mm nominal doorway clearance (14.14 mm WC min) allows rolling M13 lengthwise on left-end tilt wheels straight through 760 mm interior doorways without removing the orbital C-arm.",
    )

    # TS-02: Curved 36 mm radial-width C-arm rail between inner/outer POM trunnion guide rollers (56 mm center-to-center, Ø16 mm rollers -> 40.0 mm gap vs 36.0 mm rail -> 2.0 mm radial nominal before eccentric preload!)
    s2 = _stackup_stats(
        "TS-02",
        "Curved C-Arm Rail Radial Running Clearance Across Paired POM Trunnion Guide Rollers",
        [
            {"feature": "Inner-to-outer roller radial pitch span (2x 28.0 mm)", "sign": 1, "nominal_mm": 56.00, "tol_plus_minus_mm": 0.15, "process": "CNC trunnion cheeks"},
            {"feature": "Two POM guide roller radii (2x 8.00 mm)", "sign": -1, "nominal_mm": 16.00, "tol_plus_minus_mm": 0.12, "process": "Turned/CNC POM"},
            {"feature": "Curved 6061-T6 orbital rail radial width (36.00 mm)", "sign": -1, "nominal_mm": 36.00, "tol_plus_minus_mm": 0.25, "process": "Waterjet + finish mill"},
            {"feature": "Eccentric outer roller preload bushing adjustment allowance", "sign": -1, "nominal_mm": 3.20, "tol_plus_minus_mm": 0.10, "process": "Eccentric adjuster"},
        ],
        min_acceptable_mm=0.10,
        max_acceptable_mm=1.60,
        mitigation="0.80 mm nominal adjusted running play (0.18..1.42 mm WC); mount outer roller axles on +-1.5 mm eccentric bushings to dial zero-rattle low-friction rolling for BTP-07.",
    )

    # TS-03: Trunnion cheek axial gap around 28 mm thick curved aluminum C-arm rail (cheeks spaced +-15.0 mm inner face -> 30.0 mm gap vs 28.0 mm rail = 1.0 mm/side PTFE wear pads)
    s3 = _stackup_stats(
        "TS-03",
        "Trunnion Cheek Axial Gap Around 28.0 mm Curved C-Arm Rail (With 0.75 mm PTFE Thrust Pads)",
        [
            {"feature": "Inner spacing between left/right CNC trunnion cheeks", "sign": 1, "nominal_mm": 30.00, "tol_plus_minus_mm": 0.20, "process": "Precision spacers"},
            {"feature": "Curved 6061-T6 orbital rail axial thickness (28.0 mm)", "sign": -1, "nominal_mm": 28.00, "tol_plus_minus_mm": 0.18, "process": "6061-T6 plate stock"},
            {"feature": "Two 0.75 mm PTFE side thrust wear strips (2x 0.75 mm)", "sign": -1, "nominal_mm": 1.50, "tol_plus_minus_mm": 0.08, "process": "Skived PTFE"},
        ],
        min_acceptable_mm=0.02,
        max_acceptable_mm=1.10,
        mitigation="0.50 mm nominal axial running clearance (0.04..0.96 mm WC); shim cheek spacer stack with 0.1 mm stainless peel shims so rail glides freely without lateral binding.",
    )

    # TS-04: Radial plunge Ø20.0 mm steel shaft to 20.5 mm POM guide bore radial clearance
    s4 = _stackup_stats(
        "TS-04",
        "Radial Plunge 20.0 mm Steel Shaft to Bored 20.5 mm POM Guide Housing Radial Clearance",
        [
            {"feature": "POM radial guide bore radius (20.50 / 2)", "sign": 1, "nominal_mm": 10.25, "tol_plus_minus_mm": 0.06, "process": "FDM+ream/CNC POM"},
            {"feature": "Hardened 20.0 mm h6 shaft radius (19.9935 / 2)", "sign": -1, "nominal_mm": 9.9968, "tol_plus_minus_mm": 0.0065, "process": "Precision ground h6"},
            {"feature": "POM thermal expansion over +-10 C nursery swing", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.012, "process": "Thermal"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.253 mm nominal radial clearance (0.175..0.332 mm WC), or press-fit COTS LM20UU linear ball bushing to ensure smooth passive outward spring return.",
    )

    # TS-05: 12 N Magnetic breakaway collar pilot radial clearance (56 mm OD collar)
    s5 = _stackup_stats(
        "TS-05",
        "12 N Radial Magnetic Breakaway Collar Upper-to-Lower Seat Concentricity Clearance",
        [
            {"feature": "Lower POM breakaway seat pilot inner radius (24.25 mm)", "sign": 1, "nominal_mm": 24.25, "tol_plus_minus_mm": 0.08, "process": "CNC/FDM+ream POM"},
            {"feature": "Upper aluminum flange detent spigot radius (24.00 mm)", "sign": -1, "nominal_mm": 24.00, "tol_plus_minus_mm": 0.05, "process": "CNC 6061-T6"},
        ],
        min_acceptable_mm=0.08,
        max_acceptable_mm=0.45,
        mitigation="0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 12 N across oblique radial/orbital hits.",
    )

    # TS-06: Counterweight outer corner clearance to compact 60x60 rear pedestal stanchion front face at +20 deg forward swing
    s6 = _stackup_stats(
        "TS-06",
        "Sweeping Steel Counterweight Clearance to Rear 60x60 Pedestal Column Front Face (+20 deg Max Orbit)",
        [
            {"feature": "Rear pedestal column front face Y position (bearing_y + 42.0)", "sign": 1, "nominal_mm": round(bearing_y + 42.0, 2), "tol_plus_minus_mm": 0.80, "process": "Welded/bolted column"},
            {"feature": "Sweeping 80x90 mm counterweight max +Y envelope at +20 deg", "sign": -1, "nominal_mm": 375.10, "tol_plus_minus_mm": 1.20, "process": "Machined CW + arc"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="30.51 mm nominal clearance (28.51 mm WC min) prevents counterweight grazing the compact pedestal stanchion across the entire [-52, +20] deg orbital sweep.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m13_structural_and_counterbalance_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m13: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form orbital counterbalance, curved rail bending, honest Tier B OH mass & fastener calcs."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    total_mass_kg = float(std["total_estimated_mass_kg"])
    oh_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])
    r_arc_mm = float(cfg["arc_radius_mm"])
    span_deg = float(cfg["arc_span_deg"])
    park_deg = float(cfg["orbital_park_deg"])
    work_deg = float(cfg["orbital_work_max_deg"])
    max_motor_nm = float(cfg["max_motor_torque_nm"])

    # Closed-form counterbalance torque sweep using B-Rep component masses (arc=2.420 kg, cw=3.702 kg, head=1.496 kg)
    m_arc = 2.420
    m_cw = 3.702
    m_head = 1.496
    r_head_m = (r_arc_mm - 90.0) / 1000.0
    r_cw_m = r_arc_mm / 1000.0
    half_span = math.radians(span_deg / 2.0)
    r_arc_cg_m = r_cw_m * (math.sin(half_span) / half_span)
    arc_cg_off = -span_deg / 2.0
    cw_off = -span_deg

    torques = []
    for k in range(31):
        th = park_deg + (work_deg - park_deg) * (k / 30.0)
        tau_th = m_head * g * r_head_m * math.sin(math.radians(th))
        tau_arc = m_arc * g * r_arc_cg_m * math.sin(math.radians(th + arc_cg_off))
        tau_cw = m_cw * g * r_cw_m * math.sin(math.radians(th + cw_off))
        torques.append(tau_th + tau_arc + tau_cw)

    min_net_nm = min(torques)
    max_net_nm = max(torques)
    peak_drive_nm = max(abs(t) for t in torques)
    passive_return_ok = max_net_nm < -0.25

    counterbalance_calcs = {
        "arc_radius_mm": r_arc_mm,
        "arc_span_deg": span_deg,
        "orbital_range_deg": [park_deg, work_deg],
        "brep_arc_rail_mass_kg": m_arc,
        "brep_counterweight_mass_kg": m_cw,
        "brep_radial_head_mass_kg": m_head,
        "net_gravity_torque_range_nm": [round(min_net_nm, 3), round(max_net_nm, 3)],
        "peak_drive_torque_nm": round(peak_drive_nm, 3),
        "motor_torque_ceiling_nm": max_motor_nm,
        "drive_torque_safety_factor": round(max_motor_nm / max(0.1, peak_drive_nm), 2),
        "passive_rear_return_verified": passive_return_ok,
        "trunnion_engagement_margin_deg": round(min(park_deg - (-95.0), (-95.0) - (work_deg - span_deg)), 2),
        "hardware_status": "unmeasured",
        "drive_and_balance_options": {
            "uncounterweighted_active_brake_rejected": {
                "passive_rear_return_safe": False,
                "verdict": "REJECTED — removing the rear counterweight leaves positive forward gravity torque over the bed on brake/power loss",
            },
            "self_locking_worm_gearbox_rejected": {
                "passive_rear_return_safe": False,
                "verdict": "REJECTED — self-locking worm gear prevents passive counterweight swing to rear park detent on power cut",
            },
            "steel_counterweight_plus_backdrivable_htd_belt_recommended": {
                "passive_rear_return_safe": True,
                "verdict": (
                    f"RECOMMENDED — 3.70 kg steel tail counterweight + backdrivable HTD belt sustains strictly negative "
                    f"gravity torque [{min_net_nm:.2f}, {max_net_nm:.2f}] N·m (SF={max_motor_nm / peak_drive_nm:.2f} vs. {max_motor_nm:.0f} N·m motor ceiling, unmeasured)"
                ),
            },
        },
    }

    # Curved 6061-T6 Orbital Rail Bending Stress & Deflection (28 x 36 mm section)
    b_mm, h_mm = 28.0, 36.0
    ix_mm4 = b_mm * (h_mm**3) / 12.0  # 108,864 mm^4
    c_mm = h_mm / 2.0  # 18 mm
    # Cantilevered forward arc from trunnion (phi=-95) to head (phi=0) ~ 0.605 m arc length, load = head weight + 12 N breakaway = 26.7 N
    m_bend_nmm = (m_head * g + 12.0) * (r_arc_mm * 1.15)  # ~11,200 N·mm
    sigma_mpa = m_bend_nmm * c_mm / ix_mm4  # ~1.85 MPa!
    sf_rail = 276.0 / max(0.1, sigma_mpa)

    rail_and_tier_calcs = {
        "rail_section_mm": [b_mm, h_mm],
        "rail_inertia_ix_mm4": round(ix_mm4, 1),
        "cantilever_bending_stress_mpa": round(sigma_mpa, 2),
        "rail_6061_t6_yield_sf": round(sf_rail, 1),
        "honest_overhead_moving_mass_kg": round(oh_mass_kg, 3),
        "tier_a_overhead_mass_cap_kg": 0.75,
        "honest_home_fit_tier": str(home_fit_m13["home_tier"]),
        "tier_classification_note": (
            f"Honest Tier B classification: M13 passes the <= 760 mm residential doorway gate ({std['stowed_footprint_mm'][1]:.1f} mm) "
            f"and >= 100 N stability gate, while its counterbalanced overhead orbital C-arm rail + head mass ({oh_mass_kg:.3f} kg) "
            f"exceeds the strict 0.75 kg Tier A overhead cap."
        ),
        "hardware_status": "unmeasured",
    }

    # ISO A2-70 Fastener Joint Schedule
    tip_n = float(home_fit_m13["home_stability_sim"]["tip_threshold_n"])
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
            "location": "Compact 60x60x5 mm rear orbital stanchion, floor plinth & side gussets",
            "fastener": "M8x25 ISO 4762 A2-70 SHCS + lock washers",
            "qty": 12,
            "governing_load_n": 380.0,
            "per_bolt_working_shear_n": 47.5,
            "analytical_safety_factor": round(16080.0 / 47.5, 1),
            "recommended_torque_nm": 15.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Trunnion roller cheek plates (2x), 4x POM roller axles & NEMA-23 HTD mount",
            "fastener": "M8 shoulder axles (4x) + M6x20 / M5x16 A2-70 SHCS",
            "qty": 16,
            "governing_load_n": 260.0,
            "per_bolt_working_shear_n": 65.0,
            "analytical_safety_factor": round(16080.0 / 65.0, 1),
            "recommended_torque_nm": 12.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Steel rear counterweight tail plates bolted to curved C-arm orbital rail",
            "fastener": "4x M8x90 ISO 4762 Grade 10.9 SHCS + Nord-Lock washers",
            "qty": 4,
            "governing_load_n": round(m_cw * g * 3.0, 1),
            "per_bolt_working_shear_n": round((m_cw * g * 3.0) / 4.0, 1),
            "analytical_safety_factor": round(28000.0 / max(1.0, (m_cw * g * 3.0) / 4.0), 1),
            "recommended_torque_nm": 22.0,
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
        "orbital_counterbalance_and_drive": counterbalance_calcs,
        "curved_rail_and_honest_tier_audit": rail_and_tier_calcs,
        "nursery_stability_reference": {
            "tip_threshold_n": tip_n,
            "slide_threshold_n": float(home_fit_m13["home_stability_sim"]["slide_threshold_n"]),
            "weakest_tip_direction": str(home_fit_m13["home_stability_sim"]["weakest_tip_direction"]),
            "edge_lean_max_tilt_deg": float(home_fit_m13["home_stability_sim"]["edge_lean_max_tilt_deg"]),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m13_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M13 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "12 N Magnetic Breakaway Collar & Spring-Limited Radial Head Pinch Force Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-50 N S-beam load cell + Shore-30A compliance anvil + 1 kHz DAQ across orbital [-52, +20] deg sweep.",
            "procedure": [
                "Drive radial plunge head into stationary load-cell anvil across parked, zenith, and +20 deg forward orbital angles (30 trials).",
                "Verify N52 magnetic breakaway collar decouples smoothly without radial shaft binding and measure post-decouple residual load.",
            ],
            "acceptance_criteria": "Peak breakaway force <= 12.0 N nominal (<= 15.0 N worst-case across orbital angles); post-decouple residual force <= 2.0 N.",
        },
        {
            "test_id": "BTP-02",
            "title": "Power-Loss Passive Rear Counterweight Detent Swing & Radial Spring Retraction Timing",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V mains contactor kill-switch, R3 dual optical timing gate, rotary orbital encoder, and Shore-30A bumper impact accelerometer.",
            "procedure": [
                "Position C-arm at maximum forward working angle (+20 deg) with radial shaft extended to 56 mm over inert 12.5 kg mannequin.",
                "Abruptly open 24 V bus contactor (including shorted stepper phase fault) and record passive counterweight return time into rear detent bumper.",
            ],
            "acceptance_criteria": "Radial head retracts outward and curved C-arm passively swings clear to rear park detent in <= 0.75 s with zero forward fall onto changing bed.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel 24 V STO Safety Relay & Orbital Drive Bus Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC1/NC2 contacts, KSAFE1 relay coil, and switched 24 V orbital/radial bus.",
            "procedure": [
                "Actuate physical mushroom E-stop mid-orbit with MCU halted in a continuous step-pulse loop.",
                "Measure switch-open to < 5% motor bus current latency and verify passive counterweight retraction initiates automatically.",
            ],
            "acceptance_criteria": "Electrical STO <= 25 ms independent of MCU firmware; full mechanical transition to passive rear-detent return verified.",
        },
        {
            "test_id": "BTP-04",
            "title": "Non-Pressurized Damp Wipe Cartridge Confirmation & Zero-Heater Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM audit + Type-K thermocouple on NEMA-23 rear pedestal motor after 30-min duty cycle.",
            "procedure": [
                "Confirm zero heated water reservoirs or pressurized fluid spray nozzles exist on the M13 prototype.",
                "Verify rear pedestal motor housing remains isolated behind trunnion shroud and exterior touch surfaces <= 40 C.",
            ],
            "acceptance_criteria": "Confirmed zero scald/pressurized-spray paths; accessible frame touch surfaces <= 40 C.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring inspection checklist.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M13 prototype.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Seamless Bed Washdown, Quick-Release C-Arm Wipe Head & Rear Pedestal Splash Isolation",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV fluorescent tracer simulant, blacklight inspection lamp, and IPX4 splash nozzle.",
            "procedure": [
                "Execute 10 inert-mannequin orbital wipe cycles with viscous tracer simulant and inspect POM trunnion rollers, rear NEMA-23 drive, and wipe cassette.",
                "Verify tool-free detachment of wipe-web cassette from radial breakaway carrier for washdown.",
            ],
            "acceptance_criteria": "Zero tracer ingress into rear NEMA-23 motor/trunnion bearings; zero soiled wipe back-feed across 14-tooth ratchet.",
        },
        {
            "test_id": "BTP-07",
            "title": "Curved 6061-T6 Orbital Rail Trunnion Roller Preload, Counterweight Torque Margin & Bumper Endurance",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-30 N·m digital torque gauge on trunnion pulley, feeler gauges, and 2,000-cycle rear-detent drop counter.",
            "procedure": [
                "Measure static breakaway rolling drag of curved orbital rail through POM trunnion rollers across full [-52, +20] deg sweep.",
                "Verify counterweight net negative torque overcomes trunnion friction by >= 3x margin and inspect Shore-30A rear bumper after 2,000 simulated power-cut returns.",
            ],
            "acceptance_criteria": "Trunnion drag <= 30% of minimum net gravity return torque; zero rail galling or bumper tearing after 2,000 return cycles.",
        },
        {
            "test_id": "BTP-08",
            "title": "2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "557 N calibrated deadweights, 760 mm interior doorway frame, 0-500 N pull gauge, digital inclinometer, and 16-in OC stud rig.",
            "procedure": [
                "Tilt M13 onto left-end recessed transport wheels and roll lengthwise straight through a 760 mm doorway frame without removing the orbital C-arm.",
                "Apply 557 N distributed across changing bed for 10 min; verify unanchored 100 N bump tilt < 3.0 deg and 250 N static pull on stud-anchored rear ASTM-F2057 brackets.",
            ],
            "acceptance_criteria": "Clean 760 mm doorway passage (741 mm Y width); deck permanent set <= 0.10 mm; unanchored bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s with zero pull-out.",
        },
    ]


def build_m13_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M13 Counterbalanced 2-DOF C-Arm bench-prototype package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m13.json").read_text(encoding="utf-8"), source="configs/m13.json")
    profile = load_machine_profile(base, "m13")
    evidence = load_subsystem_evidence(base, "m13")
    sb_raw = loads_strict_json((base / "machines" / "m13" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m13/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m13 = next(r for r in home_fit["machines"] if r["machine_id"] == "m13")

    stackups = compute_m13_tolerance_stackups(cfg)
    loads = compute_m13_structural_and_counterbalance_calcs(cfg, profile, home_fit_m13)
    protocol = build_m13_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m13_carm_curved_rail", "material": "aluminum_6061", "thickness_mm": 28.0, "process": "Waterjet / 3-axis CNC mill (R=365 mm, 140 deg curved orbital arc + 3 mounting holes)"},
        {"dxf_name": "m13_cabinet_top_subdeck", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes)"},
        {"dxf_name": "m13_lower_left_service_shelf", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 bolt holes)"},
        {"dxf_name": "m13_bed_structural_deck", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes)"},
        {"dxf_name": "m13_pedestal_floor_plinth", "material": "steel", "thickness_mm": 16.0, "process": "Laser / waterjet compact steel floor plinth (4x M8 stanchion/frame holes)"},
        {"dxf_name": "m13_pedestal_gusset_left", "material": "steel", "thickness_mm": 14.0, "process": "Laser-cut steel stanchion base gusset (left, 2x M8 holes)"},
        {"dxf_name": "m13_pedestal_gusset_right", "material": "steel", "thickness_mm": 14.0, "process": "Laser-cut steel stanchion base gusset (right, 2x M8 holes)"},
        {"dxf_name": "m13_orbital_motor_bracket", "material": "steel", "thickness_mm": 10.0, "process": "Laser-cut NEMA-23 orbital drive flange plate (38.2 mm pilot + 4x M5 holes)"},
        {"dxf_name": "m13_trunnion_cheek_left", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "CNC mill trunnion cheek plate (left, 4x 8.2 mm roller axle holes)"},
        {"dxf_name": "m13_trunnion_cheek_right", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "CNC mill trunnion cheek plate (right, 4x 8.2 mm roller axle holes)"},
        {"dxf_name": "m13_rear_counterweight_plate", "material": "steel", "thickness_mm": 68.0, "process": "Waterjet laminated steel counterweight stack (80x90 mm + 4x M8 tie-bolt holes)"},
        {"dxf_name": "m13_head_carrier_plate", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "CNC mill radial breakaway toolhead plate (4x M5 holes)"},
        {"dxf_name": "m13_wall_antitip_bracket_left", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes)"},
        {"dxf_name": "m13_wall_antitip_bracket_right", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes)"},
        {"dxf_name": "m13_transport_wheel_bracket_front", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle)"},
        {"dxf_name": "m13_transport_wheel_bracket_rear", "material": "steel", "thickness_mm": 12.0, "process": "Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle)"},
        {"dxf_name": "m13_waste_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant tab-peeler rocker (front, 6.6 mm pivot bore)"},
        {"dxf_name": "m13_waste_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Molded / FDM compliant tab-peeler rocker (rear, 6.6 mm pivot bore)"},
        {"dxf_name": "carm_wipe_oneway_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / laser 14-tooth one-way anti-backfeed ratchet wheel"},
        {"dxf_name": "carm_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / laser anti-reverse wipe-web ratchet pawl"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m13",
        "code": "M13",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m13["home_tier"],
        "home_track": home_fit_m13["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m13.json",
            "source_profile": "machines/m13/profile.json",
            "source_sub_bom": "machines/m13/sub-bom.json",
            "source_evidence": "machines/m13/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m13["gates"]["doorway_pass"]),
            "mujoco_tip_threshold_n": float(home_fit_m13["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m13["home_stability_sim"]["slide_threshold_n"]),
        },
        "subassembly_groups": list(M13_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m13/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m13/bench-prototype-pack.json")
    return pack


def validate_m13_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M13 bench-prototype pack schema, honesty invariants, and counterbalance checks."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m13 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m13/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m13/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m13":
        raise SchemaValidationError("bench_pack.machine_id must be 'm13'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m13 bench_test_protocol must contain at least 6 procedures")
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
            f"m13 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m13 structural_and_drive_calculations.fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    cb = loads["orbital_counterbalance_and_drive"]
    if cb.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M13 orbital_counterbalance_and_drive hardware_status must remain 'unmeasured'")
    if cb.get("passive_rear_return_verified") is not True:
        raise SchemaValidationError("M13 passive rear return must be analytically verified")
    dopts = cb["drive_and_balance_options"]
    if dopts["uncounterweighted_active_brake_rejected"]["passive_rear_return_safe"] is not False:
        raise SchemaValidationError("M13 uncounterweighted active-brake option must be flagged unsafe")
    if dopts["self_locking_worm_gearbox_rejected"]["passive_rear_return_safe"] is not False:
        raise SchemaValidationError("M13 self-locking worm gearbox option must be flagged unsafe")
    if dopts["steel_counterweight_plus_backdrivable_htd_belt_recommended"]["passive_rear_return_safe"] is not True:
        raise SchemaValidationError("M13 steel counterweight + backdrivable HTD belt must be flagged safe")

    rail = loads["curved_rail_and_honest_tier_audit"]
    if rail.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M13 curved_rail_and_honest_tier_audit hardware_status must remain 'unmeasured'")
    if float(rail.get("honest_overhead_moving_mass_kg", 0.0)) > 0.75 and data.get("home_fit_tier") == "Tier A":
        raise SchemaValidationError("M13 cannot claim Tier A while overhead moving mass exceeds 0.75 kg")

    if root is not None:
        fresh = build_m13_bench_pack(root)
        if data != fresh:
            raise SchemaValidationError(
                "machines/m13/bench-prototype-pack.json is stale; run `python3 -m diaper_machines.bench_pack --machine m13 --generate`"
            )
    return data


def render_m13_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render the clean, honest human-readable M13 Bench-Prototype Engineering Dossier."""
    snap = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    cb = loads["orbital_counterbalance_and_drive"]
    rail = loads["curved_rail_and_honest_tier_audit"]
    sb = pack["status_boundary"]

    lines: list[str] = [
        "# M13 Counterbalanced 2-DOF C-Arm Orbital Arc Changer — Bench-Prototype Engineering Package",
        "",
        "> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  ",
        f"> `simulation_only: {str(sb['simulation_only']).lower()}` | "
        f"`physical_operation_authorized: {str(sb['physical_operation_authorized']).lower()}` | "
        f"`manufacturing_release: {str(sb['manufacturing_release']).lower()}` | "
        f"`human_review_required: {str(sb['human_review_required']).lower()}` | "
        f"`ordinary_task_benchmarks_accepted_as_proof: {str(sb['ordinary_task_benchmarks_accepted_as_proof']).lower()}`  ",
        "> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, trunnion roller drag, rear detent bumper impact durability, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).",
        "",
        "## 1. Reconciled M13 Doorway-Passing Tier B Baseline (4/4 Clean-Sheet Complete)",
        "",
        "| Metric | Value | Source |",
        "| --- | ---: | --- |",
        f"| Home-Fit Tier & Track | `{pack['home_fit_tier']}` / `{pack['home_track']}` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |",
        f"| Reconciled CAD Parts (`standard_tabbed`) | `{snap['total_parts']}` (`{snap['fabricated_parts']}` fab, `{snap['printable_parts']}` printable, `{snap['cots_modeled_parts']}` COTS, `{snap['soft_consumable_parts']}` soft) | `machines/m13/sub-bom.json` |",
        f"| Printable STL Export Count | `{snap['printable_stl_export_count']}` (PrusaSlicer manifold-checked) | `machines/m13/profile.json` |",
        f"| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `{snap['total_estimated_mass_kg']:.3f} kg` | `machines/m13/profile.json` |",
        f"| Honest Overhead Moving Mass (C-Arm Rail + Head) | `{snap['overhead_moving_mass_kg']:.3f} kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m13/profile.json` |",
        f"| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `{snap['stowed_footprint_mm'][0]:.1f} x {snap['stowed_footprint_mm'][1]:.1f} x {snap['stowed_footprint_mm'][2]:.1f} mm` (`doorway_pass: {str(snap['doorway_pass']).lower()}`) | `machines/m13/profile.json` |",
        f"| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `{snap['mujoco_tip_threshold_n']:.2f} N`, Smooth Slide `{snap['mujoco_slide_threshold_n']:.2f} N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |",
        f"| Multi-Layer CNC/Laser DXF Profiles | `{len(pack['dxf_plate_catalog'])}` R2010 DXFs (incl. `m13_carm_curved_rail.dxf`) | `builds/m13_bench_pack/dxf/` |",
        "",
        "## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)",
        "",
        "Generated via `python3 scripts/build_m13_bench_pack.py` (`builds/m13_bench_pack/drawings/`).",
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
        "## 4. Orbital Counterbalance, Curved Rail Bending & Honest Tier B Audit (Analytical — Unmeasured)",
        "",
        "### 4.1 Passive Gravity Counterbalance & Orbital Drive Screening",
        f"- **B-Rep Component Masses:** Curved `6061-T6` orbital rail `{cb['brep_arc_rail_mass_kg']:.3f} kg`, steel tail counterweight `{cb['brep_counterweight_mass_kg']:.3f} kg`, radial breakaway head `{cb['brep_radial_head_mass_kg']:.3f} kg`.",
        f"- **Full-Sweep Gravity Return Torque (`[{cb['orbital_range_deg'][0]:.0f}°, {cb['orbital_range_deg'][1]:+.0f}°]`):** `[{cb['net_gravity_torque_range_nm'][0]:.2f}, {cb['net_gravity_torque_range_nm'][1]:.2f}] N·m` (strictly `< -0.25 N·m` everywhere; peak drive `{cb['peak_drive_torque_nm']:.2f} N·m <= {cb['motor_torque_ceiling_nm']:.0f} N·m`, `SF = {cb['drive_torque_safety_factor']:.2f}`; trunnion engagement margin `{cb['trunnion_engagement_margin_deg']:.1f}° >= 10°`).",
        "",
        "| Counterbalance & Drive Architecture | Passive Rear Return Safe? | Analytical Verdict |",
        "| --- | --- | --- |",
    ])
    for opt_k, opt in cb["drive_and_balance_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['passive_rear_return_safe']}` | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.2 Curved `6061-T6` Rail Section & Honest Tier B Classification",
        f"- **Curved Rail (`{rail['rail_section_mm'][0]:.0f} x {rail['rail_section_mm'][1]:.0f} mm`, `I_x = {rail['rail_inertia_ix_mm4']:.1f} mm⁴`):** Cantilever bending stress under head weight + `12 N` breakaway hit is `{rail['cantilever_bending_stress_mpa']:.2f} MPa` (`SF = {rail['rail_6061_t6_yield_sf']:.1f}` vs. `6061-T6` yield).",
        f"- **Honest Home-Fit Tier:** {rail['tier_classification_note']}",
        "",
        "### 4.3 ISO A2-70 / Grade 10.9 Fastener Joint Load Schedule (Analytical — Unmeasured)",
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
        f"## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`{len(pack['dxf_plate_catalog'])}` Profiles)",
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
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "`structural_orbital_bench`"
        lines.append(f"| `{btp['test_id']}` | {fn} | {btp['title']} | `{btp['hardware_status']}` | {btp['acceptance_criteria']} |")

    lines.extend([
        "",
        "## 7. Reproduction Commands",
        "",
        "```bash",
        "# Regenerate & verify M13 bench-prototype JSON + Markdown dossier (stock python3)",
        "python3 -m diaper_machines.bench_pack --machine m13 --generate",
        "python3 -m diaper_machines.bench_pack --machine m13 --check",
        "",
        "# Build fail-closed M13 drawings, 7 STEPs, 20 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules",
        ".venv/bin/python scripts/build_m13_bench_pack.py",
        "```",
        "",
    ])
    return "\n".join(lines)


def write_m13_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate, validate, and write M13 bench-prototype JSON and Markdown dossier."""
    base = root or _repo_root()
    pack = build_m13_bench_pack(base)
    validate_m13_bench_pack(pack, root=base)
    json_path = base / "machines" / "m13" / "bench-prototype-pack.json"
    md_path = base / "docs" / "M13_BENCH_PROTOTYPE.md"
    write_json_clean(json_path, pack)
    md_text = render_m13_bench_pack_markdown(pack)
    validate_no_host_paths(md_text, source="docs/M13_BENCH_PROTOTYPE.md")
    _check_no_currency(md_text, "docs/M13_BENCH_PROTOTYPE.md")
    md_path.write_text(md_text, encoding="utf-8")
    return pack
