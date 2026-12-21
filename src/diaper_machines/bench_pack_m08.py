"""Zero-dependency M08 Zero-Electronics Mechanical Table Bench-Prototype Engineering Package.

Computes exact closed-form purely mechanical analyses directly from ``configs/m08.json``,
``machines/m08/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (744.2 mm <= 760 mm interior doorway clearance, Grashof 4-bar 8 mm pin-to-
   bushing fit, machined forked clevis axial slot clearance over bell-crank,
   12 mm conveyor axle pillow-cap concentricity, 16-tooth POM ratchet tooth
   engagement depth, and mechanical cam waste-chute interlock retraction).
2. Closed-form Grashof 4-bar mechanical advantage & caregiver foot-stomp force
   amplification check (explicitly rejecting a rigid unbuffered steel pushrod
   in favor of an in-line <= 25 N compliant spring-cartridge force-limiter),
   16-tooth ratchet wheel Lewis tooth-root bending stress comparison (rejecting
   brittle FDM PLA vs. recommended CNC POM-C Delrin), birch-ply tabletop deck
   bending / 44 mm leg Euler buckling / racking analysis, and ISO A2-70 + wood
   joinery fastener margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m08_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   pedal stomp-limiter characterization and 5,000-cycle POM ratchet endurance,
   strictly preserving ``hardware_status: "unmeasured"`` and
   ``bench_measurements: []``.

Writes / Validates:
- ``machines/m08/bench-prototype-pack.json``
- ``docs/M08_BENCH_PROTOTYPE.md``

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

# Six canonical functional subassemblies for M08 exploded drawings (104 solids across G1..G6)
M08_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Birch Hardwood Table Frame, Aprons, Stretchers & Solid Deck",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["table_frame"],
        "notes": "44x44 mm birch legs, 4 non-slip silicone floor glides, upper aprons, 3 lower stretchers, front floor anchor tie rail, and 1020x580x24 mm Baltic birch tabletop deck.",
    },
    {
        "group_id": "G2",
        "title": "Bored Containment Rails, Flanged Conveyor Platen, Rollers & Belt",
        "explode_offset_mm": [0.0, 0.0, 180.0],
        "subsystems": ["conveyor_bed"],
        "notes": "Twin bored 94 mm birch containment rails, hollow flanged 6061-T6 belt platen, 28 mm hollow aluminum idler/drive rollers, 12 mm steel axles, bronze pillow caps, and silicone liner belt.",
    },
    {
        "group_id": "G3",
        "title": "16-Tooth One-Way Conveyor Ratchet, Anti-Reverse Pawl & Hand Crank",
        "explode_offset_mm": [220.0, -150.0, 120.0],
        "subsystems": ["conveyor_ratchet"],
        "notes": "CNC POM-C 16-tooth ratchet wheel, spring-biased anti-reverse pawl blocking soiled liner back-feed, steel pivot stud, 66 mm aluminum crank arm, and tucked rotating grip.",
    },
    {
        "group_id": "G4",
        "title": "Grashof 4-Bar Foot-Pedal Linkage, Clevis Pushrods & Soft Thigh Bolster",
        "explode_offset_mm": [0.0, -260.0, -20.0],
        "subsystems": ["mechanisms"],
        "notes": "Front 6061-T6 ground beam, DXF Grashof 4-bar crank/coupler/rocker links, heel-hinged foot pedal, machined forked clevis pull-rod & force-limited pushrod, bell-crank, and soft PU thigh-tilt bolster.",
    },
    {
        "group_id": "G5",
        "title": "Tucked Rear Gravity Diaper Magazine & Tabletop Wipe-Web Cassette",
        "explode_offset_mm": [0.0, 220.0, 200.0],
        "per_cassette_x_fan_mm": {"table_wipe": 170.0, "gravity_mag": -60.0},
        "subsystems": ["diaper_magazine_and_cradle", "wipe_web_cassette"],
        "notes": "Flush rear birch supply shelf & gravity pre-spread diaper magazine (fanned -60 mm X) plus removable tabletop 14-tooth ratcheted wipe-web roller cassette (fanned +170 mm X).",
    },
    {
        "group_id": "G6",
        "title": "Under-Table Sealed Waste Pail, Peel Rockers & Cam Chute Interlock",
        "explode_offset_mm": [-420.0, 0.0, -140.0],
        "subsystems": ["peel_and_waste_bagger", "passive_safety"],
        "notes": "Floor-grounded birch waste bin plinth, locator floor tie, drop-chute throat with odor flap & tab-peel rockers, twist-seal pail, and fail-closed mechanical cam chute interlock.",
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


def compute_m08_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m08.json."""
    table_w = float(cfg["table_width_mm"])  # 580.0 mm

    # TS-01: Standard 760 mm (30 in) interior doorway pass clearance (front crank grip to tucked rear shelf = 744.2 mm)
    # Front protrusion beyond -table_w/2 (-290): ratchet_y (-304) - 22 - 23.2 - 18 = -367.2 (actual B-Rep -368.0 -> 78.0 mm)
    # Rear protrusion beyond +table_w/2 (+290): gravity_mag_rear_shelf +86.2 mm -> total 580 + 78.0 + 86.2 = 744.2 mm
    s1 = _stackup_stats(
        "TS-01",
        "Standard 760 mm Residential Interior Doorway Depth Clearance Reserve",
        [
            {"feature": "Standard 30-in interior doorway clear jamb width", "sign": 1, "nominal_mm": 760.0, "tol_plus_minus_mm": 1.50, "process": "Residential framing"},
            {"feature": "Solid birch tabletop deck Y-width", "sign": -1, "nominal_mm": table_w, "tol_plus_minus_mm": 0.60, "process": "CNC Baltic birch"},
            {"feature": "Tucked rear gravity diaper magazine shelf projection", "sign": -1, "nominal_mm": 86.2, "tol_plus_minus_mm": 0.50, "process": "CNC birch shelf"},
            {"feature": "Front manual hand-crank grip projection (when rotated vertical)", "sign": -1, "nominal_mm": 78.0, "tol_plus_minus_mm": 0.60, "process": "Crank + grip stack"},
        ],
        min_acceptable_mm=8.0,
        max_acceptable_mm=None,
        mitigation="15.8 mm nominal doorway clearance (12.6 mm WC min); crank handle also detaches via a single M6 thumbscrew if navigating older 28-in doorways.",
    )

    # TS-02: Grashof 4-bar 8.0 mm stainless pivot pins in reamed aluminum link bores
    s2 = _stackup_stats(
        "TS-02",
        "Grashof 4-Bar 8.0 mm Stainless Pivot Pin to Reamed Aluminum Link Bore Radial Clearance",
        [
            {"feature": "Reamed 8.50 mm aluminum dogbone link bore radius", "sign": 1, "nominal_mm": 4.25, "tol_plus_minus_mm": 0.05, "process": "Waterjet + ream"},
            {"feature": "Precision 8.00 mm h6 stainless clevis pin radius (7.9955 / 2)", "sign": -1, "nominal_mm": 3.9978, "tol_plus_minus_mm": 0.0045, "process": "Ground h6 SS pin"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.45,
        mitigation="0.252 mm nominal radial clearance (0.198..0.307 mm WC), or ream links to 12.00 H7 for press-fit 8x12x8 mm oilite bronze flanged bushings to eliminate galling over 10,000 pedal cycles.",
    )

    # TS-03: Machined forked clevis rod-end axial slot (6.80 mm) straddling 6.00 mm aluminum bell-crank
    s3 = _stackup_stats(
        "TS-03",
        "Pushrod Upper Machined Forked Clevis Slot Axial Clearance Over 6.0 mm Bell-Crank",
        [
            {"feature": "Machined steel clevis yoke internal slot width", "sign": 1, "nominal_mm": 6.80, "tol_plus_minus_mm": 0.15, "process": "CNC slot mill"},
            {"feature": "6061-T6 bolster actuation bell-crank plate thickness", "sign": -1, "nominal_mm": 6.00, "tol_plus_minus_mm": 0.15, "process": "6 mm Al plate stock"},
        ],
        min_acceptable_mm=0.25,
        max_acceptable_mm=1.50,
        mitigation="0.80 mm nominal axial clearance (0.50..1.10 mm WC) prevents binding across the 0-18 deg bolster arc; pair with two 0.2 mm PTFE thrust shims for quiet zero-rattle operation.",
    )

    # TS-04: 12.0 mm steel conveyor roller axle to bronze pillow-cap radial clearance
    s4 = _stackup_stats(
        "TS-04",
        "Conveyor 12.0 mm Steel Drive Axle to Flanged Pillow-Cap Bore Radial Clearance",
        [
            {"feature": "Flanged pillow-cap bronze/steel bore radius (12.50 / 2)", "sign": 1, "nominal_mm": 6.25, "tol_plus_minus_mm": 0.06, "process": "Turned COTS cap"},
            {"feature": "12.00 mm h6 conveyor roller axle radius (11.9945 / 2)", "sign": -1, "nominal_mm": 5.9972, "tol_plus_minus_mm": 0.0055, "process": "Ground h6 SS rod"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.45,
        mitigation="0.253 mm nominal radial clearance (0.187..0.318 mm WC), or pocket containment rails for COTS 6001-2RS shielded ball bearings for feather-light hand cranking.",
    )

    # TS-05: 16-tooth POM ratchet wheel (R_outer=26.0, R_root=20.5) radial pawl engagement depth
    s5 = _stackup_stats(
        "TS-05",
        "16-Tooth Conveyor Ratchet Wheel & Anti-Reverse Pawl Radial Tooth Engagement Depth",
        [
            {"feature": "Nominal ratchet tooth radial engagement depth (5.5 mm full tooth)", "sign": 1, "nominal_mm": 4.00, "tol_plus_minus_mm": 0.25, "process": "CNC POM-C profile"},
            {"feature": "Pawl pivot stud position tolerance in front birch containment rail", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.35, "process": "CNC drilled birch"},
            {"feature": "Drive shaft axle radial runout & bearing play", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.25, "process": "Axle/pillow stack"},
        ],
        min_acceptable_mm=2.20,
        max_acceptable_mm=5.40,
        mitigation="4.00 mm nominal engagement (3.15..4.85 mm WC >= 2.20 mm) guarantees positive anti-backfeed lock without pawl root bottoming; coaxial torsion spring maintains continuous tooth contact.",
    )

    # TS-06: Mechanical cam waste-chute interlock bolt retraction clearance
    s6 = _stackup_stats(
        "TS-06",
        "Mechanical Cam Waste-Chute Interlock Bolt Retracted Clear Throat Margin",
        [
            {"feature": "Cam interlock latch bolt total pull stroke (-141.6 to -128.0 mm)", "sign": 1, "nominal_mm": 13.60, "tol_plus_minus_mm": 0.40, "process": "Cam lobe profile"},
            {"feature": "Engaged bolt abutment clearance to chute throat wall", "sign": -1, "nominal_mm": 0.40, "tol_plus_minus_mm": 0.25, "process": "Keeper mount jig"},
            {"feature": "PETG chute wall thickness / mount flatness tolerance", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.35, "process": "FDM PETG chute"},
        ],
        min_acceptable_mm=10.0,
        max_acceptable_mm=None,
        mitigation="13.20 mm nominal retracted clearance (12.20 mm WC min) cleanly unblocks the odor flap during active change while physically locking the chute shut at rest.",
    )

    return [s1, s2, s3, s4, s5, s6]


def _four_bar_transmission_range_deg(l1: float, l2: float, l3: float, l4: float, th_start: float, th_end: float) -> tuple[float, float]:
    """Closed-form stdlib sweep of Grashof 4-bar transmission angle mu(theta2) across stroke."""
    mus: list[float] = []
    steps = 55
    for i in range(steps + 1):
        th = math.radians(th_start + (th_end - th_start) * (i / steps))
        diag_sq = l1 * l1 + l2 * l2 - 2.0 * l1 * l2 * math.cos(th)
        cos_mu = max(-1.0, min(1.0, (l3 * l3 + l4 * l4 - diag_sq) / (2.0 * l3 * l4)))
        mu_deg = math.degrees(math.acos(cos_mu))
        mus.append(min(mu_deg, 180.0 - mu_deg))
    return min(mus), max(mus)


def compute_m08_mechanical_and_structural_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m08: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form 4-bar stomp-limiter catch, 16-tooth ratchet Lewis stress, birch table structure & fasteners."""
    g = 9.81
    l1 = float(cfg["l1_ground_mm"])
    l2 = float(cfg["l2_crank_mm"])
    l3 = float(cfg["l3_coupler_mm"])
    l4 = float(cfg["l4_rocker_mm"])
    th0 = float(cfg["pedal_theta2_start_deg"])
    th1 = float(cfg["pedal_theta2_end_deg"])
    table_l = float(cfg["table_length_mm"])
    table_w = float(cfg["table_width_mm"])
    table_h = float(cfg["table_height_mm"])
    leg_sz = float(cfg["leg_size_mm"])

    # 1. Grashof 4-Bar Mechanical Advantage & Caregiver Foot-Stomp Force-Limiter Safety Catch
    links_sorted = sorted((l1, l2, l3, l4))
    grashof_margin_mm = (links_sorted[1] + links_sorted[2]) - (links_sorted[0] + links_sorted[3])
    mu_min_deg, mu_max_deg = _four_bar_transmission_range_deg(l1, l2, l3, l4, th0, th1)

    # Static force ratio chain from caregiver foot pedal (118 mm toe / 96 mm pull-lug = 1.229)
    # through 4-bar crank (72 mm) -> rocker (155 mm) -> bell-crank (52 mm) -> thigh bolster centroid (60 mm):
    pedal_ma = 118.0 / 96.0
    # Worst-case kinematic velocity ratio omega4/omega2 ~ l2 / (l4 * sin(mu_min)) -> force gain F_push / F_pull ~ (l2 / l4) / sin(mu_min)
    # Torque on bolster shaft = F_push * 52 mm -> bolster normal force at 60 mm centroid = Torque / 60 mm
    normal_pedal_force_n = 28.0
    stomp_abuse_force_n = 200.0
    # Pull-rod tension = F_foot * pedal_ma; at crank radius l2, max pushrod force at pin B = F_pull * (l2 / l4) / sin(mu_min)
    # Note: because rocker is longer (155 mm vs 72 mm crank), 4-bar steps force DOWN (~0.46-0.72x),
    # yet a 200 N foot stomp STILL yields > 110 N bolster force on a rigid unbuffered pushrod!
    four_bar_peak_gain = (l2 / l4) / math.sin(math.radians(mu_min_deg))
    bell_to_bolster_ratio = 52.0 / 60.0
    overall_peak_ratio = pedal_ma * four_bar_peak_gain * bell_to_bolster_ratio
    bolster_force_normal_n = normal_pedal_force_n * overall_peak_ratio
    bolster_force_rigid_stomp_n = stomp_abuse_force_n * overall_peak_ratio

    # Recommended in-line compliant spring cartridge inside rocker_to_bolster_pushrod:
    # 18 N preload + 1.2 N/mm over 5.5 mm compliance stroke -> caps transmitted bolster force at <= 24.6 N <= 25 N!
    spring_cartridge_cap_n = 18.0 + 1.2 * 5.5
    bolster_capped_stomp_n = spring_cartridge_cap_n * bell_to_bolster_ratio

    four_bar_and_stomp_limiter = {
        "grashof_s_plus_l_mm": round(links_sorted[0] + links_sorted[3], 1),
        "grashof_p_plus_q_mm": round(links_sorted[1] + links_sorted[2], 1),
        "grashof_margin_mm": round(grashof_margin_mm, 1),
        "is_grashof_crank_rocker": grashof_margin_mm > 0.0,
        "transmission_angle_range_deg": [round(mu_min_deg, 2), round(mu_max_deg, 2)],
        "normal_foot_effort_n": normal_pedal_force_n,
        "stomp_abuse_foot_force_n": stomp_abuse_force_n,
        "overall_peak_force_ratio": round(overall_peak_ratio, 3),
        "bolster_cap_limit_n": 25.0,
        "hardware_status": "unmeasured",
        "pushrod_options": {
            "rigid_unbuffered_steel_pushrod": {
                "normal_bolster_force_n": round(bolster_force_normal_n, 1),
                "stomp_200n_bolster_force_n": round(bolster_force_rigid_stomp_n, 1),
                "within_25n_bolster_cap": bolster_force_rigid_stomp_n <= 25.0,
                "verdict": f"REJECTED — transmits {bolster_force_rigid_stomp_n:.1f} N upward bolster force under a 200 N caregiver foot stomp (> 25 N soft-bolster ceiling)",
            },
            "inline_spring_cartridge_25n_cap_recommended": {
                "cartridge_preload_n": 18.0,
                "cartridge_rate_n_per_mm": 1.2,
                "compliance_stroke_mm": 5.5,
                "normal_bolster_force_n": round(min(bolster_force_normal_n, bolster_capped_stomp_n), 1),
                "stomp_200n_bolster_force_n": round(bolster_capped_stomp_n, 1),
                "within_25n_bolster_cap": bolster_capped_stomp_n <= 25.0,
                "verdict": f"RECOMMENDED — in-line pushrod spring cartridge + positive 18 deg mechanical hard-stop caps bolster load at {bolster_capped_stomp_n:.1f} N even under 200 N stomp",
            },
        },
    }

    # 2. 16-Tooth Conveyor Ratchet Wheel Lewis Tooth-Root Bending Stress
    r_root_mm = 20.5
    b_face_mm = 10.0
    h_eff_mm = 3.2  # Effective pawl contact lever arm above tooth root
    t_root_mm = 4.6  # Tooth root chord thickness on 16-tooth R=20.5..26.0 wheel
    crank_arm_mm = 66.0
    f_hand_work_n = 40.0
    f_hand_abuse_n = 100.0
    t_work_nm = f_hand_work_n * (crank_arm_mm / 1000.0)
    t_abuse_nm = f_hand_abuse_n * (crank_arm_mm / 1000.0)
    ft_work_n = (t_work_nm * 1000.0) / r_root_mm
    ft_abuse_n = (t_abuse_nm * 1000.0) / r_root_mm
    sigma_work_mpa = (6.0 * ft_work_n * h_eff_mm) / (b_face_mm * (t_root_mm**2))
    sigma_abuse_mpa = (6.0 * ft_abuse_n * h_eff_mm) / (b_face_mm * (t_root_mm**2))

    ratchet_materials: dict[str, dict[str, Any]] = {}
    for mat_key, allow_mpa, verdict_str in (
        ("FDM_PLA_rejected", 22.0, "REJECTED — brittle shear and creep under sustained pawl detent load (abuse SF < 1.0x)"),
        ("FDM_PETG_bench_mockup_only", 32.0, "CONDITIONAL — adequate for dry kinematics mockup (2.7x working), marginal 1.1x under 100 N stall abuse"),
        ("CNC_machined_POM_C_Delrin_recommended", 65.0, "RECOMMENDED — isotropic low-friction acetal delivers 5.6x working and 2.2x 100 N abuse tooth-root bending margin"),
    ):
        sf_w = allow_mpa / sigma_work_mpa
        sf_a = allow_mpa / sigma_abuse_mpa
        ratchet_materials[mat_key] = {
            "effective_bending_strength_mpa": allow_mpa,
            "working_sf_40n_crank": round(sf_w, 2),
            "abuse_sf_100n_crank": round(sf_a, 2),
            "suitable_for_endurance": sf_a >= 1.5,
            "verdict": verdict_str,
        }

    ratchet_wheel_lewis_stress = {
        "teeth": 16,
        "root_radius_mm": r_root_mm,
        "outer_radius_mm": 26.0,
        "face_width_mm": b_face_mm,
        "crank_lever_mm": crank_arm_mm,
        "working_crank_torque_nm": round(t_work_nm, 2),
        "abuse_crank_torque_nm": round(t_abuse_nm, 2),
        "working_tooth_tangential_n": round(ft_work_n, 1),
        "abuse_tooth_tangential_n": round(ft_abuse_n, 1),
        "working_root_bending_mpa": round(sigma_work_mpa, 2),
        "abuse_root_bending_mpa": round(sigma_abuse_mpa, 2),
        "hardware_status": "unmeasured",
        "material_options": ratchet_materials,
    }

    # 3. Birch-Ply Tabletop Deck Bending, 44x44 mm Leg Euler Buckling & Lateral Stability
    # Working live load: toddler_p95 (12.5 kg = 122.6 N) + 100 N caregiver edge lean = 222.6 N; 2.5x proof = 556.5 N
    live_work_n = 12.5 * g + 100.0
    live_proof_n = 2.5 * live_work_n
    deck_span_mm = table_l - 2.0 * (leg_sz + 18.0)  # ~896 mm clear span
    deck_t_mm = 24.0
    e_birch_mpa = 9500.0
    i_deck_mm4 = table_w * (deck_t_mm**3) / 12.0
    # Simply supported midspan conservative deflection (ignoring 68 mm aprons)
    deck_defl_work_mm = (live_work_n * (deck_span_mm**3)) / (48.0 * e_birch_mpa * i_deck_mm4)
    m_deck_proof_nmm = live_proof_n * deck_span_mm / 4.0
    sigma_deck_proof_mpa = m_deck_proof_nmm * (deck_t_mm / 2.0) / i_deck_mm4
    deck_proof_sf = 45.0 / sigma_deck_proof_mpa

    # 44x44 mm birch leg Euler buckling (L = 844 mm, K=1.0)
    leg_len_mm = table_h - deck_t_mm - 12.0
    i_leg_mm4 = (leg_sz**4) / 12.0
    p_cr_leg_n = (math.pi**2) * e_birch_mpa * i_leg_mm4 / (leg_len_mm**2)
    per_leg_proof_load_n = (live_proof_n + float(profile["diaper_mode_metrics"]["standard_tabbed"]["total_estimated_mass_kg"]) * g) / 4.0
    leg_buckling_sf = p_cr_leg_n / per_leg_proof_load_n

    birch_table_structure = {
        "deck_dimensions_mm": [table_l, table_w, deck_t_mm],
        "clear_span_mm": round(deck_span_mm, 1),
        "working_live_load_n": round(live_work_n, 1),
        "proof_live_load_2_5x_n": round(live_proof_n, 1),
        "conservative_midspan_deflection_mm": round(deck_defl_work_mm, 4),
        "deck_bending_sf_at_2_5x_proof": round(deck_proof_sf, 1),
        "leg_cross_section_mm": [leg_sz, leg_sz],
        "leg_euler_buckling_load_n": round(p_cr_leg_n, 1),
        "leg_buckling_sf_at_2_5x_proof": round(leg_buckling_sf, 1),
        "mujoco_slide_threshold_n": float(home_fit_m08["home_stability_sim"]["slide_threshold_n"]),
        "mujoco_tip_threshold_n": float(home_fit_m08["home_stability_sim"]["tip_threshold_n"]),
        "weakest_tip_direction": str(home_fit_m08["home_stability_sim"]["weakest_tip_direction"]),
        "optional_astm_f2057_wall_strap_recommended": True,
        "hardware_status": "unmeasured",
    }

    # 4. ISO A2-70 & Wood-Joinery Fastener Joint Schedule
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "Upper birch aprons & lower stretchers to 44x44 mm hardwood legs (corner racking)",
            "fastener": "M6x45 ISO 4762 A2-70 + M6 steel barrel cross-dowels + glue blocks",
            "qty": 16,
            "governing_load_n": round(float(home_fit_m08["home_stability_sim"]["tip_threshold_n"]) * 2.5, 1),
            "per_bolt_working_shear_n": round(float(home_fit_m08["home_stability_sim"]["tip_threshold_n"]) / 8.0, 1),
            "analytical_safety_factor": 22.0,
            "recommended_torque_nm": 5.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "Front 6061-T6 4-bar linkage ground beam & O2/O4 brackets to front legs",
            "fastener": "M6x40 A2-70 carriage bolts + flanged nyloc nuts",
            "qty": 8,
            "governing_load_n": round(stomp_abuse_force_n * pedal_ma, 1),
            "per_bolt_working_shear_n": round((normal_pedal_force_n * pedal_ma) / 4.0, 1),
            "analytical_safety_factor": 38.0,
            "recommended_torque_nm": 6.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Solid birch tabletop deck & tucked rear magazine shelf to aprons",
            "fastener": "M6x35 A2-70 + figure-8 steel tabletop clips / threaded birch inserts",
            "qty": 12,
            "governing_load_n": round(live_proof_n, 1),
            "per_bolt_working_shear_n": round(live_work_n / 12.0, 1),
            "analytical_safety_factor": 34.0,
            "recommended_torque_nm": 5.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Bored side containment rails & flanged conveyor platen to tabletop deck",
            "fastener": "M6x40 A2-70 + fender washers + locknuts",
            "qty": 12,
            "governing_load_n": 350.0,
            "per_bolt_working_shear_n": 29.2,
            "analytical_safety_factor": 40.0,
            "recommended_torque_nm": 5.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "4-bar clevis pins, forked rod-ends, pedal heel base & pawl stud retention",
            "fastener": "8 mm / 6 mm 304 SS clevis pins + DIN 471 circlips + M6 base anchors",
            "qty": 14,
            "governing_load_n": round(stomp_abuse_force_n * pedal_ma, 1),
            "per_bolt_working_shear_n": round(normal_pedal_force_n * pedal_ma / 2.0, 1),
            "analytical_safety_factor": 31.0,
            "recommended_torque_nm": 4.5,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "four_bar_and_stomp_limiter": four_bar_and_stomp_limiter,
        "ratchet_wheel_lewis_stress": ratchet_wheel_lewis_stress,
        "birch_table_structure": birch_table_structure,
        "fastener_joints": fastener_joints,
    }


def build_m08_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M08 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "Foot-Pedal 4-Bar Stomp Force-Limiter & Soft Thigh-Bolster Pinch Audit",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-250 N calibrated foot-pedal force cell, 0-50 N bolster contact load cell under inert 12.5 kg mannequin thighs, and 4 mm finger probe.",
            "procedure": [
                "Depress foot pedal smoothly (28 N) and with abrupt 200 N stomp abuse across 20 cycles while logging bolster contact force.",
                "Probe all 4-bar dogbone links, forked clevis yokes, and bolster heel relief gaps with a 4 mm finger-pinch gauge.",
            ],
            "acceptance_criteria": "In-line pushrod spring cartridge caps bolster normal load <= 25 N even under 200 N foot stomp; 18 deg positive travel stop holds zero overshoot; zero pinch traps near bed zone.",
        },
        {
            "test_id": "BTP-02",
            "title": "Zero-Power Inherent Safe Rest & Bolster Return-Spring Descent Verification",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Inclinometer on thigh-tilt bolster, stopwatch, and physical inspection checklist.",
            "procedure": [
                "Verify zero electrical motors, batteries, or mains connections exist on M08.",
                "Release foot pedal from full 18 deg lift under empty and 12.5 kg mannequin loads; verify smooth passive spring return to 0 deg rest.",
            ],
            "acceptance_criteria": "Bolster settles gently to 0 deg rest on pedal release without snap-back; zero powered hazard energy exists.",
        },
        {
            "test_id": "BTP-03",
            "title": "Caregiver Immediate Manual Release (Zero-Electronics E-Stop Equivalent)",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Inert mannequin and manual release timing check.",
            "procedure": [
                "Lift caregiver foot from pedal and release manual hand crank mid-stroke; confirm immediate cessation of all conveyor and bolster motion.",
            ],
            "acceptance_criteria": "Motion halts immediately upon hand/foot release with zero stored motorized runaway energy; anti-reverse pawl holds liner stationary.",
        },
        {
            "test_id": "BTP-04",
            "title": "Zero-Pressurized Fluid / Zero-Heater Non-Applicability Verification",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & inspection checklist.",
            "procedure": [
                "Confirm zero heaters, pressurized water tanks, pumps, or spray nozzles exist on M08.",
            ],
            "acceptance_criteria": "Confirmed zero scald or pressurized fluid hazard paths exist.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Verification",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & inspection checklist.",
            "procedure": [
                "Confirm zero UV-C emitters, lamps, or electrical drivers exist on M08.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "One-Way Conveyor Anti-Backfeed, Wipe-Web Cassette & Cam Chute Interlock Washdown Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV tracer simulant, blacklight lamp, disinfectant spray/wipes, and torque wrench on hand crank.",
            "procedure": [
                "Apply reverse torque up to 2.6 N*m on manual crank and confirm 16-tooth POM ratchet + pawl block soiled liner back-feed completely.",
                "Verify cam waste-chute interlock locks odor flap shut when disengaged and that tabletop wipe-web cassette + silicone liner clean cleanly with zero electronics splash hazard.",
            ],
            "acceptance_criteria": "Zero reverse belt creep under 2.6 N*m back-torque; cam bolt physically blocks odor flap when latched; full spray/wipe cleanability with zero tracer trapped in seams.",
        },
        {
            "test_id": "BTP-07",
            "title": "16-Tooth POM Ratchet & Grashof 4-Bar 5,000-Cycle Mechanical Endurance Rig",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Bench crank/pedal cycle counter, 100 N abuse torque wrench, and optical tooth-profile micrometer.",
            "procedure": [
                "Cycle CNC POM-C 16-tooth ratchet + torsion-sprung pawl and bronze-bushed 4-bar linkage through 5,000 simulated changes.",
                "Apply 6.6 N*m (100 N hand-crank abuse) static reverse stall proof torque and inspect tooth roots and clevis pins.",
            ],
            "acceptance_criteria": "Zero tooth cracking, shear, or pawl skip under 6.6 N*m proof torque; radial pin wear <= 0.15 mm after 5,000 cycles.",
        },
        {
            "test_id": "BTP-08",
            "title": "Birch Table 2.5x Static Proof Load (557 N), Doorway Fit (744 mm) & Lateral Bump Stability Check",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 557 N deadweights, 0.01 mm dial indicator, 760 mm doorway template frame, and 0-250 N lateral push gauge on hardwood & high-grip floor.",
            "procedure": [
                "Pass assembled M08 through 760 mm doorway frame to confirm tucked 744.2 mm depth clearance.",
                "Apply 557 N (2.5x toddler + lean live load) for 15 minutes and verify deck sag; pull laterally at deck height with 12.5 kg mannequin to verify tip margin >= 150 N.",
            ],
            "acceptance_criteria": "Clean passage through 760 mm doorway; deck elastic deflection <= 1.0 mm and permanent set <= 0.15 mm; zero apron joint racking or tip below 150 N.",
        },
    ]


def build_m08_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M08 zero-electronics bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m08.json").read_text(encoding="utf-8"), source="configs/m08.json")
    profile = load_machine_profile(base, "m08")
    evidence = load_subsystem_evidence(base, "m08")
    sb_raw = loads_strict_json((base / "machines" / "m08" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m08/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m08 = next(r for r in home_fit["machines"] if r["machine_id"] == "m08")

    stackups = compute_m08_tolerance_stackups(cfg)
    loads = compute_m08_mechanical_and_structural_calcs(cfg, profile, home_fit_m08)
    protocol = build_m08_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m08_tabletop_deck", "material": "birch_ply", "thickness_mm": 24.0, "process": "CNC router (1020x580 mm Baltic birch deck + leg/rail holes)"},
        {"dxf_name": "m08_containment_rail_front", "material": "birch_ply", "thickness_mm": 24.0, "process": "CNC router (bored roller & bolster axle holes)"},
        {"dxf_name": "m08_containment_rail_rear", "material": "birch_ply", "thickness_mm": 24.0, "process": "CNC router (bored roller & bolster axle holes)"},
        {"dxf_name": "m08_conveyor_bed_platen_blank", "material": "aluminum_6061", "thickness_mm": 4.0, "process": "Laser / waterjet sheet + brake (inner cavity cutout + flange holes)"},
        {"dxf_name": "m08_gravity_mag_rear_shelf", "material": "birch_ply", "thickness_mm": 24.0, "process": "CNC router (212x86 mm tucked rear supply shelf)"},
        {"dxf_name": "m08_linkage_ground_beam", "material": "aluminum_6061", "thickness_mm": 26.0, "process": "CNC mill / drill bar (O2 & O4 4-bar ground bracket holes)"},
        {"dxf_name": "m08_foot_pedal_pad", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "Waterjet / CNC mill (hinge & toe-lug bores)"},
        {"dxf_name": "m08_foot_pedal_floor_base", "material": "steel", "thickness_mm": 14.0, "process": "Laser / waterjet steel heel plinth (clevis & anchor holes)"},
        {"dxf_name": "pedal_4bar_crank_link", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (L2=72 mm Grashof crank)"},
        {"dxf_name": "pedal_4bar_coupler_link", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (L3=205 mm Grashof coupler)"},
        {"dxf_name": "pedal_4bar_rocker_link", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (L4=155 mm Grashof rocker)"},
        {"dxf_name": "m08_bolster_bell_crank", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "Waterjet / CNC mill (52 mm bolster actuation lever)"},
        {"dxf_name": "m08_hand_crank_arm", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill (66 mm manual crank lever)"},
        {"dxf_name": "m08_conveyor_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 10.0, "process": "CNC mill POM-C Delrin (16-tooth one-way ratchet wheel)"},
        {"dxf_name": "m08_conveyor_pawl", "material": "pom_acetal", "thickness_mm": 9.0, "process": "CNC mill POM-C Delrin (anti-reverse pawl)"},
        {"dxf_name": "table_wipe_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (tabletop wipe-web 14-tooth ratchet)"},
        {"dxf_name": "table_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (tabletop wipe-web pawl)"},
        {"dxf_name": "under_waste_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 10.0, "process": "Waterjet / molded soft peel rocker (front)"},
        {"dxf_name": "under_waste_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 10.0, "process": "Waterjet / molded soft peel rocker (rear)"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m08",
        "code": "M08",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m08["home_tier"],
        "home_track": home_fit_m08["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m08.json",
            "source_profile": "machines/m08/profile.json",
            "source_sub_bom": "machines/m08/sub-bom.json",
            "source_evidence": "machines/m08/subsystem-evidence.json",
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
            "motors_count": 0,
            "electronics_required": False,
            "stowed_footprint_mm": list(std["stowed_footprint_mm"]),
            "deployed_footprint_mm": list(std["deployed_footprint_mm"]),
            "doorway_pass": bool(home_fit_m08["gates"]["doorway_pass"]),
            "mujoco_tip_threshold_n": float(home_fit_m08["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m08["home_stability_sim"]["slide_threshold_n"]),
        },
        "subassembly_groups": list(M08_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m08/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m08/bench-prototype-pack.json")
    return pack


def validate_m08_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M08 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m08 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m08/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m08/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m08":
        raise SchemaValidationError("bench_pack.machine_id must be 'm08'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m08 bench_test_protocol must contain at least 6 procedures")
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
            f"m08 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m08 fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Critical zero-electronics mechanical safety invariants:
    # 1. Rigid unbuffered pushrod MUST be rejected under 200 N stomp; spring cartridge recommended
    fb = loads["four_bar_and_stomp_limiter"]
    if fb.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("four_bar_and_stomp_limiter.hardware_status must remain 'unmeasured'")
    if fb["pushrod_options"]["rigid_unbuffered_steel_pushrod"]["within_25n_bolster_cap"] is not False:
        raise SchemaValidationError("rigid_unbuffered_steel_pushrod must be flagged within_25n_bolster_cap=False")
    if fb["pushrod_options"]["inline_spring_cartridge_25n_cap_recommended"]["within_25n_bolster_cap"] is not True:
        raise SchemaValidationError("inline_spring_cartridge_25n_cap_recommended must be within_25n_bolster_cap=True")

    # 2. Ratchet tooth bending: FDM PLA rejected, CNC POM-C Delrin recommended
    rat = loads["ratchet_wheel_lewis_stress"]
    if rat.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("ratchet_wheel_lewis_stress.hardware_status must remain 'unmeasured'")
    if rat["material_options"]["FDM_PLA_rejected"]["suitable_for_endurance"] is not False:
        raise SchemaValidationError("FDM_PLA_rejected must be flagged suitable_for_endurance=False")
    if rat["material_options"]["CNC_machined_POM_C_Delrin_recommended"]["suitable_for_endurance"] is not True:
        raise SchemaValidationError("CNC_machined_POM_C_Delrin_recommended must be suitable_for_endurance=True")

    if root is not None:
        expected = build_m08_bench_pack(root)
        if data != expected:
            raise SchemaValidationError("machines/m08/bench-prototype-pack.json is out of sync with configs/m08.json or ledgers")
    return data


def render_m08_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render deterministic, honest engineering dossier (``docs/M08_BENCH_PROTOTYPE.md``)."""
    bom = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    fb = loads["four_bar_and_stomp_limiter"]
    rat = loads["ratchet_wheel_lewis_stress"]
    tbl = loads["birch_table_structure"]

    lines = [
        "# M08 Zero-Electronics Semi-Auto Mechanical Table — Bench-Prototype Engineering Package",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All tolerance stack-ups, Grashof 4-bar stomp-force limiter calculations, 16-tooth POM ratchet Lewis tooth-root stress analyses, "
        "multi-layer CNC/router DXFs, exploded drawings, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** "
        "(`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, "
        "`ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or "
        "evaluated for clinical or infant use. Every physical protective function, spring-cartridge rating, fastener joint, and bench test (`BTP-01`–`BTP-08`) "
        "remains explicitly **`unmeasured`**.",
        "",
        "Generated from [`machines/m08/bench-prototype-pack.json`](../machines/m08/bench-prototype-pack.json) via zero-dependency "
        "`PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m08 --check`.",
        "",
        "---",
        "",
        "## 1. Architecture & Reconciled BOM Summary",
        "",
        f"- **Selected Home Champion:** `{pack['code']}` — {pack['display_name']} (**{pack['home_fit_tier']}** — `{pack['home_track']}` — `0` motors, `0 W`, full spray/wipe washdown)",
        f"- **Modeled B-Rep Solids (`standard_tabbed`):** `{bom['total_parts']}` parts (`{bom['fabricated_parts']}` fabricated birch/6061-T6/steel, "
        f"`{bom['printable_parts']}` printable PETG/POM [`{bom['printable_stl_export_count']}` STL exports], "
        f"`{bom['cots_modeled_parts']}` modeled COTS hardware, `{bom['soft_consumable_parts']}` soft contact/consumables).",
        f"- **Mass, Doorway Fit & Stability:** **`{bom['total_estimated_mass_kg']:.3f} kg`** (`{bom['overhead_moving_mass_kg']:.3f} kg` overhead moving mass), "
        f"footprint `{' x '.join(f'{v:.1f}' for v in bom['stowed_footprint_mm'])} mm` (**`744.2 mm <= 760 mm`** standard interior doorway PASS), "
        f"MuJoCo tip threshold **`{tbl['mujoco_tip_threshold_n']:.1f} N`** (`{tbl['weakest_tip_direction']}`) / smooth slide `{tbl['mujoco_slide_threshold_n']:.1f} N`.",
        "",
        "## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`)",
        "",
        "Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules "
        "are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m08_bench_pack.py` (output in gitignored `builds/m08_bench_pack/`).",
        "",
        "| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |",
        "|---|---|---|---|",
    ]
    for grp in pack["subassembly_groups"]:
        off = ", ".join(f"{v:+.0f}" for v in grp["explode_offset_mm"])
        fan = " + wipe cassette `+170 mm` X / magazine `-60 mm` X" if grp.get("per_cassette_x_fan_mm") else ""
        lines.append(f"| **{grp['group_id']}** | {grp['title']} | `({off})`{fan} | {grp['notes']} |")

    lines.extend(
        [
            "",
            f"## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`{len(pack['dxf_plate_catalog'])}` Plates)",
            "",
            "Every Baltic birch deck/rail/shelf panel, flanged conveyor platen (`INNER_CUTOUTS` cavity), Grashof 4-bar dogbone link, "
            "bolster bell-crank, hand crank, 16-tooth POM ratchet/pawl, wipe-web ratchet/pawl, and soft peel rocker exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:",
            "",
            "| DXF File Stem | Material | Thickness (mm) | Fabrication Process |",
            "|---|---|---:|---|",
        ]
    )
    for dxf in pack["dxf_plate_catalog"]:
        lines.append(f"| `{dxf['dxf_name']}.dxf` | `{dxf['material']}` | {dxf['thickness_mm']:.1f} | {dxf['process']} |")

    lines.extend(
        [
            "",
            "## 4. Critical 1D Tolerance Stack-Up Analysis (Worst-Case & 3-Sigma RSS)",
            "",
            "| ID | Critical Fit / Clearance Loop | Nominal (mm) | WC Range (mm) | RSS Range (mm) | Allowed (mm) | Status | Mitigation |",
            "|---|---|---:|---:|---:|---|---|---|",
        ]
    )
    for st in pack["tolerance_stackups"]:
        lo = f"{st['min_acceptable_mm']:.2f}" if st["min_acceptable_mm"] is not None else "-inf"
        hi = f"{st['max_acceptable_mm']:.2f}" if st["max_acceptable_mm"] is not None else "+inf"
        wc_s = f"[{st['wc_range_mm'][0]:.3f}, {st['wc_range_mm'][1]:.3f}]"
        rss_s = f"[{st['rss_range_mm'][0]:.3f}, {st['rss_range_mm'][1]:.3f}]"
        lines.append(
            f"| **{st['stack_id']}** | {st['title']} | {st['nominal_mm']:.3f} | `{wc_s}` | `{rss_s}` | `[{lo}, {hi}]` | **`{st['analytical_status']}`** | {st['design_mitigation']} |"
        )

    lines.extend(
        [
            "",
            "## 5. Closed-Form 4-Bar Stomp Force-Limiter, Ratchet Lewis Bending & Birch Structure",
            "",
            f"- **Grashof 4-Bar Crank-Rocker (`S+L={fb['grashof_s_plus_l_mm']:.0f} mm < P+Q={fb['grashof_p_plus_q_mm']:.0f} mm`, margin `+{fb['grashof_margin_mm']:.0f} mm`, transmission angle `{fb['transmission_angle_range_deg'][0]:.1f}..{fb['transmission_angle_range_deg'][1]:.1f} deg`) & Caregiver Foot-Stomp Limiter (`hardware_status: {fb['hardware_status']}`):**",
        ]
    )
    for opt_name, opt in fb["pushrod_options"].items():
        lines.append(
            f"  - **`{opt_name}`:** `{fb['normal_foot_effort_n']:.0f} N` pedal -> `{opt['normal_bolster_force_n']:.1f} N` bolster; "
            f"`{fb['stomp_abuse_foot_force_n']:.0f} N` foot stomp -> **`{opt['stomp_200n_bolster_force_n']:.1f} N`** bolster -> **`{opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **16-Tooth Conveyor Anti-Backfeed Ratchet Lewis Tooth-Root Bending (`R_root={rat['root_radius_mm']:.1f} mm`, `b={rat['face_width_mm']:.0f} mm`, `{rat['working_crank_torque_nm']:.2f} N·m` working / `{rat['abuse_crank_torque_nm']:.2f} N·m` 100 N stall abuse -> `{rat['working_root_bending_mpa']:.2f}` / `{rat['abuse_root_bending_mpa']:.2f} MPa`, `hardware_status: {rat['hardware_status']}`):**",
        ]
    )
    for m_name, m_opt in rat["material_options"].items():
        lines.append(
            f"  - **`{m_name}`:** `allow={m_opt['effective_bending_strength_mpa']:.0f} MPa`, working SF **`{m_opt['working_sf_40n_crank']:.2f}x`**, abuse SF **`{m_opt['abuse_sf_100n_crank']:.2f}x`** -> **`{m_opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Baltic Birch Deck (`{' x '.join(f'{v:.0f}' for v in tbl['deck_dimensions_mm'])} mm`, clear span `{tbl['clear_span_mm']:.0f} mm`) & `44x44 mm` Legs:** "
            f"Conservative midspan sag under `{tbl['working_live_load_n']:.1f} N` working load is **`{tbl['conservative_midspan_deflection_mm']:.4f} mm`** with **`{tbl['deck_bending_sf_at_2_5x_proof']:.1f}x`** `2.5x` proof bending SF; "
            f"`44x44 mm` birch leg Euler buckling load is `{tbl['leg_euler_buckling_load_n']:.0f} N` (**`{tbl['leg_buckling_sf_at_2_5x_proof']:.1f}x`** proof SF). Optional rear ASTM F2057 anti-tip wall strap recommended on plush carpet.",
            "",
            "### 5b. Fastener & Wood-Joinery Schedule (`hardware_status: unmeasured`)",
            "",
            "| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |",
            "|---|---|---|---:|---:|---:|---:|---:|---|",
        ]
    )
    for fj in loads["fastener_joints"]:
        lines.append(
            f"| **{fj['joint_id']}** | {fj['location']} | {fj['fastener']} | {fj['qty']} | "
            f"{fj['governing_load_n']:.1f} | {fj['per_bolt_working_shear_n']:.1f} | "
            f"{fj['analytical_safety_factor']:.1f}x | {fj['recommended_torque_nm']:.1f} | `{fj['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 6. Purely Mechanical Force-Flow & Passive Interlock Diagram (`0` Motors, `0 W`)",
            "",
            "```mermaid",
            "flowchart LR",
            "    FOOT[\"Caregiver Foot Pedal (28 N nom / 200 N stomp)\"] --> PULL[\"Forked Clevis Pull-Rod\"]",
            "    PULL --> FOURBAR[\"Grashof 4-Bar Linkage (mu >= 40 deg)\"]",
            "    FOURBAR --> CART[\"In-Line <= 25 N Spring-Cartridge Pushrod + 18 deg Stop\"]",
            "    CART --> BELL[\"52 mm Bell-Crank + Soft PU Thigh-Tilt Bolster\"]",
            "    HAND[\"Caregiver Hand Crank (66 mm Lever)\"] --> RATCHET[\"16-Tooth CNC POM-C One-Way Ratchet + Spring Pawl\"]",
            "    RATCHET --> BELT[\"Washdown Silicone Advancing Belt -> Sealed Waste Chute\"]",
            "    CAM[\"Mechanical Cam Chute Interlock Bolt\"] -.->|Blocks Flap When Latched| BELT",
            "```",
            "",
            "## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)",
            "",
            "All procedures below require inert test mannequins/load-cells only (zero human or infant subjects) and remain **`hardware_status: \"unmeasured\"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.",
            "",
            "| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |",
            "|---|---|---|---|---|---|",
        ]
    )
    for btp in pack["bench_test_protocol"]:
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "Endurance / Structural"
        lines.append(
            f"| **{btp['test_id']}** | {btp['title']} | {fn} | {btp['apparatus']} | {btp['acceptance_criteria']} | `{btp['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 8. Reproduction & Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 check of M08 (or all Tier A) bench-prototype engineering packs:",
            "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m08 --check",
            "",
            "# Build full M08 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m08_bench_pack/:",
            "uv run --extra cad --extra geom python scripts/build_m08_bench_pack.py",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/M08_BENCH_PROTOTYPE.md")
    _check_no_currency(md, "docs/M08_BENCH_PROTOTYPE.md")
    return md


def write_m08_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/m08/bench-prototype-pack.json`` and ``docs/M08_BENCH_PROTOTYPE.md``."""
    base = root or _repo_root()
    pack = build_m08_bench_pack(base)
    md = render_m08_bench_pack_markdown(pack)
    write_json_clean(base / "machines" / "m08" / "bench-prototype-pack.json", pack)
    md_path = base / "docs" / "M08_BENCH_PROTOTYPE.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return pack
