"""Zero-dependency M14 Zero-Electronics Bench-Prototype Engineering Package generator & validator.

Computes exact closed-form mechanical analyses directly from ``configs/m14.json``,
``machines/m14/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (slide-out waste drawer lateral guide fit, mechanical cam interlock bolt
   blocking overlap, drop-chute twist-seal ring vertical clearance, perineal
   aperture birch cutout to soft collar fit, foot-treadle hinge pin fit, and
   rear dresser-edge C-clamp lip envelope).
2. Closed-form Baltic birch deck deflection & proof-load safety factor,
   Shigley torsion-spring wire sizing (rejecting uncalibrated heavy springs
   exceeding the <= 12 N wrap-wing tactile cap), PTFE-lined vs. unlined
   Bowden cable Capstan friction & 14-tooth ratchet wipe-web advance, rear
   dresser C-clamp retention & non-marring wood contact pressure, and ISO
   A2-70 / wood-insert fastener joint margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m14_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   structural/Bowden/dresser-clamp/humanoid-fixture bench tests, strictly
   preserving ``hardware_status: "unmeasured"`` and ``bench_measurements: []``.

Writes / Validates:
- ``machines/m14/bench-prototype-pack.json``
- ``docs/M14_BENCH_PROTOTYPE.md``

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

# Six canonical functional subassemblies for M14 exploded drawings & assembly workflow
M14_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Baltic Birch Box Chassis, Silicone Grip Feet & Rear Dresser C-Clamps",
        "explode_offset_mm": [0.0, 0.0, -110.0],
        "subsystems": ["tabletop_chassis"],
        "notes": "12 mm birch base plinth, 16 mm birch perimeter & split front cheek walls, 4 Shore 30A grip feet with stainless collars, and twin rear 18-38 mm dresser-edge anti-slide C-clamps.",
    },
    {
        "group_id": "G2",
        "title": "Ribbed Birch Changing Deck, Seamless PU Foam Bed & Side Bolsters",
        "explode_offset_mm": [0.0, 0.0, 190.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "16 mm underside-pocketed Baltic birch deck with open 176x184 mm rounded-stadium perineal aperture, POM drain curbs, seamless closed-cell PU foam mattress, soft elastomer collar, and tapered 92 mm side bolsters.",
    },
    {
        "group_id": "G3",
        "title": "Spring-Capped Wrap-Wing Diaper Cradle & Ergonomic / Parallel-Jaw Handles",
        "explode_offset_mm": [40.0, 0.0, 390.0],
        "subsystems": ["diaper_magazine_and_cradle"],
        "part_prefixes": ["fixture_grip_handle_"],
        "notes": "Under-deck 6061-T6 stiffener bar, contoured PETG saddle, compliant silicone wrap-wings, calibrated <=8.5 N torsion spring barrels, dual-mode tab clips/pins, and high-contrast 22 mm caregiver / humanoid parallel-jaw release handles.",
    },
    {
        "group_id": "G4",
        "title": "Baffled Gravity Drop Chute, Tab-Peel Rockers & Twist-Seal Liner Ring",
        "explode_offset_mm": [0.0, 260.0, 20.0],
        "part_prefixes": ["cradle_chute_"],
        "notes": "Twin aluminum hanger brackets, smooth baffled PETG drop throat, stainless-pinned POM odor-seal interlock flap, compliant silicone tab-peeler rockers, and POM continuous tubular-liner twist-seal ring.",
    },
    {
        "group_id": "G5",
        "title": "Slide-Out Sealed Waste Drawer, Aluminum Guide Rails & Cam Interlock",
        "explode_offset_mm": [0.0, -230.0, -35.0],
        "part_prefixes": ["sealed_waste_slideout_drawer", "waste_drawer_", "drawer_interlock_"],
        "notes": "Removable dishwasher-safe PETG soiled waste drawer with front ergonomic grip handle, twin 6061-T6 lateral guide rails, and bored POM keeper + steel mechanical cam interlock bolt.",
    },
    {
        "group_id": "G6",
        "title": "Foot-Treadle, Bowden Conduit & 14-Tooth Wipe Cassette",
        "explode_offset_mm": [230.0, 0.0, 0.0],
        "subsystems": ["wipe_web_cassette", "foot_treadle"],
        "notes": "Foot-end 6061-T6 side tray, quick-release dishwasher-safe wipe-web cassette with 14-tooth POM one-way ratchet & drag brake, PTFE-lined Bowden conduit & bulkhead ferrules, and steel/aluminum companion foot treadle.",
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


def compute_m14_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m14.json."""
    deck_h = float(cfg["deck_height_mm"])
    foot_h = 10.0
    base_t = 12.0
    side_h = deck_h - foot_h - base_t  # 206.0 mm nominal

    # TS-01: Slide-out sealed waste drawer total X-axis clearance between aluminum guide rails
    # Rails centered at ap_x +- 109.0 mm (width 9.0 mm -> clear span 209.0 mm); PETG drawer outer = 204.0 mm
    s1 = _stackup_stats(
        "TS-01",
        "Sealed Waste Drawer Lateral Running Clearance Between Guide Rails (Total X)",
        [
            {"feature": "Aluminum rail inner clear span (2 x (109.0 - 4.5) mm)", "sign": 1, "nominal_mm": 209.0, "tol_plus_minus_mm": 0.40, "process": "CNC plinth holes + Al bar"},
            {"feature": "Slide rail bar width variance (2x half-width)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.15, "process": "Extruded 6061 bar"},
            {"feature": "Printed PETG sealed waste drawer outer width", "sign": -1, "nominal_mm": 204.0, "tol_plus_minus_mm": 0.50, "process": "FDM PETG"},
            {"feature": "Humidity/thermal dimensional swell (PETG vs. birch)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.15, "process": "Environment"},
        ],
        min_acceptable_mm=1.50,
        max_acceptable_mm=8.00,
        mitigation="5.00 mm nominal total running clearance (2.50 mm/side; 3.80 mm WC min) eliminates PETG warpage binding while keeping the drawer aligned beneath the drop chute.",
    )

    # TS-02: Mechanical drawer-presence interlock cam bolt blocking overlap when engaged
    # Keeper center at ap_x - 130; engaged 36 mm bolt center at +18 -> bolt tip at ap_x - 94.0
    # Drawer left wall nominally at ap_x - 102.0 -> 8.0 mm nominal overlap (worst-case shift +2.5 mm still >= 4.0 mm!)
    s2 = _stackup_stats(
        "TS-02",
        "Mechanical Drawer-Presence Interlock Cam Bolt Blocking Overlap (Engaged)",
        [
            {"feature": "Engaged steel cam bolt tip reach past drawer nominal left wall", "sign": 1, "nominal_mm": 8.0, "tol_plus_minus_mm": 0.30, "process": "Turned pin + POM detent"},
            {"feature": "POM keeper block X-mounting tolerance on front left birch wall", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.40, "process": "CNC birch + M5 inserts"},
            {"feature": "Worst-case drawer lateral shift toward right rail (+2.5 mm half-clearance)", "sign": -1, "nominal_mm": 2.5, "tol_plus_minus_mm": 0.60, "process": "TS-01 lateral float"},
            {"feature": "Cam bolt leading edge chamfer deduction", "sign": -1, "nominal_mm": 0.5, "tol_plus_minus_mm": 0.15, "process": "Machined chamfer"},
        ],
        min_acceptable_mm=2.50,
        max_acceptable_mm=12.0,
        mitigation="Even pushed fully right against the opposite guide rail, the steel cam bolt preserves >= 3.55 mm WC blocking overlap (and retracts to 8.0 mm clear when unlatched).",
    )

    # TS-03: Drop-chute twist-seal ring underside to waste drawer top rim vertical clearance (Z)
    # Chute origin = deck_h - 54 = 174; ring bottom = 174 - (84 + 24.2) = 65.8 mm; drawer top = 10 + 12 + 0.4 + 40 = 62.4 mm -> 3.4 mm
    s3 = _stackup_stats(
        "TS-03",
        "Twist-Seal Liner Ring Underside to Waste Drawer Top Rim Vertical Clearance (Z)",
        [
            {"feature": "Birch enclosure side-wall clear height (deck_h - 22 mm)", "sign": 1, "nominal_mm": side_h, "tol_plus_minus_mm": 0.25, "process": "CNC Baltic birch"},
            {"feature": "Chute hanger vertical stack from deck bottom to ring underside", "sign": -1, "nominal_mm": 162.2, "tol_plus_minus_mm": 0.55, "process": "CNC Al hanger + PETG throat + POM ring"},
            {"feature": "PETG waste drawer height + 0.4 mm rail glide offset", "sign": -1, "nominal_mm": 40.4, "tol_plus_minus_mm": 0.40, "process": "FDM PETG"},
            {"feature": "Baltic birch base plinth sheet thickness variance", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.40, "process": "12 mm ply mill tol"},
        ],
        min_acceptable_mm=1.00,
        max_acceptable_mm=6.50,
        mitigation="3.40 mm nominal vertical gap (1.80 mm WC min) guarantees snag-free drawer pull-out; add a soft silicone brush skirt on the ring underside for odor containment without drag.",
    )

    # TS-04: Perineal aperture birch deck cutout to soft elastomer collar diametral fit
    # Deck cutout = 176.0 x 184.0 mm; collar outer = 175.0 x 183.0 mm -> 1.00 mm diametral (0.50 mm/side)
    s4 = _stackup_stats(
        "TS-04",
        "Perineal Aperture Birch Cutout to Soft Elastomer Collar Diametral Clearance",
        [
            {"feature": "CNC-routed rounded-stadium birch deck aperture length (160 + 16 mm)", "sign": 1, "nominal_mm": 176.0, "tol_plus_minus_mm": 0.25, "process": "CNC router birch"},
            {"feature": "Molded PU/silicone soft aperture collar outer length (160 + 15 mm)", "sign": -1, "nominal_mm": 175.0, "tol_plus_minus_mm": 0.35, "process": "Cast elastomer/foam"},
            {"feature": "Sealed-edge birch wood humidity swell allowance (waterborne PU sealed)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.15, "process": "Sealed ply humidity"},
        ],
        min_acceptable_mm=0.10,
        max_acceptable_mm=2.20,
        mitigation="Seal all CNC-routed Baltic birch aperture edges with 3 coats of waterborne marine polyurethane before seating the soft elastomer collar with a continuous food-safe silicone bead.",
    )

    # TS-05: Foot-treadle 8 mm stainless hinge pin to bored pedal/clevis radial running clearance
    s5 = _stackup_stats(
        "TS-05",
        "Foot-Treadle 8 mm Stainless Hinge Pin to Clevis & Pedal Bore Radial Clearance",
        [
            {"feature": "Reamed 8.50 mm aluminum pedal & steel clevis bore radius", "sign": 1, "nominal_mm": 4.25, "tol_plus_minus_mm": 0.05, "process": "CNC / drill+ream"},
            {"feature": "Precision 8.00 mm h7 stainless hinge shaft radius", "sign": -1, "nominal_mm": 3.996, "tol_plus_minus_mm": 0.008, "process": "Ground h7 rod"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.40,
        mitigation="0.254 mm nominal radial clearance (0.196..0.312 mm WC) with nylon thrust washers between pedal flanks and steel clevises prevents galling and guarantees crisp passive spring return.",
    )

    # TS-06: Rear dresser-edge anti-slide C-clamp engagement overlap onto 18-38 mm home dresser lip
    # Rear silicone bumper pad depth 8.0 mm + steel clamp jaw throat clearance across 18-38 mm dresser tops
    s6 = _stackup_stats(
        "TS-06",
        "Rear Dresser-Edge Retention C-Clamp Lip Engagement Depth (18-38 mm Dresser Top)",
        [
            {"feature": "Nominal rear dresser overhang engagement under C-clamp jaw", "sign": 1, "nominal_mm": 16.0, "tol_plus_minus_mm": 1.50, "process": "Residential dresser lip"},
            {"feature": "Silicone anti-marring bumper thickness compression allowance", "sign": -1, "nominal_mm": 2.0, "tol_plus_minus_mm": 0.50, "process": "Shore 30A silicone"},
            {"feature": "Bracket-to-plinth rear edge assembly tolerance", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.50, "process": "M5 mount slots"},
        ],
        min_acceptable_mm=9.0,
        max_acceptable_mm=None,
        mitigation=">= 11.5 mm WC engagement overlap across 18-38 mm dresser tops; verify dresser has a solid rear overhang >= 18 mm (otherwise anchor dresser to wall per ASTM F2057 and use front-lip clamp).",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m14_structural_and_mechanism_loads(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m14: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form birch deck, Shigley torsion-spring, Bowden-ratchet, dresser-clamp & fastener sizing."""
    g = 9.81
    m_toddler = 12.5
    f_lean = 100.0
    f_work = m_toddler * g + f_lean  # 222.625 N
    f_proof = 2.5 * f_work  # 556.56 N

    # 1. Ribbed 16 mm Baltic Birch Plywood Deck + 6061-T6 Stiffener Bar across clear box width (448 mm)
    # Conservative 1-way simple beam across shorter wall-to-wall span L_span = 448 mm (W=500 - 2*16 wall - 20 inset)
    # Effective birch strip width around perineal aperture: 2 solid side cheeks = 2 * 140 mm = 280 mm,
    # using conservative pocketed effective thickness t_eff = 10.5 mm (16 mm full edge ribs + 4 mm skin over pockets)
    # Plus aluminum_6061 wrap_cradle_support_bar (24 x 12 mm) contributing parallel flexural rigidity!
    span_mm = float(cfg["cradle_width_mm"]) - 2.0 * 16.0 - 20.0  # 448.0 mm
    e_birch = 9000.0  # MPa (11-ply BB/BB Baltic birch plywood flexural modulus, conservative cross-grain)
    sigma_birch_allow = 42.0  # MPa conservative birch bending MOR/design strength
    b_eff_mm = 280.0
    t_eff_mm = 10.5
    i_birch_mm4 = b_eff_mm * (t_eff_mm ** 3) / 12.0  # 27,011 mm^4
    e_al = 68900.0
    i_al_bar_mm4 = 24.0 * (12.0 ** 3) / 12.0  # 3,456 mm^4
    ei_total_n_mm2 = e_birch * i_birch_mm4 + e_al * i_al_bar_mm4

    # Mid-span deflection under center-concentrated working load: delta = F * L^3 / (48 * EI)
    delta_deck_mm = f_work * (span_mm ** 3) / (48.0 * ei_total_n_mm2)
    m_proof_nmm = f_proof * span_mm / 4.0
    birch_share = (e_birch * i_birch_mm4) / ei_total_n_mm2
    sigma_birch_proof_mpa = (m_proof_nmm * birch_share) * (t_eff_mm / 2.0) / i_birch_mm4
    sf_birch_proof = sigma_birch_allow / sigma_birch_proof_mpa

    # 2. Wrap-Wing Calibrated Torsion Spring Sizing (Shigley closed-form: theta_rev = 10.8 * M * D * Na / (E * d^4))
    # Wing span Y = 48 mm -> effective contact center L_eff = 36 mm; preload 10 deg + max fold 26 deg = 36 deg windup
    e_ss302 = 193000.0  # MPa
    sigma_ss302_yield = 1150.0  # MPa bending yield for 302 SS spring wire (1.5-2.5 mm)
    fold_deg = float(cfg["wrap_wing_max_fold_deg"])  # 26.0 deg
    preload_deg = 10.0
    total_windup_deg = preload_deg + fold_deg  # 36.0 deg
    l_eff_mm = 36.0
    force_cap_n = 12.0
    force_target_n = float(cfg["wrap_spring_force_n"])  # 8.5 N

    def _spring_option(d_mm: float, mean_d_mm: float, n_coils: float, verdict_tag: str) -> dict[str, Any]:
        k_deg = (e_ss302 * (d_mm ** 4)) / (10.8 * mean_d_mm * n_coils * 360.0)
        t_max = k_deg * total_windup_deg
        f_nom = t_max / l_eff_mm
        f_wc = f_nom * 1.10  # +-10% commercial torsion spring rate tolerance
        c_idx = mean_d_mm / d_mm
        ki = (4.0 * c_idx * c_idx - c_idx - 1.0) / (4.0 * c_idx * (c_idx - 1.0))
        sigma_w = ki * 32.0 * t_max / (math.pi * (d_mm ** 3))
        within_cap = f_wc <= force_cap_n + 1e-9
        return {
            "wire_diameter_mm": d_mm,
            "mean_coil_diameter_mm": mean_d_mm,
            "active_coils": n_coils,
            "rate_nmm_per_deg": round(k_deg, 3),
            "max_torque_at_full_fold_nmm": round(t_max, 1),
            "nominal_wing_tip_force_n": round(f_nom, 2),
            "worst_case_plus_10pct_force_n": round(f_wc, 2),
            "wire_bending_stress_mpa": round(sigma_w, 1),
            "wire_yield_sf": round(sigma_ss302_yield / sigma_w, 2),
            "within_12n_tactile_cap": within_cap,
            "verdict": verdict_tag,
        }

    spring_options = {
        "SS302_d2.2mm_D13mm_4.0coils_uncalibrated": _spring_option(
            2.2,
            13.0,
            4.0,
            "REJECTED: produces 22.4 N nominal (24.6 N WC) at full 26 deg fold — nearly 2x the <= 12.0 N safe tactile cap!",
        ),
        "SS302_d1.8mm_D13mm_5.5coils_recommended": _spring_option(
            1.8,
            13.0,
            5.5,
            "RECOMMENDED_CANDIDATE: 7.29 N nominal (8.02 N WC) stays strictly below 8.5 N design target and 12.0 N safety cap with 2.3x wire yield SF; requires BTP-01 bench verification.",
        ),
        "SS302_d1.6mm_D13mm_4.5coils_low_force": _spring_option(
            1.6,
            13.0,
            4.5,
            "ACCEPTED_CANDIDATE: gentle 5.56 N nominal (6.12 N WC) closure force for ultra-light tactile wrap; requires BTP-01 bench verification.",
        ),
    }

    # 3. Foot-Treadle -> 90-deg Bowden Conduit -> 14-Tooth One-Way Wipe-Web Ratchet Kinematics & Capstan Friction
    treadle_deg = float(cfg["treadle_max_angle_deg"])  # 16.0 deg
    wipe_adv_mm = float(cfg["wipe_advance_per_press_mm"])  # 38.0 mm
    roller_r_mm = 11.5
    roller_rot_rad = wipe_adv_mm / roller_r_mm
    roller_rot_deg = math.degrees(roller_rot_rad)
    ratchet_teeth = 14
    deg_per_tooth = 360.0 / ratchet_teeth  # 25.71 deg
    teeth_per_press = round(roller_rot_deg / deg_per_tooth, 2)  # 7.36 teeth (~7 teeth discrete)
    ratchet_drum_r_mm = 8.0
    cable_pull_mm = ratchet_drum_r_mm * roller_rot_rad  # 26.43 mm
    pedal_cable_arm_mm = cable_pull_mm / math.radians(treadle_deg)  # 94.66 mm (fits inside 104 mm pedal blade)
    pedal_foot_arm_mm = 90.0
    f_web_tension_n = 8.0  # drag brake + wet wipe web pull
    t_ratchet_nmm = f_web_tension_n * roller_r_mm  # 92 N*mm
    f_cable_cassette_n = t_ratchet_nmm / ratchet_drum_r_mm  # 11.5 N
    bend_rad = math.pi / 2.0  # 90-deg Bowden elbow

    def _bowden_opt(mu: float, verdict: str) -> dict[str, Any]:
        capstan = math.exp(mu * bend_rad)
        eff_pct = 100.0 / capstan
        f_cable_pedal = f_cable_cassette_n * capstan
        f_pedal_foot = f_cable_pedal * (pedal_cable_arm_mm / pedal_foot_arm_mm) + 4.0  # +4 N return spring
        return {
            "assumed_mu": mu,
            "capstan_multiplier_90deg": round(capstan, 3),
            "transmission_efficiency_pct": round(eff_pct, 1),
            "estimated_foot_pedal_effort_n": round(f_pedal_foot, 1),
            "verdict": verdict,
        }

    bowden_options = {
        "unlined_bare_steel_conduit": _bowden_opt(
            0.25,
            "DISCOURAGED: 48% Capstan friction penalty around 90 deg elbow causes jerky wipe advance and cable wear.",
        ),
        "ptfe_lined_bicycle_brake_housing_recommended": _bowden_opt(
            0.06,
            "RECOMMENDED_CANDIDATE: 91.0% transmission efficiency (~17.3 N gentle foot tap); verify over 1,000 presses in BTP-07.",
        ),
    }

    # 4. Rear Dresser-Edge Retention C-Clamps & Non-Marring Furniture Pressure
    # Twin M8 thumbscrews hand-tightened to gentle 1.2 N*m -> F_clamp ~ T / (K * d) with K=0.22, d=8 mm -> 682 N max;
    # at conservative finger-tight 0.45 N*m -> 255.7 N per clamp!
    f_clamp_each_n = 0.45 * 1000.0 / (0.22 * 8.0)  # 255.7 N
    pad_area_mm2 = 30.0 * 8.0  # 240 mm^2 modeled dresser_clamp_pad contact patch
    pad_pressure_mpa = f_clamp_each_n / pad_area_mm2  # 1.07 MPa (< 3.0 MPa birch/hardwood mar limit)
    added_slide_resist_n = 2.0 * f_clamp_each_n * 0.50  # 2 clamps x mu=0.50 silicone -> +255.7 N
    unclamped_slide_n = float(home_fit_m14["home_stability_sim"]["slide_threshold_n"])

    # 5. Fastener Joint Schedule (ISO A2-70 SS & brass wood inserts, all hardware_status='unmeasured')
    proof_mpa_a2_70 = 450.0

    def _joint(jid: str, loc: str, spec: str, qty: int, load_n: float, sharing: int, at_mm2: float, torque_nm: float) -> dict[str, Any]:
        per_bolt = load_n / max(1, sharing)
        proof_load_n = proof_mpa_a2_70 * at_mm2
        sf = proof_load_n / max(per_bolt, 0.1)
        return {
            "joint_id": jid,
            "location": loc,
            "fastener": spec,
            "qty": qty,
            "governing_load_n": round(load_n, 1),
            "per_bolt_working_shear_n": round(per_bolt, 1),
            "tensile_stress_area_mm2": at_mm2,
            "nominal_a2_70_proof_load_n": round(proof_load_n, 1),
            "analytical_safety_factor": round(sf, 1),
            "recommended_torque_nm": torque_nm,
            "hardware_status": "unmeasured",
        }

    fastener_joints = [
        _joint(
            "FJ-01",
            "Baltic birch enclosure walls to base plinth & changing deck",
            "M5x20 ISO 4762 SHCS (A2-70 SS) into M5 flanged brass wood inserts + glue/dowels",
            24,
            f_proof,
            12,
            14.2,
            2.8,
        ),
        _joint(
            "FJ-02",
            "Twin rear steel dresser-edge retention C-clamp brackets (2x)",
            "4x M5x20 A2-70 SHCS + fender washers into plinth + 2x M8 nylon-tip hand thumbscrews",
            6,
            250.0,
            4,
            14.2,
            3.5,
        ),
        _joint(
            "FJ-03",
            "Under-deck 6061-T6 wrap-cradle stiffener bar & drop-chute hanger brackets",
            "M5x16 A2-70 SS SHCS + M5 nyloc nuts / threaded inserts",
            12,
            f_work,
            6,
            14.2,
            3.5,
        ),
        _joint(
            "FJ-04",
            "Foot-end wipe-web cassette aluminum side tray & Bowden bulkhead ferrules",
            "M5x20 A2-70 SS SHCS + M5 washers (into right birch end wall & deck)",
            8,
            60.0,
            4,
            14.2,
            3.2,
        ),
        _joint(
            "FJ-05",
            "Foot-treadle steel hinge clevises to baseplate & 8 mm hinge pin clips",
            "4x M5x16 A2-70 SS SHCS + 2x 8 mm DIN 6799 stainless E-clips",
            6,
            150.0,
            4,
            14.2,
            4.2,
        ),
    ]

    return {
        "ribbed_birch_deck_and_stiffener": {
            "deck_material": "16 mm 11-ply BB/BB Baltic birch plywood (waterborne PU sealed) + 24x12 mm 6061-T6 rib",
            "clear_span_mm": round(span_mm, 1),
            "working_load_n": round(f_work, 2),
            "proof_load_2_5x_n": round(f_proof, 2),
            "midspan_deflection_working_mm": round(delta_deck_mm, 4),
            "span_to_deflection_ratio": round(span_mm / delta_deck_mm, 0),
            "birch_bending_stress_proof_mpa": round(sigma_birch_proof_mpa, 2),
            "birch_yield_safety_factor_at_2_5x_proof": round(sf_birch_proof, 2),
        },
        "wrap_wing_torsion_spring_sizing": {
            "design_target_force_n": force_target_n,
            "hard_tactile_ceiling_n": force_cap_n,
            "effective_wing_lever_arm_mm": l_eff_mm,
            "total_windup_deg": total_windup_deg,
            "spring_options": spring_options,
        },
        "foot_treadle_bowden_ratchet": {
            "treadle_stroke_deg": treadle_deg,
            "wipe_advance_per_press_mm": wipe_adv_mm,
            "roller_rotation_deg": round(roller_rot_deg, 2),
            "ratchet_teeth": ratchet_teeth,
            "teeth_advanced_per_press": teeth_per_press,
            "required_cable_pull_mm": round(cable_pull_mm, 2),
            "recommended_cable_anchor_arm_mm": round(pedal_cable_arm_mm, 1),
            "conduit_options": bowden_options,
        },
        "dresser_edge_retention_clamps": {
            "unclamped_mujoco_slide_threshold_n": round(unclamped_slide_n, 2),
            "unclamped_mujoco_tip_threshold_n": float(home_fit_m14["home_stability_sim"]["tip_threshold_n"]),
            "finger_tight_clamp_force_per_bracket_n": round(f_clamp_each_n, 1),
            "silicone_pad_contact_pressure_mpa": round(pad_pressure_mpa, 2),
            "hardwood_marring_threshold_mpa": 3.0,
            "estimated_added_slide_resistance_n": round(added_slide_resist_n, 1),
            "estimated_clamped_total_slide_resistance_n": round(unclamped_slide_n + added_slide_resist_n, 1),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m14_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build BTP-01..BTP-08 unmeasured hardware bench-test procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M14 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "Calibrated <= 8.5 N Wrap-Wing Torsion Spring Force Ceiling & Finger-Clearance Pinch Audit",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-50 N digital force gauge + Shore 30A silicone compliance puck + 10 mm articulated finger probe mounted on cradle saddle (no human or animal subjects).",
            "procedure": [
                "Measure peak closing force at the 36 mm contact center of both front and rear wrap-wings across 0 to 26 deg fold angles over 500 actuation cycles.",
                "Insert 10 mm silicone finger probe at wrap-wing hinge and micro-clamp edges during wing release.",
                "Verify calibrated SS302 d=1.8 mm (5.5-coil) springs show zero rate drift or hinge pinch spikes.",
            ],
            "acceptance_criteria": "Peak wrap-wing closing force <= 8.5 N nominal (<= 12.0 N hard ceiling across 500 cycles); zero rigid hinge pinch points > 10 N.",
        },
        {
            "test_id": "BTP-02",
            "title": "Passive Mechanical Spring-Return Release & Zero-Snap-Back Audit",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "High-speed camera / rotary encoder + 0-50 N impact force transducer on wing home stops and foot treadle.",
            "procedure": [
                "Release wrap-wing handles abruptly from full 26 deg fold and release foot treadle abruptly from full 16 deg depression across 50 trials.",
                "Confirm both mechanisms return passively to neutral rest without hanging mid-stroke or rebounding toward occupant zone.",
            ],
            "acceptance_criteria": "100% passive return to neutral rest in <= 0.40 s; zero mid-stroke hang-up; zero upward rebound impulse > 12 N.",
        },
        {
            "test_id": "BTP-03",
            "title": "Zero-Electronics / Zero-Motor Architecture & Caregiver Instant-Release Confirmation",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM inspection checklist & stopwatch/encoder release-stop check.",
            "procedure": [
                "Verify zero electrical motors, batteries, AC power supplies, controllers, or live wiring exist on the M14 assembly.",
                "Confirm removing caregiver hand/foot input immediately halts all mechanical motion.",
            ],
            "acceptance_criteria": "Confirmed 0 W / zero electrical actuators present; passive motion ceases immediately upon release.",
        },
        {
            "test_id": "BTP-04",
            "title": "Zero-Heater & Zero-Pressurized-Fluid Subsystem Confirmation",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wipe-cassette inspection checklist.",
            "procedure": [
                "Verify M14 contains zero water heaters, pneumatic bladders, or pressurized spray pumps (room-temperature dry or pre-moistened continuous wipe-web only).",
            ],
            "acceptance_criteria": "Confirmed zero thermal or pressurized-fluid hazards present; any future warm-mist add-on requires separate scald/pressure qualification.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM inspection checklist.",
            "procedure": [
                "Verify zero UV-C lamps, LEDs, or germicidal optics exist on M14 (all sanitation relies on removable sink/dishwasher-safe wipe cassette, mattress, and waste drawer).",
            ],
            "acceptance_criteria": "Confirmed zero UV emitters present.",
        },
        {
            "test_id": "BTP-06",
            "title": "Washdown Bio-Soil Containment, Odor-Flap Interlock, Ratchet Anti-Backfeed & Sealed-Birch Moisture Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe colored viscous simulant, UV-fluorescent tracer dye, household sink wash cycle, and pin-type wood moisture meter.",
            "procedure": [
                "Run 10 inert-mannequin cycles using viscous tracer simulant through the baffled drop chute, hinged odor flap, twist-seal ring, and removable waste drawer.",
                "Verify mechanical cam interlock physically blocks drawer removal while latched (>= 100 N pull) and releases cleanly when unlatched.",
                "Inspect sealed Baltic birch aperture edges and wipe-web 14-tooth ratchet under UV blacklight for ingress or soiled-web back-feed.",
            ],
            "acceptance_criteria": "Zero tracer seepage onto birch substrate or clean wipe supply; zero soiled-web back-feed across 14-tooth ratchet; 100% tool-free cassette and waste drawer removal; birch moisture delta <= 2%.",
        },
        {
            "test_id": "BTP-07",
            "title": "Static Birch Deck Proof Load (2.5x) & 1,000-Cycle PTFE Bowden Foot-Treadle Endurance",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated deadweights (557 N = 2.5x working load), 0.01 mm dial indicator, 0-100 N foot-pedal load cell, and 1,000-cycle counter.",
            "procedure": [
                "Apply 557 N distributed across the ribbed Baltic birch changing deck for 10 minutes; record mid-span deflection and post-unload permanent set.",
                "Actuate PTFE-lined Bowden foot treadle through 1,000 full 16 deg presses; measure pedal effort and fresh wipe-web advance per press every 100 cycles.",
            ],
            "acceptance_criteria": "Deck permanent set <= 0.15 mm; working-load deflection <= 1.0 mm; pedal effort <= 25 N; fresh wipe advance >= 35 mm/press with zero cable fraying.",
        },
        {
            "test_id": "BTP-08",
            "title": "Dresser-Top Stability, C-Clamp Retention Pull & Parallel-Jaw Fixture Ergonomics Audit",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Residential wood dresser test top (18-38 mm lip), 0-500 N push-pull force gauge, digital inclinometer, 12.5 kg inert toddler mannequin, and 22 mm parallel-jaw gripper gauge.",
            "procedure": [
                "Test unclamped silicone grip feet under 100 N horizontal deck-edge bump and 100 N down + 50 N front caregiver lean.",
                "Engage twin rear steel dresser C-clamps (finger-tight ~0.45 N*m) and pull forward to 250 N static load for 60 s; inspect wood veneer for marring.",
                "Verify both 22 mm high-contrast wing handles and front drawer handle accept repeatable gloved hand and parallel-jaw gripper grasping without collision.",
            ],
            "acceptance_criteria": "Unclamped lean tilt < 3.0 deg; clamped dresser retention resists 250 N with < 2 mm slip and zero veneer denting; 100% unobstructed 22 mm grip clearance.",
        },
    ]


def build_m14_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M14 zero-electronics bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m14.json").read_text(encoding="utf-8"), source="configs/m14.json")
    profile = load_machine_profile(base, "m14")
    evidence = load_subsystem_evidence(base, "m14")
    sb_raw = loads_strict_json((base / "machines" / "m14" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m14/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m14 = next(r for r in home_fit["machines"] if r["machine_id"] == "m14")

    stackups = compute_m14_tolerance_stackups(cfg)
    loads = compute_m14_structural_and_mechanism_loads(cfg, profile, home_fit_m14)
    protocol = build_m14_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m14_cradle_base_plinth", "material": "birch_ply", "thickness_mm": 12.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_cradle_end_wall_left", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_cradle_end_wall_right", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_cradle_rear_wall", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_cradle_front_wall_left", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_cradle_front_wall_right", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch)"},
        {"dxf_name": "m14_bed_structural_deck", "material": "birch_ply", "thickness_mm": 16.0, "process": "CNC router (Baltic birch, inner cutout + underside pockets)"},
        {"dxf_name": "m14_wrap_cradle_support_bar", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "cradle_chute_peel_rocker_front", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Cast mold / waterjet elastomer"},
        {"dxf_name": "cradle_chute_peel_rocker_rear", "material": "silicone_shore30a", "thickness_mm": 24.0, "process": "Cast mold / waterjet elastomer"},
        {"dxf_name": "m14_cradle_chute_deck_hanger_left", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m14_cradle_chute_deck_hanger_right", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m14_wipe_cassette_side_tray", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "foot_wipe_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (14-tooth ratchet)"},
        {"dxf_name": "foot_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (anti-reverse pawl)"},
        {"dxf_name": "m14_foot_treadle_baseplate", "material": "steel", "thickness_mm": 12.0, "process": "Laser / waterjet steel"},
        {"dxf_name": "m14_foot_treadle_clevis_front", "material": "steel", "thickness_mm": 10.0, "process": "Laser / CNC steel"},
        {"dxf_name": "m14_foot_treadle_clevis_rear", "material": "steel", "thickness_mm": 10.0, "process": "Laser / CNC steel"},
        {"dxf_name": "m14_foot_treadle_pedal", "material": "aluminum_6061", "thickness_mm": 50.0, "process": "Bandsaw / CNC 6061 bar"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m14",
        "code": "M14",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m14["home_tier"],
        "home_track": home_fit_m14["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m14.json",
            "source_profile": "machines/m14/profile.json",
            "source_sub_bom": "machines/m14/sub-bom.json",
            "source_evidence": "machines/m14/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m14["gates"]["doorway_pass"]),
            "single_person_carryable": bool(home_fit_m14["gates"]["single_person_carryable"]),
            "tip_threshold_n": float(home_fit_m14["home_stability_sim"]["tip_threshold_n"]),
        },
        "subassembly_groups": list(M14_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m14/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m14/bench-prototype-pack.json")
    return pack


def validate_m14_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M14 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m14 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m14/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m14/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m14":
        raise SchemaValidationError("bench_pack.machine_id must be 'm14'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m14 bench_test_protocol must contain at least 6 procedures")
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
            f"m14 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m14 fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Torsion spring tactile-ceiling safety invariant: heavy 2.2 mm spring rejected, calibrated 1.8 mm accepted
    springs = loads["wrap_wing_torsion_spring_sizing"]["spring_options"]
    if springs["SS302_d2.2mm_D13mm_4.0coils_uncalibrated"]["within_12n_tactile_cap"] is not False:
        raise SchemaValidationError("Uncalibrated heavy 2.2 mm spring must be flagged within_12n_tactile_cap=False")
    if springs["SS302_d1.8mm_D13mm_5.5coils_recommended"]["within_12n_tactile_cap"] is not True:
        raise SchemaValidationError("Recommended calibrated 1.8 mm spring must satisfy within_12n_tactile_cap=True")

    if loads["dresser_edge_retention_clamps"].get("hardware_status") != "unmeasured":
        raise SchemaValidationError("dresser_edge_retention_clamps.hardware_status must remain 'unmeasured'")

    if root is not None:
        expected = build_m14_bench_pack(root)
        if data != expected:
            raise SchemaValidationError("machines/m14/bench-prototype-pack.json is out of sync with configs/m14.json or ledgers")
    return data


def render_m14_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render deterministic, honest engineering dossier (``docs/M14_BENCH_PROTOTYPE.md``)."""
    bom = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    deck = loads["ribbed_birch_deck_and_stiffener"]
    spr = loads["wrap_wing_torsion_spring_sizing"]
    bow = loads["foot_treadle_bowden_ratchet"]
    clp = loads["dresser_edge_retention_clamps"]

    lines = [
        "# M14 Zero-Electronics Mechanical Assist Cradle — Bench-Prototype Engineering Package",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All tolerance stack-ups, closed-form structural/spring/Bowden calculations, multi-layer CNC/laser DXFs, exploded drawings, "
        "and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** "
        "(`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, "
        "`ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or "
        "evaluated for clinical or infant use. Every physical protective function, fastener joint, clamp rating, and bench test (`BTP-01`–`BTP-08`) "
        "remains explicitly **`unmeasured`**.",
        "",
        "Generated from [`machines/m14/bench-prototype-pack.json`](../machines/m14/bench-prototype-pack.json) via zero-dependency "
        "`PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m14 --check`.",
        "",
        "---",
        "",
        "## 1. Architecture & Reconciled BOM Summary",
        "",
        f"- **Selected Home Champion:** `{pack['code']}` — {pack['display_name']} (**{pack['home_fit_tier']}** — `{pack['home_track']}`)",
        "- **Power & Electronics:** **`0 W` / ZERO motors, ZERO batteries, ZERO heaters, ZERO UV** (`0` active DOF / `3` manual DOF — lowest-complexity physical workshop build path, also doubling as the co-designed humanoid benchmark fixture).",
        f"- **Modeled B-Rep Solids (`standard_tabbed`):** `{bom['total_parts']}` parts (`{bom['fabricated_parts']}` fabricated birch/aluminum/steel, "
        f"`{bom['printable_parts']}` printable PETG/POM [`{bom['printable_stl_export_count']}` STL exports], "
        f"`{bom['cots_modeled_parts']}` modeled COTS hardware, `{bom['soft_consumable_parts']}` soft contact/consumables).",
        f"- **Mass, Portability & Stability:** `{bom['total_estimated_mass_kg']:.3f} kg` total (**single-person carryable `< 23 kg`**), "
        f"`{bom['overhead_moving_mass_kg']:.3f} kg` overhead moving mass, stowed footprint "
        f"`{' x '.join(f'{v:.1f}' for v in bom['stowed_footprint_mm'])} mm` (**doorway PASS**), "
        f"floating-base MuJoCo tip threshold `{bom['tip_threshold_n']:.1f} N` + unclamped slide `{clp['unclamped_mujoco_slide_threshold_n']:.1f} N` (+ twin rear dresser C-clamps).",
        "",
        "## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`)",
        "",
        "Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules "
        "are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m14_bench_pack.py` (output in gitignored `builds/m14_bench_pack/`).",
        "",
        "| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |",
        "|---|---|---|---|",
    ]
    for grp in pack["subassembly_groups"]:
        off = ", ".join(f"{v:+.0f}" for v in grp["explode_offset_mm"])
        lines.append(f"| **{grp['group_id']}** | {grp['title']} | `({off})` | {grp['notes']} |")

    lines.extend(
        [
            "",
            f"## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`{len(pack['dxf_plate_catalog'])}` Plates)",
            "",
            "Every fabricated birch plywood panel, 6061-T6 aluminum bracket/tray/pedal, steel treadle plate/clevis, and POM/elastomer mechanism profile "
            "exports an R2010 millimeter DXF containing explicit `OUTER_PROFILE`, `INNER_CUTOUTS` (rounded-stadium perineal aperture on `m14_bed_structural_deck`), and `HOLES` layers:",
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
            "## 5. Closed-Form Structural, Torsion-Spring, Bowden-Ratchet & Dresser-Clamp Sizing",
            "",
            f"- **Ribbed Baltic Birch Changing Deck (`{deck['clear_span_mm']:.0f} mm` wall-to-wall clear span + `24x12 mm` 6061-T6 stiffener):** "
            f"Working load `{deck['working_load_n']:.1f} N` (`12.5 kg` toddler + `100 N` caregiver lean) -> mid-span deflection **`{deck['midspan_deflection_working_mm']:.3f} mm`** (`L/{deck['span_to_deflection_ratio']:.0f}`). "
            f"At `2.5x` static proof load (`{deck['proof_load_2_5x_n']:.1f} N`), birch bending stress is `{deck['birch_bending_stress_proof_mpa']:.2f} MPa` (**`{deck['birch_yield_safety_factor_at_2_5x_proof']:.1f}x`** SF vs. `42 MPa` conservative birch strength). Seal all CNC-routed ply edges with 3 coats of waterborne marine polyurethane.",
            f"- **Wrap-Wing Torsion Spring Tactile-Ceiling Safety Analysis (`<= {spr['hard_tactile_ceiling_n']:.1f} N` cap, `{spr['design_target_force_n']:.1f} N` target, `{spr['total_windup_deg']:.0f} deg` windup @ `L_eff = {spr['effective_wing_lever_arm_mm']:.0f} mm`):**",
        ]
    )
    for opt_name, opt in spr["spring_options"].items():
        lines.append(
            f"  - **`{opt_name}`:** `d={opt['wire_diameter_mm']} mm`, `D={opt['mean_coil_diameter_mm']} mm`, `Na={opt['active_coils']}` -> "
            f"`k={opt['rate_nmm_per_deg']:.2f} N·mm/deg`, `F_nom={opt['nominal_wing_tip_force_n']:.2f} N` (`F_WC={opt['worst_case_plus_10pct_force_n']:.2f} N`, "
            f"wire SF `{opt['wire_yield_sf']:.2f}x`) -> **`{opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Foot-Treadle -> 90-deg Bowden Conduit -> 14-Tooth Wipe-Web Ratchet:** `{bow['treadle_stroke_deg']:.0f} deg` pedal press pulls "
            f"`{bow['required_cable_pull_mm']:.1f} mm` cable (anchor arm `{bow['recommended_cable_anchor_arm_mm']:.1f} mm`), rotating the take-up ratchet "
            f"`{bow['roller_rotation_deg']:.1f} deg` (`~{bow['teeth_advanced_per_press']:.1f}` teeth -> `{bow['wipe_advance_per_press_mm']:.0f} mm` fresh web):",
        ]
    )
    for b_name, b_opt in bow["conduit_options"].items():
        lines.append(
            f"  - **`{b_name}`:** `mu={b_opt['assumed_mu']}`, 90-deg Capstan `{b_opt['capstan_multiplier_90deg']:.3f}x` "
            f"(`{b_opt['transmission_efficiency_pct']:.1f}%` eff.), est. foot effort `{b_opt['estimated_foot_pedal_effort_n']:.1f} N` -> **`{b_opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Rear Dresser-Edge Retention C-Clamps (`18-38 mm` lip, `hardware_status: {clp['hardware_status']}`):** "
            f"Gentle finger-tight `M8` thumbscrews (`~0.45 N·m` -> `{clp['finger_tight_clamp_force_per_bracket_n']:.0f} N/clamp`) exert "
            f"`{clp['silicone_pad_contact_pressure_mpa']:.2f} MPa` on the Shore 30A silicone pad (strictly below `{clp['hardwood_marring_threshold_mpa']:.1f} MPa` hardwood/veneer marring threshold), "
            f"adding an estimated `+{clp['estimated_added_slide_resistance_n']:.0f} N` friction + positive edge-stop beyond the unclamped `{clp['unclamped_mujoco_slide_threshold_n']:.1f} N` silicone-foot slide threshold.",
            "",
            "### 5b. Fastener Joint Schedule & Analytical Margins (`hardware_status: unmeasured`)",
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
            "## 6. Purely Mechanical Zero-Electronics Power-Flow & Interlock Diagram",
            "",
            "With **zero electrical power, zero motors, zero heaters, and zero UV**, every motion is directly human- or spring-powered behind hard passive mechanical caps and physical interlocks:",
            "",
            "```mermaid",
            "flowchart LR",
            "    HAND[\"Caregiver / Parallel-Jaw Hand\"] --> GRIP[\"22 mm High-Contrast Release Handles\"]",
            "    GRIP --> TORS[\"Calibrated SS302 Torsion Springs (<= 8.5 N nom / <= 12 N cap)\"]",
            "    TORS --> WINGS[\"Compliant Silicone Diaper Wrap-Wings (Passive Return)\"]",
            "    FOOT[\"Caregiver Foot (~17 N tap)\"] --> PEDAL[\"16 deg Hinged Foot Treadle\"]",
            "    PEDAL --> BOWDEN[\"PTFE-Lined Bowden Conduit (90 deg Elbow, 91% eff.)\"]",
            "    BOWDEN --> RATCHET[\"14-Tooth One-Way POM Ratchet (Zero Back-Feed)\"]",
            "    RATCHET --> WIPE[\"Clean Wipe Supply -> Compliant Roller -> Sealed Take-Up Spool\"]",
            "    AP[\"Open Rounded-Stadium Perineal Aperture\"] --> CHUTE[\"Baffled Drop Chute + Hinged Odor Flap + Twist-Seal Ring\"]",
            "    CHUTE --> DRAWER[\"Slide-Out Sealed Waste Drawer\"]",
            "    CAM[\"Physical Steel Cam Interlock Bolt\"] -.->|Blocks Pull While Latched| DRAWER",
            "    CLAMPS[\"4x Silicone Feet + 2x Rear Dresser C-Clamps (18-38 mm)\"] --> DRESSER[\"Home Nursery Dresser Top (No Wall Drilling)\"]",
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
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "Structural / Stability"
        lines.append(
            f"| **{btp['test_id']}** | {btp['title']} | {fn} | {btp['apparatus']} | {btp['acceptance_criteria']} | `{btp['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 8. Reproduction & Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 check of M14 (or all) bench-prototype engineering packs:",
            "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m14 --check",
            "",
            "# Build full M14 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m14_bench_pack/:",
            "uv run --extra cad --extra geom python scripts/build_m14_bench_pack.py",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/M14_BENCH_PROTOTYPE.md")
    _check_no_currency(md, "docs/M14_BENCH_PROTOTYPE.md")
    return md


def write_m14_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/m14/bench-prototype-pack.json`` and ``docs/M14_BENCH_PROTOTYPE.md``."""
    base = root or _repo_root()
    pack = build_m14_bench_pack(base)
    md = render_m14_bench_pack_markdown(pack)
    write_json_clean(base / "machines" / "m14" / "bench-prototype-pack.json", pack)
    md_path = base / "docs" / "M14_BENCH_PROTOTYPE.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return pack
