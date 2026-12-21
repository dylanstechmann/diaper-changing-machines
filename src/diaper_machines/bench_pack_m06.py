"""Zero-dependency M06 Portable Carry-On TravelSuitcase Bench-Prototype Engineering Package.

Computes exact closed-form mechanical, stability, thermal, and safety analyses directly from
``configs/m06.json``, ``machines/m06/{profile.json,sub-bom.json,subsystem-evidence.json}``,
and ``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (IATA carry-on 360 mm width envelope catch, main telescoping leg rod-in-tube
   radial fit, 2-stage Y-outrigger sleeve-to-rod fit, stowed outrigger-to-leg
   clearance inside carry-on shadow, slotted head/foot bed-wing pass-through
   vertical clearance, and fold-out 2-link arm head keep-out vertical margin).
2. Closed-form splayed-leg + fold-out Y-outrigger stance & clevis shear/bending
   screening (comparing Wave 7 vertical 0-deg leg baseline [46.9 N tip, REJECTED]
   vs. Wave 11 -14 deg X-splay + 255 mm Y-outriggers [128.9 N tip, RECOMMENDED],
   and screening PETG plastic vs. 6061-T6 / 7075-T6 aluminum outrigger sleeves),
   cantilevered dual bed-wing extension pull-out (155 mm extension / 55 mm
   in-shell overlap), FAA <100 Wh ultra-compact 4S1P 18650 LiFePO4 battery
   screening vs. rejected unshielded 3S LiPo pouch cells, backdrivable corner
   arm elevation vs. self-locking TR8x2, twin lid-stay Euler buckling check,
   and ISO A2-70 fastener margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m06_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   FAA <100 Wh LiFePO4 BMS/outrigger shear pin test and deployed splayed-leg
   >= 100 N bump & dual bed-wing 2.5x static proof load, strictly preserving
   ``hardware_status: "unmeasured"`` and ``bench_measurements: []``.

Writes / Validates:
- ``machines/m06/bench-prototype-pack.json``
- ``docs/M06_BENCH_PROTOTYPE.md``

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

# Six canonical functional subassemblies for M06 exploded drawings (deployed working pose)
M06_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "IATA Carry-On Hard-Shell Lower Base, Carry Handle, Latches & Luggage Wheels",
        "explode_offset_mm": [0.0, 0.0, 0.0],
        "subsystems": ["suitcase_shell"],
        "notes": "538x342x112 mm slotted PETG carry-on lower shell, flush front carry handle, twin snap latches, retractable right-end luggage pull handle, and recessed left-end rolling caster wheels.",
    },
    {
        "group_id": "G2",
        "title": "Four -14 deg Splayed Telescoping Legs, Pivots, Twist-Locks & Diagonal Struts",
        "explode_offset_mm": [0.0, 0.0, -180.0],
        "subsystems": ["telescoping_legs"],
        "notes": "Under-chassis 6061-T6 pivot pads & trunnions, four 2-stage telescoping aluminum legs splayed -14 deg along +-X, POM twist-lock collars, Shore-30A floor feet, and steel diagonal locking struts.",
    },
    {
        "group_id": "G3",
        "title": "Four Fold-Out 2-Stage Telescoping +-Y Stabilizer Outriggers",
        "explode_offset_mm": [0.0, 0.0, -320.0],
        "per_token_offset_mm": {
            "_front": [0.0, -110.0, 0.0],
            "_rear": [0.0, 110.0, 0.0],
        },
        "part_prefixes": ["leg_outrigger_"],
        "notes": "Four lower-leg 6061-T6 pivot clevises, 2-stage telescoping stabilizer sleeves & inner rods, and wide Shore-30A floor feet extending to 784 mm Y-span (fanned +-110 mm Y in exploded view).",
    },
    {
        "group_id": "G4",
        "title": "Center Washdown Pad, Hollow Floor Riser & Dual Slotted Bed Extension Wings",
        "explode_offset_mm": [0.0, -140.0, 120.0],
        "per_token_offset_mm": {
            "wing_head": [-110.0, 0.0, 0.0],
            "wing_foot": [110.0, 0.0, 0.0],
        },
        "subsystems": ["bed_and_bolsters"],
        "notes": "Closed-cell PU center changing pad, hollow flanged aluminum floor riser seated between retracted wings, and twin pocketed 6061-T6 head/foot bed wings sliding through shell slots (fanned +-110 mm X).",
    },
    {
        "group_id": "G5",
        "title": "Rear Barrel Hinge, 95-deg Clamshell Lid, Twin Locking Stays & Organizer",
        "explode_offset_mm": [0.0, 260.0, 160.0],
        "subsystems": ["suitcase_lid"],
        "notes": "Full-width 8.8 mm stainless rear barrel hinge rod, 95-deg clamshell upper PETG lid, twin 304 SS mechanical locking stays, latch keepers, and removable dual-mode interior organizer panel.",
    },
    {
        "group_id": "G6",
        "title": "Corner Turret, Mast & 2-Link Fold-Out Wipe Arm",
        "explode_offset_mm": [360.0, 0.0, 200.0],
        "subsystems": ["assist_arm"],
        "notes": "6061-T6 corner turret housing, vertical elevation mast with passive upward spring return, CNC dogbone Links 1 & 2, 8 mm steel elbow pin, and compact downward-facing silicone wipe-web roller pod.",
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


def compute_m06_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m06.json."""
    shell_w = float(cfg["shell_width_mm"])  # 342.0 mm
    max_stowed_w = float(cfg["max_stowed_width_mm"])  # 360.0 mm

    # TS-01: Stowed IATA Carry-On Width Envelope (342.0 shell + 8.2 front carry handle + 9.2 rear barrel hinge = 359.4 mm vs 360.0 mm!)
    s1 = _stackup_stats(
        "TS-01",
        "Stowed IATA Carry-On Width Envelope (vs. 360.0 mm Airline Sizer Ceiling)",
        [
            {"feature": "Lower/upper PETG carry-on shell width", "sign": 1, "nominal_mm": shell_w, "tol_plus_minus_mm": 0.70, "process": "Thermoformed / FDM PETG"},
            {"feature": "Flush front luggage carry-handle protrusion past -Y wall", "sign": 1, "nominal_mm": 8.20, "tol_plus_minus_mm": 0.30, "process": "Molded/FDM POM"},
            {"feature": "Exterior rear 8.8 mm stainless barrel hinge protrusion past +Y wall", "sign": 1, "nominal_mm": 9.20, "tol_plus_minus_mm": 0.25, "process": "Hinge mount + SS rod"},
        ],
        min_acceptable_mm=345.0,
        max_acceptable_mm=max_stowed_w,
        mitigation=(
            "CRITICAL PROTOTYPE TOLERANCE CATCH: Nominal stowed width is 359.40 mm (only 0.60 mm under 360.0 mm IATA limit), "
            "so WC max hits 360.65 mm! Recess the front carry handle 2.5 mm into the PETG front wall (or trim shell_width_mm "
            "from 342 mm to 339 mm) on physical prototype tooling to secure >= 1.85 mm WC IATA sizer clearance."
        ),
    )

    # TS-02: Main telescoping leg inner rod (14.4 mm OD) inside upper outer tube (15.6 mm ID) radial clearance
    s2 = _stackup_stats(
        "TS-02",
        "Main Telescoping Leg Inner Shaft (14.4 mm OD) Inside Upper Outer Tube (15.6 mm ID) Radial Clearance",
        [
            {"feature": "Upper 6061-T6 telescoping outer tube inner radius (15.60 / 2)", "sign": 1, "nominal_mm": 7.80, "tol_plus_minus_mm": 0.08, "process": "Drawn 6061 tube + hone"},
            {"feature": "Inner 6061-T6 telescoping leg shaft outer radius (14.40 / 2)", "sign": -1, "nominal_mm": 7.20, "tol_plus_minus_mm": 0.05, "process": "Drawn/turned rod"},
            {"feature": "Anodize buildup & thermal delta over +-15 C travel swing", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.02, "process": "Type III anodize"},
        ],
        min_acceptable_mm=0.20,
        max_acceptable_mm=0.85,
        mitigation="0.600 mm nominal radial clearance (0.45..0.75 mm WC) accepts a 0.45 mm wall split POM/PTFE anti-rattle guide sleeve paired with the POM twist-lock collar and stainless spring-pin detent.",
    )

    # TS-03: 2-stage fold-out Y-stabilizer outrigger inner rod (8.0 mm OD) inside outer sleeve (8.8 mm ID)
    s3 = _stackup_stats(
        "TS-03",
        "Fold-Out Y-Stabilizer Outrigger Inner Rod (8.0 mm OD) Inside Outer Sleeve (8.8 mm ID) Radial Clearance",
        [
            {"feature": "Outrigger outer 6061-T6 telescoping sleeve inner radius (8.80 / 2)", "sign": 1, "nominal_mm": 4.40, "tol_plus_minus_mm": 0.07, "process": "Drawn tube + ream"},
            {"feature": "Outrigger inner 6061-T6 telescoping rod outer radius (8.00 / 2)", "sign": -1, "nominal_mm": 4.00, "tol_plus_minus_mm": 0.04, "process": "Precision drawn rod"},
        ],
        min_acceptable_mm=0.15,
        max_acceptable_mm=0.65,
        mitigation="0.400 mm nominal radial clearance (0.29..0.51 mm WC) allows smooth tool-free telescoping with a 0.25 mm Delrin wiper ring and positive spring-button stop pin at full 255 mm reach.",
    )

    # TS-04: Stowed outrigger silicone foot (R=14.1 mm) radial clearance to folded upper leg tube (R=10.5 mm) at pivot offset 27.0 mm
    s4 = _stackup_stats(
        "TS-04",
        "Stowed Outrigger Silicone Foot to Folded Main Leg Tube Clearance (Inside IATA Shadow)",
        [
            {"feature": "Lower-leg outrigger clevis lateral pivot offset (out_piv_y)", "sign": 1, "nominal_mm": 27.00, "tol_plus_minus_mm": 0.15, "process": "CNC 6061-T6 clevis"},
            {"feature": "Main upper telescoping leg tube outer radius", "sign": -1, "nominal_mm": 10.50, "tol_plus_minus_mm": 0.10, "process": "Drawn 6061 tube"},
            {"feature": "Wide-stance Shore-30A outrigger foot outer radius", "sign": -1, "nominal_mm": 14.10, "tol_plus_minus_mm": 0.20, "process": "Molded silicone"},
        ],
        min_acceptable_mm=1.50,
        max_acceptable_mm=4.50,
        mitigation="2.40 mm nominal stowed gap (1.95..2.85 mm WC) prevents elastomer binding during leg fold while keeping all 4 stowed outriggers 100% inside the 560 x 360 x 230 mm carry-on shadow.",
    )

    # TS-05: Twin slotted bed-wing (18.0 mm thick) single-side vertical pass-through slot clearance (24.0 mm shell slot)
    s5 = _stackup_stats(
        "TS-05",
        "Dual Telescoping Bed Wings (18 mm) Single-Side Vertical Clearance in Lower Shell Pass-Through Slots",
        [
            {"feature": "Half-height of lower PETG shell left/right pass-through slots (24.0 / 2)", "sign": 1, "nominal_mm": 12.00, "tol_plus_minus_mm": 0.45, "process": "Trimmed PETG slot"},
            {"feature": "Half-thickness of pocketed 6061-T6 head/foot bed wing (18.0 / 2)", "sign": -1, "nominal_mm": 9.00, "tol_plus_minus_mm": 0.25, "process": "CNC 6061-T6 plate"},
            {"feature": "Internal wing guide track vertical alignment tolerance", "sign": -1, "nominal_mm": 0.00, "tol_plus_minus_mm": 0.20, "process": "Track jig"},
        ],
        min_acceptable_mm=1.00,
        max_acceptable_mm=5.00,
        mitigation="3.00 mm nominal top/bottom clearance (2.10..3.90 mm WC) prevents shell scraping during 155 mm wing deployment; add snap-in silicone brush seals at both slot mouths.",
    )

    # TS-06: Fold-out corner 2-link wipe arm vertical clearance above toddler_p95 head keep-out ceiling
    s6 = _stackup_stats(
        "TS-06",
        "Fold-Out Corner 2-Link Wipe Arm Vertical Margin Above toddler_p95 Head Keep-Out Ceiling",
        [
            {"feature": "Nominal CAD B-Rep head keep-out minimum clearance at 265 mm mast rise", "sign": 1, "nominal_mm": 19.00, "tol_plus_minus_mm": 0.60, "process": "CAD verified trajectory"},
            {"feature": "Elevation mast upper switch repeatability & turret clearance", "sign": -1, "nominal_mm": 0.00, "tol_plus_minus_mm": 0.90, "process": "Limit switch + mast"},
            {"feature": "Cantilevered Link 1+2 downward droop under 0.433 kg arm load", "sign": -1, "nominal_mm": 0.70, "tol_plus_minus_mm": 0.35, "process": "Beam compliance"},
            {"feature": "Closed-cell PU center changing pad thickness tolerance", "sign": -1, "nominal_mm": 0.00, "tol_plus_minus_mm": 1.15, "process": "PU foam pad"},
        ],
        min_acceptable_mm=12.00,
        max_acceptable_mm=None,
        mitigation="18.30 mm nominal (15.30 mm WC min) reserve above the toddler_p95 head keep-out sphere during sweep; physical upper mast hard-stop switch enforces rise-before-swing interlock.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m06_structural_and_stability_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m06: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form splayed-leg/outrigger screening, dual bed-wing cantilever, FAA <100 Wh battery, arm & fasteners."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    total_mass_kg = float(std["total_estimated_mass_kg"])  # 12.436 kg
    arm_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])  # 0.433 kg
    wing_ext_mm = float(cfg["bed_wing_extension_mm"])  # 155.0 mm
    splay_deg = float(cfg["leg_splay_x_deg"])  # 14.0 deg
    outrigger_reach_mm = float(cfg["outrigger_reach_mm"])  # 255.0 mm
    deployed_leg_h_mm = float(cfg["deployed_leg_height_mm"])  # 680.0 mm

    stab = home_fit_m06["home_stability_sim"]
    tip_n = float(stab["tip_threshold_n"])  # 128.91 N
    slide_n = float(stab["slide_threshold_n"])  # 94.92 N
    bump_tilt_deg = float(stab["max_tilt_at_100n_bump_deg"])  # 0.039 deg
    edge_lean_deg = float(stab["edge_lean_max_tilt_deg"])  # 0.014 deg
    push_h_m = float(stab["push_height_z_m"])  # 0.773 m

    # 1. Splayed-Leg + Fold-Out Y-Outrigger Stance & Sleeve Bending / Pin-Shear Audit
    # Governing lateral tip reaction shared across 2 loaded outriggers on the tipping side (conservatively 1.5 outriggers for uneven floor)
    deployed_y_span_m = 0.7844  # 784.4 mm across outer outrigger feet
    total_outrigger_vert_n = (tip_n * push_h_m) / deployed_y_span_m  # ~127.0 N
    # Conservative uneven-floor single-outrigger peak (65% of side load = ~82.6 N) at 228 mm lever past clevis hinge
    single_outrigger_peak_n = total_outrigger_vert_n * 0.65
    outrigger_arm_mm = outrigger_reach_mm - 27.0  # 228.0 mm from clevis pin to foot center
    m_outrigger_nmm = single_outrigger_peak_n * outrigger_arm_mm
    # Outer sleeve hollow cylinder OD 12.4 mm, ID 8.8 mm -> I = pi*(12.4^4 - 8.8^4)/64 = 865.9 mm^4
    i_sleeve_mm4 = math.pi * (12.4**4 - 8.8**4) / 64.0
    z_sleeve_mm3 = i_sleeve_mm4 / 6.2
    sigma_sleeve_mpa = m_outrigger_nmm / z_sleeve_mm3
    # Double-shear 5.0 mm 304 SS clevis pivot pin (tau_yield ~ 145 MPa, 2 shear planes A = 2 * 19.63 = 39.27 mm^2)
    # Couple across 14 mm clevis arm reaction -> F_pin ~ M / 14 mm
    pin_shear_force_n = m_outrigger_nmm / 14.0
    pin_area_double_mm2 = 2.0 * (math.pi * (5.0**2) / 4.0)
    pin_shear_mpa = pin_shear_force_n / pin_area_double_mm2
    pin_shear_sf = 145.0 / max(1e-6, pin_shear_mpa)

    # Diagonal locking strut Euler buckling (steel d=6.4 mm, L=175 mm conservative deployed length)
    i_strut_mm4 = math.pi * (6.4**4) / 64.0
    p_cr_strut_n = (math.pi**2) * 200_000.0 * i_strut_mm4 / (175.0**2)

    outrigger_and_stance = {
        "deployed_leg_splay_x_deg": splay_deg,
        "outrigger_reach_mm": outrigger_reach_mm,
        "deployed_foot_span_xy_mm": [793.7, 784.4],
        "mujoco_min_tip_threshold_n": tip_n,
        "mujoco_smooth_slide_threshold_n": slide_n,
        "mujoco_100n_bump_tilt_deg": bump_tilt_deg,
        "mujoco_edge_lean_tilt_deg": edge_lean_deg,
        "governing_single_outrigger_vert_load_n": round(single_outrigger_peak_n, 1),
        "outrigger_clevis_bending_moment_nm": round(m_outrigger_nmm / 1000.0, 2),
        "outrigger_sleeve_od_id_mm": [12.4, 8.8],
        "outrigger_sleeve_bending_stress_mpa": round(sigma_sleeve_mpa, 1),
        "clevis_5mm_ss_pin_double_shear_mpa": round(pin_shear_mpa, 1),
        "clevis_5mm_ss_pin_yield_sf": round(pin_shear_sf, 2),
        "diagonal_leg_strut_euler_buckling_n": round(p_cr_strut_n, 1),
        "hardware_status": "unmeasured",
        "stance_and_material_options": {
            "vertical_0deg_legs_no_outriggers_rejected": {
                "mujoco_tip_n": 46.88,
                "bump_100n_tilt_deg": 18.983,
                "passes_100n_home_gate": False,
                "verdict": "REJECTED — Wave 7 vertical stance tipped at 46.9 N (18.98 deg bump tilt), failing the >= 100 N residential nursery stability gate",
            },
            "petg_plastic_outrigger_arms_rejected": {
                "material_yield_mpa": 50.0,
                "bending_safety_factor": round(50.0 / sigma_sleeve_mpa, 2),
                "passes_structural_margin": False,
                "verdict": f"REJECTED — FDM PETG/ABS outrigger tubes yield immediately under uneven-floor 129 N tip reaction (SF = {50.0 / sigma_sleeve_mpa:.2f} < 1.0)",
            },
            "splayed_14deg_6061_t6_outriggers_recommended": {
                "material_yield_mpa": 276.0,
                "mujoco_tip_n": tip_n,
                "bump_100n_tilt_deg": bump_tilt_deg,
                "bending_safety_factor": round(276.0 / sigma_sleeve_mpa, 2),
                "passes_100n_home_gate": True,
                "passes_structural_margin": True,
                "verdict": (
                    f"RECOMMENDED — -14 deg X-splay + 255 mm 6061-T6 fold-out Y-outriggers raise MuJoCo tip resistance to {tip_n:.1f} N "
                    f"(0.039 deg at 100 N bump, 12.44 kg <= 15 kg one-hand carry); sleeve SF = {276.0 / sigma_sleeve_mpa:.2f} at full tip "
                    f"(upgrade to 7075-T6 or 14 mm OD tube for >= 2.5x proof reserve during BTP-08)."
                ),
            },
        },
    }

    # 2. Cantilevered Dual Telescoping Bed-Wing Extension Bending & Track Pull-Out
    wing_total_len_mm = 210.0
    in_shell_overlap_mm = wing_total_len_mm - wing_ext_mm  # 55.0 mm!
    # Governing live load on either head or foot wing: 4.5 kg limb/head share + 40 N caregiver press = 84.15 N
    wing_work_n = 4.5 * g + 40.0
    wing_proof_n = 2.5 * wing_work_n
    load_arm_mm = 85.0
    m_wing_work_nm = wing_work_n * (load_arm_mm / 1000.0)
    m_wing_proof_nm = wing_proof_n * (load_arm_mm / 1000.0)
    # Short 55 mm in-shell overlap amplifies front guide-rail reaction by (85 + 55) / 55 = 2.55x!
    r_front_total_work_n = wing_work_n * (load_arm_mm + in_shell_overlap_mm) / in_shell_overlap_mm
    r_front_per_track_work_n = r_front_total_work_n / 2.0
    r_front_per_track_proof_n = (wing_proof_n * (load_arm_mm + in_shell_overlap_mm) / in_shell_overlap_mm) / 2.0
    # Pocketed 6061-T6 plate (2x 20 mm rims + 10 mm rib = 50 mm solid web, 18 mm deep)
    b_eff_mm = 50.0
    h_wing_mm = 18.0
    i_wing_mm4 = b_eff_mm * (h_wing_mm**3) / 12.0
    sigma_wing_proof_mpa = (m_wing_proof_nm * 1000.0) * (h_wing_mm / 2.0) / i_wing_mm4
    sf_wing_yield = 276.0 / sigma_wing_proof_mpa
    tip_defl_wing_mm = (wing_work_n * (load_arm_mm**3)) / (3.0 * 69_000.0 * i_wing_mm4)

    bed_wing_cantilever = {
        "wing_total_length_mm": wing_total_len_mm,
        "deployed_extension_mm": wing_ext_mm,
        "in_shell_rail_overlap_mm": round(in_shell_overlap_mm, 1),
        "overlap_amplification_ratio": round((load_arm_mm + in_shell_overlap_mm) / in_shell_overlap_mm, 2),
        "working_load_n": round(wing_work_n, 2),
        "proof_load_2_5x_n": round(wing_proof_n, 2),
        "working_cantilever_moment_nm": round(m_wing_work_nm, 2),
        "proof_cantilever_moment_nm": round(m_wing_proof_nm, 2),
        "per_track_front_reaction_working_n": round(r_front_per_track_work_n, 1),
        "per_track_front_reaction_proof_n": round(r_front_per_track_proof_n, 1),
        "pocketed_al_proof_bending_stress_mpa": round(sigma_wing_proof_mpa, 2),
        "pocketed_al_yield_sf_at_2_5x_proof": round(sf_wing_yield, 1),
        "working_tip_deflection_mm": round(tip_defl_wing_mm, 4),
        "positive_mechanical_detent_required": True,
        "hardware_status": "unmeasured",
        "notes": (
            f"At {wing_ext_mm:.0f} mm extension only {in_shell_overlap_mm:.0f} mm stays inside the carry-on shell, creating a "
            f"{(load_arm_mm + in_shell_overlap_mm) / in_shell_overlap_mm:.2f}x reaction couple ({r_front_per_track_work_n:.1f} N/rail working, "
            f"{r_front_per_track_proof_n:.1f} N/rail proof). Steel-backed aluminum guide tracks (>= 250 N/pair) and positive spring-pin "
            f"detent locks are mandatory on both head and foot wings."
        ),
    }

    # 3. Ultra-Compact 12 V Airline Carry-On Battery Screening (<= 100 Wh FAA Limit)
    lifepo4_v = 12.8
    lifepo4_ah = 1.6
    lifepo4_wh = lifepo4_v * lifepo4_ah  # 20.48 Wh (well below 100 Wh FAA carry-on cap!)
    avg_cycle_wh = 0.40  # Compact 2-DOF corner arm + wipe feed
    est_cycles_80pct_dod = int((lifepo4_wh * 0.80) / avg_cycle_wh)

    battery_screening = {
        "faa_carryon_limit_wh": 100.0,
        "analytical_cycle_energy_wh": avg_cycle_wh,
        "mandatory_protections": [
            "5 A automotive blade fuse inline at battery positive terminal",
            "4S BMS with over-current, under-voltage, cell-balance, and 45 C NTC thermal cutoff",
            "Tool-free removable battery cartridge for airline security inspection & USB-C/12 V external charging",
            "IP54 gasketed rear aluminum sub-enclosure isolating battery bay from changing pad",
        ],
        "hardware_status": "unmeasured",
        "chemistry_options": {
            "3S_LiPo_pouch_unshielded_rejected": {
                "nominal_voltage_v": 11.1,
                "energy_wh": 33.3,
                "safe_for_nursery_enclosure": False,
                "verdict": "REJECTED — unshielded soft-pouch LiPo risks swelling, baggage crush damage, and thermal runaway inside a travel changing case",
            },
            "4S1P_18650_LiFePO4_recommended": {
                "nominal_voltage_v": lifepo4_v,
                "capacity_ah": lifepo4_ah,
                "energy_wh": round(lifepo4_wh, 2),
                "faa_carryon_under_100wh": lifepo4_wh < 100.0,
                "estimated_cycles_at_80pct_dod": est_cycles_80pct_dod,
                "safe_for_nursery_enclosure": True,
                "verdict": f"RECOMMENDED — cylindrical steel-can LiFePO4 ({lifepo4_wh:.1f} Wh << 100 Wh FAA carry-on cap, ~{est_cycles_80pct_dod} analytical cycles, unmeasured)",
            },
            "12V_5A_isolated_wall_adapter_primary_or_failover": {
                "nominal_voltage_v": 12.0,
                "max_current_a": 5.0,
                "safe_for_nursery_enclosure": True,
                "verdict": "RECOMMENDED — IEC 62368-1 Class II travel adapter powers stationary hotel/home changing with zero onboard cell heat",
            },
        },
    }

    # 4. Backdrivable Corner Arm Elevation & Twin Clamshell Lid-Stay Slam Arrest
    arm_weight_n = arm_mass_kg * g
    upward_spring_n = 12.0
    net_retract_n = upward_spring_n - arm_weight_n
    leadscrew_options: dict[str, dict[str, Any]] = {}
    for opt_name, lead_mm, d_m_mm, mu_eff, verdict_note in (
        ("TR8x2_single_start", 2.0, 7.0, 0.15, "REJECTED — self-locking (tan_lambda < mu); blocks passive upward spring retraction on 12 V power cut"),
        ("TR8x8_4start_pom_nut", 8.0, 7.0, 0.15, "ACCEPTABLE — backdrivable under 12 N upward spring with low-friction POM nut"),
        ("rack_and_pinion_or_SFU1204_recommended", 4.0, 12.0, 0.03, "RECOMMENDED — ~90% backdrive efficiency guarantees instant passive upward mast retraction away from occupant"),
    ):
        tan_lam = lead_mm / (math.pi * d_m_mm)
        leadscrew_options[opt_name] = {
            "lead_mm": lead_mm,
            "pitch_dia_mm": d_m_mm,
            "tan_lambda": round(tan_lam, 4),
            "assumed_mu": mu_eff,
            "backdrivable": tan_lam > mu_eff,
            "verdict": verdict_note,
        }

    # Twin 6.0 mm steel clamshell lid stays (L = 148 mm)
    stay_d_mm = 6.0
    stay_l_mm = 148.0
    i_stay_mm4 = math.pi * (stay_d_mm**4) / 64.0
    p_cr_per_stay_n = (math.pi**2) * 200_000.0 * i_stay_mm4 / (stay_l_mm**2)
    lid_bump_n = 80.0
    axial_bump_per_stay_n = (lid_bump_n * 2.2) / 2.0
    stay_buckling_sf = p_cr_per_stay_n / axial_bump_per_stay_n

    assist_arm_and_lid_stays = {
        "overhead_moving_arm_mass_kg": round(arm_mass_kg, 3),
        "arm_gravity_load_n": round(arm_weight_n, 2),
        "constant_force_upward_spring_n": upward_spring_n,
        "net_passive_upward_retract_force_n": round(net_retract_n, 2),
        "leadscrew_options": leadscrew_options,
        "lid_stay_rod_dia_mm": stay_d_mm,
        "lid_stay_length_mm": stay_l_mm,
        "euler_buckling_per_stay_n": round(p_cr_per_stay_n, 1),
        "accidental_80n_bump_axial_per_stay_n": round(axial_bump_per_stay_n, 1),
        "lid_stay_buckling_sf": round(stay_buckling_sf, 1),
        "hardware_status": "unmeasured",
    }

    # 5. ISO A2-70 Fastener Joint Schedule
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "4x Under-chassis leg pivot pads & trunnions to lower PETG shell (with Al backing plates)",
            "fastener": "M4x16 ISO 7380 A2-70 + 6061 internal spreader plate + nyloc nuts",
            "qty": 16,
            "governing_load_n": round((total_mass_kg + 12.5) * g * 2.5, 1),
            "per_bolt_working_shear_n": round(((total_mass_kg + 12.5) * g) / 16.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, ((total_mass_kg + 12.5) * g * 2.5) / 8.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "4x Fold-out Y-stabilizer outrigger clevises & stainless spring-pin detent locks",
            "fastener": "M5x18 304 SS clevis pivot pins + Ø5 mm spring detent lock buttons",
            "qty": 16,
            "governing_load_n": round(pin_shear_force_n, 1),
            "per_bolt_working_shear_n": round(single_outrigger_peak_n, 1),
            "analytical_safety_factor": round(pin_shear_sf, 2),
            "recommended_torque_nm": 3.2,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Dual head/foot bed-wing guide tracks & center pad riser flange to lower shell",
            "fastener": "M4x14 ISO 7380 A2-70 + internal aluminum reinforcement strips + nylocs",
            "qty": 12,
            "governing_load_n": round(r_front_per_track_proof_n * 2.0, 1),
            "per_bolt_working_shear_n": round(r_front_total_work_n / 6.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, r_front_per_track_proof_n / 2.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Rear clamshell barrel hinge mounts & twin locking lid stay brackets",
            "fastener": "M4x12 ISO 7380 A2-70 + stainless washer plates",
            "qty": 12,
            "governing_load_n": round(lid_bump_n * 2.5, 1),
            "per_bolt_working_shear_n": round((lid_bump_n + 30.0) / 6.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, (lid_bump_n * 2.5) / 6.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "Front carry handle, snap latches, luggage caster wheels & corner turret mount",
            "fastener": "M4x14 ISO 4762 A2-70 + fender washers",
            "qty": 14,
            "governing_load_n": round(total_mass_kg * g * 2.5, 1),
            "per_bolt_working_shear_n": round(total_mass_kg * g / 4.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, total_mass_kg * g * 2.5 / 4.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "splayed_legs_and_outrigger_stability": outrigger_and_stance,
        "dual_bed_wing_cantilever": bed_wing_cantilever,
        "battery_pack_and_faa_carryon_screening": battery_screening,
        "assist_arm_and_lid_stays": assist_arm_and_lid_stays,
        "fastener_joints": fastener_joints,
    }


def build_m06_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M06 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "Corner Fold-Out 2-Link Wipe Arm Stall-Force & Pinch Limit Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-50 N calibrated digital force gauge with compliant Shore-30A anvil across perineal sweep arc.",
            "procedure": [
                "Command shoulder yaw and elbow sweep against the stationary force gauge across 10 trials at nominal sweep speed.",
                "Verify motor driver current-limit stall cutoff and Link-2 compliance cap sustained opposing contact below 10 N.",
            ],
            "acceptance_criteria": "Peak transient contact <= 15 N and sustained contact <= 10 N across all arm joints; zero pinch shear gaps at corner turret.",
        },
        {
            "test_id": "BTP-02",
            "title": "12 V Power-Loss Passive Upward Mast Retraction & Mechanical Leg/Lid-Stay Lock Verification",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Switched 12 V DC cut relay, optical travel timer, and 0-100 N push gauge on open 95-deg lid and deployed legs.",
            "procedure": [
                "Position 2-link arm mid-sweep over inert toddler mannequin and open 12 V power bus; measure passive upward spring retraction time.",
                "With power cut, apply 80 N downward bump to open clamshell lid and verify twin mechanical stays arrest slam with zero release.",
            ],
            "acceptance_criteria": "Arm retracts passively upward away from mannequin within <= 0.6 s on power cut (zero downward drift); lid stays and leg struts remain positively locked.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop & Clamshell Lid-Stay Interlock Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Dual-channel oscilloscope across hardware safety relay, lid-open limit switch, and 12 V motor bus.",
            "procedure": [
                "Trigger physical E-stop switch during active arm sweep and measure elapsed time until motor bus drops below 1 V.",
                "Disengage lid-open detent switch slightly and verify hardware interlock immediately interrupts actuator power.",
            ],
            "acceptance_criteria": "Hardware cutoff latency <= 50 ms from E-stop or lid-interlock actuation, independent of microcontroller firmware.",
        },
        {
            "test_id": "BTP-04",
            "title": "Non-Pressurized Wipe Cartridge Confirmation & 4S LiFePO4 Thermal Cutoff Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Type-K thermocouple probe, IR thermal camera, and controlled BMS NTC thermal chamber fixture.",
            "procedure": [
                "Confirm M06 uses unheated pre-moistened continuous wipe-web cartridge (zero heated water jets or pressurized pneumatic bladders).",
                "Verify 4S1P LiFePO4 BMS 45 C NTC cutoff opens discharge path before rear housing exterior exceeds 40 C under continuous load.",
            ],
            "acceptance_criteria": "Zero scald/pressurized-spray path present; exterior shell temperature remains <= 40 C and BMS trips cleanly at 45 C NTC setpoint.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & electrical wiring inspection.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M06 travel suitcase changer.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Travel Hard-Shell Cleanability, Wing-Slot Brush Seal & Wipe Cartridge Isolation Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV tracer simulant, blacklight inspection lamp, and disinfectant wipes.",
            "procedure": [
                "Apply viscous tracer along center pad perimeter and dual wing slots; execute 10 wipe-down, wing-retract, and carry-on closure cycles.",
                "Inspect rear arm turret bay, removable battery bay, and quick-release wipe roller spools for seepage or soiled web back-feed.",
            ],
            "acceptance_criteria": "Zero tracer ingress into battery bay or corner turret motor; compact wipe cartridge detaches tool-free for washdown.",
        },
        {
            "test_id": "BTP-07",
            "title": "FAA <100 Wh LiFePO4 BMS/Fuse Short-Circuit & Outrigger Clevis Detent Pin Shear Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "DC load bank, 5 A fuse harness, isolated 12 V / 5 A travel adapter, and 0-500 N universal test fixture on single outrigger leg.",
            "procedure": [
                "Verify 4S1P LiFePO4 BMS over-current/short-circuit protection and 5 A blade fuse coordination; confirm tool-free pack removal for carry-on inspection.",
                "Load a single deployed Y-stabilizer outrigger foot vertically to 210 N (2.5x single-outrigger working load) and verify clevis pin, detent button, and 6061-T6 sleeve survive with zero permanent set.",
            ],
            "acceptance_criteria": "BMS trips cleanly on overload with <= 10 C housing rise; outrigger assembly holds 210 N static proof with <= 0.25 mm permanent set and zero detent pop-out.",
        },
        {
            "test_id": "BTP-08",
            "title": "Deployed Splayed-Leg >= 100 N Lateral Bump Stability, IATA Sizer Check & Dual Bed-Wing 2.5x Proof Load",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "560 x 360 x 230 mm rigid IATA sizer box, 0-250 N push-pull gauge, digital inclinometer, 210 N wing deadweights, and 12.5 kg inert toddler mannequin.",
            "procedure": [
                "Stow M06 completely and verify slide-in fit inside the 560 x 360 x 230 mm rigid IATA carry-on sizer box (confirming TS-01 handle recess fix).",
                "Deploy splayed legs + 4 Y-outriggers on smooth tile with 12.5 kg inert mannequin; apply 100 N horizontal deck-edge bump in all 4 directions (+/-X, +/-Y) and 100 N down / 50 N out edge lean.",
                "Extend both head and foot bed wings to 155 mm locked detents and apply 210 N (2.5x working load) per wing for 15 minutes.",
            ],
            "acceptance_criteria": "Clean IATA sizer drop-in; deployed 100 N bump tilt < 3.0 deg in all 4 directions without foot lift; bed wings show <= 1.0 mm working sag, <= 0.15 mm permanent set, and detent pins resist >= 100 N axial push-in.",
        },
    ]


def build_m06_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M06 portable travel suitcase bench-prototype package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m06.json").read_text(encoding="utf-8"), source="configs/m06.json")
    profile = load_machine_profile(base, "m06")
    evidence = load_subsystem_evidence(base, "m06")
    sb_raw = loads_strict_json((base / "machines" / "m06" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m06/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m06 = next(r for r in home_fit["machines"] if r["machine_id"] == "m06")

    stackups = compute_m06_tolerance_stackups(cfg)
    loads = compute_m06_structural_and_stability_calcs(cfg, profile, home_fit_m06)
    protocol = build_m06_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m06_bed_wing_head", "material": "aluminum_6061", "thickness_mm": 18.0, "process": "3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 slide holes)"},
        {"dxf_name": "m06_bed_wing_foot", "material": "aluminum_6061", "thickness_mm": 18.0, "process": "3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 slide holes)"},
        {"dxf_name": "m06_center_pad_riser_blank", "material": "aluminum_6061", "thickness_mm": 3.0, "process": "Laser / waterjet sheet + brake (inner flange cutout + 4 base bolt holes)"},
        {"dxf_name": "m06_lid_organizer_panel", "material": "petg", "thickness_mm": 8.0, "process": "CNC router / laser-cut PETG sheet (6 perimeter holes)"},
        {"dxf_name": "m06_lid_locking_stay_left", "material": "steel", "thickness_mm": 4.0, "process": "Laser-cut 304 SS mechanical stay blank (2x 5.2 mm pivot bores)"},
        {"dxf_name": "m06_lid_locking_stay_right", "material": "steel", "thickness_mm": 4.0, "process": "Laser-cut 304 SS mechanical stay blank (2x 5.2 mm pivot bores)"},
        {"dxf_name": "m06_leg_pivot_pad_left_front", "material": "aluminum_6061", "thickness_mm": 5.6, "process": "Waterjet / CNC mounting boss (2x 4.5 mm M4 bores)"},
        {"dxf_name": "m06_leg_pivot_pad_left_rear", "material": "aluminum_6061", "thickness_mm": 5.6, "process": "Waterjet / CNC mounting boss (2x 4.5 mm M4 bores)"},
        {"dxf_name": "m06_leg_pivot_pad_right_front", "material": "aluminum_6061", "thickness_mm": 5.6, "process": "Waterjet / CNC mounting boss (2x 4.5 mm M4 bores)"},
        {"dxf_name": "m06_leg_pivot_pad_right_rear", "material": "aluminum_6061", "thickness_mm": 5.6, "process": "Waterjet / CNC mounting boss (2x 4.5 mm M4 bores)"},
        {"dxf_name": "m06_leg_outrigger_clevis_left_front", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore)"},
        {"dxf_name": "m06_leg_outrigger_clevis_left_rear", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore)"},
        {"dxf_name": "m06_leg_outrigger_clevis_right_front", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore)"},
        {"dxf_name": "m06_leg_outrigger_clevis_right_rear", "material": "aluminum_6061", "thickness_mm": 6.0, "process": "CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore)"},
        {"dxf_name": "m06_assist_arm_link1", "material": "aluminum_6061", "thickness_mm": 9.0, "process": "Waterjet / CNC mill (155 mm dogbone link 1 + 16.8/8.5 mm bores)"},
        {"dxf_name": "m06_assist_arm_link2", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (145 mm dogbone link 2 + 8.5/6.5 mm bores)"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m06",
        "code": "M06",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m06["home_tier"],
        "home_track": home_fit_m06["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m06.json",
            "source_profile": "machines/m06/profile.json",
            "source_sub_bom": "machines/m06/sub-bom.json",
            "source_evidence": "machines/m06/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m06["gates"]["doorway_pass"]),
            "single_person_carryable": bool(home_fit_m06["gates"]["single_person_carryable"]),
            "mujoco_tip_threshold_n": float(home_fit_m06["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m06["home_stability_sim"]["slide_threshold_n"]),
        },
        "subassembly_groups": list(M06_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m06/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m06/bench-prototype-pack.json")
    return pack


def validate_m06_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M06 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m06 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m06/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m06/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m06":
        raise SchemaValidationError("bench_pack.machine_id must be 'm06'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m06 bench_test_protocol must contain at least 6 procedures")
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
            f"m06 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m06 structural_and_drive_calculations.fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Outrigger & stance safety invariants
    stance_opts = loads["splayed_legs_and_outrigger_stability"]["stance_and_material_options"]
    if stance_opts["vertical_0deg_legs_no_outriggers_rejected"]["passes_100n_home_gate"] is not False:
        raise SchemaValidationError("M06 vertical_0deg_legs_no_outriggers_rejected must be flagged failing 100 N home gate")
    if stance_opts["petg_plastic_outrigger_arms_rejected"]["passes_structural_margin"] is not False:
        raise SchemaValidationError("M06 petg_plastic_outrigger_arms_rejected must be flagged failing structural margin")
    if stance_opts["splayed_14deg_6061_t6_outriggers_recommended"]["passes_100n_home_gate"] is not True:
        raise SchemaValidationError("M06 splayed_14deg_6061_t6_outriggers_recommended must pass 100 N home gate")
    if loads["splayed_legs_and_outrigger_stability"].get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M06 splayed_legs_and_outrigger_stability hardware_status must remain 'unmeasured'")

    # Dual bed-wing detent safety invariant
    wing = loads["dual_bed_wing_cantilever"]
    if wing.get("positive_mechanical_detent_required") is not True:
        raise SchemaValidationError("M06 dual_bed_wing_cantilever must require positive mechanical detents")
    if wing.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M06 dual_bed_wing_cantilever hardware_status must remain 'unmeasured'")

    # Battery safety invariants: unshielded 3S LiPo must be rejected; 4S1P LiFePO4 recommended & <100 Wh FAA
    batt = loads["battery_pack_and_faa_carryon_screening"]
    if batt.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M06 battery_pack_and_faa_carryon_screening hardware_status must remain 'unmeasured'")
    chem = batt["chemistry_options"]
    if chem["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"] is not False:
        raise SchemaValidationError("M06 3S_LiPo_pouch_unshielded_rejected must be flagged unsafe")
    if chem["4S1P_18650_LiFePO4_recommended"]["safe_for_nursery_enclosure"] is not True:
        raise SchemaValidationError("M06 4S1P_18650_LiFePO4_recommended must be flagged safe_for_nursery_enclosure=True")
    if chem["4S1P_18650_LiFePO4_recommended"]["faa_carryon_under_100wh"] is not True:
        raise SchemaValidationError("M06 4S1P_18650_LiFePO4_recommended must remain strictly under 100 Wh FAA carry-on limit")

    # Backdrivability safety invariant on corner arm elevation
    screws = loads["assist_arm_and_lid_stays"]["leadscrew_options"]
    if screws["TR8x2_single_start"]["backdrivable"] is not False:
        raise SchemaValidationError("M06 TR8x2_single_start must be flagged backdrivable=False")
    if screws["rack_and_pinion_or_SFU1204_recommended"]["backdrivable"] is not True:
        raise SchemaValidationError("M06 rack_and_pinion_or_SFU1204_recommended must be flagged backdrivable=True")
    if loads["assist_arm_and_lid_stays"].get("hardware_status") != "unmeasured":
        raise SchemaValidationError("M06 assist_arm_and_lid_stays hardware_status must remain 'unmeasured'")

    if root is not None:
        fresh = build_m06_bench_pack(root)
        if data != fresh:
            raise SchemaValidationError(
                "machines/m06/bench-prototype-pack.json is stale; run `python3 -m diaper_machines.bench_pack --machine m06 --generate`"
            )
    return data


def render_m06_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render the clean, honest human-readable M06 Bench-Prototype Engineering Dossier."""
    snap = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    out = loads["splayed_legs_and_outrigger_stability"]
    wing = loads["dual_bed_wing_cantilever"]
    batt = loads["battery_pack_and_faa_carryon_screening"]
    arm = loads["assist_arm_and_lid_stays"]
    sb = pack["status_boundary"]

    lines: list[str] = [
        "# M06 Portable Carry-On TravelSuitcase — Bench-Prototype Engineering Package",
        "",
        "> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  ",
        f"> `simulation_only: {str(sb['simulation_only']).lower()}` | "
        f"`physical_operation_authorized: {str(sb['physical_operation_authorized']).lower()}` | "
        f"`manufacturing_release: {str(sb['manufacturing_release']).lower()}` | "
        f"`human_review_required: {str(sb['human_review_required']).lower()}` | "
        f"`ordinary_task_benchmarks_accepted_as_proof: {str(sb['ordinary_task_benchmarks_accepted_as_proof']).lower()}`  ",
        "> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and floating-base MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, outrigger detent pins, 12 V LiFePO4 BMS cutoffs, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).",
        "",
        "## 1. Reconciled M06 Carry-On & Deployed Baseline",
        "",
        "| Metric | Value | Source |",
        "| --- | ---: | --- |",
        f"| Home-Fit Tier & Track | `{pack['home_fit_tier']}` / `{pack['home_track']}` | `machines/home-fit-summary.json` |",
        f"| Reconciled CAD Parts (`standard_tabbed`) | `{snap['total_parts']}` (`{snap['fabricated_parts']}` fab, `{snap['printable_parts']}` printable, `{snap['cots_modeled_parts']}` COTS, `{snap['soft_consumable_parts']}` soft) | `machines/m06/sub-bom.json` |",
        f"| Printable STL Export Count | `{snap['printable_stl_export_count']}` (PrusaSlicer manifold-checked) | `machines/m06/profile.json` |",
        f"| Estimated Dry Mass (One-Hand Carryable `<= 15 kg`) | `{snap['total_estimated_mass_kg']:.3f} kg` (`single_person_carryable: {str(snap['single_person_carryable']).lower()}`) | `machines/m06/profile.json` |",
        f"| Overhead Moving Arm Mass (`assist_arm`) | `{snap['overhead_moving_mass_kg']:.3f} kg` (`<= 0.75 kg` home cap) | `machines/m06/profile.json` |",
        f"| Stowed IATA Carry-On Envelope (`<= 560 x 360 x 230 mm`) | `{snap['stowed_footprint_mm'][0]:.1f} x {snap['stowed_footprint_mm'][1]:.1f} x {snap['stowed_footprint_mm'][2]:.1f} mm` (`doorway_pass: {str(snap['doorway_pass']).lower()}`) | `machines/m06/profile.json` |",
        f"| Deployed Footprint (Splayed Legs + Outriggers + Wings) | `{snap['deployed_footprint_mm'][0]:.1f} x {snap['deployed_footprint_mm'][1]:.1f} x {snap['deployed_footprint_mm'][2]:.1f} mm` | `machines/m06/profile.json` |",
        f"| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `{snap['mujoco_tip_threshold_n']:.2f} N` (`{out['mujoco_100n_bump_tilt_deg']:.3f} deg` @ 100 N bump), Smooth Slide `{snap['mujoco_slide_threshold_n']:.2f} N`, Edge Lean `{out['mujoco_edge_lean_tilt_deg']:.3f} deg` | `machines/home-fit-summary.json` |",
        f"| Multi-Layer CNC/Laser DXF Profiles | `{len(pack['dxf_plate_catalog'])}` R2010 DXFs (`OUTER_PROFILE`, `INNER_CUTOUTS`, `HOLES`) | `builds/m06_bench_pack/dxf/` |",
        "",
        "## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)",
        "",
        "Generated in the deployed working stance (`-14 deg` splayed legs + extended `255 mm` Y-outriggers + `95 deg` lid + `155 mm` extended head/foot wings + elevated corner arm) via `python3 scripts/build_m06_bench_pack.py` (`builds/m06_bench_pack/drawings/`).",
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
        "## 4. Splayed-Leg + Fold-Out Y-Outrigger Stability & Structural Screening (Analytical — Unmeasured)",
        "",
        "### 4.1 Stance Architecture & Outrigger Sleeve Material Screening",
        f"- **Deployed foot stance:** `{out['deployed_foot_span_xy_mm'][0]:.1f} x {out['deployed_foot_span_xy_mm'][1]:.1f} mm` (`-{out['deployed_leg_splay_x_deg']:.0f} deg` X-splay + `{out['outrigger_reach_mm']:.0f} mm` Y-outriggers).",
        f"- **Uneven-floor governing single-outrigger peak load (at `{out['mujoco_min_tip_threshold_n']:.1f} N` tip):** `{out['governing_single_outrigger_vert_load_n']:.1f} N` vertical -> `{out['outrigger_clevis_bending_moment_nm']:.2f} N·m` moment at clevis -> `{out['outrigger_sleeve_bending_stress_mpa']:.1f} MPa` bending stress in `Ø12.4 x 1.8 mm` sleeve.",
        f"- **Clevis `Ø5.0 mm` 304 SS double-shear pivot pin:** `{out['clevis_5mm_ss_pin_double_shear_mpa']:.1f} MPa` shear stress (analytical `SF = {out['clevis_5mm_ss_pin_yield_sf']:.2f}`); diagonal steel leg struts Euler buckling = `{out['diagonal_leg_strut_euler_buckling_n']:.1f} N` per strut.",
        "",
        "| Stance / Material Candidate | Key Metric | Analytical Verdict |",
        "| --- | --- | --- |",
    ])
    for opt_k, opt in out["stance_and_material_options"].items():
        metric = (
            f"tip `{opt['mujoco_tip_n']:.1f} N`, bump `{opt['bump_100n_tilt_deg']:.3f} deg`"
            if "mujoco_tip_n" in opt
            else f"`SF = {opt['bending_safety_factor']:.2f}` (`Sy = {opt['material_yield_mpa']:.0f} MPa`)"
        )
        lines.append(f"| `{opt_k}` | {metric} | {opt['verdict']} |")

    lines.extend([
        "",
        "### 4.2 Dual Cantilevered Bed-Wing Extension (`155 mm` Stroke / `55 mm` Overlap)",
        f"- **In-shell rail overlap:** `{wing['in_shell_rail_overlap_mm']:.1f} mm` (`{wing['overlap_amplification_ratio']:.2f}x` front-rail reaction amplification!).",
        f"- **Working / 2.5x Proof Load:** `{wing['working_load_n']:.1f} N` / `{wing['proof_load_2_5x_n']:.1f} N` -> `{wing['per_track_front_reaction_working_n']:.1f} N/rail` working (`{wing['per_track_front_reaction_proof_n']:.1f} N/rail` proof).",
        f"- **Pocketed 6061-T6 Wing Plate:** Proof bending stress `{wing['pocketed_al_proof_bending_stress_mpa']:.2f} MPa` (`SF = {wing['pocketed_al_yield_sf_at_2_5x_proof']:.1f}`), elastic tip sag `{wing['working_tip_deflection_mm']:.4f} mm`.",
        f"- **Mandatory Detent Note:** {wing['notes']}",
        "",
        "### 4.3 FAA `< 100 Wh` Travel Battery Screening & Passive Arm Retraction",
        f"- **Mandatory 12 V protections (unmeasured):** {'; '.join(batt['mandatory_protections'])}.",
        "",
        "| Power / Chemistry Candidate | Nominal Rating | Safe for Travel Nursery Shell? | Analytical Verdict |",
        "| --- | --- | --- | --- |",
    ])
    for opt_k, opt in batt["chemistry_options"].items():
        rating = f"`{opt['nominal_voltage_v']:.1f} V / {opt['energy_wh']:.1f} Wh`" if "energy_wh" in opt else f"`{opt['nominal_voltage_v']:.1f} V / {opt['max_current_a']:.1f} A`"
        lines.append(f"| `{opt_k}` | {rating} | `{opt['safe_for_nursery_enclosure']}` | {opt['verdict']} |")

    lines.extend([
        "",
        f"- **Corner 2-Link Assist Arm (`{arm['overhead_moving_arm_mass_kg']:.3f} kg`, `{arm['arm_gravity_load_n']:.2f} N`):** `{arm['constant_force_upward_spring_n']:.1f} N` upward constant-force spring yields `+{arm['net_passive_upward_retract_force_n']:.2f} N` net passive upward retraction away from the occupant.",
        f"- **Twin `Ø{arm['lid_stay_rod_dia_mm']:.1f} mm` Clamshell Lid Stays (`L = {arm['lid_stay_length_mm']:.0f} mm`):** Euler buckling = `{arm['euler_buckling_per_stay_n']:.1f} N/stay` (`SF = {arm['lid_stay_buckling_sf']:.1f}` vs. accidental 80 N lid bump).",
        "",
        "| Arm Elevation Drive Candidate | `tan(lambda)` vs. `mu` | Backdrivable? | Analytical Verdict |",
        "| --- | --- | --- | --- |",
    ])
    for opt_k, opt in arm["leadscrew_options"].items():
        lines.append(f"| `{opt_k}` | `{opt['tan_lambda']:.4f}` vs `{opt['assumed_mu']:.2f}` | `{opt['backdrivable']}` | {opt['verdict']} |")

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
        "## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`16` Profiles)",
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
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "`structural_carryon_bench`"
        lines.append(f"| `{btp['test_id']}` | {fn} | {btp['title']} | `{btp['hardware_status']}` | {btp['acceptance_criteria']} |")

    lines.extend([
        "",
        "## 7. Reproduction Commands",
        "",
        "```bash",
        "# Regenerate & verify M06 bench-prototype JSON + Markdown dossier (stock python3)",
        "python3 -m diaper_machines.bench_pack --machine m06 --generate",
        "python3 -m diaper_machines.bench_pack --machine m06 --check",
        "",
        "# Build fail-closed M06 drawings, 7 STEPs, 16 multi-layer DXFs, 11 PrusaSlicer-verified STLs & CSV schedules",
        ".venv/bin/python scripts/build_m06_bench_pack.py",
        "```",
        "",
    ])
    return "\n".join(lines)


def write_m06_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate, validate, and write M06 bench-prototype JSON and Markdown dossier."""
    base = root or _repo_root()
    pack = build_m06_bench_pack(base)
    validate_m06_bench_pack(pack, root=base)
    json_path = base / "machines" / "m06" / "bench-prototype-pack.json"
    md_path = base / "docs" / "M06_BENCH_PROTOTYPE.md"
    write_json_clean(json_path, pack)
    md_text = render_m06_bench_pack_markdown(pack)
    validate_no_host_paths(md_text, source="docs/M06_BENCH_PROTOTYPE.md")
    _check_no_currency(md_text, "docs/M06_BENCH_PROTOTYPE.md")
    md_path.write_text(md_text, encoding="utf-8")
    return pack
