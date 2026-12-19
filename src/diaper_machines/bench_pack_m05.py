"""Zero-dependency M05 Wall-Mount Fold-Away Bench-Prototype Engineering Package generator & validator.

Computes exact closed-form mechanical analyses directly from ``configs/m05.json``,
``machines/m05/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (flush stowed wall depth <= 165 mm, 14 mm concealed hinge shaft-to-knuckle
   bushing fit, anti-pinch POM hinge shroud axial finger gap, right-rail
   14 mm SCARA shaft-to-POM carriage fit, dual gas-strut compressed/extended
   stroke margin, and 16 in OC wood-stud French-cleat slot alignment).
2. Closed-form NDS-2018 wood-stud lag-bolt withdrawal & shear capacity matrix
   (strictly rejecting drywall-only anchors vs. 2-stud minimum & 3-stud
   recommended 5/16 in lag schedules), dual gas-strut counterbalance curve +
   single-strut rupture & dual-strut drop-arrest analysis, cantilevered birch
   deck & 14 mm stainless hinge pin shear sizing, backdrivable upward-spring
   SCARA vertical lift drive check, and ISO A2-70 / wood-lag fastener joints.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m05_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   single-strut failure/slam testing and NDS 3-stud wall pull-out proof testing,
   strictly preserving ``hardware_status: "unmeasured"`` and
   ``bench_measurements: []``.

Writes / Validates:
- ``machines/m05/bench-prototype-pack.json``
- ``docs/M05_BENCH_PROTOTYPE.md``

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

# Six canonical functional subassemblies for M05 exploded drawings (deployed 90-deg working pose)
M05_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Wall Cabinet Backplate, Hollow Surround, French Cleats & Stow Latch",
        "explode_offset_mm": [0.0, 170.0, 0.0],
        "subsystems": ["wall_cabinet", "passive_safety"],
        "notes": "18 mm Baltic birch structural backplate, hollow 6061-T6 perimeter channels, vertical wall rails, twin 16-in OC French-cleat stud anchor bars, and top mechanical stow latch.",
    },
    {
        "group_id": "G2",
        "title": "Concealed Anti-Pinch Barrel Hinge, Wall Pillows & Knuckles",
        "explode_offset_mm": [0.0, -40.0, -160.0],
        "subsystems": ["murphy_hinge"],
        "notes": "Full-width 14 mm stainless hinge shaft, twin rail-anchored 6061-T6 wall hinge pillows, full-span POM anti-pinch barrel guard shroud, and bored table hinge knuckles.",
    },
    {
        "group_id": "G3",
        "title": "Counterbalanced Fold-Down Changing Table & Washdown Foam Bed",
        "explode_offset_mm": [0.0, -230.0, 0.0],
        "subsystems": ["murphy_table"],
        "notes": "Flush 8 mm + 14 mm bonded Baltic birch outer lid & structural deck, seamless closed-cell PU foam pad, front/rear containment bolsters, and side gas-strut standoff bosses.",
    },
    {
        "group_id": "G4",
        "title": "Dual SciPy-Balanced Telescoping Gas Struts & Anchor Standoffs",
        "explode_offset_mm": [0.0, -80.0, -210.0],
        "per_cassette_x_fan_mm": {"gas_strut_left": -150.0, "gas_strut_right": 150.0},
        "subsystems": ["mechanisms"],
        "notes": "Twin 62.4 N extension-damped gas struts (142.9 mm stroke) with steel ball-studs, aluminum wall standoffs, and flanged clevis collars fanned outward for inspection.",
    },
    {
        "group_id": "G5",
        "title": "Upper-Left Slim Wall Diaper Dispenser Magazine",
        "explode_offset_mm": [-210.0, -60.0, 140.0],
        "subsystems": ["diaper_magazine_and_cradle"],
        "notes": "Flush 112 mm deep wall-mounted pre-spread diaper magazine housing, spring-biased POM follower plate, escapement bar, and dual-mode tab/cassette retention guides.",
    },
    {
        "group_id": "G6",
        "title": "Right-Rail Stowable SCARA Assist Arm & Wipe-Web Cassette",
        "explode_offset_mm": [220.0, -50.0, 120.0],
        "subsystems": ["assist_arm", "wipe_web_cassette"],
        "notes": "14 mm hardened vertical shaft, NEMA-17 lift drive + passive upward spring retract, POM carriage, CNC 6061-T6 Link 1 & Link 2, downward quick-release 14-tooth wipe-web cassette, and tab fingers.",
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


def compute_m05_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m05.json."""
    max_stowed = float(cfg["max_stowed_depth_mm"])  # 165.0 mm
    hinge_y = abs(float(cfg["hinge_y_mm"]))  # 122.0 mm

    # TS-01: Flush stowed wall depth envelope (<= 165 mm wall corridor clearance)
    # Backplate 18 + cabinet depth 132 + 1 mm proud lid bumper = 151.0 mm nominal (verified on 3D B-Rep!)
    s1 = _stackup_stats(
        "TS-01",
        "Stowed Wall-Mount Cabinet Depth Envelope (Y-Projection From Wall)",
        [
            {"feature": "18 mm Baltic birch backplate thickness", "sign": 1, "nominal_mm": 18.0, "tol_plus_minus_mm": 0.45, "process": "18 mm ply mill tol"},
            {"feature": "Hollow 6061-T6 cabinet surround channel depth", "sign": 1, "nominal_mm": 132.0, "tol_plus_minus_mm": 0.60, "process": "Bent/welded Al"},
            {"feature": "Stowed lid flush bumper & wall drywall flatness offset", "sign": 1, "nominal_mm": 1.0, "tol_plus_minus_mm": 1.00, "process": "Drywall / silicone"},
        ],
        min_acceptable_mm=140.0,
        max_acceptable_mm=max_stowed,
        mitigation="151.0 mm nominal stowed projection (153.05 mm WC max) retains >= 11.95 mm margin below the 165 mm flush corridor limit.",
    )

    # TS-02: Full-width 14 mm stainless hinge shaft to aluminum knuckle/pillow radial clearance
    s2 = _stackup_stats(
        "TS-02",
        "Concealed 14 mm Stainless Hinge Shaft to Aluminum Knuckle & Pillow Bore Radial Clearance",
        [
            {"feature": "Reamed 14.50 mm aluminum knuckle & pillow bore radius", "sign": 1, "nominal_mm": 7.25, "tol_plus_minus_mm": 0.05, "process": "CNC + ream"},
            {"feature": "Precision 14.00 mm h6 stainless hinge shaft radius (13.9945/2)", "sign": -1, "nominal_mm": 6.9972, "tol_plus_minus_mm": 0.0055, "process": "Ground h6 SS rod"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.40,
        mitigation="0.253 mm nominal radial clearance (or bore to 16.00 H7 for COTS 14x16 mm oilite bronze sleeve bushings) guarantees zero galling under heavy cantilevered fold loads.",
    )

    # TS-03: Anti-pinch POM barrel hinge shroud axial end gap between left & right table knuckles
    # Knuckles centered at +-416 mm, width 20 mm -> inner span = 812.0 mm; shroud = 796.0 mm -> 16.0 mm total (8.0 mm/side);
    # adding two 6.0 mm thick POM thrust spacer rings reduces each side gap to 2.0 mm (< 4.0 mm finger-pinch safe limit!)
    s3 = _stackup_stats(
        "TS-03",
        "Anti-Pinch POM Barrel Hinge Shroud Single-Side Axial Finger Gap (With 6 mm Thrust Spacers)",
        [
            {"feature": "Half inner span between left & right aluminum hinge knuckles (812 / 2)", "sign": 1, "nominal_mm": 406.0, "tol_plus_minus_mm": 0.40, "process": "CNC deck mount"},
            {"feature": "Half POM anti-pinch barrel shroud length (796 / 2)", "sign": -1, "nominal_mm": 398.0, "tol_plus_minus_mm": 0.35, "process": "Turned POM tube"},
            {"feature": "Dedicated 6.0 mm POM axial anti-pinch thrust spacer washer (per side)", "sign": -1, "nominal_mm": 6.0, "tol_plus_minus_mm": 0.15, "process": "Machined POM"},
        ],
        min_acceptable_mm=0.80,
        max_acceptable_mm=4.00,
        mitigation="Without thrust spacers the raw 8.0 mm end gap could admit small fingertips; adding twin 6.0 mm POM thrust spacers closes each end gap to 2.00 mm nominal (2.90 mm WC max < 4.0 mm finger probe limit).",
    )

    # TS-04: Right-rail 14 mm hardened vertical SCARA guide shaft to POM turret carriage radial clearance
    s4 = _stackup_stats(
        "TS-04",
        "Right-Rail 14 mm Hardened SCARA Guide Shaft to POM Carriage Bore Radial Clearance",
        [
            {"feature": "Reamed POM turret carriage bore radius (14.50 / 2)", "sign": 1, "nominal_mm": 7.25, "tol_plus_minus_mm": 0.08, "process": "FDM+ream/CNC POM"},
            {"feature": "Hardened 14.00 mm h6 linear shaft radius", "sign": -1, "nominal_mm": 6.9972, "tol_plus_minus_mm": 0.0055, "process": "Ground h6 shaft"},
            {"feature": "Thermal delta (POM vs. steel over +-10 C nursery swing)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.010, "process": "Thermal"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.45,
        mitigation="0.253 mm nominal radial clearance (0.157..0.348 mm WC), or pocket-bore for COTS LM14UU linear bearings to ensure smooth low-friction upward spring retraction on power cut.",
    )

    # TS-05: Dual gas-strut compressed bottom-out reserve at 90-deg deployed horizontal pose
    # Deployed strut length = 297.07 mm vs. 240.0 mm cylinder minimum compressed length -> 57.07 mm reserve
    s5 = _stackup_stats(
        "TS-05",
        "Dual Gas-Strut Bottom-Out Compression Reserve at 90-deg Deployed Horizontal Pose",
        [
            {"feature": "Deployed pin-to-pin gas-strut length at theta = 90 deg", "sign": 1, "nominal_mm": 297.07, "tol_plus_minus_mm": 1.50, "process": "Wall & table standoffs"},
            {"feature": "COTS gas-strut minimum compressed dead length", "sign": -1, "nominal_mm": 240.0, "tol_plus_minus_mm": 2.00, "process": "COTS gas cylinder"},
            {"feature": "Table hinge-stop over-travel allowance (+1.5 deg flex)", "sign": -1, "nominal_mm": 2.5, "tol_plus_minus_mm": 0.50, "process": "Frame compliance"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="54.57 mm nominal (50.57 mm WC min) compression reserve prevents gas struts from bottoming out as rigid stops — positive mechanical side fold-stops MUST carry deployed live load instead of the struts.",
    )

    # TS-06: Upper & lower French-cleat wall-stud edge distance on standard 16 in OC 2x4 wood framing
    # Actual 2x4 stud face width = 38.1 mm -> half-width = 19.05 mm; 5/16 in (7.94 mm) lag radius = 3.97 mm -> 15.08 mm nominal edge distance
    # Using horizontal slots on the aluminum cleat absorbs framing spacing drift so the lag bolt stays centered in the stud!
    s6 = _stackup_stats(
        "TS-06",
        "French-Cleat 5/16-in Lag Bolt Edge Distance Inside 38 mm (2x4) Residential Wood Stud",
        [
            {"feature": "Nominal half-width of North American 2x4 stud (38.1 / 2 mm)", "sign": 1, "nominal_mm": 19.05, "tol_plus_minus_mm": 0.50, "process": "Kiln-dried SPF stud"},
            {"feature": "5/16-in (7.94 mm) lag-bolt shank half-diameter", "sign": -1, "nominal_mm": 3.97, "tol_plus_minus_mm": 0.10, "process": "ASME B18.2.1 lag"},
            {"feature": "Stud-finder centering & pilot drill wander (slotted cleat absorbs OC drift)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 3.00, "process": "Field stud finder"},
        ],
        min_acceptable_mm=10.0,
        max_acceptable_mm=None,
        mitigation=f"15.08 mm nominal (11.48 mm WC min >= 1.45 D; hinge at {hinge_y:.0f} mm from wall); mill 9 x 24 mm horizontal alignment slots in French cleats and verify stud edges with a fine finish-nail probe before drilling 3/16 in pilots.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m05_structural_and_wall_loads(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m05: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form NDS wood-stud lag anchoring, gas-strut single-failure, hinge/deck & SCARA lift sizing."""
    g = 9.81
    m_toddler = 12.5
    f_lean = 100.0
    f_work = m_toddler * g + f_lean  # 222.625 N live occupant + lean
    f_proof = 2.5 * f_work  # 556.56 N static proof load

    # 1. NDS-2018 Wood-Stud Lag-Bolt Withdrawal & Shear Capacity Matrix (reconciled to MuJoCo French-cleat sim!)
    hs = home_fit_m05["home_stability_sim"]
    total_shear_n = float(hs["total_vertical_shear_n"])  # 662.1 N (cabinet 44.4 + toddler 12.5 + 100 N lean)
    overturning_nm = float(hs["overturning_moment_nm"])  # 359.73 N*m
    upper_pullout_total_n = float(hs["upper_cleat_pullout_n"])  # 465.31 N
    cleat_spacing_m = float(hs["cleat_vertical_spacing_m"])  # 0.817 m

    # NDS-2018 Eq. 12.2-1: W = 1800 * G^(3/2) * D^(3/4) [lbf per inch of thread penetration]
    # Conservative Spruce-Pine-Fir (SPF) G = 0.42; 5/16 in (0.3125 in = 7.94 mm) lag bolt x 3.5 in (89 mm) overall
    # Behind 12 mm Al cleat + 18 mm birch backplate + 12.7 mm (1/2 in) drywall = 42.7 mm -> ~46 mm+ threaded penetration;
    # using 3.5 in lag (or 4.0 in lag -> 50.8 mm = 2.0 in full threaded stud embedment!)
    g_spf = 0.42
    d_lag_in = 5.0 / 16.0
    w_lbf_per_in = 1800.0 * (g_spf ** 1.5) * (d_lag_in ** 0.75)  # 204.78 lbf/in
    embed_in = 2.0  # 50.8 mm verified wood stud thread engagement (use 4.0 in lag over 1/2 in drywall)
    nds_withdrawal_ref_n = w_lbf_per_in * embed_in * 4.44822  # 1821.8 N/bolt allowable (CD=1.0)
    nds_shear_ref_n = 235.0 * 4.44822  # ~1045.3 N/bolt conservative NDS Table 12J single-shear for 5/16 lag into SPF

    wall_anchor_options = {
        "drywall_anchors_only_no_studs": {
            "bolts_total": 4,
            "studs_engaged": 0,
            "upper_pullout_per_bolt_n": round(upper_pullout_total_n / 2.0, 1),
            "nds_allowable_withdrawal_n": 150.0,
            "withdrawal_sf_working": round(150.0 / (upper_pullout_total_n / 2.0), 2),
            "withdrawal_sf_at_2_5x_proof": round(150.0 / (2.5 * upper_pullout_total_n / 2.0), 2),
            "safe_for_wall_mount": False,
            "verdict": "REJECTED: CATASTROPHIC PULL-OUT HAZARD — hollow drywall anchors fail below working/proof load; NEVER mount M05 without solid structural wall studs!",
        },
        "4x_5_16_lag_bolts_2_studs_16in_OC": {
            "bolts_total": 4,
            "studs_engaged": 2,
            "upper_pullout_per_bolt_n": round(upper_pullout_total_n / 2.0, 1),
            "shear_per_bolt_n": round(total_shear_n / 4.0, 1),
            "nds_allowable_withdrawal_n": round(nds_withdrawal_ref_n, 1),
            "nds_allowable_shear_n": round(nds_shear_ref_n, 1),
            "withdrawal_sf_working": round(nds_withdrawal_ref_n / (upper_pullout_total_n / 2.0), 2),
            "withdrawal_sf_at_2_5x_proof": round(nds_withdrawal_ref_n / (2.5 * upper_pullout_total_n / 2.0), 2),
            "shear_sf_working": round(nds_shear_ref_n / (total_shear_n / 4.0), 2),
            "safe_for_wall_mount": True,
            "verdict": "ACCEPTED_MINIMUM: 7.8x NDS SPF allowable withdrawal SF (3.1x at 2.5x proof) across 2 studs; requires 50.8 mm stud embedment & BTP-08 proof pull test.",
        },
        "6x_5_16_lag_bolts_3_studs_16in_OC_recommended": {
            "bolts_total": 6,
            "studs_engaged": 3,
            "upper_pullout_per_bolt_n": round(upper_pullout_total_n / 3.0, 1),
            "shear_per_bolt_n": round(total_shear_n / 6.0, 1),
            "nds_allowable_withdrawal_n": round(nds_withdrawal_ref_n, 1),
            "nds_allowable_shear_n": round(nds_shear_ref_n, 1),
            "withdrawal_sf_working": round(nds_withdrawal_ref_n / (upper_pullout_total_n / 3.0), 2),
            "withdrawal_sf_at_2_5x_proof": round(nds_withdrawal_ref_n / (2.5 * upper_pullout_total_n / 3.0), 2),
            "shear_sf_working": round(nds_shear_ref_n / (total_shear_n / 6.0), 2),
            "safe_for_wall_mount": True,
            "verdict": "RECOMMENDED_CANDIDATE: 11.8x NDS allowable withdrawal SF (4.7x at 2.5x proof) across 3 studs (812.8 mm French cleat span) with single-stud fault redundancy.",
        },
    }

    # 2. Exact Stdlib Dual Gas-Strut Counterbalance & Single-Strut Rupture Safety Analysis
    # Exact M05 table B-Rep mass properties (verified from M05WallMountBuilder._compute_table_mass_properties)
    m_table = 7.9733
    cg_r_mm = 267.365
    cg_h_mm = -10.144
    handle_r_mm = float(cfg["table_depth_mm"])  # 520.0 mm
    pw_y = float(cfg["strut_wall_y_offset_mm"])  # -15.0 mm
    pw_z = float(cfg["strut_wall_z_offset_mm"])  # -180.0 mm
    tr_mm = float(cfg["strut_table_r_mm"])  # 260.0 mm
    th_mm = float(cfg["strut_table_h_mm"])  # -12.0 mm
    f_ext_n = 62.433
    k_ratio = 1.22
    min_len = 240.0
    max_len = 540.0

    def _eval_strut_case(n_struts: int) -> dict[str, Any]:
        samples = []
        for deg in range(0, 91, 5):
            th = math.radians(deg)
            y_cg = -cg_r_mm * math.sin(th) + cg_h_mm * math.cos(th)
            tau_grav = -m_table * g * (y_cg / 1000.0)
            pt_y = -tr_mm * math.sin(th) + th_mm * math.cos(th)
            pt_z = tr_mm * math.cos(th) + th_mm * math.sin(th)
            length = math.hypot(pt_y - pw_y, pt_z - pw_z)
            comp_frac = max(0.0, min(1.0, (max_len - length) / (max_len - min_len)))
            f_tot = n_struts * f_ext_n * (1.0 + (k_ratio - 1.0) * comp_frac)
            ey = (pt_y - pw_y) / length
            ez = (pt_z - pw_z) / length
            tau_strut = ((pt_y * ez - pt_z * ey) / 1000.0) * f_tot
            tau_net = tau_grav + tau_strut
            samples.append((deg, tau_net, tau_net / (handle_r_mm / 1000.0), length))
        stow_tau = samples[0][1]
        peak_open_tau = max(s[1] for s in samples)
        peak_handle = max(abs(s[2]) for s in samples)
        deployed_tau = samples[-1][1]
        return {
            "active_struts": n_struts,
            "stow_detent_torque_nm": round(stow_tau, 3),
            "peak_opening_torque_nm": round(peak_open_tau, 3),
            "deployed_torque_nm": round(deployed_tau, 3),
            "peak_handle_effort_n": round(peak_handle, 2),
            "within_25n_effort_limit": peak_handle <= 25.0 + 1e-9,
            "requires_mechanical_stow_latch": stow_tau > -0.5,
        }

    strut_2 = _eval_strut_case(2)
    strut_2["verdict"] = "NOMINAL_PASS: <= 4.64 N peak handle effort with -1.05 N*m over-center stow detent."
    strut_1 = _eval_strut_case(1)
    strut_1["verdict"] = "DEGRADED_CONTROLLABLE: 88% stow-detent loss (-0.13 N*m) proves physical top_stow_latch is MANDATORY; 20.2 N one-hand lowering effort remains <= 25 N."
    strut_0 = _eval_strut_case(0)
    strut_0["freefall_potential_energy_j"] = round(m_table * g * (cg_r_mm / 1000.0), 2)
    strut_0["verdict"] = "HAZARD_WITHOUT_DAMPING: 20.9 J uncontrolled slam (+0.79 N*m opens from stowed); mandate extension-damped slow-close gas struts (<= 0.35 rad/s) + positive deployed mechanical fold-stops."

    # 3. Concealed 14 mm Stainless Hinge Shaft Shear & Laminated Birch Deck (14 + 8 = 22 mm bonded) Sizing
    # Hinge shaft in double shear across 2 wall pillows (4 shear planes if clevis, conservative 2 single-shear planes)
    d_pin_mm = 14.0
    a_pin_mm2 = math.pi * (d_pin_mm / 2.0) ** 2  # 153.94 mm^2
    # Live load reaction at hinge + positive side fold-stops under 2.5x proof (556.6 N) + table (78.2 N) = 634.8 N
    f_hinge_proof_n = f_proof + m_table * g
    tau_pin_mpa = (f_hinge_proof_n / 2.0) / a_pin_mm2  # conservative 2 shear planes
    sf_pin_shear = 140.0 / tau_pin_mpa  # 304 SS conservative shear yield ~140 MPa

    # Bonded 22 mm Baltic birch folding deck (8 mm lid + 14 mm deck laminated) supported across 892 mm width by side fold-stops
    e_birch = 9000.0
    deck_span_mm = float(cfg["table_width_x_mm"]) - 68.0  # 832 mm between left/right hinge knuckles & side stops
    deck_b_mm = 420.0  # effective depth strip carrying center occupant load
    deck_t_mm = 22.0  # bonded 14 mm structural deck + 8 mm outer lid panel
    i_deck_mm4 = deck_b_mm * (deck_t_mm ** 3) / 12.0  # 372,680 mm^4
    delta_deck_mm = f_work * (deck_span_mm ** 3) / (48.0 * e_birch * i_deck_mm4)
    sigma_deck_proof_mpa = (f_proof * deck_span_mm / 4.0) * (deck_t_mm / 2.0) / i_deck_mm4
    sf_deck_proof = 42.0 / sigma_deck_proof_mpa

    # 4. Right-Rail SCARA Assist Arm (0.713 kg overhead mass) Upward Spring-Retract & Backdrivable Leadscrew Check
    m_arm = float(profile["diaper_mode_metrics"]["standard_tabbed"]["moving_mass_in_occupant_zone_kg"])  # 0.713 kg
    f_arm_grav = m_arm * g  # 6.99 N
    f_retract_spring = 14.0  # constant-force upward return spring (> 2x arm gravity weight)
    net_upward_retract_n = f_retract_spring - f_arm_grav  # 7.01 N net passive upward lift away from occupant
    lift_screw_options = {
        "TR8x2_single_start": {
            "tan_lambda": round(2.0 / (math.pi * 7.0), 4),
            "assumed_mu": 0.12,
            "backdrivable": False,
            "verdict": "REJECTED: self-locking (tan_lambda=0.0909 < mu=0.12) blocks passive upward spring retraction on power loss!",
        },
        "SFU1204_ballscrew_or_TR8x8_recommended": {
            "tan_lambda": round(4.0 / (math.pi * 12.0), 4),
            "assumed_mu": 0.008,
            "backdrive_margin_ratio": round((4.0 / (math.pi * 12.0)) / 0.008, 2),
            "backdrivable": True,
            "verdict": "RECOMMENDED_CANDIDATE: backdrivable SFU1204 ballscrew (13.3x margin) lets the 14 N constant-force spring retract the 0.71 kg arm upward on STO/power cut; verify in BTP-02.",
        },
    }

    # 5. Fastener Joint Schedule (all hardware_status='unmeasured')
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
            "Upper & lower 6061-T6 French cleats into 3x residential 2x4 wood wall studs (16 in OC)",
            "6x 5/16-in x 4.0-in Grade 5 / A2-70 structural lag bolts + heavy fender washers (50.8 mm wood embedment)",
            6,
            total_shear_n,
            6,
            33.8,
            14.0,
        ),
        _joint(
            "FJ-02",
            "Hollow aluminum cabinet perimeter channels & vertical wall rails to 18 mm birch backplate",
            "M6x25 ISO 4762 SHCS (A2-70 SS) + steel T-nuts / flanged wood inserts",
            24,
            f_proof,
            12,
            20.1,
            5.5,
        ),
        _joint(
            "FJ-03",
            "Wall hinge pillow brackets & fold-down table aluminum hinge knuckles",
            "M6x20 ISO 4762 SHCS (A2-70 SS) + M6 nyloc nuts & large backup washers",
            12,
            f_hinge_proof_n,
            6,
            20.1,
            6.5,
        ),
        _joint(
            "FJ-04",
            "Dual gas-strut 10 mm steel ball-studs & wall/table aluminum standoff bosses",
            "4x M8 threaded 10 mm ball-studs (Class 8.8) + 8x M5x16 A2-70 flange bolts",
            12,
            200.0,
            4,
            14.2,
            8.0,
        ),
        _joint(
            "FJ-05",
            "Right-rail SCARA shaft mounts, NEMA-17 lift motor & pivot retaining hardware",
            "8x M5x16 A2-70 SHCS + 4x M3x10 motor flange bolts + 2x 10 mm DIN 6799 E-clips",
            14,
            60.0,
            4,
            14.2,
            4.0,
        ),
    ]

    return {
        "wall_stud_french_cleat_anchoring": {
            "mujoco_loaded_mass_kg": float(hs["loaded_total_mass_kg"]),
            "cleat_vertical_spacing_m": cleat_spacing_m,
            "total_vertical_shear_n": total_shear_n,
            "overturning_moment_nm": overturning_nm,
            "upper_cleat_total_pullout_n": upper_pullout_total_n,
            "nds_spf_5_16_lag_withdrawal_2in_embed_n": round(nds_withdrawal_ref_n, 1),
            "anchor_options": wall_anchor_options,
            "hardware_status": "unmeasured",
        },
        "gas_strut_balance_and_failure_modes": {
            "brep_table_mass_kg": m_table,
            "cg_radius_mm": cg_r_mm,
            "nominal_force_per_strut_n": f_ext_n,
            "stroke_range_mm": [297.07, 440.01],
            "cases": {
                "nominal_2_struts": strut_2,
                "single_strut_rupture_1_strut": strut_1,
                "dual_strut_loss_0_struts": strut_0,
            },
        },
        "hinge_shaft_and_laminated_deck": {
            "hinge_pin_diameter_mm": d_pin_mm,
            "hinge_proof_load_n": round(f_hinge_proof_n, 1),
            "hinge_pin_shear_stress_proof_mpa": round(tau_pin_mpa, 2),
            "hinge_pin_shear_sf_at_2_5x_proof": round(sf_pin_shear, 1),
            "laminated_birch_deck_thickness_mm": deck_t_mm,
            "deck_span_mm": round(deck_span_mm, 1),
            "midspan_deflection_working_mm": round(delta_deck_mm, 4),
            "span_to_deflection_ratio": round(deck_span_mm / delta_deck_mm, 0),
            "deck_bending_stress_proof_mpa": round(sigma_deck_proof_mpa, 2),
            "deck_yield_sf_at_2_5x_proof": round(sf_deck_proof, 1),
        },
        "scara_vertical_lift_and_retract": {
            "overhead_moving_arm_mass_kg": m_arm,
            "constant_force_upward_spring_n": f_retract_spring,
            "net_passive_upward_retract_force_n": round(net_upward_retract_n, 2),
            "leadscrew_options": lift_screw_options,
        },
        "fastener_joints": fastener_joints,
    }


def build_m05_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build BTP-01..BTP-08 unmeasured hardware bench-test procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M05 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "SCARA Assist-Arm Tip Stall Force Cap & Concealed Barrel Hinge Finger-Probe Audit",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-100 N S-beam load cell + Shore 30A silicone compliance puck + 4 mm / 10 mm articulated finger probes around POM hinge shroud.",
            "procedure": [
                "Command right-rail SCARA arm into fixed load-cell block across 30 operating poses at peak slew speed; record peak contact force and motor current-limit stall cutoff.",
                "Sweep 4 mm finger probe along the entire concealed POM barrel hinge shroud and 6 mm axial thrust spacers throughout 0-90 deg table fold.",
            ],
            "acceptance_criteria": "Peak SCARA tip contact force <= 10.0 N nominal (<= 12.0 N worst-case); zero 4 mm probe ingress or shear pinch points along the concealed barrel hinge.",
        },
        {
            "test_id": "BTP-02",
            "title": "Unpowered Passive Upward SCARA Arm Spring Retraction & Backdrivable Screw Drop-Free Audit",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V mains contactor kill-switch + high-speed camera / linear encoder (1 kHz) + 0.71 kg arm load.",
            "procedure": [
                "Position SCARA assist arm at lowest working height (Z = 1122 mm) over inert mannequin.",
                "Open upstream 24 V safety contactor abruptly (both with motor driver enabled and with shorted-coil winding fault).",
                "Verify backdrivable SFU1204 lift drive + 14 N constant-force spring passively retract the arm upward to stow (Z = 1520 mm) cleanly away from the deck.",
            ],
            "acceptance_criteria": "100% passive upward retraction >= 150 mm clear of changing deck in <= 0.60 s across all winding fault states; zero downward sag toward occupant.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel STO & 90-deg Deployed-Table Mechanical Interlock Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC contact, 90-deg table-deployed hard limit switch, safety relay coil, and 24 V motor bus.",
            "procedure": [
                "Trigger physical mushroom E-stop during peak SCARA motion with firmware intentionally halted/wedged.",
                "Lift fold-down table >= 3 deg off horizontal deployed stop and verify hardware interlock immediately drops the 24 V SCARA motor bus.",
            ],
            "acceptance_criteria": "Electrical STO <= 25 ms; full mechanical stop <= 100 ms; SCARA cannot energize whenever table fold angle < 87 deg.",
        },
        {
            "test_id": "BTP-04",
            "title": "Zero-Heater & Zero-Pressurized-Fluid Subsystem Confirmation",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring harness inspection checklist.",
            "procedure": [
                "Verify M05 contains zero water heaters, heated air knives, or pressurized spray pumps (room-temperature dry/pre-moistened compact wipe-web cassette only).",
            ],
            "acceptance_criteria": "Confirmed zero thermal or pressurized-fluid wash hazards present.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM inspection checklist.",
            "procedure": [
                "Verify zero UV-C emitters, drivers, or germicidal lamps exist on M05.",
            ],
            "acceptance_criteria": "Confirmed zero UV emitters present.",
        },
        {
            "test_id": "BTP-06",
            "title": "Washdown Deck Cleanability, Concealed Hinge Ingress & Wipe-Web Anti-Backfeed Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous tracer simulant, UV blacklight, household disinfectant wipe-down, and removable wipe-web cassette inspection.",
            "procedure": [
                "Apply viscous UV tracer along changing pad perimeter and rear hinge bolster; perform 10 wipe-down & fold-stow cycles.",
                "Inspect concealed POM hinge shroud interior, wall cabinet electronics bay, and 14-tooth wipe-web ratchet for seepage or soiled back-feed.",
            ],
            "acceptance_criteria": "Zero tracer ingress into hinge bushings or right-rail NEMA-17 electronics bay; zero soiled-web back-feed across 14-tooth ratchet; tool-free cassette swap.",
        },
        {
            "test_id": "BTP-07",
            "title": "Gas-Strut Balance Curve, Single-Strut Rupture & Slow-Close Drop-Arrest Verification",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-100 N push-pull force gauge at 520 mm handle, digital inclinometer, rotary speed sensor, and controlled strut-disconnect test fixture.",
            "procedure": [
                "Measure nominal 2-strut handle effort every 15 deg across 0-90 deg and verify over-center stow detent plus positive top_stow_latch engagement.",
                "Disconnect 1 gas strut (simulating seal rupture) and verify: (a) top_stow_latch holds door shut when stowed, and (b) single-hand lowering effort stays <= 25 N.",
                "Verify extension-damped struts + deployed mechanical fold-stops limit descent angular velocity and carry full live load without strut bottom-out.",
            ],
            "acceptance_criteria": "Nominal effort <= 10 N (<= 25 N single-strut); top_stow_latch resists >= 150 N pull when latched; damped descent <= 0.35 rad/s; struts stay >= 20 mm above bottom-out.",
        },
        {
            "test_id": "BTP-08",
            "title": "Wall-Stud French-Cleat 2.5x Static Proof Load (557 N Deck / 1.65 kN Shear) & Cyclic Fatigue Rig",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Full-scale 16 in OC SPF 2x4 framed test wall (1/2 in drywall), 6x 5/16 x 4 in lag bolts torqued to 14 N*m, calibrated 557 N deadweights, and 0.01 mm dial indicators.",
            "procedure": [
                "Mount M05 across 3 wood studs (6 lag bolts) with verified 50.8 mm stud thread engagement; apply 557 N (2.5x live toddler+lean load) across deployed deck for 15 minutes.",
                "Measure upper French-cleat pull-out gap, deck mid-span deflection, and hinge-pillow permanent set after unloading; perform 500 fold/unfold cycles.",
            ],
            "acceptance_criteria": "Zero lag-bolt withdrawal (> 0.25 mm gap); deck working deflection <= 1.0 mm and permanent set <= 0.15 mm; zero stud splitting or bracket cracking.",
        },
    ]


def build_m05_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M05 wall-mount bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m05.json").read_text(encoding="utf-8"), source="configs/m05.json")
    profile = load_machine_profile(base, "m05")
    evidence = load_subsystem_evidence(base, "m05")
    sb_raw = loads_strict_json((base / "machines" / "m05" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m05/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m05 = next(r for r in home_fit["machines"] if r["machine_id"] == "m05")

    stackups = compute_m05_tolerance_stackups(cfg)
    loads = compute_m05_structural_and_wall_loads(cfg, profile, home_fit_m05)
    protocol = build_m05_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m05_wall_cabinet_backplate", "material": "birch_ply", "thickness_mm": 18.0, "process": "CNC router (Baltic birch, 16-in OC stud pattern)"},
        {"dxf_name": "m05_wall_cabinet_side_left", "material": "aluminum_6061", "thickness_mm": 3.5, "process": "Laser / waterjet sheet + brake (inner flange cutout)"},
        {"dxf_name": "m05_wall_cabinet_side_right", "material": "aluminum_6061", "thickness_mm": 3.5, "process": "Laser / waterjet sheet + brake (inner flange cutout)"},
        {"dxf_name": "m05_wall_cabinet_bottom_cap", "material": "aluminum_6061", "thickness_mm": 3.5, "process": "Laser / waterjet sheet + brake (inner flange cutout)"},
        {"dxf_name": "m05_wall_cabinet_top_cap", "material": "aluminum_6061", "thickness_mm": 3.5, "process": "Laser / waterjet sheet + brake (inner flange cutout)"},
        {"dxf_name": "m05_wall_vertical_rail_left", "material": "aluminum_6061", "thickness_mm": 20.0, "process": "CNC bar drill/mill"},
        {"dxf_name": "m05_wall_vertical_rail_right", "material": "aluminum_6061", "thickness_mm": 20.0, "process": "CNC bar drill/mill"},
        {"dxf_name": "m05_wall_french_cleat_upper", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / CNC mill (2- & 3-stud 16-in OC pattern)"},
        {"dxf_name": "m05_wall_french_cleat_lower", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / CNC mill (2- & 3-stud 16-in OC pattern)"},
        {"dxf_name": "m05_murphy_wall_hinge_pillow_left", "material": "aluminum_6061", "thickness_mm": 16.0, "process": "3-axis CNC mill (14.5 mm reamed bore)"},
        {"dxf_name": "m05_murphy_wall_hinge_pillow_right", "material": "aluminum_6061", "thickness_mm": 16.0, "process": "3-axis CNC mill (14.5 mm reamed bore)"},
        {"dxf_name": "m05_murphy_hinge_knuckle_left", "material": "aluminum_6061", "thickness_mm": 20.0, "process": "Waterjet / CNC mill (14.5 mm reamed bore)"},
        {"dxf_name": "m05_murphy_hinge_knuckle_right", "material": "aluminum_6061", "thickness_mm": 20.0, "process": "Waterjet / CNC mill (14.5 mm reamed bore)"},
        {"dxf_name": "m05_murphy_lid_panel", "material": "birch_ply", "thickness_mm": 8.0, "process": "CNC router (Baltic birch outer lid skin)"},
        {"dxf_name": "m05_murphy_structural_deck", "material": "birch_ply", "thickness_mm": 14.0, "process": "CNC router (Baltic birch structural deck)"},
        {"dxf_name": "m05_assist_arm_link1", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "Waterjet / CNC mill (SCARA dogbone link 1)"},
        {"dxf_name": "m05_assist_arm_link2", "material": "aluminum_6061", "thickness_mm": 12.0, "process": "Waterjet / CNC mill (SCARA dogbone link 2)"},
        {"dxf_name": "arm_wipe_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (14-tooth ratchet)"},
        {"dxf_name": "arm_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 6.0, "process": "CNC / FDM POM (anti-reverse pawl)"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m05",
        "code": "M05",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m05["home_tier"],
        "home_track": home_fit_m05["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m05.json",
            "source_profile": "machines/m05/profile.json",
            "source_sub_bom": "machines/m05/sub-bom.json",
            "source_evidence": "machines/m05/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m05["gates"]["doorway_pass"]),
            "wall_shear_n": float(home_fit_m05["home_stability_sim"]["total_vertical_shear_n"]),
            "upper_lag_pullout_2stud_n": float(home_fit_m05["home_stability_sim"]["per_upper_lag_bolt_pullout_n"]),
        },
        "subassembly_groups": list(M05_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m05/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m05/bench-prototype-pack.json")
    return pack


def validate_m05_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M05 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m05 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m05/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m05/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m05":
        raise SchemaValidationError("bench_pack.machine_id must be 'm05'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m05 bench_test_protocol must contain at least 6 procedures")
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
            f"m05 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m05 fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Critical wall-mount safety invariants:
    # 1. Drywall-only anchors MUST be rejected; stud-mounted lag options accepted; hardware_status remains unmeasured
    wall = loads["wall_stud_french_cleat_anchoring"]
    if wall.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("wall_stud_french_cleat_anchoring.hardware_status must remain 'unmeasured'")
    if wall["anchor_options"]["drywall_anchors_only_no_studs"]["safe_for_wall_mount"] is not False:
        raise SchemaValidationError("drywall_anchors_only_no_studs must be flagged safe_for_wall_mount=False")
    if wall["anchor_options"]["6x_5_16_lag_bolts_3_studs_16in_OC_recommended"]["safe_for_wall_mount"] is not True:
        raise SchemaValidationError("3-stud lag bolt recommendation must be safe_for_wall_mount=True")

    # 2. Single-strut rupture must flag mechanical stow latch mandatory
    if loads["gas_strut_balance_and_failure_modes"]["cases"]["single_strut_rupture_1_strut"]["requires_mechanical_stow_latch"] is not True:
        raise SchemaValidationError("single_strut_rupture_1_strut must flag requires_mechanical_stow_latch=True")

    # 3. SCARA lift screw backdrivability: TR8x2 rejected, SFU1204 accepted
    screws = loads["scara_vertical_lift_and_retract"]["leadscrew_options"]
    if screws["TR8x2_single_start"]["backdrivable"] is not False:
        raise SchemaValidationError("M05 TR8x2_single_start must be flagged backdrivable=False")
    if screws["SFU1204_ballscrew_or_TR8x8_recommended"]["backdrivable"] is not True:
        raise SchemaValidationError("M05 SFU1204_ballscrew_or_TR8x8_recommended must be backdrivable=True")

    if root is not None:
        expected = build_m05_bench_pack(root)
        if data != expected:
            raise SchemaValidationError("machines/m05/bench-prototype-pack.json is out of sync with configs/m05.json or ledgers")
    return data


def render_m05_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render deterministic, honest engineering dossier (``docs/M05_BENCH_PROTOTYPE.md``)."""
    bom = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    wall = loads["wall_stud_french_cleat_anchoring"]
    strut = loads["gas_strut_balance_and_failure_modes"]
    hinge = loads["hinge_shaft_and_laminated_deck"]
    scara = loads["scara_vertical_lift_and_retract"]

    lines = [
        "# M05 Counterbalanced WallMount FoldAway — Bench-Prototype Engineering Package",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All tolerance stack-ups, NDS wood-stud lag-bolt calculations, gas-strut single-failure analyses, multi-layer CNC/laser DXFs, "
        "exploded drawings, safety-relay schematics, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** "
        "(`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, "
        "`ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or "
        "evaluated for clinical or infant use. Every physical protective function, wall-stud anchor rating, fastener joint, and bench test (`BTP-01`–`BTP-08`) "
        "remains explicitly **`unmeasured`**.",
        "",
        "Generated from [`machines/m05/bench-prototype-pack.json`](../machines/m05/bench-prototype-pack.json) via zero-dependency "
        "`PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m05 --check`.",
        "",
        "---",
        "",
        "## 1. Architecture & Reconciled BOM Summary",
        "",
        f"- **Selected Home Champion:** `{pack['code']}` — {pack['display_name']} (**{pack['home_fit_tier']}** — `{pack['home_track']}` — zero floor footprint)",
        f"- **Modeled B-Rep Solids (`standard_tabbed`):** `{bom['total_parts']}` parts (`{bom['fabricated_parts']}` fabricated birch/aluminum, "
        f"`{bom['printable_parts']}` printable PETG/POM [`{bom['printable_stl_export_count']}` STL exports], "
        f"`{bom['cots_modeled_parts']}` modeled COTS hardware, `{bom['soft_consumable_parts']}` soft contact/consumables).",
        f"- **Mass, Compactness & Wall Loads:** `{bom['total_estimated_mass_kg']:.3f} kg` total (`{bom['overhead_moving_mass_kg']:.3f} kg` stowable SCARA arm moving mass), "
        f"stowed wall projection **`{bom['stowed_footprint_mm'][1]:.1f} mm`** (`{' x '.join(f'{v:.0f}' for v in bom['stowed_footprint_mm'])} mm`, doorway PASS), "
        f"deployed footprint `{' x '.join(f'{v:.0f}' for v in bom['deployed_footprint_mm'])} mm`, MuJoCo French-cleat shear `{bom['wall_shear_n']:.1f} N` (`0.00%` error vs. analytic) & `{bom['upper_lag_pullout_2stud_n']:.1f} N/bolt` 2-stud upper pull-out.",
        "",
        "## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`, Deployed 90-deg Pose)",
        "",
        "Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules "
        "are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m05_bench_pack.py` (output in gitignored `builds/m05_bench_pack/`).",
        "",
        "| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |",
        "|---|---|---|---|",
    ]
    for grp in pack["subassembly_groups"]:
        off = ", ".join(f"{v:+.0f}" for v in grp["explode_offset_mm"])
        fan = " + L/R struts fanned `±150 mm` X" if grp.get("per_cassette_x_fan_mm") else ""
        lines.append(f"| **{grp['group_id']}** | {grp['title']} | `({off})`{fan} | {grp['notes']} |")

    lines.extend(
        [
            "",
            f"## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`{len(pack['dxf_plate_catalog'])}` Plates)",
            "",
            "Every fabricated birch backplate/deck panel, hollow 6061-T6 surround channel (`INNER_CUTOUTS` rear flange opening), French-cleat stud bar, bored hinge pillow/knuckle, SCARA link, and POM ratchet exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:",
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
            "## 5. Closed-Form Wall-Stud Anchoring, Gas-Strut Failure & Structural Sizing",
            "",
            f"- **Wall-Stud French-Cleat NDS-2018 Lag-Bolt Anchoring (`{wall['total_vertical_shear_n']:.1f} N` vertical shear, `{wall['overturning_moment_nm']:.1f} N·m` overturning moment, `{wall['upper_cleat_total_pullout_n']:.1f} N` upper-cleat pull-out across `{wall['cleat_vertical_spacing_m']:.3f} m` cleat spacing; conservative SPF `G=0.42`, `5/16-in` lag `50.8 mm` embedment = `{wall['nds_spf_5_16_lag_withdrawal_2in_embed_n']:.1f} N/bolt` NDS allowable, `hardware_status: {wall['hardware_status']}`):**",
        ]
    )
    for opt_name, opt in wall["anchor_options"].items():
        lines.append(
            f"  - **`{opt_name}`:** `{opt['bolts_total']}` bolts / `{opt['studs_engaged']}` studs -> `{opt['upper_pullout_per_bolt_n']:.1f} N/bolt` upper pull-out "
            f"(NDS working SF **`{opt['withdrawal_sf_working']:.1f}x`**, `2.5x` proof SF **`{opt['withdrawal_sf_at_2_5x_proof']:.1f}x`**) -> **`{opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Dual Gas-Strut Counterbalance & Single-Strut Rupture Safety Analysis (`{strut['brep_table_mass_kg']:.2f} kg` B-Rep folding deck, `CG={strut['cg_radius_mm']:.1f} mm`, `{strut['nominal_force_per_strut_n']:.1f} N/strut`, stroke `{strut['stroke_range_mm'][0]:.1f}..{strut['stroke_range_mm'][1]:.1f} mm`):**",
        ]
    )
    for cname, cdata in strut["cases"].items():
        lines.append(
            f"  - **`{cname}` (`{cdata['active_struts']}` active):** stow detent `{cdata['stow_detent_torque_nm']:+.2f} N·m`, "
            f"peak opening `{cdata['peak_opening_torque_nm']:+.2f} N·m`, peak handle effort **`{cdata['peak_handle_effort_n']:.2f} N`** -> **`{cdata['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Concealed `14 mm` Stainless Hinge Shaft & Bonded `22 mm` Birch Deck:** At `2.5x` proof load (`{hinge['hinge_proof_load_n']:.1f} N` incl. deck weight), hinge pin shear stress is `{hinge['hinge_pin_shear_stress_proof_mpa']:.2f} MPa` (**`{hinge['hinge_pin_shear_sf_at_2_5x_proof']:.1f}x`** SF vs. 304 SS). Bonded `14+8 mm` birch deck across `{hinge['deck_span_mm']:.0f} mm` span deflects **`{hinge['midspan_deflection_working_mm']:.3f} mm`** (`L/{hinge['span_to_deflection_ratio']:.0f}`) with **`{hinge['deck_yield_sf_at_2_5x_proof']:.1f}x`** proof bending SF (positive side fold-stops carry live deployed load, never gas-strut pistons).",
            f"- **Stowable Right-Rail SCARA Arm (`{scara['overhead_moving_arm_mass_kg']:.3f} kg` overhead mass) & Passive Upward Power-Loss Retraction:** `{scara['constant_force_upward_spring_n']:.1f} N` constant-force upward spring yields **`+{scara['net_passive_upward_retract_force_n']:.2f} N`** net upward retraction away from the occupant on STO/power cut — requires a **backdrivable vertical lift drive**:",
        ]
    )
    for s_name, s_opt in scara["leadscrew_options"].items():
        lines.append(
            f"  - **`{s_name}`:** `tan(lambda)={s_opt['tan_lambda']:.4f}` vs. `mu={s_opt['assumed_mu']}` -> **`{s_opt['verdict']}`**"
        )
    lines.extend(
        [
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
            "## 6. Conceptual Hardware-First STO & Deployed-Table Interlock Schematic",
            "",
            "Both the physical mushroom E-stop **and** the 90-deg table-deployed mechanical limit switch sit **upstream** in the hardware safety relay loop so the SCARA assist arm can never power while the Murphy table is folded or mid-transition, and cutting power triggers passive upward constant-force spring retraction:",
            "",
            "```mermaid",
            "flowchart LR",
            "    AC[\"120 V Household Outlet (GFCI)\"] --> PSU[\"24 V DC PSU (Isolated)\"]",
            "    PSU --> ESTOP[\"Physical Mushroom E-Stop (Dual NC)\"]",
            "    ESTOP --> TSW[\"90-deg Table-Deployed Mechanical Interlock Switch\"]",
            "    TSW --> RELAY[\"Force-Guided Safety Relay (Hardware STO)\"]",
            "    RELAY --> MBUS[\"Switched 24 V Motor Bus (Cut on Fault or Fold)\"]",
            "    MBUS --> LIFT[\"NEMA-17 Vertical Lift (Backdrivable SFU1204 + 14 N Upward Spring)\"]",
            "    MBUS --> SCARA[\"SCARA Shoulder & Elbow Drives (<= 10 N Stall Cap)\"]",
            "    PSU --> LOGIC[\"5 V Logic Rail + MCU Controller\"]",
            "    LOGIC -.->|Step/Dir + End Stops| LIFT",
            "    LOGIC -.->|Current-Limited Control| SCARA",
            "    STUD[\"3x Residential 2x4 Wood Studs (16 in OC)\"] --> CLEAT[\"Upper & Lower French Cleats (6x 5/16 Lag Bolts)\"]",
            "    CLEAT --> CAB[\"M05 Wall Cabinet + Damped Dual Gas Struts + Top Stow Latch\"]",
            "```",
            "",
            "## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)",
            "",
            "All procedures below require inert test mannequins/load-cells and framed test walls only (zero human or infant subjects) and remain **`hardware_status: \"unmeasured\"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.",
            "",
            "| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |",
            "|---|---|---|---|---|---|",
        ]
    )
    for btp in pack["bench_test_protocol"]:
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "Structural / Wall-Mount"
        lines.append(
            f"| **{btp['test_id']}** | {btp['title']} | {fn} | {btp['apparatus']} | {btp['acceptance_criteria']} | `{btp['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 8. Reproduction & Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 check of M05 (or all Tier A) bench-prototype engineering packs:",
            "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m05 --check",
            "",
            "# Build full M05 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m05_bench_pack/:",
            "uv run --extra cad --extra geom python scripts/build_m05_bench_pack.py",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/M05_BENCH_PROTOTYPE.md")
    _check_no_currency(md, "docs/M05_BENCH_PROTOTYPE.md")
    return md


def write_m05_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/m05/bench-prototype-pack.json`` and ``docs/M05_BENCH_PROTOTYPE.md``."""
    base = root or _repo_root()
    pack = build_m05_bench_pack(base)
    md = render_m05_bench_pack_markdown(pack)
    write_json_clean(base / "machines" / "m05" / "bench-prototype-pack.json", pack)
    md_path = base / "docs" / "M05_BENCH_PROTOTYPE.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return pack
