"""Zero-dependency M11 Bench-Prototype Engineering Package generator and validator.

Computes exact closed-form mechanical analyses directly from ``configs/m11.json``,
``machines/m11/{profile.json,sub-bom.json,subsystem-evidence.json}``, and
``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (rail fit, dual-rail parallelism, shuttle end-stop reserve, elevator
   engagement & perineal collar clearance, cassette bay indexing, and
   4-stage waste-drop corridor alignment).
2. Closed-form structural, deflection, buckling, backdrivable leadscrew vs.
   self-locking safety analysis, motor torque sizing, and ISO 898-1 / A2-70
   fastener joint load margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and ``scripts/build_m11_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) covering all 6 protective functions plus
   structural/tip/fastener bench tests, strictly preserving
   ``hardware_status: "unmeasured"`` and ``bench_measurements: []``.

Writes / Validates:
- ``machines/m11/bench-prototype-pack.json``
- ``docs/M11_BENCH_PROTOTYPE.md``

Zero third-party imports; runs cleanly under stock ``python3``.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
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

# Six canonical functional subassemblies for M11 exploded drawings & assembly workflow
M11_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Chassis Frame, Nursery Cladding, Anti-Tip Brackets & Tilt Wheels",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["chassis"],
        "notes": "35x35x3 mm 6061-T6 square tube pedestal, 2 mm washdown PETG panels/drip tray, rear ASTM-F2057 wall anti-tip brackets, and recessed rear tilt-and-roll nursery wheels.",
    },
    {
        "group_id": "G2",
        "title": "Seamless Contoured Changing Bed & Cam Thigh-Tilt Bolster",
        "explode_offset_mm": [0.0, 0.0, 260.0],
        "subsystems": ["bed_and_bolsters"],
        "notes": "Aperture-preserving underside-pocketed aluminum deck, seamless PU foam mattress with open 165x175 mm rounded-stadium perineal window, soft silicone collar, and 0-18 deg thigh-tilt bolster.",
    },
    {
        "group_id": "G3",
        "title": "Lower-Bay Supply Magazine & Removable Sealed Waste Pail",
        "explode_offset_mm": [-220.0, 0.0, -240.0],
        "part_prefixes": ["under_mag_", "lower_bay_sealed_waste_pail"],
        "notes": "Lower-bay pre-spread diaper magazine (left) and unobstructed sealed waste catch pail directly beneath the perineal drop corridor.",
    },
    {
        "group_id": "G4",
        "title": "Twin Synchronized Under-Aperture Force-Limited Elevator",
        "explode_offset_mm": [0.0, -280.0, -60.0],
        "subsystems": ["underbed_elevator", "passive_safety"],
        "notes": "Twin NEMA-17 lift drives, bored aluminum pedestals, telescoping guide barrels, backdrivable lift columns, downward return springs, calibrated <=10 N magnetic breakaway collars, and open-center fork platen.",
    },
    {
        "group_id": "G5",
        "title": "Under-Deck Dual-Rail Linear Shuttle & NEMA-23 Belt Drive",
        "explode_offset_mm": [0.0, 280.0, 40.0],
        "subsystems": ["underbed_shuttle"],
        "notes": "Twin 22 mm hardened steel guide shafts, PETG end supports, shaft stop collars, POM bearing blocks, rear-corridor NEMA-23 GT2 belt drive & idler, aluminum carrier stringers, and cassette pocket cleats.",
    },
    {
        "group_id": "G6",
        "title": "Three Quick-Release Washdown Cassettes (A: Peel, B: Wash-Wipe-Dry, C: Apply)",
        "explode_offset_mm": [0.0, 0.0, 120.0],
        "per_cassette_x_fan_mm": {"cass_a": -160.0, "cass_b": 0.0, "cass_c": 160.0},
        "part_prefixes": ["cass_a_", "cass_b_", "cass_c_"],
        "notes": "Three slide-out washdown modular trays seating directly onto shuttle stringers and lifted individually by the open-center elevator fork.",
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


def compute_m11_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups from configs/m11.json."""
    w = float(cfg["cabinet_width_mm"])
    f = float(cfg["frame_tube_mm"])
    pitch = float(cfg["cassette_pitch_mm"])
    ap_x = float(cfg["aperture_center_x_mm"])
    rail_d = float(cfg["rail_diameter_mm"])
    rail_clr = float(cfg["rail_radial_clearance_mm"])
    lift_stroke = float(cfg["lift_stroke_mm"])
    deck_h = float(cfg["deck_height_mm"])

    # 1. Shuttle linear rail radial clearance (h6 shaft vs. CNC/printed POM bearing bore)
    # h6 on 22 mm shaft is +0.000 / -0.013 mm -> centered nominal 21.9935 +- 0.0065 mm (radius 10.9968 +- 0.0033 mm)
    bore_r = (rail_d + 2.0 * rail_clr) / 2.0
    s1 = _stackup_stats(
        "TS-01",
        "Shuttle 22 mm Linear Shaft-to-POM Bearing Radial Clearance",
        [
            {"feature": "POM bearing block bore radius (reamed after print/CNC)", "sign": 1, "nominal_mm": bore_r, "tol_plus_minus_mm": 0.08, "process": "FDM+ream/CNC POM"},
            {"feature": "Hardened 22 mm h6 shaft radius (21.9935/2)", "sign": -1, "nominal_mm": rail_d / 2.0 - 0.0033, "tol_plus_minus_mm": 0.0033, "process": "Precision ground h6"},
            {"feature": "Thermal expansion delta (POM vs. steel over +-10 C home swing)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.012, "process": "Thermal"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.45,
        mitigation="Ream printed POM bearing bores to 22.50 +-0.08 mm (or drop in COTS LM22UU pillow blocks) so radial clearance stays >= 0.15 mm WC with zero binding.",
    )

    # 2. Dual-rail parallelism & center-to-center span float (390 mm spacing)
    s2 = _stackup_stats(
        "TS-02",
        "Dual Shuttle Rail Center-to-Center Span Error (Front vs. Rear Rail)",
        [
            {"feature": "Left/right crossbeam SK22/support hole spacing (390 mm)", "sign": 1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.25, "process": "Drill jig on 35 mm tube"},
            {"feature": "PETG rail end-support bore concentricity (2x)", "sign": 1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.20, "process": "FDM PETG"},
            {"feature": "Shuttle stringer tie-bar span tolerance", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.15, "process": "CNC/laser Al"},
            {"feature": "POM bearing block center-to-mount face tolerance (2x)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.15, "process": "FDM/CNC POM"},
        ],
        min_acceptable_mm=-0.80,
        max_acceptable_mm=0.80,
        mitigation="Master-rail / floating-rail convention: dowel-locate front rail supports tightly and use +-1.0 mm Y-slotted mounting holes on rear bearing blocks to eliminate over-constraint binding.",
    )

    # 3. Shuttle X-travel end-stop reserve at extreme Cassette A index (shuttle_x = ap_x + pitch)
    inner_half_x = w / 2.0 - f - 26.2 - 10.4  # Inside end support (26.2) + stop collar (10.4)
    shuttle_max_x = (ap_x + pitch) + (pitch + 99.0)  # Cassette A aligned under aperture_center_x_mm
    # Wait: check exact outer edge of shuttle stringer: shuttle_x_max = ap_x + pitch = 258, half stringer = pitch + 99 = 297 -> 555 vs inner_half_x = 568.4
    s3 = _stackup_stats(
        "TS-03",
        "Shuttle Extreme-Travel End-Stop Reserve (Cassette A Index to Stop Collar)",
        [
            {"feature": "Cabinet half-width inside 35 mm corner posts", "sign": 1, "nominal_mm": w / 2.0 - f, "tol_plus_minus_mm": 0.50, "process": "Saw-cut 6061 tube"},
            {"feature": "Rail end support block + shaft stop collar axial stack", "sign": -1, "nominal_mm": 36.6, "tol_plus_minus_mm": 0.35, "process": "FDM+COTS collar"},
            {"feature": "Shuttle index travel (ap_x + pitch)", "sign": -1, "nominal_mm": ap_x + pitch, "tol_plus_minus_mm": 0.40, "process": "GT2 belt + home switch"},
            {"feature": "Shuttle half-length (pitch + 99 mm stringer overhang)", "sign": -1, "nominal_mm": pitch + 99.0, "tol_plus_minus_mm": 0.25, "process": "CNC Al stringer"},
        ],
        min_acceptable_mm=5.0,
        max_acceptable_mm=None,
        mitigation="13.4 mm nominal reserve (11.9 mm WC min) to clamped shaft stop collars; home optical/micro-switch triggers 5 mm before hard stop.",
    )

    # 4. Elevator fork vertical clearance at rest (platen top 592.0 vs cassette bottom 592.4) & full-stroke collar margin
    # At full stroke (90 mm): Cassette A rocker top sits at 745 + 90 = 835 mm vs bed_aperture_soft_collar bottom at deck_h - 2 = 858 mm
    s4 = _stackup_stats(
        "TS-04",
        "Elevator Full-Stroke Upper Clearance to Perineal Soft Aperture Collar",
        [
            {"feature": "Bed aperture soft collar underside Z (deck_h - 2 mm)", "sign": 1, "nominal_mm": deck_h - 2.0, "tol_plus_minus_mm": 0.80, "process": "Frame weld/bolt stack"},
            {"feature": "Cassette A parked rocker top Z (at lift_z = 0)", "sign": -1, "nominal_mm": 745.0, "tol_plus_minus_mm": 0.60, "process": "Shuttle + cassette stack"},
            {"feature": "Elevator lift stroke (nominal 90 mm + end-stop overtravel)", "sign": -1, "nominal_mm": lift_stroke, "tol_plus_minus_mm": 0.50, "process": "Leadscrew + limit switch"},
            {"feature": "Soft elastomer collar compression/sag allowance", "sign": -1, "nominal_mm": 2.0, "tol_plus_minus_mm": 0.40, "process": "Shore 30A silicone"},
        ],
        min_acceptable_mm=15.0,
        max_acceptable_mm=None,
        mitigation="21.0 mm nominal (18.7 mm WC min) vertical buffer below the soft perineal collar; add 0.5 mm brass shim washers under elevator pedestals during commissioning to dial 0.4-0.8 mm unloaded fork clearance.",
    )

    # 5. Cassette drop-in pocket clearance between POM indexing cleats (pitch=198, cleats=10, widest tray B=176)
    s5 = _stackup_stats(
        "TS-05",
        "Washdown Cassette B Drop-In X-Clearance Between POM Indexing Cleats",
        [
            {"feature": "Nominal cassette bay pitch between cleat centers", "sign": 1, "nominal_mm": pitch, "tol_plus_minus_mm": 0.25, "process": "CNC Al stringer holes"},
            {"feature": "Two half-cleat widths (10 mm cleat total)", "sign": -1, "nominal_mm": 10.0, "tol_plus_minus_mm": 0.20, "process": "FDM/CNC POM"},
            {"feature": "Widest cassette carrier tray X-width (Cassette B = 176 mm)", "sign": -1, "nominal_mm": 176.0, "tol_plus_minus_mm": 0.20, "process": "Laser/CNC 8 mm Al"},
        ],
        min_acceptable_mm=4.0,
        max_acceptable_mm=16.0,
        mitigation="12.0 mm nominal (11.35 mm WC min) total bay clearance with 45 deg chamfered cleat tops for effortless one-handed washdown tray insertion.",
    )

    # 6. Four-stage concentric waste-drop corridor margin (165x175 bed -> 128x128 Cass A -> 118x178 fork -> 174x174 pail)
    # Tightest lateral step: bed window X=165 -> Cass A chute throat 128 -> fork opening 118 -> pail inner 174 (pail catches 118+56 mm wide)
    s6 = _stackup_stats(
        "TS-06",
        "Perineal Waste-Drop Corridor Concentric Radial Margin (Fork 118 mm to Pail 174 mm)",
        [
            {"feature": "Lower waste pail inner half-width (174 / 2)", "sign": 1, "nominal_mm": 87.0, "tol_plus_minus_mm": 0.50, "process": "Fabricated/printed PETG"},
            {"feature": "Elevator lift fork inner half-width (118 / 2)", "sign": -1, "nominal_mm": 59.0, "tol_plus_minus_mm": 0.20, "process": "CNC Al platen"},
            {"feature": "Waste pail drip-tray locator play", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 1.00, "process": "Removable pail clearance"},
            {"feature": "Elevator column-to-frame X assembly offset", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.50, "process": "Frame assembly"},
        ],
        min_acceptable_mm=20.0,
        max_acceptable_mm=None,
        mitigation="28.0 mm nominal radial capture overhang (25.8 mm WC min) around the fork opening guarantees zero snagging into the lower-bay sealed waste pail.",
    )
    return [s1, s2, s3, s4, s5, s6]


def compute_m11_structural_and_drive_loads(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m11: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form structural stiffness, buckling, backdrivability, torque, and fastener calculations."""
    w_mm = float(cfg["cabinet_width_mm"])
    f_mm = float(cfg["frame_tube_mm"])
    t_mm = float(cfg["frame_wall_mm"])
    rail_d_mm = float(cfg["rail_diameter_mm"])
    preload_n = float(cfg["return_spring_preload_n"])
    apply_cap_n = float(cfg["apply_force_ceiling_n"])

    # 1. Top bed support rails (4x 35x35x3 mm 6061-T6 hollow tubes: 2 outer top beams + 2 inner bed support rails)
    span_mm = w_mm - 2.0 * f_mm  # 1210 mm
    e_al_mpa = 68_900.0
    sy_al_mpa = 276.0
    i_tube_mm4 = (f_mm**4 - (f_mm - 2.0 * t_mm) ** 4) / 12.0
    # Conservative: assume only the 2 inner bed_support_rails carry 100% of toddler_p95 (12.5 kg) + 100 N caregiver lean
    working_load_n = 12.5 * 9.81 + 100.0  # 222.6 N
    proof_load_n = 2.5 * working_load_n   # 556.6 N (2.5x static proof assumption)
    n_rails_bed = 2
    deflect_bed_working_mm = (working_load_n * (span_mm**3)) / (48.0 * e_al_mpa * (n_rails_bed * i_tube_mm4))
    m_max_proof_nmm = (proof_load_n * span_mm) / 4.0
    sigma_bed_proof_mpa = (m_max_proof_nmm * (f_mm / 2.0)) / (n_rails_bed * i_tube_mm4)
    sf_bed_yield = sy_al_mpa / max(1e-6, sigma_bed_proof_mpa)

    # 2. Twin 22 mm hardened steel shuttle guide rails (8.5 kg moving shuttle + 3 cassettes)
    e_st_mpa = 200_000.0
    sy_st_mpa = 500.0  # Case-hardened CF53 / C45 linear shafting
    i_rail_pair_mm4 = 2.0 * (math.pi * (rail_d_mm**4) / 64.0)
    shuttle_load_n = 8.5 * 9.81  # 83.385 N
    deflect_rail_mm = (shuttle_load_n * (span_mm**3)) / (48.0 * e_st_mpa * i_rail_pair_mm4)
    sigma_rail_mpa = ((shuttle_load_n * span_mm / 4.0) * (rail_d_mm / 2.0)) / i_rail_pair_mm4

    # 3. Twin elevator lift columns (28 mm dia steel plungers, L=234 mm, fixed-guided K=1.0 conservative)
    plunger_d_mm = 28.0
    plunger_l_mm = 234.0
    i_plunger_mm4 = math.pi * (plunger_d_mm**4) / 64.0
    p_euler_one_n = (math.pi**2 * e_st_mpa * i_plunger_mm4) / (plunger_l_mm**2)
    est_stage_mass_kg = 2.4
    net_downward_retract_n = est_stage_mass_kg * 9.81 + preload_n  # 37.54 N downward on power loss

    # 4. CRITICAL SAFETY MECHANICS: Leadscrew Backdrivability for Passive Downward Power-Loss Retraction
    # Condition for passive downward backdriving: tan(lambda) > mu_eff (friction angle)
    dm_tr8_mm = 7.0
    mu_pom_nut = 0.12
    tan_tr8x2 = 2.0 / (math.pi * dm_tr8_mm)   # 0.0909 < 0.12 -> SELF-LOCKING (REJECTED!)
    tan_tr8x8 = 8.0 / (math.pi * dm_tr8_mm)   # 0.3638 > 0.12 -> BACKDRIVABLE (3.03x)
    dm_ball_mm = 12.0
    mu_ball = 0.008
    tan_sfu1204 = 4.0 / (math.pi * dm_ball_mm)  # 0.1061 >> 0.008 -> BACKDRIVABLE (13.26x)

    # Motor torque sizing (analytical estimates)
    # Shuttle NEMA-23 with 26 mm GT2 pulley (r = 0.013 m): F = mu_slide * m * g + m * a (mu=0.12, a=0.8 m/s^2)
    shuttle_force_n = 0.12 * 8.5 * 9.81 + 8.5 * 0.8 + 3.0  # +3 N belt/seal drag = ~19.8 N
    shuttle_torque_nm = shuttle_force_n * 0.013
    # Twin elevator NEMA-17 with SFU1204 ballscrew (lead=4 mm, eta=0.90) lifting total 48 N (24 N/column incl. spring + 10 N apply)
    elev_force_per_col_n = (est_stage_mass_kg * 9.81 + preload_n + apply_cap_n) / 2.0
    elev_torque_per_motor_nm = (elev_force_per_col_n * 0.004) / (2.0 * math.pi * 0.90)

    # 5. Fastener Joint Load Schedule (ISO 898-1 Class 8.8 / A2-70 SS; strictly analytical, unmeasured on hardware)
    tip_n = float(home_fit_m11["home_stability_sim"]["tip_threshold_n"])
    m11_mass_kg = float(profile["diaper_mode_metrics"]["standard_tabbed"]["total_estimated_mass_kg"])
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "35 mm structural frame corners & bed-support rails",
            "fastener": "M6x20 ISO 4762 SHCS (A2-70 SS) + corner gussets",
            "qty": 56,
            "governing_load_n": round(proof_load_n, 1),
            "per_bolt_working_shear_n": round(proof_load_n / 8.0, 1),
            "tensile_stress_area_mm2": 20.1,
            "nominal_a2_70_proof_load_n": 9045.0,
            "analytical_safety_factor": round(9045.0 / max(1.0, proof_load_n / 8.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "Rear ASTM-F2057 wall anti-tip tether brackets (2x)",
            "fastener": "4x M6x20 SHCS to frame + 2x 5/16 in x 3 in lag screws into wood wall studs",
            "qty": 6,
            "governing_load_n": round(max(200.0, tip_n), 1),
            "per_bolt_working_shear_n": round(max(200.0, tip_n) / 2.0, 1),
            "tensile_stress_area_mm2": 20.1,
            "nominal_a2_70_proof_load_n": 9045.0,
            "analytical_safety_factor": round(9045.0 / max(1.0, max(200.0, tip_n) / 2.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Twin 22 mm rail end supports & NEMA-23 shuttle drive bracket",
            "fastener": "M5x16 SHCS (Class 8.8 / A2-70) + M5 nyloc nuts",
            "qty": 24,
            "governing_load_n": round(shuttle_load_n + shuttle_force_n, 1),
            "per_bolt_working_shear_n": round((shuttle_load_n + shuttle_force_n) / 8.0, 1),
            "tensile_stress_area_mm2": 14.2,
            "nominal_a2_70_proof_load_n": 6390.0,
            "analytical_safety_factor": round(6390.0 / max(1.0, (shuttle_load_n + shuttle_force_n) / 8.0), 1),
            "recommended_torque_nm": 4.2,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Magnetic breakaway elevator collars (2x) -> open-center lift fork",
            "fastener": "M4x12 non-magnetic 316 SS / brass SHCS (avoids shunting N52 magnetic flux)",
            "qty": 8,
            "governing_load_n": round(apply_cap_n * 2.0, 1),
            "per_bolt_working_shear_n": round(apply_cap_n * 2.0 / 8.0, 2),
            "tensile_stress_area_mm2": 8.78,
            "nominal_a2_70_proof_load_n": 3951.0,
            "analytical_safety_factor": round(3951.0 / max(1.0, apply_cap_n * 2.0 / 8.0), 1),
            "recommended_torque_nm": 2.0,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "Lower rear tilt-and-roll nursery transport wheel brackets (2x)",
            "fastener": "M6x20 SHCS + M8 axle shoulder bolts",
            "qty": 6,
            "governing_load_n": round(m11_mass_kg * 9.81, 1),
            "per_bolt_working_shear_n": round((m11_mass_kg * 9.81) / 2.0, 1),
            "tensile_stress_area_mm2": 20.1,
            "nominal_a2_70_proof_load_n": 9045.0,
            "analytical_safety_factor": round(9045.0 / max(1.0, (m11_mass_kg * 9.81) / 2.0), 1),
            "recommended_torque_nm": 6.5,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "bed_support_rails_6061_t6": {
            "tube_section_mm": f"{f_mm:.0f}x{f_mm:.0f}x{t_mm:.0f}",
            "span_mm": round(span_mm, 1),
            "i_single_tube_mm4": round(i_tube_mm4, 1),
            "working_load_n": round(working_load_n, 2),
            "proof_load_2_5x_n": round(proof_load_n, 2),
            "midspan_deflection_working_mm": round(deflect_bed_working_mm, 4),
            "span_to_deflection_ratio": round(span_mm / max(1e-6, deflect_bed_working_mm), 0),
            "bending_stress_proof_mpa": round(sigma_bed_proof_mpa, 2),
            "yield_safety_factor_at_2_5x_proof": round(sf_bed_yield, 2),
        },
        "shuttle_guide_rails_steel": {
            "rail_diameter_mm": rail_d_mm,
            "span_mm": round(span_mm, 1),
            "moving_shuttle_load_n": round(shuttle_load_n, 2),
            "midspan_deflection_mm": round(deflect_rail_mm, 4),
            "deflection_limit_mm": 0.80,
            "bending_stress_mpa": round(sigma_rail_mpa, 2),
            "yield_safety_factor": round(sy_st_mpa / max(1e-6, sigma_rail_mpa), 1),
        },
        "elevator_columns_and_backdrivability": {
            "plunger_diameter_mm": plunger_d_mm,
            "plunger_length_mm": plunger_l_mm,
            "euler_buckling_load_per_column_kn": round(p_euler_one_n / 1000.0, 2),
            "net_passive_downward_retract_force_n": round(net_downward_retract_n, 2),
            "leadscrew_options": {
                "TR8x2_single_start": {
                    "helix_angle_deg": round(math.degrees(math.atan(tan_tr8x2)), 2),
                    "tan_lambda": round(tan_tr8x2, 4),
                    "assumed_mu": mu_pom_nut,
                    "backdrivable": False,
                    "verdict": "REJECTED: self-locking (tan_lambda < mu) prevents passive downward power-loss retraction!",
                },
                "TR8x8_4start_pom_nut": {
                    "helix_angle_deg": round(math.degrees(math.atan(tan_tr8x8)), 2),
                    "tan_lambda": round(tan_tr8x8, 4),
                    "assumed_mu": mu_pom_nut,
                    "backdrive_margin_ratio": round(tan_tr8x8 / mu_pom_nut, 2),
                    "backdrivable": True,
                    "verdict": "ACCEPTED_CANDIDATE: backdrivable (3.0x margin); requires BTP-02 physical drop test.",
                },
                "SFU1204_ballscrew_recommended": {
                    "helix_angle_deg": round(math.degrees(math.atan(tan_sfu1204)), 2),
                    "tan_lambda": round(tan_sfu1204, 4),
                    "assumed_mu": mu_ball,
                    "backdrive_margin_ratio": round(tan_sfu1204 / mu_ball, 2),
                    "backdrivable": True,
                    "verdict": "RECOMMENDED_CANDIDATE: high-efficiency backdrivable ballscrew (13.3x margin); requires BTP-02 bench drop verification.",
                },
            },
        },
        "drive_torque_sizing": {
            "shuttle_nema23_gt2": {
                "pulley_pitch_radius_mm": 13.0,
                "estimated_peak_drive_force_n": round(shuttle_force_n, 2),
                "required_torque_nm": round(shuttle_torque_nm, 3),
                "typical_nema23_holding_torque_nm": 1.26,
                "analytical_torque_margin": round(1.26 / max(1e-6, shuttle_torque_nm), 1),
            },
            "elevator_twin_nema17_sfu1204": {
                "lift_force_per_column_n": round(elev_force_per_col_n, 2),
                "required_torque_per_motor_nm": round(elev_torque_per_motor_nm, 4),
                "typical_nema17_holding_torque_nm": 0.45,
                "analytical_torque_margin": round(0.45 / max(1e-6, elev_torque_per_motor_nm), 1),
            },
        },
        "fastener_joints": fastener_joints,
    }


def build_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build BTP-01..BTP-08 unmeasured hardware qualification protocol mapped 1:1 to subsystem-evidence.json."""
    prot = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if prot[fn]["hardware_status"] != "unmeasured":
            raise SchemaValidationError(f"M11 evidence {fn} unexpectedly not 'unmeasured'")

    return [
        {
            "test_id": "BTP-01",
            "title": "Calibrated <= 10 N Magnetic Elevator Breakaway & Opposing Pinch Force Bench Audit",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 0-100 N S-beam load cell + Shore 30A silicone compliance puck + 1 kHz DAQ mounted in perineal aperture test fixture (no human or animal subjects).",
            "procedure": [
                "Command elevator upward at nominal speed across all 3 cassettes (A, B, C) into fixed load-cell block at 15, 45, and 85 mm stroke heights.",
                "Repeat 20 cycles per height and at +-15 mm off-center eccentricity on the lifting fork.",
                "Record peak contact force before N52 magnetic collar decoupling and residual steady force after decoupling.",
            ],
            "acceptance_criteria": "Peak breakaway force <= 10.0 N nominal (<= 12.0 N worst-case across 60 trials); post-decouple residual force <= 2.0 N; zero mechanical jamming.",
        },
        {
            "test_id": "BTP-02",
            "title": "Unpowered Downward Gravity + Return-Spring Retraction Drop Test",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "24 V mains contactor kill-switch + high-speed camera / linear potentiometer (1 kHz) + 0.0 to 3.0 kg cassette test weights.",
            "procedure": [
                "Elevate each cassette (A, B, C) to 25%, 50%, and 100% (90 mm) stroke under normal power.",
                "Open upstream 24 V safety contactor abruptly (both with stepper driver enabled and with motor coil shorted/open fault states).",
                "Verify backdrivable SFU1204/TR8x8 columns retract cleanly downward onto lower hard stops without stalling.",
            ],
            "acceptance_criteria": "100% downward retraction away from changing deck in <= 0.50 s across all 3 cassettes and motor-winding fault modes; zero upward jump or mid-stroke hang-up.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop Dual-Channel Safety Relay De-Energization Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "4-channel oscilloscope probing mushroom E-stop NC contact, safety relay coil, 24 V motor bus, and stepper phase current shunt.",
            "procedure": [
                "Run shuttle at peak indexing speed and elevator at peak upward velocity.",
                "Trigger physical mushroom E-stop independently of microcontroller firmware (firmware halted/wedged test case included).",
                "Measure elapsed time from switch contact opening to < 5% motor bus current and full mechanical stop.",
            ],
            "acceptance_criteria": "Electrical Safe-Torque-Off <= 25 ms; full mechanical stop <= 100 ms; elevator simultaneously initiates passive downward retract (BTP-02).",
        },
        {
            "test_id": "BTP-04",
            "title": "Gravity-Head Warm Mist Thermostatic Scald Cutoff & Air-Knife Thermal Cutoff",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated Type-K surface/fluid thermocouples (<= 0.2 C), 0-30 kPa digital manometer, and independent mechanical bimetallic thermal cutoff.",
            "procedure": [
                "Measure Cassette B mist nozzle fluid temperature and hydrostatic head pressure across 50 cycles and simulated heater-MOSFET stuck-ON fault.",
                "Measure laminar air-knife outlet temperature at 40 mm nozzle distance under blocked-intake fault.",
            ],
            "acceptance_criteria": "Fluid and air outlet temperatures strictly <= 38.0 C nominal and <= 40.0 C under single-point heater fault (hardware thermal fuse opens); spray pressure <= 15 kPa gravity head.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Subsystem Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & wiring harness inspection checklist.",
            "procedure": [
                "Verify zero UV-C emitters, drivers, or high-voltage germicidal lamps exist on the M11 prototype (M11 uses removable dishwasher-safe washdown cassettes instead of UV).",
            ],
            "acceptance_criteria": "Confirmed zero UV emitters present; if a future variant adds UV, dual mechanical shutter switches must be qualified separately.",
        },
        {
            "test_id": "BTP-06",
            "title": "Washdown Cassette Seal, Bio-Soil Containment & Removable Wipe-Web Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe colored viscous simulant, UV-fluorescent tracer dye, household sink/dishwasher wash cycle, and IPX4 splash nozzle.",
            "procedure": [
                "Run 10 simulated inert-mannequin cycles using viscous tracer simulant across Cassette A drop chute, Cassette B wipe-web ratchet, and lower sealed waste pail.",
                "Inspect under UV blacklight for ingress onto 22 mm linear rails, NEMA-17/23 motors, or electronics enclosure; verify all 3 cassettes slide out tool-free.",
            ],
            "acceptance_criteria": "Zero tracer ingress into drive rails or electronics bay; 100% tool-free cassette and drip-pan removal; one-way 14-tooth wipe ratchet shows zero soiled-web back-feed.",
        },
        {
            "test_id": "BTP-07",
            "title": "Static Structural Proof Load (2.5x) & Rail Deflection Verification",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated deadweights (557 N = 2.5x working load on bed; 85 N on shuttle), 0.01 mm dial indicators, and torque wrench.",
            "procedure": [
                "Apply 557 N distributed across changing bed deck for 10 minutes; measure mid-span deflection and post-unload permanent set.",
                "Measure 22 mm shuttle rail mid-span deflection under loaded 3-cassette shuttle; verify smooth indexing across full stroke.",
            ],
            "acceptance_criteria": "Deck permanent set <= 0.10 mm; working-load deflection <= 1.0 mm; shuttle rail deflection <= 0.80 mm; zero fastener loosening.",
        },
        {
            "test_id": "BTP-08",
            "title": "Residential Stability, Tip-Over & Wall Anti-Tip Tether Pull Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-500 N calibrated push-pull force gauge, digital inclinometer, wood wall-stud test rig, and 12.5 kg inert toddler mannequin.",
            "procedure": [
                "Verify unanchored cabinet resists >= 100 N horizontal deck-edge bump and 100 N down + 50 N front caregiver lean without lifting feet or tilting >= 3.0 deg.",
                "Anchor twin rear wall anti-tip brackets into 2x 16-in OC studs and pull-test forward to 250 N static load for 60 s.",
            ],
            "acceptance_criteria": "Unanchored lean tilt < 3.0 deg; anchored bracket withstands 250 N static pull with zero bracket deformation or stud pull-out; tilt-and-roll wheels stay >= 2 mm off floor when level.",
        },
    ]


def build_m11_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M11 bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m11.json").read_text(encoding="utf-8"), source="configs/m11.json")
    profile = load_machine_profile(base, "m11")
    evidence = load_subsystem_evidence(base, "m11")
    sb_raw = loads_strict_json((base / "machines" / "m11" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m11/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m11 = next(r for r in home_fit["machines"] if r["machine_id"] == "m11")

    stackups = compute_m11_tolerance_stackups(cfg)
    loads = compute_m11_structural_and_drive_loads(cfg, profile, home_fit_m11)
    protocol = build_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m11_panel_rear_cladding", "material": "petg", "thickness_mm": 2.0, "process": "Laser / CNC router"},
        {"dxf_name": "m11_panel_side_left", "material": "petg", "thickness_mm": 2.0, "process": "Laser / CNC router"},
        {"dxf_name": "m11_panel_side_right", "material": "petg", "thickness_mm": 2.0, "process": "Laser / CNC router"},
        {"dxf_name": "m11_lower_bay_drip_tray", "material": "petg", "thickness_mm": 2.0, "process": "Laser / CNC router"},
        {"dxf_name": "m11_elevator_base_pedestal_front", "material": "aluminum_6061", "thickness_mm": 24.0, "process": "3-axis CNC mill"},
        {"dxf_name": "m11_elevator_base_pedestal_rear", "material": "aluminum_6061", "thickness_mm": 24.0, "process": "3-axis CNC mill"},
        {"dxf_name": "m11_elevator_lift_platen", "material": "aluminum_6061", "thickness_mm": 18.0, "process": "Waterjet / CNC mill (inner cutout)"},
        {"dxf_name": "m11_shuttle_drive_motor_bracket", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m11_shuttle_idler_bracket", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m11_shuttle_stringer_front", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m11_shuttle_stringer_rear", "material": "aluminum_6061", "thickness_mm": 14.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "m11_cass_a_carrier_frame", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill (inner cutout)"},
        {"dxf_name": "cass_a_peel_peel_rocker_front", "material": "pom_acetal", "thickness_mm": 8.0, "process": "CNC / FDM POM (compliant peel rocker)"},
        {"dxf_name": "cass_a_peel_peel_rocker_rear", "material": "pom_acetal", "thickness_mm": 8.0, "process": "CNC / FDM POM (compliant peel rocker)"},
        {"dxf_name": "m11_cass_b_carrier_tray", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill"},
        {"dxf_name": "cass_b_wipe_ratchet_wheel", "material": "pom_acetal", "thickness_mm": 8.0, "process": "CNC / FDM POM (14-tooth ratchet)"},
        {"dxf_name": "cass_b_wipe_ratchet_pawl", "material": "pom_acetal", "thickness_mm": 8.0, "process": "CNC / FDM POM (anti-reverse pawl)"},
        {"dxf_name": "m11_cass_c_carrier_tray", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC mill"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m11",
        "code": "M11",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m11["home_tier"],
        "home_track": home_fit_m11["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m11.json",
            "source_profile": "machines/m11/profile.json",
            "source_sub_bom": "machines/m11/sub-bom.json",
            "source_evidence": "machines/m11/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m11["gates"]["doorway_pass"]),
            "tip_threshold_n": float(home_fit_m11["home_stability_sim"]["tip_threshold_n"]),
        },
        "subassembly_groups": list(M11_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m11/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m11/bench-prototype-pack.json")
    return pack


def validate_m11_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M11 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m11/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m11/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    # Every bench test procedure must stay explicitly unmeasured with empty bench_measurements
    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("bench_test_protocol must contain at least 6 procedures")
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
            f"bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    # Fastener joints must remain unmeasured on hardware
    joints = data.get("structural_and_drive_calculations", {}).get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("structural_and_drive_calculations.fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Backdrivability safety invariant: TR8x2 must be flagged non-backdrivable, SFU1204 backdrivable
    screws = data["structural_and_drive_calculations"]["elevator_columns_and_backdrivability"]["leadscrew_options"]
    if screws["TR8x2_single_start"]["backdrivable"] is not False:
        raise SchemaValidationError("TR8x2_single_start must be flagged backdrivable=False (self-locking)")
    if screws["SFU1204_ballscrew_recommended"]["backdrivable"] is not True:
        raise SchemaValidationError("SFU1204_ballscrew_recommended must be backdrivable=True")

    if root is not None:
        expected = build_m11_bench_pack(root)
        if data != expected:
            raise SchemaValidationError("machines/m11/bench-prototype-pack.json is out of sync with configs/m11.json or ledgers")
    return data


def render_m11_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render deterministic, honest engineering dossier (``docs/M11_BENCH_PROTOTYPE.md``)."""
    bom = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    bed = loads["bed_support_rails_6061_t6"]
    rail = loads["shuttle_guide_rails_steel"]
    elev = loads["elevator_columns_and_backdrivability"]
    drv = loads["drive_torque_sizing"]

    lines: list[str] = [
        "# M11 Under-Bed 3-Cassette Shuttle — Bench-Prototype Engineering Package",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All tolerance stack-ups, closed-form structural/fastener calculations, exploded CAD drawings, CNC/laser DXF cut profiles, "
        "and bench-test protocols below are **agent-run engineering studies pending owner review**.",
        ">",
        "> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`",
        "> - Every physical bench test (`BTP-01`–`BTP-08`) and all six protective functions remain **`hardware_status: \"unmeasured\"`** (`bench_measurements: []`). This document specifies *how* to instrument and test an inert bench prototype — it is NOT a certification or clinical/infant-use approval.",
        "",
        "## 1. Reconciled M11 Home Champion Baseline",
        "",
        f"- **Home-Fit Classification:** `{pack['home_fit_tier']}` (`{pack['home_track']}`, see [`docs/HOME_FIT.md`](HOME_FIT.md))",
        f"- **Modeled CAD BOM:** `{bom['total_parts']}` B-Rep solids (`{bom['fabricated_parts']}` fabricated structural, `{bom['printable_parts']}` 3D-printable PETG/POM `<= 250 mm` bed, `{bom['cots_modeled_parts']}` modeled COTS hardware/drives, `{bom['soft_consumable_parts']}` soft contact/consumables)",
        f"- **Mass & Overhead Moving Mass:** `{bom['total_estimated_mass_kg']:.2f} kg` total | **`{bom['overhead_moving_mass_kg']:.3f} kg` moving above changing pad**",
        f"- **Residential Envelope & Stability (Sim):** `{bom['stowed_footprint_mm'][0]:.0f} x {bom['stowed_footprint_mm'][1]:.0f} x {bom['stowed_footprint_mm'][2]:.0f} mm` (`doorway_pass: {bom['doorway_pass']}` <= 760 mm), floating-base tip threshold `{bom['tip_threshold_n']:.1f} N` + rear ASTM-F2057 wall anti-tip brackets + recessed tilt-and-roll nursery wheels.",
        "- **Machine-Readable Pack:** [`machines/m11/bench-prototype-pack.json`](../machines/m11/bench-prototype-pack.json) | [`machines/m11/sub-bom.json`](../machines/m11/sub-bom.json) | [`machines/m11/subsystem-evidence.json`](../machines/m11/subsystem-evidence.json)",
        "",
        "## 2. Six-Group Exploded Subassembly Breakdown",
        "",
        f"Run `uv run --extra cad --extra geom python scripts/build_m11_bench_pack.py` to generate the full fail-closed fabrication pack under `builds/m11_bench_pack/` (excluded from Git via `.gitignore` to keep the repository lightweight): exploded isometric/front/side SVG+PNG drawings, per-subassembly orthographic drawings, full & subassembly STEP files, all `{len(pack['dxf_plate_catalog'])}` multi-layer R2010 CNC/laser DXFs, all `{bom['printable_stl_export_count']}` PrusaSlicer-verified printable STLs, CSV cut/fastener lists, and SHA-256 manifest.",
        "",
        "| Group | Subassembly Title | Explosion Vector (mm) | Key Mechanical Scope |",
        "|---|---|---|---|",
    ]
    for grp in pack["subassembly_groups"]:
        vec = grp["explode_offset_mm"]
        lines.append(
            f"| **{grp['group_id']}** | {grp['title']} | `({vec[0]:+.0f}, {vec[1]:+.0f}, {vec[2]:+.0f})` | {grp['notes']} |"
        )

    lines.extend(
        [
            "",
            f"## 3. Multi-Layer R2010 CNC / Laser DXF Fabrication Catalog (`{len(pack['dxf_plate_catalog'])}` Plates & Mechanism Profiles)",
            "",
            "Every flat plate exports with explicit CAD layers (`OUTER_PROFILE`, `INNER_CUTOUTS` for open-center waste-drop windows, and `HOLES` in mm):",
            "",
            "| DXF File Stem | Material | Thickness (mm) | Suggested Prototype Process |",
            "|---|---|---:|---|",
        ]
    )
    for d in pack["dxf_plate_catalog"]:
        lines.append(f"| `{d['dxf_name']}.dxf` | `{d['material']}` | {d['thickness_mm']:.1f} | {d['process']} |")

    lines.extend(
        [
            "",
            "## 4. Critical 1D Tolerance Stack-Ups (Worst-Case & 3-Sigma RSS)",
            "",
            "| ID | Tolerance Loop | Nominal (mm) | WC `+-` (mm) | RSS `+-` (mm) | WC Range (mm) | Status | Design / Assembly Mitigation |",
            "|---|---|---:|---:|---:|---|---|---|",
        ]
    )
    for st in pack["tolerance_stackups"]:
        rng = f"[{st['wc_range_mm'][0]:.2f}, {st['wc_range_mm'][1]:.2f}]"
        lines.append(
            f"| **{st['stack_id']}** | {st['title']} | {st['nominal_mm']:.3f} | {st['wc_plus_minus_mm']:.3f} | "
            f"{st['rss_plus_minus_mm']:.3f} | `{rng}` | `{st['analytical_status']}` | {st['design_mitigation']} |"
        )

    lines.extend(
        [
            "",
            "## 5. Closed-Form Structural, Backdrivability & Drive Sizing Analyses (Analytical Only)",
            "",
            f"- **Bed Support Rails (`{bed['tube_section_mm']} mm` 6061-T6, span `{bed['span_mm']:.0f} mm`):** Under `{bed['working_load_n']:.1f} N` working load (`toddler_p95` + `100 N` caregiver lean), mid-span deflection is **`{bed['midspan_deflection_working_mm']:.3f} mm`** (`L/{bed['span_to_deflection_ratio']:.0f}`). At `2.5x` static proof (`{bed['proof_load_2_5x_n']:.1f} N`), peak bending stress is `{bed['bending_stress_proof_mpa']:.2f} MPa` (analytical yield safety factor **`{bed['yield_safety_factor_at_2_5x_proof']:.1f}x`** vs. `276 MPa`).",
            f"- **Twin `{rail['rail_diameter_mm']:.0f} mm` Hardened Steel Shuttle Shafts (`{rail['span_mm']:.0f} mm` span):** Under `{rail['moving_shuttle_load_n']:.1f} N` loaded 3-cassette shuttle, mid-span Euler-Bernoulli deflection is **`{rail['midspan_deflection_mm']:.3f} mm`** (limit `{rail['deflection_limit_mm']:.2f} mm`), stress `{rail['bending_stress_mpa']:.2f} MPa` (`{rail['yield_safety_factor']:.1f}x` yield factor).",
            f"- **Twin Elevator Columns (`{elev['plunger_diameter_mm']:.0f} mm` steel plungers, `{elev['plunger_length_mm']:.0f} mm`):** Euler critical buckling load `{elev['euler_buckling_load_per_column_kn']:.1f} kN/column`; net passive downward retraction force on power loss is **`{elev['net_passive_downward_retract_force_n']:.1f} N`** (`2.4 kg` stage gravity + `14 N` return spring preload).",
            "- **CRITICAL SAFETY SIZING — Elevator Screw Backdrivability for Power-Loss Retraction:**",
        ]
    )
    for opt_name, opt in elev["leadscrew_options"].items():
        lines.append(
            f"  - **`{opt_name}`:** helix `{opt['helix_angle_deg']:.2f} deg` (`tan(lambda) = {opt['tan_lambda']:.4f}` vs. `mu = {opt['assumed_mu']}`) -> **`{opt['verdict']}`**"
        )
    lines.extend(
        [
            f"- **Shuttle Drive (`NEMA-23` + `26 mm` GT2 pulley):** Estimated peak force `{drv['shuttle_nema23_gt2']['estimated_peak_drive_force_n']:.1f} N` -> `{drv['shuttle_nema23_gt2']['required_torque_nm']:.3f} N·m` vs. `1.26 N·m` typical NEMA-23 holding torque (**`{drv['shuttle_nema23_gt2']['analytical_torque_margin']:.1f}x`** margin).",
            f"- **Elevator Drives (`2x NEMA-17` + `SFU1204` ballscrew):** `{drv['elevator_twin_nema17_sfu1204']['lift_force_per_column_n']:.1f} N/column` -> `{drv['elevator_twin_nema17_sfu1204']['required_torque_per_motor_nm']:.4f} N·m/motor` vs. `0.45 N·m` typical NEMA-17 holding torque (**`{drv['elevator_twin_nema17_sfu1204']['analytical_torque_margin']:.1f}x`** margin).",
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
            "## 6. Conceptual Hardware-First Safety Wiring & Plumbing Block Diagram",
            "",
            "Hardware power removal (Safe-Torque-Off) sits **upstream** of firmware so that pressing the physical E-stop or losing AC power cuts the `24 V` motor bus directly and triggers passive downward gravity + spring retraction across the backdrivable `SFU1204` ballscrews:",
            "",
            "```mermaid",
            "flowchart LR",
            "    AC[\"120 V Household Outlet (GFCI)\"] --> PSU[\"24 V DC PSU (Isolated)\"]",
            "    PSU --> ESTOP[\"Physical Mushroom E-Stop (Dual NC)\"]",
            "    ESTOP --> RELAY[\"Force-Guided Safety Relay (Hardware STO)\"]",
            "    RELAY --> M_BUS[\"Switched 24 V Motor Bus (Cut on Fault)\"]",
            "    M_BUS --> DRV_X[\"NEMA-23 Shuttle Stepper Driver\"]",
            "    M_BUS --> DRV_Z[\"2x NEMA-17 Elevator Drivers (Backdrivable SFU1204)\"]",
            "    PSU --> LOGIC[\"5 V Logic Rail + MCU Controller\"]",
            "    LOGIC -.->|Step/Dir + Limit Switches| DRV_X",
            "    LOGIC -.->|Step/Dir + End Stops| DRV_Z",
            "    TANK[\"Gravity-Head Warm Water Tank (<= 15 kPa)\"] --> TMV[\"Mechanical Thermostatic Mixing Valve + Thermal Fuse (<= 38 C)\"]",
            "    TMV --> CASSB[\"Cassette B Mist Bar + Laminar Air Knife\"]",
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
            "# Zero-dependency stock python3 check of M11 bench-prototype engineering pack:",
            "PYTHONPATH=src python3 -m diaper_machines.bench_pack --check",
            "",
            "# Build full exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m11_bench_pack/:",
            "uv run --extra cad --extra geom python scripts/build_m11_bench_pack.py",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/M11_BENCH_PROTOTYPE.md")
    _check_no_currency(md, "docs/M11_BENCH_PROTOTYPE.md")
    return md


def write_m11_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/m11/bench-prototype-pack.json`` and ``docs/M11_BENCH_PROTOTYPE.md``."""
    base = root or _repo_root()
    pack = build_m11_bench_pack(base)
    md = render_m11_bench_pack_markdown(pack)
    write_json_clean(base / "machines" / "m11" / "bench-prototype-pack.json", pack)
    md_path = base / "docs" / "M11_BENCH_PROTOTYPE.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return pack


def main(argv: list[str] | None = None) -> int:
    from diaper_machines.bench_pack_m02 import (
        build_m02_bench_pack,
        render_m02_bench_pack_markdown,
        validate_m02_bench_pack,
        write_m02_bench_pack,
    )
    from diaper_machines.bench_pack_m05 import (
        build_m05_bench_pack,
        render_m05_bench_pack_markdown,
        validate_m05_bench_pack,
        write_m05_bench_pack,
    )
    from diaper_machines.bench_pack_m06 import (
        build_m06_bench_pack,
        render_m06_bench_pack_markdown,
        validate_m06_bench_pack,
        write_m06_bench_pack,
    )
    from diaper_machines.bench_pack_m08 import (
        build_m08_bench_pack,
        render_m08_bench_pack_markdown,
        validate_m08_bench_pack,
        write_m08_bench_pack,
    )
    from diaper_machines.bench_pack_m12 import (
        build_m12_bench_pack,
        render_m12_bench_pack_markdown,
        validate_m12_bench_pack,
        write_m12_bench_pack,
    )
    from diaper_machines.bench_pack_m13 import (
        build_m13_bench_pack,
        render_m13_bench_pack_markdown,
        validate_m13_bench_pack,
        write_m13_bench_pack,
    )
    from diaper_machines.bench_pack_m14 import (
        build_m14_bench_pack,
        render_m14_bench_pack_markdown,
        validate_m14_bench_pack,
        write_m14_bench_pack,
    )

    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.bench_pack",
        description="Generate or verify all 8 bench-prototype engineering packages (7 Tier A + Tier B M13; stdlib only).",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    parser.add_argument(
        "--machine",
        default="all",
        choices=("m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13", "all"),
        help="Target machine bench-prototype package (default: all)",
    )
    parser.add_argument("--generate", action="store_true", help="Write machines/<id>/bench-prototype-pack.json and docs/<CODE>_BENCH_PROTOTYPE.md")
    parser.add_argument("--check", action="store_true", help="Verify checked-in bench-prototype pack JSON and Markdown dossier(s)")
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else _repo_root()
    targets = ("m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13") if args.machine == "all" else (args.machine,)

    dispatch = {
        "m11": (
            "machines/m11/bench-prototype-pack.json",
            "docs/M11_BENCH_PROTOTYPE.md",
            build_m11_bench_pack,
            validate_m11_bench_pack,
            render_m11_bench_pack_markdown,
            write_m11_bench_pack,
        ),
        "m14": (
            "machines/m14/bench-prototype-pack.json",
            "docs/M14_BENCH_PROTOTYPE.md",
            build_m14_bench_pack,
            validate_m14_bench_pack,
            render_m14_bench_pack_markdown,
            write_m14_bench_pack,
        ),
        "m05": (
            "machines/m05/bench-prototype-pack.json",
            "docs/M05_BENCH_PROTOTYPE.md",
            build_m05_bench_pack,
            validate_m05_bench_pack,
            render_m05_bench_pack_markdown,
            write_m05_bench_pack,
        ),
        "m02": (
            "machines/m02/bench-prototype-pack.json",
            "docs/M02_BENCH_PROTOTYPE.md",
            build_m02_bench_pack,
            validate_m02_bench_pack,
            render_m02_bench_pack_markdown,
            write_m02_bench_pack,
        ),
        "m08": (
            "machines/m08/bench-prototype-pack.json",
            "docs/M08_BENCH_PROTOTYPE.md",
            build_m08_bench_pack,
            validate_m08_bench_pack,
            render_m08_bench_pack_markdown,
            write_m08_bench_pack,
        ),
        "m06": (
            "machines/m06/bench-prototype-pack.json",
            "docs/M06_BENCH_PROTOTYPE.md",
            build_m06_bench_pack,
            validate_m06_bench_pack,
            render_m06_bench_pack_markdown,
            write_m06_bench_pack,
        ),
        "m12": (
            "machines/m12/bench-prototype-pack.json",
            "docs/M12_BENCH_PROTOTYPE.md",
            build_m12_bench_pack,
            validate_m12_bench_pack,
            render_m12_bench_pack_markdown,
            write_m12_bench_pack,
        ),
        "m13": (
            "machines/m13/bench-prototype-pack.json",
            "docs/M13_BENCH_PROTOTYPE.md",
            build_m13_bench_pack,
            validate_m13_bench_pack,
            render_m13_bench_pack_markdown,
            write_m13_bench_pack,
        ),
    }

    try:
        if args.generate and args.check:
            raise SchemaValidationError("Pass either --generate or --check, not both")
        if args.generate:
            summary: dict[str, Any] = {}
            for mid in targets:
                _, _, _, _, _, writer = dispatch[mid]
                pack = writer(base)
                summary[mid] = {
                    "tolerance_stackups": len(pack["tolerance_stackups"]),
                    "dxf_plates": len(pack["dxf_plate_catalog"]),
                    "bench_tests": len(pack["bench_test_protocol"]),
                }
            payload = (
                {"status": "generated", "machine_id": targets[0], **summary[targets[0]]}
                if len(targets) == 1
                else {"status": "generated", "machines": summary}
            )
            print(json.dumps(payload, indent=2))
            return 0
        if args.check:
            summary = {}
            for mid in targets:
                json_rel, md_rel, _, validator, renderer, _ = dispatch[mid]
                json_path = base / json_rel
                md_path = base / md_rel
                if not json_path.is_file():
                    raise SchemaValidationError(f"Missing {json_rel}")
                if not md_path.is_file():
                    raise SchemaValidationError(f"Missing {md_rel}")
                existing = loads_strict_json(json_path.read_text(encoding="utf-8"), source=json_rel)
                validator(existing, root=base)
                expected_md = renderer(existing)
                actual_md = md_path.read_text(encoding="utf-8")
                validate_no_host_paths(actual_md, source=md_rel)
                _check_no_currency(actual_md, md_rel)
                if actual_md != expected_md:
                    raise SchemaValidationError(f"{md_rel} is out of sync with {json_rel}")
                summary[mid] = {
                    "tolerance_stackups": len(existing["tolerance_stackups"]),
                    "dxf_plates": len(existing["dxf_plate_catalog"]),
                    "bench_tests": len(existing["bench_test_protocol"]),
                }
            payload = (
                {"status": "verified", "machine_id": targets[0], **summary[targets[0]]}
                if len(targets) == 1
                else {"status": "verified", "machines": summary}
            )
            print(json.dumps(payload, indent=2))
            return 0

        if len(targets) == 1:
            pack = dispatch[targets[0]][2](base)
            print(json.dumps(pack, indent=2, allow_nan=False))
        else:
            packs = {mid: dispatch[mid][2](base) for mid in targets}
            print(json.dumps(packs, indent=2, allow_nan=False))
        return 0
    except (SchemaValidationError, FileNotFoundError, OSError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
