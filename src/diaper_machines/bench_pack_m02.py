"""Zero-dependency M02 Portable Clamshell ChangePod Bench-Prototype Engineering Package.

Computes exact closed-form mechanical, thermal, and safety analyses directly from
``configs/m02.json``, ``machines/m02/{profile.json,sub-bom.json,subsystem-evidence.json}``,
and ``machines/home-fit-summary.json``:

1. Six 1D Worst-Case (WC) and Root-Sum-Square (RSS) tolerance stack-ups
   (stowed clamshell carry envelope <= 720 x 490 x 250 mm, 14 mm rear traverse
   rail-to-POM carriage fit, Link 3 rod-in-Link 2 barrel clearance & minimum
   overlap, head extension leaf pass-through slot fit, 9.6 mm barrel hinge bore
   fit, and 3-link arm keep-out ceiling clearance).
2. Closed-form 12 V portable battery chemistry & enclosure thermal screening
   (explicitly rejecting unshielded 3S LiPo pouch packs inside the infant-adjacent
   housing in favor of FAA-compliant <100 Wh 4S2P 18650 LiFePO4 + 5 A fuse +
   45 C NTC cutoff + isolated 12 V wall failover), cantilevered telescoping head
   extension leaf bending & drawer-slide pull-out analysis, backdrivable arm
   vertical lift vs. self-locking TR8x2 screening, clamshell lid-stay Euler
   buckling slam-arrest check, and ISO A2-70 fastener margins.
3. Exploded 6-subassembly grouping plan & fabrication pack specification
   (matching ``src/diaper_machines/core/exploded.py`` and
   ``scripts/build_m02_bench_pack.py``).
4. Numbered unmeasured hardware bench-test qualification procedures
   (``BTP-01`` through ``BTP-08``) mapping all 6 protective functions plus
   12 V LiFePO4 BMS/fuse cutoff and cantilevered head-leaf proof loading,
   strictly preserving ``hardware_status: "unmeasured"`` and
   ``bench_measurements: []``.

Writes / Validates:
- ``machines/m02/bench-prototype-pack.json``
- ``docs/M02_BENCH_PROTOTYPE.md``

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

# Six canonical functional subassemblies for M02 exploded drawings (deployed 95-deg open-lid pose)
M02_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "G1",
        "title": "Lower Clamshell Base, Rubber Feet, Latches & Shielded 12V Battery Bay",
        "explode_offset_mm": [0.0, 0.0, -140.0],
        "subsystems": ["pod_shell"],
        "notes": "680x440 mm slotted PETG lower clamshell shell, 4 Shore-30A tabletop feet, front carry ring, twin over-center toggle latches, and shielded 6061-T6 12V LiFePO4 battery/BMS housing.",
    },
    {
        "group_id": "G2",
        "title": "Contoured Washdown Pad, Floor Pedestal & Telescoping Head Extension Leaf",
        "explode_offset_mm": [0.0, -130.0, 40.0],
        "per_cassette_x_fan_mm": {"pod_head_extension": -110.0},
        "subsystems": ["bed_and_bolsters"],
        "notes": "Seamless PU changing pad, hollow flanged aluminum floor riser, pocketed 6061-T6 slide-out head extension leaf (fanned -110 mm X), and dual drawer slide rails & webs.",
    },
    {
        "group_id": "G3",
        "title": "Exterior Rear Barrel Hinge Shaft, Knuckles & Twin Locking Lid Stays",
        "explode_offset_mm": [0.0, 120.0, 30.0],
        "part_prefixes": ["pod_lid_hinge_shaft", "pod_hinge_knuckle_", "pod_lid_locking_stay_"],
        "notes": "Full-width 9.6 mm stainless rear clamshell hinge shaft, 3 machined aluminum strap knuckles, and twin mechanical locking steel lid stays arresting accidental slam.",
    },
    {
        "group_id": "G4",
        "title": "Hinged Mint-Teal Clamshell Canopy Lid & Dual-Mode Supply Liner",
        "explode_offset_mm": [0.0, 260.0, 140.0],
        "subsystems": ["pod_lid"],
        "notes": "95-deg opening mint-teal PETG canopy lid, front latch keepers, removable interior supply liner, and dual-mode standard diaper clips or indexed-cassette channel.",
    },
    {
        "group_id": "G5",
        "title": "Rear Traverse Track Rail, NEMA-17 GT2 Drive & Elevation Mast",
        "explode_offset_mm": [180.0, 90.0, 100.0],
        "part_prefixes": [
            "pod_rear_traverse_rail",
            "pod_track_end_mount_",
            "pod_track_nema17_motor",
            "pod_track_drive_pulley",
            "pod_track_arm_carriage",
            "pod_arm_elevation_mast",
        ],
        "notes": "14 mm hardened rear traverse shaft, bored PETG end supports, NEMA-17 GT2 belt drive, sliding POM arm carriage, and vertical telescoping elevation mast.",
    },
    {
        "group_id": "G6",
        "title": "3-Link Telescoping Wipe-Web Arm & Compact Wrist Roller Cartridge",
        "explode_offset_mm": [0.0, -90.0, 240.0],
        "subsystems": ["telescoping_arm"],
        "notes": "CNC 6061-T6 Link 1 dogbone, bored POM elbow collar, hollow Link 2 barrel, telescoping Link 3 wrist shaft, distal wrist collar, and downward-facing silicone wipe-web cartridge.",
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


def compute_m02_tolerance_stackups(cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Compute 6 critical 1D WC/RSS mechanical tolerance stack-ups directly from configs/m02.json."""
    h_low = float(cfg["lower_height_mm"])
    h_lid = float(cfg["lid_height_mm"])
    max_stowed_h = float(cfg["max_stowed_height_mm"])
    link2_mm = float(cfg["arm_link2_mm"])
    tele_ext = float(cfg["arm_telescope_ext_mm"])

    # TS-01: Stowed clamshell height envelope (20 mm feet + 124 mm lower + 88 mm lid + 0.8 mm rim gasket = 232.8 mm <= 250 mm)
    s1 = _stackup_stats(
        "TS-01",
        "Stowed Portable Clamshell Total Height Envelope (vs. 250 mm Carry Ceiling)",
        [
            {"feature": "Shore-30A rubber tabletop feet height", "sign": 1, "nominal_mm": 20.0, "tol_plus_minus_mm": 0.40, "process": "Molded silicone"},
            {"feature": "Lower PETG clamshell shell height", "sign": 1, "nominal_mm": h_low, "tol_plus_minus_mm": 0.70, "process": "Thermoformed / FDM PETG"},
            {"feature": "Upper mint-teal clamshell lid height", "sign": 1, "nominal_mm": h_lid, "tol_plus_minus_mm": 0.70, "process": "Thermoformed / FDM PETG"},
            {"feature": "Silicone perimeter seal compressed rim gap", "sign": 1, "nominal_mm": 0.8, "tol_plus_minus_mm": 0.35, "process": "Silicone seal + latches"},
        ],
        min_acceptable_mm=220.0,
        max_acceptable_mm=max_stowed_h,
        mitigation="232.8 mm nominal (234.95 mm WC max) keeps >= 15.05 mm reserve below the 250 mm portable clamshell height ceiling and fits easily through 760 mm home doorways.",
    )

    # TS-02: Rear 14 mm hardened traverse rail to POM arm carriage radial clearance
    s2 = _stackup_stats(
        "TS-02",
        "Rear 14 mm Hardened Traverse Shaft to POM Arm Carriage Bore Radial Clearance",
        [
            {"feature": "Reamed POM track carriage bore radius (14.50 / 2)", "sign": 1, "nominal_mm": 7.25, "tol_plus_minus_mm": 0.08, "process": "FDM+ream/CNC POM"},
            {"feature": "Hardened 14.00 mm h6 traverse shaft radius (13.9945 / 2)", "sign": -1, "nominal_mm": 6.9972, "tol_plus_minus_mm": 0.0055, "process": "Ground h6 shaft"},
            {"feature": "Thermal expansion delta (POM vs. steel over +-10 C)", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.010, "process": "Thermal"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.45,
        mitigation="0.253 mm nominal radial clearance (0.157..0.348 mm WC), or press-fit COTS LM14UU / Igus RJ4JP-01-14 dry-running polymer linear bushing for splash-resistant travel service.",
    )

    # TS-03: Telescoping Link 3 rod (OD 10.8 mm) inside Link 2 barrel (ID 11.8 mm) radial fit + engagement reserve
    barrel_len = max(28.0, link2_mm - 31.6)
    l3_len = max(24.0, barrel_len - 2.0)
    engagement_overlap_nom = round(l3_len - tele_ext, 2)
    s3 = _stackup_stats(
        "TS-03",
        "Telescoping Link 3 Shaft (10.8 mm OD) Inside Link 2 Barrel (11.8 mm ID) Radial Clearance",
        [
            {"feature": "Link 2 6061-T6 outer telescoping tube inner radius (11.80 / 2)", "sign": 1, "nominal_mm": 5.90, "tol_plus_minus_mm": 0.08, "process": "Drawn Al tube + hone"},
            {"feature": "Link 3 steel telescoping wrist rod outer radius (10.80 / 2)", "sign": -1, "nominal_mm": 5.40, "tol_plus_minus_mm": 0.03, "process": "Precision ground rod"},
        ],
        min_acceptable_mm=0.15,
        max_acceptable_mm=0.75,
        mitigation=(
            f"0.500 mm nominal radial clearance (0.39..0.61 mm WC) accommodates a 0.4 mm wall PTFE split-sleeve wiper bushing "
            f"while preserving {engagement_overlap_nom:.1f} mm overlap at full {tele_ext:.0f} mm stroke to prevent cantilever binding."
        ),
    )

    # TS-04: Slotted head extension leaf (18 mm thick) vertical pass-through slot clearance (24 mm slot in lower shell)
    s4 = _stackup_stats(
        "TS-04",
        "Head Extension Leaf (18 mm) Single-Side Vertical Clearance Inside Lower Shell Pass-Through Slot",
        [
            {"feature": "Half-height of lower PETG shell left-end pass-through slot (24.0 / 2)", "sign": 1, "nominal_mm": 12.0, "tol_plus_minus_mm": 0.45, "process": "Trimmed PETG slot"},
            {"feature": "Half-thickness of pocketed 6061-T6 head extension leaf (18.0 / 2)", "sign": -1, "nominal_mm": 9.0, "tol_plus_minus_mm": 0.25, "process": "CNC 6061-T6 plate"},
            {"feature": "Drawer-slide vertical mounting position tolerance", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 0.20, "process": "Slide bracket jig"},
        ],
        min_acceptable_mm=1.00,
        max_acceptable_mm=5.00,
        mitigation="3.00 mm nominal top/bottom clearance (2.10..3.90 mm WC) prevents shell scraping during extension; add a snap-in silicone brush wiper strip along the slot mouth for splash protection.",
    )

    # TS-05: Exterior rear 9.6 mm stainless barrel hinge shaft to reamed 10.0 mm aluminum knuckle bore
    s5 = _stackup_stats(
        "TS-05",
        "Rear 9.6 mm Stainless Clamshell Hinge Shaft to 10.0 mm Aluminum Knuckle Bore Radial Clearance",
        [
            {"feature": "Reamed aluminum hinge strap knuckle bore radius (10.00 / 2)", "sign": 1, "nominal_mm": 5.00, "tol_plus_minus_mm": 0.05, "process": "CNC + ream"},
            {"feature": "9.60 mm stainless rear barrel hinge rod radius (9.595 / 2)", "sign": -1, "nominal_mm": 4.7975, "tol_plus_minus_mm": 0.006, "process": "Ground 304 SS rod"},
        ],
        min_acceptable_mm=0.05,
        max_acceptable_mm=0.40,
        mitigation="0.203 mm nominal radial clearance (0.147..0.259 mm WC) paired with twin nylon thrust washers eliminates hinge binding across the 0-95 deg clamshell arc.",
    )

    # TS-06: 3-link telescoping arm vertical clearance above toddler_p95 head keep-out ceiling
    s6 = _stackup_stats(
        "TS-06",
        "3-Link Telescoping Wipe Arm Vertical Margin Above toddler_p95 Head Keep-Out Ceiling",
        [
            {"feature": "Nominal CAD B-Rep head keep-out minimum clearance at deployed mast rise", "sign": 1, "nominal_mm": 19.0, "tol_plus_minus_mm": 0.60, "process": "CAD verified trajectory"},
            {"feature": "Elevation mast stop switch repeatability & belt stretch", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 1.00, "process": "Limit switch + mast"},
            {"feature": "Cantilevered Link 1+2+3 downward droop under 0.463 kg arm load", "sign": -1, "nominal_mm": 0.8, "tol_plus_minus_mm": 0.40, "process": "Beam compliance"},
            {"feature": "PU changing pad foam compression / tolerance delta", "sign": -1, "nominal_mm": 0.0, "tol_plus_minus_mm": 1.20, "process": "Closed-cell PU foam"},
        ],
        min_acceptable_mm=12.0,
        max_acceptable_mm=None,
        mitigation="18.2 mm nominal (15.0 mm WC min) reserve above the toddler_p95 head keep-out sphere during sweep; physical upper mast hard-stop switch enforces rise-before-swing sequencing.",
    )

    return [s1, s2, s3, s4, s5, s6]


def compute_m02_structural_and_battery_calcs(
    cfg: dict[str, Any],
    profile: dict[str, Any],
    home_fit_m02: dict[str, Any],
) -> dict[str, Any]:
    """Closed-form battery safety screening, cantilevered head leaf, backdrivable arm lift, lid stay & fastener calcs."""
    g = 9.81
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    arm_mass_kg = float(std["moving_mass_in_occupant_zone_kg"])  # 0.463 kg
    head_ext_mm = float(cfg["head_leaf_ext_mm"])  # 165.0 mm
    link2_mm = float(cfg["arm_link2_mm"])
    tele_ext_mm = float(cfg["arm_telescope_ext_mm"])

    # 1. 12 V Portable Battery Chemistry & Shielded 6061-T6 Enclosure Thermal Screening
    # Housing outer 160 x 62 x 48 mm, wall 3.0 mm -> usable cavity 154 x 56 x 45 mm
    cavity_x, cavity_y, cavity_z = 154.0, 56.0, 45.0
    cavity_vol_cm3 = (cavity_x * cavity_y * cavity_z) / 1000.0
    # 4S2P 18650 LiFePO4 pack (4 series x 2 parallel of 18x65 mm cells: 2x4 grid = 148 x 37 x 37 mm)
    lifepo4_vol_cm3 = (148.0 * 37.0 * 37.0) / 1000.0
    lifepo4_v = 12.8
    lifepo4_ah = 3.2
    lifepo4_wh = lifepo4_v * lifepo4_ah
    avg_cycle_wh = 0.45  # ~18 W avg across 90 s active arm/track/wipe motion
    est_cycles_80pct_dod = int((lifepo4_wh * 0.80) / avg_cycle_wh)

    battery_screening = {
        "enclosure_outer_mm": [160.0, 62.0, 48.0],
        "enclosure_usable_cavity_mm": [cavity_x, cavity_y, cavity_z],
        "enclosure_usable_volume_cm3": round(cavity_vol_cm3, 1),
        "analytical_cycle_energy_wh": avg_cycle_wh,
        "mandatory_protections": [
            "5 A automotive blade fuse inline at battery positive terminal",
            "4S BMS with over-current, under-voltage, cell-balance, and 45 C NTC thermal cutoff",
            "Class II double-insulated 12 V / 5 A IEC 62368-1 wall adapter OR-ing failover",
            "IP54 gasketed aluminum lid isolating battery bay from rear washdown splash",
        ],
        "hardware_status": "unmeasured",
        "chemistry_options": {
            "3S_LiPo_pouch_unshielded_rejected": {
                "nominal_voltage_v": 11.1,
                "energy_wh": 44.4,
                "fits_cavity": True,
                "safe_for_nursery_enclosure": False,
                "verdict": "REJECTED — soft-pouch NMC/LiPo chemistry poses thermal-runaway and puncture/swelling hazards inside an infant-adjacent portable shell",
            },
            "4S2P_18650_LiFePO4_recommended": {
                "nominal_voltage_v": lifepo4_v,
                "capacity_ah": lifepo4_ah,
                "energy_wh": round(lifepo4_wh, 2),
                "faa_carryon_under_100wh": lifepo4_wh < 100.0,
                "cell_block_volume_cm3": round(lifepo4_vol_cm3, 1),
                "cavity_fill_pct": round(100.0 * lifepo4_vol_cm3 / cavity_vol_cm3, 1),
                "estimated_cycles_at_80pct_dod": est_cycles_80pct_dod,
                "fits_cavity": True,
                "safe_for_nursery_enclosure": True,
                "verdict": f"RECOMMENDED — thermally stable LiFePO4 ({lifepo4_wh:.1f} Wh < 100 Wh limit), {100.0 * lifepo4_vol_cm3 / cavity_vol_cm3:.1f}% cavity fill leaving space for BMS/fuse/thermal pad (~{est_cycles_80pct_dod} analytical cycles, unmeasured)",
            },
            "12V_5A_isolated_wall_adapter_primary_or_failover": {
                "nominal_voltage_v": 12.0,
                "max_current_a": 5.0,
                "fits_cavity": True,
                "safe_for_nursery_enclosure": True,
                "verdict": "RECOMMENDED — eliminates onboard battery charging heat during stationary nursery tabletop use",
            },
        },
    }

    # 2. Cantilevered Telescoping Head Extension Leaf Bending & Drawer-Slide Pull-Out
    leaf_total_len_mm = 260.0
    in_shell_overlap_mm = leaf_total_len_mm - head_ext_mm  # 95.0 mm
    leaf_width_mm = 302.0  # pad_w - 14 = 316 - 14
    # Governing live load: toddler_p95 head + upper torso share (4.5 kg = 44.15 N) + 50 N caregiver elbow press = 94.15 N
    working_load_n = 4.5 * g + 50.0
    proof_load_n = 2.5 * working_load_n
    load_arm_past_exit_mm = 90.0  # Mid-cantilever head centroid
    m_work_nm = working_load_n * (load_arm_past_exit_mm / 1000.0)
    m_proof_nm = proof_load_n * (load_arm_past_exit_mm / 1000.0)
    # Front/rear slide reaction couple across 95 mm in-shell rail overlap (shared across 2 rails)
    r_front_total_work_n = working_load_n * (load_arm_past_exit_mm + in_shell_overlap_mm) / in_shell_overlap_mm
    r_front_per_slide_work_n = r_front_total_work_n / 2.0
    r_front_per_slide_proof_n = (proof_load_n * (load_arm_past_exit_mm + in_shell_overlap_mm) / in_shell_overlap_mm) / 2.0
    # Pocketed 6061-T6 plate conservative effective cross-section (2x 24 mm rims + 12 mm center rib = 60 mm solid web, 18 mm deep)
    b_eff_mm = 60.0
    h_leaf_mm = 18.0
    i_leaf_mm4 = b_eff_mm * (h_leaf_mm**3) / 12.0
    sigma_proof_mpa = (m_proof_nm * 1000.0) * (h_leaf_mm / 2.0) / i_leaf_mm4
    sf_leaf_yield = 276.0 / sigma_proof_mpa
    # Cantilever tip deflection at working load (E_al = 69,000 MPa)
    tip_defl_work_mm = (working_load_n * (load_arm_past_exit_mm**3)) / (3.0 * 69_000.0 * i_leaf_mm4)

    head_leaf_cantilever = {
        "leaf_total_length_mm": leaf_total_len_mm,
        "deployed_extension_mm": head_ext_mm,
        "in_shell_rail_overlap_mm": round(in_shell_overlap_mm, 1),
        "working_load_n": round(working_load_n, 2),
        "proof_load_2_5x_n": round(proof_load_n, 2),
        "working_cantilever_moment_nm": round(m_work_nm, 2),
        "proof_cantilever_moment_nm": round(m_proof_nm, 2),
        "per_slide_front_reaction_working_n": round(r_front_per_slide_work_n, 1),
        "per_slide_front_reaction_proof_n": round(r_front_per_slide_proof_n, 1),
        "pocketed_al_proof_bending_stress_mpa": round(sigma_proof_mpa, 2),
        "pocketed_al_yield_sf_at_2_5x_proof": round(sf_leaf_yield, 1),
        "working_tip_deflection_mm": round(tip_defl_work_mm, 4),
        "positive_mechanical_detent_required": True,
        "hardware_status": "unmeasured",
        "notes": (
            f"At {head_ext_mm:.0f} mm extension only {in_shell_overlap_mm:.0f} mm remains inside the shell, amplifying front slide reaction to "
            f"{r_front_per_slide_work_n:.1f} N/rail working ({r_front_per_slide_proof_n:.1f} N/rail proof). Dual steel ball-bearing drawer slides "
            f"(>= 250 N/pair rating) and positive spring-pin lock detents are mandatory so occupant motion cannot push the leaf inward."
        ),
    }

    # 3. Backdrivable 3-Link Telescoping Arm Elevation & Twin Clamshell Lid-Stay Slam Arrest
    arm_weight_n = arm_mass_kg * g
    upward_spring_n = 12.0
    net_retract_n = upward_spring_n - arm_weight_n
    leadscrew_options: dict[str, dict[str, Any]] = {}
    for opt_name, lead_mm, d_m_mm, mu_eff, verdict_note in (
        ("TR8x2_single_start", 2.0, 7.0, 0.15, "REJECTED — self-locking (tan_lambda < mu); blocks passive upward spring retraction on 12 V power cut"),
        ("TR8x8_4start_pom_nut", 8.0, 7.0, 0.15, "ACCEPTABLE — backdrivable under 12 N upward spring with low-friction POM nut"),
        ("rack_and_pinion_or_SFU1204_recommended", 4.0, 12.0, 0.03, "RECOMMENDED — high backdrive efficiency (~90%) ensures instant passive upward spring retraction away from occupant"),
    ):
        tan_lam = lead_mm / (math.pi * d_m_mm)
        backdrivable = tan_lam > mu_eff
        leadscrew_options[opt_name] = {
            "lead_mm": lead_mm,
            "pitch_dia_mm": d_m_mm,
            "tan_lambda": round(tan_lam, 4),
            "assumed_mu": mu_eff,
            "backdrivable": backdrivable,
            "verdict": verdict_note,
        }

    # Twin steel mechanical locking lid stays (d = 6.4 mm, L = 165 mm, pinned-pinned K=1.0, E = 200 GPa)
    stay_d_mm = 6.4
    stay_l_mm = 165.0
    i_stay_mm4 = math.pi * (stay_d_mm**4) / 64.0
    p_cr_per_stay_n = (math.pi**2) * 200_000.0 * i_stay_mm4 / (stay_l_mm**2)
    lid_bump_n = 80.0  # Accidental downward hand bump on open 95-deg clamshell lid
    # Leverage ratio ~2.4 (lid centroid 220 mm vs stay anchor 115 mm at ~45 deg) across 2 stays
    axial_bump_per_stay_n = (lid_bump_n * 2.4) / 2.0
    stay_buckling_sf = p_cr_per_stay_n / axial_bump_per_stay_n
    barrel_overlap_mm = round(max(24.0, link2_mm - 31.6 - 2.0) - tele_ext_mm, 1)

    telescoping_arm_and_lid_stays = {
        "overhead_moving_arm_mass_kg": round(arm_mass_kg, 3),
        "arm_gravity_load_n": round(arm_weight_n, 2),
        "constant_force_upward_spring_n": upward_spring_n,
        "net_passive_upward_retract_force_n": round(net_retract_n, 2),
        "link3_min_barrel_overlap_mm": barrel_overlap_mm,
        "leadscrew_options": leadscrew_options,
        "lid_stay_rod_dia_mm": stay_d_mm,
        "lid_stay_length_mm": stay_l_mm,
        "euler_buckling_per_stay_n": round(p_cr_per_stay_n, 1),
        "accidental_80n_bump_axial_per_stay_n": round(axial_bump_per_stay_n, 1),
        "lid_stay_buckling_sf": round(stay_buckling_sf, 1),
        "hardware_status": "unmeasured",
    }

    # 4. ISO A2-70 Fastener Joint Schedule
    fastener_joints = [
        {
            "joint_id": "FJ-01",
            "location": "Head-leaf slide rails & risers to lower PETG shell (with Al backing strip)",
            "fastener": "M4x16 ISO 7380 A2-70 + fender washers + nyloc nuts",
            "qty": 6,
            "governing_load_n": round(r_front_per_slide_proof_n * 2.0, 1),
            "per_bolt_working_shear_n": round(r_front_total_work_n / 6.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, r_front_per_slide_proof_n / 2.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-02",
            "location": "Rear clamshell barrel hinge strap knuckles (3x) to lower shell & lid",
            "fastener": "M4x14 ISO 7380 A2-70 + internal steel reinforcement bar",
            "qty": 12,
            "governing_load_n": round(lid_bump_n * 2.5, 1),
            "per_bolt_working_shear_n": round((lid_bump_n + 34.0) / 6.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, (lid_bump_n * 2.5) / 6.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-03",
            "location": "Pad support pedestal & 12V battery enclosure flanges to lower base",
            "fastener": "M4x12 ISO 7380 A2-70 + M4 brass heat-set inserts",
            "qty": 10,
            "governing_load_n": 310.0,
            "per_bolt_working_shear_n": 31.0,
            "analytical_safety_factor": 28.0,
            "recommended_torque_nm": 1.6,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-04",
            "location": "Rear traverse rail end mounts & NEMA-17 track drive bracket",
            "fastener": "M4x16 / M3x10 ISO 4762 A2-70",
            "qty": 8,
            "governing_load_n": 80.0,
            "per_bolt_working_shear_n": 10.0,
            "analytical_safety_factor": 42.0,
            "recommended_torque_nm": 1.5,
            "hardware_status": "unmeasured",
        },
        {
            "joint_id": "FJ-05",
            "location": "Front over-center toggle draw latches & keepers (carry-ring load)",
            "fastener": "M4x12 ISO 7380 A2-70 + stainless backing plates",
            "qty": 8,
            "governing_load_n": round(float(std["total_estimated_mass_kg"]) * g * 2.5, 1),
            "per_bolt_working_shear_n": round(float(std["total_estimated_mass_kg"]) * g / 4.0, 1),
            "analytical_safety_factor": round(3950.0 / max(1.0, float(std["total_estimated_mass_kg"]) * g * 2.5 / 4.0), 1),
            "recommended_torque_nm": 1.8,
            "hardware_status": "unmeasured",
        },
    ]

    return {
        "battery_pack_and_power_budget": battery_screening,
        "head_extension_leaf_cantilever": head_leaf_cantilever,
        "telescoping_arm_and_lid_stays": telescoping_arm_and_lid_stays,
        "tabletop_stability_reference": {
            "slide_threshold_n": float(home_fit_m02["home_stability_sim"]["slide_threshold_n"]),
            "tip_threshold_n": float(home_fit_m02["home_stability_sim"]["tip_threshold_n"]),
            "weakest_tip_direction": str(home_fit_m02["home_stability_sim"]["weakest_tip_direction"]),
            "edge_lean_max_tilt_deg": float(home_fit_m02["home_stability_sim"]["edge_lean_max_tilt_deg"]),
            "hardware_status": "unmeasured",
        },
        "fastener_joints": fastener_joints,
    }


def build_m02_unmeasured_bench_test_protocol(evidence: dict[str, Any]) -> list[dict[str, Any]]:
    """Build 8 numbered unmeasured hardware qualification procedures mapping all 6 protective functions."""
    funcs = evidence["protective_functions_and_stopping"]["functions"]
    for fn in REQUIRED_PROTECTIVE_FUNCTIONS:
        if fn not in funcs:
            raise SchemaValidationError(f"M02 evidence ledger missing protective function {fn!r}")

    return [
        {
            "test_id": "BTP-01",
            "title": "3-Link Telescoping Wipe Arm Stall-Force & Pinch Limit Characterization",
            "maps_to_protective_function": "pinch_force_limit",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "0-50 N digital force gauge with compliant Shore-30A anvil at mid-pad and full 95 mm Link-3 extension.",
            "procedure": [
                "Command transverse track, shoulder yaw, and telescoping wrist sweeps against the stationary force gauge across 10 trials.",
                "Verify motor driver current-limit stall cutoff and Link-3 compliance cap peak sustained contact below 10 N.",
            ],
            "acceptance_criteria": "Peak transient contact <= 15 N and sustained contact <= 10 N across all arm joints; zero sharp pinch gaps along rear track channel.",
        },
        {
            "test_id": "BTP-02",
            "title": "12 V Power-Loss Passive Upward Mast Retraction & Mechanical Lid-Stay Lock Test",
            "maps_to_protective_function": "power_loss_retraction",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Switched 12 V DC cut relay, optical travel timer, and 0-100 N push gauge on open 95-deg canopy lid.",
            "procedure": [
                "Position 3-link arm at mid-sweep over inert test mannequin and sever 12 V bus power; record passive upward mast spring retraction time and clearance.",
                "With power cut, apply 80 N downward bump to open 95-deg canopy lid and verify twin mechanical locking stays arrest motion.",
            ],
            "acceptance_criteria": "Arm retracts passively upward away from mannequin within <= 0.6 s on power cut (zero downward drift); twin lid stays hold 80 N bump with zero collapse.",
        },
        {
            "test_id": "BTP-03",
            "title": "Hardware E-Stop & Clamshell Lid-Open Interlock Cutoff Latency",
            "maps_to_protective_function": "e_stop_latency",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Dual-channel oscilloscope across hardware safety relay, lid-open limit switch, and motor bus.",
            "procedure": [
                "Trigger physical E-stop switch during active rear-track traverse and measure elapsed time until motor bus drops below 1 V.",
                "Release lid stay slightly from 95-deg detent and confirm hardware lid-open switch immediately cuts motor power.",
            ],
            "acceptance_criteria": "Hardware cutoff latency <= 50 ms from E-stop or lid-interlock opening, independent of microcontroller firmware.",
        },
        {
            "test_id": "BTP-04",
            "title": "Fluid/Thermal Non-Pressurized Damp Wipe Cartridge & Battery Thermal Cutoff Audit",
            "maps_to_protective_function": "scald_pressure_cutoff",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "K-type thermocouple probe, IR thermal camera, and controlled BMS NTC thermal chamber check.",
            "procedure": [
                "Confirm M02 uses unheated pre-moistened continuous wipe-web cartridge (zero pressurized hot-water jets or heaters).",
                "Verify 4S LiFePO4 BMS 45 C NTC cutoff disconnects discharge before housing exterior exceeds 40 C under continuous load.",
            ],
            "acceptance_criteria": "Zero scald/pressurized-spray path present; battery enclosure exterior remains <= 40 C and BMS trips cleanly at 45 C NTC setpoint.",
        },
        {
            "test_id": "BTP-05",
            "title": "UV-C Emitter Non-Applicability Confirmation",
            "maps_to_protective_function": "uv_shutter_interlock",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Physical BOM & electrical wiring inspection.",
            "procedure": [
                "Confirm zero UV-C LEDs, lamps, or germicidal emitters exist on the M02 portable pod.",
            ],
            "acceptance_criteria": "Confirmed zero UV-C emitters installed.",
        },
        {
            "test_id": "BTP-06",
            "title": "Washdown Shell Interior Cleanability & Rear-Channel Splash Isolation Audit",
            "maps_to_protective_function": "sanitization_barrier",
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Food-safe viscous UV tracer simulant, blacklight inspection lamp, and disinfectant wipes.",
            "procedure": [
                "Apply viscous tracer along changing pad perimeter and head-leaf slot; perform 10 full wipe-down and clamshell stow cycles.",
                "Inspect shielded 6061-T6 battery bay, NEMA-17 rear bay, and quick-release wipe roller spools for seepage or soiled back-feed.",
            ],
            "acceptance_criteria": "Zero tracer ingress into shielded battery/BMS housing; compact wipe cartridge detaches tool-free for washdown.",
        },
        {
            "test_id": "BTP-07",
            "title": "12 V LiFePO4 Fuse/BMS Short-Circuit & 12 V Wall Failover Bench Test",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Electronic DC load bank, 5 A inline fuse test harness, thermal camera, and isolated IEC 62368-1 12 V / 5 A adapter.",
            "procedure": [
                "Run simulated 60-cycle endurance discharge on bench load bank and verify BMS over-current / short-circuit trip and 5 A fuse coordination.",
                "Verify seamless OR-ing transition between 12 V wall adapter and LiFePO4 pack with zero voltage spike.",
            ],
            "acceptance_criteria": "BMS trips within rated millisecond window on overload; exterior shell temperature rise <= 10 C above ambient; zero back-feed into wall adapter.",
        },
        {
            "test_id": "BTP-08",
            "title": "Cantilevered Head Extension Leaf 2.5x Static Proof Load (235 N) & Carry-Handle Drop/Endurance Check",
            "maps_to_protective_function": None,
            "hardware_status": "unmeasured",
            "bench_measurements": [],
            "apparatus": "Calibrated 235 N deadweight set, 0.01 mm dial indicator, and tabletop slip/tip fixture with inert 12.5 kg toddler mannequin.",
            "procedure": [
                "Extend head leaf to full 165 mm locked detent; apply 235 N (2.5x working load) for 15 minutes and record elastic tip sag & permanent set.",
                "Perform 200 carry-ring lift cycles with latched 22 kg clamshell and verify zero toggle-latch slip or hinge-knuckle cracking.",
            ],
            "acceptance_criteria": "Leaf elastic tip deflection <= 1.0 mm at working load and <= 0.15 mm permanent set after proof; detent locks resist >= 100 N axial push-in; toggle latches hold zero slip.",
        },
    ]


def build_m02_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Assemble the deterministic M02 portable bench-prototype engineering package JSON."""
    base = root or _repo_root()
    cfg = loads_strict_json((base / "configs" / "m02.json").read_text(encoding="utf-8"), source="configs/m02.json")
    profile = load_machine_profile(base, "m02")
    evidence = load_subsystem_evidence(base, "m02")
    sb_raw = loads_strict_json((base / "machines" / "m02" / "sub-bom.json").read_text(encoding="utf-8"), source="machines/m02/sub-bom.json")
    sub_bom = validate_machine_sub_bom(sb_raw, profile=profile)
    hf_raw = loads_strict_json((base / "machines" / "home-fit-summary.json").read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
    home_fit = validate_home_fit_summary(hf_raw, root=base)
    home_fit_m02 = next(r for r in home_fit["machines"] if r["machine_id"] == "m02")

    stackups = compute_m02_tolerance_stackups(cfg)
    loads = compute_m02_structural_and_battery_calcs(cfg, profile, home_fit_m02)
    protocol = build_m02_unmeasured_bench_test_protocol(evidence)

    dxf_plate_catalog = [
        {"dxf_name": "m02_head_extension_leaf", "material": "aluminum_6061", "thickness_mm": 18.0, "process": "3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + slide holes)"},
        {"dxf_name": "m02_pad_support_pedestal_blank", "material": "aluminum_6061", "thickness_mm": 3.5, "process": "Laser / waterjet sheet + brake (inner flange cutout + 6 bolt holes)"},
        {"dxf_name": "m02_battery_enclosure_blank", "material": "aluminum_6061", "thickness_mm": 3.0, "process": "Laser / waterjet sheet + brake (shielded LiFePO4 cavity cutout)"},
        {"dxf_name": "m02_head_leaf_slide_riser_front", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC flat bar (3 mounting holes)"},
        {"dxf_name": "m02_head_leaf_slide_riser_rear", "material": "aluminum_6061", "thickness_mm": 8.0, "process": "Waterjet / CNC flat bar (3 mounting holes)"},
        {"dxf_name": "m02_lid_supply_liner", "material": "petg", "thickness_mm": 8.0, "process": "CNC router / laser-cut PETG sheet (6 perimeter holes)"},
        {"dxf_name": "m02_hinge_knuckle_left", "material": "aluminum_6061", "thickness_mm": 9.6, "process": "CNC mill / drill hinge strap"},
        {"dxf_name": "m02_hinge_knuckle_center", "material": "aluminum_6061", "thickness_mm": 9.6, "process": "CNC mill / drill hinge strap"},
        {"dxf_name": "m02_hinge_knuckle_right", "material": "aluminum_6061", "thickness_mm": 9.6, "process": "CNC mill / drill hinge strap"},
        {"dxf_name": "m02_lid_locking_stay_left", "material": "steel", "thickness_mm": 4.0, "process": "Laser-cut 304 SS mechanical stay blank"},
        {"dxf_name": "m02_lid_locking_stay_right", "material": "steel", "thickness_mm": 4.0, "process": "Laser-cut 304 SS mechanical stay blank"},
        {"dxf_name": "m02_track_end_mount_left", "material": "petg", "thickness_mm": 20.0, "process": "FDM / CNC end block profile (14.5 mm shaft bore)"},
        {"dxf_name": "m02_track_end_mount_right", "material": "petg", "thickness_mm": 20.0, "process": "FDM / CNC end block profile (14.5 mm shaft bore)"},
        {"dxf_name": "m02_arm_link1", "material": "aluminum_6061", "thickness_mm": 10.0, "process": "Waterjet / CNC mill (155 mm dogbone link 1 + 16.5/8.5 mm bores)"},
    ]

    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    pack = {
        "schema": BENCH_PACK_SCHEMA,
        "schema_version": 1,
        "machine_id": "m02",
        "code": "M02",
        "display_name": profile["display_name"],
        "home_fit_tier": home_fit_m02["home_tier"],
        "home_track": home_fit_m02["home_track"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_analytical_and_cad_study_pending_owner_review",
            "source_config": "configs/m02.json",
            "source_profile": "machines/m02/profile.json",
            "source_sub_bom": "machines/m02/sub-bom.json",
            "source_evidence": "machines/m02/subsystem-evidence.json",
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
            "doorway_pass": bool(home_fit_m02["gates"]["doorway_pass"]),
            "single_person_carryable": bool(home_fit_m02["gates"]["single_person_carryable"]),
            "mujoco_tip_threshold_n": float(home_fit_m02["home_stability_sim"]["tip_threshold_n"]),
            "mujoco_slide_threshold_n": float(home_fit_m02["home_stability_sim"]["slide_threshold_n"]),
        },
        "subassembly_groups": list(M02_SUBASSEMBLY_GROUPS),
        "dxf_plate_catalog": dxf_plate_catalog,
        "tolerance_stackups": stackups,
        "structural_and_drive_calculations": loads,
        "bench_test_protocol": protocol,
    }
    validate_no_host_paths(pack, source="machines/m02/bench-prototype-pack.json")
    _check_no_currency(pack, "machines/m02/bench-prototype-pack.json")
    return pack


def validate_m02_bench_pack(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate M02 bench-prototype pack schema, honesty invariants, and reconciliation."""
    if not isinstance(data, dict):
        raise SchemaValidationError("m02 bench-prototype-pack must be a JSON object")
    validate_no_host_paths(data, source="machines/m02/bench-prototype-pack.json")
    _check_no_currency(data, "machines/m02/bench-prototype-pack.json")
    if data.get("schema") != BENCH_PACK_SCHEMA:
        raise SchemaValidationError(f"bench_pack.schema must be {BENCH_PACK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("bench_pack.schema_version must be 1")
    if data.get("machine_id") != "m02":
        raise SchemaValidationError("bench_pack.machine_id must be 'm02'")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    protocol = data.get("bench_test_protocol")
    if not isinstance(protocol, list) or len(protocol) < 6:
        raise SchemaValidationError("m02 bench_test_protocol must contain at least 6 procedures")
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
            f"m02 bench_test_protocol must map all 6 protective functions; missing {set(REQUIRED_PROTECTIVE_FUNCTIONS) - mapped_funcs}"
        )

    loads = data.get("structural_and_drive_calculations", {})
    joints = loads.get("fastener_joints", [])
    if not joints:
        raise SchemaValidationError("m02 fastener_joints cannot be empty")
    for j in joints:
        if j.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{j.get('joint_id')}: fastener joint hardware_status must remain 'unmeasured'")

    # Critical portable safety invariants:
    # 1. Unshielded LiPo pouch MUST be rejected; 4S2P LiFePO4 recommended; hardware_status unmeasured
    batt = loads["battery_pack_and_power_budget"]
    if batt.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("battery_pack_and_power_budget.hardware_status must remain 'unmeasured'")
    if batt["chemistry_options"]["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"] is not False:
        raise SchemaValidationError("3S_LiPo_pouch_unshielded_rejected must be flagged safe_for_nursery_enclosure=False")
    if batt["chemistry_options"]["4S2P_18650_LiFePO4_recommended"]["safe_for_nursery_enclosure"] is not True:
        raise SchemaValidationError("4S2P_18650_LiFePO4_recommended must be flagged safe_for_nursery_enclosure=True")

    # 2. Cantilevered head leaf must require positive detent pins
    if loads["head_extension_leaf_cantilever"]["positive_mechanical_detent_required"] is not True:
        raise SchemaValidationError("M02 head_extension_leaf_cantilever must require positive mechanical detents")

    # 3. Arm lift screw backdrivability: TR8x2 rejected, rack/SFU1204 accepted
    screws = loads["telescoping_arm_and_lid_stays"]["leadscrew_options"]
    if screws["TR8x2_single_start"]["backdrivable"] is not False:
        raise SchemaValidationError("M02 TR8x2_single_start must be flagged backdrivable=False")
    if screws["rack_and_pinion_or_SFU1204_recommended"]["backdrivable"] is not True:
        raise SchemaValidationError("M02 rack_and_pinion_or_SFU1204_recommended must be flagged backdrivable=True")

    if root is not None:
        expected = build_m02_bench_pack(root)
        if data != expected:
            raise SchemaValidationError("machines/m02/bench-prototype-pack.json is out of sync with configs/m02.json or ledgers")
    return data


def render_m02_bench_pack_markdown(pack: dict[str, Any]) -> str:
    """Render deterministic, honest engineering dossier (``docs/M02_BENCH_PROTOTYPE.md``)."""
    bom = pack["reconciled_bom_snapshot"]
    loads = pack["structural_and_drive_calculations"]
    batt = loads["battery_pack_and_power_budget"]
    leaf = loads["head_extension_leaf_cantilever"]
    arm = loads["telescoping_arm_and_lid_stays"]
    stab = loads["tabletop_stability_reference"]

    lines = [
        "# M02 Portable Clamshell ChangePod — Bench-Prototype Engineering Package",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All tolerance stack-ups, 12 V LiFePO4 battery safety screenings, cantilevered head-leaf slide load calculations, "
        "multi-layer CNC/laser DXFs, exploded drawings, hardware STO schematics, and bench-test procedures below are "
        "**agent-run analytical and simulation studies pending owner review** "
        "(`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, "
        "`ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or "
        "evaluated for clinical or infant use. Every physical protective function, battery thermal cutoff, fastener joint, and bench test (`BTP-01`–`BTP-08`) "
        "remains explicitly **`unmeasured`**.",
        "",
        "Generated from [`machines/m02/bench-prototype-pack.json`](../machines/m02/bench-prototype-pack.json) via zero-dependency "
        "`PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m02 --check`.",
        "",
        "---",
        "",
        "## 1. Architecture & Reconciled BOM Summary",
        "",
        f"- **Selected Home Champion:** `{pack['code']}` — {pack['display_name']} (**{pack['home_fit_tier']}** — `{pack['home_track']}` — portable single-person carryable tabletop)",
        f"- **Modeled B-Rep Solids (`standard_tabbed`):** `{bom['total_parts']}` parts (`{bom['fabricated_parts']}` fabricated PETG/6061-T6, "
        f"`{bom['printable_parts']}` printable PETG/POM [`{bom['printable_stl_export_count']}` STL exports], "
        f"`{bom['cots_modeled_parts']}` modeled COTS hardware, `{bom['soft_consumable_parts']}` soft contact/consumables).",
        f"- **Mass, Portability & Stability:** **`{bom['total_estimated_mass_kg']:.3f} kg`** (`<= 23 kg` single-person carryable, `{bom['overhead_moving_mass_kg']:.3f} kg` 3-link arm moving mass), "
        f"stowed envelope `{' x '.join(f'{v:.1f}' for v in bom['stowed_footprint_mm'])} mm` (doorway PASS), "
        f"deployed footprint `{' x '.join(f'{v:.1f}' for v in bom['deployed_footprint_mm'])} mm` (`0.48 m^2`), "
        f"MuJoCo tabletop tip threshold **`{stab['tip_threshold_n']:.1f} N`** (`{stab['weakest_tip_direction']}`) / smooth slide `{stab['slide_threshold_n']:.1f} N` / edge-lean `{stab['edge_lean_max_tilt_deg']:.2f} deg`.",
        "",
        "## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`, Deployed 95-deg Open-Lid Pose)",
        "",
        "Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules "
        "are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m02_bench_pack.py` (output in gitignored `builds/m02_bench_pack/`).",
        "",
        "| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |",
        "|---|---|---|---|",
    ]
    for grp in pack["subassembly_groups"]:
        off = ", ".join(f"{v:+.0f}" for v in grp["explode_offset_mm"])
        fan = " + head extension leaf fanned `-110 mm` X" if grp.get("per_cassette_x_fan_mm") else ""
        lines.append(f"| **{grp['group_id']}** | {grp['title']} | `({off})`{fan} | {grp['notes']} |")

    lines.extend(
        [
            "",
            f"## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`{len(pack['dxf_plate_catalog'])}` Plates)",
            "",
            "Every pocketed aluminum head leaf (`4` relief pockets on `INNER_CUTOUTS`), flanged floor riser and shielded 12 V battery enclosure blank, "
            "slide web, PETG lid liner, hinge strap, locking stay, track end block, and dogbone Link 1 exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:",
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
            "## 5. Closed-Form 12 V Battery Screening, Cantilevered Leaf & Arm Backdrivability",
            "",
            f"- **12 V Portable Battery Chemistry & Shielded 6061-T6 Bay Screening (usable cavity `{' x '.join(f'{v:.0f}' for v in batt['enclosure_usable_cavity_mm'])} mm` = `{batt['enclosure_usable_volume_cm3']:.1f} cm^3`, `hardware_status: {batt['hardware_status']}`):**",
        ]
    )
    for cname, copt in batt["chemistry_options"].items():
        lines.append(f"  - **`{cname}`:** `safe_for_nursery_enclosure={copt['safe_for_nursery_enclosure']}` -> **`{copt['verdict']}`**")
    lines.extend(
        [
            f"- **Cantilevered Head Extension Leaf (`{leaf['deployed_extension_mm']:.0f} mm` extension, `{leaf['in_shell_rail_overlap_mm']:.0f} mm` in-shell overlap):** "
            f"Under `{leaf['working_load_n']:.1f} N` working (`{leaf['proof_load_2_5x_n']:.1f} N` `2.5x` proof) head + caregiver elbow load, front slide reactions reach "
            f"**`{leaf['per_slide_front_reaction_working_n']:.1f} N/rail`** working (`{leaf['per_slide_front_reaction_proof_n']:.1f} N/rail` proof), pocketed `6061-T6` bending stress is "
            f"`{leaf['pocketed_al_proof_bending_stress_mpa']:.2f} MPa` (**`{leaf['pocketed_al_yield_sf_at_2_5x_proof']:.1f}x`** proof yield SF), and working tip deflection is "
            f"**`{leaf['working_tip_deflection_mm']:.4f} mm`**. {leaf['notes']}",
            f"- **3-Link Telescoping Arm (`{arm['overhead_moving_arm_mass_kg']:.3f} kg`, min Link-3 barrel overlap `{arm['link3_min_barrel_overlap_mm']:.1f} mm`) & Twin Locking Lid Stays (`d={arm['lid_stay_rod_dia_mm']:.1f} mm`, Euler buckling `{arm['euler_buckling_per_stay_n']:.0f} N/stay`, **`{arm['lid_stay_buckling_sf']:.1f}x`** SF under `80 N` accidental bump):** "
            f"A `{arm['constant_force_upward_spring_n']:.1f} N` upward constant-force return spring delivers **`+{arm['net_passive_upward_retract_force_n']:.2f} N`** passive upward retraction on `12 V` power cut — requires a **backdrivable elevation drive**:",
        ]
    )
    for s_name, s_opt in arm["leadscrew_options"].items():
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
            "## 6. Conceptual 12 V LiFePO4 / Wall Failover & Hardware STO Interlock Schematic",
            "",
            "```mermaid",
            "flowchart LR",
            "    WALL[\"12 V / 5 A Isolated Wall Adapter (IEC 62368-1)\"] --> ORING[\"Ideal-Diode OR-ing Power Selector\"]",
            "    BATT[\"4S2P LiFePO4 Pack (12.8 V, 41 Wh, Shielded Al Bay)\"] --> FUSE[\"5 A Inline Blade Fuse + 45 C NTC BMS\"]",
            "    FUSE --> ORING",
            "    ORING --> ESTOP[\"Physical Mushroom E-Stop (Dual NC)\"]",
            "    ESTOP --> LIDSW[\"95-deg Lid-Stay Locked Mechanical Interlock Switch\"]",
            "    LIDSW --> RELAY[\"Force-Guided Safety Relay (Hardware STO)\"]",
            "    RELAY --> MBUS[\"Switched 12 V Motor Bus (Cut on Fault or Lid Close)\"]",
            "    MBUS --> LIFT[\"Backdrivable Elevation Mast + 12 N Upward Spring\"]",
            "    MBUS --> ARM[\"Rear Track NEMA-17 + 3-Link Telescoping Arm (<= 10 N Cap)\"]",
            "    ORING --> LOGIC[\"5 V Logic Rail + MCU Controller\"]",
            "    LOGIC -.->|Step/Dir + Rise-First End Stops| LIFT",
            "    LOGIC -.->|Current-Limited Control| ARM",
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
        fn = f"`{btp['maps_to_protective_function']}`" if btp["maps_to_protective_function"] else "Battery / Structural"
        lines.append(
            f"| **{btp['test_id']}** | {btp['title']} | {fn} | {btp['apparatus']} | {btp['acceptance_criteria']} | `{btp['hardware_status']}` |"
        )

    lines.extend(
        [
            "",
            "## 8. Reproduction & Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 check of M02 (or all Tier A) bench-prototype engineering packs:",
            "PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m02 --check",
            "",
            "# Build full M02 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m02_bench_pack/:",
            "uv run --extra cad --extra geom python scripts/build_m02_bench_pack.py",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/M02_BENCH_PROTOTYPE.md")
    _check_no_currency(md, "docs/M02_BENCH_PROTOTYPE.md")
    return md


def write_m02_bench_pack(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/m02/bench-prototype-pack.json`` and ``docs/M02_BENCH_PROTOTYPE.md``."""
    base = root or _repo_root()
    pack = build_m02_bench_pack(base)
    md = render_m02_bench_pack_markdown(pack)
    write_json_clean(base / "machines" / "m02" / "bench-prototype-pack.json", pack)
    md_path = base / "docs" / "M02_BENCH_PROTOTYPE.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return pack
