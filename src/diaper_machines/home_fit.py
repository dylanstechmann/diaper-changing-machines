"""Zero-dependency two-track Residential Home-Fit scorecard generator and validator.

Evaluates all 14 parametric non-humanoid machines (M01..M14) across two explicit
residential tracks — Track 1 (Automated Hands-Free Home Changers) and Track 2
(Zero-Electronics Caregiver Home Aids) — alongside the commercial architectures
and two strictly analytical read-only humanoid capability references (REF-H1,
REF-H2) cited from ``humanoid_reference.py``.

Reads:
- ``machines/m01..m14/profile.json``
- ``machines/m01..m14/sub-bom.json``
- ``builds/home_use_telemetry.json`` (when generating) or embedded stability
  telemetry inside ``machines/home-fit-summary.json`` (when running ``--check``
  in clean stock-Python CI environments without ``builds/``).

Writes / Validates:
- ``machines/home-fit-summary.json`` (schema ``diaper-changing-machines/home-fit/1``)
- ``docs/HOME_FIT.md``

Zero third-party imports; runs cleanly under stock ``python3``.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

from diaper_machines.benchmark.humanoid_reference import (
    bilateral_arm_mass_kg,
    get_humanoid_snapshot,
    validate_humanoid_snapshot,
)
from diaper_machines.ledger import (
    EXPECTED_MACHINE_IDS,
    FORBIDDEN_CURRENCY_RE,
    loads_strict_json,
    validate_all_machine_ledgers,
    validate_no_currency as _check_no_currency,
    validate_no_host_paths,
    write_json_clean,
)
from diaper_machines.schemas import (
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
    validate_status_boundary,
)
from diaper_machines.sub_bom import validate_all_sub_boms

HOME_FIT_SCHEMA = "diaper-changing-machines/home-fit/1"

# Published, editable residential gate assumptions (zero hidden weighted scores)
DOORWAY_MIN_DIM_LIMIT_MM = 760.0       # Standard 30 in residential interior doorway
DOORWAY_MID_DIM_LIMIT_MM = 1980.0      # Standard 78 in residential doorway height
NURSERY_COMPACT_AREA_M2 = 0.50         # Tabletop / compact foldaway tier
NURSERY_STANDARD_AREA_M2 = 1.00        # Standard changing dresser footprint tier
MASS_TIER_ONE_HAND_KG = 15.0
MASS_TIER_SINGLE_PERSON_KG = 23.0      # Commonly cited single-person lift benchmark (50 lb)
MASS_TIER_TWO_PERSON_KG = 55.0
MASS_TIER_ROLLABLE_FURNITURE_KG = 80.0
OVERHEAD_MASS_HOME_CAP_KG = 0.75       # Tier A overhead moving mass ceiling
HOME_BUMP_STABILITY_MIN_N = 100.0      # Reference lateral caregiver bump force (N)
EDGE_LEAN_MAX_TILT_DEG = 3.0

COMMERCIAL_MACHINE_IDS: frozenset[str] = frozenset({"m04", "m07", "m10"})
BATTERY_CAPABLE_IDS: frozenset[str] = frozenset({"m02", "m06"})
ANTITIP_OR_CLAMP_EQUIPPED_IDS: dict[str, str] = {
    "m01": "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
    "m03": "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
    "m05": "wall_stud_french_cleat_rails",
    "m06": "splayed_legs_and_foldout_telescoping_outriggers",
    "m11": "rear_astm_f2057_wall_antitip_brackets_and_tilt_wheels",
    "m12": "rear_astm_f2057_wall_antitip_brackets_and_tilt_wheels",
    "m13": "rear_astm_f2057_wall_antitip_brackets_and_doorway_tilt_wheels",
    "m14": "rear_dresser_edge_retention_c_clamps",
}

def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _classify_mass_tier(mass_kg: float) -> str:
    if mass_kg <= MASS_TIER_ONE_HAND_KG:
        return "one_hand_portable_le_15kg"
    if mass_kg <= MASS_TIER_SINGLE_PERSON_KG:
        return "single_person_carry_le_23kg"
    if mass_kg <= MASS_TIER_TWO_PERSON_KG:
        return "two_person_room_carry_le_55kg"
    if mass_kg <= MASS_TIER_ROLLABLE_FURNITURE_KG:
        return "rollable_nursery_furniture_le_80kg"
    return "commercial_freight_gt_80kg"


def _classify_area_tier(area_m2: float) -> str:
    if area_m2 <= NURSERY_COMPACT_AREA_M2:
        return "compact_tabletop_le_0.50m2"
    if area_m2 <= NURSERY_STANDARD_AREA_M2:
        return "standard_nursery_dresser_le_1.00m2"
    return "oversized_or_commercial_gt_1.00m2"


def _classify_power(mid: str, electronics_required: bool) -> str:
    if not electronics_required:
        return "none_zero_electronics"
    if mid in COMMERCIAL_MACHINE_IDS:
        return "commercial_multi_bay_mains"
    if mid in BATTERY_CAPABLE_IDS:
        return "battery_12v_or_120v_outlet"
    return "standard_120v_household_outlet"


def _classify_track(mid: str, active_dof: int, electronics_required: bool) -> str:
    if mid in COMMERCIAL_MACHINE_IDS:
        return "commercial_facility"
    if active_dof == 0 and not electronics_required:
        return "zero_electronics_home"
    return "automated_home"


def _evaluate_stability_pass(mid: str, stab: dict[str, Any]) -> tuple[bool, str]:
    scope = stab.get("stability_scope")
    if scope == "not_home_class":
        return False, "not_home_class"
    if not stab.get("finite", False):
        return False, "non_finite_sim"
    if scope == "wall_stud_french_cleat_sim":
        ok = bool(stab.get("edge_lean_pass")) and float(stab.get("shear_equilibrium_error_pct", 99.0)) <= 2.5
        return ok, (
            f"wall_stud_anchored ({stab['total_vertical_shear_n']:.0f} N shear, "
            f"{stab['per_upper_lag_bolt_pullout_n']:.0f} N/bolt pull-out)"
        )
    if scope == "floating_base_home_sim":
        tip_n = float(stab.get("tip_threshold_n") or 0.0)
        slide_n = float(stab.get("slide_threshold_n") or 0.0)
        lean_ok = bool(stab.get("edge_lean_pass"))
        passes = lean_ok and tip_n >= HOME_BUMP_STABILITY_MIN_N
        anchor_feature = ANTITIP_OR_CLAMP_EQUIPPED_IDS.get(mid, "")
        if "dresser_edge_retention" in anchor_feature:
            note = f"tip={tip_n:.0f} N, smooth_slide={slide_n:.0f} N (+ dresser C-clamps)"
        elif "wall_antitip" in anchor_feature:
            note = f"tip={tip_n:.0f} N, smooth_slide={slide_n:.0f} N (+ wall anti-tip brackets)"
        elif "outriggers" in anchor_feature:
            note = f"tip={tip_n:.0f} N, smooth_slide={slide_n:.0f} N (+ splayed legs & fold-out outriggers)"
        else:
            note = f"tip={tip_n:.0f} N, smooth_slide={slide_n:.0f} N"
        return passes, note
    raise SchemaValidationError(f"{mid}: unknown stability_scope {scope!r}")


def _compute_home_tier(
    *,
    track: str,
    doorway_pass: bool,
    deployed_area_m2: float,
    household_power_ok: bool,
    overhead_moving_mass_kg: float,
    washdown_tier: str,
    stability_pass: bool,
) -> tuple[str, list[str]]:
    """Deterministic, published residential readiness tier (no hidden magic weights)."""
    failed_gates: list[str] = []
    if track == "commercial_facility":
        failed_gates.append("commercial_facility_architecture")
    if not doorway_pass:
        failed_gates.append("doorway_width_gt_760mm")
    if deployed_area_m2 > NURSERY_STANDARD_AREA_M2:
        failed_gates.append("deployed_area_gt_1.00m2")
    if not household_power_ok:
        failed_gates.append("requires_commercial_power")
    if overhead_moving_mass_kg > OVERHEAD_MASS_HOME_CAP_KG:
        failed_gates.append("overhead_moving_mass_gt_0.75kg")
    if washdown_tier == "low":
        failed_gates.append("washdown_tier_low")
    if not stability_pass:
        failed_gates.append("bump_tip_stability_below_100n_or_not_home_class")

    if track == "commercial_facility" or not doorway_pass or not household_power_ok:
        return "Tier C", failed_gates
    if not failed_gates:
        return "Tier A", failed_gates
    return "Tier B", failed_gates


def _load_stability_telemetry(root: Path, telemetry_path: Path | None) -> dict[str, dict[str, Any]]:
    if telemetry_path is not None and telemetry_path.is_file():
        raw = loads_strict_json(telemetry_path.read_text(encoding="utf-8"), source=str(telemetry_path))
        return dict(raw.get("machines", {}))
    default_telem = root / "builds" / "home_use_telemetry.json"
    if default_telem.is_file():
        raw = loads_strict_json(default_telem.read_text(encoding="utf-8"), source="builds/home_use_telemetry.json")
        return dict(raw.get("machines", {}))
    existing_summary = root / "machines" / "home-fit-summary.json"
    if existing_summary.is_file():
        raw = loads_strict_json(existing_summary.read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
        return {row["machine_id"]: dict(row["home_stability_sim"]) for row in raw.get("machines", [])}
    raise FileNotFoundError(
        "No home stability telemetry found (expected builds/home_use_telemetry.json or checked-in machines/home-fit-summary.json)"
    )


def build_home_fit_summary(
    root: Path | None = None,
    *,
    telemetry_path: Path | None = None,
    stability_override: dict[str, dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Compute the deterministic two-track Home-Fit summary from validated ledgers, sub-BOMs, and stability telemetry."""
    base = root or _repo_root()
    ledgers = validate_all_machine_ledgers(base)
    profiles = ledgers["profiles"]
    sub_boms = validate_all_sub_boms(base)
    stab_by_id = (
        {k: dict(v) for k, v in stability_override.items()}
        if stability_override is not None
        else _load_stability_telemetry(base, telemetry_path)
    )
    humanoid_snap = get_humanoid_snapshot()
    anthro = humanoid_snap["anthro_01"]
    arm_pair_kg = bilateral_arm_mass_kg()

    machine_rows: list[dict[str, Any]] = []
    for mid in EXPECTED_MACHINE_IDS:
        prof = profiles[mid]
        sb = sub_boms[mid]
        std = prof["diaper_mode_metrics"]["standard_tabbed"]
        idx = prof["diaper_mode_metrics"]["indexed_cassette"]
        hwa = prof["open_hardware_assumptions"]
        wash = prof["safety_architecture"]["washdown_and_cassette_modularity"]

        stowed_mm = [round(float(x), 1) for x in std["stowed_footprint_mm"]]
        deployed_mm = [round(float(x), 1) for x in std["deployed_footprint_mm"]]
        stowed_sorted = sorted(stowed_mm)
        doorway_pass = bool(
            stowed_sorted[0] <= DOORWAY_MIN_DIM_LIMIT_MM + 1e-6
            and stowed_sorted[1] <= DOORWAY_MID_DIM_LIMIT_MM + 1e-6
        )
        deployed_area_m2 = round((deployed_mm[0] * deployed_mm[1]) / 1_000_000.0, 3)
        mass_kg = round(float(std["total_estimated_mass_kg"]), 3)
        oh_mass_kg = round(float(std["moving_mass_in_occupant_zone_kg"]), 3)
        elec_req = bool(hwa["electronics_required"])
        active_std = int(std["active_dof"])
        active_idx = int(idx["active_dof"])
        manual_dof = int(std["manual_dof"])

        track = _classify_track(mid, active_std, elec_req)
        power_class = _classify_power(mid, elec_req)
        household_power_ok = power_class != "commercial_multi_bay_mains"
        mass_tier = _classify_mass_tier(mass_kg)
        area_tier = _classify_area_tier(deployed_area_m2)

        if mid not in stab_by_id:
            raise SchemaValidationError(f"Missing home stability telemetry for {mid!r}")
        stab = dict(stab_by_id[mid])
        stability_pass, stability_summary = _evaluate_stability_pass(mid, stab)

        tier, failed_gates = _compute_home_tier(
            track=track,
            doorway_pass=doorway_pass,
            deployed_area_m2=deployed_area_m2,
            household_power_ok=household_power_ok,
            overhead_moving_mass_kg=oh_mass_kg,
            washdown_tier=str(wash["tier"]),
            stability_pass=stability_pass,
        )

        # Count soft/washdown & printable parts directly from reconciled sub-bom.json
        totals = sb["cad_bom_totals"]
        machine_rows.append(
            {
                "machine_id": mid,
                "code": prof["code"],
                "short_name": prof["short_name"],
                "archetype_label": prof["archetype_label"],
                "home_track": track,
                "home_tier": tier,
                "failed_tier_a_gates": failed_gates,
                "gates": {
                    "doorway_pass": doorway_pass,
                    "stowed_min_dim_mm": stowed_sorted[0],
                    "stowed_mid_dim_mm": stowed_sorted[1],
                    "stowed_footprint_mm": stowed_mm,
                    "deployed_footprint_mm": deployed_mm,
                    "deployed_area_m2": deployed_area_m2,
                    "area_tier": area_tier,
                    "total_mass_kg": mass_kg,
                    "mass_tier": mass_tier,
                    "single_person_carryable": mass_kg <= MASS_TIER_SINGLE_PERSON_KG,
                    "power_class": power_class,
                    "household_power_ok": household_power_ok,
                    "overhead_moving_mass_kg": oh_mass_kg,
                    "overhead_mass_pass": oh_mass_kg <= OVERHEAD_MASS_HOME_CAP_KG,
                    "washdown_tier": str(wash["tier"]),
                    "removable_wipe_web_cassette": bool(wash["removable_wipe_web_cassette"]),
                    "seamless_washdown_bed": bool(wash["seamless_washdown_bed"]),
                    "removable_sealed_waste_unit": bool(wash["removable_sealed_waste_unit"]),
                    "stability_pass": stability_pass,
                    "stability_summary": stability_summary,
                },
                "operation": {
                    "active_dof_standard": active_std,
                    "active_dof_indexed": active_idx,
                    "manual_dof": manual_dof,
                    "hands_free_automation": active_std > 0 and manual_dof <= 1,
                    "electronics_required": elec_req,
                    "power_loss_retraction": prof["safety_architecture"]["power_loss_retraction_direction"],
                    "home_anchoring_feature": ANTITIP_OR_CLAMP_EQUIPPED_IDS.get(mid, "gravity_anti_slip_feet"),
                },
                "sub_bom_counts": {
                    "total_parts": int(totals["part_count"]),
                    "printable_parts": int(totals["printable_part_count"]),
                    "soft_consumable_parts": int(totals["soft_consumable_part_count"]),
                },
                "home_stability_sim": stab,
            }
        )

    m14_row = next(r for r in machine_rows if r["machine_id"] == "m14")
    humanoid_rows = [
        {
            "reference_id": "bare_humanoid",
            "code": "REF-H1",
            "short_name": "Bare Humanoid (Anthro-01 / Pocket Pal Class)",
            "home_track": "humanoid_reference",
            "home_tier": "Tier C",
            "reference_only": True,
            "measured_in_this_repo": False,
            "cross_repo_sha_coupled": False,
            "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
            "failed_tier_a_gates": [
                "overhead_moving_mass_gt_0.75kg",
                "washdown_tier_low",
                "no_caregiving_profile_or_home_stability_proof",
                "15_unresolved_blocking_gates_BG001_BG015",
            ],
            "summary_metrics": {
                "total_mass_kg": anthro["total_mass_kg"],
                "overhead_arm_pair_mass_kg": arm_pair_kg,
                "active_dof": anthro["dof_count"],
                "actuators": anthro["muscle_actuator_count"],
                "power_class": f"battery_{anthro['battery_pack_wh_range'][0]}_{anthro['battery_pack_wh_range'][1]}wh_charging_dock",
                "washdown_tier": "low",
                "stability_note": (
                    "Inverted-pendulum bipedal balance; Milestone 22 dry textile sim required "
                    "overhead 3.60 m SafetyHarnessRig fall-arrest tether."
                ),
            },
        },
        {
            "reference_id": "humanoid_plus_m14_fixture",
            "code": "REF-H2",
            "short_name": "Humanoid + M14 Passive Cradle Fixture",
            "home_track": "humanoid_reference",
            "home_tier": "Tier C",
            "reference_only": True,
            "measured_in_this_repo": False,
            "cross_repo_sha_coupled": False,
            "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
            "failed_tier_a_gates": [
                "overhead_moving_mass_gt_0.75kg",
                "no_caregiving_profile_or_home_stability_proof",
                "15_unresolved_blocking_gates_BG001_BG015",
            ],
            "summary_metrics": {
                "total_mass_kg": round(anthro["total_mass_kg"] + m14_row["gates"]["total_mass_kg"], 3),
                "overhead_arm_pair_mass_kg": arm_pair_kg,
                "active_dof": anthro["dof_count"],
                "actuators": anthro["muscle_actuator_count"],
                "power_class": f"humanoid_dock_plus_zero_power_m14 ({m14_row['gates']['total_mass_kg']:.2f} kg)",
                "washdown_tier": "medium",
                "stability_note": (
                    "M14 cradle passes home bump/lean checks (tip "
                    f"{m14_row['home_stability_sim']['tip_threshold_n']:.0f} N + dresser clamps), "
                    "but bipedal humanoid beside dresser still lacks passive safe retraction."
                ),
            },
        },
    ]

    tier_a_auto = [r["code"] for r in machine_rows if r["home_track"] == "automated_home" and r["home_tier"] == "Tier A"]
    tier_a_zero = [r["code"] for r in machine_rows if r["home_track"] == "zero_electronics_home" and r["home_tier"] == "Tier A"]
    tier_b_all = [r["code"] for r in machine_rows if r["home_tier"] == "Tier B"]
    tier_c_all = [r["code"] for r in machine_rows if r["home_tier"] == "Tier C"]

    summary = {
        "schema": HOME_FIT_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "cross_repo_sha_coupled": False,
            "humanoid_snapshot_date_utc": humanoid_snap["snapshot_date_utc"],
        },
        "gate_thresholds": {
            "doorway_min_dim_limit_mm": DOORWAY_MIN_DIM_LIMIT_MM,
            "doorway_mid_dim_limit_mm": DOORWAY_MID_DIM_LIMIT_MM,
            "nursery_compact_area_m2": NURSERY_COMPACT_AREA_M2,
            "nursery_standard_area_m2": NURSERY_STANDARD_AREA_M2,
            "mass_tier_one_hand_kg": MASS_TIER_ONE_HAND_KG,
            "mass_tier_single_person_kg": MASS_TIER_SINGLE_PERSON_KG,
            "mass_tier_two_person_kg": MASS_TIER_TWO_PERSON_KG,
            "mass_tier_rollable_furniture_kg": MASS_TIER_ROLLABLE_FURNITURE_KG,
            "overhead_mass_home_cap_kg": OVERHEAD_MASS_HOME_CAP_KG,
            "home_bump_stability_min_n": HOME_BUMP_STABILITY_MIN_N,
            "edge_lean_max_tilt_deg": EDGE_LEAN_MAX_TILT_DEG,
        },
        "track_summary": {
            "tier_a_automated_home": tier_a_auto,
            "tier_a_zero_electronics_home": tier_a_zero,
            "tier_b_conditional_home": tier_b_all,
            "tier_c_not_home_class": tier_c_all,
            "doorway_pass_count": sum(1 for r in machine_rows if r["gates"]["doorway_pass"]),
            "single_person_carryable_count": sum(1 for r in machine_rows if r["gates"]["single_person_carryable"]),
            "home_stability_tested_count": sum(
                1 for r in machine_rows if r["home_stability_sim"]["stability_scope"] != "not_home_class"
            ),
        },
        "humanoid_analytical_snapshot": humanoid_snap,
        "machines": machine_rows,
        "humanoid_reference_rows": humanoid_rows,
    }
    validate_no_host_paths(summary, source="home-fit-summary.json")
    _check_no_currency(summary, "home-fit-summary.json")
    return summary


def validate_home_fit_summary(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate ``machines/home-fit-summary.json`` structure, honesty flags, and ledger parity."""
    if not isinstance(data, dict):
        raise SchemaValidationError("home-fit summary must be a JSON object")
    validate_no_host_paths(data, source="home-fit-summary.json")
    _check_no_currency(data, "home-fit-summary.json")
    if data.get("schema") != HOME_FIT_SCHEMA:
        raise SchemaValidationError(f"home-fit.schema must be {HOME_FIT_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("home-fit.schema_version must be 1")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_humanoid_snapshot(data.get("humanoid_analytical_snapshot", {}))

    machines = data.get("machines")
    if not isinstance(machines, list) or [m.get("machine_id") for m in machines] != list(EXPECTED_MACHINE_IDS):
        raise SchemaValidationError("home-fit.machines must contain all 14 machines m01..m14 in order")

    for row in machines:
        if row.get("home_tier") not in ("Tier A", "Tier B", "Tier C"):
            raise SchemaValidationError(f"{row.get('machine_id')}: invalid home_tier {row.get('home_tier')!r}")
        if row.get("home_track") not in ("automated_home", "zero_electronics_home", "commercial_facility"):
            raise SchemaValidationError(f"{row.get('machine_id')}: invalid home_track {row.get('home_track')!r}")
        stab = row.get("home_stability_sim", {})
        if stab.get("stability_scope") not in ("floating_base_home_sim", "wall_stud_french_cleat_sim", "not_home_class"):
            raise SchemaValidationError(f"{row.get('machine_id')}: invalid stability_scope {stab.get('stability_scope')!r}")

    refs = data.get("humanoid_reference_rows")
    if not isinstance(refs, list) or [r.get("reference_id") for r in refs] != ["bare_humanoid", "humanoid_plus_m14_fixture"]:
        raise SchemaValidationError("home-fit.humanoid_reference_rows must contain bare_humanoid and humanoid_plus_m14_fixture")
    for ref in refs:
        validate_status_boundary(ref.get("status_boundary", {}), require_all=True)
        if ref.get("reference_only") is not True or ref.get("measured_in_this_repo") is not False:
            raise SchemaValidationError(f"{ref.get('reference_id')}: must stay reference_only and unmeasured in this repo")
        if ref.get("cross_repo_sha_coupled") is not False:
            raise SchemaValidationError(f"{ref.get('reference_id')}: cross_repo_sha_coupled must be false")

    if root is not None:
        stab_override = {r["machine_id"]: dict(r["home_stability_sim"]) for r in machines}
        expected = build_home_fit_summary(root, stability_override=stab_override)
        if data["machines"] != expected["machines"] or data["track_summary"] != expected["track_summary"]:
            raise SchemaValidationError(
                "machines/home-fit-summary.json is out of sync with machines/*/profile.json or sub-bom.json"
            )
        if data["humanoid_reference_rows"] != expected["humanoid_reference_rows"]:
            raise SchemaValidationError("machines/home-fit-summary.json humanoid_reference_rows out of sync")
    return data


def _fmt_mass_tier(tier: str) -> str:
    return {
        "one_hand_portable_le_15kg": "<=15 kg (1-hand)",
        "single_person_carry_le_23kg": "<=23 kg (1-person)",
        "two_person_room_carry_le_55kg": "<=55 kg (2-person)",
        "rollable_nursery_furniture_le_80kg": "<=80 kg (rollable)",
        "commercial_freight_gt_80kg": ">80 kg (commercial)",
    }.get(tier, tier)


def _fmt_power(pclass: str) -> str:
    return {
        "none_zero_electronics": "None (0 W)",
        "battery_12v_or_120v_outlet": "12 V battery / 120 V",
        "standard_120v_household_outlet": "120 V outlet",
        "commercial_multi_bay_mains": "Commercial mains",
    }.get(pclass, pclass)


def render_home_fit_markdown(summary: dict[str, Any]) -> str:
    """Render deterministic, honest two-track Markdown Home-Fit scorecard (``docs/HOME_FIT.md``)."""
    ts = summary["track_summary"]
    th = summary["gate_thresholds"]
    machines = summary["machines"]
    refs = summary["humanoid_reference_rows"]

    lines: list[str] = [
        "# Residential Home-Fit Scorecard — Automated vs. Zero-Electronics vs. Humanoid Baselines",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All CAD geometry, doorway/mass/footprint gates, and MuJoCo 4.1.0 floating-base stability simulations below "
        "are **agent-run simulation analyses pending owner review**.",
        ">",
        "> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`",
        "> - All six hardware protective functions and all physical wall-stud / clamp fastener ratings remain **`unmeasured`** on real hardware.",
        "> - Humanoid references (`REF-H1`, `REF-H2`) are strictly analytical read-only snapshots (`reference_only: true`, `cross_repo_sha_coupled: false`).",
        "",
        "## 1. Executive Summary (Two Residential Tracks Side-by-Side)",
        "",
        f"- **Track 1 — Automated Hands-Free / Powered Home Champions (`Tier A`):** `{', '.join(ts['tier_a_automated_home'])}`",
        f"- **Track 2 — Zero-Electronics Home Caregiver Aids (`Tier A`):** `{', '.join(ts['tier_a_zero_electronics_home'])}`",
        f"- **Conditional Home Fit (`Tier B`, 1–2 trade-offs):** `{', '.join(ts['tier_b_conditional_home'])}`",
        f"- **Not Home-Class / Commercial / Unqualified Concept (`Tier C`):** `{', '.join(ts['tier_c_not_home_class'])}, REF-H1, REF-H2`",
        f"- **Doorway Clearance (`<= {th['doorway_min_dim_limit_mm']:.0f} x {th['doorway_mid_dim_limit_mm']:.0f} mm`):** `{ts['doorway_pass_count']}/14` machines pass standard interior doorways (`M08` upgraded from `847 mm` to `<= 760 mm` in Wave 7).",
        f"- **Single-Person Carryable (`<= {th['mass_tier_single_person_kg']:.0f} kg` NIOSH lift benchmark):** `{ts['single_person_carryable_count']}/14` machines (`M06`, `M14`, `M02` — `M14` reduced from `26.64 kg` to `< 20 kg` in Wave 7).",
        f"- **Floating-Base MuJoCo 4.1.0 Home Stability Coverage:** `{ts['home_stability_tested_count']}/14` home-plausible machines evaluated under `toddler_p95` (`12.5 kg`) load for smooth-floor slide (`mu = 0.40`), pure geometric tip-over (`mu = 2.50`), `100 N` down + `50 N` lateral caregiver edge-lean, and `M05` French-cleat wall-stud reactions.",
        "",
        "## 2. Published Home-Fit Gate Rules (Zero Hidden Weights)",
        "",
        f"- **Tier A (Home-Ready Candidate — Simulation Only):** Doorway PASS (`d_min <= {th['doorway_min_dim_limit_mm']:.0f} mm`), deployed area `<= {th['nursery_standard_area_m2']:.2f} m^2`, household power compatible, overhead moving mass `<= {th['overhead_mass_home_cap_kg']:.2f} kg`, washdown `medium/high`, and dynamic MuJoCo bump/tip stability PASS (`tip >= {th['home_bump_stability_min_n']:.0f} N` and caregiver edge-lean tilt `< {th['edge_lean_max_tilt_deg']:.1f} deg`, or wall-stud anchored).",
        "- **Tier B (Conditional Home Fit):** Passes doorway and household power, but carries one or more explicit trade-offs (e.g., overhead moving mass `> 0.75 kg` on `M01`/`M03`/`M13`).",
        "- **Tier C (Not Home-Class):** Fails `760 mm` doorway, requires commercial multi-bay installation (`M04`, `M07`, `M10`), or is an unbuilt/unqualified humanoid concept (`REF-H1`, `REF-H2`).",
        "",
        "## 3. Track 1 — Automated Powered Home Changers (Ranked by Tier, Overhead Mass & Footprint)",
        "",
        "| ID | Machine | Tier | Doorway (`d_min`) | Mass & Lift Tier | Deployed Area | Power | Active / Manual DOF | Overhead Mass | Washdown | MuJoCo Stability (Slide / Tip / Lean) | Anchoring / Trade-offs |",
        "|---|---|---|---|---|---:|---|---|---|---|---|---|",
    ]

    def _render_machine_row(r: dict[str, Any]) -> str:
        g = r["gates"]
        op = r["operation"]
        st = r["home_stability_sim"]
        door_s = f"{'PASS' if g['doorway_pass'] else 'FAIL'} ({g['stowed_min_dim_mm']:.0f} mm)"
        mass_s = f"{g['total_mass_kg']:.2f} kg ({_fmt_mass_tier(g['mass_tier'])})"
        dof_s = f"{op['active_dof_standard']}->{op['active_dof_indexed']} / {op['manual_dof']}m"
        if st["stability_scope"] == "wall_stud_french_cleat_sim":
            stab_s = (
                f"Wall-anchored: {st['total_vertical_shear_n']:.0f} N shear / "
                f"{st['per_upper_lag_bolt_pullout_n']:.0f} N/bolt pull-out "
                f"(lean {st['edge_lean_max_tilt_deg']:.2f} deg)"
            )
        elif st["stability_scope"] == "floating_base_home_sim":
            stab_s = (
                f"Slide {st['slide_threshold_n']:.0f} N / Tip {st['tip_threshold_n']:.0f} N "
                f"({st['weakest_tip_direction']}) / Lean {st['edge_lean_max_tilt_deg']:.2f} deg"
            )
        else:
            stab_s = "n/a (`not_home_class`)"
        note_s = op["home_anchoring_feature"].replace("_", " ")
        if r["failed_tier_a_gates"]:
            note_s += f"; flags: {', '.join(r['failed_tier_a_gates'])}"
        return (
            f"| **{r['code']}** | {r['short_name']} | **{r['home_tier']}** | {door_s} | {mass_s} | "
            f"{g['deployed_area_m2']:.2f} m^2 | {_fmt_power(g['power_class'])} | {dof_s} | "
            f"{g['overhead_moving_mass_kg']:.3f} kg | {g['washdown_tier'].title()} | {stab_s} | {note_s} |"
        )

    tier_rank = {"Tier A": 0, "Tier B": 1, "Tier C": 2}
    auto_rows = sorted(
        [r for r in machines if r["home_track"] == "automated_home"],
        key=lambda r: (tier_rank[r["home_tier"]], r["gates"]["overhead_moving_mass_kg"], r["gates"]["deployed_area_m2"]),
    )
    for r in auto_rows:
        lines.append(_render_machine_row(r))

    lines.extend(
        [
            "",
            "## 4. Track 2 — Zero-Electronics Caregiver Home Aids (`0` Motors, `0 W`)",
            "",
            "| ID | Machine | Tier | Doorway (`d_min`) | Mass & Lift Tier | Deployed Area | Power | Active / Manual DOF | Overhead Mass | Washdown | MuJoCo Stability (Slide / Tip / Lean) | Anchoring / Trade-offs |",
            "|---|---|---|---|---|---:|---|---|---|---|---|---|",
        ]
    )
    zero_rows = sorted(
        [r for r in machines if r["home_track"] == "zero_electronics_home"],
        key=lambda r: (tier_rank[r["home_tier"]], r["gates"]["total_mass_kg"]),
    )
    for r in zero_rows:
        lines.append(_render_machine_row(r))

    lines.extend(
        [
            "",
            "## 5. Commercial-Class Architectures & Read-Only Humanoid Baselines (`Tier C`)",
            "",
            "| ID | Concept / Class | Tier | Mass | Overhead Moving Mass | Power / Facility Need | Washdown | Stability & Home-Fit Summary |",
            "|---|---|---|---|---|---|---|---|",
        ]
    )
    for r in [m for m in machines if m["home_track"] == "commercial_facility"]:
        g = r["gates"]
        lines.append(
            f"| **{r['code']}** | {r['short_name']} ({r['archetype_label']}) | **{r['home_tier']}** | "
            f"{g['total_mass_kg']:.2f} kg | {g['overhead_moving_mass_kg']:.3f} kg | "
            f"{_fmt_power(g['power_class'])} ({g['deployed_area_m2']:.2f} m^2) | {g['washdown_tier'].title()} | "
            f"Fails doorway ({g['stowed_min_dim_mm']:.0f} mm); designed for multi-bay commercial facilities. |"
        )
    for ref in refs:
        sm = ref["summary_metrics"]
        lines.append(
            f"| **{ref['code']}** | *{ref['short_name']}* (Read-Only Ref) | **{ref['home_tier']}** | "
            f"{sm['total_mass_kg']:.2f} kg | ~{sm['overhead_arm_pair_mass_kg']:.2f} kg bilateral arms | "
            f"{sm['power_class']} | {sm['washdown_tier'].title()} | {sm['stability_note']} |"
        )

    by_id = {r["machine_id"]: r for r in machines}
    m11 = by_id["m11"]
    m12 = by_id["m12"]
    m05 = by_id["m05"]
    m02 = by_id["m02"]
    m14 = by_id["m14"]
    m08 = by_id["m08"]
    m06 = by_id["m06"]

    lines.extend(
        [
            "",
            "## 6. Home Takeaway: Picking the Right Architecture for a Real House",
            "",
            f"1. **Best Hands-Free Automated Nursery Station (`M11`, {m11['home_tier']}):** Only motorized machine with **`{m11['gates']['overhead_moving_mass_kg']:.3f} kg` overhead moving mass**, `{m11['gates']['stowed_min_dim_mm']:.1f} mm` doorway clearance, `{m11['gates']['deployed_area_m2']:.2f} m^2` dresser footprint, `{m11['home_stability_sim']['tip_threshold_n']:.0f} N` lateral tip threshold, rear wall anti-tip brackets, recessed tilt-and-roll nursery transport wheels, and slide-out dishwasher-safe washdown cassettes.",
            f"2. **Best Compliant Soft-Pneumatic Nursery Station (`M12`, {m12['home_tier']}):** Combines low-pressure (`< 5 kPa` poppet-relieved) hip stabilization bladders with a base-driven 5-bar linkage (`{m12['gates']['overhead_moving_mass_kg']:.3f} kg` overhead moving mass, `{m12['gates']['stowed_min_dim_mm']:.1f} mm` doorway clearance, `{m12['gates']['deployed_area_m2']:.2f} m^2` footprint, `{m12['home_stability_sim']['tip_threshold_n']:.0f} N` lateral tip threshold, and `12 V` / `4S2P` dual-channel STO safety interlocks).",
            f"3. **Best Space-Saving Small-Room Automated Option (`M05`, {m05['home_tier']}):** Folds flat to **`{m05['gates']['stowed_min_dim_mm']:.0f} mm` (`6 in`)** against a wall on stud-mounted French cleats (`{m05['home_stability_sim']['total_vertical_shear_n']:.0f} N` total vertical shear / `{m05['home_stability_sim']['per_upper_lag_bolt_pullout_n']:.0f} N` per upper lag bolt across 2 studs under `toddler_p95` + `100 N` front-edge lean in MuJoCo).",
            f"4. **Best Portable Powered Tabletop Option (`M02`, {m02['home_tier']}):** **`{m02['gates']['total_mass_kg']:.2f} kg`** single-person carryable clamshell (`{m02['gates']['deployed_area_m2']:.2f} m^2`, `12 V` battery bay, `{m02['gates']['overhead_moving_mass_kg']:.3f} kg` overhead arm mass, `{m02['home_stability_sim']['tip_threshold_n']:.0f} N` tip threshold).",
            f"5. **Best Zero-Electronics Tabletop Aid & Humanoid Benchmark Fixture (`M14`, {m14['home_tier']}):** **`{m14['gates']['total_mass_kg']:.2f} kg`** single-person carryable tabletop cradle with `0` motors, `{m14['gates']['overhead_moving_mass_kg']:.3f} kg` overhead mass, `<= 8.5 N` spring wrap-wings, foot-treadle Bowden wipe-web ratchet, `{m14['home_stability_sim']['tip_threshold_n']:.0f} N` tip threshold, and twin rear dresser-edge anti-slide clamps.",
            f"6. **Best Zero-Electronics Standalone Changing Table (`M08`, {m08['home_tier']}):** Purely mechanical wooden table with `{m08['gates']['stowed_min_dim_mm']:.1f} mm <= 760 mm` doorway clearance, `{m08['gates']['overhead_moving_mass_kg']:.3f} kg` overhead mass, `{m08['home_stability_sim']['tip_threshold_n']:.0f} N` tip threshold, Grashof 4-bar pedal bolster, and 16-tooth ratchet belt.",
            f"7. **Best Ultra-Portable IATA Carry-On Automated Option (`M06`, {m06['home_tier']}):** Stows inside `{m06['gates']['stowed_footprint_mm'][0]:.1f} x {m06['gates']['stowed_footprint_mm'][1]:.1f} x {m06['gates']['stowed_footprint_mm'][2]:.1f} mm` (`<= 560 x 360 x 230 mm` IATA carry-on) at **`{m06['gates']['total_mass_kg']:.2f} kg`** (`<= 15 kg` one-hand carry) and deploys `-14 deg` splayed legs with fold-out telescoping Y-stabilizer outriggers (`{m06['gates']['deployed_area_m2']:.2f} m^2`) lifting its MuJoCo tip threshold from `46.9 N` to **`{m06['home_stability_sim']['tip_threshold_n']:.1f} N`** (`{m06['home_stability_sim']['weakest_tip_direction']}`).",
            "",
            "## 7. Verification Command",
            "",
            "```bash",
            "PYTHONPATH=src python3 -m diaper_machines.home_fit --check",
            "```",
            "",
        ]
    )
    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/HOME_FIT.md")
    _check_no_currency(md, "docs/HOME_FIT.md")
    return md


def write_home_fit_artifacts(
    root: Path | None = None,
    *,
    telemetry_path: Path | None = None,
) -> dict[str, Any]:
    """Generate and write ``machines/home-fit-summary.json`` and ``docs/HOME_FIT.md``."""
    base = root or _repo_root()
    summary = build_home_fit_summary(base, telemetry_path=telemetry_path)
    md = render_home_fit_markdown(summary)
    write_json_clean(base / "machines" / "home-fit-summary.json", summary)
    md_path = base / "docs" / "HOME_FIT.md"
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.home_fit",
        description="Generate or verify two-track residential Home-Fit scorecards (zero third-party deps).",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    parser.add_argument("--telemetry", type=Path, default=None, help="Optional home_use_telemetry.json path")
    parser.add_argument("--generate", action="store_true", help="Write machines/home-fit-summary.json and docs/HOME_FIT.md")
    parser.add_argument("--check", action="store_true", help="Verify checked-in home-fit-summary.json and docs/HOME_FIT.md")
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else _repo_root()

    try:
        if args.generate and args.check:
            raise SchemaValidationError("Pass either --generate or --check, not both")
        if args.generate:
            summary = write_home_fit_artifacts(base, telemetry_path=args.telemetry)
            print(json.dumps({"status": "generated", "track_summary": summary["track_summary"]}, indent=2))
            return 0
        if args.check:
            json_path = base / "machines" / "home-fit-summary.json"
            md_path = base / "docs" / "HOME_FIT.md"
            if not json_path.is_file():
                raise SchemaValidationError("Missing machines/home-fit-summary.json")
            if not md_path.is_file():
                raise SchemaValidationError("Missing docs/HOME_FIT.md")
            existing = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
            validate_home_fit_summary(existing, root=base)
            expected_md = render_home_fit_markdown(existing)
            actual_md = md_path.read_text(encoding="utf-8")
            validate_no_host_paths(actual_md, source="docs/HOME_FIT.md")
            _check_no_currency(actual_md, "docs/HOME_FIT.md")
            if actual_md != expected_md:
                raise SchemaValidationError("docs/HOME_FIT.md is out of sync with machines/home-fit-summary.json")
            print(json.dumps({"status": "verified", "track_summary": existing["track_summary"]}, indent=2))
            return 0

        summary = build_home_fit_summary(base, telemetry_path=args.telemetry)
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 0
    except (SchemaValidationError, FileNotFoundError, OSError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
