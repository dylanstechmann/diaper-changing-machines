"""Stdlib-only cross-morphology benchmark generator and validator.

Reads the stdlib-validated per-machine profiles (``machines/<id>/profile.json``)
and subsystem evidence ledgers (``machines/<id>/subsystem-evidence.json``) for
all 14 machines (M01..M14), compares both ``standard_tabbed`` and
``indexed_cassette`` modes alongside two strictly descriptive humanoid reference
rows (*Bare Humanoid* and *Humanoid + M14 Cassette Fixture*), and writes:

- ``machines/benchmark-summary.json``
- ``docs/NON_HUMANOID_BENCHMARK.md``

Zero third-party dependencies are imported so stock ``python3`` can run both
scorecard generation and ``--check`` verification cleanly in CI.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from diaper_machines.benchmark.humanoid_reference import (
    bilateral_arm_mass_kg,
    build_humanoid_failure_mode_matrix,
    get_humanoid_snapshot,
    validate_humanoid_snapshot,
)
from diaper_machines.ledger import (
    EXPECTED_MACHINE_IDS,
    loads_strict_json,
    validate_all_machine_ledgers,
    validate_no_host_paths,
    write_json_clean,
)
from diaper_machines.schemas import (
    REQUIRED_STATUS_BOUNDARY,
    VALID_DIAPER_MODES,
    SchemaValidationError,
    validate_status_boundary,
)

BENCHMARK_SCHEMA = "diaper-changing-machines/non-humanoid-benchmark/1"


def _repo_root() -> Path:
    # src/diaper_machines/benchmark/compare.py -> parents[3] == repo root
    return Path(__file__).resolve().parents[3]


def _footprint_area_m2(dims_mm: list[float]) -> float:
    return round((float(dims_mm[0]) * float(dims_mm[1])) / 1_000_000.0, 3)


def _fmt_dims(dims_mm: list[float]) -> str:
    return f"{dims_mm[0]:.0f}x{dims_mm[1]:.0f}x{dims_mm[2]:.0f}"


def _build_humanoid_reference_rows(m14_profile: dict[str, Any]) -> list[dict[str, Any]]:
    """Construct two strictly analytical, non-coupled humanoid reference rows cited from humanoid-robotics."""
    snap = get_humanoid_snapshot()
    anthro = snap["anthro_01"]
    arm_pair_kg = bilateral_arm_mass_kg()
    m14_std = m14_profile["diaper_mode_metrics"]["standard_tabbed"]
    m14_sim = m14_profile["simulation_summary"]
    m14_dims = _fmt_dims(m14_std["deployed_footprint_mm"])
    m14_mass_kg = float(m14_std["total_estimated_mass_kg"])
    m14_oz_kg = float(m14_std["moving_mass_in_occupant_zone_kg"])
    m14_manual_dof = int(m14_std["manual_dof"])
    m14_gauntlet_note = (
        f"M14 fixture alone passed {m14_sim['gauntlet_passed_runs']}/{m14_sim['gauntlet_total_runs']} "
        f"phantom sizes / {m14_sim['gauntlet_passed_scenarios']}/{m14_sim['gauntlet_total_scenarios']} scenarios"
        if m14_sim["gauntlet_scope"] == "full_gauntlet_3_phantom_sizes"
        else "M14 fixture compile_and_settle_only"
    )
    return [
        {
            "reference_id": "bare_humanoid",
            "code": "REF-H1",
            "display_name": "Bare Humanoid (Analytical Read-Only Reference — Anthro-01 / Pocket Pal Class)",
            "short_name": "Bare Humanoid",
            "reference_only": True,
            "measured_in_this_repo": False,
            "cross_repo_sha_coupled": False,
            "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
            "cited_snapshot_date_utc": snap["snapshot_date_utc"],
            "active_dof_description": (
                f"Anthro-01 class: {anthro['joint_count']} joints / {anthro['dof_count']} DOF / "
                f"{anthro['muscle_actuator_count']} Hill actuators (Pocket Pal: concept only, 0 whole-body sim)"
            ),
            "manual_dof_description": "0 (autonomous/teleoperated)",
            "moving_mass_in_occupant_zone_description": (
                f"~{arm_pair_kg:.2f} kg bilateral arms suspended over pad "
                f"(+ {anthro['total_mass_kg']:.2f} kg bipedal body / {anthro['torso_mass_kg']:.2f} kg torso beside table)"
            ),
            "stowed_footprint_description": "600x450x1700 mm standing envelope (plus separate changing table)",
            "deployed_footprint_description": "900x850x1700 mm standing + reach envelope over separate table",
            "bom_part_count_description": (
                f"Anthro-01 model: {anthro['body_count']} bodies / {anthro['muscle_actuator_count']} muscles / "
                f"{anthro['sensor_count']} sensors (no physical BOM; {anthro['blocking_gate_range']} unresolved)"
            ),
            "peak_simulated_phantom_contact_force_n": None,
            "power_loss_retraction_direction": "uncontrolled_limp_collapse_or_brake_lock_over_pad_no_passive_retraction",
            "washdown_and_cassette_modularity": {
                "tier": "low",
                "removable_wipe_web_cassette": False,
                "seamless_washdown_bed": False,
                "removable_sealed_waste_unit": False,
                "notes": (
                    "No caregiving or wet bio-soil profile exists in humanoid-robotics; exposed multi-DOF "
                    "fingers/tendons and loose individual wipes create severe washdown and sealing challenges."
                ),
            },
            "gauntlet_scope": "descriptive_reference_only",
            "gauntlet_pass_rate": "n/a (not simulated in this repo)",
            "open_hardware_assumptions": {
                "electronics_required": True,
                "fabrication_complexity": "very_high",
                "key_open_hardware_components": [
                    f"Anthro-01 class bipedal architecture ({anthro['total_mass_kg']:.2f} kg, "
                    f"{anthro['battery_pack_wh_range'][0]}-{anthro['battery_pack_wh_range'][1]} Wh pack; analytical reference only)"
                ],
                "unmeasured_hardware_dependencies": [
                    "Closed-loop tactile grasp & slip control on compliant wet wipes/tabs",
                    "Whole-body standing balance without 3.60 m overhead SafetyHarnessRig fall-arrest tether",
                    f"All 4 Anthro-01 protective functions & {anthro['unresolved_blocking_gates']} blocking gates ({anthro['blocking_gate_range']}) unmeasured/unresolved",
                    "Sealed washdown hand coverings compatible with fine manipulation",
                ],
            },
            "notes": (
                "Strictly analytical read-only baseline grounded in humanoid-robotics (Anthro-01 audit + Pocket Pal profile). "
                "Zero cross-repo SHA coupling, zero runtime imports, and zero diaper-changing physics rollouts in this repository."
            ),
        },
        {
            "reference_id": "humanoid_plus_m14_fixture",
            "code": "REF-H2",
            "display_name": "Humanoid + M14 Cassette Fixture (Analytical Read-Only Hybrid Reference)",
            "short_name": "Humanoid + M14 Fixture",
            "reference_only": True,
            "measured_in_this_repo": False,
            "cross_repo_sha_coupled": False,
            "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
            "cited_snapshot_date_utc": snap["snapshot_date_utc"],
            "active_dof_description": (
                f"Same Anthro-01 class ({anthro['dof_count']} DOF / {anthro['muscle_actuator_count']} actuators) + "
                f"M14 passive cradle (0 active / {m14_manual_dof} manual DOF); mirrors M22 passive laundry folding board"
            ),
            "manual_dof_description": f"{m14_manual_dof} passive fixture DOF on M14 (wrap wings, foot treadle wipe-web, slide waste drawer)",
            "moving_mass_in_occupant_zone_description": (
                f"Retains ~{arm_pair_kg:.2f} kg overhead humanoid arms "
                f"(M14 adds {m14_oz_kg:.1f} kg overhead moving mass; {m14_mass_kg:.2f} kg static tabletop cradle)"
            ),
            "stowed_footprint_description": f"Humanoid (600x450x1700 mm) + M14 tabletop cradle ({m14_dims} mm)",
            "deployed_footprint_description": f"Humanoid reach envelope + M14 tabletop cradle ({m14_dims} mm)",
            "bom_part_count_description": f"Anthro-01 class model + {m14_std['bom_part_count']} M14 mechanical fixture solids",
            "peak_simulated_phantom_contact_force_n": None,
            "power_loss_retraction_direction": "m14_cradle_passively_safe_but_humanoid_arms_still_lack_passive_retraction",
            "washdown_and_cassette_modularity": {
                "tier": "medium",
                "removable_wipe_web_cassette": True,
                "seamless_washdown_bed": True,
                "removable_sealed_waste_unit": True,
                "notes": (
                    "Co-designed M14 fixture adds washdown cradle, continuous wipe-web cassette, and sealed waste drawer, "
                    "parallel to Anthro-01 Milestone 22's passive 3-wing laundry folding board, though humanoid arms remain overhead."
                ),
            },
            "gauntlet_scope": "descriptive_reference_only",
            "gauntlet_pass_rate": f"n/a for humanoid ({m14_gauntlet_note})",
            "open_hardware_assumptions": {
                "electronics_required": True,
                "fabrication_complexity": "very_high",
                "key_open_hardware_components": [
                    "Anthro-01 class humanoid reference + M14 zero-electronics tabletop cradle with parallel-jaw handles"
                ],
                "unmeasured_hardware_dependencies": [
                    "Humanoid grasp alignment with M14 22 mm parallel-jaw handles and foot-treadle actuation",
                    "Hardware-certified humanoid safe-torque-off preventing arm collapse over M14 cradle",
                    f"Anthro-01 {anthro['blocking_gate_range']} unresolved & full physical HRI safety proof unmeasured",
                ],
            },
            "notes": (
                "Strictly analytical read-only hybrid reference showing how pairing a humanoid with the co-designed M14 passive "
                "fixture mirrors Anthro-01 Milestone 22's passive folding board, simplifying tab folding and wipe dispensing "
                "while still leaving overhead arm mass and bipedal balance overhead vs. purpose-built non-humanoids."
            ),
        },
    ]


def build_benchmark_summary(root: Path | None = None) -> dict[str, Any]:
    """Compute the complete cross-morphology benchmark dictionary from validated ledgers."""
    base = root or _repo_root()
    bundle = validate_all_machine_ledgers(base)
    profiles = bundle["profiles"]
    evidences = bundle["evidences"]

    machine_rows: list[dict[str, Any]] = []
    total_gauntlet_runs_passed = 0
    total_gauntlet_runs = 0
    total_gauntlet_scenarios_passed = 0
    total_gauntlet_scenarios = 0
    full_gauntlet_ids: list[str] = []
    compile_only_ids: list[str] = []
    zero_electronics_ids: list[str] = []
    zero_overhead_mass_ids: list[str] = []

    for mid in EXPECTED_MACHINE_IDS:
        prof = profiles[mid]
        evid = evidences[mid]
        std = prof["diaper_mode_metrics"]["standard_tabbed"]
        idx = prof["diaper_mode_metrics"]["indexed_cassette"]
        sim = prof["simulation_summary"]
        safety = prof["safety_architecture"]
        hw_assump = prof["open_hardware_assumptions"]

        if not hw_assump["electronics_required"]:
            zero_electronics_ids.append(prof["code"])
        if float(std["moving_mass_in_occupant_zone_kg"]) == 0.0:
            zero_overhead_mass_ids.append(prof["code"])

        if sim["gauntlet_scope"] == "full_gauntlet_3_phantom_sizes":
            full_gauntlet_ids.append(prof["code"])
            total_gauntlet_runs_passed += int(sim["gauntlet_passed_runs"])
            total_gauntlet_runs += int(sim["gauntlet_total_runs"])
            total_gauntlet_scenarios_passed += int(sim["gauntlet_passed_scenarios"])
            total_gauntlet_scenarios += int(sim["gauntlet_total_scenarios"])
            pass_rate_str = (
                f"{sim['gauntlet_passed_runs']}/{sim['gauntlet_total_runs']} phantom sizes "
                f"({sim['gauntlet_passed_scenarios']}/{sim['gauntlet_total_scenarios']} scenarios)"
            )
        else:
            compile_only_ids.append(prof["code"])
            pass_rate_str = "compile_and_settle_only"

        prot_funcs = evid["protective_functions_and_stopping"]["functions"]
        all_hw_unmeasured = all(f["hardware_status"] == "unmeasured" for f in prot_funcs.values())

        def _mode_block(m: dict[str, Any]) -> dict[str, Any]:
            return {
                "cad_validation_status": m["cad_validation_status"],
                "active_dof": m["active_dof"],
                "manual_dof": m["manual_dof"],
                "bom_part_count": m["bom_part_count"],
                "printable_part_count": m["printable_part_count"],
                "stowed_footprint_mm": m["stowed_footprint_mm"],
                "deployed_footprint_mm": m["deployed_footprint_mm"],
                "stowed_footprint_area_m2": _footprint_area_m2(m["stowed_footprint_mm"]),
                "deployed_footprint_area_m2": _footprint_area_m2(m["deployed_footprint_mm"]),
                "total_estimated_mass_kg": m["total_estimated_mass_kg"],
                "moving_mass_kg": m["moving_mass_kg"],
                "moving_mass_in_occupant_zone_kg": m["moving_mass_in_occupant_zone_kg"],
                "min_moving_clearance_mm": m["min_moving_clearance_mm"],
                "min_head_keepout_clearance_mm": m["min_head_keepout_clearance_mm"],
                "min_torso_keepout_clearance_mm": m["min_torso_keepout_clearance_mm"],
            }

        machine_rows.append(
            {
                "machine_id": mid,
                "code": prof["code"],
                "display_name": prof["display_name"],
                "short_name": prof["short_name"],
                "origin_class": prof["origin_class"],
                "archetype": prof["archetype"],
                "archetype_label": prof["archetype_label"],
                "standard_tabbed": _mode_block(std),
                "indexed_cassette": {
                    **_mode_block(idx),
                    "active_dof_delta_vs_standard": int(idx["active_dof"]) - int(std["active_dof"]),
                    "bom_part_delta_vs_standard": int(idx["bom_part_count"]) - int(std["bom_part_count"]),
                },
                "simulation_gauntlet": {
                    "scope": sim["gauntlet_scope"],
                    "mjcf_audit_status": sim["mjcf_audit_status"],
                    "mjcf_motors_off_settle_status": sim["mjcf_motors_off_settle_status"],
                    "mjcf_max_collision_hull_verts": sim["mjcf_max_collision_hull_verts"],
                    "osmesa_keyframe_rendered": sim["osmesa_keyframe_rendered"],
                    "gauntlet_pass_rate": pass_rate_str,
                    "gauntlet_passed_runs": sim["gauntlet_passed_runs"],
                    "gauntlet_total_runs": sim["gauntlet_total_runs"],
                    "gauntlet_passed_scenarios": sim["gauntlet_passed_scenarios"],
                    "gauntlet_total_scenarios": sim["gauntlet_total_scenarios"],
                    "peak_simulated_phantom_contact_force_n": sim["peak_simulated_phantom_contact_force_n"],
                    "peak_simulated_phantom_shear_force_n": sim["peak_simulated_phantom_shear_force_n"],
                    "peak_simulated_bolster_force_n": sim["peak_simulated_bolster_force_n"],
                    "peak_simulated_pinch_opposing_force_n": sim["peak_simulated_pinch_opposing_force_n"],
                    "peak_simulated_intrusion_obstacle_force_n": sim["peak_simulated_intrusion_obstacle_force_n"],
                    "peak_simulated_post_trip_obstacle_force_n": sim["peak_simulated_post_trip_obstacle_force_n"],
                    "min_simulated_head_clearance_mm": sim["min_simulated_head_clearance_mm"],
                    "min_simulated_torso_clearance_mm": sim["min_simulated_torso_clearance_mm"],
                    "power_loss_retraction_direction": safety["power_loss_retraction_direction"],
                    "power_loss_retraction_sim_verified": sim["power_loss_retraction_sim_verified"],
                    "intrusion_fault_sim_verified": sim["intrusion_fault_sim_verified"],
                    "has_magnetic_breakaway": safety["has_magnetic_breakaway"],
                    "magnetic_breakaway_threshold_n": safety["magnetic_breakaway_threshold_n"],
                    "bladder_pressure_cap_kpa": safety["bladder_pressure_cap_kpa"],
                },
                "washdown_and_cassette_modularity": safety["washdown_and_cassette_modularity"],
                "open_hardware_assumptions": hw_assump,
                "protective_hardware_all_unmeasured": all_hw_unmeasured,
            }
        )

    motorized_rows = [r for r in machine_rows if r["standard_tabbed"]["active_dof"] > 0]
    min_motorized_std_dof = min(r["standard_tabbed"]["active_dof"] for r in motorized_rows)
    min_motorized_idx_row = min(motorized_rows, key=lambda r: (r["indexed_cassette"]["active_dof"], r["code"]))
    min_motorized_idx_dof = min_motorized_idx_row["indexed_cassette"]["active_dof"]
    avg_dof_reduction = round(
        sum(abs(r["indexed_cassette"]["active_dof_delta_vs_standard"]) for r in motorized_rows)
        / max(1, len(motorized_rows)),
        2,
    )
    portable_rows = [r for r in machine_rows if r["archetype"] == "portable_clamshell"]
    smallest_portable = min(
        portable_rows,
        key=lambda r: (
            r["standard_tabbed"]["stowed_footprint_mm"][0]
            * r["standard_tabbed"]["stowed_footprint_mm"][1]
            * r["standard_tabbed"]["stowed_footprint_mm"][2]
        ),
    )
    wall_rows = [r for r in machine_rows if r["archetype"] == "wall_mount_foldaway"]
    slimmest_wall_depth = min(r["standard_tabbed"]["stowed_footprint_mm"][1] for r in wall_rows)

    summary = {
        "schema": BENCHMARK_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_cad_and_mujoco_simulation_pending_owner_review",
            "cross_repo_sha_coupled": False,
            "source_ledgers": [f"machines/{mid}/profile.json" for mid in EXPECTED_MACHINE_IDS],
            "evidence_ledgers": [f"machines/{mid}/subsystem-evidence.json" for mid in EXPECTED_MACHINE_IDS],
        },
        "catalog_counts": {
            "total_machines": len(machine_rows),
            "normalized_blender_concepts": sum(
                1 for r in machine_rows if r["origin_class"] == "normalized_blender_concept"
            ),
            "clean_sheet_non_humanoid": sum(
                1 for r in machine_rows if r["origin_class"] == "clean_sheet_non_humanoid"
            ),
            "zero_electronics_machines": len(zero_electronics_ids),
            "full_gauntlet_machines": len(full_gauntlet_ids),
            "compile_and_settle_only_machines": len(compile_only_ids),
            "descriptive_humanoid_references": 2,
            "gauntlet_runs_passed": total_gauntlet_runs_passed,
            "gauntlet_runs_total": total_gauntlet_runs,
            "gauntlet_scenarios_passed": total_gauntlet_scenarios_passed,
            "gauntlet_scenarios_total": total_gauntlet_scenarios,
        },
        "summary_findings": {
            "zero_overhead_moving_mass_machines": zero_overhead_mass_ids,
            "zero_electronics_machines": zero_electronics_ids,
            "full_gauntlet_machines": full_gauntlet_ids,
            "compile_and_settle_only_machines": compile_only_ids,
            "min_motorized_active_dof_standard_tabbed": min_motorized_std_dof,
            "min_motorized_active_dof_indexed_cassette": min_motorized_idx_dof,
            "min_motorized_active_dof_machine": min_motorized_idx_row["code"],
            "mean_motorized_active_dof_saved_by_indexed_cassette": avg_dof_reduction,
            "smallest_stowed_portable_machine": smallest_portable["code"],
            "slimmest_wall_mount_stowed_depth_mm": slimmest_wall_depth,
            "all_hardware_protective_functions_unmeasured": all(
                r["protective_hardware_all_unmeasured"] for r in machine_rows
            ),
        },
        "machines": machine_rows,
        "humanoid_analytical_snapshot": get_humanoid_snapshot(),
        "humanoid_failure_mode_matrix": build_humanoid_failure_mode_matrix(
            m11_mass_kg=float(profiles["m11"]["diaper_mode_metrics"]["standard_tabbed"]["total_estimated_mass_kg"]),
            m14_mass_kg=float(profiles["m14"]["diaper_mode_metrics"]["standard_tabbed"]["total_estimated_mass_kg"]),
        ),
        "humanoid_reference_rows": _build_humanoid_reference_rows(profiles["m14"]),
    }
    validate_no_host_paths(summary, source="benchmark-summary.json")
    return summary


def validate_benchmark_summary(data: dict[str, Any], root: Path | None = None) -> dict[str, Any]:
    """Validate ``machines/benchmark-summary.json`` structure, honesty boundaries, and ledger parity."""
    if not isinstance(data, dict):
        raise SchemaValidationError("benchmark summary must be a JSON object")
    validate_no_host_paths(data, source="benchmark-summary.json")
    if data.get("schema") != BENCHMARK_SCHEMA:
        raise SchemaValidationError(f"benchmark.schema must be {BENCHMARK_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("benchmark.schema_version must be 1")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    prov = data.get("provenance", {})
    if prov.get("cross_repo_sha_coupled") is not False:
        raise SchemaValidationError("benchmark.provenance.cross_repo_sha_coupled must be false")

    machines = data.get("machines")
    if not isinstance(machines, list) or [m.get("machine_id") for m in machines] != list(EXPECTED_MACHINE_IDS):
        raise SchemaValidationError("benchmark.machines must contain all 14 machines m01..m14 in order")

    for row in machines:
        for mode in VALID_DIAPER_MODES:
            if mode not in row or not isinstance(row[mode], dict):
                raise SchemaValidationError(f"{row.get('machine_id')}: missing mode {mode!r}")
        sg = row.get("simulation_gauntlet", {})
        if sg.get("scope") == "compile_and_settle_only":
            if sg.get("peak_simulated_phantom_contact_force_n") is not None:
                raise SchemaValidationError(
                    f"{row.get('machine_id')}: compile_and_settle_only machine cannot report dynamic contact force"
                )
            if sg.get("gauntlet_passed_runs") is not None:
                raise SchemaValidationError(
                    f"{row.get('machine_id')}: compile_and_settle_only machine cannot report gauntlet pass count"
                )

    validate_humanoid_snapshot(data.get("humanoid_analytical_snapshot", {}))
    fm_matrix = data.get("humanoid_failure_mode_matrix")
    if not isinstance(fm_matrix, list) or len(fm_matrix) < 6:
        raise SchemaValidationError("benchmark.humanoid_failure_mode_matrix must contain at least 6 analytical axes")

    refs = data.get("humanoid_reference_rows")
    if not isinstance(refs, list) or len(refs) != 2:
        raise SchemaValidationError("benchmark.humanoid_reference_rows must contain exactly 2 reference rows")
    ref_ids = [r.get("reference_id") for r in refs]
    if ref_ids != ["bare_humanoid", "humanoid_plus_m14_fixture"]:
        raise SchemaValidationError(f"Unexpected humanoid_reference_rows ids: {ref_ids!r}")
    for ref in refs:
        validate_status_boundary(ref.get("status_boundary", {}), require_all=True)
        if ref.get("reference_only") is not True or ref.get("measured_in_this_repo") is not False:
            raise SchemaValidationError(f"{ref.get('reference_id')}: must remain strictly descriptive reference")
        if ref.get("cross_repo_sha_coupled") is not False:
            raise SchemaValidationError(f"{ref.get('reference_id')}: cross_repo_sha_coupled must be false")
        if ref.get("peak_simulated_phantom_contact_force_n") is not None:
            raise SchemaValidationError(
                f"{ref.get('reference_id')}: humanoid reference must keep peak_simulated_phantom_contact_force_n == null"
            )

    if root is not None:
        expected = build_benchmark_summary(root)
        if data != expected:
            raise SchemaValidationError(
                "machines/benchmark-summary.json is out of sync with machines/*/profile.json and subsystem-evidence.json"
            )
    return data


def _short_retract_label(direction: str) -> str:
    mapping = {
        "downward_away_from_occupant": "Downward (gravity + spring)",
        "upward_spring_retract_away_from_occupant": "Upward (spring return)",
        "rear_counterweight_detent_away_from_occupant": "Rear counterweight detent",
        "outward_spring_return_away_from_occupant": "Outward spring return",
        "passive_mechanical_spring_return_zero_motors": "Passive spring (0 motors)",
        "upward_spring_and_gravity_deflate_away_from_occupant": "Upward spring + bladder vent",
        "upward_canopy_gas_strut_and_outward_continuum_relax": "Outward tendon relax + gas strut",
        "uncontrolled_limp_collapse_or_brake_lock_over_pad_no_passive_retraction": "Limp collapse / brake lock over pad",
        "m14_cradle_passively_safe_but_humanoid_arms_still_lack_passive_retraction": "M14 safe; humanoid arms un-retracted",
    }
    return mapping.get(direction, direction.replace("_", " "))


def render_benchmark_markdown(summary: dict[str, Any]) -> str:
    """Render deterministic, honest Markdown scorecard (``docs/NON_HUMANOID_BENCHMARK.md``)."""
    counts = summary["catalog_counts"]
    findings = summary["summary_findings"]
    machines = summary["machines"]
    refs = summary["humanoid_reference_rows"]

    lines: list[str] = [
        "# Non-Humanoid Diaper-Changing Machines — Cross-Morphology Benchmark Scorecard",
        "",
        "> **Honest Status Boundary:** This is a personal hobby and learning project developed with assistance from AI tools. "
        "All CAD geometry, mechanism kinematics, and MuJoCo 4.1.0 physics rollouts below are **agent-run simulation analyses pending owner review**.",
        ">",
        "> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`",
        "> - Every physical protective function (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) remains **`unmeasured`** on real hardware.",
        "> - The two humanoid reference rows (*Bare Humanoid* and *Humanoid + M14 Cassette Fixture*) are **strictly descriptive** (`reference_only: true`, zero cross-repo SHA coupling, zero unmeasured physical claims).",
        "",
        "## 1. Catalog Scope & Summary",
        "",
        f"- **Machines compared:** `{counts['total_machines']}` parametric open-source non-humanoid studies (`{counts['normalized_blender_concepts']}` normalized `M01`–`M10` concepts + `{counts['clean_sheet_non_humanoid']}` clean-sheet `M11`–`M14` architectures) in both `standard_tabbed` and `indexed_cassette` modes, plus `{counts['descriptive_humanoid_references']}` descriptive humanoid reference rows.",
        f"- **Zero overhead moving mass inside occupant zone (`0.00 kg`):** `{', '.join(findings['zero_overhead_moving_mass_machines'])}`.",
        f"- **Zero-electronics purely mechanical designs (`0` motors / `0` controllers):** `{', '.join(findings['zero_electronics_machines'])}`.",
        f"- **Lowest active DOF among motorized architectures:** `{findings['min_motorized_active_dof_indexed_cassette']}` active DOF (`{findings['min_motorized_active_dof_machine']}` in `indexed_cassette` mode; `{findings['min_motorized_active_dof_standard_tabbed']}` active DOF in `standard_tabbed` mode).",
        f"- **Co-designed `indexed_cassette` DOF reduction:** saves an average of `{findings['mean_motorized_active_dof_saved_by_indexed_cassette']:.2f}` active DOF across the 12 motorized machines by replacing articulated tab-gripping fingers with deterministic registration guides and single-axis cam folding.",
        f"- **MuJoCo 4.1.0 dynamic fail-closed gauntlets:** `{counts['full_gauntlet_machines']}/{counts['total_machines']}` machines (`{', '.join(findings['full_gauntlet_machines'])}`) tested across all `3` nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`) × `6` scenarios = **`{counts['gauntlet_runs_passed']}/{counts['gauntlet_runs_total']}` gauntlet runs (`{counts['gauntlet_scenarios_passed']}/{counts['gauntlet_scenarios_total']}` scenarios PASS)**.",
        (
            "- **Catalog-wide MuJoCo gauntlet coverage:** `0` machines remain `compile_and_settle_only`; every single architecture `M01`–`M14` has passed multi-baseline, multi-axis perturbation, mid-cycle power-loss retraction, and workspace-intrusion fault verification in simulation (while all physical hardware protective functions remain explicitly `unmeasured`)."
            if counts["compile_and_settle_only_machines"] == 0
            else f"- **Compile + motors-off settle only (not yet run through dynamic gauntlets):** `{counts['compile_and_settle_only_machines']}` machines (`{', '.join(findings['compile_and_settle_only_machines'])}`) are verified for CadQuery B-Rep CAD, MuJoCo compilation (`<= 64`-vertex convex hulls), static/physical audit, and `motors_off` passive settling; their dynamic contact force and gauntlet columns are honestly recorded as `compile_and_settle_only` (`null` in JSON)."
        ),
        "",
        "## 2. Master Cross-Morphology Comparison (M01–M14 + Descriptive Humanoid References)",
        "",
        "Columns report exact volumetric CadQuery B-Rep geometry and verified MuJoCo 4.1.0 simulation metrics (machine-readable source: [`machines/benchmark-summary.json`](../machines/benchmark-summary.json) and per-machine [`machines/<id>/profile.json`](../machines/m11/profile.json)).",
        "",
        "| ID | Architecture | Active / Manual DOF (`std` -> `idx`) | Moving Mass in Occupant Zone (kg) | Stowed -> Deployed Footprint (mm) | BOM Parts (`std` / `idx`) | Peak Sim Contact: Effector / Bolster / Intrusion (N) | Power-Loss Retraction | Washdown / Cassette Modularity | Fail-Closed Gauntlet Pass Rate | Open Hardware & Electronics |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]

    for r in machines:
        std = r["standard_tabbed"]
        idx = r["indexed_cassette"]
        sg = r["simulation_gauntlet"]
        wash = r["washdown_and_cassette_modularity"]
        hwa = r["open_hardware_assumptions"]

        dof_cell = f"{std['active_dof']} -> {idx['active_dof']} active / {std['manual_dof']} manual"
        oz_mass = f"{std['moving_mass_in_occupant_zone_kg']:.3f}"
        stowed_s = _fmt_dims(std["stowed_footprint_mm"])
        dep_s = _fmt_dims(std["deployed_footprint_mm"])
        fp_cell = stowed_s if stowed_s == dep_s else f"{stowed_s} -> {dep_s}"
        parts_cell = f"{std['bom_part_count']} / {idx['bom_part_count']}"
        force_cell = (
            f"{sg['peak_simulated_phantom_contact_force_n']:.2f} / "
            f"{sg['peak_simulated_bolster_force_n']:.2f} / "
            f"{sg['peak_simulated_intrusion_obstacle_force_n']:.2f}"
            if sg["peak_simulated_phantom_contact_force_n"] is not None
            else "n/a (`compile_and_settle_only`)"
        )
        retract_cell = _short_retract_label(sg["power_loss_retraction_direction"])
        if sg["power_loss_retraction_sim_verified"] is True:
            retract_cell += " (sim verified)"
        wash_cell = f"{wash['tier'].title()} ({'cassette' if wash['removable_wipe_web_cassette'] else 'fixed'})"
        gauntlet_cell = sg["gauntlet_pass_rate"]
        hw_cell = (
            f"{'0-electronics' if not hwa['electronics_required'] else 'Powered'} / "
            f"{hwa['fabrication_complexity'].replace('_', ' ')} complexity"
        )
        lines.append(
            f"| **{r['code']}** | {r['short_name']} ({r['archetype_label']}) | {dof_cell} | {oz_mass} | {fp_cell} | "
            f"{parts_cell} | {force_cell} | {retract_cell} | {wash_cell} | {gauntlet_cell} | {hw_cell} |"
        )

    for ref in refs:
        wash = ref["washdown_and_cassette_modularity"]
        hwa = ref["open_hardware_assumptions"]
        lines.append(
            f"| **{ref['code']}** | *{ref['short_name']}* (Descriptive Ref) | {ref['active_dof_description']} | "
            f"{ref['moving_mass_in_occupant_zone_description']} | {ref['stowed_footprint_description']} | "
            f"{ref['bom_part_count_description']} | n/a (descriptive) | "
            f"{_short_retract_label(ref['power_loss_retraction_direction'])} | "
            f"{wash['tier'].title()} | {ref['gauntlet_pass_rate']} | "
            f"Powered / {hwa['fabrication_complexity'].replace('_', ' ')} complexity |"
        )

    lines.extend(
        [
            "",
            "## 3. Dual Diaper Mode Trade-Space (`standard_tabbed` vs. `indexed_cassette`)",
            "",
            "Every machine `M01`–`M14` is parametrically validated in CadQuery across both off-the-shelf tabbed diapers (`standard_tabbed`) and pre-clipped alignment-wing cartridges (`indexed_cassette`).",
            "",
            "| ID | `standard_tabbed` Active DOF | `indexed_cassette` Active DOF | Active DOF Delta | `standard_tabbed` BOM Parts | `indexed_cassette` BOM Parts | Total Mass `std` (kg) | Printable Parts (`std`) | CAD Status (Both Modes) |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---|",
        ]
    )

    for r in machines:
        std = r["standard_tabbed"]
        idx = r["indexed_cassette"]
        delta = idx["active_dof_delta_vs_standard"]
        delta_s = f"{delta:+d}" if delta != 0 else "0"
        both_ok = std["cad_validation_status"] == "pass" and idx["cad_validation_status"] == "pass"
        lines.append(
            f"| **{r['code']}** | {std['active_dof']} | {idx['active_dof']} | {delta_s} | "
            f"{std['bom_part_count']} | {idx['bom_part_count']} | {std['total_estimated_mass_kg']:.2f} | "
            f"{std['printable_part_count']} | {'PASS / PASS' if both_ok else 'FAIL'} |"
        )

    lines.extend(
        [
            "",
            "## 4. MuJoCo 4.1.0 Fail-Closed Gauntlet & Audit Breakdown",
            "",
            "All 14 machines compile into `<= 64`-vertex convex collision hulls (`group=\"3\"`) separated from zero-mass visual meshes (`group=\"2\"`), pass static/physical MJCF audits, and settle NaN-free under true zero-gain `motors_off`. "
            + (
                f"All {counts['full_gauntlet_machines']}/{counts['total_machines']} machines additionally run 6 mandatory scenarios (`motors_off`, `powered_hold`, `nominal_cycle`, multi-axis `perturbed_cycle` with `±15 mm` / `±10°` / leg-wiggle / `±25%` diaper variation, `fault_mid_cycle_power_loss`, and `fault_workspace_intrusion`) across all 3 nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`)."
                if counts["full_gauntlet_machines"] == counts["total_machines"]
                else f"The {counts['full_gauntlet_machines']} gauntleted machines additionally run 6 mandatory scenarios (`motors_off`, `powered_hold`, `nominal_cycle`, multi-axis `perturbed_cycle` with `±15 mm` / `±10°` / leg-wiggle / `±25%` diaper variation, `fault_mid_cycle_power_loss`, and `fault_workspace_intrusion`) across all 3 nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`)."
            ),
            "",
            "| ID | Sim Scope | Max Hull Verts | MJCF Audit / Settle | Peak Effector / Bolster (N) | Peak Intrusion / Post-Trip (N) | Peak Pinch Opposing (N) | Min Head / Torso Clearance (mm) | Power-Loss Retract | Intrusion Breakaway / Force Cap |",
            "|---|---|---:|---|---|---|---|---|---|---|",
        ]
    )

    for r in machines:
        sg = r["simulation_gauntlet"]
        if sg["scope"] == "full_gauntlet_3_phantom_sizes":
            eff_s = f"{sg['peak_simulated_phantom_contact_force_n']:.2f} / {sg['peak_simulated_bolster_force_n']:.2f}"
            sh_s = f"{sg['peak_simulated_intrusion_obstacle_force_n']:.2f} / {sg['peak_simulated_post_trip_obstacle_force_n']:.2f}"
            pinch_s = f"{sg['peak_simulated_pinch_opposing_force_n']:.2f}"
            clr_s = f"{sg['min_simulated_head_clearance_mm']:.1f} / {sg['min_simulated_torso_clearance_mm']:.1f}"
            pl_s = "PASS (retracted away)" if sg["power_loss_retraction_sim_verified"] else "FAIL"
            if sg["has_magnetic_breakaway"]:
                intr_s = f"PASS (breakaway <= {sg['magnetic_breakaway_threshold_n']:.0f} N)"
            elif sg["bladder_pressure_cap_kpa"] is not None:
                intr_s = f"PASS (<= {sg['bladder_pressure_cap_kpa']:.1f} kPa cap)"
            else:
                intr_s = "PASS (passive force cap)"
            scope_s = f"Full ({sg['gauntlet_passed_runs']}/{sg['gauntlet_total_runs']} sizes)"
        else:
            eff_s = "n/a"
            sh_s = "n/a"
            pinch_s = "n/a"
            clr_s = "n/a (CAD verified)"
            pl_s = "Not run (`compile_and_settle_only`)"
            intr_s = "Not run (`compile_and_settle_only`)"
            scope_s = "`compile_and_settle_only`"

        lines.append(
            f"| **{r['code']}** | {scope_s} | {sg['mjcf_max_collision_hull_verts']} | "
            f"{sg['mjcf_audit_status'].upper()} / {sg['mjcf_motors_off_settle_status'].upper()} | "
            f"{eff_s} | {sh_s} | {pinch_s} | {clr_s} | {pl_s} | {intr_s} |"
        )

    by_id = {r["machine_id"]: r for r in machines}
    m01_oz = float(by_id["m01"]["standard_tabbed"]["moving_mass_in_occupant_zone_kg"])
    m14_parts = int(by_id["m14"]["standard_tabbed"]["bom_part_count"])
    m14_mass = float(by_id["m14"]["standard_tabbed"]["total_estimated_mass_kg"])
    m13_std_dof = int(by_id["m13"]["standard_tabbed"]["active_dof"])
    m13_idx_dof = int(by_id["m13"]["indexed_cassette"]["active_dof"])
    zero_oz_str = ", ".join(f"`{c}`" for c in findings["zero_overhead_moving_mass_machines"])

    lines.extend(
        [
            "",
            "## 5. Why Purpose-Built Non-Humanoids Diverge from Humanoid Baselines",
            "",
            f"1. **Eliminating Overhead Moving Mass ({zero_oz_str} -> `0.00 kg`):** Placing active mechanics strictly below the changing deck (`M11`) or eliminating powered actuators altogether (`M08`, `M14`) removes the overhead arm-drop hazard inherent to standing humanoids (`REF-H1`, `REF-H2`) and conventional overhead gantries (`M01`, `{m01_oz:.2f} kg` overhead moving mass).",
            f"2. **Passive Gravity & Spring Retraction on Power Loss:** Purpose-built kinematics bake safe retraction into geometry — `M11` drops downward away from the cradle, `M13` swings back to a rear counterweight detent (`{m13_idx_dof}–{m13_std_dof}` active DOF), `M12` vents its `< 5 kPa` pneumatic bladders and lifts a `< 150 g` base-driven head, and `M05`/`M09` balance canopies via gas struts — whereas a general-purpose humanoid loses standing balance or relies on active motor brakes.",
            "3. **Continuous Wipe-Web Cassette vs. Loose-Wipe Dexterity:** Replacing 44-DOF finger grasping of individual wet wipes with a removable one-way ratcheted wipe-web roller cassette eliminates soiled-wipe handling and reduces active DOF to `0–5` across almost the entire non-humanoid catalog.",
            f"4. **What *Humanoid + M14 Fixture* (`REF-H2`) Shows:** Co-designing a zero-electronics tabletop cradle (`M14`, `{m14_parts}` solids, `{m14_mass:.2f} kg`, spring-capped `<= 8.5 N` wrap-wings) directly mirrors the passive 3-wing folding board needed for `Anthro-01`'s Milestone 22 dry cloth folding — yet once the passive fixture exists, a human caregiver can operate `M14` directly with zero motors, zero balance failure modes, and zero overhead robotic mass.",
            "5. **Strict Hardware Honesty:** Passing B-Rep clearance sweeps and MuJoCo 4.1.0 fail-closed gauntlets only establishes *simulation-level geometric and dynamical plausibility*. Every machine's `machines/<id>/subsystem-evidence.json` keeps all six protective functions (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) explicitly marked `hardware_status: \"unmeasured\"` pending physical bench instrumentation and owner review.",
            "",
            "### 5b. Analytical Humanoid Architecture & Failure-Mode Comparison (Read-Only Snapshot)",
            "",
            f"> **Read-Only Provenance ({summary['humanoid_analytical_snapshot']['snapshot_date_utc']}):** {summary['humanoid_analytical_snapshot']['provenance_note']}",
            "",
            f"- **Anthro-01 Milestone 22 Textile-Folding Lesson:** {summary['humanoid_analytical_snapshot']['anthro_01']['textile_folding_lesson']}",
            "- **Residential Suitability Scorecard:** See [`docs/HOME_FIT.md`](HOME_FIT.md) and [`machines/home-fit-summary.json`](../machines/home-fit-summary.json) for side-by-side Track 1 (Automated Hands-Free Home) vs. Track 2 (Zero-Electronics Home Aids) doorway, lift-mass, power, washdown, and floating-base MuJoCo tip/slide stability metrics.",
            "",
            "| Engineering Axis | Track 1: Automated Home Non-Humanoids | Track 2: Zero-Electronics Home Aids | Bare Humanoid (`REF-H1`, Read-Only) | Humanoid + M14 Fixture (`REF-H2`, Read-Only) |",
            "|---|---|---|---|---|",
        ]
    )
    for ax in summary["humanoid_failure_mode_matrix"]:
        lines.append(
            f"| **{ax['axis']}** | {ax['automated_home_track']} | {ax['zero_electronics_home_track']} | "
            f"{ax['humanoid_bare_ref']} | {ax['humanoid_plus_m14_ref']} |"
        )
    lines.extend(
        [
            "",
            "## 6. Reproduction & Stdlib Verification Commands",
            "",
            "```bash",
            "# Validate all 14 machine profiles, evidence ledgers, sub-BOMs, Home-Fit & benchmark parity (zero external deps):",
            "PYTHONPATH=src python3 -m diaper_machines.ledger --check",
            "PYTHONPATH=src python3 -m diaper_machines.sub_bom --check",
            "PYTHONPATH=src python3 -m diaper_machines.home_fit --check",
            "PYTHONPATH=src python3 -m diaper_machines.benchmark.compare --check",
            "python3 -m unittest discover -s tests/unit -v",
            "",
            "# Or via the unified CLI:",
            "uv run --extra cad --extra geom diaper-cad benchmark --check",
            "```",
            "",
        ]
    )

    md = "\n".join(lines)
    validate_no_host_paths(md, source="docs/NON_HUMANOID_BENCHMARK.md")
    return md


def write_benchmark_artifacts(root: Path | None = None) -> dict[str, Any]:
    """Generate and write ``machines/benchmark-summary.json`` and ``docs/NON_HUMANOID_BENCHMARK.md``."""
    base = root or _repo_root()
    summary = build_benchmark_summary(base)
    md = render_benchmark_markdown(summary)

    json_path = base / "machines" / "benchmark-summary.json"
    md_path = base / "docs" / "NON_HUMANOID_BENCHMARK.md"

    write_json_clean(json_path, summary)
    md_path.parent.mkdir(parents=True, exist_ok=True)
    md_path.write_text(md, encoding="utf-8")
    return summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.benchmark.compare",
        description="Validate machine ledgers and build/check cross-morphology non-humanoid benchmark scorecards.",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    parser.add_argument(
        "--write",
        action="store_true",
        help="Write machines/benchmark-summary.json and docs/NON_HUMANOID_BENCHMARK.md",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Validate all 14 ledgers and verify checked-in benchmark-summary.json & Markdown match",
    )
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else _repo_root()

    try:
        if args.write and args.check:
            raise SchemaValidationError("Pass either --write or --check, not both")
        if args.write:
            summary = write_benchmark_artifacts(base)
            print(json.dumps({"status": "written", "catalog_counts": summary["catalog_counts"]}, indent=2))
            return 0

        if args.check:
            json_path = base / "machines" / "benchmark-summary.json"
            md_path = base / "docs" / "NON_HUMANOID_BENCHMARK.md"
            if not json_path.is_file():
                raise SchemaValidationError("Missing machines/benchmark-summary.json")
            if not md_path.is_file():
                raise SchemaValidationError("Missing docs/NON_HUMANOID_BENCHMARK.md")
            existing = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/benchmark-summary.json")
            validate_benchmark_summary(existing, root=base)
            expected_md = render_benchmark_markdown(existing)
            actual_md = md_path.read_text(encoding="utf-8")
            validate_no_host_paths(actual_md, source="docs/NON_HUMANOID_BENCHMARK.md")
            if actual_md != expected_md:
                raise SchemaValidationError(
                    "docs/NON_HUMANOID_BENCHMARK.md is out of sync with machines/benchmark-summary.json"
                )
            print(json.dumps({"status": "verified", "catalog_counts": existing["catalog_counts"]}, indent=2))
            return 0

        summary = build_benchmark_summary(base)
        print(json.dumps(summary, indent=2, allow_nan=False))
        return 0
    except (SchemaValidationError, FileNotFoundError, OSError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
