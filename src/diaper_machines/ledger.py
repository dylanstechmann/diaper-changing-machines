"""Stdlib-only schema validators and builders for per-machine profiles
(``machines/<id>/profile.json``) and honest subsystem evidence ledgers
(``machines/<id>/subsystem-evidence.json``).

This module intentionally uses ZERO third-party imports so stock ``python3``
can validate all 14 machine profiles, evidence ledgers, host-path hygiene,
and simulation-vs-hardware boundaries directly in CI or local shells.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path
from typing import Any

from .schemas import (
    REQUIRED_STATUS_BOUNDARY,
    VALID_DIAPER_MODES,
    VALID_PHANTOM_PROFILES,
    SchemaValidationError,
    validate_status_boundary,
)

PROFILE_SCHEMA = "diaper-changing-machines/machine-profile/1"
EVIDENCE_SCHEMA = "diaper-changing-machines/subsystem-evidence/1"

EXPECTED_MACHINE_IDS: tuple[str, ...] = tuple(f"m{idx:02d}" for idx in range(1, 15))
GAUNTLET_MACHINE_IDS: frozenset[str] = frozenset(EXPECTED_MACHINE_IDS)
COMPILE_AND_SETTLE_ONLY_MACHINE_IDS: frozenset[str] = frozenset()

REQUIRED_SUBSYSTEM_CATEGORIES: tuple[str, ...] = (
    "structure_and_bed",
    "actuation_and_kinematics",
    "wipe_wash_dry",
    "diaper_and_waste",
    "sensing_and_interlocks",
)

REQUIRED_PROTECTIVE_FUNCTIONS: tuple[str, ...] = (
    "pinch_force_limit",
    "power_loss_retraction",
    "e_stop_latency",
    "scald_pressure_cutoff",
    "uv_shutter_interlock",
    "sanitization_barrier",
)

ALLOWED_GAUNTLET_SCOPES = frozenset(
    ("full_gauntlet_3_phantom_sizes", "compile_and_settle_only")
)
ALLOWED_ORIGIN_CLASSES = frozenset(
    ("normalized_blender_concept", "clean_sheet_non_humanoid")
)
ALLOWED_MODULARITY_TIERS = frozenset(("high", "medium", "low"))
ALLOWED_FABRICATION_COMPLEXITIES = frozenset(("low", "medium", "high", "very_high"))
ALLOWED_HARDWARE_STATUSES = frozenset(("unmeasured", "bench_measured", "failed"))
ALLOWED_SIM_CHECK_STATUSES = frozenset(
    (
        "simulated_pass",
        "cad_kinematic_only",
        "compile_and_settle_only",
        "not_simulated",
        "not_applicable",
    )
)
ALLOWED_SUBSYSTEM_SIM_STATUSES = frozenset(
    (
        "verified_in_cad_and_mujoco",
        "verified_in_cad_and_mjcf_settle",
        "verified_in_cad_only",
        "not_simulated",
    )
)
ALLOWED_HARDWARE_SOURCE_TYPES = frozenset(
    ("none", "dedicated_safety_bench_test", "certified_safety_test_stand")
)
FORBIDDEN_HARDWARE_SOURCE_TYPES = frozenset(
    (
        "simulation_only",
        "mujoco",
        "cad_only",
        "ordinary_task_benchmark",
        "benchmark",
    )
)
ALLOWED_REVIEWER_STATUSES = frozenset(
    ("pending_owner_review", "reviewed_preliminary", "approved_bench_evidence", "rejected")
)

# Rejects absolute Linux/macOS/Windows host paths (both backslash and forward-slash), UNC paths, and file:// URIs in committed files.
FORBIDDEN_PATH_RE = re.compile(
    r"(?:"
    r"(?<![A-Za-z0-9._-])/(?:workspace|home|Users|root|tmp|var|etc|opt|mnt|media|private/var|private/tmp)/"
    r"|(?<![A-Za-z0-9_])[A-Za-z]:(?:\\\\[^\s\"'`<>]+|\\(?![nrt\"'])[^\s\"'`<>]+|/[A-Za-z0-9_.-][^\s\"'`<>]*)"
    r"|file://[^\s\"'`<>]+"
    r"|\\\\[A-Za-z0-9_.-]+\\[A-Za-z0-9_.-]+"
    r")"
)


def loads_strict_json(raw_text: str, *, source: str = "<json>") -> Any:
    """Parse JSON while rejecting duplicate object keys and NaN/Infinity constants."""

    def _no_duplicate_keys(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
        obj: dict[str, Any] = {}
        for key, value in pairs:
            if key in obj:
                raise SchemaValidationError(f"{source}: duplicate JSON key {key!r}")
            obj[key] = value
        return obj

    def _reject_constant(token: str) -> Any:
        raise SchemaValidationError(f"{source}: non-finite JSON constant {token!r}")

    try:
        return json.loads(
            raw_text,
            object_pairs_hook=_no_duplicate_keys,
            parse_constant=_reject_constant,
        )
    except json.JSONDecodeError as exc:
        raise SchemaValidationError(f"{source}: invalid JSON: {exc}") from exc


def find_host_path_leaks(obj: Any, *, prefix: str = "$") -> list[str]:
    """Recursively scan a string or parsed JSON structure for absolute/host path leaks."""
    leaks: list[str] = []
    if isinstance(obj, str):
        for match in FORBIDDEN_PATH_RE.finditer(obj):
            leaks.append(f"{prefix}: matched {match.group(0)!r}")
    elif isinstance(obj, dict):
        for key, value in obj.items():
            key_str = str(key)
            for match in FORBIDDEN_PATH_RE.finditer(key_str):
                leaks.append(f"{prefix}.{key_str} (key): matched {match.group(0)!r}")
            leaks.extend(find_host_path_leaks(value, prefix=f"{prefix}.{key_str}"))
    elif isinstance(obj, (list, tuple)):
        for idx, item in enumerate(obj):
            leaks.extend(find_host_path_leaks(item, prefix=f"{prefix}[{idx}]"))
    return leaks


# Rejects currency/pricing tokens so hobby studies stay free of speculative BOM prices.
FORBIDDEN_CURRENCY_RE = re.compile(r"(\$[0-9]|\bUSD\b|\bEUR\b|\bGBP\b)", re.IGNORECASE)


def find_currency_leaks(obj: Any, *, prefix: str = "$") -> list[str]:
    """Recursively scan a string or parsed JSON structure for forbidden currency/pricing tokens."""
    leaks: list[str] = []
    if isinstance(obj, str):
        for match in FORBIDDEN_CURRENCY_RE.finditer(obj):
            leaks.append(f"{prefix}: matched {match.group(0)!r}")
    elif isinstance(obj, dict):
        for key, value in obj.items():
            leaks.extend(find_currency_leaks(value, prefix=f"{prefix}.{key}"))
    elif isinstance(obj, (list, tuple)):
        for idx, item in enumerate(obj):
            leaks.extend(find_currency_leaks(item, prefix=f"{prefix}[{idx}]"))
    return leaks


def validate_no_currency(obj: Any, source: str = "<input>") -> None:
    """Raise ``SchemaValidationError`` if any currency/pricing token is detected."""
    leaks = find_currency_leaks(obj, prefix=source)
    if leaks:
        sample = "; ".join(leaks[:5])
        raise SchemaValidationError(f"{source}: forbidden currency/pricing string ({sample})")


def validate_no_host_paths(obj: Any, *, source: str = "<input>") -> None:
    """Raise ``SchemaValidationError`` if any absolute/host path leak is detected."""
    leaks = find_host_path_leaks(obj, prefix=source)
    if leaks:
        sample = "; ".join(leaks[:5])
        raise SchemaValidationError(f"Host path leak detected in {source}: {sample}")


def _require_non_empty_str(value: Any, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise SchemaValidationError(f"{name} must be a non-empty string")
    return value


def _require_bool(value: Any, name: str) -> bool:
    if not isinstance(value, bool):
        raise SchemaValidationError(f"{name} must be a boolean, got {type(value).__name__}")
    return value


def _require_int(value: Any, name: str, *, minimum: int = 0) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise SchemaValidationError(f"{name} must be an integer >= {minimum}, got {value!r}")
    return value


def _require_finite_number(
    value: Any,
    name: str,
    *,
    minimum: float | None = None,
    allow_none: bool = False,
) -> float | None:
    if value is None:
        if allow_none:
            return None
        raise SchemaValidationError(f"{name} must be a finite number, got null")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SchemaValidationError(f"{name} must be a finite number, got {type(value).__name__}")
    num = float(value)
    if not math.isfinite(num):
        raise SchemaValidationError(f"{name} must be finite, got {value!r}")
    if minimum is not None and num < minimum:
        raise SchemaValidationError(f"{name} must be >= {minimum}, got {num}")
    return num


def _require_dims3(value: Any, name: str) -> list[float]:
    if not isinstance(value, list) or len(value) != 3:
        raise SchemaValidationError(f"{name} must be a 3-element [x, y, z] list")
    out: list[float] = []
    for idx, item in enumerate(value):
        val = _require_finite_number(item, f"{name}[{idx}]", minimum=0.001)
        assert val is not None
        out.append(val)
    return out


def _require_relative_repo_path(value: Any, name: str) -> str:
    text = _require_non_empty_str(value, name)
    if text.startswith("/") or "\\" in text or ".." in text.split("/"):
        raise SchemaValidationError(f"{name} must be a clean relative POSIX repo path, got {text!r}")
    validate_no_host_paths(text, source=name)
    return text


def validate_machine_profile(
    data: dict[str, Any],
    *,
    expected_machine_id: str | None = None,
) -> dict[str, Any]:
    """Strictly validate a ``machines/<id>/profile.json`` document."""
    if not isinstance(data, dict):
        raise SchemaValidationError("machine profile must be a JSON object")
    validate_no_host_paths(data, source="profile.json")

    if data.get("schema") != PROFILE_SCHEMA:
        raise SchemaValidationError(f"profile.schema must be {PROFILE_SCHEMA!r}, got {data.get('schema')!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("profile.schema_version must be 1")

    mid = _require_non_empty_str(data.get("machine_id"), "profile.machine_id")
    if mid not in EXPECTED_MACHINE_IDS:
        raise SchemaValidationError(f"profile.machine_id {mid!r} is not in M01..M14")
    if expected_machine_id is not None and mid != expected_machine_id:
        raise SchemaValidationError(
            f"profile.machine_id {mid!r} does not match expected {expected_machine_id!r}"
        )
    if data.get("code") != mid.upper():
        raise SchemaValidationError(f"profile.code must be {mid.upper()!r}, got {data.get('code')!r}")

    _require_non_empty_str(data.get("display_name"), "profile.display_name")
    _require_non_empty_str(data.get("short_name"), "profile.short_name")
    if data.get("origin_class") not in ALLOWED_ORIGIN_CLASSES:
        raise SchemaValidationError(f"profile.origin_class invalid: {data.get('origin_class')!r}")
    _require_non_empty_str(data.get("archetype"), "profile.archetype")
    _require_non_empty_str(data.get("archetype_label"), "profile.archetype_label")
    _require_non_empty_str(data.get("summary"), "profile.summary")

    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    # Provenance block
    prov = data.get("provenance")
    if not isinstance(prov, dict):
        raise SchemaValidationError("profile.provenance must be an object")
    _require_non_empty_str(prov.get("project_framing"), "profile.provenance.project_framing")
    _require_non_empty_str(prov.get("analysis_origin"), "profile.provenance.analysis_origin")
    for key in ("source_config", "source_builder", "source_readme", "evidence_ledger"):
        _require_relative_repo_path(prov.get(key), f"profile.provenance.{key}")
    toolchain = prov.get("open_source_toolchain")
    if not isinstance(toolchain, list) or not toolchain or not all(isinstance(x, str) and x.strip() for x in toolchain):
        raise SchemaValidationError("profile.provenance.open_source_toolchain must be a non-empty list of strings")

    # Diaper modes
    supported_modes = data.get("supported_diaper_modes")
    if supported_modes != list(VALID_DIAPER_MODES):
        raise SchemaValidationError(
            f"profile.supported_diaper_modes must be {list(VALID_DIAPER_MODES)!r}, got {supported_modes!r}"
        )
    mode_metrics = data.get("diaper_mode_metrics")
    if not isinstance(mode_metrics, dict):
        raise SchemaValidationError("profile.diaper_mode_metrics must be an object")
    for mode in VALID_DIAPER_MODES:
        mm = mode_metrics.get(mode)
        if not isinstance(mm, dict):
            raise SchemaValidationError(f"profile.diaper_mode_metrics.{mode} must be an object")
        if mm.get("cad_validation_status") not in ("pass", "fail"):
            raise SchemaValidationError(f"profile.diaper_mode_metrics.{mode}.cad_validation_status invalid")
        _require_int(mm.get("active_dof"), f"{mode}.active_dof", minimum=0)
        _require_int(mm.get("manual_dof"), f"{mode}.manual_dof", minimum=0)
        _require_int(mm.get("joint_count"), f"{mode}.joint_count", minimum=0)
        _require_int(mm.get("actuator_count"), f"{mode}.actuator_count", minimum=0)
        _require_int(mm.get("bom_part_count"), f"{mode}.bom_part_count", minimum=1)
        _require_int(mm.get("printable_part_count"), f"{mode}.printable_part_count", minimum=0)
        _require_int(mm.get("connectivity_components"), f"{mode}.connectivity_components", minimum=1)
        _require_int(mm.get("floor_clip_count"), f"{mode}.floor_clip_count", minimum=0)
        _require_dims3(mm.get("stowed_footprint_mm"), f"{mode}.stowed_footprint_mm")
        _require_dims3(mm.get("deployed_footprint_mm"), f"{mode}.deployed_footprint_mm")
        _require_finite_number(mm.get("total_estimated_mass_kg"), f"{mode}.total_estimated_mass_kg", minimum=0.01)
        _require_finite_number(mm.get("moving_mass_kg"), f"{mode}.moving_mass_kg", minimum=0.0)
        _require_finite_number(
            mm.get("moving_mass_in_occupant_zone_kg"),
            f"{mode}.moving_mass_in_occupant_zone_kg",
            minimum=0.0,
        )
        _require_finite_number(mm.get("min_moving_clearance_mm"), f"{mode}.min_moving_clearance_mm", allow_none=True)
        _require_finite_number(
            mm.get("min_head_keepout_clearance_mm"), f"{mode}.min_head_keepout_clearance_mm", allow_none=True
        )
        _require_finite_number(
            mm.get("min_torso_keepout_clearance_mm"), f"{mode}.min_torso_keepout_clearance_mm", allow_none=True
        )

    # Safety architecture
    safety = data.get("safety_architecture")
    if not isinstance(safety, dict):
        raise SchemaValidationError("profile.safety_architecture must be an object")
    _require_non_empty_str(safety.get("power_loss_retraction_direction"), "safety.power_loss_retraction_direction")
    retract_jnts = safety.get("power_loss_retract_joints")
    if not isinstance(retract_jnts, list):
        raise SchemaValidationError("safety.power_loss_retract_joints must be a list")
    for idx, item in enumerate(retract_jnts):
        if (
            not isinstance(item, list)
            or len(item) != 2
            or not isinstance(item[0], str)
            or item[1] not in (-1, 1)
        ):
            raise SchemaValidationError(f"safety.power_loss_retract_joints[{idx}] must be [joint_name, +1|-1]")
    has_bw = _require_bool(safety.get("has_magnetic_breakaway"), "safety.has_magnetic_breakaway")
    bw_n = _require_finite_number(
        safety.get("magnetic_breakaway_threshold_n"),
        "safety.magnetic_breakaway_threshold_n",
        minimum=0.1,
        allow_none=not has_bw,
    )
    if not has_bw and bw_n is not None:
        raise SchemaValidationError("magnetic_breakaway_threshold_n must be null when has_magnetic_breakaway is false")
    _require_finite_number(
        safety.get("bladder_pressure_cap_kpa"),
        "safety.bladder_pressure_cap_kpa",
        minimum=0.1,
        allow_none=True,
    )
    _require_bool(safety.get("has_spatial_tendons"), "safety.has_spatial_tendons")
    psf = safety.get("passive_safety_features")
    if not isinstance(psf, list) or not psf or not all(isinstance(x, str) and x.strip() for x in psf):
        raise SchemaValidationError("safety.passive_safety_features must be a non-empty list of strings")

    wash = safety.get("washdown_and_cassette_modularity")
    if not isinstance(wash, dict):
        raise SchemaValidationError("safety.washdown_and_cassette_modularity must be an object")
    if wash.get("tier") not in ALLOWED_MODULARITY_TIERS:
        raise SchemaValidationError(f"washdown tier invalid: {wash.get('tier')!r}")
    _require_bool(wash.get("removable_wipe_web_cassette"), "washdown.removable_wipe_web_cassette")
    _require_bool(wash.get("seamless_washdown_bed"), "washdown.seamless_washdown_bed")
    _require_bool(wash.get("removable_sealed_waste_unit"), "washdown.removable_sealed_waste_unit")
    _require_non_empty_str(wash.get("notes"), "washdown.notes")

    # Open hardware assumptions
    hw_assump = data.get("open_hardware_assumptions")
    if not isinstance(hw_assump, dict):
        raise SchemaValidationError("profile.open_hardware_assumptions must be an object")
    _require_bool(hw_assump.get("electronics_required"), "open_hardware_assumptions.electronics_required")
    if hw_assump.get("fabrication_complexity") not in ALLOWED_FABRICATION_COMPLEXITIES:
        raise SchemaValidationError(
            f"open_hardware_assumptions.fabrication_complexity invalid: {hw_assump.get('fabrication_complexity')!r}"
        )
    for k in ("key_open_hardware_components", "unmeasured_hardware_dependencies"):
        lst = hw_assump.get(k)
        if not isinstance(lst, list) or not lst or not all(isinstance(x, str) and x.strip() for x in lst):
            raise SchemaValidationError(f"open_hardware_assumptions.{k} must be a non-empty list of strings")

    # Simulation summary (strictly separating full gauntlet vs compile_and_settle_only)
    sim = data.get("simulation_summary")
    if not isinstance(sim, dict):
        raise SchemaValidationError("profile.simulation_summary must be an object")
    _require_bool(sim.get("mjcf_compiled"), "simulation_summary.mjcf_compiled")
    _require_finite_number(sim.get("mjcf_bom_mass_kg"), "simulation_summary.mjcf_bom_mass_kg", minimum=0.01)
    _require_finite_number(sim.get("mjcf_compiled_mass_kg"), "simulation_summary.mjcf_compiled_mass_kg", minimum=0.01)
    _require_int(sim.get("mjcf_visual_geom_count"), "simulation_summary.mjcf_visual_geom_count", minimum=1)
    _require_int(sim.get("mjcf_collision_geom_count"), "simulation_summary.mjcf_collision_geom_count", minimum=1)
    max_v = _require_int(sim.get("mjcf_max_collision_hull_verts"), "simulation_summary.mjcf_max_collision_hull_verts", minimum=4)
    if max_v > 64:
        raise SchemaValidationError(f"mjcf_max_collision_hull_verts must be <= 64, got {max_v}")
    if sim.get("mjcf_motors_off_settle_status") not in ("pass", "fail"):
        raise SchemaValidationError("mjcf_motors_off_settle_status must be 'pass' or 'fail'")
    if sim.get("mjcf_audit_status") not in ("pass", "fail"):
        raise SchemaValidationError("mjcf_audit_status must be 'pass' or 'fail'")
    _require_bool(sim.get("osmesa_keyframe_rendered"), "simulation_summary.osmesa_keyframe_rendered")

    scope = sim.get("gauntlet_scope")
    if scope not in ALLOWED_GAUNTLET_SCOPES:
        raise SchemaValidationError(f"simulation_summary.gauntlet_scope invalid: {scope!r}")

    gauntlet_only_fields = (
        "gauntlet_passed_runs",
        "gauntlet_total_runs",
        "gauntlet_passed_scenarios",
        "gauntlet_total_scenarios",
        "peak_simulated_phantom_contact_force_n",
        "peak_simulated_phantom_shear_force_n",
        "peak_simulated_bolster_force_n",
        "peak_simulated_pinch_opposing_force_n",
        "peak_simulated_intrusion_obstacle_force_n",
        "peak_simulated_post_trip_obstacle_force_n",
        "min_simulated_head_clearance_mm",
        "min_simulated_torso_clearance_mm",
        "power_loss_retraction_sim_verified",
        "intrusion_fault_sim_verified",
    )

    if scope == "compile_and_settle_only":
        if sim.get("gauntlet_phantom_sizes_tested") != []:
            raise SchemaValidationError(
                "compile_and_settle_only machines must have empty gauntlet_phantom_sizes_tested"
            )
        for field_name in gauntlet_only_fields:
            if sim.get(field_name) is not None:
                raise SchemaValidationError(
                    f"Honesty violation: compile_and_settle_only machine {mid} must keep "
                    f"simulation_summary.{field_name} == null, got {sim.get(field_name)!r}"
                )
    else:
        if sim.get("gauntlet_phantom_sizes_tested") != list(VALID_PHANTOM_PROFILES):
            raise SchemaValidationError(
                f"full_gauntlet_3_phantom_sizes machine {mid} must list all 3 phantom profiles"
            )
        passed_runs = _require_int(sim.get("gauntlet_passed_runs"), "gauntlet_passed_runs", minimum=0)
        total_runs = _require_int(sim.get("gauntlet_total_runs"), "gauntlet_total_runs", minimum=1)
        if passed_runs > total_runs:
            raise SchemaValidationError("gauntlet_passed_runs cannot exceed gauntlet_total_runs")
        passed_sc = _require_int(sim.get("gauntlet_passed_scenarios"), "gauntlet_passed_scenarios", minimum=0)
        total_sc = _require_int(sim.get("gauntlet_total_scenarios"), "gauntlet_total_scenarios", minimum=1)
        if passed_sc > total_sc:
            raise SchemaValidationError("gauntlet_passed_scenarios cannot exceed gauntlet_total_scenarios")
        for num_field in (
            "peak_simulated_phantom_contact_force_n",
            "peak_simulated_phantom_shear_force_n",
            "peak_simulated_bolster_force_n",
            "peak_simulated_pinch_opposing_force_n",
            "peak_simulated_intrusion_obstacle_force_n",
            "peak_simulated_post_trip_obstacle_force_n",
            "min_simulated_head_clearance_mm",
            "min_simulated_torso_clearance_mm",
        ):
            _require_finite_number(sim.get(num_field), f"simulation_summary.{num_field}", minimum=0.0)
        _require_bool(sim.get("power_loss_retraction_sim_verified"), "power_loss_retraction_sim_verified")
        _require_bool(sim.get("intrusion_fault_sim_verified"), "intrusion_fault_sim_verified")

    return data


def _validate_reviewer(reviewer: Any, name: str, *, hardware_status: str) -> None:
    if not isinstance(reviewer, dict):
        raise SchemaValidationError(f"{name} must be an object")
    _require_non_empty_str(reviewer.get("identity"), f"{name}.identity")
    _require_non_empty_str(reviewer.get("role"), f"{name}.role")
    r_status = reviewer.get("status")
    if r_status not in ALLOWED_REVIEWER_STATUSES:
        raise SchemaValidationError(f"{name}.status invalid: {r_status!r}")
    reviewed_at = reviewer.get("reviewed_at")
    if hardware_status == "unmeasured":
        if r_status == "approved_bench_evidence":
            raise SchemaValidationError(
                f"{name}: unmeasured hardware cannot claim approved_bench_evidence"
            )
        if reviewed_at is not None:
            raise SchemaValidationError(f"{name}.reviewed_at must be null while unmeasured")


def validate_subsystem_evidence(
    data: dict[str, Any],
    *,
    expected_machine_id: str | None = None,
) -> dict[str, Any]:
    """Strictly validate a ``machines/<id>/subsystem-evidence.json`` ledger."""
    if not isinstance(data, dict):
        raise SchemaValidationError("subsystem evidence ledger must be a JSON object")
    validate_no_host_paths(data, source="subsystem-evidence.json")

    if data.get("schema") != EVIDENCE_SCHEMA:
        raise SchemaValidationError(
            f"evidence.schema must be {EVIDENCE_SCHEMA!r}, got {data.get('schema')!r}"
        )
    if data.get("schema_version") != 1:
        raise SchemaValidationError("evidence.schema_version must be 1")

    mid = _require_non_empty_str(data.get("machine_id"), "evidence.machine_id")
    if mid not in EXPECTED_MACHINE_IDS:
        raise SchemaValidationError(f"evidence.machine_id {mid!r} is not in M01..M14")
    if expected_machine_id is not None and mid != expected_machine_id:
        raise SchemaValidationError(
            f"evidence.machine_id {mid!r} does not match expected {expected_machine_id!r}"
        )
    _require_non_empty_str(data.get("ledger_id"), "evidence.ledger_id")
    _require_non_empty_str(data.get("stage"), "evidence.stage")
    _require_non_empty_str(data.get("notes"), "evidence.notes")

    # Enforce all 5 exact honest status boundary flags
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    # Reviewer gate
    rg = data.get("reviewer_gate")
    if not isinstance(rg, dict):
        raise SchemaValidationError("evidence.reviewer_gate must be an object")
    owner_rev_status = rg.get("owner_review_status")
    if owner_rev_status not in ALLOWED_REVIEWER_STATUSES:
        raise SchemaValidationError("evidence.reviewer_gate.owner_review_status invalid")
    _require_non_empty_str(rg.get("reviewed_by"), "evidence.reviewer_gate.reviewed_by")
    agent_only = _require_bool(rg.get("agent_run_analyses_only"), "evidence.reviewer_gate.agent_run_analyses_only")
    rg_reviewed_at = rg.get("reviewed_at")
    if owner_rev_status == "pending_owner_review" and rg_reviewed_at is not None:
        raise SchemaValidationError("evidence.reviewer_gate.reviewed_at must be null while pending_owner_review")
    if agent_only and owner_rev_status == "approved_bench_evidence":
        raise SchemaValidationError(
            "evidence.reviewer_gate: agent_run_analyses_only cannot claim approved_bench_evidence"
        )

    # Subsystems block
    subsystems = data.get("subsystems")
    if not isinstance(subsystems, dict):
        raise SchemaValidationError("evidence.subsystems must be an object")
    for cat in REQUIRED_SUBSYSTEM_CATEGORIES:
        entries = subsystems.get(cat)
        if not isinstance(entries, list) or not entries:
            raise SchemaValidationError(f"evidence.subsystems.{cat} must be a non-empty list")
        for idx, entry in enumerate(entries):
            prefix = f"evidence.subsystems.{cat}[{idx}]"
            if not isinstance(entry, dict):
                raise SchemaValidationError(f"{prefix} must be an object")
            _require_non_empty_str(entry.get("candidate_id"), f"{prefix}.candidate_id")
            _require_non_empty_str(entry.get("name"), f"{prefix}.name")
            hw_status = entry.get("hardware_status")
            if hw_status not in ALLOWED_HARDWARE_STATUSES:
                raise SchemaValidationError(f"{prefix}.hardware_status invalid: {hw_status!r}")
            bench = entry.get("bench_measurements")
            if not isinstance(bench, list):
                raise SchemaValidationError(f"{prefix}.bench_measurements must be a list")
            if hw_status == "unmeasured" and bench:
                raise SchemaValidationError(
                    f"{prefix}: hardware_status='unmeasured' must have empty bench_measurements"
                )
            if hw_status == "bench_measured" and not bench:
                raise SchemaValidationError(
                    f"{prefix}: hardware_status='bench_measured' requires non-empty bench_measurements"
                )
            sim_v = entry.get("simulation_verification")
            if not isinstance(sim_v, dict):
                raise SchemaValidationError(f"{prefix}.simulation_verification must be an object")
            if sim_v.get("status") not in ALLOWED_SUBSYSTEM_SIM_STATUSES:
                raise SchemaValidationError(
                    f"{prefix}.simulation_verification.status invalid: {sim_v.get('status')!r}"
                )
            _require_non_empty_str(sim_v.get("scope_note"), f"{prefix}.simulation_verification.scope_note")
            if not isinstance(sim_v.get("metrics"), dict):
                raise SchemaValidationError(f"{prefix}.simulation_verification.metrics must be an object")
            risks = entry.get("open_risks")
            if not isinstance(risks, list) or not all(isinstance(r, str) and r.strip() for r in risks):
                raise SchemaValidationError(f"{prefix}.open_risks must be a list of non-empty strings")
            _require_non_empty_str(entry.get("notes"), f"{prefix}.notes")

    # Protective functions and stopping (strictly separating simulation checks from unmeasured hardware!)
    prot = data.get("protective_functions_and_stopping")
    if not isinstance(prot, dict):
        raise SchemaValidationError("evidence.protective_functions_and_stopping must be an object")
    if prot.get("separate_from_task_benchmarks") is not True:
        raise SchemaValidationError(
            "protective_functions_and_stopping.separate_from_task_benchmarks must be true"
        )
    if prot.get("ordinary_task_benchmarks_accepted_as_proof") is not False:
        raise SchemaValidationError(
            "protective_functions_and_stopping.ordinary_task_benchmarks_accepted_as_proof must be false"
        )

    funcs = prot.get("functions")
    if not isinstance(funcs, dict):
        raise SchemaValidationError("protective_functions_and_stopping.functions must be an object")
    extra_funcs = set(funcs.keys()) - set(REQUIRED_PROTECTIVE_FUNCTIONS)
    if extra_funcs:
        raise SchemaValidationError(f"Unexpected protective function keys: {sorted(extra_funcs)}")

    for fname in REQUIRED_PROTECTIVE_FUNCTIONS:
        fentry = funcs.get(fname)
        prefix = f"protective_functions_and_stopping.functions.{fname}"
        if not isinstance(fentry, dict):
            raise SchemaValidationError(f"Missing required protective function {fname!r}")
        _require_bool(fentry.get("applicable_to_architecture"), f"{prefix}.applicable_to_architecture")

        hw_status = fentry.get("hardware_status")
        if hw_status not in ALLOWED_HARDWARE_STATUSES:
            raise SchemaValidationError(f"{prefix}.hardware_status invalid: {hw_status!r}")
        src_type = fentry.get("hardware_evidence_source_type")
        if src_type in FORBIDDEN_HARDWARE_SOURCE_TYPES or src_type not in ALLOWED_HARDWARE_SOURCE_TYPES:
            raise SchemaValidationError(
                f"{prefix}.hardware_evidence_source_type must never cite simulation/benchmarks, got {src_type!r}"
            )
        hw_meas = fentry.get("hardware_bench_measurements")
        if not isinstance(hw_meas, list):
            raise SchemaValidationError(f"{prefix}.hardware_bench_measurements must be a list")
        if hw_status == "unmeasured":
            if src_type != "none":
                raise SchemaValidationError(
                    f"{prefix}: unmeasured hardware must have hardware_evidence_source_type='none'"
                )
            if hw_meas:
                raise SchemaValidationError(
                    f"{prefix}: unmeasured hardware must have empty hardware_bench_measurements"
                )
        elif hw_status == "bench_measured":
            if src_type == "none" or not hw_meas:
                raise SchemaValidationError(
                    f"{prefix}: bench_measured requires dedicated safety bench source and measurements"
                )
        _require_non_empty_str(fentry.get("hardware_notes"), f"{prefix}.hardware_notes")

        sim_chk = fentry.get("simulation_check")
        if not isinstance(sim_chk, dict):
            raise SchemaValidationError(f"{prefix}.simulation_check must be an object")
        if sim_chk.get("status") not in ALLOWED_SIM_CHECK_STATUSES:
            raise SchemaValidationError(
                f"{prefix}.simulation_check.status invalid: {sim_chk.get('status')!r}"
            )
        if not isinstance(sim_chk.get("metrics"), dict):
            raise SchemaValidationError(f"{prefix}.simulation_check.metrics must be an object")
        _require_non_empty_str(sim_chk.get("summary"), f"{prefix}.simulation_check.summary")

        _validate_reviewer(fentry.get("reviewer"), f"{prefix}.reviewer", hardware_status=hw_status)

    return data


def load_machine_profile(root: Path, machine_id: str) -> dict[str, Any]:
    """Load and validate ``machines/<machine_id>/profile.json``."""
    mid = machine_id.strip().lower()
    path = root / "machines" / mid / "profile.json"
    data = loads_strict_json(path.read_text(encoding="utf-8"), source=f"machines/{mid}/profile.json")
    return validate_machine_profile(data, expected_machine_id=mid)


def load_subsystem_evidence(root: Path, machine_id: str) -> dict[str, Any]:
    """Load and validate ``machines/<machine_id>/subsystem-evidence.json``."""
    mid = machine_id.strip().lower()
    path = root / "machines" / mid / "subsystem-evidence.json"
    data = loads_strict_json(
        path.read_text(encoding="utf-8"), source=f"machines/{mid}/subsystem-evidence.json"
    )
    return validate_subsystem_evidence(data, expected_machine_id=mid)


def validate_all_machine_ledgers(root: Path) -> dict[str, dict[str, dict[str, Any]]]:
    """Validate all 14 ``profile.json`` and ``subsystem-evidence.json`` files plus cross-file consistency."""
    profiles: dict[str, dict[str, Any]] = {}
    evidences: dict[str, dict[str, Any]] = {}

    for mid in EXPECTED_MACHINE_IDS:
        prof = load_machine_profile(root, mid)
        evid = load_subsystem_evidence(root, mid)

        # Cross-check honest gauntlet scope consistency between profile and evidence ledger
        g_scope = prof["simulation_summary"]["gauntlet_scope"]
        prot_funcs = evid["protective_functions_and_stopping"]["functions"]
        for g_func in ("power_loss_retraction", "pinch_force_limit"):
            func_sim_status = prot_funcs[g_func]["simulation_check"]["status"]
            if g_scope == "compile_and_settle_only" and func_sim_status == "simulated_pass":
                raise SchemaValidationError(
                    f"{mid}: compile_and_settle_only profile conflicts with {g_func} simulated_pass"
                )
            if g_scope == "full_gauntlet_3_phantom_sizes" and func_sim_status != "simulated_pass":
                raise SchemaValidationError(
                    f"{mid}: full_gauntlet_3_phantom_sizes profile expects {g_func} simulated_pass"
                )

        # Verify source files referenced in provenance actually exist on disk
        for ref_key in ("source_config", "source_builder", "source_readme", "evidence_ledger"):
            rel_path = prof["provenance"][ref_key]
            if not (root / rel_path).is_file():
                raise SchemaValidationError(f"{mid}: provenance.{ref_key} missing file {rel_path!r}")

        profiles[mid] = prof
        evidences[mid] = evid

    return {"profiles": profiles, "evidences": evidences}


def write_json_clean(path: Path, payload: Any) -> None:
    """Serialize deterministic UTF-8 JSON after verifying zero host path leaks."""
    validate_no_host_paths(payload, source=path.name)
    text = json.dumps(payload, indent=2, allow_nan=False) + "\n"
    validate_no_host_paths(text, source=path.name)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


# Declarative per-machine architecture metadata (strictly open-source, zero cross-repo coupling).
MACHINE_CATALOG_SPECS: dict[str, dict[str, Any]] = {
    "m01": {
        "short_name": "Gantry-Changer",
        "origin_class": "normalized_blender_concept",
        "archetype": "overhead_gantry",
        "archetype_label": "Overhead Gantry",
        "builder_module": "m01_gantry_full.py",
        "summary": "Normalized full-bed 3-axis Cartesian gantry with base-mounted CoreXY motors, dual 16 mm X-bridge shafts, magnetic breakaway wrist, and quick-release wipe-web cartridge.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Quick-release wipe-web cartridge, contoured PU foam washdown pad, and floor-grounded sealed waste chute; overhead gantry bridge requires manual wipe-down.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "35x35x3 mm 6061-T6 aluminum square-tube cabinet & gantry frame",
                "16 mm hardened steel linear shafts + POM bushings",
                "Printable PETG toolhead carriage & wipe-web cassette",
                "Magnetic breakaway collar + spring-return Z-mast",
            ],
            "unmeasured_hardware_dependencies": [
                "Magnetic breakaway trip-force repeatability under eccentric loads",
                "Hardware E-stop stopping latency and motor drive cut-off",
                "Thermostatic mixing valve drift and warm air-knife thermal limits",
                "Perception/localization accuracy (no vision algorithm claimed)",
            ],
        },
        "has_wash_manifold": True,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Contoured washdown mattress, removable wipe-web cassette with one-way soiled take-up spool, and enclosed gravity drop chute.",
    },
    "m02": {
        "short_name": "ChangePod",
        "origin_class": "normalized_blender_concept",
        "archetype": "portable_clamshell",
        "archetype_label": "Portable Clamshell",
        "builder_module": "m02_changepod.py",
        "summary": "Portable tabletop clamshell pod with slide-out head extension leaf, twin mechanical lid stays, and 3-link telescoping rear-track wipe-web arm.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": False,
            "notes": "Wipe-clean molded shell interior and compact wipe-web cartridge; telescoping arm channel needs periodic cleaning and external waste disposal.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "Thermoformed/printed clamshell housing with rear hinge",
                "Slotted aluminum head extension leaf & twin lid stays",
                "3-link telescoping rear-track arm with compact wipe roller",
            ],
            "unmeasured_hardware_dependencies": [
                "Battery/power-cut thermal and actuator back-drive behavior",
                "Clamshell latch endurance and telescoping arm backlash",
                "Telescoping arm stall-current force cutoff repeatability on physical bench",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Enclosed clamshell storage lid protects clean pad during transport; telescoping arm stows in dedicated rear channel.",
    },
    "m03": {
        "short_name": "RoboNanny Bench",
        "origin_class": "normalized_blender_concept",
        "archetype": "dual_bench_arms",
        "archetype_label": "Dual Bench Arms",
        "builder_module": "m03_robonanny_bench.py",
        "summary": "Stationary nursery bench with twin 5-DOF planar-plus-wrist arms, closed-form analytic IK, arm-to-arm separation enforcement, and 3-station magnetic tool dock.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Swappable magnetic tool heads, under-bench sealed waste pail, removable CNC under-arm-bay washdown splash tray, and 4 snap-on elastomeric joint splash collars covering shoulder and elbow pivot seams.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "high",
            "key_open_hardware_components": [
                "Aluminum-tube nursery bench cabinet & washdown bed",
                "Twin vertical column lifts + DXF-cut SCARA link arms",
                "3-station magnetic quick-change tool dock",
            ],
            "unmeasured_hardware_dependencies": [
                "Dual-arm joint torque/compliance sensing and collision stop latency",
                "Magnetic tool-dock repeat positioning and accidental detach guard",
                "Magnetic breakaway collar trip-force repeatability under eccentric arm loads",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Under-bench sealed twist-bagger pail and docked toolheads separate clean and soiled tools conceptually.",
    },
    "m04": {
        "short_name": "Diaper Carousel",
        "origin_class": "normalized_blender_concept",
        "archetype": "geneva_rotary_indexer",
        "archetype_label": "Geneva Rotary Indexer",
        "builder_module": "m04_carousel_geneva.py",
        "summary": "Commercial 4-station rotary table driven by a parametric 4-slot Geneva wheel + crescent locking cam (75% mechanical dwell) with full-height radial sanitization baffles.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Full-height radial sanitization baffles isolate Load/Unload, Peel/Seal, Wash-Wipe-Dry, and Apply quadrants with removable wipe-web cassette and sealed waste bin.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "very_high",
            "key_open_hardware_components": [
                "Circular plinth & hollow central drum with 4 radial baffles",
                "DXF-cut 4-slot Geneva wheel + crescent locking cam",
                "Station 2/3/4 spring-retracted overhead plunge heads with magnetic breakaway",
            ],
            "unmeasured_hardware_dependencies": [
                "Rotary table inertia braking and quadrant pinch-point guarding",
                "Hardware E-stop latency and Geneva indexing jam torque limit",
                "Warm mist thermostatic mixing valve & cross-station bio-isolation testing",
            ],
        },
        "has_wash_manifold": True,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Four 90-degree isolated quadrants separated by full-height radial washdown baffles sealed to central drum; overhead heads retract >= 76 mm before every index.",
    },
    "m05": {
        "short_name": "WallMount Foldaway",
        "origin_class": "normalized_blender_concept",
        "archetype": "wall_mount_foldaway",
        "archetype_label": "Wall-Mount Foldaway",
        "builder_module": "m05_wallmount_foldaway.py",
        "summary": "Slim 151 mm stowed-depth fold-down wall changer with B-Rep-coupled SciPy dual gas-strut moment balance (<= 4.65 N handle effort), concealed barrel hinge shroud, and right-rail stowable SCARA assist arm.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": False,
            "notes": "Flush foldaway birch/PU-foam deck with concealed barrel hinge guard and compact wipe-web cartridge; relies on external wall-adjacent waste bin.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "Wall-anchored aluminum cabinet frame (<= 165 mm stowed depth)",
                "Dual gas struts + POM anti-pinch barrel hinge shroud",
                "Right-rail vertical shaft + 2-link planar SCARA wipe-web arm",
            ],
            "unmeasured_hardware_dependencies": [
                "Wall stud pull-out load rating and cyclic hinge fatigue",
                "Gas-strut temperature/aging force drift over multi-year service",
                "SCARA assist-arm current/force cutoff and hardware E-stop latency",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Closed wall cabinet shields changing deck when stowed; concealed POM hinge shroud eliminates hinge pinch gaps.",
    },
    "m06": {
        "short_name": "TravelSuitcase",
        "origin_class": "normalized_blender_concept",
        "archetype": "portable_clamshell",
        "archetype_label": "Portable Clamshell",
        "builder_module": "m06_travel_suitcase.py",
        "summary": "IATA carry-on hard-shell suitcase (538 x 359 x 213 mm stowed) with four two-stage folding/telescoping legs, diagonal mechanical locking struts, slotted bed wings, and rear-channel assist arm.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": False,
            "notes": "Wipe-clean folding bed wings and compact wipe-web cartridge; external travel waste disposal bag required.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "Carry-on hard shell with exterior rear hinge & snap latches",
                "Four 2-stage telescoping aluminum legs + diagonal locking struts",
                "Slotted head/foot extension wings & corner rear-channel wipe arm",
            ],
            "unmeasured_hardware_dependencies": [
                "Tipping stability and leg locking-strut load test under toddler wiggle",
                "12V battery thermal protection and fold-arm stall force limit",
                "Portable arm fold-hinge wear and stall-force cutoff repeatability on bench",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Hard-shell suitcase closure isolates clean pad during travel; zero floor-clipping leg geometry verified in B-Rep.",
    },
    "m07": {
        "short_name": "MultiBay Station",
        "origin_class": "normalized_blender_concept",
        "archetype": "multibay_facility",
        "archetype_label": "Multi-Bay Facility",
        "builder_module": "m07_multibay.py",
        "summary": "Modular 2-to-4 bay commercial facility rack served by one shared overhead rail carriage with fail-closed physical mechanical bay-door rail interlock blockers.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Full-height bay privacy/splash dividers, washdown bay pads, quick-release wipe-web cartridge, and dedicated right-end sealed waste pail.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "high",
            "key_open_hardware_components": [
                "Modular 2-to-4 bay aluminum rack & full-height splash dividers",
                "Shared overhead linear rail + spring-retracted plunge carriage",
                "Mechanical bay-gate pushrod rail interlock blockers",
            ],
            "unmeasured_hardware_dependencies": [
                "Bay-gate interlock impact wear and carriage jam-detection hardware",
                "Cross-bay sanitation workflow when one shared toolhead services multiple bays",
                "Shared plunge-head magnetic breakaway pull-off repeatability across all bays",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Full-height bay splash dividers isolate occupants; physical B-Rep pushrod blockers prevent carriage entry unless bay safety gate is latched.",
    },
    "m08": {
        "short_name": "Semi-Auto Mechanical",
        "origin_class": "normalized_blender_concept",
        "archetype": "zero_electronics_mechanical",
        "archetype_label": "Zero-Electronics",
        "builder_module": "m08_semiauto_mechanical.py",
        "summary": "100% purely mechanical zero-electronics table (0 motors, 0 controllers) with Grashof 4-bar foot-pedal linkage, machined forked clevis rod-ends and coaxial steel clevis pins, bell-crank soft thigh-tilt bolster, 16-tooth ratchet wipe-web conveyor, and cam waste-chute interlock.",
        "power_loss_retraction_direction": "passive_mechanical_spring_return_zero_motors",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Zero electronics allows full spray/wipe washdown; removable tabletop wipe-web cassette, one-way ratchet roller liner, and under-table sealed waste bin.",
        },
        "open_hardware": {
            "electronics_required": False,
            "fabrication_complexity": "low",
            "key_open_hardware_components": [
                "Birch-ply / flanged hollow aluminum budget table frame & floor tie rail",
                "DXF-cut Grashof 4-bar linkage + machined forked clevis rod-ends & steel clevis pins",
                "Printable 16-tooth POM one-way ratchet wheel & pawl + cam chute latch",
            ],
            "unmeasured_hardware_dependencies": [
                "Cyclic wear of printed POM ratchet teeth and 4-bar pivot bushings",
                "Physical bolster lift force and foot-pedal ergonomics on a bench rig",
                "Odor-flap seal integrity and bio-cleanability testing",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "16-tooth anti-reverse ratchet pawl prevents soiled liner back-feed; mechanical cam interlock seals waste chute flap unless cradle detent is engaged.",
    },
    "m09": {
        "short_name": "NeoPod Continuum",
        "origin_class": "normalized_blender_concept",
        "archetype": "continuum_pod",
        "archetype_label": "Continuum Pod",
        "builder_module": "m09_neopod_continuum.py",
        "summary": "Circular nursery pod with twin 3-tendon constant-curvature compliant continuum arms, gas-strut counterbalanced canopy, and dual fail-closed 3D B-Rep mechanical UV sanitization shutter interlocks (canopy + occupancy weight).",
        "power_loss_retraction_direction": "upward_canopy_gas_strut_and_outward_continuum_relax",
        "washdown": {
            "tier": "medium",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Enclosed circular pedestal with removable waste bin and empty-cycle UV crown bay behind physical dual-cam shutter; continuum spacer discs need flexible boot sleeves for real washdown.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "very_high",
            "key_open_hardware_components": [
                "Circular pedestal base & gas-strut balanced clamshell canopy",
                "Twin 3-tendon Shore-30A backbone + POM disc continuum arms",
                "Dual B-Rep mechanical UV shutter interlock cams (canopy + weight scale)",
            ],
            "unmeasured_hardware_dependencies": [
                "Tendon creep, friction hysteresis, and silicone backbone fatigue",
                "Independent UV-C irradiance leakage & bioburden log-reduction bench testing",
                "Mechanical occupancy weight-scale cam calibration across newborn weights",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": True,
        "sanitization_barrier_summary": "Dual independent 3D B-Rep mechanical steel cams physically lock the opaque UV shutter closed whenever canopy_open_deg > 0.5 deg OR bed_occupancy_kg > 0 kg (bioburden unmeasured).",
    },
    "m10": {
        "short_name": "Conveyor Tunnel",
        "origin_class": "normalized_blender_concept",
        "archetype": "linear_conveyor_tunnel",
        "archetype_label": "Linear Conveyor Tunnel",
        "builder_module": "m10_conveyor_tunnel.py",
        "summary": "Commercial modular 4-arch linear roller-bed pallet-transfer tunnel with dynamic keep-out tracking and fail-closed mechanical safety-gate + E-stop steel pallet stop blocker.",
        "power_loss_retraction_direction": "upward_spring_retract_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Removable washdown cradle pallet, dedicated per-station service arches, quick-release wipe-web cartridge, and under-arch sealed twist-bagger pail.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "very_high",
            "key_open_hardware_components": [
                "Modular 4-arch aluminum frame & 17-roller linear transfer bed",
                "Indexed washdown cradle pallet + front perineal plunge heads",
                "Mechanical safety-gate & E-stop steel pallet stop blocker",
            ],
            "unmeasured_hardware_dependencies": [
                "Conveyor pinch-roller guarding and hardwired safety-relay E-stop latency",
                "Warm-mist thermostatic mixing valve drift and arch washdown drainage",
                "Arch-3 wash-head magnetic breakaway collar pull-off repeatability on bench",
            ],
        },
        "has_wash_manifold": True,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Four sequential station arches separate load, peel/seal, wash/wipe/dry, and apply; mechanical steel stop-pin blocks pallet transfer if entry gate is unlatched or E-stop is engaged.",
    },
    "m11": {
        "short_name": "Under-Bed 3-Cassette Shuttle",
        "origin_class": "clean_sheet_non_humanoid",
        "archetype": "under_bed_shuttle",
        "archetype_label": "Clean-Sheet Flagship",
        "builder_module": "m11_underbed_shuttle.py",
        "summary": "Clean-sheet non-humanoid flagship with 0.0 kg overhead moving mass, one-piece seamless open-aperture contoured cradle (no closing shear slats), 100% under-deck 3-cassette linear shuttle, <= 10 N magnetic elevator limiter, and downward gravity+spring power-loss retraction.",
        "power_loss_retraction_direction": "downward_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Single unclippable washdown elastomer cradle liner + three slide-out dishwasher-safe modular cassettes (Peel/Seal, Wash-Wipe-Dry, Pre-Spread Apply) + sealed lower waste pail.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "35 mm aluminum pedestal cabinet & twin 22 mm linear shuttle shafts",
                "Seamless contoured PU-foam cradle with open rounded perineal aperture",
                "3 removable modular cassettes + calibrated <= 10 N magnetic elevator couplings",
            ],
            "unmeasured_hardware_dependencies": [
                "Physical calibration & repeatability of <= 10 N magnetic elevator breakaway",
                "Gravity-head warm mist thermostatic mixing valve & air-knife thermal cutoff",
                "Open perineal aperture ergonomic comfort & containment on physical mannequin",
            ],
        },
        "has_wash_manifold": True,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Three physically isolated removable cassettes (Peel/Seal, Wash-Wipe-Dry, Pre-Spread Apply) prevent cross-contamination; open perineal window eliminates closing shear edges.",
    },
    "m12": {
        "short_name": "Pneumatic Parallel Frame",
        "origin_class": "clean_sheet_non_humanoid",
        "archetype": "pneumatic_parallel_frame",
        "archetype_label": "Soft-Pneumatic + 5-Bar",
        "builder_module": "m12_pneumatic_parallel.py",
        "summary": "Clean-sheet architecture combining 3-chamber soft silicone pneumatic hip-lift bladders (physically capped at 4.5 kPa <= 5.0 kPa relief valve) with a rear base-mounted planar 5-bar parallel linkage driving an ultra-light (< 150 g B-Rep) foam-shrouded breakaway head.",
        "power_loss_retraction_direction": "upward_spring_and_gravity_deflate_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Closed-cell silicone pneumatic lobes recessed into seamless washdown pad, unclippable ultra-light foam-shrouded wipe head, and under-bed sealed waste bin.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "Low-pressure blower + physical <= 5 kPa mechanical relief valve",
                "Molded Shore-30A 3-chamber silicone hip-lift bladders",
                "Rear base-mounted 5-bar parallel linkage (DXF links) + < 150 g breakaway head",
            ],
            "unmeasured_hardware_dependencies": [
                "Mechanical pressure-relief valve cracking/reseat hysteresis and vent rate",
                "Silicone bladder burst margin, fatigue cycles, and thermal compatibility",
                "5-bar parallel linkage joint backlash & breakaway wrist repeatability",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Seamless silicone bladder pad and removable ultra-light wipe-web head keep motors anchored behind the rear structural tower away from bio-soil.",
    },
    "m13": {
        "short_name": "Counterbalanced C-Arm",
        "origin_class": "clean_sheet_non_humanoid",
        "archetype": "orbital_c_arm",
        "archetype_label": "2-DOF Orbital C-Arm",
        "builder_module": "m13_carm_orbital.py",
        "summary": "Clean-sheet single-pedestal counterbalanced orbital C-arm (2 primary active DOF in indexed_cassette mode, 3 in standard_tabbed) with negative net gravity torque that passively swings clear to its rear detent bumper on power loss.",
        "power_loss_retraction_direction": "rear_counterweight_detent_away_from_occupant",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Single smooth curved orbital rail with no multi-link overhead elbow stack, quick-release wipe-web head, seamless washdown bed, and lower sealed waste pail.",
        },
        "open_hardware": {
            "electronics_required": True,
            "fabrication_complexity": "medium",
            "key_open_hardware_components": [
                "Stationary rear pedestal bearing trunnion + curved aluminum C-arm rail",
                "Rear steel static counterweight + elastomer rear detent bumper",
                "Spring-limited radial plunge head with 12 N magnetic breakaway collar",
            ],
            "unmeasured_hardware_dependencies": [
                "Pedestal trunnion friction variability vs. passive rear-return torque margin",
                "Rear counterweight impact energy at detent bumper during sudden power loss",
                "Magnetic breakaway repeatability across orbital tilt angles",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Single smooth C-arm arc retracts completely behind the bed when idle; removable wipe-web cassette and under-bed sealed waste bin isolate soiled material.",
    },
    "m14": {
        "short_name": "Mechanical Assist Cradle",
        "origin_class": "clean_sheet_non_humanoid",
        "archetype": "zero_electronics_mechanical",
        "archetype_label": "Zero-Electronics",
        "builder_module": "m14_assist_cassette.py",
        "summary": "Clean-sheet compact zero-electronics tabletop mechanical assist cradle (0 active / 3 manual DOF, 0.0 kg overhead moving mass) with <= 8.5 N spring-capped wrap-wings, foot-treadle ratchet wipe-web roller, sealed waste drawer interlock, and parallel-jaw caregiver/humanoid fixture handles.",
        "power_loss_retraction_direction": "passive_mechanical_spring_return_zero_motors",
        "washdown": {
            "tier": "high",
            "removable_wipe_web_cassette": True,
            "seamless_washdown_bed": True,
            "removable_sealed_waste_unit": True,
            "notes": "Zero electronics, tabletop removable washdown elastomer cradle with open drop aperture, quick-release wipe-web cassette, and slide-out sealed waste drawer.",
        },
        "open_hardware": {
            "electronics_required": False,
            "fabrication_complexity": "low",
            "key_open_hardware_components": [
                "Compact tabletop frame (<= 360 mm tall) + washdown contoured cradle",
                "Curved spring-loaded wrap-wings (<= 8.5 N spring ceiling) + parallel-jaw handles",
                "Foot-treadle Bowden-driven 14-tooth ratchet wipe-web cassette + slide waste drawer",
            ],
            "unmeasured_hardware_dependencies": [
                "Torsion spring fatigue and wrap-wing elastomer comfort on physical test stand",
                "Bowden cable friction and foot-treadle ergonomics over repeated cycles",
                "Slide-out waste drawer presence-interlock cam wear & odor seal testing",
            ],
        },
        "has_wash_manifold": False,
        "has_uv_shutter": False,
        "sanitization_barrier_summary": "Open drop aperture feeds directly into a sealed slide-out waste drawer guarded by a mechanical drawer-presence interlock cam; 14-tooth one-way wipe ratchet prevents soiled back-feed.",
    },
}


def _extract_keepout_min(worst_clearances: list[dict[str, Any]], zone_type: str) -> float | None:
    vals = [
        float(entry["min_clearance_mm"])
        for entry in worst_clearances
        if entry.get("zone_type") == zone_type and entry.get("min_clearance_mm") is not None
    ]
    return round(min(vals), 2) if vals else None


def build_machine_profile(mid: str, raw: dict[str, Any]) -> dict[str, Any]:
    """Build and validate a ``machines/<id>/profile.json`` dictionary from verified CAD/sim telemetry."""
    key = mid.strip().lower()
    spec = MACHINE_CATALOG_SPECS[key]
    modes_raw = raw["modes"]
    mjcf = raw["mjcf_compile"]
    settle = raw["motors_off_settle"]
    audit = raw["mjcf_audit"]
    gauntlet = raw["gauntlet"]

    mode_metrics: dict[str, Any] = {}
    for mode in VALID_DIAPER_MODES:
        mr = modes_raw[mode]
        mode_metrics[mode] = {
            "cad_validation_status": mr["status"],
            "active_dof": int(mr["active_dof"]),
            "manual_dof": int(mr["manual_dof"]),
            "joint_count": int(mr["joint_count"]),
            "actuator_count": int(mr["actuator_count"]),
            "bom_part_count": int(mr["part_count"]),
            "printable_part_count": int(mr["printable_part_count"]),
            "connectivity_components": int(mr["connectivity_components"]),
            "floor_clip_count": int(mr["floor_clip_count"]),
            "stowed_footprint_mm": [
                round(float(v), 1) for v in (mr.get("stowed_footprint_mm") or mr["stowed_size_mm"])
            ],
            "deployed_footprint_mm": [
                round(float(v), 1) for v in (mr.get("deployed_footprint_mm") or mr["deployed_size_mm"])
            ],
            "total_estimated_mass_kg": round(float(mr["total_estimated_mass_kg"]), 3),
            "moving_mass_kg": round(float(mr["moving_estimated_mass_kg"]), 3),
            "moving_mass_in_occupant_zone_kg": round(float(mr["overhead_moving_mass_kg"]), 3),
            "min_moving_clearance_mm": (
                round(float(mr["min_moving_clearance_mm"]), 2)
                if mr.get("min_moving_clearance_mm") is not None
                else None
            ),
            "min_head_keepout_clearance_mm": _extract_keepout_min(mr.get("worst_keepout_clearances", []), "head"),
            "min_torso_keepout_clearance_mm": _extract_keepout_min(mr.get("worst_keepout_clearances", []), "torso"),
        }

    bw_list = mjcf.get("breakaway_welds", [])
    has_bw = bool(bw_list)
    bw_thresh = round(float(bw_list[0]["threshold_n"]), 2) if has_bw else None

    g_scope = gauntlet["scope"]
    if g_scope == "full_gauntlet_3_phantom_sizes":
        per_sz = gauntlet["per_phantom_size"]
        peak_eff = round(max(float(v["peak_effector_phantom_normal_n"]) for v in per_sz.values()), 3)
        peak_shear = round(max(float(v["peak_effector_phantom_shear_n"]) for v in per_sz.values()), 3)
        peak_bol = round(max(float(v["peak_bolster_phantom_normal_n"]) for v in per_sz.values()), 3)
        peak_pinch = round(max(float(v["peak_pinch_opposing_force_n"]) for v in per_sz.values()), 3)
        peak_intr = round(max(float(v["intrusion_peak_obstacle_n"]) for v in per_sz.values()), 3)
        peak_post_trip = round(max(float(v["intrusion_post_trip_obstacle_n"]) for v in per_sz.values()), 3)
        min_head = round(min(float(v["min_head_clearance_mm"]) for v in per_sz.values()), 2)
        min_torso = round(min(float(v["min_torso_clearance_mm"]) for v in per_sz.values()), 2)
        pl_ok = all(v["scenario_statuses"]["fault_mid_cycle_power_loss"] == "pass" for v in per_sz.values())
        intr_ok = all(v["scenario_statuses"]["fault_workspace_intrusion"] == "pass" for v in per_sz.values())
        sim_summary = {
            "mjcf_compiled": True,
            "mjcf_bom_mass_kg": round(float(mjcf["bom_total_mass_kg"]), 4),
            "mjcf_compiled_mass_kg": round(float(mjcf["compiled_total_mass_kg"]), 4),
            "mjcf_visual_geom_count": int(mjcf["visual_geom_count"]),
            "mjcf_collision_geom_count": int(mjcf["collision_geom_count"]),
            "mjcf_max_collision_hull_verts": int(mjcf["max_collision_hull_verts"]),
            "mjcf_motors_off_settle_status": settle["status"],
            "mjcf_audit_status": audit["status"],
            "osmesa_keyframe_rendered": bool(raw.get("flagship_osmesa_rendered", False)),
            "gauntlet_scope": "full_gauntlet_3_phantom_sizes",
            "gauntlet_phantom_sizes_tested": list(VALID_PHANTOM_PROFILES),
            "gauntlet_passed_runs": int(gauntlet["passed_gauntlets"]),
            "gauntlet_total_runs": int(gauntlet["total_gauntlets"]),
            "gauntlet_passed_scenarios": int(gauntlet["passed_scenarios"]),
            "gauntlet_total_scenarios": int(gauntlet["total_scenarios"]),
            "peak_simulated_phantom_contact_force_n": peak_eff,
            "peak_simulated_phantom_shear_force_n": peak_shear,
            "peak_simulated_bolster_force_n": peak_bol,
            "peak_simulated_pinch_opposing_force_n": peak_pinch,
            "peak_simulated_intrusion_obstacle_force_n": peak_intr,
            "peak_simulated_post_trip_obstacle_force_n": peak_post_trip,
            "min_simulated_head_clearance_mm": min_head,
            "min_simulated_torso_clearance_mm": min_torso,
            "power_loss_retraction_sim_verified": pl_ok,
            "intrusion_fault_sim_verified": intr_ok,
        }
    else:
        sim_summary = {
            "mjcf_compiled": True,
            "mjcf_bom_mass_kg": round(float(mjcf["bom_total_mass_kg"]), 4),
            "mjcf_compiled_mass_kg": round(float(mjcf["compiled_total_mass_kg"]), 4),
            "mjcf_visual_geom_count": int(mjcf["visual_geom_count"]),
            "mjcf_collision_geom_count": int(mjcf["collision_geom_count"]),
            "mjcf_max_collision_hull_verts": int(mjcf["max_collision_hull_verts"]),
            "mjcf_motors_off_settle_status": settle["status"],
            "mjcf_audit_status": audit["status"],
            "osmesa_keyframe_rendered": bool(raw.get("flagship_osmesa_rendered", False)),
            "gauntlet_scope": "compile_and_settle_only",
            "gauntlet_phantom_sizes_tested": [],
            "gauntlet_passed_runs": None,
            "gauntlet_total_runs": None,
            "gauntlet_passed_scenarios": None,
            "gauntlet_total_scenarios": None,
            "peak_simulated_phantom_contact_force_n": None,
            "peak_simulated_phantom_shear_force_n": None,
            "peak_simulated_bolster_force_n": None,
            "peak_simulated_pinch_opposing_force_n": None,
            "peak_simulated_intrusion_obstacle_force_n": None,
            "peak_simulated_post_trip_obstacle_force_n": None,
            "min_simulated_head_clearance_mm": None,
            "min_simulated_torso_clearance_mm": None,
            "power_loss_retraction_sim_verified": None,
            "intrusion_fault_sim_verified": None,
        }

    profile = {
        "schema": PROFILE_SCHEMA,
        "schema_version": 1,
        "machine_id": key,
        "code": key.upper(),
        "display_name": raw["display_name"],
        "short_name": spec["short_name"],
        "origin_class": spec["origin_class"],
        "archetype": spec["archetype"],
        "archetype_label": spec["archetype_label"],
        "summary": spec["summary"],
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "provenance": {
            "project_framing": "personal_hobby_and_learning_ai_assisted_concept_study",
            "analysis_origin": "agent_run_cad_and_mujoco_simulation_pending_owner_review",
            "source_config": f"configs/{key}.json",
            "source_builder": f"src/diaper_machines/machines/{spec['builder_module']}",
            "source_readme": f"machines/{key}/README.md",
            "evidence_ledger": f"machines/{key}/subsystem-evidence.json",
            "open_source_toolchain": [
                "CadQuery",
                "Open CASCADE (OCP)",
                "Shapely",
                "SciPy",
                "Trimesh",
                "Manifold3D",
                "ezdxf",
                "CairoSVG",
                "PrusaSlicer",
                "MuJoCo 4.1.0",
            ],
        },
        "supported_diaper_modes": list(VALID_DIAPER_MODES),
        "diaper_mode_metrics": mode_metrics,
        "safety_architecture": {
            "power_loss_retraction_direction": spec["power_loss_retraction_direction"],
            "power_loss_retract_joints": mjcf.get("power_loss_retract_joints", []),
            "has_magnetic_breakaway": has_bw,
            "magnetic_breakaway_threshold_n": bw_thresh,
            "bladder_pressure_cap_kpa": mjcf.get("bladder_pressure_cap_kpa"),
            "has_spatial_tendons": bool(mjcf.get("has_spatial_tendons", False)),
            "passive_safety_features": list(modes_raw["standard_tabbed"]["passive_safety_features"]),
            "washdown_and_cassette_modularity": dict(spec["washdown"]),
        },
        "open_hardware_assumptions": dict(spec["open_hardware"]),
        "simulation_summary": sim_summary,
    }
    return validate_machine_profile(profile, expected_machine_id=key)


def _pending_reviewer() -> dict[str, Any]:
    return {
        "identity": "unassigned_owner_review_pending",
        "role": "pending_owner",
        "status": "pending_owner_review",
        "reviewed_at": None,
    }


def build_subsystem_evidence(mid: str, raw: dict[str, Any]) -> dict[str, Any]:
    """Build and validate a ``machines/<id>/subsystem-evidence.json`` ledger from verified telemetry."""
    key = mid.strip().lower()
    spec = MACHINE_CATALOG_SPECS[key]
    std = raw["modes"]["standard_tabbed"]
    idx = raw["modes"]["indexed_cassette"]
    mjcf = raw["mjcf_compile"]
    settle = raw["motors_off_settle"]
    audit = raw["mjcf_audit"]
    gauntlet = raw["gauntlet"]
    is_gauntlet = gauntlet["scope"] == "full_gauntlet_3_phantom_sizes"
    electronics_req = bool(spec["open_hardware"]["electronics_required"])

    sim_sub_status = "verified_in_cad_and_mujoco" if is_gauntlet else "verified_in_cad_and_mjcf_settle"
    per_sz = gauntlet.get("per_phantom_size", {})

    # Compute honest protective-function simulation checks (never asserting hardware measurement!)
    if is_gauntlet:
        peak_pinch = round(max(float(v["peak_pinch_opposing_force_n"]) for v in per_sz.values()), 3)
        peak_eff = round(max(float(v["peak_effector_phantom_normal_n"]) for v in per_sz.values()), 3)
        peak_obs = round(max(float(v["intrusion_peak_obstacle_n"]) for v in per_sz.values()), 3)
        post_trip = round(max(float(v["intrusion_post_trip_obstacle_n"]) for v in per_sz.values()), 3)
        post_cut_peak = round(
            max(float(v["post_cut_peak_moving_contact_n"] or 0.0) for v in per_sz.values()), 3
        )
        post_cut_imp = round(max(float(v["post_cut_impulse_ns"] or 0.0) for v in per_sz.values()), 4)
        bw_tripped_all = all(bool(v["intrusion_breakaway_tripped"]) for v in per_sz.values())
        pinch_sim = {
            "status": "simulated_pass",
            "metrics": {
                "peak_pinch_opposing_force_n": peak_pinch,
                "peak_effector_phantom_normal_n": peak_eff,
                "intrusion_peak_obstacle_n": peak_obs,
                "intrusion_post_trip_obstacle_n": post_trip,
                "magnetic_breakaway_tripped_all_sizes": bw_tripped_all if mjcf.get("breakaway_welds") else None,
            },
            "summary": (
                "Passed MuJoCo 4.1.0 opposing-pinch and workspace-intrusion force-cap/breakaway checks "
                "across all 3 nonliving phantom sizes (simulation only)."
            ),
        }
        retract_sim = {
            "status": "simulated_pass",
            "metrics": {
                "retraction_direction": spec["power_loss_retraction_direction"],
                "retract_joints": mjcf.get("power_loss_retract_joints", []),
                "post_cut_peak_moving_contact_n": post_cut_peak,
                "post_cut_impulse_ns": post_cut_imp,
                "phantom_sizes_passed": f"{gauntlet['passed_gauntlets']}/{gauntlet['total_gauntlets']}",
            },
            "summary": (
                "Verified passive retraction away from nonliving phantom under true zeroed actuator gains/biases "
                "in fault_mid_cycle_power_loss across all 3 phantom sizes (simulation only)."
            ),
        }
    else:
        pinch_sim = {
            "status": "compile_and_settle_only",
            "metrics": {
                "cad_min_moving_clearance_mm": std.get("min_moving_clearance_mm"),
                "mjcf_motors_off_settle": settle["status"],
            },
            "summary": (
                "B-Rep motion clearance and motors_off static settle verified; dynamic phantom pinch/intrusion "
                "gauntlets have NOT been run on this machine yet (compile_and_settle_only)."
            ),
        }
        retract_sim = {
            "status": "compile_and_settle_only",
            "metrics": {
                "retraction_direction": spec["power_loss_retraction_direction"],
                "retract_joints": mjcf.get("power_loss_retract_joints", []),
                "mjcf_motors_off_settle": settle["status"],
            },
            "summary": (
                "Static motors_off passive settle verified NaN-free; dynamic mid-cycle power-loss cut scenario "
                "has NOT been executed on this machine yet (compile_and_settle_only)."
            ),
        }

    # E-stop latency
    if not electronics_req:
        estop_sim = {
            "status": "not_applicable",
            "metrics": {"electronics_required": False, "active_actuator_count": 0},
            "summary": "Purely mechanical zero-electronics design (no powered electrical E-stop relay).",
        }
        estop_hw_note = (
            "Unmeasured: zero-electronics architecture has no electrical E-stop circuit; physical caregiver "
            "release/spring-return stopping time remains unmeasured on hardware."
        )
    elif key == "m10":
        estop_sim = {
            "status": "cad_kinematic_only",
            "metrics": {"mechanical_pallet_stop_blocker_cad_verified": True},
            "summary": (
                "Physical B-Rep mechanical E-stop pallet stop-pin geometry verified in CadQuery; electrical "
                "E-stop relay and dynamic stopping latency are NOT simulated or measured."
            ),
        }
        estop_hw_note = (
            "Unmeasured: requires dedicated hardwired safety-relay E-stop latency and conveyor braking bench test."
        )
    else:
        estop_sim = {
            "status": "not_simulated",
            "metrics": {"active_actuator_count": int(std["actuator_count"])},
            "summary": "Electrical E-stop relay latency is not modeled in CAD/MuJoCo (power cut is modeled as instantaneous gain zeroing).",
        }
        estop_hw_note = (
            "Unmeasured: requires dedicated hardware E-stop relay, motor-drive safe-torque-off, and stopping-time bench test."
        )

    # Scald / pressure cutoff
    bladder_cap = mjcf.get("bladder_pressure_cap_kpa")
    if bladder_cap is not None:
        scald_sim = {
            "status": "simulated_pass" if is_gauntlet else "cad_kinematic_only",
            "metrics": {"bladder_relief_pressure_cap_kpa": float(bladder_cap)},
            "summary": (
                f"Low-pressure silicone bladder actuator force-limited in MuJoCo to <= {bladder_cap:.1f} kPa "
                "over CAD 3-chamber area (simulation assumption; no physical valve bench curve)."
            ),
        }
        scald_hw_note = (
            "Unmeasured: requires physical pressure-relief valve cracking/reseat hysteresis, burst margin, and thermal bench tests."
        )
    elif spec["has_wash_manifold"]:
        scald_sim = {
            "status": "cad_kinematic_only",
            "metrics": {"wash_dry_manifold_envelope_cad_verified": True},
            "summary": (
                "Warm-mist spray bar, laminar air-knife duct, and thermostatic mixing valve envelopes modeled geometrically in CAD; "
                "fluid/thermal scald dynamics are NOT simulated."
            ),
        }
        scald_hw_note = (
            "Unmeasured: requires physical thermostatic mixing valve thermal-drift, scald-cutoff, and air-temperature bench testing."
        )
    else:
        scald_sim = {
            "status": "not_applicable",
            "metrics": {"has_pressurized_wash_or_bladder": False},
            "summary": "Architecture uses dry/pre-moistened continuous wipe-web without pressurized pneumatic bladders or heated wash manifold.",
        }
        scald_hw_note = (
            "Unmeasured: no heated wash or pneumatic lift subsystem in nominal concept; any future heater/spray addition requires full scald/pressure bench qualification."
        )

    # UV shutter interlock
    if spec["has_uv_shutter"]:
        uv_sim = {
            "status": "cad_kinematic_only",
            "metrics": {"dual_mechanical_uv_cams_cad_verified": True},
            "summary": (
                "Dual independent 3D B-Rep steel cams (canopy-hinge + under-bed occupancy-weight) verified geometrically "
                "to block shutter opening whenever canopy > 0.5 deg or bed_occupancy_kg > 0 kg; UV-C optics/leakage NOT simulated."
            ),
        }
        uv_hw_note = (
            "Unmeasured: requires physical UV-C radiometer leakage testing, mechanical weight-cam threshold calibration, and bioburden bench validation."
        )
    else:
        uv_sim = {
            "status": "not_applicable",
            "metrics": {"has_uv_sanitization_lamp": False},
            "summary": "Architecture does not include a UV sanitization lamp or shutter subsystem.",
        }
        uv_hw_note = "Unmeasured: no UV sanitization hardware is included in this machine concept."

    # Sanitization barrier
    san_sim = {
        "status": "cad_kinematic_only",
        "metrics": {
            "washdown_tier": spec["washdown"]["tier"],
            "removable_wipe_web_cassette": spec["washdown"]["removable_wipe_web_cassette"],
            "seamless_washdown_bed": spec["washdown"]["seamless_washdown_bed"],
            "removable_sealed_waste_unit": spec["washdown"]["removable_sealed_waste_unit"],
        },
        "summary": spec["sanitization_barrier_summary"] + " (Geometric CAD study only; microbiology/cleanability NOT simulated.)",
    }

    evidence = {
        "schema": EVIDENCE_SCHEMA,
        "schema_version": 1,
        "ledger_id": f"{key}-stage2-evidence-v1",
        "machine_id": key,
        "stage": "stage1_simulation_and_stage2_unmeasured_hardware",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "reviewer_gate": {
            "owner_review_status": "pending_owner_review",
            "reviewed_by": "unassigned_owner_review_pending",
            "reviewed_at": None,
            "agent_run_analyses_only": True,
        },
        "subsystems": {
            "structure_and_bed": [
                {
                    "candidate_id": f"{key}-struct-bed-01",
                    "name": f"{key.upper()} structural frame, bed deck, and containment bolsters",
                    "hardware_status": "unmeasured",
                    "simulation_verification": {
                        "status": sim_sub_status,
                        "scope_note": "Exact CadQuery B-Rep solid validity, connectivity, keep-out clearances, and MuJoCo static/drop audit.",
                        "metrics": {
                            "bom_part_count_std": int(std["part_count"]),
                            "connectivity_components": int(std["connectivity_components"]),
                            "floor_clip_count": int(std["floor_clip_count"]),
                            "total_mass_kg": round(float(std["total_estimated_mass_kg"]), 3),
                            "mjcf_audit_status": audit["status"],
                            "mjcf_max_hull_verts": int(mjcf["max_collision_hull_verts"]),
                        },
                    },
                    "bench_measurements": [],
                    "open_risks": [
                        "Structural static/fatigue load testing and fastener torque retention unmeasured",
                        "Tipping stability and elastomer pad cleanability unmeasured on hardware",
                    ],
                    "notes": "Volumetric B-Rep mass and MuJoCo collision hulls verified in simulation only.",
                }
            ],
            "actuation_and_kinematics": [
                {
                    "candidate_id": f"{key}-act-kin-01",
                    "name": f"{key.upper()} kinematic mechanism and drive architecture ({spec['archetype_label']})",
                    "hardware_status": "unmeasured",
                    "simulation_verification": {
                        "status": sim_sub_status,
                        "scope_note": (
                            "Dual-mode CAD motion sweep + full 3-phantom MuJoCo gauntlets."
                            if is_gauntlet
                            else "Dual-mode CAD motion sweep + MuJoCo compile and motors_off settle only."
                        ),
                        "metrics": {
                            "active_dof_standard_tabbed": int(std["active_dof"]),
                            "active_dof_indexed_cassette": int(idx["active_dof"]),
                            "manual_dof": int(std["manual_dof"]),
                            "moving_mass_in_occupant_zone_kg": round(float(std["overhead_moving_mass_kg"]), 3),
                            "gauntlet_scope": gauntlet["scope"],
                        },
                    },
                    "bench_measurements": [],
                    "open_risks": list(spec["open_hardware"]["unmeasured_hardware_dependencies"]),
                    "notes": "Simulation kinematics and MuJoCo joint actuation do not certify physical drive torque, wear, or safety.",
                }
            ],
            "wipe_wash_dry": [
                {
                    "candidate_id": f"{key}-wipe-wash-01",
                    "name": f"{key.upper()} continuous wipe-web cassette and cleaning path",
                    "hardware_status": "unmeasured",
                    "simulation_verification": {
                        "status": "verified_in_cad_only",
                        "scope_note": "B-Rep cassette envelope, ratchet geometry, and perineal corridor clearances verified in CadQuery.",
                        "metrics": {
                            "removable_wipe_web_cassette": spec["washdown"]["removable_wipe_web_cassette"],
                            "has_wash_dry_manifold": spec["has_wash_manifold"],
                        },
                    },
                    "bench_measurements": [],
                    "open_risks": [
                        "Wet non-woven wipe web tension, tearing, and skin friction unmeasured",
                        "Actual cleaning efficacy and drying airflow unmeasured",
                    ],
                    "notes": "No hygiene or clinical skin-contact performance is claimed.",
                }
            ],
            "diaper_and_waste": [
                {
                    "candidate_id": f"{key}-diaper-waste-01",
                    "name": f"{key.upper()} dual-mode diaper handling and waste containment",
                    "hardware_status": "unmeasured",
                    "simulation_verification": {
                        "status": "verified_in_cad_and_mujoco" if is_gauntlet else "verified_in_cad_only",
                        "scope_note": (
                            "Both standard_tabbed and indexed_cassette CAD builds pass; hinged-flap diaper proxy simulated in MuJoCo across all 3 phantom sizes."
                            if is_gauntlet
                            else "Both standard_tabbed and indexed_cassette CAD builds pass; dynamic phantom/diaper-proxy MuJoCo gauntlets have not been run yet (compile_and_settle_only)."
                        ),
                        "metrics": {
                            "standard_tabbed_cad": std["status"],
                            "indexed_cassette_cad": idx["status"],
                            "removable_sealed_waste_unit": spec["washdown"]["removable_sealed_waste_unit"],
                        },
                    },
                    "bench_measurements": [],
                    "open_risks": [
                        "Real deformable diaper tab peel/adhesion variability unmeasured",
                        "Waste-bag odor containment and bio-seal durability unmeasured",
                    ],
                    "notes": "Hinged-flap rigid/flexcomp proxies are simplified simulation abstractions.",
                }
            ],
            "sensing_and_interlocks": [
                {
                    "candidate_id": f"{key}-sense-interlock-01",
                    "name": f"{key.upper()} mechanical interlocks, keep-out boundaries, and breakaway protection",
                    "hardware_status": "unmeasured",
                    "simulation_verification": {
                        "status": sim_sub_status,
                        "scope_note": (
                            "Geometric keep-out exclusions, physical interlock B-Rep geometry, and non-masked MuJoCo SafetyMonitorRig collision monitoring."
                            if is_gauntlet
                            else "Geometric keep-out exclusions, physical interlock B-Rep geometry, and MJCF compile/motors_off settle only (dynamic SafetyMonitorRig gauntlets not yet run)."
                        ),
                        "metrics": {
                            "has_magnetic_breakaway": bool(mjcf.get("breakaway_welds")),
                            "has_uv_shutter_interlock": spec["has_uv_shutter"],
                            "cad_head_keepout_mm": _extract_keepout_min(std.get("worst_keepout_clearances", []), "head"),
                            "cad_torso_keepout_mm": _extract_keepout_min(std.get("worst_keepout_clearances", []), "torso"),
                        },
                    },
                    "bench_measurements": [],
                    "open_risks": [
                        "No perception/vision localization accuracy is measured or claimed in this repo",
                        "All physical switch, interlock, and breakaway repeatability values remain unmeasured",
                    ],
                    "notes": "Hardware sensing and interlock reliability require physical bench qualification.",
                }
            ],
        },
        "protective_functions_and_stopping": {
            "separate_from_task_benchmarks": True,
            "ordinary_task_benchmarks_accepted_as_proof": False,
            "functions": {
                "pinch_force_limit": {
                    "applicable_to_architecture": True,
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": (
                        "Unmeasured: requires calibrated load-cell pinch and breakaway pull-off bench testing "
                        "across worst-case stroke poses and manufacturing tolerances."
                    ),
                    "simulation_check": pinch_sim,
                    "reviewer": _pending_reviewer(),
                },
                "power_loss_retraction": {
                    "applicable_to_architecture": True,
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": (
                        "Unmeasured: requires physical power-cut / spring-return / counterweight retraction tests "
                        "across friction, wear, and inclined-floor conditions."
                    ),
                    "simulation_check": retract_sim,
                    "reviewer": _pending_reviewer(),
                },
                "e_stop_latency": {
                    "applicable_to_architecture": electronics_req,
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": estop_hw_note,
                    "simulation_check": estop_sim,
                    "reviewer": _pending_reviewer(),
                },
                "scald_pressure_cutoff": {
                    "applicable_to_architecture": bool(spec["has_wash_manifold"] or bladder_cap is not None),
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": scald_hw_note,
                    "simulation_check": scald_sim,
                    "reviewer": _pending_reviewer(),
                },
                "uv_shutter_interlock": {
                    "applicable_to_architecture": bool(spec["has_uv_shutter"]),
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": uv_hw_note,
                    "simulation_check": uv_sim,
                    "reviewer": _pending_reviewer(),
                },
                "sanitization_barrier": {
                    "applicable_to_architecture": True,
                    "hardware_status": "unmeasured",
                    "hardware_evidence_source_type": "none",
                    "hardware_bench_measurements": [],
                    "hardware_notes": (
                        "Unmeasured: requires physical bio-soil cleanability, seal ingress, and microbiological "
                        "swab/log-reduction bench verification."
                    ),
                    "simulation_check": san_sim,
                    "reviewer": _pending_reviewer(),
                },
            },
        },
        "notes": (
            f"Honest Stage 1 simulation + Stage 2 unmeasured-hardware subsystem evidence ledger for {key.upper()} "
            f"({spec['short_name']}). Simulation verification in CadQuery/MuJoCo never substitutes for physical "
            "safety bench evidence, regulatory review, or owner sign-off."
        ),
    }
    return validate_subsystem_evidence(evidence, expected_machine_id=key)


def generate_ledgers_from_telemetry(telemetry_path: Path, root: Path) -> dict[str, dict[str, dict[str, Any]]]:
    """Generate and validate all 14 profile.json and subsystem-evidence.json files from collected telemetry."""
    raw = loads_strict_json(telemetry_path.read_text(encoding="utf-8"), source=telemetry_path.name)
    machines = raw.get("machines")
    if not isinstance(machines, dict):
        raise SchemaValidationError("Telemetry JSON must contain a 'machines' object")

    for mid in EXPECTED_MACHINE_IDS:
        if mid not in machines:
            raise SchemaValidationError(f"Telemetry missing required machine {mid!r}")
        m_dir = root / "machines" / mid
        prof = build_machine_profile(mid, machines[mid])
        evid = build_subsystem_evidence(mid, machines[mid])
        write_json_clean(m_dir / "profile.json", prof)
        write_json_clean(m_dir / "subsystem-evidence.json", evid)

    return validate_all_machine_ledgers(root)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.ledger",
        description="Stdlib-only validator and generator for M01..M14 machine profiles and subsystem evidence ledgers.",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    parser.add_argument("--check", action="store_true", help="Validate all 14 profile.json and subsystem-evidence.json files")
    parser.add_argument(
        "--generate-from",
        type=Path,
        default=None,
        help="Generate all 14 profile.json and subsystem-evidence.json files from a collected telemetry JSON file",
    )
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else Path(__file__).resolve().parents[2]

    try:
        if args.generate_from is not None:
            res = generate_ledgers_from_telemetry(args.generate_from, base)
            print(
                json.dumps(
                    {
                        "status": "generated",
                        "profiles_validated": len(res["profiles"]),
                        "evidences_validated": len(res["evidences"]),
                    },
                    indent=2,
                )
            )
            return 0

        res = validate_all_machine_ledgers(base)
        print(
            json.dumps(
                {
                    "status": "verified",
                    "profiles_validated": len(res["profiles"]),
                    "evidences_validated": len(res["evidences"]),
                },
                indent=2,
            )
        )
        return 0
    except (SchemaValidationError, FileNotFoundError, KeyError, OSError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = [
    "COMPILE_AND_SETTLE_ONLY_MACHINE_IDS",
    "EVIDENCE_SCHEMA",
    "EXPECTED_MACHINE_IDS",
    "FORBIDDEN_PATH_RE",
    "GAUNTLET_MACHINE_IDS",
    "MACHINE_CATALOG_SPECS",
    "PROFILE_SCHEMA",
    "REQUIRED_PROTECTIVE_FUNCTIONS",
    "REQUIRED_SUBSYSTEM_CATEGORIES",
    "REQUIRED_STATUS_BOUNDARY",
    "build_machine_profile",
    "build_subsystem_evidence",
    "find_host_path_leaks",
    "generate_ledgers_from_telemetry",
    "load_machine_profile",
    "load_subsystem_evidence",
    "loads_strict_json",
    "validate_all_machine_ledgers",
    "validate_machine_profile",
    "validate_no_host_paths",
    "validate_subsystem_evidence",
    "write_json_clean",
]
