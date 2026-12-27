"""Stdlib-only schema validation for hardware references, phantom definitions,
honest status boundaries, and machine build reports.

This module intentionally uses zero third-party imports so CI and users can
validate configuration and evidence ledgers with stock ``python3``.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

REQUIRED_STATUS_BOUNDARY = {
    "simulation_only": True,
    "physical_operation_authorized": False,
    "manufacturing_release": False,
    "human_review_required": True,
    "ordinary_task_benchmarks_accepted_as_proof": False,
}

VALID_DIAPER_MODES = ("standard_tabbed", "indexed_cassette")
VALID_PHANTOM_PROFILES = ("newborn_p05", "nominal_12m", "toddler_p95")
# Canonical ordered tuple of all 10 residential bench-prototype & safety-schematic machines (7 Tier A + 3 Tier B)
BENCH_PACK_MACHINES: tuple[str, ...] = ("m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13", "m01", "m03")
VALID_PART_CATEGORIES = (
    "stock",
    "fabricated-study",
    "printable-study",
    "elastomer-study",
    "purchased-envelope",
    "keepout-reference",
)


class SchemaValidationError(ValueError):
    """Raised when a JSON schema or honest-boundary invariant fails."""


def _assert_finite_positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SchemaValidationError(f"{name} must be a finite number, got {type(value).__name__}")
    val = float(value)
    if not math.isfinite(val) or val <= 0.0:
        raise SchemaValidationError(f"{name} must be finite and > 0, got {value}")
    return val


def validate_status_boundary(boundary: dict[str, Any], *, require_all: bool = True) -> None:
    """Enforce honest simulation-only / non-clinical / non-authorized flags."""
    if not isinstance(boundary, dict):
        raise SchemaValidationError("status_boundary must be a JSON object")
    keys = REQUIRED_STATUS_BOUNDARY.keys() if require_all else boundary.keys()
    for key in keys:
        if key in REQUIRED_STATUS_BOUNDARY:
            expected = REQUIRED_STATUS_BOUNDARY[key]
            actual = boundary.get(key)
            if actual is not expected:
                raise SchemaValidationError(
                    f"status_boundary.{key} must be {expected!r}, got {actual!r}"
                )


def validate_hardware_reference(data: dict[str, Any]) -> dict[str, Any]:
    """Validate configs/hardware_reference.json separation of facts, nulls, and assumptions."""
    if not isinstance(data, dict):
        raise SchemaValidationError("hardware_reference must be a JSON object")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("hardware_reference.schema_version must be 1")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    facts = data.get("sourced_catalog_facts")
    if not isinstance(facts, dict) or not facts:
        raise SchemaValidationError("sourced_catalog_facts must be a non-empty object")
    for name, entry in facts.items():
        if not isinstance(entry, dict) or not entry.get("source_note"):
            raise SchemaValidationError(f"sourced_catalog_facts.{name} must include a source_note")

    unmeasured = data.get("unmeasured_fields")
    if not isinstance(unmeasured, dict) or not unmeasured:
        raise SchemaValidationError("unmeasured_fields must be a non-empty object")
    for field_name, val in unmeasured.items():
        if val is not None:
            raise SchemaValidationError(
                f"unmeasured_fields.{field_name} must remain null until backed by in-repo measurement"
            )

    assumptions = data.get("nominal_simulation_assumptions")
    if not isinstance(assumptions, dict) or assumptions.get("assumption_only") is not True:
        raise SchemaValidationError("nominal_simulation_assumptions.assumption_only must be true")
    for key, val in assumptions.items():
        if key == "assumption_only":
            continue
        _assert_finite_positive(val, f"nominal_simulation_assumptions.{key}")
    return data


def validate_phantom_config(data: dict[str, Any]) -> dict[str, Any]:
    """Validate configs/phantom_nominal.json."""
    if not isinstance(data, dict):
        raise SchemaValidationError("phantom_nominal must be a JSON object")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("phantom_nominal.schema_version must be 1")
    boundary = data.get("status_boundary", {})
    if boundary.get("simulation_only") is not True or boundary.get("not_clinical_specification") is not True:
        raise SchemaValidationError("phantom_nominal must declare simulation_only and not_clinical_specification")
    if boundary.get("physical_operation_authorized") is not False:
        raise SchemaValidationError("phantom_nominal.status_boundary.physical_operation_authorized must be false")

    profiles = data.get("profiles")
    if not isinstance(profiles, dict):
        raise SchemaValidationError("phantom_nominal.profiles must be an object")
    for profile_id in VALID_PHANTOM_PROFILES:
        if profile_id not in profiles:
            raise SchemaValidationError(f"Missing phantom profile {profile_id!r}")
        p = profiles[profile_id]
        for key in (
            "total_length_mm",
            "total_mass_kg",
            "head_diameter_mm",
            "head_length_mm",
            "torso_length_mm",
            "torso_width_mm",
            "torso_depth_mm",
            "pelvis_length_mm",
            "pelvis_width_mm",
            "pelvis_depth_mm",
            "thigh_length_mm",
            "thigh_diameter_mm",
            "shin_length_mm",
            "shin_diameter_mm",
            "arm_length_mm",
            "arm_diameter_mm",
        ):
            _assert_finite_positive(p.get(key), f"profiles.{profile_id}.{key}")

    diaper = data.get("diaper_proxy")
    if not isinstance(diaper, dict):
        raise SchemaValidationError("phantom_nominal.diaper_proxy must be an object")
    for mode in VALID_DIAPER_MODES:
        if mode not in diaper:
            raise SchemaValidationError(f"Missing diaper_proxy mode {mode!r}")
        for key in ("core_length_mm", "core_width_mm", "core_thickness_mm", "wing_span_mm"):
            _assert_finite_positive(diaper[mode].get(key), f"diaper_proxy.{mode}.{key}")
    return data


def load_json_validated(path: Path, validator) -> dict[str, Any]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    return validator(raw)


def validate_build_report(report: dict[str, Any]) -> None:
    """Stdlib validation of a generated CAD report.json including fail-closed export gating."""
    if not isinstance(report, dict):
        raise SchemaValidationError("report must be a JSON object")
    validate_status_boundary(report.get("status_boundary", {}), require_all=True)
    status = report.get("status")
    if status not in ("pass", "fail"):
        raise SchemaValidationError(f"report.status must be 'pass' or 'fail', got {status!r}")
    fab = report.get("fabrication_exports")
    if status == "fail" and fab is not False:
        raise SchemaValidationError("Failed build report MUST have fabrication_exports == false")
    artifacts = report.get("artifacts", [])
    if status == "fail":
        for item in artifacts:
            p = item.get("path", "")
            if p.endswith((".step", ".stl", ".dxf")):
                raise SchemaValidationError(
                    f"Fail-closed violation: failed build emitted fabrication artifact {p!r}"
                )
