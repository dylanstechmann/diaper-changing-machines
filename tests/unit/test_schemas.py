"""Stdlib-only unit tests for core schemas, hardware references, phantom config,
and fail-closed report invariants. Must run with stock ``python3`` (zero third-party deps)."""

from __future__ import annotations

import copy
import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines import STATUS_BOUNDARY  # noqa: E402
from diaper_machines.schemas import (  # noqa: E402
    SchemaValidationError,
    load_json_validated,
    validate_build_report,
    validate_hardware_reference,
    validate_phantom_config,
    validate_status_boundary,
)


class StdlibSchemaTests(unittest.TestCase):
    def test_top_level_import_stays_stdlib_only(self):
        self.assertTrue(STATUS_BOUNDARY["simulation_only"])
        self.assertFalse(STATUS_BOUNDARY["physical_operation_authorized"])
        self.assertFalse(STATUS_BOUNDARY["manufacturing_release"])
        self.assertTrue(STATUS_BOUNDARY["human_review_required"])
        self.assertFalse(STATUS_BOUNDARY["ordinary_task_benchmarks_accepted_as_proof"])

    def test_hardware_reference_config_is_valid(self):
        hw = load_json_validated(ROOT / "configs" / "hardware_reference.json", validate_hardware_reference)
        self.assertIn("extrusion_3030_nominal_mm", hw["sourced_catalog_facts"])
        self.assertTrue(all(v is None for v in hw["unmeasured_fields"].values()))
        self.assertTrue(hw["nominal_simulation_assumptions"]["assumption_only"])

    def test_hardware_reference_rejects_unmeasured_claims_or_boundary_tampering(self):
        hw = json.loads((ROOT / "configs" / "hardware_reference.json").read_text(encoding="utf-8"))

        bad_unmeasured = copy.deepcopy(hw)
        bad_unmeasured["unmeasured_fields"]["vision_localization_accuracy_mm"] = 1.5
        with self.assertRaises(SchemaValidationError):
            validate_hardware_reference(bad_unmeasured)

        bad_auth = copy.deepcopy(hw)
        bad_auth["status_boundary"]["physical_operation_authorized"] = True
        with self.assertRaises(SchemaValidationError):
            validate_hardware_reference(bad_auth)

        bad_assumption = copy.deepcopy(hw)
        bad_assumption["nominal_simulation_assumptions"]["max_manual_fold_handle_effort_n"] = -5.0
        with self.assertRaises(SchemaValidationError):
            validate_hardware_reference(bad_assumption)

    def test_phantom_nominal_config_is_valid_and_bounded(self):
        ph = load_json_validated(ROOT / "configs" / "phantom_nominal.json", validate_phantom_config)
        self.assertEqual(set(ph["profiles"].keys()), {"newborn_p05", "nominal_12m", "toddler_p95"})
        self.assertEqual(set(ph["diaper_proxy"].keys()), {"standard_tabbed", "indexed_cassette"})
        self.assertLess(ph["profiles"]["newborn_p05"]["total_length_mm"], ph["profiles"]["nominal_12m"]["total_length_mm"])
        self.assertLess(ph["profiles"]["nominal_12m"]["total_length_mm"], ph["profiles"]["toddler_p95"]["total_length_mm"])

    def test_phantom_config_rejects_clinical_specification_claim(self):
        ph = json.loads((ROOT / "configs" / "phantom_nominal.json").read_text(encoding="utf-8"))
        ph["status_boundary"]["not_clinical_specification"] = False
        with self.assertRaises(SchemaValidationError):
            validate_phantom_config(ph)

    def test_build_report_validator_enforces_fail_closed_export_gating(self):
        valid_pass = {
            "status": "pass",
            "status_boundary": dict(STATUS_BOUNDARY),
            "fabrication_exports": True,
            "artifacts": [{"path": "builds/m11/x/exports/assembly.step"}],
        }
        validate_build_report(valid_pass)

        valid_fail = {
            "status": "fail",
            "status_boundary": dict(STATUS_BOUNDARY),
            "fabrication_exports": False,
            "artifacts": [{"path": "builds/m11/x/views/isometric.png"}],
        }
        validate_build_report(valid_fail)

        bad_fail_flag = copy.deepcopy(valid_fail)
        bad_fail_flag["fabrication_exports"] = True
        with self.assertRaises(SchemaValidationError):
            validate_build_report(bad_fail_flag)

        for leaked_ext in (".step", ".stl", ".dxf"):
            bad_leak = copy.deepcopy(valid_fail)
            bad_leak["artifacts"].append({"path": f"builds/m11/x/exports/leaked{leaked_ext}"})
            with self.assertRaises(SchemaValidationError):
                validate_build_report(bad_leak)

    def test_status_boundary_rejects_missing_or_wrong_flags(self):
        with self.assertRaises(SchemaValidationError):
            validate_status_boundary({"simulation_only": False})
        with self.assertRaises(SchemaValidationError):
            validate_status_boundary({"simulation_only": True})


if __name__ == "__main__":
    unittest.main()
