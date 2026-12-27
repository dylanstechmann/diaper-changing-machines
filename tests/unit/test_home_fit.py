"""Stdlib-only unit tests for analytical humanoid reference and two-track Home-Fit scorecard.

Must run cleanly under stock ``python3`` with zero third-party packages installed.
"""

from __future__ import annotations

import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines.benchmark.humanoid_reference import (  # noqa: E402
    HUMANOID_REFERENCE_SCHEMA,
    bilateral_arm_mass_kg,
    build_humanoid_failure_mode_matrix,
    get_humanoid_snapshot,
    single_arm_mass_kg,
    validate_humanoid_snapshot,
)
from diaper_machines.home_fit import (  # noqa: E402
    DOORWAY_MIN_DIM_LIMIT_MM,
    HOME_FIT_SCHEMA,
    MASS_TIER_SINGLE_PERSON_KG,
    render_home_fit_markdown,
    validate_home_fit_summary,
)
from diaper_machines.ledger import loads_strict_json  # noqa: E402
from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError  # noqa: E402


class StdlibHomeFitAndHumanoidReferenceTests(unittest.TestCase):
    def test_zero_third_party_imports(self):
        for forbidden_pkg in ("cadquery", "OCP", "mujoco", "pydantic", "numpy", "scipy", "trimesh"):
            self.assertNotIn(forbidden_pkg, sys.modules)

    def test_humanoid_analytical_snapshot_is_honest_and_derived(self):
        snap = get_humanoid_snapshot()
        self.assertEqual(snap["schema"], HUMANOID_REFERENCE_SCHEMA)
        self.assertTrue(snap["reference_only"])
        self.assertFalse(snap["measured_in_this_repo"])
        self.assertFalse(snap["cross_repo_sha_coupled"])
        self.assertEqual(snap["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertFalse(snap["anthro_01"]["caregiving_profile_present"])
        self.assertFalse(snap["pocket_pal"]["caregiving_profile_present"])
        self.assertAlmostEqual(bilateral_arm_mass_kg(), round(2.0 * single_arm_mass_kg(), 2), places=2)
        self.assertGreater(bilateral_arm_mass_kg(), 6.0)

        matrix = build_humanoid_failure_mode_matrix(m11_mass_kg=65.9, m14_mass_kg=19.7)
        self.assertEqual(len(matrix), 8)

        # Negative tests: claiming physical measurement or SHA coupling must fail
        for field_name, bad_val in (
            ("reference_only", False),
            ("measured_in_this_repo", True),
            ("cross_repo_sha_coupled", True),
        ):
            bad = copy.deepcopy(snap)
            bad[field_name] = bad_val
            with self.assertRaises(SchemaValidationError):
                validate_humanoid_snapshot(bad)

        bad_prot = copy.deepcopy(snap)
        bad_prot["anthro_01"]["protective_functions"]["e_stop_latency"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_humanoid_snapshot(bad_prot)

    def test_checked_in_home_fit_summary_and_markdown_match_and_verify_wave7_targets(self):
        json_path = ROOT / "machines" / "home-fit-summary.json"
        md_path = ROOT / "docs" / "HOME_FIT.md"
        self.assertTrue(json_path.is_file(), "Missing machines/home-fit-summary.json")
        self.assertTrue(md_path.is_file(), "Missing docs/HOME_FIT.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/home-fit-summary.json")
        validate_home_fit_summary(data, root=ROOT)
        self.assertEqual(data["schema"], HOME_FIT_SCHEMA)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_home_fit_markdown(data))

        by_id = {r["machine_id"]: r for r in data["machines"]}
        # Wave 7 verified Home CAD & stability upgrades:
        # 1. M14 under 23 kg single-person NIOSH carry benchmark + Tier A zero-electronics
        self.assertLess(by_id["m14"]["gates"]["total_mass_kg"], MASS_TIER_SINGLE_PERSON_KG)
        self.assertTrue(by_id["m14"]["gates"]["single_person_carryable"])
        self.assertEqual(by_id["m14"]["home_track"], "zero_electronics_home")
        self.assertEqual(by_id["m14"]["home_tier"], "Tier A")

        # 2. M08 passes standard 760 mm interior doorway + Tier A zero-electronics
        self.assertLessEqual(by_id["m08"]["gates"]["stowed_min_dim_mm"], DOORWAY_MIN_DIM_LIMIT_MM)
        self.assertTrue(by_id["m08"]["gates"]["doorway_pass"])
        self.assertEqual(by_id["m08"]["home_tier"], "Tier A")

        # 3. M11 passes doorway with 0.000 kg overhead moving mass + Tier A automated home
        self.assertEqual(by_id["m11"]["gates"]["overhead_moving_mass_kg"], 0.0)
        self.assertTrue(by_id["m11"]["gates"]["doorway_pass"])
        self.assertEqual(by_id["m11"]["home_track"], "automated_home")
        self.assertEqual(by_id["m11"]["home_tier"], "Tier A")

        # 4. M05 wall-mounted passes Tier A with floor-free French-cleat equilibrium check
        self.assertEqual(by_id["m05"]["home_tier"], "Tier A")
        self.assertEqual(by_id["m05"]["home_stability_sim"]["stability_scope"], "wall_stud_french_cleat_sim")
        self.assertLessEqual(by_id["m05"]["home_stability_sim"]["shear_equilibrium_error_pct"], 2.0)

        # 5. M06 splayed legs + fold-out telescoping outriggers lift tip margin >= 100 N into Tier A while keeping <= 15 kg IATA carry-on
        self.assertEqual(by_id["m06"]["home_tier"], "Tier A")
        self.assertGreaterEqual(by_id["m06"]["home_stability_sim"]["tip_threshold_n"], 100.0)
        self.assertLessEqual(by_id["m06"]["gates"]["total_mass_kg"], 15.0)
        self.assertTrue(by_id["m06"]["gates"]["doorway_pass"])

        # 6. M12 hollow 6061-T6 rear torque tubes + rear wall anti-tip brackets + tilt wheels promote M12 to Tier A (7th Tier A champion)
        self.assertEqual(by_id["m12"]["home_tier"], "Tier A")
        self.assertEqual(by_id["m12"]["home_track"], "automated_home")
        self.assertLessEqual(by_id["m12"]["gates"]["overhead_moving_mass_kg"], 0.75)
        self.assertGreaterEqual(by_id["m12"]["home_stability_sim"]["tip_threshold_n"], 100.0)
        self.assertTrue(by_id["m12"]["gates"]["doorway_pass"])

        # 7. M13, M01, and M03 doorway-passing Tier B residential architectures (honest OH mass > 0.75 kg)
        for tid in ("m13", "m01", "m03"):
            self.assertEqual(by_id[tid]["home_tier"], "Tier B", f"{tid} expected Tier B")
            self.assertEqual(by_id[tid]["home_track"], "automated_home")
            self.assertTrue(by_id[tid]["gates"]["doorway_pass"])
            self.assertLessEqual(by_id[tid]["gates"]["stowed_min_dim_mm"], DOORWAY_MIN_DIM_LIMIT_MM)
            self.assertGreater(by_id[tid]["gates"]["overhead_moving_mass_kg"], 0.75)
            self.assertGreaterEqual(by_id[tid]["home_stability_sim"]["tip_threshold_n"], 100.0)
            self.assertIn("(+ wall anti-tip brackets)", by_id[tid]["gates"]["stability_summary"])
        self.assertEqual(by_id["m01"]["gates"]["washdown_tier"], "medium")
        self.assertEqual(by_id["m03"]["gates"]["washdown_tier"], "medium")
        self.assertIn("astm_f2057", by_id["m01"]["operation"]["home_anchoring_feature"])
        self.assertIn("astm_f2057", by_id["m03"]["operation"]["home_anchoring_feature"])

        # 8. Commercial machines stay Tier C / not_home_class
        for cid in ("m04", "m07", "m10"):
            self.assertEqual(by_id[cid]["home_track"], "commercial_facility")
            self.assertEqual(by_id[cid]["home_tier"], "Tier C")

        # Negative tests: currency strings and tampered status boundary must fail
        bad_curr = copy.deepcopy(data)
        bad_curr["machines"][0]["gates"]["stability_summary"] = "Est. $450 USD hardware"
        with self.assertRaises(SchemaValidationError):
            validate_home_fit_summary(bad_curr)

        bad_ref = copy.deepcopy(data)
        bad_ref["humanoid_reference_rows"][0]["measured_in_this_repo"] = True
        with self.assertRaises(SchemaValidationError):
            validate_home_fit_summary(bad_ref)


if __name__ == "__main__":
    unittest.main()
