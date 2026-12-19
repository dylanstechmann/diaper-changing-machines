"""Stdlib-only unit tests for the M11 bench-prototype engineering package.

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

from diaper_machines.bench_pack import (  # noqa: E402
    BENCH_PACK_SCHEMA,
    render_m11_bench_pack_markdown,
    validate_m11_bench_pack,
)
from diaper_machines.bench_pack_m05 import (  # noqa: E402
    render_m05_bench_pack_markdown,
    validate_m05_bench_pack,
)
from diaper_machines.bench_pack_m14 import (  # noqa: E402
    render_m14_bench_pack_markdown,
    validate_m14_bench_pack,
)
from diaper_machines.ledger import REQUIRED_PROTECTIVE_FUNCTIONS, loads_strict_json  # noqa: E402
from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError  # noqa: E402


class StdlibM11BenchPackTests(unittest.TestCase):
    def test_zero_third_party_imports(self):
        for forbidden_pkg in ("cadquery", "OCP", "mujoco", "pydantic", "numpy", "scipy", "trimesh", "ezdxf"):
            self.assertNotIn(forbidden_pkg, sys.modules)

    def test_checked_in_m11_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m11" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M11_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m11/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M11_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m11/bench-prototype-pack.json")
        validate_m11_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m11_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"{st['stack_id']} did not pass WC bounds")

        # Verify critical backdrivable screw safety distinction
        screws = data["structural_and_drive_calculations"]["elevator_columns_and_backdrivability"]["leadscrew_options"]
        self.assertFalse(screws["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(screws["TR8x8_4start_pom_nut"]["backdrivable"])
        self.assertTrue(screws["SFU1204_ballscrew_recommended"]["backdrivable"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative test 1: marking a bench test measured must fail
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_meas)

        # Negative test 2: injecting synthetic bench measurements must fail
        bad_list = copy.deepcopy(data)
        bad_list["bench_test_protocol"][0]["bench_measurements"] = [{"peak_n": 9.4}]
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_list)

        # Negative test 3: injecting currency string must fail
        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$250 load cell"
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_curr)

        # Negative test 4: flipping status boundary must fail
        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["manufacturing_release"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_sb)

    def test_checked_in_m14_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m14" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M14_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m14/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M14_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m14/bench-prototype-pack.json")
        validate_m14_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m14")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m14_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M14 {st['stack_id']} did not pass WC bounds")

        # Verify critical wrap-wing torsion spring safety distinction (<= 12 N cap)
        springs = data["structural_and_drive_calculations"]["wrap_wing_torsion_spring_sizing"]["spring_options"]
        self.assertFalse(springs["SS302_d2.2mm_D13mm_4.0coils_uncalibrated"]["within_12n_tactile_cap"])
        self.assertTrue(springs["SS302_d1.8mm_D13mm_5.5coils_recommended"]["within_12n_tactile_cap"])
        self.assertTrue(springs["SS302_d1.6mm_D13mm_4.5coils_low_force"]["within_12n_tactile_cap"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative test 1: marking a bench test measured must fail
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_meas)

        # Negative test 2: injecting synthetic bench measurements must fail
        bad_list = copy.deepcopy(data)
        bad_list["bench_test_protocol"][0]["bench_measurements"] = [{"peak_n": 7.3}]
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_list)

        # Negative test 3: injecting currency string must fail
        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$120 force gauge"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_curr)

        # Negative test 4: flipping clamp hardware status or manufacturing_release must fail
        bad_clp = copy.deepcopy(data)
        bad_clp["structural_and_drive_calculations"]["dresser_edge_retention_clamps"]["hardware_status"] = "verified"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_clp)

        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["manufacturing_release"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_sb)

    def test_checked_in_m05_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m05" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M05_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m05/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M05_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m05/bench-prototype-pack.json")
        validate_m05_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m05")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m05_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M05 {st['stack_id']} did not pass WC bounds")

        # Verify wall-mount stud anchoring, single-strut failure, and SCARA lift backdrivability invariants
        loads = data["structural_and_drive_calculations"]
        anchors = loads["wall_stud_french_cleat_anchoring"]["anchor_options"]
        self.assertFalse(anchors["drywall_anchors_only_no_studs"]["safe_for_wall_mount"])
        self.assertTrue(anchors["4x_5_16_lag_bolts_2_studs_16in_OC"]["safe_for_wall_mount"])
        self.assertTrue(anchors["6x_5_16_lag_bolts_3_studs_16in_OC_recommended"]["safe_for_wall_mount"])
        self.assertTrue(loads["gas_strut_balance_and_failure_modes"]["cases"]["single_strut_rupture_1_strut"]["requires_mechanical_stow_latch"])
        self.assertFalse(loads["scara_vertical_lift_and_retract"]["leadscrew_options"]["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(loads["scara_vertical_lift_and_retract"]["leadscrew_options"]["SFU1204_ballscrew_or_TR8x8_recommended"]["backdrivable"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_meas)

        bad_wall = copy.deepcopy(data)
        bad_wall["structural_and_drive_calculations"]["wall_stud_french_cleat_anchoring"]["hardware_status"] = "certified"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_wall)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$300 pull tester"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_curr)

        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["physical_operation_authorized"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_sb)


if __name__ == "__main__":
    unittest.main()
