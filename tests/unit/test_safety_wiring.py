"""Stdlib-only unit tests for M11/M12/M14 hardware safety wiring netlists, vector SVGs,
and the parametric BTP-01..BTP-08 bench-test rig summary.

Must run cleanly under stock ``python3`` with zero third-party packages installed.
"""

from __future__ import annotations

import copy
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines.ledger import REQUIRED_PROTECTIVE_FUNCTIONS, loads_strict_json  # noqa: E402
from diaper_machines.safety_wiring import (  # noqa: E402
    BTP_TEST_RIG_SUMMARY_SCHEMA,
    SAFETY_SCHEMATIC_MACHINES,
    SAFETY_WIRING_SCHEMA,
    check_safety_wiring_artifacts,
    render_safety_schematic_svg,
    validate_btp_test_rig_summary,
    validate_safety_wiring,
)
from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError  # noqa: E402


class StdlibSafetyWiringAndTestRigTests(unittest.TestCase):
    def test_zero_third_party_imports(self):
        for forbidden_pkg in ("cadquery", "OCP", "mujoco", "pydantic", "numpy", "scipy", "trimesh", "ezdxf"):
            self.assertNotIn(forbidden_pkg, sys.modules)

    def test_checked_in_safety_wiring_svgs_rig_summary_and_docs_verify_cleanly(self):
        res = check_safety_wiring_artifacts(ROOT)
        self.assertEqual(res["status"], "verified")
        self.assertEqual(set(res["machines"].keys()), set(SAFETY_SCHEMATIC_MACHINES))
        self.assertEqual(len(SAFETY_SCHEMATIC_MACHINES), 10)
        self.assertEqual(res["virtual_rehearsals"], "30/30")

        seen_titles: set[str] = set()
        for mid in SAFETY_SCHEMATIC_MACHINES:
            jp = ROOT / "machines" / mid / "safety-wiring.json"
            sp = ROOT / "web" / "schematics" / f"{mid}_safety_schematic.svg"
            data = loads_strict_json(jp.read_text(encoding="utf-8"), source=str(jp.name))
            validate_safety_wiring(data, expected_machine_id=mid, root=ROOT)
            self.assertEqual(data["schema"], SAFETY_WIRING_SCHEMA)
            self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
            self.assertEqual(data["hardware_status"], "unmeasured")
            self.assertEqual(data["bench_measurements"], [])
            svg_txt = sp.read_text(encoding="utf-8")
            self.assertEqual(svg_txt, render_safety_schematic_svg(data))

            # Parse SVG XML and verify unique machine title and TP1..TP6 presence
            svg_root = ET.fromstring(svg_txt)
            title_el = svg_root.find("{http://www.w3.org/2000/svg}title")
            self.assertIsNotNone(title_el)
            title_txt = (title_el.text or "").strip()
            self.assertTrue(title_txt.startswith(f"{data['code']} "), f"{mid} SVG title missing code prefix: {title_txt!r}")
            self.assertNotIn(title_txt, seen_titles, f"Duplicate SVG title: {title_txt!r}")
            seen_titles.add(title_txt)
            all_svg_text = " ".join(svg_root.itertext())
            for tp in data["test_points"]:
                self.assertIn(tp["tp_id"], all_svg_text, f"{mid} SVG missing {tp['tp_id']}")
            for comp in data["components"]:
                self.assertIn(comp["id"], all_svg_text, f"{mid} SVG missing component {comp['id']}")

            mapped = {b["maps_to_protective_function"] for b in data["btp_traceability"] if b["maps_to_protective_function"]}
            self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))

            # Negative test 1: marking a safety-critical net bypassable by firmware must fail
            bad_net = copy.deepcopy(data)
            for net in bad_net["nets"]:
                if net["safety_critical"]:
                    net["bypassable_by_firmware"] = True
                    break
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_net)

            # Negative test 1b: marking ALL nets non-safety-critical must fail
            bad_all_non_safe = copy.deepcopy(data)
            for net in bad_all_non_safe["nets"]:
                net["safety_critical"] = False
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_all_non_safe)

            # Negative test 1c: mismatched code or dangling test_point ref must fail
            bad_code = copy.deepcopy(data)
            bad_code["code"] = "M99"
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_code)

            bad_tp = copy.deepcopy(data)
            bad_tp["btp_traceability"][0]["test_points"] = ["TP99"]
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_tp)

            bad_svg_p = copy.deepcopy(data)
            bad_svg_p["schematic_svg_path"] = "web/schematics/wrong.svg"
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_svg_p)

            if mid in ("m01", "m03"):
                bad_vnet = copy.deepcopy(data)
                bad_vnet["btp_traceability"][0]["verified_nets"] = ["NET-DANGLING-999"]
                with self.assertRaises(SchemaValidationError):
                    validate_safety_wiring(bad_vnet)

            # Negative test 2: requiring firmware in FMEA must fail
            bad_fmea = copy.deepcopy(data)
            bad_fmea["single_fault_fmea"][0]["firmware_required"] = True
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_fmea)

            # Negative test 3: marking BTP measured or injecting currency/host path must fail
            bad_meas = copy.deepcopy(data)
            bad_meas["btp_traceability"][0]["hardware_status"] = "measured"
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_meas)

            bad_curr = copy.deepcopy(data)
            bad_curr["components"][0]["spec"] = "$89 relay module"
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_curr)

            bad_path = copy.deepcopy(data)
            bad_path["components"][0]["spec"] = "/workspace/diaper-changing-machines/local.json"
            with self.assertRaises(SchemaValidationError):
                validate_safety_wiring(bad_path)

    def test_btp_test_rig_summary_reconciles_and_rejects_tampering(self):
        rp = ROOT / "machines" / "btp-test-rig-summary.json"
        data = loads_strict_json(rp.read_text(encoding="utf-8"), source="machines/btp-test-rig-summary.json")
        validate_btp_test_rig_summary(data)
        self.assertEqual(data["schema"], BTP_TEST_RIG_SUMMARY_SCHEMA)
        self.assertTrue(data["simulation_rehearsal_only"])
        self.assertEqual(data["hardware_status"], "unmeasured")

        # Negative tests: flipping simulation_rehearsal_only or claiming measured hardware must fail
        bad_sim = copy.deepcopy(data)
        bad_sim["simulation_rehearsal_only"] = False
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_sim)

        bad_hw = copy.deepcopy(data)
        bad_hw["mujoco_virtual_rehearsals"]["machines"]["m11"]["rehearsals"]["btp_01_pinch_breakaway"]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_hw)

        bad_cur = copy.deepcopy(data)
        bad_cur["rig_cad_summary"]["subassemblies"][0]["notes"] = "$199 extrusion kit"
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_cur)

        bad_cnt = copy.deepcopy(data)
        bad_cnt["mujoco_virtual_rehearsals"]["passed_checks"] = 29
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_cnt)

        with self.assertRaises(SchemaValidationError):
            render_safety_schematic_svg({"machine_id": "m99", "code": "M99"})

        bad_fit = copy.deepcopy(data)
        bad_fit["rig_cad_summary"]["deck_fit_verification"]["m01"]["fit_pass"] = False
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_fit)

        bad_ver = copy.deepcopy(data)
        bad_ver["mujoco_version"] = ""
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_ver)

        bad_sha = copy.deepcopy(data)
        bad_sha["mujoco_virtual_rehearsals"]["machines"]["m01"]["model_xml_sha256"] = "not-a-sha"
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_sha)

        bad_nan = copy.deepcopy(data)
        bad_nan["mujoco_virtual_rehearsals"]["machines"]["m01"]["rehearsals"]["btp_01_pinch_breakaway"]["nan_free"] = False
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_nan)

        bad_fail = copy.deepcopy(data)
        bad_fail["mujoco_virtual_rehearsals"]["machines"]["m01"]["rehearsals"]["btp_01_pinch_breakaway"]["failures"] = ["err"]
        with self.assertRaises(SchemaValidationError):
            validate_btp_test_rig_summary(bad_fail)


if __name__ == "__main__":
    unittest.main()
