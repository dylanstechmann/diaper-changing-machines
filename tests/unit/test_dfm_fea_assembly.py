"""Zero-dependency stdlib unit tests for Wave 21 DFM sheet nesting, 3D FEA ledger, and 6-step assembly guides."""

from __future__ import annotations

import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines.assembly_guide import (
    check_assembly_guides,
    validate_assembly_guides_summary,
)
from diaper_machines.dfm_ledger import (
    check_dfm_ledgers,
    validate_sheet_nesting_summary,
    validate_structural_fea_summary,
)
from diaper_machines.schemas import SchemaValidationError


class Wave21DfmFeaAssemblyTests(unittest.TestCase):
    def test_zero_third_party_imports_in_wave21_stdlib_modules(self) -> None:
        env = dict(os.environ, PYTHONPATH=str(SRC))
        code = (
            "import sys; "
            "import diaper_machines.dfm_ledger, diaper_machines.assembly_guide; "
            "bad = [m for m in ('cadquery','mujoco','numpy','scipy','shapely','ezdxf','trimesh','pydantic') if m in sys.modules]; "
            "assert not bad, f'Forbidden third-party imports: {bad}'"
        )
        proc = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True, check=False)
        self.assertEqual(proc.returncode, 0, proc.stderr or proc.stdout)

    def test_committed_sheet_nesting_and_fea_ledgers_and_negative_guards(self) -> None:
        res = check_dfm_ledgers(ROOT)
        self.assertEqual(res["status"], "verified")
        self.assertEqual(res["dxf_plates_nested"], 193)
        self.assertEqual(res["fea_machines_verified"], 10)
        self.assertLess(res["solver_max_rel_err"], 1e-5)

        nest = json.loads((ROOT / "machines" / "sheet-nesting-summary.json").read_text(encoding="utf-8"))
        # Non-zero overlap_count must fail closed
        bad_ov = copy.deepcopy(nest)
        bad_ov["machines"][0]["cnc_sheets"][0]["overlap_count"] = 1
        with self.assertRaises(SchemaValidationError):
            validate_sheet_nesting_summary(bad_ov, root=ROOT)

        # Tampered DXF count mismatch vs bench-prototype-pack.json must fail closed
        bad_cnt = copy.deepcopy(nest)
        bad_cnt["machines"][0]["dxf_plate_count"] = 999
        with self.assertRaises(SchemaValidationError):
            validate_sheet_nesting_summary(bad_cnt, root=ROOT)

        # Tampered hardware_status must fail closed
        bad_hw = copy.deepcopy(nest)
        bad_hw["machines"][0]["hardware_status"] = "bench_measured"
        with self.assertRaises(SchemaValidationError):
            validate_sheet_nesting_summary(bad_hw, root=ROOT)

        # Forbidden currency string must fail closed
        bad_cur = copy.deepcopy(nest)
        bad_cur["machines"][0]["display_name"] = "M11 $499 kit"
        with self.assertRaises(SchemaValidationError):
            validate_sheet_nesting_summary(bad_cur, root=ROOT)

        fea = json.loads((ROOT / "machines" / "structural-fea-summary.json").read_text(encoding="utf-8"))
        # Proof yield safety factor < 3.0x must fail closed
        bad_sf = copy.deepcopy(fea)
        bad_sf["machines"][0]["load_cases"]["LC2_proof_2_5x"]["min_yield_sf"] = 2.4
        with self.assertRaises(SchemaValidationError):
            validate_structural_fea_summary(bad_sf, root=ROOT)

        # Excessive equilibrium residual must fail closed
        bad_eq = copy.deepcopy(fea)
        bad_eq["machines"][0]["load_cases"]["LC1_working"]["equilibrium_residual_n"] = 1.5
        with self.assertRaises(SchemaValidationError):
            validate_structural_fea_summary(bad_eq, root=ROOT)

        # Bad analytical solver verification error must fail closed
        bad_bench = copy.deepcopy(fea)
        bad_bench["analytical_solver_verification"]["max_relative_error"] = 0.05
        with self.assertRaises(SchemaValidationError):
            validate_structural_fea_summary(bad_bench, root=ROOT)

    def test_committed_assembly_guides_and_negative_guards(self) -> None:
        res = check_assembly_guides(ROOT)
        self.assertEqual(res["status"], "verified")
        self.assertEqual(res["residential_guides"], 10)
        self.assertEqual(res["rig_steps"], 6)

        data = json.loads((ROOT / "machines" / "assembly-guides-summary.json").read_text(encoding="utf-8"))
        # Missing group coverage must fail closed
        bad_grp = copy.deepcopy(data)
        bad_grp["machines"][0]["steps"][5]["group_id"] = "G1"
        with self.assertRaises(SchemaValidationError):
            validate_assembly_guides_summary(bad_grp, root=ROOT)

        # Part-count drift vs sub-bom.json must fail closed
        bad_pts = copy.deepcopy(data)
        bad_pts["machines"][0]["total_parts"] = 999
        bad_pts["machines"][0]["steps"][-1]["cumulative_part_count"] = 999
        with self.assertRaises(SchemaValidationError):
            validate_assembly_guides_summary(bad_pts, root=ROOT)

        # Tampered hardware_status must fail closed
        bad_hw = copy.deepcopy(data)
        bad_hw["machines"][0]["steps"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_assembly_guides_summary(bad_hw, root=ROOT)

    def test_stdlib_cli_check_commands_succeed(self) -> None:
        env = dict(os.environ, PYTHONPATH=str(SRC))
        for mod in ("diaper_machines.dfm_ledger", "diaper_machines.assembly_guide"):
            proc = subprocess.run(
                [sys.executable, "-m", mod, "--check"],
                cwd=ROOT,
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 0, f"{mod} --check failed: {proc.stderr or proc.stdout}")


if __name__ == "__main__":
    unittest.main()
