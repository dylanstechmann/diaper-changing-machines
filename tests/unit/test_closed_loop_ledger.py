"""Stdlib-only unit tests for Wave 16 closed-loop impedance, active fault-injection,
and MuJoCo <flexcomp> deformable cloth summary ledger."""

from __future__ import annotations

import copy
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.closed_loop_ledger import (  # noqa: E402
    check_closed_loop_sim_summary,
    validate_closed_loop_sim_summary,
)


class ClosedLoopLedgerTests(unittest.TestCase):
    def test_committed_closed_loop_summary_is_valid_and_unmeasured(self) -> None:
        data = check_closed_loop_sim_summary(ROOT)
        self.assertEqual(data["overall_status"], "pass")
        self.assertEqual(data["hardware_status"], "unmeasured")
        self.assertIs(data["software_safety_reliance"], False)
        self.assertEqual(data["bench_measurements"], [])
        self.assertEqual(len(data["impedance_benchmark"]["machines"]), 8)
        self.assertEqual(len(data["active_faults"]["fault_motor_stall"]), 8)
        self.assertEqual(len(data["flexcomp_cloth_suite"]["machines"]), 10)
        self.assertLess(data["active_faults"]["fault_stuck_blower_on"]["peak_manifold_pressure_kpa"], 5.0)

    def test_validator_rejects_safety_and_honesty_violations(self) -> None:
        base = check_closed_loop_sim_summary(ROOT)

        # Reject >= 5.0 kPa stuck blower pressure
        bad_p = copy.deepcopy(base)
        bad_p["active_faults"]["fault_stuck_blower_on"]["peak_manifold_pressure_kpa"] = 5.12
        with self.assertRaises(ValueError):
            validate_closed_loop_sim_summary(bad_p)

        # Reject claiming software reliance for safety
        bad_sw = copy.deepcopy(base)
        bad_sw["software_safety_reliance"] = True
        with self.assertRaises(ValueError):
            validate_closed_loop_sim_summary(bad_sw)

        # Reject non-unmeasured hardware claim
        bad_hw = copy.deepcopy(base)
        bad_hw["hardware_status"] = "measured"
        with self.assertRaises(ValueError):
            validate_closed_loop_sim_summary(bad_hw)

        # Reject impedance regression (closed-loop peak >= open-loop peak)
        bad_imp = copy.deepcopy(base)
        bad_imp["impedance_benchmark"]["machines"][0]["impedance_peak_contact_n"] = (
            bad_imp["impedance_benchmark"]["machines"][0]["open_loop_peak_contact_n"] + 1.0
        )
        with self.assertRaises(ValueError):
            validate_closed_loop_sim_summary(bad_imp)

        # Reject currency or host-path leak
        bad_cur = copy.deepcopy(base)
        bad_cur["notes"].append("Costs $199 USD")
        with self.assertRaises(ValueError):
            validate_closed_loop_sim_summary(bad_cur)


if __name__ == "__main__":
    unittest.main()
