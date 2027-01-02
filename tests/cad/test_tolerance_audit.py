"""CadQuery 3D B-Rep Parametric Tolerance-Corner Audit tests (Wave 20)."""

from __future__ import annotations

import json
import subprocess
import sys

import pytest

from diaper_machines.core.params import project_root
from diaper_machines.core.tolerance_audit import _evaluate_corner, run_machine_tolerance_audit
from diaper_machines.stress_resilience_ledger import (
    EXPECTED_TOLERANCE_CORNERS,
    RESIDENTIAL_STRESS_MACHINES,
)


@pytest.mark.parametrize("machine_id", RESIDENTIAL_STRESS_MACHINES)
def test_residential_3d_brep_tolerance_corners_pass_interference_and_doorway(machine_id: str) -> None:
    root = project_root()
    res = run_machine_tolerance_audit(machine_id, root=root)
    assert res["status"] == "pass", f"{machine_id} tolerance audit failed: {res}"
    assert res["all_corners_doorway_pass"] is True
    assert [c["corner_id"] for c in res["corners"]] == list(EXPECTED_TOLERANCE_CORNERS)
    for c in res["corners"]:
        assert c["status"] == "pass", f"{machine_id}[{c['corner_id']}]: {c['failures']}"
        assert c["interference_count"] == 0
        assert c["connectivity_components"] == 1
        assert c["doorway_min_dim_mm"] <= 760.0


def test_negative_excessive_envelope_drift_caught_by_doorway_gate() -> None:
    """Negative test proving extreme envelope drift exceeding 760 mm fails closed."""
    root = project_root()
    base_cfg = json.loads((root / "configs" / "m11.json").read_text(encoding="utf-8"))
    bad = _evaluate_corner(
        "m11",
        "excessive_oversize_negative_test",
        base_cfg,
        {"cabinet_depth_mm": +180.0},
        root=root,
    )
    assert bad["doorway_pass"] is False
    assert bad["status"] == "fail"
    assert any("doorway_exceeded" in f for f in bad["failures"])


def test_cli_tolerance_audit_and_btp_subcommands() -> None:
    root = project_root()
    for args in (
        ["-m", "diaper_machines.core.cli", "tolerance-audit", "--check"],
        ["-m", "diaper_machines.core.cli", "btp", "--check"],
        ["-m", "diaper_machines.core.cli", "btp", "--template", "m11"],
    ):
        proc = subprocess.run(
            [sys.executable, *args],
            cwd=root,
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, f"CLI {args} failed: {proc.stderr or proc.stdout}"
        payload = json.loads(proc.stdout)
        assert isinstance(payload, dict)
