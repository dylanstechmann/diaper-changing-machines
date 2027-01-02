"""CadQuery, Shapely, ezdxf & SciPy integration tests for Wave 21 Sheet Nesting & 3D Frame FEA."""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import ezdxf
import pytest

from diaper_machines.core.frame_fea import (
    MIN_PROOF_YIELD_SF,
    build_residential_frame_model,
    run_machine_frame_fea,
    solve_frame_load_case,
    verify_solver_against_closed_form,
)
from diaper_machines.core.params import project_root
from diaper_machines.core.sheet_nesting import (
    _normalize_polygon_part,
    export_nested_cut_sheets,
    nest_parts_on_sheets,
)
from diaper_machines.schemas import BENCH_PACK_MACHINES

ROOT = project_root()


def test_3d_frame_fea_solver_matches_exact_analytical_benchmarks() -> None:
    bench = verify_solver_against_closed_form()
    assert bench["status"] == "pass"
    assert bench["max_relative_error"] < 1e-5


@pytest.mark.parametrize("machine_id", BENCH_PACK_MACHINES)
def test_residential_frames_pass_3d_fea_equilibrium_proof_and_svg(machine_id: str, tmp_path: Path) -> None:
    svg_out = tmp_path / f"{machine_id}_fea.svg"
    res = run_machine_frame_fea(machine_id, root=ROOT, export_svg_path=svg_out)
    assert res["status"] == "pass"
    assert res["hardware_status"] == "unmeasured"
    for lc_name in ("LC1_working", "LC2_proof_2_5x", "LC3_lateral_bump"):
        lc = res["load_cases"][lc_name]
        assert lc["equilibrium_residual_n"] < 1e-2
        assert lc["max_nodal_deflection_mm"] > 0.0
    assert res["load_cases"]["LC2_proof_2_5x"]["min_yield_sf"] >= MIN_PROOF_YIELD_SF
    assert svg_out.is_file() and svg_out.stat().st_size > 1000
    ET.fromstring(svg_out.read_text(encoding="utf-8"))


def test_negative_overloaded_frame_drops_below_proof_safety_factor() -> None:
    """Negative test proving extreme 30 kN deck overload fails the >= 3.0x yield SF gate."""
    fm = build_residential_frame_model("m14", root=ROOT)
    n_deck = len(fm.deck_nodes)
    overload = {nid: (0.0, 0.0, -30000.0 / n_deck, 0.0, 0.0, 0.0) for nid in fm.deck_nodes}
    res = solve_frame_load_case(fm, overload)
    assert res["equilibrium_residual_n"] < 1e-2
    assert res["min_yield_sf"] < MIN_PROOF_YIELD_SF


@pytest.mark.parametrize("machine_id", ("m11", "m14", "btp_test_rig"))
def test_true_polygon_sheet_nesting_exports_valid_multilayer_dxfs_and_svg(machine_id: str, tmp_path: Path) -> None:
    out_dir = tmp_path / f"{machine_id}_nested"
    res = export_nested_cut_sheets(machine_id, out_dir=out_dir, root=ROOT)
    assert res["status"] == "pass"
    assert res["zero_overlap_verified"] is True
    assert res["cnc_sheet_count"] >= 5
    assert res["fdm_plate_count"] >= 3
    assert res["fdm_excluded_oversize_count"] == 0
    assert len(res["exported_nested_dxfs"]) == res["cnc_sheet_count"]

    for drec in res["exported_nested_dxfs"]:
        dp = Path(drec["path"])
        assert dp.is_file()
        doc = ezdxf.readfile(str(dp))
        assert int(doc.header.get("$INSUNITS", 0)) == 4
        layers = {str(e.dxf.layer) for e in doc.modelspace()}
        assert {"SHEET_BOUNDARY", "OUTER_PROFILE", "PART_LABELS"}.issubset(layers)

    svg_p = out_dir / f"{machine_id}_sheet_nesting.svg"
    assert svg_p.is_file() and svg_p.stat().st_size > 1000
    ET.fromstring(svg_p.read_text(encoding="utf-8"))


def test_negative_oversize_part_fails_closed_in_sheet_nester() -> None:
    huge = _normalize_polygon_part(
        name="oversize_plate",
        dxf_name="oversize_plate",
        material="aluminum_6061",
        thickness_mm=10.0,
        outer_raw=[(0.0, 0.0), (700.0, 0.0), (700.0, 700.0), (0.0, 700.0)],
    )
    with pytest.raises(ValueError, match="exceeds usable sheet envelope"):
        nest_parts_on_sheets([huge], sheet_w_mm=300.0, sheet_h_mm=300.0, kerf_spacing_mm=4.0, border_mm=6.0)


def test_cli_nest_fea_and_assembly_guide_subcommands() -> None:
    for args in (
        ["-m", "diaper_machines.core.cli", "nest", "--check"],
        ["-m", "diaper_machines.core.cli", "fea", "--check"],
        ["-m", "diaper_machines.core.cli", "assembly-guide", "--check"],
    ):
        proc = subprocess.run(
            [sys.executable, *args],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, f"CLI {args} failed: {proc.stderr or proc.stdout}"
        payload = json.loads(proc.stdout)
        assert payload.get("status") == "verified"
