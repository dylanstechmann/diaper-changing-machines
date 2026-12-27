"""CadQuery & ezdxf integration tests for the M01 Full Normalized 3-DOF Gantry exploded drawings & fab pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.bench_pack_m01 import build_m01_bench_pack
from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    EXPLODED_PACK_SPECS,
    _assert_safe_output_dir,
    build_exploded_m01_graph,
    export_m01_fabrication_pack,
    partition_m01_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder
from diaper_machines.schemas import BENCH_PACK_MACHINES

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 130), ("indexed_cassette", 129)])
def test_m01_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m01")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m01_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m01_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 200.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 60.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 250.0

    # Verify M01 stowed doorway depth <= 760 mm
    assert (bb_nom[4] - bb_nom[1]) <= 760.0

    # Verify Wave 19 residential hardware in G1 + recessed tilt-wheel floor clearance >= 2.0 mm
    g1_by_name = {pt.name: pt for pt in grouped["G1"]}
    for hw_name in (
        "wall_antitip_bracket_left",
        "wall_antitip_bracket_right",
        "transport_wheel_bracket_front",
        "transport_wheel_bracket_rear",
        "transport_wheel_front",
        "transport_wheel_rear",
    ):
        assert hw_name in g1_by_name, f"Missing {hw_name} in M01 G1"
    for w_name in ("transport_wheel_front", "transport_wheel_rear"):
        w_bb = aabb_of_shape(g1_by_name[w_name].world_shape())
        assert w_bb[2] >= 2.0, f"{w_name} floor clearance {w_bb[2]:.2f} mm < 2.0 mm"

    # Verify 2D DXF profile + catalog thickness + material parity against 3D B-Rep solids for ALL 22 M01 DXF parts
    cat_by_dxf = {row["dxf_name"]: row for row in build_m01_bench_pack(ROOT)["dxf_plate_catalog"]}
    dxf_parts = [pt for pt in nom.parts if pt.dxf_profile_2d and pt.dxf_name]
    assert {pt.dxf_name for pt in dxf_parts} == set(cat_by_dxf.keys())
    for pt in dxf_parts:
        cat = cat_by_dxf[pt.dxf_name]
        assert cat["material"] == pt.material, f"Material mismatch on {pt.dxf_name}"
        bb = aabb_of_shape(pt.shape)
        xs = [p[0] for p in pt.dxf_profile_2d]
        ys = [p[1] for p in pt.dxf_profile_2d]
        dims_3d = sorted([bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]])
        dims_2d = sorted([float(cat["thickness_mm"]), max(xs) - min(xs), max(ys) - min(ys)])
        assert dims_3d == pytest.approx(dims_2d, abs=0.5), f"2D/3D mismatch on {pt.dxf_name}: 3D={dims_3d} vs 2D={dims_2d}"


def test_exploded_pack_registry_and_output_dir_guard(tmp_path):
    assert set(EXPLODED_PACK_SPECS.keys()) == set(BENCH_PACK_MACHINES)
    for bad_dir in (ROOT, ROOT.parent, Path.home(), ROOT / ".git", ROOT / "src", ROOT / "builds"):
        with pytest.raises(ValueError):
            _assert_safe_output_dir(bad_dir, ROOT)
    git_dir = tmp_path / "repo_copy"
    (git_dir / ".git").mkdir(parents=True)
    with pytest.raises(ValueError):
        _assert_safe_output_dir(git_dir, ROOT)
    existing_file = tmp_path / "not_a_dir.txt"
    existing_file.write_text("x", encoding="utf-8")
    with pytest.raises(ValueError):
        _assert_safe_output_dir(existing_file, ROOT)


def test_m01_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m01_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m01_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=True,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m01-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 130
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 22
    assert counts["stl_files"] >= 30
    assert counts["slicer_verified_stls"] == counts["stl_files"]
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    catalog_dxfs = {row["dxf_name"] for row in build_m01_bench_pack(ROOT)["dxf_plate_catalog"]}
    assert set(by_dxf.keys()) == catalog_dxfs
    for plate, min_pockets in (
        ("m01_cabinet_top_subdeck", 6),
        ("m01_cabinet_lower_motor_shelf", 6),
        ("m01_bed_structural_deck", 6),
    ):
        assert plate in by_dxf
        layers = by_dxf[plate]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == min_pockets
        assert layers.get("HOLES", 0) >= 6

    for name in (
        "m01_x_carriage_plate",
        "m01_toolhead_carrier_plate",
        "m01_bridge_end_plate_left",
        "m01_bridge_end_plate_right",
        "m01_wall_antitip_bracket_left",
        "m01_transport_wheel_bracket_front",
    ):
        assert name in by_dxf
        assert by_dxf[name]["verified_layers"].get("OUTER_PROFILE", 0) == 1
        assert by_dxf[name]["verified_layers"].get("HOLES", 0) >= 2
