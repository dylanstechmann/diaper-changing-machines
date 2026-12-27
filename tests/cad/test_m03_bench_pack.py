"""CadQuery & ezdxf integration tests for the M03 RoboNanny Dual 5-DOF Bench exploded drawings & fab pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.bench_pack_m03 import build_m03_bench_pack
from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m03_graph,
    export_m03_fabrication_pack,
    partition_m03_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 101), ("indexed_cassette", 99)])
def test_m03_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m03")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m03_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m03_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 120.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 250.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 250.0

    # Verify M03 stowed doorway depth <= 760 mm
    assert (bb_nom[4] - bb_nom[1]) <= 760.0

    # Verify Wave 19 residential & medium-washdown hardware across G1, G5, and G6
    g1_by_name = {pt.name: pt for pt in grouped["G1"]}
    for hw_name in (
        "wall_antitip_bracket_left",
        "wall_antitip_bracket_right",
        "transport_wheel_bracket_front",
        "transport_wheel_bracket_rear",
        "transport_wheel_front",
        "transport_wheel_rear",
        "arm_bay_washdown_tray",
    ):
        assert hw_name in g1_by_name, f"Missing {hw_name} in M03 G1"
    for w_name in ("transport_wheel_front", "transport_wheel_rear"):
        w_bb = aabb_of_shape(g1_by_name[w_name].world_shape())
        assert w_bb[2] >= 2.0, f"{w_name} floor clearance {w_bb[2]:.2f} mm < 2.0 mm"

    # Symmetric 18 mm bilateral gaps between bed_structural_deck (+337) and arm_front_column_base_flange (+463)
    tray_bb = aabb_of_shape(g1_by_name["arm_bay_washdown_tray"].world_shape())
    bed_deck = next(pt for pt in nom.parts if pt.name == "bed_structural_deck")
    bed_bb = aabb_of_shape(bed_deck.world_shape())
    flange_bb = aabb_of_shape(next(pt for pt in grouped["G5"] if pt.name == "arm_front_column_base_flange").world_shape())
    assert (tray_bb[0] - bed_bb[3]) == pytest.approx(18.0, abs=0.5)
    assert (flange_bb[0] - tray_bb[3]) == pytest.approx(18.0, abs=0.5)

    g5_names = {pt.name for pt in grouped["G5"]}
    g6_names = {pt.name for pt in grouped["G6"]}
    assert {"arm_front_shoulder_splash_collar", "arm_front_elbow_splash_collar"}.issubset(g5_names)
    assert {"arm_rear_shoulder_splash_collar", "arm_rear_elbow_splash_collar"}.issubset(g6_names)

    # Verify 2D DXF profile + catalog thickness + material parity against 3D B-Rep solids for ALL 19 M03 DXF parts
    cat_by_dxf = {row["dxf_name"]: row for row in build_m03_bench_pack(ROOT)["dxf_plate_catalog"]}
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


def test_m03_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m03_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m03_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=True,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m03-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 101
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 19
    assert counts["stl_files"] >= 24
    assert counts["slicer_verified_stls"] == counts["stl_files"]
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    catalog_dxfs = {row["dxf_name"] for row in build_m03_bench_pack(ROOT)["dxf_plate_catalog"]}
    assert set(by_dxf.keys()) == catalog_dxfs

    stl_parts = {s["part"] for s in manifest["stl_files"]}
    for collar in (
        "arm_front_shoulder_splash_collar",
        "arm_front_elbow_splash_collar",
        "arm_rear_shoulder_splash_collar",
        "arm_rear_elbow_splash_collar",
    ):
        assert collar in stl_parts, f"Missing printable splash collar STL: {collar}"
    for plate, min_pockets in (
        ("m03_bench_lower_shelf", 6),
        ("m03_bed_structural_deck", 6),
        ("m03_arm_bay_washdown_tray", 3),
    ):
        assert plate in by_dxf
        layers = by_dxf[plate]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == min_pockets
        assert layers.get("HOLES", 0) >= 4

    for name in (
        "m03_bench_countertop_deck",
        "m03_arm_front_link1",
        "m03_arm_front_link2",
        "m03_arm_rear_link1",
        "m03_arm_rear_link2",
        "m03_arm_front_column_top_cap",
        "m03_wall_antitip_bracket_left",
        "m03_transport_wheel_bracket_front",
    ):
        assert name in by_dxf
        assert by_dxf[name]["verified_layers"].get("OUTER_PROFILE", 0) == 1
        assert by_dxf[name]["verified_layers"].get("HOLES", 0) >= 2
