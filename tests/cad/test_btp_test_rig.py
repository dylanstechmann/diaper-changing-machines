"""CAD & fabrication-export tests for the parametric BTP-01..BTP-08 Bench-Test Qualification Rig."""

from __future__ import annotations

from pathlib import Path

from diaper_machines.core.collisions import aabb_of_shape, check_assembly_connectivity, validate_assembly_pose
from diaper_machines.test_rig.btp_rig_cad import (
    build_btp_test_rig,
    build_exploded_btp_rig_graph,
    check_rig_deck_fit,
    export_btp_test_rig_pack,
    load_btp_rig_params,
    partition_btp_rig_subassemblies,
)

ROOT = Path(__file__).resolve().parents[2]


def test_btp_test_rig_geometry_connectivity_and_multi_machine_deck_fit():
    params = load_btp_rig_params(ROOT)
    graph = build_btp_test_rig(params)

    val = validate_assembly_pose(graph, min_clearance_mm=0.0)
    assert val["failures"] == [], f"Unexpected BTP test rig interferences: {val['failures']}"

    conn = check_assembly_connectivity(graph, max_gap_mm=2.5)
    assert conn["component_count"] == 1
    assert conn["floor_clips"] == []

    deck_fit = check_rig_deck_fit(params, ROOT)
    assert set(deck_fit.keys()) == {"m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13"}
    for mid, info in deck_fit.items():
        assert info["fit_pass"], f"BTP test rig failed deck fit on {mid}: {info}"

    grouped = partition_btp_rig_subassemblies(graph)
    assert list(grouped.keys()) == ["R1", "R2", "R3", "R4", "R5", "R6"]
    assert sum(len(v) for v in grouped.values()) == len(graph.parts)

    exploded = build_exploded_btp_rig_graph(graph, scale=1.0)
    assert len(exploded.parts) == len(graph.parts)
    bb_nom = aabb_of_shape(graph.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 250.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 200.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 250.0


def test_btp_test_rig_fabrication_pack_exports_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_btp_test_rig_pack(
        root=ROOT,
        out_dir=tmp_path / "btp_rig",
        run_slicer_audit=True,
        render_subassembly_views=False,
    )
    assert manifest["connectivity_components"] == 1
    assert manifest["floor_clip_count"] == 0
    assert manifest["interference_count"] == 0
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert manifest["counts"]["subassembly_groups"] == 6
    assert manifest["counts"]["step_files"] == 7
    assert manifest["counts"]["dxf_files"] == 9
    assert manifest["counts"]["stl_files"] >= 10
    assert manifest["counts"]["slicer_verified_stls"] == manifest["counts"]["stl_files"]
    assert manifest["portable_rig_mass_kg"] <= 15.0

    # Verify multi-layer R2010 DXF entities on key plates
    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    assert by_dxf["btp_rig_proof_load_saddle_plate"]["verified_layers"].get("INNER_CUTOUTS", 0) >= 2
    assert by_dxf["btp_rig_bnc_probe_faceplate"]["verified_layers"].get("HOLES", 0) >= 11
    assert by_dxf["btp_rig_pneumatic_thermal_manifold"]["verified_layers"].get("HOLES", 0) >= 6
