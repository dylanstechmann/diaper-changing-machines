"""CAD & fabrication-export tests for the parametric BTP-01..BTP-08 Bench-Test Qualification Rig."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape, check_assembly_connectivity, validate_assembly_pose
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder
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
    assert set(deck_fit.keys()) == {"m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13", "m01", "m03"}
    for mid, info in deck_fit.items():
        assert info["fit_pass"], f"BTP test rig failed deck fit on {mid}: {info}"

    # Verify M01 & M03 bed-level inverted anvil mode & exact deck/target-X/Z-margin parity
    assert deck_fit["m01"]["mount_mode"] == "bed_level_inverted_anvil"
    assert deck_fit["m01"]["structural_deck_width_mm"] == pytest.approx(484.0, abs=0.5)
    assert deck_fit["m01"]["target_zone_x_mm"] == pytest.approx(190.0, abs=0.5)
    assert deck_fit["m03"]["mount_mode"] == "bed_level_inverted_anvil"
    assert deck_fit["m03"]["structural_deck_width_mm"] == pytest.approx(484.0, abs=0.5)
    assert deck_fit["m03"]["target_zone_x_mm"] == pytest.approx(205.0, abs=0.5)
    for mid in ("m11", "m12", "m14", "m05", "m02", "m08", "m06", "m13"):
        assert deck_fit[mid]["mount_mode"] == "overhead_bridge"

    def _overlaps(a: tuple[float, ...], b: tuple[float, ...]) -> bool:
        return a[0] < b[3] and a[3] > b[0] and a[1] < b[4] and a[4] > b[1] and a[2] < b[5] and a[5] > b[2]

    # 1. Verify M01 centered over X=190 in BOTH retracted (z_plunge=0) and plunged (z_plunge=110) poses:
    #    zero 3D AABB collision with bed-level Module A anvil stack (Z in [860, 1020] mm) AND exact Z-clearance parity!
    m01_builder = get_builder("m01")
    m01_p = m01_builder.load_params(ROOT)
    m01_anvil = (140.0, -60.0, 860.0, 240.0, 60.0, 1020.0)
    m01_oh_subs = {"gantry_bridge", "gantry_carriage", "gantry_z_mast", "toolhead", "wipe_web_cassette", "wash_dry_manifold", "passive_safety"}
    min_m01_retracted_z = 1e9
    for z_plunge in (0.0, 110.0):
        m01_g = m01_builder.build_assembly(m01_p, MachinePose(phase=f"test_z_{z_plunge}", t=0.0, dof_values={"x_mm": 190.0, "y_mm": 0.0, "z_plunge_mm": z_plunge}))
        for pt in m01_g.parts:
            if pt.subsystem not in m01_oh_subs:
                continue
            pbb = aabb_of_shape(pt.world_shape())
            assert not _overlaps(pbb, m01_anvil), f"M01 overhead part {pt.name} ({pbb}) collides with anvil {m01_anvil} at z_plunge={z_plunge}"
            if z_plunge == 0.0:
                min_m01_retracted_z = min(min_m01_retracted_z, pbb[2])
    assert deck_fit["m01"]["bridge_z_clearance_mm"] == pytest.approx(min_m01_retracted_z - m01_anvil[5], abs=1.0)

    # 2. Verify M03 across ALL 5 motion phases: zero 3D AABB collision with M03 bed-level Module A anvil stack
    #    (X in [155, 255], Y in [-60, 60], Z in [860, 1020] mm) AND exact parked Z-clearance parity!
    m03_builder = get_builder("m03")
    m03_p = m03_builder.load_params(ROOT)
    m03_anvil = (155.0, -60.0, 860.0, 255.0, 60.0, 1020.0)
    m03_arm_subs = {"bench_arm_front", "bench_arm_rear", "tool_dock"}
    m03_phases = m03_builder.motion_cycle(m03_p)
    min_m03_parked_z = 1e9
    for idx_ph, ph in enumerate(m03_phases):
        for tag, dof_map in (("start", ph.start_pose), ("end", ph.end_pose)):
            m03_g = m03_builder.build_assembly(m03_p, MachinePose(phase=f"{ph.name}_{tag}", t=0.0, dof_values=dict(dof_map)))
            for pt in m03_g.parts:
                if pt.subsystem not in m03_arm_subs:
                    continue
                pbb = aabb_of_shape(pt.world_shape())
                assert not _overlaps(pbb, m03_anvil), f"M03 arm part {pt.name} ({pbb}) collides with bed-level anvil {m03_anvil} at {ph.name}_{tag}"
                if idx_ph == 0 and tag == "start" and pt.moving:
                    min_m03_parked_z = min(min_m03_parked_z, pbb[2])
    assert deck_fit["m03"]["bridge_z_clearance_mm"] == pytest.approx(min_m03_parked_z - m03_anvil[5], abs=1.0)

    # Negative deck-fit tests covering Y-span, Z-clearance, and X-travel failure gates
    narrow_fit = check_rig_deck_fit(load_btp_rig_params(ROOT, patch={"inner_span_y_mm": 540.0}), ROOT)
    assert narrow_fit["m08"]["fit_pass"] is False
    low_bridge_fit = check_rig_deck_fit(load_btp_rig_params(ROOT, patch={"bridge_clear_height_mm": 380.0}), ROOT)
    assert low_bridge_fit["m13"]["fit_pass"] is False
    short_rail_fit = check_rig_deck_fit(load_btp_rig_params(ROOT, patch={"rail_span_x_mm": 500.0}), ROOT)
    assert short_rail_fit["m03"]["fit_pass"] is False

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
