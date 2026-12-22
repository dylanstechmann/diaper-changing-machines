"""CadQuery & ezdxf integration tests for the M13 Counterbalanced 2-DOF C-Arm exploded drawings & fab pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m13_graph,
    export_m13_fabrication_pack,
    partition_m13_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 102), ("indexed_cassette", 101)])
def test_m13_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m13")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m13_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m13_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 150.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 250.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 250.0

    # Verify M13 stowed doorway depth <= 760 mm
    assert (bb_nom[4] - bb_nom[1]) <= 760.0


def test_m13_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m13_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m13_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m13-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 102
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 20
    assert counts["stl_files"] >= 20
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    for plate, min_pockets in (
        ("m13_cabinet_top_subdeck", 6),
        ("m13_lower_left_service_shelf", 4),
        ("m13_bed_structural_deck", 6),
    ):
        assert plate in by_dxf
        layers = by_dxf[plate]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == min_pockets
        assert layers.get("HOLES", 0) >= 4

    for name in (
        "m13_carm_curved_rail",
        "m13_rear_counterweight_plate",
        "m13_pedestal_floor_plinth",
        "m13_trunnion_cheek_left",
        "m13_trunnion_cheek_right",
        "m13_head_carrier_plate",
        "m13_wall_antitip_bracket_left",
        "m13_transport_wheel_bracket_front",
    ):
        assert name in by_dxf
        assert by_dxf[name]["verified_layers"].get("OUTER_PROFILE", 0) == 1
        assert by_dxf[name]["verified_layers"].get("HOLES", 0) >= 2
