"""CadQuery & ezdxf integration tests for the M08 zero-electronics table exploded drawings & fabrication pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m08_graph,
    export_m08_fabrication_pack,
    partition_m08_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 104), ("indexed_cassette", 104)])
def test_m08_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m08")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m08_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m08_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 250.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 300.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 200.0

    # Verify G5 wipe cassette (+170 mm X) and gravity magazine (-60 mm X) fan cleanly
    nom_by_name = {p.name: p for p in nom.parts}
    exp_by_name = {p.name: p for p in exploded.parts}
    dx_wipe = exp_by_name["table_wipe_cassette_housing"].location.toTuple()[0][0] - nom_by_name["table_wipe_cassette_housing"].location.toTuple()[0][0]
    dx_mag = exp_by_name["gravity_mag_magazine_housing"].location.toTuple()[0][0] - nom_by_name["gravity_mag_magazine_housing"].location.toTuple()[0][0]
    assert abs(dx_wipe - 170.0) < 1e-6
    assert abs(dx_mag - (-60.0)) < 1e-6


def test_m08_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m08_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m08_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m08-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 104
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 19
    assert counts["stl_files"] == 26
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify flanged conveyor bed platen exports INNER_CUTOUTS cavity + HOLES
    platen_layers = by_dxf["m08_conveyor_bed_platen_blank"]["verified_layers"]
    assert platen_layers.get("OUTER_PROFILE", 0) == 1
    assert platen_layers.get("INNER_CUTOUTS", 0) == 1
    assert platen_layers.get("HOLES", 0) == 6

    # Verify bored containment rails carry 3 roller/bolster axle holes & tabletop carries 10 holes
    assert by_dxf["m08_containment_rail_front"]["verified_layers"].get("HOLES", 0) == 3
    assert by_dxf["m08_tabletop_deck"]["verified_layers"].get("HOLES", 0) == 10
    assert by_dxf["m08_conveyor_ratchet_wheel"]["verified_layers"].get("OUTER_PROFILE", 0) == 1
