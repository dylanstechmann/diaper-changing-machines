"""CadQuery & ezdxf integration tests for the M14 zero-electronics exploded drawings & fabrication pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m14_graph,
    export_m14_fabrication_pack,
    partition_m14_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode", ["standard_tabbed", "indexed_cassette"])
def test_m14_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str):
    builder = get_builder("m14")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m14_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == 85

    exploded = build_exploded_m14_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    # Exploded M14 expands cleanly along +X (G6 foot-treadle/wipe), +/-Y (G4 chute & G5 waste drawer), and +/-Z (G1/G2/G3)
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 200.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 250.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 350.0


def test_m14_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m14_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m14_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m14-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 85
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 19
    assert counts["stl_files"] == 26
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify Baltic birch deck exported OUTER_PROFILE + rounded-stadium perineal INNER_CUTOUTS + 14 HOLES
    assert "m14_bed_structural_deck" in by_dxf
    deck_layers = by_dxf["m14_bed_structural_deck"]["verified_layers"]
    assert deck_layers.get("OUTER_PROFILE", 0) == 1
    assert deck_layers.get("INNER_CUTOUTS", 0) == 1
    assert deck_layers.get("HOLES", 0) == 14

    # Verify birch base plinth & aluminum wipe tray carry full hole patterns
    assert by_dxf["m14_cradle_base_plinth"]["verified_layers"].get("HOLES", 0) == 12
    assert by_dxf["m14_wipe_cassette_side_tray"]["verified_layers"].get("HOLES", 0) == 5
