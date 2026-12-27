"""CadQuery & ezdxf integration tests for the M02 portable ChangePod exploded drawings & fabrication pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m02_graph,
    export_m02_fabrication_pack,
    partition_m02_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 45), ("indexed_cassette", 44)])
def test_m02_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m02")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph2 = builder.motion_cycle(params)[2]  # Deployed 95-deg open-lid pose
    nom = builder.build_assembly(params, MachinePose(phase=ph2.name, t=0.0, dof_values=dict(ph2.start_pose)))

    grouped = partition_m02_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m02_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 150.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 200.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 200.0

    # Verify head extension leaf fanned -110 mm along X in G2
    nom_by_name = {p.name: p for p in nom.parts}
    exp_by_name = {p.name: p for p in exploded.parts}
    dx_leaf = exp_by_name["pod_head_extension_leaf"].location.toTuple()[0][0] - nom_by_name["pod_head_extension_leaf"].location.toTuple()[0][0]
    assert abs(dx_leaf - (-110.0)) < 1e-6


def test_m02_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m02_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m02_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m02-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 45
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 14
    assert counts["stl_files"] == 15
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify pocketed head extension leaf exports 4 INNER_CUTOUTS pockets + 4 HOLES
    leaf_layers = by_dxf["m02_head_extension_leaf"]["verified_layers"]
    assert leaf_layers.get("OUTER_PROFILE", 0) == 1
    assert leaf_layers.get("INNER_CUTOUTS", 0) == 4
    assert leaf_layers.get("HOLES", 0) == 4

    # Verify hollow battery enclosure & pad pedestal blanks carry INNER_CUTOUTS + HOLES
    for blank in ("m02_battery_enclosure_blank", "m02_pad_support_pedestal_blank"):
        assert blank in by_dxf
        layers = by_dxf[blank]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == 1
        assert layers.get("HOLES", 0) >= 4
