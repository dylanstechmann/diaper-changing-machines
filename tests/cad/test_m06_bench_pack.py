"""CadQuery & ezdxf integration tests for the M06 TravelSuitcase exploded drawings & fabrication pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m06_graph,
    export_m06_fabrication_pack,
    partition_m06_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 75), ("indexed_cassette", 74)])
def test_m06_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m06")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph3 = builder.motion_cycle(params)[3]  # Deployed splayed + outrigger + open-lid + extended-wings pose
    nom = builder.build_assembly(params, MachinePose(phase=ph3.name, t=0.0, dof_values=dict(ph3.start_pose)))

    grouped = partition_m06_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m06_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 180.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 200.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 350.0

    # Verify head/foot wings fanned +-110 mm along X in G4 and front/rear outriggers fanned +-110 mm along Y in G3
    nom_by_name = {p.name: p for p in nom.parts}
    exp_by_name = {p.name: p for p in exploded.parts}
    dx_head = exp_by_name["telescoping_bed_wing_head"].location.toTuple()[0][0] - nom_by_name["telescoping_bed_wing_head"].location.toTuple()[0][0]
    dx_foot = exp_by_name["telescoping_bed_wing_foot"].location.toTuple()[0][0] - nom_by_name["telescoping_bed_wing_foot"].location.toTuple()[0][0]
    dy_out_front = exp_by_name["leg_outrigger_foot_left_front"].location.toTuple()[0][1] - nom_by_name["leg_outrigger_foot_left_front"].location.toTuple()[0][1]
    dy_out_rear = exp_by_name["leg_outrigger_foot_left_rear"].location.toTuple()[0][1] - nom_by_name["leg_outrigger_foot_left_rear"].location.toTuple()[0][1]
    assert abs(dx_head - (-110.0)) < 1e-6
    assert abs(dx_foot - 110.0) < 1e-6
    assert abs(dy_out_front - (-110.0)) < 1e-6
    assert abs(dy_out_rear - 110.0) < 1e-6


def test_m06_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m06_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m06_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m06-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 75
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 16
    assert counts["stl_files"] == 11
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify both pocketed head & foot bed wings export 4 INNER_CUTOUTS pockets + 4 HOLES
    for wing in ("m06_bed_wing_head", "m06_bed_wing_foot"):
        assert wing in by_dxf
        layers = by_dxf[wing]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == 4
        assert layers.get("HOLES", 0) == 4

    # Verify hollow center pad riser blank carries INNER_CUTOUTS + 4 HOLES
    riser_layers = by_dxf["m06_center_pad_riser_blank"]["verified_layers"]
    assert riser_layers.get("OUTER_PROFILE", 0) == 1
    assert riser_layers.get("INNER_CUTOUTS", 0) == 1
    assert riser_layers.get("HOLES", 0) == 4

    # Verify all 4 outrigger clevis brackets export OUTER_PROFILE + 2 HOLES
    for corner in ("left_front", "left_rear", "right_front", "right_rear"):
        clevis_layers = by_dxf[f"m06_leg_outrigger_clevis_{corner}"]["verified_layers"]
        assert clevis_layers.get("OUTER_PROFILE", 0) == 1
        assert clevis_layers.get("HOLES", 0) == 2
