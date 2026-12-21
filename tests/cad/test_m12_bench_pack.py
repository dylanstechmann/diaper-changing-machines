"""CadQuery & ezdxf integration tests for the M12 Soft-Pneumatic + 5-Bar exploded drawings & fab pack."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m12_graph,
    export_m12_fabrication_pack,
    partition_m12_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("diaper_mode,expected_parts", [("standard_tabbed", 92), ("indexed_cassette", 91)])
def test_m12_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts(diaper_mode: str, expected_parts: int):
    builder = get_builder("m12")
    params = builder.load_params(ROOT, patch={"diaper_mode": diaper_mode})
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m12_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts) == expected_parts

    exploded = build_exploded_m12_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 150.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 250.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 300.0

    # Verify lower-bay magazine/waste fanned +-220 mm along X in G4
    nom_by_name = {p.name: p for p in nom.parts}
    exp_by_name = {p.name: p for p in exploded.parts}
    dx_mag = exp_by_name["m12_mag_magazine_housing"].location.toTuple()[0][0] - nom_by_name["m12_mag_magazine_housing"].location.toTuple()[0][0]
    dx_wst = exp_by_name["m12_waste_sealed_waste_pail"].location.toTuple()[0][0] - nom_by_name["m12_waste_sealed_waste_pail"].location.toTuple()[0][0]
    assert abs(dx_mag - (-220.0)) < 1e-6
    assert abs(dx_wst - 220.0) < 1e-6


def test_m12_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m12_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m12_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["schema"] == "diaper-changing-machines/m12-fab-pack-manifest/1"
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["total_parts"] == 92
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] == 18
    assert counts["stl_files"] == 17
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify pocketed top subdeck, lower shelf, and bed structural deck carry 6 INNER_CUTOUTS pockets + 6 HOLES
    for plate in ("m12_cabinet_top_subdeck", "m12_lower_actuator_shelf", "m12_bed_structural_deck"):
        assert plate in by_dxf
        layers = by_dxf[plate]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == 6
        assert layers.get("HOLES", 0) == 6

    # Verify all 4 base-driven 5-bar parallel links + relief manifold + rear anti-tip brackets exist
    for name in (
        "m12_5bar_proximal_left",
        "m12_5bar_proximal_right",
        "m12_5bar_distal_left",
        "m12_5bar_distal_right",
        "m12_mechanical_5kpa_relief_manifold",
        "m12_wall_antitip_bracket_left",
        "m12_wall_antitip_bracket_right",
    ):
        assert name in by_dxf
        assert by_dxf[name]["verified_layers"].get("OUTER_PROFILE", 0) == 1
        assert by_dxf[name]["verified_layers"].get("HOLES", 0) >= 2
