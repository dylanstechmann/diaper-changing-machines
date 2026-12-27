"""CadQuery & ezdxf integration tests for the M11 exploded drawings and fabrication pack."""

from __future__ import annotations

from pathlib import Path

from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import (
    build_exploded_m11_graph,
    export_m11_fabrication_pack,
    partition_m11_subassemblies,
)
from diaper_machines.core.params import MachinePose
from diaper_machines.core.registry import get_builder

ROOT = Path(__file__).resolve().parents[2]


def test_m11_subassembly_partition_and_exploded_graph_cover_100_percent_of_parts():
    builder = get_builder("m11")
    params = builder.load_params(ROOT)
    ph0 = builder.motion_cycle(params)[0]
    nom = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))

    grouped = partition_m11_subassemblies(nom)
    assert list(grouped.keys()) == ["G1", "G2", "G3", "G4", "G5", "G6"]
    assert sum(len(v) for v in grouped.values()) == len(nom.parts)

    exploded = build_exploded_m11_graph(nom, scale=1.0)
    assert len(exploded.parts) == len(nom.parts)

    bb_nom = aabb_of_shape(nom.to_compound())
    bb_exp = aabb_of_shape(exploded.to_compound())
    # Exploded assembly expands cleanly along X (G3 magazine shift), Y (elevator/shuttle), and Z (bed/chassis)
    assert (bb_exp[3] - bb_exp[0]) > (bb_nom[3] - bb_nom[0]) + 25.0
    assert (bb_exp[4] - bb_exp[1]) > (bb_nom[4] - bb_nom[1]) + 250.0
    assert (bb_exp[5] - bb_exp[2]) > (bb_nom[5] - bb_nom[2]) + 300.0

    # Verify G6 cassettes A/B/C fan apart symmetrically (-160 / 0 / +160 mm) inside the chassis span
    nom_by_name = {p.name: p for p in nom.parts}
    exp_by_name = {p.name: p for p in exploded.parts}
    dx_a = exp_by_name["cass_a_carrier_frame"].location.toTuple()[0][0] - nom_by_name["cass_a_carrier_frame"].location.toTuple()[0][0]
    dx_b = exp_by_name["cass_b_carrier_tray"].location.toTuple()[0][0] - nom_by_name["cass_b_carrier_tray"].location.toTuple()[0][0]
    dx_c = exp_by_name["cass_c_carrier_tray"].location.toTuple()[0][0] - nom_by_name["cass_c_carrier_tray"].location.toTuple()[0][0]
    assert abs(dx_a - (-160.0)) < 1e-6
    assert abs(dx_b) < 1e-6
    assert abs(dx_c - 160.0) < 1e-6


def test_m11_fabrication_pack_exports_multilayer_dxfs_steps_stls_and_drawings(tmp_path):
    manifest = export_m11_fabrication_pack(
        root=ROOT,
        out_dir=tmp_path / "m11_pack",
        diaper_mode="standard_tabbed",
        run_slicer_audit=False,
        render_subassembly_views=False,
    )
    counts = manifest["counts"]
    assert manifest["validation_status"] == "pass"
    assert manifest["hardware_qualification_status"] == "unmeasured"
    assert counts["subassembly_groups"] == 6
    assert counts["step_files"] == 7  # FULL + G1..G6
    assert counts["dxf_files"] >= 14
    assert counts["stl_files"] >= 40
    assert counts["exploded_and_subassembly_drawings"] == 3

    by_dxf = {d["dxf_name"]: d for d in manifest["dxf_files"]}
    # Verify open-center plates exported INNER_CUTOUTS layer + HOLES layer
    for open_plate in ("m11_elevator_lift_platen", "m11_cass_a_carrier_frame"):
        assert open_plate in by_dxf
        layers = by_dxf[open_plate]["verified_layers"]
        assert layers.get("OUTER_PROFILE", 0) == 1
        assert layers.get("INNER_CUTOUTS", 0) == 1
        assert layers.get("HOLES", 0) >= 4
