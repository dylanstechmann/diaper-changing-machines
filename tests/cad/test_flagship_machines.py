"""Parametric CAD, dual-mode, mechanism synthesis, negative-interference,
STEP/DXF roundtrip, PrusaSlicer printability, and fail-closed export-gating tests
for Wave 1 flagship non-humanoid machines (M11, M01, M08, M05)."""

from __future__ import annotations

from pathlib import Path
import shutil

import cadquery as cq
import ezdxf
import pytest

from diaper_machines.core.collisions import aabb_of_shape, check_assembly_connectivity, validate_assembly_pose
from diaper_machines.core.params import MachinePose, project_root
from diaper_machines.core.pipeline import build_machine, get_build, inspect_machine
from diaper_machines.core.registry import get_builder
from diaper_machines.schemas import validate_build_report


@pytest.mark.parametrize("machine_id", ["m11", "m01", "m08", "m05"])
@pytest.mark.parametrize("diaper_mode", ["standard_tabbed", "indexed_cassette"])
def test_flagship_machines_pass_both_diaper_modes(machine_id: str, diaper_mode: str):
    root = project_root()
    _, _, report = inspect_machine(machine_id, root=root, patch={"diaper_mode": diaper_mode})
    assert report["status"] == "pass", f"{machine_id} [{diaper_mode}] failed: {report['failures'][:5]}"
    assert report["part_count"] >= 45
    assert all(p["valid"] and p["solid_count"] == 1 and p["volume_mm3"] > 0.0 for p in report["parts"])
    assert report["trajectory"]["samples_evaluated"] >= 10
    assert report["trajectory"]["subdivision"].get("discontinuous_phase_junctions", 0) == 0

    # Verify physical connectivity (zero floating/disconnected sub-assemblies) & zero floor clipping
    # across EVERY motion phase boundary pose (matching Wave 2 multi-pose gate for 14/14 coverage)
    builder = get_builder(machine_id)
    p = builder.load_params(root, {"diaper_mode": diaper_mode})
    phases = builder.motion_cycle(p)
    ph0 = phases[0]
    nom_graph = builder.build_assembly(p, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
    phase_checks = [(f"00_{ph0.name}_start", nom_graph)]
    for p_idx, ph in enumerate(phases):
        g_end = builder.build_assembly(p, MachinePose(phase=ph.name, t=1.0, dof_values=dict(ph.end_pose)))
        phase_checks.append((f"{p_idx + 1:02d}_{ph.name}_end", g_end))
    for pose_tag, g_pose in phase_checks:
        conn = check_assembly_connectivity(g_pose, max_gap_mm=2.5)
        assert conn["status"] == "pass", (
            f"{machine_id} [{diaper_mode}] {pose_tag} disconnected: {conn['disconnected_components']}"
        )
        assert conn["component_count"] == 1
        assert conn["floor_clips"] == []

    # Verify honest simulation-only status boundary flags
    sb = report["status_boundary"]
    assert sb["simulation_only"] is True
    assert sb["physical_operation_authorized"] is False
    assert sb["manufacturing_release"] is False

    # Verify machine-specific engineering invariants
    kin = report["kinematic_analysis"]
    if machine_id == "m11":
        assert kin["overhead_moving_mass_kg"] == 0.0
        assert kin["net_passive_downward_retract_force_n"] > 20.0
        assert kin["shuttle_rail_deflection_mm"] < 0.8
        assert kin["apply_stage_force_ceiling_n"] <= 10.0
    elif machine_id == "m01":
        assert kin["euler_bernoulli_deflection_mm"] < 0.5
        assert kin["x_reserve_mm"]["left"] > 0.0 and kin["x_reserve_mm"]["right"] > 0.0
    elif machine_id == "m08":
        assert kin["active_dof"] == 0
        assert kin["motors_count"] == 0
        assert kin["electronics_count"] == 0
        fb = kin["four_bar_synthesis"]
        assert fb["grashof"]["is_grashof"] is True
        assert fb["min_transmission_angle_deg"] >= 40.0
    elif machine_id == "m05":
        assert kin["stowed_wall_depth_mm"] <= 165.0
        assert kin["table_brep_mass_properties"]["brep_table_mass_kg"] > 5.0
        gs = kin["gas_strut_balance"]
        assert gs["max_handle_effort_n"] <= 25.0
        assert gs["has_overcenter_stow_detent"] is True
        # Verify kinematic_analysis stowed depth matches actual 3D B-Rep bounding box depth <= 165 mm
        bb = aabb_of_shape(nom_graph.to_compound())
        actual_depth_y = bb[4] - bb[1]
        assert abs(kin["stowed_wall_depth_mm"] - actual_depth_y) < 1e-2
        assert actual_depth_y <= 165.0 + 1e-3, f"Stowed 3D B-Rep depth {actual_depth_y:.2f} mm exceeds 165 mm"


@pytest.mark.parametrize("machine_id", ["m11", "m01", "m08", "m05"])
@pytest.mark.parametrize("phantom_size", ["newborn_p05", "toddler_p95"])
def test_flagship_machines_clear_newborn_and_toddler_phantom_keepouts(machine_id: str, phantom_size: str):
    root = project_root()
    _, _, report = inspect_machine(
        machine_id,
        root=root,
        patch={"phantom_size": phantom_size, "max_trajectory_samples": 16},
    )
    assert report["status"] == "pass", f"{machine_id} [{phantom_size}] failed: {report['failures'][:4]}"
    assert all(
        kc["min_clearance_mm"] >= kc["required_mm"] - 1e-3
        for kc in report["trajectory"]["worst_keepout_clearances"]
    )


@pytest.mark.parametrize("machine_id", ["m11", "m01", "m08", "m05"])
def test_dual_diaper_modes_produce_distinct_geometry(machine_id: str):
    root = project_root()
    b = get_builder(machine_id)
    p_std = b.load_params(root, {"diaper_mode": "standard_tabbed"})
    p_idx = b.load_params(root, {"diaper_mode": "indexed_cassette"})
    ph_std = b.motion_cycle(p_std)[0]
    ph_idx = b.motion_cycle(p_idx)[0]
    g_std = b.build_assembly(p_std, MachinePose(phase="init", t=0.0, dof_values=dict(ph_std.start_pose)))
    g_idx = b.build_assembly(p_idx, MachinePose(phase="init", t=0.0, dof_values=dict(ph_idx.start_pose)))
    names_std = {p.name for p in g_std.parts}
    names_idx = {p.name for p in g_idx.parts}
    assert names_std != names_idx, f"{machine_id} standard_tabbed and indexed_cassette must have distinct parts"


def test_negative_interference_and_keepout_detection():
    root = project_root()

    # 1. M01 driving overhead toolhead over AND down into occupant torso/head keep-out MUST fail with keepout_violation
    _, _, m01_bad = inspect_machine(
        "m01",
        root=root,
        patch={"x_work_min_mm": -180.0, "z_plunge_max_mm": 195.0, "max_trajectory_samples": 12},
    )
    assert m01_bad["status"] == "fail"
    assert any(f["check"] == "keepout_violation" for f in m01_bad["failures"])

    # 2. M11 with cabinet too narrow for 3-cassette shuttle MUST fail travel envelope + collision
    _, _, m11_bad = inspect_machine("m11", root=root, patch={"cabinet_width_mm": 1000.0, "cassette_pitch_mm": 220.0, "max_trajectory_samples": 12})
    assert m11_bad["status"] == "fail"
    assert any(f["check"] in ("m11_shuttle_travel_envelope", "solid_interference") for f in m11_bad["failures"])

    # 3. M08 with non-Grashof / bad transmission angle 4-bar linkage MUST fail
    _, _, m08_bad = inspect_machine(
        "m08",
        root=root,
        patch={"l2_crank_mm": 150.0, "l3_coupler_mm": 140.0, "l4_rocker_mm": 110.0, "max_trajectory_samples": 10},
    )
    assert m08_bad["status"] == "fail"
    assert any(f["check"].startswith("four_bar_") for f in m08_bad["failures"])

    # 4. M05 exceeding 165 mm stowed depth limit MUST fail
    _, _, m05_bad = inspect_machine("m05", root=root, patch={"hinge_y_mm": -145.0, "max_trajectory_samples": 10})
    assert m05_bad["status"] == "fail"
    assert any(f["check"] == "m05_stowed_depth" for f in m05_bad["failures"])

    # 5. M05 folding table while SCARA assist arm is still deployed MUST fail with solid_interference
    b5 = get_builder("m05")
    p5 = b5.load_params(root)
    fault_pose = MachinePose(
        phase="fault_fold",
        t=0.5,
        dof_values={"fold_angle_deg": 30.0, "arm_rail_z_mm": p5.arm_work_z_mm, "arm_yaw_deg": 50.0, "arm_elbow_deg": -10.0},
    )
    fault_res = validate_assembly_pose(b5.build_assembly(p5, fault_pose), min_clearance_mm=2.0)
    assert fault_res["status"] == "fail"
    assert any(f["check"] == "solid_interference" for f in fault_res["failures"])

    # 6. M11 safe lift stroke limit (100 mm passes, 120 mm fails cleanly) + +-5 mm misalignment check
    _, _, m11_max = inspect_machine("m11", root=root, patch={"lift_stroke_mm": 100.0, "max_trajectory_samples": 18})
    assert m11_max["status"] == "pass", m11_max["failures"][:3]
    _, _, m11_over = inspect_machine("m11", root=root, patch={"lift_stroke_mm": 120.0, "max_trajectory_samples": 18})
    assert m11_over["status"] == "fail"
    assert any(f["check"] == "m11_lift_stroke_aperture_limit" for f in m11_over["failures"])

    b11 = get_builder("m11")
    p11 = b11.load_params(root)
    pos11 = b11._shuttle_positions(p11)
    for cname in ("cassette_a", "cassette_b", "cassette_c"):
        for dx in (-5.0, 5.0):
            g_mis = b11.build_assembly(
                p11,
                MachinePose(
                    phase=f"misalign_{cname}_{dx}",
                    t=0.5,
                    dof_values={
                        "shuttle_x_mm": pos11[cname] + dx,
                        "lift_z_mm": 90.0,
                        "thigh_tilt_deg": 18.0,
                        "peel_deg": 24.0 if cname == "cassette_a" else 0.0,
                        "wing_fold_deg": 28.0 if cname == "cassette_c" else 0.0,
                    },
                ),
            )
            r_mis = validate_assembly_pose(g_mis, min_clearance_mm=2.0)
            assert r_mis["status"] == "pass", f"M11 {cname} dx={dx} failed: {r_mis['failures'][:2]}"


def test_passing_build_exports_step_dxf_stl_prusaslicer_and_failed_build_gates_exports():
    root = project_root()
    cleanup_dirs: list[Path] = []
    try:
        # Passing build on M08 (has DXF linkages + ratchet + bell-crank + printable STLs + STEP + PNGs + GLB + BOM)
        pass_rep = build_machine("m08", root=root, label="pytest-m08-pass", patch={"max_trajectory_samples": 12})
        validate_build_report(pass_rep)
        assert pass_rep["status"] == "pass", pass_rep["failures"]
        assert pass_rep["fabrication_exports"] is True

        build_dir, loaded = get_build("m08", pass_rep["build_id"], root=root)
        cleanup_dirs.append(build_dir)
        assert not loaded["stale_source"]

        # STEP roundtrip check
        step_path = build_dir / "exports" / "assembly.step"
        assert step_path.is_file()
        imported = cq.importers.importStep(str(step_path)).val()
        assert imported.isValid() and imported.Volume() > 0.0

        # DXF roundtrip check (ezdxf)
        dxf_files = sorted((build_dir / "exports" / "dxf").glob("*.dxf"))
        assert len(dxf_files) >= 5
        doc = ezdxf.readfile(str(dxf_files[0]))
        assert doc.header["$INSUNITS"] == 4
        assert len(list(doc.modelspace())) >= 1

        # PrusaSlicer headless STL manifold printability & standard-bed size (<=250 mm) audit
        audit = pass_rep["printability_audit"]
        assert audit["status"] == "pass"
        assert audit["checked_count"] >= 4
        for rec in audit["results"]:
            assert rec["available"] is True
            assert rec["manifold"] is True
            assert rec["volume_mm3"] > 0.0
            assert max(rec["size_x_mm"] or 0.0, rec["size_y_mm"] or 0.0, rec["size_z_mm"] or 0.0) <= 250.0

        # Visual views and GLB + BOM checks
        assert (build_dir / "assembly.glb").is_file()
        assert (build_dir / "bom.csv").is_file()
        for view in ("isometric", "front", "top", "side"):
            png = build_dir / "views" / f"{view}.png"
            assert png.is_file() and png.read_bytes().startswith(b"\x89PNG")

        # Fail-closed export gating on deliberately colliding M01 build
        fail_rep = build_machine(
            "m01",
            root=root,
            label="pytest-m01-fail",
            patch={"x_work_min_mm": -180.0, "z_plunge_max_mm": 195.0, "max_trajectory_samples": 10},
        )
        validate_build_report(fail_rep)
        assert fail_rep["status"] == "fail"
        assert fail_rep["fabrication_exports"] is False
        fail_dir, _ = get_build("m01", fail_rep["build_id"], root=root)
        cleanup_dirs.append(fail_dir)
        assert not (fail_dir / "exports").exists()
        leaked = [p for p in fail_dir.rglob("*") if p.suffix in (".step", ".stl", ".dxf")]
        assert leaked == []
        # Diagnostic visual outputs must still be preserved for debugging
        assert (fail_dir / "views" / "isometric.png").read_bytes().startswith(b"\x89PNG")
        assert (fail_dir / "assembly.glb").is_file()

        # Fail-closed build on non-assemblable M08 4-bar linkage MUST NOT crash and MUST emit zero exports
        unasm_rep = build_machine(
            "m08",
            root=root,
            label="pytest-m08-unasm",
            patch={"l2_crank_mm": 150.0, "l3_coupler_mm": 140.0, "l4_rocker_mm": 110.0, "max_trajectory_samples": 8},
            run_slicer_audit=False,
        )
        validate_build_report(unasm_rep)
        assert unasm_rep["status"] == "fail"
        assert unasm_rep["fabrication_exports"] is False
        unasm_dir, _ = get_build("m08", unasm_rep["build_id"], root=root)
        cleanup_dirs.append(unasm_dir)
        assert not (unasm_dir / "exports").exists()
    finally:
        for d in cleanup_dirs:
            if d.exists():
                shutil.rmtree(d)
