"""Parametric CAD, dual-mode, mechanism synthesis, physical interlock fail-closed tests,
STEP/DXF roundtrip, PrusaSlicer manifold audits, and 14-machine interactive gallery tests
for Wave 2 machines (M04, M12, M13, M14, M06, M02, M03, M07, M09, M10)."""

from __future__ import annotations

import json
from pathlib import Path
import shutil

import cadquery as cq
import ezdxf
from pydantic import ValidationError
import pytest

from diaper_machines.core.collisions import check_assembly_connectivity, validate_assembly_pose
from diaper_machines.core.params import (
    MachinePose,
    load_hardware_reference,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.core.pipeline import build_machine, get_build, inspect_machine
from diaper_machines.core.registry import get_builder, list_machine_ids
from diaper_machines.schemas import validate_build_report

WAVE2_MACHINES = ["m04", "m12", "m13", "m14", "m06", "m02", "m03", "m07", "m09", "m10"]


def _volumetric_bom_mass_kg(graph, hw: dict) -> float:
    total = 0.0
    for pt in graph.parts:
        vol = float(pt.shape.Volume())
        dens = material_density_kg_m3(pt.material, hw)
        total += float(pt.mass_override_kg) if pt.mass_override_kg is not None else (vol * 1e-9) * dens
    return total


@pytest.mark.parametrize("machine_id", WAVE2_MACHINES)
@pytest.mark.parametrize("diaper_mode", ["standard_tabbed", "indexed_cassette"])
def test_wave2_machines_pass_both_diaper_modes_connectivity_and_invariants(machine_id: str, diaper_mode: str):
    root = project_root()
    hw = load_hardware_reference(root)
    builder, params, report = inspect_machine(
        machine_id,
        root=root,
        patch={"diaper_mode": diaper_mode, "max_trajectory_samples": 16},
    )
    assert report["status"] == "pass", f"{machine_id} [{diaper_mode}] failed: {report['failures'][:5]}"
    assert all(p["valid"] and p["solid_count"] == 1 and p["volume_mm3"] > 0.0 for p in report["parts"])
    assert report["trajectory"]["samples_evaluated"] >= 8
    assert report["trajectory"]["subdivision"].get("discontinuous_phase_junctions", 0) == 0

    # Single-component connectivity & zero floor clipping across EVERY motion phase boundary pose
    # (catches mid-stroke plunging rod detachments, empty-bed floating plates, and deployed clamshell gaps!)
    phases = builder.motion_cycle(params)
    ph0 = phases[0]
    nom_graph = builder.build_assembly(params, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
    phase_checks: list[tuple[str, object]] = [(f"00_{ph0.name}_start", nom_graph)]
    for p_idx, ph in enumerate(phases):
        g_end = builder.build_assembly(params, MachinePose(phase=ph.name, t=1.0, dof_values=dict(ph.end_pose)))
        phase_checks.append((f"{p_idx + 1:02d}_{ph.name}_end", g_end))
    for pose_tag, g_pose in phase_checks:
        conn = check_assembly_connectivity(g_pose, max_gap_mm=2.5)
        assert conn["status"] == "pass", f"{machine_id} [{diaper_mode}] {pose_tag} disconnected: {conn['disconnected_components']}"
        assert conn["component_count"] == 1
        assert conn["floor_clips"] == []

    # Volumetric BOM vs MJCF mass consistency
    bom_mass_kg = _volumetric_bom_mass_kg(nom_graph, hw)
    mj_mass_kg = report["mjcf_interface"]["total_estimated_mass_kg"]
    assert abs(bom_mass_kg - mj_mass_kg) < 0.05, f"{machine_id}: BOM {bom_mass_kg:.3f} != MJCF {mj_mass_kg:.3f}"

    # Honest simulation-only status boundary flags
    sb = report["status_boundary"]
    assert sb["simulation_only"] is True
    assert sb["physical_operation_authorized"] is False
    assert sb["manufacturing_release"] is False

    # Machine-specific engineering invariants
    kin = report["kinematic_analysis"]
    if machine_id == "m04":
        gv = kin["geneva_indexer"]
        assert abs(gv["dwell_ratio"] - 0.75) < 1e-6
        assert gv["pin_radial_clearance_mm"] >= 0.2
        assert gv["crescent_clearance_mm"] >= 0.25
        assert kin["station_count"] == 4
    elif machine_id == "m12":
        assert kin["bladder_relief_pressure_kpa"] <= 5.0
        assert kin["ultra_light_head_brep_mass_g"] < 150.0
        assert kin["five_bar_parallel"]["min_distal_transmission_deg"] >= 35.0
    elif machine_id == "m13":
        assert kin["primary_dof"] == 2
        cb = kin["counterbalance"]
        assert cb["passive_rear_return_verified"] is True
        assert cb["net_gravity_torque_range_nm"][1] < -0.25
    elif machine_id == "m14":
        assert kin["active_dof"] == 0
        assert kin["motors_count"] == 0
        assert kin["electronics_count"] == 0
        assert kin["tabletop_height_mm"] <= 360.0
        assert kin["wrap_wing_spring_force_n"] <= 12.0
    elif machine_id == "m06":
        assert all(s <= lim + 1e-3 for s, lim in zip(kin["stowed_size_mm"], [560.0, 360.0, 230.0]))
        assert kin["deployed_zmin_mm"] >= -0.5
        assert kin["leg_locking_strut_angle_deg"] >= 25.0
    elif machine_id == "m02":
        assert all(s <= lim + 1e-3 for s, lim in zip(kin["stowed_size_mm"], kin["stowed_limit_mm"]))
        assert kin["reach_margin_mm"] >= 20.0
    elif machine_id == "m03":
        assert kin["arm_count"] == 2
        assert kin["dof_per_arm"] == 5
        assert kin["max_analytic_ik_residual_mm"] < 0.05
        assert kin["min_arm_to_arm_separation_mm"] >= 45.0
    elif machine_id == "m07":
        assert kin["num_bays"] == 4
        assert kin["active_bay_gate_latched"] is True
        assert kin["overhead_rail_deflection_mm"] < 1.0
    elif machine_id == "m09":
        assert kin["continuum_arms"]["min_bend_radius_mm"] > 3.0 * params.continuum_pitch_radius_mm
        assert kin["canopy_brep_mass_properties"]["brep_canopy_mass_kg"] > 5.0
        assert kin["canopy_gas_strut_balance"]["max_handle_effort_n"] <= 25.0
        assert kin["uv_dual_mechanical_interlocks"]["canopy_closed_required"] is True
        assert kin["uv_dual_mechanical_interlocks"]["zero_occupancy_weight_required"] is True
    elif machine_id == "m10":
        assert kin["arch_count"] == 4
        assert kin["entry_gate_latched"] is True
        assert kin["estop_engaged"] is False


@pytest.mark.parametrize("machine_id", WAVE2_MACHINES)
@pytest.mark.parametrize("phantom_size", ["newborn_p05", "toddler_p95"])
def test_wave2_machines_clear_newborn_and_toddler_keepouts(machine_id: str, phantom_size: str):
    root = project_root()
    _, _, report = inspect_machine(
        machine_id,
        root=root,
        patch={"phantom_size": phantom_size, "max_trajectory_samples": 14},
    )
    assert report["status"] == "pass", f"{machine_id} [{phantom_size}] failed: {report['failures'][:4]}"
    assert all(
        kc["min_clearance_mm"] >= kc["required_mm"] - 1e-3
        for kc in report["trajectory"]["worst_keepout_clearances"]
    )


@pytest.mark.parametrize("machine_id", WAVE2_MACHINES)
def test_wave2_dual_diaper_modes_produce_distinct_geometry(machine_id: str):
    root = project_root()
    b = get_builder(machine_id)
    p_std = b.load_params(root, {"diaper_mode": "standard_tabbed"})
    p_idx = b.load_params(root, {"diaper_mode": "indexed_cassette"})
    ph_std = b.motion_cycle(p_std)[0]
    ph_idx = b.motion_cycle(p_idx)[0]
    g_std = b.build_assembly(p_std, MachinePose(phase="init", t=0.0, dof_values=dict(ph_std.start_pose)))
    g_idx = b.build_assembly(p_idx, MachinePose(phase="init", t=0.0, dof_values=dict(ph_idx.start_pose)))
    assert {p.name for p in g_std.parts} != {p.name for p in g_idx.parts}


@pytest.mark.parametrize("num_bays", [2, 3, 4])
def test_m07_modular_bay_counts_pass_and_stay_connected(num_bays: int):
    root = project_root()
    b, p, rep = inspect_machine("m07", root=root, patch={"num_bays": num_bays, "max_trajectory_samples": 12})
    assert rep["status"] == "pass", rep["failures"][:4]
    assert rep["kinematic_analysis"]["num_bays"] == num_bays
    ph0 = b.motion_cycle(p)[0]
    g0 = b.build_assembly(p, MachinePose(phase=ph0.name, t=0.0, dof_values=dict(ph0.start_pose)))
    conn = check_assembly_connectivity(g0, max_gap_mm=2.5)
    assert conn["component_count"] == 1
    assert conn["floor_clips"] == []


def test_wave2_strict_parameter_validation_rejects_unknown_and_nan():
    root = project_root()
    for mid in ("m04", "m12", "m13", "m14", "m06", "m07", "m09", "m10"):
        b = get_builder(mid)
        with pytest.raises(ValidationError):
            b.load_params(root, {"unknown_param_xyz": 42})
        with pytest.raises(ValidationError):
            b.load_params(root, {"minimum_clearance_mm": float("nan")})


def test_wave2_fail_closed_negative_invariants_and_interlocks():
    root = project_root()

    # M04: Tight Geneva slot clearance fails pin/slot invariant
    _, _, m04_bad = inspect_machine(
        "m04", root=root, patch={"geneva_slot_clearance_mm": 0.05, "max_trajectory_samples": 10}
    )
    assert m04_bad["status"] == "fail"
    assert any(f["check"] == "geneva_pin_slot_clearance" for f in m04_bad["failures"])

    # M12: Relief valve > 5.0 kPa MUST fail ceiling check
    _, _, m12_bad_p = inspect_machine(
        "m12", root=root, patch={"bladder_relief_pressure_kpa": 6.5, "max_trajectory_samples": 10}
    )
    assert m12_bad_p["status"] == "fail"
    assert any(f["check"] == "m12_bladder_relief_pressure_ceiling" for f in m12_bad_p["failures"])

    # M13: Excessive counterweight fails motor torque ceiling; insufficient trunnion arc margin fails;
    # and zero-counterweight OrbitalCArmDrive fails passive rear-return torque check directly
    _, _, m13_heavy = inspect_machine(
        "m13",
        root=root,
        patch={"counterweight_thickness_mm": 115.0, "max_motor_torque_nm": 18.0, "max_trajectory_samples": 10},
    )
    assert m13_heavy["status"] == "fail"
    assert any(f["check"] == "carm_peak_drive_torque" for f in m13_heavy["failures"])

    _, _, m13_short_arc = inspect_machine(
        "m13",
        root=root,
        patch={"arc_span_deg": 115.0, "orbital_park_deg": -65.0, "max_trajectory_samples": 8},
    )
    assert m13_short_arc["status"] == "fail"
    assert any(f["check"] == "carm_trunnion_engagement_margin" for f in m13_short_arc["failures"])

    from diaper_machines.subsystems import OrbitalCArmDrive
    cb_unbal = OrbitalCArmDrive(arc_radius_mm=445.0, arc_span_deg=140.0).analyze_counterbalance(
        theta_park_deg=-52.0,
        theta_max_deg=20.0,
        arc_mass_kg=1.0,
        toolhead_mass_kg=8.0,
        counterweight_mass_kg=0.0,
    )
    assert cb_unbal["status"] == "fail"
    assert any(f["check"] == "carm_passive_rear_return_torque" for f in cb_unbal["failures"])

    # M14: Wrap-wing spring force > 12 N fails ceiling check; pulling drawer while latched fails 3D B-Rep interlock!
    _, _, m14_bad = inspect_machine(
        "m14", root=root, patch={"wrap_spring_force_n": 18.0, "max_trajectory_samples": 10}
    )
    assert m14_bad["status"] == "fail"
    assert any(f["check"] == "m14_wrap_wing_spring_force_ceiling" for f in m14_bad["failures"])

    b14 = get_builder("m14")
    p14 = b14.load_params(root)
    g14_latch_fault = b14.build_assembly(
        p14,
        MachinePose(
            phase="fault_drawer_pull_while_latched",
            t=0.5,
            dof_values={"wing_fold_deg": 0.0, "treadle_deg": 16.0, "peel_deg": 0.0, "drawer_pull_mm": 40.0, "drawer_latched": 1.0},
        ),
    )
    r14_latch_fault = validate_assembly_pose(g14_latch_fault, min_clearance_mm=2.0)
    assert r14_latch_fault["status"] == "fail"
    assert any(
        f["check"] == "solid_interference"
        and set(f["parts"]) == {"drawer_interlock_cam_latch_bolt", "sealed_waste_slideout_drawer"}
        for f in r14_latch_fault["failures"]
    )

    # M06: Oversized .blend-like suitcase shell fails IATA carry-on envelope; closing lid on raised arm collides in 3D B-Rep
    _, _, m06_big = inspect_machine(
        "m06", root=root, patch={"shell_length_mm": 900.0, "max_trajectory_samples": 8}
    )
    assert m06_big["status"] == "fail"
    assert any(f["check"] == "m06_carryon_envelope" for f in m06_big["failures"])

    b6 = get_builder("m06")
    p6 = b6.load_params(root)
    g6_fault = b6.build_assembly(
        p6,
        MachinePose(
            phase="fault_lid_close_arm_up",
            t=0.5,
            dof_values={"leg_fold_deg": 0.0, "leg_ext_frac": 1.0, "lid_deg": 25.0, "wing_ext_mm": 0.0, "arm_rise_mm": p6.arm_deploy_rise_mm, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
        ),
    )
    r6_fault = validate_assembly_pose(g6_fault, min_clearance_mm=2.0)
    assert r6_fault["status"] == "fail"
    assert any(f["check"] == "solid_interference" for f in r6_fault["failures"])

    # M02: Shortened arm without telescoping extension fails ONLY reach coverage (no Link3/elbow crash);
    # physically impossible single-stage over-extension rejected by Pydantic; closing lid on raised arm collides
    _, _, m02_short = inspect_machine(
        "m02",
        root=root,
        patch={"arm_link1_mm": 70.0, "arm_link2_mm": 70.0, "arm_telescope_ext_mm": 0.0, "max_trajectory_samples": 8},
    )
    assert m02_short["status"] == "fail"
    assert [f["check"] for f in m02_short["failures"]] == ["m02_arm_reach_coverage"]

    b2 = get_builder("m02")
    with pytest.raises(ValidationError):
        b2.load_params(root, {"arm_telescope_ext_mm": 135.0})
    p2 = b2.load_params(root)
    g2_fault = b2.build_assembly(
        p2,
        MachinePose(
            phase="fault_pod_close_arm_up",
            t=0.5,
            dof_values={"lid_deg": 25.0, "head_ext_mm": 0.0, "track_x_mm": p2.track_x_max_mm, "arm_rise_mm": p2.arm_deploy_rise_mm, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0, "tele_ext_mm": 0.0},
        ),
    )
    r2_fault = validate_assembly_pose(g2_fault, min_clearance_mm=2.0)
    assert r2_fault["status"] == "fail"
    assert any(f["check"] == "solid_interference" for f in r2_fault["failures"])

    # M03: Dual arms commanded to shared center fail BOTH anti-collision AND 3D B-Rep solid_interference; out-of-reach fails IK
    _, _, m03_clash = inspect_machine(
        "m03",
        root=root,
        patch={"front_service_x_mm": 200.0, "front_service_y_mm": 0.0, "rear_service_x_mm": 200.0, "rear_service_y_mm": 0.0, "max_trajectory_samples": 10},
    )
    assert m03_clash["status"] == "fail"
    assert any(f["check"] == "m03_arm_to_arm_anticollision" for f in m03_clash["failures"])
    assert any(f["check"] == "solid_interference" for f in m03_clash["failures"])

    _, _, m03_oor = inspect_machine(
        "m03", root=root, patch={"front_service_x_mm": -180.0, "max_trajectory_samples": 8}
    )
    assert m03_oor["status"] == "fail"
    assert any(f["check"] == "m03_analytic_ik_reachability" for f in m03_oor["failures"])

    # M07: Unlatched bay door MUST fail BOTH kinematic interlock AND 3D B-Rep solid_interference on rail blocker,
    # while cleanly clearing BOTH stationary overhead steel rails (no ghost overlap through rails)!
    _, _, m07_unlatched = inspect_machine(
        "m07", root=root, patch={"active_bay_gate_latched": False, "max_trajectory_samples": 12}
    )
    assert m07_unlatched["status"] == "fail"
    assert any(f["check"] == "m07_bay_door_interlock" for f in m07_unlatched["failures"])
    assert any(
        f["check"] == "solid_interference"
        and any("shared_overhead_carriage" in n for n in f["parts"])
        and any("rail_interlock_blocker" in n for n in f["parts"])
        for f in m07_unlatched["failures"]
    )
    assert not any(
        f["check"] == "solid_interference" and any("shared_overhead_rail" in n for n in f["parts"])
        for f in m07_unlatched["failures"]
    )

    # M09: Extreme continuum bend (120 deg) must still pass cleanly; opening UV shutter while canopy open
    # OR bed occupied MUST fail BOTH kinematic AND 3D B-Rep cam interference!
    _, _, m09_steep = inspect_machine(
        "m09", root=root, patch={"continuum_max_bend_deg": 120.0, "max_trajectory_samples": 10}
    )
    assert m09_steep["status"] == "pass", m09_steep["failures"][:4]

    _, _, m09_canopy = inspect_machine(
        "m09", root=root, patch={"force_uv_open_while_canopy_open": True, "max_trajectory_samples": 10}
    )
    assert m09_canopy["status"] == "fail"
    assert any(f["check"] == "m09_uv_shutter_canopy_interlock" for f in m09_canopy["failures"])
    assert any(
        f["check"] == "solid_interference"
        and set(f["parts"]) == {"uv_mechanical_shutter", "uv_canopy_interlock_cam"}
        for f in m09_canopy["failures"]
    )

    _, _, m09_occ = inspect_machine(
        "m09", root=root, patch={"force_uv_open_while_occupied": True, "max_trajectory_samples": 10}
    )
    assert m09_occ["status"] == "fail"
    assert any(f["check"] == "m09_uv_shutter_occupancy_interlock" for f in m09_occ["failures"])
    assert any(
        f["check"] == "solid_interference"
        and set(f["parts"]) == {"uv_mechanical_shutter", "uv_weight_interlock_cam"}
        for f in m09_occ["failures"]
    )

    # M10: Unlatched entry gate OR engaged E-stop MUST fail BOTH kinematic interlock AND 3D B-Rep pallet stop collision,
    # while cleanly clearing ALL conveyor bed rollers AND the E-stop pedestal cabinet!
    for fault_patch in ({"entry_gate_latched": False}, {"estop_engaged": True}):
        _, _, m10_fault = inspect_machine("m10", root=root, patch={**fault_patch, "max_trajectory_samples": 12})
        assert m10_fault["status"] == "fail"
        assert any(f["check"] == "m10_safety_gate_estop_interlock" for f in m10_fault["failures"])
        assert any(
            f["check"] == "solid_interference"
            and set(f["parts"]) == {"indexed_cradle_pallet", "mechanical_pallet_stop_blocker"}
            for f in m10_fault["failures"]
        )
        assert not any(
            f["check"] == "solid_interference"
            and any("conveyor_bed_roller" in n or "operator_estop_pedestal" in n for n in f["parts"])
            for f in m10_fault["failures"]
        )


def test_wave2_build_step_dxf_stl_prusaslicer_and_fail_closed_gating():
    root = project_root()
    cleanup_dirs: list[Path] = []
    try:
        # 1. Passing build on M12 (5-bar DXF linkages + 19 printable STLs + STEP + GLB + BOM + PNGs)
        rep = build_machine("m12", root=root, label="pytest-w2-m12", patch={"max_trajectory_samples": 12})
        validate_build_report(rep)
        assert rep["status"] == "pass", rep["failures"]
        assert rep["fabrication_exports"] is True
        bdir, _ = get_build("m12", rep["build_id"], root=root)
        cleanup_dirs.append(bdir)

        step_path = bdir / "exports" / "assembly.step"
        imported = cq.importers.importStep(str(step_path)).val()
        assert imported.isValid() and imported.Volume() > 0.0

        dxf_files = sorted((bdir / "exports" / "dxf").glob("*.dxf"))
        assert len(dxf_files) >= 4
        doc = ezdxf.readfile(str(dxf_files[0]))
        assert doc.header["$INSUNITS"] == 4

        audit = rep["printability_audit"]
        assert audit["status"] == "pass"
        assert audit["checked_count"] >= 10
        for rec in audit["results"]:
            assert rec["available"] is True
            assert rec["manifold"] is True
            assert rec["volume_mm3"] > 0.0
            assert max(rec["size_x_mm"] or 0.0, rec["size_y_mm"] or 0.0, rec["size_z_mm"] or 0.0) <= 250.0

        assert abs(rep["bom_summary"]["total_estimated_mass_kg"] - rep["mjcf_interface"]["total_estimated_mass_kg"]) < 0.05

        # 2. Fail-closed export gating on M09 UV canopy interlock violation
        fail_rep = build_machine(
            "m09",
            root=root,
            label="pytest-w2-m09-fail",
            patch={"force_uv_open_while_canopy_open": True, "max_trajectory_samples": 8},
        )
        validate_build_report(fail_rep)
        assert fail_rep["status"] == "fail"
        assert fail_rep["fabrication_exports"] is False
        fdir, _ = get_build("m09", fail_rep["build_id"], root=root)
        cleanup_dirs.append(fdir)
        assert not (fdir / "exports").exists()
        assert [p for p in fdir.rglob("*") if p.suffix in (".step", ".stl", ".dxf")] == []
        assert (fdir / "views" / "isometric.png").read_bytes().startswith(b"\x89PNG")
        assert (fdir / "assembly.glb").is_file()
    finally:
        for d in cleanup_dirs:
            if d.exists():
                shutil.rmtree(d)


def test_gallery_manifest_and_all_14_machine_assets(tmp_path):
    root = project_root()
    web_dir = root / "web"
    assert (web_dir / "index.html").is_file()
    assert (web_dir / "vendor" / "model-viewer.min.js").is_file()
    assert (web_dir / "vendor" / "LICENSE-model-viewer").is_file()

    manifest_path = web_dir / "gallery-manifest.json"
    assert manifest_path.is_file(), "Run scripts/build_gallery.py to generate web/gallery-manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    expected_ids = list_machine_ids()
    assert len(expected_ids) == 14
    assert manifest["machine_count"] == 14
    assert manifest["status_boundary"]["simulation_only"] is True
    assert manifest["status_boundary"]["physical_operation_authorized"] is False

    seen_ids = [m["machine_id"] for m in manifest["machines"]]
    assert sorted(seen_ids) == expected_ids

    assets_present = (web_dir / "assets").is_dir()

    for entry in manifest["machines"]:
        mid = entry["machine_id"]
        assert entry["status"] == "pass", f"Gallery entry {mid} not passing"
        assert entry["connectivity_components"] == 1
        assert entry["floor_clip_count"] == 0
        assert len(entry["phases"]) >= 2
        assert len(entry["bom"]) == entry["mass_summary"]["part_count"]
        assert isinstance(entry["assets"].get("keepout_phase_label"), str) and entry["assets"]["keepout_phase_label"]
        assert isinstance(entry["assets"].get("keepout_dof_values"), dict)
        assert entry["assets"]["keepout_glb"].startswith(f"assets/{mid}/")
        for ph in entry["phases"]:
            assert ph["glb"].startswith(f"assets/{mid}/") and ph["glb"].endswith(".glb")
        for vname in ("isometric", "front", "top", "side"):
            vrel = entry["assets"]["views"][vname]
            assert vrel.startswith(f"assets/{mid}/") and vrel.endswith(".png")

        if assets_present:
            for ph in entry["phases"]:
                glb_path = web_dir / ph["glb"]
                assert glb_path.is_file(), f"Missing GLB {glb_path}"
                assert glb_path.read_bytes()[:4] == b"glTF", f"Invalid GLB magic in {glb_path}"

            ko_glb = web_dir / entry["assets"]["keepout_glb"]
            assert ko_glb.is_file() and ko_glb.read_bytes()[:4] == b"glTF"

            for vname in ("isometric", "front", "top", "side"):
                png_path = web_dir / entry["assets"]["views"][vname]
                assert png_path.is_file() and png_path.read_bytes()[:4] == b"\x89PNG"

    if not assets_present:
        # Fresh git checkout / CI (where binary web/assets/ is gitignored): run a real
        # end-to-end build_gallery smoke generation into tmp_path to verify GLB + PNG output.
        import importlib.util

        spec = importlib.util.spec_from_file_location("build_gallery_mod", root / "scripts" / "build_gallery.py")
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        smoke_dir = tmp_path / "web_smoke"
        smoke_manifest = mod.build_gallery(
            root=root,
            out_dir=smoke_dir,
            machine_ids=["m14"],
            max_phases=2,
            max_samples=8,
        )
        assert smoke_manifest["machine_count"] == 1
        m14 = smoke_manifest["machines"][0]
        assert m14["status"] == "pass"
        for ph in m14["phases"]:
            p_glb = smoke_dir / ph["glb"]
            assert p_glb.is_file() and p_glb.read_bytes()[:4] == b"glTF"
        ko_p = smoke_dir / m14["assets"]["keepout_glb"]
        assert ko_p.is_file() and ko_p.read_bytes()[:4] == b"glTF"
        for vname in ("isometric", "front", "top", "side"):
            p_png = smoke_dir / m14["assets"]["views"][vname]
            assert p_png.is_file() and p_png.read_bytes()[:4] == b"\x89PNG"
