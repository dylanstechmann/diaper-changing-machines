"""Tests for automated CadQuery -> trimesh + manifold3d -> MuJoCo 4.1.0 compiler,
<=64-vertex convex collision hull separation, volumetric inertia parity, open
perineal aperture preservation, motors_off static settle across all 14 machines,
and static+physical MJCF audits."""

from __future__ import annotations

import math

import mujoco
import numpy as np
import pytest

from diaper_machines.core.params import project_root
from diaper_machines.core.registry import list_machine_ids
from diaper_machines.sim.cad_to_mjcf import (
    MAX_HULL_VERTICES,
    compile_machine_mjcf,
    verify_motors_off_static_settle,
)
from diaper_machines.sim.renders_and_audit import (
    FLAGSHIP_RENDER_MACHINES,
    audit_mjcf_static_and_physical,
    render_machine_keyframe_sheet,
)

ALL_14_MACHINES = list_machine_ids()


@pytest.mark.parametrize("machine_id", ALL_14_MACHINES)
def test_compile_all_14_machines_and_motors_off_static_settle(machine_id: str, tmp_path):
    root = project_root()
    asset = compile_machine_mjcf(machine_id, out_dir=tmp_path / machine_id, root=root)

    assert asset.xml_path.is_file()
    assert asset.visual_geom_count >= 1
    assert asset.collision_geom_count >= 4
    assert asset.max_collision_hull_verts <= MAX_HULL_VERTICES
    assert asset.truncated_collision_meshes == []

    # Volumetric BOM mass vs compiled MuJoCo mass parity (< 1.5% tolerance)
    rel_err = abs(asset.compiled_total_mass_kg - asset.bom_total_mass_kg) / max(asset.bom_total_mass_kg, 1e-6)
    assert rel_err < 0.015, f"{machine_id}: compiled {asset.compiled_total_mass_kg} != BOM {asset.bom_total_mass_kg}"

    # Verify visual/collision group separation & zero visual mass directly on compiled model
    model = mujoco.MjModel.from_xml_path(str(asset.xml_path))
    for gid in range(int(model.ngeom)):
        grp = int(model.geom_group[gid])
        assert grp in (2, 3), f"{machine_id}: geom {gid} in disallowed group {grp}"
        if grp == 2:
            assert int(model.geom_contype[gid]) == 0
            assert int(model.geom_conaffinity[gid]) == 0
        else:
            assert int(model.geom_contype[gid]) > 0
            assert float(model.geom_rgba[gid, 3]) >= 0.35
            mid_mesh = int(model.geom_dataid[gid])
            if mid_mesh >= 0:
                assert int(model.mesh_vertnum[mid_mesh]) <= MAX_HULL_VERTICES

    # Purely mechanical machines must have ZERO active actuators
    if machine_id in ("m08", "m14"):
        assert int(model.nu) == 0

    # Spatial tendons on M05 (gas struts), M09 (gas struts + continuum), M12 (parallel tendons)
    if machine_id in ("m05", "m09", "m12"):
        assert int(model.ntendon) >= 2
        assert asset.has_spatial_tendons is True

    # Magnetic breakaway welds on M11, M01, M12, M13, M04
    if machine_id in ("m11", "m01", "m12", "m13", "m04"):
        assert len(asset.breakaway_welds) >= 1
        assert int(model.neq) >= 1

    # Pneumatic bladder < 5 kPa force-capped actuator on M12 (3-chamber CAD area = 3 * 0.052 * 0.140 = 0.02184 m^2)
    if machine_id == "m12":
        assert asset.bladder_pressure_cap_kpa is not None and asset.bladder_pressure_cap_kpa <= 5.0
        aid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_ACTUATOR), "low_pressure_blower"))
        assert aid >= 0
        assert bool(model.actuator_forcelimited[aid]) is True
        f_cap_n = float(model.actuator_forcerange[aid, 1])
        cad_3chamber_area_m2 = 3.0 * (0.052 * 0.140)
        implied_pressure_kpa = (f_cap_n / cad_3chamber_area_m2) / 1000.0
        assert 0.0 < implied_pressure_kpa <= 5.0, f"M12 bladder implied pressure {implied_pressure_kpa:.2f} kPa > 5 kPa"

    # Motors-off static settle check
    settle = verify_motors_off_static_settle(asset, duration_s=0.5)
    assert settle["status"] == "pass", f"{machine_id} motors_off settle failed: {settle}"
    assert settle["nan_free"] is True


def test_m11_open_perineal_aperture_is_not_bridged_by_collision_hulls(tmp_path):
    """Verify manifold3d decomposition keeps M11's open perineal service window unobstructed."""
    root = project_root()
    asset = compile_machine_mjcf("m11", out_dir=tmp_path / "m11_ap", root=root)
    model = mujoco.MjModel.from_xml_path(str(asset.xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # Probe vertical ray straight through the center of M11's perineal aperture
    ap_x, ap_y, bed_z = asset.pelvis_pos_m
    ray_origin = np.array([ap_x, ap_y, bed_z + 0.08], dtype=np.float64)
    ray_dir = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    geomgroup = np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8)  # collision group 3 only
    geomid_out = np.array([-1], dtype=np.int32)
    dist = mujoco.mj_ray(model, data, ray_origin, ray_dir, geomgroup, 1, -1, geomid_out)

    # Ray MUST pass cleanly through the open mattress/deck window (z = bed_z..bed_z-0.06)
    # without hitting bed_elastomer_mattress or bed_structural_deck!
    if dist >= 0.0 and geomid_out[0] >= 0:
        hit_z = float(ray_origin[2] - dist)
        hit_name = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_GEOM), int(geomid_out[0])) or ""
        assert "bed_elastomer_mattress" not in hit_name, f"Perineal window bridged by {hit_name} at z={hit_z:.3f}"
        assert "bed_structural_deck" not in hit_name, f"Perineal window bridged by {hit_name} at z={hit_z:.3f}"
        assert hit_z < bed_z - 0.055, f"Ray blocked at deck height z={hit_z:.3f} by {hit_name}"


@pytest.mark.parametrize("machine_id", FLAGSHIP_RENDER_MACHINES)
def test_flagship_static_and_physical_mjcf_audit_passes(machine_id: str, tmp_path):
    root = project_root()
    asset = compile_machine_mjcf(machine_id, out_dir=tmp_path / machine_id, root=root)
    audit = audit_mjcf_static_and_physical(asset, drop_duration_s=0.4)
    assert audit["status"] == "pass", f"{machine_id} MJCF audit failed: {audit['errors']}"
    assert audit["metrics"]["max_compiled_col_verts"] <= MAX_HULL_VERTICES
    assert audit["metrics"]["upright_drop_nan_free"] is True
    assert audit["metrics"]["articulation_sweep_ok"] is True
    assert abs(audit["metrics"]["vis_zmin_mm"]) <= 4.0


def test_headless_osmesa_keyframe_sheet_renders_valid_nonblank_png(tmp_path):
    root = project_root()
    asset = compile_machine_mjcf("m11", out_dir=tmp_path / "m11_asset", root=root)
    res = render_machine_keyframe_sheet(
        asset,
        out_dir=tmp_path / "renders",
        panel_width=320,
        panel_height=240,
        render_mp4=False,
        root=root,
    )
    png_path = tmp_path / "renders" / "m11_turntable_keyframes.png"
    assert png_path.is_file()
    raw = png_path.read_bytes()
    assert raw.startswith(b"\x89PNG")
    assert len(raw) > 15_000
    assert res["panel_count"] == 6
    assert math.isfinite(res["camera_distance_m"]) and res["camera_distance_m"] > 1.0


def test_collision_hull_decomposition_preserves_volume_on_rings_and_diagonal_links():
    """Regression test: annular rings and diagonal 5-bar/bench linkages must retain >= 92% volume
    under convex hull decomposition (zero false-hole clipping of diagonal links or circular ring quadrants)."""
    from diaper_machines.core.collisions import aabb_of_shape
    from diaper_machines.core.registry import get_builder
    from diaper_machines.sim.cad_to_mjcf import (
        _build_kinematic_plan,
        _tessellate_part_mjcf,
        decompose_part_collision_hulls,
    )

    root = project_root()
    checked = 0
    for mid, target_tokens in (
        ("m01", ("twist_seal_liner_ring",)),
        ("m08", ("twist_seal_liner_ring",)),
        ("m12", ("five_bar_proximal_", "five_bar_distal_", "twist_seal_liner_ring")),
        ("m03", ("arm_front_link1", "arm_rear_link1")),
    ):
        b = get_builder(mid)
        p = b.load_params(root)
        plan = _build_kinematic_plan(mid, p, b)
        g = b.build_assembly(p, plan.compile_pose)
        phys = [pt for pt in g.parts if pt.category != "keepout-reference"]
        zoff = min(aabb_of_shape(pt.world_shape())[2] for pt in phys) * 0.001
        for pt in phys:
            if not any(tok in pt.name for tok in target_tokens):
                continue
            wm = _tessellate_part_mjcf(pt, zoff)
            hs = decompose_part_collision_hulls(wm, pt.name)
            v_orig = abs(float(wm.volume))
            v_hulls = sum(abs(float(h.volume)) for h in hs)
            assert v_hulls >= 0.92 * v_orig, (
                f"{mid} {pt.name} lost volume during decomposition: {v_hulls / max(v_orig, 1e-12):.3f}"
            )
            assert all(len(h.vertices) <= MAX_HULL_VERTICES for h in hs)
            checked += 1
    assert checked >= 9


@pytest.mark.parametrize(
    ("machine_id", "joint_name", "body_name"),
    [
        ("m11", "thigh_bolster_tilt", "thigh_tilt_bolster"),
        ("m08", "thigh_tilt_bolster", "mechanical_thigh_bolster"),
    ],
)
def test_thigh_tilt_bolster_hinge_polarity_lifts_upward(machine_id: str, joint_name: str, body_name: str, tmp_path):
    """Regression test: positive bolster hinge rotation must lift the bolster CoM upward (+Z), never into bed."""
    root = project_root()
    asset = compile_machine_mjcf(machine_id, out_dir=tmp_path / machine_id, root=root)
    model = mujoco.MjModel.from_xml_path(str(asset.xml_path))
    data = mujoco.MjData(model)
    jid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), joint_name))
    bid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_BODY), body_name))
    assert jid >= 0 and bid >= 0
    qadr = int(model.jnt_qposadr[jid])

    mujoco.mj_forward(model, data)
    z0 = float(data.xipos[bid, 2])
    data.qpos[qadr] = 0.25
    mujoco.mj_forward(model, data)
    z1 = float(data.xipos[bid, 2])
    assert z1 > z0 + 0.002, f"{machine_id} {joint_name} inverted: z0={z0:.4f} -> z1={z1:.4f}"


def test_compile_machine_mjcf_concurrent_same_target_dir_is_atomic(tmp_path):
    """Regression test: concurrent workers compiling the same machine ID into the exact
    same target directory must never corrupt meshes/*.obj, leave staging dirs, or fail XML load."""
    from concurrent.futures import ThreadPoolExecutor

    root = project_root()
    shared_dir = tmp_path / "shared_m14"

    # Seed a stale .obj file that overwrite=True must prune cleanly after atomic publish
    (shared_dir / "meshes").mkdir(parents=True, exist_ok=True)
    stale_obj = shared_dir / "meshes" / "stale_orphan_mesh.obj"
    stale_obj.write_text("# stale\n", encoding="utf-8")

    def _compile_and_verify(_idx: int):
        asset = compile_machine_mjcf("m14", out_dir=shared_dir, root=root, overwrite=True)
        model = mujoco.MjModel.from_xml_path(str(asset.xml_path))
        return asset.compiled_total_mass_kg, int(model.ngeom), int(model.nmesh)

    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(_compile_and_verify, range(4)))

    assert len(results) == 4
    first_mass, first_ngeom, first_nmesh = results[0]
    for mass, ngeom, nmesh in results[1:]:
        assert abs(mass - first_mass) < 1e-4
        assert ngeom == first_ngeom
        assert nmesh == first_nmesh

    assert not stale_obj.exists(), "Stale .obj file was not pruned after atomic publish"
    leftover_staging = [p for p in tmp_path.iterdir() if ".staging-" in p.name or p.name.endswith(".lock")]
    assert leftover_staging == [], f"Staging/lock artifacts leaked into parent dir: {leftover_staging}"
    assert (shared_dir / "model.xml").is_file()
    assert (shared_dir / "compile_manifest.json").is_file()
    final_model = mujoco.MjModel.from_xml_path(str(shared_dir / "model.xml"))
    assert int(final_model.nmesh) == first_nmesh

    # overwrite=False must refuse to clobber an existing compiled model.xml
    with pytest.raises(FileExistsError):
        compile_machine_mjcf("m14", out_dir=shared_dir, root=root, overwrite=False)


def test_compile_machine_mjcf_multiprocess_dual_mode_and_concurrent_reader_is_atomic(tmp_path):
    """Regression test: concurrent OS processes publishing distinct mesh sets (standard_tabbed
    vs indexed_cassette) into the same target directory while a reader continuously loads
    model.xml must never trigger missing-mesh errors or leave .lock/staging clutter."""
    import subprocess
    import sys
    import threading
    import time

    root = project_root()
    shared_dir = tmp_path / "shared_m01_mp"
    compile_machine_mjcf("m01", out_dir=shared_dir, root=root, diaper_mode="standard_tabbed", overwrite=True)

    stop = threading.Event()
    reader_errors: list[str] = []
    read_count = 0

    def _reader() -> None:
        nonlocal read_count
        xml = shared_dir / "model.xml"
        while not stop.is_set():
            try:
                mdl = mujoco.MjModel.from_xml_path(str(xml))
                assert int(mdl.nmesh) > 0
                read_count += 1
            except Exception as exc:  # pragma: no cover - assertion below reports exact error
                reader_errors.append(f"{type(exc).__name__}: {exc}")
                break
            time.sleep(0.005)

    rt = threading.Thread(target=_reader, daemon=True)
    rt.start()
    try:
        procs = []
        for idx in range(4):
            mode = "standard_tabbed" if idx % 2 == 0 else "indexed_cassette"
            code = (
                "from pathlib import Path; import mujoco; "
                "from diaper_machines.sim.cad_to_mjcf import compile_machine_mjcf; "
                f"a = compile_machine_mjcf('m01', out_dir=Path({str(shared_dir)!r}), "
                f"root=Path({str(root)!r}), diaper_mode={mode!r}, overwrite=True); "
                "m = mujoco.MjModel.from_xml_path(str(a.xml_path)); "
                "assert int(m.nmesh) > 0"
            )
            procs.append(
                subprocess.Popen(
                    [sys.executable, "-c", code],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
            )
        for proc in procs:
            _, err = proc.communicate(timeout=120)
            assert proc.returncode == 0, f"Concurrent writer process failed: {err}"
    finally:
        stop.set()
        rt.join(timeout=5)

    assert reader_errors == [], f"Concurrent reader failed during multi-process publish: {reader_errors}"
    assert read_count >= 5
    assert [p.name for p in tmp_path.iterdir()] == ["shared_m01_mp"]
