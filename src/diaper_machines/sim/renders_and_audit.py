"""MuJoCo asset audit helpers and headless ``MUJOCO_GL=osmesa`` multi-angle /
360-degree turntable keyframe sheet (& optional MP4) renderer.

Follows ``mujoco-audit`` and ``mujoco-rendering`` best practices:
- Exact 3D AABB midpoint ``lookat`` with ``distance >= 1.75 * max_dim`` so
  nothing is cropped at frame edges.
- Always uses ``mujoco.Renderer`` as a context manager and calls ``.copy()``
  on rendered RGB buffers.
- Separates Visual (``group="2"``), Visual+Collider Overlay (``group="2"+"3"``),
  and Physics Collision Hulls Only (``group="3"``) inspection panels.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import subprocess
from typing import Any
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.params import project_root

from .cad_to_mjcf import CompiledMachineAsset, MAX_HULL_VERTICES, compile_machine_mjcf
from .gauntlets import compute_cycle_command
from .phantom_scene import build_phantom_scene
from .safety_monitor_rig import SafetyMonitorConfig, attach_safety_monitor_rig

FLAGSHIP_RENDER_MACHINES: tuple[str, ...] = ("m11", "m01", "m08", "m05", "m12", "m13")

FORBIDDEN_PLACEHOLDER_NAMES = frozenset(
    {
        "untitled",
        "blender_export",
        "root",
        "world_root",
        "main",
        "model",
        "object",
        "body",
        "geom",
        "default",
        "node_0",
        "mesh_0",
        "visual_00",
        "collision_00",
    }
)


def audit_mjcf_static_and_physical(
    asset: CompiledMachineAsset,
    *,
    drop_duration_s: float = 0.6,
) -> dict[str, Any]:
    """Run the 7-point static hygiene checklist and core physical checks (upright drop/hover,
    inertia triangle inequality, zero ``maxhullvert`` truncation, articulation limit sweep)
    aligned with the ``mujoco-audit`` standards."""
    errors: list[str] = []
    warnings: list[str] = []

    xml_path = asset.xml_path
    tree = ET.parse(xml_path)
    root_el = tree.getroot()

    # 1. Model name & single root body naming + zero transform + no freejoint
    mname = root_el.attrib.get("model", "")
    if not mname or mname in FORBIDDEN_PLACEHOLDER_NAMES:
        errors.append(f"bad_model_name:{mname!r}")

    wb = root_el.find("worldbody")
    top_bodies = wb.findall("body") if wb is not None else []
    if len(top_bodies) != 1:
        errors.append(f"expected_1_top_body_got_{len(top_bodies)}")
    else:
        rb = top_bodies[0]
        rb_name = rb.attrib.get("name", "")
        if not rb_name or rb_name in FORBIDDEN_PLACEHOLDER_NAMES:
            errors.append(f"bad_root_body_name:{rb_name!r}")
        if rb.find("freejoint") is not None:
            errors.append("root_body_must_not_have_freejoint")
        pos_str = rb.attrib.get("pos")
        if pos_str is not None and np.linalg.norm([float(x) for x in pos_str.split()]) > 1e-6:
            errors.append(f"nonzero_root_body_pos:{pos_str}")

    # Verify NO <compiler settotalmass/> and no parent traversal in mesh paths
    comp = root_el.find("compiler")
    if comp is not None and "settotalmass" in comp.attrib:
        errors.append("forbidden_compiler_settotalmass")
    for m_el in root_el.findall(".//asset/mesh"):
        f_attr = m_el.attrib.get("file", "")
        if ".." in f_attr or f_attr.startswith("/"):
            errors.append(f"non_local_mesh_path:{f_attr}")

    # Load standalone model & spec for deep checks
    spec = mujoco.MjSpec.from_file(str(xml_path))
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # 2. Group separation, zero visual mass, visible semi-transparent collision rgba, site group=4
    vis_geoms = 0
    col_geoms = 0
    for gid in range(int(model.ngeom)):
        grp = int(model.geom_group[gid])
        ct = int(model.geom_contype[gid])
        ca = int(model.geom_conaffinity[gid])
        alpha = float(model.geom_rgba[gid, 3])
        gname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_GEOM), gid) or f"geom_{gid}"
        if grp in (0, 1):
            errors.append(f"geom_in_reserved_group_{grp}:{gname}")
        elif grp == 2:
            vis_geoms += 1
            if ct != 0 or ca != 0:
                errors.append(f"visual_geom_collides:{gname}")
        elif grp == 3:
            col_geoms += 1
            if ct == 0 and ca == 0:
                errors.append(f"collision_geom_noncolliding:{gname}")
            if alpha <= 0.05:
                errors.append(f"collision_geom_invisible_alpha:{gname}")

    for s_geom in spec.geoms:
        if int(s_geom.group) == 2 and float(s_geom.mass) > 1e-9:
            errors.append(f"visual_geom_nonzero_mass:{s_geom.name}")

    for sid in range(int(model.nsite)):
        sgrp = int(model.site_group[sid])
        sname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_SITE), sid) or f"site_{sid}"
        if sgrp == 3:
            errors.append(f"site_in_collision_group_3:{sname}")
        if float(model.site_rgba[sid, 3]) <= 0.05:
            errors.append(f"site_invisible_alpha:{sname}")

    # 3. Convex hull <= 64 vertex guarantee
    max_compiled_col_verts = 0
    for gid in range(int(model.ngeom)):
        if int(model.geom_group[gid]) != 3:
            continue
        mid_mesh = int(model.geom_dataid[gid])
        if mid_mesh >= 0:
            nv = int(model.mesh_vertnum[mid_mesh])
            max_compiled_col_verts = max(max_compiled_col_verts, nv)
            if nv > MAX_HULL_VERTICES:
                m_nm = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_MESH), mid_mesh) or str(mid_mesh)
                errors.append(f"collision_mesh_exceeds_64_verts:{m_nm}:{nv}")

    # 4. Mass & principal inertia triangle inequality on every body
    for bid in range(1, int(model.nbody)):
        bname = mujoco.mj_id2name(model, int(mujoco.mjtObj.mjOBJ_BODY), bid) or f"body_{bid}"
        bm = float(model.body_mass[bid])
        if bm <= 0.0 or not math.isfinite(bm):
            errors.append(f"non_positive_body_mass:{bname}:{bm}")
        iner = np.sort(model.body_inertia[bid])
        if iner[0] <= 0.0 or (iner[0] + iner[1] < iner[2] * 0.999):
            errors.append(f"inertia_triangle_inequality_violation:{bname}:{iner.tolist()}")

    # 5. Visual & collision AABB resting height check (base flush at z = 0)
    vis_zmin = math.inf
    col_zmin = math.inf
    for gid in range(int(model.ngeom)):
        mid_mesh = int(model.geom_dataid[gid])
        if mid_mesh < 0:
            continue
        v_adr = int(model.mesh_vertadr[mid_mesh])
        v_num = int(model.mesh_vertnum[mid_mesh])
        v_loc = model.mesh_vert[v_adr : v_adr + v_num]
        R = data.geom_xmat[gid].reshape(3, 3)
        p = data.geom_xpos[gid]
        v_w = v_loc @ R.T + p
        zmin_g = float(np.min(v_w[:, 2]))
        if int(model.geom_group[gid]) == 2:
            vis_zmin = min(vis_zmin, zmin_g)
        elif int(model.geom_group[gid]) == 3:
            col_zmin = min(col_zmin, zmin_g)

    hover_mm = (vis_zmin - col_zmin) * 1000.0 if (math.isfinite(vis_zmin) and math.isfinite(col_zmin)) else 0.0
    if abs(vis_zmin) * 1000.0 > 4.0:
        errors.append(f"base_not_flush_at_z0:vis_zmin_mm={vis_zmin * 1000.0:.2f}")
    if abs(hover_mm) > 4.0:
        errors.append(f"vis_col_z_mismatch_mm:{hover_mm:.2f}")

    # 6. Physical Scenario 1 (upright resting settle on floor) + Scenario 6 (articulation limit sweep)
    drop_spec = mujoco.MjSpec()
    drop_spec.option.timestep = 0.002
    drop_spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    drop_spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    fl = drop_spec.worldbody.add_geom(name="floor")
    fl.type = mujoco.mjtGeom.mjGEOM_PLANE
    fl.size = [5.0, 5.0, 0.05]
    fl.contype = 1
    fl.conaffinity = 1
    child = mujoco.MjSpec.from_file(str(xml_path))
    child.worldbody.first_body().add_freejoint(name="audit_root_free")
    fr = drop_spec.worldbody.add_frame(name="drop_frame", pos=[0.0, 0.0, 0.005])
    drop_spec.attach(child, frame=fr, prefix="audit_")
    d_model = drop_spec.compile()
    if d_model.nu > 0:
        d_model.actuator_gainprm[:, :] = 0.0
        d_model.actuator_biasprm[:, :] = 0.0
    d_data = mujoco.MjData(d_model)
    mujoco.mj_forward(d_model, d_data)
    drop_nan_free = True
    for _ in range(max(1, int(round(drop_duration_s / float(d_model.opt.timestep))))):
        mujoco.mj_step(d_model, d_data)
        if not (np.all(np.isfinite(d_data.qpos)) and np.all(np.isfinite(d_data.qvel))):
            drop_nan_free = False
            break
    if not drop_nan_free:
        errors.append("upright_drop_nan")
    final_root_z_mm = float(d_data.qpos[2]) * 1000.0 if drop_nan_free else float("nan")
    if drop_nan_free and abs(final_root_z_mm) > 15.0:
        warnings.append(f"upright_drop_root_z_shift_mm:{final_root_z_mm:.2f}")

    # Scenario 6: sweep every internal joint to rmin, mid, rmax and verify finite kinematics
    sweep_ok = True
    for jid in range(int(model.njnt)):
        qadr = int(model.jnt_qposadr[jid])
        if bool(model.jnt_limited[jid]):
            rmin, rmax = float(model.jnt_range[jid, 0]), float(model.jnt_range[jid, 1])
            for qv in (rmin, 0.5 * (rmin + rmax), rmax):
                data.qpos[qadr] = qv
                mujoco.mj_forward(model, data)
                if not np.all(np.isfinite(data.xpos)):
                    sweep_ok = False
            data.qpos[qadr] = 0.0
    if not sweep_ok:
        errors.append("articulation_limit_sweep_non_finite")

    return {
        "machine_id": asset.machine_id,
        "status": "pass" if not errors else "fail",
        "status_boundary": dict(STATUS_BOUNDARY),
        "errors": errors,
        "warnings": warnings,
        "metrics": {
            "visual_geoms": vis_geoms,
            "collision_geoms": col_geoms,
            "max_compiled_col_verts": max_compiled_col_verts,
            "bom_mass_kg": asset.bom_total_mass_kg,
            "compiled_mass_kg": asset.compiled_total_mass_kg,
            "vis_zmin_mm": round(vis_zmin * 1000.0, 3) if math.isfinite(vis_zmin) else None,
            "col_zmin_mm": round(col_zmin * 1000.0, 3) if math.isfinite(col_zmin) else None,
            "vis_col_hover_mm": round(hover_mm, 3),
            "upright_drop_nan_free": drop_nan_free,
            "upright_drop_final_root_z_mm": round(final_root_z_mm, 3) if math.isfinite(final_root_z_mm) else None,
            "articulation_sweep_ok": sweep_ok,
        },
    }


def _scene_visual_aabb(model: mujoco.MjModel, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
    """Compute tight 3D AABB of non-floor visual geometry for exact camera framing."""
    bmin = np.array([math.inf, math.inf, math.inf], dtype=np.float64)
    bmax = np.array([-math.inf, -math.inf, -math.inf], dtype=np.float64)
    for gid in range(int(model.ngeom)):
        if int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_PLANE):
            continue
        if int(model.geom_group[gid]) != 2:
            continue
        pos = data.geom_xpos[gid]
        rad = max(float(model.geom_rbound[gid]), 0.02)
        mid_mesh = int(model.geom_dataid[gid])
        if mid_mesh >= 0 and int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_MESH):
            v_adr = int(model.mesh_vertadr[mid_mesh])
            v_num = int(model.mesh_vertnum[mid_mesh])
            v_loc = model.mesh_vert[v_adr : v_adr + v_num]
            R = data.geom_xmat[gid].reshape(3, 3)
            v_w = v_loc @ R.T + pos
            bmin = np.minimum(bmin, np.min(v_w, axis=0))
            bmax = np.maximum(bmax, np.max(v_w, axis=0))
        else:
            bmin = np.minimum(bmin, pos - rad)
            bmax = np.maximum(bmax, pos + rad)
    if not np.all(np.isfinite(bmin)):
        return np.array([-0.5, -0.5, 0.0]), np.array([0.5, 0.5, 1.0])
    return bmin, bmax


def render_machine_keyframe_sheet(
    asset: CompiledMachineAsset,
    *,
    out_dir: Path | None = None,
    phantom_size: str = "nominal_12m",
    panel_width: int = 560,
    panel_height: int = 420,
    render_mp4: bool = True,
    root: Path | None = None,
) -> dict[str, Any]:
    """Render a 6-panel (2x3) headless OSMesa visual + phantom + collision-hull
    keyframe inspection sheet (and optional 360-degree MP4 turntable if ffmpeg/av
    is available) for a compiled machine asset."""
    base_root = root or project_root()
    target_dir = Path(out_dir) if out_dir is not None else (base_root / "builds" / "mjcf" / "renders")
    target_dir.mkdir(parents=True, exist_ok=True)

    spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=base_root)
    attach_safety_monitor_rig(spec, asset, scene_meta, SafetyMonitorConfig(enforce_non_masked_bitmasks=True))
    spec.visual.global_.offwidth = max(int(panel_width), 640)
    spec.visual.global_.offheight = max(int(panel_height), 480)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # Advance 0.55 s into nominal cycle so phantom settles on bed and articulated parts show mid-cycle pose!
    dt = float(model.opt.timestep)
    for _ in range(int(round(0.55 / dt))):
        ctrl_cmd, manual_qfrc = compute_cycle_command(
            asset.machine_id, model, float(data.time), 1.6, mode="nominal_cycle"
        )
        if model.nu > 0:
            data.ctrl[:] = ctrl_cmd
        data.qfrc_applied[:] = 0.0
        for jname, tau in manual_qfrc.items():
            jid = int(mujoco.mj_name2id(model, int(mujoco.mjtObj.mjOBJ_JOINT), jname))
            if jid >= 0:
                data.qfrc_applied[int(model.jnt_dofadr[jid])] += float(tau)
        mujoco.mj_step(model, data)

    bmin, bmax = _scene_visual_aabb(model, data)
    lookat = 0.5 * (bmin + bmax)
    max_dim = max(float(np.max(bmax - bmin)), 0.35)
    cam_dist = 1.85 * max_dim

    # 6 panels: 4 turntable visual angles + Visual+Collider Overlay + Physics Collision Hulls Only
    # MuJoCo azimuth=180 deg looks from +X (caregiver front) toward -X; -142 deg is true 3/4 Front-Right!
    panel_specs = [
        ("1. 3/4 Caregiver Front (Visual + Phantom)", -142.0, -22.0, "visual"),
        ("2. Front +X (Visual + Phantom)", 180.0, -14.0, "visual"),
        ("3. Side +Y (Visual + Phantom)", -90.0, -14.0, "visual"),
        ("4. Rear 3/4 -X (Visual + Phantom)", 38.0, -24.0, "visual"),
        ("5. Visual + Translucent Colliders (g2+g3)", -142.0, -22.0, "overlay"),
        ("6. <=64v Convex Collision Hulls Only (g3)", -142.0, -22.0, "collision"),
    ]

    panels: list[Image.Image] = []
    with mujoco.Renderer(model, height=panel_height, width=panel_width) as renderer:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = lookat
        cam.distance = cam_dist

        for label, az, el, mode in panel_specs:
            cam.azimuth = az
            cam.elevation = el
            opt = mujoco.MjvOption()
            opt.geomgroup[:] = False
            opt.geomgroup[0] = True  # floor
            if mode == "visual":
                opt.geomgroup[2] = True
            elif mode == "overlay":
                opt.geomgroup[2] = True
                opt.geomgroup[3] = True
                opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = True
            else:
                opt.geomgroup[3] = True
                opt.sitegroup[4] = True
            renderer.update_scene(data, camera=cam, scene_option=opt)
            rgb = renderer.render().copy()
            img = Image.fromarray(rgb)
            draw = ImageDraw.Draw(img)
            draw.rectangle([0, 0, panel_width, 28], fill=(18, 28, 42))
            draw.text((10, 7), label, fill=(240, 245, 250))
            panels.append(img)

        # Optional 360-degree turntable MP4 (using ffmpeg if available)
        mp4_path: Path | None = None
        ffmpeg_exe = shutil.which("ffmpeg")
        if render_mp4 and ffmpeg_exe:
            mp4_out = target_dir / f"{asset.machine_id}_turntable.mp4"
            n_frames = 72  # 3 seconds @ 24 fps: 180 deg visual, 90 deg overlay, 90 deg collision
            proc = subprocess.Popen(
                [
                    ffmpeg_exe,
                    "-y",
                    "-f",
                    "rawvideo",
                    "-vcodec",
                    "rawvideo",
                    "-pix_fmt",
                    "rgb24",
                    "-s",
                    f"{panel_width}x{panel_height}",
                    "-r",
                    "24",
                    "-i",
                    "-",
                    "-an",
                    "-vcodec",
                    "libx264",
                    "-pix_fmt",
                    "yuv420p",
                    "-crf",
                    "23",
                    str(mp4_out),
                ],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            assert proc.stdin is not None
            try:
                for fi in range(n_frames):
                    cam.azimuth = 38.0 + (360.0 * fi) / n_frames
                    cam.elevation = -22.0
                    opt = mujoco.MjvOption()
                    opt.geomgroup[:] = False
                    opt.geomgroup[0] = True
                    if fi < 40:
                        opt.geomgroup[2] = True
                        chap = "1/3 TEXTURED VISUAL"
                    elif fi < 56:
                        opt.geomgroup[2] = True
                        opt.geomgroup[3] = True
                        opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = True
                        chap = "2/3 VISUAL + COLLIDERS"
                    else:
                        opt.geomgroup[3] = True
                        chap = "3/3 <=64v CONVEX HULLS"
                    renderer.update_scene(data, camera=cam, scene_option=opt)
                    fr_img = Image.fromarray(renderer.render().copy())
                    d_fr = ImageDraw.Draw(fr_img)
                    d_fr.rectangle([0, 0, panel_width, 28], fill=(18, 28, 42))
                    d_fr.text(
                        (10, 7),
                        f"{asset.machine_id.upper()} | {chap} | {asset.compiled_total_mass_kg:.1f} kg | SIM ONLY",
                        fill=(240, 245, 250),
                    )
                    proc.stdin.write(fr_img.tobytes())
            finally:
                proc.stdin.close()
                ret = proc.wait(timeout=60)
            if ret == 0 and mp4_out.is_file() and mp4_out.stat().st_size > 1024:
                mp4_path = mp4_out

    # Assemble 2x3 contact sheet with header & honest simulation-only footer
    header_h = 44
    footer_h = 30
    pad_px = 8
    sheet_w = 3 * panel_width + 4 * pad_px
    sheet_h = header_h + 2 * panel_height + 3 * pad_px + footer_h
    sheet = Image.new("RGB", (sheet_w, sheet_h), (15, 23, 34))
    draw_s = ImageDraw.Draw(sheet)
    header_text = (
        f"{asset.machine_id.upper()} ({asset.diaper_mode}) - MuJoCo {mujoco.__version__} Turntable & Collision Inspection | "
        f"Mass: {asset.compiled_total_mass_kg:.1f} kg (BOM {asset.bom_total_mass_kg:.1f} kg) | "
        f"Vis: {asset.visual_geom_count} | Col: {asset.collision_geom_count} (max {asset.max_collision_hull_verts}v)"
    )
    draw_s.text((14, 14), header_text, fill=(242, 246, 250))

    for idx, p_img in enumerate(panels):
        row = idx // 3
        col = idx % 3
        x0 = pad_px + col * (panel_width + pad_px)
        y0 = header_h + pad_px + row * (panel_height + pad_px)
        sheet.paste(p_img, (x0, y0))

    footer_text = (
        "SIMULATION ONLY (simulation_only=true, physical_operation_authorized=false) - "
        "Nonliving articulated test mannequin & parametric CAD study; NOT a fabricated or safety-certified device."
    )
    draw_s.text((14, sheet_h - 22), footer_text, fill=(185, 200, 215))

    sheet_path = target_dir / f"{asset.machine_id}_turntable_keyframes.png"
    sheet.save(sheet_path)
    return {
        "machine_id": asset.machine_id,
        "keyframe_sheet_png": str(sheet_path),
        "turntable_mp4": str(mp4_path) if mp4_path is not None else None,
        "panel_count": len(panels),
        "sheet_size_px": [sheet_w, sheet_h],
        "camera_distance_m": round(cam_dist, 3),
        "status_boundary": dict(STATUS_BOUNDARY),
    }


def run_flagship_audits_and_renders(
    machine_ids: tuple[str, ...] = FLAGSHIP_RENDER_MACHINES,
    *,
    render_mp4: bool = True,
    root: Path | None = None,
) -> dict[str, Any]:
    """Run static + physical MJCF audits and render multi-angle keyframe sheets (and MP4s)
    for the flagship machines."""
    base_root = root or project_root()
    out_dir = base_root / "builds" / "mjcf" / "renders"
    out_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {"status_boundary": dict(STATUS_BOUNDARY), "machines": {}}
    all_pass = True
    for mid in machine_ids:
        asset = compile_machine_mjcf(mid, root=base_root)
        audit = audit_mjcf_static_and_physical(asset)
        render_res = render_machine_keyframe_sheet(asset, out_dir=out_dir, render_mp4=render_mp4, root=base_root)
        if audit["status"] != "pass":
            all_pass = False
        summary["machines"][mid] = {"audit": audit, "render": render_res}
    summary["status"] = "pass" if all_pass else "fail"
    (out_dir / "audit_render_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary
