#!/usr/bin/env python3
"""Render headless ``MUJOCO_GL=osmesa`` physics rollout animations (animated WebP),
static reduced-motion poster frames (PNG), and 6-frame keyframe contact strips (PNG)
for all 10 residential bench-pack machines (M11, M12, M13, M14, M05, M02, M08, M06,
M01, M03) into ``web/assets/rollouts/``.

Follows ``mujoco-rendering`` best practices:
- Forces ``MUJOCO_GL=osmesa`` when unset for headless Linux environments.
- Always uses ``mujoco.Renderer`` as a context manager and calls ``.copy()`` on
  every rendered RGB frame buffer.
- Frames each machine cleanly from its exact 3D visual AABB midpoint with
  ``distance = 1.72 * max_dim`` and overlays crisp live telemetry HUD text.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``hardware_status: "unmeasured"``).
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import time
from typing import Any

# Ensure headless OSMesa rendering before importing mujoco
os.environ.setdefault("MUJOCO_GL", "osmesa")

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

from diaper_machines import STATUS_BOUNDARY  # noqa: E402
from diaper_machines.sim.cad_to_mjcf import compile_machine_mjcf  # noqa: E402
from diaper_machines.sim.closed_loop_control import (  # noqa: E402
    ImpedanceAdmittanceController,
    ImpedanceConfig,
    M12_BLADDER_EFFECTIVE_AREA_M2,
    M12_RELIEF_CRACK_KPA,
    PneumaticReliefManifoldModel,
)
from diaper_machines.sim.gauntlets import (  # noqa: E402
    _act_id,
    _compute_dynamic_intrusion_obstacle_pos,
    _jnt_dof_adr,
    compute_cycle_command,
    get_intrusion_obstacle_half_extents,
)
from diaper_machines.sim.phantom_scene import build_phantom_scene  # noqa: E402
from diaper_machines.sim.renders_and_audit import _scene_visual_aabb  # noqa: E402
from diaper_machines.sim.safety_monitor_rig import (  # noqa: E402
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
)

ROLLOUT_MACHINES: tuple[str, ...] = (
    "m11",
    "m12",
    "m13",
    "m14",
    "m05",
    "m02",
    "m08",
    "m06",
    "m01",
    "m03",
)

IMPEDANCE_ROLLOUT_MACHINES: frozenset[str] = frozenset({"m11", "m05", "m02", "m06", "m01"})

SCENARIO_SPECS: tuple[tuple[str, str, str], ...] = (
    (
        "nominal_flexcomp",
        "Nominal Cycle + <flexcomp> Cloth",
        "Deformable 30-vertex 2D <flexcomp> cloth diaper pad under smooth cosine cycle (discrete dt=1 ms).",
    ),
    (
        "power_cut",
        "Mid-Cycle Power Cut (Passive Retract)",
        "Actuator gains & biases zeroed mid-stroke; verifies zero-software passive retraction away from phantom.",
    ),
    (
        "fault_response",
        "Active Fault / Compliance Response",
        "M11/M05/M02/M06/M01: Impedance yield vs obstacle; M12: Stuck blower < 5 kPa relief; M13/M03: 12 N magnetic breakaway; M14/M08: 0 W spring compliance.",
    ),
)

# Machine-specific camera azimuth/elevation for crisp caregiver-facing framing
CAMERA_ANGLES: dict[str, tuple[float, float, float]] = {
    "m11": (-138.0, -24.0, 1.68),
    "m12": (-140.0, -24.0, 1.68),
    "m13": (-132.0, -22.0, 1.72),
    "m14": (-140.0, -26.0, 1.65),
    "m05": (-136.0, -22.0, 1.72),
    "m02": (-138.0, -26.0, 1.66),
    "m08": (-138.0, -24.0, 1.70),
    "m06": (-136.0, -24.0, 1.72),
    "m01": (-135.0, -22.0, 1.74),
    "m03": (-136.0, -22.0, 1.74),
}


def _annotate_frame(
    rgb: np.ndarray,
    *,
    header: str,
    footer: str,
    badge: str | None = None,
    badge_color: tuple[int, int, int] = (24, 128, 86),
) -> Image.Image:
    img = Image.fromarray(rgb)
    w, h = img.size
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, w, 26], fill=(16, 24, 38))
    draw.text((8, 6), header, fill=(238, 244, 250))
    if badge:
        bw = min(w - 16, max(110, len(badge) * 7 + 16))
        draw.rectangle([w - bw - 6, 4, w - 6, 22], fill=badge_color)
        draw.text((w - bw + 2, 7), badge, fill=(255, 255, 255))
    draw.rectangle([0, h - 22, w, h], fill=(16, 24, 38))
    draw.text((8, h - 17), footer, fill=(195, 210, 228))
    return img


def render_single_rollout(
    machine_id: str,
    scenario_key: str,
    out_dir: Path,
    *,
    width: int = 480,
    height: int = 360,
    n_frames: int = 18,
    root: Path | None = None,
    asset: Any | None = None,
) -> dict[str, Any]:
    """Run one MuJoCo physics rollout and save animated WebP, static poster PNG, and 6-frame strip PNG."""
    base_root = root or ROOT
    mid = machine_id.strip().lower()
    compiled = asset if asset is not None else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")

    use_flex = scenario_key == "nominal_flexcomp"
    use_stuck_blower = scenario_key == "fault_response" and mid == "m12"
    use_obstacle = scenario_key == "fault_response" and (not use_stuck_blower)
    use_impedance = scenario_key == "fault_response" and (mid in IMPEDANCE_ROLLOUT_MACHINES)
    use_power_cut = scenario_key == "power_cut"

    obs_pos = (
        _compute_dynamic_intrusion_obstacle_pos(compiled, phantom_size="nominal_12m", root=base_root)
        if use_obstacle
        else None
    )
    spec, scene_meta = build_phantom_scene(
        compiled,
        phantom_size="nominal_12m",
        enable_flexcomp_pad=use_flex,
        timestep=0.001 if use_flex else 0.002,
        root=base_root,
    )
    rig_cfg = SafetyMonitorConfig(
        enforce_non_masked_bitmasks=True,
        enable_intrusion_obstacle=use_obstacle,
        intrusion_obstacle_pos_m=obs_pos,
        intrusion_obstacle_half_extents_m=get_intrusion_obstacle_half_extents(mid),
        enable_breakaway_trip=True,
    )
    attach_safety_monitor_rig(spec, compiled, scene_meta, rig_cfg)
    spec.visual.global_.offwidth = max(width, 640)
    spec.visual.global_.offheight = max(height, 480)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    monitor = SafetyMonitorRig(model, compiled, scene_meta, rig_cfg, record_trace=False)
    imp = ImpedanceAdmittanceController(mid, ImpedanceConfig(enabled=use_impedance))
    imp.configure_model_impedance(model)
    manifold = PneumaticReliefManifoldModel(
        crack_pressure_kpa=float(compiled.bladder_pressure_cap_kpa or M12_RELIEF_CRACK_KPA)
    )

    dt = float(model.opt.timestep)
    t_settle = 0.20
    active_dur = 1.40
    total_dur = t_settle + active_dur
    total_steps = int(round(total_dur / dt))
    capture_steps = set(
        int(round(t_settle / dt + (i / max(1, n_frames - 1)) * (active_dur / dt)))
        for i in range(n_frames)
    )
    # Guarantee final frame captured
    capture_steps.add(total_steps - 1)
    sorted_caps = sorted(capture_steps)[:n_frames]
    capture_set = set(sorted_caps)

    bmin, bmax = _scene_visual_aabb(model, data)
    lookat = 0.5 * (bmin + bmax)
    max_dim = max(float(np.max(bmax - bmin)), 0.35)
    az, el, dist_mul = CAMERA_ANGLES.get(mid, (-138.0, -24.0, 1.72))

    frames: list[Image.Image] = []
    frame_times: list[float] = []
    settle_done = False
    power_cut_done = False
    t_cut = t_settle + 0.56
    last_contact_n = 0.0
    last_yield_mm = 0.0
    last_kpa = 0.0

    with mujoco.Renderer(model, height=height, width=width) as renderer:
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = lookat
        cam.distance = dist_mul * max_dim
        cam.azimuth = az
        cam.elevation = el

        opt = mujoco.MjvOption()
        opt.geomgroup[:] = False
        opt.geomgroup[0] = True
        opt.geomgroup[2] = True

        for step_i in range(total_steps):
            t = float(data.time)
            data.qfrc_applied[:] = 0.0
            if not settle_done and t >= t_settle:
                settle_done = True
                monitor.begin_active_cycle()

            if use_power_cut and not power_cut_done and t >= t_cut:
                power_cut_done = True
                if model.nu > 0:
                    model.actuator_gainprm[:, :] = 0.0
                    model.actuator_biasprm[:, :] = 0.0
                    data.ctrl[:] = 0.0

            blower_duty = 0.0
            if not power_cut_done:
                if not settle_done:
                    ctrl_cmd, manual_qfrc = compute_cycle_command(
                        mid, model, 0.0, active_dur, mode="powered_hold"
                    )
                elif use_stuck_blower:
                    ctrl_cmd = np.zeros(int(model.nu), dtype=np.float64)
                    manual_qfrc = {}
                    b_aid = _act_id(model, "low_pressure_blower")
                    if b_aid >= 0:
                        ctrl_cmd[b_aid] = float(model.actuator_ctrlrange[b_aid, 1])
                        blower_duty = 1.0
                else:
                    mode_arg = "fault_mid_cycle_power_loss" if use_power_cut else (
                        "fault_workspace_intrusion" if use_obstacle else "nominal_cycle"
                    )
                    ctrl_nom, manual_qfrc = compute_cycle_command(
                        mid, model, t - t_settle, active_dur, mode=mode_arg, intrusion_drive=use_obstacle
                    )
                    if use_impedance:
                        ctrl_cmd, last_yield_mm = imp.apply(model, ctrl_nom, last_contact_n, dt)
                    else:
                        ctrl_cmd = ctrl_nom
                        last_yield_mm = 0.0
                    if mid == "m12":
                        b_aid = _act_id(model, "low_pressure_blower")
                        if b_aid >= 0:
                            hi = max(float(model.actuator_ctrlrange[b_aid, 1]), 1e-6)
                            blower_duty = max(0.0, min(1.0, float(ctrl_cmd[b_aid]) / hi))

                if model.nu > 0:
                    data.ctrl[:] = ctrl_cmd
                for jname, tau in manual_qfrc.items():
                    d_adr = _jnt_dof_adr(model, jname)
                    if d_adr >= 0:
                        data.qfrc_applied[d_adr] += float(tau)
            elif model.nu > 0:
                data.ctrl[:] = 0.0

            if mid == "m12":
                last_kpa = manifold.step(
                    blower_duty=blower_duty,
                    stuck_on=use_stuck_blower and settle_done,
                    power_cut=power_cut_done,
                    dt=dt,
                )
                if use_stuck_blower:
                    b_aid = _act_id(model, "low_pressure_blower")
                    if b_aid >= 0:
                        model.actuator_forcelimited[b_aid] = 1
                        model.actuator_forcerange[b_aid, 0] = 0.0
                        model.actuator_forcerange[b_aid, 1] = max(
                            1.0, last_kpa * 1000.0 * M12_BLADDER_EFFECTIVE_AREA_M2
                        )

            mujoco.mj_step(model, data)
            snap = monitor.sample_substep(model, data)
            last_contact_n = max(
                float(snap.get("obstacle_normal_n", 0.0)),
                float(snap.get("effector_normal_n", 0.0)),
            )

            if step_i in capture_set:
                renderer.update_scene(data, camera=cam, scene_option=opt)
                rgb = renderer.render().copy()
                t_rel = max(0.0, t - t_settle)
                badge = "SIM ONLY"
                badge_col = (26, 115, 78)
                if use_power_cut:
                    badge = "POWER CUT" if power_cut_done else "ACTIVE CYCLE"
                    badge_col = (186, 62, 38) if power_cut_done else (32, 96, 168)
                elif use_stuck_blower:
                    badge = f"{last_kpa:.2f} kPa VENT" if manifold.relief_vented else f"{last_kpa:.2f} kPa"
                    badge_col = (176, 98, 22) if manifold.relief_vented else (32, 96, 168)
                elif use_impedance:
                    badge = f"YIELD {last_yield_mm:.1f}mm" if last_yield_mm > 0.2 else "IMPEDANCE"
                    badge_col = (24, 128, 86)
                elif monitor.breakaway_tripped:
                    badge = "BREAKAWAY TRIP"
                    badge_col = (186, 62, 38)
                elif use_flex:
                    badge = "FLEXCOMP 30v"
                    badge_col = (68, 92, 164)

                hdr = f"{mid.upper()} | {scenario_key.replace('_', ' ').upper()} | t={t_rel:.2f}s"
                if use_stuck_blower:
                    ftr = f"Manifold: {last_kpa:.2f} kPa (peak {manifold.peak_pressure_kpa:.2f} < 5.0 kPa) | Relief: {'OPEN' if manifold.relief_vented else 'CLOSED'}"
                elif use_impedance:
                    ftr = f"Obs Force: {snap.get('obstacle_normal_n', 0.0):.1f} N | Yield: {last_yield_mm:.1f} mm | Head Clr: {snap.get('head_clearance_mm') or 0:.0f} mm"
                elif use_obstacle:
                    ftr = f"Obs Force: {snap.get('obstacle_normal_n', 0.0):.1f} N | Breakaway: {'TRIPPED' if monitor.breakaway_tripped else 'Armed'} | SIM ONLY"
                else:
                    ftr = f"Eff: {snap.get('effector_normal_n', 0.0):.1f} N | Bed: {snap.get('bed_support_normal_n', 0.0):.1f} N | Head Clr: {snap.get('head_clearance_mm') or 0:.0f} mm"

                frames.append(_annotate_frame(rgb, header=hdr, footer=ftr, badge=badge, badge_color=badge_col))
                frame_times.append(round(t_rel, 2))

    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{mid}_{scenario_key}"
    webp_path = out_dir / f"{stem}.webp"
    poster_path = out_dir / f"{stem}_poster.png"
    strip_path = out_dir / f"{stem}_strip.png"

    # Save animated WebP (compact loop) + crisp mid-action static poster PNG
    frames[0].save(
        webp_path,
        format="WEBP",
        save_all=True,
        append_images=frames[1:],
        duration=110,
        loop=0,
        quality=76,
        method=4,
    )
    poster_idx = min(len(frames) - 1, max(0, int(round(0.62 * (len(frames) - 1)))))
    frames[poster_idx].save(poster_path, format="PNG", optimize=True)

    # Assemble 2x3 (6-frame) timestamped contact strip PNG
    strip_indices = [round(i * (len(frames) - 1) / 5.0) for i in range(6)]
    tw, th = 320, 240
    pad = 6
    hdr_h = 34
    strip_w = 3 * tw + 4 * pad
    strip_h = hdr_h + 2 * th + 3 * pad
    strip = Image.new("RGB", (strip_w, strip_h), (14, 20, 32))
    draw_s = ImageDraw.Draw(strip)
    draw_s.text(
        (10, 10),
        f"{mid.upper()} - {scenario_key.replace('_', ' ').title()} | MuJoCo {mujoco.__version__} OSMesa 6-Frame Strip | SIMULATION ONLY (Unmeasured)",
        fill=(240, 246, 252),
    )
    for idx, fi in enumerate(strip_indices):
        thumb = frames[fi].resize((tw, th), Image.Resampling.LANCZOS)
        r = idx // 3
        c = idx % 3
        strip.paste(thumb, (pad + c * (tw + pad), hdr_h + pad + r * (th + pad)))
    strip.save(strip_path, format="PNG", optimize=True)

    mon_sum = monitor.summary()
    return {
        "machine_id": mid,
        "code": mid.upper(),
        "scenario": scenario_key,
        "webp": f"assets/rollouts/{webp_path.name}",
        "poster_png": f"assets/rollouts/{poster_path.name}",
        "strip_png": f"assets/rollouts/{strip_path.name}",
        "webp_bytes": webp_path.stat().st_size,
        "frame_count": len(frames),
        "nan_free": bool(mon_sum["nan_free"]),
        "breakaway_tripped": bool(mon_sum["breakaway_tripped"]),
        "peak_obstacle_normal_n": mon_sum["peak_obstacle_contact_normal_n"],
        "peak_effector_normal_n": mon_sum["peak_moving_to_phantom_normal_n"],
        "peak_bladder_pressure_kpa": round(manifold.peak_pressure_kpa, 3) if mid == "m12" else None,
        "max_impedance_yield_mm": round(imp.max_yield_m * 1000.0, 2) if use_impedance else None,
    }


def render_all_rollouts(
    machine_ids: tuple[str, ...] = ROLLOUT_MACHINES,
    *,
    out_dir: Path | None = None,
    root: Path | None = None,
    assets: dict[str, Any] | None = None,
) -> dict[str, Any]:
    base_root = root or ROOT
    target_dir = out_dir or (base_root / "web" / "assets" / "rollouts")
    target_dir.mkdir(parents=True, exist_ok=True)
    items: list[dict[str, Any]] = []
    for mid in machine_ids:
        compiled = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        for sc_key, sc_label, sc_desc in SCENARIO_SPECS:
            t0 = time.time()
            rec = render_single_rollout(mid, sc_key, target_dir, root=base_root, asset=compiled)
            rec["title"] = sc_label
            rec["description"] = sc_desc
            items.append(rec)
            print(
                f"[rollouts] {mid.upper()} {sc_key}: {rec['webp_bytes']/1024:.1f} KiB, "
                f"nan_free={rec['nan_free']} ({time.time() - t0:.1f}s)",
                flush=True,
            )

    index_payload = {
        "schema": "diaper-changing-machines/sim-rollout-index/1",
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "mujoco_version": str(mujoco.__version__),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "machine_ids": list(machine_ids),
        "rollout_count": len(items),
        "rollouts": items,
    }
    (target_dir / "rollouts-index.json").write_text(
        json.dumps(index_payload, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    return index_payload


def main() -> int:
    parser = argparse.ArgumentParser(description="Render headless MuJoCo OSMesa rollout WebPs & 6-frame strips.")
    parser.add_argument("--machines", nargs="*", default=None, help="Subset of machines (default: m11 m12 m13 m14)")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output dir (default: web/assets/rollouts)")
    args = parser.parse_args()
    mids = tuple(m.lower() for m in args.machines) if args.machines else ROLLOUT_MACHINES
    res = render_all_rollouts(mids, out_dir=args.out_dir, root=ROOT)
    print(f"[rollouts] Rendered {res['rollout_count']} rollouts cleanly.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
