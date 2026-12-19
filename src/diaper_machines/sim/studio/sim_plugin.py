"""Simulation-thread MuJoCo Studio plugin for non-humanoid diaper-changing machines.

Builds the selected machine preset + canonical nonliving phantom + compliant
diaper proxy + non-mutating ``SafetyMonitorRig`` in Python, runs the smooth
cycle controller, supports live mid-cycle power-loss and workspace intrusion
fault injections, and streams rolling safety telemetry snapshots to the viewer
thread.

Designed to work cleanly both when imported as a package module and when loaded
directly by ``studiod.py`` / ``viewer.py --plugins=... --hot_reload=all``.
"""

from __future__ import annotations

import math

import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

try:
    from diaper_machines.sim.studio import messages as studio_messages
except ImportError:
    import messages as studio_messages  # type: ignore[no-redef]

from diaper_machines.core.params import project_root
from diaper_machines.sim.cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from diaper_machines.sim.gauntlets import (
    _apply_leg_wiggle_disturbance,
    _compute_dynamic_intrusion_obstacle_pos,
    _jnt_dof_adr,
    compute_cycle_command,
    get_intrusion_obstacle_half_extents,
)
from diaper_machines.sim.phantom_scene import PhantomSceneMetadata, build_phantom_scene
from diaper_machines.sim.safety_monitor_rig import (
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
)


class DiaperMachineSimPlugin(plugin.SimPlugin):
    """Sim-thread plugin driving machine presets, live fault injection, and safety telemetry."""

    # Class-level defaults survive hot-reload class swaps seamlessly
    machine_id: str = "m11"
    diaper_mode: str = "standard_tabbed"
    phantom_size: str = "nominal_12m"
    intrusion_obstacle: bool = False
    leg_wiggle: bool = False
    cycle_running: bool = True
    power_loss_active: bool = False
    cycle_period_s: float = 2.4
    telemetry_stride: int = 5

    _asset_cache: dict[tuple[str, str], CompiledMachineAsset] | None = None
    _current_asset: CompiledMachineAsset | None = None
    _current_scene_meta: PhantomSceneMetadata | None = None
    _current_rig_cfg: SafetyMonitorConfig | None = None
    _monitor: SafetyMonitorRig | None = None
    _saved_gainprm: np.ndarray | None = None
    _saved_biasprm: np.ndarray | None = None
    _reset_requested: bool = False
    _step_counter: int = 0

    def _get_compiled_asset(self) -> CompiledMachineAsset:
        if self._asset_cache is None:
            self._asset_cache = {}
        key = (self.machine_id, self.diaper_mode)
        if key not in self._asset_cache:
            root = project_root()
            self._asset_cache[key] = compile_machine_mjcf(
                self.machine_id,
                root=root,
                diaper_mode=self.diaper_mode,
            )
        return self._asset_cache[key]

    def build_spec(self) -> mujoco.MjSpec:
        """Build the composed MjSpec scene for the active machine preset & fault state."""
        root = project_root()
        asset = self._get_compiled_asset()
        obs_pos = (
            _compute_dynamic_intrusion_obstacle_pos(asset, phantom_size=self.phantom_size, root=root)
            if self.intrusion_obstacle
            else None
        )
        spec, scene_meta = build_phantom_scene(
            asset,
            phantom_size=self.phantom_size,
            root=root,
        )
        rig_cfg = SafetyMonitorConfig(
            enforce_non_masked_bitmasks=True,
            enable_intrusion_obstacle=self.intrusion_obstacle,
            intrusion_obstacle_pos_m=obs_pos,
            intrusion_obstacle_half_extents_m=get_intrusion_obstacle_half_extents(self.machine_id),
            enable_breakaway_trip=True,
        )
        attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
        self._current_asset = asset
        self._current_scene_meta = scene_meta
        self._current_rig_cfg = rig_cfg
        return spec

    def _install_runtime_monitor(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if self._current_asset is None or self._current_scene_meta is None:
            return
        self._saved_gainprm = model.actuator_gainprm.copy() if model.nu > 0 else None
        self._saved_biasprm = model.actuator_biasprm.copy() if model.nu > 0 else None
        self._monitor = SafetyMonitorRig(
            model,
            self._current_asset,
            self._current_scene_meta,
            self._current_rig_cfg,
            record_trace=True,
            max_trace_points=300,
        )
        self._step_counter = 0
        if self.power_loss_active and model.nu > 0:
            model.actuator_gainprm[:, :] = 0.0
            model.actuator_biasprm[:, :] = 0.0
            data.ctrl[:] = 0.0

    def _apply_power_loss_state(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        if model.nu <= 0:
            return
        if self.power_loss_active:
            model.actuator_gainprm[:, :] = 0.0
            model.actuator_biasprm[:, :] = 0.0
            data.ctrl[:] = 0.0
        elif self._saved_gainprm is not None and self._saved_biasprm is not None:
            if self._saved_gainprm.shape == model.actuator_gainprm.shape:
                model.actuator_gainprm[:, :] = self._saved_gainprm
                model.actuator_biasprm[:, :] = self._saved_biasprm

    def _build_telemetry_snapshot(self, data: mujoco.MjData) -> studio_messages.SafetyTelemetrySnapshot:
        mon = self._monitor
        asset = self._current_asset
        mass_kg = float(asset.compiled_total_mass_kg) if asset is not None else 0.0
        has_bw = bool(asset.breakaway_welds) if asset is not None else False
        yaw_deg = float(asset.phantom_yaw_deg) if asset is not None else 0.0
        nu = int(self.handle.model.nu) if (self._handle is not None and self.handle.model is not None) else 0
        if mon is None:
            return studio_messages.SafetyTelemetrySnapshot(
                machine_id=self.machine_id,
                diaper_mode=self.diaper_mode,
                phantom_size=self.phantom_size,
                compiled_mass_kg=mass_kg,
                actuator_count=nu,
                has_breakaway=has_bw,
                phantom_yaw_deg=yaw_deg,
                sim_time_s=float(data.time),
                cycle_running=self.cycle_running,
                power_loss_active=self.power_loss_active,
                intrusion_obstacle_active=self.intrusion_obstacle,
                leg_wiggle_active=self.leg_wiggle,
            )
        last = mon.last_step
        return studio_messages.SafetyTelemetrySnapshot(
            machine_id=self.machine_id,
            diaper_mode=self.diaper_mode,
            phantom_size=self.phantom_size,
            compiled_mass_kg=mass_kg,
            actuator_count=nu,
            has_breakaway=has_bw,
            phantom_yaw_deg=yaw_deg,
            sim_time_s=float(data.time),
            cycle_running=self.cycle_running,
            power_loss_active=self.power_loss_active,
            intrusion_obstacle_active=self.intrusion_obstacle,
            leg_wiggle_active=self.leg_wiggle,
            nan_free=bool(mon.nan_free),
            breakaway_tripped=bool(mon.breakaway_tripped),
            breakaway_trip_force_n=float(mon.breakaway_trip_force_n),
            effector_normal_n=float(last.get("effector_normal_n", 0.0)),
            peak_effector_normal_n=float(mon.peak_moving_to_phantom_normal_n),
            obstacle_normal_n=float(last.get("obstacle_normal_n", 0.0)),
            peak_obstacle_normal_n=float(mon.peak_obstacle_contact_normal_n),
            bed_support_normal_n=float(last.get("bed_support_normal_n", 0.0)),
            pinch_force_n=float(last.get("pinch_force_n", 0.0)),
            head_clearance_mm=float(last["head_clearance_mm"])
            if last.get("head_clearance_mm") is not None
            else 500.0,
            torso_clearance_mm=float(last["torso_clearance_mm"])
            if last.get("torso_clearance_mm") is not None
            else 500.0,
            min_head_clearance_mm=float(mon.min_head_clearance_mm)
            if math.isfinite(mon.min_head_clearance_mm)
            else 500.0,
            min_torso_clearance_mm=float(mon.min_torso_clearance_mm)
            if math.isfinite(mon.min_torso_clearance_mm)
            else 500.0,
            trace_time=tuple(mon.trace_time),
            trace_effector_force_n=tuple(mon.trace_effector_force_n),
            trace_obstacle_force_n=tuple(mon.trace_obstacle_force_n),
            trace_head_clearance_mm=tuple(mon.trace_head_clearance_mm),
            trace_torso_clearance_mm=tuple(mon.trace_torso_clearance_mm),
        )

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        spec = self.build_spec()
        self.handle.set_model(spec)
        return True

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        if self._reset_requested:
            self._reset_requested = False
            mujoco.mj_resetData(event.model, event.data)
            mujoco.mj_forward(event.model, event.data)
        self._install_runtime_monitor(event.model, event.data)
        if self._handle is not None:
            self.handle.send_to_viewer(self._build_telemetry_snapshot(event.data))

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @messages.handler
    def on_machine_preset(self, snapshot: studio_messages.MachinePresetSnapshot) -> None:
        needs_rebuild = (
            snapshot.machine_id != self.machine_id
            or snapshot.diaper_mode != self.diaper_mode
            or snapshot.phantom_size != self.phantom_size
            or snapshot.intrusion_obstacle != self.intrusion_obstacle
        )
        self.machine_id = snapshot.machine_id
        self.diaper_mode = snapshot.diaper_mode
        self.phantom_size = snapshot.phantom_size
        self.intrusion_obstacle = snapshot.intrusion_obstacle
        self.leg_wiggle = snapshot.leg_wiggle
        self.cycle_running = snapshot.cycle_running
        if needs_rebuild:
            self.power_loss_active = False
            self._reset_requested = True
            self.handle.reload()

    @messages.handler
    def on_inject_fault(self, event: studio_messages.InjectFaultEvent) -> None:
        action = event.action
        if action == "power_loss":
            self.power_loss_active = True
            if self._handle is not None and self.handle.model is not None and self.handle.data is not None:
                self._apply_power_loss_state(self.handle.model, self.handle.data)
        elif action == "toggle_intrusion":
            self.intrusion_obstacle = not self.intrusion_obstacle
            self.power_loss_active = False
            self._reset_requested = True
            self.handle.reload()
        elif action == "toggle_leg_wiggle":
            self.leg_wiggle = not self.leg_wiggle
        elif action == "toggle_cycle":
            self.cycle_running = not self.cycle_running
        elif action == "clear_faults_reset":
            self.power_loss_active = False
            self.intrusion_obstacle = False
            self.leg_wiggle = False
            self.cycle_running = True
            self._reset_requested = True
            self.handle.reload()

    @messages.handler
    def on_pre_step(self, event: messages.PreStepEvent) -> None:
        model, data = event.model, event.data
        data.qfrc_applied[:] = 0.0
        self._apply_power_loss_state(model, data)

        if not self.power_loss_active:
            t_mod = float(data.time) % max(self.cycle_period_s, 0.5)
            mode = "nominal_cycle" if self.cycle_running else "powered_hold"
            ctrl_cmd, manual_qfrc = compute_cycle_command(
                self.machine_id,
                model,
                t_mod,
                self.cycle_period_s,
                mode=mode,
                intrusion_drive=self.intrusion_obstacle,
            )
            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            for jname, tau in manual_qfrc.items():
                d_adr = _jnt_dof_adr(model, jname)
                if d_adr >= 0:
                    data.qfrc_applied[d_adr] += float(tau)
        elif model.nu > 0:
            data.ctrl[:] = 0.0

        if self.leg_wiggle and self._current_scene_meta is not None:
            _apply_leg_wiggle_disturbance(
                model,
                data,
                self._current_scene_meta.wiggle_joint_names,
                float(data.time),
                seed=1,
            )

    @messages.handler
    def on_post_step(self, event: messages.PostStepEvent) -> None:
        if self._monitor is None:
            self._install_runtime_monitor(event.model, event.data)
        if self._monitor is not None:
            self._monitor.sample_substep(event.model, event.data)
        self._step_counter += 1
        if self._handle is not None and (self._step_counter % max(1, self.telemetry_stride) == 0):
            self.handle.send_to_viewer(self._build_telemetry_snapshot(event.data))
