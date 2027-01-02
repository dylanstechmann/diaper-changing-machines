"""MuJoCo 4.1.0 tests for Wave 20 degraded-hardware resilience, compound dual-faults,
8-seed extreme corner-case perturbation matrix, and Studio degraded-hardware mode."""

from __future__ import annotations

import hashlib

import mujoco
from mujoco.studio import messages as studio_core_messages
import numpy as np
import pytest

from diaper_machines.core.params import project_root
from diaper_machines.sim.phantom_scene import build_phantom_scene
from diaper_machines.sim.safety_monitor_rig import SafetyMonitorConfig, attach_safety_monitor_rig
from diaper_machines.sim.stress_resilience import (
    apply_hardware_degradation,
    run_compound_stall_then_power_cut,
    run_degraded_hardware_power_loss,
    run_extended_perturbation_matrix,
    run_m12_stuck_blower_then_power_cut,
)
from diaper_machines.sim.studio.messages import InjectFaultEvent, MachinePresetSnapshot, SafetyTelemetrySnapshot
from diaper_machines.sim.studio.sim_plugin import DiaperMachineSimPlugin
from diaper_machines.sim.studio.viewer_plugin import DiaperMachineViewerPlugin
from diaper_machines.stress_resilience_ledger import (
    AUTOMATED_STRESS_MACHINES,
    RESIDENTIAL_STRESS_MACHINES,
    check_stress_and_tolerance_artifacts,
)


def _sha256_file(path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.mark.parametrize("machine_id", RESIDENTIAL_STRESS_MACHINES)
def test_degraded_hardware_power_loss_retraction_non_mutating(machine_id: str, sim_mjcf_cache) -> None:
    asset = sim_mjcf_cache(machine_id)
    before_sha = _sha256_file(asset.xml_path)
    res = run_degraded_hardware_power_loss(
        machine_ids=(machine_id,),
        root=project_root(),
        assets={machine_id: asset},
    )
    after_sha = _sha256_file(asset.xml_path)
    assert before_sha == after_sha, "Canonical model.xml must never be mutated by degradation tests!"
    assert res["status"] == "pass", f"Degraded power-loss failed for {machine_id}: {res}"
    row = res["machines"][0]
    assert row["nan_free"] is True
    assert row["all_joints_retracted"] is True
    assert row["nominal_t90_s"] <= row["nominal_btp02_limit_s"]
    assert row["degraded_t90_s"] <= row["max_allowed_degraded_t90_s"]
    assert row["min_home_return_frac"] >= 0.85
    assert row["post_cut_window_s"] >= 2.0
    assert row["degraded_joint_count"] > 0
    assert row["weighted_body_count"] > 0


@pytest.mark.parametrize("machine_id", AUTOMATED_STRESS_MACHINES)
def test_compound_motor_stall_then_power_cut(machine_id: str, sim_mjcf_cache) -> None:
    asset = sim_mjcf_cache(machine_id)
    rows = run_compound_stall_then_power_cut(
        machine_ids=(machine_id,),
        root=project_root(),
        assets={machine_id: asset},
    )
    row = rows[0]
    assert row["status"] == "pass", f"Compound stall->power_cut failed for {machine_id}: {row}"
    assert row["nan_free"] is True
    assert row["stall_engaged"] is True
    assert row["power_cut_unloaded"] is True
    assert row["retracted_after_cut"] is True
    assert row["post_cut_peak_phantom_contact_n"] <= 6.0


def test_m12_compound_stuck_blower_then_power_cut_rapid_vent(sim_mjcf_cache) -> None:
    res = run_m12_stuck_blower_then_power_cut(root=project_root(), asset=sim_mjcf_cache("m12"))
    assert res["status"] == "pass", f"M12 compound stuck_blower->power_cut failed: {res}"
    assert res["nan_free"] is True
    assert res["relief_valve_vented"] is True
    assert res["peak_manifold_pressure_kpa"] < 5.0
    assert res["vent_to_0_5kpa_time_s"] <= 0.50
    assert res["final_manifold_pressure_kpa"] <= 0.25
    assert res["head_retracted_away"] is True


@pytest.mark.parametrize("machine_id", RESIDENTIAL_STRESS_MACHINES)
def test_extended_corner_perturbation_subset_passes(machine_id: str, sim_mjcf_cache) -> None:
    """Spot-verify extreme corner seeds (+-20 mm, +-12 deg, +-30% diaper across newborn/toddler)."""
    asset = sim_mjcf_cache(machine_id)
    res = run_extended_perturbation_matrix(
        machine_ids=(machine_id,),
        seeds=(1, 3, 5),
        root=project_root(),
        assets={machine_id: asset},
    )
    assert res["status"] == "pass", f"Extended perturbations failed for {machine_id}: {res}"
    row = res["machines"][0]
    assert row["seeds_passed"] == 3
    assert row["all_nan_free"] is True
    assert row["min_head_clearance_mm"] >= 12.0
    assert row["min_torso_clearance_mm"] >= 10.0


def test_negative_extreme_seized_friction_modifies_model_physics(sim_mjcf_cache) -> None:
    """Negative check proving apply_hardware_degradation alters MuJoCo dynamics WITHOUT corrupting qpos/qvel."""
    asset = sim_mjcf_cache("m11")
    spec, meta = build_phantom_scene(asset, root=project_root())
    attach_safety_monitor_rig(spec, asset, meta, SafetyMonitorConfig())
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    qpos_before = data.qpos.copy()
    qvel_before = data.qvel.copy()
    elev_jid = int(model.joint("elevator_z").id)
    elev_dof = int(model.jnt_dofadr[elev_jid])
    stiff_before = float(model.jnt_stiffness[elev_jid])
    damp_before = float(model.dof_damping[elev_dof])
    fric_before = float(model.dof_frictionloss[elev_dof])

    counts = apply_hardware_degradation(model, data, asset, meta)
    assert counts["dofs_degraded"] > 0
    assert float(model.jnt_stiffness[elev_jid]) < stiff_before
    assert float(model.dof_damping[elev_dof]) > damp_before
    assert float(model.dof_frictionloss[elev_dof]) > fric_before
    assert np.allclose(data.qpos, qpos_before), "apply_hardware_degradation must not teleport data.qpos to qpos_spring!"
    assert np.allclose(data.qvel, qvel_before), "apply_hardware_degradation must preserve data.qvel!"


def test_studio_degraded_hardware_toggle_and_headless_gui(sim_mjcf_cache) -> None:
    from mujoco.studio import ux
    from mujoco.studio.dear_imgui import dear_imgui as imgui
    from mujoco.studio.implot import implot
    from mujoco.studio.web import headless_ui

    sim_p = DiaperMachineSimPlugin()
    sim_p._asset_cache = {("m11", "standard_tabbed"): sim_mjcf_cache("m11")}
    view_p = DiaperMachineViewerPlugin()
    sent: list[object] = []

    class _StubHandle:
        def __init__(self) -> None:
            self.model = None
            self.data = None

        def set_model(self, spec: mujoco.MjSpec) -> None:
            self.model = spec.compile()
            self.data = mujoco.MjData(self.model)
            mujoco.mj_forward(self.model, self.data)

        def reload(self) -> None:
            sim_p.on_load_model(studio_core_messages.LoadModelEvent(path=""))
            assert self.model is not None and self.data is not None
            sim_p.on_post_model(studio_core_messages.PostModelEvent(model=self.model, data=self.data))

        def send_to_viewer(self, msg: object) -> None:
            sent.append(msg)

    handle = _StubHandle()
    sim_p.handle = handle  # type: ignore[assignment]
    sim_p.on_machine_preset(MachinePresetSnapshot(machine_id="m11", degraded_hardware=False))
    assert sim_p.degraded_hardware_active is False

    sim_p.on_inject_fault(InjectFaultEvent(action="toggle_degraded_hardware"))
    assert sim_p.degraded_hardware_active is True
    for _ in range(15):
        sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
        mujoco.mj_step(handle.model, handle.data)
        sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))

    latest = [m for m in sent if isinstance(m, SafetyTelemetrySnapshot)][-1]
    assert latest.degraded_hardware_active is True
    assert latest.nan_free is True

    ui = headless_ui.HeadlessUi("Wave20StudioDegradedGuiTest")
    try:
        ctx = ui.get_context()
        imgui.SetCurrentContext(ctx)
        ux.set_imgui_context(ctx)
        ux.set_implot_context(ui.get_implot_context())
        implot.set_imgui_context(ctx)
        implot.set_implot_context(ui.get_implot_context())
        view_p.on_telemetry(latest)
        imgui.NewFrame()
        view_p.build_gui()
        imgui.Render()
        assert int(imgui.GetFrameCount()) >= 1
    finally:
        ui.close()


def test_committed_stress_and_tolerance_summary_validates() -> None:
    stress, tol = check_stress_and_tolerance_artifacts(project_root())
    assert stress["overall_status"] == "pass"
    assert tol["overall_status"] == "pass"
