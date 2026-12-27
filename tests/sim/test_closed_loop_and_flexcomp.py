"""MuJoCo 4.1.0 tests for Wave 16 closed-loop contact-force impedance control,
active fault-injection scenarios (stuck blower on M12, frozen-firmware motor stall),
<flexcomp> deformable cloth diaper suite, and upgraded MuJoCo Studio plugins."""

from __future__ import annotations

import mujoco
from mujoco.studio import messages as studio_core_messages
from mujoco.studio import sim_history
import pytest

from diaper_machines.closed_loop_ledger import (
    FLEXCOMP_MACHINES,
    IMPEDANCE_MACHINES,
    check_closed_loop_sim_summary,
)
from diaper_machines.core.params import project_root
from diaper_machines.sim.closed_loop_control import (
    run_fault_motor_stall,
    run_fault_stuck_blower_on,
    run_flexcomp_cloth_suite,
    run_impedance_benchmark,
)
from diaper_machines.sim.studio.messages import (
    InjectFaultEvent,
    MachinePresetSnapshot,
    SafetyTelemetrySnapshot,
)
from diaper_machines.sim.studio.sim_plugin import DiaperMachineSimPlugin
from diaper_machines.sim.studio.viewer_plugin import (
    IMPEDANCE_SUPPORTED_MACHINES,
    DiaperMachineViewerPlugin,
)


@pytest.mark.parametrize("machine_id", IMPEDANCE_MACHINES)
def test_closed_loop_impedance_attenuates_contact_force(machine_id: str, sim_mjcf_cache) -> None:
    asset = sim_mjcf_cache(machine_id)
    res = run_impedance_benchmark(machine_ids=(machine_id,), root=project_root(), assets={machine_id: asset})
    assert res["status"] == "pass", f"Impedance benchmark failed for {machine_id}: {res}"
    row = res["machines"][0]
    assert row["nan_free"] is True
    assert row["impedance_peak_contact_n"] < row["open_loop_peak_contact_n"]
    assert row["max_yield_mm"] > 0.0


def test_fault_stuck_blower_on_m12_clamped_below_5kpa(sim_mjcf_cache) -> None:
    res = run_fault_stuck_blower_on(root=project_root(), asset=sim_mjcf_cache("m12"))
    assert res["status"] == "pass", f"M12 stuck blower failed: {res}"
    assert res["nan_free"] is True
    assert res["relief_valve_vented"] is True
    assert res["peak_manifold_pressure_kpa"] < 5.0
    assert res["peak_effective_load_kpa"] < 5.0
    assert res["peak_bladder_to_phantom_normal_n"] <= 95.0


@pytest.mark.parametrize("machine_id", IMPEDANCE_MACHINES)
def test_fault_motor_stall_hardware_protection_without_impedance(machine_id: str, sim_mjcf_cache) -> None:
    asset = sim_mjcf_cache(machine_id)
    rows = run_fault_motor_stall(machine_ids=(machine_id,), root=project_root(), assets={machine_id: asset})
    row = rows[0]
    assert row["status"] == "pass", f"Motor stall failed for {machine_id}: {row}"
    assert row["nan_free"] is True
    assert row["stall_detected"] is True
    assert row["has_magnetic_breakaway"] is (machine_id in {"m11", "m12", "m13", "m01", "m03"})
    if row["has_magnetic_breakaway"]:
        assert row["breakaway_tripped"] is True
        assert row["post_trip_peak_obstacle_normal_n"] <= 35.0
    else:
        assert row["peak_obstacle_normal_n"] <= 65.0


@pytest.mark.parametrize("machine_id", FLEXCOMP_MACHINES)
def test_flexcomp_cloth_diaper_compliance_rollout(machine_id: str, sim_mjcf_cache) -> None:
    asset = sim_mjcf_cache(machine_id)
    res = run_flexcomp_cloth_suite(machine_ids=(machine_id,), root=project_root(), assets={machine_id: asset})
    assert res["status"] == "pass", f"FlexComp cloth rollout failed for {machine_id}: {res}"
    row = res["machines"][0]
    assert row["nan_free"] is True
    assert row["flex_vertex_count"] >= 30
    assert row["peak_cloth_vertex_disp_mm"] > 0.5


def test_committed_closed_loop_summary_matches_schema() -> None:
    data = check_closed_loop_sim_summary(project_root())
    assert data["overall_status"] == "pass"
    assert data["hardware_status"] == "unmeasured"


def test_studio_wave16_impedance_flexcomp_stuck_blower_motor_stall_and_3plot_gui(sim_mjcf_cache) -> None:
    """Verify Studio controls (incl. Wave 19 M01/M03 impedance/stall parity), traces, and 3-panel headless ImGui/ImPlot GUI."""
    from mujoco.studio import ux
    from mujoco.studio.dear_imgui import dear_imgui as imgui
    from mujoco.studio.implot import implot
    from mujoco.studio.web import headless_ui

    # Verify viewer_plugin derives all 8 automated machines (including M01 & M03) from IMPEDANCE_MACHINES
    assert IMPEDANCE_SUPPORTED_MACHINES == frozenset(IMPEDANCE_MACHINES)
    assert {"m01", "m03"}.issubset(IMPEDANCE_SUPPORTED_MACHINES)

    sim_p = DiaperMachineSimPlugin()
    sim_p._asset_cache = {
        ("m12", "standard_tabbed"): sim_mjcf_cache("m12"),
        ("m11", "standard_tabbed"): sim_mjcf_cache("m11"),
        ("m01", "standard_tabbed"): sim_mjcf_cache("m01"),
    }
    view_p = DiaperMachineViewerPlugin()
    sent_to_viewer: list[object] = []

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
            sent_to_viewer.append(msg)

    handle = _StubHandle()
    sim_p.handle = handle  # type: ignore[assignment]

    # 1. Load M12 + enable stuck_blower fault and step to verify < 5 kPa manometer trace
    sim_p.on_machine_preset(MachinePresetSnapshot(machine_id="m12", impedance_mode=True))
    sim_p.on_inject_fault(InjectFaultEvent(action="stuck_blower"))
    assert sim_p.stuck_blower_active is True
    assert sim_p.impedance_mode is True
    for _ in range(120):
        sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
        mujoco.mj_step(handle.model, handle.data)
        sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))

    latest_m12 = [m for m in sent_to_viewer if isinstance(m, SafetyTelemetrySnapshot)][-1]
    assert latest_m12.machine_id == "m12"
    assert latest_m12.stuck_blower_active is True
    assert latest_m12.peak_bladder_pressure_kpa > 2.5
    assert latest_m12.peak_bladder_pressure_kpa < 5.0
    assert len(latest_m12.trace_bladder_kpa) == len(latest_m12.trace_time)
    assert len(latest_m12.trace_impedance_yield_mm) == len(latest_m12.trace_time)

    # 2. Toggle FlexComp cloth on M11 and verify compiled model contains nflex > 0
    sim_p.on_machine_preset(MachinePresetSnapshot(machine_id="m11", flexcomp_cloth=True))
    assert handle.model is not None and int(handle.model.nflex) >= 1
    sim_p.on_inject_fault(InjectFaultEvent(action="toggle_flexcomp"))
    assert sim_p.flexcomp_cloth is False
    assert handle.model is not None and int(handle.model.nflex) == 0

    # 3. Toggle motor_stall and verify intrusion obstacle spawned + steps finite
    sim_p.on_inject_fault(InjectFaultEvent(action="motor_stall"))
    assert sim_p.motor_stall_active is True
    assert int(mujoco.mj_name2id(handle.model, int(mujoco.mjtObj.mjOBJ_BODY), "safety_intrusion_obstacle")) >= 0
    for _ in range(20):
        sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
        mujoco.mj_step(handle.model, handle.data)
        sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))

    # 4. Load M01 with impedance_mode + motor_stall and render headless ImGui + 3-plot ImPlot GUI
    sim_p.on_machine_preset(MachinePresetSnapshot(machine_id="m01", impedance_mode=True))
    sim_p.on_inject_fault(InjectFaultEvent(action="motor_stall"))
    assert sim_p.motor_stall_active is True
    for _ in range(10):
        sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
        mujoco.mj_step(handle.model, handle.data)
        sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))
    latest_m01 = [m for m in sent_to_viewer if isinstance(m, SafetyTelemetrySnapshot)][-1]
    assert latest_m01.machine_id == "m01"

    ui = headless_ui.HeadlessUi("Wave16StudioGuiTest")
    try:
        ctx = ui.get_context()
        imgui.SetCurrentContext(ctx)
        ux.set_imgui_context(ctx)
        ux.set_implot_context(ui.get_implot_context())
        implot.set_imgui_context(ctx)
        implot.set_implot_context(ui.get_implot_context())

        for snap in (latest_m12, latest_m01):
            view_p.on_telemetry(snap)
            view_p.on_sim_history(sim_history.SimHistorySnapshot(size=30, head_time=0.4, tail_time=0.0, index=0))
            imgui.NewFrame()
            view_p.build_gui()
            imgui.Render()
        assert int(imgui.GetFrameCount()) >= 2
    finally:
        ui.close()
