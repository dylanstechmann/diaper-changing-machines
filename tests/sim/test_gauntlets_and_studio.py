"""Tests for canonical nonliving phantom + compliant diaper (+ optional flexcomp),
non-masked collision bitmasks, multi-baseline/perturbation/fail-closed gauntlets
across all 14 target machines, and live mujoco.studio sidecar plugins."""

from __future__ import annotations

import mujoco
from mujoco.studio import messages as studio_core_messages
from mujoco.studio import plugin as studio_plugin_base
from mujoco.studio import sim_history
import pytest

from diaper_machines.core.params import project_root
from diaper_machines.sim.cad_to_mjcf import compile_machine_mjcf
from diaper_machines.sim.gauntlets import (
    GAUNTLET_MACHINES,
    run_machine_gauntlet,
    run_single_gauntlet_scenario,
)
from diaper_machines.sim.phantom_scene import build_phantom_scene
from diaper_machines.sim.safety_monitor_rig import (
    SafetyMonitorConfig,
    attach_safety_monitor_rig,
    audit_non_masked_bitmasks,
)
from diaper_machines.sim.studio import (
    STUDIO_PRESET_MACHINES,
    DiaperMachineSimPlugin,
    DiaperMachineViewerPlugin,
    InjectFaultEvent,
    MachinePresetSnapshot,
    SafetyTelemetrySnapshot,
)


def test_non_masked_bitmask_audit_catches_deliberate_masking_and_exclusion(tmp_path):
    """Negative test proving SafetyMonitorRig bitmask audit catches hidden contact masking."""
    root = project_root()
    asset = compile_machine_mjcf("m11", out_dir=tmp_path / "m11", root=root)
    spec, meta = build_phantom_scene(asset, root=root)
    attach_safety_monitor_rig(spec, asset, meta, SafetyMonitorConfig(enable_intrusion_obstacle=True))
    model = spec.compile()

    clean_audit = audit_non_masked_bitmasks(model, meta)
    assert clean_audit["passed"] is True, clean_audit["violations"]

    # 1. Deliberately mask a machine collider away from phantom bit (bit 2)
    masked_model = spec.compile()
    for gid in range(int(masked_model.ngeom)):
        if int(masked_model.geom_group[gid]) == 3 and (int(masked_model.geom_contype[gid]) & 1):
            masked_model.geom_conaffinity[gid] = 1  # masks out phantom (2) and diaper/obstacle (4)!
            break
    bad_mask = audit_non_masked_bitmasks(masked_model, meta)
    assert bad_mask["passed"] is False
    assert any("machine_bitmask_masked" in v for v in bad_mask["violations"])

    # 2. Deliberately mask floor (group=0) away from phantom bit (bit 2)
    masked_floor = spec.compile()
    fl_gid = int(mujoco.mj_name2id(masked_floor, int(mujoco.mjtObj.mjOBJ_GEOM), "floor"))
    assert fl_gid >= 0
    masked_floor.geom_conaffinity[fl_gid] = 1
    bad_floor = audit_non_masked_bitmasks(masked_floor, meta)
    assert bad_floor["passed"] is False
    assert any("world_or_other_bitmask_masked" in v for v in bad_floor["violations"])

    # 3. Deliberately add a forbidden machine <-> phantom <contact><exclude>
    spec_ex, meta_ex = build_phantom_scene(asset, root=root)
    attach_safety_monitor_rig(spec_ex, asset, meta_ex, SafetyMonitorConfig())
    ex = spec_ex.add_exclude(name="illegal_phantom_mask")
    ex.bodyname1 = "underbed_elevator"
    ex.bodyname2 = "phantom_pelvis"
    bad_ex_model = spec_ex.compile()
    bad_ex = audit_non_masked_bitmasks(bad_ex_model, meta_ex)
    assert bad_ex["passed"] is False
    assert any("forbidden_contact_exclude" in v for v in bad_ex["violations"])


def test_optional_flexcomp_deformable_diaper_cloth_study_compiles_and_steps(tmp_path):
    """Verify the optional MuJoCo 4.1.0 deformable <flexcomp> pad/cloth layer compiles & runs NaN-free."""
    root = project_root()
    asset = compile_machine_mjcf("m11", out_dir=tmp_path / "m11_flex", root=root)
    spec, meta = build_phantom_scene(asset, enable_flexcomp_pad=True, root=root)
    assert meta.flexcomp_pad_enabled is True
    attach_safety_monitor_rig(spec, asset, meta, SafetyMonitorConfig())
    model = spec.compile()
    assert int(model.nflex) >= 1
    assert int(model.opt.integrator) == int(mujoco.mjtIntegrator.mjINT_DISCRETE)

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    for _ in range(150):
        mujoco.mj_step(model, data)
    assert bool((data.qpos == data.qpos).all()) and bool((data.qvel == data.qvel).all())


@pytest.mark.parametrize("machine_id", GAUNTLET_MACHINES)
def test_full_six_scenario_gauntlet_passes_across_all_14_machines(machine_id: str, tmp_path):
    """Run motors_off, powered_hold, nominal_cycle, perturbed_cycle (+-15mm, +-10deg,
    leg-wiggle, +-25% diaper), fault_mid_cycle_power_loss, and fault_workspace_intrusion."""
    root = project_root()
    asset = compile_machine_mjcf(machine_id, out_dir=tmp_path / machine_id, root=root)
    report = run_machine_gauntlet(
        machine_id,
        asset=asset,
        perturbation_seeds=(1, 2),
        root=root,
    )
    assert report["status_boundary"]["simulation_only"] is True
    assert report["status_boundary"]["physical_operation_authorized"] is False

    for scen_name, scen_res in report["scenarios"].items():
        if scen_name == "perturbed_cycle":
            for run in scen_res["runs"]:
                assert run["status"] == "pass", f"{machine_id} perturbed seed={run['seed']} failed: {run['failures']}"
        else:
            assert scen_res["status"] == "pass", f"{machine_id} {scen_name} failed: {scen_res['failures']}"

    # Explicit assertions on mandatory fail-closed fault tests
    pl = report["scenarios"]["fault_mid_cycle_power_loss"]
    retract_rows = pl["details"]["power_loss_retraction"]
    assert retract_rows and all(r["retracted_away"] for r in retract_rows), (
        f"{machine_id} not all power-loss joints retracted away: {pl['details']}"
    )

    intr = report["scenarios"]["fault_workspace_intrusion"]
    assert intr["summary"]["obstacle_contact_steps"] > 0
    expected_breakaway = machine_id in ("m01", "m03", "m04", "m07", "m10", "m11", "m12", "m13")
    assert bool(asset.breakaway_welds) is expected_breakaway, (
        f"{machine_id} breakaway_welds mismatch: expected={expected_breakaway}, got={asset.breakaway_welds}"
    )
    if expected_breakaway:
        assert intr["summary"]["breakaway_tripped"] is True, (
            f"{machine_id} magnetic breakaway failed to trip: {intr['summary']}"
        )
        assert intr["summary"]["peak_obstacle_contact_normal_n"] <= 95.0, (
            f"{machine_id} excessive pre-trip spike: {intr['summary']}"
        )
        assert intr["summary"]["post_trip_peak_obstacle_normal_n"] <= 35.0, (
            f"{machine_id} obstacle load not relieved post-breakaway: {intr['summary']}"
        )


def test_negative_breakaway_disabled_fails_to_trip_on_intrusion(tmp_path):
    """Negative test proving magnetic breakaway trip is genuinely physical (zero rest tare load without
    obstacle, exceeds threshold WITH obstacle, and stays un-tripped when trip switch is disabled)."""
    root = project_root()
    asset = compile_machine_mjcf("m01", out_dir=tmp_path / "m01_neg", root=root)
    from diaper_machines.sim.gauntlets import _compute_dynamic_intrusion_obstacle_pos, compute_cycle_command
    from diaper_machines.sim.safety_monitor_rig import SafetyMonitorRig

    # 1. Without obstacle: static gravity tare must NOT produce spurious >= 12 N breakaway load!
    spec_clean, meta_clean = build_phantom_scene(asset, root=root)
    cfg_clean = SafetyMonitorConfig(enable_intrusion_obstacle=False, enable_breakaway_trip=True)
    attach_safety_monitor_rig(spec_clean, asset, meta_clean, cfg_clean)
    m_clean = spec_clean.compile()
    d_clean = mujoco.MjData(m_clean)
    mon_clean = SafetyMonitorRig(m_clean, asset, meta_clean, cfg_clean)
    for _ in range(150):
        ctrl, _ = compute_cycle_command("m01", m_clean, float(d_clean.time), 1.0, mode="powered_hold")
        d_clean.ctrl[:] = ctrl
        mujoco.mj_step(m_clean, d_clean)
        mon_clean.sample_substep(m_clean, d_clean)
    s_clean = mon_clean.summary()
    assert s_clean["breakaway_tripped"] is False
    assert s_clean["peak_breakaway_load_n"] < 1.0, f"Spurious unloaded breakaway load: {s_clean}"

    # 2. With obstacle & trip disabled: real physical obstacle contact exceeds threshold without tripping
    spec, meta = build_phantom_scene(asset, root=root)
    obs_pos = _compute_dynamic_intrusion_obstacle_pos(asset, root=root)
    cfg = SafetyMonitorConfig(
        enable_intrusion_obstacle=True,
        intrusion_obstacle_pos_m=obs_pos,
        intrusion_obstacle_half_extents_m=(0.045, 0.055, 0.024),
        enable_breakaway_trip=False,
    )
    attach_safety_monitor_rig(spec, asset, meta, cfg)
    model = spec.compile()
    data = mujoco.MjData(model)
    mon = SafetyMonitorRig(model, asset, meta, cfg)
    for _ in range(420):
        ctrl, _ = compute_cycle_command("m01", model, float(data.time), 1.0, intrusion_drive=True)
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)
        mon.sample_substep(model, data)
    s = mon.summary()
    assert s["obstacle_contact_steps"] > 0
    assert s["peak_breakaway_load_n"] >= 12.0
    assert s["breakaway_tripped"] is False


@pytest.mark.parametrize(
    ("machine_id", "phantom_size", "diaper_mode"),
    [
        ("m01", "newborn_p05", "standard_tabbed"),
        ("m08", "newborn_p05", "standard_tabbed"),
        ("m12", "newborn_p05", "standard_tabbed"),
        ("m11", "toddler_p95", "standard_tabbed"),
        ("m13", "toddler_p95", "standard_tabbed"),
        ("m14", "toddler_p95", "standard_tabbed"),
        ("m11", "nominal_12m", "indexed_cassette"),
    ],
)
def test_gauntlets_generalize_across_phantom_sizes_and_diaper_modes(
    machine_id: str,
    phantom_size: str,
    diaper_mode: str,
    tmp_path,
):
    """Verify gauntlets generalize beyond nominal_12m / standard_tabbed to newborn_p05, toddler_p95,
    and indexed_cassette mode."""
    root = project_root()
    asset = compile_machine_mjcf(
        machine_id,
        out_dir=tmp_path / f"{machine_id}_{phantom_size}_{diaper_mode}",
        root=root,
        diaper_mode=diaper_mode,
    )
    report = run_machine_gauntlet(
        machine_id,
        asset=asset,
        diaper_mode=diaper_mode,
        phantom_size=phantom_size,
        perturbation_seeds=(1,),
        root=root,
    )
    assert report["status"] == "pass", f"{machine_id}[{phantom_size}/{diaper_mode}] failed: {report['scenarios']}"


def test_multi_phase_power_loss_and_active_flexcomp_cycle(tmp_path):
    """Verify mid-cycle power loss retracts cleanly at multiple lifted stroke phases (0.48 s and 0.65 s)
    and deformable <flexcomp> cloth pad survives an active changing cycle NaN-free."""
    root = project_root()
    a11 = compile_machine_mjcf("m11", out_dir=tmp_path / "m11_multi", root=root)
    for cut_s in (0.48, 0.65):
        pl = run_single_gauntlet_scenario(
            a11, "fault_mid_cycle_power_loss", power_cut_s=cut_s, root=root
        )
        assert pl["status"] == "pass", f"m11 power cut at {cut_s}s failed: {pl['failures']}"
        assert all(r["retracted_away"] for r in pl["details"]["power_loss_retraction"])

    fc = run_single_gauntlet_scenario(
        a11, "nominal_cycle", enable_flexcomp_pad=True, root=root
    )
    assert fc["status"] == "pass", f"m11 active flexcomp cycle failed: {fc['failures']}"
    assert fc["summary"]["nan_free"] is True


def test_m11_toddler_p95_both_perturbation_seeds_pass_compliant_bolster(tmp_path):
    """Regression test: M11 compliant PU-foam thigh bolster passes toddler_p95 across both
    positive and negative multi-axis perturbation seeds without rigid-contact impulse spikes."""
    root = project_root()
    a11 = compile_machine_mjcf("m11", out_dir=tmp_path / "m11_toddler_2seed", root=root)
    rep = run_machine_gauntlet(
        "m11",
        asset=a11,
        phantom_size="toddler_p95",
        perturbation_seeds=(1, 2),
        root=root,
    )
    assert rep["status"] == "pass", f"m11 toddler_p95 2-seed failed: {rep['scenarios']}"
    for run in rep["scenarios"]["perturbed_cycle"]["runs"]:
        assert run["summary"]["peak_bolster_to_phantom_normal_n"] < 95.0


def test_studio_sidecar_plugins_initialization_presets_faults_and_stepping():
    """Smoke test decoupled Studio SimPlugin & ViewerPlugin lifecycle, preset switching,
    fault injection, telemetry transfer, and SimHistory scrub contract."""
    sim_p = DiaperMachineSimPlugin()
    view_p = DiaperMachineViewerPlugin()
    hist_p = sim_history.SimHistory()

    # Verify Studio plugin partitioning contract
    v_list, s_list = studio_plugin_base.split_plugins([view_p, sim_p, hist_p])
    assert v_list == [view_p]
    assert s_list == [sim_p, hist_p]

    # Stub ViewerHandle / Viewer endpoints to drive decoupled messages cleanly without a window
    sent_to_viewer: list[object] = []
    sent_to_sim: list[object] = []
    reloads: list[int] = []

    class _StubHandle:
        def __init__(self) -> None:
            self.model = None
            self.data = None

        def set_model(self, spec: mujoco.MjSpec) -> None:
            self.model = spec.compile()
            self.data = mujoco.MjData(self.model)
            mujoco.mj_forward(self.model, self.data)

        def reload(self) -> None:
            reloads.append(1)
            sim_p.on_load_model(studio_core_messages.LoadModelEvent(path=""))
            assert self.model is not None and self.data is not None
            sim_p.on_post_model(studio_core_messages.PostModelEvent(model=self.model, data=self.data))

        def send_to_viewer(self, msg: object) -> None:
            sent_to_viewer.append(msg)

    class _StubViewer:
        def send_to_sim(self, msg: object) -> None:
            sent_to_sim.append(msg)

    handle = _StubHandle()
    viewer = _StubViewer()
    sim_p.handle = handle  # type: ignore[assignment]
    view_p.viewer = viewer  # type: ignore[assignment]

    # 1. Initial LoadModelEvent + stepping on default M11 preset
    assert sim_p.on_load_model(studio_core_messages.LoadModelEvent(path="")) is True
    assert handle.model is not None and handle.data is not None
    sim_p.on_post_model(studio_core_messages.PostModelEvent(model=handle.model, data=handle.data))

    for _ in range(30):
        sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
        mujoco.mj_step(handle.model, handle.data)
        sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))

    telem_msgs = [m for m in sent_to_viewer if isinstance(m, SafetyTelemetrySnapshot)]
    assert len(telem_msgs) >= 5
    latest = telem_msgs[-1]
    assert latest.machine_id == "m11"
    assert latest.nan_free is True
    assert len(latest.trace_time) >= 20

    # Deliver telemetry to ViewerPlugin and verify mirrored state
    view_p.on_telemetry(latest)
    assert view_p.selected_machine_id == "m11"
    assert view_p.telemetry.sim_time_s > 0.0

    # 2. Inject mid-cycle power loss via InjectFaultEvent and verify actuator gains zeroed
    sim_p.on_inject_fault(InjectFaultEvent(action="power_loss"))
    assert sim_p.power_loss_active is True
    assert float(handle.model.actuator_gainprm.max()) == 0.0

    # 3. Switch machine preset across all 14 Studio presets (M01..M14)
    assert len(STUDIO_PRESET_MACHINES) == 14
    for preset_id, _ in STUDIO_PRESET_MACHINES:
        sim_p.on_machine_preset(MachinePresetSnapshot(machine_id=preset_id, diaper_mode="standard_tabbed"))
        assert sim_p.machine_id == preset_id
        assert handle.model is not None and handle.data is not None
        for _ in range(5):
            sim_p.on_pre_step(studio_core_messages.PreStepEvent(model=handle.model, data=handle.data))
            mujoco.mj_step(handle.model, handle.data)
            sim_p.on_post_step(studio_core_messages.PostStepEvent(model=handle.model, data=handle.data))

    # 4. Toggle intrusion obstacle fault and verify obstacle exists in compiled model
    sim_p.on_inject_fault(InjectFaultEvent(action="toggle_intrusion"))
    assert sim_p.intrusion_obstacle is True
    assert int(mujoco.mj_name2id(handle.model, int(mujoco.mjtObj.mjOBJ_BODY), "safety_intrusion_obstacle")) >= 0

    # 5. SimHistory scrub roundtrip on ViewerPlugin
    view_p.on_sim_history(sim_history.SimHistorySnapshot(size=40, head_time=1.0, tail_time=0.0, index=0))
    view_p._scrub_history(-15)
    assert any(isinstance(m, sim_history.SimHistorySnapshot) and m.index == -15 for m in sent_to_sim)


def test_studio_viewer_plugin_build_gui_executes_in_real_headless_imgui_implot_context():
    """Execute every widget and ImPlot trace inside DiaperMachineViewerPlugin.build_gui()
    against a real MuJoCo Studio HeadlessUi Dear ImGui + ImPlot C++ context."""
    from mujoco.studio import ux
    from mujoco.studio.dear_imgui import dear_imgui as imgui
    from mujoco.studio.implot import implot
    from mujoco.studio.web import headless_ui

    ui = headless_ui.HeadlessUi("DiaperMachinesGuiTest")
    try:
        ctx = ui.get_context()
        imgui.SetCurrentContext(ctx)
        ux.set_imgui_context(ctx)
        ux.set_implot_context(ui.get_implot_context())
        implot.set_imgui_context(ctx)
        implot.set_implot_context(ui.get_implot_context())

        vp = DiaperMachineViewerPlugin()
        # Frame 1: populated telemetry traces, breakaway tripped, active SimHistory scrubber
        vp.on_telemetry(
            SafetyTelemetrySnapshot(
                machine_id="m11",
                diaper_mode="standard_tabbed",
                phantom_size="nominal_12m",
                sim_time_s=0.65,
                cycle_running=True,
                power_loss_active=False,
                intrusion_obstacle_active=True,
                leg_wiggle_active=True,
                nan_free=True,
                breakaway_tripped=True,
                breakaway_trip_force_n=12.4,
                effector_normal_n=2.1,
                peak_effector_normal_n=6.8,
                obstacle_normal_n=0.0,
                peak_obstacle_normal_n=48.2,
                bed_support_normal_n=98.1,
                pinch_force_n=0.0,
                head_clearance_mm=210.0,
                torso_clearance_mm=155.0,
                min_head_clearance_mm=205.0,
                min_torso_clearance_mm=150.0,
                trace_time=(0.0, 0.15, 0.30, 0.45, 0.60),
                trace_effector_force_n=(0.0, 1.2, 2.5, 6.8, 2.1),
                trace_obstacle_force_n=(0.0, 0.0, 18.0, 48.2, 0.0),
                trace_head_clearance_mm=(220.0, 215.0, 212.0, 205.0, 210.0),
                trace_torso_clearance_mm=(165.0, 160.0, 156.0, 150.0, 155.0),
            )
        )
        vp.on_sim_history(sim_history.SimHistorySnapshot(size=60, head_time=0.65, tail_time=0.0, index=-12))
        imgui.NewFrame()
        vp.build_gui()
        imgui.Render()
        assert int(imgui.GetFrameCount()) >= 1

        # Frame 2: power-loss active, paused cycle, waiting SimHistory, empty traces
        vp.on_telemetry(
            SafetyTelemetrySnapshot(
                machine_id="m01",
                diaper_mode="indexed_cassette",
                phantom_size="newborn_p05",
                sim_time_s=0.90,
                cycle_running=False,
                power_loss_active=True,
                intrusion_obstacle_active=False,
                leg_wiggle_active=False,
                breakaway_tripped=False,
            )
        )
        vp.on_sim_history(sim_history.SimHistorySnapshot(size=1, head_time=0.0, tail_time=0.0, index=0))
        imgui.NewFrame()
        vp.build_gui()
        imgui.Render()
        assert int(imgui.GetFrameCount()) >= 2
    finally:
        ui.close()
