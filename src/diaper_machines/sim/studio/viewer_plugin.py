"""Viewer-thread Dear ImGui + ImPlot Studio plugin for live machine presets,
fault injection, contact-force / keep-out clearance plots, and ``SimHistory``
timeline scrubbing.

Follows ``mujoco-studio`` and ``mujoco-gui`` guidelines:
- ``build_gui()`` naming (no ``draw_ui`` / ``render_ui``).
- Dear ImGui Tables API alignment (no ``Columns()`` or brittle ``SameLine()``).
- Balanced ``Begin``/``End`` and ``BeginPlot``/``EndPlot`` guarded by ``try/finally``.
- Stable semantic ``###`` IDs and theme-safe colors.
- Zero physics stepping or I/O on the viewer thread; all sim interaction via
  ``self.viewer.send_to_sim(...)``.
"""

from __future__ import annotations

from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import sim_history
from mujoco.studio.dear_imgui import dear_imgui as imgui
from mujoco.studio.implot import implot

try:
    from diaper_machines.sim.studio import messages as studio_messages
except ImportError:
    import messages as studio_messages  # type: ignore[no-redef]

try:
    from diaper_machines.closed_loop_ledger import IMPEDANCE_MACHINES
except ImportError:
    IMPEDANCE_MACHINES = ("m11", "m12", "m13", "m02", "m05", "m06", "m01", "m03")

DIAPER_MODES = ("standard_tabbed", "indexed_cassette")
PHANTOM_SIZES = ("newborn_p05", "nominal_12m", "toddler_p95")
IMPEDANCE_SUPPORTED_MACHINES = frozenset(IMPEDANCE_MACHINES)
_IMPEDANCE_LABEL_LIST = ", ".join(m.upper() for m in IMPEDANCE_MACHINES)


class DiaperMachineViewerPlugin(plugin.ViewerPlugin):
    """Interactive control, fault-injection, ImPlot telemetry, and SimHistory scrub panel."""

    # Class-level defaults survive hot-reload swaps seamlessly
    window_open: bool = True
    selected_machine_id: str = "m11"
    diaper_mode_idx: int = 0
    phantom_size_idx: int = 1
    intrusion_obstacle: bool = False
    leg_wiggle: bool = False
    cycle_running: bool = True
    impedance_mode: bool = False
    flexcomp_cloth: bool = False
    degraded_hardware: bool = False
    telemetry: studio_messages.SafetyTelemetrySnapshot = studio_messages.SafetyTelemetrySnapshot()
    history_state: sim_history.SimHistorySnapshot = sim_history.SimHistorySnapshot()

    @messages.handler
    def on_telemetry(self, snapshot: studio_messages.SafetyTelemetrySnapshot) -> None:
        self.telemetry = snapshot
        self.selected_machine_id = snapshot.machine_id
        if snapshot.diaper_mode in DIAPER_MODES:
            self.diaper_mode_idx = DIAPER_MODES.index(snapshot.diaper_mode)
        if snapshot.phantom_size in PHANTOM_SIZES:
            self.phantom_size_idx = PHANTOM_SIZES.index(snapshot.phantom_size)
        self.intrusion_obstacle = snapshot.intrusion_obstacle_active
        self.leg_wiggle = snapshot.leg_wiggle_active
        self.cycle_running = snapshot.cycle_running
        self.impedance_mode = snapshot.impedance_mode_active
        self.flexcomp_cloth = snapshot.flexcomp_cloth_active
        self.degraded_hardware = snapshot.degraded_hardware_active

    @messages.handler
    def on_sim_history(self, snapshot: sim_history.SimHistorySnapshot) -> None:
        self.history_state = snapshot

    def _send_preset(self) -> None:
        if self._viewer is None:
            return
        self.viewer.send_to_sim(
            studio_messages.MachinePresetSnapshot(
                machine_id=self.selected_machine_id,
                diaper_mode=DIAPER_MODES[self.diaper_mode_idx],
                phantom_size=PHANTOM_SIZES[self.phantom_size_idx],
                intrusion_obstacle=self.intrusion_obstacle,
                leg_wiggle=self.leg_wiggle,
                cycle_running=self.cycle_running,
                impedance_mode=self.impedance_mode,
                flexcomp_cloth=self.flexcomp_cloth,
                degraded_hardware=self.degraded_hardware,
            )
        )

    def _send_fault(self, action: str) -> None:
        if self._viewer is None:
            return
        self.viewer.send_to_sim(studio_messages.InjectFaultEvent(action=action))

    def _scrub_history(self, target_index: int) -> None:
        if self._viewer is None or self.history_state.size <= 0:
            return
        clamped = max(1 - self.history_state.size, min(0, int(target_index)))
        self.viewer.send_to_sim(sim_history.SimHistorySnapshot(index=clamped))

    def build_presets_gui(self) -> None:
        t = self.telemetry
        imgui.TextUnformatted("All 14 Non-Humanoid Machine Presets (One-Click Load)")
        bw_str = "Breakaway" if t.has_breakaway else "Force-Cap/Passive"
        imgui.TextUnformatted(
            f"Active: {t.machine_id.upper()} | {t.compiled_mass_kg:.1f} kg | "
            f"Actuators: {t.actuator_count} | {bw_str} | Yaw: {t.phantom_yaw_deg:.0f} deg"
        )
        table_flags = int(imgui.TableFlags.SizingStretchSame) | int(imgui.TableFlags.NoPadOuterX)
        for g_idx, (group_label, group_items) in enumerate(studio_messages.STUDIO_PRESET_GROUPS):
            imgui.TextUnformatted(group_label)
            if imgui.BeginTable(f"##preset_grid_{g_idx}", 2, table_flags):
                try:
                    for idx, (mid, label) in enumerate(group_items):
                        if idx % 2 == 0:
                            imgui.TableNextRow()
                        imgui.TableNextColumn()
                        prefix = "* " if mid == self.selected_machine_id else ""
                        if imgui.Button(f"{prefix}{label}###Preset_{mid}", imgui.Vec2(-1.0, 0.0)):
                            self.selected_machine_id = mid
                            self._send_preset()
                finally:
                    imgui.EndTable()

        form_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##config_form", 2, form_flags):
            try:
                imgui.TableSetupColumn("Label", int(imgui.TableColumnFlags.WidthFixed))
                imgui.TableSetupColumn("Control", int(imgui.TableColumnFlags.WidthStretch), 1.0)

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Diaper Mode:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1.0)
                changed_m, new_m = imgui.Combo("##diaper_mode", self.diaper_mode_idx, list(DIAPER_MODES))
                if changed_m:
                    self.diaper_mode_idx = int(new_m)
                    self._send_preset()

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Phantom Size:")
                imgui.TableNextColumn()
                imgui.SetNextItemWidth(-1.0)
                changed_p, new_p = imgui.Combo("##phantom_size", self.phantom_size_idx, list(PHANTOM_SIZES))
                if changed_p:
                    self.phantom_size_idx = int(new_p)
                    self._send_preset()
            finally:
                imgui.EndTable()

    def build_fault_injection_gui(self) -> None:
        t = self.telemetry
        imgui.TextUnformatted("Live Fault Injection & Cycle Controls")
        flags = int(imgui.TableFlags.SizingStretchSame) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##fault_buttons", 2, flags):
            try:
                imgui.TableNextRow()
                imgui.TableNextColumn()
                pl_label = "Power Cut ACTIVE###PowerLossBtn" if t.power_loss_active else "Cut Motor Power###PowerLossBtn"
                if imgui.Button(pl_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("power_loss")
                imgui.SetItemTooltip("Zeroes actuator gains & biases mid-stroke\nto verify passive retraction away from phantom.")

                imgui.TableNextColumn()
                obs_label = "Remove Obstacle###IntrusionBtn" if t.intrusion_obstacle_active else "Inject Intrusion###IntrusionBtn"
                if imgui.Button(obs_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("toggle_intrusion")
                imgui.SetItemTooltip("Places a non-masked rigid obstacle in the\nstroke path to test magnetic breakaway / force cap.")

                imgui.TableNextRow()
                imgui.TableNextColumn()
                wig_label = "Stop Leg Wiggle###WiggleBtn" if t.leg_wiggle_active else "Leg-Wiggle Disturb###WiggleBtn"
                if imgui.Button(wig_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("toggle_leg_wiggle")

                imgui.TableNextColumn()
                cyc_label = "Pause Cycle###CycleToggleBtn" if t.cycle_running else "Resume Cycle###CycleToggleBtn"
                if imgui.Button(cyc_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("toggle_cycle")

                can_impedance = t.machine_id in IMPEDANCE_SUPPORTED_MACHINES
                can_stuck_blower = t.machine_id == "m12"

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.BeginDisabled(not can_impedance)
                try:
                    imp_label = "Impedance Yield: ON###ImpedanceBtn" if t.impedance_mode_active else "Impedance Yield: OFF###ImpedanceBtn"
                    if imgui.Button(imp_label, imgui.Vec2(-1.0, 0.0)):
                        self._send_fault("toggle_impedance")
                finally:
                    imgui.EndDisabled()
                imgui.SetItemTooltip(
                    f"Software virtual damping + admittance yield (> 1.5 N).\n"
                    f"Supported on automated bench-pack machines ({_IMPEDANCE_LABEL_LIST})."
                )

                imgui.TableNextColumn()
                flx_label = "FlexComp Cloth: ON###FlexCompBtn" if t.flexcomp_cloth_active else "FlexComp Cloth: OFF###FlexCompBtn"
                if imgui.Button(flx_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("toggle_flexcomp")
                imgui.SetItemTooltip("Toggles MuJoCo 4.1.0 deformable <flexcomp>\n2D cloth diaper pad (discrete integrator).")

                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.BeginDisabled(not can_stuck_blower)
                try:
                    sb_label = "Stuck Blower ACTIVE###StuckBlowerBtn" if t.stuck_blower_active else "Stuck Blower (M12)###StuckBlowerBtn"
                    if imgui.Button(sb_label, imgui.Vec2(-1.0, 0.0)):
                        self._send_fault("stuck_blower")
                finally:
                    imgui.EndDisabled()
                imgui.SetItemTooltip("M12 only: commands blower 100% ON continuously to verify\nmechanical 4.5 kPa relief valve clamps pressure < 5 kPa.")

                imgui.TableNextColumn()
                imgui.BeginDisabled(not can_impedance)
                try:
                    ms_label = "Motor Stall ACTIVE###MotorStallBtn" if t.motor_stall_active else "Inject Motor Stall###MotorStallBtn"
                    if imgui.Button(ms_label, imgui.Vec2(-1.0, 0.0)):
                        self._send_fault("motor_stall")
                finally:
                    imgui.EndDisabled()
                imgui.SetItemTooltip(
                    f"Automated bench-pack machines ({_IMPEDANCE_LABEL_LIST}): frozen-firmware\n"
                    "saturated drive jam (verifies hardware current ceiling + magnetic breakaway)."
                )

                imgui.TableNextRow()
                imgui.TableNextColumn()
                deg_label = "Degraded HW: ON (-20%/2x)###DegradedHwBtn" if t.degraded_hardware_active else "Degraded HW: OFF###DegradedHwBtn"
                if imgui.Button(deg_label, imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("toggle_degraded_hardware")
                imgui.SetItemTooltip("Relaxes return springs -20%, doubles joint damping/friction,\nand adds +25% moving-stage mass in memory (non-mutating).")

                imgui.TableNextColumn()
                if imgui.Button("Clear Faults & Reset###ResetSceneBtn", imgui.Vec2(-1.0, 0.0)):
                    self._send_fault("clear_faults_reset")

                imgui.TableNextRow()
                imgui.TableNextColumn()
                bw_text = (
                    f"Breakaway TRIPPED ({t.breakaway_trip_force_n:.1f} N)"
                    if t.breakaway_tripped
                    else "Breakaway Seated"
                )
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted(bw_text)
                imgui.TableNextColumn()
                imgui.AlignTextToFramePadding()
                imgui.TextUnformatted("Wear Mode ACTIVE" if t.degraded_hardware_active else "Nominal Hardware")
            finally:
                imgui.EndTable()

    def build_telemetry_plots_gui(self) -> None:
        t = self.telemetry
        imgui.TextUnformatted(
            f"t = {t.sim_time_s:.2f} s | NaN-Free: {t.nan_free} | "
            f"Effector: {t.effector_normal_n:.1f} N (peak {t.peak_effector_normal_n:.1f} N) | "
            f"Obs: {t.obstacle_normal_n:.1f} N"
        )
        imgui.TextUnformatted(
            f"Bed Support: {t.bed_support_normal_n:.1f} N | Pinch: {t.pinch_force_n:.1f} N | "
            f"Min Keep-Out Head/Torso: {t.min_head_clearance_mm:.1f} / {t.min_torso_clearance_mm:.1f} mm"
        )
        relief_str = "VENTING" if t.relief_valve_vented else "Sealed"
        imgui.TextUnformatted(
            f"Bladder Manometer: {t.bladder_pressure_kpa:.2f} kPa (peak {t.peak_bladder_pressure_kpa:.2f} < 5.0, {relief_str}) | "
            f"Impedance Yield: {t.impedance_yield_mm:.1f} mm (max {t.max_impedance_yield_mm:.1f} mm)"
        )

        xs = list(t.trace_time)
        if len(xs) >= 2:
            if implot.BeginPlot("Contact Forces (N)###ContactForcePlot", imgui.Vec2(-1.0, 145.0)):
                try:
                    implot.SetupAxes("Time (s)", "Force (N)")
                    implot.PlotLine("Effector->Phantom", xs, list(t.trace_effector_force_n))
                    implot.PlotLine("Effector->Obstacle", xs, list(t.trace_obstacle_force_n))
                finally:
                    implot.EndPlot()

            if implot.BeginPlot("Keep-Out Clearances (mm)###KeepOutPlot", imgui.Vec2(-1.0, 145.0)):
                try:
                    implot.SetupAxes("Time (s)", "Clearance (mm)")
                    implot.PlotLine("Head Clearance", xs, list(t.trace_head_clearance_mm))
                    implot.PlotLine("Torso Clearance", xs, list(t.trace_torso_clearance_mm))
                finally:
                    implot.EndPlot()

            if len(t.trace_bladder_kpa) == len(xs) and len(t.trace_impedance_yield_mm) == len(xs):
                if implot.BeginPlot("Manometer (<5 kPa) & Impedance Yield (mm)###ManometerImpedancePlot", imgui.Vec2(-1.0, 145.0)):
                    try:
                        implot.SetupAxes("Time (s)", "kPa / mm")
                        implot.PlotLine("Bladder Pressure (kPa)", xs, list(t.trace_bladder_kpa))
                        implot.PlotLine("Impedance Yield (mm)", xs, list(t.trace_impedance_yield_mm))
                    finally:
                        implot.EndPlot()

    def build_sim_history_gui(self) -> None:
        h = self.history_state
        imgui.TextUnformatted(f"SimHistory Scrub & Replay ({h.size} frames)")
        if h.size <= 1:
            imgui.TextUnformatted("Waiting for SimHistory frames...")
            return
        min_idx = 1 - h.size
        imgui.SetNextItemWidth(-1.0)
        changed, new_idx = imgui.SliderInt("##sim_history_scrub", int(h.index), min_idx, 0)
        if changed:
            self._scrub_history(int(new_idx))
        flags = int(imgui.TableFlags.SizingStretchSame) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##history_btns", 3, flags):
            try:
                imgui.TableNextRow()
                imgui.TableNextColumn()
                if imgui.Button("Rewind###HistRewindBtn", imgui.Vec2(-1.0, 0.0)):
                    self._scrub_history(min_idx)
                imgui.TableNextColumn()
                if imgui.Button("-10 Frames###HistBackBtn", imgui.Vec2(-1.0, 0.0)):
                    self._scrub_history(h.index - 10)
                imgui.TableNextColumn()
                if imgui.Button("Jump Live###HistLiveBtn", imgui.Vec2(-1.0, 0.0)):
                    self._scrub_history(0)
            finally:
                imgui.EndTable()

    def build_gui(self) -> None:
        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            "Non-Humanoid Safety & Fault Lab###DiaperMachineSafetyLab",
            self.window_open,
        )
        try:
            if not expanded:
                return
            imgui.TextUnformatted("SIMULATION ONLY -- NOT AUTHORIZED FOR PHYSICAL OR INFANT USE")
            imgui.Separator()
            self.build_presets_gui()
            imgui.Separator()
            self.build_fault_injection_gui()
            imgui.Separator()
            self.build_telemetry_plots_gui()
            imgui.Separator()
            self.build_sim_history_gui()
        finally:
            imgui.End()

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> bool:
        del event
        self.build_gui()
        return False
