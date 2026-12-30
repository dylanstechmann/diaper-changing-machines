"""Shared decoupled Snapshot & Event message contract between ``sim_plugin.py``
and ``viewer_plugin.py`` for the MuJoCo Studio sidecar workspace.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``).
"""

from __future__ import annotations

import dataclasses

from mujoco.studio import messages

STUDIO_PRESET_GROUPS: tuple[tuple[str, tuple[tuple[str, str], ...]], ...] = (
    (
        "Clean-Sheet Non-Humanoid (M11-M14)",
        (
            ("m11", "M11 Under-Bed Shuttle"),
            ("m12", "M12 Pneumatic Parallel"),
            ("m13", "M13 2-DOF Orbital C-Arm"),
            ("m14", "M14 Mechanical Cradle"),
        ),
    ),
    (
        "Home & Portable (M02/M05/M06/M08/M09)",
        (
            ("m02", "M02 ChangePod"),
            ("m05", "M05 WallMount FoldAway"),
            ("m06", "M06 TravelSuitcase"),
            ("m08", "M08 Mechanical Table"),
            ("m09", "M09 NeoPod Continuum"),
        ),
    ),
    (
        "Stationary & Commercial (M01/M03/M04/M07/M10)",
        (
            ("m01", "M01 3-DOF Gantry"),
            ("m03", "M03 RoboNanny Bench"),
            ("m04", "M04 Geneva Carousel"),
            ("m07", "M07 MultiBay Station"),
            ("m10", "M10 Conveyor Tunnel"),
        ),
    ),
)

STUDIO_PRESET_MACHINES: tuple[tuple[str, str], ...] = tuple(
    item for _, group_items in STUDIO_PRESET_GROUPS for item in group_items
)


@dataclasses.dataclass(frozen=True)
class MachinePresetSnapshot(messages.Snapshot):
    """UI -> sim: latest-wins machine preset and scene configuration."""

    machine_id: str = "m11"
    diaper_mode: str = "standard_tabbed"
    phantom_size: str = "nominal_12m"
    intrusion_obstacle: bool = False
    leg_wiggle: bool = False
    cycle_running: bool = True
    impedance_mode: bool = False
    flexcomp_cloth: bool = False
    degraded_hardware: bool = False


@dataclasses.dataclass(frozen=True)
class InjectFaultEvent(messages.Event):
    """UI -> sim: lossless discrete fault-injection or lifecycle control command.

    Valid ``action`` values:
    - ``"power_loss"``: zero all active actuator gains & biases immediately.
    - ``"toggle_intrusion"``: spawn/remove physical intrusion obstacle & reload.
    - ``"toggle_leg_wiggle"``: enable/disable synthetic phantom hip/knee disturbances.
    - ``"toggle_cycle"``: pause/resume automated cycle motion controller.
    - ``"toggle_impedance"``: enable/disable software contact-force admittance yield layer.
    - ``"toggle_flexcomp"``: enable/disable MuJoCo 4.1.0 ``<flexcomp>`` cloth pad & reload.
    - ``"stuck_blower"``: toggle M12 100% stuck-ON blower fault against 4.5 kPa relief valve.
    - ``"motor_stall"``: toggle frozen-firmware mechanical stall jam (hardware fail-safes armed).
    - ``"toggle_degraded_hardware"``: toggle -20% spring stiffness, 2x damping/friction, +25% moving mass wear model.
    - ``"clear_faults_reset"``: restore actuator power, remove obstacles/faults, and reset pose.
    """

    action: str = "clear_faults_reset"


@dataclasses.dataclass(frozen=True)
class SafetyTelemetrySnapshot(messages.Snapshot):
    """sim -> UI: latest-wins live safety telemetry and rolling ImPlot traces."""

    machine_id: str = "m11"
    diaper_mode: str = "standard_tabbed"
    phantom_size: str = "nominal_12m"
    compiled_mass_kg: float = 0.0
    actuator_count: int = 0
    has_breakaway: bool = False
    phantom_yaw_deg: float = 0.0
    sim_time_s: float = 0.0
    cycle_running: bool = True
    power_loss_active: bool = False
    intrusion_obstacle_active: bool = False
    leg_wiggle_active: bool = False
    impedance_mode_active: bool = False
    flexcomp_cloth_active: bool = False
    stuck_blower_active: bool = False
    motor_stall_active: bool = False
    degraded_hardware_active: bool = False
    nan_free: bool = True
    breakaway_tripped: bool = False
    breakaway_trip_force_n: float = 0.0
    effector_normal_n: float = 0.0
    peak_effector_normal_n: float = 0.0
    obstacle_normal_n: float = 0.0
    peak_obstacle_normal_n: float = 0.0
    bed_support_normal_n: float = 0.0
    pinch_force_n: float = 0.0
    bladder_pressure_kpa: float = 0.0
    peak_bladder_pressure_kpa: float = 0.0
    relief_valve_vented: bool = False
    impedance_yield_mm: float = 0.0
    max_impedance_yield_mm: float = 0.0
    head_clearance_mm: float = 500.0
    torso_clearance_mm: float = 500.0
    min_head_clearance_mm: float = 500.0
    min_torso_clearance_mm: float = 500.0
    trace_time: tuple[float, ...] = ()
    trace_effector_force_n: tuple[float, ...] = ()
    trace_obstacle_force_n: tuple[float, ...] = ()
    trace_head_clearance_mm: tuple[float, ...] = ()
    trace_torso_clearance_mm: tuple[float, ...] = ()
    trace_bladder_kpa: tuple[float, ...] = ()
    trace_impedance_yield_mm: tuple[float, ...] = ()
