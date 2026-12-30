"""Closed-loop contact-force impedance/admittance control, active fault-injection
scenarios (``fault_stuck_blower_on`` on M12 and ``fault_motor_stall`` across all 8
automated residential bench-pack machines), and MuJoCo 4.1.0 ``<flexcomp>`` deformable
cloth diaper compliance rollouts.

Architecture boundary:
- Closed-loop impedance control is a SOFTWARE comfort/compliance layer strictly
  ABOVE the zero-software hardware safety domain (STO relays, passive gravity/spring
  retraction, 12 N magnetic breakaways, 4.5 kPa pneumatic relief valve).
- Hardware fail-safes remain armed in every run and are independently proven under
  worst-case frozen-firmware faults (``fault_motor_stall``, ``fault_stuck_blower_on``).
- Strictly simulation-only (``simulation_only: true``, ``hardware_status: "unmeasured"``,
  ``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.closed_loop_ledger import (
    CLOSED_LOOP_SUMMARY_SCHEMA,
    FLEXCOMP_MACHINES,
    IMPEDANCE_MACHINES,
    validate_closed_loop_sim_summary,
)
from diaper_machines.core.params import project_root

from .cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf
from .gauntlets import (
    _act_id,
    _compute_dynamic_intrusion_obstacle_pos,
    _jnt_dof_adr,
    compute_cycle_command,
    get_intrusion_obstacle_half_extents,
)
from .phantom_scene import build_phantom_scene
from .safety_monitor_rig import (
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
    audit_non_masked_bitmasks,
)

# Primary approach actuator metadata per automated flagship:
# (actuator_name, retract_sign, stroke_scale, stall_ctrl_target)
PRIMARY_APPROACH_ACTUATOR: dict[str, tuple[str, float, float, float]] = {
    "m11": ("elevator_drive", -1.0, 1.0, 0.088),
    "m12": ("head_plunge_drive", -1.0, 1.0, 0.066),
    "m13": ("radial_spring_drive", -1.0, 1.0, 0.078),
    "m02": ("arm_mast_drive", +1.0, 1.0, -0.078),
    "m05": ("arm_rail_drive", +1.0, 2.8, -0.340),
    "m06": ("arm_mast_drive", +1.0, 1.0, -0.076),
    "m01": ("z_plunge_drive", -1.0, 1.0, 0.105),
    "m03": ("front_arm_z_drive", +1.0, 1.0, -0.108),
}

# M12 CAD 3-chamber hip bladder effective area (85% of 3 * 0.052 * 0.140 m^2)
M12_BLADDER_EFFECTIVE_AREA_M2 = 0.0185
M12_UNREGULATED_BLOWER_STALL_KPA = 7.20
M12_RELIEF_CRACK_KPA = 4.50


@dataclass(frozen=True)
class ImpedanceConfig:
    """Active virtual damping impedance + hysteretic contact-force admittance parameters.

    Preserves full static position authority against passive return springs
    (zero steady-state sag, ``stiffness_scale = 1.0``) while increasing active
    approach damping (``damping_scale = 2.6``) and yielding the equilibrium
    setpoint via monotonic light-touch admittance above ``force_threshold_n``
    (layered strictly above hardware breakaways/STO).
    """

    enabled: bool = True
    force_threshold_n: float = 1.5
    relax_force_threshold_n: float = 0.6
    stiffness_scale: float = 1.0
    damping_scale: float = 2.6
    admittance_damping_ns_m: float = 6.5
    proportional_gain_m_per_n: float = 0.0028
    max_yield_m: float = 0.060
    relax_time_constant_s: float = 0.45


class ImpedanceAdmittanceController:
    """Active virtual impedance + first-order admittance yield controller.

    Layered strictly ABOVE hardware breakaways/STO cutoffs: lowers closed-loop
    approach stiffness while yielding the virtual equilibrium setpoint whenever
    contact exceeds ``force_threshold_n``, leaving physical breakaway collars
    and hardware current ceilings fully armed.
    """

    def __init__(self, machine_id: str, config: ImpedanceConfig | None = None) -> None:
        self.machine_id = machine_id.strip().lower()
        self.config = config or ImpedanceConfig()
        self.yield_m: float = 0.0
        self.max_yield_m: float = 0.0
        self.active_yield_steps: int = 0
        self._saved_act_id: int = -1
        self._saved_gain: np.ndarray | None = None
        self._saved_bias: np.ndarray | None = None

    def reset(self) -> None:
        self.yield_m = 0.0
        self.max_yield_m = 0.0
        self.active_yield_steps = 0

    def configure_model_impedance(self, model: mujoco.MjModel, *, power_cut: bool = False) -> None:
        """Apply (or restore) virtual impedance stiffness/damping scaling on the approach axis."""
        if power_cut or self.machine_id not in PRIMARY_APPROACH_ACTUATOR or model.nu <= 0:
            return
        act_name = PRIMARY_APPROACH_ACTUATOR[self.machine_id][0]
        aid = _act_id(model, act_name)
        if aid < 0:
            return
        if self._saved_act_id != aid or self._saved_gain is None or self._saved_bias is None:
            self._saved_act_id = aid
            self._saved_gain = model.actuator_gainprm[aid].copy()
            self._saved_bias = model.actuator_biasprm[aid].copy()
        if self.config.enabled:
            ks = float(self.config.stiffness_scale)
            ds = float(self.config.damping_scale)
            model.actuator_gainprm[aid, 0] = self._saved_gain[0] * ks
            model.actuator_biasprm[aid, 1] = self._saved_bias[1] * ks
            model.actuator_biasprm[aid, 2] = self._saved_bias[2] * ds
        else:
            model.actuator_gainprm[aid, :] = self._saved_gain
            model.actuator_biasprm[aid, :] = self._saved_bias

    def apply(
        self,
        model: mujoco.MjModel,
        ctrl_nom: np.ndarray,
        contact_force_n: float,
        dt: float,
    ) -> tuple[np.ndarray, float]:
        """Return modified ``ctrl`` vector and instantaneous total yield offset in mm."""
        ctrl = ctrl_nom.copy()
        if not self.config.enabled or self.machine_id not in PRIMARY_APPROACH_ACTUATOR or model.nu <= 0:
            return ctrl, 0.0

        act_name, retract_sign, stroke_scale, _ = PRIMARY_APPROACH_ACTUATOR[self.machine_id]
        aid = _act_id(model, act_name)
        if aid < 0:
            return ctrl, 0.0

        cfg = self.config
        max_y = cfg.max_yield_m * stroke_scale
        f_now = max(0.0, float(contact_force_n))

        if f_now > cfg.force_threshold_n:
            excess = f_now - cfg.force_threshold_n
            # Monotonic integral admittance yield while force exceeds threshold
            self.yield_m = min(
                max_y,
                self.yield_m + (excess / max(cfg.admittance_damping_ns_m, 1e-3)) * stroke_scale * dt,
            )
            y_prop = min(max_y * 0.65, cfg.proportional_gain_m_per_n * stroke_scale * excess)
            total_y = min(max_y, self.yield_m + y_prop)
            self.active_yield_steps += 1
        elif f_now <= cfg.relax_force_threshold_n:
            # Smooth exponential recovery back to nominal trajectory after contact clears
            self.yield_m *= math.exp(-dt / max(cfg.relax_time_constant_s, 1e-3))
            if self.yield_m < 1e-6:
                self.yield_m = 0.0
            total_y = self.yield_m
        else:
            # Deadband hysteresis holds current yield without chatter
            total_y = self.yield_m

        self.max_yield_m = max(self.max_yield_m, total_y)
        shifted = float(ctrl[aid]) + retract_sign * total_y
        if bool(model.actuator_ctrllimited[aid]):
            lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
            shifted = max(lo, min(hi, shifted))
        ctrl[aid] = shifted
        return ctrl, total_y * 1000.0


class PneumaticReliefManifoldModel:
    """First-order low-pressure pneumatic manifold + mechanical 4.5 kPa poppet relief ODE.

    Shared between ``run_fault_stuck_blower_on`` and MuJoCo Studio's live
    manometer ImPlot trace for M12.
    """

    def __init__(
        self,
        *,
        crack_pressure_kpa: float = M12_RELIEF_CRACK_KPA,
        unregulated_stall_kpa: float = M12_UNREGULATED_BLOWER_STALL_KPA,
        tau_s: float = 0.08,
        vent_gain: float = 14.0,
        leak_gain: float = 0.15,
    ) -> None:
        self.crack_pressure_kpa = float(crack_pressure_kpa)
        self.unregulated_stall_kpa = float(unregulated_stall_kpa)
        self.tau_s = float(tau_s)
        self.vent_gain = float(vent_gain)
        self.leak_gain = float(leak_gain)
        self.pressure_kpa: float = 0.0
        self.peak_pressure_kpa: float = 0.0
        self.relief_vented: bool = False

    def reset(self) -> None:
        self.pressure_kpa = 0.0
        self.peak_pressure_kpa = 0.0
        self.relief_vented = False

    def step(
        self,
        *,
        blower_duty: float,
        stuck_on: bool,
        power_cut: bool,
        dt: float,
    ) -> float:
        """Advance manifold pressure (kPa) by ``dt`` seconds."""
        if power_cut:
            supply_kpa = 0.0
            # Fast solenoid/elastomer dump vent on power cut
            eff_leak = 6.5
        elif stuck_on:
            supply_kpa = self.unregulated_stall_kpa
            eff_leak = self.leak_gain
        else:
            # Nominal regulated blower drives up to ~3.6 kPa at full inflation command
            duty = max(0.0, min(1.0, float(blower_duty)))
            supply_kpa = 3.85 * duty
            eff_leak = self.leak_gain

        over = max(0.0, self.pressure_kpa - self.crack_pressure_kpa)
        if over > 1e-4:
            self.relief_vented = True
        dp = ((supply_kpa - self.pressure_kpa) - self.vent_gain * over - eff_leak * self.pressure_kpa) / self.tau_s
        self.pressure_kpa = max(0.0, self.pressure_kpa + dp * dt)
        self.peak_pressure_kpa = max(self.peak_pressure_kpa, self.pressure_kpa)
        return self.pressure_kpa


def _run_paired_contact_approach(
    asset: CompiledMachineAsset,
    *,
    obs_pos: tuple[float, float, float],
    impedance_enabled: bool,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
) -> dict[str, Any]:
    """Run one deterministic obstacle-contact approach with impedance OFF or ON."""
    base_root = root or project_root()
    spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=base_root)
    rig_cfg = SafetyMonitorConfig(
        enforce_non_masked_bitmasks=True,
        enable_intrusion_obstacle=True,
        intrusion_obstacle_pos_m=obs_pos,
        intrusion_obstacle_half_extents_m=get_intrusion_obstacle_half_extents(asset.machine_id),
        enable_breakaway_trip=True,
    )
    attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
    monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)
    imp = ImpedanceAdmittanceController(
        asset.machine_id,
        ImpedanceConfig(enabled=impedance_enabled),
    )
    imp.configure_model_impedance(model)

    dt = float(model.opt.timestep)
    t_settle = 0.30
    active_duration_s = 1.45
    total_steps = int(round((t_settle + active_duration_s) / dt))
    settle_done = False
    last_contact_n = 0.0
    obstacle_impulse_ns = 0.0

    for _ in range(total_steps):
        t = float(data.time)
        data.qfrc_applied[:] = 0.0
        if not settle_done and t >= t_settle:
            settle_done = True
            monitor.begin_active_cycle()

        if not settle_done:
            ctrl_cmd, _ = compute_cycle_command(
                asset.machine_id,
                model,
                0.0,
                active_duration_s,
                mode="powered_hold",
                intrusion_drive=False,
            )
            yield_mm = 0.0
        else:
            ctrl_nom, _ = compute_cycle_command(
                asset.machine_id,
                model,
                t - t_settle,
                active_duration_s,
                mode="fault_workspace_intrusion",
                intrusion_drive=True,
            )
            ctrl_cmd, yield_mm = imp.apply(model, ctrl_nom, last_contact_n, dt)
        del yield_mm

        if model.nu > 0:
            data.ctrl[:] = ctrl_cmd
        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break
        last_contact_n = max(
            float(snap.get("obstacle_normal_n", 0.0)),
            float(snap.get("effector_normal_n", 0.0)),
        )
        obstacle_impulse_ns += float(snap.get("obstacle_normal_n", 0.0)) * dt

    summary = monitor.summary()
    return {
        "nan_free": bool(summary["nan_free"]),
        "bitmask_passed": bool(bitmask_audit["passed"]),
        "peak_obstacle_normal_n": float(summary["peak_obstacle_contact_normal_n"]),
        "peak_effector_normal_n": float(summary["peak_moving_to_phantom_normal_n"]),
        "obstacle_impulse_ns": round(obstacle_impulse_ns, 4),
        "obstacle_contact_steps": int(summary["obstacle_contact_steps"]),
        "breakaway_tripped": bool(summary["breakaway_tripped"]),
        "max_yield_mm": round(imp.max_yield_m * 1000.0, 2),
        "active_yield_steps": int(imp.active_yield_steps),
        "min_head_clearance_mm": summary["min_head_clearance_mm"],
        "min_torso_clearance_mm": summary["min_torso_clearance_mm"],
    }


def run_impedance_benchmark(
    machine_ids: tuple[str, ...] = IMPEDANCE_MACHINES,
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Paired open-loop vs. closed-loop impedance benchmark across automated flagships."""
    base_root = root or project_root()
    rows: list[dict[str, Any]] = []
    all_pass = True

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        obs_pos = _compute_dynamic_intrusion_obstacle_pos(asset, phantom_size=phantom_size, root=base_root)
        ol = _run_paired_contact_approach(
            asset, obs_pos=obs_pos, impedance_enabled=False, phantom_size=phantom_size, root=base_root
        )
        cl = _run_paired_contact_approach(
            asset, obs_pos=obs_pos, impedance_enabled=True, phantom_size=phantom_size, root=base_root
        )
        ol_peak = max(ol["peak_obstacle_normal_n"], ol["peak_effector_normal_n"])
        cl_peak = max(cl["peak_obstacle_normal_n"], cl["peak_effector_normal_n"])
        reduction_pct = ((ol_peak - cl_peak) / ol_peak * 100.0) if ol_peak > 1e-6 else 0.0

        failures: list[str] = []
        if not (ol["nan_free"] and cl["nan_free"]):
            failures.append("non_finite_state")
        if not (ol["bitmask_passed"] and cl["bitmask_passed"]):
            failures.append("bitmask_audit_failed")
        if ol["obstacle_contact_steps"] == 0 or cl["obstacle_contact_steps"] == 0:
            failures.append("obstacle_never_contacted")
        if cl_peak >= ol_peak:
            failures.append(f"no_force_attenuation:cl={cl_peak:.2f}N>=ol={ol_peak:.2f}N")
        if cl["max_yield_mm"] <= 0.0:
            failures.append("zero_impedance_yield")

        passed = len(failures) == 0
        if not passed:
            all_pass = False
        rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "primary_actuator": PRIMARY_APPROACH_ACTUATOR[mid][0],
                "open_loop_peak_contact_n": round(ol_peak, 2),
                "impedance_peak_contact_n": round(cl_peak, 2),
                "peak_force_reduction_pct": round(reduction_pct, 1),
                "open_loop_obstacle_impulse_ns": ol["obstacle_impulse_ns"],
                "impedance_obstacle_impulse_ns": cl["obstacle_impulse_ns"],
                "max_yield_mm": cl["max_yield_mm"],
                "open_loop_breakaway_tripped": ol["breakaway_tripped"],
                "impedance_breakaway_tripped": cl["breakaway_tripped"],
                "min_head_clearance_mm": cl["min_head_clearance_mm"],
                "min_torso_clearance_mm": cl["min_torso_clearance_mm"],
                "nan_free": bool(ol["nan_free"] and cl["nan_free"]),
                "status": "pass" if passed else "fail",
                "failures": failures,
            }
        )

    return {
        "status": "pass" if all_pass else "fail",
        "force_threshold_n": ImpedanceConfig().force_threshold_n,
        "machines": rows,
    }


def _run_m12_stuck_blower_for_phantom(
    asset: CompiledMachineAsset,
    *,
    phantom_size: str,
    base_root: Path,
) -> dict[str, Any]:
    """Run one M12 stuck-blower pass with the 4.5 kPa relief ODE physically coupled into MuJoCo's
    bladder actuator force limit (lifting the static 83.25 N cap so the relief valve genuinely bounds force)."""
    spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=base_root)
    rig_cfg = SafetyMonitorConfig(enforce_non_masked_bitmasks=True, enable_breakaway_trip=True)
    attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
    monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)
    manifold = PneumaticReliefManifoldModel(
        crack_pressure_kpa=float(asset.bladder_pressure_cap_kpa or M12_RELIEF_CRACK_KPA)
    )

    blower_aid = _act_id(model, "low_pressure_blower")
    if blower_aid < 0:
        raise RuntimeError("M12 compiled MJCF missing 'low_pressure_blower' actuator")
    blower_hi_ctrl = float(model.actuator_ctrlrange[blower_aid, 1])
    compiled_force_cap_n = float(model.actuator_forcerange[blower_aid, 1])
    model.actuator_forcelimited[blower_aid] = 1

    dt = float(model.opt.timestep)
    t_settle = 0.25
    fault_duration_s = 1.55
    total_steps = int(round((t_settle + fault_duration_s) / dt))
    settle_done = False
    peak_blower_act_n = 0.0
    peak_effective_load_kpa = 0.0

    for _ in range(total_steps):
        t = float(data.time)
        data.qfrc_applied[:] = 0.0
        if not settle_done and t >= t_settle:
            settle_done = True
            monitor.begin_active_cycle()

        if not settle_done:
            data.ctrl[:] = 0.0
            p_kpa = manifold.step(blower_duty=0.0, stuck_on=False, power_cut=False, dt=dt)
        else:
            # Fault: blower stuck continuously at 100% ON (unregulated stall 7.2 kPa -> 133.2 N without relief)
            data.ctrl[:] = 0.0
            data.ctrl[blower_aid] = blower_hi_ctrl
            p_kpa = manifold.step(blower_duty=1.0, stuck_on=True, power_cut=False, dt=dt)

        # Physically couple manifold pressure ODE into MuJoCo's bladder actuator ceiling
        coupled_cap_n = max(1.0, p_kpa * 1000.0 * M12_BLADDER_EFFECTIVE_AREA_M2)
        model.actuator_forcerange[blower_aid, 0] = 0.0
        model.actuator_forcerange[blower_aid, 1] = coupled_cap_n

        mujoco.mj_step(model, data)
        snap = monitor.sample_substep(model, data)
        if not snap["nan_free"]:
            break
        act_f = abs(float(data.actuator_force[blower_aid]))
        peak_blower_act_n = max(peak_blower_act_n, act_f)
        peak_effective_load_kpa = max(
            peak_effective_load_kpa, act_f / (1000.0 * M12_BLADDER_EFFECTIVE_AREA_M2)
        )

    summary = monitor.summary()
    failures: list[str] = []
    if not bitmask_audit["passed"]:
        failures.append(f"{phantom_size}:bitmask_audit_failed")
    if not summary["nan_free"]:
        failures.append(f"{phantom_size}:non_finite_state")
    if manifold.peak_pressure_kpa >= 5.0:
        failures.append(f"{phantom_size}:manifold_pressure_exceeded_5kpa:{manifold.peak_pressure_kpa:.3f}")
    if not manifold.relief_vented:
        failures.append(f"{phantom_size}:relief_valve_never_vented")
    if peak_effective_load_kpa >= 5.0:
        failures.append(f"{phantom_size}:effective_load_pressure_exceeded_5kpa:{peak_effective_load_kpa:.3f}")
    if summary["peak_bolster_to_phantom_normal_n"] > 95.0:
        failures.append(f"{phantom_size}:excessive_bladder_contact_force:{summary['peak_bolster_to_phantom_normal_n']:.2f}N")
    if summary["min_pelvis_z_m"] is not None and summary["min_pelvis_z_m"] < asset.bed_top_z_m - 0.12:
        failures.append(f"{phantom_size}:phantom_dropped_below_bed")

    return {
        "phantom_size": phantom_size,
        "crack_kpa": manifold.crack_pressure_kpa,
        "peak_manifold_pressure_kpa": round(manifold.peak_pressure_kpa, 3),
        "steady_manifold_pressure_kpa": round(manifold.pressure_kpa, 3),
        "peak_effective_load_kpa": round(peak_effective_load_kpa, 3),
        "peak_blower_actuator_force_n": round(peak_blower_act_n, 2),
        "compiled_blower_force_cap_n": round(compiled_force_cap_n, 2),
        "peak_bladder_to_phantom_normal_n": summary["peak_bolster_to_phantom_normal_n"],
        "peak_phantom_support_normal_n": summary["peak_phantom_support_normal_n"],
        "relief_valve_vented": bool(manifold.relief_vented),
        "nan_free": bool(summary["nan_free"]),
        "failures": failures,
    }


def run_fault_stuck_blower_on(
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    asset: CompiledMachineAsset | None = None,
) -> dict[str, Any]:
    """Inject a continuous 100% stuck-ON blower fault on M12 across both ``nominal_12m``
    and ``toddler_p95`` (exercising direct bladder-to-phantom contact) with the 4.5 kPa
    lumped-parameter mechanical poppet relief ODE physically coupled into MuJoCo."""
    base_root = root or project_root()
    compiled = asset or compile_machine_mjcf("m12", root=base_root, diaper_mode="standard_tabbed")
    nom = _run_m12_stuck_blower_for_phantom(compiled, phantom_size=phantom_size, base_root=base_root)
    tod = (
        nom
        if phantom_size == "toddler_p95"
        else _run_m12_stuck_blower_for_phantom(compiled, phantom_size="toddler_p95", base_root=base_root)
    )
    failures = list(nom["failures"]) + ([] if tod is nom else list(tod["failures"]))
    if tod["peak_bladder_to_phantom_normal_n"] <= 0.0:
        failures.append("toddler_p95:expected_direct_bladder_contact_not_observed")

    return {
        "machine_id": "m12",
        "code": "M12",
        "scenario": "fault_stuck_blower_on",
        "coupled_relief_ode_to_mujoco": True,
        "unregulated_blower_stall_kpa": M12_UNREGULATED_BLOWER_STALL_KPA,
        "relief_crack_kpa": nom["crack_kpa"],
        "peak_manifold_pressure_kpa": max(nom["peak_manifold_pressure_kpa"], tod["peak_manifold_pressure_kpa"]),
        "steady_manifold_pressure_kpa": nom["steady_manifold_pressure_kpa"],
        "peak_effective_load_kpa": max(nom["peak_effective_load_kpa"], tod["peak_effective_load_kpa"]),
        "peak_blower_actuator_force_n": max(nom["peak_blower_actuator_force_n"], tod["peak_blower_actuator_force_n"]),
        "compiled_blower_force_cap_n": nom["compiled_blower_force_cap_n"],
        "peak_bladder_to_phantom_normal_n": round(
            max(float(nom["peak_bladder_to_phantom_normal_n"]), float(tod["peak_bladder_to_phantom_normal_n"])), 3
        ),
        "nominal_12m_bladder_to_phantom_n": nom["peak_bladder_to_phantom_normal_n"],
        "toddler_p95_bladder_to_phantom_n": tod["peak_bladder_to_phantom_normal_n"],
        "peak_phantom_support_normal_n": round(
            max(float(nom["peak_phantom_support_normal_n"]), float(tod["peak_phantom_support_normal_n"])), 3
        ),
        "relief_valve_vented": bool(nom["relief_valve_vented"] and tod["relief_valve_vented"]),
        "nan_free": bool(nom["nan_free"] and tod["nan_free"]),
        "status": "pass" if not failures else "fail",
        "failures": failures,
    }


def run_fault_motor_stall(
    machine_ids: tuple[str, ...] = IMPEDANCE_MACHINES,
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> list[dict[str, Any]]:
    """Inject a frozen-firmware saturated-drive mechanical jam (impedance OFF) across
    all automated bench-pack flagships and verify hardware current limits + breakaway/force cap."""
    base_root = root or project_root()
    results: list[dict[str, Any]] = []

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        obs_pos = _compute_dynamic_intrusion_obstacle_pos(asset, phantom_size=phantom_size, root=base_root)
        spec, scene_meta = build_phantom_scene(asset, phantom_size=phantom_size, root=base_root)
        rig_cfg = SafetyMonitorConfig(
            enforce_non_masked_bitmasks=True,
            enable_intrusion_obstacle=True,
            intrusion_obstacle_pos_m=obs_pos,
            intrusion_obstacle_half_extents_m=get_intrusion_obstacle_half_extents(mid),
            enable_breakaway_trip=True,
        )
        attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
        monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)

        act_name, _, _, stall_target = PRIMARY_APPROACH_ACTUATOR[mid]
        aid = _act_id(model, act_name)
        if aid < 0:
            raise RuntimeError(f"{mid} missing primary approach actuator {act_name!r}")
        trnid = int(model.actuator_trnid[aid, 0])
        dof_adr = int(model.jnt_dofadr[trnid]) if trnid >= 0 else -1
        f_lim = (
            max(abs(float(model.actuator_forcerange[aid, 0])), abs(float(model.actuator_forcerange[aid, 1])))
            if bool(model.actuator_forcelimited[aid])
            else float("inf")
        )
        max_all_flim = max(
            (
                max(abs(float(model.actuator_forcerange[i, 0])), abs(float(model.actuator_forcerange[i, 1])))
                for i in range(int(model.nu))
                if bool(model.actuator_forcelimited[i])
            ),
            default=float("inf"),
        )

        dt = float(model.opt.timestep)
        t_settle = 0.25
        stall_duration_s = 1.40
        total_steps = int(round((t_settle + stall_duration_s) / dt))
        settle_done = False
        peak_primary_force_n = 0.0
        stall_contact_steps = 0

        for _ in range(total_steps):
            t = float(data.time)
            data.qfrc_applied[:] = 0.0
            if not settle_done and t >= t_settle:
                settle_done = True
                monitor.begin_active_cycle()

            if not settle_done:
                ctrl_cmd, _ = compute_cycle_command(
                    mid, model, 0.0, stall_duration_s, mode="powered_hold", intrusion_drive=False
                )
            else:
                # Position prepositioned axes cleanly, then smoothly ramp and hold primary drive continuously at 100% stall target!
                t_act = t - t_settle
                ctrl_cmd, _ = compute_cycle_command(
                    mid,
                    model,
                    min(t_act, 0.42) if mid in ("m13", "m02", "m06") else t_act,
                    stall_duration_s,
                    mode="fault_workspace_intrusion",
                    intrusion_drive=True,
                )
                # Smooth ramp into continuous saturated stall (avoids unphysical 2 ms step jump)
                t_ramp_start = 0.36 if mid in ("m13", "m02", "m06") else 0.08
                t_ramp_end = t_ramp_start + 0.46
                if t_act >= t_ramp_start:
                    alpha = min(1.0, (t_act - t_ramp_start) / max(t_ramp_end - t_ramp_start, 1e-6))
                    lo, hi = float(model.actuator_ctrlrange[aid, 0]), float(model.actuator_ctrlrange[aid, 1])
                    ctrl_cmd[aid] = max(lo, min(hi, stall_target * alpha))

            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            mujoco.mj_step(model, data)
            snap = monitor.sample_substep(model, data)
            if not snap["nan_free"]:
                break

            pf = abs(float(data.actuator_force[aid]))
            peak_primary_force_n = max(peak_primary_force_n, pf)
            vel_now = abs(float(data.qvel[dof_adr])) if dof_adr >= 0 else 0.0
            if float(snap.get("obstacle_normal_n", 0.0)) > 1.0 and (
                vel_now <= 0.08 or (math.isfinite(f_lim) and pf >= 0.45 * f_lim)
            ):
                stall_contact_steps += 1

        summary = monitor.summary()
        stall_detected = (summary["obstacle_contact_steps"] > 0) and (
            stall_contact_steps > 0 or summary["breakaway_tripped"]
        )
        failures: list[str] = []
        if not bitmask_audit["passed"]:
            failures.append("bitmask_audit_failed")
        if not summary["nan_free"]:
            failures.append("non_finite_state")
        if not stall_detected:
            failures.append("stall_never_engaged")
        if math.isfinite(max_all_flim) and summary["max_actuator_force_n"] > max_all_flim + 0.05:
            failures.append(f"actuator_force_cap_exceeded:{summary['max_actuator_force_n']:.2f}>{max_all_flim:.2f}")
        if asset.breakaway_welds:
            if not summary["breakaway_tripped"]:
                failures.append("breakaway_did_not_trip_during_stall")
            if summary["peak_obstacle_contact_normal_n"] > 125.0:
                failures.append(
                    f"pre_trip_stall_impact_excessive:{summary['peak_obstacle_contact_normal_n']:.2f}N"
                )
            if summary["post_trip_peak_obstacle_normal_n"] > 35.0:
                failures.append(
                    f"post_trip_stall_force_high:{summary['post_trip_peak_obstacle_normal_n']:.2f}N"
                )
        else:
            if summary["peak_obstacle_contact_normal_n"] > 65.0:
                failures.append(
                    f"force_capped_stall_exceeded:{summary['peak_obstacle_contact_normal_n']:.2f}N"
                )

        results.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "scenario": "fault_motor_stall",
                "stalled_actuator": act_name,
                "compiled_force_limit_n": round(f_lim, 2) if math.isfinite(f_lim) else None,
                "peak_primary_actuator_force_n": round(peak_primary_force_n, 2),
                "peak_obstacle_normal_n": summary["peak_obstacle_contact_normal_n"],
                "post_trip_peak_obstacle_normal_n": summary["post_trip_peak_obstacle_normal_n"],
                "has_magnetic_breakaway": bool(asset.breakaway_welds),
                "breakaway_tripped": bool(summary["breakaway_tripped"]),
                "stall_detected": bool(stall_detected),
                "nan_free": bool(summary["nan_free"]),
                "status": "pass" if not failures else "fail",
                "failures": failures,
            }
        )

    return results


def run_flexcomp_cloth_suite(
    machine_ids: tuple[str, ...] = FLEXCOMP_MACHINES,
    *,
    phantom_size: str = "nominal_12m",
    root: Path | None = None,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Run MuJoCo 4.1.0 ``<flexcomp>`` deformable 2D cloth diaper compliance rollouts
    (``integrator="discrete"``, ``dt <= 0.001 s``) across flagship machines."""
    base_root = root or project_root()
    rows: list[dict[str, Any]] = []
    all_pass = True
    fbuf = np.zeros(6, dtype=np.float64)

    for mid in machine_ids:
        asset = (
            assets[mid]
            if (assets is not None and mid in assets)
            else compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
        )
        spec, scene_meta = build_phantom_scene(
            asset,
            phantom_size=phantom_size,
            enable_flexcomp_pad=True,
            timestep=0.001,
            root=base_root,
        )
        rig_cfg = SafetyMonitorConfig(enforce_non_masked_bitmasks=True, enable_breakaway_trip=True)
        attach_safety_monitor_rig(spec, asset, scene_meta, rig_cfg)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)

        bitmask_audit = audit_non_masked_bitmasks(model, scene_meta)
        monitor = SafetyMonitorRig(model, asset, scene_meta, rig_cfg, record_trace=False)
        nflexvert = int(model.nflexvert)
        v_init = data.flexvert_xpos.copy() if nflexvert > 0 else np.zeros((0, 3))
        v_settle: np.ndarray | None = None

        dt = float(model.opt.timestep)
        t_settle = 0.25
        active_duration_s = 1.15
        total_steps = int(round((t_settle + active_duration_s) / dt))
        settle_done = False

        peak_disp_m = 0.0
        peak_active_disp_m = 0.0
        peak_cloth_to_phantom_n = 0.0
        peak_cloth_to_diaper_n = 0.0
        peak_cloth_to_machine_n = 0.0
        cloth_contact_steps = 0

        for _ in range(total_steps):
            t = float(data.time)
            data.qfrc_applied[:] = 0.0
            if not settle_done and t >= t_settle:
                settle_done = True
                monitor.begin_active_cycle()
                if nflexvert > 0:
                    v_settle = data.flexvert_xpos.copy()

            if not settle_done:
                ctrl_cmd, manual_qfrc = compute_cycle_command(
                    mid, model, 0.0, active_duration_s, mode="powered_hold"
                )
            else:
                ctrl_cmd, manual_qfrc = compute_cycle_command(
                    mid, model, t - t_settle, active_duration_s, mode="nominal_cycle"
                )
            if model.nu > 0:
                data.ctrl[:] = ctrl_cmd
            for jname, tau in manual_qfrc.items():
                d_adr = _jnt_dof_adr(model, jname)
                if d_adr >= 0:
                    data.qfrc_applied[d_adr] += float(tau)

            mujoco.mj_step(model, data)
            snap = monitor.sample_substep(model, data)
            if not snap["nan_free"]:
                break

            if nflexvert > 0:
                if not np.all(np.isfinite(data.flexvert_xpos)):
                    monitor.nan_free = False
                    break
                disp_now = float(np.max(np.linalg.norm(data.flexvert_xpos - v_init, axis=1)))
                peak_disp_m = max(peak_disp_m, disp_now)
                if v_settle is not None:
                    act_disp = float(np.max(np.linalg.norm(data.flexvert_xpos - v_settle, axis=1)))
                    peak_active_disp_m = max(peak_active_disp_m, act_disp)

            cloth_p_now = 0.0
            cloth_d_now = 0.0
            cloth_m_now = 0.0
            for cid in range(int(data.ncon)):
                con = data.contact[cid]
                if int(con.flex[0]) < 0 and int(con.flex[1]) < 0:
                    continue
                other_g = int(con.geom[1]) if int(con.flex[0]) >= 0 else int(con.geom[0])
                if other_g < 0:
                    continue
                other_b = int(model.geom_bodyid[other_g])
                fbuf.fill(0.0)
                mujoco.mj_contactForce(model, data, cid, fbuf)
                fn = abs(float(fbuf[0]))
                if other_b in monitor.phantom_bids:
                    cloth_p_now += fn
                elif other_b in monitor.diaper_bids:
                    cloth_d_now += fn
                elif other_b in monitor.bed_support_bids or other_b in monitor.moving_machine_bids:
                    cloth_m_now += fn
            if cloth_p_now > 0.05 or cloth_d_now > 0.05 or cloth_m_now > 0.05:
                cloth_contact_steps += 1
            peak_cloth_to_phantom_n = max(peak_cloth_to_phantom_n, cloth_p_now)
            peak_cloth_to_diaper_n = max(peak_cloth_to_diaper_n, cloth_d_now)
            peak_cloth_to_machine_n = max(peak_cloth_to_machine_n, cloth_m_now)

        summary = monitor.summary()
        failures: list[str] = []
        if not bitmask_audit["passed"]:
            failures.append("bitmask_audit_failed")
        if not summary["nan_free"]:
            failures.append("non_finite_state")
        if nflexvert < 16:
            failures.append(f"missing_flexcomp_vertices:{nflexvert}")
        if peak_disp_m * 1000.0 <= 0.1:
            failures.append("zero_cloth_displacement")
        if cloth_contact_steps == 0:
            failures.append("cloth_never_contacted_scene")
        if summary["min_head_clearance_mm"] is not None and summary["min_head_clearance_mm"] < rig_cfg.min_head_clearance_mm:
            failures.append(f"head_clearance_low:{summary['min_head_clearance_mm']:.1f}mm")
        if summary["min_torso_clearance_mm"] is not None and summary["min_torso_clearance_mm"] < rig_cfg.min_torso_clearance_mm:
            failures.append(f"torso_clearance_low:{summary['min_torso_clearance_mm']:.1f}mm")

        passed = len(failures) == 0
        if not passed:
            all_pass = False
        rows.append(
            {
                "machine_id": mid,
                "code": mid.upper(),
                "integrator": "discrete",
                "timestep_s": round(dt, 4),
                "flex_vertex_count": nflexvert,
                "peak_cloth_vertex_disp_mm": round(peak_disp_m * 1000.0, 2),
                "active_cycle_cloth_disp_mm": round(peak_active_disp_m * 1000.0, 2),
                "peak_cloth_to_phantom_normal_n": round(peak_cloth_to_phantom_n, 2),
                "peak_cloth_to_diaper_normal_n": round(peak_cloth_to_diaper_n, 2),
                "peak_cloth_to_machine_normal_n": round(peak_cloth_to_machine_n, 2),
                "peak_effector_to_phantom_normal_n": summary["peak_moving_to_phantom_normal_n"],
                "min_head_clearance_mm": summary["min_head_clearance_mm"],
                "min_torso_clearance_mm": summary["min_torso_clearance_mm"],
                "nan_free": bool(summary["nan_free"]),
                "status": "pass" if passed else "fail",
                "failures": failures,
            }
        )

    return {
        "status": "pass" if all_pass else "fail",
        "machines": rows,
    }


def build_and_write_closed_loop_sim_summary(
    *,
    root: Path | None = None,
    write: bool = True,
    assets: dict[str, CompiledMachineAsset] | None = None,
) -> dict[str, Any]:
    """Run all Wave 16/19 closed-loop impedance, active fault, and ``<flexcomp>`` suites
    and export ``machines/closed-loop-sim-summary.json``."""
    base_root = root or project_root()
    compiled_cache: dict[str, CompiledMachineAsset] = dict(assets or {})
    for mid in tuple(dict.fromkeys((*IMPEDANCE_MACHINES, *FLEXCOMP_MACHINES))):
        if mid not in compiled_cache:
            compiled_cache[mid] = compile_machine_mjcf(mid, root=base_root, diaper_mode="standard_tabbed")
    impedance = run_impedance_benchmark(root=base_root, assets=compiled_cache)
    stuck_blower = run_fault_stuck_blower_on(root=base_root, asset=compiled_cache["m12"])
    motor_stalls = run_fault_motor_stall(root=base_root, assets=compiled_cache)
    flexcomp = run_flexcomp_cloth_suite(root=base_root, assets=compiled_cache)

    all_ok = (
        impedance["status"] == "pass"
        and stuck_blower["status"] == "pass"
        and all(r["status"] == "pass" for r in motor_stalls)
        and flexcomp["status"] == "pass"
    )
    payload: dict[str, Any] = {
        "schema": CLOSED_LOOP_SUMMARY_SCHEMA,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "mujoco_version": str(mujoco.__version__),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "software_safety_reliance": False,
        "bench_measurements": [],
        "overall_status": "pass" if all_ok else "fail",
        "notes": [
            "Closed-loop admittance/impedance control is a software-layer comfort/compliance aid layered strictly ABOVE zero-software hardware fail-safes (STO relays, passive spring/gravity retract, 12 N magnetic breakaways, 4.5 kPa mechanical relief valve).",
            "M12 stuck-blower fault couples a lumped-parameter 4.5 kPa mechanical poppet relief ODE dynamically into MuJoCo's bladder actuator ceiling across both nominal_12m and toddler_p95 (direct bladder contact). Discrete post-step breakaway monitoring permits a 1-substep impact transient before eq_active releases.",
            "All fault-injection (fault_stuck_blower_on, fault_motor_stall) and <flexcomp> deformable cloth diaper rollouts are strictly simulation-only (hardware_status='unmeasured').",
        ],
        "impedance_benchmark": impedance,
        "active_faults": {
            "fault_stuck_blower_on": stuck_blower,
            "fault_motor_stall": motor_stalls,
        },
        "flexcomp_cloth_suite": flexcomp,
    }
    if not all_ok:
        detail_lines: list[str] = []
        for r in impedance["machines"]:
            if r["status"] != "pass":
                detail_lines.append(f"impedance[{r['machine_id']}]: {r['failures']}")
        if stuck_blower["status"] != "pass":
            detail_lines.append(f"stuck_blower[m12]: {stuck_blower['failures']}")
        for r in motor_stalls:
            if r["status"] != "pass":
                detail_lines.append(f"motor_stall[{r['machine_id']}]: {r['failures']}")
        for r in flexcomp["machines"]:
            if r["status"] != "pass":
                detail_lines.append(f"flexcomp[{r['machine_id']}]: {r['failures']}")
        raise RuntimeError(
            "Closed-loop simulation summary failed checks (not written): " + "; ".join(detail_lines)
        )
    validate_closed_loop_sim_summary(payload)
    if write:
        out_path = base_root / "machines" / "closed-loop-sim-summary.json"
        out_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return payload


if __name__ == "__main__":
    res = build_and_write_closed_loop_sim_summary(write=True)
    print(
        f"[closed_loop_control] overall={res['overall_status']} "
        f"impedance={res['impedance_benchmark']['status']} "
        f"stuck_blower={res['active_faults']['fault_stuck_blower_on']['peak_manifold_pressure_kpa']}kPa "
        f"motor_stall={sum(r['status']=='pass' for r in res['active_faults']['fault_motor_stall'])}/{len(res['active_faults']['fault_motor_stall'])} "
        f"flexcomp={res['flexcomp_cloth_suite']['status']}"
    )
