"""MuJoCo 4.1.0 physics compilation, phantom scene, safety-monitor rig, fail-closed gauntlets,
Studio sidecar plugins, and audit/render utilities for non-humanoid diaper-changing machines.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

from .cad_to_mjcf import (
    CompiledMachineAsset,
    compile_all_machines_mjcf,
    compile_machine_mjcf,
    verify_motors_off_static_settle,
)
from .gauntlets import (
    GAUNTLET_MACHINES,
    run_catalog_gauntlets,
    run_machine_gauntlet,
)
from .phantom_scene import (
    DiaperVariation,
    PhantomPosePerturbation,
    PhantomSceneMetadata,
    build_phantom_scene,
)
from .safety_monitor_rig import (
    SafetyMonitorConfig,
    SafetyMonitorRig,
    attach_safety_monitor_rig,
    audit_non_masked_bitmasks,
)

__all__ = [
    "CompiledMachineAsset",
    "DiaperVariation",
    "GAUNTLET_MACHINES",
    "PhantomPosePerturbation",
    "PhantomSceneMetadata",
    "SafetyMonitorConfig",
    "SafetyMonitorRig",
    "attach_safety_monitor_rig",
    "audit_non_masked_bitmasks",
    "build_phantom_scene",
    "compile_all_machines_mjcf",
    "compile_machine_mjcf",
    "run_catalog_gauntlets",
    "run_machine_gauntlet",
    "verify_motors_off_static_settle",
]
