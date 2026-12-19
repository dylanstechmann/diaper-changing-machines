"""Decoupled ``mujoco.studio`` sidecar plugins for live interactive inspection of
non-humanoid diaper-changing machine simulations, fault injection, ImPlot safety
traces, and ``SimHistory`` timeline scrubbing."""

from __future__ import annotations

from .messages import (
    STUDIO_PRESET_GROUPS,
    STUDIO_PRESET_MACHINES,
    InjectFaultEvent,
    MachinePresetSnapshot,
    SafetyTelemetrySnapshot,
)
from .sim_plugin import DiaperMachineSimPlugin
from .viewer_plugin import DiaperMachineViewerPlugin

__all__ = [
    "DiaperMachineSimPlugin",
    "DiaperMachineViewerPlugin",
    "InjectFaultEvent",
    "MachinePresetSnapshot",
    "STUDIO_PRESET_GROUPS",
    "STUDIO_PRESET_MACHINES",
    "SafetyTelemetrySnapshot",
]
