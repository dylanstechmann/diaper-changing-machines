"""Core multi-machine parametric CAD, collision, trajectory, and export engine."""

from .collisions import (
    ShapeCache,
    aabb_min_distance,
    aabb_of_shape,
    check_assembly_connectivity,
    validate_assembly_pose,
)
from .params import (
    AssemblyGraph,
    BaseMachineParams,
    ContactRule,
    KeepOutZone,
    MachineBuilder,
    MachinePose,
    MjSpecBundle,
    MotionPhase,
    PartNode,
    compose_locations,
    load_hardware_reference,
    load_phantom_config,
    location_key,
    make_location,
    material_density_kg_m3,
    project_root,
)
from .trajectory import subdivide_motion_cycle, validate_trajectory

__all__ = [
    "AssemblyGraph",
    "BaseMachineParams",
    "ContactRule",
    "KeepOutZone",
    "MachineBuilder",
    "MachinePose",
    "MjSpecBundle",
    "MotionPhase",
    "PartNode",
    "ShapeCache",
    "aabb_min_distance",
    "aabb_of_shape",
    "check_assembly_connectivity",
    "compose_locations",
    "load_hardware_reference",
    "load_phantom_config",
    "location_key",
    "make_location",
    "material_density_kg_m3",
    "project_root",
    "subdivide_motion_cycle",
    "validate_assembly_pose",
    "validate_trajectory",
]
