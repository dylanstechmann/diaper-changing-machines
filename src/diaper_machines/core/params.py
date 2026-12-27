"""Strict Pydantic parameter base, AssemblyGraph types, and MachineBuilder protocol."""

from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal, Protocol, runtime_checkable

import cadquery as cq
from pydantic import BaseModel, ConfigDict, Field

from diaper_machines.schemas import (
    load_json_validated,
    validate_hardware_reference,
    validate_phantom_config,
)


def project_root() -> Path:
    """Resolve the repository root cleanly regardless of current working directory."""
    env_root = os.environ.get("DIAPER_MACHINES_ROOT")
    if env_root:
        return Path(env_root).resolve()
    # src/diaper_machines/core/params.py -> parents[3] == repo root
    candidate = Path(__file__).resolve().parents[3]
    if (candidate / "pyproject.toml").is_file() and (candidate / "configs").is_dir():
        return candidate
    return Path.cwd().resolve()


def load_hardware_reference(root: Path | None = None) -> dict[str, Any]:
    base = root or project_root()
    return load_json_validated(base / "configs" / "hardware_reference.json", validate_hardware_reference)


def load_phantom_config(root: Path | None = None) -> dict[str, Any]:
    base = root or project_root()
    return load_json_validated(base / "configs" / "phantom_nominal.json", validate_phantom_config)


MATERIAL_DENSITY_MAP_KEYS = {
    "aluminum_6061": "aluminum_6061_t6_nominal",
    "steel": "steel_nominal",
    "pom_acetal": "pom_acetal_nominal",
    "petg": "petg_printable_nominal",
    "silicone_shore30a": "silicone_shore30a_nominal",
    "pu_foam": "pu_changing_foam_nominal",
    "birch_ply": "birch_ply_wood_nominal",
}


def material_density_kg_m3(material: str, hardware_ref: dict[str, Any] | None = None) -> float:
    """Look up nominal density (kg/m^3) from hardware_reference.json."""
    ref = hardware_ref or load_hardware_reference()
    facts = ref["sourced_catalog_facts"]
    key = MATERIAL_DENSITY_MAP_KEYS.get(material, "petg_printable_nominal")
    return float(facts[key]["density_kg_m3"])


def estimate_assembly_masses(
    graph: "AssemblyGraph",
    hardware_ref: dict[str, Any] | None = None,
    *,
    overhead_z_threshold_mm: float | None = None,
) -> dict[str, float]:
    """Compute exact volumetric B-Rep mass totals (kg) matching BOM densities."""
    ref = hardware_ref or load_hardware_reference()
    total = 0.0
    moving = 0.0
    overhead_moving = 0.0
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        vol_mm3 = float(part.shape.Volume()) if (not part.shape.isNull() and part.shape.isValid()) else 0.0
        mass = (
            float(part.mass_override_kg)
            if part.mass_override_kg is not None
            else (vol_mm3 * 1e-9) * material_density_kg_m3(part.material, ref)
        )
        total += mass
        if part.moving:
            moving += mass
            if overhead_z_threshold_mm is not None:
                bb = part.world_shape().BoundingBox()
                if float(bb.zmax) > overhead_z_threshold_mm:
                    overhead_moving += mass
    return {
        "total_estimated_mass_kg": round(total, 3),
        "moving_estimated_mass_kg": round(moving, 3),
        "overhead_moving_mass_kg": round(overhead_moving, 3),
    }


def make_location(
    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    rot_axis: tuple[float, float, float] | None = None,
    rot_deg: float = 0.0,
) -> cq.Location:
    """Construct a rigid-body 3D CadQuery Location (translate, optionally rotate about local axis)."""
    if rot_axis is None or abs(rot_deg) < 1e-12:
        return cq.Location(cq.Vector(*xyz))
    return cq.Location(cq.Vector(*xyz), cq.Vector(*rot_axis), float(rot_deg))


def compose_locations(*locs: cq.Location) -> cq.Location:
    """Compose rigid transforms left-to-right (outer * inner)."""
    result = cq.Location()
    for loc in locs:
        result = result * loc
    return result


def location_key(loc: cq.Location) -> tuple[float, ...]:
    """Canonical rounded 3x4 matrix key for exact shape/AABB caching."""
    trsf = loc.wrapped.Transformation()
    return tuple(round(float(trsf.Value(r, c)), 5) for r in (1, 2, 3) for c in (1, 2, 3, 4))


class BaseMachineParams(BaseModel):
    """Strict unit-explicit parameter base inherited by every machine builder."""

    model_config = ConfigDict(extra="forbid", strict=True, allow_inf_nan=False)

    diaper_mode: Literal["standard_tabbed", "indexed_cassette"] = "standard_tabbed"
    phantom_size: Literal["newborn_p05", "nominal_12m", "toddler_p95"] = "nominal_12m"
    minimum_clearance_mm: float = Field(default=2.0, ge=0.5, le=25.0)
    max_trajectory_samples: int = Field(default=36, ge=6, le=200)


@dataclass(frozen=True)
class MachinePose:
    """Single kinematic configuration along a motion cycle."""

    phase: str
    t: float
    dof_values: dict[str, float] = field(default_factory=dict)

    def get(self, key: str, default: float = 0.0) -> float:
        return float(self.dof_values.get(key, default))


@dataclass(frozen=True)
class MotionPhase:
    """Named phase between start and end DOF states."""

    name: str
    start_pose: dict[str, float]
    end_pose: dict[str, float]
    description: str = ""


@dataclass(frozen=True)
class ContactRule:
    """Explicit intentional-contact allowance between two named parts."""

    part_a: str
    part_b: str
    kind: Literal["mating", "sliding"] = "mating"
    min_clearance_mm: float = 0.0
    max_overlap_mm3: float = 1e-2
    note: str = ""

    def pair_key(self) -> tuple[str, str]:
        return (self.part_a, self.part_b) if self.part_a <= self.part_b else (self.part_b, self.part_a)


@dataclass(frozen=True)
class KeepOutZone:
    """Exclusion volume protecting occupant head/torso/limbs or sensor FOV."""

    name: str
    shape: cq.Shape
    location: cq.Location
    zone_type: Literal["head", "torso", "limb", "sensor_fov", "operator_reach"]
    min_clearance_mm: float = 12.0
    exempt_parts: tuple[str, ...] = ()
    description: str = ""

    def world_shape(self) -> cq.Shape:
        return self.shape.located(self.location)


@dataclass
class PartNode:
    """Single named B-Rep solid in a machine assembly."""

    name: str
    shape: cq.Shape
    location: cq.Location
    category: Literal[
        "stock",
        "fabricated-study",
        "printable-study",
        "elastomer-study",
        "purchased-envelope",
        "keepout-reference",
    ]
    material: str
    description: str
    moving: bool = False
    color: tuple[float, float, float] = (0.48, 0.56, 0.64)
    subsystem: str = "frame"
    printable: bool = False
    dxf_profile_2d: list[tuple[float, float]] | None = None
    dxf_cutouts_2d: list[list[tuple[float, float]]] | None = None
    dxf_holes_2d: list[tuple[float, float, float]] | None = None
    dxf_name: str | None = None
    mass_override_kg: float | None = None

    def world_shape(self) -> cq.Shape:
        return self.shape.located(self.location)

    def loc_key(self) -> tuple[float, ...]:
        return location_key(self.location)


@dataclass
class AssemblyGraph:
    """Complete multi-part parametric assembly at a specific pose."""

    machine_id: str
    diaper_mode: str
    parts: list[PartNode]
    intentional_contacts: list[ContactRule] = field(default_factory=list)
    keepout_zones: list[KeepOutZone] = field(default_factory=list)
    pose: MachinePose = field(default_factory=lambda: MachinePose(phase="nominal", t=0.0))
    metadata: dict[str, Any] = field(default_factory=dict)

    def to_cq_assembly(self, *, include_keepout_preview: bool = False) -> cq.Assembly:
        assy = cq.Assembly(name=f"{self.machine_id}_{self.diaper_mode}")
        for part in self.parts:
            assy.add(
                part.shape,
                name=part.name,
                loc=part.location,
                color=cq.Color(*part.color),
            )
        if include_keepout_preview:
            for zone in self.keepout_zones:
                if zone.zone_type in ("head", "torso"):
                    assy.add(
                        zone.shape,
                        name=f"keepout_{zone.name}",
                        loc=zone.location,
                        color=cq.Color(0.92, 0.25, 0.25, 0.35),
                    )
        return assy

    def to_compound(self) -> cq.Shape:
        return cq.Compound.makeCompound([p.world_shape() for p in self.parts])

    def contact_map(self) -> dict[tuple[str, str], ContactRule]:
        return {rule.pair_key(): rule for rule in self.intentional_contacts}


@dataclass(frozen=True)
class MjSpecBundle:
    """Wave-3-ready MuJoCo metadata bundle emitted by every MachineBuilder."""

    machine_id: str
    diaper_mode: str
    active_dof: int
    manual_dof: int
    joints: list[dict[str, Any]]
    actuators: list[dict[str, Any]]
    passive_safety_features: list[str]
    overhead_moving_mass_kg: float
    total_estimated_mass_kg: float
    notes: str = "Structured MJCF interface metadata; compiled to full MuJoCo 4.1.0 scene in Wave 3."


@runtime_checkable
class MachineBuilder(Protocol):
    """Core builder contract implemented by every machine M01..M14."""

    machine_id: str
    display_name: str
    diaper_modes: tuple[str, ...]

    def default_params(self) -> BaseMachineParams: ...
    def load_params(self, root: Path, patch: dict[str, Any] | None = None) -> BaseMachineParams: ...
    def build_assembly(self, params: BaseMachineParams, pose: MachinePose) -> AssemblyGraph: ...
    def motion_cycle(self, params: BaseMachineParams) -> list[MotionPhase]: ...
    def kinematic_analysis(self, params: BaseMachineParams) -> dict[str, Any]: ...
    def keepout_zones(self, params: BaseMachineParams) -> list[KeepOutZone]: ...
    def mjcf_spec(self, params: BaseMachineParams) -> MjSpecBundle: ...
