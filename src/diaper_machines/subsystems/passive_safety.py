"""Subsystem 6: Hardware-level passive safety components.

- Calibrated magnetic breakaway tool collar (nominal 8-15 N simulation threshold)
- Spring-return Z-retract hard stops
- Pinch-guard accordion bellows shrouds (height scales with active stroke)
- Mechanical bay/lid/chute cam interlock latches.
"""

from __future__ import annotations

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import bored_block, cylinder_along, hollow_cylinder_along


def build_magnetic_breakaway_collar(
    *,
    prefix: str = "breakaway",
    origin: cq.Location | None = None,
    outer_radius_mm: float = 34.0,
    moving: bool = True,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build upper flange + magnetic detent ring + kinematic ball-seat lower collar.

    Local frame spans ``z in [-18, +18] mm`` (36 mm total stack height).
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float]) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz))

    upper_name = f"{prefix}_upper_flange"
    parts.append(
        PartNode(
            name=upper_name,
            shape=hollow_cylinder_along(12.0, outer_radius_mm, 10.0, axis="z"),
            location=loc((0.0, 0.0, 12.0)),
            category="fabricated-study",
            material="aluminum_6061",
            description="Magnetic breakaway upper drive flange",
            moving=moving,
            color=(0.45, 0.52, 0.60),
            subsystem="passive_safety",
        )
    )

    ring_name = f"{prefix}_magnetic_detent_ring"
    parts.append(
        PartNode(
            name=ring_name,
            shape=hollow_cylinder_along(12.0, outer_radius_mm - 2.0, 14.0, axis="z"),
            location=loc((0.0, 0.0, 0.0)),
            category="purchased-envelope",
            material="steel",
            description="Calibrated magnetic breakaway coupling ring (nominal 10-12 N simulation assumption; unmeasured hardware)",
            moving=moving,
            color=(0.88, 0.24, 0.22),
            subsystem="passive_safety",
        )
    )

    lower_name = f"{prefix}_lower_seat_collar"
    parts.append(
        PartNode(
            name=lower_name,
            shape=hollow_cylinder_along(12.0, outer_radius_mm, 10.0, axis="z"),
            location=loc((0.0, 0.0, -12.0)),
            category="printable-study",
            material="pom_acetal",
            description="Kinematic seat lower breakaway collar with tether retention boss",
            moving=moving,
            color=(0.94, 0.64, 0.18),
            subsystem="passive_safety",
            printable=True,
        )
    )

    contacts.append(ContactRule(upper_name, ring_name, "mating"))
    contacts.append(ContactRule(ring_name, lower_name, "mating"))
    return parts, contacts


def build_spring_retract_stop(
    *,
    prefix: str = "retract_stop",
    origin: cq.Location | None = None,
    spring_height_mm: float = 48.0,
    outer_radius_mm: float = 18.0,
    moving: bool = False,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Mechanical hard-stop collar + passive return spring envelope + elastomer bumper."""
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float]) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz))

    stop_name = f"{prefix}_hard_stop_collar"
    parts.append(
        PartNode(
            name=stop_name,
            shape=hollow_cylinder_along(12.0, outer_radius_mm + 4.0, outer_radius_mm * 0.45, axis="z"),
            location=loc((0.0, 0.0, 6.0)),
            category="fabricated-study",
            material="aluminum_6061",
            description="Mechanical travel hard-stop collar",
            moving=moving,
            color=(0.35, 0.40, 0.46),
            subsystem="passive_safety",
        )
    )

    spring_name = f"{prefix}_return_spring_env"
    parts.append(
        PartNode(
            name=spring_name,
            shape=hollow_cylinder_along(spring_height_mm, outer_radius_mm, outer_radius_mm - 4.0, axis="z"),
            location=loc((0.0, 0.0, 12.0 + spring_height_mm / 2.0)),
            category="purchased-envelope",
            material="steel",
            description="Passive power-loss return spring envelope",
            moving=moving,
            color=(0.76, 0.78, 0.80),
            subsystem="passive_safety",
        )
    )

    bumper_name = f"{prefix}_elastomer_bumper"
    parts.append(
        PartNode(
            name=bumper_name,
            shape=hollow_cylinder_along(8.0, outer_radius_mm + 2.0, outer_radius_mm * 0.5, axis="z"),
            location=loc((0.0, 0.0, 12.0 + spring_height_mm + 4.0)),
            category="elastomer-study",
            material="silicone_shore30a",
            description="End-of-stroke compliant elastomer bumper",
            moving=moving,
            color=(0.24, 0.26, 0.30),
            subsystem="passive_safety",
        )
    )
    contacts.append(ContactRule(stop_name, spring_name, "mating"))
    contacts.append(ContactRule(spring_name, bumper_name, "mating"))
    return parts, contacts


def build_bellows_shroud(
    *,
    prefix: str = "bellows",
    origin: cq.Location | None = None,
    length_mm: float = 160.0,
    outer_width_mm: float = 76.0,
    inner_width_mm: float = 54.0,
    pleats: int = 4,
    moving: bool = True,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Pinch-guard accordion bellows shroud spanning z in [0, length_mm]."""
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    seg_h = max(12.0, length_mm / max(1, pleats))
    prev_name: str | None = None
    for idx in range(pleats):
        w = outer_width_mm if idx % 2 == 0 else outer_width_mm - 8.0
        outer = cq.Workplane("XY").box(w, w, seg_h - 0.5)
        inner = cq.Workplane("XY").box(inner_width_mm, inner_width_mm, seg_h + 4.0)
        name = f"{prefix}_pleat_{idx + 1}"
        z_center = (idx + 0.5) * seg_h
        parts.append(
            PartNode(
                name=name,
                shape=outer.cut(inner).val(),
                location=compose_locations(base_loc, make_location((0.0, 0.0, z_center))),
                category="elastomer-study",
                material="silicone_shore30a",
                description=f"Pinch-guard accordion bellows pleat #{idx + 1}",
                moving=moving,
                color=(0.26, 0.30, 0.34),
                subsystem="passive_safety",
            )
        )
        if prev_name is not None:
            contacts.append(ContactRule(prev_name, name, "mating", note="Adjacent bellows pleats"))
        prev_name = name
    return parts, contacts


def build_bay_interlock_latch(
    *,
    prefix: str = "interlock",
    origin: cq.Location | None = None,
    engaged: bool = True,
    moving: bool = False,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Mechanical cam/detent interlock latch + keeper block."""
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    keeper_name = f"{prefix}_keeper_block"
    parts.append(
        PartNode(
            name=keeper_name,
            shape=bored_block(32.0, 22.0, 26.0, 12.6, bore_axis="x"),
            location=loc((0.0, 0.0, 0.0)),
            category="printable-study",
            material="pom_acetal",
            description="Bored mechanical interlock keeper housing",
            moving=moving,
            color=(0.32, 0.36, 0.42),
            subsystem="passive_safety",
            printable=True,
        )
    )

    bolt_x = 18.0 if engaged else 2.0
    bolt_name = f"{prefix}_cam_latch_bolt"
    parts.append(
        PartNode(
            name=bolt_name,
            shape=cylinder_along(36.0, 6.0, axis="x"),
            location=loc((bolt_x, 0.0, 0.0)),
            category="stock",
            material="steel",
            description=f"Mechanical interlock cam bolt (engaged={engaged})",
            moving=True,
            color=(0.90, 0.28, 0.22) if engaged else (0.28, 0.72, 0.42),
            subsystem="passive_safety",
        )
    )
    contacts.append(ContactRule(keeper_name, bolt_name, "sliding", min_clearance_mm=0.2))
    return parts, contacts
