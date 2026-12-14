"""Subsystem 5: Gravity-head / pressure-capped warm mist spray bar, baffled
laminar warm air-knife duct, and mechanical thermostatic mixing valve envelope."""

from __future__ import annotations

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import cylinder_along, extruded_polygon


def build_wash_dry_manifold(
    *,
    prefix: str = "washdry",
    origin: cq.Location | None = None,
    bar_width_y_mm: float = 128.0,
    include_mixing_valve: bool = True,
    moving: bool = True,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build warm-mist spray bar + laminar air-knife plenum + thermostatic valve envelope.

    Local coordinates:
    - Manifold spine spans along Y (``[-bar_width/2, +bar_width/2]``).
    - Nozzles and air-knife slot face ``+Z`` by default (rotate 180 deg around X
      or Y via ``origin`` for downward overhead gantry mounting).
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    # 1. Warm-mist spray bar body (gravity-head / pressure-capped manifold)
    spray_name = f"{prefix}_warm_mist_spray_bar"
    spray_shape = cylinder_along(bar_width_y_mm, 9.0, axis="y")
    parts.append(
        PartNode(
            name=spray_name,
            shape=spray_shape,
            location=loc((-22.0, 0.0, 0.0)),
            category="fabricated-study",
            material="pom_acetal",
            description="Gravity-head pressure-capped warm-mist manifold bar (nominal geometry; thermal control unmeasured)",
            moving=moving,
            color=(0.24, 0.62, 0.88),
            subsystem="wash_dry_manifold",
        )
    )

    # 3 recessed low-pressure mist nozzle tips seated cleanly atop spray bar (z = +9.0)
    for idx, ny in enumerate((-bar_width_y_mm * 0.30, 0.0, bar_width_y_mm * 0.30)):
        nname = f"{prefix}_mist_nozzle_{idx + 1}"
        parts.append(
            PartNode(
                name=nname,
                shape=cylinder_along(10.0, 3.8, axis="z"),
                location=loc((-22.0, ny, 14.2)),
                category="printable-study",
                material="pom_acetal",
                description=f"Recessed low-pressure mist nozzle envelope #{idx + 1}",
                moving=moving,
                color=(0.14, 0.44, 0.72),
                subsystem="wash_dry_manifold",
                printable=True,
            )
        )
        contacts.append(ContactRule(spray_name, nname, "mating"))

    # 2. Baffled laminar warm air-knife plenum duct with exit louver slot
    plenum_xz = [
        (-14.0, -14.0),
        (16.0, -14.0),
        (18.0, 10.0),
        (6.0, 20.0),
        (-6.0, 20.0),
        (-14.0, 8.0),
    ]
    plenum_shape = extruded_polygon(plenum_xz, bar_width_y_mm, plane="XZ", centered=True)
    # Recessed laminar slot cut at top (+Z)
    slot = cq.Workplane("XY").transformed(offset=(0.0, 0.0, 19.0)).box(5.0, bar_width_y_mm - 16.0, 6.0)
    plenum_shape = cq.Workplane("XY").add(plenum_shape).cut(slot).val()
    plenum_name = f"{prefix}_laminar_air_knife_duct"
    parts.append(
        PartNode(
            name=plenum_name,
            shape=plenum_shape,
            location=loc((16.0, 0.0, 0.0)),
            category="printable-study",
            material="petg",
            description="Baffled laminar warm air-knife drying duct with recessed exit slot",
            moving=moving,
            color=(0.86, 0.64, 0.28),
            subsystem="wash_dry_manifold",
            printable=True,
        )
    )

    # Mounting bridge plate tying spray bar and air-knife duct together cleanly
    bridge_name = f"{prefix}_manifold_bridge"
    parts.append(
        PartNode(
            name=bridge_name,
            shape=cq.Workplane("XY").box(64.0, bar_width_y_mm + 10.0, 8.0).val(),
            location=loc((-2.0, 0.0, -18.0)),
            category="fabricated-study",
            material="aluminum_6061",
            description="Wash-dry manifold carrier mounting plate",
            moving=moving,
            color=(0.56, 0.62, 0.68),
            subsystem="wash_dry_manifold",
        )
    )
    contacts.append(ContactRule(bridge_name, spray_name, "mating"))
    contacts.append(ContactRule(bridge_name, plenum_name, "mating"))

    # Twin machined mounting saddles rigidly seating spray bar onto manifold bridge
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        sad_n = f"{prefix}_spray_saddle_{side}"
        parts.append(
            PartNode(
                name=sad_n,
                shape=cq.Workplane("XY").box(16.0, 12.0, 4.8).val(),
                location=loc((-22.0, sy * (bar_width_y_mm * 0.36), -11.5)),
                category="fabricated-study",
                material="aluminum_6061",
                description=f"Warm-mist spray bar mounting saddle ({side})",
                moving=moving,
                color=(0.48, 0.54, 0.60),
                subsystem="wash_dry_manifold",
            )
        )
        contacts.append(ContactRule(sad_n, bridge_name, "mating"))
        contacts.append(ContactRule(sad_n, spray_name, "mating"))

    # 3. Mechanical thermostatic mixing valve envelope (explicitly simplified nominal block)
    if include_mixing_valve:
        valve_name = f"{prefix}_thermostatic_valve_env"
        parts.append(
            PartNode(
                name=valve_name,
                shape=cylinder_along(42.0, 16.0, axis="x"),
                location=loc((-22.0, bar_width_y_mm / 2.0 + 16.5, -10.0)),
                category="purchased-envelope",
                material="steel",
                description="Mechanical thermostatic mixing valve nominal envelope (thermal drift unmeasured)",
                moving=moving,
                color=(0.76, 0.34, 0.28),
                subsystem="wash_dry_manifold",
            )
        )
        contacts.append(ContactRule(valve_name, spray_name, "mating"))
        contacts.append(ContactRule(valve_name, bridge_name, "mating"))

    return parts, contacts
