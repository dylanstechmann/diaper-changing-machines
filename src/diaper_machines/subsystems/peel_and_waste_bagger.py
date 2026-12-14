"""Subsystem 4: Compliant dual side tab-peeler rockers, gravity drop chute,
mechanical odor-flap interlock, and continuous tubular-liner twist-seal waste bin."""

from __future__ import annotations

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import bored_block, cylinder_along, extruded_polygon, hollow_cylinder_along


def build_peel_and_waste_bagger(
    *,
    prefix: str = "waste",
    origin: cq.Location | None = None,
    peel_angle_deg: float = 0.0,
    flap_open_deg: float = 0.0,
    include_bin: bool = True,
    bin_height_mm: float = 280.0,
    moving_rockers: bool = True,
    moving_chute: bool = False,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build tab-peel rockers + baffled chute + twist-seal liner ring + waste pail.

    Local frame:
    - Chute throat top sits at ``z = 0``, extending downward to ``-bin_height_mm``.
    - Tab-peeler rockers pivot cleanly just above throat perimeter at ``z = +8 mm``.
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    # 1. Funnelled gravity drop chute throat (150 x 150 mm outer, 126 x 126 mm bore, 84 mm deep)
    throat_h = 84.0
    throat_outer = cq.Workplane("XY").box(150.0, 150.0, throat_h)
    throat_bore = cq.Workplane("XY").box(126.0, 126.0, throat_h + 6.0)
    throat_name = f"{prefix}_drop_chute_throat"
    parts.append(
        PartNode(
            name=throat_name,
            shape=throat_outer.cut(throat_bore).val(),
            location=loc((0.0, 0.0, -throat_h / 2.0)),
            category="printable-study",
            material="petg",
            description="Smooth baffled gravity drop chute throat",
            moving=moving_chute,
            color=(0.45, 0.50, 0.56),
            subsystem="peel_and_waste_bagger",
            printable=True,
        )
    )

    # 2. Mechanical odor-flap interlock door pivoted concentrically about stainless hinge rod
    flap_name = f"{prefix}_odor_interlock_flap"
    flap_shape = cq.Workplane("XY").box(91.5, 112.0, 5.0).translate((2.5 + 91.5 / 2.0, 0.0, 0.0)).val()
    parts.append(
        PartNode(
            name=flap_name,
            shape=flap_shape,
            location=loc((-60.4, 0.0, -14.0), rot_axis=(0.0, 1.0, 0.0), rot_deg=abs(flap_open_deg)),
            category="fabricated-study",
            material="pom_acetal",
            description=f"Mechanical odor-seal interlock flap (open={flap_open_deg:.1f} deg)",
            moving=moving_chute or abs(flap_open_deg) > 0.01 or moving_rockers,
            color=(0.82, 0.48, 0.42),
            subsystem="peel_and_waste_bagger",
        )
    )
    flap_pin_name = f"{prefix}_odor_flap_hinge_pin"
    parts.append(
        PartNode(
            name=flap_pin_name,
            shape=cylinder_along(125.6, 2.2, axis="y"),
            location=loc((-60.4, 0.0, -14.0)),
            category="stock",
            material="steel",
            description="Stainless hinge axle pinning odor-seal flap cleanly across chute walls",
            moving=moving_chute,
            color=(0.72, 0.75, 0.78),
            subsystem="peel_and_waste_bagger",
        )
    )
    contacts.append(ContactRule(throat_name, flap_name, "mating", note="Odor flap hinged inside chute wall"))
    contacts.append(ContactRule(throat_name, flap_pin_name, "mating", note="Hinge pin spans chute walls"))
    contacts.append(ContactRule(flap_name, flap_pin_name, "mating", note="Odor flap hinged on pin"))

    # 3. Compliant dual side tab-peeler rockers + twin bored clevis ears seated atop chute throat
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        rname = f"{prefix}_tab_peel_rocker_{side}"
        if sy > 0:
            rpoly = [(-10.0, -7.0), (10.0, -7.0), (14.0, 26.0), (2.0, 36.0), (-8.0, 28.0)]
            rot = -abs(peel_angle_deg)
        else:
            rpoly = [(-10.0, -7.0), (10.0, -7.0), (8.0, 28.0), (-2.0, 36.0), (-14.0, 26.0)]
            rot = abs(peel_angle_deg)
        rocker_shape = extruded_polygon(rpoly, 24.0, plane="YZ", centered=True, holes_2d=[(0.0, 0.0, 6.6)])
        parts.append(
            PartNode(
                name=rname,
                shape=rocker_shape,
                location=loc((0.0, sy * 76.0, 12.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=rot),
                category="printable-study",
                material="silicone_shore30a",
                description=f"Compliant side tab-peeler rocker ({side}, angle={peel_angle_deg:.1f} deg)",
                moving=moving_rockers or moving_chute,
                color=(0.90, 0.52, 0.24),
                subsystem="peel_and_waste_bagger",
                printable=True,
                dxf_profile_2d=rpoly,
                dxf_holes_2d=[(0.0, 0.0, 6.6)],
                dxf_name=f"{prefix}_peel_rocker_{side}",
            )
        )
        pin_name = f"{prefix}_rocker_pin_{side}"
        parts.append(
            PartNode(
                name=pin_name,
                shape=cylinder_along(42.0, 3.0, axis="x"),
                location=loc((0.0, sy * 76.0, 12.0)),
                category="stock",
                material="steel",
                description=f"6 mm tab-peeler rocker pivot pin ({side})",
                moving=moving_chute,
                color=(0.72, 0.75, 0.78),
                subsystem="peel_and_waste_bagger",
            )
        )
        contacts.append(ContactRule(rname, pin_name, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(rname, throat_name, "mating"))
        contacts.append(ContactRule(pin_name, throat_name, "mating"))

        for end_n, sx in (("a", -1.0), ("b", 1.0)):
            clev_n = f"{prefix}_rocker_clevis_{side}_{end_n}"
            parts.append(
                PartNode(
                    name=clev_n,
                    shape=bored_block(6.0, 18.0, 18.8, 6.5, bore_axis="x", bore_offset=(sy * 4.5, 2.5)),
                    location=loc((sx * 16.2, sy * 71.5, 9.5)),
                    category="printable-study",
                    material="petg",
                    description=f"Bored rocker pivot clevis ear mounted atop chute rim ({side}_{end_n})",
                    moving=moving_chute,
                    color=(0.38, 0.44, 0.50),
                    subsystem="peel_and_waste_bagger",
                    printable=True,
                )
            )
            contacts.append(ContactRule(clev_n, throat_name, "mating"))
            contacts.append(ContactRule(clev_n, pin_name, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(clev_n, rname, "mating"))

    # 4. Continuous tubular-liner twist-seal cassette ring + removable waste bin pail
    ring_z = -throat_h - 12.2
    ring_name = f"{prefix}_twist_seal_liner_ring"
    parts.append(
        PartNode(
            name=ring_name,
            shape=hollow_cylinder_along(24.0, 86.0, 56.0, axis="z"),
            location=loc((0.0, 0.0, ring_z)),
            category="printable-study",
            material="pom_acetal",
            description="Continuous tubular-liner twist-seal cassette ring",
            moving=moving_chute,
            color=(0.22, 0.56, 0.70),
            subsystem="peel_and_waste_bagger",
            printable=True,
        )
    )
    contacts.append(ContactRule(throat_name, ring_name, "mating", note="Liner ring sits directly beneath throat"))

    if include_bin:
        pail_h = max(120.0, bin_height_mm - throat_h - 24.6)
        pail_outer = cq.Workplane("XY").box(184.0, 184.0, pail_h)
        pail_inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, 8.0)).box(168.0, 168.0, pail_h)
        pail_name = f"{prefix}_sealed_waste_pail"
        parts.append(
            PartNode(
                name=pail_name,
                shape=pail_outer.cut(pail_inner).val(),
                location=loc((0.0, 0.0, ring_z - 12.2 - pail_h / 2.0)),
                category="fabricated-study",
                material="petg",
                description="Removable sealed soiled-diaper waste pail",
                moving=moving_chute,
                color=(0.38, 0.42, 0.46),
                subsystem="peel_and_waste_bagger",
            )
        )
        contacts.append(ContactRule(ring_name, pail_name, "mating", note="Twist-seal ring nests into pail rim"))

    return parts, contacts
