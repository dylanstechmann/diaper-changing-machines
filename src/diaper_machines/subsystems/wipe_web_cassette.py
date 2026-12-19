"""Subsystem 2: Quick-release continuous non-woven wipe-web cassette.

Replaces dexterous loose-wipe grasping with a removable washdown cassette:
- Clean supply spool + tension drag brake disc
- Spring-flexure compliant silicone wiping roller (fresh web on every mm of stroke)
- Sealed soiled take-up spool with real toothed one-way ratchet wheel + pawl arm
  preventing soiled material back-feed.
"""

from __future__ import annotations

from functools import lru_cache

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import (
    bored_block,
    cylinder_along,
    extruded_polygon,
    hollow_cylinder_along,
    ratchet_wheel_profile,
)


@lru_cache(maxsize=64)
def _cassette_housing_shape(
    shell_x: float,
    shell_y: float,
    shell_z: float,
    wall: float,
    spool_x: float,
    spool_z: float,
    spindle_bore_dia: float,
) -> cq.Shape:
    outer = cq.Workplane("XY").box(shell_x, shell_y, shell_z)
    cavity = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, wall))
        .box(shell_x - 2.0 * wall, shell_y - 2.0 * wall, shell_z)
    )
    solid = outer.cut(cavity)
    for sx in (-spool_x, spool_x):
        bore = (
            cq.Workplane("XZ")
            .center(sx, spool_z)
            .circle(spindle_bore_dia / 2.0)
            .extrude(shell_y + 4.0, both=True)
        )
        solid = solid.cut(bore)
    return solid.val()


def build_wipe_web_cassette(
    *,
    prefix: str = "wipe",
    origin: cq.Location | None = None,
    web_width_mm: float = 110.0,
    compact: bool = False,
    moving: bool = True,
    roller_compliance_mm: float = 0.0,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build quick-release continuous wipe-web cassette centered at local origin.

    Local orientation:
    - Web width runs along Y (``[-web_width/2, +web_width/2]``)
    - Supply spool sits at ``-X``, sealed soiled take-up spool at ``+X``
    - Compliant silicone wiping roller protrudes at ``+Z``.
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    scale = 0.72 if compact else 1.0
    shell_x = round(140.0 * scale, 3)
    shell_y = round(web_width_mm + 26.0, 3)
    shell_z = round(56.0 * scale, 3)
    wall = 4.0

    spool_x = round(shell_x * 0.27, 3)
    spool_z = round(-shell_z * 0.04, 3)
    spool_r = round(15.5 * scale, 3)
    core_r = round(5.5 * scale, 3)
    spindle_r = round(core_r - 0.35, 3)
    spindle_bore_dia = round((spindle_r + 0.3) * 2.0, 3)

    # 1. Quick-release washdown cassette housing tray with bored spindle journals
    shell_shape = _cassette_housing_shape(shell_x, shell_y, shell_z, wall, spool_x, spool_z, spindle_bore_dia)
    shell_name = f"{prefix}_cassette_housing"
    parts.append(
        PartNode(
            name=shell_name,
            shape=shell_shape,
            location=loc((0.0, 0.0, 0.0)),
            category="printable-study",
            material="petg",
            description=f"Quick-release dishwasher-safe wipe-web cassette shell ({shell_x:.0f}x{shell_y:.0f} mm)",
            moving=moving,
            color=(0.18, 0.62, 0.62),
            subsystem="wipe_web_cassette",
            printable=True,
        )
    )

    # 2. Snap-out latch handles on both Y ends (flush outside wall)
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        lname = f"{prefix}_latch_{side}"
        lshape = cq.Workplane("XY").box(round(26.0 * scale, 3), 6.0, round(13.0 * scale, 3)).val()
        parts.append(
            PartNode(
                name=lname,
                shape=lshape,
                location=loc((0.0, sy * (shell_y / 2.0 + 3.1), -shell_z * 0.14)),
                category="printable-study",
                material="petg",
                description=f"Quick-release cassette grip latch ({side})",
                moving=moving,
                color=(0.94, 0.56, 0.18),
                subsystem="wipe_web_cassette",
                printable=True,
            )
        )
        contacts.append(ContactRule(shell_name, lname, "mating", note="Latch molded/bolted on shell"))

    spool_len = round(web_width_mm - 6.0, 3)

    # 3. Clean non-woven wipe supply spool + spindle + tension drag-brake disc
    supply_name = f"{prefix}_clean_supply_spool"
    parts.append(
        PartNode(
            name=supply_name,
            shape=hollow_cylinder_along(spool_len, spool_r, core_r, axis="y"),
            location=loc((-spool_x, 0.0, spool_z)),
            category="purchased-envelope",
            material="petg",
            description="Continuous clean non-woven wipe-web supply roll envelope",
            moving=moving,
            color=(0.94, 0.96, 0.98),
            subsystem="wipe_web_cassette",
        )
    )
    supply_shaft = f"{prefix}_supply_spindle"
    parts.append(
        PartNode(
            name=supply_shaft,
            shape=cylinder_along(shell_y - 0.5, spindle_r, axis="y"),
            location=loc((-spool_x, 0.0, spool_z)),
            category="stock",
            material="steel",
            description="Supply roll spindle shaft running in bored housing journals",
            moving=moving,
            color=(0.68, 0.72, 0.76),
            subsystem="wipe_web_cassette",
        )
    )
    brake_name = f"{prefix}_tension_drag_brake"
    brake_y = -(spool_len / 2.0 + 3.2)
    parts.append(
        PartNode(
            name=brake_name,
            shape=hollow_cylinder_along(4.2, round(spool_r * 0.78, 3), core_r, axis="y"),
            location=loc((-spool_x, brake_y, spool_z)),
            category="fabricated-study",
            material="pom_acetal",
            description="Friction drag-brake disc maintaining uniform web tension",
            moving=moving,
            color=(0.35, 0.38, 0.42),
            subsystem="wipe_web_cassette",
        )
    )
    contacts.extend(
        [
            ContactRule(supply_name, supply_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(shell_name, supply_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(shell_name, supply_name, "sliding", min_clearance_mm=1.5),
            ContactRule(brake_name, supply_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(brake_name, supply_name, "mating"),
            ContactRule(brake_name, shell_name, "mating"),
        ]
    )

    # 4. Sealed soiled take-up spool + spindle + toothed one-way ratchet wheel + pawl
    takeup_name = f"{prefix}_soiled_takeup_spool"
    parts.append(
        PartNode(
            name=takeup_name,
            shape=hollow_cylinder_along(spool_len, round(spool_r * 0.94, 3), core_r, axis="y"),
            location=loc((spool_x, 0.0, spool_z)),
            category="purchased-envelope",
            material="petg",
            description="Sealed soiled wipe-web take-up spool (one-way ratcheted)",
            moving=moving,
            color=(0.58, 0.62, 0.66),
            subsystem="wipe_web_cassette",
        )
    )
    takeup_shaft = f"{prefix}_takeup_spindle"
    parts.append(
        PartNode(
            name=takeup_shaft,
            shape=cylinder_along(shell_y + 18.0, spindle_r, axis="y"),
            location=loc((spool_x, 4.0, spool_z)),
            category="stock",
            material="steel",
            description="Take-up drive shaft extending to external one-way ratchet",
            moving=moving,
            color=(0.68, 0.72, 0.76),
            subsystem="wipe_web_cassette",
        )
    )

    ratchet_r_out = round(14.5 * scale, 3)
    ratchet_r_root = round(11.2 * scale, 3)
    ratchet_poly = ratchet_wheel_profile(ratchet_r_out, ratchet_r_root, teeth=14)
    ratchet_shape = extruded_polygon(
        ratchet_poly,
        5.6,
        plane="XZ",
        centered=True,
        holes_2d=[(0.0, 0.0, spindle_bore_dia)],
    )
    ratchet_y = shell_y / 2.0 + 5.8
    ratchet_name = f"{prefix}_oneway_ratchet_wheel"
    parts.append(
        PartNode(
            name=ratchet_name,
            shape=ratchet_shape,
            location=loc((spool_x, ratchet_y, spool_z)),
            category="printable-study",
            material="pom_acetal",
            description="14-tooth one-way ratchet wheel preventing soiled web back-feed",
            moving=moving,
            color=(0.90, 0.42, 0.18),
            subsystem="wipe_web_cassette",
            printable=True,
            dxf_profile_2d=ratchet_poly,
            dxf_holes_2d=[(0.0, 0.0, spindle_bore_dia)],
            dxf_name=f"{prefix}_ratchet_wheel",
        )
    )

    pawl_name = f"{prefix}_ratchet_pawl"
    pawl_poly = [(0.0, -3.2), (round(16.0 * scale, 3), -1.8), (round(18.0 * scale, 3), 1.4), (3.5, 3.2), (0.0, 2.2)]
    pawl_shape = extruded_polygon(pawl_poly, 5.2, plane="XZ", centered=True, holes_2d=[(3.0, 0.0, 3.2)])
    parts.append(
        PartNode(
            name=pawl_name,
            shape=pawl_shape,
            location=loc((spool_x - ratchet_r_out - 15.0 * scale, ratchet_y, spool_z + ratchet_r_root * 0.95)),
            category="printable-study",
            material="pom_acetal",
            description="Spring-biased anti-reverse ratchet pawl engaging take-up wheel",
            moving=moving,
            color=(0.24, 0.28, 0.34),
            subsystem="wipe_web_cassette",
            printable=True,
            dxf_profile_2d=pawl_poly,
            dxf_holes_2d=[(3.0, 0.0, 3.2)],
            dxf_name=f"{prefix}_ratchet_pawl",
        )
    )
    contacts.extend(
        [
            ContactRule(takeup_name, takeup_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(shell_name, takeup_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(shell_name, takeup_name, "sliding", min_clearance_mm=1.5),
            ContactRule(ratchet_name, takeup_shaft, "sliding", min_clearance_mm=0.2),
            ContactRule(ratchet_name, shell_name, "sliding", min_clearance_mm=1.5),
            ContactRule(ratchet_name, pawl_name, "mating", note="Pawl tooth engagement"),
            ContactRule(pawl_name, shell_name, "sliding", min_clearance_mm=1.5),
        ]
    )

    # 5. Spring-flexure compliant silicone wiping roller centered above spools (+Z)
    roller_r = round(11.5 * scale, 3)
    roller_z = round(shell_z / 2.0 + roller_r + 3.0 - roller_compliance_mm, 3)
    roller_axle_r = 4.0
    roller_name = f"{prefix}_compliant_silicone_roller"
    parts.append(
        PartNode(
            name=roller_name,
            shape=hollow_cylinder_along(round(web_width_mm - 6.0, 3), roller_r, roller_axle_r + 0.4, axis="y"),
            location=loc((0.0, 0.0, roller_z)),
            category="elastomer-study",
            material="silicone_shore30a",
            description="Soft Shore-30A compliant wiping roller carrying fresh continuous web",
            moving=moving,
            color=(0.36, 0.78, 0.84),
            subsystem="wipe_web_cassette",
        )
    )
    roller_axle = f"{prefix}_roller_axle"
    parts.append(
        PartNode(
            name=roller_axle,
            shape=cylinder_along(round(web_width_mm + 16.0, 3), roller_axle_r, axis="y"),
            location=loc((0.0, 0.0, roller_z)),
            category="stock",
            material="steel",
            description="Compliant wiping roller core axle",
            moving=moving,
            color=(0.72, 0.76, 0.80),
            subsystem="wipe_web_cassette",
        )
    )
    contacts.append(ContactRule(roller_name, roller_axle, "sliding", min_clearance_mm=0.25))

    # Twin bored flexure yokes mounted cleanly atop front/rear walls of cassette housing
    arm_h = round((roller_z + 7.0) - (shell_z / 2.0 + 0.2), 3)
    arm_zc = round(shell_z / 2.0 + 0.2 + arm_h / 2.0, 3)
    bore_z_off = round(roller_z - arm_zc, 3)
    arm_y = round(shell_y / 2.0 - wall / 2.0, 3)
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        aname = f"{prefix}_flexure_arm_{side}"
        arm_shape = bored_block(
            round(14.0 * scale, 3),
            4.2,
            arm_h,
            (roller_axle_r + 0.35) * 2.0,
            bore_axis="y",
            bore_offset=(0.0, bore_z_off),
        )
        parts.append(
            PartNode(
                name=aname,
                shape=arm_shape,
                location=loc((0.0, sy * arm_y, arm_zc)),
                category="printable-study",
                material="petg",
                description=f"Bored spring-flexure compliance yoke ({side})",
                moving=moving,
                color=(0.94, 0.68, 0.22),
                subsystem="wipe_web_cassette",
                printable=True,
            )
        )
        contacts.append(ContactRule(aname, roller_axle, "sliding", min_clearance_mm=0.25))
        contacts.append(ContactRule(aname, shell_name, "mating"))

    return parts, contacts
