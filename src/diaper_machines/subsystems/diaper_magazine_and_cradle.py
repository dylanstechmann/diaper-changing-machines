"""Subsystem 3: Gravity/spring-fed pre-spread diaper magazine, escapement shuttle,
and contoured wrap-wing cradle supporting BOTH ``standard_tabbed`` and
``indexed_cassette`` diaper operating modes."""

from __future__ import annotations

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import cylinder_along, extruded_polygon, hollow_cylinder_along


def build_diaper_magazine(
    *,
    prefix: str = "mag",
    origin: cq.Location | None = None,
    stack_width_x_mm: float = 200.0,
    stack_depth_y_mm: float = 240.0,
    stack_height_z_mm: float = 220.0,
    diaper_mode: str = "standard_tabbed",
    moving: bool = False,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build spring/gravity pre-spread diaper cassette magazine with follower & escapement."""
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    wall = 6.0
    # 1. Outer magazine box with front viewing/dispense slot
    outer = cq.Workplane("XY").box(stack_width_x_mm, stack_depth_y_mm, stack_height_z_mm)
    inner = cq.Workplane("XY").transformed(offset=(0.0, 0.0, wall)).box(
        stack_width_x_mm - 2.0 * wall, stack_depth_y_mm - 2.0 * wall, stack_height_z_mm
    )
    slot = cq.Workplane("XY").transformed(offset=(0.0, -stack_depth_y_mm / 2.0, 0.0)).box(
        stack_width_x_mm * 0.45, 24.0, stack_height_z_mm * 0.65
    )
    housing_shape = outer.cut(inner).cut(slot).val()
    housing_name = f"{prefix}_magazine_housing"
    parts.append(
        PartNode(
            name=housing_name,
            shape=housing_shape,
            location=loc((0.0, 0.0, stack_height_z_mm / 2.0)),
            category="fabricated-study",
            material="petg",
            description=f"Pre-spread diaper magazine housing ({diaper_mode})",
            moving=moving,
            color=(0.88, 0.90, 0.92),
            subsystem="diaper_magazine_and_cradle",
        )
    )

    # 2. Spring-loaded follower plate + centered compression spring envelope inside stack
    follower_name = f"{prefix}_follower_plate"
    follower_w = stack_width_x_mm - (40.0 if diaper_mode == "indexed_cassette" else 18.0)
    parts.append(
        PartNode(
            name=follower_name,
            shape=cq.Workplane("XY").box(follower_w, stack_depth_y_mm - 18.0, 8.0).val(),
            location=loc((0.0, 0.0, 26.0)),
            category="fabricated-study",
            material="pom_acetal",
            description="Spring-biased diaper stack follower plate",
            moving=moving,
            color=(0.62, 0.68, 0.74),
            subsystem="diaper_magazine_and_cradle",
        )
    )
    spring_name = f"{prefix}_follower_spring"
    parts.append(
        PartNode(
            name=spring_name,
            shape=hollow_cylinder_along(15.6, 22.0, 17.0, axis="z"),
            location=loc((0.0, 0.0, wall + 0.2 + 7.8)),
            category="purchased-envelope",
            material="steel",
            description="Magazine follower compression spring envelope",
            moving=moving,
            color=(0.70, 0.74, 0.78),
            subsystem="diaper_magazine_and_cradle",
        )
    )
    contacts.append(ContactRule(spring_name, housing_name, "mating"))
    contacts.append(ContactRule(spring_name, follower_name, "mating"))

    # 3. Single-unit escapement shuttle bar at exit throat
    esc_name = f"{prefix}_escapement_shuttle"
    parts.append(
        PartNode(
            name=esc_name,
            shape=cq.Workplane("XY").box(stack_width_x_mm - 16.0, 22.0, 12.0).val(),
            location=loc((0.0, -stack_depth_y_mm / 2.0 + 18.0, stack_height_z_mm - 14.0)),
            category="printable-study",
            material="pom_acetal",
            description="Single-unit diaper escapement feed bar",
            moving=moving,
            color=(0.92, 0.54, 0.18),
            subsystem="diaper_magazine_and_cradle",
            printable=True,
        )
    )
    contacts.append(ContactRule(housing_name, esc_name, "mating"))

    # 4. Mode-specific cartridge guide rails (indexed_cassette adds twin registration rails)
    if diaper_mode == "indexed_cassette":
        for side, sx in (("left", -1.0), ("right", 1.0)):
            gname = f"{prefix}_index_guide_rail_{side}"
            parts.append(
                PartNode(
                    name=gname,
                    shape=cq.Workplane("XY").box(8.0, 14.0, stack_height_z_mm - 24.0).val(),
                    location=loc((sx * (stack_width_x_mm / 2.0 - 10.2), 0.0, stack_height_z_mm / 2.0)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Indexed cassette registration guide rail ({side})",
                    moving=moving,
                    color=(0.18, 0.54, 0.80),
                    subsystem="diaper_magazine_and_cradle",
                    printable=True,
                )
            )
            contacts.append(ContactRule(housing_name, gname, "mating"))
            contacts.append(ContactRule(follower_name, gname, "mating"))
    else:
        # Standard tabbed mode uses wider friction-pad retention fingers below escapement throat
        for side, sx in (("left", -1.0), ("right", 1.0)):
            fname = f"{prefix}_tab_retainer_finger_{side}"
            parts.append(
                PartNode(
                    name=fname,
                    shape=cq.Workplane("XY").box(18.0, 12.0, 18.0).val(),
                    location=loc((sx * (stack_width_x_mm / 2.0 - 15.2), -stack_depth_y_mm / 2.0 + 12.4, stack_height_z_mm - 34.0)),
                    category="printable-study",
                    material="silicone_shore30a",
                    description=f"Compliant friction retention lip for loose standard tabbed diapers ({side})",
                    moving=moving,
                    color=(0.82, 0.44, 0.52),
                    subsystem="diaper_magazine_and_cradle",
                )
            )
            contacts.append(ContactRule(housing_name, fname, "mating"))

    return parts, contacts


def build_diaper_cradle(
    *,
    prefix: str = "cradle",
    origin: cq.Location | None = None,
    diaper_mode: str = "standard_tabbed",
    wing_fold_deg: float = 0.0,
    moving: bool = True,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build contoured pre-spread diaper apply cradle with dual-mode wrap-wings.

    - ``indexed_cassette``: deterministic bayonet registration pins + 1-DOF curved
      cam wrap-wings collapsing tab seating into a single stroke.
    - ``standard_tabbed``: dual articulated micro-clamp tab grippers + flexible
      alignment side fingers (higher mechanical DOF / complexity).
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    # 1. Contoured elastomer cradle saddle tray (local bottom at z=0)
    saddle_xz = [
        (-68.0, 0.0),
        (68.0, 0.0),
        (76.0, 16.0),
        (52.0, 18.0),
        (26.0, 11.0),
        (-26.0, 11.0),
        (-52.0, 18.0),
        (-76.0, 16.0),
    ]
    saddle_name = f"{prefix}_contoured_saddle"
    parts.append(
        PartNode(
            name=saddle_name,
            shape=extruded_polygon(saddle_xz, 130.0, plane="XZ", centered=True),
            location=loc((0.0, 0.0, 0.0)),
            category="printable-study",
            material="petg",
            description=f"Contoured pre-spread diaper cradle tray ({diaper_mode})",
            moving=moving,
            color=(0.24, 0.56, 0.78),
            subsystem="diaper_magazine_and_cradle",
            printable=True,
        )
    )

    # 2. Curved wrap-wings on Front (-Y) and Rear (+Y) sides rotating upward with wing_fold_deg
    wing_len_x = 122.0
    wing_span_y = 48.0
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        wname = f"{prefix}_wrap_wing_{side}"
        # Profile in YZ plane pivoted near upper saddle edge (z=16) so upward fold clears saddle!
        # Right-hand rule around +X: +rot rotates +Y -> +Z (upward fold for rear wing),
        # -rot rotates -Y -> +Z (upward fold for front wing).
        if sy > 0:
            poly_yz = [(0.0, -6.0), (wing_span_y, 0.0), (wing_span_y, 7.0), (6.0, 3.0), (0.0, 2.0)]
            rot = abs(wing_fold_deg)
        else:
            poly_yz = [(0.0, -6.0), (0.0, 2.0), (-6.0, 3.0), (-wing_span_y, 7.0), (-wing_span_y, 0.0)]
            rot = -abs(wing_fold_deg)
        wing_shape = extruded_polygon(poly_yz, wing_len_x, plane="YZ", centered=True)
        wing_loc = loc((0.0, sy * 66.8, 16.0), rot_axis=(1.0, 0.0, 0.0), rot_deg=rot)
        parts.append(
            PartNode(
                name=wname,
                shape=wing_shape,
                location=wing_loc,
                category="elastomer-study" if diaper_mode == "standard_tabbed" else "printable-study",
                material="silicone_shore30a" if diaper_mode == "standard_tabbed" else "petg",
                description=f"Compliant diaper wrap-wing ({side}, fold={wing_fold_deg:.1f} deg, {diaper_mode})",
                moving=moving,
                color=(0.30, 0.74, 0.68) if diaper_mode == "indexed_cassette" else (0.78, 0.52, 0.62),
                subsystem="diaper_magazine_and_cradle",
                printable=(diaper_mode == "indexed_cassette"),
            )
        )
        contacts.append(ContactRule(saddle_name, wname, "mating", note="Wing hinged at saddle edge"))

        if diaper_mode == "indexed_cassette":
            # Deterministic registration bayonet pins seated flush atop rotated wrap-wing
            for end, sx in (("a", -1.0), ("b", 1.0)):
                pname = f"{prefix}_index_pin_{side}_{end}"
                parts.append(
                    PartNode(
                        name=pname,
                        shape=cylinder_along(14.0, 3.6, axis="z"),
                        location=compose_locations(wing_loc, make_location((sx * 42.0, sy * (wing_span_y * 0.65), 7.5 + 7.0))),
                        category="stock",
                        material="pom_acetal",
                        description=f"Registration notch bayonet pin ({side}_{end}) for indexed_cassette mode",
                        moving=moving,
                        color=(0.94, 0.64, 0.16),
                        subsystem="diaper_magazine_and_cradle",
                    )
                )
                contacts.append(ContactRule(wname, pname, "mating"))
        else:
            # Standard commercial tabbed mode: articulated micro-clamp tab grippers flush atop rotated wing
            for end, sx in (("a", -1.0), ("b", 1.0)):
                gname = f"{prefix}_tab_micro_clamp_{side}_{end}"
                clamp_shape = cq.Workplane("XY").box(22.0, 14.0, 12.0).val()
                parts.append(
                    PartNode(
                        name=gname,
                        shape=clamp_shape,
                        location=compose_locations(wing_loc, make_location((sx * 38.0, sy * (wing_span_y * 0.72), 7.5 + 6.0))),
                        category="printable-study",
                        material="pom_acetal",
                        description=f"Articulated spring micro-clamp tab gripper ({side}_{end}) for standard_tabbed mode",
                        moving=moving,
                        color=(0.86, 0.34, 0.42),
                        subsystem="diaper_magazine_and_cradle",
                        printable=True,
                    )
                )
                contacts.append(ContactRule(wname, gname, "mating"))

    return parts, contacts
