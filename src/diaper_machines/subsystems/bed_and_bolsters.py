"""Subsystem 1: Normalized ergonomic changing bed, tapered side containment bolsters,
sealed cleanout perimeter, optional seamless contoured perineal service window,
and soft cam-elevated under-thigh pelvic tilt bolster."""

from __future__ import annotations

from functools import lru_cache

import cadquery as cq

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import (
    bored_block,
    cylinder_along,
    extruded_polygon,
    pocket_grid_2d,
    pocketed_plate,
    rounded_plate,
    rounded_rect_2d,
    stadium_2d,
)


@lru_cache(maxsize=64)
def _build_deck_plate_shape(
    deck_x: float,
    deck_y: float,
    deck_t: float,
    include_perineal_aperture: bool,
    aperture_center_x_mm: float,
    aperture_length_mm: float,
    aperture_width_mm: float,
) -> cq.Shape:
    """Cached lightweight ribbed/pocketed aluminum bed deck preserving solid top skin & aperture collar."""
    if not include_perineal_aperture:
        return pocketed_plate(
            deck_x,
            deck_y,
            deck_t,
            corner_r_mm=14.0,
            rim_mm=44.0,
            skin_t_mm=4.0,
            n_x=3,
            n_y=2,
            rib_mm=16.0,
            pocket_from="bottom",
        )

    base = rounded_plate(deck_x, deck_y, deck_t, corner_r_mm=14.0)
    wp = cq.Workplane("XY").add(base)

    # Cut clean underside weight-relief pockets strictly outside the perimeter rim and aperture collar ring
    skin_t = 4.0
    p_depth = deck_t - skin_t
    if p_depth >= 2.0:
        rim = 44.0
        rib = 16.0
        inner_y = deck_y - 2.0 * rim
        cell_y = (inner_y - rib) / 2.0
        cut_h = p_depth + 2.0
        z_ctr = (-deck_t / 2.0) - 1.0 + cut_h / 2.0
        ap_x0 = aperture_center_x_mm - aperture_length_mm / 2.0 - 26.0
        ap_x1 = aperture_center_x_mm + aperture_length_mm / 2.0 + 26.0
        x_left = -deck_x / 2.0 + rim
        x_right = deck_x / 2.0 - rim

        if cell_y >= 20.0:
            ys = (-inner_y / 2.0 + cell_y / 2.0, inner_y / 2.0 - cell_y / 2.0)
            for span_x0, span_x1 in ((x_left, ap_x0), (ap_x1, x_right)):
                span_w = span_x1 - span_x0
                if span_w < 24.0:
                    continue
                nx = 2 if span_w >= 240.0 else 1
                cx_w = (span_w - (nx - 1) * rib) / nx
                if cx_w < 20.0:
                    continue
                for ix in range(nx):
                    px = span_x0 + ix * (cx_w + rib) + cx_w / 2.0
                    for py in ys:
                        pocket = cq.Workplane("XY").transformed(offset=(px, py, z_ctr)).box(cx_w, cell_y, cut_h)
                        wp = wp.cut(pocket)

    ap_poly = stadium_2d(aperture_length_mm + 16.0, aperture_width_mm + 16.0, segments=10)
    cut_ap = (
        cq.Workplane("XY")
        .polyline([(x + aperture_center_x_mm, y) for x, y in ap_poly])
        .close()
        .extrude(deck_t + 6.0, both=True)
    )
    return wp.cut(cut_ap).val()


def build_changing_bed(
    *,
    prefix: str = "bed",
    origin: cq.Location | None = None,
    pad_length_mm: float = 820.0,
    pad_width_mm: float = 460.0,
    deck_thickness_mm: float = 16.0,
    deck_material: str = "aluminum_6061",
    mattress_thickness_mm: float = 24.0,
    bolster_height_mm: float = 92.0,
    bolster_base_width_mm: float = 54.0,
    bolster_top_width_mm: float = 28.0,
    include_perineal_aperture: bool = False,
    aperture_center_x_mm: float = 95.0,
    aperture_length_mm: float = 160.0,
    aperture_width_mm: float = 170.0,
    include_thigh_tilt_bolster: bool = False,
    thigh_bolster_x_mm: float = 215.0,
    thigh_tilt_deg: float = 0.0,
    moving_bed: bool = False,
    deck_dxf_name: str | None = None,
) -> tuple[list[PartNode], list[ContactRule]]:
    """Build normalized changing bed in local coords with deck bottom at z=0,
    mattress top at z = deck_thickness_mm + mattress_thickness_mm.

    When ``include_perineal_aperture=True``, cuts a smooth rounded-stadium
    already-open service window with a seamless elastomer perimeter collar
    (zero closing rigid shear edges near skin).
    """
    base_loc = origin or make_location()
    parts: list[PartNode] = []
    contacts: list[ContactRule] = []

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base_loc, make_location(xyz, rot_axis, rot_deg))

    # 1. Ribbed lightweight structural aluminum deck plate with optional aperture cutout
    deck_x = round(float(pad_length_mm + 24.0), 4)
    deck_y = round(float(pad_width_mm + 24.0), 4)
    deck_shape = _build_deck_plate_shape(
        deck_x,
        deck_y,
        round(float(deck_thickness_mm), 4),
        bool(include_perineal_aperture),
        round(float(aperture_center_x_mm), 4),
        round(float(aperture_length_mm), 4),
        round(float(aperture_width_mm), 4),
    )

    deck_name = f"{prefix}_structural_deck"
    deck_color = (0.84, 0.76, 0.64) if deck_material == "birch_ply" else (0.82, 0.85, 0.88)
    deck_dxf_kwargs: dict[str, object] = {}
    if deck_dxf_name:
        deck_dxf_kwargs = {
            "dxf_profile_2d": rounded_rect_2d(deck_x, deck_y, 14.0),
            "dxf_cutouts_2d": (
                [
                    [(x + aperture_center_x_mm, y) for x, y in stadium_2d(aperture_length_mm + 16.0, aperture_width_mm + 16.0, segments=10)]
                ]
                if include_perineal_aperture
                else pocket_grid_2d(deck_x, deck_y, rim=44.0, rib=16.0, n_x=3, n_y=2)
            ),
            "dxf_holes_2d": [
                (sx * (deck_x / 2.0 - 22.0), sy * (deck_y / 2.0 - 22.0), 6.5)
                for sx in (-1.0, 0.0, 1.0)
                for sy in (-1.0, 1.0)
            ],
            "dxf_name": deck_dxf_name,
        }
    parts.append(
        PartNode(
            name=deck_name,
            shape=deck_shape,
            location=loc((0.0, 0.0, deck_thickness_mm / 2.0)),
            category="fabricated-study",
            material=deck_material,
            description=f"Ribbed lightweight changing deck pan ({pad_length_mm:.0f}x{pad_width_mm:.0f} mm nominal pad envelope, {deck_material})",
            moving=moving_bed,
            color=deck_color,
            subsystem="bed_and_bolsters",
            **deck_dxf_kwargs,
        )
    )

    # 2. Sealed cleanout/drain perimeter rail (4 chamfered curb strips on outer deck edge)
    rim_h = 14.0
    rim_t = 10.0
    rim_z = deck_thickness_mm + rim_h / 2.0
    rim_x_span = pad_length_mm + 20.0
    rim_y_span = pad_width_mm + 20.0
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        rname = f"{prefix}_drain_rim_{side}"
        parts.append(
            PartNode(
                name=rname,
                shape=cq.Workplane("XY").box(rim_x_span, rim_t, rim_h).val(),
                location=loc((0.0, sy * (rim_y_span / 2.0 - rim_t / 2.0), rim_z)),
                category="elastomer-study",
                material="pom_acetal",
                description=f"Sealed wipe-clean perimeter curb ({side})",
                moving=moving_bed,
                color=(0.68, 0.74, 0.80),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(deck_name, rname, "mating", note="Curb seated on deck"))

    for side, sx in (("head", -1.0), ("foot", 1.0)):
        rname = f"{prefix}_drain_rim_{side}"
        inner_y = rim_y_span - 2.0 * rim_t - 0.4
        parts.append(
            PartNode(
                name=rname,
                shape=cq.Workplane("XY").box(rim_t, inner_y, rim_h).val(),
                location=loc((sx * (rim_x_span / 2.0 - rim_t / 2.0), 0.0, rim_z)),
                category="elastomer-study",
                material="pom_acetal",
                description=f"Sealed wipe-clean end curb ({side})",
                moving=moving_bed,
                color=(0.68, 0.74, 0.80),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(deck_name, rname, "mating", note="End curb seated on deck"))

    # 3. Seamless contoured elastomer mattress pad (sits cleanly inside bolsters)
    inner_pad_w = pad_width_mm - 2.0 * bolster_base_width_mm - 2.0
    pad_len = pad_length_mm - 6.0
    mattress_shape = rounded_plate(pad_len, inner_pad_w, mattress_thickness_mm, corner_r_mm=10.0)
    if include_perineal_aperture:
        ap_inner = stadium_2d(aperture_length_mm, aperture_width_mm, segments=10)
        cut_m = (
            cq.Workplane("XY")
            .polyline([(x + aperture_center_x_mm, y) for x, y in ap_inner])
            .close()
            .extrude(mattress_thickness_mm + 6.0, both=True)
        )
        mattress_shape = cq.Workplane("XY").add(mattress_shape).cut(cut_m).val()

    mattress_name = f"{prefix}_elastomer_mattress"
    parts.append(
        PartNode(
            name=mattress_name,
            shape=mattress_shape,
            location=loc((0.0, 0.0, deck_thickness_mm + mattress_thickness_mm / 2.0)),
            category="elastomer-study",
            material="pu_foam",
            description="Unclippable seamless washdown closed-cell PU foam changing mattress",
            moving=moving_bed,
            color=(0.82, 0.90, 0.95),
            subsystem="bed_and_bolsters",
        )
    )
    contacts.append(ContactRule(deck_name, mattress_name, "mating", note="Mattress rests on structural deck"))

    # Optional seamless molded elastomer aperture collar (zero rigid sliding pinch slats!)
    if include_perineal_aperture:
        outer_c = stadium_2d(aperture_length_mm + 15.0, aperture_width_mm + 15.0, segments=10)
        inner_c = stadium_2d(aperture_length_mm - 1.0, aperture_width_mm - 1.0, segments=10)
        outer_w = (
            cq.Workplane("XY")
            .polyline([(x, y) for x, y in outer_c])
            .close()
            .extrude(deck_thickness_mm + 2.0)
        )
        inner_w = (
            cq.Workplane("XY")
            .polyline([(x, y) for x, y in inner_c])
            .close()
            .extrude(deck_thickness_mm + 6.0, both=True)
        )
        collar_shape = outer_w.cut(inner_w).val()
        collar_name = f"{prefix}_aperture_soft_collar"
        parts.append(
            PartNode(
                name=collar_name,
                shape=collar_shape,
                location=loc((aperture_center_x_mm, 0.0, -2.0)),
                category="elastomer-study",
                material="pu_foam",
                description="One-piece soft elastomer perineal window collar (zero rigid sliding edges near skin)",
                moving=moving_bed,
                color=(0.68, 0.84, 0.90),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(deck_name, collar_name, "mating", note="Collar seats in deck cutout"))
        contacts.append(ContactRule(mattress_name, collar_name, "mating", note="Collar mates with mattress edge"))

    # 4. Left/Right (Front/Rear in Y) tapered soft containment bolsters (85-100 mm height)
    bolster_len = pad_length_mm - 8.0
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        # Tapered trapezoid profile in YZ plane extruded along X
        # Outer edge vertical against drain rim, inner edge gently sloped inward
        y_outer = sy * (pad_width_mm / 2.0 - 0.5)
        y_inner_bot = sy * (pad_width_mm / 2.0 - bolster_base_width_mm)
        y_inner_top = sy * (pad_width_mm / 2.0 - bolster_top_width_mm)
        pts_yz = [
            (y_outer, 0.0),
            (y_inner_bot, 0.0),
            (y_inner_top, bolster_height_mm),
            (y_outer, bolster_height_mm - 6.0),
        ]
        if sy < 0:
            pts_yz = list(reversed(pts_yz))
        b_shape = extruded_polygon(pts_yz, bolster_len, plane="YZ", centered=True)
        b_name = f"{prefix}_containment_bolster_{side}"
        parts.append(
            PartNode(
                name=b_name,
                shape=b_shape,
                location=loc((0.0, 0.0, deck_thickness_mm)),
                category="elastomer-study",
                material="pu_foam",
                description=f"Tapered soft side containment bolster ({bolster_height_mm:.0f} mm height, {side})",
                moving=moving_bed,
                color=(0.76, 0.86, 0.92),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(deck_name, b_name, "mating", note="Bolster seated on deck"))
        contacts.append(ContactRule(mattress_name, b_name, "mating", note="Bolster adjacent to mattress"))
        contacts.append(ContactRule(f"{prefix}_drain_rim_{side}", b_name, "mating", note="Bolster nested inside rim"))

    # 5. Optional cam-elevated soft under-thigh pelvic tilt bolster (rotates around hinge Y-axis)
    if include_thigh_tilt_bolster:
        tb_width = inner_pad_w - 34.0
        tb_len = 135.0
        tb_thick = 28.0
        hinge_z = deck_thickness_mm + mattress_thickness_mm + 2.5
        # Build bolster extending +X from hinge pivot at (10, 10), with circular heel relief so tilting up clears mattress
        profile_xz = [
            (10.0, 0.5),
            (tb_len, 0.5),
            (tb_len - 8.0, tb_thick),
            (14.0, tb_thick + 8.0),
            (2.0, 14.0),
            (4.0, 4.5),
        ]
        tb_shape = extruded_polygon(
            profile_xz,
            tb_width,
            plane="XZ",
            centered=True,
            holes_2d=[(10.0, 10.0, 10.6)],
        )
        tb_name = f"{prefix}_thigh_tilt_bolster"
        # Pivot bolster cleanly about its bore center (10, 10)
        tb_shape_piv = tb_shape.translate((-10.0, 0.0, -10.0))
        parts.append(
            PartNode(
                name=tb_name,
                shape=tb_shape_piv,
                location=loc((thigh_bolster_x_mm + 10.0, 0.0, hinge_z + 10.0), rot_axis=(0.0, 1.0, 0.0), rot_deg=-abs(thigh_tilt_deg)),
                category="elastomer-study",
                material="pu_foam",
                description=f"Soft contoured under-thigh pelvic tilt bolster (active angle {thigh_tilt_deg:.1f} deg)",
                moving=True,
                color=(0.56, 0.78, 0.86),
                subsystem="bed_and_bolsters",
            )
        )
        # Pivot shaft and twin bored hinge clevis brackets seated cleanly atop mattress/deck
        shaft_name = f"{prefix}_thigh_tilt_pivot_shaft"
        parts.append(
            PartNode(
                name=shaft_name,
                shape=cylinder_along(tb_width + 30.0, 5.0, axis="y"),
                location=loc((thigh_bolster_x_mm + 10.0, 0.0, hinge_z + 10.0)),
                category="stock",
                material="steel",
                description="10 mm stainless pivot shaft for under-thigh tilt bolster",
                moving=moving_bed,
                color=(0.70, 0.74, 0.78),
                subsystem="bed_and_bolsters",
            )
        )
        contacts.append(ContactRule(tb_name, shaft_name, "sliding", min_clearance_mm=0.2))
        contacts.append(ContactRule(tb_name, mattress_name, "mating", note="Thigh bolster rests atop mattress"))
        contacts.append(ContactRule(shaft_name, mattress_name, "mating", note="Pivot shaft clears mattress top"))

        brk_bot = deck_thickness_mm + mattress_thickness_mm + 0.2
        brk_top = hinge_z + 19.0
        brk_h = brk_top - brk_bot
        brk_zc = 0.5 * (brk_bot + brk_top)
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            bkn = f"{prefix}_thigh_pivot_bracket_{side}"
            parts.append(
                PartNode(
                    name=bkn,
                    shape=bored_block(24.0, 10.0, brk_h, 10.5, bore_axis="y", bore_offset=(0.0, (hinge_z + 10.0) - brk_zc)),
                    location=loc((thigh_bolster_x_mm + 10.0, sy * (tb_width / 2.0 + 7.2), brk_zc)),
                    category="printable-study",
                    material="pom_acetal",
                    description=f"Bored under-thigh bolster pivot clevis bracket ({side})",
                    moving=moving_bed,
                    color=(0.40, 0.46, 0.52),
                    subsystem="bed_and_bolsters",
                    printable=True,
                )
            )
            contacts.append(ContactRule(bkn, mattress_name, "mating"))
            contacts.append(ContactRule(bkn, shaft_name, "sliding", min_clearance_mm=0.2))
            contacts.append(ContactRule(bkn, tb_name, "mating"))

    return parts, contacts
