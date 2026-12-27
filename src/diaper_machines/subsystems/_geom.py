"""Clean, fast B-Rep primitive helpers for shared mechanical subsystems."""

from __future__ import annotations

from functools import lru_cache
import math
from typing import Iterable

import cadquery as cq


def _dedup_polyline(points_2d: Iterable[tuple[float, float]], tol: float = 1e-6) -> list[tuple[float, float]]:
    """Remove consecutive coincident points (including wrap-around) so OCCT makeLine never fails."""
    cleaned: list[tuple[float, float]] = []
    for x, y in points_2d:
        pt = (round(float(x), 7), round(float(y), 7))
        if not cleaned or math.hypot(pt[0] - cleaned[-1][0], pt[1] - cleaned[-1][1]) > tol:
            cleaned.append(pt)
    if len(cleaned) > 1 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) <= tol:
        cleaned.pop()
    return cleaned


@lru_cache(maxsize=512)
def box_solid(x_mm: float, y_mm: float, z_mm: float) -> cq.Shape:
    """Cached rectangular box centered at origin (preserves stable object identity for ShapeCache)."""
    return cq.Workplane("XY").box(round(float(x_mm), 6), round(float(y_mm), 6), round(float(z_mm), 6)).val()


@lru_cache(maxsize=512)
def hollow_tube(length_mm: float, width_mm: float, wall_mm: float, axis: str = "z", height_mm: float | None = None) -> cq.Shape:
    """Hollow rectangular/square structural tube centered at origin."""
    h = height_mm if height_mm is not None else width_mm
    if axis == "x":
        outer = (length_mm, width_mm, h)
        inner = (length_mm + 2.0, width_mm - 2.0 * wall_mm, h - 2.0 * wall_mm)
    elif axis == "y":
        outer = (width_mm, length_mm, h)
        inner = (width_mm - 2.0 * wall_mm, length_mm + 2.0, h - 2.0 * wall_mm)
    else:
        outer = (width_mm, h, length_mm)
        inner = (width_mm - 2.0 * wall_mm, h - 2.0 * wall_mm, length_mm + 2.0)
    return cq.Workplane("XY").box(*outer).cut(cq.Workplane("XY").box(*inner)).val()


@lru_cache(maxsize=512)
def bored_block(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    bore_dia_mm: float,
    bore_axis: str = "x",
    bore_offset: tuple[float, float] = (0.0, 0.0),
) -> cq.Shape:
    """Prismatic bearing/support block with a clean through-bore along x, y, or z."""
    base = cq.Workplane("XY").box(x_mm, y_mm, z_mm)
    plane = {"x": "YZ", "y": "XZ", "z": "XY"}[bore_axis]
    span = {"x": x_mm, "y": y_mm, "z": z_mm}[bore_axis] + 2.0
    bore = cq.Workplane(plane).center(*bore_offset).circle(bore_dia_mm / 2.0).extrude(span, both=True)
    return base.cut(bore).val()


@lru_cache(maxsize=512)
def cylinder_along(length_mm: float, radius_mm: float, axis: str = "z") -> cq.Shape:
    """Solid cylinder centered at origin aligned along x, y, or z."""
    plane = {"x": "YZ", "y": "XZ", "z": "XY"}[axis]
    return cq.Workplane(plane).circle(radius_mm).extrude(length_mm / 2.0, both=True).val()


@lru_cache(maxsize=512)
def hollow_cylinder_along(length_mm: float, outer_r_mm: float, inner_r_mm: float, axis: str = "z") -> cq.Shape:
    """Hollow cylindrical sleeve/spool centered at origin."""
    plane = {"x": "YZ", "y": "XZ", "z": "XY"}[axis]
    return (
        cq.Workplane(plane)
        .circle(outer_r_mm)
        .circle(inner_r_mm)
        .extrude(length_mm / 2.0, both=True)
        .val()
    )


@lru_cache(maxsize=512)
def _extruded_polygon_cached(
    pts: tuple[tuple[float, float], ...],
    thickness_mm: float,
    plane: str,
    centered: bool,
    holes: tuple[tuple[float, float, float], ...],
) -> cq.Shape:
    wp = cq.Workplane(plane).polyline(list(pts)).close()
    solid = wp.extrude(thickness_mm / 2.0, both=True) if centered else wp.extrude(thickness_mm)
    for hx, hy, dia in holes:
        cut = (
            cq.Workplane(plane)
            .center(float(hx), float(hy))
            .circle(float(dia) / 2.0)
            .extrude(thickness_mm + 4.0, both=True)
        )
        solid = solid.cut(cut)
    return solid.val()


def extruded_polygon(
    points_2d: Iterable[tuple[float, float]],
    thickness_mm: float,
    *,
    plane: str = "XY",
    centered: bool = True,
    holes_2d: Iterable[tuple[float, float, float]] = (),
) -> cq.Shape:
    """Extrude a 2D closed polygon on XY/XZ/YZ with optional circular through-holes (x, y, dia)."""
    pts = tuple(_dedup_polyline(points_2d))
    holes = tuple((round(float(hx), 6), round(float(hy), 6), round(float(d), 6)) for hx, hy, d in holes_2d)
    return _extruded_polygon_cached(pts, round(float(thickness_mm), 6), plane, centered, holes)


def dogbone_link_profile(
    length_mm: float,
    end_radius_mm: float,
    waist_half_width_mm: float,
    arc_segments: int = 10,
) -> list[tuple[float, float]]:
    """Generate a clean 2D polygon outline for a pin-to-pin linkage bar (0,0) -> (L,0)."""
    pts: list[tuple[float, float]] = []
    for i in range(arc_segments + 1):
        a = -math.pi / 2.0 + math.pi * i / arc_segments
        pts.append((length_mm + end_radius_mm * math.cos(a), end_radius_mm * math.sin(a)))
    if length_mm > 2.4 * end_radius_mm:
        pts.append((length_mm - end_radius_mm * 0.9, waist_half_width_mm))
        pts.append((end_radius_mm * 0.9, waist_half_width_mm))
    for i in range(arc_segments + 1):
        a = math.pi / 2.0 + math.pi * i / arc_segments
        pts.append((end_radius_mm * math.cos(a), end_radius_mm * math.sin(a)))
    if length_mm > 2.4 * end_radius_mm:
        pts.append((end_radius_mm * 0.9, -waist_half_width_mm))
        pts.append((length_mm - end_radius_mm * 0.9, -waist_half_width_mm))
    return _dedup_polyline(pts)


def ratchet_wheel_profile(
    outer_r_mm: float,
    root_r_mm: float,
    teeth: int = 16,
) -> list[tuple[float, float]]:
    """Asymmetric sawtooth ratchet wheel 2D polygon centered at (0, 0)."""
    pts: list[tuple[float, float]] = []
    step = 2.0 * math.pi / teeth
    for i in range(teeth):
        a0 = i * step
        a_tip = a0 + 0.14 * step
        a_ramp = a0 + 0.92 * step
        pts.append((root_r_mm * math.cos(a0), root_r_mm * math.sin(a0)))
        pts.append((outer_r_mm * math.cos(a_tip), outer_r_mm * math.sin(a_tip)))
        pts.append((root_r_mm * math.cos(a_ramp), root_r_mm * math.sin(a_ramp)))
    return _dedup_polyline(pts)


def stadium_2d(length_x_mm: float, width_y_mm: float, segments: int = 10) -> list[tuple[float, float]]:
    """Smooth rounded-rectangle (stadium) polygon centered at (0,0), oriented along major axis."""
    pts: list[tuple[float, float]] = []
    if length_x_mm >= width_y_mm:
        r = width_y_mm / 2.0
        dx = max(0.0, length_x_mm / 2.0 - r)
        for i in range(segments + 1):
            a = -math.pi / 2.0 + math.pi * i / segments
            pts.append((dx + r * math.cos(a), r * math.sin(a)))
        for i in range(segments + 1):
            a = math.pi / 2.0 + math.pi * i / segments
            pts.append((-dx + r * math.cos(a), r * math.sin(a)))
    else:
        r = length_x_mm / 2.0
        dy = max(0.0, width_y_mm / 2.0 - r)
        for i in range(segments + 1):
            a = 0.0 + math.pi * i / segments
            pts.append((r * math.cos(a), dy + r * math.sin(a)))
        for i in range(segments + 1):
            a = math.pi + math.pi * i / segments
            pts.append((r * math.cos(a), -dy + r * math.sin(a)))
    return _dedup_polyline(pts)


def rect_2d(w: float, h: float) -> list[tuple[float, float]]:
    """Axis-aligned rectangle polygon centered at (0, 0) for 2D DXF export."""
    hw, hh = w / 2.0, h / 2.0
    return [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]


def rect_at_2d(cx: float, cy: float, w: float, h: float) -> list[tuple[float, float]]:
    """Axis-aligned rectangle polygon centered at (cx, cy) for 2D DXF cutouts."""
    hw, hh = w / 2.0, h / 2.0
    return [(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]


def rounded_rect_2d(w: float, h: float, r: float, arc_steps: int = 5) -> list[tuple[float, float]]:
    """Rounded rectangle 2D polyline centered at (0, 0) for multi-layer R2010 DXF export."""
    hw, hh = w / 2.0, h / 2.0
    rr = min(r, hw * 0.45, hh * 0.45)
    corners = [
        (hw - rr, -hh + rr, -math.pi / 2.0, 0.0),
        (hw - rr, hh - rr, 0.0, math.pi / 2.0),
        (-hw + rr, hh - rr, math.pi / 2.0, math.pi),
        (-hw + rr, -hh + rr, math.pi, 1.5 * math.pi),
    ]
    pts: list[tuple[float, float]] = []
    for cx, cy, a0, a1 in corners:
        for i in range(arc_steps + 1):
            ang = a0 + (a1 - a0) * (i / arc_steps)
            pts.append((round(cx + rr * math.cos(ang), 4), round(cy + rr * math.sin(ang), 4)))
    return pts


def pocket_grid_2d(
    w: float,
    h: float,
    *,
    rim: float,
    rib: float,
    n_x: int = 3,
    n_y: int = 2,
) -> list[list[tuple[float, float]]]:
    """2D rectangular pocket grid matching ``pocketed_plate()`` for DXF ``INNER_CUTOUTS``."""
    inner_x = w - 2.0 * rim
    inner_y = h - 2.0 * rim
    cx_w = (inner_x - (n_x - 1) * rib) / n_x
    cy_h = (inner_y - (n_y - 1) * rib) / n_y
    x0 = -inner_x / 2.0
    y0 = -inner_y / 2.0
    out: list[list[tuple[float, float]]] = []
    for ix in range(n_x):
        for iy in range(n_y):
            pcx = x0 + ix * (cx_w + rib) + cx_w / 2.0
            pcy = y0 + iy * (cy_h + rib) + cy_h / 2.0
            out.append(rect_at_2d(pcx, pcy, cx_w, cy_h))
    return out


@lru_cache(maxsize=512)
def rounded_plate(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    corner_r_mm: float = 8.0,
) -> cq.Shape:
    """Rectangular plate with chamfered/rounded vertical corners centered at origin."""
    r = min(corner_r_mm, min(x_mm, y_mm) * 0.25)
    hx = x_mm / 2.0
    hy = y_mm / 2.0
    pts = (
        (-hx + r, -hy),
        (hx - r, -hy),
        (hx, -hy + r),
        (hx, hy - r),
        (hx - r, hy),
        (-hx + r, hy),
        (-hx, hy - r),
        (-hx, -hy + r),
    )
    return _extruded_polygon_cached(pts, round(float(z_mm), 6), "XY", True, ())


@lru_cache(maxsize=512)
def pocketed_plate(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    *,
    corner_r_mm: float = 8.0,
    rim_mm: float = 28.0,
    skin_t_mm: float = 4.0,
    n_x: int = 3,
    n_y: int = 2,
    rib_mm: float = 14.0,
    pocket_from: str = "bottom",
) -> cq.Shape:
    """Lightweight ribbed/pocketed structural plate preserving exact outer bounding box and solid mating rim."""
    x_f = round(float(x_mm), 6)
    y_f = round(float(y_mm), 6)
    z_f = round(float(z_mm), 6)
    skin_f = round(float(skin_t_mm), 6)
    rim_f = round(float(rim_mm), 6)
    rib_f = round(float(rib_mm), 6)

    base = rounded_plate(x_f, y_f, z_f, corner_r_mm=round(float(corner_r_mm), 6))
    p_depth = z_f - skin_f
    inner_x = x_f - 2.0 * rim_f
    inner_y = y_f - 2.0 * rim_f
    nx = max(1, int(n_x))
    ny = max(1, int(n_y))
    cell_x = (inner_x - (nx - 1) * rib_f) / nx
    cell_y = (inner_y - (ny - 1) * rib_f) / ny
    if p_depth < 1.8 or cell_x < 14.0 or cell_y < 14.0:
        return base

    cut_h = p_depth + 2.0
    if pocket_from == "top":
        z_ctr = (z_f / 2.0) + 1.0 - cut_h / 2.0
    else:
        z_ctr = (-z_f / 2.0) - 1.0 + cut_h / 2.0

    wp = cq.Workplane("XY").add(base)
    x0 = -inner_x / 2.0
    y0 = -inner_y / 2.0
    for ix in range(nx):
        cx = x0 + ix * (cell_x + rib_f) + cell_x / 2.0
        for iy in range(ny):
            cy = y0 + iy * (cell_y + rib_f) + cell_y / 2.0
            pocket = cq.Workplane("XY").transformed(offset=(cx, cy, z_ctr)).box(cell_x, cell_y, cut_h)
            wp = wp.cut(pocket)
    return wp.val()


@lru_cache(maxsize=512)
def hollow_cabinet_box(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    *,
    wall_mm: float = 4.0,
    corner_r_mm: float = 8.0,
    open_face: str = "bottom",
    flange_mm: float = 20.0,
) -> cq.Shape:
    """Single-shell watertight hollow sheet-metal enclosure with an integral mounting flange."""
    x_f = round(float(x_mm), 6)
    y_f = round(float(y_mm), 6)
    z_f = round(float(z_mm), 6)
    w_f = round(float(wall_mm), 6)
    fl_f = max(w_f, round(float(flange_mm), 6))

    base = rounded_plate(x_f, y_f, z_f, corner_r_mm=round(float(corner_r_mm), 6))
    cav_x = x_f - 2.0 * w_f
    cav_y = y_f - 2.0 * w_f
    cav_z = z_f - 2.0 * w_f
    if cav_x < 10.0 or cav_y < 10.0 or cav_z < 8.0:
        return base

    wp = cq.Workplane("XY").add(base)
    if open_face == "bottom":
        op_x = x_f - 2.0 * fl_f
        op_y = y_f - 2.0 * fl_f
        if op_x >= 10.0 and op_y >= 10.0:
            main_cav = cq.Workplane("XY").box(cav_x, cav_y, cav_z)
            throat_h = w_f + 4.0
            throat = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -z_f / 2.0 - 2.0 + throat_h / 2.0)).box(
                op_x, op_y, throat_h
            )
            wp = wp.cut(main_cav).cut(throat)
        else:
            cut_h = z_f - w_f + 2.0
            cav = cq.Workplane("XY").transformed(offset=(0.0, 0.0, -z_f / 2.0 - 2.0 + cut_h / 2.0)).box(
                cav_x, cav_y, cut_h
            )
            wp = wp.cut(cav)
    elif open_face == "rear":
        op_x = x_f - 2.0 * fl_f
        op_z = z_f - 2.0 * fl_f
        if op_x >= 10.0 and op_z >= 10.0:
            main_cav = cq.Workplane("XY").box(cav_x, cav_y, cav_z)
            throat_d = w_f + 4.0
            throat = cq.Workplane("XY").transformed(offset=(0.0, y_f / 2.0 + 2.0 - throat_d / 2.0, 0.0)).box(
                op_x, throat_d, op_z
            )
            wp = wp.cut(main_cav).cut(throat)
        else:
            cut_d = y_f - w_f + 2.0
            cav = cq.Workplane("XY").transformed(offset=(0.0, y_f / 2.0 + 2.0 - cut_d / 2.0, 0.0)).box(
                cav_x, cut_d, cav_z
            )
            wp = wp.cut(cav)
    elif open_face == "right":
        op_y = y_f - 2.0 * fl_f
        op_z = z_f - 2.0 * fl_f
        if op_y >= 10.0 and op_z >= 10.0:
            main_cav = cq.Workplane("XY").box(cav_x, cav_y, cav_z)
            throat_w = w_f + 4.0
            throat = cq.Workplane("XY").transformed(offset=(x_f / 2.0 + 2.0 - throat_w / 2.0, 0.0, 0.0)).box(
                throat_w, op_y, op_z
            )
            wp = wp.cut(main_cav).cut(throat)
        else:
            cut_w = x_f - w_f + 2.0
            cav = cq.Workplane("XY").transformed(offset=(x_f / 2.0 + 2.0 - cut_w / 2.0, 0.0, 0.0)).box(
                cut_w, cav_y, cav_z
            )
            wp = wp.cut(cav)
    else:
        raise ValueError(f"Unsupported open_face: {open_face!r}")
    return wp.val()


@lru_cache(maxsize=256)
def pocketed_disc(
    radius_mm: float,
    thickness_mm: float,
    *,
    skin_t_mm: float = 4.5,
    rim_mm: float = 100.0,
    hub_r_mm: float = 180.0,
    n_sectors: int = 6,
    spoke_w_mm: float = 44.0,
) -> cq.Shape:
    """Underside-pocketed circular deck plate preserving solid top skin, center hub, outer rim, and radial spokes."""
    r_f = round(float(radius_mm), 6)
    t_f = round(float(thickness_mm), 6)
    skin_f = round(float(skin_t_mm), 6)
    r_in = round(float(hub_r_mm), 6)
    r_out = round(float(r_f - rim_mm), 6)
    p_depth = t_f - skin_f

    base = cylinder_along(t_f, r_f, axis="z")
    if p_depth < 2.0 or r_out - r_in < 40.0 or n_sectors < 3:
        return base

    cut_h = p_depth + 2.0
    z_bot = -t_f / 2.0 - 2.0
    step = 2.0 * math.pi / float(n_sectors)
    wp = cq.Workplane("XY").add(base)
    half_spoke = float(spoke_w_mm) * 0.5

    for idx in range(n_sectors):
        a0 = idx * step
        a1 = (idx + 1) * step
        da_in = math.asin(min(0.42, half_spoke / max(r_in, 1.0)))
        da_out = math.asin(min(0.42, half_spoke / max(r_out, 1.0)))
        b0_in, b1_in = a0 + da_in, a1 - da_in
        b0_out, b1_out = a0 + da_out, a1 - da_out
        if b1_in <= b0_in + 0.04 or b1_out <= b0_out + 0.04:
            continue
        pts: list[tuple[float, float]] = []
        n_arc = 5
        for k in range(n_arc + 1):
            a = b0_out + (b1_out - b0_out) * (k / float(n_arc))
            pts.append((r_out * math.cos(a), r_out * math.sin(a)))
        for k in range(n_arc, -1, -1):
            a = b0_in + (b1_in - b0_in) * (k / float(n_arc))
            pts.append((r_in * math.cos(a), r_in * math.sin(a)))
        sector = (
            cq.Workplane("XY")
            .workplane(offset=z_bot)
            .polyline(_dedup_polyline(pts))
            .close()
            .extrude(cut_h)
        )
        wp = wp.cut(sector)
    return wp.val()


@lru_cache(maxsize=256)
def clevis_yoke(
    width_x_mm: float,
    depth_y_mm: float,
    height_z_mm: float,
    slot_y_mm: float,
    pin_dia_mm: float,
    *,
    slot_depth_z_mm: float = 14.0,
    pin_z_offset_mm: float = 4.0,
) -> cq.Shape:
    """Machined forked clevis rod-end centered at origin: fork opens toward +Z, pin bore runs along Y."""
    wx = round(float(width_x_mm), 6)
    dy = round(float(depth_y_mm), 6)
    hz = round(float(height_z_mm), 6)
    sy = round(float(slot_y_mm), 6)
    pd = round(float(pin_dia_mm), 6)
    sd = round(float(slot_depth_z_mm), 6)
    pz = round(float(pin_z_offset_mm), 6)

    body = cq.Workplane("XY").box(wx, dy, hz)
    slot_h = sd + 2.0
    slot = cq.Workplane("XY").transformed(offset=(0.0, 0.0, hz / 2.0 + 1.0 - slot_h / 2.0)).box(
        wx + 4.0, sy, slot_h
    )
    bore = cq.Workplane("XZ").center(0.0, pz).circle(pd / 2.0).extrude(dy + 4.0, both=True)
    return body.cut(slot).cut(bore).val()


def _orient_axis_shape(shape: cq.Shape, axis: str) -> cq.Shape:
    """Rotate a canonical Z-axis primitive onto 'x', 'y', or 'z'."""
    ax = axis.lower()
    if ax == "z":
        return shape
    if ax == "y":
        return shape.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0)
    if ax == "x":
        return shape.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 90.0)
    raise ValueError(f"Unsupported axis: {axis!r}")


@lru_cache(maxsize=256)
def pillow_block_bearing(
    bore_dia_mm: float,
    housing_od_mm: float,
    width_along_axis_mm: float,
    base_span_mm: float,
    center_height_mm: float,
    *,
    base_t_mm: float = 8.0,
    axis: str = "y",
) -> cq.Shape:
    """Mounted UCP / flanged pillow-block bearing centered at bore origin, foot bottom at -center_height_mm (Z)."""
    bd = round(float(bore_dia_mm), 6)
    od = round(float(housing_od_mm), 6)
    w_ax = round(float(width_along_axis_mm), 6)
    span = round(float(base_span_mm), 6)
    ch = round(float(center_height_mm), 6)
    bt = round(float(base_t_mm), 6)
    ax = axis.lower()
    if ax not in ("x", "y"):
        raise ValueError("pillow_block_bearing supports horizontal bore axis 'x' or 'y'")

    # Build canonical bore along Y (so X is lateral base span, Z is vertical height)
    ring = cq.Workplane("XZ").circle(od / 2.0).extrude(w_ax / 2.0, both=True)
    neck_h = max(4.0, ch - bt * 0.5)
    neck = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -neck_h / 2.0))
        .box(od * 0.88, w_ax * 0.92, neck_h)
    )
    base = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -ch + bt / 2.0))
        .box(span, w_ax, bt)
    )
    solid = ring.union(neck).union(base)
    # Bore through Y and two vertical mounting bolt holes on base ears
    bore = cq.Workplane("XZ").circle(bd / 2.0).extrude(w_ax + 6.0, both=True)
    solid = solid.cut(bore)
    ear_x = max(od * 0.5 + 5.0, span * 0.38)
    bolt_r = min(3.2, max(2.0, bt * 0.35))
    if ear_x + bolt_r + 2.0 < span * 0.5:
        for sx in (-1.0, 1.0):
            hole = (
                cq.Workplane("XY")
                .center(sx * ear_x, 0.0)
                .circle(bolt_r)
                .extrude(ch * 2.0 + 4.0, both=True)
            )
            solid = solid.cut(hole)
    val = solid.val()
    if ax == "x":
        val = val.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 90.0)
    return val


@lru_cache(maxsize=256)
def shaft_support_sk(
    shaft_dia_mm: float,
    center_height_mm: float,
    *,
    base_span_mm: float = 52.0,
    thickness_mm: float = 16.0,
    base_t_mm: float = 8.0,
    axis: str = "x",
) -> cq.Shape:
    """Standard SK-series aluminum linear shaft end-support block centered at bore origin, base at z=-center_height_mm."""
    sd = round(float(shaft_dia_mm), 6)
    ch = round(float(center_height_mm), 6)
    span = round(float(base_span_mm), 6)
    th = round(float(thickness_mm), 6)
    bt = round(float(base_t_mm), 6)
    ax = axis.lower()
    if ax not in ("x", "y"):
        raise ValueError("shaft_support_sk supports horizontal shaft axis 'x' or 'y'")

    # Canonical shaft along Y: upright tower in X-Z, base spanning X
    tower_w = max(sd + 14.0, span * 0.52)
    tower_top = sd * 0.5 + 10.0
    tower_h = ch + tower_top
    tower = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -ch + tower_h / 2.0))
        .box(tower_w, th, tower_h)
    )
    base = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -ch + bt / 2.0))
        .box(span, th, bt)
    )
    solid = tower.union(base)
    bore = cq.Workplane("XZ").circle(sd / 2.0).extrude(th + 6.0, both=True)
    # Top clamping split relief slot
    slot = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, sd * 0.25 + tower_top * 0.5))
        .box(2.0, th + 4.0, tower_top + sd * 0.5)
    )
    solid = solid.cut(bore).cut(slot)
    ear_x = max(tower_w * 0.5 + 4.5, span * 0.39)
    if ear_x + 4.0 < span * 0.5:
        for sx in (-1.0, 1.0):
            hole = (
                cq.Workplane("XY")
                .center(sx * ear_x, 0.0)
                .circle(2.8)
                .extrude(ch * 2.0 + 4.0, both=True)
            )
            solid = solid.cut(hole)
    val = solid.val()
    if ax == "x":
        val = val.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 90.0)
    return val


@lru_cache(maxsize=256)
def flanged_motor_mount(
    nema_size_mm: float = 42.0,
    body_len_mm: float = 46.0,
    shaft_dia_mm: float = 6.0,
    shaft_len_mm: float = 20.0,
    *,
    flange_t_mm: float = 6.0,
    axis: str = "z",
) -> cq.Shape:
    """NEMA stepper motor with mounting flange plate at z=0, motor body toward -axis, output shaft toward +axis."""
    ns = round(float(nema_size_mm), 6)
    bl = round(float(body_len_mm), 6)
    sd = round(float(shaft_dia_mm), 6)
    sl = round(float(shaft_len_mm), 6)
    ft = round(float(flange_t_mm), 6)

    # Canonical along Z: flange spans [-ft, 0], body spans [-ft - bl, -ft], pilot + shaft toward +Z
    flange = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -ft / 2.0))
        .box(ns + 8.0, ns + 8.0, ft)
    )
    body = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -ft - bl / 2.0))
        .box(ns, ns, bl)
    )
    pilot_r = min(ns * 0.32, 19.0)
    pilot = cq.Workplane("XY").circle(pilot_r).extrude(2.5)
    shaft = cq.Workplane("XY").circle(sd / 2.0).extrude(sl)
    solid = flange.union(body).union(pilot).union(shaft)
    return _orient_axis_shape(solid.val(), axis)


@lru_cache(maxsize=256)
def timing_pulley(
    pitch_dia_mm: float = 26.0,
    width_mm: float = 14.0,
    bore_dia_mm: float = 8.0,
    *,
    flange_margin_mm: float = 3.5,
    flange_t_mm: float = 2.0,
    axis: str = "z",
) -> cq.Shape:
    """Flanged GT2/HTD timing pulley or belt idler centered at origin with central bore along axis."""
    pd = round(float(pitch_dia_mm), 6)
    w = round(float(width_mm), 6)
    bd = round(float(bore_dia_mm), 6)
    fm = round(float(flange_margin_mm), 6)
    ft = round(float(flange_t_mm), 6)

    core = cq.Workplane("XY").circle(pd / 2.0).extrude(w / 2.0, both=True)
    fl_r = pd / 2.0 + fm
    fl_top = (
        cq.Workplane("XY")
        .workplane(offset=w / 2.0 - ft)
        .circle(fl_r)
        .extrude(ft)
    )
    fl_bot = (
        cq.Workplane("XY")
        .workplane(offset=-w / 2.0)
        .circle(fl_r)
        .extrude(ft)
    )
    solid = core.union(fl_top).union(fl_bot)
    if bd >= 2.0 and bd < pd - 3.0:
        bore = cq.Workplane("XY").circle(bd / 2.0).extrude(w + 4.0, both=True)
        solid = solid.cut(bore)
    return _orient_axis_shape(solid.val(), axis)


@lru_cache(maxsize=256)
def hinge_knuckle(
    outer_dia_mm: float = 18.0,
    pin_dia_mm: float = 8.0,
    length_mm: float = 26.0,
    *,
    leaf_w_mm: float = 24.0,
    leaf_t_mm: float = 5.0,
    axis: str = "x",
) -> cq.Shape:
    """Machined barrel hinge knuckle with integral mounting leaf tang (+Y in canonical X-axis orientation)."""
    od = round(float(outer_dia_mm), 6)
    pd = round(float(pin_dia_mm), 6)
    ln = round(float(length_mm), 6)
    lw = round(float(leaf_w_mm), 6)
    lt = round(float(leaf_t_mm), 6)

    # Canonical pin axis along Z, mounting leaf protruding along +X
    barrel = cq.Workplane("XY").circle(od / 2.0).extrude(ln / 2.0, both=True)
    leaf = (
        cq.Workplane("XY")
        .transformed(offset=(od * 0.35 + lw * 0.5, 0.0, 0.0))
        .box(lw, lt, ln)
    )
    solid = barrel.union(leaf)
    if pd >= 2.0 and pd < od - 3.0:
        bore = cq.Workplane("XY").circle(pd / 2.0).extrude(ln + 4.0, both=True)
        solid = solid.cut(bore)
    return _orient_axis_shape(solid.val(), axis)


@lru_cache(maxsize=256)
def torsion_spring_barrel(
    outer_dia_mm: float = 22.0,
    inner_dia_mm: float = 12.0,
    length_mm: float = 28.0,
    *,
    tang_len_mm: float = 16.0,
    axis: str = "x",
) -> cq.Shape:
    """Coiled torsion-spring barrel housing with preload tang (single watertight solid for CAD/MuJoCo)."""
    od = round(float(outer_dia_mm), 6)
    id_ = round(float(inner_dia_mm), 6)
    ln = round(float(length_mm), 6)
    tl = round(float(tang_len_mm), 6)

    barrel = cq.Workplane("XY").circle(od / 2.0).extrude(ln / 2.0, both=True)
    # Two radial preload tangs at +/- ends
    tang1 = (
        cq.Workplane("XY")
        .transformed(offset=(od * 0.4 + tl * 0.5, 0.0, ln * 0.38))
        .box(tl, 4.0, 4.0)
    )
    tang2 = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, od * 0.4 + tl * 0.5, -ln * 0.38))
        .box(4.0, tl, 4.0)
    )
    solid = barrel.union(tang1).union(tang2)
    if id_ >= 2.0 and id_ < od - 3.0:
        bore = cq.Workplane("XY").circle(id_ / 2.0).extrude(ln + 4.0, both=True)
        solid = solid.cut(bore)
    return _orient_axis_shape(solid.val(), axis)


@lru_cache(maxsize=128)
def caster_wheel_assembly(
    wheel_dia_mm: float = 44.0,
    wheel_w_mm: float = 18.0,
    mount_h_mm: float = 54.0,
) -> cq.Shape:
    """Compact industrial/luggage caster wheel assembly: top plate flush at z=0, wheel bottom at z=-mount_h_mm."""
    wd = round(float(wheel_dia_mm), 6)
    ww = round(float(wheel_w_mm), 6)
    mh = round(float(mount_h_mm), 6)

    plate_t = 5.0
    plate = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, 0.0, -plate_t / 2.0))
        .box(wd * 0.9, ww + 16.0, plate_t)
    )
    wheel_z = -mh + wd / 2.0
    yoke_h = max(8.0, -plate_t - wheel_z + 6.0)
    yoke_z = -plate_t - yoke_h / 2.0
    fork_l = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, -(ww / 2.0 + 3.0), yoke_z))
        .box(wd * 0.48, 4.0, yoke_h)
    )
    fork_r = (
        cq.Workplane("XY")
        .transformed(offset=(0.0, (ww / 2.0 + 3.0), yoke_z))
        .box(wd * 0.48, 4.0, yoke_h)
    )
    wheel = (
        cq.Workplane("XZ")
        .center(0.0, wheel_z)
        .circle(wd / 2.0)
        .extrude(ww / 2.0, both=True)
    )
    axle = (
        cq.Workplane("XZ")
        .center(0.0, wheel_z)
        .circle(4.0)
        .extrude(ww / 2.0 + 6.5, both=True)
    )
    return plate.union(fork_l).union(fork_r).union(wheel).union(axle).val()


@lru_cache(maxsize=128)
def relief_valve_body(
    body_dia_mm: float = 26.0,
    body_h_mm: float = 42.0,
    port_dia_mm: float = 12.0,
) -> cq.Shape:
    """Mechanical low-pressure relief valve body (flanged base at z=0, spring cap at +z, side vent port along +x)."""
    bd = round(float(body_dia_mm), 6)
    bh = round(float(body_h_mm), 6)
    pd = round(float(port_dia_mm), 6)

    flange = cq.Workplane("XY").circle(bd * 0.72).extrude(6.0)
    stem = cq.Workplane("XY").workplane(offset=6.0).circle(bd * 0.48).extrude(bh - 14.0)
    cap = cq.Workplane("XY").workplane(offset=bh - 8.0).polygon(6, bd * 1.12).extrude(8.0)
    exhaust = (
        cq.Workplane("YZ")
        .center(0.0, bh * 0.52)
        .circle(pd / 2.0)
        .extrude(bd * 0.85)
    )
    return flange.union(stem).union(cap).union(exhaust).val()
