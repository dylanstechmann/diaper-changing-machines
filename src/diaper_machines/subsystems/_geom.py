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
