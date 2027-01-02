"""2D True-Polygon CNC/Laser Sheet Nesting & 250x210 mm FDM Build-Plate Packer.

Uses ``shapely`` true-polygon geometry and ``ezdxf`` multi-layer R2010 DXF export
to pack all multi-layer CNC/laser plates (grouped by ``material`` + ``thickness_mm``)
onto standard workshop stock blanks with strict kerf clearance, and packs all
``<= 250 mm`` printable STL footprints onto ``250 x 210 mm`` Prusa-class FDM build
plates across all 10 residential bench-pack machines plus the universal
``BTP-01``–``BTP-08`` test rig.

Hard geometric invariants enforced on every sheet/plate:
1. 100% of DXF plates from the nominal assembly are placed (zero dropped parts).
2. Every placed true polygon lies strictly inside ``[border, W-border] x [border, H-border]``.
3. Pairwise polygon overlap area is ``0.0`` and pairwise polygon distance is
   ``>= kerf_spacing_mm - 1e-3``.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``bench_measurements: []``).
"""

from __future__ import annotations

from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import math
import multiprocessing
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape as xml_escape

import ezdxf
from shapely.affinity import rotate as shp_rotate, translate as shp_translate
from shapely.geometry import Polygon, box as shp_box

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.exploded import EXPLODED_PACK_SPECS
from diaper_machines.core.params import AssemblyGraph, MachinePose, project_root
from diaper_machines.core.registry import get_builder
from diaper_machines.ledger import validate_no_currency, validate_no_host_paths, write_json_clean
from diaper_machines.schemas import BENCH_PACK_MACHINES
from diaper_machines.test_rig.btp_rig_cad import build_btp_test_rig, load_btp_rig_params

SHEET_NESTING_SCHEMA = "diaper-changing-machines/sheet-nesting-summary/1"

FDM_BED_W_MM = 250.0
FDM_BED_H_MM = 210.0
FDM_BORDER_MM = 2.0
FDM_SPACING_MM = 5.0

# Standard workshop raw stock blanks (width_mm, height_mm) ordered small -> large
STANDARD_STOCK_BLANKS_MM: dict[str, tuple[tuple[float, float], ...]] = {
    "birch_ply": ((610.0, 610.0), (1220.0, 610.0), (1220.0, 1220.0)),
    "petg": ((610.0, 610.0), (1220.0, 610.0), (1220.0, 1220.0)),
    "aluminum_6061": ((300.0, 300.0), (600.0, 300.0), (600.0, 600.0), (1220.0, 610.0), (1500.0, 750.0)),
    "steel": ((300.0, 300.0), (600.0, 300.0), (600.0, 600.0), (1220.0, 610.0), (1500.0, 750.0)),
    "pom_acetal": ((300.0, 300.0), (600.0, 300.0), (600.0, 600.0), (1220.0, 610.0)),
    "silicone_shore30a": ((300.0, 300.0), (600.0, 300.0), (600.0, 600.0), (1220.0, 610.0)),
}
DEFAULT_STOCK_BLANKS_MM: tuple[tuple[float, float], ...] = (
    (300.0, 300.0),
    (600.0, 300.0),
    (600.0, 600.0),
    (1220.0, 610.0),
    (1500.0, 750.0),
)

# Material display palette for clean nesting SVG previews
_MAT_COLORS: dict[str, tuple[str, str]] = {
    "aluminum_6061": ("#dbeafe", "#1d4ed8"),
    "steel": ("#e2e8f0", "#334155"),
    "birch_ply": ("#fef3c7", "#92400e"),
    "petg": ("#d1fae5", "#047857"),
    "pom_acetal": ("#ede9fe", "#5b21b6"),
    "silicone_shore30a": ("#fce7f3", "#9d174d"),
    "tpu_95a": ("#ffedd5", "#c2410c"),
}


@dataclass(frozen=True)
class NestPart2D:
    """Normalized 2D part polygon with optional cutouts and hole circles."""

    name: str
    dxf_name: str
    material: str
    thickness_mm: float
    outer_pts: tuple[tuple[float, float], ...]
    cutouts: tuple[tuple[tuple[float, float], ...], ...]
    holes: tuple[tuple[float, float, float], ...]
    polygon: Polygon
    width_mm: float
    height_mm: float
    area_mm2: float


@dataclass(frozen=True)
class PlacedPart2D:
    """A single placed 2D part on a nested sheet/plate."""

    part: NestPart2D
    sheet_index: int
    x_mm: float
    y_mm: float
    rotation_deg: int
    placed_polygon: Polygon
    placed_outer: tuple[tuple[float, float], ...]
    placed_cutouts: tuple[tuple[tuple[float, float], ...], ...]
    placed_holes: tuple[tuple[float, float, float], ...]


def _kerf_and_border(material: str, thickness_mm: float) -> tuple[float, float, str]:
    """Return ``(kerf_spacing_mm, border_mm, process_class)`` for a material/gauge."""
    if material in ("petg", "silicone_shore30a") and thickness_mm <= 4.0:
        return 2.5, 5.0, "laser_or_knife"
    return 4.0, 6.0, "cnc_router_or_waterjet"


def _normalize_polygon_part(
    *,
    name: str,
    dxf_name: str,
    material: str,
    thickness_mm: float,
    outer_raw: list[tuple[float, float]],
    cutouts_raw: list[list[tuple[float, float]]] | None = None,
    holes_raw: list[tuple[float, float, float]] | None = None,
) -> NestPart2D:
    """Translate raw 2D coordinates so outer bbox min sits at ``(0, 0)`` and validate Polygon."""
    pts = [(float(x), float(y)) for x, y in outer_raw]
    if len(pts) < 3:
        raise ValueError(f"Part {name!r} has invalid 2D profile with {len(pts)} vertices")
    min_x = min(x for x, _ in pts)
    min_y = min(y for _, y in pts)
    max_x = max(x for x, _ in pts)
    max_y = max(y for _, y in pts)

    outer_norm = tuple((round(x - min_x, 4), round(y - min_y, 4)) for x, y in pts)
    poly = Polygon(outer_norm)
    if not poly.is_valid:
        poly = poly.buffer(0.0)
    if poly.is_empty or poly.area <= 1e-4:
        raise ValueError(f"Part {name!r} produced degenerate 2D polygon (area={poly.area})")
    if poly.geom_type == "MultiPolygon":
        poly = max(poly.geoms, key=lambda g: g.area)

    cutouts_norm: list[tuple[tuple[float, float], ...]] = []
    for c in cutouts_raw or []:
        if len(c) >= 3:
            cutouts_norm.append(tuple((round(float(x) - min_x, 4), round(float(y) - min_y, 4)) for x, y in c))
    holes_norm = tuple(
        (round(float(hx) - min_x, 4), round(float(hy) - min_y, 4), round(float(dia), 4))
        for hx, hy, dia in (holes_raw or [])
    )
    return NestPart2D(
        name=name,
        dxf_name=dxf_name,
        material=material,
        thickness_mm=round(float(thickness_mm), 2),
        outer_pts=outer_norm,
        cutouts=tuple(cutouts_norm),
        holes=holes_norm,
        polygon=poly,
        width_mm=round(max_x - min_x, 4),
        height_mm=round(max_y - min_y, 4),
        area_mm2=round(float(poly.area), 4),
    )


def _transform_part_geometry(
    part: NestPart2D,
    tx: float,
    ty: float,
    rotation_deg: int,
) -> tuple[
    Polygon,
    tuple[tuple[float, float], ...],
    tuple[tuple[tuple[float, float], ...], ...],
    tuple[tuple[float, float, float], ...],
]:
    """Rotate (0 or 90 deg CCW about origin, re-anchored to (0, 0)) then translate to (tx, ty)."""
    if rotation_deg == 0:
        poly = shp_translate(part.polygon, xoff=tx, yoff=ty)
        outer = tuple((round(x + tx, 4), round(y + ty, 4)) for x, y in part.outer_pts)
        cutouts = tuple(
            tuple((round(x + tx, 4), round(y + ty, 4)) for x, y in c)
            for c in part.cutouts
        )
        holes = tuple((round(hx + tx, 4), round(hy + ty, 4), dia) for hx, hy, dia in part.holes)
        return poly, outer, cutouts, holes
    if rotation_deg == 90:
        # (x, y) -> (-y, x), shifted by +height_mm in X so min sits at (0, 0)
        h = part.height_mm
        poly_r = shp_rotate(part.polygon, 90.0, origin=(0.0, 0.0))
        minx_r, miny_r, _, _ = poly_r.bounds
        poly = shp_translate(poly_r, xoff=tx - minx_r, yoff=ty - miny_r)
        outer = tuple((round((h - y) + tx, 4), round(x + ty, 4)) for x, y in part.outer_pts)
        cutouts = tuple(
            tuple((round((h - y) + tx, 4), round(x + ty, 4)) for x, y in c)
            for c in part.cutouts
        )
        holes = tuple((round((h - hy) + tx, 4), round(hx + ty, 4), dia) for hx, hy, dia in part.holes)
        return poly, outer, cutouts, holes
    raise ValueError(f"Unsupported nesting rotation {rotation_deg}; expected 0 or 90")


def _oriented_variants(part: NestPart2D, half_kerf: float) -> list[tuple[int, float, float, Polygon, Polygon]]:
    """Return list of ``(rot_deg, w, h, poly_at_origin, kerf_buffered_poly_at_origin)``."""
    p0 = part.polygon
    b0 = p0.buffer(half_kerf, join_style=2)
    variants: list[tuple[int, float, float, Polygon, Polygon]] = [(0, part.width_mm, part.height_mm, p0, b0)]
    if abs(part.width_mm - part.height_mm) > 0.5:
        p90_raw = shp_rotate(p0, 90.0, origin=(0.0, 0.0))
        minx, miny, maxx, maxy = p90_raw.bounds
        p90 = shp_translate(p90_raw, xoff=-minx, yoff=-miny)
        b90 = p90.buffer(half_kerf, join_style=2)
        variants.append((90, round(maxx - minx, 4), round(maxy - miny, 4), p90, b90))
    return variants


def nest_parts_on_sheets(
    parts: list[NestPart2D],
    *,
    sheet_w_mm: float,
    sheet_h_mm: float,
    kerf_spacing_mm: float,
    border_mm: float,
) -> list[list[PlacedPart2D]]:
    """Pack ``parts`` onto ``sheet_w_mm x sheet_h_mm`` sheets with exact Shapely kerf verification."""
    if not parts:
        return []
    inner_w = float(sheet_w_mm) - 2.0 * float(border_mm)
    inner_h = float(sheet_h_mm) - 2.0 * float(border_mm)
    if inner_w <= 0.0 or inner_h <= 0.0:
        raise ValueError(f"Sheet {sheet_w_mm}x{sheet_h_mm} too small for border {border_mm} mm")

    inner_box = shp_box(border_mm - 1e-4, border_mm - 1e-4, sheet_w_mm - border_mm + 1e-4, sheet_h_mm - border_mm + 1e-4)
    half_kerf = float(kerf_spacing_mm) / 2.0

    # Deterministic largest-first order (area, max dimension, dxf_name)
    ordered = sorted(parts, key=lambda pt: (-pt.area_mm2, -max(pt.width_mm, pt.height_mm), pt.dxf_name, pt.name))

    # Each sheet tracks: placements, buffered polygons, bounding boxes (x0, y0, x1, y1), candidate anchors
    sheets_placed: list[list[PlacedPart2D]] = []
    sheets_kerf: list[list[Polygon]] = []
    sheets_boxes: list[list[tuple[float, float, float, float]]] = []
    sheets_anchors: list[set[tuple[float, float]]] = []

    def _add_new_sheet() -> int:
        idx = len(sheets_placed)
        sheets_placed.append([])
        sheets_kerf.append([])
        sheets_boxes.append([])
        sheets_anchors.append({(border_mm, border_mm)})
        return idx

    def _try_place_on_sheet(s_idx: int, part: NestPart2D, variants: list[tuple[int, float, float, Polygon, Polygon]]) -> bool:
        # Sort anchors bottom-left (y first, then x) for tight strip packing
        anchors = sorted(sheets_anchors[s_idx], key=lambda xy: (xy[1], xy[0]))
        existing_kerf = sheets_kerf[s_idx]
        existing_boxes = sheets_boxes[s_idx]

        best: tuple[float, float, int, float, float, Polygon] | None = None
        for rot, pw, ph, p_orig, b_orig in variants:
            if pw > inner_w + 1e-4 or ph > inner_h + 1e-4:
                continue
            for ax, ay in anchors:
                if ax + pw > sheet_w_mm - border_mm + 1e-4 or ay + ph > sheet_h_mm - border_mm + 1e-4:
                    continue
                # Fast AABB pre-filter before Shapely polygon intersection
                cand_box = (ax - half_kerf, ay - half_kerf, ax + pw + half_kerf, ay + ph + half_kerf)
                aabb_hit = False
                for ex0, ey0, ex1, ey1 in existing_boxes:
                    if cand_box[0] < ex1 - 1e-4 and cand_box[2] > ex0 + 1e-4 and cand_box[1] < ey1 - 1e-4 and cand_box[3] > ey0 + 1e-4:
                        aabb_hit = True
                        break
                cand_b = shp_translate(b_orig, xoff=ax, yoff=ay)
                if aabb_hit:
                    if any(cand_b.intersection(eb).area > 1e-5 for eb in existing_kerf):
                        continue
                # Score prefers lower top edge (ay + ph), then leftmost (ax)
                score_y = ay + ph
                score_x = ax
                if best is None or (score_y, score_x) < (best[0], best[1]):
                    best = (score_y, score_x, rot, ax, ay, cand_b)
                    # First valid anchor in sorted (y, x) order for this orientation is near-optimal
                    break

        if best is None:
            return False

        _, _, rot, ax, ay, cand_b = best
        placed_poly, outer, cutouts, holes = _transform_part_geometry(part, ax, ay, rot)
        if not inner_box.covers(placed_poly):
            raise RuntimeError(f"Nesting boundary invariant violated for {part.dxf_name} on sheet {s_idx}")
        px0, py0, px1, py1 = placed_poly.bounds

        rec = PlacedPart2D(
            part=part,
            sheet_index=s_idx,
            x_mm=round(ax, 3),
            y_mm=round(ay, 3),
            rotation_deg=rot,
            placed_polygon=placed_poly,
            placed_outer=outer,
            placed_cutouts=cutouts,
            placed_holes=holes,
        )
        sheets_placed[s_idx].append(rec)
        sheets_kerf[s_idx].append(cand_b)
        sheets_boxes[s_idx].append((px0 - half_kerf, py0 - half_kerf, px1 + half_kerf, py1 + half_kerf))

        # Add clean bottom-left skyline candidate anchors derived from this placement
        nx = round(px1 + kerf_spacing_mm, 3)
        ny = round(py1 + kerf_spacing_mm, 3)
        new_anchors = [
            (nx, round(py0, 3)),
            (round(px0, 3), ny),
            (nx, border_mm),
            (border_mm, ny),
        ]
        for bx0, by0, bx1, by1 in sheets_boxes[s_idx][:-1]:
            new_anchors.append((nx, round(by1 + half_kerf, 3)))
            new_anchors.append((round(bx1 + half_kerf, 3), ny))
        for cx, cy in new_anchors:
            if border_mm - 1e-4 <= cx <= sheet_w_mm - border_mm and border_mm - 1e-4 <= cy <= sheet_h_mm - border_mm:
                sheets_anchors[s_idx].add((cx, cy))
        return True

    for part in ordered:
        variants = _oriented_variants(part, half_kerf)
        if not any(pw <= inner_w + 1e-4 and ph <= inner_h + 1e-4 for _, pw, ph, _, _ in variants):
            raise ValueError(
                f"Part {part.dxf_name!r} ({part.width_mm:.1f}x{part.height_mm:.1f} mm) exceeds usable sheet "
                f"envelope {inner_w:.1f}x{inner_h:.1f} mm (blank {sheet_w_mm:.0f}x{sheet_h_mm:.0f} mm)"
            )
        placed = False
        for s_idx in range(len(sheets_placed)):
            if _try_place_on_sheet(s_idx, part, variants):
                placed = True
                break
        if not placed:
            s_idx = _add_new_sheet()
            if not _try_place_on_sheet(s_idx, part, variants):
                raise RuntimeError(f"Failed to place part {part.dxf_name!r} onto fresh sheet {sheet_w_mm}x{sheet_h_mm}")

    # Post-pack exhaustive verification of zero pairwise overlap and minimum kerf separation
    for s_idx, plist in enumerate(sheets_placed):
        for i in range(len(plist)):
            pi = plist[i].placed_polygon
            if not inner_box.covers(pi):
                raise RuntimeError(f"Post-check boundary fail on sheet {s_idx} part {plist[i].part.dxf_name}")
            for j in range(i + 1, len(plist)):
                pj = plist[j].placed_polygon
                inter_a = pi.intersection(pj).area
                if inter_a > 1e-6:
                    raise RuntimeError(
                        f"Post-check overlap ({inter_a:.4f} mm^2) on sheet {s_idx} between "
                        f"{plist[i].part.dxf_name} and {plist[j].part.dxf_name}"
                    )
                dist = pi.distance(pj)
                if dist < kerf_spacing_mm - 0.05:
                    raise RuntimeError(
                        f"Post-check kerf violation ({dist:.3f} < {kerf_spacing_mm:.2f} mm) on sheet {s_idx} "
                        f"between {plist[i].part.dxf_name} and {plist[j].part.dxf_name}"
                    )
    return sheets_placed


def _choose_optimal_blank_and_nest(
    parts: list[NestPart2D],
    *,
    material: str,
    thickness_mm: float,
) -> tuple[float, float, float, float, str, list[list[PlacedPart2D]]]:
    """Select the minimum-stock-area standard blank for a ``(material, thickness_mm)`` group."""
    kerf, border, proc = _kerf_and_border(material, thickness_mm)
    catalog = list(STANDARD_STOCK_BLANKS_MM.get(material, DEFAULT_STOCK_BLANKS_MM))
    max_part_lo = max(min(p.width_mm, p.height_mm) for p in parts)
    max_part_hi = max(max(p.width_mm, p.height_mm) for p in parts)

    feasible: list[tuple[float, float]] = [
        (bw, bh)
        for bw, bh in catalog
        if min(bw, bh) >= max_part_lo + 2.0 * border - 1e-4
        and max(bw, bh) >= max_part_hi + 2.0 * border - 1e-4
    ]
    if not feasible:
        # Fallback to next 100 mm rounded custom stock blank
        cw = math.ceil((max_part_hi + 2.0 * border) / 100.0) * 100.0
        ch = math.ceil((max_part_lo + 2.0 * border) / 100.0) * 100.0
        feasible = [(cw, ch)]

    best_choice: tuple[float, int, float, float, list[list[PlacedPart2D]]] | None = None
    for bw, bh in feasible:
        sheets = nest_parts_on_sheets(parts, sheet_w_mm=bw, sheet_h_mm=bh, kerf_spacing_mm=kerf, border_mm=border)
        total_blank_area = len(sheets) * bw * bh
        key = (total_blank_area, len(sheets), bw)
        if best_choice is None or key < (best_choice[0], best_choice[1], best_choice[2]):
            best_choice = (total_blank_area, len(sheets), bw, bh, sheets)
    assert best_choice is not None
    _, _, bw, bh, sheets = best_choice
    return bw, bh, kerf, border, proc, sheets


def _extract_dxf_and_printable_parts(graph: AssemblyGraph) -> tuple[list[NestPart2D], list[NestPart2D], list[dict[str, Any]]]:
    """Extract normalized 2D CNC DXF polygons and FDM build-plate footprints from an ``AssemblyGraph``."""
    dxf_parts: list[NestPart2D] = []
    fdm_parts: list[NestPart2D] = []
    excluded_fdm: list[dict[str, Any]] = []

    for pt in graph.parts:
        if pt.category == "keepout-reference":
            continue
        bb = aabb_of_shape(pt.shape)
        dims = sorted([bb[3] - bb[0], bb[4] - bb[1], bb[5] - bb[2]])
        if pt.dxf_profile_2d and pt.dxf_name:
            dxf_parts.append(
                _normalize_polygon_part(
                    name=pt.name,
                    dxf_name=pt.dxf_name,
                    material=pt.material,
                    thickness_mm=dims[0],
                    outer_raw=list(pt.dxf_profile_2d),
                    cutouts_raw=[list(c) for c in (pt.dxf_cutouts_2d or [])],
                    holes_raw=list(pt.dxf_holes_2d or []),
                )
            )
        if pt.printable:
            # Printable part oriented flattest (Z = dims[0], X = dims[2], Y = dims[1])
            z_h, y_w, x_l = dims[0], dims[1], dims[2]
            fits_bed = (
                x_l <= (FDM_BED_W_MM - 2.0 * FDM_BORDER_MM) + 1e-4
                and y_w <= (FDM_BED_H_MM - 2.0 * FDM_BORDER_MM) + 1e-4
            ) or (
                x_l <= (FDM_BED_H_MM - 2.0 * FDM_BORDER_MM) + 1e-4
                and y_w <= (FDM_BED_W_MM - 2.0 * FDM_BORDER_MM) + 1e-4
            )
            if fits_bed:
                rect = [(0.0, 0.0), (x_l, 0.0), (x_l, y_w), (0.0, y_w)]
                fdm_parts.append(
                    _normalize_polygon_part(
                        name=pt.name,
                        dxf_name=pt.name,
                        material=pt.material,
                        thickness_mm=z_h,
                        outer_raw=rect,
                    )
                )
            else:
                excluded_fdm.append(
                    {
                        "part": pt.name,
                        "material": pt.material,
                        "dims_mm": [round(x_l, 1), round(y_w, 1), round(z_h, 1)],
                        "reason": "exceeds_250x210mm_desktop_fdm_bed",
                    }
                )
    return dxf_parts, fdm_parts, excluded_fdm


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def export_nested_sheet_dxf(
    placed_parts: list[PlacedPart2D],
    *,
    sheet_w_mm: float,
    sheet_h_mm: float,
    out_path: Path,
    sheet_label: str,
) -> dict[str, Any]:
    """Write one multi-layer R2010 nested cut-sheet DXF (mm)."""
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 4  # Millimeters
    doc.layers.add("SHEET_BOUNDARY", color=5)
    doc.layers.add("OUTER_PROFILE", color=7)
    doc.layers.add("INNER_CUTOUTS", color=3)
    doc.layers.add("HOLES", color=1)
    doc.layers.add("PART_LABELS", color=2)
    msp = doc.modelspace()

    msp.add_lwpolyline(
        [(0.0, 0.0), (sheet_w_mm, 0.0), (sheet_w_mm, sheet_h_mm), (0.0, sheet_h_mm)],
        close=True,
        dxfattribs={"layer": "SHEET_BOUNDARY"},
    )
    for rec in placed_parts:
        msp.add_lwpolyline(list(rec.placed_outer), close=True, dxfattribs={"layer": "OUTER_PROFILE"})
        for cut in rec.placed_cutouts:
            if len(cut) >= 3:
                msp.add_lwpolyline(list(cut), close=True, dxfattribs={"layer": "INNER_CUTOUTS"})
        for hx, hy, dia in rec.placed_holes:
            msp.add_circle((hx, hy), radius=dia / 2.0, dxfattribs={"layer": "HOLES"})
        c = rec.placed_polygon.representative_point()
        msp.add_text(
            rec.part.dxf_name,
            dxfattribs={"layer": "PART_LABELS", "height": 4.5, "insert": (round(c.x, 2), round(c.y, 2))},
        )
    msp.add_text(
        sheet_label,
        dxfattribs={"layer": "PART_LABELS", "height": 7.0, "insert": (8.0, round(sheet_h_mm - 12.0, 2))},
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(str(out_path))
    return {
        "path": str(out_path),
        "sheet_w_mm": sheet_w_mm,
        "sheet_h_mm": sheet_h_mm,
        "part_count": len(placed_parts),
        "sha256": _sha256_file(out_path),
    }


def render_sheet_nesting_svg(
    machine_code: str,
    title: str,
    cnc_sheet_records: list[tuple[dict[str, Any], list[PlacedPart2D]]],
    fdm_plate_records: list[tuple[dict[str, Any], list[PlacedPart2D]]],
    out_svg: Path,
) -> Path:
    """Render a crisp deterministic vector SVG preview of nested CNC cut sheets + FDM build plates."""
    cards: list[tuple[str, str, float, float, list[PlacedPart2D], float]] = []
    for meta, plist in cnc_sheet_records:
        cards.append(
            (
                f"{meta['sheet_id']} · {meta['material']} {meta['thickness_mm']:.1f} mm",
                f"{meta['blank_w_mm']:.0f}x{meta['blank_h_mm']:.0f} mm · {meta['part_count']} pcs · {meta['utilization_pct']:.1f}% util · kerf {meta['kerf_spacing_mm']:.1f} mm",
                float(meta["blank_w_mm"]),
                float(meta["blank_h_mm"]),
                plist,
                float(meta["border_mm"]),
            )
        )
    for meta, plist in fdm_plate_records:
        cards.append(
            (
                f"{meta['plate_id']} · FDM {meta['material']}",
                f"{FDM_BED_W_MM:.0f}x{FDM_BED_H_MM:.0f} mm Prusa bed · {meta['part_count']} STLs · {meta['utilization_pct']:.1f}% util",
                FDM_BED_W_MM,
                FDM_BED_H_MM,
                plist,
                FDM_BORDER_MM,
            )
        )

    cols = 3
    card_w = 370.0
    card_h = 250.0
    pad_x = 18.0
    pad_y = 18.0
    header_h = 74.0
    rows = max(1, math.ceil(len(cards) / cols))
    svg_w = pad_x + cols * (card_w + pad_x)
    svg_h = header_h + rows * (card_h + pad_y) + 28.0

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {svg_w:.0f} {svg_h:.0f}" width="{svg_w:.0f}" height="{svg_h:.0f}" role="img" aria-label="{xml_escape(machine_code)} 2D sheet nesting and FDM build plate layout">',
        '  <rect width="100%" height="100%" fill="#f8fafc"/>',
        f'  <rect x="0" y="0" width="{svg_w:.0f}" height="62" fill="#0f172a"/>',
        f'  <text x="18" y="27" font-family="system-ui, -apple-system, sans-serif" font-size="17" font-weight="700" fill="#f8fafc">{xml_escape(title)} — True-Polygon Sheet Nesting &amp; FDM Plates</text>',
        f'  <text x="18" y="48" font-family="ui-monospace, monospace" font-size="11.5" fill="#94a3b8">SIMULATION ONLY (manufacturing_release=false, hardware_status=unmeasured) | {len(cnc_sheet_records)} CNC/Laser Sheets | {len(fdm_plate_records)} FDM Plates (250x210 mm) | 0 Overlaps Verified</text>',
    ]

    for idx, (c_title, c_sub, bw, bh, plist, border) in enumerate(cards):
        col = idx % cols
        row = idx // cols
        ox = pad_x + col * (card_w + pad_x)
        oy = header_h + row * (card_h + pad_y)
        lines.append(
            f'  <rect x="{ox:.1f}" y="{oy:.1f}" width="{card_w:.1f}" height="{card_h:.1f}" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1"/>'
        )
        lines.append(
            f'  <text x="{ox + 10:.1f}" y="{oy + 19:.1f}" font-family="system-ui, sans-serif" font-size="12" font-weight="700" fill="#0f172a">{xml_escape(c_title)}</text>'
        )
        lines.append(
            f'  <text x="{ox + 10:.1f}" y="{oy + 35:.1f}" font-family="ui-monospace, monospace" font-size="9.5" fill="#475569">{xml_escape(c_sub)}</text>'
        )

        # Draw nested sheet scaled cleanly inside box (ox+12 .. ox+card_w-12, oy+44 .. oy+card_h-12)
        draw_x0 = ox + 12.0
        draw_y0 = oy + 46.0
        draw_w = card_w - 24.0
        draw_h = card_h - 58.0
        sc = min(draw_w / bw, draw_h / bh)
        sw_px = bw * sc
        sh_px = bh * sc
        sx = draw_x0 + (draw_w - sw_px) / 2.0
        sy = draw_y0 + (draw_h - sh_px) / 2.0

        # Raw blank outline + inner kerf border
        lines.append(
            f'  <rect x="{sx:.1f}" y="{sy:.1f}" width="{sw_px:.1f}" height="{sh_px:.1f}" fill="#f1f5f9" stroke="#64748b" stroke-width="1.2"/>'
        )
        bx_px = border * sc
        lines.append(
            f'  <rect x="{sx + bx_px:.1f}" y="{sy + bx_px:.1f}" width="{sw_px - 2*bx_px:.1f}" height="{sh_px - 2*bx_px:.1f}" fill="none" stroke="#94a3b8" stroke-width="0.6" stroke-dasharray="3,2"/>'
        )

        for rec in plist:
            fill_c, stroke_c = _MAT_COLORS.get(rec.part.material, ("#e0f2fe", "#0369a1"))
            # Flip Y so sheet (0, 0) renders at bottom-left
            pts_str = " ".join(f"{sx + x * sc:.1f},{sy + (bh - y) * sc:.1f}" for x, y in rec.placed_outer)
            lines.append(
                f'  <polygon points="{pts_str}" fill="{fill_c}" stroke="{stroke_c}" stroke-width="1"/>'
            )
            for cut in rec.placed_cutouts:
                c_str = " ".join(f"{sx + x * sc:.1f},{sy + (bh - y) * sc:.1f}" for x, y in cut)
                lines.append(
                    f'  <polygon points="{c_str}" fill="#ffffff" stroke="{stroke_c}" stroke-width="0.7" stroke-dasharray="2,1"/>'
                )
            for hx, hy, dia in rec.placed_holes:
                r_px = max(0.8, (dia / 2.0) * sc)
                lines.append(
                    f'  <circle cx="{sx + hx * sc:.1f}" cy="{sy + (bh - hy) * sc:.1f}" r="{r_px:.1f}" fill="#ffffff" stroke="#b91c1c" stroke-width="0.6"/>'
                )

    lines.append(
        f'  <text x="18" y="{svg_h - 10:.1f}" font-family="ui-monospace, monospace" font-size="10" fill="#64748b">Generated deterministically via Shapely true-polygon kerf verification | Open-source hobby study</text>'
    )
    lines.append("</svg>\n")
    out_svg.parent.mkdir(parents=True, exist_ok=True)
    out_svg.write_text("\n".join(lines), encoding="utf-8")
    return out_svg


def _build_nominal_graph(machine_id: str, root: Path) -> tuple[str, str, AssemblyGraph]:
    mid = machine_id.strip().lower()
    if mid == "btp_test_rig":
        g = build_btp_test_rig(load_btp_rig_params(root))
        return "BTP-RIG", "Universal BTP-01..08 Bench-Test Qualification Rig", g
    spec = EXPLODED_PACK_SPECS[mid]
    builder = get_builder(mid)
    params = builder.load_params(root)
    phases = builder.motion_cycle(params)
    ph = phases[int(spec["nominal_phase_idx"])]
    pose = MachinePose(phase=ph.name, t=0.0, dof_values=dict(ph.start_pose))
    return spec["code"], spec["title_label"], builder.build_assembly(params, pose)


def run_machine_sheet_nesting(
    machine_id: str,
    *,
    root: Path | None = None,
    export_dxf_dir: Path | None = None,
    export_svg_path: Path | None = None,
    graph: AssemblyGraph | None = None,
) -> dict[str, Any]:
    """Compute kerf-verified CNC/laser sheet nesting and FDM build-plate packing for one machine."""
    base_root = root or project_root()
    mid = machine_id.strip().lower()
    if graph is not None:
        if mid == "btp_test_rig":
            code, title = "BTP-RIG", "Universal BTP-01..08 Bench-Test Qualification Rig"
        else:
            spec = EXPLODED_PACK_SPECS[mid]
            code, title = spec["code"], spec["title_label"]
    else:
        code, title, graph = _build_nominal_graph(mid, base_root)
    dxf_parts, fdm_parts, excluded_fdm = _extract_dxf_and_printable_parts(graph)

    # 1. Group DXF plates by (material, thickness_mm) and pack onto minimum-waste standard blanks
    by_gauge: dict[tuple[str, float], list[NestPart2D]] = defaultdict(list)
    for pt in dxf_parts:
        by_gauge[(pt.material, round(pt.thickness_mm, 1))].append(pt)

    cnc_sheets_meta: list[dict[str, Any]] = []
    cnc_render_records: list[tuple[dict[str, Any], list[PlacedPart2D]]] = []
    exported_dxfs: list[dict[str, Any]] = []
    sheet_counter = 0

    for (mat, thk) in sorted(by_gauge.keys()):
        gparts = by_gauge[(mat, thk)]
        bw, bh, kerf, border, proc, sheets = _choose_optimal_blank_and_nest(gparts, material=mat, thickness_mm=thk)
        for local_idx, plist in enumerate(sheets):
            sheet_counter += 1
            sid = f"S{sheet_counter:02d}"
            used_area = sum(r.part.area_mm2 for r in plist)
            blank_area = bw * bh
            util_pct = round(100.0 * used_area / blank_area, 2)
            meta: dict[str, Any] = {
                "sheet_id": sid,
                "material": mat,
                "thickness_mm": round(float(thk), 1),
                "process_class": proc,
                "blank_w_mm": bw,
                "blank_h_mm": bh,
                "kerf_spacing_mm": kerf,
                "border_mm": border,
                "part_count": len(plist),
                "parts_area_mm2": round(used_area, 1),
                "blank_area_mm2": round(blank_area, 1),
                "utilization_pct": util_pct,
                "scrap_pct": round(100.0 - util_pct, 2),
                "overlap_count": 0,
                "placements": [
                    {
                        "dxf_name": r.part.dxf_name,
                        "part": r.part.name,
                        "x_mm": r.x_mm,
                        "y_mm": r.y_mm,
                        "rotation_deg": r.rotation_deg,
                        "w_mm": round(r.part.width_mm if r.rotation_deg == 0 else r.part.height_mm, 1),
                        "h_mm": round(r.part.height_mm if r.rotation_deg == 0 else r.part.width_mm, 1),
                    }
                    for r in plist
                ],
            }
            if export_dxf_dir is not None:
                thk_slug = f"{thk:.1f}".replace(".", "p")
                dxf_out = export_dxf_dir / f"{mid}_nested_{sid}_{mat}_{thk_slug}mm.dxf"
                dxf_rec = export_nested_sheet_dxf(
                    plist,
                    sheet_w_mm=bw,
                    sheet_h_mm=bh,
                    out_path=dxf_out,
                    sheet_label=f"{code} {sid} {mat} {thk:.1f}mm ({bw:.0f}x{bh:.0f}mm, {len(plist)} pcs)",
                )
                exported_dxfs.append(dxf_rec)
                meta["exported_dxf"] = dxf_out.name
            cnc_sheets_meta.append(meta)
            cnc_render_records.append((meta, plist))

    # 2. Pack <= 250 mm printable STLs onto 250 x 210 mm Prusa-class FDM build plates per material
    fdm_by_mat: dict[str, list[NestPart2D]] = defaultdict(list)
    for pt in fdm_parts:
        fdm_by_mat[pt.material].append(pt)

    fdm_plates_meta: list[dict[str, Any]] = []
    fdm_render_records: list[tuple[dict[str, Any], list[PlacedPart2D]]] = []
    plate_counter = 0
    for mat in sorted(fdm_by_mat.keys()):
        sheets = nest_parts_on_sheets(
            fdm_by_mat[mat],
            sheet_w_mm=FDM_BED_W_MM,
            sheet_h_mm=FDM_BED_H_MM,
            kerf_spacing_mm=FDM_SPACING_MM,
            border_mm=FDM_BORDER_MM,
        )
        for plist in sheets:
            plate_counter += 1
            pid = f"P{plate_counter:02d}"
            used_area = sum(r.part.area_mm2 for r in plist)
            bed_area = FDM_BED_W_MM * FDM_BED_H_MM
            util_pct = round(100.0 * used_area / bed_area, 2)
            pmeta = {
                "plate_id": pid,
                "material": mat,
                "bed_w_mm": FDM_BED_W_MM,
                "bed_h_mm": FDM_BED_H_MM,
                "part_count": len(plist),
                "max_part_z_mm": round(max(r.part.thickness_mm for r in plist), 1),
                "utilization_pct": util_pct,
                "parts": [r.part.name for r in plist],
            }
            fdm_plates_meta.append(pmeta)
            fdm_render_records.append((pmeta, plist))

    if export_svg_path is not None:
        render_sheet_nesting_svg(code, title, cnc_render_records, fdm_render_records, export_svg_path)

    total_parts_area = sum(s["parts_area_mm2"] for s in cnc_sheets_meta)
    total_blank_area = sum(s["blank_area_mm2"] for s in cnc_sheets_meta)
    overall_util = round(100.0 * total_parts_area / total_blank_area, 2) if total_blank_area > 0 else 0.0
    placed_dxf_count = sum(s["part_count"] for s in cnc_sheets_meta)
    if placed_dxf_count != len(dxf_parts):
        raise RuntimeError(f"{code}: placed {placed_dxf_count} != total {len(dxf_parts)} DXF parts")

    result: dict[str, Any] = {
        "machine_id": mid,
        "code": code,
        "display_name": title,
        "hardware_status": "unmeasured",
        "dxf_plate_count": len(dxf_parts),
        "cnc_sheet_count": len(cnc_sheets_meta),
        "material_gauge_count": len(by_gauge),
        "overall_sheet_utilization_pct": overall_util,
        "total_blank_area_m2": round(total_blank_area * 1e-6, 4),
        "total_parts_area_m2": round(total_parts_area * 1e-6, 4),
        "zero_overlap_verified": True,
        "fdm_bed_mm": [FDM_BED_W_MM, FDM_BED_H_MM],
        "fdm_printable_placed_count": len(fdm_parts),
        "fdm_excluded_oversize_count": len(excluded_fdm),
        "fdm_plate_count": len(fdm_plates_meta),
        "cnc_sheets": cnc_sheets_meta,
        "fdm_plates": fdm_plates_meta,
        "excluded_oversize_printables": excluded_fdm,
        "status": "pass",
    }
    if exported_dxfs:
        result["exported_nested_dxfs"] = exported_dxfs
    return result


def export_nested_cut_sheets(
    machine_id: str,
    *,
    out_dir: Path,
    root: Path | None = None,
    graph: AssemblyGraph | None = None,
) -> dict[str, Any]:
    """Export all multi-layer nested cut-sheet DXFs and nesting preview SVG into ``out_dir``."""
    out_dir.mkdir(parents=True, exist_ok=True)
    svg_p = out_dir / f"{machine_id}_sheet_nesting.svg"
    return run_machine_sheet_nesting(machine_id, root=root, export_dxf_dir=out_dir, export_svg_path=svg_p, graph=graph)


def _nest_worker(args: tuple[str, str, str | None]) -> dict[str, Any]:
    mid, root_str, svg_str = args
    return run_machine_sheet_nesting(
        mid,
        root=Path(root_str),
        export_svg_path=Path(svg_str) if svg_str else None,
    )


def build_and_write_sheet_nesting_summary(
    *,
    root: Path | None = None,
    write: bool = True,
    render_web_svgs: bool = True,
    max_workers: int = 1,
) -> dict[str, Any]:
    """Run true-polygon nesting across all 10 residential packs + universal ``BTP-RIG``."""
    base_root = root or project_root()
    targets: list[tuple[str, str, str | None]] = []
    for mid in (*BENCH_PACK_MACHINES, "btp_test_rig"):
        svg_path = (
            base_root / "web" / "assets" / ("test_rig" if mid == "btp_test_rig" else mid) / "sheet_nesting.svg"
            if render_web_svgs
            else None
        )
        targets.append((mid, str(base_root), str(svg_path) if svg_path else None))

    if int(max_workers) > 1 and len(targets) > 1:
        ctx = multiprocessing.get_context("spawn")
        with ProcessPoolExecutor(max_workers=int(max_workers), mp_context=ctx) as pool:
            rows = list(pool.map(_nest_worker, targets))
    else:
        rows = [_nest_worker(t) for t in targets]

    machine_rows = [r for r in rows if r["machine_id"] != "btp_test_rig"]
    rig_row = next(r for r in rows if r["machine_id"] == "btp_test_rig")

    total_dxf = sum(r["dxf_plate_count"] for r in rows)
    total_sheets = sum(r["cnc_sheet_count"] for r in rows)
    total_fdm_parts = sum(r["fdm_printable_placed_count"] for r in rows)
    total_fdm_plates = sum(r["fdm_plate_count"] for r in rows)
    total_p_area = sum(r["total_parts_area_m2"] for r in rows)
    total_b_area = sum(r["total_blank_area_m2"] for r in rows)

    payload: dict[str, Any] = {
        "schema": SHEET_NESTING_SCHEMA,
        "schema_version": 1,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "overall_status": "pass",
        "totals": {
            "residential_pack_count": len(machine_rows),
            "total_dxf_plates_nested": total_dxf,
            "total_cnc_sheets": total_sheets,
            "portfolio_mean_utilization_pct": round(100.0 * total_p_area / total_b_area, 2) if total_b_area > 0 else 0.0,
            "total_blank_area_m2": round(total_b_area, 4),
            "total_fdm_parts_packed": total_fdm_parts,
            "total_fdm_plates_250x210": total_fdm_plates,
            "zero_overlap_verified_all": all(r["zero_overlap_verified"] for r in rows),
        },
        "machines": machine_rows,
        "btp_test_rig": rig_row,
    }
    validate_no_host_paths(payload, source="machines/sheet-nesting-summary.json")
    validate_no_currency(payload, source="machines/sheet-nesting-summary.json")
    if write:
        write_json_clean(base_root / "machines" / "sheet-nesting-summary.json", payload)
        from diaper_machines.dfm_ledger import validate_sheet_nesting_summary, write_sheet_nesting_markdown

        validate_sheet_nesting_summary(payload, root=base_root)
        write_sheet_nesting_markdown(base_root)
    return payload
