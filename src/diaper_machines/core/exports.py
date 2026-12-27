"""Fail-closed fabrication exports (STEP, STL, DXF), GLB, BOM, SVG/PNG views,
and headless PrusaSlicer printability checks."""

from __future__ import annotations

import csv
import hashlib
import math
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import cadquery as cq
import cairosvg
import ezdxf
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt

from .collisions import aabb_of_shape, bounds_dict
from .params import AssemblyGraph, PartNode, material_density_kg_m3

ORTHO_VIEWS: dict[str, tuple[float, float, float]] = {
    "isometric": (1.0, -1.35, 0.9),
    "front": (0.0, -1.0, 0.0),
    "top": (0.0, 0.0, 1.0),
    "side": (1.0, 0.0, 0.0),
}


def render_orthographic_view(
    shape: cq.Shape,
    direction: tuple[float, float, float],
    svg_path: Path,
    *,
    title: str = "",
    subtitle: str = "",
) -> Path:
    """Render an engineering SVG and PNG with explicit world Z-up alignment."""
    axes = gp_Ax2(gp_Pnt(), gp_Dir(*direction))
    up = (0.0, 1.0, 0.0) if direction == (0.0, 0.0, 1.0) else (0.0, 0.0, 1.0)
    x_dir, y_dir = axes.XDirection(), axes.YDirection()
    dot_x = sum(a * b for a, b in zip(up, (x_dir.X(), x_dir.Y(), x_dir.Z())))
    dot_y = sum(a * b for a, b in zip(up, (y_dir.X(), y_dir.Y(), y_dir.Z())))
    angle = math.degrees(math.atan2(dot_x, dot_y))
    oriented = shape.rotate((0.0, 0.0, 0.0), direction, angle)

    svg = cq.exporters.getSVG(
        oriented,
        opts={
            "width": 1200,
            "height": None,
            "marginLeft": 55,
            "marginTop": 65,
            "projectionDir": direction,
            "showAxes": False,
            "showHidden": False,
            "strokeWidth": 0.75,
            "strokeColor": (28, 48, 68),
        },
    )
    ET.register_namespace("", "http://www.w3.org/2000/svg")
    document = ET.fromstring(svg)
    raw_w = float(document.get("width", "1200"))
    raw_h = float(document.get("height", "850"))
    header_h = max(62.0, round(0.095 * max(raw_w * 0.71, raw_h), 2)) if title else 0.0
    document.set("viewBox", f"0 {-header_h} {raw_w} {raw_h + header_h}")
    document.set("width", "1200")
    document.set("height", "850")
    document.set("preserveAspectRatio", "xMidYMid meet")

    # Add lightweight engineering title block strictly above geometry (y in [-header_h, 0])
    if title:
        scale_f = max(raw_w / 1200.0, (raw_h + header_h) / 850.0)
        font_sz = round(18.0 * scale_f, 2)
        sub_sz = round(12.5 * scale_f, 2)
        t_el = ET.SubElement(
            document,
            "{http://www.w3.org/2000/svg}text",
            {
                "x": str(round(18.0 * scale_f, 2)),
                "y": str(round(-header_h + 24.0 * scale_f, 2)),
                "font-family": "sans-serif",
                "font-size": str(font_sz),
                "font-weight": "bold",
                "fill": "#142436",
            },
        )
        t_el.text = title
        if subtitle:
            s_el = ET.SubElement(
                document,
                "{http://www.w3.org/2000/svg}text",
                {
                    "x": str(round(18.0 * scale_f, 2)),
                    "y": str(round(-header_h + 44.0 * scale_f, 2)),
                    "font-family": "sans-serif",
                    "font-size": str(sub_sz),
                    "fill": "#4b5e73",
                },
            )
            s_el.text = subtitle

    svg_path.parent.mkdir(parents=True, exist_ok=True)
    svg_path.write_text(ET.tostring(document, encoding="unicode"), encoding="utf-8")
    png_path = svg_path.with_suffix(".png")
    cairosvg.svg2png(url=str(svg_path), write_to=str(png_path), background_color="white")
    return png_path


def export_part_dxf(part: PartNode, dxf_path: Path) -> dict[str, Any]:
    """Export 2D cut profile (mm) using ezdxf R2010 with outer contour, inner cutouts, and hole circles."""
    if not part.dxf_profile_2d or len(part.dxf_profile_2d) < 3:
        raise ValueError(f"Part {part.name!r} has no valid dxf_profile_2d")
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = 4  # Millimeters
    doc.layers.add("OUTER_PROFILE", color=7)
    doc.layers.add("INNER_CUTOUTS", color=3)
    doc.layers.add("HOLES", color=1)
    msp = doc.modelspace()
    pts = [(float(x), float(y)) for x, y in part.dxf_profile_2d]
    msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "OUTER_PROFILE"})
    cutouts = part.dxf_cutouts_2d or []
    for contour in cutouts:
        if len(contour) >= 3:
            c_pts = [(float(x), float(y)) for x, y in contour]
            msp.add_lwpolyline(c_pts, close=True, dxfattribs={"layer": "INNER_CUTOUTS"})
    holes = part.dxf_holes_2d or []
    for hx, hy, dia in holes:
        msp.add_circle((float(hx), float(hy)), radius=float(dia) / 2.0, dxfattribs={"layer": "HOLES"})
    dxf_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(str(dxf_path))
    return {
        "part": part.name,
        "path": str(dxf_path),
        "vertex_count": len(pts),
        "cutout_count": len(cutouts),
        "hole_count": len(holes),
        "units": "mm",
    }


def run_prusaslicer_info(stl_path: Path) -> dict[str, Any]:
    """Run headless ``prusa-slicer --info`` to verify STL watertight manifold & volume."""
    exe = shutil.which("prusa-slicer")
    if not exe:
        return {
            "path": str(stl_path),
            "tool": "prusa-slicer",
            "available": False,
            "status": "skipped",
            "reason": "prusa-slicer binary not found on PATH",
        }
    completed = subprocess.run(
        [exe, "--info", str(stl_path)],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    out = (completed.stdout or "") + "\n" + (completed.stderr or "")
    parsed: dict[str, Any] = {}
    for line in out.splitlines():
        m = re.match(r"^\s*([a-zA-Z0-9_ ]+?)\s*=\s*(.+?)\s*$", line)
        if m:
            k = m.group(1).strip().lower().replace(" ", "_")
            v = m.group(2).strip()
            parsed[k] = v

    manifold_raw = str(parsed.get("manifold", "")).lower()
    is_manifold = manifold_raw in ("yes", "true", "1")
    try:
        volume = float(parsed.get("volume", "0"))
    except ValueError:
        volume = 0.0
    try:
        facets = int(parsed.get("number_of_facets", "0"))
    except ValueError:
        facets = 0

    passed = completed.returncode == 0 and is_manifold and volume > 0.0 and facets > 0

    def _opt_float(key: str) -> float | None:
        raw = parsed.get(key)
        if raw is None:
            return None
        try:
            return float(raw)
        except ValueError:
            return None

    return {
        "path": str(stl_path),
        "tool": "prusa-slicer",
        "available": True,
        "returncode": completed.returncode,
        "manifold": is_manifold,
        "volume_mm3": round(volume, 4),
        "number_of_facets": facets,
        "size_x_mm": _opt_float("size_x"),
        "size_y_mm": _opt_float("size_y"),
        "size_z_mm": _opt_float("size_z"),
        "status": "pass" if passed else "fail",
    }


def write_bom_csv(
    parts: list[PartNode], bom_path: Path, hardware_ref: dict[str, Any]
) -> dict[str, Any]:
    """Write detailed BOM CSV with material densities and estimated component masses."""
    bom_path.parent.mkdir(parents=True, exist_ok=True)
    total_mass = 0.0
    moving_mass = 0.0
    printable_count = 0

    rows = []
    for part in parts:
        vol_mm3 = float(part.shape.Volume()) if (not part.shape.isNull() and part.shape.isValid()) else 0.0
        density = material_density_kg_m3(part.material, hardware_ref)
        mass_kg = (
            float(part.mass_override_kg)
            if part.mass_override_kg is not None
            else (vol_mm3 * 1e-9) * density
        )
        total_mass += mass_kg
        if part.moving:
            moving_mass += mass_kg
        if part.printable or part.category == "printable-study":
            printable_count += 1
        rows.append(
            {
                "name": part.name,
                "subsystem": part.subsystem,
                "category": part.category,
                "material": part.material,
                "moving": str(part.moving).lower(),
                "printable": str(part.printable or part.category == "printable-study").lower(),
                "quantity": 1,
                "volume_mm3": round(vol_mm3, 3),
                "est_mass_kg": round(mass_kg, 4),
                "description": part.description,
            }
        )

    fieldnames = [
        "name",
        "subsystem",
        "category",
        "material",
        "moving",
        "printable",
        "quantity",
        "volume_mm3",
        "est_mass_kg",
        "description",
    ]
    with bom_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    return {
        "part_count": len(parts),
        "printable_part_count": printable_count,
        "total_estimated_mass_kg": round(total_mass, 4),
        "moving_estimated_mass_kg": round(moving_mass, 4),
    }


def export_build_artifacts(
    *,
    root: Path,
    directory: Path,
    nominal_graph: AssemblyGraph,
    phase_graphs: dict[str, AssemblyGraph],
    validation_passed: bool,
    hardware_ref: dict[str, Any],
    export_individual_steps: bool = False,
    run_slicer_audit: bool = True,
) -> dict[str, Any]:
    """Emit inspection views/GLB/BOM always, and gate STEP/STL/DXF strictly on pass."""
    directory.mkdir(parents=True, exist_ok=True)
    views_dir = directory / "views"
    views_dir.mkdir(exist_ok=True)

    nominal_assy = nominal_graph.to_cq_assembly(include_keepout_preview=False)
    nominal_compound = nominal_graph.to_compound()
    assembly_bounds = bounds_dict(aabb_of_shape(nominal_compound))
    size_str = " x ".join(f"{v:.0f}" for v in assembly_bounds["size_mm"]) + " mm"
    status_label = "PASS" if validation_passed else "FAIL (fabrication gated)"

    for view_name, direction in ORTHO_VIEWS.items():
        render_orthographic_view(
            nominal_compound,
            direction,
            views_dir / f"{view_name}.svg",
            title=f"{nominal_graph.machine_id.upper()} — {view_name} ({nominal_graph.diaper_mode})",
            subtitle=f"Bounds: {size_str} | Parts: {len(nominal_graph.parts)} | Status: {status_label}",
        )

    for phase_label, pgraph in phase_graphs.items():
        render_orthographic_view(
            pgraph.to_compound(),
            ORTHO_VIEWS["isometric"],
            views_dir / f"phase_{phase_label}.svg",
            title=f"{nominal_graph.machine_id.upper()} — phase: {phase_label}",
            subtitle=f"Mode: {nominal_graph.diaper_mode} | Status: {status_label}",
        )

    # Visual GLB preview and BOM are always emitted for inspection
    nominal_assy.export(str(directory / "assembly.glb"))
    bom_summary = write_bom_csv(nominal_graph.parts, directory / "bom.csv", hardware_ref)

    exports_dir = directory / "exports"
    if exports_dir.exists():
        shutil.rmtree(exports_dir)

    dxf_records: list[dict[str, Any]] = []
    slicer_records: list[dict[str, Any]] = []
    slicer_passed = True

    if validation_passed:
        exports_dir.mkdir(parents=True, exist_ok=True)
        nominal_assy.export(str(exports_dir / "assembly.step"))

        if export_individual_steps:
            parts_step_dir = exports_dir / "parts"
            parts_step_dir.mkdir(exist_ok=True)
            for part in nominal_graph.parts:
                cq.exporters.export(part.shape, str(parts_step_dir / f"{part.name}.step"))

        printable_dir = exports_dir / "printable"
        dxf_dir = exports_dir / "dxf"

        for part in nominal_graph.parts:
            if part.printable or part.category == "printable-study":
                printable_dir.mkdir(exist_ok=True)
                stl_path = printable_dir / f"{part.name}_printable.stl"
                part.shape.exportStl(str(stl_path), tolerance=0.05, angularTolerance=0.1, relative=False)
                if run_slicer_audit:
                    audit = run_prusaslicer_info(stl_path)
                    audit["part"] = part.name
                    audit["path"] = stl_path.relative_to(root).as_posix()
                    slicer_records.append(audit)
                    if audit["status"] != "pass":
                        slicer_passed = False

            if part.dxf_profile_2d:
                dxf_dir.mkdir(exist_ok=True)
                dxf_stem = part.dxf_name or part.name
                dxf_path = dxf_dir / f"{dxf_stem}.dxf"
                rec = export_part_dxf(part, dxf_path)
                rec["path"] = dxf_path.relative_to(root).as_posix()
                dxf_records.append(rec)

        # Fail closed if any printable STL failed PrusaSlicer manifold check
        if run_slicer_audit and not slicer_passed:
            shutil.rmtree(exports_dir)

    fabrication_emitted = validation_passed and slicer_passed
    artifacts: list[dict[str, Any]] = []
    for path in sorted(directory.rglob("*")):
        if path.is_file() and path.name != "report.json":
            artifacts.append(
                {
                    "path": path.relative_to(root).as_posix(),
                    "bytes": path.stat().st_size,
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                }
            )

    if not slicer_records:
        audit_status = "skipped"
    elif not slicer_passed:
        audit_status = "fail"
    elif all(r.get("status") == "skipped" for r in slicer_records):
        audit_status = "skipped"
    else:
        audit_status = "pass"

    return {
        "assembly_bounds": assembly_bounds,
        "bom_summary": bom_summary,
        "fabrication_exports": fabrication_emitted,
        "dxf_exports": dxf_records if fabrication_emitted else [],
        "printability_audit": {
            "status": audit_status,
            "checked_count": len(slicer_records),
            "results": slicer_records,
        },
        "artifacts": artifacts,
    }
