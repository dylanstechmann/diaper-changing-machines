"""Parametric CadQuery B-Rep builder for the Universal BTP-01..BTP-08 Bench-Test Rig.

One modular 2020/3030 aluminum extrusion clamp-on bridge fixture (620 mm clear Y span
with 4 reversible stepped PETG narrow-deck clamp spacers) adapts cleanly across all 10
residential bench-pack machines (7 Tier A + 3 Tier B: M06 342 mm through M08 580 mm,
using the overhead bridge on 8 machines and a bed-level inverted Module A anvil mount
on overhead-gantry M01 and dual-5-DOF-arm M03 so overhead mechanisms travel unobstructed).

Six canonical functional subassemblies (R1..R6):
- R1: Universal 3030/2020 Extrusion Clamp-On Bridge & Non-Marring Deck Jaws
- R2: Module A (BTP-01) S-Beam 0-50 N Pinch/Breakaway Anvil & Finger Probe
- R3: Module B (BTP-02/03) Optical Retract Gate & Dual-Channel BNC Probe Box
- R4: Module C (BTP-04) <5 kPa Manometer, Pitot Flow & Thermal Test Manifold
- R5: Module D (BTP-07/08) 557 N (2.5x) Proof-Load Saddle & 250 N Pull Clevis
- R6: Inert Nonliving 12.5 kg Calibration Datum Block & M14 22 mm Grip Gauge

Status boundary: strictly simulation-only / hobby concept tooling
(``simulation_only=True``, ``physical_operation_authorized=False``,
``manufacturing_release=False``).
"""

from __future__ import annotations

import csv
import hashlib
import json
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cadquery as cq
import ezdxf
from pydantic import BaseModel, Field

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.schemas import BENCH_PACK_MACHINES
from diaper_machines.core.collisions import (
    aabb_of_shape,
    bounds_dict,
    check_assembly_connectivity,
    validate_assembly_pose,
)
from diaper_machines.core.exports import (
    ORTHO_VIEWS,
    export_part_dxf,
    render_orthographic_view,
    run_prusaslicer_info,
)
from diaper_machines.core.params import (
    AssemblyGraph,
    MachinePose,
    PartNode,
    compose_locations,
    estimate_assembly_masses,
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.subsystems._geom import (
    bored_block,
    box_solid,
    clevis_yoke,
    cylinder_along,
    hollow_cylinder_along,
    hollow_tube,
    pocketed_plate,
    rect_2d as _rect_2d,
    rect_at_2d as _rect_at_2d,
    rounded_plate,
)

# Color palette for GLB rendering (distinct material/module visual cues)
_COL_ALUM = (0.74, 0.78, 0.82)
_COL_STEEL = (0.42, 0.46, 0.52)
_COL_IRON = (0.26, 0.29, 0.34)
_COL_PETG = (0.14, 0.56, 0.72)
_COL_POM = (0.90, 0.90, 0.86)
_COL_SILICONE = (0.24, 0.52, 0.86)
_COL_BRASS = (0.85, 0.64, 0.18)
_COL_ESTOP = (0.86, 0.16, 0.16)
_COL_GAUGE = (0.16, 0.64, 0.48)
_COL_DATUM = (0.48, 0.52, 0.60)


def _gusset_l_2d(leg: float) -> list[tuple[float, float]]:
    return [(0.0, 0.0), (leg, 0.0), (leg, 18.0), (18.0, leg), (0.0, leg)]


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _verify_dxf_layers(dxf_path: Path) -> dict[str, Any]:
    doc = ezdxf.readfile(str(dxf_path))
    msp = doc.modelspace()
    layer_counts: dict[str, int] = {}
    for ent in msp:
        lname = str(ent.dxf.layer)
        layer_counts[lname] = layer_counts.get(lname, 0) + 1
    if layer_counts.get("OUTER_PROFILE", 0) < 1:
        raise ValueError(f"DXF {dxf_path.name} missing OUTER_PROFILE entities")
    return {
        "dxf_version": str(doc.dxfversion),
        "layer_entity_counts": layer_counts,
        "total_entities": sum(layer_counts.values()),
    }


class BTPTestRigParams(BaseModel):
    inner_span_y_mm: float = Field(default=620.0, ge=490.0, le=700.0)
    clamp_jaw_min_span_y_mm: float = Field(default=330.0, ge=300.0, le=520.0)
    clamp_jaw_max_span_y_mm: float = Field(default=680.0, ge=540.0, le=760.0)
    rail_span_x_mm: float = Field(default=600.0, ge=500.0, le=800.0)
    bridge_clear_height_mm: float = Field(default=460.0, ge=380.0, le=560.0)
    extrusion_upright_mm: float = Field(default=30.0, ge=20.0, le=40.0)
    extrusion_rail_mm: float = Field(default=20.0, ge=20.0, le=30.0)
    anvil_carriage_x_mm: float = Field(default=60.0, ge=-160.0, le=200.0)
    anvil_z_clearance_mm: float = Field(default=96.0, ge=88.0, le=260.0)
    load_cell_capacity_n: float = Field(default=50.0, ge=20.0, le=100.0)
    compliance_puck_dia_mm: float = Field(default=50.0, ge=35.0, le=65.0)
    compliance_puck_h_mm: float = Field(default=25.0, ge=15.0, le=35.0)
    optical_gate_spacing_mm: float = Field(default=200.0, ge=120.0, le=260.0)
    manometer_range_kpa: float = Field(default=15.0, ge=10.0, le=30.0)
    proof_load_target_n: float = Field(default=557.0, ge=400.0, le=700.0)
    antitip_pull_target_n: float = Field(default=250.0, ge=150.0, le=400.0)
    mannequin_reference_mass_kg: float = Field(default=12.5, ge=5.0, le=16.0)
    supported_target_machines: list[str] = Field(
        default_factory=lambda: list(BENCH_PACK_MACHINES)
    )


BTP_RIG_SUBASSEMBLY_GROUPS: tuple[dict[str, Any], ...] = (
    {
        "group_id": "R1",
        "title": "Universal 3030/2020 Bridge & Deck Clamp Jaws",
        "explode_offset_mm": [0.0, 0.0, -90.0],
        "subsystems": ["rig_bridge_frame"],
        "maps_to_btp": ["BTP-01", "BTP-02", "BTP-07", "BTP-08"],
        "notes": "3030 vertical columns, 2020 twin overhead slide rails, 4 CNC 6061-T6 corner gussets, 4 non-marring Shore-30A deck C-clamp jaws, and 4 reversible stepped PETG narrow-deck spacer blocks spanning all 10 residential machines (330-680 mm: M06..M08, M01, M03).",
    },
    {
        "group_id": "R2",
        "title": "Module A: BTP-01 S-Beam Pinch & Breakaway Anvil",
        "explode_offset_mm": [0.0, -140.0, 200.0],
        "subsystems": ["module_a_pinch_anvil"],
        "maps_to_btp": ["BTP-01"],
        "notes": "Sliding PETG/POM bridge carriage, vertical Ø16 mm height mast, CNC clevis plate, 0-50 N aluminum S-beam load cell, Shore-30A compliance puck, and 10 mm articulated finger probe.",
    },
    {
        "group_id": "R3",
        "title": "Module B: BTP-02/03 Optical Gate & BNC Relay Box",
        "explode_offset_mm": [-180.0, -160.0, 40.0],
        "subsystems": ["module_b_optical_relay_probe"],
        "maps_to_btp": ["BTP-02", "BTP-03"],
        "notes": "Dual slotted optical-interrupter timing tower (200 mm vertical pitch) and DIN-rail dual-channel safety relay breakout box with CNC TP1-TP6 BNC oscilloscope faceplate & test E-stop.",
    },
    {
        "group_id": "R4",
        "title": "Module C: BTP-04 <5 kPa Manometer & Thermal Block",
        "explode_offset_mm": [180.0, 160.0, 60.0],
        "subsystems": ["module_c_pneumatic_thermal"],
        "maps_to_btp": ["BTP-04"],
        "notes": "CNC 6061-T6 inline test manifold block with 0-15 kPa digital manometer port, Pitot flow port, Type-K thermocouple boss, and Ø16 mm quick-connect test barbs.",
    },
    {
        "group_id": "R5",
        "title": "Module D: BTP-07/08 557 N Proof Saddle & Pull Clevis",
        "explode_offset_mm": [-150.0, 140.0, -220.0],
        "subsystems": ["module_d_proof_load_and_pull"],
        "maps_to_btp": ["BTP-07", "BTP-08"],
        "notes": "Contoured 260x220 mm CNC 6061-T6 557 N (2.5x) distributed deadweight saddle with elastomer pad, dial-indicator arms, and laser-cut steel 250 N horizontal anti-tip pull clevis.",
    },
    {
        "group_id": "R6",
        "title": "Inert 12.5 kg Calibration Datum & 22 mm Grip Gauge",
        "explode_offset_mm": [160.0, -80.0, -220.0],
        "subsystems": ["inert_calibration_datum"],
        "maps_to_btp": ["BTP-06", "BTP-08"],
        "notes": "Nonliving chamfered elastomer-clad 12.5 kg calibration test mass (toddler_p95 inertial reference) plus M14 22 mm parallel-jaw grip clearance verification gauge.",
    },
)


def load_btp_rig_params(root: Path | None = None, patch: dict[str, Any] | None = None) -> BTPTestRigParams:
    base = root or project_root()
    cfg_path = base / "configs" / "btp_test_rig.json"
    data = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else {}
    data.update(patch or {})
    return BTPTestRigParams.model_validate(data)


def check_rig_deck_fit(params: BTPTestRigParams, root: Path | None = None) -> dict[str, dict[str, Any]]:
    """Analytically verify bridge Y-span, X-rail travel, and Z-clearance across all 10 residential bench-pack machines."""
    base = root or project_root()
    fit: dict[str, dict[str, Any]] = {}
    for mid in params.supported_target_machines:
        cfg = json.loads((base / "configs" / f"{mid}.json").read_text(encoding="utf-8"))
        if "pad_width_mm" in cfg:
            pad_w = float(cfg["pad_width_mm"])
            deck_w = float(cfg.get("cradle_width_mm", pad_w + 24.0))
        elif mid == "m05":
            pad_w = float(cfg["table_depth_mm"]) - 40.0
            deck_w = float(cfg["table_depth_mm"])
        elif mid == "m02":
            pad_w = float(cfg["pod_width_mm"]) - 20.0
            deck_w = float(cfg["pod_width_mm"])
        elif mid == "m08":
            pad_w = float(cfg["belt_width_mm"])
            deck_w = float(cfg["table_width_mm"])
        elif mid == "m06":
            pad_w = float(cfg["shell_width_mm"]) - 22.0
            deck_w = float(cfg["shell_width_mm"])
        else:
            pad_w = 460.0
            deck_w = 504.0

        if mid == "m02":
            target_x = 0.5 * (float(cfg["track_x_min_mm"]) + float(cfg["track_x_max_mm"]))
        elif mid == "m06":
            target_x = 120.0
        elif mid == "m13":
            target_x = float(cfg["carm_plane_x_mm"])
        elif mid == "m01":
            target_x = 0.5 * (float(cfg["x_work_min_mm"]) + float(cfg["x_work_max_mm"]))
        elif mid == "m03":
            target_x = 0.5 * (float(cfg["front_service_x_mm"]) + float(cfg["rear_service_x_mm"]))
        else:
            target_x = float(cfg.get("aperture_center_x_mm", cfg.get("parallel_center_x_mm", 90.0)))

        mount_mode = "overhead_bridge"
        if mid == "m12":
            bolster_or_plunge_z = 355.0
        elif mid == "m13":
            bolster_or_plunge_z = float(cfg["arc_radius_mm"])
        elif mid == "m05":
            bolster_or_plunge_z = float(cfg["arm_work_z_mm"]) - float(cfg["hinge_z_mm"])
        elif mid in ("m02", "m06"):
            bolster_or_plunge_z = float(cfg["arm_deploy_rise_mm"])
        elif mid == "m08":
            bolster_or_plunge_z = 120.0
        elif mid == "m01":
            # M01's overhead gantry Z-mast rises continuously to ~749 mm above the 860 mm deck,
            # so clamping the 460 mm overhead bridge over M01's deck would collide with the
            # retracted breakaway collar & Z-mast. Instead, M01 uses a bed-level inverted
            # Module A S-beam anvil stack (160 mm above deck = Z 1020 mm) clamped directly
            # onto the deck sills without overhead cross-rails; retracted wipe-roller bottom
            # sits at gantry_height_mm - 259.72 mm (1280.28 mm, 420.28 mm above deck).
            mount_mode = "bed_level_inverted_anvil"
            retracted_toolhead_above_deck_mm = (float(cfg["gantry_height_mm"]) - 259.72) - float(cfg["deck_height_mm"])
            bed_level_anvil_stack_mm = 160.0
            bolster_or_plunge_z = bed_level_anvil_stack_mm
        elif mid == "m03":
            # M03's dual 5-DOF SCARA arms sweep across X=270..300 mm (where unshifted overhead
            # bridge posts would stand) and park at Z_top=1291 mm (431 mm above the 860 mm deck).
            # Mounting Module A inverted at bed level (160 mm above deck = Z 1020 mm) with no
            # overhead posts/cross-rails clears both arms across all 5 phases; parked toolhead
            # bottoms sit at arm_park_z_mm - 91.0 mm (1164.0 mm, 304.0 mm above deck).
            mount_mode = "bed_level_inverted_anvil"
            retracted_toolhead_above_deck_mm = (float(cfg["arm_park_z_mm"]) - 91.0) - float(cfg["deck_height_mm"])
            bed_level_anvil_stack_mm = 160.0
            bolster_or_plunge_z = bed_level_anvil_stack_mm
        else:
            bolster_or_plunge_z = 110.0

        y_clear_mm = round(params.inner_span_y_mm - deck_w, 2)
        x_half_rail = params.rail_span_x_mm / 2.0 - 50.0
        x_margin_mm = round(x_half_rail - abs(target_x), 2)
        if mount_mode == "bed_level_inverted_anvil":
            z_margin_mm = round(retracted_toolhead_above_deck_mm - bolster_or_plunge_z, 2)
        else:
            z_margin_mm = round(params.bridge_clear_height_mm - bolster_or_plunge_z, 2)
        clamp_ok = params.clamp_jaw_min_span_y_mm <= deck_w <= params.clamp_jaw_max_span_y_mm
        uses_narrow_spacer = deck_w < 460.0
        fit[mid] = {
            "mount_mode": mount_mode,
            "pad_width_mm": round(pad_w, 2),
            "structural_deck_width_mm": round(deck_w, 2),
            "target_zone_x_mm": round(target_x, 2),
            "bridge_y_clearance_mm": y_clear_mm,
            "rail_x_travel_margin_mm": x_margin_mm,
            "bridge_z_clearance_mm": z_margin_mm,
            "clamp_jaw_range_fit": clamp_ok,
            "uses_narrow_deck_spacer": uses_narrow_spacer,
            "fit_pass": bool(y_clear_mm >= 20.0 and x_margin_mm >= 40.0 and z_margin_mm >= 80.0 and clamp_ok),
        }
    return fit


def build_btp_test_rig(params: BTPTestRigParams | None = None) -> AssemblyGraph:
    """Build the complete 6-module BTP-01..BTP-08 Bench-Test Qualification Rig B-Rep assembly."""
    p = params or BTPTestRigParams()
    parts: list[PartNode] = []

    u = p.extrusion_upright_mm  # 30 mm
    r = p.extrusion_rail_mm  # 20 mm
    half_y = p.inner_span_y_mm / 2.0 + u / 2.0  # 280 mm
    half_x = p.rail_span_x_mm / 2.0 - u / 2.0  # 285 mm
    sill_len_x = p.rail_span_x_mm + 40.0  # 640 mm
    pad_h = 6.0
    sill_z0 = pad_h
    sill_z1 = sill_z0 + u  # 36 mm
    post_z0 = sill_z1
    post_z1 = post_z0 + p.bridge_clear_height_mm  # 496 mm
    top_beam_z0 = post_z1
    top_beam_z1 = top_beam_z0 + u  # 526 mm

    # =========================================================================
    # R1: Universal 3030/2020 Extrusion Clamp-On Bridge & Non-Marring Deck Jaws
    # =========================================================================
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        parts.append(
            PartNode(
                name=f"rig_base_sill_{side}",
                subsystem="rig_bridge_frame",
                category="stock",
                material="aluminum_6061",
                color=_COL_ALUM,
                shape=hollow_tube(sill_len_x, u, 2.5, axis="x"),
                location=make_location((0.0, sy * half_y, sill_z0 + u / 2.0)),
                description=f"3030 extruded aluminum {side} base clamping sill ({sill_len_x:.0f} mm)",
            )
        )
        for end, sx in (("left", -1.0), ("right", 1.0)):
            cx = sx * (half_x - 35.0)
            parts.append(
                PartNode(
                    name=f"rig_clamp_pad_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="elastomer-study",
                    material="silicone_shore30a",
                    color=_COL_SILICONE,
                    shape=box_solid(56.0, 38.0, pad_h),
                    location=make_location((cx, sy * half_y, pad_h / 2.0)),
                    description=f"Non-marring Shore-30A deck jaw pad ({side} {end})",
                )
            )
            parts.append(
                PartNode(
                    name=f"rig_clamp_jaw_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="printable-study",
                    material="petg",
                    printable=True,
                    color=_COL_PETG,
                    shape=box_solid(42.0, 26.0, 24.0),
                    location=make_location((cx, sy * (half_y - u / 2.0 - 13.0), sill_z0 + 12.0)),
                    description=f"Adjustable deck-edge screw-clamp jaw ({side} {end}, 330-680 mm span with spacers)",
                )
            )
            parts.append(
                PartNode(
                    name=f"rig_narrow_deck_spacer_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="printable-study",
                    material="petg",
                    printable=True,
                    color=_COL_POM,
                    shape=box_solid(36.0, 24.0, 20.0),
                    location=make_location((cx, sy * (half_y - u / 2.0 - 38.0), sill_z0 + 12.0)),
                    description=f"Reversible stepped narrow-deck clamp spacer ({side} {end}, adapts 620 mm bridge to M02/M06)",
                )
            )
            parts.append(
                PartNode(
                    name=f"rig_clamp_knob_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="purchased-envelope",
                    material="steel",
                    color=_COL_STEEL,
                    shape=cylinder_along(28.0, 9.0, axis="y"),
                    location=make_location((cx, sy * (half_y + u / 2.0 + 14.0), sill_z0 + 15.0)),
                    description=f"M8 knurled hand clamping screw ({side} {end})",
                )
            )
            parts.append(
                PartNode(
                    name=f"rig_post_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="stock",
                    material="aluminum_6061",
                    color=_COL_ALUM,
                    shape=hollow_tube(p.bridge_clear_height_mm, u, 2.5, axis="z"),
                    location=make_location((sx * half_x, sy * half_y, post_z0 + p.bridge_clear_height_mm / 2.0)),
                    description=f"3030 vertical bridge column ({side} {end}, {p.bridge_clear_height_mm:.0f} mm)",
                )
            )
            # CNC 6 mm 6061-T6 L-gusset plate at post-to-sill joint (flush on outer Y face, zero overlap with knob!)
            gus_leg = 68.0
            gus_t = 6.0
            gy_pos = sy * (half_y + u / 2.0 + gus_t / 2.0)
            gx_pos = sx * (half_x - gus_leg / 2.0 + u / 2.0)
            # Sit flush on outer face of vertical post above clamp knob (z = 36..104 mm -> clears knob z=6..24!)
            parts.append(
                PartNode(
                    name=f"rig_gusset_{side}_{end}",
                    subsystem="rig_bridge_frame",
                    category="fabricated-study",
                    material="aluminum_6061",
                    color=_COL_BRASS,
                    shape=box_solid(gus_leg, gus_t, gus_leg),
                    location=make_location((gx_pos, gy_pos, post_z0 + gus_leg / 2.0)),
                    dxf_name=f"btp_rig_gusset_{side}_{end}",
                    dxf_profile_2d=_gusset_l_2d(gus_leg),
                    dxf_holes_2d=[(12.0, 12.0, 6.6), (34.0, 12.0, 6.6), (54.0, 12.0, 6.6), (12.0, 48.0, 6.6)],
                    description=f"CNC 6 mm 6061-T6 corner stiffening gusset ({side} {end}, 4x M6 holes)",
                )
            )

    top_span_y = 2.0 * half_y + u  # 590 mm
    for end, sx in (("left", -1.0), ("right", 1.0)):
        parts.append(
            PartNode(
                name=f"rig_top_crossbeam_{end}",
                subsystem="rig_bridge_frame",
                category="stock",
                material="aluminum_6061",
                color=_COL_ALUM,
                shape=hollow_tube(top_span_y, u, 2.5, axis="y"),
                location=make_location((sx * half_x, 0.0, top_beam_z0 + u / 2.0)),
                description=f"3030 top gantry cross-beam ({end}, {top_span_y:.0f} mm)",
            )
        )

    rail_len_x = 2.0 * (half_x - u / 2.0)  # 540 mm
    rail_y_off = 85.0
    rail_zc = top_beam_z0 + u / 2.0  # 511 mm (rail z = 501..521 mm)
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        parts.append(
            PartNode(
                name=f"rig_overhead_rail_{side}",
                subsystem="rig_bridge_frame",
                category="stock",
                material="aluminum_6061",
                color=_COL_STEEL,
                shape=hollow_tube(rail_len_x, r, 2.0, axis="x"),
                location=make_location((0.0, sy * rail_y_off, rail_zc)),
                description=f"2020 overhead X-travel bridge rail ({side}, {rail_len_x:.0f} mm)",
            )
        )

    for tag, bx, gap_half_y in (("r5_tie", -135.0, 110.0), ("r6_tie", 145.0, 90.0)):
        for side, sy in (("front", -1.0), ("rear", 1.0)):
            y_inner = gap_half_y
            y_outer = half_y - u / 2.0  # 265 mm
            seg_len = y_outer - y_inner
            yc = sy * (y_inner + seg_len / 2.0)
            parts.append(
                PartNode(
                    name=f"rig_datum_tie_{tag}_{side}",
                    subsystem="rig_bridge_frame",
                    category="fabricated-study",
                    material="aluminum_6061",
                    color=_COL_ALUM,
                    shape=box_solid(18.0, seg_len, 12.0),
                    location=make_location((bx, yc, 16.0)),
                    description=f"Datum alignment tie-bar ({tag} {side}) linking test saddle to base sill",
                )
            )

    # =========================================================================
    # R2: Module A (BTP-01) S-Beam 0-50 N Pinch/Breakaway Anvil & Finger Probe
    # =========================================================================
    ax = p.anvil_carriage_x_mm  # 60 mm
    rail_z_bot = rail_zc - r / 2.0  # 501 mm
    rail_z_top = rail_zc + r / 2.0  # 521 mm
    carr_h = 18.0
    carr_z0 = rail_z_bot - carr_h  # 483 mm

    parts.append(
        PartNode(
            name="mod_a_anvil_carriage_body",
            subsystem="module_a_pinch_anvil",
            category="printable-study",
            material="petg",
            printable=True,
            color=_COL_PETG,
            shape=rounded_plate(112.0, 2.0 * rail_y_off + 36.0, carr_h, corner_r_mm=8.0),
            location=make_location((ax, 0.0, carr_z0 + carr_h / 2.0)),
            description="Sliding X-carriage deck spanning twin 2020 bridge rails (BTP-01)",
        )
    )
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        parts.append(
            PartNode(
                name=f"mod_a_rail_shoe_{side}",
                subsystem="module_a_pinch_anvil",
                category="printable-study",
                material="pom",
                printable=True,
                color=_COL_POM,
                shape=box_solid(86.0, 14.0, r),
                location=make_location((ax, sy * (rail_y_off + r / 2.0 + 7.0), rail_zc)),
                description=f"Low-friction POM linear slide shoe ({side} 2020 rail)",
            )
        )
        parts.append(
            PartNode(
                name=f"mod_a_rail_cap_{side}",
                subsystem="module_a_pinch_anvil",
                category="printable-study",
                material="petg",
                printable=True,
                color=_COL_PETG,
                shape=box_solid(86.0, r + 14.0, 8.0),
                location=make_location((ax, sy * (rail_y_off + 7.0), rail_z_top + 4.0)),
                description=f"Top retaining cap for {side} slide shoe",
            )
        )

    puck_z0 = p.anvil_z_clearance_mm  # 96.0 mm
    puck_z1 = puck_z0 + p.compliance_puck_h_mm  # 121.0 mm
    anvil_plate_z1 = puck_z1 + 8.0  # 129.0 mm
    lc_h = 70.0
    lc_z1 = anvil_plate_z1 + lc_h  # 199.0 mm
    clevis_t = 12.0
    clevis_z1 = lc_z1 + clevis_t  # 211.0 mm
    mast_len = carr_z0 - clevis_z1  # 272.0 mm

    parts.append(
        PartNode(
            name="mod_a_z_adjust_collar",
            subsystem="module_a_pinch_anvil",
            category="printable-study",
            material="petg",
            printable=True,
            color=_COL_PETG,
            shape=hollow_cylinder_along(22.0, 18.0, 8.2, axis="z"),
            location=make_location((ax, 0.0, carr_z0 - 11.0)),
            description="Split clamping collar locking BTP-01 vertical Z mast height",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_z_mast_shaft",
            subsystem="module_a_pinch_anvil",
            category="stock",
            material="steel",
            color=_COL_STEEL,
            shape=cylinder_along(mast_len, 8.0, axis="z"),
            location=make_location((ax, 0.0, clevis_z1 + mast_len / 2.0)),
            description=f"Ø16 mm hardened stainless Z-adjustment mast ({mast_len:.0f} mm)",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_loadcell_clevis_plate",
            subsystem="module_a_pinch_anvil",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=bored_block(76.0, 56.0, clevis_t, bore_dia_mm=12.0, bore_axis="z"),
            location=make_location((ax, 0.0, lc_z1 + clevis_t / 2.0)),
            dxf_name="btp_rig_loadcell_clevis_plate",
            dxf_profile_2d=_rect_2d(76.0, 56.0),
            dxf_holes_2d=[
                (0.0, 0.0, 16.2),
                (-26.0, -18.0, 5.5),
                (26.0, -18.0, 5.5),
                (26.0, 18.0, 5.5),
                (-26.0, 18.0, 5.5),
            ],
            description="CNC 12 mm 6061-T6 S-beam load-cell upper adapter plate",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_sbeam_load_cell_50n",
            subsystem="module_a_pinch_anvil",
            category="purchased-envelope",
            material="aluminum_6061",
            color=_COL_BRASS,
            shape=bored_block(52.0, 20.0, lc_h, bore_dia_mm=15.0, bore_axis="y"),
            location=make_location((ax, 0.0, anvil_plate_z1 + lc_h / 2.0)),
            description="Calibrated 0-50 N aluminum S-beam strain-gauge load cell (BTP-01)",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_anvil_backing_plate",
            subsystem="module_a_pinch_anvil",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=cylinder_along(8.0, p.compliance_puck_dia_mm / 2.0 + 3.0, axis="z"),
            location=make_location((ax, 0.0, puck_z1 + 4.0)),
            description="Lower aluminum backing disc bonding compliance puck to S-beam load cell",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_shore30a_compliance_puck",
            subsystem="module_a_pinch_anvil",
            category="elastomer-study",
            material="silicone_shore30a",
            color=_COL_SILICONE,
            shape=cylinder_along(p.compliance_puck_h_mm, p.compliance_puck_dia_mm / 2.0, axis="z"),
            location=make_location((ax, 0.0, puck_z0 + p.compliance_puck_h_mm / 2.0)),
            description="Replaceable Shore-30A silicone compliance puck (Ø50x25 mm) for BTP-01 contact tests",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_finger_probe_bracket",
            subsystem="module_a_pinch_anvil",
            category="printable-study",
            material="petg",
            printable=True,
            color=_COL_PETG,
            shape=box_solid(24.0, 26.0, 12.0),
            location=make_location((ax - 50.0, 0.0, lc_z1 + clevis_t / 2.0)),
            description="Side clamp arm for 10 mm articulated pinch-gap finger probe",
        )
    )
    parts.append(
        PartNode(
            name="mod_a_finger_probe_10mm",
            subsystem="module_a_pinch_anvil",
            category="printable-study",
            material="pom",
            printable=True,
            color=_COL_POM,
            shape=cylinder_along(80.0, 5.0, axis="z"),
            location=make_location((ax - 54.0, 0.0, lc_z1 - 40.0)),
            description="Ø10 mm articulated pinch-clearance inspection probe (BTP-01)",
        )
    )

    # =========================================================================
    # R3: Module B (BTP-02/03) Optical Retraction Gate & Safety-Relay BNC Box
    # =========================================================================
    opt_x = -half_x + u / 2.0 + 12.0  # -258 mm
    opt_y = -half_y  # -280 mm
    opt_z0 = 120.0
    opt_h = p.optical_gate_spacing_mm + 80.0  # 280 mm
    parts.append(
        PartNode(
            name="mod_b_optical_gate_tower",
            subsystem="module_b_optical_relay_probe",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=box_solid(24.0, 22.0, opt_h),
            location=make_location((opt_x, opt_y, opt_z0 + opt_h / 2.0)),
            description="Vertical optical-interrupter timing rail (200 mm calibrated retraction gate)",
        )
    )
    for gname, gz in (("lower", opt_z0 + 35.0), ("upper", opt_z0 + 35.0 + p.optical_gate_spacing_mm)):
        parts.append(
            PartNode(
                name=f"mod_b_optical_sensor_{gname}",
                subsystem="module_b_optical_relay_probe",
                category="printable-study",
                material="petg",
                printable=True,
                color=_COL_GAUGE,
                shape=box_solid(24.0, 62.0, 20.0),
                location=make_location((opt_x, opt_y + 11.0 + 31.0, gz)),
                description=f"Slotted IR photo-interrupter {gname} gate housing (BTP-02 retract timer)",
            )
        )

    box_w, box_d, box_h = 150.0, 82.0, 110.0
    box_cx = -half_x + 20.0  # -265 mm
    box_y_inner = -half_y - u / 2.0  # -295 mm
    box_cy = box_y_inner - box_d / 2.0  # -336 mm
    box_cz = 235.0
    parts.append(
        PartNode(
            name="mod_b_relay_probe_enclosure",
            subsystem="module_b_optical_relay_probe",
            category="printable-study",
            material="petg",
            printable=True,
            color=_COL_IRON,
            shape=box_solid(box_w, box_d, box_h),
            location=make_location((box_cx, box_cy, box_cz)),
            description="DIN-rail dual-channel safety-relay & TP1-TP6 probe enclosure (BTP-03)",
        )
    )
    fp_t = 4.0
    fp_y = box_y_inner - box_d - fp_t / 2.0
    parts.append(
        PartNode(
            name="mod_b_bnc_probe_faceplate",
            subsystem="module_b_optical_relay_probe",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=box_solid(box_w, fp_t, box_h),
            location=make_location((box_cx, fp_y, box_cz)),
            dxf_name="btp_rig_bnc_probe_faceplate",
            dxf_profile_2d=_rect_2d(box_w, box_h),
            dxf_holes_2d=[
                (-54.0, 22.0, 9.6),
                (-32.0, 22.0, 9.6),
                (-10.0, 22.0, 9.6),
                (-54.0, -18.0, 9.6),
                (-32.0, -18.0, 9.6),
                (-10.0, -18.0, 9.6),
                (38.0, 0.0, 22.5),
                (-66.0, 46.0, 4.5),
                (66.0, 46.0, 4.5),
                (66.0, -46.0, 4.5),
                (-66.0, -46.0, 4.5),
            ],
            description="CNC 4 mm 6061-T6 TP1-TP6 BNC oscilloscope & test E-stop faceplate (BTP-03)",
        )
    )
    tp_coords = [(-54.0, 22.0), (-32.0, 22.0), (-10.0, 22.0), (-54.0, -18.0), (-32.0, -18.0), (-10.0, -18.0)]
    for idx, (tx, tz) in enumerate(tp_coords, start=1):
        parts.append(
            PartNode(
                name=f"mod_b_bnc_jack_tp{idx}",
                subsystem="module_b_optical_relay_probe",
                category="purchased-envelope",
                material="steel",
                color=_COL_BRASS,
                shape=cylinder_along(18.0, 5.2, axis="y"),
                location=make_location((box_cx + tx, fp_y - fp_t / 2.0 - 9.0, box_cz + tz)),
                description=f"BNC oscilloscope probe jack TP{idx} (BTP-03 STO latency measurement)",
            )
        )
    parts.append(
        PartNode(
            name="mod_b_test_estop_mushroom",
            subsystem="module_b_optical_relay_probe",
            category="purchased-envelope",
            material="petg",
            color=_COL_ESTOP,
            shape=cylinder_along(24.0, 19.0, axis="y"),
            location=make_location((box_cx + 38.0, fp_y - fp_t / 2.0 - 12.0, box_cz)),
            description="Dual-channel 2x NC test-bench mushroom E-stop actuator (BTP-03)",
        )
    )

    # =========================================================================
    # R4: Module C (BTP-04) <5 kPa Manometer, Pitot Flow & Thermal Test Manifold
    # =========================================================================
    man_w, man_d, man_h = 110.0, 56.0, 48.0
    man_cx = half_x - 20.0  # +265 mm
    man_y_inner = half_y + u / 2.0  # +295 mm
    man_cy = man_y_inner + man_d / 2.0  # +323 mm
    man_cz = 220.0
    parts.append(
        PartNode(
            name="mod_c_pneumatic_thermal_manifold",
            subsystem="module_c_pneumatic_thermal",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=bored_block(man_w, man_d, man_h, bore_dia_mm=16.0, bore_axis="x"),
            location=make_location((man_cx, man_cy, man_cz)),
            dxf_name="btp_rig_pneumatic_thermal_manifold",
            dxf_profile_2d=_rect_2d(man_w, man_d),
            dxf_holes_2d=[
                (-22.0, 0.0, 12.2),
                (18.0, 0.0, 6.5),
                (-44.0, -18.0, 5.5),
                (44.0, -18.0, 5.5),
                (44.0, 18.0, 5.5),
                (-44.0, 18.0, 5.5),
            ],
            description="CNC 6061-T6 BTP-04 <5 kPa manometer, Pitot & Type-K thermocouple test manifold",
        )
    )
    parts.append(
        PartNode(
            name="mod_c_manometer_stem",
            subsystem="module_c_pneumatic_thermal",
            category="purchased-envelope",
            material="steel",
            color=_COL_BRASS,
            shape=cylinder_along(24.0, 6.5, axis="z"),
            location=make_location((man_cx - 22.0, man_cy, man_cz + man_h / 2.0 + 12.0)),
            description="1/4 NPT stainless digital manometer stem",
        )
    )
    parts.append(
        PartNode(
            name="mod_c_digital_manometer_15kpa",
            subsystem="module_c_pneumatic_thermal",
            category="purchased-envelope",
            material="petg",
            color=_COL_GAUGE,
            shape=cylinder_along(26.0, 32.0, axis="y"),
            location=make_location((man_cx - 22.0, man_cy, man_cz + man_h / 2.0 + 24.0 + 32.0)),
            description="0-15 kPa calibrated digital differential manometer (<=0.05 kPa accuracy, BTP-04)",
        )
    )
    parts.append(
        PartNode(
            name="mod_c_thermocouple_probe_k",
            subsystem="module_c_pneumatic_thermal",
            category="purchased-envelope",
            material="steel",
            color=_COL_STEEL,
            shape=cylinder_along(46.0, 3.2, axis="z"),
            location=make_location((man_cx + 18.0, man_cy, man_cz + man_h / 2.0 + 23.0)),
            description="Type-K fluid/air thermocouple probe (<=0.2 C accuracy, BTP-04 scald/blower audit)",
        )
    )
    for bside, bsx in (("inlet", -1.0), ("outlet", 1.0)):
        parts.append(
            PartNode(
                name=f"mod_c_quick_connect_{bside}",
                subsystem="module_c_pneumatic_thermal",
                category="purchased-envelope",
                material="steel",
                color=_COL_BRASS,
                shape=hollow_cylinder_along(26.0, 9.5, 6.5, axis="x"),
                location=make_location((man_cx + bsx * (man_w / 2.0 + 13.0), man_cy, man_cz)),
                description=f"Ø16 mm quick-connect pneumatic/fluid test barb ({bside})",
            )
        )

    # =========================================================================
    # R5: Module D (BTP-07/08) 557 N (2.5x) Proof-Load Saddle & 250 N Pull Clevis
    # =========================================================================
    sad_cx = -135.0
    sad_lx, sad_ly = 260.0, 220.0
    sad_pad_h = 10.0
    sad_plate_t = 12.0
    parts.append(
        PartNode(
            name="mod_d_proof_saddle_pad",
            subsystem="module_d_proof_load_and_pull",
            category="elastomer-study",
            material="silicone_shore30a",
            color=_COL_SILICONE,
            shape=box_solid(sad_lx, sad_ly, sad_pad_h),
            location=make_location((sad_cx, 0.0, sad_pad_h / 2.0)),
            description="Shore-30A distributed contact pad preventing point-loading of PU foam during 557 N proof test",
        )
    )
    parts.append(
        PartNode(
            name="mod_d_proof_load_saddle_plate",
            subsystem="module_d_proof_load_and_pull",
            category="fabricated-study",
            material="aluminum_6061",
            color=_COL_ALUM,
            shape=pocketed_plate(sad_lx, sad_ly, sad_plate_t, rim_mm=24.0, rib_mm=16.0, n_x=2, n_y=1, skin_t_mm=4.0),
            location=make_location((sad_cx, 0.0, sad_pad_h + sad_plate_t / 2.0)),
            dxf_name="btp_rig_proof_load_saddle_plate",
            dxf_profile_2d=_rect_2d(sad_lx, sad_ly),
            dxf_cutouts_2d=[_rect_at_2d(-52.0, 0.0, 88.0, 152.0), _rect_at_2d(52.0, 0.0, 88.0, 152.0)],
            dxf_holes_2d=[(-112.0, -92.0, 9.0), (112.0, -92.0, 9.0), (112.0, 92.0, 9.0), (-112.0, 92.0, 9.0)],
            description="CNC 12 mm 6061-T6 557 N (2.5x) static proof-load distribution saddle (BTP-07/08)",
        )
    )
    wt_z0 = sad_pad_h + sad_plate_t  # 22 mm
    for wtag, wy in (("front", -52.0), ("rear", 52.0)):
        parts.append(
            PartNode(
                name=f"mod_d_proof_deadweight_{wtag}",
                subsystem="module_d_proof_load_and_pull",
                category="purchased-envelope",
                material="steel",
                color=_COL_IRON,
                shape=box_solid(210.0, 84.0, 56.0),
                location=make_location((sad_cx, wy, wt_z0 + 28.0)),
                description=f"Calibrated cast-iron/steel proof deadweight module ({wtag}, pair = 557 N = 2.5x working load)",
            )
        )
    for side, sy in (("front", -1.0), ("rear", 1.0)):
        parts.append(
            PartNode(
                name=f"mod_d_dial_indicator_arm_{side}",
                subsystem="module_d_proof_load_and_pull",
                category="printable-study",
                material="petg",
                printable=True,
                color=_COL_PETG,
                shape=box_solid(22.0, 74.0, 16.0),
                location=make_location((-225.0, sy * (half_y - u / 2.0 - 37.0), sill_z1 + 8.0)),
                description=f"0.01 mm dial-indicator deck-deflection mount arm ({side}, BTP-07)",
            )
        )
    clev_y0 = half_y + u / 2.0  # +295 mm
    parts.append(
        PartNode(
            name="mod_d_antitip_pull_clevis",
            subsystem="module_d_proof_load_and_pull",
            category="fabricated-study",
            material="steel",
            color=_COL_STEEL,
            shape=bored_block(64.0, 58.0, 30.0, bore_dia_mm=12.4, bore_axis="x", bore_offset=(15.0, 0.0)),
            location=make_location((0.0, clev_y0 + 29.0, sill_z0 + u / 2.0)),
            dxf_name="btp_rig_antitip_pull_clevis",
            dxf_profile_2d=_rect_2d(64.0, 58.0),
            dxf_holes_2d=[(-20.0, -18.0, 6.6), (20.0, -18.0, 6.6), (0.0, 14.0, 12.4)],
            description="Machined 30 mm steel 250 N horizontal anti-tip pull-scale clevis block (BTP-08)",
        )
    )
    parts.append(
        PartNode(
            name="mod_d_pull_shackle_pin",
            subsystem="module_d_proof_load_and_pull",
            category="purchased-envelope",
            material="steel",
            color=_COL_BRASS,
            shape=cylinder_along(68.0, 6.0, axis="x"),
            location=make_location((0.0, clev_y0 + 44.0, sill_z0 + u / 2.0)),
            description="Ø12 mm stainless pull-gauge shackle clevis pin (BTP-08 250 N pull test)",
        )
    )

    # =========================================================================
    # R6: Inert Nonliving 12.5 kg Calibration Datum Block & M14 22 mm Grip Gauge
    # =========================================================================
    man_x = 145.0
    parts.append(
        PartNode(
            name="inert_datum_elastomer_skin",
            subsystem="inert_calibration_datum",
            category="elastomer-study",
            material="silicone_shore30a",
            color=_COL_SILICONE,
            shape=rounded_plate(200.0, 180.0, 10.0, corner_r_mm=16.0),
            location=make_location((man_x, 0.0, 5.0)),
            description="Nonliving Shore-30A elastomer contact base for 12.5 kg calibration test mass",
        )
    )
    parts.append(
        PartNode(
            name="inert_calibration_mass_12_5kg",
            subsystem="inert_calibration_datum",
            category="purchased-envelope",
            material="steel",
            color=_COL_DATUM,
            shape=rounded_plate(190.0, 170.0, 74.0, corner_r_mm=14.0),
            location=make_location((man_x, 0.0, 10.0 + 37.0)),
            mass_override_kg=p.mannequin_reference_mass_kg,
            description="Inert nonliving 12.5 kg toddler_p95 inertial reference test block (no living subjects)",
        )
    )
    parts.append(
        PartNode(
            name="m14_22mm_parallel_jaw_gauge",
            subsystem="inert_calibration_datum",
            category="printable-study",
            material="petg",
            printable=True,
            color=_COL_GAUGE,
            shape=box_solid(44.0, 22.0, 28.0),
            location=make_location((man_x + 65.0, -55.0, 84.0 + 14.0)),
            description="22 mm parallel-jaw gripper ergonomic go/no-go verification block (M14 BTP-08)",
        )
    )

    return AssemblyGraph(
        machine_id="btp_test_rig",
        diaper_mode="bench_rig",
        parts=parts,
        pose=MachinePose(
            phase="bench_setup",
            t=0.0,
            dof_values={"anvil_carriage_x_mm": p.anvil_carriage_x_mm, "anvil_z_clearance_mm": p.anvil_z_clearance_mm},
        ),
    )


def classify_btp_rig_part_group(part: PartNode) -> str:
    mapping = {
        "rig_bridge_frame": "R1",
        "module_a_pinch_anvil": "R2",
        "module_b_optical_relay_probe": "R3",
        "module_c_pneumatic_thermal": "R4",
        "module_d_proof_load_and_pull": "R5",
        "inert_calibration_datum": "R6",
    }
    return mapping.get(part.subsystem, "R1")


def partition_btp_rig_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    grouped: dict[str, list[PartNode]] = {g["group_id"]: [] for g in BTP_RIG_SUBASSEMBLY_GROUPS}
    seen: set[str] = set()
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        if part.name in seen:
            raise ValueError(f"Duplicate BTP rig part name {part.name!r}")
        seen.add(part.name)
        grouped[classify_btp_rig_part_group(part)].append(part)
    empty = [gid for gid, pts in grouped.items() if not pts]
    if empty:
        raise ValueError(f"Empty BTP rig subassembly groups: {empty}")
    return grouped


def build_exploded_btp_rig_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    offsets = {g["group_id"]: tuple(float(v) * scale for v in g["explode_offset_mm"]) for g in BTP_RIG_SUBASSEMBLY_GROUPS}
    exp_parts: list[PartNode] = []
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        gid = classify_btp_rig_part_group(part)
        dx, dy, dz = offsets[gid]
        new_loc = compose_locations(make_location((dx, dy, dz)), part.location)
        exp_parts.append(
            PartNode(
                name=part.name,
                subsystem=part.subsystem,
                category=part.category,
                material=part.material,
                color=part.color,
                shape=part.shape,
                location=new_loc,
                moving=part.moving,
                printable=part.printable,
                mass_override_kg=part.mass_override_kg,
                dxf_name=part.dxf_name,
                dxf_profile_2d=part.dxf_profile_2d,
                dxf_cutouts_2d=part.dxf_cutouts_2d,
                dxf_holes_2d=part.dxf_holes_2d,
                description=part.description,
            )
        )
    return AssemblyGraph(
        machine_id=f"{graph.machine_id}_exploded",
        diaper_mode=graph.diaper_mode,
        parts=exp_parts,
        pose=graph.pose,
    )


def export_btp_test_rig_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed BTP-01..BTP-08 test-rig STEP/DXF/STL/drawing pack."""
    base = root or project_root()
    target = out_dir or (base / "builds" / "btp_test_rig")
    params = load_btp_rig_params(base)
    hw_ref = load_hardware_reference(base)
    nom_graph = build_btp_test_rig(params)

    val_rep = validate_assembly_pose(nom_graph, min_clearance_mm=0.0)
    conn = check_assembly_connectivity(nom_graph, max_gap_mm=2.5)
    if val_rep["failures"]:
        raise RuntimeError(f"Fail-closed BTP test rig interference: {val_rep['failures']}")
    if conn["component_count"] != 1:
        raise RuntimeError(f"Fail-closed BTP test rig disconnected: {conn['component_count']} components ({conn['isolated_parts']})")
    if conn["floor_clips"]:
        raise RuntimeError(f"Fail-closed BTP test rig floor clip: {conn['floor_clips']}")

    deck_fit = check_rig_deck_fit(params, base)
    if not all(v["fit_pass"] for v in deck_fit.values()):
        raise RuntimeError(f"Fail-closed BTP test rig deck-fit failed: {deck_fit}")

    grouped = partition_btp_rig_subassemblies(nom_graph)
    exploded_graph = build_exploded_btp_rig_graph(nom_graph, scale=1.0)
    masses = estimate_assembly_masses(nom_graph)
    portable_rig_mass_kg = 0.0
    for pt in nom_graph.parts:
        if pt.name.startswith("mod_d_proof_deadweight_") or pt.name == "inert_calibration_mass_12_5kg":
            continue
        vol = float(pt.shape.Volume()) if (not pt.shape.isNull() and pt.shape.isValid()) else 0.0
        dens = material_density_kg_m3(pt.material, hw_ref)
        portable_rig_mass_kg += float(pt.mass_override_kg) if pt.mass_override_kg is not None else (vol * 1e-9) * dens

    draw_dir = target / "drawings"
    step_dir = target / "step"
    dxf_dir = target / "dxf"
    stl_dir = target / "stl"
    bom_dir = target / "bom"
    for d in (draw_dir, step_dir, dxf_dir, stl_dir, bom_dir):
        d.mkdir(parents=True, exist_ok=True)

    drawing_files: dict[str, str] = {}
    nom_comp = nom_graph.to_compound()
    exp_comp = exploded_graph.to_compound()
    nom_bounds = bounds_dict(aabb_of_shape(nom_comp))

    for vname, direction in ORTHO_VIEWS.items():
        svg_p = draw_dir / f"btp_rig_{vname}.svg"
        png_p = render_orthographic_view(
            nom_comp,
            direction,
            svg_p,
            title=f"BTP-01..08 Bench Test Rig — {vname.title()} View",
            subtitle=f"SIMULATION ONLY | {len(nom_graph.parts)} Solids | Fits {len(params.supported_target_machines)}/{len(params.supported_target_machines)} Machines ({params.inner_span_y_mm:.0f} mm Y)",
        )
        if svg_p.is_file():
            svg_p.unlink()
        drawing_files[f"assembled_{vname}"] = png_p.relative_to(target).as_posix()

    for vname in ("isometric", "front", "side"):
        svg_p = draw_dir / f"btp_rig_exploded_{vname}.svg"
        png_p = render_orthographic_view(
            exp_comp,
            ORTHO_VIEWS[vname],
            svg_p,
            title=f"BTP-01..08 Bench Test Rig — Exploded {vname.title()} (R1-R6)",
            subtitle=f"SIMULATION ONLY | {len(nom_graph.parts)} Solids | Rig {portable_rig_mass_kg:.1f} kg",
        )
        if svg_p.is_file():
            svg_p.unlink()
        drawing_files[f"exploded_{vname}"] = png_p.relative_to(target).as_posix()

    step_files: dict[str, dict[str, Any]] = {}
    full_step = step_dir / "btp_rig_full_assembly.step"
    cq.exporters.export(nom_comp, str(full_step), exportType="STEP")
    step_files["full_assembly"] = {"path": full_step.relative_to(target).as_posix(), "sha256": _sha256_file(full_step)}

    subassembly_summaries: list[dict[str, Any]] = []
    for gspec in BTP_RIG_SUBASSEMBLY_GROUPS:
        gid = gspec["group_id"]
        pts = grouped[gid]
        sub_comp = cq.Compound.makeCompound([pt.world_shape() for pt in pts])
        sub_step = step_dir / f"btp_rig_{gid}.step"
        cq.exporters.export(sub_comp, str(sub_step), exportType="STEP")
        step_files[gid] = {"path": sub_step.relative_to(target).as_posix(), "sha256": _sha256_file(sub_step)}
        sub_png_rel: str | None = None
        if render_subassembly_views:
            svg_p = draw_dir / f"btp_rig_{gid}_isometric.svg"
            png_p = render_orthographic_view(
                sub_comp,
                ORTHO_VIEWS["isometric"],
                svg_p,
                title=f"BTP Rig {gid}: {gspec['title']}",
                subtitle=f"{len(pts)} B-Rep solids | SIMULATION ONLY — NOT FOR MANUFACTURING RELEASE",
            )
            if svg_p.is_file():
                svg_p.unlink()
            sub_png_rel = png_p.relative_to(target).as_posix()
            drawing_files[f"{gid}_isometric"] = sub_png_rel
        sub_mass_kg = sum(
            float(pt.mass_override_kg)
            if pt.mass_override_kg is not None
            else (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw_ref)
            for pt in pts
        )
        subassembly_summaries.append(
            {
                "group_id": gid,
                "title": gspec["title"],
                "maps_to_btp": list(gspec["maps_to_btp"]),
                "explode_offset_mm": list(gspec["explode_offset_mm"]),
                "part_count": len(pts),
                "est_mass_kg": round(sub_mass_kg, 3),
                "step_path": sub_step.relative_to(target).as_posix(),
                "isometric_png": sub_png_rel,
            }
        )

    dxf_records: list[dict[str, Any]] = []
    for part in nom_graph.parts:
        if part.dxf_profile_2d and part.dxf_name:
            dxf_p = dxf_dir / f"{part.dxf_name}.dxf"
            rec = export_part_dxf(part, dxf_p)
            verify = _verify_dxf_layers(dxf_p)
            dxf_records.append(
                {
                    "part": part.name,
                    "dxf_name": part.dxf_name,
                    "material": part.material,
                    "path": dxf_p.relative_to(target).as_posix(),
                    "vertex_count": rec["vertex_count"],
                    "cutout_count": rec["cutout_count"],
                    "hole_count": rec["hole_count"],
                    "verified_layers": verify["layer_entity_counts"],
                    "sha256": _sha256_file(dxf_p),
                }
            )

    stl_records: list[dict[str, Any]] = []
    slicer_failures: list[str] = []
    for part in nom_graph.parts:
        if not part.printable:
            continue
        stl_p = stl_dir / f"{part.name}.stl"
        cq.exporters.export(part.shape, str(stl_p), exportType="STL", tolerance=0.05, angularTolerance=0.1)
        bb = aabb_of_shape(part.shape)
        dims = [round(bb[3] - bb[0], 2), round(bb[4] - bb[1], 2), round(bb[5] - bb[2], 2)]
        slicer_info = run_prusaslicer_info(stl_p) if run_slicer_audit else {"status": "skipped"}
        if run_slicer_audit and slicer_info.get("status") != "pass":
            slicer_failures.append(f"{part.name}:{slicer_info.get('status', 'unknown')}")
        stl_records.append(
            {
                "part": part.name,
                "material": part.material,
                "path": stl_p.relative_to(target).as_posix(),
                "dims_mm": dims,
                "slicer_status": slicer_info.get("status", "skipped"),
                "sha256": _sha256_file(stl_p),
            }
        )
    if slicer_failures:
        for fab_dir in (step_dir, dxf_dir, stl_dir):
            if fab_dir.exists():
                shutil.rmtree(fab_dir, ignore_errors=True)
        raise RuntimeError(f"Fail-closed PrusaSlicer audit failed on BTP rig STLs (fabrication exports purged): {slicer_failures}")

    cut_csv = bom_dir / "btp_rig_cut_list.csv"
    with cut_csv.open("w", encoding="utf-8", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["group_id", "part_name", "category", "material", "printable", "size_x_mm", "size_y_mm", "size_z_mm", "est_mass_kg", "dxf_file", "description"])
        for part in nom_graph.parts:
            gid = classify_btp_rig_part_group(part)
            bb = aabb_of_shape(part.shape)
            m_kg = float(part.mass_override_kg) if part.mass_override_kg is not None else (float(part.shape.Volume()) * 1e-9) * material_density_kg_m3(part.material, hw_ref)
            w.writerow([
                gid,
                part.name,
                part.category,
                part.material,
                str(part.printable),
                f"{bb[3] - bb[0]:.2f}",
                f"{bb[4] - bb[1]:.2f}",
                f"{bb[5] - bb[2]:.2f}",
                f"{m_kg:.4f}",
                f"{part.dxf_name}.dxf" if part.dxf_name else "",
                part.description,
            ])

    manifest = {
        "schema": "diaper-changing-machines/btp-test-rig-pack-manifest/1",
        "schema_version": 1,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_qualification_status": "unmeasured",
        "bounds_mm": nom_bounds,
        "connectivity_components": conn["component_count"],
        "floor_clip_count": len(conn["floor_clips"]),
        "interference_count": len(val_rep["failures"]),
        "portable_rig_mass_kg": round(portable_rig_mass_kg, 3),
        "total_kit_mass_with_deadweights_kg": masses["total_estimated_mass_kg"],
        "deck_fit_verification": deck_fit,
        "counts": {
            "total_parts": len(nom_graph.parts),
            "subassembly_groups": len(grouped),
            "drawings": len(drawing_files),
            "step_files": len(step_files),
            "dxf_files": len(dxf_records),
            "stl_files": len(stl_records),
            "slicer_verified_stls": sum(1 for r in stl_records if r["slicer_status"] == "pass"),
        },
        "subassemblies": subassembly_summaries,
        "drawings": drawing_files,
        "step_files": step_files,
        "dxf_files": dxf_records,
        "stl_files": stl_records,
        "bom_csv": {"path": cut_csv.relative_to(target).as_posix(), "sha256": _sha256_file(cut_csv)},
    }
    (target / "pack_manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return manifest
