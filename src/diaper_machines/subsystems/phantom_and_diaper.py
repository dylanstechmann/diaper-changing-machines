"""Subsystem 8: Canonical nonliving articulated test mannequin, strict occupant
head/torso keep-out volumes, and dual-mode compliant diaper proxy."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import cadquery as cq

from diaper_machines.core.params import (
    KeepOutZone,
    PartNode,
    compose_locations,
    load_phantom_config,
    make_location,
)

from ._geom import cylinder_along, rounded_plate


def build_phantom_keepouts(
    *,
    root: Path | None = None,
    phantom_size: str = "nominal_12m",
    bed_origin: cq.Location | None = None,
    pad_top_z_mm: float = 40.0,
    pelvis_center_x_mm: float = 95.0,
) -> tuple[list[KeepOutZone], dict[str, Any]]:
    """Build strict head and torso keep-out exclusion volumes positioned on a changing bed.

    Coordinate convention in bed-local frame:
    - Pelvis service datum sits at ``x = pelvis_center_x_mm``, ``y = 0``.
    - Torso & head extend toward ``-X`` (left of caregiver).
    - Legs extend toward ``+X`` (right of caregiver).
    - Pad top surface is at ``z = pad_top_z_mm``; occupant lies supine (+Z upward).
    """
    cfg = load_phantom_config(root)
    prof = cfg["profiles"][phantom_size]
    margins = cfg["keepout_margins_mm"]
    base = bed_origin or make_location()

    pelvis_len = float(prof["pelvis_length_mm"])
    torso_len = float(prof["torso_length_mm"])
    torso_w = float(prof["torso_width_mm"])
    torso_d = float(prof["torso_depth_mm"])
    neck_len = float(prof["neck_length_mm"])
    head_len = float(prof["head_length_mm"])
    head_dia = float(prof["head_diameter_mm"])

    # Compute axial X intervals strictly from fixed pelvis datum
    torso_x_max = pelvis_center_x_mm - pelvis_len / 2.0
    torso_x_min = torso_x_max - torso_len
    torso_cx = 0.5 * (torso_x_min + torso_x_max)

    head_x_max = torso_x_min - neck_len
    head_x_min = head_x_max - head_len
    head_cx = 0.5 * (head_x_min + head_x_max)

    hm = float(margins["head_radial_margin_mm"])
    tm = float(margins["torso_radial_margin_mm"])

    # Head keep-out box/envelope starts just above mattress top (so the mattress itself stays clear by >= 15 mm!)
    # Wait: head/torso keep-out checks ALL rigid machine parts with zero exemptions, so we place the
    # keep-out envelope starting at z_base = pad_top_z_mm + 24.0 mm (head center height minus safety clearance)
    # Wait: even better! Place the actual anatomical head volume (pad_top_z_mm + 20 mm up to top + margin)
    # so the elastomer mattress itself sits >= 20 mm below the head keep-out, while ANY overhead beam/toolhead/
    # gantry/arm/bolster intruding into the head or torso zone is immediately caught!
    head_h = head_dia + hm
    head_z_bottom = pad_top_z_mm + 20.0
    head_shape = rounded_plate(head_len + hm, head_dia + hm, head_h, corner_r_mm=24.0)
    head_zone = KeepOutZone(
        name="occupant_head_keepout",
        shape=head_shape,
        location=compose_locations(base, make_location((head_cx, 0.0, head_z_bottom + head_h / 2.0))),
        zone_type="head",
        min_clearance_mm=float(margins["head_min_clearance_mm"]),
        exempt_parts=(),
        description=f"Strict head exclusion envelope ({prof['label']}); simulation-only nominal input",
    )

    torso_h = torso_d + tm
    torso_z_bottom = pad_top_z_mm + 20.0
    torso_shape = rounded_plate(torso_len + tm * 0.5, torso_w + tm, torso_h, corner_r_mm=20.0)
    torso_zone = KeepOutZone(
        name="occupant_torso_keepout",
        shape=torso_shape,
        location=compose_locations(base, make_location((torso_cx, 0.0, torso_z_bottom + torso_h / 2.0))),
        zone_type="torso",
        min_clearance_mm=float(margins["torso_min_clearance_mm"]),
        exempt_parts=(),
        description=f"Strict torso exclusion envelope ({prof['label']}); simulation-only nominal input",
    )

    summary = {
        "phantom_size": phantom_size,
        "label": prof["label"],
        "total_length_mm": prof["total_length_mm"],
        "total_mass_kg": prof["total_mass_kg"],
        "pelvis_center_x_mm": pelvis_center_x_mm,
        "torso_x_span_mm": [round(torso_x_min, 2), round(torso_x_max, 2)],
        "head_x_span_mm": [round(head_x_min, 2), round(head_x_max, 2)],
    }
    return [head_zone, torso_zone], summary


def build_phantom_reference_parts(
    *,
    root: Path | None = None,
    phantom_size: str = "nominal_12m",
    bed_origin: cq.Location | None = None,
    pad_top_z_mm: float = 40.0,
    pelvis_center_x_mm: float = 95.0,
    pelvis_lift_mm: float = 0.0,
    diaper_mode: str = "standard_tabbed",
) -> list[PartNode]:
    """Build non-colliding visual reference parts for the articulated nonliving test mannequin
    and compliant hinged-flap diaper proxy (``category='keepout-reference'``)."""
    cfg = load_phantom_config(root)
    prof = cfg["profiles"][phantom_size]
    d_cfg = cfg["diaper_proxy"][diaper_mode]
    base = bed_origin or make_location()

    def loc(xyz: tuple[float, float, float], rot_axis=None, rot_deg: float = 0.0) -> cq.Location:
        return compose_locations(base, make_location(xyz, rot_axis, rot_deg))

    pelvis_len = float(prof["pelvis_length_mm"])
    torso_len = float(prof["torso_length_mm"])
    neck_len = float(prof["neck_length_mm"])
    head_len = float(prof["head_length_mm"])
    head_dia = float(prof["head_diameter_mm"])
    torso_w = float(prof["torso_width_mm"])
    torso_d = float(prof["torso_depth_mm"])
    pelvis_w = float(prof["pelvis_width_mm"])
    pelvis_d = float(prof["pelvis_depth_mm"])
    thigh_len = float(prof["thigh_length_mm"])
    thigh_dia = float(prof["thigh_diameter_mm"])

    torso_cx = pelvis_center_x_mm - pelvis_len / 2.0 - torso_len / 2.0
    head_cx = torso_cx - torso_len / 2.0 - neck_len - head_len / 2.0
    thigh_x = pelvis_center_x_mm + pelvis_len / 2.0 + thigh_len / 2.0

    parts = [
        PartNode(
            name="phantom_head_ref",
            shape=cq.Solid.makeSphere(head_dia / 2.0),
            location=loc((head_cx, 0.0, pad_top_z_mm + head_dia / 2.0)),
            category="keepout-reference",
            material="silicone_shore30a",
            description="Nonliving test mannequin head reference envelope (simulation only)",
            moving=False,
            color=(0.88, 0.78, 0.72),
            subsystem="phantom_and_diaper",
        ),
        PartNode(
            name="phantom_torso_ref",
            shape=rounded_plate(torso_len, torso_w, torso_d, corner_r_mm=28.0),
            location=loc((torso_cx, 0.0, pad_top_z_mm + torso_d / 2.0)),
            category="keepout-reference",
            material="silicone_shore30a",
            description="Nonliving test mannequin torso reference envelope",
            moving=False,
            color=(0.86, 0.76, 0.70),
            subsystem="phantom_and_diaper",
        ),
        PartNode(
            name="phantom_pelvis_ref",
            shape=rounded_plate(pelvis_len, pelvis_w, pelvis_d, corner_r_mm=24.0),
            location=loc((pelvis_center_x_mm, 0.0, pad_top_z_mm + pelvis_d / 2.0 + pelvis_lift_mm)),
            category="keepout-reference",
            material="silicone_shore30a",
            description="Nonliving test mannequin pelvis reference envelope",
            moving=False,
            color=(0.85, 0.75, 0.69),
            subsystem="phantom_and_diaper",
        ),
    ]

    for side, sy in (("left", 1.0), ("right", -1.0)):
        parts.append(
            PartNode(
                name=f"phantom_thigh_{side}_ref",
                shape=cylinder_along(thigh_len, thigh_dia / 2.0, axis="x"),
                location=loc((thigh_x, sy * pelvis_w * 0.28, pad_top_z_mm + thigh_dia / 2.0 + pelvis_lift_mm)),
                category="keepout-reference",
                material="silicone_shore30a",
                description=f"Nonliving test mannequin thigh reference ({side})",
                moving=False,
                color=(0.86, 0.76, 0.70),
                subsystem="phantom_and_diaper",
            )
        )

    # Compliant diaper proxy envelope seated beneath pelvis
    diaper_shape = rounded_plate(
        float(d_cfg["core_width_mm"]),
        float(d_cfg["wing_span_mm"]),
        float(d_cfg["core_thickness_mm"]),
        corner_r_mm=12.0,
    )
    parts.append(
        PartNode(
            name="phantom_diaper_proxy_ref",
            shape=diaper_shape,
            location=loc((pelvis_center_x_mm, 0.0, pad_top_z_mm + float(d_cfg["core_thickness_mm"]) / 2.0 + pelvis_lift_mm)),
            category="keepout-reference",
            material="silicone_shore30a",
            description=f"Compliant diaper proxy envelope ({diaper_mode})",
            moving=False,
            color=(0.95, 0.95, 0.92),
            subsystem="phantom_and_diaper",
        )
    )
    return parts
