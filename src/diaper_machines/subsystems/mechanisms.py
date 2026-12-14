"""Subsystem 7: Analytical mechanism synthesis + exact CadQuery/DXF solid generators.

Includes:
- ``FourBarSynthesizer`` (SciPy/Shapely Grashof check, transmission angle >= 40 deg,
  mechanical advantage curve, 2D swept envelope, 3D clevis links + DXF profiles)
- ``GenevaIndexer`` (exact n-slot wheel, locking crescent, 75% dwell for n=4,
  velocity/acceleration/jerk profiles, 3D solids + DXF)
- ``GasStrutBalancer`` (SciPy moment-equilibrium solver for Murphy fold-down table,
  <= 25 N handle effort across 0-90 deg, positive over-center stow detent, 3D telescoping struts)
- ``OrbitalCArmDrive`` & ``ContinuumTendonSegment`` (Wave-2-ready parametric kinematics + solids).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache
from typing import Any

import cadquery as cq
import numpy as np
from scipy.optimize import minimize_scalar
from shapely.geometry import LineString
from shapely.ops import unary_union

from diaper_machines.core.params import ContactRule, PartNode, compose_locations, make_location

from ._geom import cylinder_along, dogbone_link_profile, extruded_polygon, hollow_cylinder_along


@dataclass(frozen=True)
class FourBarPose:
    theta2_deg: float
    theta3_deg: float
    theta4_deg: float
    transmission_angle_deg: float
    mechanical_advantage: float
    o2_xy: tuple[float, float]
    a_xy: tuple[float, float]
    b_xy: tuple[float, float]
    o4_xy: tuple[float, float]


class FourBarSynthesizer:
    """Analytical planar 4-bar linkage solver, Grashof/transmission verifier, and CAD/DXF builder."""

    def __init__(
        self,
        l1_ground_mm: float,
        l2_crank_mm: float,
        l3_coupler_mm: float,
        l4_rocker_mm: float,
        *,
        branch: int = 1,
    ) -> None:
        self.l1 = float(l1_ground_mm)
        self.l2 = float(l2_crank_mm)
        self.l3 = float(l3_coupler_mm)
        self.l4 = float(l4_rocker_mm)
        self.branch = 1 if branch >= 0 else -1

    def grashof_classification(self) -> dict[str, Any]:
        links = [self.l1, self.l2, self.l3, self.l4]
        s, p, q, l_max = sorted(links)
        is_grashof = (s + l_max) <= (p + q) + 1e-9
        if not is_grashof:
            kind = "non_grashof_triple_rocker"
        elif abs(s - self.l2) < 1e-9:
            kind = "crank_rocker"
        elif abs(s - self.l1) < 1e-9:
            kind = "double_crank"
        elif abs(s - self.l3) < 1e-9:
            kind = "grashof_double_rocker"
        else:
            kind = "rocker_crank"
        return {
            "is_grashof": bool(is_grashof),
            "classification": kind,
            "s_plus_l_mm": round(s + l_max, 4),
            "p_plus_q_mm": round(p + q, 4),
            "margin_mm": round((p + q) - (s + l_max), 4),
        }

    def solve_pose(self, theta2_deg: float) -> FourBarPose:
        th2 = math.radians(theta2_deg)
        o2 = (0.0, 0.0)
        o4 = (self.l1, 0.0)
        ax = self.l2 * math.cos(th2)
        ay = self.l2 * math.sin(th2)

        dx = o4[0] - ax
        dy = o4[1] - ay
        d = math.hypot(dx, dy)
        if d <= abs(self.l3 - self.l4) + 1e-6 or d >= (self.l3 + self.l4) - 1e-6:
            raise ValueError(
                f"4-bar linkage cannot assemble at theta2={theta2_deg:.2f} deg (d={d:.3f} mm, "
                f"range=({abs(self.l3 - self.l4):.3f}, {self.l3 + self.l4:.3f}))"
            )

        # Circle-circle intersection for joint B
        a_proj = (self.l3 * self.l3 - self.l4 * self.l4 + d * d) / (2.0 * d)
        h_sq = max(0.0, self.l3 * self.l3 - a_proj * a_proj)
        h = math.sqrt(h_sq)
        px = ax + a_proj * dx / d
        py = ay + a_proj * dy / d
        bx = px - self.branch * h * dy / d
        by = py + self.branch * h * dx / d

        th3 = math.atan2(by - ay, bx - ax)
        th4 = math.atan2(by - o4[1], bx - o4[0])

        cos_mu = max(-1.0, min(1.0, (self.l3 * self.l3 + self.l4 * self.l4 - d * d) / (2.0 * self.l3 * self.l4)))
        mu_deg = math.degrees(math.acos(cos_mu))

        # Instantaneous angular velocity ratio d(th4)/d(th2) = (L2 * sin(th2 - th3)) / (L4 * sin(th4 - th3))
        denom = self.l2 * math.sin(th2 - th3)
        numer = self.l4 * math.sin(th4 - th3)
        ma = abs(numer / denom) if abs(denom) > 1e-6 else float("inf")

        return FourBarPose(
            theta2_deg=round(theta2_deg, 4),
            theta3_deg=round(math.degrees(th3), 4),
            theta4_deg=round(math.degrees(th4), 4),
            transmission_angle_deg=round(mu_deg, 4),
            mechanical_advantage=round(ma, 4) if math.isfinite(ma) else 999.0,
            o2_xy=o2,
            a_xy=(ax, ay),
            b_xy=(bx, by),
            o4_xy=o4,
        )

    def analyze_stroke(
        self,
        theta2_start_deg: float,
        theta2_end_deg: float,
        *,
        samples: int = 41,
        min_transmission_deg: float = 40.0,
        max_transmission_deg: float = 140.0,
        link_half_width_mm: float = 10.0,
    ) -> dict[str, Any]:
        grashof = self.grashof_classification()
        angles = np.linspace(theta2_start_deg, theta2_end_deg, samples)
        poses: list[FourBarPose] = []
        swept_polys = []
        failures: list[dict[str, Any]] = []

        if not grashof["is_grashof"]:
            failures.append(
                {
                    "check": "four_bar_grashof",
                    "message": "4-bar linkage fails Grashof criterion (s + l > p + q).",
                    **grashof,
                }
            )

        for ang in angles:
            try:
                p = self.solve_pose(float(ang))
                poses.append(p)
                swept_polys.append(LineString([p.o2_xy, p.a_xy]).buffer(link_half_width_mm))
                swept_polys.append(LineString([p.a_xy, p.b_xy]).buffer(link_half_width_mm))
                swept_polys.append(LineString([p.o4_xy, p.b_xy]).buffer(link_half_width_mm))
            except ValueError as exc:
                failures.append({"check": "four_bar_assembly", "theta2_deg": float(ang), "message": str(exc)})

        if poses:
            mus = [p.transmission_angle_deg for p in poses]
            mas = [p.mechanical_advantage for p in poses]
            th4s = [p.theta4_deg for p in poses]
            min_mu = min(mus)
            max_mu = max(mus)
            if min_mu < min_transmission_deg - 1e-6 or max_mu > max_transmission_deg + 1e-6:
                failures.append(
                    {
                        "check": "four_bar_transmission_angle",
                        "min_transmission_deg": round(min_mu, 4),
                        "max_transmission_deg": round(max_mu, 4),
                        "allowed_range_deg": [min_transmission_deg, max_transmission_deg],
                    }
                )
            union_poly = unary_union(swept_polys)
            swept_bounds = [round(v, 3) for v in union_poly.bounds]
            swept_area = round(float(union_poly.area), 2)
        else:
            min_mu = 0.0
            max_mu = 0.0
            mas = [0.0]
            th4s = [0.0]
            swept_bounds = [0.0, 0.0, 0.0, 0.0]
            swept_area = 0.0

        return {
            "status": "pass" if not failures else "fail",
            "lengths_mm": {"L1": self.l1, "L2": self.l2, "L3": self.l3, "L4": self.l4},
            "grashof": grashof,
            "theta2_range_deg": [theta2_start_deg, theta2_end_deg],
            "theta4_range_deg": [round(min(th4s), 4), round(max(th4s), 4)],
            "rocker_sweep_deg": round(max(th4s) - min(th4s), 4),
            "min_transmission_angle_deg": round(min_mu, 4),
            "max_transmission_angle_deg": round(max_mu, 4),
            "mechanical_advantage_min": round(min(mas), 4),
            "mechanical_advantage_max": round(max(mas), 4),
            "mechanical_advantage_mean": round(float(np.mean(mas)), 4),
            "swept_2d_bounds_mm": swept_bounds,
            "swept_2d_area_mm2": swept_area,
            "failures": failures,
        }

    def build_3d_links(
        self,
        *,
        prefix: str,
        plane_origin: cq.Location,
        theta2_deg: float,
        link_thickness_mm: float = 8.0,
        end_radius_mm: float = 12.0,
        waist_half_width_mm: float = 8.5,
        pin_diameter_mm: float = 8.0,
        layer_gap_mm: float = 2.5,
        ground_pin_back_y_mm: float | None = None,
    ) -> tuple[list[PartNode], list[ContactRule], FourBarPose]:
        """Build 3D planar linkage bars (in local XZ plane, layered cleanly in Y to avoid link collision)."""
        pose = self.solve_pose(theta2_deg)
        parts: list[PartNode] = []
        contacts: list[ContactRule] = []
        bore_dia = pin_diameter_mm + 0.5
        step_y = link_thickness_mm + layer_gap_mm

        specs = [
            ("crank", self.l2, pose.o2_xy, pose.theta2_deg, -step_y, (0.20, 0.50, 0.78)),
            ("coupler", self.l3, pose.a_xy, pose.theta3_deg, 0.0, (0.90, 0.54, 0.18)),
            ("rocker", self.l4, pose.o4_xy, pose.theta4_deg, step_y, (0.22, 0.66, 0.54)),
        ]
        for lname, length, (ox, oz), ang_deg, y_off, col in specs:
            poly = dogbone_link_profile(length, end_radius_mm, waist_half_width_mm)
            holes = [(0.0, 0.0, bore_dia), (length, 0.0, bore_dia)]
            # Extrude in XZ plane so local X runs along link, Z is perpendicular, Y is thickness!
            # Note: CadQuery XZ plane has local X = +X, local Y = +Z, normal = -Y.
            shape = extruded_polygon(poly, link_thickness_mm, plane="XZ", centered=True, holes_2d=holes)
            # Negative rotation around Y rotates +X toward +Z (standard CCW in XZ plane!)
            loc = compose_locations(
                plane_origin,
                make_location((ox, y_off, oz), rot_axis=(0.0, 1.0, 0.0), rot_deg=-ang_deg),
            )
            parts.append(
                PartNode(
                    name=f"{prefix}_{lname}_link",
                    shape=shape,
                    location=loc,
                    category="fabricated-study",
                    material="aluminum_6061",
                    description=f"4-bar {lname} link (L={length:.1f} mm, bores={bore_dia:.1f} mm)",
                    moving=True,
                    color=col,
                    subsystem="mechanisms",
                    printable=True,
                    dxf_profile_2d=poly,
                    dxf_holes_2d=holes,
                    dxf_name=f"{prefix}_{lname}_link",
                )
            )

        # Build the 4 precision clevis pivot pins spanning the exact mating link layers (and ground brackets!)
        o2_back_y = ground_pin_back_y_mm if ground_pin_back_y_mm is not None else (-step_y + link_thickness_mm / 2.0 + 4.0)
        o4_back_y = ground_pin_back_y_mm if ground_pin_back_y_mm is not None else (step_y + link_thickness_mm / 2.0 + 4.0)
        pin_specs = [
            ("o2", pose.o2_xy, -step_y - link_thickness_mm / 2.0 - 4.0, o2_back_y, False, [f"{prefix}_crank_link"]),
            ("a", pose.a_xy, -step_y - link_thickness_mm / 2.0 - 2.0, link_thickness_mm / 2.0 + 2.0, True, [f"{prefix}_crank_link", f"{prefix}_coupler_link"]),
            ("b", pose.b_xy, -link_thickness_mm / 2.0 - 2.0, step_y + link_thickness_mm / 2.0 + 2.0, True, [f"{prefix}_coupler_link", f"{prefix}_rocker_link"]),
            ("o4", pose.o4_xy, step_y - link_thickness_mm / 2.0 - 4.0, o4_back_y, False, [f"{prefix}_rocker_link"]),
        ]
        for pname, (px, pz), y0, y1, is_mov, mates in pin_specs:
            plen = y1 - y0
            ymid = 0.5 * (y0 + y1)
            full_pin = f"{prefix}_pin_{pname}"
            parts.append(
                PartNode(
                    name=full_pin,
                    shape=cylinder_along(plen, pin_diameter_mm / 2.0, axis="y"),
                    location=compose_locations(plane_origin, make_location((px, ymid, pz))),
                    category="stock",
                    material="steel",
                    description=f"4-bar clevis pivot pin {pname.upper()} (D={pin_diameter_mm:.1f} mm)",
                    moving=is_mov,
                    color=(0.70, 0.74, 0.78),
                    subsystem="mechanisms",
                )
            )
            for mate_link in mates:
                contacts.append(ContactRule(full_pin, mate_link, "sliding", min_clearance_mm=0.2))

        return parts, contacts, pose


class GenevaIndexer:
    """Analytical n-slot Geneva indexing mechanism with locking crescent & DXF/3D solid export."""

    def __init__(
        self,
        slots: int = 4,
        center_distance_mm: float = 160.0,
        pin_diameter_mm: float = 14.0,
        slot_clearance_mm: float = 0.4,
        locking_disc_radius_mm: float | None = None,
        crescent_clearance_mm: float = 0.6,
    ) -> None:
        if slots < 3:
            raise ValueError("Geneva wheel requires at least 3 slots")
        self.slots = int(slots)
        self.center_distance = float(center_distance_mm)
        self.pin_diameter = float(pin_diameter_mm)
        self.slot_clearance = float(slot_clearance_mm)
        self.crank_radius = self.center_distance * math.sin(math.pi / self.slots)
        self.wheel_radius = math.sqrt(max(1.0, self.center_distance**2 - self.crank_radius**2))
        self.slot_width = self.pin_diameter + 2.0 * self.slot_clearance
        self.dwell_ratio = 0.5 + 1.0 / self.slots
        self.locking_disc_radius = (
            float(locking_disc_radius_mm)
            if locking_disc_radius_mm is not None
            else round(self.crank_radius * 0.60, 3)
        )
        self.crescent_clearance = float(crescent_clearance_mm)
        self.crescent_hub_radius = round(min(self.locking_disc_radius * 0.50, max(12.0, self.center_distance - self.wheel_radius - 12.0)), 3)

    def solve_pose(self, crank_deg: float) -> dict[str, Any]:
        """Solve exact Geneva wheel angle and drive-pin position for any continuous crank angle.

        Convention:
        - Wheel center at ``(0, 0)``, drive crank center at ``(center_distance, 0)``.
        - ``crank_deg = 0`` places drive pin at mid-index ``(center_distance - crank_radius, 0)``.
        - Engagement spans ``[-half_engage, +half_engage]`` (``[-45, +45] deg`` for 4 slots);
          the remaining ``270 deg`` (75% of revolution) is positive crescent-locked dwell.
        """
        step_deg = 360.0 / self.slots
        half_engage_deg = 90.0 - 180.0 / self.slots
        # Decompose continuous crank rotation into complete revolutions + local alpha in (-180, 180]
        rev = math.floor((crank_deg + 180.0) / 360.0)
        alpha_deg = crank_deg - 360.0 * rev
        alpha_rad = math.radians(alpha_deg)
        rho = self.crank_radius / self.center_distance

        if abs(alpha_deg) <= half_engage_deg + 1e-9:
            in_dwell = False
            phi_local_deg = math.degrees(math.atan2(rho * math.sin(alpha_rad), 1.0 - rho * math.cos(alpha_rad)))
            wheel_deg = rev * step_deg + phi_local_deg
        else:
            in_dwell = True
            # Dwell holds wheel at half-index offset (+45 deg for alpha > 45, -45 deg for alpha < -45)
            wheel_deg = rev * step_deg + (step_deg / 2.0 if alpha_deg > 0.0 else -step_deg / 2.0)

        pin_x = self.center_distance - self.crank_radius * math.cos(alpha_rad)
        pin_y = self.crank_radius * math.sin(alpha_rad)
        return {
            "crank_deg": round(crank_deg, 4),
            "alpha_deg": round(alpha_deg, 4),
            "wheel_deg": round(wheel_deg, 4),
            "in_dwell": in_dwell,
            "pin_xy_mm": (round(pin_x, 4), round(pin_y, 4)),
        }

    def kinematic_profile(self, samples: int = 61) -> dict[str, Any]:
        rho = self.crank_radius / self.center_distance
        half_engage = math.pi / 2.0 - math.pi / self.slots
        alphas = np.linspace(-half_engage, half_engage, samples)
        denom = 1.0 - 2.0 * rho * np.cos(alphas) + rho * rho
        vel = rho * (np.cos(alphas) - rho) / denom
        acc = -(rho * (1.0 - rho * rho) * np.sin(alphas)) / (denom**2)
        jerk = np.gradient(acc, alphas)

        # Verify physical pin/slot clearance, hub clearance, and locking crescent geometry
        failures: list[dict[str, Any]] = []
        if self.slot_clearance < 0.1 or self.slot_clearance > 2.0:
            failures.append(
                {
                    "check": "geneva_pin_slot_clearance",
                    "slot_clearance_mm": round(self.slot_clearance, 4),
                    "allowed_range_mm": [0.1, 2.0],
                }
            )
        if self.crescent_clearance < 0.15 or self.crescent_clearance > 2.5:
            failures.append(
                {
                    "check": "geneva_crescent_clearance",
                    "crescent_clearance_mm": round(self.crescent_clearance, 4),
                    "allowed_range_mm": [0.15, 2.5],
                }
            )
        min_root_x = self.center_distance - self.crank_radius - self.pin_diameter / 2.0 - 2.0
        if min_root_x <= 18.0:
            failures.append(
                {
                    "check": "geneva_hub_wall_clearance",
                    "min_slot_root_radius_mm": round(min_root_x, 4),
                    "message": "Geneva slot root encroaches on central drive hub bore.",
                }
            )
        # Ensure concave locking arc does not cut into adjacent drive slots
        lock_cut_r = self.locking_disc_radius + self.crescent_clearance
        cos_cut = (self.center_distance**2 + self.wheel_radius**2 - lock_cut_r**2) / (
            2.0 * self.center_distance * self.wheel_radius
        )
        cut_half_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_cut))))
        slot_half_deg = math.degrees(math.asin(min(0.99, (self.slot_width / 2.0) / self.wheel_radius)))
        lug_angular_margin_deg = (180.0 / self.slots) - cut_half_deg - slot_half_deg
        if lug_angular_margin_deg < 6.0:
            failures.append(
                {
                    "check": "geneva_lug_integrity",
                    "lug_angular_margin_deg": round(lug_angular_margin_deg, 3),
                    "required_min_deg": 6.0,
                }
            )

        return {
            "status": "pass" if not failures else "fail",
            "slots": self.slots,
            "center_distance_mm": round(self.center_distance, 4),
            "crank_radius_mm": round(self.crank_radius, 4),
            "wheel_radius_mm": round(self.wheel_radius, 4),
            "pin_diameter_mm": round(self.pin_diameter, 4),
            "slot_width_mm": round(self.slot_width, 4),
            "pin_radial_clearance_mm": round(self.slot_clearance, 4),
            "locking_disc_radius_mm": round(self.locking_disc_radius, 4),
            "crescent_clearance_mm": round(self.crescent_clearance, 4),
            "lug_angular_margin_deg": round(lug_angular_margin_deg, 3),
            "dwell_ratio": round(self.dwell_ratio, 4),
            "index_angle_deg": round(360.0 / self.slots, 4),
            "peak_velocity_ratio": round(float(np.max(np.abs(vel))), 4),
            "peak_accel_ratio": round(float(np.max(np.abs(acc))), 4),
            "peak_jerk_ratio": round(float(np.max(np.abs(jerk))), 4),
            "failures": failures,
        }

    def wheel_profile_2d(self, arc_segments: int = 8) -> list[tuple[float, float]]:
        """Generate exact 2D polygon of the n-slot Geneva wheel with concave locking arcs for DXF."""
        step = 2.0 * math.pi / self.slots
        r_out = self.wheel_radius
        r_root = max(20.0, self.center_distance - self.crank_radius - self.pin_diameter * 0.55)
        hw = self.slot_width / 2.0
        half_slot_ang = math.asin(min(0.95, hw / r_out))
        lock_r = self.locking_disc_radius + self.crescent_clearance
        cos_cut = max(-1.0, min(1.0, (self.center_distance**2 + r_out**2 - lock_r**2) / (2.0 * self.center_distance * r_out)))
        cut_half_ang = math.acos(cos_cut)

        pts: list[tuple[float, float]] = []
        for i in range(self.slots):
            a_slot = i * step
            # Slot right wall -> root -> left wall
            for lx, ly in ((r_out * math.cos(half_slot_ang), -hw), (r_root, -hw), (r_root, hw), (r_out * math.cos(half_slot_ang), hw)):
                ca, sa = math.cos(a_slot), math.sin(a_slot)
                pts.append((round(lx * ca - ly * sa, 4), round(lx * sa + ly * ca, 4)))

            # Outer rim from slot exit to locking-arc entry
            a_mid = (i + 0.5) * step
            a1 = a_slot + half_slot_ang
            a2 = a_mid - cut_half_ang
            for k in range(1, 4):
                ak = a1 + (a2 - a1) * (k / 3.0)
                pts.append((round(r_out * math.cos(ak), 4), round(r_out * math.sin(ak), 4)))

            # Concave circular locking cutout centered at (C * cos(a_mid), C * sin(a_mid))
            cx, cy = self.center_distance * math.cos(a_mid), self.center_distance * math.sin(a_mid)
            p_start = (r_out * math.cos(a2), r_out * math.sin(a2))
            p_end = (r_out * math.cos(a_mid + cut_half_ang), r_out * math.sin(a_mid + cut_half_ang))
            b0 = math.atan2(p_start[1] - cy, p_start[0] - cx)
            b1 = math.atan2(p_end[1] - cy, p_end[0] - cx)
            # Ensure short arc curving INWARD toward origin
            diff = (b1 - b0 + math.pi) % (2.0 * math.pi) - math.pi
            for k in range(1, arc_segments):
                bk = b0 + diff * (k / float(arc_segments))
                pts.append((round(cx + lock_r * math.cos(bk), 4), round(cy + lock_r * math.sin(bk), 4)))

            # Outer rim from locking-arc exit to next slot entry
            a3 = a_mid + cut_half_ang
            a4 = (i + 1) * step - half_slot_ang
            for k in range(0, 3):
                ak = a3 + (a4 - a3) * (k / 3.0)
                pts.append((round(r_out * math.cos(ak), 4), round(r_out * math.sin(ak), 4)))
        return pts

    def crescent_profile_2d(self, arc_segments: int = 20) -> list[tuple[float, float]]:
        """2D polygon of the crescent locking cam (pin ray at -X; locking arc on +X side [95..265 deg])."""
        pts: list[tuple[float, float]] = []
        r_lock = self.locking_disc_radius
        r_hub = self.crescent_hub_radius
        # Local frame: crank center (0,0), pin lies along -X (180 deg in standard XY -> -X is pi)
        # Locking crescent sits opposite the pin (around +X, i.e. angle in [-82, +82] deg!)
        a_start = math.radians(-82.0)
        a_end = math.radians(82.0)
        for k in range(arc_segments + 1):
            a = a_start + (a_end - a_start) * (k / float(arc_segments))
            pts.append((round(r_lock * math.cos(a), 4), round(r_lock * math.sin(a), 4)))
        for k in range(arc_segments + 1):
            a = a_end + (2.0 * math.pi - (a_end - a_start)) * (k / float(arc_segments))
            pts.append((round(r_hub * math.cos(a), 4), round(r_hub * math.sin(a), 4)))
        return pts

    def build_wheel_solid(
        self,
        thickness_mm: float = 16.0,
        hub_bore_mm: float = 24.0,
        include_locking_arcs: bool = True,
    ) -> cq.Shape:
        return _cached_geneva_wheel_solid(
            self.slots,
            round(self.center_distance, 6),
            round(self.pin_diameter, 6),
            round(self.slot_clearance, 6),
            round(self.locking_disc_radius, 6),
            round(self.crescent_clearance, 6),
            round(float(thickness_mm), 6),
            round(float(hub_bore_mm), 6),
            bool(include_locking_arcs),
        )

    def build_crescent_solid(self, thickness_mm: float = 14.0, shaft_bore_mm: float = 18.0) -> cq.Shape:
        poly = self.crescent_profile_2d()
        return extruded_polygon(poly, thickness_mm, plane="XY", centered=True, holes_2d=[(0.0, 0.0, shaft_bore_mm)])


@lru_cache(maxsize=64)
def _cached_geneva_wheel_solid(
    slots: int,
    center_distance: float,
    pin_diameter: float,
    slot_clearance: float,
    locking_disc_radius: float,
    crescent_clearance: float,
    thickness_mm: float,
    hub_bore_mm: float,
    include_locking_arcs: bool,
) -> cq.Shape:
    crank_r = center_distance * math.sin(math.pi / slots)
    wheel_r = math.sqrt(max(1.0, center_distance**2 - crank_r**2))
    slot_w = pin_diameter + 2.0 * slot_clearance
    wheel = cq.Workplane("XY").circle(wheel_r).extrude(thickness_mm / 2.0, both=True)
    slot_depth = wheel_r - (center_distance - crank_r) + pin_diameter * 0.65
    for i in range(slots):
        ang_deg = i * (360.0 / slots)
        slot_box = (
            cq.Workplane("XY")
            .center(wheel_r - slot_depth / 2.0 + 4.0, 0.0)
            .box(slot_depth + 8.0, slot_w, thickness_mm + 4.0)
            .rotate((0, 0, 0), (0, 0, 1), ang_deg)
        )
        wheel = wheel.cut(slot_box)
        if include_locking_arcs:
            mid_rad = math.radians((i + 0.5) * (360.0 / slots))
            cx = center_distance * math.cos(mid_rad)
            cy = center_distance * math.sin(mid_rad)
            lock_cut = (
                cq.Workplane("XY")
                .center(cx, cy)
                .circle(locking_disc_radius + crescent_clearance)
                .extrude(thickness_mm + 4.0, both=True)
            )
            wheel = wheel.cut(lock_cut)
    bore = cq.Workplane("XY").circle(hub_bore_mm / 2.0).extrude(thickness_mm + 4.0, both=True)
    return wheel.cut(bore).val()


class GasStrutBalancer:
    """SciPy moment-equilibrium solver for counterbalanced Murphy fold-down tables.

    Frame convention (local YZ plane, hinge pivot at (0, 0)):
    - ``theta = 0 deg``: stowed vertical against wall (``u_t = (0, +1)`` up, ``u_up = (+1, 0)`` toward wall).
    - ``theta = 90 deg``: deployed horizontal (``u_t = (-1, 0)`` toward room, ``u_up = (0, +1)`` up).
    - Compression gas struts push ``P_table`` away from ``P_wall``; positive torque opens table.
    """

    def __init__(
        self,
        *,
        table_mass_kg: float = 9.5,
        cg_radius_mm: float = 245.0,
        cg_normal_mm: float = 28.0,
        handle_radius_mm: float = 540.0,
        wall_anchor_yz_mm: tuple[float, float] = (32.0, -255.0),
        table_anchor_rh_mm: tuple[float, float] = (175.0, -18.0),
        num_struts: int = 2,
        polytropic_k_ratio: float = 1.22,
        strut_min_length_mm: float = 260.0,
        strut_max_length_mm: float = 475.0,
        force_per_strut_n: float | None = None,
    ) -> None:
        self.mass_kg = float(table_mass_kg)
        self.cg_r = float(cg_radius_mm)
        self.cg_h = float(cg_normal_mm)
        self.handle_r = float(handle_radius_mm)
        self.wall_anchor = (float(wall_anchor_yz_mm[0]), float(wall_anchor_yz_mm[1]))
        self.table_anchor = (float(table_anchor_rh_mm[0]), float(table_anchor_rh_mm[1]))
        self.num_struts = int(num_struts)
        self.k_ratio = float(polytropic_k_ratio)
        self.min_len = float(strut_min_length_mm)
        self.max_len = float(strut_max_length_mm)
        self._explicit_force_n = force_per_strut_n

    def table_point_yz(self, r_mm: float, h_mm: float, theta_deg: float) -> tuple[float, float]:
        th = math.radians(theta_deg)
        y = -r_mm * math.sin(th) + h_mm * math.cos(th)
        z = r_mm * math.cos(th) + h_mm * math.sin(th)
        return (y, z)

    def strut_geometry(self, theta_deg: float) -> tuple[tuple[float, float], tuple[float, float], float]:
        pw = self.wall_anchor
        pt = self.table_point_yz(self.table_anchor[0], self.table_anchor[1], theta_deg)
        length = math.hypot(pt[0] - pw[0], pt[1] - pw[1])
        return pw, pt, length

    def eval_at_angle(self, theta_deg: float, force_ext_per_strut_n: float) -> dict[str, float]:
        g = 9.81
        y_cg, _ = self.table_point_yz(self.cg_r, self.cg_h, theta_deg)
        # Positive torque opens table (increases theta from 0 -> 90 deg)
        tau_grav_nm = -self.mass_kg * g * (y_cg / 1000.0)

        pw, pt, length = self.strut_geometry(theta_deg)
        stroke = max(1.0, self.max_len - self.min_len)
        comp_frac = max(0.0, min(1.0, (self.max_len - length) / stroke))
        f_single = force_ext_per_strut_n * (1.0 + (self.k_ratio - 1.0) * comp_frac)
        f_total = self.num_struts * f_single

        ey = (pt[0] - pw[0]) / length
        ez = (pt[1] - pw[1]) / length
        # Torque about +X = y * F_z - z * F_y (positive = opens table, negative = closes table)
        tau_strut_nm = ((pt[0] * ez - pt[1] * ey) / 1000.0) * f_total

        tau_net_nm = tau_grav_nm + tau_strut_nm
        handle_effort_n = tau_net_nm / (self.handle_r / 1000.0)
        return {
            "theta_deg": round(theta_deg, 2),
            "strut_length_mm": round(length, 3),
            "strut_force_total_n": round(f_total, 3),
            "gravity_torque_nm": round(tau_grav_nm, 4),
            "strut_torque_nm": round(tau_strut_nm, 4),
            "net_torque_nm": round(tau_net_nm, 4),
            "handle_effort_n": round(handle_effort_n, 4),
        }

    def solve_and_verify(
        self,
        *,
        max_handle_effort_n: float = 25.0,
        samples: int = 37,
    ) -> dict[str, Any]:
        angles = np.linspace(0.0, 90.0, samples)
        if self._explicit_force_n is not None:
            f_opt = float(self._explicit_force_n)
        else:
            def objective(f_val: float) -> float:
                efforts = [abs(self.eval_at_angle(float(a), f_val)["handle_effort_n"]) for a in angles]
                stow_tau = self.eval_at_angle(0.0, f_val)["net_torque_nm"]
                detent_pen = 500.0 * max(0.0, stow_tau + 0.5) ** 2
                return float(max(efforts) ** 2 + 0.05 * np.mean(np.square(efforts)) + detent_pen)

            res = minimize_scalar(objective, bounds=(20.0, 500.0), method="bounded")
            f_opt = float(res.x)

        curve = [self.eval_at_angle(float(a), f_opt) for a in angles]
        max_effort = max(abs(pt["handle_effort_n"]) for pt in curve)
        lengths = [pt["strut_length_mm"] for pt in curve]
        min_l, max_l = min(lengths), max(lengths)
        stow_torque = curve[0]["net_torque_nm"]
        has_overcenter_detent = stow_torque < -0.1

        failures: list[dict[str, Any]] = []
        if max_effort > max_handle_effort_n + 1e-6:
            failures.append(
                {
                    "check": "gas_strut_handle_effort",
                    "max_handle_effort_n": round(max_effort, 4),
                    "limit_n": max_handle_effort_n,
                }
            )
        if not has_overcenter_detent:
            failures.append(
                {
                    "check": "gas_strut_overcenter_stow_detent",
                    "stow_net_torque_nm": round(stow_torque, 4),
                    "message": "Expected negative (wall-closing) over-center stow detent torque at theta=0 deg.",
                }
            )
        if min_l < self.min_len + 2.0 or max_l > self.max_len - 2.0:
            failures.append(
                {
                    "check": "gas_strut_stroke_bounds",
                    "observed_length_range_mm": [round(min_l, 3), round(max_l, 3)],
                    "allowed_length_range_mm": [self.min_len, self.max_len],
                }
            )

        return {
            "status": "pass" if not failures else "fail",
            "optimized_force_per_strut_n": round(f_opt, 3),
            "num_struts": self.num_struts,
            "max_handle_effort_n": round(max_effort, 4),
            "handle_effort_limit_n": max_handle_effort_n,
            "stow_detent_torque_nm": round(stow_torque, 4),
            "has_overcenter_stow_detent": has_overcenter_detent,
            "strut_length_range_mm": [round(min_l, 3), round(max_l, 3)],
            "strut_stroke_used_mm": round(max_l - min_l, 3),
            "curve_samples": curve[::6],
            "failures": failures,
        }

    def build_3d_strut(
        self,
        *,
        prefix: str,
        hinge_origin: cq.Location,
        x_offset_mm: float,
        theta_deg: float,
        cylinder_od_mm: float = 18.0,
        rod_od_mm: float = 8.0,
    ) -> tuple[list[PartNode], list[ContactRule]]:
        """Build telescoping gas-strut barrel + chrome piston rod + ball-studs at fold angle."""
        pw, pt, length = self.strut_geometry(theta_deg)
        dy = pt[0] - pw[0]
        dz = pt[1] - pw[1]
        # Angle of strut axis (+Z local -> direction (dy, dz)) via rotation about X:
        # R_x(ang) * (0, 0, 1) = (0, -sin(ang), cos(ang)) -> ang = atan2(-dy, dz)
        ang_deg = math.degrees(math.atan2(-dy, dz))
        stud_r = 6.5
        barrel_start = stud_r + 1.0
        rod_end = length - stud_r - 1.0
        barrel_len = min(self.min_len - 36.0, (rod_end - barrel_start) * 0.56)
        rod_len = max(20.0, (rod_end - barrel_start) - barrel_len + 18.0)

        parts: list[PartNode] = []
        contacts: list[ContactRule] = []

        barrel_loc = compose_locations(
            hinge_origin,
            make_location((x_offset_mm, pw[0], pw[1]), rot_axis=(1.0, 0.0, 0.0), rot_deg=ang_deg),
            make_location((0.0, 0.0, barrel_start + barrel_len / 2.0)),
        )
        barrel_name = f"{prefix}_strut_barrel"
        parts.append(
            PartNode(
                name=barrel_name,
                shape=hollow_cylinder_along(barrel_len, cylinder_od_mm / 2.0, rod_od_mm / 2.0 + 0.35, axis="z"),
                location=barrel_loc,
                category="purchased-envelope",
                material="steel",
                description=f"Gas spring cylinder barrel (OD={cylinder_od_mm:.0f} mm)",
                moving=True,
                color=(0.22, 0.25, 0.30),
                subsystem="mechanisms",
            )
        )

        rod_loc = compose_locations(
            hinge_origin,
            make_location((x_offset_mm, pw[0], pw[1]), rot_axis=(1.0, 0.0, 0.0), rot_deg=ang_deg),
            make_location((0.0, 0.0, rod_end - rod_len / 2.0)),
        )
        rod_name = f"{prefix}_strut_rod"
        parts.append(
            PartNode(
                name=rod_name,
                shape=cylinder_along(rod_len, rod_od_mm / 2.0, axis="z"),
                location=rod_loc,
                category="purchased-envelope",
                material="steel",
                description=f"Gas spring chrome piston rod (OD={rod_od_mm:.0f} mm, L={length:.1f} mm)",
                moving=True,
                color=(0.82, 0.85, 0.88),
                subsystem="mechanisms",
            )
        )
        contacts.append(ContactRule(barrel_name, rod_name, "sliding", min_clearance_mm=0.25))

        for end_name, (ey, ez) in (("wall_stud", pw), ("table_stud", pt)):
            sname = f"{prefix}_{end_name}"
            parts.append(
                PartNode(
                    name=sname,
                    shape=cylinder_along(16.0, 6.5, axis="x"),
                    location=compose_locations(hinge_origin, make_location((x_offset_mm, ey, ez))),
                    category="stock",
                    material="steel",
                    description=f"Gas strut clevis mount stud ({end_name})",
                    moving=(end_name == "table_stud"),
                    color=(0.64, 0.68, 0.72),
                    subsystem="mechanisms",
                )
            )
            contacts.append(ContactRule(sname, barrel_name if end_name == "wall_stud" else rod_name, "mating"))

        return parts, contacts


class OrbitalCArmDrive:
    """Constant-curvature orbital C-arm arc kinematics, counterbalance solver & CAD/DXF generator (M13)."""

    def __init__(
        self,
        arc_radius_mm: float = 420.0,
        arc_span_deg: float = 135.0,
        rail_radial_width_mm: float = 36.0,
    ) -> None:
        self.arc_radius = float(arc_radius_mm)
        self.arc_span_deg = float(arc_span_deg)
        self.rail_radial_width = float(rail_radial_width_mm)

    def end_effector_pose(self, orbital_deg: float, radial_stroke_mm: float) -> tuple[float, float, float]:
        r = self.arc_radius - radial_stroke_mm
        rad = math.radians(orbital_deg)
        return (r * math.sin(rad), 0.0, r * math.cos(rad))

    def yz_point(self, phi_deg: float, radius_mm: float | None = None) -> tuple[float, float]:
        """Point in local YZ orbital plane: phi=0 is +Z top, phi>0 swings forward (-Y), phi<0 swings rear (+Y)."""
        r = self.arc_radius if radius_mm is None else float(radius_mm)
        rad = math.radians(phi_deg)
        return (-r * math.sin(rad), r * math.cos(rad))

    def arc_profile_2d(
        self,
        start_phi_deg: float,
        end_phi_deg: float,
        *,
        segments: int = 18,
    ) -> list[tuple[float, float]]:
        """Generate 2D YZ polygon of curved C-arm structural arc rail spanning [start_phi_deg, end_phi_deg]."""
        r_in = self.arc_radius - self.rail_radial_width / 2.0
        r_out = self.arc_radius + self.rail_radial_width / 2.0
        pts: list[tuple[float, float]] = []
        for i in range(segments + 1):
            phi = start_phi_deg + (end_phi_deg - start_phi_deg) * (i / float(segments))
            y, z = self.yz_point(phi, r_out)
            pts.append((round(y, 4), round(z, 4)))
        for i in range(segments, -1, -1):
            phi = start_phi_deg + (end_phi_deg - start_phi_deg) * (i / float(segments))
            y, z = self.yz_point(phi, r_in)
            pts.append((round(y, 4), round(z, 4)))
        return pts

    def build_arc_rail_solid(
        self,
        thickness_x_mm: float = 28.0,
        start_phi_deg: float | None = None,
        end_phi_deg: float = 0.0,
    ) -> tuple[cq.Shape, list[tuple[float, float]]]:
        """Build 3D curved C-arm structural rail extruded in YZ plane along X."""
        p0 = -self.arc_span_deg if start_phi_deg is None else float(start_phi_deg)
        poly = self.arc_profile_2d(p0, end_phi_deg)
        shape = extruded_polygon(poly, thickness_x_mm, plane="YZ", centered=True)
        return shape, poly

    def analyze_counterbalance(
        self,
        *,
        theta_park_deg: float = -55.0,
        theta_max_deg: float = 22.0,
        toolhead_mass_kg: float = 1.6,
        toolhead_radius_mm: float | None = None,
        arc_mass_kg: float = 3.2,
        counterweight_mass_kg: float = 5.4,
        counterweight_phi_offset_deg: float | None = None,
        max_motor_torque_nm: float = 16.0,
        samples: int = 31,
    ) -> dict[str, Any]:
        """Verify passive rear-detent gravity return across the full orbital sweep.

        Positive torque rotates the toolhead forward (toward -Y / occupant);
        negative torque passively swings the C-arm rearward into its rear park detent.
        """
        g = 9.81
        r_th = (self.arc_radius - 65.0) if toolhead_radius_mm is None else float(toolhead_radius_mm)
        cw_off = -self.arc_span_deg if counterweight_phi_offset_deg is None else float(counterweight_phi_offset_deg)
        arc_cg_off = -self.arc_span_deg / 2.0
        # Centroid radius of circular arc of half-angle alpha: R * sin(alpha) / alpha
        half_span_rad = math.radians(self.arc_span_deg / 2.0)
        r_arc_cg = self.arc_radius * (math.sin(half_span_rad) / half_span_rad)

        thetas = np.linspace(theta_park_deg, theta_max_deg, samples)
        torques: list[dict[str, float]] = []
        for th in thetas:
            th_f = float(th)
            tau_th = toolhead_mass_kg * g * (r_th / 1000.0) * math.sin(math.radians(th_f))
            tau_arc = arc_mass_kg * g * (r_arc_cg / 1000.0) * math.sin(math.radians(th_f + arc_cg_off))
            tau_cw = counterweight_mass_kg * g * (self.arc_radius / 1000.0) * math.sin(math.radians(th_f + cw_off))
            tau_net = tau_th + tau_arc + tau_cw
            torques.append(
                {
                    "orbital_deg": round(th_f, 2),
                    "net_gravity_torque_nm": round(tau_net, 4),
                    "toolhead_torque_nm": round(tau_th, 4),
                    "counterweight_torque_nm": round(tau_cw, 4),
                }
            )

        max_net = max(t["net_gravity_torque_nm"] for t in torques)
        min_net = min(t["net_gravity_torque_nm"] for t in torques)
        peak_drive = max(abs(t["net_gravity_torque_nm"]) for t in torques)
        passive_rear_return = max_net < -0.25

        failures: list[dict[str, Any]] = []
        if not passive_rear_return:
            failures.append(
                {
                    "check": "carm_passive_rear_return_torque",
                    "max_net_gravity_torque_nm": round(max_net, 4),
                    "required_max_nm": -0.25,
                    "message": "C-arm counterweight insufficient to guarantee passive rear-detent retraction on power loss.",
                }
            )
        if peak_drive > max_motor_torque_nm + 1e-6:
            failures.append(
                {
                    "check": "carm_peak_drive_torque",
                    "peak_drive_torque_nm": round(peak_drive, 4),
                    "limit_nm": max_motor_torque_nm,
                }
            )

        return {
            "status": "pass" if not failures else "fail",
            "arc_radius_mm": round(self.arc_radius, 2),
            "arc_span_deg": round(self.arc_span_deg, 2),
            "orbital_range_deg": [theta_park_deg, theta_max_deg],
            "passive_rear_return_verified": passive_rear_return,
            "net_gravity_torque_range_nm": [round(min_net, 4), round(max_net, 4)],
            "peak_drive_torque_nm": round(peak_drive, 4),
            "torque_samples": torques[::5],
            "failures": failures,
        }


class ContinuumTendonSegment:
    """Constant-curvature 3-tendon antagonistic routing kinematics & geometry helper (M09)."""

    def __init__(self, length_mm: float = 180.0, tendon_pitch_radius_mm: float = 16.0) -> None:
        self.length = float(length_mm)
        self.pitch_r = float(tendon_pitch_radius_mm)

    def tendon_lengths_mm(self, bend_angle_deg: float, bend_plane_deg: float = 0.0) -> list[float]:
        th = math.radians(bend_angle_deg)
        phi = math.radians(bend_plane_deg)
        return [
            round(self.length - th * self.pitch_r * math.cos(phi - k * 2.0 * math.pi / 3.0), 4)
            for k in range(3)
        ]

    def backbone_frame(
        self,
        s: float,
        bend_angle_deg: float,
        bend_plane_deg: float = 0.0,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
        """Return ``(xyz_mm, rot_axis, rot_deg)`` along constant-curvature backbone for ``s in [0, 1]``."""
        th = math.radians(bend_angle_deg)
        phi = math.radians(bend_plane_deg)
        axis = (-math.sin(phi), math.cos(phi), 0.0)
        if abs(th) < 1e-6:
            return (0.0, 0.0, s * self.length), axis, 0.0
        radius = self.length / th
        ang_s = s * th
        r_lat = radius * (1.0 - math.cos(ang_s))
        z = radius * math.sin(ang_s)
        return (r_lat * math.cos(phi), r_lat * math.sin(phi), z), axis, math.degrees(ang_s)

    def analyze_curvature(self, max_bend_deg: float, min_radius_ratio: float = 3.0) -> dict[str, Any]:
        """Verify minimum bend radius stays above tendon-kinking threshold ``min_radius_ratio * pitch_r``."""
        th_max = math.radians(abs(max_bend_deg))
        min_r = (self.length / th_max) if th_max > 1e-6 else float("inf")
        min_allowed = min_radius_ratio * self.pitch_r
        lengths = self.tendon_lengths_mm(max_bend_deg, 0.0)
        max_delta = max(abs(t_len - self.length) for t_len in lengths)
        failures: list[dict[str, Any]] = []
        if min_r < min_allowed:
            failures.append(
                {
                    "check": "continuum_min_bend_radius",
                    "min_bend_radius_mm": round(min_r, 3),
                    "required_min_mm": round(min_allowed, 3),
                }
            )
        return {
            "status": "pass" if not failures else "fail",
            "segment_length_mm": self.length,
            "tendon_pitch_radius_mm": self.pitch_r,
            "max_bend_deg": round(abs(max_bend_deg), 3),
            "min_bend_radius_mm": round(min_r, 3) if math.isfinite(min_r) else 99999.0,
            "min_allowed_radius_mm": round(min_allowed, 3),
            "max_tendon_stroke_mm": round(max_delta, 3),
            "tendon_lengths_at_max_bend_mm": lengths,
            "failures": failures,
        }


class FiveBarParallelKinematics:
    """Analytical planar 5-bar parallel linkage IK/FK and Jacobian singularity checker (M12).

    Two stationary base motors sit at ``(-base_spacing/2, 0)`` and ``(+base_spacing/2, 0)``.
    The end-effector joint reaches into the ``y < 0`` workspace (forward over the changing bed)
    with outward-bent elbows so motors remain 100% anchored on the rear chassis.
    """

    def __init__(
        self,
        base_spacing_mm: float = 280.0,
        l1_proximal_mm: float = 240.0,
        l2_distal_mm: float = 285.0,
    ) -> None:
        self.base_spacing = float(base_spacing_mm)
        self.l1 = float(l1_proximal_mm)
        self.l2 = float(l2_distal_mm)

    def solve_ik(self, target_x_mm: float, target_y_mm: float) -> dict[str, Any]:
        """Solve exact 2-DOF planar 5-bar inverse kinematics and Jacobian condition metrics."""
        o_l = (-self.base_spacing / 2.0, 0.0)
        o_r = (self.base_spacing / 2.0, 0.0)
        p = (float(target_x_mm), float(target_y_mm))

        def _solve_arm(origin: tuple[float, float], elbow_sign: float) -> tuple[float, tuple[float, float], float]:
            dx = p[0] - origin[0]
            dy = p[1] - origin[1]
            r = math.hypot(dx, dy)
            if r <= abs(self.l1 - self.l2) + 8.0 or r >= (self.l1 + self.l2) - 8.0:
                raise ValueError(
                    f"5-bar target ({p[0]:.1f}, {p[1]:.1f}) mm outside reach of motor at ({origin[0]:.1f}, 0) "
                    f"(r={r:.2f} mm, valid=({abs(self.l1 - self.l2) + 8.0:.1f}, {self.l1 + self.l2 - 8.0:.1f}))"
                )
            alpha = math.atan2(dy, dx)
            cos_b = max(-1.0, min(1.0, (self.l1**2 + r**2 - self.l2**2) / (2.0 * self.l1 * r)))
            beta = math.acos(cos_b)
            theta = alpha + elbow_sign * beta
            elbow = (origin[0] + self.l1 * math.cos(theta), origin[1] + self.l1 * math.sin(theta))
            # Interior elbow angle between proximal and distal bars
            cos_el = max(-1.0, min(1.0, (self.l1**2 + self.l2**2 - r**2) / (2.0 * self.l1 * self.l2)))
            elbow_deg = math.degrees(math.acos(cos_el))
            return theta, elbow, elbow_deg

        # For target in y < 0, elbow_sign=-1 bends left arm toward -X and +1 bends right arm toward +X
        th_l, e_l, el_l_deg = _solve_arm(o_l, -1.0)
        th_r, e_r, el_r_deg = _solve_arm(o_r, +1.0)

        # Distal bar vectors u_L, u_R and meeting transmission angle gamma
        u_l = (p[0] - e_l[0], p[1] - e_l[1])
        u_r = (p[0] - e_r[0], p[1] - e_r[1])
        dot_u = (u_l[0] * u_r[0] + u_l[1] * u_r[1]) / (self.l2 * self.l2)
        gamma_deg = math.degrees(math.acos(max(-1.0, min(1.0, dot_u))))
        sin_gamma = abs(math.sin(math.radians(gamma_deg)))

        # Parallel Jacobian J = J_p^-1 * J_q
        j_p = np.array([[u_l[0], u_l[1]], [u_r[0], u_r[1]]], dtype=float)
        v_l = (e_l[0] - o_l[0], e_l[1] - o_l[1])
        v_r = (e_r[0] - o_r[0], e_r[1] - o_r[1])
        jq_l = u_l[0] * (-v_l[1]) + u_l[1] * v_l[0]
        jq_r = u_r[0] * (-v_r[1]) + u_r[1] * v_r[0]
        j_q = np.diag([jq_l, jq_r])
        det_jp = float(np.linalg.det(j_p))
        if abs(det_jp) < 1e-6:
            cond = float("inf")
        else:
            jac = np.linalg.solve(j_p, j_q)
            svals = np.linalg.svd(jac, compute_uv=False)
            cond = float(svals[0] / svals[-1]) if svals[-1] > 1e-9 else float("inf")

        return {
            "target_xy_mm": (round(p[0], 4), round(p[1], 4)),
            "base_left_xy_mm": o_l,
            "base_right_xy_mm": o_r,
            "theta_left_deg": round(math.degrees(th_l), 4),
            "theta_right_deg": round(math.degrees(th_r), 4),
            "elbow_left_xy_mm": (round(e_l[0], 4), round(e_l[1], 4)),
            "elbow_right_xy_mm": (round(e_r[0], 4), round(e_r[1], 4)),
            "distal_left_deg": round(math.degrees(math.atan2(u_l[1], u_l[0])), 4),
            "distal_right_deg": round(math.degrees(math.atan2(u_r[1], u_r[0])), 4),
            "elbow_angles_deg": [round(el_l_deg, 3), round(el_r_deg, 3)],
            "distal_transmission_deg": round(gamma_deg, 3),
            "sin_transmission": round(sin_gamma, 4),
            "jacobian_condition_number": round(cond, 4) if math.isfinite(cond) else 9999.0,
        }

    def analyze_workspace(
        self,
        waypoints_xy_mm: list[tuple[float, float]],
        *,
        min_transmission_deg: float = 22.0,
        max_transmission_deg: float = 158.0,
        max_condition_number: float = 12.0,
    ) -> dict[str, Any]:
        failures: list[dict[str, Any]] = []
        solved: list[dict[str, Any]] = []
        for x, y in waypoints_xy_mm:
            try:
                sol = self.solve_ik(x, y)
                solved.append(sol)
                g = sol["distal_transmission_deg"]
                if g < min_transmission_deg or g > max_transmission_deg:
                    failures.append(
                        {
                            "check": "five_bar_singularity_margin",
                            "waypoint_xy_mm": [x, y],
                            "distal_transmission_deg": g,
                            "allowed_range_deg": [min_transmission_deg, max_transmission_deg],
                        }
                    )
                if sol["jacobian_condition_number"] > max_condition_number:
                    failures.append(
                        {
                            "check": "five_bar_jacobian_conditioning",
                            "waypoint_xy_mm": [x, y],
                            "condition_number": sol["jacobian_condition_number"],
                            "limit": max_condition_number,
                        }
                    )
            except ValueError as exc:
                failures.append({"check": "five_bar_reachability", "waypoint_xy_mm": [x, y], "message": str(exc)})

        return {
            "status": "pass" if not failures else "fail",
            "base_spacing_mm": self.base_spacing,
            "l1_proximal_mm": self.l1,
            "l2_distal_mm": self.l2,
            "waypoints_checked": len(waypoints_xy_mm),
            "min_distal_transmission_deg": min((s["distal_transmission_deg"] for s in solved), default=0.0),
            "max_distal_transmission_deg": max((s["distal_transmission_deg"] for s in solved), default=0.0),
            "max_jacobian_condition_number": max((s["jacobian_condition_number"] for s in solved), default=9999.0),
            "failures": failures,
        }
