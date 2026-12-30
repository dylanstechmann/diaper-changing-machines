"""Automated CadQuery B-Rep -> trimesh + manifold3d -> MuJoCo 4.1.0 MJCF compiler.

Compiles any of the 14 parametric diaper-changing machines (M01..M14) into a
self-contained, ``mujoco-audit``-compliant MJCF asset bundle in canonical SI
coordinates (``+Z`` up, ``+X`` caregiver front, ``-Y`` occupant head, ``+Y``
occupant pelvis/legs, base resting flush at ``z = 0.000 m``).

Key invariants enforced on every compiled machine:
- Visual meshes in ``group="2"`` (``contype="0"``, ``conaffinity="0"``,
  ``density="0"``, ``mass="0"``, ``inertia="shell"``).
- Collision hulls in ``group="3"`` (``contype="1"``, ``conaffinity="1"``,
  visible semi-transparent color-coded ``rgba``), strictly ``<= 64`` native
  vertices per convex hull so MuJoCo's ``maxhullvert="64"`` performs zero
  compile-time vertex truncation.
- Concave/apertured/curved functional parts (open perineal beds, lifting forks,
  curved C-arm rails, arched canopies, hollow chutes/pails) are decomposed via
  ``manifold3d`` with ``1.5 mm`` seam overlap so functional apertures and
  cavities stay unobstructed.
- Exact volumetric mass & principal inertia tensors matched to BOM material
  densities (no ``<compiler settotalmass/>``, no invisible ballast geoms).
- Realistic articulated bodies, return springs, dampers, calibrated magnetic
  breakaway equality welds (M01, M03, M04, M07, M10, M11, M12, M13), gas-strut spatial
  tendon counterbalances (M05, M09), continuum & parallel spatial tendons
  (M09, M12), ``< 5 kPa`` force-capped pneumatic bladder actuation (M12), and
  force/touch sensors in ``group="4"``.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import math
import os
import re
import shutil
import tempfile
import threading
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None  # type: ignore[assignment]

import manifold3d as m3d
import mujoco
import numpy as np
import trimesh
from scipy.spatial import ConvexHull, QhullError

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.collisions import aabb_of_shape
from diaper_machines.core.params import (
    AssemblyGraph,
    BaseMachineParams,
    MachinePose,
    PartNode,
    load_hardware_reference,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.core.registry import get_builder, list_machine_ids

SEAM_OVERLAP_M = 0.0015  # 1.5 mm overlap between adjacent decomposed convex slabs
MAX_HULL_VERTICES = 64
_STALE_REV_GRACE_S = 180.0  # Keep immutable rev snapshots across saturated multi-process CI reads

_ASSET_DIR_LOCKS_GUARD = threading.Lock()
_ASSET_DIR_LOCKS: dict[Path, threading.Lock] = {}


@contextlib.contextmanager
def _asset_dir_publish_lock(asset_dir: Path):
    """Serialize atomic publish into ``asset_dir`` across threads and processes
    without leaving ``.lock`` clutter inside ``asset_dir.parent``."""
    resolved = asset_dir.resolve()
    with _ASSET_DIR_LOCKS_GUARD:
        tlock = _ASSET_DIR_LOCKS.setdefault(resolved, threading.Lock())
    uid_tag = os.getuid() if hasattr(os, "getuid") else "user"
    lock_root = Path(tempfile.gettempdir()) / f"diaper_machines_mjcf_locks_{uid_tag}"
    lock_root.mkdir(parents=True, exist_ok=True, mode=0o700)
    try:
        os.chmod(lock_root, 0o700)
    except OSError:
        pass
    digest = hashlib.sha256(str(resolved).encode("utf-8")).hexdigest()[:24]
    lock_path = lock_root / f"{digest}.lock"
    with tlock:
        if fcntl is None:
            yield
            return
        with lock_path.open("a+b") as fh:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(fh.fileno(), fcntl.LOCK_UN)

# Material PBR tuning (scalar metallic/roughness, no texture double-multiply)
MATERIAL_PBR: dict[str, tuple[float, float, list[float], int]] = {
    # material: (metallic, roughness, friction[3], condim)
    "aluminum_6061": (0.72, 0.34, [0.45, 0.008, 0.001], 4),
    "steel": (0.85, 0.26, [0.42, 0.008, 0.001], 4),
    "pom_acetal": (0.02, 0.42, [0.35, 0.006, 0.001], 4),
    "petg": (0.04, 0.44, [0.55, 0.010, 0.002], 4),
    "silicone_shore30a": (0.0, 0.72, [0.85, 0.020, 0.004], 4),
    "pu_foam": (0.0, 0.86, [0.78, 0.020, 0.004], 4),
    "birch_ply": (0.0, 0.68, [0.60, 0.012, 0.002], 4),
}

# Distinct visible semi-transparent collision colors (group="3", alpha in [0.45, 0.55])
COLLISION_ROLE_RGBA: dict[str, tuple[float, float, float, float]] = {
    "base": (0.20, 0.75, 0.35, 0.48),
    "bed": (0.25, 0.55, 0.90, 0.46),
    "articulated": (0.95, 0.55, 0.15, 0.50),
    "effector": (0.90, 0.80, 0.15, 0.52),
    "breakaway": (0.92, 0.26, 0.26, 0.52),
    "bladder": (0.18, 0.78, 0.82, 0.50),
}

# Parts whose functional cavities/apertures/arches MUST NOT be bridged by a single convex hull
FUNCTIONAL_CONCAVE_TOKENS = (
    "bed_structural_deck",
    "bed_elastomer_mattress",
    "bed_aperture_soft_collar",
    "elevator_lift_platen",
    "cass_a_carrier_frame",
    "carm_curved_orbital_rail",
    "neopod_arched_canopy_shell",
    "stationary_overhead_ring",
    "ultralight_foam_shroud",
    "ultralight_wipe_web_tray",
    "drop_chute_throat",
    "sealed_waste_pail",
    "waste_slideout_drawer",
    "magazine_housing",
)

# Closed thin-walled structural tubes/housings where outer hull is physically accurate
OUTER_HULL_ONLY_TOKENS = (
    "post_",
    "beam_",
    "upright_",
    "leg_",
    "foot_",
    "rail_",
    "shaft_",
    "pin_",
    "stud_",
    "standoff_",
    "bearing_",
    "support_",
    "spool",
    "roller",
    "mast",
    "column",
    "spring",
    "pleat",
    "plunger",
    "guide_cylinder",
)


def _sanitize_name(name: str) -> str:
    clean = re.sub(r"[^a-zA-Z0-9_]+", "_", name.strip().lower()).strip("_")
    return clean or "part"


def cad_mm_to_mjcf_m(
    xyz_mm: tuple[float, float, float] | np.ndarray,
    z_offset_m: float = 0.0,
) -> np.ndarray:
    """Transform CAD point (mm, -Y front, +Z up) -> MuJoCo SI (m, +X front, +Z up, z_min=0)."""
    x_mm, y_mm, z_mm = float(xyz_mm[0]), float(xyz_mm[1]), float(xyz_mm[2])
    return np.array(
        [-y_mm * 0.001, x_mm * 0.001, z_mm * 0.001 - z_offset_m],
        dtype=np.float64,
    )


def cad_vec_to_mjcf(vec: tuple[float, float, float]) -> np.ndarray:
    """Rotate CAD direction/axis vector by R_z(+90 deg) into canonical MuJoCo frame."""
    vx, vy, vz = float(vec[0]), float(vec[1]), float(vec[2])
    arr = np.array([-vy, vx, vz], dtype=np.float64)
    nrm = float(np.linalg.norm(arr))
    return arr / nrm if nrm > 1e-12 else arr


def _cad_verts_to_mjcf_m(verts_mm: np.ndarray, z_offset_m: float) -> np.ndarray:
    """Vectorized R_z(+90 deg) + mm->m + z_offset transform on (N, 3) vertices."""
    out = np.empty_like(verts_mm, dtype=np.float64)
    out[:, 0] = -verts_mm[:, 1] * 0.001
    out[:, 1] = verts_mm[:, 0] * 0.001
    out[:, 2] = verts_mm[:, 2] * 0.001 - z_offset_m
    return out


def _tessellate_part_mjcf(
    part: PartNode,
    z_offset_m: float,
    *,
    tolerance_mm: float = 0.6,
    angular_tol: float = 0.28,
) -> trimesh.Trimesh:
    """Tessellate a CadQuery PartNode directly into canonical MuJoCo meters."""
    ws = part.world_shape()
    raw_verts, raw_tris = ws.tessellate(tolerance_mm, angular_tol)
    v_mm = np.array([[float(v.x), float(v.y), float(v.z)] for v in raw_verts], dtype=np.float64)
    f = np.asarray(raw_tris, dtype=np.int64)
    v_m = _cad_verts_to_mjcf_m(v_mm, z_offset_m)
    mesh = trimesh.Trimesh(vertices=v_m, faces=f, process=True)
    if mesh.volume < 0.0:
        mesh.invert()
    trimesh.repair.fix_normals(mesh)
    return mesh


def _trimesh_to_manifold(mesh: trimesh.Trimesh) -> m3d.Manifold | None:
    """Convert a trimesh to a manifold3d.Manifold, returning None if degenerate."""
    if len(mesh.vertices) < 4 or len(mesh.faces) < 4:
        return None
    try:
        mm = m3d.Mesh(
            vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
            tri_verts=np.asarray(mesh.faces, dtype=np.uint32),
        )
        mf = m3d.Manifold(mm)
        if mf.is_empty() or mf.volume() <= 1e-12:
            return None
        return mf
    except Exception:
        return None


def _manifold_to_trimesh(mf: m3d.Manifold) -> trimesh.Trimesh | None:
    if mf.is_empty() or mf.volume() <= 1e-12:
        return None
    mm = mf.to_mesh()
    verts = np.asarray(mm.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(mm.tri_verts, dtype=np.int64)
    if len(verts) < 4 or len(faces) < 4:
        return None
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    if mesh.volume < 0.0:
        mesh.invert()
    return mesh if mesh.volume > 1e-12 else None


def _scipy_convex_hull_trimesh(points: np.ndarray) -> trimesh.Trimesh:
    """Compute a watertight, outward-oriented convex hull Trimesh via SciPy Qhull
    without invoking trimesh.repair.fix_winding (which requires optional networkx)."""
    pts = np.asarray(points, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] != 3 or len(pts) < 4:
        return trimesh.creation.box(extents=[0.002, 0.002, 0.002])
    try:
        qh = ConvexHull(pts, qhull_options="QJ")
    except QhullError:
        bmin = np.min(pts, axis=0)
        bmax = np.max(pts, axis=0)
        ext = np.maximum(bmax - bmin, 1e-4)
        ctr = 0.5 * (bmin + bmax)
        return trimesh.creation.box(extents=ext, transform=trimesh.transformations.translation_matrix(ctr))

    used = np.unique(qh.simplices.ravel())
    remap = np.full(len(pts), -1, dtype=np.int64)
    remap[used] = np.arange(len(used), dtype=np.int64)
    verts = pts[used]
    faces = remap[qh.simplices]

    # Guarantee outward-facing normals relative to hull centroid
    center = np.mean(verts, axis=0)
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    normals = np.cross(v1 - v0, v2 - v0)
    tri_centers = (v0 + v1 + v2) / 3.0
    inward = np.einsum("ij,ij->i", normals, tri_centers - center) < 0.0
    if np.any(inward):
        faces = faces.copy()
        faces[inward, 1], faces[inward, 2] = faces[inward, 2].copy(), faces[inward, 1].copy()

    return trimesh.Trimesh(vertices=verts, faces=faces, process=False)


def reduce_convex_hull_vertices(
    mesh: trimesh.Trimesh,
    max_verts: int = MAX_HULL_VERTICES,
) -> trimesh.Trimesh:
    """Return a clean watertight convex hull guaranteed to have <= ``max_verts`` vertices.

    Pins all 6 axis-aligned AABB extremes and 8 octant corner extremes first,
    then applies greedy farthest-point sampling so outer bounds never shrink
    and MuJoCo's ``maxhullvert="64"`` performs zero compile-time truncation.
    """
    hull = _scipy_convex_hull_trimesh(np.asarray(mesh.vertices, dtype=np.float64))
    verts = np.asarray(hull.vertices, dtype=np.float64)
    if len(verts) <= max_verts:
        return hull

    chosen: list[int] = []
    seen: set[int] = set()
    seed_dirs = (
        (1.0, 0.0, 0.0),
        (-1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, -1.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 0.0, -1.0),
        (1.0, 1.0, 1.0),
        (1.0, 1.0, -1.0),
        (1.0, -1.0, 1.0),
        (1.0, -1.0, -1.0),
        (-1.0, 1.0, 1.0),
        (-1.0, 1.0, -1.0),
        (-1.0, -1.0, 1.0),
        (-1.0, -1.0, -1.0),
    )
    for d in seed_dirs:
        idx = int(np.argmax(verts @ np.asarray(d, dtype=np.float64)))
        if idx not in seen:
            seen.add(idx)
            chosen.append(idx)

    min_d2 = np.full(len(verts), np.inf, dtype=np.float64)
    for idx in chosen:
        diff = verts - verts[idx]
        min_d2 = np.minimum(min_d2, np.einsum("ij,ij->i", diff, diff))

    while len(chosen) < max_verts:
        nxt = int(np.argmax(min_d2))
        if not np.isfinite(min_d2[nxt]) or min_d2[nxt] <= 1e-14:
            break
        chosen.append(nxt)
        diff = verts - verts[nxt]
        min_d2 = np.minimum(min_d2, np.einsum("ij,ij->i", diff, diff))

    reduced = _scipy_convex_hull_trimesh(verts[chosen])
    if len(reduced.vertices) > max_verts:
        reduced = _scipy_convex_hull_trimesh(np.asarray(reduced.vertices[:max_verts], dtype=np.float64))
    return reduced


def _slice_box_manifold(
    mf: m3d.Manifold,
    bmin: tuple[float, float, float],
    bmax: tuple[float, float, float],
) -> trimesh.Trimesh | None:
    ext = [max(1e-5, bmax[i] - bmin[i]) for i in range(3)]
    ctr = [0.5 * (bmin[i] + bmax[i]) for i in range(3)]
    box = m3d.Manifold.cube(ext, center=True).translate(ctr)
    return _manifold_to_trimesh(mf ^ box)


def _find_xy_through_hole(
    mesh: trimesh.Trimesh,
    grid_n: int = 17,
) -> tuple[float, float, float, float] | None:
    """Detect an open rectangular through-aperture in the XY plane via exact vectorized
    2D triangle projection (zero optional rtree dependency)."""
    bmin, bmax = mesh.bounds
    sx, sy, sz = bmax - bmin
    if sx < 0.08 or sy < 0.08 or sz < 1e-4:
        return None
    tris = np.asarray(mesh.triangles, dtype=np.float64)
    A = tris[:, 0, :2]
    B = tris[:, 1, :2]
    C = tris[:, 2, :2]
    v0 = C - A
    v1 = B - A
    denom = v0[:, 0] * v1[:, 1] - v0[:, 1] * v1[:, 0]
    valid = np.abs(denom) > 1e-11
    if not np.any(valid):
        return None
    A = A[valid]
    v0 = v0[valid]
    v1 = v1[valid]
    inv_d = 1.0 / denom[valid]

    xs = np.linspace(bmin[0] + 0.012 * sx, bmax[0] - 0.012 * sx, grid_n)
    ys = np.linspace(bmin[1] + 0.012 * sy, bmax[1] - 0.012 * sy, grid_n)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    pts = np.column_stack([gx.ravel(), gy.ravel()])  # (N, 2)

    # Vectorized barycentric point-in-triangle over XY projection in chunks to stay tiny in RAM
    hit_mask = np.zeros(len(pts), dtype=bool)
    chunk = 64
    for start in range(0, len(pts), chunk):
        P = pts[start : start + chunk, None, :]  # (C, 1, 2)
        v2 = P - A[None, :, :]  # (C, T, 2)
        u = (v2[:, :, 0] * v1[None, :, 1] - v2[:, :, 1] * v1[None, :, 0]) * inv_d[None, :]
        v = (v0[None, :, 0] * v2[:, :, 1] - v0[None, :, 1] * v2[:, :, 0]) * inv_d[None, :]
        inside = (u >= -1e-6) & (v >= -1e-6) & ((u + v) <= 1.0 + 1e-6)
        hit_mask[start : start + chunk] = np.any(inside, axis=1)

    empty_2d = (~hit_mask).reshape((grid_n, grid_n))
    # Flood-fill exterior empty cells from the grid boundary so exterior AABB
    # corners (e.g., around diagonal bar linkages) are NEVER mistaken for holes!
    exterior = np.zeros_like(empty_2d, dtype=bool)
    stack: list[tuple[int, int]] = []
    for i in range(grid_n):
        for j in (0, grid_n - 1):
            if empty_2d[i, j] and not exterior[i, j]:
                exterior[i, j] = True
                stack.append((i, j))
    for j in range(grid_n):
        for i in (0, grid_n - 1):
            if empty_2d[i, j] and not exterior[i, j]:
                exterior[i, j] = True
                stack.append((i, j))
    while stack:
        ci, cj = stack.pop()
        for ni, nj in ((ci - 1, cj), (ci + 1, cj), (ci, cj - 1), (ci, cj + 1)):
            if 0 <= ni < grid_n and 0 <= nj < grid_n and empty_2d[ni, nj] and not exterior[ni, nj]:
                exterior[ni, nj] = True
                stack.append((ni, nj))

    enclosed_hole = empty_2d & (~exterior)
    if int(np.sum(enclosed_hole)) < 4:
        return None
    ei, ej = np.where(enclosed_hole)
    ix0, ix1 = int(ei.min()), int(ei.max())
    iy0, iy1 = int(ej.min()), int(ej.max())
    dx = (xs[1] - xs[0]) * 0.45
    dy = (ys[1] - ys[0]) * 0.45
    hx0, hx1 = float(xs[ix0] - dx), float(xs[ix1] + dx)
    hy0, hy1 = float(ys[iy0] - dy), float(ys[iy1] + dy)
    if (hx0 - bmin[0] < 0.006 and bmax[0] - hx1 < 0.006) or (hy0 - bmin[1] < 0.006 and bmax[1] - hy1 < 0.006):
        return None
    return (hx0, hy0, hx1, hy1)


def _decompose_curved_arch(
    mf: m3d.Manifold,
    bounds: np.ndarray,
    axis: str,
    n_slices: int = 6,
) -> list[trimesh.Trimesh]:
    """Slice a curved arch/ring/C-arm rail into overlapping angular convex sectors."""
    bmin, bmax = bounds
    ctr = 0.5 * (bmin + bmax)
    ext = bmax - bmin
    radius = float(np.linalg.norm(ext)) * 0.75 + 0.05
    hulls: list[trimesh.Trimesh] = []

    if axis == "xz":
        # Arch in XZ plane (e.g. M13 C-arm rail or M09 arched canopy in MuJoCo frame)
        for i in range(n_slices):
            a0 = -math.pi + (2.0 * math.pi * i) / n_slices - 0.03
            a1 = -math.pi + (2.0 * math.pi * (i + 1)) / n_slices + 0.03
            am = 0.5 * (a0 + a1)
            y0, y1 = float(bmin[1] - 0.01), float(bmax[1] + 0.01)
            p_xz = np.array(
                [
                    [float(ctr[0]), float(ctr[2])],
                    [float(ctr[0]) + radius * math.cos(a0), float(ctr[2]) + radius * math.sin(a0)],
                    [float(ctr[0]) + radius * math.cos(am), float(ctr[2]) + radius * math.sin(am)],
                    [float(ctr[0]) + radius * math.cos(a1), float(ctr[2]) + radius * math.sin(a1)],
                ],
                dtype=np.float64,
            )
            pts3 = np.vstack(
                [
                    np.column_stack([p_xz[:, 0], np.full(4, y0), p_xz[:, 1]]),
                    np.column_stack([p_xz[:, 0], np.full(4, y1), p_xz[:, 1]]),
                ]
            )
            w_mesh = _scipy_convex_hull_trimesh(pts3)
            w_mf = _trimesh_to_manifold(w_mesh)
            if w_mf is None:
                continue
            seg = _manifold_to_trimesh(mf ^ w_mf)
            if seg is not None and seg.volume > 1e-8:
                hulls.append(reduce_convex_hull_vertices(seg, MAX_HULL_VERTICES))
    else:
        # Ring/drum in XY plane (e.g. M04 stationary overhead ring, twist-seal liner rings)
        z0, z1 = float(bmin[2] - 0.01), float(bmax[2] + 0.01)
        for i in range(n_slices):
            a0 = -math.pi + (2.0 * math.pi * i) / n_slices - 0.03
            a1 = -math.pi + (2.0 * math.pi * (i + 1)) / n_slices + 0.03
            am = 0.5 * (a0 + a1)
            p_xy = np.array(
                [
                    [float(ctr[0]), float(ctr[1])],
                    [float(ctr[0]) + radius * math.cos(a0), float(ctr[1]) + radius * math.sin(a0)],
                    [float(ctr[0]) + radius * math.cos(am), float(ctr[1]) + radius * math.sin(am)],
                    [float(ctr[0]) + radius * math.cos(a1), float(ctr[1]) + radius * math.sin(a1)],
                ],
                dtype=np.float64,
            )
            pts3 = np.vstack(
                [
                    np.column_stack([p_xy[:, 0], p_xy[:, 1], np.full(4, z0)]),
                    np.column_stack([p_xy[:, 0], p_xy[:, 1], np.full(4, z1)]),
                ]
            )
            w_mesh = _scipy_convex_hull_trimesh(pts3)
            w_mf = _trimesh_to_manifold(w_mesh)
            if w_mf is None:
                continue
            seg = _manifold_to_trimesh(mf ^ w_mf)
            if seg is not None and seg.volume > 1e-8:
                hulls.append(reduce_convex_hull_vertices(seg, MAX_HULL_VERTICES))
    return hulls


def decompose_part_collision_hulls(
    mesh: trimesh.Trimesh,
    part_name: str,
    *,
    seam_overlap_m: float = SEAM_OVERLAP_M,
) -> list[trimesh.Trimesh]:
    """Decompose a part mesh into <=64-vertex convex hulls preserving functional openings.

    Uses ``manifold3d`` boolean slicing with ``1.5 mm`` seam overlap for
    functional apertures, open chutes/pails, annular rings, and curved C-arm/canopy arches,
    while guarding against volume loss (never dropping below 92% of original volume).
    """
    orig_vol = abs(float(mesh.volume))
    if len(mesh.vertices) < 4 or orig_vol <= 1e-11:
        return []
    hull = _scipy_convex_hull_trimesh(np.asarray(mesh.vertices, dtype=np.float64))
    ratio = float(hull.volume) / max(orig_vol, 1e-12)
    lname = part_name.lower()

    is_functional_concave = any(tok in lname for tok in FUNCTIONAL_CONCAVE_TOKENS)
    is_outer_only = any(tok in lname for tok in OUTER_HULL_ONLY_TOKENS) and not is_functional_concave

    if is_outer_only or (ratio <= 1.28 and not is_functional_concave) or float(np.max(mesh.extents)) < 0.055:
        return [reduce_convex_hull_vertices(hull, MAX_HULL_VERTICES)]

    mf = _trimesh_to_manifold(mesh)
    if mf is None:
        return [reduce_convex_hull_vertices(hull, MAX_HULL_VERTICES)]

    bmin, bmax = mesh.bounds
    pad = 0.002

    def _preserves_volume(candidates: list[trimesh.Trimesh], min_ratio: float = 0.92) -> bool:
        return bool(candidates) and sum(abs(float(h.volume)) for h in candidates) >= min_ratio * orig_vol

    # 1. Curved arcs / arched canopies / annular rings
    if any(k in lname for k in ("carm_curved_orbital_rail", "neopod_arched_canopy_shell")):
        segs = _decompose_curved_arch(mf, mesh.bounds, axis="xz", n_slices=6)
        if _preserves_volume(segs):
            return segs
    if "ring" in lname or "aperture_soft_collar" in lname:
        segs = _decompose_curved_arch(mf, mesh.bounds, axis="xy", n_slices=8)
        if _preserves_volume(segs):
            return segs

    # 2. Through-aperture plates & frames (e.g., M11/M14 perineal window deck/mattress, elevator fork, Cass A frame)
    hole = _find_xy_through_hole(mesh)
    if hole is not None:
        hx0, hy0, hx1, hy1 = hole
        ov = seam_overlap_m
        slab_boxes = [
            ((float(bmin[0] - pad), float(bmin[1] - pad), float(bmin[2] - pad)), (hx0 + ov, float(bmax[1] + pad), float(bmax[2] + pad))),
            ((hx1 - ov, float(bmin[1] - pad), float(bmin[2] - pad)), (float(bmax[0] + pad), float(bmax[1] + pad), float(bmax[2] + pad))),
            ((hx0 - ov, float(bmin[1] - pad), float(bmin[2] - pad)), (hx1 + ov, hy0 + ov, float(bmax[2] + pad))),
            ((hx0 - ov, hy1 - ov, float(bmin[2] - pad)), (hx1 + ov, float(bmax[1] + pad), float(bmax[2] + pad))),
        ]
        out: list[trimesh.Trimesh] = []
        for smin, smax in slab_boxes:
            seg = _slice_box_manifold(mf, smin, smax)
            if seg is not None and seg.volume > 1e-8:
                out.append(reduce_convex_hull_vertices(seg, MAX_HULL_VERTICES))
        if _preserves_volume(out):
            return out
        # Circular/oval aperture where rectangular 4-slab cut loses curved quadrants -> radial wedges!
        radial = _decompose_curved_arch(mf, mesh.bounds, axis="xy", n_slices=8)
        if _preserves_volume(radial):
            return radial

    # 3. Open-top hollow bins/drawers/housings/shrouds: 1 floor slab + 4 perimeter wall slabs with seam overlap
    if any(k in lname for k in ("pail", "drawer", "shroud", "tray", "housing", "chute")):
        sx, sy, sz = bmax - bmin
        wall_t = min(0.025, 0.22 * min(float(sx), float(sy)))
        floor_t = min(0.020, 0.22 * float(sz))
        ov = seam_overlap_m
        boxes = [
            # Floor
            ((float(bmin[0] - pad), float(bmin[1] - pad), float(bmin[2] - pad)), (float(bmax[0] + pad), float(bmax[1] + pad), float(bmin[2] + floor_t + ov))),
            # 4 walls above floor
            ((float(bmin[0] - pad), float(bmin[1] - pad), float(bmin[2] + floor_t - ov)), (float(bmin[0] + wall_t + ov), float(bmax[1] + pad), float(bmax[2] + pad))),
            ((float(bmax[0] - wall_t - ov), float(bmin[1] - pad), float(bmin[2] + floor_t - ov)), (float(bmax[0] + pad), float(bmax[1] + pad), float(bmax[2] + pad))),
            ((float(bmin[0] + wall_t - ov), float(bmin[1] - pad), float(bmin[2] + floor_t - ov)), (float(bmax[0] - wall_t + ov), float(bmin[1] + wall_t + ov), float(bmax[2] + pad))),
            ((float(bmin[0] + wall_t - ov), float(bmax[1] - wall_t - ov), float(bmin[2] + floor_t - ov)), (float(bmax[0] - wall_t + ov), float(bmax[1] + pad), float(bmax[2] + pad))),
        ]
        out = []
        for smin, smax in boxes:
            seg = _slice_box_manifold(mf, smin, smax)
            if seg is not None and seg.volume > 1e-8:
                out.append(reduce_convex_hull_vertices(seg, MAX_HULL_VERTICES))
        if _preserves_volume(out):
            return out

    return [reduce_convex_hull_vertices(hull, MAX_HULL_VERTICES)]


def _rotmat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
    """Convert a proper 3x3 rotation matrix to unit quaternion [w, x, y, z]."""
    q = np.zeros(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=np.float64).ravel())
    nrm = float(np.linalg.norm(q))
    return q / nrm if nrm > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)


def _compute_composite_inertial(
    part_entries: list[tuple[trimesh.Trimesh, float]],
    body_origin_m: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float, np.ndarray]:
    """Compute exact BOM-matched (com_local, quat_wxyz, total_mass, diaginertia) via parallel-axis theorem."""
    total_mass = 0.0
    weighted_com = np.zeros(3, dtype=np.float64)
    part_props: list[tuple[float, np.ndarray, np.ndarray]] = []

    for mesh, mass_kg in part_entries:
        m = max(float(mass_kg), 1e-5)
        try:
            mp = mesh.mass_properties
            vol = abs(float(mp.get("volume", mesh.volume)))
            com = np.asarray(mp.get("center_mass", mesh.centroid), dtype=np.float64)
            if not np.all(np.isfinite(com)):
                com = np.asarray(mesh.centroid, dtype=np.float64)
            itensor = np.asarray(mp.get("inertia", np.eye(3) * 1e-5), dtype=np.float64)
            if vol > 1e-12 and np.all(np.isfinite(itensor)):
                # trimesh mass_properties uses density=1.0 -> scale by m / vol
                itensor = itensor * (m / vol)
            else:
                ext = np.maximum(np.asarray(mesh.extents, dtype=np.float64), 0.005)
                itensor = np.diag(
                    [
                        m * (ext[1] ** 2 + ext[2] ** 2) / 12.0,
                        m * (ext[0] ** 2 + ext[2] ** 2) / 12.0,
                        m * (ext[0] ** 2 + ext[1] ** 2) / 12.0,
                    ]
                )
        except Exception:
            com = np.asarray(mesh.centroid, dtype=np.float64)
            ext = np.maximum(np.asarray(mesh.extents, dtype=np.float64), 0.005)
            itensor = np.diag(
                [
                    m * (ext[1] ** 2 + ext[2] ** 2) / 12.0,
                    m * (ext[0] ** 2 + ext[2] ** 2) / 12.0,
                    m * (ext[0] ** 2 + ext[1] ** 2) / 12.0,
                ]
            )
        com_local = com - body_origin_m
        total_mass += m
        weighted_com += m * com_local
        part_props.append((m, com_local, itensor))

    if total_mass <= 1e-6:
        return (
            np.zeros(3, dtype=np.float64),
            np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
            0.05,
            np.array([1e-4, 1e-4, 1e-4], dtype=np.float64),
        )

    com_total = weighted_com / total_mass
    I_total = np.zeros((3, 3), dtype=np.float64)
    eye3 = np.eye(3, dtype=np.float64)
    for m, com_i, I_i in part_props:
        r = com_i - com_total
        r2 = float(np.dot(r, r))
        I_total += I_i + m * (r2 * eye3 - np.outer(r, r))

    I_total = 0.5 * (I_total + I_total.T)
    eigvals, eigvecs = np.linalg.eigh(I_total)
    if float(np.linalg.det(eigvecs)) < 0.0:
        eigvecs[:, 2] *= -1.0

    # Enforce strict positive-definiteness and triangle inequality I1 + I2 >= I3
    eigvals = np.maximum(eigvals, 2e-5)
    order = np.argsort(eigvals)
    s0, s1, s2 = eigvals[order[0]], eigvals[order[1]], eigvals[order[2]]
    if s0 + s1 < s2 * 1.005:
        bump = 0.5 * (s2 * 1.01 - (s0 + s1))
        eigvals[order[0]] += bump
        eigvals[order[1]] += bump

    quat = _rotmat_to_quat_wxyz(eigvecs)
    return com_total, quat, float(total_mass), eigvals


def _write_obj_mesh(mesh: trimesh.Trimesh, path: Path) -> None:
    """Write a clean local-frame triangle .obj file without external material refs."""
    path.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# Compiled by diaper_machines.sim.cad_to_mjcf (SI meters)\n"]
    for v in mesh.vertices:
        lines.append(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
    for f in mesh.faces:
        lines.append(f"f {int(f[0]) + 1} {int(f[1]) + 1} {int(f[2]) + 1}\n")
    path.write_text("".join(lines), encoding="utf-8")


@dataclass
class BodySpecDef:
    """Declarative kinematic body node within a compiled machine tree."""

    name: str
    parent: str | None  # None = root body of machine
    pivot_cad_mm: tuple[float, float, float]
    role: str = "articulated"
    joints: list[dict[str, Any]] = field(default_factory=list)
    actuator: dict[str, Any] | None = None
    breakaway_weld: dict[str, Any] | None = None
    force_sensor_site_cad_mm: tuple[float, float, float] | None = None
    touch_sensor_size_m: tuple[float, float, float] | None = None


@dataclass
class MachineKinematicPlan:
    """Machine-specific compile pose, body tree, spatial tendons, exclusions, and bed datum."""

    machine_id: str
    compile_pose: MachinePose
    bed_top_z_cad_mm: float
    pelvis_xy_cad_mm: tuple[float, float]
    bed_pad_size_cad_mm: tuple[float, float]  # (length_x_mm, width_y_mm)
    bodies: list[BodySpecDef]
    part_assign_fn: Any  # Callable[[PartNode], str]
    tendons: list[dict[str, Any]] = field(default_factory=list)
    joint_equalities: list[dict[str, Any]] = field(default_factory=list)
    exclude_pairs: list[tuple[str, str]] = field(default_factory=list)
    power_loss_retract_joints: list[tuple[str, int]] = field(default_factory=list)  # (joint_name, expected_sign: +1 or -1)
    intrusion_target_cad_mm: tuple[float, float, float] | None = None
    has_magnetic_breakaway: bool = False
    breakaway_threshold_n: float = 12.0
    bladder_pressure_cap_kpa: float | None = None
    phantom_yaw_deg: float = 0.0


@dataclass
class CompiledMachineAsset:
    """Output bundle returned by ``compile_machine_mjcf``."""

    machine_id: str
    diaper_mode: str
    model_name: str
    asset_dir: Path
    xml_path: Path
    root_body_name: str
    cad_z_offset_m: float
    bed_top_z_m: float
    pelvis_pos_m: tuple[float, float, float]
    bed_pad_size_m: tuple[float, float]
    intrusion_target_m: tuple[float, float, float]
    bom_total_mass_kg: float
    compiled_total_mass_kg: float
    visual_geom_count: int
    collision_geom_count: int
    max_collision_hull_verts: int
    truncated_collision_meshes: list[str]
    moving_body_names: list[str]
    active_actuator_names: list[str]
    breakaway_welds: list[dict[str, Any]]
    power_loss_retract_joints: list[tuple[str, int]]
    has_spatial_tendons: bool
    bladder_pressure_cap_kpa: float | None
    phantom_yaw_deg: float = 0.0
    metadata: dict[str, Any] = field(default_factory=dict)


def _build_kinematic_plan(machine_id: str, params: BaseMachineParams, builder: Any) -> MachineKinematicPlan:
    """Return the exact kinematic tree, joints, springs, tendons, and breakaways for M01..M14."""
    mid = machine_id.lower()
    root_name = f"diaper_machine_{mid}"
    phases = builder.motion_cycle(params)
    p = params

    if mid == "m11":
        # Compile with Cassette B centered directly under the open perineal window (x = aperture_center_x_mm)
        ap_x = float(p.aperture_center_x_mm)
        h = float(p.deck_height_mm)
        pose = MachinePose(
            phase="compile_ready",
            t=0.0,
            dof_values={"shuttle_x_mm": ap_x, "lift_z_mm": 0.0, "thigh_tilt_deg": 0.0, "peel_deg": 0.0, "wing_fold_deg": 0.0},
        )
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="thigh_tilt_bolster",
                parent=root_name,
                pivot_cad_mm=(ap_x + 155.0, 0.0, h + 52.5),
                role="bed",
                joints=[
                    {
                        "name": "thigh_bolster_tilt",
                        "type": "hinge",
                        "axis_cad": (0.0, -1.0, 0.0),
                        "range": [0.0, math.radians(float(p.thigh_tilt_max_deg))],
                        "stiffness": 12.0,
                        "springref": 0.0,
                        "damping": 2.5,
                        "armature": 0.01,
                    }
                ],
                actuator={
                    "name": "thigh_cam_drive",
                    "joint": "thigh_bolster_tilt",
                    "kind": "position",
                    "kp": 35.0,
                    "kv": 5.0,
                    "forcerange": [-18.0, 18.0],
                    "ctrlrange": [0.0, math.radians(float(p.thigh_tilt_max_deg))],
                },
            ),
            BodySpecDef(
                name="underbed_shuttle",
                parent=root_name,
                pivot_cad_mm=(ap_x, 0.0, 560.0),
                role="articulated",
                joints=[
                    {
                        "name": "shuttle_x",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-0.21, 0.21],
                        "stiffness": 4.0,
                        "springref": 0.0,
                        "damping": 18.0,
                        "armature": 0.08,
                    }
                ],
                actuator={
                    "name": "shuttle_drive",
                    "joint": "shuttle_x",
                    "kind": "position",
                    "kp": 240.0,
                    "kv": 32.0,
                    "forcerange": [-45.0, 45.0],
                    "ctrlrange": [-0.21, 0.21],
                },
            ),
            BodySpecDef(
                name="underbed_elevator",
                parent=root_name,
                pivot_cad_mm=(ap_x, 0.0, 583.0),
                role="effector",
                joints=[
                    {
                        "name": "elevator_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, float(p.lift_stroke_mm) * 0.001],
                        # Downward return spring (14 N preload) + gravity (~25-40 N) ensures fast passive downward retract!
                        "stiffness": 220.0,
                        "springref": -0.065,
                        "damping": 16.0,
                        "armature": 0.05,
                    }
                ],
                actuator={
                    "name": "elevator_drive",
                    "joint": "elevator_z",
                    "kind": "position",
                    # Smoothly lifts ~5.8 kg elevator+cassette mass (~57 N) + 14 N return spring;
                    # actual contact force further bounded by the magnetic force-limiter collar on elevator_cassette_stage!
                    "kp": 1550.0,
                    "kv": 140.0,
                    "forcerange": [0.0, 106.0],
                    "ctrlrange": [0.0, float(p.lift_stroke_mm) * 0.001],
                },
            ),
            BodySpecDef(
                name="elevator_cassette_stage",
                parent="underbed_elevator",
                pivot_cad_mm=(ap_x, 0.0, 620.0),
                role="breakaway",
                joints=[
                    {
                        "name": "elevator_force_limiter_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, 0.11],
                        "stiffness": 32.0,
                        "springref": 0.0,
                        "damping": 8.0,
                        "armature": 0.01,
                    }
                ],
                breakaway_weld={
                    "name": "m11_force_limiter_magnetic_breakaway_weld",
                    "threshold_n": float(p.apply_force_ceiling_n),
                    "body1": "underbed_elevator",
                    "body2": "elevator_cassette_stage",
                },
                force_sensor_site_cad_mm=(ap_x, 0.0, 685.0),
                touch_sensor_size_m=(0.06, 0.06, 0.015),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name == "bed_thigh_tilt_bolster":
                return "thigh_tilt_bolster"
            if pt.name.startswith(("elevator_lift_", "elev_force_limiter_")):
                return "underbed_elevator"
            if pt.name.startswith("cass_b_"):
                return "elevator_cassette_stage"
            if pt.name.startswith(("shuttle_bearing_", "shuttle_stringer_", "shuttle_end_tie_", "shuttle_bay_cleat_", "cass_a_", "cass_c_")):
                return "underbed_shuttle"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(ap_x, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("underbed_shuttle", "underbed_elevator"),
                ("underbed_shuttle", "elevator_cassette_stage"),
                ("underbed_elevator", "thigh_tilt_bolster"),
                ("elevator_cassette_stage", root_name),
            ],
            power_loss_retract_joints=[("elevator_z", -1)],
            intrusion_target_cad_mm=(ap_x, 0.0, h - 10.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=float(p.apply_force_ceiling_n),
        )

    if mid == "m01":
        h = float(p.deck_height_mm)
        x_park = float(p.x_work_max_mm)
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values={"x_mm": x_park, "y_mm": 0.0, "z_plunge_mm": 0.0})
        y_rail_z = float(p.gantry_height_mm) + 18.0
        bridge_z = y_rail_z + 36.0
        cplate_z = bridge_z + 20.0
        bc_z = (cplate_z - 5.0 - 220.0) - 18.0
        x_min_rel = (float(p.x_work_min_mm) - x_park) * 0.001
        y_half_m = float(p.y_travel_mm) * 0.0005
        z_max_m = float(p.z_plunge_max_mm) * 0.001

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="gantry_y_bridge",
                parent=root_name,
                pivot_cad_mm=(0.0, 0.0, bridge_z),
                role="articulated",
                joints=[
                    {
                        "name": "gantry_y",
                        "type": "slide",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-y_half_m, y_half_m],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 24.0,
                        "armature": 0.1,
                    }
                ],
                actuator={
                    "name": "corexy_base_b",
                    "joint": "gantry_y",
                    "kind": "position",
                    "kp": 320.0,
                    "kv": 42.0,
                    "forcerange": [-60.0, 60.0],
                    "ctrlrange": [-y_half_m, y_half_m],
                },
            ),
            BodySpecDef(
                name="gantry_x_carriage",
                parent="gantry_y_bridge",
                pivot_cad_mm=(x_park, 0.0, cplate_z),
                role="articulated",
                joints=[
                    {
                        "name": "gantry_x",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [x_min_rel, 0.005],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 18.0,
                        "armature": 0.08,
                    }
                ],
                actuator={
                    "name": "corexy_base_a",
                    "joint": "gantry_x",
                    "kind": "position",
                    "kp": 260.0,
                    "kv": 36.0,
                    "forcerange": [-50.0, 50.0],
                    "ctrlrange": [x_min_rel, 0.005],
                },
            ),
            BodySpecDef(
                name="gantry_z_mast",
                parent="gantry_x_carriage",
                pivot_cad_mm=(x_park, 0.0, bc_z + 18.0),
                role="effector",
                joints=[
                    {
                        "name": "gantry_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, z_max_m],
                        # Upward spring return force (> 2.5x gravity of mast+toolhead) retracts UPWARD on power loss!
                        "stiffness": 520.0,
                        "springref": -0.18,
                        "damping": 22.0,
                        "armature": 0.06,
                    }
                ],
                actuator={
                    "name": "z_plunge_drive",
                    "joint": "gantry_z",
                    "kind": "position",
                    "kp": 950.0,
                    "kv": 48.0,
                    "forcerange": [-150.0, 150.0],
                    "ctrlrange": [0.0, z_max_m],
                },
            ),
            BodySpecDef(
                name="gantry_breakaway_toolhead",
                parent="gantry_z_mast",
                pivot_cad_mm=(x_park, 0.0, bc_z),
                role="breakaway",
                joints=[
                    {
                        "name": "toolhead_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.14],
                        # Compliant breakaway yield stroke (> max Z plunge) with zero seated static preload
                        "stiffness": 25.0,
                        "springref": 0.0,
                        "damping": 8.0,
                        "armature": 0.01,
                    },
                    {
                        "name": "toolhead_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-0.85, 0.85],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 0.8,
                        "armature": 0.005,
                    },
                ],
                breakaway_weld={
                    "name": "m01_magnetic_breakaway_weld",
                    "threshold_n": float(p.breakaway_force_ceiling_n),
                    "body1": "gantry_z_mast",
                    "body2": "gantry_breakaway_toolhead",
                },
                force_sensor_site_cad_mm=(x_park, 0.0, bc_z - 55.0),
                touch_sensor_size_m=(0.06, 0.08, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "gantry_bridge":
                return "gantry_y_bridge"
            if pt.subsystem == "gantry_carriage" or pt.name.startswith("z_retract_"):
                return "gantry_x_carriage"
            if pt.subsystem == "gantry_z_mast" or pt.name.startswith("z_bellows_") or pt.name == "tool_breakaway_upper_flange":
                return "gantry_z_mast"
            if pt.subsystem in ("toolhead", "wipe_web_cassette", "wash_dry_manifold") or pt.name.startswith("tool_breakaway_"):
                return "gantry_breakaway_toolhead"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(95.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("gantry_x_carriage", root_name),
                ("gantry_z_mast", "gantry_y_bridge"),
                ("gantry_z_mast", root_name),
                ("gantry_breakaway_toolhead", "gantry_x_carriage"),
                ("gantry_breakaway_toolhead", "gantry_y_bridge"),
            ],
            power_loss_retract_joints=[("gantry_z", -1)],
            intrusion_target_cad_mm=(0.5 * (float(p.x_work_min_mm) + x_park), 0.0, bc_z - 140.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=float(p.breakaway_force_ceiling_n),
        )

    if mid == "m08":
        H = float(p.table_height_mm)
        ph0 = phases[0]
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(ph0.start_pose))
        # Exact CAD hinge shaft pivot from m08_semiauto_mechanical.py (bolster_piv_x=215, belt_top_z+18.5=H+47.5)
        bolster_piv_x = 215.0
        bolster_piv_z = H + float(p.roller_diameter_mm) + 19.5
        rx_drive = float(p.belt_length_mm) / 2.0
        roller_z = H + 12.0 + float(p.roller_diameter_mm) / 2.0

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="foot_pedal_linkage",
                parent=root_name,
                pivot_cad_mm=(-55.0, -320.0, 32.0),
                role="articulated",
                joints=[
                    {
                        "name": "foot_pedal_crank",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [0.0, math.radians(22.0)],
                        # Return spring preload (6.5 * 0.28 = 1.82 Nm; degraded 0.8x = 1.46 Nm > 1.04 Nm weighted pedal gravity + wear friction)
                        "stiffness": 6.5,
                        "springref": -0.28,
                        "damping": 1.25,
                        "armature": 0.02,
                    }
                ],
                actuator=None,  # ZERO motors / ZERO electronics!
            ),
            BodySpecDef(
                name="mechanical_thigh_bolster",
                parent=root_name,
                pivot_cad_mm=(bolster_piv_x, 0.0, bolster_piv_z),
                role="effector",
                joints=[
                    {
                        "name": "thigh_tilt_bolster",
                        "type": "hinge",
                        "axis_cad": (0.0, -1.0, 0.0),
                        "range": [0.0, math.radians(float(p.thigh_tilt_max_deg))],
                        "stiffness": 4.5,
                        "springref": -0.10,
                        "damping": 1.25,
                        "armature": 0.02,
                    }
                ],
                actuator=None,
                force_sensor_site_cad_mm=(bolster_piv_x + 55.0, 0.0, bolster_piv_z + 18.0),
                touch_sensor_size_m=(0.06, 0.12, 0.015),
            ),
            BodySpecDef(
                name="hand_crank_roller_assembly",
                parent=root_name,
                pivot_cad_mm=(rx_drive, -(float(p.table_width_mm) / 2.0 + 14.0), roller_z),
                role="articulated",
                joints=[
                    {
                        "name": "hand_crank_roller",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [0.0, 2.0 * math.pi],
                        "stiffness": 0.0,
                        "damping": 1.2,
                        "frictionloss": 0.4,
                        "armature": 0.01,
                    }
                ],
                actuator=None,
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name in (
                "mechanical_thigh_tilt_bolster",
                "bolster_pivot_shaft",
                "bolster_actuation_bell_crank",
                "bolster_bell_crank_clevis_pin",
            ):
                return "mechanical_thigh_bolster"
            if pt.subsystem in ("conveyor_ratchet",) or pt.name == "conveyor_roller_right_drive":
                return "hand_crank_roller_assembly"
            if pt.moving and pt.subsystem == "mechanisms":
                return "foot_pedal_linkage"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=H + 37.0,
            pelvis_xy_cad_mm=(55.0, 0.0),
            bed_pad_size_cad_mm=(float(p.belt_length_mm), float(p.belt_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            joint_equalities=[
                {
                    "name": "m08_fourbar_bolster_coupling",
                    "joint1": "thigh_tilt_bolster",
                    "joint2": "foot_pedal_crank",
                    "polycoef": [0.0, float(p.thigh_tilt_max_deg) / 22.0, 0.0, 0.0, 0.0],
                    "solref": [0.02, 1.0],
                }
            ],
            exclude_pairs=[("foot_pedal_linkage", "mechanical_thigh_bolster")],
            power_loss_retract_joints=[("thigh_tilt_bolster", -1)],
            intrusion_target_cad_mm=(bolster_piv_x + 60.0, 0.0, bolster_piv_z + 35.0),
            has_magnetic_breakaway=False,
        )

    if mid == "m05":
        # Compile deployed horizontal (fold_angle_deg = 90.0) so phantom rests on horizontal bed
        z_stow = float(p.arm_stowed_z_mm)
        z_work = float(p.arm_work_z_mm)
        pose = MachinePose(
            phase="compile_deployed",
            t=0.0,
            dof_values={"fold_angle_deg": 90.0, "arm_rail_z_mm": z_stow, "arm_yaw_deg": 0.0, "arm_elbow_deg": 0.0},
        )
        rail_x = float(p.cabinet_width_mm) / 2.0 - 65.0
        sh_x, sh_y = rail_x, -86.0
        el_x = sh_x - float(p.arm_link1_mm)
        hinge_y, hinge_z = float(p.hinge_y_mm), float(p.hinge_z_mm)
        tw = float(p.table_width_x_mm)
        strut_x = tw / 2.0 + 26.0
        # Deployed table bed top sits at hinge_z + 20.4 mm (pad center +11) and y in [hinge_y - table_depth, hinge_y]
        bed_center_y = hinge_y - float(p.table_depth_mm) * 0.5
        arm_z_range_m = (z_work - z_stow - 0.025 * 1000.0) * 0.001  # negative downward travel

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="murphy_fold_table",
                parent=root_name,
                pivot_cad_mm=(0.0, hinge_y, hinge_z),
                role="bed",
                joints=[
                    {
                        "name": "murphy_fold_hinge",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        # 0.0 = deployed horizontal (90 deg), -pi/2 = folded vertical stowed (0 deg)
                        "range": [-math.pi / 2.0, 0.015],
                        "stiffness": 24.0,
                        "springref": -0.05,
                        "damping": 14.0,
                        "armature": 0.15,
                    }
                ],
                # Gas-strut equilibrium actuator (gentle counterbalance torque matching GasStrutBalancer)
                actuator={
                    "name": "dual_gas_strut_equilibrium",
                    "joint": "murphy_fold_hinge",
                    "kind": "position",
                    "kp": 120.0,
                    "kv": 28.0,
                    "forcerange": [-65.0, 65.0],
                    "ctrlrange": [-math.pi / 2.0, 0.015],
                },
            ),
            BodySpecDef(
                name="assist_arm_carriage",
                parent=root_name,
                pivot_cad_mm=(rail_x, -72.0, z_stow),
                role="articulated",
                joints=[
                    {
                        "name": "arm_rail_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [arm_z_range_m, 0.0],
                        # Upward spring return pulls assist arm UPWARD to stowed top on power loss!
                        "stiffness": 220.0,
                        "springref": 0.16,
                        "damping": 18.0,
                        "armature": 0.04,
                    }
                ],
                actuator={
                    "name": "arm_rail_drive",
                    "joint": "arm_rail_z",
                    "kind": "position",
                    "kp": 520.0,
                    "kv": 36.0,
                    "forcerange": [-95.0, 95.0],
                    "ctrlrange": [arm_z_range_m, 0.0],
                },
            ),
            BodySpecDef(
                name="assist_arm_link1",
                parent="assist_arm_carriage",
                pivot_cad_mm=(sh_x, sh_y, z_stow),
                role="articulated",
                joints=[
                    {
                        "name": "arm_shoulder_yaw",
                        "type": "hinge",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, math.radians(75.0)],
                        "stiffness": 6.0,
                        "springref": 0.0,
                        "damping": 3.0,
                        "armature": 0.02,
                    }
                ],
                actuator={
                    "name": "arm_shoulder_drive",
                    "joint": "arm_shoulder_yaw",
                    "kind": "position",
                    "kp": 32.0,
                    "kv": 5.0,
                    "forcerange": [-8.0, 8.0],
                    "ctrlrange": [0.0, math.radians(75.0)],
                },
            ),
            BodySpecDef(
                name="assist_arm_link2_head",
                parent="assist_arm_link1",
                pivot_cad_mm=(el_x, sh_y, z_stow - 18.0),
                role="effector",
                joints=[
                    {
                        "name": "arm_elbow_yaw",
                        "type": "hinge",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [math.radians(-35.0), math.radians(35.0)],
                        "stiffness": 5.0,
                        "springref": 0.0,
                        "damping": 2.0,
                        "armature": 0.01,
                    }
                ],
                actuator={
                    "name": "arm_elbow_drive",
                    "joint": "arm_elbow_yaw",
                    "kind": "position",
                    "kp": 20.0,
                    "kv": 3.5,
                    "forcerange": [-6.0, 6.0],
                    "ctrlrange": [math.radians(-35.0), math.radians(35.0)],
                },
                force_sensor_site_cad_mm=(el_x - float(p.arm_link2_mm), sh_y, z_stow - 72.0),
                touch_sensor_size_m=(0.04, 0.05, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem in ("murphy_table", "murphy_hinge") and pt.moving:
                return "murphy_fold_table"
            if pt.name.startswith("gas_strut_") and ("table" in pt.name or "rod" in pt.name):
                return "murphy_fold_table"
            if pt.name in ("assist_arm_rail_carriage", "assist_arm_shoulder_pin"):
                return "assist_arm_carriage"
            if pt.name in ("assist_arm_link1", "assist_arm_elbow_pin"):
                return "assist_arm_link1"
            if pt.subsystem in ("assist_arm", "wipe_web_cassette") and pt.moving:
                return "assist_arm_link2_head"
            return root_name

        # Dual spatial gas-strut tendons routing between wall anchors and deployed table anchors!
        tendons = []
        for side, sx in (("left", -1.0), ("right", 1.0)):
            tendons.append(
                {
                    "name": f"gas_strut_{side}_tendon",
                    "sites": [
                        (root_name, f"m05_strut_wall_{side}", (sx * strut_x, hinge_y + float(p.strut_wall_y_offset_mm), hinge_z + float(p.strut_wall_z_offset_mm))),
                        ("murphy_fold_table", f"m05_strut_table_{side}", (sx * strut_x, hinge_y - float(p.strut_table_r_mm), hinge_z + float(p.strut_table_h_mm))),
                    ],
                    # Outward gas-spring equilibrium force pushing length toward extended 0.48 m!
                    "stiffness": 950.0,
                    "damping": 38.0,
                    "springlength": 0.48,
                    "width": 0.008,
                    "rgba": [0.22, 0.56, 0.84, 0.85],
                }
            )

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=hinge_z + 21.0,
            pelvis_xy_cad_mm=(95.0, bed_center_y),
            bed_pad_size_cad_mm=(float(p.table_width_x_mm) - 44.0, float(p.table_depth_mm) - 130.0),
            bodies=bodies,
            part_assign_fn=assign,
            tendons=tendons,
            exclude_pairs=[
                ("murphy_fold_table", "assist_arm_carriage"),
                ("assist_arm_link1", root_name),
                ("assist_arm_link2_head", root_name),
                ("assist_arm_link2_head", "assist_arm_carriage"),
            ],
            power_loss_retract_joints=[("arm_rail_z", +1)],
            intrusion_target_cad_mm=(160.0, bed_center_y + 120.0, z_work - 75.0),
            has_magnetic_breakaway=False,
        )

    if mid == "m12":
        h = float(p.deck_height_mm)
        ph0 = phases[0]
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(ph0.start_pose))
        hx = float(ph0.start_pose["head_x_mm"])
        hy = float(ph0.start_pose["head_y_mm"])
        z_plane = float(p.parallel_plane_z_mm)
        z_l2_l = z_plane - 16.0
        wrist_z = z_l2_l - 38.0
        plunge_m = float(p.head_plunge_max_mm) * 0.001
        inf_m = float(p.bladder_max_inflation_mm) * 0.001
        # Physical < 5 kPa pneumatic force ceiling over the 3-chamber CAD bladder footprint
        # (85% of CAD 3 * 0.052 * 0.140 = 0.02184 m^2 -> ~0.0185 m^2 -> <= 83.25 N soft distributed lift at 4.5 kPa)
        p_cap_kpa = float(p.bladder_relief_pressure_kpa)
        bladder_force_cap_n = min(92.0, round(p_cap_kpa * 1000.0 * 0.0185, 2))
        ol_x = float(p.parallel_center_x_mm) - float(p.parallel_base_spacing_mm) / 2.0
        or_x = float(p.parallel_center_x_mm) + float(p.parallel_base_spacing_mm) / 2.0

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="pneumatic_hip_bladders",
                parent=root_name,
                pivot_cad_mm=(232.0, 0.0, h + 46.0),
                role="bladder",
                joints=[
                    {
                        "name": "pneumatic_bladder_lift",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, inf_m],
                        # Soft elastomer vent spring deflates bladders smoothly downward on power loss
                        "stiffness": 65.0,
                        "springref": -0.015,
                        "damping": 14.0,
                        "armature": 0.02,
                    }
                ],
                actuator={
                    "name": "low_pressure_blower",
                    "joint": "pneumatic_bladder_lift",
                    "kind": "position",
                    "kp": 4500.0,
                    "kv": 55.0,
                    "forcerange": [0.0, bladder_force_cap_n],
                    "ctrlrange": [0.0, inf_m],
                },
                force_sensor_site_cad_mm=(232.0, 0.0, h + 52.0),
                touch_sensor_size_m=(0.09, 0.12, 0.01),
            ),
            BodySpecDef(
                name="parallel_frame_carriage",
                parent=root_name,
                pivot_cad_mm=(hx, hy, z_l2_l),
                role="articulated",
                joints=[
                    {
                        "name": "parallel_head_x",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-0.07, 0.07],
                        "stiffness": 6.0,
                        "springref": 0.0,
                        "damping": 12.0,
                        "armature": 0.04,
                    },
                    {
                        "name": "parallel_head_y",
                        "type": "slide",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-0.12, 0.04],
                        "stiffness": 6.0,
                        "springref": 0.0,
                        "damping": 12.0,
                        "armature": 0.04,
                    },
                ],
                actuator={
                    "name": "base_parallel_drive_y",
                    "joint": "parallel_head_y",
                    "kind": "position",
                    "kp": 180.0,
                    "kv": 22.0,
                    "forcerange": [-30.0, 30.0],
                    "ctrlrange": [-0.12, 0.04],
                },
            ),
            BodySpecDef(
                name="parallel_z_compliance",
                parent="parallel_frame_carriage",
                pivot_cad_mm=(hx, hy, wrist_z + 10.0),
                role="effector",
                joints=[
                    {
                        "name": "head_compliance_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, plunge_m],
                        # Upward spring retracts the <150 g head upward on power loss!
                        "stiffness": 180.0,
                        "springref": -0.06,
                        "damping": 10.0,
                        "armature": 0.02,
                    }
                ],
                actuator={
                    "name": "head_plunge_drive",
                    "joint": "head_compliance_z",
                    "kind": "position",
                    "kp": 320.0,
                    "kv": 24.0,
                    "forcerange": [-45.0, 45.0],
                    "ctrlrange": [0.0, plunge_m],
                },
            ),
            BodySpecDef(
                name="ultralight_breakaway_head",
                parent="parallel_z_compliance",
                pivot_cad_mm=(hx, hy, wrist_z - 2.0),
                role="breakaway",
                joints=[
                    {
                        "name": "ultralight_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.10],
                        "stiffness": 18.0,
                        "springref": 0.0,
                        "damping": 4.0,
                        "armature": 0.005,
                    },
                    {
                        "name": "ultralight_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-0.85, 0.85],
                        "stiffness": 1.5,
                        "springref": 0.0,
                        "damping": 0.4,
                        "armature": 0.002,
                    },
                ],
                breakaway_weld={
                    "name": "m12_magnetic_breakaway_weld",
                    "threshold_n": 8.0,
                    "body1": "parallel_z_compliance",
                    "body2": "ultralight_breakaway_head",
                },
                force_sensor_site_cad_mm=(hx, hy, wrist_z - 45.0),
                touch_sensor_size_m=(0.04, 0.05, 0.015),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "pneumatic_bladders" and pt.moving:
                return "pneumatic_hip_bladders"
            if pt.name in ("five_bar_wrist_hub_pin", "ultralight_breakaway_upper") or pt.name.startswith("head_retract_"):
                return "parallel_z_compliance"
            if pt.subsystem == "ultra_light_head":
                return "ultralight_breakaway_head"
            if pt.subsystem == "parallel_frame" and pt.moving and not pt.name.startswith("parallel_base_torque_shaft_"):
                return "parallel_frame_carriage"
            return root_name

        # Real tensioned spatial drive tendons routing from base masts to the parallel wrist!
        tendons = [
            {
                "name": "parallel_drive_tendon_left",
                "sites": [
                    (root_name, "m12_mast_pulley_left", (ol_x, float(p.parallel_base_y_mm), z_plane)),
                    ("parallel_frame_carriage", "m12_wrist_tendon_left", (hx - 15.0, hy, z_l2_l + 6.0)),
                ],
                "stiffness": 45.0,
                "damping": 4.0,
                "width": 0.003,
                "rgba": [0.22, 0.28, 0.36, 0.90],
            },
            {
                "name": "parallel_drive_tendon_right",
                "sites": [
                    (root_name, "m12_mast_pulley_right", (or_x, float(p.parallel_base_y_mm), z_plane)),
                    ("parallel_frame_carriage", "m12_wrist_tendon_right", (hx + 15.0, hy, z_l2_l + 6.0)),
                ],
                "stiffness": 45.0,
                "damping": 4.0,
                "width": 0.003,
                "rgba": [0.22, 0.28, 0.36, 0.90],
            },
        ]

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(95.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            tendons=tendons,
            exclude_pairs=[
                ("parallel_frame_carriage", "pneumatic_hip_bladders"),
                ("parallel_z_compliance", root_name),
                ("ultralight_breakaway_head", root_name),
                ("ultralight_breakaway_head", "parallel_frame_carriage"),
            ],
            power_loss_retract_joints=[("head_compliance_z", -1), ("pneumatic_bladder_lift", -1)],
            intrusion_target_cad_mm=(hx, hy - 55.0, wrist_z - 95.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=8.0,
            bladder_pressure_cap_kpa=p_cap_kpa,
        )

    if mid == "m13":
        h = float(p.deck_height_mm)
        ph0 = phases[0]
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(ph0.start_pose))
        cx = float(p.carm_plane_x_mm)
        cz = h + 85.0
        park_deg = float(p.orbital_park_deg)
        wmax_deg = float(p.orbital_work_max_deg)
        orbit_span_rad = math.radians(wmax_deg - park_deg)
        r_max_m = float(p.radial_stroke_max_mm) * 0.001
        # Inward radial axis in CAD at compile pose theta = park_deg (-52 deg):
        # local (0,0,-1) rotated by park_deg about +X -> (0, sin(park), -cos(park))
        prad = math.radians(park_deg)
        rad_axis_cad = (0.0, math.sin(prad), -math.cos(prad))
        # Radial tip location at park pose (radius R from isocenter along (0, -sin(park), cos(park)))
        tip_y = -float(p.arc_radius_mm) * math.sin(prad)
        tip_z = cz + float(p.arc_radius_mm) * math.cos(prad)
        bc_r = float(p.arc_radius_mm) - 104.2
        bc_y = -bc_r * math.sin(prad)
        bc_z = cz + bc_r * math.cos(prad)

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="carm_orbital_arc",
                parent=root_name,
                pivot_cad_mm=(cx, 0.0, cz),
                role="articulated",
                joints=[
                    {
                        "name": "carm_orbital_theta",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        # 0 = rear park detent (-52 deg); +orbit_span = work_max (+20 deg)
                        # Heavy steel rear counterweight naturally generates negative gravity torque -> swings back to 0!
                        "range": [0.0, orbit_span_rad],
                        "stiffness": 2.5,
                        "springref": -0.05,
                        "damping": 8.0,
                        "armature": 0.12,
                    }
                ],
                actuator={
                    "name": "orbital_friction_drive",
                    "joint": "carm_orbital_theta",
                    "kind": "position",
                    "kp": 260.0,
                    "kv": 38.0,
                    "forcerange": [-float(p.max_motor_torque_nm), float(p.max_motor_torque_nm)],
                    "ctrlrange": [0.0, orbit_span_rad],
                },
            ),
            BodySpecDef(
                name="carm_radial_shaft",
                parent="carm_orbital_arc",
                pivot_cad_mm=(cx, tip_y, tip_z),
                role="effector",
                joints=[
                    {
                        "name": "carm_radial_r",
                        "type": "slide",
                        "axis_cad": rad_axis_cad,
                        "range": [0.0, r_max_m],
                        # Outward return spring (220 * 0.08 = 17.6 N; degraded 0.8x = 14.1 N > 9.3 N weighted radial gravity)
                        "stiffness": 220.0,
                        "springref": -0.08,
                        "damping": 8.0,
                        "armature": 0.03,
                    }
                ],
                actuator={
                    "name": "radial_spring_drive",
                    "joint": "carm_radial_r",
                    "kind": "position",
                    "kp": 650.0,
                    "kv": 45.0,
                    "forcerange": [-55.0, 55.0],
                    "ctrlrange": [0.0, r_max_m],
                },
            ),
            BodySpecDef(
                name="carm_breakaway_head",
                parent="carm_radial_shaft",
                pivot_cad_mm=(cx, bc_y, bc_z),
                role="breakaway",
                joints=[
                    {
                        "name": "carm_breakaway_r",
                        "type": "slide",
                        "axis_cad": (-rad_axis_cad[0], -rad_axis_cad[1], -rad_axis_cad[2]),
                        "range": [0.0, 0.12],
                        "stiffness": 22.0,
                        "springref": 0.0,
                        "damping": 6.0,
                        "armature": 0.01,
                    },
                    {
                        "name": "carm_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-1.2, 1.2],
                        "stiffness": 1.5,
                        "springref": 0.0,
                        "damping": 0.8,
                        "armature": 0.005,
                    },
                ],
                breakaway_weld={
                    "name": "m13_magnetic_breakaway_weld",
                    "threshold_n": 12.0,
                    "body1": "carm_radial_shaft",
                    "body2": "carm_breakaway_head",
                },
                force_sensor_site_cad_mm=(cx, bc_y + 35.0 * rad_axis_cad[1], bc_z + 35.0 * rad_axis_cad[2]),
                touch_sensor_size_m=(0.05, 0.06, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name in ("carm_curved_orbital_rail", "carm_rear_counterweight", "carm_radial_plunge_guide") or pt.name.startswith("carm_radial_retract_"):
                return "carm_orbital_arc"
            if pt.name in ("carm_radial_plunge_shaft", "carm_breakaway_upper_flange"):
                return "carm_radial_shaft"
            if pt.moving:
                return "carm_breakaway_head"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(95.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("carm_radial_shaft", root_name),
                ("carm_breakaway_head", root_name),
                ("carm_breakaway_head", "carm_orbital_arc"),
            ],
            power_loss_retract_joints=[("carm_orbital_theta", -1), ("carm_radial_r", -1)],
            intrusion_target_cad_mm=(cx, 35.0, h + 275.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=12.0,
        )

    if mid == "m04":
        ph0 = phases[0]
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(ph0.start_pose))
        table_z = float(p.table_height_mm)
        ring_z = float(p.ring_height_mm)
        plunge_m = float(p.station_plunge_mm) * 0.001
        r_orbit = float(p.pad_orbit_radius_mm)

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="carousel_rotor",
                parent=root_name,
                pivot_cad_mm=(0.0, 0.0, table_z),
                role="bed",
                joints=[
                    {
                        "name": "carousel_turntable",
                        "type": "hinge",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [-math.pi, math.pi],
                        "stiffness": 0.0,
                        "damping": 85.0,
                        "frictionloss": 8.0,
                        "armature": 0.5,
                    }
                ],
                actuator={
                    "name": "geneva_motor",
                    "joint": "carousel_turntable",
                    "kind": "position",
                    "kp": 350.0,
                    "kv": 95.0,
                    "forcerange": [-140.0, 140.0],
                    "ctrlrange": [-math.pi, math.pi],
                },
            ),
            BodySpecDef(
                name="st3_clean_mast",
                parent=root_name,
                pivot_cad_mm=(-195.0, r_orbit, ring_z - 157.0),
                role="effector",
                joints=[
                    {
                        "name": "st3_clean_plunge",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, plunge_m],
                        "stiffness": 420.0,
                        "springref": -0.15,
                        "damping": 20.0,
                        "armature": 0.05,
                    }
                ],
                actuator={
                    "name": "st3_clean_drive",
                    "joint": "st3_clean_plunge",
                    "kind": "position",
                    "kp": 820.0,
                    "kv": 42.0,
                    "forcerange": [-130.0, 130.0],
                    "ctrlrange": [0.0, plunge_m],
                },
            ),
            BodySpecDef(
                name="st3_clean_breakaway_head",
                parent="st3_clean_mast",
                pivot_cad_mm=(-195.0, r_orbit, ring_z - 175.2),
                role="breakaway",
                joints=[
                    {
                        "name": "st3_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.14],
                        "stiffness": 24.0,
                        "springref": 0.0,
                        "damping": 7.0,
                        "armature": 0.01,
                    }
                ],
                breakaway_weld={
                    "name": "m04_magnetic_breakaway_weld",
                    "threshold_n": 12.0,
                    "body1": "st3_clean_mast",
                    "body2": "st3_clean_breakaway_head",
                },
                force_sensor_site_cad_mm=(-195.0, r_orbit, ring_z - 225.0),
                touch_sensor_size_m=(0.06, 0.06, 0.02),
            ),
            BodySpecDef(
                name="st2_peel_head",
                parent=root_name,
                pivot_cad_mm=(r_orbit, 195.0, ring_z - 175.0),
                role="effector",
                joints=[
                    {
                        "name": "st2_peel_plunge",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, plunge_m],
                        "stiffness": 360.0,
                        "springref": -0.14,
                        "damping": 18.0,
                        "armature": 0.04,
                    }
                ],
                actuator={
                    "name": "st2_peel_drive",
                    "joint": "st2_peel_plunge",
                    "kind": "position",
                    "kp": 680.0,
                    "kv": 36.0,
                    "forcerange": [-100.0, 100.0],
                    "ctrlrange": [0.0, plunge_m],
                },
            ),
            BodySpecDef(
                name="st4_apply_head",
                parent=root_name,
                pivot_cad_mm=(-r_orbit, -195.0, ring_z - 175.0),
                role="effector",
                joints=[
                    {
                        "name": "st4_apply_plunge",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, plunge_m],
                        "stiffness": 360.0,
                        "springref": -0.14,
                        "damping": 18.0,
                        "armature": 0.04,
                    }
                ],
                actuator={
                    "name": "st4_apply_drive",
                    "joint": "st4_apply_plunge",
                    "kind": "position",
                    "kp": 680.0,
                    "kv": 36.0,
                    "forcerange": [-100.0, 100.0],
                    "ctrlrange": [0.0, plunge_m],
                },
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "carousel_rotor" or pt.name in ("carousel_center_shaft", "geneva_4slot_wheel"):
                return "carousel_rotor"
            if pt.name in ("st3_clean_plunge_rod", "st3_clean_breakaway_upper_flange"):
                return "st3_clean_mast"
            if pt.name.startswith(("st3_",)):
                return "st3_clean_breakaway_head"
            if pt.name.startswith("st2_") and pt.moving:
                return "st2_peel_head"
            if pt.name.startswith("st4_") and pt.moving:
                return "st4_apply_head"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=table_z + 46.0,
            pelvis_xy_cad_mm=(95.0, -r_orbit),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("st3_clean_breakaway_head", root_name),
                ("st3_clean_breakaway_head", "carousel_rotor"),
                ("st2_peel_head", "carousel_rotor"),
                ("st4_apply_head", "carousel_rotor"),
            ],
            power_loss_retract_joints=[("st3_clean_plunge", -1), ("st2_peel_plunge", -1), ("st4_apply_plunge", -1)],
            intrusion_target_cad_mm=(-195.0, r_orbit, ring_z - 285.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=12.0,
        )

    if mid == "m09":
        # Compile in open-canopy occupied changing pose (phase 1 start)
        h = float(p.deck_height_mm)
        canopy_open = float(p.canopy_open_angle_deg)
        pose = MachinePose(
            phase="compile_open",
            t=0.0,
            dof_values={"canopy_open_deg": canopy_open, "arm_bend_deg": 10.0, "bed_occupancy_kg": 10.0, "uv_shutter_open": 0.0},
        )
        geom = builder._canopy_anchor_geometry(p)
        hinge_y, hinge_z = float(geom["hinge_y"]), float(geom["hinge_z"])
        arm_x = 185.0
        arm_y = float(p.pad_width_mm) / 2.0 + 48.0
        bend_max_rad = math.radians(max(10.0, float(p.continuum_max_bend_deg) - 10.0))

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="occupancy_scale_bed",
                parent=root_name,
                pivot_cad_mm=(-40.0, 0.0, h + 12.0),
                role="bed",
                joints=[
                    {
                        "name": "occupancy_scale_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, 0.005],
                        "stiffness": 22000.0,
                        "springref": 0.0,
                        "damping": 300.0,
                        "armature": 0.05,
                    }
                ],
            ),
            BodySpecDef(
                name="neopod_canopy",
                parent=root_name,
                pivot_cad_mm=(0.0, hinge_y, hinge_z),
                role="articulated",
                joints=[
                    {
                        "name": "canopy_hinge",
                        "type": "hinge",
                        "axis_cad": (-1.0, 0.0, 0.0),
                        # 0 = open 64 deg; -64 deg = closed
                        "range": [-math.radians(canopy_open), 0.05],
                        "stiffness": 32.0,
                        "springref": 0.04,
                        "damping": 18.0,
                        "armature": 0.12,
                    }
                ],
                actuator={
                    "name": "canopy_gas_strut_equilibrium",
                    "joint": "canopy_hinge",
                    "kind": "position",
                    "kp": 140.0,
                    "kv": 28.0,
                    "forcerange": [-65.0, 65.0],
                    "ctrlrange": [-math.radians(canopy_open), 0.05],
                },
            ),
            BodySpecDef(
                name="uv_mechanical_shutter_body",
                parent="neopod_canopy",
                pivot_cad_mm=(0.0, hinge_y, hinge_z + 250.0),
                role="articulated",
                joints=[
                    {
                        "name": "uv_mechanical_shutter",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [0.0, 0.115],
                        # Spring-closed fail-closed shutter!
                        "stiffness": 240.0,
                        "springref": -0.02,
                        "damping": 14.0,
                        "armature": 0.01,
                    }
                ],
            ),
            BodySpecDef(
                name="continuum_front_arm",
                parent=root_name,
                pivot_cad_mm=(arm_x, -arm_y, h + 10.0),
                role="effector",
                joints=[
                    {
                        "name": "continuum_front_bend",
                        "type": "hinge",
                        "axis_cad": (-1.0, 0.0, 0.0),
                        # +bend tilts inward toward phantom (+Y in CAD); spring returns outward to 0 on power loss!
                        "range": [0.0, bend_max_rad],
                        "stiffness": 16.0,
                        "springref": -0.06,
                        "damping": 3.0,
                        "armature": 0.015,
                    }
                ],
                actuator={
                    "name": "front_3tendon_winch",
                    "joint": "continuum_front_bend",
                    "kind": "position",
                    "kp": 24.0,
                    "kv": 4.0,
                    "forcerange": [-7.5, 7.5],
                    "ctrlrange": [0.0, bend_max_rad],
                },
                force_sensor_site_cad_mm=(arm_x, -arm_y + 20.0, h + 185.0),
                touch_sensor_size_m=(0.035, 0.035, 0.02),
            ),
            BodySpecDef(
                name="continuum_rear_arm",
                parent=root_name,
                pivot_cad_mm=(arm_x, +arm_y, h + 10.0),
                role="effector",
                joints=[
                    {
                        "name": "continuum_rear_bend",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        # +bend tilts inward toward phantom (-Y in CAD); spring returns outward to 0 on power loss!
                        "range": [0.0, bend_max_rad],
                        "stiffness": 16.0,
                        "springref": -0.06,
                        "damping": 3.0,
                        "armature": 0.015,
                    }
                ],
                actuator={
                    "name": "rear_3tendon_winch",
                    "joint": "continuum_rear_bend",
                    "kind": "position",
                    "kp": 24.0,
                    "kv": 4.0,
                    "forcerange": [-7.5, 7.5],
                    "ctrlrange": [0.0, bend_max_rad],
                },
                force_sensor_site_cad_mm=(arm_x, +arm_y - 20.0, h + 185.0),
                touch_sensor_size_m=(0.035, 0.035, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name in ("occupancy_weight_scale_plate", "neopod_contoured_mattress") or pt.name.startswith("occupancy_scale_spring_post_"):
                return "occupancy_scale_bed"
            if pt.name == "uv_mechanical_shutter":
                return "uv_mechanical_shutter_body"
            if pt.subsystem == "canopy" and pt.moving or pt.name.startswith("uv_"):
                return "neopod_canopy"
            if pt.name.startswith("cont_front_") and pt.moving:
                return "continuum_front_arm"
            if pt.name.startswith("cont_rear_") and pt.moving:
                return "continuum_rear_arm"
            return root_name

        # Gas-strut canopy tendons + 3-channel antagonistic continuum spatial tendons!
        rad_c = math.radians(-canopy_open)
        ty_w = hinge_y + float(geom["y_c_loc"]) * math.cos(rad_c) - float(geom["z_c_loc"]) * math.sin(rad_c)
        tz_w = hinge_z + float(geom["y_c_loc"]) * math.sin(rad_c) + float(geom["z_c_loc"]) * math.cos(rad_c)
        tendons = []
        for side, sx in (("left", -1.0), ("right", 1.0)):
            tendons.append(
                {
                    "name": f"canopy_gas_strut_{side}_tendon",
                    "sites": [
                        (root_name, f"m09_strut_base_{side}", (sx * 468.0, float(geom["wy_w"]), float(geom["wz_w"]))),
                        ("neopod_canopy", f"m09_strut_canopy_{side}", (sx * 468.0, ty_w, tz_w)),
                    ],
                    "stiffness": 720.0,
                    "damping": 30.0,
                    "springlength": 0.48,
                    "width": 0.008,
                    "rgba": [0.22, 0.56, 0.84, 0.85],
                }
            )
        # 3 antagonistic routing channels on front & rear continuum arms
        for cname, sy in (("front", -1.0), ("rear", +1.0)):
            body_n = f"continuum_{cname}_arm"
            for ch in range(3):
                ang = ch * (2.0 * math.pi / 3.0)
                dx_c = 14.0 * math.cos(ang)
                dy_c = 14.0 * math.sin(ang)
                tendons.append(
                    {
                        "name": f"cont_{cname}_tendon_ch{ch + 1}",
                        "sites": [
                            (root_name, f"m09_{cname}_winch_ch{ch + 1}", (arm_x + dx_c, sy * arm_y + dy_c, h + 4.0)),
                            (body_n, f"m09_{cname}_tip_ch{ch + 1}", (arm_x + dx_c, sy * (arm_y - 18.0) + dy_c, h + 175.0)),
                        ],
                        "stiffness": 35.0,
                        "damping": 2.5,
                        "width": 0.0025,
                        "rgba": [0.85, 0.35, 0.25, 0.85],
                    }
                )

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 32.6,
            pelvis_xy_cad_mm=(95.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm) - 16.0, float(p.pad_width_mm) - 18.0),
            bodies=bodies,
            part_assign_fn=assign,
            tendons=tendons,
            exclude_pairs=[
                ("uv_mechanical_shutter_body", root_name),
                ("continuum_front_arm", "occupancy_scale_bed"),
                ("continuum_rear_arm", "occupancy_scale_bed"),
                ("continuum_front_arm", "neopod_canopy"),
                ("continuum_rear_arm", "neopod_canopy"),
            ],
            power_loss_retract_joints=[("continuum_front_bend", -1), ("continuum_rear_bend", -1)],
            intrusion_target_cad_mm=(arm_x, -arm_y + 75.0, h + 175.0),
            has_magnetic_breakaway=False,
        )

    if mid == "m14":
        h = float(p.deck_height_mm)
        ph0 = phases[0]
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(ph0.start_pose))
        ap_x = float(p.aperture_center_x_mm)
        max_fold_rad = math.radians(float(p.wrap_wing_max_fold_deg))
        tr_x = float(p.cradle_length_mm) / 2.0 + 82.0 - 42.0

        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="wrap_wing_front",
                parent=root_name,
                pivot_cad_mm=(ap_x + 158.0, -92.0, h + 46.0),
                role="effector",
                joints=[
                    {
                        "name": "wrap_wing_front_hinge",
                        "type": "hinge",
                        "axis_cad": (-1.0, 0.0, 0.0),
                        "range": [0.0, max_fold_rad],
                        # Soft spring-capped wrap wing (<= 8.5 N) on low-friction POM bushing clearing 0 even at 2x wear
                        "stiffness": 2.0,
                        "springref": -0.08,
                        "damping": 0.14,
                        "frictionloss": 0.015,
                        "armature": 0.01,
                        "solref_limit": [0.025, 1.0],
                    }
                ],
                actuator=None,  # ZERO motors / ZERO electronics!
                force_sensor_site_cad_mm=(ap_x + 158.0, -110.0, h + 75.0),
                touch_sensor_size_m=(0.04, 0.05, 0.015),
            ),
            BodySpecDef(
                name="wrap_wing_rear",
                parent=root_name,
                pivot_cad_mm=(ap_x + 158.0, +92.0, h + 46.0),
                role="effector",
                joints=[
                    {
                        "name": "wrap_wing_rear_hinge",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [0.0, max_fold_rad],
                        "stiffness": 2.0,
                        "springref": -0.08,
                        "damping": 0.14,
                        "frictionloss": 0.015,
                        "armature": 0.01,
                        "solref_limit": [0.025, 1.0],
                    }
                ],
                actuator=None,
            ),
            BodySpecDef(
                name="foot_treadle_pedal",
                parent=root_name,
                pivot_cad_mm=(tr_x, -175.0, 28.2),
                role="articulated",
                joints=[
                    {
                        "name": "foot_treadle_wipe_ratchet",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [0.0, math.radians(float(p.treadle_max_angle_deg))],
                        "stiffness": 10.0,
                        "springref": 0.0,
                        "damping": 2.0,
                        "armature": 0.01,
                    }
                ],
                actuator=None,
            ),
            BodySpecDef(
                name="waste_drawer_assembly",
                parent=root_name,
                pivot_cad_mm=(ap_x, -110.0, 42.0),
                role="articulated",
                joints=[
                    {
                        "name": "sealed_waste_drawer",
                        "type": "slide",
                        "axis_cad": (0.0, -1.0, 0.0),
                        "range": [0.0, 0.065],
                        "stiffness": 80.0,
                        "springref": 0.0,
                        "damping": 12.0,
                        "armature": 0.02,
                    }
                ],
                actuator=None,
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name.startswith("assist_cradle_wrap_wing_front") or "front_" in pt.name and "clamp" in pt.name:
                return "wrap_wing_front"
            if pt.name.startswith("assist_cradle_wrap_wing_rear") or "rear_" in pt.name and "clamp" in pt.name:
                return "wrap_wing_rear"
            if pt.name == "foot_treadle_pedal_pad":
                return "foot_treadle_pedal"
            if pt.name in ("sealed_waste_slideout_drawer", "waste_drawer_grip_handle"):
                return "waste_drawer_assembly"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(50.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[("wrap_wing_front", "wrap_wing_rear")],
            power_loss_retract_joints=[("wrap_wing_front_hinge", -1)],
            intrusion_target_cad_mm=(ap_x, -75.0, h + 85.0),
            has_magnetic_breakaway=False,
        )

    # --- Remaining 5 Catalog Machines (M02, M03, M06, M07, M10) — Full Articulated Gauntlet Plans ---
    if mid == "m02":
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(phases[1].end_pose))
        foot_h = 20.0
        wall = 10.0
        y_track = float(p.pod_width_mm) / 2.0 - 48.0
        track_z = foot_h + wall + 32.0
        tx_work = float(phases[1].end_pose["track_x_mm"])
        mast_bot = track_z + 19.2
        mast_len = 56.0 + float(p.arm_deploy_rise_mm)
        mast_z_top = mast_bot + mast_len
        pad_top_z = foot_h + float(p.lower_height_mm) - 12.0 + 11.0
        tip_x = tx_work - float(p.arm_link1_mm) - float(p.arm_link2_mm)
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="pod_clamshell_lid",
                parent=root_name,
                pivot_cad_mm=(0.0, float(p.pod_width_mm) / 2.0 + 5.2, foot_h + float(p.lower_height_mm) + 0.4),
                role="articulated",
                joints=[
                    {
                        "name": "pod_lid_hinge",
                        "type": "hinge",
                        "axis_cad": (-1.0, 0.0, 0.0),
                        "range": [-math.radians(float(p.lid_open_angle_deg)), 0.05],
                        "stiffness": 28.0,
                        "springref": 0.02,
                        "damping": 10.0,
                        "armature": 0.05,
                    }
                ],
            ),
            BodySpecDef(
                name="pod_arm_mast",
                parent=root_name,
                pivot_cad_mm=(tx_work, y_track, mast_bot),
                role="articulated",
                joints=[
                    {
                        "name": "arm_mast_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [-0.085, 0.02],
                        # Upward return spring (160 * 0.10 = 16.0 N > 2x arm gravity; degraded 12.8 N > 9.8 N weighted gravity)
                        "stiffness": 160.0,
                        "springref": 0.10,
                        "damping": 8.0,
                        "armature": 0.03,
                    }
                ],
                actuator={
                    "name": "arm_mast_drive",
                    "joint": "arm_mast_z",
                    "kind": "position",
                    "kp": 450.0,
                    "kv": 22.0,
                    "forcerange": [-42.0, 42.0],
                    "ctrlrange": [-0.085, 0.02],
                },
            ),
            BodySpecDef(
                name="pod_arm_swing_head",
                parent="pod_arm_mast",
                pivot_cad_mm=(tx_work, y_track, mast_z_top),
                role="effector",
                joints=[
                    {
                        "name": "arm_yaw_hinge",
                        "type": "hinge",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 1.25],
                        # Torsion return spring swings arm passively back toward rear stow track on power loss
                        "stiffness": 6.0,
                        "springref": -0.16,
                        "damping": 1.1,
                        "armature": 0.02,
                    }
                ],
                actuator={
                    "name": "arm_yaw_drive",
                    "joint": "arm_yaw_hinge",
                    "kind": "position",
                    "kp": 36.0,
                    "kv": 6.0,
                    "forcerange": [-5.5, 5.5],
                    "ctrlrange": [0.0, 1.25],
                },
                force_sensor_site_cad_mm=(tip_x, y_track, mast_z_top + 12.0),
                touch_sensor_size_m=(0.04, 0.05, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "pod_lid" and pt.moving:
                return "pod_clamshell_lid"
            if pt.name == "pod_arm_elevation_mast":
                return "pod_arm_mast"
            if pt.subsystem == "telescoping_arm" and pt.moving and pt.name != "pod_track_arm_carriage":
                return "pod_arm_swing_head"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=pad_top_z,
            pelvis_xy_cad_mm=(55.0, -36.0),
            bed_pad_size_cad_mm=(620.0, 340.0),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("pod_clamshell_lid", "pod_arm_mast"),
                ("pod_clamshell_lid", "pod_arm_swing_head"),
                ("pod_arm_mast", root_name),
            ],
            power_loss_retract_joints=[("arm_mast_z", +1), ("arm_yaw_hinge", -1)],
            intrusion_target_cad_mm=(80.0, -20.0, pad_top_z + 180.0),
            has_magnetic_breakaway=False,
        )

    if mid == "m03":
        h = float(p.deck_height_mm)
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(phases[0].end_pose))
        bx, by = float(p.arm_base_x_mm), float(p.arm_base_y_half_mm)
        ik_f, ik_r = builder._solve_pose_arms(p, pose.dof_values)
        wx_f, wy_f = float(ik_f["wrist_xy_mm"][0]), float(ik_f["wrist_xy_mm"][1])
        bc_z_f = float(ik_f["z_slide_mm"]) + 26.0 - 15.0 - 47.4
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="bench_arm_front",
                parent=root_name,
                pivot_cad_mm=(bx, -by, float(ik_f["z_slide_mm"])),
                role="effector",
                joints=[
                    {
                        "name": "front_arm_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [-0.12, 0.02],
                        # Upward spring return force (>2x arm gravity) retracts front 5-DOF arm UPWARD on power loss
                        "stiffness": 180.0,
                        "springref": 0.10,
                        "damping": 18.0,
                        "armature": 0.05,
                    }
                ],
                actuator={
                    "name": "front_arm_z_drive",
                    "joint": "front_arm_z",
                    "kind": "position",
                    "kp": 880.0,
                    "kv": 36.0,
                    "forcerange": [-130.0, 130.0],
                    "ctrlrange": [-0.12, 0.02],
                },
            ),
            BodySpecDef(
                name="bench_arm_front_breakaway",
                parent="bench_arm_front",
                pivot_cad_mm=(wx_f, wy_f, bc_z_f),
                role="breakaway",
                joints=[
                    {
                        "name": "front_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.14],
                        "stiffness": 24.0,
                        "springref": 0.0,
                        "damping": 7.0,
                        "armature": 0.01,
                    },
                    {
                        "name": "front_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-0.85, 0.85],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 0.8,
                        "armature": 0.005,
                    },
                ],
                breakaway_weld={
                    "name": "m03_front_magnetic_breakaway_weld",
                    "threshold_n": 12.0,
                    "body1": "bench_arm_front",
                    "body2": "bench_arm_front_breakaway",
                },
                force_sensor_site_cad_mm=(wx_f, wy_f, bc_z_f - 31.4),
                touch_sensor_size_m=(0.04, 0.05, 0.02),
            ),
            BodySpecDef(
                name="bench_arm_rear",
                parent=root_name,
                pivot_cad_mm=(bx, +by, float(ik_r["z_slide_mm"])),
                role="effector",
                joints=[
                    {
                        "name": "rear_arm_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [-0.12, 0.02],
                        "stiffness": 180.0,
                        "springref": 0.10,
                        "damping": 18.0,
                        "armature": 0.05,
                    }
                ],
                actuator={
                    "name": "rear_arm_z_drive",
                    "joint": "rear_arm_z",
                    "kind": "position",
                    "kp": 880.0,
                    "kv": 36.0,
                    "forcerange": [-130.0, 130.0],
                    "ctrlrange": [-0.12, 0.02],
                },
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name in (
                "arm_front_quickchange_magnetic_detent_ring",
                "arm_front_quickchange_lower_seat_collar",
                "arm_front_wipe_web_tool",
            ):
                return "bench_arm_front_breakaway"
            if pt.name.startswith("arm_front_") and pt.moving:
                return "bench_arm_front"
            if pt.name.startswith("arm_rear_") and pt.moving:
                return "bench_arm_rear"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 40.0,
            pelvis_xy_cad_mm=(75.0, 0.0),
            bed_pad_size_cad_mm=(float(p.pad_length_mm), float(p.pad_width_mm)),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("bench_arm_front", "bench_arm_rear"),
                ("bench_arm_front", root_name),
                ("bench_arm_rear", root_name),
                ("bench_arm_front_breakaway", "bench_arm_rear"),
            ],
            power_loss_retract_joints=[("front_arm_z", +1), ("rear_arm_z", +1)],
            intrusion_target_cad_mm=(wx_f, wy_f, bc_z_f - 95.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=12.0,
        )

    if mid == "m06":
        pose = MachinePose(phase="compile_deployed", t=0.0, dof_values=dict(phases[2].end_pose))
        z_tray = float(builder._tray_base_z(p, -float(p.leg_splay_x_deg), 1.0))
        wall = 8.0
        turret_x = float(p.shell_length_mm) / 2.0 - 44.0
        turret_y = float(p.shell_width_mm) / 2.0 - 38.0
        post_base_z = z_tray + wall + 0.4
        mast_z_top = post_base_z + 80.0 + 12.0 + float(p.arm_deploy_rise_mm)
        pad_top_z = z_tray + float(p.lower_shell_height_mm) - 12.0 + 11.0
        tip_x = turret_x - float(p.arm_link1_mm) - float(p.arm_link2_mm)
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="suitcase_lid",
                parent=root_name,
                pivot_cad_mm=(0.0, float(p.shell_width_mm) / 2.0 + 4.8, z_tray + float(p.lower_shell_height_mm) + 0.4),
                role="articulated",
                joints=[
                    {
                        "name": "clamshell_lid_hinge",
                        "type": "hinge",
                        "axis_cad": (-1.0, 0.0, 0.0),
                        "range": [-math.radians(float(p.lid_open_angle_deg)), 0.05],
                        "stiffness": 24.0,
                        "springref": 0.02,
                        "damping": 9.0,
                        "armature": 0.04,
                    }
                ],
            ),
            BodySpecDef(
                name="suitcase_arm_mast",
                parent=root_name,
                pivot_cad_mm=(turret_x, turret_y, post_base_z + 80.0),
                role="articulated",
                joints=[
                    {
                        "name": "arm_mast_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [-0.08, 0.02],
                        "stiffness": 150.0,
                        "springref": 0.10,
                        "damping": 8.0,
                        "armature": 0.02,
                    }
                ],
                actuator={
                    "name": "arm_mast_drive",
                    "joint": "arm_mast_z",
                    "kind": "position",
                    "kp": 440.0,
                    "kv": 20.0,
                    "forcerange": [-38.0, 38.0],
                    "ctrlrange": [-0.08, 0.02],
                },
            ),
            BodySpecDef(
                name="suitcase_arm_swing_head",
                parent="suitcase_arm_mast",
                pivot_cad_mm=(turret_x, turret_y, mast_z_top),
                role="effector",
                joints=[
                    {
                        "name": "arm_yaw_hinge",
                        "type": "hinge",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 1.15],
                        "stiffness": 5.5,
                        "springref": -0.16,
                        "damping": 1.0,
                        "armature": 0.015,
                    }
                ],
                actuator={
                    "name": "arm_yaw_drive",
                    "joint": "arm_yaw_hinge",
                    "kind": "position",
                    "kp": 34.0,
                    "kv": 5.5,
                    "forcerange": [-5.0, 5.0],
                    "ctrlrange": [0.0, 1.15],
                },
                force_sensor_site_cad_mm=(tip_x, turret_y, mast_z_top + 10.0),
                touch_sensor_size_m=(0.04, 0.05, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "suitcase_lid" and pt.moving:
                return "suitcase_lid"
            if pt.name == "assist_arm_telescoping_mast":
                return "suitcase_arm_mast"
            if pt.subsystem == "assist_arm" and pt.moving and pt.name != "assist_arm_corner_turret":
                return "suitcase_arm_swing_head"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=pad_top_z,
            pelvis_xy_cad_mm=(45.0, -34.0),
            bed_pad_size_cad_mm=(720.0, 320.0),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("suitcase_lid", "suitcase_arm_mast"),
                ("suitcase_lid", "suitcase_arm_swing_head"),
                ("suitcase_arm_mast", root_name),
            ],
            power_loss_retract_joints=[("arm_mast_z", +1), ("arm_yaw_hinge", -1)],
            intrusion_target_cad_mm=(60.0, -20.0, pad_top_z + 185.0),
            has_magnetic_breakaway=False,
        )

    if mid == "m07":
        h = float(p.deck_height_mm)
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(phases[0].end_pose))
        cx = float(phases[0].end_pose.get("carriage_x_mm", 0.0))
        work_y = -155.0
        rail_shaft_z = float(p.rail_height_mm) - 22.0
        mast_bot = (rail_shaft_z - 32.4) - 160.0
        bc_z = mast_bot - 18.2
        z_max_m = float(p.z_plunge_max_mm) * 0.001
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="shared_overhead_carriage",
                parent=root_name,
                pivot_cad_mm=(cx, work_y, rail_shaft_z - 25.2),
                role="articulated",
                joints=[
                    {
                        "name": "shared_carriage_x",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-0.14, 0.14],
                        "stiffness": 4.0,
                        "springref": 0.0,
                        "damping": 26.0,
                        "armature": 0.08,
                    }
                ],
                actuator={
                    "name": "carriage_x_drive",
                    "joint": "shared_carriage_x",
                    "kind": "position",
                    "kp": 300.0,
                    "kv": 42.0,
                    "forcerange": [-65.0, 65.0],
                    "ctrlrange": [-0.14, 0.14],
                },
            ),
            BodySpecDef(
                name="shared_z_mast",
                parent="shared_overhead_carriage",
                pivot_cad_mm=(cx, work_y, bc_z + 18.2),
                role="effector",
                joints=[
                    {
                        "name": "shared_mast_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, z_max_m],
                        # Upward spring return force (>2x gravity) retracts Z-mast UPWARD on power loss
                        "stiffness": 280.0,
                        "springref": -0.12,
                        "damping": 20.0,
                        "armature": 0.06,
                    }
                ],
                actuator={
                    "name": "mast_z_drive",
                    "joint": "shared_mast_z",
                    "kind": "position",
                    "kp": 1050.0,
                    "kv": 44.0,
                    "forcerange": [-150.0, 150.0],
                    "ctrlrange": [0.0, z_max_m],
                },
            ),
            BodySpecDef(
                name="shared_breakaway_toolhead",
                parent="shared_z_mast",
                pivot_cad_mm=(cx, work_y, bc_z),
                role="breakaway",
                joints=[
                    {
                        "name": "shared_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.14],
                        "stiffness": 25.0,
                        "springref": 0.0,
                        "damping": 8.0,
                        "armature": 0.01,
                    },
                    {
                        "name": "shared_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-0.85, 0.85],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 0.8,
                        "armature": 0.005,
                    },
                ],
                breakaway_weld={
                    "name": "m07_magnetic_breakaway_weld",
                    "threshold_n": 12.0,
                    "body1": "shared_z_mast",
                    "body2": "shared_breakaway_toolhead",
                },
                force_sensor_site_cad_mm=(cx, work_y, bc_z - 55.0),
                touch_sensor_size_m=(0.06, 0.08, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.name.startswith(("shared_carriage_", "shared_overhead_carriage", "shared_z_retract_")):
                return "shared_overhead_carriage"
            if pt.name in ("shared_z_plunge_mast", "shared_breakaway_upper_flange"):
                return "shared_z_mast"
            if pt.subsystem in ("shared_toolhead", "wipe_web_cassette") or pt.name.startswith("shared_breakaway_"):
                return "shared_breakaway_toolhead"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=h + 38.2,
            pelvis_xy_cad_mm=(cx, -155.0),
            bed_pad_size_cad_mm=(float(p.bay_pitch_mm) - 120.0, 420.0),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("shared_overhead_carriage", root_name),
                ("shared_z_mast", root_name),
                ("shared_z_mast", "shared_overhead_carriage"),
            ],
            power_loss_retract_joints=[("shared_mast_z", -1)],
            intrusion_target_cad_mm=(cx, work_y, bc_z - 125.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=12.0,
            phantom_yaw_deg=-90.0,
        )

    if mid == "m10":
        h = float(p.roller_bed_height_mm)
        pose = MachinePose(phase="compile_ready", t=0.0, dof_values=dict(phases[3].start_pose))
        px = float(phases[3].start_pose.get("pallet_x_mm", 370.0))
        work_y = -155.0
        rod_bot = float(p.arch_height_mm) - 134.0
        bc_z = rod_bot - 18.2
        z_max_m = float(p.head_plunge_max_mm) * 0.001
        pad_top_z = h - 1.0 + float(p.roller_diameter_mm) / 2.0 + 44.6
        bodies = [
            BodySpecDef(name=root_name, parent=None, pivot_cad_mm=(0.0, 0.0, 0.0), role="base"),
            BodySpecDef(
                name="indexed_cradle_pallet",
                parent=root_name,
                pivot_cad_mm=(px, 0.0, h + 30.0),
                role="bed",
                joints=[
                    {
                        "name": "pallet_transfer_x",
                        "type": "slide",
                        "axis_cad": (1.0, 0.0, 0.0),
                        "range": [-0.18, 0.18],
                        "stiffness": 18.0,
                        "springref": 0.0,
                        "damping": 36.0,
                        "armature": 0.12,
                    }
                ],
                actuator={
                    "name": "roller_bed_drive",
                    "joint": "pallet_transfer_x",
                    "kind": "position",
                    "kp": 340.0,
                    "kv": 48.0,
                    "forcerange": [-75.0, 75.0],
                    "ctrlrange": [-0.18, 0.18],
                },
            ),
            BodySpecDef(
                name="arch3_clean_mast",
                parent=root_name,
                pivot_cad_mm=(px, work_y, bc_z + 18.2),
                role="effector",
                joints=[
                    {
                        "name": "arch3_clean_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, -1.0),
                        "range": [0.0, z_max_m],
                        # Upward spring return force (>2x gravity) retracts Arch 3 head UPWARD on power loss
                        "stiffness": 280.0,
                        "springref": -0.12,
                        "damping": 20.0,
                        "armature": 0.05,
                    }
                ],
                actuator={
                    "name": "arch3_clean_drive",
                    "joint": "arch3_clean_z",
                    "kind": "position",
                    "kp": 1020.0,
                    "kv": 44.0,
                    "forcerange": [-145.0, 145.0],
                    "ctrlrange": [0.0, z_max_m],
                },
            ),
            BodySpecDef(
                name="arch3_breakaway_head",
                parent="arch3_clean_mast",
                pivot_cad_mm=(px, work_y, bc_z),
                role="breakaway",
                joints=[
                    {
                        "name": "arch3_breakaway_z",
                        "type": "slide",
                        "axis_cad": (0.0, 0.0, 1.0),
                        "range": [0.0, 0.14],
                        "stiffness": 25.0,
                        "springref": 0.0,
                        "damping": 8.0,
                        "armature": 0.01,
                    },
                    {
                        "name": "arch3_breakaway_tilt",
                        "type": "hinge",
                        "axis_cad": (0.0, 1.0, 0.0),
                        "range": [-0.85, 0.85],
                        "stiffness": 2.0,
                        "springref": 0.0,
                        "damping": 0.8,
                        "armature": 0.005,
                    },
                ],
                breakaway_weld={
                    "name": "m10_arch3_magnetic_breakaway_weld",
                    "threshold_n": 12.0,
                    "body1": "arch3_clean_mast",
                    "body2": "arch3_breakaway_head",
                },
                force_sensor_site_cad_mm=(px, work_y, bc_z - 55.0),
                touch_sensor_size_m=(0.06, 0.08, 0.02),
            ),
        ]

        def assign(pt: PartNode) -> str:
            if pt.subsystem == "cradle_pallet":
                return "indexed_cradle_pallet"
            if pt.name in ("arch3_clean_plunge_rod", "arch3_clean_breakaway_upper_flange"):
                return "arch3_clean_mast"
            if pt.name.startswith(("arch3_clean_", "arch3_wipe_", "arch3_washdry_")) and pt.moving:
                return "arch3_breakaway_head"
            return root_name

        return MachineKinematicPlan(
            machine_id=mid,
            compile_pose=pose,
            bed_top_z_cad_mm=pad_top_z,
            pelvis_xy_cad_mm=(px, -155.0),
            bed_pad_size_cad_mm=(760.0, 440.0),
            bodies=bodies,
            part_assign_fn=assign,
            exclude_pairs=[
                ("arch3_clean_mast", root_name),
                ("indexed_cradle_pallet", root_name),
            ],
            power_loss_retract_joints=[("arch3_clean_z", -1)],
            intrusion_target_cad_mm=(px, work_y, bc_z - 120.0),
            has_magnetic_breakaway=True,
            breakaway_threshold_n=12.0,
            phantom_yaw_deg=-90.0,
        )

    raise KeyError(f"No MuJoCo kinematic plan registered for machine {machine_id!r}")


def compile_machine_mjcf(
    machine_id: str,
    *,
    out_dir: Path | None = None,
    root: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    patch: dict[str, Any] | None = None,
    overwrite: bool = True,
) -> CompiledMachineAsset:
    """Compile a CadQuery machine assembly into a standalone MuJoCo 4.1.0 asset directory.

    Produces ``<asset_dir>/model.xml`` and ``<asset_dir>/meshes/*.obj`` with
    strictly separated visual (``group="2"``) and ``<= 64``-vertex convex
    collision hulls (``group="3"``) and exact BOM-matched inertial tensors.
    """
    base_root = root or project_root()
    mid = machine_id.strip().lower()
    builder = get_builder(mid)
    eff_patch = dict(patch or {})
    eff_patch["diaper_mode"] = diaper_mode
    params = builder.load_params(base_root, eff_patch)
    hw = load_hardware_reference(base_root)

    plan = _build_kinematic_plan(mid, params, builder)
    graph: AssemblyGraph = builder.build_assembly(params, plan.compile_pose)
    model_name = f"diaper_machine_{mid}"

    asset_dir = (
        Path(out_dir)
        if out_dir is not None
        else (base_root / "builds" / "mjcf" / f"{mid}_{diaper_mode}")
    )
    xml_path = asset_dir / "model.xml"
    if not overwrite and xml_path.is_file():
        raise FileExistsError(f"Compiled MJCF already exists at {xml_path} and overwrite=False")
    resolved_parent = asset_dir.resolve().parent
    resolved_parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(
        tempfile.mkdtemp(prefix=f".{asset_dir.name}.staging-", dir=str(resolved_parent))
    )
    try:
        return _compile_machine_mjcf_staged(
            mid=mid,
            diaper_mode=diaper_mode,
            model_name=model_name,
            plan=plan,
            graph=graph,
            hw=hw,
            asset_dir=asset_dir,
            xml_path=xml_path,
            staging_dir=staging_dir,
            overwrite=overwrite,
        )
    finally:
        shutil.rmtree(staging_dir, ignore_errors=True)


def _compile_machine_mjcf_staged(
    *,
    mid: str,
    diaper_mode: str,
    model_name: str,
    plan: MachineKinematicPlan,
    graph: AssemblyGraph,
    hw: dict[str, Any],
    asset_dir: Path,
    xml_path: Path,
    staging_dir: Path,
    overwrite: bool,
) -> CompiledMachineAsset:
    """Stage mesh/XML/manifest artifacts in ``staging_dir``, verify compilation, then publish atomically."""
    rev_id = f"rev_{os.getpid()}_{uuid.uuid4().hex[:10]}"
    meshes_dir = staging_dir / "meshes" / rev_id
    staging_xml_path = staging_dir / "model.xml"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    # Compute exact z_min across all physical parts so resting base sits at z = 0.000 m
    physical_parts = [pt for pt in graph.parts if pt.category != "keepout-reference"]
    zmin_cad_mm = min(aabb_of_shape(pt.world_shape())[2] for pt in physical_parts)
    cad_z_offset_m = float(zmin_cad_mm) * 0.001

    # Partition parts into body buckets
    body_parts: dict[str, list[PartNode]] = {bd.name: [] for bd in plan.bodies}
    for pt in physical_parts:
        target_body = plan.part_assign_fn(pt)
        if target_body not in body_parts:
            target_body = plan.bodies[0].name
        body_parts[target_body].append(pt)

    # Compute world origins (in canonical MuJoCo meters) for each body
    body_world_origin: dict[str, np.ndarray] = {}
    for bd in plan.bodies:
        if bd.parent is None:
            body_world_origin[bd.name] = np.zeros(3, dtype=np.float64)
        else:
            body_world_origin[bd.name] = cad_mm_to_mjcf_m(bd.pivot_cad_mm, cad_z_offset_m)

    # Create standalone reusable MjSpec (NO floor, skybox, lights, or root freejoint)
    spec = mujoco.MjSpec()
    spec.modelname = model_name
    spec.compiler.degree = False
    spec.meshdir = f"meshes/{rev_id}"
    spec.modelfiledir = str(staging_dir.resolve()) + "/"
    spec.compiler.autolimits = True

    root_cls = spec.add_default(model_name, spec.default)
    root_cls.joint.damping = [1.0, 0.0, 0.0]
    root_cls.joint.armature = 0.01
    root_cls.joint.frictionloss = 0.05

    vis_cls = spec.add_default("visual", root_cls)
    vis_cls.geom.group = 2
    vis_cls.geom.type = mujoco.mjtGeom.mjGEOM_MESH
    vis_cls.geom.contype = 0
    vis_cls.geom.conaffinity = 0
    vis_cls.geom.density = 0.0
    vis_cls.geom.mass = 0.0

    col_cls = spec.add_default("collision", root_cls)
    col_cls.geom.group = 3
    col_cls.geom.type = mujoco.mjtGeom.mjGEOM_MESH
    col_cls.geom.contype = 1
    col_cls.geom.conaffinity = 1
    col_cls.geom.condim = 4
    col_cls.geom.friction = [0.65, 0.015, 0.003]
    col_cls.geom.solref = [0.006, 1.0]
    col_cls.geom.solimp = [0.95, 0.99, 0.001, 0.5, 2.0]
    col_cls.geom.rgba = list(COLLISION_ROLE_RGBA["base"])

    # Material registry keyed by (material_name, quantized_rgb)
    mat_cache: dict[tuple[str, tuple[int, int, int]], str] = {}

    def get_material_name(material: str, rgb: tuple[float, float, float]) -> str:
        qrgb = (int(round(rgb[0] * 100)), int(round(rgb[1] * 100)), int(round(rgb[2] * 100)))
        key = (material, qrgb)
        if key in mat_cache:
            return mat_cache[key]
        mname = _sanitize_name(f"mat_{material}_{qrgb[0]}_{qrgb[1]}_{qrgb[2]}")
        metallic, roughness, _, _ = MATERIAL_PBR.get(material, (0.1, 0.5, [0.55, 0.01, 0.002], 4))
        mat = spec.add_material(name=mname)
        mat.rgba = [float(rgb[0]), float(rgb[1]), float(rgb[2]), 1.0]
        mat.metallic = float(metallic)
        mat.roughness = float(roughness)
        mat_cache[key] = mname
        return mname

    # Create MjSpec body hierarchy in topological order
    mj_bodies: dict[str, Any] = {}
    for bd in plan.bodies:
        if bd.parent is None:
            b = spec.worldbody.add_body(name=bd.name)
            b.childclass = model_name
            b.pos = [0.0, 0.0, 0.0]
            b.quat = [1.0, 0.0, 0.0, 0.0]
        else:
            parent_b = mj_bodies[bd.parent]
            rel_pos = body_world_origin[bd.name] - body_world_origin[bd.parent]
            b = parent_b.add_body(name=bd.name)
            b.pos = [float(rel_pos[0]), float(rel_pos[1]), float(rel_pos[2])]
            b.quat = [1.0, 0.0, 0.0, 0.0]
            # Exclude internal bearing/pin/rail-guide overlap strictly between direct parent-child
            # articulated links (static root bodies merge into worldbody in MuJoCo so direct child
            # bearing blocks otherwise collide with their stationary rail/pin hulls; floor, phantom,
            # diaper, and obstacle contacts remain 100% active and unmasked).
            ex = spec.add_exclude(name=_sanitize_name(f"jnt_ex_{bd.parent}_{bd.name}"))
            ex.bodyname1 = bd.parent
            ex.bodyname2 = bd.name
        mj_bodies[bd.name] = b

        # Add joints on this body
        for jdef in bd.joints:
            j = b.add_joint(name=jdef["name"])
            j.type = (
                mujoco.mjtJoint.mjJNT_SLIDE
                if jdef["type"] == "slide"
                else mujoco.mjtJoint.mjJNT_HINGE
            )
            axis_mj = cad_vec_to_mjcf(jdef["axis_cad"])
            j.axis = [float(axis_mj[0]), float(axis_mj[1]), float(axis_mj[2])]
            if "range" in jdef:
                j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
                j.range = [float(jdef["range"][0]), float(jdef["range"][1])]
            j.stiffness = [float(jdef.get("stiffness", 0.0)), 0.0, 0.0]
            j.springref = float(jdef.get("springref", 0.0))
            j.damping = [float(jdef.get("damping", 1.0)), 0.0, 0.0]
            j.armature = float(jdef.get("armature", 0.01))
            if "frictionloss" in jdef:
                j.frictionloss = float(jdef["frictionloss"])
            j.solref_limit = list(jdef.get("solref_limit", [0.005, 1.0]))

    # Populate visual meshes (grouped per body+material), <=64-vertex collision hulls, and exact inertias
    bom_total_mass_kg = 0.0
    visual_geom_count = 0
    collision_geom_count = 0
    max_col_verts = 0
    raw_col_mesh_verts: dict[str, int] = {}

    for bd in plan.bodies:
        b = mj_bodies[bd.name]
        b_orig = body_world_origin[bd.name]
        parts_here = body_parts[bd.name]

        vis_groups: dict[str, list[trimesh.Trimesh]] = {}
        inertial_inputs: list[tuple[trimesh.Trimesh, float]] = []
        col_entries: list[tuple[str, trimesh.Trimesh, float, str]] = []

        for pt in parts_here:
            vol_mm3 = float(pt.shape.Volume()) if (not pt.shape.isNull() and pt.shape.isValid()) else 0.0
            part_mass_kg = (
                float(pt.mass_override_kg)
                if pt.mass_override_kg is not None
                else (vol_mm3 * 1e-9) * material_density_kg_m3(pt.material, hw)
            )
            part_mass_kg = max(part_mass_kg, 1e-4)
            bom_total_mass_kg += part_mass_kg

            world_mesh = _tessellate_part_mjcf(pt, cad_z_offset_m)
            local_mesh = world_mesh.copy()
            local_mesh.apply_translation(-b_orig)
            inertial_inputs.append((world_mesh, part_mass_kg))

            mat_name = get_material_name(pt.material, pt.color)
            vis_groups.setdefault(mat_name, []).append(local_mesh)

            # Decompose into <=64-vertex convex hulls in local frame
            part_hulls = decompose_part_collision_hulls(local_mesh, pt.name)
            if not part_hulls:
                continue
            hull_vols = [max(abs(float(h_m.volume)), 1e-12) for h_m in part_hulls]
            tot_hv = sum(hull_vols)
            for h_idx, h_mesh in enumerate(part_hulls):
                frac = hull_vols[h_idx] / tot_hv
                h_mass = max(part_mass_kg * frac, 1e-5)
                cname = _sanitize_name(f"{pt.name}_c{h_idx}" if len(part_hulls) > 1 else f"{pt.name}_col")
                col_entries.append((cname, h_mesh, h_mass, pt.material))

        # Write grouped visual meshes (group="2", mass="0", density="0", inertia="shell")
        for g_idx, (mat_name, mlist) in enumerate(sorted(vis_groups.items())):
            combined_vis = trimesh.util.concatenate(mlist) if len(mlist) > 1 else mlist[0]
            v_mesh_name = _sanitize_name(f"{bd.name}_vis_{g_idx}_{mat_name}")
            v_file = f"{v_mesh_name}.obj"
            _write_obj_mesh(combined_vis, meshes_dir / v_file)
            m_asset = spec.add_mesh(name=v_mesh_name, file=v_file)
            m_asset.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
            g = b.add_geom(vis_cls, name=f"{v_mesh_name}_geom")
            g.meshname = v_mesh_name
            g.material = mat_name
            visual_geom_count += 1

        # Write collision hulls (group="3", <= 64 vertices, volume-proportional mass, visible semi-transparent rgba)
        role_rgba = list(COLLISION_ROLE_RGBA.get(bd.role, COLLISION_ROLE_RGBA["articulated"]))
        for c_idx, (cname, h_mesh, h_mass, mat_key) in enumerate(col_entries):
            n_verts = len(h_mesh.vertices)
            assert n_verts <= MAX_HULL_VERTICES, f"{cname} exceeded {MAX_HULL_VERTICES} verts ({n_verts})"
            max_col_verts = max(max_col_verts, n_verts)
            c_mesh_name = _sanitize_name(f"{bd.name}_{cname}_{c_idx}_h")
            c_file = f"{c_mesh_name}.obj"
            _write_obj_mesh(h_mesh, meshes_dir / c_file)
            m_asset = spec.add_mesh(name=c_mesh_name, file=c_file)
            m_asset.maxhullvert = MAX_HULL_VERTICES
            raw_col_mesh_verts[c_mesh_name] = n_verts

            _, _, fric, condim = MATERIAL_PBR.get(mat_key, (0.1, 0.5, [0.65, 0.015, 0.003], 4))
            # Subtle per-part hue tint so multi-hull inspection views distinguish adjacent slabs clearly
            tint = ((c_idx % 5) - 2) * 0.04
            rgba = [
                min(0.98, max(0.08, role_rgba[0] + tint)),
                min(0.98, max(0.08, role_rgba[1] - 0.5 * tint)),
                min(0.98, max(0.08, role_rgba[2] + 0.5 * tint)),
                role_rgba[3],
            ]
            g = b.add_geom(col_cls, name=f"{c_mesh_name}_col")
            g.meshname = c_mesh_name
            g.mass = float(h_mass)
            g.condim = int(condim)
            g.friction = list(fric)
            g.rgba = rgba
            if bd.role == "bladder":
                # Compliant soft silicone bladder contact parameters
                g.solref = [0.016, 1.0]
                g.solimp = [0.88, 0.96, 0.003, 0.5, 2.0]
            elif bd.name in ("wrap_wing_front", "wrap_wing_rear"):
                # Molded soft elastomer cradle wrap-wing contact compliance
                g.solref = [0.022, 1.0]
                g.solimp = [0.85, 0.95, 0.004, 0.5, 2.0]
            elif bd.name in ("thigh_tilt_bolster", "mechanical_thigh_bolster") and mat_key == "pu_foam":
                # Compliant closed-cell PU-foam under-thigh bolster contact parameters
                g.solref = [0.018, 1.0]
                g.solimp = [0.88, 0.96, 0.003, 0.5, 2.0]
            elif bd.role in ("breakaway", "effector"):
                # Compliant elastomer-shrouded effector / breakaway bumper contact parameters
                g.solref = [0.014, 1.0]
                g.solimp = [0.88, 0.96, 0.003, 0.5, 2.0]
            collision_geom_count += 1

        # Set exact composite BOM inertial properties on body
        com_loc, quat_i, body_mass, diag_i = _compute_composite_inertial(inertial_inputs, b_orig)
        b.mass = float(body_mass)
        b.ipos = [float(com_loc[0]), float(com_loc[1]), float(com_loc[2])]
        b.iquat = [float(quat_i[0]), float(quat_i[1]), float(quat_i[2]), float(quat_i[3])]
        b.inertia = [float(diag_i[0]), float(diag_i[1]), float(diag_i[2])]

        # Optional per-effector force/touch sensor site in group="4"
        if bd.force_sensor_site_cad_mm is not None:
            s_world = cad_mm_to_mjcf_m(bd.force_sensor_site_cad_mm, cad_z_offset_m)
            s_loc = s_world - b_orig
            s_name = f"{bd.name}_contact_site"
            site = b.add_site(name=s_name)
            site.type = mujoco.mjtGeom.mjGEOM_BOX
            sz = bd.touch_sensor_size_m or (0.04, 0.04, 0.015)
            site.pos = [float(s_loc[0]), float(s_loc[1]), float(s_loc[2])]
            site.size = [float(sz[0]), float(sz[1]), float(sz[2])]
            site.group = 4
            site.rgba = [0.95, 0.25, 0.25, 0.35]

            f_sens = spec.add_sensor(name=f"{bd.name}_force_sensor")
            f_sens.type = mujoco.mjtSensor.mjSENS_FORCE
            f_sens.objtype = mujoco.mjtObj.mjOBJ_SITE
            f_sens.objname = s_name

            t_sens = spec.add_sensor(name=f"{bd.name}_touch_sensor")
            t_sens.type = mujoco.mjtSensor.mjSENS_TOUCH
            t_sens.objtype = mujoco.mjtObj.mjOBJ_SITE
            t_sens.objname = s_name

    # Bed center affordance site in group="4"
    pelvis_world_m = cad_mm_to_mjcf_m(
        (plan.pelvis_xy_cad_mm[0], plan.pelvis_xy_cad_mm[1], plan.bed_top_z_cad_mm),
        cad_z_offset_m,
    )
    bed_site = mj_bodies[plan.bodies[0].name].add_site(name=f"{mid}_pelvis_service_site")
    bed_site.type = mujoco.mjtGeom.mjGEOM_BOX
    bed_site.pos = [float(pelvis_world_m[0]), float(pelvis_world_m[1]), float(pelvis_world_m[2]) + 0.005]
    bed_site.size = [0.06, 0.06, 0.005]
    bed_site.group = 4
    bed_site.rgba = [0.15, 0.80, 0.85, 0.32]

    # Spatial tendons (gas-strut counterbalances on M05/M09, continuum tendons on M09, parallel cables on M12)
    for tdef in plan.tendons:
        ten = spec.add_tendon(name=tdef["name"])
        ten.stiffness = [float(tdef.get("stiffness", 100.0)), 0.0, 0.0]
        ten.damping = [float(tdef.get("damping", 5.0)), 0.0, 0.0]
        if "springlength" in tdef:
            sl = float(tdef["springlength"])
            ten.springlength = [sl, sl]
        ten.width = float(tdef.get("width", 0.005))
        ten.rgba = list(tdef.get("rgba", [0.22, 0.56, 0.84, 0.85]))
        for bname, sname, pos_cad in tdef["sites"]:
            s_world = cad_mm_to_mjcf_m(pos_cad, cad_z_offset_m)
            s_loc = s_world - body_world_origin[bname]
            site = mj_bodies[bname].add_site(name=sname)
            site.type = mujoco.mjtGeom.mjGEOM_SPHERE
            site.pos = [float(s_loc[0]), float(s_loc[1]), float(s_loc[2])]
            site.size = [0.008, 0.008, 0.008]
            site.group = 4
            site.rgba = [0.95, 0.65, 0.15, 0.40]
            ten.wrap_site(sname)

    # Actuators
    active_actuator_names: list[str] = []
    for bd in plan.bodies:
        if bd.actuator is None:
            continue
        adef = bd.actuator
        act = spec.add_actuator(
            name=adef["name"],
            target=adef["joint"],
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        if adef.get("kind", "position") == "position":
            act.set_to_position(kp=float(adef["kp"]), kv=float(adef.get("kv", 0.0)))
        else:
            act.set_to_motor()
        if "forcerange" in adef:
            act.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
            act.forcerange = [float(adef["forcerange"][0]), float(adef["forcerange"][1])]
        if "ctrlrange" in adef:
            act.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
            act.ctrlrange = [float(adef["ctrlrange"][0]), float(adef["ctrlrange"][1])]
        active_actuator_names.append(adef["name"])

    # Magnetic breakaway equality welds (zero preload at compile pose)
    breakaway_welds: list[dict[str, Any]] = []
    for bd in plan.bodies:
        if bd.breakaway_weld is None:
            continue
        bw = bd.breakaway_weld
        eq = spec.add_equality(
            name=bw["name"],
            type=mujoco.mjtEq.mjEQ_WELD,
            objtype=mujoco.mjtObj.mjOBJ_BODY,
            name1=bw["body1"],
            name2=bw["body2"],
        )
        rel_p = body_world_origin[bw["body2"]] - body_world_origin[bw["body1"]]
        eq.data[0:3] = [0.0, 0.0, 0.0]
        eq.data[3:6] = [float(rel_p[0]), float(rel_p[1]), float(rel_p[2])]
        eq.data[6:10] = [1.0, 0.0, 0.0, 0.0]
        eq.data[10] = 1.0
        eq.solref = [0.010, 1.0]
        eq.solimp = [0.92, 0.98, 0.002, 0.5, 2.0]
        breakaway_welds.append(
            {
                "name": bw["name"],
                "threshold_n": float(bw["threshold_n"]),
                "body1": bw["body1"],
                "body2": bw["body2"],
            }
        )

    # Kinematic joint equalities (e.g. M08 4-bar pedal-to-bolster transmission)
    for jeq in plan.joint_equalities:
        eq = spec.add_equality(
            name=jeq["name"],
            type=mujoco.mjtEq.mjEQ_JOINT,
            objtype=mujoco.mjtObj.mjOBJ_JOINT,
            name1=jeq["joint1"],
            name2=jeq["joint2"],
        )
        poly = jeq["polycoef"]
        eq.data[0:5] = [float(v) for v in poly]
        eq.solref = list(jeq.get("solref", [0.015, 1.0]))

    # Machine-internal sliding contact exclusions ONLY (never excludes phantom/diaper/obstacle!)
    for idx, (b1, b2) in enumerate(plan.exclude_pairs):
        if b1 in mj_bodies and b2 in mj_bodies:
            ex = spec.add_exclude(name=f"{mid}_internal_ex_{idx}")
            ex.bodyname1 = b1
            ex.bodyname2 = b2

    # Subtree CoM sensor for audit/diagnostics
    com_sens = spec.add_sensor(name=f"{model_name}_subtree_com")
    com_sens.type = mujoco.mjtSensor.mjSENS_SUBTREECOM
    com_sens.objtype = mujoco.mjtObj.mjOBJ_BODY
    com_sens.objname = plan.bodies[0].name

    # Embed honest simulation-only provenance metadata into <custom> text block
    bed_top_z_m = float(plan.bed_top_z_cad_mm) * 0.001 - cad_z_offset_m
    pelvis_pos_m = (float(pelvis_world_m[0]), float(pelvis_world_m[1]), bed_top_z_m)
    bed_pad_size_m = (float(plan.bed_pad_size_cad_mm[1]) * 0.001, float(plan.bed_pad_size_cad_mm[0]) * 0.001)
    intr_cad = plan.intrusion_target_cad_mm or (plan.pelvis_xy_cad_mm[0], plan.pelvis_xy_cad_mm[1], plan.bed_top_z_cad_mm + 120.0)
    intr_m_arr = cad_mm_to_mjcf_m(intr_cad, cad_z_offset_m)
    intrusion_target_m = (float(intr_m_arr[0]), float(intr_m_arr[1]), float(intr_m_arr[2]))

    meta_payload = {
        "machine_id": mid,
        "diaper_mode": diaper_mode,
        "status_boundary": dict(STATUS_BOUNDARY),
        "cad_z_offset_m": round(cad_z_offset_m, 6),
        "bed_top_z_m": round(bed_top_z_m, 6),
        "pelvis_pos_m": [round(v, 6) for v in pelvis_pos_m],
        "bed_pad_size_m": [round(v, 6) for v in bed_pad_size_m],
        "intrusion_target_m": [round(v, 6) for v in intrusion_target_m],
        "breakaway_welds": breakaway_welds,
        "power_loss_retract_joints": [[jn, sgn] for jn, sgn in plan.power_loss_retract_joints],
        "bladder_pressure_cap_kpa": plan.bladder_pressure_cap_kpa,
        "phantom_yaw_deg": float(plan.phantom_yaw_deg),
    }
    spec.add_text(name="diaper_machine_meta", data=json.dumps(meta_payload, separators=(",", ":")))

    # Write pure reusable model.xml into staging dir and verify clean compilation + zero maxhullvert truncation
    xml_text = spec.to_xml()
    staging_xml_path.write_text(xml_text, encoding="utf-8")

    # Verify clean MuJoCo compilation inside isolated staging dir BEFORE publishing to asset_dir
    compiled_model = mujoco.MjModel.from_xml_path(str(staging_xml_path))
    compiled_total_mass_kg = float(np.sum(compiled_model.body_mass[1:]))

    truncated_meshes: list[str] = []
    for m_idx in range(int(compiled_model.nmesh)):
        mname = mujoco.mj_id2name(compiled_model, int(mujoco.mjtObj.mjOBJ_MESH), m_idx) or ""
        if mname in raw_col_mesh_verts:
            c_verts = int(compiled_model.mesh_vertnum[m_idx])
            if c_verts > MAX_HULL_VERTICES or c_verts != raw_col_mesh_verts[mname]:
                # Note: MuJoCo may drop collinear hull vertices cleanly, only flag if raw > 64 or compiled > 64
                if raw_col_mesh_verts[mname] > MAX_HULL_VERTICES or c_verts > MAX_HULL_VERTICES:
                    truncated_meshes.append(mname)

    moving_bodies = [bd.name for bd in plan.bodies if bd.parent is not None]
    asset = CompiledMachineAsset(
        machine_id=mid,
        diaper_mode=diaper_mode,
        model_name=model_name,
        asset_dir=asset_dir,
        xml_path=xml_path,
        root_body_name=plan.bodies[0].name,
        cad_z_offset_m=round(cad_z_offset_m, 6),
        bed_top_z_m=round(bed_top_z_m, 6),
        pelvis_pos_m=pelvis_pos_m,
        bed_pad_size_m=bed_pad_size_m,
        intrusion_target_m=intrusion_target_m,
        bom_total_mass_kg=round(bom_total_mass_kg, 4),
        compiled_total_mass_kg=round(compiled_total_mass_kg, 4),
        visual_geom_count=visual_geom_count,
        collision_geom_count=collision_geom_count,
        max_collision_hull_verts=max_col_verts,
        truncated_collision_meshes=truncated_meshes,
        moving_body_names=moving_bodies,
        active_actuator_names=active_actuator_names,
        breakaway_welds=breakaway_welds,
        power_loss_retract_joints=list(plan.power_loss_retract_joints),
        has_spatial_tendons=bool(plan.tendons),
        bladder_pressure_cap_kpa=plan.bladder_pressure_cap_kpa,
        phantom_yaw_deg=float(plan.phantom_yaw_deg),
        metadata=meta_payload,
    )

    staging_manifest_path = staging_dir / "compile_manifest.json"
    manifest_data = {
        **meta_payload,
        "xml_path": str(xml_path.name),
        "bom_total_mass_kg": asset.bom_total_mass_kg,
        "compiled_total_mass_kg": asset.compiled_total_mass_kg,
        "visual_geom_count": asset.visual_geom_count,
        "collision_geom_count": asset.collision_geom_count,
        "max_collision_hull_verts": asset.max_collision_hull_verts,
        "truncated_collision_meshes": asset.truncated_collision_meshes,
        "moving_body_names": asset.moving_body_names,
        "active_actuator_names": asset.active_actuator_names,
        "has_spatial_tendons": asset.has_spatial_tendons,
        "xml_sha256": hashlib.sha256(xml_text.encode("utf-8")).hexdigest()[:16],
    }
    staging_manifest_path.write_text(json.dumps(manifest_data, indent=2) + "\n", encoding="utf-8")

    # Atomically publish immutable mesh snapshot + swap model.xml/manifest under thread+process lock
    with _asset_dir_publish_lock(asset_dir):
        if not overwrite and xml_path.is_file():
            raise FileExistsError(f"Compiled MJCF already exists at {xml_path} and overwrite=False")
        asset_dir.mkdir(parents=True, exist_ok=True)
        final_meshes_root = asset_dir / "meshes"
        final_meshes_root.mkdir(parents=True, exist_ok=True)
        os.replace(meshes_dir, final_meshes_root / rev_id)
        # Stamp publish time (not staging creation time) so concurrent readers get the full grace window
        os.utime(final_meshes_root / rev_id, None)
        os.replace(staging_xml_path, xml_path)
        os.replace(staging_manifest_path, asset_dir / "compile_manifest.json")
        if overwrite:
            # Remove any legacy flat loose .obj files directly under meshes/
            for old_obj in final_meshes_root.glob("*.obj"):
                try:
                    old_obj.unlink()
                except FileNotFoundError:
                    pass
            # Prune old immutable revision snapshots outside the active reader grace window
            cutoff_ts = time.time() - _STALE_REV_GRACE_S
            for child in final_meshes_root.iterdir():
                if child.name == rev_id or not child.is_dir() or not child.name.startswith("rev_"):
                    continue
                try:
                    if child.stat().st_mtime < cutoff_ts:
                        shutil.rmtree(child, ignore_errors=True)
                except FileNotFoundError:
                    pass

    return asset


def verify_motors_off_static_settle(
    asset: CompiledMachineAsset,
    *,
    duration_s: float = 0.6,
    timestep: float = 0.002,
) -> dict[str, Any]:
    """Attach a compiled standalone machine onto a flat floor (fixed base + motors_off)
    and verify finite, jitter-free passive static settling."""
    scene_spec = mujoco.MjSpec()
    scene_spec.modelname = f"{asset.model_name}_motors_off_settle"
    scene_spec.option.timestep = float(timestep)
    scene_spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    scene_spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    scene_spec.option.impratio = 10.0

    floor = scene_spec.worldbody.add_geom(name="floor")
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = [5.0, 5.0, 0.05]
    floor.contype = 1
    floor.conaffinity = 7
    floor.rgba = [0.82, 0.85, 0.88, 1.0]

    child = mujoco.MjSpec.from_file(str(asset.xml_path))
    frame = scene_spec.worldbody.add_frame(name="machine_mount", pos=[0.0, 0.0, 0.0])
    scene_spec.attach(child, frame=frame, prefix="asset_")

    model = scene_spec.compile()
    # True motors_off: zero all actuator gains and biases so ONLY passive springs/gravity/dampers act
    if model.nu > 0:
        model.actuator_gainprm[:, :] = 0.0
        model.actuator_biasprm[:, :] = 0.0

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    n_steps = max(1, int(round(duration_s / float(model.opt.timestep))))
    nan_free = True
    max_qvel = 0.0
    for _ in range(n_steps):
        mujoco.mj_step(model, data)
        if not (
            np.all(np.isfinite(data.qpos))
            and np.all(np.isfinite(data.qvel))
            and np.all(np.isfinite(data.qacc))
        ):
            nan_free = False
            break
        if model.nv > 0:
            max_qvel = max(max_qvel, float(np.max(np.abs(data.qvel))))

    final_qvel = float(np.max(np.abs(data.qvel))) if (model.nv > 0 and nan_free) else 0.0
    passed = bool(nan_free and final_qvel < 0.35 and max_qvel < 15.0)
    return {
        "machine_id": asset.machine_id,
        "status": "pass" if passed else "fail",
        "nan_free": nan_free,
        "duration_s": duration_s,
        "n_steps": n_steps,
        "nq": int(model.nq),
        "nv": int(model.nv),
        "nu": int(model.nu),
        "max_qvel": round(max_qvel, 4),
        "final_qvel": round(final_qvel, 4),
        "mass_match_err_pct": round(
            100.0 * abs(asset.compiled_total_mass_kg - asset.bom_total_mass_kg) / max(asset.bom_total_mass_kg, 1e-6),
            4,
        ),
    }


def compile_all_machines_mjcf(
    *,
    out_root: Path | None = None,
    root: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    machine_ids: list[str] | None = None,
) -> dict[str, tuple[CompiledMachineAsset, dict[str, Any]]]:
    """Compile and static-settle verify all 14 machines (or a requested subset)."""
    base_root = root or project_root()
    mids = machine_ids if machine_ids is not None else list_machine_ids()
    out: dict[str, tuple[CompiledMachineAsset, dict[str, Any]]] = {}
    for mid in mids:
        mdir = (Path(out_root) / f"{mid}_{diaper_mode}") if out_root is not None else None
        asset = compile_machine_mjcf(mid, out_dir=mdir, root=base_root, diaper_mode=diaper_mode)
        settle = verify_motors_off_static_settle(asset)
        out[mid] = (asset, settle)
    return out
