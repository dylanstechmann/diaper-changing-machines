"""AABB-pruned cached B-Rep collision, clearance, and keep-out zone checker.

Caches world-transformed Open CASCADE shapes and exact AABBs by
``(part.name, loc_key)`` plus pairwise intersection/distance evaluations so
multi-pose trajectories over 40-100+ part assemblies stay fast without losing
exact B-Rep accuracy.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

from .params import AssemblyGraph, ContactRule, KeepOutZone, PartNode, location_key


def aabb_of_shape(shape: cq.Shape) -> tuple[float, float, float, float, float, float]:
    """Compute exact analytical B-Rep AABB ignoring any cached OCCT triangulation padding."""
    box = Bnd_Box()
    BRepBndLib.Add_s(shape.wrapped, box, False)
    if not box.IsVoid():
        xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
        return (
            float(xmin),
            float(ymin),
            float(zmin),
            float(xmax),
            float(ymax),
            float(zmax),
        )
    bb = shape.BoundingBox()
    return (
        float(bb.xmin),
        float(bb.ymin),
        float(bb.zmin),
        float(bb.xmax),
        float(bb.ymax),
        float(bb.zmax),
    )


def bounds_dict(aabb: tuple[float, float, float, float, float, float]) -> dict[str, list[float]]:
    xmin, ymin, zmin, xmax, ymax, zmax = aabb
    return {
        "min_mm": [round(xmin, 4), round(ymin, 4), round(zmin, 4)],
        "max_mm": [round(xmax, 4), round(ymax, 4), round(zmax, 4)],
        "size_mm": [round(xmax - xmin, 4), round(ymax - ymin, 4), round(zmax - zmin, 4)],
    }


def aabb_min_distance(
    b1: tuple[float, float, float, float, float, float],
    b2: tuple[float, float, float, float, float, float],
) -> float:
    """Exact Euclidean lower bound on minimum distance between two AABBs."""
    dx = max(0.0, b1[0] - b2[3], b2[0] - b1[3])
    dy = max(0.0, b1[1] - b2[4], b2[1] - b1[4])
    dz = max(0.0, b1[2] - b2[5], b2[2] - b1[5])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


@dataclass
class ShapeCache:
    """Caches world-transformed B-Rep shapes, AABBs, solid metrics, and pair checks.

    Keys include ``id(shape)`` (while pinning a strong reference to ``shape`` in
    the cache entry so Python cannot recycle the object ID) so dynamic parts
    whose geometry changes at a constant location never produce stale cache hits.
    """

    world_shapes: dict[
        tuple[str, int, tuple[float, ...]],
        tuple[cq.Shape, cq.Shape, tuple[float, float, float, float, float, float]],
    ] = field(default_factory=dict)
    solid_metrics: dict[str, dict[str, Any]] = field(default_factory=dict)
    pair_results: dict[
        tuple[str, int, tuple[float, ...], str, int, tuple[float, ...]],
        tuple[float, float | None],
    ] = field(default_factory=dict)
    shape_hits: int = 0
    shape_misses: int = 0
    pair_hits: int = 0
    pair_brep_evals: int = 0
    pair_aabb_pruned: int = 0

    def get_world(
        self, part: PartNode
    ) -> tuple[cq.Shape, tuple[float, float, float, float, float, float], tuple[float, ...], int]:
        lk = part.loc_key()
        sid = id(part.shape)
        key = (part.name, sid, lk)
        cached = self.world_shapes.get(key)
        if cached is not None:
            self.shape_hits += 1
            return cached[1], cached[2], lk, sid
        self.shape_misses += 1
        ws = part.world_shape()
        bb = aabb_of_shape(ws)
        self.world_shapes[key] = (part.shape, ws, bb)
        return ws, bb, lk, sid

    def get_keepout_world(
        self, zone: KeepOutZone
    ) -> tuple[cq.Shape, tuple[float, float, float, float, float, float], tuple[float, ...], int]:
        lk = location_key(zone.location)
        sid = id(zone.shape)
        key = (f"__keepout__{zone.name}", sid, lk)
        cached = self.world_shapes.get(key)
        if cached is not None:
            self.shape_hits += 1
            return cached[1], cached[2], lk, sid
        self.shape_misses += 1
        ws = zone.world_shape()
        bb = aabb_of_shape(ws)
        self.world_shapes[key] = (zone.shape, ws, bb)
        return ws, bb, lk, sid

    def get_local_metric(self, part: PartNode) -> dict[str, Any]:
        cache_key = f"{part.name}@{id(part.shape)}"
        cached = self.solid_metrics.get(cache_key)
        if cached is not None:
            return dict(cached)
        local_bb = aabb_of_shape(part.shape)
        valid = (not part.shape.isNull()) and bool(part.shape.isValid())
        solids = len(part.shape.Solids()) if valid else 0
        vol = float(part.shape.Volume()) if valid and solids >= 1 else 0.0
        metric = {
            "name": part.name,
            "subsystem": part.subsystem,
            "category": part.category,
            "material": part.material,
            "moving": part.moving,
            "printable": part.printable,
            "description": part.description,
            "local_bounds": bounds_dict(local_bb),
            "volume_mm3": round(vol, 4),
            "valid": valid,
            "solid_count": solids,
        }
        self.solid_metrics[cache_key] = metric
        return dict(metric)

    def eval_pair(
        self,
        name_a: str,
        sid_a: int,
        lk_a: tuple[float, ...],
        shape_a: cq.Shape,
        name_b: str,
        sid_b: int,
        lk_b: tuple[float, ...],
        shape_b: cq.Shape,
        *,
        need_distance: bool,
    ) -> tuple[float, float | None]:
        if (name_a, sid_a, lk_a) <= (name_b, sid_b, lk_b):
            pkey = (name_a, sid_a, lk_a, name_b, sid_b, lk_b)
        else:
            pkey = (name_b, sid_b, lk_b, name_a, sid_a, lk_a)

        cached = self.pair_results.get(pkey)
        if cached is not None and (not need_distance or cached[1] is not None):
            self.pair_hits += 1
            return cached

        self.pair_brep_evals += 1
        overlap = float(shape_a.intersect(shape_b).Volume())
        dist: float | None = None
        if need_distance:
            dist = 0.0 if overlap > 1e-6 else float(shape_a.distance(shape_b))
        elif cached is not None:
            dist = cached[1]
        self.pair_results[pkey] = (overlap, dist)
        return overlap, dist

    def stats(self) -> dict[str, int]:
        return {
            "shape_hits": self.shape_hits,
            "shape_misses": self.shape_misses,
            "pair_hits": self.pair_hits,
            "pair_brep_evals": self.pair_brep_evals,
            "pair_aabb_pruned": self.pair_aabb_pruned,
        }


def validate_assembly_pose(
    graph: AssemblyGraph,
    *,
    min_clearance_mm: float = 2.0,
    overlap_tolerance_mm3: float = 1e-2,
    cache: ShapeCache | None = None,
    check_static_static_overlap: bool = True,
    brute_force: bool = False,
) -> dict[str, Any]:
    """Validate solid integrity, exact pairwise interferences/clearances, and keep-out zones."""
    sc = cache if cache is not None else ShapeCache()
    failures: list[dict[str, Any]] = []
    part_metrics: list[dict[str, Any]] = []
    world_items: list[
        tuple[PartNode, cq.Shape, tuple[float, float, float, float, float, float], tuple[float, ...], int]
    ] = []

    seen_names: set[str] = set()
    for part in graph.parts:
        if part.name in seen_names:
            failures.append({"check": "duplicate_part_name", "part": part.name})
        seen_names.add(part.name)

        metric = sc.get_local_metric(part)
        ws, bb, lk, sid = sc.get_world(part)
        metric["world_bounds"] = bounds_dict(bb)
        part_metrics.append(metric)
        world_items.append((part, ws, bb, lk, sid))

        if not metric["valid"] or metric["solid_count"] != 1 or metric["volume_mm3"] <= 0.0:
            failures.append(
                {
                    "check": "solid_validity",
                    "part": part.name,
                    "pose": graph.pose.phase,
                    "t": graph.pose.t,
                    "measurement": metric,
                }
            )

    contacts: dict[tuple[str, str], ContactRule] = graph.contact_map()
    min_moving_clearance = float("inf")
    pruned_moving_candidates: list[tuple[float, int, int]] = []
    checked_pairs = 0
    pruned_pairs = 0

    n = len(world_items)
    for i in range(n):
        pa, sa, bba, lka, sida = world_items[i]
        if pa.category == "keepout-reference":
            continue
        for j in range(i + 1, n):
            pb, sb, bbb, lkb, sidb = world_items[j]
            if pb.category == "keepout-reference":
                continue

            any_moving = pa.moving or pb.moving
            if not any_moving and not check_static_static_overlap:
                continue

            pair_key = (pa.name, pb.name) if pa.name <= pb.name else (pb.name, pa.name)
            rule = contacts.get(pair_key)

            if rule is not None:
                if rule.kind == "mating":
                    req_clear = 0.0
                    need_dist = False
                    ov_tol = max(overlap_tolerance_mm3, rule.max_overlap_mm3)
                else:
                    req_clear = rule.min_clearance_mm
                    need_dist = True
                    ov_tol = max(overlap_tolerance_mm3, rule.max_overlap_mm3)
            else:
                ov_tol = overlap_tolerance_mm3
                if any_moving:
                    req_clear = min_clearance_mm
                    need_dist = True
                else:
                    req_clear = 0.0
                    need_dist = False

            bb_dist = aabb_min_distance(bba, bbb)
            if not brute_force:
                if need_dist:
                    if bb_dist >= req_clear + 1e-4:
                        pruned_pairs += 1
                        sc.pair_aabb_pruned += 1
                        if any_moving and rule is None and bb_dist < min_moving_clearance:
                            pruned_moving_candidates.append((bb_dist, i, j))
                        continue
                else:
                    if bb_dist > 1e-4:
                        pruned_pairs += 1
                        sc.pair_aabb_pruned += 1
                        continue

            checked_pairs += 1
            overlap, dist = sc.eval_pair(pa.name, sida, lka, sa, pb.name, sidb, lkb, sb, need_distance=need_dist)

            if any_moving and rule is None and dist is not None and dist < min_moving_clearance:
                min_moving_clearance = dist

            if overlap > ov_tol:
                failures.append(
                    {
                        "check": "solid_interference",
                        "pose": graph.pose.phase,
                        "t": round(graph.pose.t, 4),
                        "parts": [pa.name, pb.name],
                        "overlap_mm3": round(overlap, 5),
                        "tolerance_mm3": ov_tol,
                        "rule": rule.kind if rule else "forbidden",
                    }
                )
            elif need_dist and dist is not None and dist + 1e-4 < req_clear:
                failures.append(
                    {
                        "check": "sliding_clearance" if rule else "motion_clearance",
                        "pose": graph.pose.phase,
                        "t": round(graph.pose.t, 4),
                        "parts": [pa.name, pb.name],
                        "overlap_mm3": round(overlap, 5),
                        "clearance_mm": round(dist, 5),
                        "required_mm": req_clear,
                    }
                )

    # Exact refinement pass so min_moving_clearance_mm matches brute_force exactly with minimal evals
    if pruned_moving_candidates:
        pruned_moving_candidates.sort(key=lambda item: item[0])
        for bb_dist, i, j in pruned_moving_candidates:
            if bb_dist >= min_moving_clearance - 1e-6:
                break
            pa, sa, _, lka, sida = world_items[i]
            pb, sb, _, lkb, sidb = world_items[j]
            checked_pairs += 1
            _, dist = sc.eval_pair(pa.name, sida, lka, sa, pb.name, sidb, lkb, sb, need_distance=True)
            if dist is not None and dist < min_moving_clearance:
                min_moving_clearance = dist

    # Occupant keep-out exclusion checks (zero exemptions allowed for head/torso zones)
    keepout_clearances: list[dict[str, Any]] = []
    for zone in graph.keepout_zones:
        zs, zbb, zlk, zsid = sc.get_keepout_world(zone)
        exempt = set() if zone.zone_type in ("head", "torso") else set(zone.exempt_parts)
        worst_dist = float("inf")
        worst_part: str | None = None
        pruned_zone_candidates: list[tuple[float, int]] = []

        for p_idx, (part, ws, pbb, plk, psid) in enumerate(world_items):
            if part.name in exempt or part.category == "keepout-reference":
                continue
            # Head/torso keep-out applies to ALL rigid machine parts (moving and static)
            # Limb/sensor/operator keep-out checks moving parts and any non-exempt structure
            if zone.zone_type not in ("head", "torso") and not part.moving:
                continue

            bb_dist = aabb_min_distance(pbb, zbb)
            if not brute_force and bb_dist >= zone.min_clearance_mm + 1e-4:
                pruned_pairs += 1
                sc.pair_aabb_pruned += 1
                if bb_dist < worst_dist:
                    pruned_zone_candidates.append((bb_dist, p_idx))
                continue

            checked_pairs += 1
            overlap, dist = sc.eval_pair(
                part.name,
                psid,
                plk,
                ws,
                f"__keepout__{zone.name}",
                zsid,
                zlk,
                zs,
                need_distance=True,
            )
            eff_dist = 0.0 if overlap > 1e-4 else (dist if dist is not None else 0.0)
            if eff_dist < worst_dist:
                worst_dist = eff_dist
                worst_part = part.name

            if overlap > 1e-3 or eff_dist + 1e-4 < zone.min_clearance_mm:
                failures.append(
                    {
                        "check": "keepout_violation",
                        "pose": graph.pose.phase,
                        "t": round(graph.pose.t, 4),
                        "zone": zone.name,
                        "zone_type": zone.zone_type,
                        "part": part.name,
                        "overlap_mm3": round(overlap, 5),
                        "clearance_mm": round(eff_dist, 5),
                        "required_mm": zone.min_clearance_mm,
                    }
                )

        # Exact refinement pass so keepout min_clearance_mm and nearest_part match brute_force exactly
        if pruned_zone_candidates:
            pruned_zone_candidates.sort(key=lambda item: item[0])
            for bb_dist, p_idx in pruned_zone_candidates:
                if bb_dist >= worst_dist - 1e-6:
                    break
                part, ws, _, plk, psid = world_items[p_idx]
                checked_pairs += 1
                overlap, dist = sc.eval_pair(
                    part.name,
                    psid,
                    plk,
                    ws,
                    f"__keepout__{zone.name}",
                    zsid,
                    zlk,
                    zs,
                    need_distance=True,
                )
                eff_dist = 0.0 if overlap > 1e-4 else (dist if dist is not None else 0.0)
                if eff_dist < worst_dist:
                    worst_dist = eff_dist
                    worst_part = part.name

        keepout_clearances.append(
            {
                "zone": zone.name,
                "zone_type": zone.zone_type,
                "min_clearance_mm": round(worst_dist, 4) if math.isfinite(worst_dist) else None,
                "nearest_part": worst_part,
                "required_mm": zone.min_clearance_mm,
            }
        )

    return {
        "status": "pass" if not failures else "fail",
        "pose": graph.pose.phase,
        "t": round(graph.pose.t, 4),
        "dof_values": dict(graph.pose.dof_values),
        "part_count": len(graph.parts),
        "failures": failures,
        "parts": part_metrics,
        "min_moving_clearance_mm": round(min_moving_clearance, 4) if math.isfinite(min_moving_clearance) else None,
        "keepout_clearances": keepout_clearances,
        "checked_pairs": checked_pairs,
        "pruned_pairs": pruned_pairs,
    }


def check_assembly_connectivity(
    graph: AssemblyGraph,
    *,
    max_gap_mm: float = 2.5,
    floor_clip_tol_mm: float = 0.5,
) -> dict[str, Any]:
    """Verify physical connectivity (single connected component within ``max_gap_mm``)
    and zero floor clipping (``zmin >= -floor_clip_tol_mm``) across all rigid parts."""
    items: list[tuple[PartNode, cq.Shape, tuple[float, float, float, float, float, float]]] = []
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        ws = part.world_shape()
        items.append((part, ws, aabb_of_shape(ws)))

    n = len(items)
    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    floor_clips: list[dict[str, Any]] = []
    for part, _, bb in items:
        if bb[2] < -floor_clip_tol_mm:
            floor_clips.append({"part": part.name, "zmin_mm": round(bb[2], 4)})

    # Pass 1: Union-Find strictly on candidate pairs whose AABBs are within max_gap_mm.
    # Sorting by AABB distance ascending and skipping already-connected pairs yields the
    # exact same connected components while avoiding redundant OCCT BRepExtrema evaluations.
    candidates: list[tuple[float, int, int]] = []
    for i in range(n):
        bba = items[i][2]
        for j in range(i + 1, n):
            bbd = aabb_min_distance(bba, items[j][2])
            if bbd <= max_gap_mm:
                candidates.append((bbd, i, j))
    candidates.sort(key=lambda item: item[0])

    has_neighbor = [False] * n
    for _, i, j in candidates:
        if find(i) == find(j) and has_neighbor[i] and has_neighbor[j]:
            continue
        d = float(items[i][1].distance(items[j][1]))
        if d <= max_gap_mm:
            union(i, j)
            has_neighbor[i] = True
            has_neighbor[j] = True

    comp_map: dict[int, list[str]] = {}
    for i, (part, _, _) in enumerate(items):
        comp_map.setdefault(find(i), []).append(part.name)
    components = [sorted(names) for names in comp_map.values()]
    components.sort(key=len, reverse=True)

    # Pass 2: Compute exact nearest-neighbor diagnostics ONLY for truly isolated parts
    # in multi-part assemblies (a 1-part assembly has 1 connected component and no neighbors).
    isolated: list[dict[str, Any]] = []
    if n > 1:
        for i in range(n):
            if has_neighbor[i]:
                continue
            pa, sa, bba = items[i]
            other_pairs = sorted(
                (aabb_min_distance(bba, items[j][2]), j)
                for j in range(n)
                if j != i
            )
            best_d = float("inf")
            best_nb: str | None = None
            for bbd, j in other_pairs:
                if bbd >= best_d:
                    break
                d = float(sa.distance(items[j][1]))
                if d < best_d:
                    best_d = d
                    best_nb = items[j][0].name
            isolated.append(
                {"part": pa.name, "nearest_gap_mm": round(best_d, 4), "nearest_part": best_nb}
            )
    isolated.sort(key=lambda rec: rec["part"])

    return {
        "status": "pass" if (len(components) <= 1 and not floor_clips) else "fail",
        "max_gap_mm": max_gap_mm,
        "component_count": len(components),
        "component_sizes": [len(c) for c in components],
        "disconnected_components": components[1:],
        "isolated_parts": isolated,
        "floor_clips": floor_clips,
    }
