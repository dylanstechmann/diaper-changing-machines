"""Exploded subassembly CAD drawings and fail-closed bench-prototype fabrication pack exporter.

Supports all 10 residential bench-prototype packages (7 Tier A home champions:
``M11`` Under-Bed Shuttle, ``M12`` Soft-Pneumatic + 5-Bar Parallel, ``M14``
Zero-Electronics Cradle, ``M05`` WallMount FoldAway, ``M02`` Portable ChangePod,
``M08`` Zero-Electronics Mechanical Table, ``M06`` Portable Carry-On
TravelSuitcase; plus 3 Tier B residential architectures: ``M13`` Counterbalanced
2-DOF Orbital C-Arm, ``M01`` Full Normalized 3-DOF Gantry, and ``M03`` RoboNanny
Dual 5-DOF Bench):
- Partitions each machine's ``AssemblyGraph`` cleanly into 6 canonical functional
  subassemblies (``G1``..``G6``) with 100% part coverage and zero duplicates.
- Renders exploded isometric/front/side and per-subassembly orthographic SVG+PNG drawings.
- Exports a fail-closed fabrication pack (STEP, multi-layer R2010 DXF, PrusaSlicer-
  verified STL, CSV cut/fastener schedules, and SHA-256 ``pack_manifest.json``).

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``).
"""

from __future__ import annotations

import csv
import hashlib
import json
import shutil
import tempfile
from collections.abc import Callable
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None  # type: ignore[assignment]

import cadquery as cq
import ezdxf

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.schemas import BENCH_PACK_MACHINES
from diaper_machines.bench_pack import M11_SUBASSEMBLY_GROUPS, build_m11_bench_pack
from diaper_machines.bench_pack_m01 import M01_SUBASSEMBLY_GROUPS, build_m01_bench_pack
from diaper_machines.bench_pack_m02 import M02_SUBASSEMBLY_GROUPS, build_m02_bench_pack
from diaper_machines.bench_pack_m03 import M03_SUBASSEMBLY_GROUPS, build_m03_bench_pack
from diaper_machines.bench_pack_m05 import M05_SUBASSEMBLY_GROUPS, build_m05_bench_pack
from diaper_machines.bench_pack_m06 import M06_SUBASSEMBLY_GROUPS, build_m06_bench_pack
from diaper_machines.bench_pack_m08 import M08_SUBASSEMBLY_GROUPS, build_m08_bench_pack
from diaper_machines.bench_pack_m12 import M12_SUBASSEMBLY_GROUPS, build_m12_bench_pack
from diaper_machines.bench_pack_m13 import M13_SUBASSEMBLY_GROUPS, build_m13_bench_pack
from diaper_machines.bench_pack_m14 import M14_SUBASSEMBLY_GROUPS, build_m14_bench_pack
from diaper_machines.core.collisions import aabb_of_shape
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
    load_hardware_reference,
    make_location,
    material_density_kg_m3,
    project_root,
)
from diaper_machines.core.pipeline import inspect_machine


def classify_m11_part_group(part: PartNode) -> str:
    """Assign every M11 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith(("cass_a_", "cass_b_", "cass_c_")):
        return "G6"
    if name.startswith("under_mag_") or name == "lower_bay_sealed_waste_pail":
        return "G3"
    if sub == "chassis":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub in ("underbed_elevator", "passive_safety") or name.startswith("elev_"):
        return "G4"
    if sub == "underbed_shuttle":
        return "G5"
    raise ValueError(f"Unclassified M11 part {name!r} (subsystem={sub!r})")


def classify_m14_part_group(part: PartNode) -> str:
    """Assign every M14 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith("cradle_chute_"):
        return "G4"
    if name == "sealed_waste_slideout_drawer" or name.startswith(("waste_drawer_", "drawer_interlock_")):
        return "G5"
    if sub == "tabletop_chassis":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub == "diaper_magazine_and_cradle" or name.startswith("fixture_grip_handle_"):
        return "G3"
    if sub in ("wipe_web_cassette", "foot_treadle"):
        return "G6"
    raise ValueError(f"Unclassified M14 part {name!r} (subsystem={sub!r})")


def classify_m05_part_group(part: PartNode) -> str:
    """Assign every M05 PartNode deterministically to exactly one subassembly group G1..G6."""
    sub = part.subsystem
    if sub in ("wall_cabinet", "passive_safety"):
        return "G1"
    if sub == "murphy_hinge":
        return "G2"
    if sub == "murphy_table":
        return "G3"
    if sub == "mechanisms":
        return "G4"
    if sub == "diaper_magazine_and_cradle":
        return "G5"
    if sub in ("assist_arm", "wipe_web_cassette"):
        return "G6"
    raise ValueError(f"Unclassified M05 part {part.name!r} (subsystem={sub!r})")


def classify_m02_part_group(part: PartNode) -> str:
    """Assign every M02 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name == "pod_lid_hinge_shaft" or name.startswith(("pod_hinge_knuckle_", "pod_lid_locking_stay_")):
        return "G3"
    if name.startswith("pod_head_leaf_slide_riser_"):
        return "G2"
    if name in (
        "pod_rear_traverse_rail",
        "pod_track_nema17_motor",
        "pod_track_drive_pulley",
        "pod_track_arm_carriage",
        "pod_arm_elevation_mast",
    ) or name.startswith("pod_track_end_mount_"):
        return "G5"
    if sub == "pod_shell":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub == "pod_lid":
        return "G4"
    if sub == "telescoping_arm":
        return "G6"
    raise ValueError(f"Unclassified M02 part {name!r} (subsystem={sub!r})")


def classify_m08_part_group(part: PartNode) -> str:
    """Assign every M08 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name == "conveyor_pawl_torsion_spring" or sub == "conveyor_ratchet":
        return "G3"
    if sub == "table_frame":
        return "G1"
    if sub == "conveyor_bed":
        return "G2"
    if sub == "mechanisms":
        return "G4"
    if sub in ("diaper_magazine_and_cradle", "wipe_web_cassette"):
        return "G5"
    if sub in ("peel_and_waste_bagger", "passive_safety"):
        return "G6"
    raise ValueError(f"Unclassified M08 part {name!r} (subsystem={sub!r})")


def classify_m06_part_group(part: PartNode) -> str:
    """Assign every M06 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith("leg_outrigger_"):
        return "G3"
    if sub == "suitcase_shell":
        return "G1"
    if sub == "telescoping_legs":
        return "G2"
    if sub == "bed_and_bolsters":
        return "G4"
    if sub == "suitcase_lid":
        return "G5"
    if sub == "assist_arm":
        return "G6"
    raise ValueError(f"Unclassified M06 part {name!r} (subsystem={sub!r})")


def classify_m12_part_group(part: PartNode) -> str:
    """Assign every M12 PartNode deterministically to exactly one subassembly group G1..G6."""
    sub = part.subsystem
    if sub == "chassis":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub == "pneumatic_bladders":
        return "G3"
    if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
        return "G4"
    if sub in ("parallel_drive_base", "parallel_frame"):
        return "G5"
    if sub in ("passive_safety", "ultra_light_head"):
        return "G6"
    raise ValueError(f"Unclassified M12 part {part.name!r} (subsystem={sub!r})")


def classify_m13_part_group(part: PartNode) -> str:
    """Assign every M13 PartNode deterministically to exactly one subassembly group G1..G6."""
    sub = part.subsystem
    if sub == "chassis":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
        return "G3"
    if sub == "carm_pedestal":
        return "G4"
    if sub == "carm_orbital":
        return "G5"
    if sub in ("carm_radial_head", "passive_safety", "wipe_web_cassette"):
        return "G6"
    raise ValueError(f"Unclassified M13 part {part.name!r} (subsystem={sub!r})")


def classify_m01_part_group(part: PartNode) -> str:
    """Assign every M01 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith("side_mag_"):
        return "G3"
    if name.startswith("tool_breakaway_"):
        return "G6"
    if sub == "cabinet_base":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
        return "G3"
    if sub == "gantry_frame":
        return "G4"
    if sub in ("gantry_bridge", "gantry_carriage", "gantry_z_mast", "passive_safety"):
        return "G5"
    if sub in ("toolhead", "wipe_web_cassette", "wash_dry_manifold"):
        return "G6"
    raise ValueError(f"Unclassified M01 part {name!r} (subsystem={sub!r})")


def classify_m03_part_group(part: PartNode) -> str:
    """Assign every M03 PartNode deterministically to exactly one subassembly group G1..G6."""
    name = part.name
    sub = part.subsystem
    if name.startswith("arm_front_") or sub == "bench_arm_front":
        return "G5"
    if name.startswith("arm_rear_") or sub == "bench_arm_rear":
        return "G6"
    if sub == "bench_cabinet":
        return "G1"
    if sub == "bed_and_bolsters":
        return "G2"
    if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
        return "G3"
    if sub in ("overhead_arch", "tool_dock"):
        return "G4"
    raise ValueError(f"Unclassified M03 part {name!r} (subsystem={sub!r})")


def _partition_subassemblies(
    graph: AssemblyGraph,
    groups_spec: tuple[dict[str, Any], ...],
    classifier: Callable[[PartNode], str],
    code: str,
) -> dict[str, list[PartNode]]:
    grouped: dict[str, list[PartNode]] = {g["group_id"]: [] for g in groups_spec}
    seen: set[str] = set()
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        if part.name in seen:
            raise ValueError(f"Duplicate {code} part name {part.name!r}")
        seen.add(part.name)
        gid = classifier(part)
        grouped[gid].append(part)
    total_assigned = sum(len(v) for v in grouped.values())
    expected = sum(1 for pt in graph.parts if pt.category != "keepout-reference")
    if total_assigned != expected:
        raise ValueError(f"{code} partition mismatch: assigned {total_assigned} != expected {expected}")
    for gid, plist in grouped.items():
        if not plist:
            raise ValueError(f"Empty {code} subassembly group {gid}")
    return grouped


def _build_exploded_graph(
    graph: AssemblyGraph,
    groups_spec: tuple[dict[str, Any], ...],
    classifier: Callable[[PartNode], str],
    *,
    scale: float = 1.0,
) -> AssemblyGraph:
    spec_by_id = {g["group_id"]: g for g in groups_spec}
    exploded_parts: list[PartNode] = []
    for part in graph.parts:
        if part.category == "keepout-reference":
            continue
        gid = classifier(part)
        gspec = spec_by_id[gid]
        dx, dy, dz = (float(v) * scale for v in gspec["explode_offset_mm"])
        fan = gspec.get("per_cassette_x_fan_mm", {})
        if fan:
            for pref, fx in fan.items():
                if part.name.startswith(f"{pref}_"):
                    dx += float(fx) * scale
                    break
        token_fan = gspec.get("per_token_offset_mm", {})
        if token_fan:
            for token, vec in token_fan.items():
                if token in part.name:
                    dx += float(vec[0]) * scale
                    dy += float(vec[1]) * scale
                    dz += float(vec[2]) * scale
                    break
        new_loc = compose_locations(make_location((dx, dy, dz)), part.location)
        exploded_parts.append(
            PartNode(
                name=part.name,
                shape=part.shape,
                location=new_loc,
                category=part.category,
                material=part.material,
                description=part.description,
                moving=part.moving,
                color=part.color,
                subsystem=part.subsystem,
                printable=part.printable,
                dxf_profile_2d=part.dxf_profile_2d,
                dxf_cutouts_2d=part.dxf_cutouts_2d,
                dxf_holes_2d=part.dxf_holes_2d,
                dxf_name=part.dxf_name,
                mass_override_kg=part.mass_override_kg,
            )
        )
    return AssemblyGraph(
        machine_id=graph.machine_id,
        diaper_mode=graph.diaper_mode,
        parts=exploded_parts,
        intentional_contacts=[],
        keepout_zones=[],
        pose=graph.pose,
        metadata={**graph.metadata, "exploded": True, "explode_scale": scale},
    )


def partition_m11_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M11 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M11_SUBASSEMBLY_GROUPS, classify_m11_part_group, "M11")


def build_exploded_m11_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M11 AssemblyGraph separating G1..G6 and fanning Cassettes A/B/C."""
    return _build_exploded_graph(graph, M11_SUBASSEMBLY_GROUPS, classify_m11_part_group, scale=scale)


def partition_m14_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M14 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M14_SUBASSEMBLY_GROUPS, classify_m14_part_group, "M14")


def build_exploded_m14_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M14 AssemblyGraph separating G1..G6 cleanly along X, Y, and Z."""
    return _build_exploded_graph(graph, M14_SUBASSEMBLY_GROUPS, classify_m14_part_group, scale=scale)


def partition_m05_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M05 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M05_SUBASSEMBLY_GROUPS, classify_m05_part_group, "M05")


def build_exploded_m05_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M05 AssemblyGraph separating G1..G6 and fanning L/R gas struts."""
    return _build_exploded_graph(graph, M05_SUBASSEMBLY_GROUPS, classify_m05_part_group, scale=scale)


def partition_m02_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M02 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M02_SUBASSEMBLY_GROUPS, classify_m02_part_group, "M02")


def build_exploded_m02_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M02 AssemblyGraph separating G1..G6 and fanning the head leaf."""
    return _build_exploded_graph(graph, M02_SUBASSEMBLY_GROUPS, classify_m02_part_group, scale=scale)


def partition_m08_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M08 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M08_SUBASSEMBLY_GROUPS, classify_m08_part_group, "M08")


def build_exploded_m08_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M08 AssemblyGraph separating G1..G6 and fanning G5 supply/wipe modules."""
    return _build_exploded_graph(graph, M08_SUBASSEMBLY_GROUPS, classify_m08_part_group, scale=scale)


def partition_m06_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M06 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M06_SUBASSEMBLY_GROUPS, classify_m06_part_group, "M06")


def build_exploded_m06_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M06 AssemblyGraph separating G1..G6 and fanning outriggers & wings."""
    return _build_exploded_graph(graph, M06_SUBASSEMBLY_GROUPS, classify_m06_part_group, scale=scale)


def partition_m12_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M12 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M12_SUBASSEMBLY_GROUPS, classify_m12_part_group, "M12")


def build_exploded_m12_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M12 AssemblyGraph separating G1..G6 cleanly across X, Y, and Z."""
    return _build_exploded_graph(graph, M12_SUBASSEMBLY_GROUPS, classify_m12_part_group, scale=scale)


def partition_m13_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M13 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M13_SUBASSEMBLY_GROUPS, classify_m13_part_group, "M13")


def build_exploded_m13_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M13 AssemblyGraph separating G1..G6 cleanly across X, Y, and Z."""
    return _build_exploded_graph(graph, M13_SUBASSEMBLY_GROUPS, classify_m13_part_group, scale=scale)


def partition_m01_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M01 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M01_SUBASSEMBLY_GROUPS, classify_m01_part_group, "M01")


def build_exploded_m01_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M01 AssemblyGraph separating G1..G6 cleanly across X, Y, and Z."""
    return _build_exploded_graph(graph, M01_SUBASSEMBLY_GROUPS, classify_m01_part_group, scale=scale)


def partition_m03_subassemblies(graph: AssemblyGraph) -> dict[str, list[PartNode]]:
    """Partition all M03 parts across G1..G6 and assert 100% coverage with zero duplicates."""
    return _partition_subassemblies(graph, M03_SUBASSEMBLY_GROUPS, classify_m03_part_group, "M03")


def build_exploded_m03_graph(graph: AssemblyGraph, *, scale: float = 1.0) -> AssemblyGraph:
    """Return a non-mutated exploded M03 AssemblyGraph separating G1..G6 cleanly across X, Y, and Z."""
    return _build_exploded_graph(graph, M03_SUBASSEMBLY_GROUPS, classify_m03_part_group, scale=scale)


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
    for entity in msp:
        lname = str(entity.dxf.layer)
        layer_counts[lname] = layer_counts.get(lname, 0) + 1
    if layer_counts.get("OUTER_PROFILE", 0) < 1:
        raise ValueError(f"DXF {dxf_path.name} missing OUTER_PROFILE entity")
    return {"units": int(doc.header.get("$INSUNITS", 0)), "layer_entity_counts": layer_counts}


def _assert_safe_output_dir(target: Path, repo_base: Path) -> None:
    """Refuse destructive operations against filesystem root, $HOME, repo root, ancestors, .git, or non-builds repo paths."""
    resolved = target.resolve()
    base_res = repo_base.resolve()
    home_res = Path.home().resolve()
    if resolved == resolved.parent:
        raise ValueError(f"Refusing to write fabrication pack into filesystem root: {resolved}")
    if resolved == home_res or resolved in home_res.parents:
        raise ValueError(f"Refusing to delete $HOME or ancestor as fabrication pack output: {resolved}")
    if resolved == base_res or resolved in base_res.parents:
        raise ValueError(f"Refusing to delete protected directory as fabrication pack output: {resolved}")
    if ".git" in resolved.parts or (resolved / ".git").exists():
        raise ValueError(f"Refusing to write fabrication pack into git metadata or repository root: {resolved}")
    if resolved.exists() and not resolved.is_dir():
        raise ValueError(f"Refusing to overwrite non-directory file as fabrication pack output: {resolved}")
    if resolved.is_relative_to(base_res):
        builds_dir = base_res / "builds"
        if resolved == builds_dir or not resolved.is_relative_to(builds_dir):
            raise ValueError(
                f"In-repo fabrication pack outputs must target a subdirectory under {builds_dir}, got {resolved}"
            )


@contextmanager
def _pack_publish_lock(target: Path):
    """Serialize concurrent atomic publish swaps targeting the same fabrication pack directory."""
    target.parent.mkdir(parents=True, exist_ok=True)
    lock_path = target.parent / f".{target.name}.lock"
    with lock_path.open("a+", encoding="utf-8") as lock_fh:
        if fcntl is not None:
            fcntl.flock(lock_fh.fileno(), fcntl.LOCK_EX)
        try:
            yield
        finally:
            if fcntl is not None:
                fcntl.flock(lock_fh.fileno(), fcntl.LOCK_UN)


def _export_bench_fabrication_pack(
    *,
    machine_id: str,
    code: str,
    title_label: str,
    subtitle_extra: str,
    groups_spec: tuple[dict[str, Any], ...],
    classifier: Callable[[PartNode], str],
    bench_pack_builder: Callable[[Path], dict[str, Any]],
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
    include_nested_sheets: bool = True,
    pose_selector: Callable[[list[Any]], MachinePose] | None = None,
) -> dict[str, Any]:
    """Fail-closed fabrication & exploded drawing pack exporter shared across bench-prototype machines."""
    base = (root or project_root()).resolve()
    target = (out_dir or (base / "builds" / f"{machine_id}_bench_pack")).resolve()
    _assert_safe_output_dir(target, base)

    # 1. Fail-closed CAD geometric & trajectory validation gate BEFORE writing fabrication files
    builder, params, validation_report = inspect_machine(machine_id, root=base, patch={"diaper_mode": diaper_mode})
    if validation_report["status"] != "pass":
        raise RuntimeError(f"Fail-closed gate blocked {code} fabrication pack: {validation_report['failures']}")

    phases = builder.motion_cycle(params)
    nom_pose = (
        pose_selector(phases)
        if pose_selector is not None
        else MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose))
    )
    nom_graph = builder.build_assembly(params, nom_pose)
    grouped = _partition_subassemblies(nom_graph, groups_spec, classifier, code)
    exploded_graph = _build_exploded_graph(nom_graph, groups_spec, classifier, scale=1.0)
    hw_ref = load_hardware_reference(base)
    bench_pack_data = bench_pack_builder(base)

    # Stage into a sibling temporary directory so any mid-run error or PrusaSlicer failure
    # leaves no partial fabrication directory behind and never corrupts an existing output.
    target.parent.mkdir(parents=True, exist_ok=True)
    stage_dir = Path(tempfile.mkdtemp(prefix=f".{target.name}_staging_", dir=target.parent))
    try:
        drawings_dir = stage_dir / "drawings"
        step_dir = stage_dir / "step"
        dxf_dir = stage_dir / "dxf"
        stl_dir = stage_dir / "stl"
        bom_dir = stage_dir / "bom"
        for d in (drawings_dir, step_dir, dxf_dir, stl_dir, bom_dir):
            d.mkdir(parents=True, exist_ok=True)

        # 2. Exploded assembly & per-subassembly engineering drawings (SVG + PNG)
        drawing_files: list[dict[str, Any]] = []
        exploded_compound = exploded_graph.to_compound()
        total_solids = sum(len(v) for v in grouped.values())
        for view_name in ("isometric", "front", "side"):
            svg_p = drawings_dir / f"{machine_id}_exploded_{view_name}.svg"
            png_p = render_orthographic_view(
                exploded_compound,
                ORTHO_VIEWS[view_name],
                svg_p,
                title=f"{title_label} — Exploded {view_name.title()} View (G1-G6)",
                subtitle=f"SIMULATION ONLY (physical_operation_authorized=false, manufacturing_release=false) | {total_solids} B-Rep Solids | {subtitle_extra}",
            )
            drawing_files.append(
                {
                    "name": f"{machine_id}_exploded_{view_name}",
                    "svg": svg_p.relative_to(stage_dir).as_posix(),
                    "png": png_p.relative_to(stage_dir).as_posix(),
                    "sha256_png": _sha256_file(png_p),
                }
            )

        sub_group_meta = {g["group_id"]: g for g in groups_spec}
        subassembly_summaries: list[dict[str, Any]] = []

        # 3. Export full assembly STEP + 6 subassembly STEPs (+ optional subassembly isometric drawings)
        full_step = step_dir / f"{machine_id}_full_assembly.step"
        nom_graph.to_cq_assembly().export(str(full_step))
        step_files: list[dict[str, Any]] = [
            {"group_id": "FULL", "path": full_step.relative_to(stage_dir).as_posix(), "sha256": _sha256_file(full_step)}
        ]

        for gid, plist in grouped.items():
            gspec = sub_group_meta[gid]
            sub_graph = AssemblyGraph(
                machine_id=machine_id,
                diaper_mode=diaper_mode,
                parts=plist,
                pose=nom_graph.pose,
            )
            sub_step = step_dir / f"{machine_id}_{gid}_subassembly.step"
            sub_graph.to_cq_assembly().export(str(sub_step))
            step_files.append({"group_id": gid, "path": sub_step.relative_to(stage_dir).as_posix(), "sha256": _sha256_file(sub_step)})

            sub_png_rel: str | None = None
            if render_subassembly_views:
                sub_svg = drawings_dir / f"{machine_id}_{gid}_isometric.svg"
                sub_png = render_orthographic_view(
                    sub_graph.to_compound(),
                    ORTHO_VIEWS["isometric"],
                    sub_svg,
                    title=f"{code} Subassembly {gid}: {gspec['title']}",
                    subtitle=f"{len(plist)} B-Rep solids | SIMULATION ONLY — NOT FOR MANUFACTURING RELEASE",
                )
                sub_png_rel = sub_png.relative_to(stage_dir).as_posix()
                drawing_files.append(
                    {
                        "name": f"{machine_id}_{gid}_isometric",
                        "svg": sub_svg.relative_to(stage_dir).as_posix(),
                        "png": sub_png_rel,
                        "sha256_png": _sha256_file(sub_png),
                    }
                )

            sub_mass_kg = sum(
                float(pt.mass_override_kg)
                if pt.mass_override_kg is not None
                else (float(pt.shape.Volume()) * 1e-9) * material_density_kg_m3(pt.material, hw_ref)
                for pt in plist
            )
            subassembly_summaries.append(
                {
                    "group_id": gid,
                    "title": gspec["title"],
                    "part_count": len(plist),
                    "est_mass_kg": round(sub_mass_kg, 3),
                    "step_path": sub_step.relative_to(stage_dir).as_posix(),
                    "isometric_png": sub_png_rel,
                }
            )

        # 4. Export and verify all multi-layer R2010 CNC/laser DXFs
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
                        "path": dxf_p.relative_to(stage_dir).as_posix(),
                        "vertex_count": rec["vertex_count"],
                        "cutout_count": rec["cutout_count"],
                        "hole_count": rec["hole_count"],
                        "verified_layers": verify["layer_entity_counts"],
                        "sha256": _sha256_file(dxf_p),
                    }
                )

        # 5. Export all printable STLs + headless PrusaSlicer manifold & bed-size audit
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
                    "path": stl_p.relative_to(stage_dir).as_posix(),
                    "dims_mm": dims,
                    "slicer_status": slicer_info.get("status", "skipped"),
                    "sha256": _sha256_file(stl_p),
                }
            )

        if slicer_failures:
            raise RuntimeError(f"Fail-closed PrusaSlicer audit failed on printable STLs (staged exports purged): {slicer_failures}")

        # 6. Write CSV cut-list & fastener-schedule tables
        cut_csv = bom_dir / f"{machine_id}_cut_list.csv"
        with cut_csv.open("w", encoding="utf-8", newline="") as fh:
            w_csv = csv.writer(fh)
            w_csv.writerow(["group_id", "part_name", "category", "material", "printable", "size_x_mm", "size_y_mm", "size_z_mm", "est_mass_kg", "dxf_file", "description"])
            for part in nom_graph.parts:
                if part.category == "keepout-reference":
                    continue
                gid = classifier(part)
                bb = aabb_of_shape(part.shape)
                mass_kg = (
                    float(part.mass_override_kg)
                    if part.mass_override_kg is not None
                    else (float(part.shape.Volume()) * 1e-9) * material_density_kg_m3(part.material, hw_ref)
                )
                w_csv.writerow([
                    gid,
                    part.name,
                    part.category,
                    part.material,
                    str(part.printable),
                    f"{bb[3] - bb[0]:.2f}",
                    f"{bb[4] - bb[1]:.2f}",
                    f"{bb[5] - bb[2]:.2f}",
                    f"{mass_kg:.4f}",
                    f"{part.dxf_name}.dxf" if part.dxf_name else "",
                    part.description,
                ])

        fastener_csv = bom_dir / f"{machine_id}_fastener_schedule.csv"
        with fastener_csv.open("w", encoding="utf-8", newline="") as fh:
            w_csv = csv.writer(fh)
            w_csv.writerow(["joint_id", "location", "fastener", "qty", "governing_load_n", "per_bolt_load_n", "analytical_proof_sf", "rec_torque_nm", "hardware_status"])
            for fj in bench_pack_data["structural_and_drive_calculations"]["fastener_joints"]:
                w_csv.writerow([
                    fj["joint_id"],
                    fj["location"],
                    fj["fastener"],
                    fj["qty"],
                    fj["governing_load_n"],
                    fj["per_bolt_working_shear_n"],
                    fj["analytical_safety_factor"],
                    fj["recommended_torque_nm"],
                    fj["hardware_status"],
                ])

        nested_sheet_records: list[dict[str, Any]] = []
        if include_nested_sheets:
            from diaper_machines.core.sheet_nesting import export_nested_cut_sheets

            nested_dir = stage_dir / "nested_sheets"
            nest_res = export_nested_cut_sheets(machine_id, out_dir=nested_dir, root=base, graph=nom_graph)
            for item in nest_res.get("exported_nested_dxfs", []):
                p_abs = Path(item["path"])
                nested_sheet_records.append(
                    {
                        "path": p_abs.relative_to(stage_dir).as_posix(),
                        "sheet_w_mm": item["sheet_w_mm"],
                        "sheet_h_mm": item["sheet_h_mm"],
                        "part_count": item["part_count"],
                        "sha256": item["sha256"],
                    }
                )

        manifest = {
            "schema": f"diaper-changing-machines/{machine_id}-fab-pack-manifest/1",
            "schema_version": 1,
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "machine_id": machine_id,
            "diaper_mode": diaper_mode,
            "status_boundary": dict(STATUS_BOUNDARY),
            "hardware_qualification_status": "unmeasured",
            "validation_status": validation_report["status"],
            "counts": {
                "total_parts": total_solids,
                "subassembly_groups": len(grouped),
                "exploded_and_subassembly_drawings": len(drawing_files),
                "step_files": len(step_files),
                "dxf_files": len(dxf_records),
                "nested_sheet_dxfs": len(nested_sheet_records),
                "stl_files": len(stl_records),
                "slicer_verified_stls": sum(1 for r in stl_records if r["slicer_status"] == "pass"),
            },
            "subassemblies": subassembly_summaries,
            "drawings": drawing_files,
            "step_files": step_files,
            "dxf_files": dxf_records,
            "nested_sheet_files": nested_sheet_records,
            "stl_files": stl_records,
            "bom_csv_files": {
                "cut_list": {"path": cut_csv.relative_to(stage_dir).as_posix(), "sha256": _sha256_file(cut_csv)},
                "fastener_schedule": {"path": fastener_csv.relative_to(stage_dir).as_posix(), "sha256": _sha256_file(fastener_csv)},
            },
        }
        manifest_path = stage_dir / "pack_manifest.json"
        manifest_path.write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")

        backup_dir: Path | None = None
        backup_restored = False
        try:
            with _pack_publish_lock(target):
                if target.exists():
                    backup_dir = target.parent / f".{target.name}_backup_{stage_dir.name}"
                    target.rename(backup_dir)
                try:
                    stage_dir.rename(target)
                except Exception:
                    if backup_dir is not None and backup_dir.exists() and not target.exists():
                        backup_dir.rename(target)
                        backup_restored = True
                    raise
        finally:
            if backup_dir is not None and not backup_restored and backup_dir.exists():
                shutil.rmtree(backup_dir, ignore_errors=True)
        return manifest
    finally:
        if stage_dir.exists():
            shutil.rmtree(stage_dir, ignore_errors=True)


# Canonical machine-keyed registry of exploded subassembly & bench-pack specs (shared with build_gallery.py)
EXPLODED_PACK_SPECS: dict[str, dict[str, Any]] = {
    "m11": {
        "code": "M11",
        "title_label": "M11 Under-Bed 3-Cassette Shuttle",
        "subtitle_extra": "0.000 kg Overhead Mass",
        "groups_spec": M11_SUBASSEMBLY_GROUPS,
        "classifier": classify_m11_part_group,
        "partition_fn": partition_m11_subassemblies,
        "explode_fn": build_exploded_m11_graph,
        "bench_pack_builder": build_m11_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m12": {
        "code": "M12",
        "title_label": "M12 Soft-Pneumatic + 5-Bar Parallel",
        "subtitle_extra": "<=4.5 kPa | 73 g | 0.57 kg OH",
        "groups_spec": M12_SUBASSEMBLY_GROUPS,
        "classifier": classify_m12_part_group,
        "partition_fn": partition_m12_subassemblies,
        "explode_fn": build_exploded_m12_graph,
        "bench_pack_builder": build_m12_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m14": {
        "code": "M14",
        "title_label": "M14 Zero-Electronics Mechanical Assist Cradle",
        "subtitle_extra": "0 W | 19.7 kg Carryable | 0.000 kg OH Mass",
        "groups_spec": M14_SUBASSEMBLY_GROUPS,
        "classifier": classify_m14_part_group,
        "partition_fn": partition_m14_subassemblies,
        "explode_fn": build_exploded_m14_graph,
        "bench_pack_builder": build_m14_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m05": {
        "code": "M05",
        "title_label": "M05 WallMount FoldAway",
        "subtitle_extra": "151 mm Stowed | French-Cleat",
        "groups_spec": M05_SUBASSEMBLY_GROUPS,
        "classifier": classify_m05_part_group,
        "partition_fn": partition_m05_subassemblies,
        "explode_fn": build_exploded_m05_graph,
        "bench_pack_builder": build_m05_bench_pack,
        "nominal_phase_idx": 2,
    },
    "m02": {
        "code": "M02",
        "title_label": "M02 Portable Clamshell ChangePod",
        "subtitle_extra": "21.7 kg | 12V LiFePO4 | 0.46 kg Arm",
        "groups_spec": M02_SUBASSEMBLY_GROUPS,
        "classifier": classify_m02_part_group,
        "partition_fn": partition_m02_subassemblies,
        "explode_fn": build_exploded_m02_graph,
        "bench_pack_builder": build_m02_bench_pack,
        "nominal_phase_idx": 2,
    },
    "m08": {
        "code": "M08",
        "title_label": "M08 Zero-Electronics Mechanical Table",
        "subtitle_extra": "0 W | 744 mm Doorway | 4-Bar Pedal",
        "groups_spec": M08_SUBASSEMBLY_GROUPS,
        "classifier": classify_m08_part_group,
        "partition_fn": partition_m08_subassemblies,
        "explode_fn": build_exploded_m08_graph,
        "bench_pack_builder": build_m08_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m06": {
        "code": "M06",
        "title_label": "M06 Portable Carry-On TravelSuitcase",
        "subtitle_extra": "12.4 kg | IATA Carry-On | Outriggers",
        "groups_spec": M06_SUBASSEMBLY_GROUPS,
        "classifier": classify_m06_part_group,
        "partition_fn": partition_m06_subassemblies,
        "explode_fn": build_exploded_m06_graph,
        "bench_pack_builder": build_m06_bench_pack,
        "nominal_phase_idx": 3,
    },
    "m13": {
        "code": "M13",
        "title_label": "M13 Counterbalanced 2-DOF Orbital C-Arm",
        "subtitle_extra": "741 mm | Rear Detent | Tier B",
        "groups_spec": M13_SUBASSEMBLY_GROUPS,
        "classifier": classify_m13_part_group,
        "partition_fn": partition_m13_subassemblies,
        "explode_fn": build_exploded_m13_graph,
        "bench_pack_builder": build_m13_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m01": {
        "code": "M01",
        "title_label": "M01 Full Normalized 3-DOF Gantry Changer",
        "subtitle_extra": "643 mm | CoreXY Base | Tier B",
        "groups_spec": M01_SUBASSEMBLY_GROUPS,
        "classifier": classify_m01_part_group,
        "partition_fn": partition_m01_subassemblies,
        "explode_fn": build_exploded_m01_graph,
        "bench_pack_builder": build_m01_bench_pack,
        "nominal_phase_idx": 0,
    },
    "m03": {
        "code": "M03",
        "title_label": "M03 RoboNanny Dual 5-DOF Bench Changer",
        "subtitle_extra": "683 mm | Dual 5-DOF | Tier B",
        "groups_spec": M03_SUBASSEMBLY_GROUPS,
        "classifier": classify_m03_part_group,
        "partition_fn": partition_m03_subassemblies,
        "explode_fn": build_exploded_m03_graph,
        "bench_pack_builder": build_m03_bench_pack,
        "nominal_phase_idx": 0,
    },
}

if set(EXPLODED_PACK_SPECS) != set(BENCH_PACK_MACHINES):
    raise RuntimeError(
        f"EXPLODED_PACK_SPECS drift vs BENCH_PACK_MACHINES: {sorted(EXPLODED_PACK_SPECS)} != {sorted(BENCH_PACK_MACHINES)}"
    )


def export_fabrication_pack(
    machine_id: str,
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
    include_nested_sheets: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed bench-prototype fabrication & drawing pack for any registered machine."""
    spec = EXPLODED_PACK_SPECS.get(machine_id)
    if spec is None:
        raise ValueError(f"Unknown fabrication pack machine_id {machine_id!r}; expected one of {sorted(EXPLODED_PACK_SPECS)}")
    phase_idx = int(spec["nominal_phase_idx"])
    return _export_bench_fabrication_pack(
        machine_id=machine_id,
        code=spec["code"],
        title_label=spec["title_label"],
        subtitle_extra=spec["subtitle_extra"],
        groups_spec=spec["groups_spec"],
        classifier=spec["classifier"],
        bench_pack_builder=spec["bench_pack_builder"],
        root=root,
        out_dir=out_dir,
        diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit,
        render_subassembly_views=render_subassembly_views,
        include_nested_sheets=include_nested_sheets,
        pose_selector=lambda phases, idx=phase_idx: MachinePose(
            phase=phases[idx].name,
            t=0.0,
            dof_values=dict(phases[idx].start_pose),
        ),
    )


def export_m11_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M11 bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m11", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m14_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M14 zero-electronics bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m14", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m05_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M05 wall-mount bench-prototype fabrication & drawing pack (deployed 90-deg pose)."""
    return export_fabrication_pack(
        "m05", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m02_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M02 portable ChangePod fabrication & drawing pack (deployed open-lid pose)."""
    return export_fabrication_pack(
        "m02", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m08_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M08 zero-electronics mechanical table fabrication & drawing pack."""
    return export_fabrication_pack(
        "m08", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m06_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M06 portable TravelSuitcase fabrication & drawing pack (deployed pose)."""
    return export_fabrication_pack(
        "m06", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m12_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M12 Soft-Pneumatic + 5-Bar bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m12", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m13_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M13 2-DOF Counterbalanced C-Arm bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m13", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m01_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M01 Full Normalized 3-DOF Gantry bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m01", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )


def export_m03_fabrication_pack(
    *,
    root: Path | None = None,
    out_dir: Path | None = None,
    diaper_mode: str = "standard_tabbed",
    run_slicer_audit: bool = True,
    render_subassembly_views: bool = True,
) -> dict[str, Any]:
    """Generate the complete fail-closed M03 RoboNanny Dual 5-DOF Bench bench-prototype fabrication & drawing pack."""
    return export_fabrication_pack(
        "m03", root=root, out_dir=out_dir, diaper_mode=diaper_mode,
        run_slicer_audit=run_slicer_audit, render_subassembly_views=render_subassembly_views,
    )
