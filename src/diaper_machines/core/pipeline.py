"""High-level inspection, build, sweep, and deterministic demo pipeline."""

from __future__ import annotations

import hashlib
import importlib.metadata
import json
import re
import shutil
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.schemas import validate_build_report

from .collisions import ShapeCache
from .exports import export_build_artifacts
from .params import MachinePose, load_hardware_reference, project_root
from .registry import get_builder
from .trajectory import validate_trajectory

BUILD_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}-[a-f0-9]{12}$")
LABEL_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,47}$")


def source_digest(root: Path) -> str:
    """Deterministic SHA-256 over package Python sources and configs."""
    digest = hashlib.sha256()
    src_dir = root / "src" / "diaper_machines"
    cfg_dir = root / "configs"
    paths = sorted(src_dir.rglob("*.py")) + sorted(cfg_dir.glob("*.json"))
    if (root / "pyproject.toml").is_file():
        paths.append(root / "pyproject.toml")
    for p in paths:
        if p.is_file():
            digest.update(p.relative_to(root).as_posix().encode("utf-8"))
            digest.update(p.read_bytes())
    return digest.hexdigest()


def installed_dependencies() -> dict[str, str]:
    deps: dict[str, str] = {}
    for pkg in ("cadquery", "pydantic", "ezdxf", "CairoSVG", "mcp", "shapely", "scipy", "numpy"):
        try:
            deps[pkg] = importlib.metadata.version(pkg)
        except importlib.metadata.PackageNotFoundError:
            deps[pkg] = "not-installed"
    return deps


def write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def inspect_machine(
    machine_id: str,
    *,
    root: Path | None = None,
    patch: dict[str, Any] | None = None,
) -> tuple[Any, Any, dict[str, Any]]:
    """Run full kinematic synthesis + adaptive trajectory B-Rep validation without writing exports."""
    base = root or project_root()
    builder = get_builder(machine_id)
    params = builder.load_params(base, patch)
    hardware_ref = load_hardware_reference(base)

    kinematics = builder.kinematic_analysis(params)
    kin_failures = list(kinematics.get("failures", []))

    cache = ShapeCache()
    traj = validate_trajectory(builder, params, cache=cache)
    failures = kin_failures + list(traj["failures"])
    status = "pass" if not failures else "fail"

    mj_bundle = builder.mjcf_spec(params)
    report: dict[str, Any] = {
        "schema_version": 1,
        "machine_id": builder.machine_id,
        "display_name": builder.display_name,
        "diaper_mode": params.diaper_mode,
        "supported_diaper_modes": list(builder.diaper_modes),
        "units": "mm",
        "status": status,
        "status_boundary": dict(STATUS_BOUNDARY),
        "parameters": params.model_dump(),
        "failures": failures,
        "kinematic_analysis": kinematics,
        "trajectory": {
            "status": traj["status"],
            "subdivision": traj["subdivision"],
            "samples_evaluated": traj["samples_evaluated"],
            "min_moving_clearance_mm": traj["min_moving_clearance_mm"],
            "worst_keepout_clearances": traj["worst_keepout_clearances"],
            "swept_moving_envelope": traj["swept_moving_envelope"],
            "samples": traj["samples"],
            "cache_stats": traj["cache_stats"],
        },
        "parts": traj["nominal_parts"],
        "part_count": len(traj["nominal_parts"]),
        "mjcf_interface": {
            "active_dof": mj_bundle.active_dof,
            "manual_dof": mj_bundle.manual_dof,
            "joint_count": len(mj_bundle.joints),
            "actuator_count": len(mj_bundle.actuators),
            "overhead_moving_mass_kg": mj_bundle.overhead_moving_mass_kg,
            "total_estimated_mass_kg": mj_bundle.total_estimated_mass_kg,
            "passive_safety_features": mj_bundle.passive_safety_features,
        },
        "hardware_reference_unmeasured": hardware_ref["unmeasured_fields"],
        "source_sha256": source_digest(base),
        "dependencies": installed_dependencies(),
        "scope": (
            "Parametric B-Rep solid validity, adaptive sampled motion clearance, occupant keep-out checks, "
            "and analytical mechanism synthesis in simulation. Does NOT certify physical strength, wear, "
            "hygiene, electronics, or infant safety."
        ),
    }
    return builder, params, report


def build_machine(
    machine_id: str,
    *,
    root: Path | None = None,
    patch: dict[str, Any] | None = None,
    label: str | None = None,
    export_individual_steps: bool = False,
    run_slicer_audit: bool = True,
) -> dict[str, Any]:
    """Validate machine, render orthographic & phase PNGs, emit GLB/BOM, and fail-closed STEP/STL/DXF."""
    base = root or project_root()
    effective_label = (label or machine_id).lower()
    if not LABEL_RE.fullmatch(effective_label):
        raise ValueError("Label must use 1-48 lowercase letters, digits, underscores, or hyphens")

    builder, params, report = inspect_machine(machine_id, root=base, patch=patch)
    hardware_ref = load_hardware_reference(base)

    identity = {
        "machine_id": builder.machine_id,
        "parameters": report["parameters"],
        "source": report["source_sha256"],
        "dependencies": report["dependencies"],
    }
    short_hash = hashlib.sha256(json.dumps(identity, sort_keys=True).encode("utf-8")).hexdigest()[:12]
    build_id = f"{effective_label}-{short_hash}"
    directory = base / "builds" / builder.machine_id / build_id

    phases = builder.motion_cycle(params)
    nominal_pose = MachinePose(phase=phases[0].name, t=0.0, dof_values=dict(phases[0].start_pose))
    nominal_graph = None
    try:
        nominal_graph = builder.build_assembly(params, nominal_pose)
    except ValueError as exc:
        report["status"] = "fail"
        if not any(f.get("check") == "mechanism_assembly_error" for f in report["failures"]):
            report["failures"].append(
                {
                    "check": "mechanism_assembly_error",
                    "pose": nominal_pose.phase,
                    "t": nominal_pose.t,
                    "message": str(exc),
                }
            )

    if nominal_graph is not None:
        # Write parameters.json before artifact hashing so it is hashed & listed in report["artifacts"]
        write_json(directory / "parameters.json", report["parameters"])
        # Pick up to 3 illustrative key motion phases for inspection renders
        phase_graphs: dict[str, Any] = {}
        if len(phases) >= 3:
            key_indices = [1, len(phases) // 2, len(phases) - 1]
            for idx in sorted(set(key_indices)):
                ph = phases[idx]
                p_pose = MachinePose(phase=ph.name, t=1.0, dof_values=dict(ph.end_pose))
                try:
                    phase_graphs[ph.name] = builder.build_assembly(params, p_pose)
                except ValueError:
                    continue

        export_info = export_build_artifacts(
            root=base,
            directory=directory,
            nominal_graph=nominal_graph,
            phase_graphs=phase_graphs,
            validation_passed=(report["status"] == "pass"),
            hardware_ref=hardware_ref,
            export_individual_steps=export_individual_steps,
            run_slicer_audit=run_slicer_audit,
        )
    else:
        directory.mkdir(parents=True, exist_ok=True)
        exports_dir = directory / "exports"
        if exports_dir.exists():
            shutil.rmtree(exports_dir)
        export_info = {
            "assembly_bounds": {"min_mm": [0.0, 0.0, 0.0], "max_mm": [0.0, 0.0, 0.0], "size_mm": [0.0, 0.0, 0.0]},
            "bom_summary": {
                "part_count": 0,
                "printable_part_count": 0,
                "total_estimated_mass_kg": 0.0,
                "moving_estimated_mass_kg": 0.0,
            },
            "fabrication_exports": False,
            "dxf_exports": [],
            "printability_audit": {"status": "skipped", "checked_count": 0, "results": []},
            "artifacts": [],
        }

    if report["status"] == "pass" and not export_info["fabrication_exports"]:
        report["status"] = "fail"
        report["failures"].append(
            {
                "check": "printability_audit",
                "message": "One or more printable STL parts failed PrusaSlicer manifold verification.",
            }
        )

    report.update(
        {
            "build_id": build_id,
            "created_at_utc": datetime.now(timezone.utc).isoformat(),
            "artifact_directory": directory.relative_to(base).as_posix(),
            "stale_source": False,
            **export_info,
        }
    )

    validate_build_report(report)
    if not (directory / "parameters.json").is_file():
        write_json(directory / "parameters.json", report["parameters"])
    write_json(directory / "report.json", report)
    write_json(base / "builds" / builder.machine_id / "latest.json", {"build_id": build_id})
    return report


def get_build(
    machine_id: str,
    build_id: str | None = None,
    *,
    root: Path | None = None,
) -> tuple[Path, dict[str, Any]]:
    base = root or project_root()
    mid = machine_id.strip().lower()
    if not LABEL_RE.fullmatch(mid):
        raise ValueError("Invalid machine_id")
    machine_builds = (base / "builds" / mid).resolve()
    if build_id is None:
        latest = machine_builds / "latest.json"
        if not latest.is_file():
            raise ValueError(f"No build yet for {mid}. Run build first.")
        build_id = json.loads(latest.read_text(encoding="utf-8"))["build_id"]
    if not BUILD_ID_RE.fullmatch(build_id):
        raise ValueError("Invalid build identifier")
    directory = (machine_builds / build_id).resolve()
    if directory.parent != machine_builds:
        raise ValueError("Build directory must remain inside this project")
    report_path = directory / "report.json"
    if not report_path.is_file():
        raise ValueError("Build identifier does not exist")
    report = json.loads(report_path.read_text(encoding="utf-8"))
    report["stale_source"] = report.get("source_sha256") != source_digest(base)
    return directory, report
