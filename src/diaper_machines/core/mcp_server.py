"""Project-local stdio MCP server parameterized by ``--machine <id>``."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
from typing import Any

from mcp.server import MCPServer
from mcp.server.mcpserver import Image
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations

from .params import project_root
from .pipeline import get_build

DEFAULT_MACHINE = "m11"
VIEW_NAME_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
MACHINE_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,31}$")
LABEL_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,47}$")
BUILD_ID_RE = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}-[a-f0-9]{12}$")

mcp = MCPServer(
    "diaper-machines-cad",
    version="0.1.0",
    instructions=(
        "Parametric CAD and mechanism synthesis MCP server for non-humanoid diaper-changing machine studies. "
        "Passing reports verify digital B-Rep geometry and sampled clearances only — never physical safety or medical approval. "
        "Fabrication exports (STEP/STL/DXF) are strictly fail-closed on passing builds."
    ),
)

READ_ONLY = ToolAnnotations(read_only_hint=True, destructive_hint=False, open_world_hint=False)
BUILD_OUTPUTS = ToolAnnotations(read_only_hint=False, destructive_hint=False, open_world_hint=False)


def _sanitize_error_text(text: str, root: Path) -> str:
    """Strip absolute host paths before surfacing CLI errors over MCP."""
    cleaned = text.replace(str(root), "<repo>")
    cleaned = re.sub(r"/(?:home|Users|workspace|tmp)/[^\s:\"']+", "<path>", cleaned)
    return cleaned[-2000:]


def _active_machine(machine_id: str | None) -> str:
    raw = (machine_id or os.environ.get("DIAPER_MACHINES_DEFAULT_MACHINE") or DEFAULT_MACHINE).strip().lower()
    if not MACHINE_ID_RE.fullmatch(raw):
        raise ToolError(f"Invalid machine identifier {machine_id!r}; expected lowercase alphanumeric ID.")
    return raw


def _validate_label(label: str | None) -> str | None:
    if label is None:
        return None
    val = label.strip().lower()
    if not LABEL_RE.fullmatch(val):
        raise ToolError(f"Invalid build label {label!r}; must match lowercase letters, digits, hyphens, or underscores.")
    return val


def _validate_build_id(build_id: str | None) -> str | None:
    if build_id is None:
        return None
    val = build_id.strip()
    if not BUILD_ID_RE.fullmatch(val):
        raise ToolError(f"Invalid build identifier {build_id!r}.")
    return val


def _run_cli(*args: str) -> dict[str, Any]:
    root = project_root()
    env = os.environ.copy()
    env["DIAPER_MACHINES_ROOT"] = str(root)
    env["PYTHONPATH"] = str(root / "src")
    try:
        completed = subprocess.run(
            [sys.executable, "-m", "diaper_machines.core.cli", *args],
            cwd=root,
            env=env,
            capture_output=True,
            text=True,
            timeout=240,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise ToolError("CAD CLI operation timed out after 240 seconds.") from exc
    if completed.returncode not in (0, 1):
        raise ToolError(_sanitize_error_text(completed.stderr or completed.stdout, root))
    try:
        return json.loads(completed.stdout)
    except json.JSONDecodeError as exc:
        raise ToolError("CAD CLI did not return valid JSON: " + _sanitize_error_text(completed.stderr, root)) from exc


def _fresh_build(machine_id: str, build_id: str | None):
    try:
        directory, report = get_build(machine_id, build_id, root=project_root())
    except (ValueError, FileNotFoundError) as exc:
        raise ToolError(str(exc)) from exc
    if report.get("stale_source"):
        raise ToolError("Source changed since this build. Rebuild before reading its outputs.")
    return directory, report


@mcp.tool(annotations=READ_ONLY)
def list_machines() -> dict[str, Any]:
    """List available parametric machine studies and supported diaper interface modes."""
    return _run_cli("list")


@mcp.tool(annotations=READ_ONLY)
def get_parameters(machine_id: str | None = None) -> dict[str, Any]:
    """Read default parameters and strict JSON schema (units in mm/deg) for a machine."""
    return _run_cli("parameters", "--machine", _active_machine(machine_id))


@mcp.tool(annotations=READ_ONLY)
def check_model(
    machine_id: str | None = None,
    parameter_patch: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """Validate B-Rep solids, mechanism synthesis, and adaptive motion trajectory without writing exports."""
    return _run_cli(
        "validate",
        "--machine",
        _active_machine(machine_id),
        "--patch",
        json.dumps(parameter_patch or {}),
    )


@mcp.tool(annotations=BUILD_OUTPUTS)
def build_model(
    machine_id: str | None = None,
    parameter_patch: dict[str, Any] | None = None,
    label: str | None = None,
) -> dict[str, Any]:
    """Build machine CAD, render orthographic PNG views, and emit STEP/STL/DXF only if all checks pass."""
    mid = _active_machine(machine_id)
    safe_label = _validate_label(label)
    args = ["build", "--machine", mid, "--patch", json.dumps(parameter_patch or {})]
    if safe_label:
        args += ["--label", safe_label]
    return _run_cli(*args)


@mcp.tool(annotations=READ_ONLY)
def inspect_model(machine_id: str | None = None, build_id: str | None = None) -> dict[str, Any]:
    """Read a build's provenance, kinematic metrics, failures, and artifact SHA-256 hashes."""
    mid = _active_machine(machine_id)
    safe_bid = _validate_build_id(build_id)
    args = ["inspect", "--machine", mid] + (["--build-id", safe_bid] if safe_bid else [])
    return _run_cli(*args)


@mcp.tool(annotations=READ_ONLY)
def measure_part(
    part_name: str,
    machine_id: str | None = None,
    build_id: str | None = None,
) -> dict[str, Any]:
    """Read a named part's exact B-Rep solid volume and bounds from a fresh build."""
    mid = _active_machine(machine_id)
    _, report = _fresh_build(mid, build_id)
    for part in report.get("parts", []):
        if part["name"] == part_name:
            return {"machine_id": mid, "build_id": report["build_id"], "units": "mm", **part}
    raise ToolError(f"Unknown part {part_name!r}. Call inspect_model for available part names.")


@mcp.tool(annotations=READ_ONLY)
def render_views(
    machine_id: str | None = None,
    build_id: str | None = None,
    view: str = "isometric",
) -> list[Image]:
    """Return PNG orthographic or phase views for a fresh build."""
    mid = _active_machine(machine_id)
    directory, _ = _fresh_build(mid, build_id)
    views_dir = (directory / "views").resolve()
    if view == "all":
        paths = sorted(views_dir.glob("*.png"))
        if not paths:
            raise ToolError("No rendered PNG views found in build directory.")
        return [Image(path=p) for p in paths]
    if not isinstance(view, str) or not VIEW_NAME_RE.fullmatch(view):
        raise ToolError("Invalid view name; must match lowercase letters, digits, underscores, or hyphens.")
    p = (views_dir / f"{view}.png").resolve()
    if p.parent != views_dir:
        raise ToolError("View path must remain inside build views directory.")
    if not p.is_file():
        raise ToolError(f"Unknown view {view!r}. Available: {[x.stem for x in sorted(views_dir.glob('*.png'))]}")
    return [Image(path=p)]


@mcp.tool(annotations=READ_ONLY)
def export_files(machine_id: str | None = None, build_id: str | None = None) -> dict[str, Any]:
    """List STEP/STL/DXF/BOM fabrication files for a fresh passing build. Refused on failed builds."""
    mid = _active_machine(machine_id)
    _, report = _fresh_build(mid, build_id)
    if not report.get("fabrication_exports"):
        raise ToolError("Geometry or printability checks failed. Fix failures and rebuild before fabrication export.")
    return {
        "machine_id": mid,
        "build_id": report["build_id"],
        "artifact_directory": report["artifact_directory"],
        "files": [
            item
            for item in report.get("artifacts", [])
            if item["path"].endswith((".step", ".stl", ".dxf", "bom.csv", "parameters.json"))
        ],
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(prog="diaper-cad-mcp")
    parser.add_argument("--machine", default=DEFAULT_MACHINE, help="Default machine ID for MCP tool calls")
    args, _ = parser.parse_known_args(argv)
    os.environ["DIAPER_MACHINES_DEFAULT_MACHINE"] = args.machine.strip().lower()
    mcp.run(transport="stdio")


if __name__ == "__main__":
    main()
