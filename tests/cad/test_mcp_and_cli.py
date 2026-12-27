"""Real CLI and stdio MCP server integration tests."""

from __future__ import annotations

import json
import shutil
import subprocess
import sys

import pytest
from mcp import Client, StdioServerParameters

from diaper_machines.core.params import project_root


def test_cli_list_and_parameters_output_clean_json():
    root = project_root()
    out_list = subprocess.run(
        [sys.executable, "-m", "diaper_machines.core.cli", "list"],
        cwd=root,
        capture_output=True,
        text=True,
        check=True,
    )
    parsed = json.loads(out_list.stdout)
    ids = {m["machine_id"] for m in parsed["machines"]}
    assert {"m11", "m01", "m08", "m05"} <= ids

    out_params = subprocess.run(
        [sys.executable, "-m", "diaper_machines.core.cli", "parameters", "--machine", "m11"],
        cwd=root,
        capture_output=True,
        text=True,
        check=True,
    )
    pjson = json.loads(out_params.stdout)
    assert pjson["machine_id"] == "m11"
    assert "standard_tabbed" in pjson["diaper_modes"]
    assert "indexed_cassette" in pjson["diaper_modes"]

    out_bench = subprocess.run(
        [sys.executable, "-m", "diaper_machines.core.cli", "benchmark", "--check"],
        cwd=root,
        capture_output=True,
        text=True,
        check=True,
    )
    bjson = json.loads(out_bench.stdout)
    assert bjson["status"] == "verified"
    assert bjson["catalog_counts"]["total_machines"] == 14
    assert bjson["catalog_counts"]["descriptive_humanoid_references"] == 2


@pytest.mark.anyio
async def test_real_stdio_mcp_server_build_measure_views_and_fail_closed_gate():
    root = project_root()
    params = StdioServerParameters(
        command=sys.executable,
        args=["-m", "diaper_machines.core.mcp_server", "--machine", "m08"],
        env={"DIAPER_MACHINES_ROOT": str(root), "PYTHONPATH": str(root / "src")},
    )
    async with Client(params) as client:
        tools = await client.list_tools()
        names = {t.name for t in tools.tools}
        assert {
            "list_machines",
            "get_parameters",
            "check_model",
            "build_model",
            "inspect_model",
            "measure_part",
            "render_views",
            "export_files",
        } <= names

        listed = await client.call_tool("list_machines", {})
        assert not listed.is_error
        assert {m["machine_id"] for m in listed.structured_content["machines"]} >= {"m11", "m01", "m08", "m05"}

        build_id: str | None = None
        failed_build_id: str | None = None
        try:
            built = await client.call_tool(
                "build_model",
                {"machine_id": "m08", "parameter_patch": {"max_trajectory_samples": 10}, "label": "mcp-m08-pass"},
            )
            assert not built.is_error, built.content
            data = built.structured_content
            assert data["status"] == "pass"
            build_id = data["build_id"]

            measured = await client.call_tool(
                "measure_part",
                {"machine_id": "m08", "part_name": "conveyor_oneway_ratchet_wheel", "build_id": build_id},
            )
            assert not measured.is_error
            assert measured.structured_content["valid"] is True

            views = await client.call_tool(
                "render_views",
                {"machine_id": "m08", "build_id": build_id, "view": "isometric"},
            )
            assert not views.is_error
            assert len(views.content) == 1
            assert views.content[0].type == "image" and views.content[0].mime_type == "image/png"

            files = await client.call_tool("export_files", {"machine_id": "m08", "build_id": build_id})
            assert not files.is_error
            assert any(f["path"].endswith("assembly.step") for f in files.structured_content["files"])
            assert any(f["path"].endswith(".dxf") for f in files.structured_content["files"])
            assert any(f["path"].endswith("parameters.json") for f in files.structured_content["files"])

            # Fail-closed check via MCP on geometry failing 4-bar Grashof / transmission-angle synthesis gate
            failed = await client.call_tool(
                "build_model",
                {
                    "machine_id": "m08",
                    "parameter_patch": {"l2_crank_mm": 130.0, "max_trajectory_samples": 8},
                    "label": "mcp-m08-fail",
                },
            )
            assert not failed.is_error
            assert failed.structured_content["status"] == "fail"
            failed_build_id = failed.structured_content["build_id"]
            refused = await client.call_tool(
                "export_files",
                {"machine_id": "m08", "build_id": failed_build_id},
            )
            assert refused.is_error
            assert "failed" in refused.content[0].text.lower()

            # Path traversal & flag-injection refusal on inspect_model, get_parameters, and render_views
            escaped = await client.call_tool("inspect_model", {"machine_id": "m08", "build_id": "../../outside"})
            assert escaped.is_error
            assert "invalid build identifier" in escaped.content[0].text.lower()

            flag_inj = await client.call_tool("get_parameters", {"machine_id": "--help"})
            assert flag_inj.is_error
            assert "invalid machine identifier" in flag_inj.content[0].text.lower()

            view_escape = await client.call_tool(
                "render_views",
                {"machine_id": "m08", "build_id": build_id, "view": "../../../../renders/M08_semiauto"},
            )
            assert view_escape.is_error
            assert "invalid view name" in view_escape.content[0].text.lower()
        finally:
            # Clean up ephemeral MCP test build directories even on failure
            for bid in (build_id, failed_build_id):
                if bid:
                    ephem = root / "builds" / "m08" / bid
                    if ephem.exists():
                        shutil.rmtree(ephem)
