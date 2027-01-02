"""Unified ``diaper-cad`` command-line interface."""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any

from pydantic import ValidationError

from diaper_machines.assembly_guide import (
    build_assembly_guides_summary,
    check_assembly_guides,
    write_assembly_guides,
)
from diaper_machines.benchmark.compare import (
    build_benchmark_summary,
    render_benchmark_markdown,
    validate_benchmark_summary,
    write_benchmark_artifacts,
)
from diaper_machines.btp_qualification import check_repo_btp_readiness, generate_blank_btp_template
from diaper_machines.dfm_ledger import validate_sheet_nesting_summary, validate_structural_fea_summary
from diaper_machines.ledger import loads_strict_json, validate_no_host_paths
from diaper_machines.schemas import SchemaValidationError
from diaper_machines.stress_resilience_ledger import validate_tolerance_audit_summary

from .frame_fea import build_and_write_structural_fea_summary, run_machine_frame_fea
from .params import project_root
from .pipeline import build_machine, get_build, inspect_machine
from .registry import get_builder, list_machine_ids
from .sheet_nesting import build_and_write_sheet_nesting_summary, run_machine_sheet_nesting
from .tolerance_audit import build_and_write_tolerance_audit_summary, run_machine_tolerance_audit


def _parse_patch(raw: str | None) -> dict[str, Any]:
    if not raw:
        return {}
    parsed = json.loads(raw)
    if not isinstance(parsed, dict):
        raise ValueError("--patch must decode to a JSON object")
    return parsed


def _emit(payload: Any, code: int = 0) -> int:
    print(json.dumps(payload, indent=2, allow_nan=False))
    return code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="diaper-cad",
        description="Parametric CAD, mechanism synthesis, and motion validation CLI for non-humanoid diaper-changing machine studies.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", help="List available machine IDs and supported diaper modes")

    p_params = sub.add_parser("parameters", help="Show default parameters and JSON schema for a machine")
    p_params.add_argument("--machine", required=True)

    p_val = sub.add_parser("validate", help="Validate CAD geometry, mechanisms, and motion cycle without exports")
    p_val.add_argument("--machine", required=True)
    p_val.add_argument("--patch", default=None, help="JSON dict of parameter overrides")

    p_sweep = sub.add_parser("sweep", help="Validate both standard_tabbed and indexed_cassette modes")
    p_sweep.add_argument("--machine", required=True)

    p_build = sub.add_parser("build", help="Validate, render orthographic views, and emit fail-closed exports")
    p_build.add_argument("--machine", required=True)
    p_build.add_argument("--patch", default=None, help="JSON dict of parameter overrides")
    p_build.add_argument("--label", default=None)
    p_build.add_argument("--individual-steps", action="store_true")
    p_build.add_argument("--skip-slicer", action="store_true")

    p_insp = sub.add_parser("inspect", help="Read a previously generated build report")
    p_insp.add_argument("--machine", required=True)
    p_insp.add_argument("--build-id", default=None)

    p_bench = sub.add_parser(
        "benchmark",
        help="Compare M01-M14 (both diaper modes) + descriptive humanoid references and validate ledgers",
    )
    p_bench.add_argument("--write", action="store_true", help="Write machines/benchmark-summary.json and docs/NON_HUMANOID_BENCHMARK.md")
    p_bench.add_argument("--check", action="store_true", help="Validate all 14 machine ledgers and checked-in benchmark artifacts")
    p_bench.add_argument("--format", choices=("json", "markdown"), default="json", help="Output format when printing to stdout")

    p_tol = sub.add_parser(
        "tolerance-audit",
        help="Run 3D CadQuery B-Rep parametric tolerance-corner audit on residential bench-pack machines",
    )
    p_tol.add_argument("--machine", default="all", help="Residential machine ID (e.g. m11) or 'all'")
    p_tol.add_argument("--write", action="store_true", help="Write machines/tolerance-audit-summary.json (requires --machine all)")
    p_tol.add_argument("--check", action="store_true", help="Validate committed machines/tolerance-audit-summary.json")

    p_btp = sub.add_parser(
        "btp",
        help="Verify 10/10 BTP-01..08 unmeasured readiness or emit blank DAQ qualification template",
    )
    p_btp.add_argument("--check", action="store_true", help="Verify 10/10 BTP gate parity & unmeasured firewall")
    p_btp.add_argument("--template", default=None, help="Emit blank unmeasured BTP-01..08 template for <machine_id>")

    p_nest = sub.add_parser(
        "nest",
        help="Run 2D true-polygon CNC/laser sheet nesting & 250x210 mm FDM plate packing",
    )
    p_nest.add_argument("--machine", default="all", help="Residential machine ID (e.g. m11), 'btp_test_rig', or 'all'")
    p_nest.add_argument("--write", action="store_true", help="Write machines/sheet-nesting-summary.json & docs (requires --machine all)")
    p_nest.add_argument("--check", action="store_true", help="Validate committed sheet-nesting summary")

    p_fea = sub.add_parser(
        "fea",
        help="Run open-source 3D SciPy sparse direct-stiffness frame FEA (LC1/LC2/LC3)",
    )
    p_fea.add_argument("--machine", default="all", help="Residential machine ID (e.g. m11) or 'all'")
    p_fea.add_argument("--write", action="store_true", help="Write machines/structural-fea-summary.json & docs (requires --machine all)")
    p_fea.add_argument("--check", action="store_true", help="Validate committed structural FEA summary")

    p_asm = sub.add_parser(
        "assembly-guide",
        help="Generate or validate 6-step prototype assembly & dry-commissioning guides",
    )
    p_asm.add_argument("--machine", default=None, help="Optional single residential machine ID to inspect")
    p_asm.add_argument("--write", action="store_true", help="Write machines/assembly-guides-summary.json & Markdown doc")
    p_asm.add_argument("--check", action="store_true", help="Validate committed assembly guides & Markdown parity")

    args = parser.parse_args(argv)
    root = project_root()

    try:
        if args.command == "list":
            items = []
            for mid in list_machine_ids():
                b = get_builder(mid)
                items.append(
                    {
                        "machine_id": b.machine_id,
                        "display_name": b.display_name,
                        "diaper_modes": list(b.diaper_modes),
                    }
                )
            return _emit({"machines": items})

        if args.command == "parameters":
            b = get_builder(args.machine)
            p = b.load_params(root)
            return _emit(
                {
                    "machine_id": b.machine_id,
                    "display_name": b.display_name,
                    "diaper_modes": list(b.diaper_modes),
                    "defaults": p.model_dump(),
                    "json_schema": type(p).model_json_schema(),
                }
            )

        if args.command == "validate":
            _, _, report = inspect_machine(args.machine, root=root, patch=_parse_patch(args.patch))
            return _emit(report, code=0 if report["status"] == "pass" else 1)

        if args.command == "sweep":
            b = get_builder(args.machine)
            results = {}
            all_pass = True
            for mode in b.diaper_modes:
                _, _, rep = inspect_machine(args.machine, root=root, patch={"diaper_mode": mode})
                results[mode] = {
                    "status": rep["status"],
                    "part_count": rep["part_count"],
                    "samples_evaluated": rep["trajectory"]["samples_evaluated"],
                    "min_moving_clearance_mm": rep["trajectory"]["min_moving_clearance_mm"],
                    "worst_keepout_clearances": rep["trajectory"]["worst_keepout_clearances"],
                    "failure_count": len(rep["failures"]),
                    "kinematic_analysis": rep["kinematic_analysis"],
                }
                if rep["status"] != "pass":
                    all_pass = False
            return _emit({"machine_id": b.machine_id, "status": "pass" if all_pass else "fail", "modes": results}, code=0 if all_pass else 1)

        if args.command == "build":
            report = build_machine(
                args.machine,
                root=root,
                patch=_parse_patch(args.patch),
                label=args.label,
                export_individual_steps=args.individual_steps,
                run_slicer_audit=not args.skip_slicer,
            )
            return _emit(report, code=0 if report["status"] == "pass" else 1)

        if args.command == "inspect":
            _, report = get_build(args.machine, args.build_id, root=root)
            return _emit(report)

        if args.command == "benchmark":
            if args.write and args.check:
                raise ValueError("Pass either --write or --check, not both")
            if args.write:
                summary = write_benchmark_artifacts(root)
                return _emit({"status": "written", "catalog_counts": summary["catalog_counts"]})
            if args.check:
                json_path = root / "machines" / "benchmark-summary.json"
                md_path = root / "docs" / "NON_HUMANOID_BENCHMARK.md"
                if not json_path.is_file():
                    raise FileNotFoundError("Missing machines/benchmark-summary.json")
                if not md_path.is_file():
                    raise FileNotFoundError("Missing docs/NON_HUMANOID_BENCHMARK.md")
                existing = loads_strict_json(
                    json_path.read_text(encoding="utf-8"), source="machines/benchmark-summary.json"
                )
                validate_benchmark_summary(existing, root=root)
                actual_md = md_path.read_text(encoding="utf-8")
                validate_no_host_paths(actual_md, source="docs/NON_HUMANOID_BENCHMARK.md")
                if actual_md != render_benchmark_markdown(existing):
                    raise SchemaValidationError(
                        "docs/NON_HUMANOID_BENCHMARK.md is out of sync with machines/benchmark-summary.json"
                    )
                return _emit({"status": "verified", "catalog_counts": existing["catalog_counts"]})
            summary = build_benchmark_summary(root)
            if args.format == "markdown":
                print(render_benchmark_markdown(summary))
                return 0
            return _emit(summary)

        if args.command == "tolerance-audit":
            if args.check:
                tol_path = root / "machines" / "tolerance-audit-summary.json"
                if not tol_path.is_file():
                    raise FileNotFoundError("Missing machines/tolerance-audit-summary.json")
                data = loads_strict_json(
                    tol_path.read_text(encoding="utf-8"), source="machines/tolerance-audit-summary.json"
                )
                validate_tolerance_audit_summary(data)
                return _emit({"status": "verified", "machine_count": len(data["machines"])})
            if args.machine.strip().lower() == "all":
                summary = build_and_write_tolerance_audit_summary(root=root, write=bool(args.write))
                return _emit(
                    {
                        "status": summary["overall_status"],
                        "written": bool(args.write),
                        "machine_count": len(summary["machines"]),
                    },
                    code=0 if summary["overall_status"] == "pass" else 1,
                )
            if args.write:
                raise ValueError("--write requires --machine all")
            res = run_machine_tolerance_audit(args.machine, root=root)
            return _emit(res, code=0 if res["status"] == "pass" else 1)

        if args.command == "btp":
            if args.check:
                return _emit(check_repo_btp_readiness(root=root))
            if args.template:
                return _emit(generate_blank_btp_template(args.template, root=root))
            raise ValueError("Pass --check or --template <machine_id>")

        if args.command == "nest":
            if args.check:
                nest_p = root / "machines" / "sheet-nesting-summary.json"
                data = loads_strict_json(nest_p.read_text(encoding="utf-8"), source="machines/sheet-nesting-summary.json")
                validate_sheet_nesting_summary(data, root=root)
                return _emit({"status": "verified", "totals": data["totals"]})
            if args.machine.strip().lower() == "all":
                summary = build_and_write_sheet_nesting_summary(root=root, write=bool(args.write))
                return _emit({"status": summary["overall_status"], "written": bool(args.write), "totals": summary["totals"]})
            if args.write:
                raise ValueError("--write requires --machine all")
            return _emit(run_machine_sheet_nesting(args.machine, root=root))

        if args.command == "fea":
            if args.check:
                fea_p = root / "machines" / "structural-fea-summary.json"
                data = loads_strict_json(fea_p.read_text(encoding="utf-8"), source="machines/structural-fea-summary.json")
                validate_structural_fea_summary(data, root=root)
                return _emit(
                    {
                        "status": "verified",
                        "machine_count": len(data["machines"]),
                        "solver_max_rel_err": data["analytical_solver_verification"]["max_relative_error"],
                    }
                )
            if args.machine.strip().lower() == "all":
                summary = build_and_write_structural_fea_summary(root=root, write=bool(args.write))
                return _emit(
                    {
                        "status": summary["overall_status"],
                        "written": bool(args.write),
                        "machine_count": len(summary["machines"]),
                        "solver_max_rel_err": summary["analytical_solver_verification"]["max_relative_error"],
                    }
                )
            if args.write:
                raise ValueError("--write requires --machine all")
            res = run_machine_frame_fea(args.machine, root=root)
            return _emit(res, code=0 if res["status"] == "pass" else 1)

        if args.command == "assembly-guide":
            if args.check:
                return _emit(check_assembly_guides(root=root))
            if args.write:
                data = write_assembly_guides(root=root)
                return _emit({"status": "written", "totals": data["totals"]})
            data = build_assembly_guides_summary(root=root)
            if args.machine:
                mid = args.machine.strip().lower()
                if mid == "btp_test_rig":
                    return _emit(data["btp_test_rig"])
                match = next((m for m in data["machines"] if m["machine_id"] == mid), None)
                if match is None:
                    raise KeyError(f"Unknown residential assembly guide machine {args.machine!r}")
                return _emit(match)
            return _emit(data)

    except (ValidationError, SchemaValidationError, KeyError, ValueError, FileNotFoundError) as exc:
        print(json.dumps({"error": str(exc)}, indent=2), file=sys.stderr)
        return 2

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
