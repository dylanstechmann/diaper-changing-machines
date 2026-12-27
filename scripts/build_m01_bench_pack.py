#!/usr/bin/env python3
"""Build the complete fail-closed M01 Full Normalized 3-DOF Gantry Bench-Prototype Pack.

1. Regenerates & validates ``machines/m01/bench-prototype-pack.json`` and
   ``docs/M01_BENCH_PROTOTYPE.md``.
2. Exports exploded isometric/front/side SVG+PNG drawings, 6 subassembly
   isometric drawings, 7 STEP files, 22 multi-layer R2010 CNC/laser DXF files,
   all PrusaSlicer-verified printable STLs, CSV cut & fastener schedules, and
   ``pack_manifest.json`` under ``builds/m01_bench_pack/``.

Status boundary: personal hobby & AI-assisted simulation-only study
(``simulation_only: true``, ``physical_operation_authorized: false``,
``manufacturing_release: false``).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.bench_pack_m01 import validate_m01_bench_pack, write_m01_bench_pack  # noqa: E402
from diaper_machines.core.exploded import export_m01_fabrication_pack  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build M01 Full Normalized 3-DOF Gantry bench-prototype drawings and fail-closed fabrication pack.")
    parser.add_argument("--out-dir", type=Path, default=ROOT / "builds" / "m01_bench_pack", help="Output pack directory")
    parser.add_argument("--diaper-mode", default="standard_tabbed", choices=("standard_tabbed", "indexed_cassette"))
    parser.add_argument("--skip-slicer", action="store_true", help="Skip headless PrusaSlicer STL verification")
    args = parser.parse_args(argv)

    pack = write_m01_bench_pack(ROOT)
    validate_m01_bench_pack(pack, root=ROOT)

    manifest = export_m01_fabrication_pack(
        root=ROOT,
        out_dir=args.out_dir,
        diaper_mode=args.diaper_mode,
        run_slicer_audit=(not args.skip_slicer),
        render_subassembly_views=True,
    )
    resolved_out = args.out_dir.resolve()
    try:
        display_out = resolved_out.relative_to(ROOT).as_posix()
    except ValueError:
        display_out = resolved_out.name
    print(json.dumps({"status": "built", "machine_id": "m01", "out_dir": display_out, "counts": manifest["counts"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
