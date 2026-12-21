#!/usr/bin/env python3
"""Build the complete fail-closed M08 Zero-Electronics Mechanical Table Bench-Prototype Fabrication Pack.

1. Regenerates & validates ``machines/m08/bench-prototype-pack.json`` and
   ``docs/M08_BENCH_PROTOTYPE.md``.
2. Exports exploded isometric/front/side SVG+PNG drawings, 6 subassembly
   isometric drawings, full + subassembly STEP files, 19 multi-layer R2010
   CNC/router DXF files, all 26 PrusaSlicer-verified printable STLs, CSV cut
   & fastener lists, and ``pack_manifest.json`` under ``builds/m08_bench_pack/``.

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

from diaper_machines.bench_pack import main as bench_pack_main  # noqa: E402
from diaper_machines.core.exploded import export_m08_fabrication_pack  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build M08 zero-electronics bench-prototype drawings and fail-closed fabrication pack.")
    parser.add_argument("--out-dir", type=Path, default=ROOT / "builds" / "m08_bench_pack", help="Output pack directory")
    parser.add_argument("--diaper-mode", default="standard_tabbed", choices=("standard_tabbed", "indexed_cassette"))
    parser.add_argument("--skip-slicer", action="store_true", help="Skip headless PrusaSlicer STL verification")
    args = parser.parse_args(argv)

    if bench_pack_main(["--machine", "m08", "--generate"]) != 0:
        return 2
    if bench_pack_main(["--machine", "m08", "--check"]) != 0:
        return 2

    manifest = export_m08_fabrication_pack(
        root=ROOT,
        out_dir=args.out_dir,
        diaper_mode=args.diaper_mode,
        run_slicer_audit=(not args.skip_slicer),
        render_subassembly_views=True,
    )
    print(json.dumps({"status": "built", "out_dir": str(args.out_dir), "counts": manifest["counts"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
