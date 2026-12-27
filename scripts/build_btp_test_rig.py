#!/usr/bin/env python3
"""Build the complete fail-closed BTP-01..BTP-08 Bench-Test Qualification Rig fabrication pack.

Exports STEP, multi-layer R2010 DXF, PrusaSlicer-verified STL, CSV cut-list,
and orthographic + exploded R1-R6 engineering drawings under gitignored
``builds/btp_test_rig/``.

Status boundary: strictly simulation-only hobby engineering tooling
(simulation_only=True, physical_operation_authorized=False, manufacturing_release=False).
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.test_rig.btp_rig_cad import export_btp_test_rig_pack  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build the BTP-01..BTP-08 Bench-Test Qualification Rig CAD pack.")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory (default: builds/btp_test_rig)")
    parser.add_argument("--skip-slicer", action="store_true", help="Skip headless PrusaSlicer STL audit")
    args = parser.parse_args(argv)

    manifest = export_btp_test_rig_pack(
        root=ROOT,
        out_dir=args.out_dir,
        run_slicer_audit=not args.skip_slicer,
        render_subassembly_views=True,
    )
    print(
        json.dumps(
            {
                "status": "built",
                "portable_rig_mass_kg": manifest["portable_rig_mass_kg"],
                "total_kit_mass_with_deadweights_kg": manifest["total_kit_mass_with_deadweights_kg"],
                "connectivity_components": manifest["connectivity_components"],
                "floor_clip_count": manifest["floor_clip_count"],
                "interference_count": manifest["interference_count"],
                "counts": manifest["counts"],
                "deck_fit_all_pass": all(v["fit_pass"] for v in manifest["deck_fit_verification"].values()),
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
