#!/usr/bin/env python3
"""Collect floating-base MuJoCo 4.1.0 home-use stability & wall-anchor telemetry
across all home-plausible machines in ONE Python process, write
``builds/home_use_telemetry.json``, and optionally regenerate ``machines/home-fit-summary.json``
and ``docs/HOME_FIT.md``.

Status boundary: strictly simulation-only agent-run analyses pending owner review.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.sim.home_scenarios import (  # noqa: E402
    COMMERCIAL_ONLY_MACHINES,
    HOME_PLAUSIBLE_MACHINES,
    run_floating_base_stability_probe,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run floating-base MuJoCo home stability probes.")
    parser.add_argument(
        "--out",
        type=Path,
        default=ROOT / "builds" / "home_use_telemetry.json",
        help="Output telemetry JSON path",
    )
    parser.add_argument("--machines", nargs="*", default=None, help="Optional subset of machine IDs")
    parser.add_argument("--phantom-size", default="toddler_p95", help="Nonliving phantom profile (default: toddler_p95)")
    args = parser.parse_args(argv)

    mids = tuple(m.lower() for m in args.machines) if args.machines else tuple(sorted(HOME_PLAUSIBLE_MACHINES + COMMERCIAL_ONLY_MACHINES))
    t_start = time.perf_counter()
    results = {}
    for mid in mids:
        t0 = time.perf_counter()
        res = run_floating_base_stability_probe(mid, phantom_size=args.phantom_size, root=ROOT)
        results[mid] = res
        dt = time.perf_counter() - t0
        if res["stability_scope"] == "floating_base_home_sim":
            print(
                f"{mid.upper()}: slide={res['slide_threshold_n']:.1f}N ({res['weakest_slide_direction']}) "
                f"tip={res['tip_threshold_n']:.1f}N ({res['weakest_tip_direction']}) "
                f"lean={res['edge_lean_max_tilt_deg']:.2f}deg ({'PASS' if res['edge_lean_pass'] else 'FAIL'}) ({dt:.1f}s)",
                flush=True,
            )
        elif res["stability_scope"] == "wall_stud_french_cleat_sim":
            print(
                f"{mid.upper()}: WALL shear={res['total_vertical_shear_n']:.1f}N "
                f"(analytic={res['analytic_vertical_shear_n']:.1f}N) "
                f"upper_cleat_pullout={res['upper_cleat_pullout_n']:.1f}N "
                f"per_bolt_pullout={res['per_upper_lag_bolt_pullout_n']:.1f}N ({dt:.1f}s)",
                flush=True,
            )
        else:
            print(f"{mid.upper()}: {res['stability_scope']} ({dt:.1f}s)", flush=True)

    from diaper_machines import STATUS_BOUNDARY
    from diaper_machines.sim.home_scenarios import (
        CAREGIVER_BUMP_REFERENCE_N,
        CAREGIVER_LEAN_DOWN_N,
        CAREGIVER_LEAN_LATERAL_N,
        EDGE_LEAN_MAX_TILT_DEG,
        HOME_FLOOR_MU_HIGH_GRIP,
        HOME_FLOOR_MU_SILICONE,
        HOME_FLOOR_MU_SMOOTH,
        HOME_SCENARIOS_SCHEMA,
        SLIDE_DISPLACEMENT_THRESHOLD_MM,
        TIP_TILT_THRESHOLD_DEG,
    )

    payload = {
        "schema": HOME_SCENARIOS_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(STATUS_BOUNDARY),
        "assumptions": {
            "phantom_size": args.phantom_size,
            "smooth_floor_mu": HOME_FLOOR_MU_SMOOTH,
            "high_grip_tip_mu": HOME_FLOOR_MU_HIGH_GRIP,
            "silicone_feet_mu": HOME_FLOOR_MU_SILICONE,
            "caregiver_bump_reference_n": CAREGIVER_BUMP_REFERENCE_N,
            "caregiver_lean_down_n": CAREGIVER_LEAN_DOWN_N,
            "caregiver_lean_lateral_n": CAREGIVER_LEAN_LATERAL_N,
            "slide_threshold_mm": SLIDE_DISPLACEMENT_THRESHOLD_MM,
            "tip_threshold_deg": TIP_TILT_THRESHOLD_DEG,
            "edge_lean_max_tilt_deg": EDGE_LEAN_MAX_TILT_DEG,
        },
        "machines": results,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Wrote {args.out} ({len(results)} machines) in {time.perf_counter() - t_start:.1f}s", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
