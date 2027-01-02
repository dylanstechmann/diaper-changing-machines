#!/usr/bin/env python3
"""Zero-dependency offline bundle & GitHub Pages workflow integrity verifier.

Checks:
1. Required tracked web explorer files exist (`index.html`, `gallery-manifest.json`,
   vendored `vendor/model-viewer.min.js`, all 10/10 `schematics/*_safety_schematic.svg`).
2. `web/index.html` contains zero external CDN/network `<script>` or `<link>` URLs
   (100% offline/static GitHub Pages safe) and every local relative `src`/`href`
   referenced in HTML tags resolves under `web/`.
3. `web/gallery-manifest.json` passes strict JSON, honest `status_boundary`,
   zero host-path leaks, zero forbidden currency strings, and matches 14 machines,
   10 bench packs (7 Tier A + 3 Tier B), 10 safety schematics, 30/30 virtual rehearsals,
   closed-loop sim summary, and 30 OSMesa rollouts.
4. When `--strict-assets` is passed (used locally after `build_gallery.py` +
   `render_sim_rollouts.py` and in `.github/workflows/pages-web-explorer.yml` prior
   to Pages upload), every relative asset path referenced in `web/gallery-manifest.json`
   (GLBs, views, exploded GLBs, test-rig GLBs, rollout WebPs/posters/strips) MUST
   exist as a non-empty file under `web/`.
5. Every `uses:` action in `.github/workflows/pages-web-explorer.yml` and
   `.github/workflows/machines-cad-sim.yml` is pinned to a full 40-hex commit SHA.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import sys
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from diaper_machines.assembly_guide import validate_assembly_guides_summary  # noqa: E402
from diaper_machines.bench_pack_common import _verify_nested_unmeasured  # noqa: E402
from diaper_machines.closed_loop_ledger import validate_closed_loop_sim_summary  # noqa: E402
from diaper_machines.dfm_ledger import (  # noqa: E402
    validate_sheet_nesting_summary,
    validate_structural_fea_summary,
)
from diaper_machines.ledger import (  # noqa: E402
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
)
from diaper_machines.schemas import BENCH_PACK_MACHINES, validate_status_boundary  # noqa: E402
from diaper_machines.stress_resilience_ledger import (  # noqa: E402
    validate_stress_resilience_summary,
    validate_tolerance_audit_summary,
)
from diaper_machines.workshop_bom import validate_workshop_rollup  # noqa: E402

EXPECTED_SCHEMATIC_IDS: tuple[str, ...] = tuple(sorted(BENCH_PACK_MACHINES))
EXTERNAL_URL_ATTR_RE = re.compile(r"""(?:src|href)\s*=\s*["'](https?://|//)([^"']+)["']""", re.IGNORECASE)
CSS_EXTERNAL_URL_RE = re.compile(
    r"""(?:url\(\s*["']?|@import\s+["']?)(https?://|//)""",
    re.IGNORECASE,
)
LOCAL_ASSET_ATTR_RE = re.compile(
    r"""<(?:script|link|img)[^>]+(?:src|href)\s*=\s*["']([^"']+)["']""",
    re.IGNORECASE,
)
SAFE_REL_ASSET_RE = re.compile(r"^[A-Za-z0-9_./-]+$")
USES_ACTION_RE = re.compile(r"""^\s*(?:-\s*)?uses:\s*([^\s#]+)""", re.MULTILINE)
SHA_PIN_RE = re.compile(r"""^[^@]+@[0-9a-f]{40}$""")


def _collect_manifest_asset_paths(manifest: dict[str, Any]) -> list[str]:
    """Collect every relative asset path referenced inside ``gallery-manifest.json``."""
    paths: list[str] = []

    def _add(p: Any) -> None:
        if isinstance(p, str) and p.strip():
            paths.append(p.strip())

    for m in manifest.get("machines", []):
        assets = m.get("assets", {})
        _add(assets.get("default_glb"))
        _add(assets.get("keepout_glb"))
        _add(assets.get("exploded_glb"))
        for v in (assets.get("views") or {}).values():
            _add(v)
        for ph in m.get("phases") or []:
            _add(ph.get("glb"))
        bp = m.get("bench_pack")
        if isinstance(bp, dict):
            for v in (bp.get("exploded_views") or {}).values():
                _add(v)
            for v in (bp.get("subassembly_views") or {}).values():
                _add(v)
            _add(bp.get("sheet_nesting_svg"))
            _add(bp.get("frame_fea_svg"))

    sw_rig = manifest.get("safety_wiring_and_test_rig") or {}
    for nl in (sw_rig.get("schematics") or {}).values():
        _add(nl.get("svg_path"))
    rig_assets = (sw_rig.get("test_rig") or {}).get("assets") or {}
    _add(rig_assets.get("assembled_glb"))
    _add(rig_assets.get("exploded_glb"))
    _add(rig_assets.get("sheet_nesting_svg"))
    for v in (rig_assets.get("views") or {}).values():
        _add(v)

    sr = manifest.get("sim_rollouts") or {}
    for r in sr.get("rollouts") or []:
        _add(r.get("webp"))
        _add(r.get("poster_png"))
        _add(r.get("strip_png"))

    # Deduplicate preserving order
    seen: set[str] = set()
    uniq: list[str] = []
    for p in paths:
        if p not in seen:
            seen.add(p)
            uniq.append(p)
    return uniq


def _verify_nested_manifest_boundaries(obj: Any, *, path: str = "$") -> None:
    """Recursively verify every nested status_boundary and simulation_rehearsal_only flag in gallery-manifest.json."""
    if isinstance(obj, dict):
        if "status_boundary" in obj:
            validate_status_boundary(obj["status_boundary"], require_all=True)
        if "simulation_rehearsal_only" in obj and obj["simulation_rehearsal_only"] is not True:
            raise ValueError(
                f"gallery-manifest.json {path}.simulation_rehearsal_only must be True, got {obj['simulation_rehearsal_only']!r}"
            )
        for key, val in obj.items():
            _verify_nested_manifest_boundaries(val, path=f"{path}.{key}")
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            _verify_nested_manifest_boundaries(item, path=f"{path}[{idx}]")


def verify_workflow_sha_pinning(workflow_paths: list[Path]) -> list[str]:
    """Verify every GitHub Actions ``uses:`` reference is pinned to a 40-hex commit SHA."""
    checked: list[str] = []
    for wf in workflow_paths:
        if not wf.is_file():
            raise FileNotFoundError(f"Missing required workflow file: {wf}")
        text = wf.read_text(encoding="utf-8")
        matches = USES_ACTION_RE.findall(text)
        if not matches:
            raise ValueError(f"{wf.name}: no 'uses:' actions found")
        for ref in matches:
            if ref.startswith("./"):
                continue
            if not SHA_PIN_RE.match(ref):
                raise ValueError(
                    f"{wf.name}: GitHub Action {ref!r} is not pinned to a 40-char commit SHA"
                )
            checked.append(f"{wf.name}:{ref}")
    return checked


def verify_web_bundle(
    *,
    root: Path | None = None,
    web_dir: Path | None = None,
    strict_assets: bool = False,
    check_workflows: bool = True,
) -> dict[str, Any]:
    """Verify static explorer bundle integrity, offline readiness, and workflow SHA pinning."""
    base_root = root or ROOT
    wdir = web_dir or (base_root / "web")

    index_path = wdir / "index.html"
    manifest_path = wdir / "gallery-manifest.json"
    vendor_js = wdir / "vendor" / "model-viewer.min.js"

    for req in (index_path, manifest_path, vendor_js):
        if not req.is_file() or req.stat().st_size == 0:
            raise FileNotFoundError(f"Missing or empty required static web file: {req}")

    # 1. Inspect web/index.html for offline safety, local refs, and currency/path leaks
    html = index_path.read_text(encoding="utf-8")
    ext_hits = EXTERNAL_URL_ATTR_RE.findall(html)
    if ext_hits:
        raise ValueError(f"web/index.html contains forbidden external src/href URLs: {ext_hits[:3]}")
    css_ext_hits = CSS_EXTERNAL_URL_RE.findall(html)
    if css_ext_hits:
        raise ValueError(f"web/index.html contains forbidden external CSS url()/@import references: {css_ext_hits[:3]}")
    validate_no_host_paths(html, source="web/index.html")
    validate_no_currency(html, source="web/index.html")

    wdir_resolved = wdir.resolve()
    for ref in LOCAL_ASSET_ATTR_RE.findall(html):
        if not ref or ref.startswith(("#", "mailto:")) or "${" in ref:
            continue
        if ref.lower().startswith(("data:", "javascript:", "vbscript:")):
            raise ValueError(f"web/index.html contains forbidden URI scheme in asset tag: {ref!r}")
        clean_ref = ref.split("?", 1)[0].split("#", 1)[0]
        if not clean_ref:
            continue
        target = (wdir_resolved / clean_ref).resolve()
        if not target.is_relative_to(wdir_resolved) or not target.is_file():
            raise FileNotFoundError(f"web/index.html references missing or out-of-root local file: {ref!r}")

    # 2. Verify all 10/10 tracked vector safety schematics exist and are non-empty XML SVGs
    for mid in EXPECTED_SCHEMATIC_IDS:
        svg_p = wdir / "schematics" / f"{mid}_safety_schematic.svg"
        if not svg_p.is_file() or svg_p.stat().st_size < 1024:
            raise FileNotFoundError(f"Missing or truncated vector schematic: {svg_p}")

    # 3. Validate gallery-manifest.json structure, status boundary, and honesty invariants
    manifest = loads_strict_json(manifest_path.read_text(encoding="utf-8"), source="web/gallery-manifest.json")
    validate_status_boundary(manifest.get("status_boundary", {}))
    validate_no_host_paths(manifest, source="web/gallery-manifest.json")
    validate_no_currency(manifest, source="web/gallery-manifest.json")
    _verify_nested_manifest_boundaries(manifest)
    _verify_nested_unmeasured(manifest, mid="gallery-manifest")

    if int(manifest.get("machine_count", 0)) != 14 or len(manifest.get("machines", [])) != 14:
        raise ValueError(f"Expected 14 machines in gallery-manifest.json, got {manifest.get('machine_count')}")
    if sorted(manifest.get("bench_pack_machine_ids", [])) != list(EXPECTED_SCHEMATIC_IDS):
        raise ValueError(
            f"Expected 10 bench packs {list(EXPECTED_SCHEMATIC_IDS)}, got {manifest.get('bench_pack_machine_ids')}"
        )
    sw_rig = manifest.get("safety_wiring_and_test_rig") or {}
    if sorted(sw_rig.get("schematic_machine_ids", [])) != list(EXPECTED_SCHEMATIC_IDS):
        raise ValueError(
            f"gallery-manifest.json schematic_machine_ids mismatch: expected {list(EXPECTED_SCHEMATIC_IDS)}, "
            f"got {sw_rig.get('schematic_machine_ids')}"
        )
    validate_status_boundary(sw_rig.get("status_boundary", {}))
    if sw_rig.get("simulation_rehearsal_only") is not True or sw_rig.get("hardware_status") != "unmeasured":
        raise ValueError("gallery-manifest.json safety_wiring_and_test_rig must enforce simulation_rehearsal_only=True & unmeasured")
    schematics_map = sw_rig.get("schematics") or {}
    for mid in EXPECTED_SCHEMATIC_IDS:
        nl = schematics_map.get(mid) or {}
        exp_svg = f"schematics/{mid}_safety_schematic.svg"
        if nl.get("svg_path") != exp_svg:
            raise ValueError(f"gallery-manifest.json schematic[{mid}].svg_path expected {exp_svg!r}, got {nl.get('svg_path')!r}")
        if nl.get("hardware_status") != "unmeasured":
            raise ValueError(f"gallery-manifest.json schematic[{mid}].hardware_status must remain 'unmeasured'")
    reh = sw_rig.get("mujoco_virtual_rehearsals") or {}
    expected_checks = 3 * len(EXPECTED_SCHEMATIC_IDS)
    reh_machines = reh.get("machines") or {}
    if (
        reh.get("simulation_rehearsal_only") is not True
        or reh.get("hardware_status") != "unmeasured"
        or reh.get("passed_checks") != expected_checks
        or reh.get("total_checks") != expected_checks
        or sorted(reh_machines.keys()) != list(EXPECTED_SCHEMATIC_IDS)
    ):
        raise ValueError(
            f"gallery-manifest.json mujoco_virtual_rehearsals must report {expected_checks}/{expected_checks} unmeasured checks "
            f"across {list(EXPECTED_SCHEMATIC_IDS)}; got simulation_rehearsal_only={reh.get('simulation_rehearsal_only')!r}, "
            f"hardware_status={reh.get('hardware_status')!r}, checks={reh.get('passed_checks')}/{reh.get('total_checks')}, "
            f"machines={sorted(reh_machines.keys())}"
        )
    for mid in EXPECTED_SCHEMATIC_IDS:
        mrec = reh_machines.get(mid) or {}
        if mrec.get("overall_rehearsal_status") != "pass":
            raise ValueError(
                f"gallery-manifest.json mujoco_virtual_rehearsals[{mid}].overall_rehearsal_status must be 'pass', "
                f"got {mrec.get('overall_rehearsal_status')!r}"
            )
        for rname, rec in (mrec.get("rehearsals") or {}).items():
            if rec.get("rehearsal_status") != "pass":
                raise ValueError(
                    f"gallery-manifest.json mujoco_virtual_rehearsals[{mid}].{rname}.rehearsal_status must be 'pass', "
                    f"got {rec.get('rehearsal_status')!r}"
                )

    if "closed_loop_sim" not in manifest:
        raise ValueError("gallery-manifest.json missing closed_loop_sim summary")
    validate_closed_loop_sim_summary(manifest["closed_loop_sim"])

    if "stress_resilience" not in manifest:
        raise ValueError("gallery-manifest.json missing stress_resilience summary")
    validate_stress_resilience_summary(manifest["stress_resilience"])

    if "tolerance_audit" not in manifest:
        raise ValueError("gallery-manifest.json missing tolerance_audit summary")
    validate_tolerance_audit_summary(manifest["tolerance_audit"])

    if "workshop_rollup" not in manifest:
        raise ValueError("gallery-manifest.json missing workshop_rollup summary")
    validate_workshop_rollup(manifest["workshop_rollup"])

    if "sheet_nesting" not in manifest:
        raise ValueError("gallery-manifest.json missing sheet_nesting summary")
    validate_sheet_nesting_summary(manifest["sheet_nesting"], root=base_root)

    if "structural_fea" not in manifest:
        raise ValueError("gallery-manifest.json missing structural_fea summary")
    validate_structural_fea_summary(manifest["structural_fea"], root=base_root)

    if "assembly_guides" not in manifest:
        raise ValueError("gallery-manifest.json missing assembly_guides summary")
    validate_assembly_guides_summary(manifest["assembly_guides"], root=base_root)

    btp_q = manifest.get("btp_qualification") or {}
    if (
        int(btp_q.get("machine_count", 0)) != len(EXPECTED_SCHEMATIC_IDS)
        or btp_q.get("hardware_status") != "unmeasured"
        or btp_q.get("bench_measurements") != []
    ):
        raise ValueError("gallery-manifest.json missing valid unmeasured 10/10 btp_qualification registry")

    sr = manifest.get("sim_rollouts") or {}
    rollouts = sr.get("rollouts") or []
    expected_rollouts = 3 * len(EXPECTED_SCHEMATIC_IDS)
    if len(rollouts) != expected_rollouts:
        raise ValueError(
            f"gallery-manifest.json expected {expected_rollouts} OSMesa sim_rollouts entries "
            f"(10 residential machines x 3 scenarios), got {len(rollouts)}"
        )

    # 4. Collect and optionally strictly verify every generated asset path
    all_assets = _collect_manifest_asset_paths(manifest)
    missing_assets: list[str] = []
    for rel in all_assets:
        if (
            not SAFE_REL_ASSET_RE.match(rel)
            or rel.startswith("/")
            or ".." in Path(rel).parts
        ):
            raise ValueError(f"Unsafe relative asset path in gallery-manifest.json: {rel!r}")
        p = wdir_resolved / rel
        resolved_p = p.resolve()
        if not resolved_p.is_relative_to(wdir_resolved):
            raise ValueError(f"Asset path escapes web root via symlink or traversal: {rel!r}")
        if not resolved_p.is_file() or resolved_p.stat().st_size == 0:
            missing_assets.append(rel)

    if strict_assets and missing_assets:
        sample = ", ".join(missing_assets[:8])
        raise FileNotFoundError(
            f"Strict web bundle check failed: {len(missing_assets)} missing asset(s) under {wdir}: {sample}"
        )

    # Tracked schematics must ALWAYS exist even without --strict-assets
    missing_tracked = [p for p in missing_assets if p.startswith(("schematics/", "vendor/"))]
    if missing_tracked:
        raise FileNotFoundError(f"Missing tracked web assets: {missing_tracked}")

    pinned_actions: list[str] = []
    if check_workflows:
        wf_dir = base_root / ".github" / "workflows"
        pinned_actions = verify_workflow_sha_pinning(
            [
                wf_dir / "pages-web-explorer.yml",
                wf_dir / "machines-cad-sim.yml",
            ]
        )

    return {
        "status": "verified",
        "strict_assets": bool(strict_assets),
        "machine_count": len(manifest["machines"]),
        "bench_pack_count": len(manifest["bench_pack_machine_ids"]),
        "schematic_count": len(sw_rig["schematic_machine_ids"]),
        "rollout_count": len((manifest.get("sim_rollouts") or {}).get("rollouts") or []),
        "total_referenced_assets": len(all_assets),
        "missing_generated_assets": len(missing_assets),
        "pinned_workflow_actions": len(pinned_actions),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Verify static web explorer bundle & Pages workflow integrity.")
    parser.add_argument("--web-dir", type=Path, default=None, help="Path to web directory (default: <repo>/web)")
    parser.add_argument(
        "--strict-assets",
        action="store_true",
        help="Require all generated GLBs, orthographic views, and OSMesa rollouts in web/assets/ to exist.",
    )
    parser.add_argument(
        "--skip-workflows",
        action="store_true",
        help="Skip GitHub Actions SHA-pinning verification.",
    )
    args = parser.parse_args(argv)
    res = verify_web_bundle(
        root=ROOT,
        web_dir=args.web_dir,
        strict_assets=args.strict_assets,
        check_workflows=not args.skip_workflows,
    )
    print(
        f"[verify_web_bundle] status={res['status']} strict={res['strict_assets']} "
        f"machines={res['machine_count']} packs={res['bench_pack_count']} "
        f"schematics={res['schematic_count']} rollouts={res['rollout_count']} "
        f"assets={res['total_referenced_assets']} (missing={res['missing_generated_assets']}) "
        f"pinned_actions={res['pinned_workflow_actions']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
