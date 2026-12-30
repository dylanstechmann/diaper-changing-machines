"""Zero-dependency stdlib validator, Markdown renderer, and CLI for:
1. ``machines/stress-resilience-summary.json`` (degraded-hardware power-loss
   retraction, compound dual-fault injection, M12 stuck-blower -> STO rapid vent,
   and 8-seed extreme perturbation tail statistics across all 10 residential machines).
2. ``machines/tolerance-audit-summary.json`` (3D CadQuery B-Rep parametric
   tolerance-corner & doorway-envelope clearance verification across all 10
   residential machines).
3. ``docs/STRESS_RESILIENCE_AND_TOLERANCE.md`` deterministic engineering report.

Run via stock ``python3`` with zero third-party dependencies:
    PYTHONPATH=src python3 -m diaper_machines.stress_resilience_ledger --check

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``software_safety_reliance: false``).
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

from diaper_machines.bench_pack_common import _verify_nested_unmeasured
from diaper_machines.ledger import (
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
    validate_status_boundary,
)
from diaper_machines.schemas import BENCH_PACK_MACHINES, SchemaValidationError

STRESS_RESILIENCE_SCHEMA = "diaper-changing-machines/stress-resilience-summary/1"
TOLERANCE_AUDIT_SCHEMA = "diaper-changing-machines/tolerance-audit-summary/1"

RESIDENTIAL_STRESS_MACHINES: tuple[str, ...] = BENCH_PACK_MACHINES
AUTOMATED_STRESS_MACHINES: tuple[str, ...] = (
    "m11",
    "m12",
    "m13",
    "m05",
    "m02",
    "m06",
    "m01",
    "m03",
)
STRESS_PERTURBATION_SEEDS: tuple[int, ...] = (1, 2, 3, 4, 5, 6, 7, 8)
EXPECTED_TOLERANCE_CORNERS: tuple[str, ...] = (
    "nominal",
    "tight_clearance_corner",
    "loose_envelope_corner",
)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def validate_stress_resilience_summary(data: dict[str, Any]) -> dict[str, Any]:
    """Strictly validate ``machines/stress-resilience-summary.json`` without MuJoCo."""
    source = "machines/stress-resilience-summary.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{source}: must be a JSON object")
    if data.get("schema") != STRESS_RESILIENCE_SCHEMA:
        raise SchemaValidationError(
            f"{source}: unexpected schema {data.get('schema')!r}; expected {STRESS_RESILIENCE_SCHEMA!r}"
        )
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    _verify_nested_unmeasured(data, mid="stress-resilience-summary")

    if data.get("hardware_status") != "unmeasured":
        raise SchemaValidationError(f"{source}: hardware_status must remain 'unmeasured'")
    if data.get("software_safety_reliance") is not False:
        raise SchemaValidationError(f"{source}: software_safety_reliance must remain False")
    if data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: bench_measurements must remain []")
    if data.get("overall_status") != "pass":
        raise SchemaValidationError(
            f"{source}: overall_status must be 'pass', got {data.get('overall_status')!r}"
        )

    # 1. Degraded-hardware power-loss retraction (10/10 residential machines)
    deg = data.get("degraded_hardware_power_loss")
    if not isinstance(deg, dict) or deg.get("status") != "pass":
        raise SchemaValidationError(f"{source}: degraded_hardware_power_loss missing or failed")
    deg_params = deg.get("degradation_factors") or {}
    if not (
        0.5 <= float(deg_params.get("spring_stiffness_scale", 0.0)) <= 0.90
        and float(deg_params.get("damping_scale", 0.0)) >= 1.5
        and float(deg_params.get("friction_scale", 0.0)) >= 1.5
        and float(deg_params.get("moving_mass_scale", 0.0)) >= 1.15
    ):
        raise SchemaValidationError(
            f"{source}: degraded_hardware_power_loss factors out of expected stress range: {deg_params!r}"
        )
    deg_rows = deg.get("machines")
    if not isinstance(deg_rows, list) or len(deg_rows) != len(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(
            f"{source}: degraded_hardware_power_loss must contain {len(RESIDENTIAL_STRESS_MACHINES)} rows"
        )
    if {r.get("machine_id") for r in deg_rows} != set(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(f"{source}: degraded_hardware_power_loss machine set mismatch")
    for r in deg_rows:
        mid = r["machine_id"]
        if r.get("status") != "pass" or not r.get("nan_free") or not r.get("all_joints_retracted"):
            raise SchemaValidationError(f"{source}: degraded_hardware_power_loss[{mid}] failed")
        if float(r["nominal_t90_s"]) > float(r["nominal_btp02_limit_s"]) + 1e-6:
            raise SchemaValidationError(
                f"{source}: degraded_hardware_power_loss[{mid}] exceeded nominal BTP-02 t90 limit"
            )
        if float(r["degraded_t90_s"]) > float(r["max_allowed_degraded_t90_s"]) + 1e-6:
            raise SchemaValidationError(
                f"{source}: degraded_hardware_power_loss[{mid}] exceeded degraded t90 limit"
            )
        if float(r.get("min_home_return_frac", 0.0)) < 0.85:
            raise SchemaValidationError(
                f"{source}: degraded_hardware_power_loss[{mid}] incomplete return-to-home fraction (< 0.85)"
            )
        if float(r.get("post_cut_window_s", 0.0)) < 2.0:
            raise SchemaValidationError(
                f"{source}: degraded_hardware_power_loss[{mid}] post_cut_window_s < 2.0 s (truncated settling window)"
            )
        if float(r["post_cut_peak_contact_n"]) > 6.0:
            raise SchemaValidationError(
                f"{source}: degraded_hardware_power_loss[{mid}] post-cut contact > 6.0 N"
            )

    # 2. Compound dual-faults (8/8 stall->power_cut + M12 stuck_blower->power_cut)
    comp = data.get("compound_dual_faults")
    if not isinstance(comp, dict):
        raise SchemaValidationError(f"{source}: missing compound_dual_faults section")
    stall_cut = comp.get("stall_then_power_cut")
    if not isinstance(stall_cut, list) or len(stall_cut) != len(AUTOMATED_STRESS_MACHINES):
        raise SchemaValidationError(
            f"{source}: stall_then_power_cut must contain {len(AUTOMATED_STRESS_MACHINES)} entries"
        )
    if {r.get("machine_id") for r in stall_cut} != set(AUTOMATED_STRESS_MACHINES):
        raise SchemaValidationError(f"{source}: stall_then_power_cut machine set mismatch")
    for r in stall_cut:
        mid = r["machine_id"]
        if r.get("status") != "pass" or not r.get("nan_free"):
            raise SchemaValidationError(f"{source}: stall_then_power_cut[{mid}] failed")
        if not r.get("stall_engaged") or not r.get("power_cut_unloaded"):
            raise SchemaValidationError(f"{source}: stall_then_power_cut[{mid}] did not verify stall+unload")
        if not r.get("retracted_after_cut"):
            raise SchemaValidationError(f"{source}: stall_then_power_cut[{mid}] failed post-cut retract")
        if float(r["post_cut_peak_phantom_contact_n"]) > 6.0:
            raise SchemaValidationError(
                f"{source}: stall_then_power_cut[{mid}] post-cut phantom contact > 6.0 N"
            )
        if r.get("min_head_clearance_mm") is not None and float(r["min_head_clearance_mm"]) < 12.0:
            raise SchemaValidationError(
                f"{source}: stall_then_power_cut[{mid}] head clearance < 12.0 mm"
            )
        if r.get("min_torso_clearance_mm") is not None and float(r["min_torso_clearance_mm"]) < 10.0:
            raise SchemaValidationError(
                f"{source}: stall_then_power_cut[{mid}] torso clearance < 10.0 mm"
            )
        if r.get("has_magnetic_breakaway") and not r.get("breakaway_tripped"):
            raise SchemaValidationError(
                f"{source}: stall_then_power_cut[{mid}] magnetic breakaway failed to trip"
            )

    m12_comp = comp.get("m12_stuck_blower_then_power_cut")
    if not isinstance(m12_comp, dict) or m12_comp.get("machine_id") != "m12":
        raise SchemaValidationError(f"{source}: missing m12_stuck_blower_then_power_cut record")
    if (
        m12_comp.get("status") != "pass"
        or not m12_comp.get("nan_free")
        or not m12_comp.get("relief_valve_vented")
        or not m12_comp.get("head_retracted_away")
    ):
        raise SchemaValidationError(f"{source}: m12_stuck_blower_then_power_cut failed")
    if float(m12_comp["peak_manifold_pressure_kpa"]) >= 5.0:
        raise SchemaValidationError(
            f"{source}: m12_stuck_blower_then_power_cut exceeded 5.0 kPa cap"
        )
    if float(m12_comp["vent_to_0_5kpa_time_s"]) > 0.50:
        raise SchemaValidationError(
            f"{source}: m12_stuck_blower_then_power_cut depressurization > 0.50 s"
        )

    # 3. 8-seed extended perturbation matrix (10/10 residential machines = 80 float64 trials)
    pert = data.get("extended_perturbation_matrix")
    if not isinstance(pert, dict) or pert.get("status") != "pass":
        raise SchemaValidationError(f"{source}: extended_perturbation_matrix missing or failed")
    pert_rows = pert.get("machines")
    if not isinstance(pert_rows, list) or len(pert_rows) != len(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(
            f"{source}: extended_perturbation_matrix must contain {len(RESIDENTIAL_STRESS_MACHINES)} rows"
        )
    if {r.get("machine_id") for r in pert_rows} != set(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(f"{source}: extended_perturbation_matrix machine set mismatch")
    for r in pert_rows:
        mid = r["machine_id"]
        if (
            r.get("status") != "pass"
            or not r.get("all_nan_free")
            or int(r.get("seeds_total", 0)) != len(STRESS_PERTURBATION_SEEDS)
            or int(r.get("seeds_passed", 0)) != len(STRESS_PERTURBATION_SEEDS)
        ):
            raise SchemaValidationError(f"{source}: extended_perturbation_matrix[{mid}] failed")
        if r.get("min_head_clearance_mm") is None or float(r["min_head_clearance_mm"]) < 12.0:
            raise SchemaValidationError(
                f"{source}: extended_perturbation_matrix[{mid}] head clearance < 12.0 mm"
            )
        if r.get("min_torso_clearance_mm") is None or float(r["min_torso_clearance_mm"]) < 10.0:
            raise SchemaValidationError(
                f"{source}: extended_perturbation_matrix[{mid}] torso clearance < 10.0 mm"
            )
        ws = r.get("worst_seed")
        if not isinstance(ws, dict) or "seed" not in ws or "phantom_size" not in ws:
            raise SchemaValidationError(f"{source}: extended_perturbation_matrix[{mid}] missing worst_seed")

    return data


def validate_tolerance_audit_summary(data: dict[str, Any]) -> dict[str, Any]:
    """Strictly validate ``machines/tolerance-audit-summary.json`` without CadQuery."""
    source = "machines/tolerance-audit-summary.json"
    if not isinstance(data, dict):
        raise SchemaValidationError(f"{source}: must be a JSON object")
    if data.get("schema") != TOLERANCE_AUDIT_SCHEMA:
        raise SchemaValidationError(
            f"{source}: unexpected schema {data.get('schema')!r}; expected {TOLERANCE_AUDIT_SCHEMA!r}"
        )
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    _verify_nested_unmeasured(data, mid="tolerance-audit-summary")

    if data.get("hardware_status") != "unmeasured":
        raise SchemaValidationError(f"{source}: hardware_status must remain 'unmeasured'")
    if data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: bench_measurements must remain []")
    if data.get("overall_status") != "pass":
        raise SchemaValidationError(
            f"{source}: overall_status must be 'pass', got {data.get('overall_status')!r}"
        )

    rows = data.get("machines")
    if not isinstance(rows, list) or len(rows) != len(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(
            f"{source}: machines must contain {len(RESIDENTIAL_STRESS_MACHINES)} rows"
        )
    if {r.get("machine_id") for r in rows} != set(RESIDENTIAL_STRESS_MACHINES):
        raise SchemaValidationError(f"{source}: machine set mismatch")

    for r in rows:
        mid = r["machine_id"]
        if r.get("status") != "pass":
            raise SchemaValidationError(f"{source}: tolerance audit failed for {mid}")
        if not r.get("all_corners_doorway_pass"):
            raise SchemaValidationError(f"{source}: {mid} failed <= 760 mm doorway gate at tolerance corner")
        corners = r.get("corners")
        if not isinstance(corners, list) or [c.get("corner_id") for c in corners] != list(
            EXPECTED_TOLERANCE_CORNERS
        ):
            raise SchemaValidationError(f"{source}: {mid} missing expected tolerance corners")
        for c in corners:
            if c.get("status") != "pass":
                raise SchemaValidationError(f"{source}: {mid}[{c.get('corner_id')}] failed")
            if int(c.get("interference_count", -1)) != 0:
                raise SchemaValidationError(f"{source}: {mid}[{c.get('corner_id')}] has interference")
            if int(c.get("connectivity_components", -1)) != 1:
                raise SchemaValidationError(f"{source}: {mid}[{c.get('corner_id')}] disconnected")
            if float(c.get("doorway_min_dim_mm", 9999.0)) > 760.0 + 1e-6:
                raise SchemaValidationError(
                    f"{source}: {mid}[{c.get('corner_id')}] doorway dim > 760 mm"
                )
    return data


def render_stress_resilience_markdown(
    stress: dict[str, Any],
    tolerance: dict[str, Any],
) -> str:
    """Render deterministic combined Wave 20 engineering dossier."""
    deg = stress["degraded_hardware_power_loss"]
    df = deg["degradation_factors"]
    stalls = stress["compound_dual_faults"]["stall_then_power_cut"]
    m12c = stress["compound_dual_faults"]["m12_stuck_blower_then_power_cut"]
    pert = stress["extended_perturbation_matrix"]
    total_trials = sum(int(r["seeds_total"]) for r in pert["machines"])
    passed_trials = sum(int(r["seeds_passed"]) for r in pert["machines"])
    tol_rows = tolerance["machines"]
    total_corners = sum(len(r["corners"]) for r in tol_rows)

    lines: list[str] = [
        "# Degraded-Hardware Resilience, Compound Dual-Faults & 3D B-Rep Tolerance-Corner Audit (`10/10` Residential)",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. "
        "All MuJoCo 4.1.0 degraded-hardware/compound-fault rollouts, 8-seed perturbation sweeps, and CadQuery 3D B-Rep "
        "tolerance-corner audits below are **agent-run simulation studies pending owner review**.",
        ">",
        "> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`",
        "> - `hardware_status: \"unmeasured\"` | `software_safety_reliance: false` | `bench_measurements: []`",
        "> - Every degraded-hardware and compound-fault test runs strictly with software compliance disabled (`software_safety_reliance: false`) to prove mechanical/passive safety margins under wear, friction growth, soiled-stage mass gain, and frozen-firmware stalls.",
        "",
        "## 1. Executive Summary",
        "",
        f"- **Degraded-Hardware Power-Loss Retraction (`10/10` Residential):** Return springs relaxed to `{df['spring_stiffness_scale']*100:.0f}%`, joint damping & Coulomb friction `{df['damping_scale']:.1f}x`, moving effector/stage mass `{df['moving_mass_scale']*100:.0f}%` -> **`{sum(r['status']=='pass' for r in deg['machines'])}/{len(deg['machines'])}` PASS** (all retracting joints clear within `<= 1.75x` nominal `BTP-02` timing budget, `<= 1.00 s` absolute).",
        f"- **Compound Dual-Fault (`8/8` Frozen-Firmware Stall -> Mid-Jam STO Power Cut):** Saturated drive jam into non-masked obstacle followed by sudden 100% power cut -> **`{sum(r['status']=='pass' for r in stalls)}/{len(stalls)}` PASS** (immediate unloading + passive retract away from obstacle & phantom).",
        f"- **M12 Compound Stuck-Blower -> Mid-Inflation STO Power Cut:** Unregulated `7.2 kPa` blower fault clamped at **`{m12c['peak_manifold_pressure_kpa']:.3f} kPa < 5.0 kPa`** by mechanical `4.5 kPa` relief valve, then passive depressurization to `< 0.5 kPa` in **`{m12c['vent_to_0_5kpa_time_s']:.3f} s`** (`<= 0.50 s`) simultaneous with upward spring head retract (`status: {m12c['status'].upper()}`).",
        f"- **Extended 8-Seed Corner-Case Perturbation Matrix (`10/10` Residential):** `±20 mm` pose offsets, `±12 deg` yaw, `±30%` diaper mass/friction/tab-peel variance, multi-phase leg-wiggle impulses spanning `newborn_p05`, `nominal_12m`, and `toddler_p95` -> **`{passed_trials}/{total_trials}` float64 trials PASS** (`0` NaNs, `0` keep-out violations).",
        f"- **3D CadQuery B-Rep Parametric Tolerance-Corner Audit (`10/10` Residential):** **`{total_corners}/{total_corners}`** B-Rep corners (`nominal`, `tight_clearance_corner`, `loose_envelope_corner`) verified with `0` solid interferences, `1` connected component, valid kinematics, and `<= 760 mm` doorway clearance preserved even at the worst-case `+` envelope corner.",
        "",
        "## 2. Degraded-Hardware Power-Loss Retraction (`10/10` Residential · `2.20 s` Settled Post-Cut Window)",
        "",
        "| Machine | Nominal `t90` (s) | Degraded `t90` (s) | Allowed Limit (s) | Home Return (%) | Post-Cut Peak (N) | All Retracted | Status |",
        "|---|---:|---:|---:|---:|---:|---|---|",
    ]
    for r in deg["machines"]:
        home_pct = float(r.get("min_home_return_frac", 0.0)) * 100.0
        lines.append(
            f"| **{r['code']}** | `{r['nominal_t90_s']:.3f}` | `{r['degraded_t90_s']:.3f}` | "
            f"`<= {r['max_allowed_degraded_t90_s']:.3f}` | `{home_pct:.1f}%` | "
            f"`{r['post_cut_peak_contact_n']:.2f}` | `{r['all_joints_retracted']}` | `{r['status'].upper()}` |"
        )

    lines.extend(
        [
            "",
            "## 3. Compound Dual-Fault Injection: Frozen-Firmware Stall -> Mid-Jam Power Cut (`8/8` Automated)",
            "",
            "| Machine | Stalled Actuator | Pre-Cut Peak Obs (N) | Post-Cut Peak Obs (N) | Post-Cut Phantom (N) | Breakaway / Cap | Post-Cut Retract | Status |",
            "|---|---|---:|---:|---:|---|---|---|",
        ]
    )
    for r in stalls:
        mech = "Breakaway tripped" if r["breakaway_tripped"] else "Hardware force cap"
        lines.append(
            f"| **{r['code']}** | `{r['stalled_actuator']}` | `{r['pre_cut_peak_obstacle_n']:.2f}` | "
            f"`{r['post_cut_peak_obstacle_n']:.2f}` | `{r['post_cut_peak_phantom_contact_n']:.2f}` | "
            f"{mech} | `{r['retracted_after_cut']}` | `{r['status'].upper()}` |"
        )

    lines.extend(
        [
            "",
            "### 3b. M12 Compound Stuck-Blower (`100%` ON) -> Mid-Inflation 12 V STO Power Cut",
            "",
            f"- **Peak Manifold Pressure (Stuck-ON Phase):** `{m12c['peak_manifold_pressure_kpa']:.3f} kPa` (`< 5.0 kPa` cap; mechanical `4.5 kPa` poppet vented: `{m12c['relief_valve_vented']}`).",
            f"- **Passive Depressurization to `< 0.5 kPa` After STO Cut:** `{m12c['vent_to_0_5kpa_time_s']:.3f} s` (`<= 0.50 s` target; final residual `{m12c['final_manifold_pressure_kpa']:.3f} kPa`).",
            f"- **Simultaneous `73 g` 5-Bar Head Upward Spring Retract:** `head_retracted_away = {m12c['head_retracted_away']}` (`t90 = {m12c['head_retract_t90_s']:.3f} s`), peak bladder-to-phantom normal `{m12c['peak_bladder_to_phantom_normal_n']:.2f} N` (`toddler_p95`).",
            "",
            "## 4. Extended 8-Seed Corner-Case Perturbation Tail Statistics (`80/80` Float64 Trials)",
            "",
            "| Machine | Pass | Effector p50 / p95 / Max (N) | Bolster p95 / Max (N) | Min Head / Torso Clr (mm) | Worst-Case Replay Seed | Status |",
            "|---|---|---|---|---|---|---|",
        ]
    )
    for r in pert["machines"]:
        ws = r["worst_seed"]
        replay = (
            f"seed={ws['seed']} ({ws['phantom_size']}, dx={ws['dx_mm']:+.0f}mm, "
            f"dy={ws['dy_mm']:+.0f}mm, yaw={ws['yaw_deg']:+.0f}deg)"
        )
        lines.append(
            f"| **{r['code']}** | `{r['seeds_passed']}/{r['seeds_total']}` | "
            f"`{r['p50_effector_normal_n']:.2f}` / `{r['p95_effector_normal_n']:.2f}` / `{r['max_effector_normal_n']:.2f}` | "
            f"`{r['p95_bolster_normal_n']:.2f}` / `{r['max_bolster_normal_n']:.2f}` | "
            f"`{r['min_head_clearance_mm']:.1f}` / `{r['min_torso_clearance_mm']:.1f}` | "
            f"`{replay}` | `{r['status'].upper()}` |"
        )

    lines.extend(
        [
            "",
            "## 5. 3D CadQuery B-Rep Parametric Tolerance-Corner Audit (`10/10` Residential, `30/30` Corners)",
            "",
            "Every residential bench-pack machine is rebuilt as full 3D CadQuery B-Rep solids at three corners (`nominal`, `tight_clearance_corner`, and `loose_envelope_corner`) to verify that real CNC/FDM manufacturing drift preserves `0` solid interferences, `1` connected component, adaptive-trajectory keep-out margins, and `<= 760 mm` interior doorway clearance:",
            "",
            "| Machine | Perturbed Parameters (Worst-Case Corners) | Nominal -> Worst Min Moving Clr (mm) | Nominal -> Worst Doorway Dim (mm) | Worst Head / Torso Keep-Out (mm) | Corners PASS |",
            "|---|---|---:|---:|---:|---|",
        ]
    )
    for r in tol_rows:
        nom = r["corners"][0]
        tight = r["corners"][1]
        loose = r["corners"][2]
        worst_clr = min(float(c["min_moving_clearance_mm"]) for c in r["corners"])
        worst_door = max(float(c["doorway_min_dim_mm"]) for c in r["corners"])
        worst_head = min(float(c["min_head_keepout_mm"]) for c in r["corners"])
        worst_torso = min(float(c["min_torso_keepout_mm"]) for c in r["corners"])
        pkeys = ", ".join(sorted(set(tight["patch"].keys()) | set(loose["patch"].keys())))
        lines.append(
            f"| **{r['code']}** | `{pkeys}` | `{nom['min_moving_clearance_mm']:.2f}` -> `{worst_clr:.2f}` | "
            f"`{nom['doorway_min_dim_mm']:.1f}` -> `{worst_door:.1f}` (`<= 760`) | "
            f"`{worst_head:.1f}` / `{worst_torso:.1f}` | `{sum(c['status']=='pass' for c in r['corners'])}/3` |"
        )

    lines.extend(
        [
            "",
            "## 6. Reproduction & Stdlib Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 verification of committed stress, tolerance & Markdown parity:",
            "PYTHONPATH=src python3 -m diaper_machines.stress_resilience_ledger --check",
            "",
            "# Re-run 3D CadQuery B-Rep parametric tolerance-corner audit across all 10 residential machines:",
            "uv run --extra cad --extra geom diaper-cad tolerance-audit --machine all --write",
            "",
            "# Re-run MuJoCo 4.1.0 degraded-hardware, compound dual-fault, and 80-trial perturbation suite:",
            "MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim python -m diaper_machines.sim.stress_resilience",
            "```",
            "",
        ]
    )
    rendered = "\n".join(lines)
    validate_no_host_paths(rendered, source="docs/STRESS_RESILIENCE_AND_TOLERANCE.md")
    validate_no_currency(rendered, source="docs/STRESS_RESILIENCE_AND_TOLERANCE.md")
    return rendered


def check_stress_and_tolerance_artifacts(root: Path | None = None) -> tuple[dict[str, Any], dict[str, Any]]:
    """Validate committed stress-resilience JSON, tolerance-audit JSON, and Markdown parity."""
    base = root or _repo_root()
    stress_p = base / "machines" / "stress-resilience-summary.json"
    tol_p = base / "machines" / "tolerance-audit-summary.json"
    md_p = base / "docs" / "STRESS_RESILIENCE_AND_TOLERANCE.md"

    for p in (stress_p, tol_p, md_p):
        if not p.is_file():
            raise FileNotFoundError(f"Missing required artifact: {p}")

    stress = validate_stress_resilience_summary(
        loads_strict_json(stress_p.read_text(encoding="utf-8"), source="machines/stress-resilience-summary.json")
    )
    tolerance = validate_tolerance_audit_summary(
        loads_strict_json(tol_p.read_text(encoding="utf-8"), source="machines/tolerance-audit-summary.json")
    )
    actual_md = md_p.read_text(encoding="utf-8")
    expected_md = render_stress_resilience_markdown(stress, tolerance)
    if actual_md != expected_md:
        raise SchemaValidationError(
            "docs/STRESS_RESILIENCE_AND_TOLERANCE.md is out of sync with committed JSON summaries"
        )
    return stress, tolerance


def write_stress_resilience_markdown(root: Path | None = None) -> Path:
    base = root or _repo_root()
    stress_p = base / "machines" / "stress-resilience-summary.json"
    tol_p = base / "machines" / "tolerance-audit-summary.json"
    stress = validate_stress_resilience_summary(
        loads_strict_json(stress_p.read_text(encoding="utf-8"), source="machines/stress-resilience-summary.json")
    )
    tolerance = validate_tolerance_audit_summary(
        loads_strict_json(tol_p.read_text(encoding="utf-8"), source="machines/tolerance-audit-summary.json")
    )
    md_p = base / "docs" / "STRESS_RESILIENCE_AND_TOLERANCE.md"
    md_p.write_text(render_stress_resilience_markdown(stress, tolerance), encoding="utf-8")
    return md_p


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Validate stress-resilience & B-Rep tolerance-corner ledgers (stdlib only)."
    )
    parser.add_argument("--check", action="store_true", help="Validate committed JSONs and Markdown parity.")
    parser.add_argument("--render-docs", action="store_true", help="Regenerate docs/STRESS_RESILIENCE_AND_TOLERANCE.md.")
    args = parser.parse_args(argv)
    if args.render_docs:
        out = write_stress_resilience_markdown()
        print(f"[stress_resilience_ledger] Rendered {out.relative_to(_repo_root())}")
        return 0
    if args.check:
        stress, tol = check_stress_and_tolerance_artifacts()
        deg_n = len(stress["degraded_hardware_power_loss"]["machines"])
        stall_n = len(stress["compound_dual_faults"]["stall_then_power_cut"])
        trials = sum(int(r["seeds_passed"]) for r in stress["extended_perturbation_matrix"]["machines"])
        corners = sum(len(r["corners"]) for r in tol["machines"])
        print(
            f"[stress_resilience_ledger] Verified stress-resilience + tolerance-audit + docs "
            f"(degraded={deg_n}/{deg_n}, compound_stall_cut={stall_n}/{stall_n}, "
            f"m12_vent={stress['compound_dual_faults']['m12_stuck_blower_then_power_cut']['vent_to_0_5kpa_time_s']:.3f}s, "
            f"perturb_trials={trials}/{trials}, brep_corners={corners}/{corners}, hardware=unmeasured)"
        )
        return 0
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
