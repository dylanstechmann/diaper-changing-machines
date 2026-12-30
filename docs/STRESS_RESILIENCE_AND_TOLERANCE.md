# Degraded-Hardware Resilience, Compound Dual-Faults & 3D B-Rep Tolerance-Corner Audit (`10/10` Residential)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All MuJoCo 4.1.0 degraded-hardware/compound-fault rollouts, 8-seed perturbation sweeps, and CadQuery 3D B-Rep tolerance-corner audits below are **agent-run simulation studies pending owner review**.
>
> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`
> - `hardware_status: "unmeasured"` | `software_safety_reliance: false` | `bench_measurements: []`
> - Every degraded-hardware and compound-fault test runs strictly with software compliance disabled (`software_safety_reliance: false`) to prove mechanical/passive safety margins under wear, friction growth, soiled-stage mass gain, and frozen-firmware stalls.

## 1. Executive Summary

- **Degraded-Hardware Power-Loss Retraction (`10/10` Residential):** Return springs relaxed to `80%`, joint damping & Coulomb friction `2.0x`, moving effector/stage mass `125%` -> **`10/10` PASS** (all retracting joints clear within `<= 1.75x` nominal `BTP-02` timing budget, `<= 1.00 s` absolute).
- **Compound Dual-Fault (`8/8` Frozen-Firmware Stall -> Mid-Jam STO Power Cut):** Saturated drive jam into non-masked obstacle followed by sudden 100% power cut -> **`8/8` PASS** (immediate unloading + passive retract away from obstacle & phantom).
- **M12 Compound Stuck-Blower -> Mid-Inflation STO Power Cut:** Unregulated `7.2 kPa` blower fault clamped at **`4.634 kPa < 5.0 kPa`** by mechanical `4.5 kPa` relief valve, then passive depressurization to `< 0.5 kPa` in **`0.020 s`** (`<= 0.50 s`) simultaneous with upward spring head retract (`status: PASS`).
- **Extended 8-Seed Corner-Case Perturbation Matrix (`10/10` Residential):** `±20 mm` pose offsets, `±12 deg` yaw, `±30%` diaper mass/friction/tab-peel variance, multi-phase leg-wiggle impulses spanning `newborn_p05`, `nominal_12m`, and `toddler_p95` -> **`80/80` float64 trials PASS** (`0` NaNs, `0` keep-out violations).
- **3D CadQuery B-Rep Parametric Tolerance-Corner Audit (`10/10` Residential):** **`30/30`** B-Rep corners (`nominal`, `tight_clearance_corner`, `loose_envelope_corner`) verified with `0` solid interferences, `1` connected component, valid kinematics, and `<= 760 mm` doorway clearance preserved even at the worst-case `+` envelope corner.

## 2. Degraded-Hardware Power-Loss Retraction (`10/10` Residential · `2.20 s` Settled Post-Cut Window)

| Machine | Nominal `t90` (s) | Degraded `t90` (s) | Allowed Limit (s) | Home Return (%) | Post-Cut Peak (N) | All Retracted | Status |
|---|---:|---:|---:|---:|---:|---|---|
| **M11** | `0.044` | `0.036` | `<= 0.875` | `100.0%` | `0.00` | `True` | `PASS` |
| **M12** | `0.028` | `0.062` | `<= 0.700` | `100.0%` | `0.00` | `True` | `PASS` |
| **M14** | `0.106` | `0.200` | `<= 0.700` | `100.0%` | `0.00` | `True` | `PASS` |
| **M05** | `0.086` | `0.188` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M02** | `0.228` | `0.594` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M08** | `0.208` | `0.824` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M06** | `0.222` | `0.584` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M13** | `0.662` | `0.884` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M01** | `0.032` | `0.074` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |
| **M03** | `0.112` | `0.326` | `<= 1.000` | `100.0%` | `0.00` | `True` | `PASS` |

## 3. Compound Dual-Fault Injection: Frozen-Firmware Stall -> Mid-Jam Power Cut (`8/8` Automated)

| Machine | Stalled Actuator | Pre-Cut Peak Obs (N) | Post-Cut Peak Obs (N) | Post-Cut Phantom (N) | Breakaway / Cap | Post-Cut Retract | Status |
|---|---|---:|---:|---:|---|---|---|
| **M11** | `elevator_drive` | `105.54` | `0.00` | `0.00` | Breakaway tripped | `True` | `PASS` |
| **M12** | `head_plunge_drive` | `4.68` | `0.30` | `0.00` | Breakaway tripped | `True` | `PASS` |
| **M13** | `radial_spring_drive` | `23.81` | `7.24` | `0.00` | Breakaway tripped | `True` | `PASS` |
| **M05** | `arm_rail_drive` | `8.14` | `0.00` | `0.00` | Hardware force cap | `True` | `PASS` |
| **M02** | `arm_mast_drive` | `17.12` | `6.18` | `0.00` | Hardware force cap | `True` | `PASS` |
| **M06** | `arm_mast_drive` | `16.26` | `7.43` | `0.00` | Hardware force cap | `True` | `PASS` |
| **M01** | `z_plunge_drive` | `32.75` | `0.00` | `0.00` | Breakaway tripped | `True` | `PASS` |
| **M03** | `front_arm_z_drive` | `15.42` | `2.41` | `0.00` | Breakaway tripped | `True` | `PASS` |

### 3b. M12 Compound Stuck-Blower (`100%` ON) -> Mid-Inflation 12 V STO Power Cut

- **Peak Manifold Pressure (Stuck-ON Phase):** `4.634 kPa` (`< 5.0 kPa` cap; mechanical `4.5 kPa` poppet vented: `True`).
- **Passive Depressurization to `< 0.5 kPa` After STO Cut:** `0.020 s` (`<= 0.50 s` target; final residual `0.000 kPa`).
- **Simultaneous `73 g` 5-Bar Head Upward Spring Retract:** `head_retracted_away = True` (`t90 = 0.026 s`), peak bladder-to-phantom normal `13.44 N` (`toddler_p95`).

## 4. Extended 8-Seed Corner-Case Perturbation Tail Statistics (`80/80` Float64 Trials)

| Machine | Pass | Effector p50 / p95 / Max (N) | Bolster p95 / Max (N) | Min Head / Torso Clr (mm) | Worst-Case Replay Seed | Status |
|---|---|---|---|---|---|---|
| **M11** | `8/8` | `0.00` / `0.00` / `0.00` | `55.77` / `64.78` | `150.7` / `144.9` | `seed=4 (toddler_p95, dx=-18mm, dy=+16mm, yaw=-11deg)` | `PASS` |
| **M12** | `8/8` | `0.00` / `0.00` / `0.00` | `9.08` / `11.96` | `197.5` / `96.1` | `seed=3 (toddler_p95, dx=+18mm, dy=-16mm, yaw=+11deg)` | `PASS` |
| **M14** | `8/8` | `0.00` / `0.00` / `0.00` | `13.88` / `14.22` | `271.5` / `217.3` | `seed=3 (toddler_p95, dx=+18mm, dy=-16mm, yaw=+11deg)` | `PASS` |
| **M05** | `8/8` | `0.00` / `0.00` / `0.00` | `0.00` / `0.00` | `273.6` / `192.3` | `seed=4 (toddler_p95, dx=-18mm, dy=+16mm, yaw=-11deg)` | `PASS` |
| **M02** | `8/8` | `0.00` / `0.00` / `0.00` | `0.00` / `0.00` | `18.6` / `45.3` | `seed=2 (nominal_12m, dx=-20mm, dy=-18mm, yaw=-12deg)` | `PASS` |
| **M08** | `8/8` | `0.00` / `0.00` / `0.00` | `45.37` / `49.25` | `396.7` / `266.8` | `seed=7 (toddler_p95, dx=+15mm, dy=+20mm, yaw=-10deg)` | `PASS` |
| **M06** | `8/8` | `0.00` / `4.28` / `6.59` | `0.00` / `0.00` | `36.0` / `31.6` | `seed=8 (nominal_12m, dx=-15mm, dy=-20mm, yaw=+12deg)` | `PASS` |
| **M13** | `8/8` | `0.00` / `0.00` / `0.00` | `0.00` / `0.00` | `264.3` / `107.9` | `seed=4 (toddler_p95, dx=-18mm, dy=+16mm, yaw=-11deg)` | `PASS` |
| **M01** | `8/8` | `0.00` / `0.00` / `0.00` | `0.00` / `0.00` | `366.9` / `260.4` | `seed=7 (toddler_p95, dx=+15mm, dy=+20mm, yaw=-10deg)` | `PASS` |
| **M03** | `8/8` | `0.00` / `0.00` / `0.00` | `0.00` / `0.00` | `436.6` / `274.6` | `seed=1 (nominal_12m, dx=+20mm, dy=+18mm, yaw=+12deg)` | `PASS` |

## 5. 3D CadQuery B-Rep Parametric Tolerance-Corner Audit (`10/10` Residential, `30/30` Corners)

Every residential bench-pack machine is rebuilt as full 3D CadQuery B-Rep solids at three corners (`nominal`, `tight_clearance_corner`, and `loose_envelope_corner`) to verify that real CNC/FDM manufacturing drift preserves `0` solid interferences, `1` connected component, adaptive-trajectory keep-out margins, and `<= 760 mm` interior doorway clearance:

| Machine | Perturbed Parameters (Worst-Case Corners) | Nominal -> Worst Min Moving Clr (mm) | Nominal -> Worst Doorway Dim (mm) | Worst Head / Torso Keep-Out (mm) | Corners PASS |
|---|---|---:|---:|---:|---|
| **M11** | `aperture_length_mm, aperture_width_mm, cabinet_depth_mm, cabinet_width_mm, cassette_pitch_mm, lift_stroke_mm, rail_radial_clearance_mm` | `2.40` -> `2.40` | `679.5` -> `681.5` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M12** | `bladder_max_inflation_mm, cabinet_depth_mm, cabinet_width_mm, head_plunge_max_mm, parallel_l1_mm, parallel_l2_mm` | `2.20` -> `2.20` | `719.5` -> `721.5` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M14** | `cradle_length_mm, cradle_width_mm, deck_height_mm, wrap_wing_max_fold_deg` | `4.89` -> `4.89` | `336.0` -> `337.5` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M05** | `arm_link1_mm, arm_link2_mm, arm_work_z_mm, cabinet_width_mm, strut_table_r_mm, table_depth_mm` | `3.81` -> `3.81` | `151.0` -> `151.0` (`<= 760`) | `19.6` / `19.6` | `3/3` |
| **M02** | `arm_deploy_rise_mm, arm_link1_mm, arm_link2_mm, head_leaf_ext_mm, lid_height_mm, lower_height_mm, pod_length_mm, pod_width_mm` | `2.00` -> `2.00` | `232.8` -> `234.8` (`<= 760`) | `19.0` / `20.0` | `3/3` |
| **M08** | `l1_ground_mm, l2_crank_mm, l3_coupler_mm, l4_rocker_mm, table_length_mm, table_width_mm` | `2.30` -> `2.30` | `744.2` -> `746.2` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M06** | `arm_deploy_rise_mm, arm_link1_mm, arm_link2_mm, leg_splay_x_deg, lid_shell_height_mm, lower_shell_height_mm, shell_length_mm, shell_width_mm` | `2.21` -> `2.21` | `217.4` -> `219.4` (`<= 760`) | `19.0` / `20.0` | `3/3` |
| **M13** | `arc_radius_mm, cabinet_depth_mm, cabinet_width_mm, counterweight_thickness_mm, radial_stroke_max_mm` | `2.20` -> `2.20` | `741.1` -> `743.1` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M01** | `bridge_rail_spacing_y_mm, cabinet_depth_mm, cabinet_width_mm, rail_radial_clearance_mm, z_plunge_max_mm` | `2.00` -> `2.00` | `642.7` -> `644.7` (`<= 760`) | `20.0` / `20.0` | `3/3` |
| **M03** | `arm_base_y_half_mm, arm_link1_mm, arm_link2_mm, arm_work_z_mm, cabinet_depth_mm, cabinet_width_mm` | `4.00` -> `4.00` | `682.7` -> `684.7` (`<= 760`) | `20.0` / `20.0` | `3/3` |

## 6. Reproduction & Stdlib Verification Commands

```bash
# Zero-dependency stock python3 verification of committed stress, tolerance & Markdown parity:
PYTHONPATH=src python3 -m diaper_machines.stress_resilience_ledger --check

# Re-run 3D CadQuery B-Rep parametric tolerance-corner audit across all 10 residential machines:
uv run --extra cad --extra geom diaper-cad tolerance-audit --machine all --write

# Re-run MuJoCo 4.1.0 degraded-hardware, compound dual-fault, and 80-trial perturbation suite:
MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim python -m diaper_machines.sim.stress_resilience
```
