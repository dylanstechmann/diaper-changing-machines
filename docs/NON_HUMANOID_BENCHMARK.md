# Non-Humanoid Diaper-Changing Machines — Cross-Morphology Benchmark Scorecard

> **Honest Status Boundary:** This is a personal hobby and learning project developed with assistance from AI tools. All CAD geometry, mechanism kinematics, and MuJoCo 4.1.0 physics rollouts below are **agent-run simulation analyses pending owner review**.
>
> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`
> - Every physical protective function (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) remains **`unmeasured`** on real hardware.
> - The two humanoid reference rows (*Bare Humanoid* and *Humanoid + M14 Cassette Fixture*) are **strictly descriptive** (`reference_only: true`, zero cross-repo SHA coupling, zero unmeasured physical claims).

## 1. Catalog Scope & Summary

- **Machines compared:** `14` parametric open-source non-humanoid studies (`10` normalized `M01`–`M10` concepts + `4` clean-sheet `M11`–`M14` architectures) in both `standard_tabbed` and `indexed_cassette` modes, plus `2` descriptive humanoid reference rows.
- **Zero overhead moving mass inside occupant zone (`0.00 kg`):** `M08, M11, M14`.
- **Zero-electronics purely mechanical designs (`0` motors / `0` controllers):** `M08, M14`.
- **Lowest active DOF among motorized architectures:** `2` active DOF (`M13` in `indexed_cassette` mode; `3` active DOF in `standard_tabbed` mode).
- **Co-designed `indexed_cassette` DOF reduction:** saves an average of `1.17` active DOF across the 12 motorized machines by replacing articulated tab-gripping fingers with deterministic registration guides and single-axis cam folding.
- **MuJoCo 4.1.0 dynamic fail-closed gauntlets:** `9` machines (`M01, M04, M05, M08, M09, M11, M12, M13, M14`) tested across all `3` nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`) × `6` scenarios = **`27/27` gauntlet runs (`162/162` scenarios PASS)**.
- **Compile + motors-off settle only (not yet run through dynamic gauntlets):** `5` machines (`M02, M03, M06, M07, M10`) are verified for CadQuery B-Rep CAD, MuJoCo compilation (`<= 64`-vertex convex hulls), static/physical audit, and `motors_off` passive settling; their dynamic contact force and gauntlet columns are honestly recorded as `compile_and_settle_only` (`null` in JSON).

## 2. Master Cross-Morphology Comparison (M01–M14 + Descriptive Humanoid References)

Columns report exact volumetric CadQuery B-Rep geometry and verified MuJoCo 4.1.0 simulation metrics (machine-readable source: [`machines/benchmark-summary.json`](../machines/benchmark-summary.json) and per-machine [`machines/<id>/profile.json`](../machines/m11/profile.json)).

| ID | Architecture | Active / Manual DOF (`std` -> `idx`) | Moving Mass in Occupant Zone (kg) | Stowed -> Deployed Footprint (mm) | BOM Parts (`std` / `idx`) | Peak Sim Contact: Effector / Bolster / Intrusion (N) | Power-Loss Retraction | Washdown / Cassette Modularity | Fail-Closed Gauntlet Pass Rate | Open Hardware & Electronics |
|---|---|---|---|---|---|---|---|---|---|---|
| **M01** | Gantry-Changer (Overhead Gantry) | 5 -> 4 active / 0 manual | 7.643 | 1468x641x1686 | 114 / 113 | 0.00 / 0.00 / 17.79 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M02** | ChangePod (Portable Clamshell) | 5 -> 4 active / 2 manual | 0.452 | 680x462x233 -> 815x591x588 | 31 / 30 | n/a (`compile_and_settle_only`) | Upward (spring return) | Medium (cassette) | compile_and_settle_only | Powered / medium complexity |
| **M03** | RoboNanny Bench (Dual Bench Arms) | 10 -> 8 active / 0 manual | 1.331 | 1224x681x1540 -> 1224x688x1540 | 81 / 79 | n/a (`compile_and_settle_only`) | Upward (spring return) | Low (cassette) | compile_and_settle_only | Powered / high complexity |
| **M04** | Diaper Carousel (Geneva Rotary Indexer) | 5 -> 4 active / 0 manual | 50.804 | 2479x2240x1584 | 114 / 111 | 0.00 / 0.00 / 48.68 | Upward (spring return) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / very high complexity |
| **M05** | WallMount Foldaway (Wall-Mount Foldaway) | 4 -> 3 active / 1 manual | 0.713 | 1080x151x1080 -> 1080x642x1080 | 63 / 62 | 0.00 / 0.00 / 9.74 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M06** | TravelSuitcase (Portable Clamshell) | 4 -> 3 active / 3 manual | 0.425 | 538x359x213 -> 790x459x1134 | 46 / 45 | n/a (`compile_and_settle_only`) | Upward (spring return) | Medium (cassette) | compile_and_settle_only | Powered / medium complexity |
| **M07** | MultiBay Station (Multi-Bay Facility) | 4 -> 3 active / 4 manual | 6.859 | 3080x940x1691 | 114 / 113 | n/a (`compile_and_settle_only`) | Upward (spring return) | High (cassette) | compile_and_settle_only | Powered / high complexity |
| **M08** | Semi-Auto Mechanical (Zero-Electronics) | 0 -> 0 active / 3 manual | 0.000 | 1020x847x1066 | 92 / 92 | 0.00 / 37.13 / 44.63 | Passive spring (0 motors) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | 0-electronics / low complexity |
| **M09** | NeoPod Continuum (Continuum Pod) | 6 -> 4 active / 1 manual | 11.975 | 1068x1175x1658 | 107 / 107 | 0.00 / 0.00 / 22.20 | Outward tendon relax + gas strut (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / very high complexity |
| **M10** | Conveyor Tunnel (Linear Conveyor Tunnel) | 5 -> 4 active / 1 manual | 7.118 | 3430x1346x1586 | 129 / 128 | n/a (`compile_and_settle_only`) | Upward (spring return) | High (cassette) | compile_and_settle_only | Powered / very high complexity |
| **M11** | Under-Bed 3-Cassette Shuttle (Clean-Sheet Flagship) | 5 -> 4 active / 0 manual | 0.000 | 1301x641x968 | 131 / 131 | 0.00 / 55.45 / 77.17 | Downward (gravity + spring) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M12** | Pneumatic Parallel Frame (Soft-Pneumatic + 5-Bar) | 4 -> 3 active / 0 manual | 1.689 | 1081x681x1256 | 81 / 80 | 0.00 / 14.30 / 4.69 | Upward spring + bladder vent (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M13** | Counterbalanced C-Arm (2-DOF Orbital C-Arm) | 3 -> 2 active / 0 manual | 4.446 | 1041x934x1300 -> 1041x934x1469 | 81 / 80 | 0.00 / 0.00 / 4.97 | Rear counterweight detent (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M14** | Mechanical Assist Cradle (Zero-Electronics) | 0 -> 0 active / 3 manual | 0.000 | 1029x524x336 -> 1029x569x336 | 70 / 70 | 0.00 / 13.00 / 23.58 | Passive spring (0 motors) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | 0-electronics / low complexity |
| **REF-H1** | *Bare Humanoid* (Descriptive Ref) | ~28-44+ actuated joints (up to ~123 anatomical joints / 44 hand-wrist DOF in high-DOF endoskeleton concepts) | ~8-15+ kg bilateral arms/wrists suspended over changing pad (+ ~60-85 kg bipedal body beside table) | ~600x450x1700 mm standing envelope (plus separate changing table) | Very high (hundreds to thousands of actuators, sensors, bearings, hands) | n/a (descriptive) | Limp collapse / brake lock over pad | Low | n/a (not simulated in this repo) | Powered / very high complexity |
| **REF-H2** | *Humanoid + M14 Fixture* (Descriptive Ref) | Same humanoid (~28-44+ active DOF) + M14 passive cradle (0 active / 3 manual DOF); fixture collapses fine finger tabbing into gross wing-folds | Retains ~8-15+ kg overhead humanoid arms (M14 adds 0.0 kg overhead moving mass; 33.26 kg static tabletop cradle) | Humanoid (~600x450x1700 mm) + M14 tabletop cradle (1029x569x336 mm) | Humanoid BOM + 70 M14 mechanical fixture solids | n/a (descriptive) | M14 safe; humanoid arms un-retracted | Medium | n/a for humanoid (M14 fixture alone passed 3/3 phantom sizes / 18/18 scenarios) | Powered / very high complexity |

## 3. Dual Diaper Mode Trade-Space (`standard_tabbed` vs. `indexed_cassette`)

Every machine `M01`–`M14` is parametrically validated in CadQuery across both off-the-shelf tabbed diapers (`standard_tabbed`) and pre-clipped alignment-wing cartridges (`indexed_cassette`).

| ID | `standard_tabbed` Active DOF | `indexed_cassette` Active DOF | Active DOF Delta | `standard_tabbed` BOM Parts | `indexed_cassette` BOM Parts | Total Mass `std` (kg) | Printable Parts (`std`) | CAD Status (Both Modes) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| **M01** | 5 | 4 | -1 | 114 | 113 | 95.44 | 33 | PASS / PASS |
| **M02** | 5 | 4 | -1 | 31 | 30 | 33.49 | 11 | PASS / PASS |
| **M03** | 10 | 8 | -2 | 81 | 79 | 78.98 | 22 | PASS / PASS |
| **M04** | 5 | 4 | -1 | 114 | 111 | 584.64 | 35 | PASS / PASS |
| **M05** | 4 | 3 | -1 | 63 | 62 | 63.87 | 16 | PASS / PASS |
| **M06** | 4 | 3 | -1 | 46 | 45 | 16.36 | 6 | PASS / PASS |
| **M07** | 4 | 3 | -1 | 114 | 113 | 328.67 | 27 | PASS / PASS |
| **M08** | 0 | 0 | 0 | 92 | 92 | 57.40 | 28 | PASS / PASS |
| **M09** | 6 | 4 | -2 | 107 | 107 | 117.59 | 22 | PASS / PASS |
| **M10** | 5 | 4 | -1 | 129 | 128 | 323.61 | 33 | PASS / PASS |
| **M11** | 5 | 4 | -1 | 131 | 131 | 99.99 | 43 | PASS / PASS |
| **M12** | 4 | 3 | -1 | 81 | 80 | 79.88 | 19 | PASS / PASS |
| **M13** | 3 | 2 | -1 | 81 | 80 | 87.09 | 26 | PASS / PASS |
| **M14** | 0 | 0 | 0 | 70 | 70 | 33.26 | 26 | PASS / PASS |

## 4. MuJoCo 4.1.0 Fail-Closed Gauntlet & Audit Breakdown

All 14 machines compile into `<= 64`-vertex convex collision hulls (`group="3"`) separated from zero-mass visual meshes (`group="2"`), pass static/physical MJCF audits, and settle NaN-free under true zero-gain `motors_off`. The 9 flagship/distinct-mechanism machines additionally run 6 mandatory scenarios (`motors_off`, `powered_hold`, `nominal_cycle`, multi-axis `perturbed_cycle` with `±15 mm` / `±10°` / leg-wiggle / `±25%` diaper variation, `fault_mid_cycle_power_loss`, and `fault_workspace_intrusion`) across all 3 nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`).

| ID | Sim Scope | Max Hull Verts | MJCF Audit / Settle | Peak Effector / Bolster (N) | Peak Intrusion / Post-Trip (N) | Peak Pinch Opposing (N) | Min Head / Torso Clearance (mm) | Power-Loss Retract | Intrusion Breakaway / Force Cap |
|---|---|---:|---|---|---|---|---|---|---|
| **M01** | Full (3/3 sizes) | 63 | PASS / PASS | 0.00 / 0.00 | 17.79 / 4.06 | 0.00 | 370.5 / 264.0 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M02** | `compile_and_settle_only` | 64 | PASS / PASS | n/a | n/a | n/a | n/a (CAD verified) | Not run (`compile_and_settle_only`) | Not run (`compile_and_settle_only`) |
| **M03** | `compile_and_settle_only` | 63 | PASS / PASS | n/a | n/a | n/a | n/a (CAD verified) | Not run (`compile_and_settle_only`) | Not run (`compile_and_settle_only`) |
| **M04** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 48.68 / 21.84 | 0.00 | 442.6 / 589.4 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M05** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 9.74 / 0.00 | 0.00 | 256.7 / 192.9 | PASS (retracted away) | PASS (passive force cap) |
| **M06** | `compile_and_settle_only` | 64 | PASS / PASS | n/a | n/a | n/a | n/a (CAD verified) | Not run (`compile_and_settle_only`) | Not run (`compile_and_settle_only`) |
| **M07** | `compile_and_settle_only` | 63 | PASS / PASS | n/a | n/a | n/a | n/a (CAD verified) | Not run (`compile_and_settle_only`) | Not run (`compile_and_settle_only`) |
| **M08** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 37.13 | 44.63 / 0.00 | 0.00 | 416.3 / 300.3 | PASS (retracted away) | PASS (passive force cap) |
| **M09** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 22.20 / 0.00 | 0.00 | 243.5 / 166.8 | PASS (retracted away) | PASS (passive force cap) |
| **M10** | `compile_and_settle_only` | 64 | PASS / PASS | n/a | n/a | n/a | n/a (CAD verified) | Not run (`compile_and_settle_only`) | Not run (`compile_and_settle_only`) |
| **M11** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 55.45 | 77.17 / 0.00 | 0.00 | 149.6 / 144.7 | PASS (retracted away) | PASS (breakaway <= 10 N) |
| **M12** | Full (3/3 sizes) | 63 | PASS / PASS | 0.00 / 14.30 | 4.69 / 1.20 | 0.00 | 179.1 / 100.8 | PASS (retracted away) | PASS (breakaway <= 8 N) |
| **M13** | Full (3/3 sizes) | 63 | PASS / PASS | 0.00 / 0.00 | 4.97 / 1.78 | 0.00 | 298.6 / 182.4 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M14** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 13.00 | 23.58 / 0.00 | 0.00 | 281.4 / 219.7 | PASS (retracted away) | PASS (passive force cap) |

## 5. Why Purpose-Built Non-Humanoids Diverge from Humanoid Baselines

1. **Eliminating Overhead Moving Mass (`M08`, `M11`, `M14` -> `0.00 kg`):** Placing active mechanics strictly below the changing deck (`M11`) or eliminating powered actuators altogether (`M08`, `M14`) removes the overhead arm-drop hazard inherent to standing humanoids (`REF-H1`, `REF-H2`) and conventional overhead gantries (`M01`, `7.64 kg` overhead moving mass).
2. **Passive Gravity & Spring Retraction on Power Loss:** Purpose-built kinematics bake safe retraction into geometry — `M11` drops downward away from the cradle, `M13` swings back to a rear counterweight detent (`2–3` active DOF), `M12` vents its `< 5 kPa` pneumatic bladders and lifts a `< 150 g` base-driven head, and `M05`/`M09` balance canopies via gas struts — whereas a general-purpose humanoid loses standing balance or relies on active motor brakes.
3. **Continuous Wipe-Web Cassette vs. Loose-Wipe Dexterity:** Replacing 44-DOF finger grasping of individual wet wipes with a removable one-way ratcheted wipe-web roller cassette eliminates soiled-wipe handling and reduces active DOF to `0–5` across almost the entire non-humanoid catalog.
4. **What *Humanoid + M14 Fixture* (`REF-H2`) Shows:** Co-designing a zero-electronics tabletop cradle (`M14`, `70` solids, `33.26 kg`, spring-capped `<= 8.5 N` wrap-wings) simplifies tab folding and wipe dispensing even if paired with a humanoid — yet once the passive fixture exists, a human caregiver can operate `M14` directly with zero motors, zero balance failure modes, and zero overhead robotic mass.
5. **Strict Hardware Honesty:** Passing B-Rep clearance sweeps and MuJoCo 4.1.0 fail-closed gauntlets only establishes *simulation-level geometric and dynamical plausibility*. Every machine's `machines/<id>/subsystem-evidence.json` keeps all six protective functions (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) explicitly marked `hardware_status: "unmeasured"` pending physical bench instrumentation and owner review.

## 6. Reproduction & Stdlib Verification Commands

```bash
# Validate all 14 machine profiles, subsystem evidence ledgers, and benchmark parity (zero external deps):
PYTHONPATH=src python3 -m diaper_machines.ledger --check
PYTHONPATH=src python3 -m diaper_machines.benchmark.compare --check
python3 -m unittest discover -s tests/unit -v

# Or via the unified CLI:
uv run --extra cad --extra geom diaper-cad benchmark --check
```
