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
- **MuJoCo 4.1.0 dynamic fail-closed gauntlets:** `14/14` machines (`M01, M02, M03, M04, M05, M06, M07, M08, M09, M10, M11, M12, M13, M14`) tested across all `3` nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`) × `6` scenarios = **`42/42` gauntlet runs (`252/252` scenarios PASS)**.
- **Catalog-wide MuJoCo gauntlet coverage:** `0` machines remain `compile_and_settle_only`; every single architecture `M01`–`M14` has passed multi-baseline, multi-axis perturbation, mid-cycle power-loss retraction, and workspace-intrusion fault verification in simulation (while all physical hardware protective functions remain explicitly `unmeasured`).

## 2. Master Cross-Morphology Comparison (M01–M14 + Descriptive Humanoid References)

Columns report exact volumetric CadQuery B-Rep geometry and verified MuJoCo 4.1.0 simulation metrics (machine-readable source: [`machines/benchmark-summary.json`](../machines/benchmark-summary.json) and per-machine [`machines/<id>/profile.json`](../machines/m11/profile.json)).

| ID | Architecture | Active / Manual DOF (`std` -> `idx`) | Moving Mass in Occupant Zone (kg) | Stowed -> Deployed Footprint (mm) | BOM Parts (`std` / `idx`) | Peak Sim Contact: Effector / Bolster / Intrusion (N) | Power-Loss Retraction | Washdown / Cassette Modularity | Fail-Closed Gauntlet Pass Rate | Open Hardware & Electronics |
|---|---|---|---|---|---|---|---|---|---|---|
| **M01** | Gantry-Changer (Overhead Gantry) | 5 -> 4 active / 0 manual | 7.643 | 1468x643x1686 | 130 / 129 | 0.00 / 0.00 / 17.79 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M02** | ChangePod (Portable Clamshell) | 5 -> 4 active / 2 manual | 0.463 | 680x462x233 -> 815x591x597 | 45 / 44 | 0.00 / 0.00 / 24.04 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M03** | RoboNanny Bench (Dual Bench Arms) | 10 -> 8 active / 0 manual | 1.338 | 1261x683x1540 | 101 / 99 | 0.00 / 0.00 / 14.35 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / high complexity |
| **M04** | Diaper Carousel (Geneva Rotary Indexer) | 5 -> 4 active / 0 manual | 50.804 | 2479x2240x1584 | 131 / 128 | 0.00 / 0.00 / 48.68 | Upward (spring return) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / very high complexity |
| **M05** | WallMount Foldaway (Wall-Mount Foldaway) | 4 -> 3 active / 1 manual | 0.713 | 1080x151x1080 -> 1080x642x1080 | 69 / 68 | 0.00 / 0.00 / 9.74 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M06** | TravelSuitcase (Portable Clamshell) | 4 -> 3 active / 3 manual | 0.433 | 555x359x217 -> 794x784x1127 | 75 / 74 | 0.00 / 0.00 / 22.96 | Upward (spring return) (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M07** | MultiBay Station (Multi-Bay Facility) | 4 -> 3 active / 4 manual | 6.859 | 3080x940x1716 | 122 / 121 | 0.00 / 0.00 / 30.11 | Upward (spring return) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / high complexity |
| **M08** | Semi-Auto Mechanical (Zero-Electronics) | 0 -> 0 active / 3 manual | 0.000 | 1020x744x1090 | 104 / 104 | 0.00 / 169.63 / 53.26 | Passive spring (0 motors) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | 0-electronics / low complexity |
| **M09** | NeoPod Continuum (Continuum Pod) | 6 -> 4 active / 1 manual | 11.975 | 1068x1175x1658 | 113 / 113 | 0.00 / 0.00 / 22.20 | Outward tendon relax + gas strut (sim verified) | Medium (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / very high complexity |
| **M10** | Conveyor Tunnel (Linear Conveyor Tunnel) | 5 -> 4 active / 1 manual | 7.118 | 3430x1346x1586 | 138 / 137 | 0.00 / 0.00 / 35.42 | Upward (spring return) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / very high complexity |
| **M11** | Under-Bed 3-Cassette Shuttle (Clean-Sheet Flagship) | 5 -> 4 active / 0 manual | 0.000 | 1301x680x968 | 151 / 151 | 0.00 / 120.40 / 77.17 | Downward (gravity + spring) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M12** | Pneumatic Parallel Frame (Soft-Pneumatic + 5-Bar) | 4 -> 3 active / 0 manual | 0.570 | 1081x720x1256 | 92 / 91 | 0.00 / 64.23 / 4.69 | Upward spring + bladder vent (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M13** | Counterbalanced C-Arm (2-DOF Orbital C-Arm) | 3 -> 2 active / 0 manual | 3.916 | 1076x741x1251 | 102 / 101 | 0.00 / 0.00 / 24.45 | Rear counterweight detent (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | Powered / medium complexity |
| **M14** | Mechanical Assist Cradle (Zero-Electronics) | 0 -> 0 active / 3 manual | 0.000 | 1029x528x336 | 85 / 85 | 0.00 / 13.00 / 23.58 | Passive spring (0 motors) (sim verified) | High (cassette) | 3/3 phantom sizes (18/18 scenarios) | 0-electronics / low complexity |
| **REF-H1** | *Bare Humanoid* (Descriptive Ref) | Anthro-01 class: 123 joints / 128 DOF / 416 Hill actuators (Pocket Pal: concept only, 0 whole-body sim) | ~7.68 kg bilateral arms suspended over pad (+ 84.27 kg bipedal body / 18.62 kg torso beside table) | 600x450x1700 mm standing envelope (plus separate changing table) | Anthro-01 model: 104 bodies / 416 muscles / 110 sensors (no physical BOM; BG-001..BG-015 unresolved) | n/a (descriptive) | Limp collapse / brake lock over pad | Low | n/a (not simulated in this repo) | Powered / very high complexity |
| **REF-H2** | *Humanoid + M14 Fixture* (Descriptive Ref) | Same Anthro-01 class (128 DOF / 416 actuators) + M14 passive cradle (0 active / 3 manual DOF); mirrors M22 passive laundry folding board | Retains ~7.68 kg overhead humanoid arms (M14 adds 0.0 kg overhead moving mass; 19.72 kg static tabletop cradle) | Humanoid (600x450x1700 mm) + M14 tabletop cradle (1029x528x336 mm) | Anthro-01 class model + 85 M14 mechanical fixture solids | n/a (descriptive) | M14 safe; humanoid arms un-retracted | Medium | n/a for humanoid (M14 fixture alone passed 3/3 phantom sizes / 18/18 scenarios) | Powered / very high complexity |

## 3. Dual Diaper Mode Trade-Space (`standard_tabbed` vs. `indexed_cassette`)

Every machine `M01`–`M14` is parametrically validated in CadQuery across both off-the-shelf tabbed diapers (`standard_tabbed`) and pre-clipped alignment-wing cartridges (`indexed_cassette`).

| ID | `standard_tabbed` Active DOF | `indexed_cassette` Active DOF | Active DOF Delta | `standard_tabbed` BOM Parts | `indexed_cassette` BOM Parts | Total Mass `std` (kg) | Printable Parts (`std`) | CAD Status (Both Modes) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| **M01** | 5 | 4 | -1 | 130 | 129 | 68.81 | 31 | PASS / PASS |
| **M02** | 5 | 4 | -1 | 45 | 44 | 21.66 | 15 | PASS / PASS |
| **M03** | 10 | 8 | -2 | 101 | 99 | 57.32 | 24 | PASS / PASS |
| **M04** | 5 | 4 | -1 | 131 | 128 | 399.94 | 33 | PASS / PASS |
| **M05** | 4 | 3 | -1 | 69 | 68 | 44.43 | 14 | PASS / PASS |
| **M06** | 4 | 3 | -1 | 75 | 74 | 12.44 | 11 | PASS / PASS |
| **M07** | 4 | 3 | -1 | 122 | 121 | 167.76 | 25 | PASS / PASS |
| **M08** | 0 | 0 | 0 | 104 | 104 | 41.17 | 26 | PASS / PASS |
| **M09** | 6 | 4 | -2 | 113 | 113 | 78.02 | 20 | PASS / PASS |
| **M10** | 5 | 4 | -1 | 138 | 137 | 159.31 | 31 | PASS / PASS |
| **M11** | 5 | 4 | -1 | 151 | 151 | 65.93 | 41 | PASS / PASS |
| **M12** | 4 | 3 | -1 | 92 | 91 | 49.65 | 17 | PASS / PASS |
| **M13** | 3 | 2 | -1 | 102 | 101 | 59.92 | 24 | PASS / PASS |
| **M14** | 0 | 0 | 0 | 85 | 85 | 19.72 | 26 | PASS / PASS |

## 4. MuJoCo 4.1.0 Fail-Closed Gauntlet & Audit Breakdown

All 14 machines compile into `<= 64`-vertex convex collision hulls (`group="3"`) separated from zero-mass visual meshes (`group="2"`), pass static/physical MJCF audits, and settle NaN-free under true zero-gain `motors_off`. All 14/14 machines additionally run 6 mandatory scenarios (`motors_off`, `powered_hold`, `nominal_cycle`, multi-axis `perturbed_cycle` with `±15 mm` / `±10°` / leg-wiggle / `±25%` diaper variation, `fault_mid_cycle_power_loss`, and `fault_workspace_intrusion`) across all 3 nonliving phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`).

| ID | Sim Scope | Max Hull Verts | MJCF Audit / Settle | Peak Effector / Bolster (N) | Peak Intrusion / Post-Trip (N) | Peak Pinch Opposing (N) | Min Head / Torso Clearance (mm) | Power-Loss Retract | Intrusion Breakaway / Force Cap |
|---|---|---:|---|---|---|---|---|---|---|
| **M01** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 17.79 / 5.80 | 0.00 | 370.5 / 264.0 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M02** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 24.04 / 0.00 | 0.00 | 26.1 / 32.0 | PASS (retracted away) | PASS (passive force cap) |
| **M03** | Full (3/3 sizes) | 63 | PASS / PASS | 0.00 / 0.00 | 14.35 / 5.47 | 0.00 | 466.9 / 302.7 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M04** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 48.68 / 21.84 | 0.00 | 442.6 / 589.4 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M05** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 9.74 / 0.00 | 0.00 | 256.7 / 192.9 | PASS (retracted away) | PASS (passive force cap) |
| **M06** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 22.96 / 0.00 | 0.00 | 16.8 / 34.5 | PASS (retracted away) | PASS (passive force cap) |
| **M07** | Full (3/3 sizes) | 63 | PASS / PASS | 0.00 / 0.00 | 30.11 / 12.76 | 0.00 | 287.4 / 179.3 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M08** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 169.63 | 53.26 / 0.00 | 0.00 | 410.6 / 295.3 | PASS (retracted away) | PASS (passive force cap) |
| **M09** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 22.20 / 0.00 | 0.00 | 243.5 / 166.8 | PASS (retracted away) | PASS (passive force cap) |
| **M10** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 35.42 / 14.17 | 0.00 | 312.3 / 213.4 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M11** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 120.40 | 77.17 / 0.00 | 0.00 | 149.6 / 144.7 | PASS (retracted away) | PASS (breakaway <= 10 N) |
| **M12** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 64.23 | 4.69 / 1.21 | 0.00 | 179.1 / 100.8 | PASS (retracted away) | PASS (breakaway <= 8 N) |
| **M13** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 0.00 | 24.45 / 10.21 | 0.00 | 256.2 / 104.5 | PASS (retracted away) | PASS (breakaway <= 12 N) |
| **M14** | Full (3/3 sizes) | 64 | PASS / PASS | 0.00 / 13.00 | 23.58 / 0.00 | 0.00 | 281.4 / 219.7 | PASS (retracted away) | PASS (passive force cap) |

## 5. Why Purpose-Built Non-Humanoids Diverge from Humanoid Baselines

1. **Eliminating Overhead Moving Mass (`M08`, `M11`, `M14` -> `0.00 kg`):** Placing active mechanics strictly below the changing deck (`M11`) or eliminating powered actuators altogether (`M08`, `M14`) removes the overhead arm-drop hazard inherent to standing humanoids (`REF-H1`, `REF-H2`) and conventional overhead gantries (`M01`, `7.64 kg` overhead moving mass).
2. **Passive Gravity & Spring Retraction on Power Loss:** Purpose-built kinematics bake safe retraction into geometry — `M11` drops downward away from the cradle, `M13` swings back to a rear counterweight detent (`2–3` active DOF), `M12` vents its `< 5 kPa` pneumatic bladders and lifts a `< 150 g` base-driven head, and `M05`/`M09` balance canopies via gas struts — whereas a general-purpose humanoid loses standing balance or relies on active motor brakes.
3. **Continuous Wipe-Web Cassette vs. Loose-Wipe Dexterity:** Replacing 44-DOF finger grasping of individual wet wipes with a removable one-way ratcheted wipe-web roller cassette eliminates soiled-wipe handling and reduces active DOF to `0–5` across almost the entire non-humanoid catalog.
4. **What *Humanoid + M14 Fixture* (`REF-H2`) Shows:** Co-designing a zero-electronics tabletop cradle (`M14`, `85` solids, `19.72 kg`, spring-capped `<= 8.5 N` wrap-wings) directly mirrors the passive 3-wing folding board needed for `Anthro-01`'s Milestone 22 dry cloth folding — yet once the passive fixture exists, a human caregiver can operate `M14` directly with zero motors, zero balance failure modes, and zero overhead robotic mass.
5. **Strict Hardware Honesty:** Passing B-Rep clearance sweeps and MuJoCo 4.1.0 fail-closed gauntlets only establishes *simulation-level geometric and dynamical plausibility*. Every machine's `machines/<id>/subsystem-evidence.json` keeps all six protective functions (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) explicitly marked `hardware_status: "unmeasured"` pending physical bench instrumentation and owner review.

### 5b. Analytical Humanoid Architecture & Failure-Mode Comparison (Read-Only Snapshot)

> **Read-Only Provenance (2026-12-15):** Dated read-only textual snapshot of sibling hobby repository humanoid-robotics (docs/anthro-01-model-audit.md, robots/anthro-01/model/anthro01_physics.xml, robots/anthro-01/archetypes.json, robots/anthro-01/subsystem-evidence.json, tools/anthro/laundry_handling_qp.py, tools/anthro/safety_harness_rig.py, and robots/pocket-pal/profile.json). Zero runtime imports, zero cross-repo SHA pins, and zero caregiving physics rollouts.

- **Anthro-01 Milestone 22 Textile-Folding Lesson:** In humanoid-robotics Milestone 22 (laundry_handling_qp.py), folding a dry 0.18 kg 6x6 flexcomp cloth sheet with bare floating-base Anthro-01 hands relied on a passive 3D-printable 3-wing hinged folding board (0 motors) while still suspending the 84.26 kg biped under an overhead 3.60 m fall-arrest tether (SafetyHarnessRig, 0.28 m slack, 0.60 m pelvis arrest height) with elastomer_rubber non-marking soles.
- **Residential Suitability Scorecard:** See [`docs/HOME_FIT.md`](HOME_FIT.md) and [`machines/home-fit-summary.json`](../machines/home-fit-summary.json) for side-by-side Track 1 (Automated Hands-Free Home) vs. Track 2 (Zero-Electronics Home Aids) doorway, lift-mass, power, washdown, and floating-base MuJoCo tip/slide stability metrics.

| Engineering Axis | Track 1: Automated Home Non-Humanoids | Track 2: Zero-Electronics Home Aids | Bare Humanoid (`REF-H1`, Read-Only) | Humanoid + M14 Fixture (`REF-H2`, Read-Only) |
|---|---|---|---|---|
| **Actuation & DOF Complexity** | 2–5 active DOF (M11: 5->4, M12: 4->3, M13: 3->2, M05: 4->3, M02/M06: 4–5->3–4) | 0 active DOF, 0 motors, 3 manual mechanical DOF (M14, M08) | Anthro-01 class: 123 joints / 128 DOF / 416 actuators (Pocket Pal: concept only, no whole-body sim) | Same 128-DOF biped + M14 3-DOF passive cradle (eliminates finger tabbing, retains full humanoid drivetrain) |
| **Overhead Moving Mass Over Occupant** | 0.000 kg on M11 (under-bed); 0.43–0.71 kg on M06/M02/M12/M05 (all <= 0.75 kg Tier A) | 0.000 kg (M14 and M08 have zero powered overhead links) | ~7.68 kg bilateral arms suspended over pad + 18.62 kg torso & 84.27 kg standing biped beside table | Still ~7.68 kg overhead humanoid arms (M14 adds 0.000 kg overhead; 19.72 kg static tabletop cradle) |
| **Power-Loss Failure Mode** | Passive geometric retraction: M11 drops downward (gravity+spring); M12 vents <5 kPa bladder; M13 swings to rear counterweight detent; M05/M02/M06 spring-retract upward | Inherently unpowered; springs return gently to open rest (0 failure states from outage) | Loss of active bipedal balance or overhead arm droop/brake-lock; requires ceiling fall-arrest tether (3.60 m SafetyHarnessRig in sim) or unmeasured STO brakes | M14 cradle stays passively safe, but standing humanoid arms/torso still lack passive away-retraction |
| **Home Tip, Bump & Balance Envelope** | Static 4-foot pedestal (M11 65.9 kg + rear wall anti-tip brackets) or stud-anchored French cleat (M05); zero bipedal falling hazard | Low-CoG tabletop cradle with dresser-edge clamps (M14 19.7 kg) or 4-leg birch table (M08); zero active balance control | 84.27 kg inverted pendulum; Milestone 22 domestic sim used overhead fall-arrest tether + elastomer floor protection | Bipedal balance envelope unchanged beside the nursery dresser |
| **Soft Textile / Diaper Handling Strategy** | Continuous ratcheted wipe-web cassette + indexed diaper registration guides (saves 1.17 active DOF on average vs. standard tabbed) | Foot-treadle Bowden wipe-web ratchet + <=8.5 N spring wrap-wings (M14) or hand-crank belt + gravity magazine (M08) | Requires closed-loop tactile slip control on wet wipes & adhesive tabs; even dry cloth folding in Anthro-01 needed a passive 3-wing board | Parallels Anthro-01 Milestone 22 folding board: M14 parallel-jaw handles turn fine tabbing into gross wing-flips, showing the passive fixture does the hard work |
| **Bio-Soil Washdown & Sanitization** | Seamless contoured elastomer beds + slide-out washdown cassettes & sealed waste pails (M11/M12/M13 high) | Sink/dishwasher-removable wipe cassette, seamless pad, and sealed slide waste drawer (high) | Low: exposed multi-DOF finger joints, tendons, and hand coverings complicate wet bio-soil decontamination | Medium: M14 contains bio-soil in washdown cradle/drawer, reducing hand contamination vs. bare humanoid |
| **Household Doorway, Storage & Power** | Fits standard 760 mm doorways (M11 641 mm, M05 151 mm wall-stowed, M02 462 mm, M06 359 mm); 12 V battery (M02/M06) or single 120 V household outlet | Zero power (0 W); M14 (19.7 kg) is single-person tabletop carryable; M08 fits 760 mm interior doorway | Walks through doorways when powered, but requires 1200–2400 Wh charging dock, separate changing table, and unobstructed room clearance | Requires humanoid charging/standing space PLUS tabletop M14 cradle on nursery dresser |
| **Unmeasured Physical Qualification Burden** | 6 protective functions currently unmeasured on hardware, but bounded by passive mechanical breakaways (8–12 N), <5 kPa caps, and fixed workspace limits | Smallest qualification surface: zero electrical/firmware/motor faults; mechanical pinch, spring cap (<=8.5 N), and material hygiene still require bench measurement | Highest qualification surface: Anthro-01 carries 15 unresolved gates (BG-001..BG-015) and 4 unmeasured whole-body safety functions | Inherits full humanoid whole-body safety qualification burden plus M14 interface validation |

## 6. Reproduction & Stdlib Verification Commands

```bash
# Validate all 14 machine profiles, evidence ledgers, sub-BOMs, Home-Fit & benchmark parity (zero external deps):
PYTHONPATH=src python3 -m diaper_machines.ledger --check
PYTHONPATH=src python3 -m diaper_machines.sub_bom --check
PYTHONPATH=src python3 -m diaper_machines.home_fit --check
PYTHONPATH=src python3 -m diaper_machines.benchmark.compare --check
python3 -m unittest discover -s tests/unit -v

# Or via the unified CLI:
uv run --extra cad --extra geom diaper-cad benchmark --check
```
