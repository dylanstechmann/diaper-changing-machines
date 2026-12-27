# Residential Home-Fit Scorecard — Automated vs. Zero-Electronics vs. Humanoid Baselines

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All CAD geometry, doorway/mass/footprint gates, and MuJoCo 4.1.0 floating-base stability simulations below are **agent-run simulation analyses pending owner review**.
>
> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`
> - All six hardware protective functions and all physical wall-stud / clamp fastener ratings remain **`unmeasured`** on real hardware.
> - Humanoid references (`REF-H1`, `REF-H2`) are strictly analytical read-only snapshots (`reference_only: true`, `cross_repo_sha_coupled: false`).

## 1. Executive Summary (Two Residential Tracks Side-by-Side)

- **Track 1 — Automated Hands-Free / Powered Home Champions (`Tier A`):** `M02, M05, M06, M11, M12`
- **Track 2 — Zero-Electronics Home Caregiver Aids (`Tier A`):** `M08, M14`
- **Conditional Home Fit (`Tier B`, 1–2 trade-offs):** `M01, M03, M13`
- **Not Home-Class / Commercial / Unqualified Concept (`Tier C`):** `M04, M07, M09, M10, REF-H1, REF-H2`
- **Doorway Clearance (`<= 760 x 1980 mm`):** `10/14` machines pass standard interior doorways (`M08` upgraded from `847 mm` to `<= 760 mm` in Wave 7).
- **Single-Person Carryable (`<= 23 kg` NIOSH lift benchmark):** `3/14` machines (`M06`, `M14`, `M02` — `M14` reduced from `26.64 kg` to `< 20 kg` in Wave 7).
- **Floating-Base MuJoCo 4.1.0 Home Stability Coverage:** `11/14` home-plausible machines evaluated under `toddler_p95` (`12.5 kg`) load for smooth-floor slide (`mu = 0.40`), pure geometric tip-over (`mu = 2.50`), `100 N` down + `50 N` lateral caregiver edge-lean, and `M05` French-cleat wall-stud reactions.

## 2. Published Home-Fit Gate Rules (Zero Hidden Weights)

- **Tier A (Home-Ready Candidate — Simulation Only):** Doorway PASS (`d_min <= 760 mm`), deployed area `<= 1.00 m^2`, household power compatible, overhead moving mass `<= 0.75 kg`, washdown `medium/high`, and dynamic MuJoCo bump/tip stability PASS (`tip >= 100 N` and caregiver edge-lean tilt `< 3.0 deg`, or wall-stud anchored).
- **Tier B (Conditional Home Fit):** Passes doorway and household power, but carries one or more explicit trade-offs (e.g., overhead moving mass `> 0.75 kg` on `M01`/`M03`/`M13`).
- **Tier C (Not Home-Class):** Fails `760 mm` doorway, requires commercial multi-bay installation (`M04`, `M07`, `M10`), or is an unbuilt/unqualified humanoid concept (`REF-H1`, `REF-H2`).

## 3. Track 1 — Automated Powered Home Changers (Ranked by Tier, Overhead Mass & Footprint)

| ID | Machine | Tier | Doorway (`d_min`) | Mass & Lift Tier | Deployed Area | Power | Active / Manual DOF | Overhead Mass | Washdown | MuJoCo Stability (Slide / Tip / Lean) | Anchoring / Trade-offs |
|---|---|---|---|---|---:|---|---|---|---|---|---|
| **M11** | Under-Bed 3-Cassette Shuttle | **Tier A** | PASS (680 mm) | 65.93 kg (<=80 kg (rollable)) | 0.88 m^2 | 120 V outlet | 5->4 / 0m | 0.000 kg | High | Slide 281 N / Tip 277 N (-X_rear) / Lean 0.00 deg | rear astm f2057 wall antitip brackets and tilt wheels |
| **M06** | TravelSuitcase | **Tier A** | PASS (217 mm) | 12.44 kg (<=15 kg (1-hand)) | 0.62 m^2 | 12 V battery / 120 V | 4->3 / 3m | 0.433 kg | Medium | Slide 95 N / Tip 129 N (-Y_head) / Lean 0.01 deg | splayed legs and foldout telescoping outriggers |
| **M02** | ChangePod | **Tier A** | PASS (233 mm) | 21.66 kg (<=23 kg (1-person)) | 0.48 m^2 | 12 V battery / 120 V | 5->4 / 2m | 0.463 kg | Medium | Slide 120 N / Tip 230 N (-X_rear) / Lean 0.00 deg | gravity anti slip feet |
| **M12** | Pneumatic Parallel Frame | **Tier A** | PASS (720 mm) | 49.65 kg (<=55 kg (2-person)) | 0.78 m^2 | 120 V outlet | 4->3 / 0m | 0.570 kg | High | Slide 214 N / Tip 230 N (-X_rear) / Lean 0.00 deg | rear astm f2057 wall antitip brackets and tilt wheels |
| **M05** | WallMount Foldaway | **Tier A** | PASS (151 mm) | 44.43 kg (<=55 kg (2-person)) | 0.69 m^2 | 120 V outlet | 4->3 / 1m | 0.713 kg | Medium | Wall-anchored: 662 N shear / 233 N/bolt pull-out (lean 0.00 deg) | wall stud french cleat rails |
| **M03** | RoboNanny Bench | **Tier B** | PASS (683 mm) | 57.32 kg (<=80 kg (rollable)) | 0.86 m^2 | 120 V outlet | 10->8 / 0m | 1.338 kg | Medium | Slide 278 N / Tip 277 N (+X_front) / Lean 0.00 deg | rear astm f2057 wall antitip brackets and doorway tilt wheels; flags: overhead_moving_mass_gt_0.75kg |
| **M13** | Counterbalanced C-Arm | **Tier B** | PASS (741 mm) | 59.92 kg (<=80 kg (rollable)) | 0.80 m^2 | 120 V outlet | 3->2 / 0m | 3.916 kg | High | Slide 267 N / Tip 289 N (-X_rear) / Lean 0.00 deg | rear astm f2057 wall antitip brackets and doorway tilt wheels; flags: overhead_moving_mass_gt_0.75kg |
| **M01** | Gantry-Changer | **Tier B** | PASS (643 mm) | 68.81 kg (<=80 kg (rollable)) | 0.94 m^2 | 120 V outlet | 5->4 / 0m | 7.643 kg | Medium | Slide 292 N / Tip 281 N (+X_front) / Lean 0.00 deg | rear astm f2057 wall antitip brackets and doorway tilt wheels; flags: overhead_moving_mass_gt_0.75kg |
| **M09** | NeoPod Continuum | **Tier C** | FAIL (1068 mm) | 78.02 kg (<=80 kg (rollable)) | 1.25 m^2 | 120 V outlet | 6->4 / 1m | 11.975 kg | Medium | Slide 341 N / Tip 500 N (+X_front) / Lean 0.00 deg | gravity anti slip feet; flags: doorway_width_gt_760mm, deployed_area_gt_1.00m2, overhead_moving_mass_gt_0.75kg |

## 4. Track 2 — Zero-Electronics Caregiver Home Aids (`0` Motors, `0 W`)

| ID | Machine | Tier | Doorway (`d_min`) | Mass & Lift Tier | Deployed Area | Power | Active / Manual DOF | Overhead Mass | Washdown | MuJoCo Stability (Slide / Tip / Lean) | Anchoring / Trade-offs |
|---|---|---|---|---|---:|---|---|---|---|---|---|
| **M14** | Mechanical Assist Cradle | **Tier A** | PASS (336 mm) | 19.72 kg (<=23 kg (1-person)) | 0.54 m^2 | None (0 W) | 0->0 / 3m | 0.000 kg | High | Slide 130 N / Tip 273 N (+X_front) / Lean 0.00 deg | rear dresser edge retention c clamps |
| **M08** | Semi-Auto Mechanical | **Tier A** | PASS (744 mm) | 41.17 kg (<=55 kg (2-person)) | 0.76 m^2 | None (0 W) | 0->0 / 3m | 0.000 kg | High | Slide 186 N / Tip 184 N (-X_rear) / Lean 0.00 deg | gravity anti slip feet |

## 5. Commercial-Class Architectures & Read-Only Humanoid Baselines (`Tier C`)

| ID | Concept / Class | Tier | Mass | Overhead Moving Mass | Power / Facility Need | Washdown | Stability & Home-Fit Summary |
|---|---|---|---|---|---|---|---|
| **M04** | Diaper Carousel (Geneva Rotary Indexer) | **Tier C** | 399.94 kg | 50.804 kg | Commercial mains (5.55 m^2) | High | Fails doorway (1584 mm); designed for multi-bay commercial facilities. |
| **M07** | MultiBay Station (Multi-Bay Facility) | **Tier C** | 167.76 kg | 6.859 kg | Commercial mains (2.90 m^2) | High | Fails doorway (940 mm); designed for multi-bay commercial facilities. |
| **M10** | Conveyor Tunnel (Linear Conveyor Tunnel) | **Tier C** | 159.31 kg | 7.118 kg | Commercial mains (4.62 m^2) | High | Fails doorway (1346 mm); designed for multi-bay commercial facilities. |
| **REF-H1** | *Bare Humanoid (Anthro-01 / Pocket Pal Class)* (Read-Only Ref) | **Tier C** | 84.27 kg | ~7.68 kg bilateral arms | battery_1200_2400wh_charging_dock | Low | Inverted-pendulum bipedal balance; Milestone 22 dry textile sim required overhead 3.60 m SafetyHarnessRig fall-arrest tether. |
| **REF-H2** | *Humanoid + M14 Passive Cradle Fixture* (Read-Only Ref) | **Tier C** | 103.99 kg | ~7.68 kg bilateral arms | humanoid_dock_plus_zero_power_m14 (19.72 kg) | Medium | M14 cradle passes home bump/lean checks (tip 273 N + dresser clamps), but bipedal humanoid beside dresser still lacks passive safe retraction. |

## 6. Home Takeaway: Picking the Right Architecture for a Real House

1. **Best Hands-Free Automated Nursery Station (`M11`, Tier A):** Only motorized machine with **`0.000 kg` overhead moving mass**, `679.5 mm` doorway clearance, `0.88 m^2` dresser footprint, `277 N` lateral tip threshold, rear wall anti-tip brackets, recessed tilt-and-roll nursery transport wheels, and slide-out dishwasher-safe washdown cassettes.
2. **Best Compliant Soft-Pneumatic Nursery Station (`M12`, Tier A):** Combines low-pressure (`< 5 kPa` poppet-relieved) hip stabilization bladders with a base-driven 5-bar linkage (`0.570 kg` overhead moving mass, `719.5 mm` doorway clearance, `0.78 m^2` footprint, `230 N` lateral tip threshold, and `12 V` / `4S2P` dual-channel STO safety interlocks).
3. **Best Space-Saving Small-Room Automated Option (`M05`, Tier A):** Folds flat to **`151 mm` (`6 in`)** against a wall on stud-mounted French cleats (`662 N` total vertical shear / `233 N` per upper lag bolt across 2 studs under `toddler_p95` + `100 N` front-edge lean in MuJoCo).
4. **Best Portable Powered Tabletop Option (`M02`, Tier A):** **`21.66 kg`** single-person carryable clamshell (`0.48 m^2`, `12 V` battery bay, `0.463 kg` overhead arm mass, `230 N` tip threshold).
5. **Best Zero-Electronics Tabletop Aid & Humanoid Benchmark Fixture (`M14`, Tier A):** **`19.72 kg`** single-person carryable tabletop cradle with `0` motors, `0.000 kg` overhead mass, `<= 8.5 N` spring wrap-wings, foot-treadle Bowden wipe-web ratchet, `273 N` tip threshold, and twin rear dresser-edge anti-slide clamps.
6. **Best Zero-Electronics Standalone Changing Table (`M08`, Tier A):** Purely mechanical wooden table with `744.2 mm <= 760 mm` doorway clearance, `0.000 kg` overhead mass, `184 N` tip threshold, Grashof 4-bar pedal bolster, and 16-tooth ratchet belt.
7. **Best Ultra-Portable IATA Carry-On Automated Option (`M06`, Tier A):** Stows inside `555.4 x 359.4 x 217.4 mm` (`<= 560 x 360 x 230 mm` IATA carry-on) at **`12.44 kg`** (`<= 15 kg` one-hand carry) and deploys `-14 deg` splayed legs with fold-out telescoping Y-stabilizer outriggers (`0.62 m^2`) lifting its MuJoCo tip threshold from `46.9 N` to **`128.9 N`** (`-Y_head`).

## 7. Verification Command

```bash
PYTHONPATH=src python3 -m diaper_machines.home_fit --check
```
