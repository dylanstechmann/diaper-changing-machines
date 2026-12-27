# M03 RoboNanny Dual 5-DOF Bench Changer — Bench-Prototype Engineering Package

> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, magnetic tool-dock repeatability, splash-collar wear, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).

## 1. Reconciled M03 Doorway-Passing Tier B Baseline (10/10 Residential Complete)

| Metric | Value | Source |
| --- | ---: | --- |
| Home-Fit Tier & Track | `Tier B` / `automated_home` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |
| Washdown Tier (Upgraded) | `medium` (removable CNC splash tray + 4 snap-on elastomeric joint collars) | `machines/m03/profile.json` |
| Reconciled CAD Parts (`standard_tabbed`) | `101` (`39` fab, `26` printable, `29` COTS, `7` soft) | `machines/m03/sub-bom.json` |
| Printable STL Export Count | `24` (PrusaSlicer manifold-checked) | `machines/m03/profile.json` |
| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `57.322 kg` | `machines/m03/profile.json` |
| Honest Overhead Moving Mass (Dual 5-DOF Arms) | `1.338 kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m03/profile.json` |
| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `1261.0 x 682.7 x 1540.2 mm` (`doorway_pass: true`) | `machines/m03/profile.json` |
| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `277.34 N`, Smooth Slide `277.73 N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |
| Multi-Layer CNC/Laser DXF Profiles | `19` R2010 DXFs (incl. 4 SCARA links & washdown tray) | `builds/m03_bench_pack/dxf/` |

## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)

Generated via `uv run --extra cad --extra geom python scripts/build_m03_bench_pack.py` (`builds/m03_bench_pack/drawings/`).

| Group | Subassembly | Explode Offset (mm) | Engineering Scope |
| --- | --- | --- | --- |
| `G1` | Bench Cabinet, Countertop, Washdown Drip Tray, Anti-Tip & Tilt Wheels | `(+0, +0, -140)` | 35x35x3 mm 6061-T6 stationary nursery bench frame, birch-ply countertop & 3 front drawer fascia panels, ribbed lower shelf, removable CNC 6061-T6 under-arm-bay washdown splash tray, rear ASTM-F2057 anti-tip brackets, and left-end doorway tilt wheels. |
| `G2` | Seamless Contoured Changing Bed & Containment Bolsters | `(-120, -140, +120)` | Pocketed 6061-T6 bed structural deck shifted -85 mm left for dual-arm work bay, sealed perimeter drain curbs, contoured closed-cell PU washdown pad (900 mm top), and 92 mm containment bolsters. |
| `G3` | Under-Bench Diaper Magazine & Sealed Twist-Bagger Waste Pail | `(+0, -200, -230)` | Under-bench dual-mode supply magazine (-160 mm X fan) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal flap, and sealed waste pail (+160 mm X fan). |
| `G4` | Rear Overhead Lighting Arch & 3-Station Magnetic Tool Dock Wall | `(+160, +180, +180)` | 30x30x2.5 mm aluminum rear task-light arch plus flanged right-side magnetic quick-change tool dock wall with 3 POM bay sockets and steel kinematic alignment dowel pins. |
| `G5` | Front 5-DOF Bench Arm, Column Lift, Splash Collars & Wipe-Web Wrist | `(+180, -180, +160)` | Front Ø32 mm vertical Z-column, top NEMA-17 lift drive, dual-bore POM turret, DXF-cut 6061-T6 SCARA Link 1 & Link 2, 2 snap-on Shore-30A joint splash collars, 12 N magnetic quick-change breakaway wrist, and wipe-web roller tool. |
| `G6` | Rear 5-DOF Bench Arm, Column Lift, Splash Collars & Dual-Mode Tab Wrist | `(+180, +180, +200)` | Rear Ø32 mm vertical Z-column, top NEMA-17 lift drive, dual-bore POM turret, DXF-cut 6061-T6 SCARA Link 1 & Link 2, 2 snap-on Shore-30A joint splash collars, 12 N magnetic quick-change breakaway wrist, and dual-mode tab effector. |

## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)

| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |
| --- | --- | ---: | --- | --- | --- | --- | --- |
| `TS-01` | Residential Doorway Y-Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway) | `77.300` | `[72.500, 82.100]` | `[74.041, 80.559]` | `[20.00, +inf]` | `pass` | 77.30 mm nominal doorway clearance (72.50 mm WC min; exact 682.7 mm full B-Rep Y envelope) allows rolling M03 lengthwise on left-end tilt wheels straight through 760 mm interior doorways. |
| `TS-02` | Dual 5-DOF Arm-to-Arm XY Anti-Collision Separation Reserve Above 45.0 mm Minimum Policy | `141.000` | `[138.400, 143.600]` | `[139.156, 142.844]` | `[40.00, +inf]` | `pass` | 141.00 mm nominal reserve above the 45.0 mm policy floor (138.40 mm WC min) prevents front and rear 5-DOF SCARA arms from colliding during coordinated peel/wipe passes. |
| `TS-03` | Vertical Z-Column 32.0 mm Steel Mast to Dual-Bore 32.6 mm POM Turret Radial Clearance | `0.305` | `[0.223, 0.387]` | `[0.243, 0.367]` | `[0.10, 0.50]` | `pass` | 0.305 mm nominal radial clearance (0.223..0.387 mm WC), or press-fit COTS Ø32 mm ID flanged polymer/bronze sleeve bushings to guarantee low-drag passive upward spring lift. |
| `TS-04` | Shoulder & Elbow 4.0 mm Joint Seam Axial Running Clearance Around 3.2 mm Elastomeric Splash Collar | `0.800` | `[0.460, 1.140]` | `[0.559, 1.041]` | `[0.15, 1.40]` | `pass` | 0.80 mm total nominal axial play (0.40 mm/side; 0.46..1.14 mm WC) shields shoulder/elbow bearing seams from washdown spray without adding rotational drag. |
| `TS-05` | 12 N Quick-Change Magnetic Breakaway Wrist Upper-to-Lower Seat Concentricity Clearance | `0.250` | `[0.130, 0.370]` | `[0.164, 0.336]` | `[0.08, 0.45]` | `pass` | 0.250 mm nominal radial clearance (0.13..0.37 mm WC) allows crisp magnetic redocking at the 3-station dock wall and snag-free <= 12 N decouple on impact. |
| `TS-06` | Removable 90.0 mm CNC Under-Arm-Bay Washdown Splash Tray Total Bilateral Clearance (Bed to Column Flanges) | `36.000` | `[34.850, 37.150]` | `[35.066, 36.934]` | `[12.00, +inf]` | `pass` | 36.00 mm total nominal bilateral gap (symmetric 18.0 mm per side at X=400 mm; 34.85 mm WC min) allows effortless tool-free lift-out cleaning of the washdown drip tray between changes. |

## 4. Dual 5-DOF SCARA Kinematics, Column Lift & Medium Washdown Audit (Analytical — Unmeasured)

### 4.1 SCARA Link Bending & Backdrivable Z-Column Retraction Screening
- **Analytic 5-DOF Reach Annulus:** `[32.0, 422.0] mm`; `6061-T6` Link 1 cantilever stress under `12 N` breakaway hit is `9.84 MPa` (`SF = 28.0x`).
- **Backdrivable `TR8x8` Z-Columns:** `tan(lambda) = 0.3638 > mu = 0.14`; `26 N` return spring yields `+19.3 N`/arm net passive upward retract on STO cut.

| Column Lift & Wrist Architecture | Passive Upward Retract Safe? | Analytical Verdict |
| --- | --- | --- |
| `self_locking_tr8x2_column_screw_rejected` | `False` | REJECTED — single-start TR8x2 screw is self-locking and stalls both 5-DOF arms over the changing pad on AC power loss |
| `rigid_bolted_tool_no_breakaway_rejected` | `False` | REJECTED — removing the 12 N magnetic quick-change wrist collar allows rigid SCARA contact spikes on motor stall |
| `backdrivable_tr8x8_plus_upward_spring_and_12n_magnetic_dock_recommended` | `True` | RECOMMENDED — 4-start TR8x8 leadscrew (tan(lambda)=0.364 > mu=0.14) + upward return spring (+19.3 N net lift/arm) + 12 N magnetic quick-change wrists guarantee passive upward clear on STO cut (unmeasured) |

### 4.2 Medium-Tier Washdown Upgrade & Honest Tier B Classification
- **Washdown Upgrade (`low -> medium`):** Removable CNC 6061-T6 under-arm-bay washdown splash tray (90 x 510 x 6 mm, m03_arm_bay_washdown_tray.dxf); 4x printable snap-on Shore-30A elastomeric joint splash collars covering front/rear shoulder and elbow pivot seams.
- **Honest Home-Fit Tier:** Honest Tier B classification: M03 passes the <= 760 mm residential doorway gate (682.7 mm), >= 100 N stability gate, and medium washdown tier, while its twin articulated 5-DOF bench arms (1.338 kg) exceed the strict 0.75 kg Tier A overhead moving mass cap.

### 4.3 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)

| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `FJ-01` | 35x35x3 mm 6061-T6 bench cabinet frame, birch countertop & pocketed bed pan | M6x20 ISO 4762 A2-70 SHCS + corner gussets | `44` | `556.6` | `69.6` | `130.0` | `6.5` | `unmeasured` |
| `FJ-02` | Twin Ø32 mm Z-column base flanges (2x) & top NEMA-17 lift-motor caps (2x) | M6x20 SHCS (flanges) + M3x10 SHCS (NEMA-17 caps) | `16` | `220.0` | `27.5` | `328.9` | `6.5` | `unmeasured` |
| `FJ-03` | Front & rear SCARA shoulder/elbow pivot pins, 608-2RS retainers & wrist adapter discs | M5 shoulder lock screws + hardened steel dowel pins | `12` | `90.0` | `15.0` | `426.7` | `4.2` | `unmeasured` |
| `FJ-04` | Right-side 3-station magnetic tool dock wall & rear overhead task-light arch | M6x20 ISO 4762 A2-70 SHCS + flanged locknuts | `12` | `120.0` | `20.0` | `452.2` | `6.5` | `unmeasured` |
| `FJ-05` | Rear ASTM-F2057 wall anti-tip brackets (2x) & left-end doorway tilt-wheel brackets (2x) | 8x M6x20 SHCS + 2x 5/16 in x 3 in wood-stud lag screws + 2x M8 wheel axles | `12` | `562.3` | `281.2` | `32.2` | `6.5` | `unmeasured` |

## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`19` Profiles)

| DXF File | Material | Thickness (mm) | Recommended Process |
| --- | --- | ---: | --- |
| `m03_bench_countertop_deck.dxf` | `birch_ply` | `16.0` | CNC router birch-ply nursery bench countertop (6 frame holes + 2x 32.5 mm Z-column bores) |
| `m03_arm_bay_washdown_tray.dxf` | `aluminum_6061` | `6.0` | 3-axis CNC mill removable under-arm-bay washdown splash tray (3 drip pockets + 4 locator holes) |
| `m03_bench_lower_shelf.dxf` | `aluminum_6061` | `6.0` | 3-axis CNC mill ribbed lower bench shelf (6 weight-relief pockets + 6 M6 holes) |
| `m03_bench_front_drawer_panel_1.dxf` | `birch_ply` | `6.0` | CNC router front storage drawer fascia #1 (4x M5 mount holes) |
| `m03_bench_front_drawer_panel_2.dxf` | `birch_ply` | `6.0` | CNC router front storage drawer fascia #2 (4x M5 mount holes) |
| `m03_bench_front_drawer_panel_3.dxf` | `birch_ply` | `6.0` | CNC router front storage drawer fascia #3 (4x M5 mount holes) |
| `m03_bed_structural_deck.dxf` | `aluminum_6061` | `16.0` | 3-axis CNC mill changing bed structural deck pan (844x484x16 mm, 6 pockets + 6 M6 holes) |
| `m03_arm_front_column_top_cap.dxf` | `aluminum_6061` | `10.0` | CNC mill front Z-column NEMA-17 lift-motor top cap (22.2 mm pilot + 4x M3) |
| `m03_arm_rear_column_top_cap.dxf` | `aluminum_6061` | `10.0` | CNC mill rear Z-column NEMA-17 lift-motor top cap (22.2 mm pilot + 4x M3) |
| `m03_arm_front_link1.dxf` | `aluminum_6061` | `12.0` | Waterjet / 3-axis CNC mill front 5-DOF SCARA Link 1 (L=225 mm, 14.5 & 10.5 mm bores) |
| `m03_arm_front_link2.dxf` | `aluminum_6061` | `10.0` | Waterjet / 3-axis CNC mill front 5-DOF SCARA Link 2 (L=205 mm, twin 10.5 mm bores) |
| `m03_arm_rear_link1.dxf` | `aluminum_6061` | `12.0` | Waterjet / 3-axis CNC mill rear 5-DOF SCARA Link 1 (L=225 mm, 14.5 & 10.5 mm bores) |
| `m03_arm_rear_link2.dxf` | `aluminum_6061` | `10.0` | Waterjet / 3-axis CNC mill rear 5-DOF SCARA Link 2 (L=205 mm, twin 10.5 mm bores) |
| `m03_wall_antitip_bracket_left.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (left, 2x M6 holes) |
| `m03_wall_antitip_bracket_right.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (right, 2x M6 holes) |
| `m03_transport_wheel_bracket_front.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle hole) |
| `m03_transport_wheel_bracket_rear.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle hole) |
| `bench_waste_peel_rocker_front.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant under-bench waste peel rocker (front, 6.6 mm pivot bore) |
| `bench_waste_peel_rocker_rear.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant under-bench waste peel rocker (rear, 6.6 mm pivot bore) |

## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.

| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |
| --- | --- | --- | --- | --- |
| `BTP-01` | `pinch_force_limit` | Dual 12 N Magnetic Quick-Change Breakaway Wrists & SCARA Pinch Force Characterization | `unmeasured` | Peak breakaway force <= 12.0 N nominal (<= 15.0 N eccentric worst-case); post-decouple residual <= 2.0 N on both arms. |
| `BTP-02` | `power_loss_retraction` | Power-Loss Passive Upward Twin Z-Column Spring Retraction Timing | `unmeasured` | Both front and rear Z-columns passively retract upward >= 90% travel in <= 0.65 s with zero downward fall onto pad. |
| `BTP-03` | `e_stop_latency` | Hardware E-Stop Dual-Channel 24 V STO Safety Relay & Dual-Arm Drive Bus Cutoff Latency | `unmeasured` | Electrical STO <= 25 ms completely independent of firmware; single welded relay contact prevents restart. |
| `BTP-04` | `scald_pressure_cutoff` | Zero-Heater / Non-Pressurized Damp Wipe Confirmation & Column Motor Thermal Audit | `unmeasured` | Confirmed zero scald/pressurized-spray paths; accessible touch surfaces <= 40.0 C. |
| `BTP-05` | `uv_shutter_interlock` | UV-C Emitter Non-Applicability Confirmation | `unmeasured` | Confirmed zero UV-C emitters installed. |
| `BTP-06` | `sanitization_barrier` | Medium-Tier Washdown Audit: Removable Drip Tray, 4 Joint Splash Collars & Sealed Waste Pail | `unmeasured` | Zero tracer ingress inside shoulder/elbow 608-2RS bearings or column base flanges; splash tray and waste pail detach cleanly tool-free. |
| `BTP-07` | `structural_bench_arm` | 3-Station Magnetic Tool-Dock Repeatability, Arm Anti-Collision & Splash-Collar Endurance | `unmeasured` | Dock seating repeatability <= 0.30 mm; zero accidental undock during sweep; >= 45 mm arm separation maintained; zero collar tearing. |
| `BTP-08` | `structural_bench_arm` | 2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test | `unmeasured` | Clean 760 mm doorway passage (682.7 mm Y depth); deck permanent set <= 0.10 mm; bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s. |

## 7. Reproduction Commands

```bash
# Regenerate & verify M03 bench-prototype JSON + Markdown dossier (stock python3)
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m03 --generate
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m03 --check

# Build fail-closed M03 drawings, 7 STEPs, 19 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules
uv run --extra cad --extra geom python scripts/build_m03_bench_pack.py
```
