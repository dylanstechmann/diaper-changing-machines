# M01 Full Normalized 3-DOF Gantry Changer — Bench-Prototype Engineering Package

> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, CoreXY belt dynamics, warm-mist thermal limits, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).

## 1. Reconciled M01 Doorway-Passing Tier B Baseline (10/10 Residential Complete)

| Metric | Value | Source |
| --- | ---: | --- |
| Home-Fit Tier & Track | `Tier B` / `automated_home` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |
| Reconciled CAD Parts (`standard_tabbed`) | `130` (`48` fab, `33` printable, `35` COTS, `14` soft) | `machines/m01/sub-bom.json` |
| Printable STL Export Count | `31` (PrusaSlicer manifold-checked) | `machines/m01/profile.json` |
| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `68.806 kg` | `machines/m01/profile.json` |
| Honest Overhead Moving Mass (Bridge + Carriage + Z-Mast) | `7.643 kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m01/profile.json` |
| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `1468.5 x 642.7 x 1686.5 mm` (`doorway_pass: true`) | `machines/m01/profile.json` |
| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `281.25 N`, Smooth Slide `291.80 N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |
| Multi-Layer CNC/Laser DXF Profiles | `22` R2010 DXFs | `builds/m01_bench_pack/dxf/` |

## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)

Generated via `uv run --extra cad --extra geom python scripts/build_m01_bench_pack.py` (`builds/m01_bench_pack/drawings/`).

| Group | Subassembly | Explode Offset (mm) | Engineering Scope |
| --- | --- | --- | --- |
| `G1` | Cabinet Frame, Subdecks, Base CoreXY Drives, Anti-Tip & Tilt Wheels | `(+0, +0, -140)` | 35x35x3 mm 6061-T6 cabinet frame, pocketed structural top subdeck & lower motor shelf, base-mounted NEMA-23 CoreXY drives + GT2 pulleys, front doors, Shore-30A feet, rear ASTM-F2057 wall anti-tip brackets, and left-end doorway tilt wheels. |
| `G2` | Seamless Contoured Changing Bed & Containment Bolsters | `(+0, -140, +120)` | Pocketed 6061-T6 bed structural deck pan, sealed perimeter drain curbs, contoured closed-cell PU washdown mattress (900 mm top), and 92 mm tapered side containment bolsters. |
| `G3` | Left Diaper Magazine & Right Sealed Twist-Bagger Waste Chute | `(+0, +0, -180)` | Left cantilevered dual-mode supply magazine on cabinet wall rail (-180 mm X fan) and right floor-grounded sealed waste pail plinth, frame tie bar, peel rockers, odor-seal flap, and drop chute (+180 mm X fan). |
| `G4` | Overhead Gantry Uprights, Y-Rails, Corner Idlers & Console | `(+0, +140, +160)` | Four 35x35x3 mm 6061-T6 gantry columns, Y-side tie beams, twin 16 mm hardened steel Y-guide shafts with printable PETG end supports, 4 flanged GT2 CoreXY corner idlers, status beacon mast, and caregiver console. |
| `G5` | Moving X-Y Bridge, Carriage, Spring-Retract Z-Mast & Bellows | `(+0, +0, +260)` | Moving POM Y-trucks, CNC bridge end riser plates, twin 16 mm hardened steel X-bridge shafts, CNC X-carriage plate + bearings, passive upward return spring stop, Z-plunge mast, and 4-pleat pinch-guard accordion bellows. |
| `G6` | 12 N Breakaway Collar, Wipe-Web Cassette, Mist/Air Manifold & Gripper | `(+140, -140, +220)` | Calibrated 12 N N52 magnetic breakaway tool collar, CNC 6061-T6 toolhead carrier plate, quick-release compact wipe-web cassette (one-way ratchet), warm-mist/laminar air-knife manifold, and dual-mode tab effector. |

## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)

| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |
| --- | --- | ---: | --- | --- | --- | --- | --- |
| `TS-01` | Residential Doorway Y-Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway) | `117.300` | `[112.550, 122.050]` | `[114.055, 120.545]` | `[20.00, +inf]` | `pass` | 117.30 mm nominal doorway clearance (112.55 mm WC min; exact 642.7 mm full B-Rep Y envelope) enables rolling M01 lengthwise on left-end tilt wheels through 760 mm interior doorways. |
| `TS-02` | Twin 16.0 mm Hardened Steel X-Bridge Shaft to POM Bearing Bore Radial Clearance | `0.253` | `[0.188, 0.319]` | `[0.202, 0.304]` | `[0.08, 0.45]` | `pass` | 0.253 mm nominal radial clearance (0.188..0.319 mm WC), or press-fit COTS LM16UU linear ball bearings into the POM housing for low-friction CoreXY motion. |
| `TS-03` | Overhead Y-Rail Span Parallelism Across 960.0 mm Gantry Uprights (Fixed-Left / Floating-Right) | `0.950` | `[0.250, 1.650]` | `[0.520, 1.380]` | `[0.20, 2.40]` | `pass` | 0.95 mm nominal float reserve (0.25..1.65 mm WC); tighten right Y-truck bolts only after sweeping Y-bridge end-to-end so the bridge cannot bind. |
| `TS-04` | X-Carriage Right-End Travel Envelope Reserve Inside Gantry Uprights | `73.000` | `[71.350, 74.650]` | `[71.994, 74.006]` | `[20.00, +inf]` | `pass` | 73.00 mm nominal reserve (71.35 mm WC min) accommodates physical elastomer end bumpers ahead of the gantry uprights. |
| `TS-05` | 12 N Z-Mast Magnetic Breakaway Collar Upper-to-Lower Seat Concentricity Clearance | `0.250` | `[0.120, 0.380]` | `[0.156, 0.344]` | `[0.08, 0.45]` | `pass` | 0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 12 N across oblique X-Y-Z contacts. |
| `TS-06` | Full-Plunge Toolhead Wipe-Roller Clearance Above toddler_p95 Torso Envelope (110 mm Mechanical Hard Stop) | `80.280` | `[76.680, 83.880]` | `[77.719, 82.841]` | `[40.00, +inf]` | `pass` | 80.28 mm nominal vertical clearance above toddler_p95 torso datum at mechanical Z hard stop (76.68 mm WC min) while X workzone remains confined to perineal zone [110, 270] mm. |

## 4. Twin X-Bridge Deflection, Base CoreXY Drive & Honest Tier B Audit (Analytical — Unmeasured)

### 4.1 Twin `16 mm` Hardened Steel Bridge Shafts & Passive Upward Z-Retract Screening
- **Euler-Bernoulli Bridge Deflection (`920 mm` span, `3.2 kg` carriage):** `0.3958 mm` (limit `0.50 mm`); peak rail bending stress `8.98 MPa` (`SF = 55.7x`).
- **Base-Mounted CoreXY NEMA-23 Sizing:** Peak drive force `22.8 N` -> `0.376 N·m` vs. `1.26 N·m` holding torque (`SF = 3.36x`); passive upward Z-return spring `72 N` yields `+40.6 N` net upward retract on STO cut.

| Z-Mast & Drive Architecture | Passive Upward Retract Safe? | Analytical Verdict |
| --- | --- | --- |
| `self_locking_tr8x2_z_screw_rejected` | `False` | REJECTED — self-locking TR8x2 screw jams Z-mast downward over bed on AC mains loss |
| `overhead_carriage_mounted_motors_rejected` | `False` | REJECTED — mounting NEMA-23 motors on the moving X-bridge adds >2.2 kg unnecessary overhead inertia |
| `base_corexy_plus_spring_return_z_mast_recommended` | `True` | RECOMMENDED — lower-cabinet CoreXY NEMA-23 drives (SF=3.36) + backdrivable belt/spring Z-mast delivers +40.6 N net upward passive retract on STO cut (unmeasured) |

### 4.2 Cabinet Frame Proof Stress & Honest Tier B Classification
- **Cabinet Support Beams (`35x35x3 mm` 6061-T6 at `556.6 N` `2.5x` Proof):** `17.86 MPa` (`SF = 15.5x` vs. `276 MPa` yield).
- **Honest Home-Fit Tier:** Honest Tier B classification: M01 passes the <= 760 mm residential doorway gate (642.7 mm) and >= 100 N stability gate, while its overhead moving X-Y gantry bridge + Z-mast (7.643 kg) exceeds the strict 0.75 kg Tier A overhead moving mass ceiling.

### 4.3 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)

| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `FJ-01` | 35x35x3 mm 6061-T6 cabinet base, top subdeck & 4 overhead gantry uprights | M6x20 ISO 4762 A2-70 SHCS + corner gussets | `48` | `556.6` | `69.6` | `130.0` | `6.5` | `unmeasured` |
| `FJ-02` | Lower-cabinet CoreXY NEMA-23 drive motor flanges (2x) & corner GT2 idlers (4x) | M5x16 ISO 4762 A2-70 SHCS + M8 idler shoulder studs | `12` | `180.0` | `22.5` | `284.4` | `5.0` | `unmeasured` |
| `FJ-03` | X-bridge end riser plates (2x), 16 mm shaft clamps & X-carriage bearing blocks | M6x25 ISO 4762 A2-70 SHCS + nyloc nuts | `16` | `140.0` | `17.5` | `516.9` | `6.5` | `unmeasured` |
| `FJ-04` | Z-mast magnetic breakaway upper flange & toolhead carrier plate | M5x14 ISO 4762 A2-70 SHCS + medium threadlocker | `12` | `60.0` | `15.0` | `426.7` | `4.2` | `unmeasured` |
| `FJ-05` | Rear ASTM-F2057 wall anti-tip brackets (2x) & left-end doorway tilt-wheel brackets (2x) | 8x M6x20 SHCS + 2x 5/16 in x 3 in wood-stud lag screws + 2x M8 wheel axles | `12` | `675.0` | `337.5` | `26.8` | `6.5` | `unmeasured` |

## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`22` Profiles)

| DXF File | Material | Thickness (mm) | Recommended Process |
| --- | --- | ---: | --- |
| `m01_cabinet_top_subdeck.dxf` | `aluminum_6061` | `12.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 M6 bolt holes) |
| `m01_cabinet_lower_motor_shelf.dxf` | `aluminum_6061` | `6.0` | 3-axis CNC mill (6 pockets + dual NEMA-23 CoreXY base motor bolt patterns) |
| `m01_cabinet_front_door_left.dxf` | `aluminum_6061` | `5.0` | Laser / router front access door panel (left, 4x M5 hinge/latch holes) |
| `m01_cabinet_front_door_right.dxf` | `aluminum_6061` | `5.0` | Laser / router front access door panel (right, 4x M5 hinge/latch holes) |
| `m01_bed_structural_deck.dxf` | `aluminum_6061` | `16.0` | 3-axis CNC mill changing bed pan (844x484x16 mm, 6 weight-relief pockets + 6 M6 mount holes) |
| `m01_side_mag_mount_bracket_front.dxf` | `aluminum_6061` | `14.0` | CNC / waterjet left diaper magazine cantilevered bracket (front, 3x M6 holes) |
| `m01_side_mag_mount_bracket_rear.dxf` | `aluminum_6061` | `14.0` | CNC / waterjet left diaper magazine cantilevered bracket (rear, 3x M6 holes) |
| `m01_side_waste_floor_plinth.dxf` | `aluminum_6061` | `16.0` | Waterjet / CNC right-side waste pail floor plinth (4x M6 anchor holes) |
| `m01_side_waste_frame_tie.dxf` | `aluminum_6061` | `14.0` | CNC / laser structural tie bar joining waste plinth to cabinet (2x M6 holes) |
| `m01_operator_console_mount_arm.dxf` | `aluminum_6061` | `7.1` | Laser / CNC operator display console mounting bracket (2x M5 holes) |
| `m01_bridge_end_plate_left.dxf` | `aluminum_6061` | `24.0` | 3-axis CNC mill X-bridge end riser plate (left, twin 16.2 mm shaft bores + 2x M6) |
| `m01_bridge_end_plate_right.dxf` | `aluminum_6061` | `24.0` | 3-axis CNC mill X-bridge end riser plate (right, twin 16.2 mm shaft bores + 2x M6) |
| `m01_x_carriage_plate.dxf` | `aluminum_6061` | `10.0` | 3-axis CNC mill X-carriage top plate carrying spring-return Z-mast (4x M5 holes) |
| `m01_toolhead_carrier_plate.dxf` | `aluminum_6061` | `12.0` | 3-axis CNC mill breakaway multi-function toolhead carrier plate (8x M5 holes) |
| `m01_wall_antitip_bracket_left.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (left, 2x M6 holes) |
| `m01_wall_antitip_bracket_right.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (right, 2x M6 holes) |
| `m01_transport_wheel_bracket_front.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle hole) |
| `m01_transport_wheel_bracket_rear.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle hole) |
| `side_waste_peel_rocker_front.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant waste chute peel rocker (front, 6.6 mm pivot bore) |
| `side_waste_peel_rocker_rear.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant waste chute peel rocker (rear, 6.6 mm pivot bore) |
| `th_wipe_ratchet_wheel.dxf` | `pom_acetal` | `5.6` | CNC / laser 14-tooth one-way anti-backfeed wipe-web ratchet wheel |
| `th_wipe_ratchet_pawl.dxf` | `pom_acetal` | `5.2` | CNC / laser anti-reverse wipe-web ratchet pawl |

## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.

| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |
| --- | --- | --- | --- | --- |
| `BTP-01` | `pinch_force_limit` | 12 N Magnetic Breakaway Toolhead Collar & Pinch-Guard Accordion Bellows Characterization | `unmeasured` | Peak breakaway force <= 12.0 N nominal (<= 15.0 N worst-case eccentric); post-decouple residual <= 2.0 N; zero 10 mm finger pinch gap. |
| `BTP-02` | `power_loss_retraction` | Power-Loss Upward Spring-Return Z-Mast Retraction Timing Verification | `unmeasured` | Z-mast retracts passively upward away from occupant in <= 0.60 s with zero downward creep or post-cut contact. |
| `BTP-03` | `e_stop_latency` | Hardware E-Stop Dual-Channel 24 V STO Safety Relay & CoreXY/Z Bus Cutoff Latency | `unmeasured` | Electrical STO <= 25 ms completely independent of MCU firmware; single welded relay contact locks out restart. |
| `BTP-04` | `scald_pressure_cutoff` | Warm-Mist Gravity Tank, 40 C Bimetallic Thermal Fuse & 38 C Mechanical Mixing Valve Audit | `unmeasured` | Outlet mist <= 38.0 C and <= 15.0 kPa under normal and shorted-FET fault; warm air-knife <= 40.0 C. |
| `BTP-05` | `uv_shutter_interlock` | UV-C Emitter Non-Applicability Confirmation | `unmeasured` | Confirmed zero UV-C emitters installed. |
| `BTP-06` | `sanitization_barrier` | Washdown Bed, Quick-Release Wipe Cassette, Sealed Waste Chute & Lower-Cabinet Splash Isolation | `unmeasured` | Zero tracer ingress into lower-cabinet CoreXY motor bay; zero soiled wipe back-feed across ratchet pawl. |
| `BTP-07` | `structural_gantry_bench` | Twin 16 mm X-Bridge Static Deflection & CoreXY Belt Tension / Idler Endurance Test | `unmeasured` | Measured mid-span deflection <= 0.50 mm; zero belt derailment, bearing binding, or shaft scoring. |
| `BTP-08` | `structural_gantry_bench` | 2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test | `unmeasured` | Clean 760 mm doorway passage (642.7 mm Y depth); deck permanent set <= 0.10 mm; bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s. |

## 7. Reproduction Commands

```bash
# Regenerate & verify M01 bench-prototype JSON + Markdown dossier (stock python3)
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m01 --generate
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m01 --check

# Build fail-closed M01 drawings, 7 STEPs, 22 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules
uv run --extra cad --extra geom python scripts/build_m01_bench_pack.py
```
