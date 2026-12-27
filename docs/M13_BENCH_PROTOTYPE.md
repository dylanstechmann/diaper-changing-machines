# M13 Counterbalanced 2-DOF C-Arm Orbital Arc Changer — Bench-Prototype Engineering Package

> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, trunnion roller drag, rear detent bumper impact durability, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).

## 1. Reconciled M13 Doorway-Passing Tier B Baseline (4/4 Clean-Sheet Complete)

| Metric | Value | Source |
| --- | ---: | --- |
| Home-Fit Tier & Track | `Tier B` / `automated_home` (honest overhead mass `> 0.75 kg`) | `machines/home-fit-summary.json` |
| Reconciled CAD Parts (`standard_tabbed`) | `102` (`29` fab, `26` printable, `36` COTS, `11` soft) | `machines/m13/sub-bom.json` |
| Printable STL Export Count | `24` (PrusaSlicer manifold-checked) | `machines/m13/profile.json` |
| Estimated Dry Mass (Rollable Furniture `<= 80 kg`) | `59.917 kg` | `machines/m13/profile.json` |
| Honest Overhead Moving Mass (C-Arm Rail + Head) | `3.916 kg` (explicitly exceeds `0.75 kg` Tier A cap -> **Tier B**) | `machines/m13/profile.json` |
| Compact Stowed & Deployed Footprint (`<= 760 mm` Doorway) | `1075.5 x 741.1 x 1250.9 mm` (`doorway_pass: true`) | `machines/m13/profile.json` |
| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `289.06 N`, Smooth Slide `267.19 N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |
| Multi-Layer CNC/Laser DXF Profiles | `20` R2010 DXFs (incl. `m13_carm_curved_rail.dxf`) | `builds/m13_bench_pack/dxf/` |

## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)

Generated via `uv run --extra cad --extra geom python scripts/build_m13_bench_pack.py` (`builds/m13_bench_pack/drawings/`).

| Group | Subassembly | Explode Offset (mm) | Engineering Scope |
| --- | --- | --- | --- |
| `G1` | Pedestal Frame, Subdecks, Anti-Tip & Doorway Tilt Wheels | `(+0, +0, -140)` | 35x35x3 mm 6061-T6 compact 530 mm pedestal frame, pocketed top subdeck & left service shelf, Shore-30A feet, rear ASTM-F2057 wall anti-tip brackets, and left-end lengthwise doorway tilt wheels. |
| `G2` | Seamless Contoured Changing Bed & Containment Bolsters | `(+0, -140, +130)` | Pocketed 6061-T6 changing deck pan, sealed POM perimeter drain curbs, seamless closed-cell PU foam washdown mattress, and tapered 92 mm side containment bolsters. |
| `G3` | Lower-Bay Diaper Magazine & Removable Sealed Waste Pail | `(-120, -220, -230)` | Left-bay pre-spread dual-mode diaper magazine (-160 mm X fan) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal interlock flap, twist-seal liner ring, and sealed waste pail (+160 mm X fan), keeping right-bay counterweight pocket open. |
| `G4` | Compact Rear Orbital Pedestal, HTD Drive & Trunnion Rollers | `(+0, +220, +0)` | Compact 60x60x5 mm steel rear stanchion + weighted floor plinth (<=760 mm total depth), NEMA-23 backdrivable HTD belt drive, twin CNC aluminum trunnion cheeks, 4 POM guide rollers, and Shore-30A rear park detent bumper. |
| `G5` | Curved 6061-T6 Orbital C-Arm Rail & Steel Counterweight | `(+180, +140, +220)` | Constant-curvature R=365 mm (140 deg span) 6061-T6 curved orbital rail (DXF-exported profile) mated flush to laminated steel rear counterweight guaranteeing strictly negative passive gravity return torque. |
| `G6` | Radial Plunge Head, 12 N Breakaway & Wipe-Web Cassette | `(+220, -140, +240)` | Bored POM radial linear guide, outward passive return spring + hard-stop collar, 20 mm radial shaft, calibrated 12 N N52 magnetic breakaway collar, quick-release compact wipe-web cassette, and dual-mode tab effector. |

## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)

| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |
| --- | --- | ---: | --- | --- | --- | --- | --- |
| `TS-01` | Compact Doorway Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway) | `18.890` | `[14.140, 23.640]` | `[15.629, 22.151]` | `[10.00, +inf]` | `pass` | 18.89 mm nominal doorway clearance (14.14 mm WC min) allows rolling M13 lengthwise on left-end tilt wheels straight through 760 mm interior doorways without removing the orbital C-arm. |
| `TS-02` | Curved C-Arm Rail Radial Running Clearance Across Paired POM Trunnion Guide Rollers | `0.800` | `[0.180, 1.420]` | `[0.469, 1.131]` | `[0.10, 1.60]` | `pass` | 0.80 mm nominal adjusted running play (0.18..1.42 mm WC); mount outer roller axles on +-1.5 mm eccentric bushings to dial zero-rattle low-friction rolling for BTP-07. |
| `TS-03` | Trunnion Cheek Axial Gap Around 28.0 mm Curved C-Arm Rail (With 0.75 mm PTFE Thrust Pads) | `0.500` | `[0.040, 0.960]` | `[0.219, 0.781]` | `[0.02, 1.10]` | `pass` | 0.50 mm nominal axial running clearance (0.04..0.96 mm WC); shim cheek spacer stack with 0.1 mm stainless peel shims so rail glides freely without lateral binding. |
| `TS-04` | Radial Plunge 20.0 mm Steel Shaft to Bored 20.5 mm POM Guide Housing Radial Clearance | `0.253` | `[0.175, 0.332]` | `[0.192, 0.315]` | `[0.08, 0.45]` | `pass` | 0.253 mm nominal radial clearance (0.175..0.332 mm WC), or press-fit COTS LM20UU linear ball bushing to ensure smooth passive outward spring return. |
| `TS-05` | 12 N Radial Magnetic Breakaway Collar Upper-to-Lower Seat Concentricity Clearance | `0.250` | `[0.120, 0.380]` | `[0.156, 0.344]` | `[0.08, 0.45]` | `pass` | 0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 12 N across oblique radial/orbital hits. |
| `TS-06` | Sweeping Steel Counterweight Clearance to Rear 60x60 Pedestal Column Front Face (+20 deg Max Orbit) | `30.510` | `[28.510, 32.510]` | `[29.068, 31.952]` | `[20.00, +inf]` | `pass` | 30.51 mm nominal clearance (28.51 mm WC min) prevents counterweight grazing the compact pedestal stanchion across the entire [-52, +20] deg orbital sweep. |

## 4. Orbital Counterbalance, Curved Rail Bending & Honest Tier B Audit (Analytical — Unmeasured)

### 4.1 Passive Gravity Counterbalance & Orbital Drive Screening
- **B-Rep Component Masses:** Curved `6061-T6` orbital rail `2.420 kg`, steel tail counterweight `3.702 kg`, radial breakaway head `1.496 kg`.
- **Full-Sweep Gravity Return Torque (`[-52°, +20°]`):** `[-15.27, -6.08] N·m` (strictly `< -0.25 N·m` everywhere; peak drive `15.27 N·m <= 28 N·m`, `SF = 1.83`; trunnion engagement margin `25.0° >= 10°`).

| Counterbalance & Drive Architecture | Passive Rear Return Safe? | Analytical Verdict |
| --- | --- | --- |
| `uncounterweighted_active_brake_rejected` | `False` | REJECTED — removing the rear counterweight leaves positive forward gravity torque over the bed on brake/power loss |
| `self_locking_worm_gearbox_rejected` | `False` | REJECTED — self-locking worm gear prevents passive counterweight swing to rear park detent on power cut |
| `steel_counterweight_plus_backdrivable_htd_belt_recommended` | `True` | RECOMMENDED — 3.70 kg steel tail counterweight + backdrivable HTD belt sustains strictly negative gravity torque [-15.27, -6.08] N·m (SF=1.83 vs. 28 N·m motor ceiling, unmeasured) |

### 4.2 Curved `6061-T6` Rail Section & Honest Tier B Classification
- **Curved Rail (`28 x 36 mm`, `I_x = 108864.0 mm⁴`):** Cantilever bending stress under head weight + `12 N` breakaway hit is `1.85 MPa` (`SF = 149.1` vs. `6061-T6` yield).
- **Honest Home-Fit Tier:** Honest Tier B classification: M13 passes the <= 760 mm residential doorway gate (741.1 mm) and >= 100 N stability gate, while its counterbalanced overhead orbital C-arm rail + head mass (3.916 kg) exceeds the strict 0.75 kg Tier A overhead cap.

### 4.3 ISO A2-70 / Grade 10.9 Fastener Joint Load Schedule (Analytical — Unmeasured)

| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `FJ-01` | 35x35x3 mm 6061-T6 pedestal frame corners, top subdeck & pocketed bed pan | M6x20 ISO 4762 A2-70 SHCS + corner gussets | `44` | `556.6` | `69.6` | `130.0` | `6.5` | `unmeasured` |
| `FJ-02` | Compact 60x60x5 mm rear orbital stanchion, floor plinth & side gussets | M8x25 ISO 4762 A2-70 SHCS + lock washers | `12` | `380.0` | `47.5` | `338.5` | `15.0` | `unmeasured` |
| `FJ-03` | Trunnion roller cheek plates (2x), 4x POM roller axles & NEMA-23 HTD mount | M8 shoulder axles (4x) + M6x20 / M5x16 A2-70 SHCS | `16` | `260.0` | `65.0` | `247.4` | `12.0` | `unmeasured` |
| `FJ-04` | Steel rear counterweight tail plates bolted to curved C-arm orbital rail | 4x M8x90 ISO 4762 Grade 10.9 SHCS + Nord-Lock washers | `4` | `108.9` | `27.2` | `1028.0` | `22.0` | `unmeasured` |
| `FJ-05` | Rear ASTM-F2057 wall anti-tip brackets (2x) & left-end doorway tilt-wheel brackets (2x) | 8x M6x20 SHCS + 2x 5/16 in x 3 in wood-stud lag screws + 2x M8 wheel axles | `12` | `587.8` | `293.9` | `30.8` | `6.5` | `unmeasured` |

## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`20` Profiles)

| DXF File | Material | Thickness (mm) | Recommended Process |
| --- | --- | ---: | --- |
| `m13_carm_curved_rail.dxf` | `aluminum_6061` | `28.0` | Waterjet / 3-axis CNC mill (R=365 mm, 140 deg curved orbital arc + 3 mounting holes) |
| `m13_cabinet_top_subdeck.dxf` | `aluminum_6061` | `12.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes) |
| `m13_lower_left_service_shelf.dxf` | `aluminum_6061` | `6.0` | 3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 bolt holes) |
| `m13_bed_structural_deck.dxf` | `aluminum_6061` | `16.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes) |
| `m13_pedestal_floor_plinth.dxf` | `steel` | `16.0` | Laser / waterjet compact steel floor plinth (4x M8 stanchion/frame holes) |
| `m13_pedestal_gusset_left.dxf` | `steel` | `14.0` | Laser-cut steel stanchion base gusset (left, 2x M8 holes) |
| `m13_pedestal_gusset_right.dxf` | `steel` | `14.0` | Laser-cut steel stanchion base gusset (right, 2x M8 holes) |
| `m13_orbital_motor_bracket.dxf` | `steel` | `10.0` | Laser-cut NEMA-23 orbital drive flange plate (38.2 mm pilot + 4x M5 holes) |
| `m13_trunnion_cheek_left.dxf` | `aluminum_6061` | `10.0` | CNC mill trunnion cheek plate (left, 4x 8.2 mm roller axle holes) |
| `m13_trunnion_cheek_right.dxf` | `aluminum_6061` | `10.0` | CNC mill trunnion cheek plate (right, 4x 8.2 mm roller axle holes) |
| `m13_rear_counterweight_plate.dxf` | `steel` | `68.0` | Waterjet laminated steel counterweight stack (80x90 mm + 4x M8 tie-bolt holes) |
| `m13_head_carrier_plate.dxf` | `aluminum_6061` | `10.0` | CNC mill radial breakaway toolhead plate (4x M5 holes) |
| `m13_wall_antitip_bracket_left.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes) |
| `m13_wall_antitip_bracket_right.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes) |
| `m13_transport_wheel_bracket_front.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (front, M6 + 8.2 mm axle) |
| `m13_transport_wheel_bracket_rear.dxf` | `steel` | `12.0` | Laser-cut left-end doorway tilt-wheel bracket (rear, M6 + 8.2 mm axle) |
| `m13_waste_peel_rocker_front.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant tab-peeler rocker (front, 6.6 mm pivot bore) |
| `m13_waste_peel_rocker_rear.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant tab-peeler rocker (rear, 6.6 mm pivot bore) |
| `carm_wipe_oneway_ratchet_wheel.dxf` | `pom_acetal` | `6.0` | CNC / laser 14-tooth one-way anti-backfeed ratchet wheel |
| `carm_wipe_ratchet_pawl.dxf` | `pom_acetal` | `6.0` | CNC / laser anti-reverse wipe-web ratchet pawl |

## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.

| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |
| --- | --- | --- | --- | --- |
| `BTP-01` | `pinch_force_limit` | 12 N Magnetic Breakaway Collar & Spring-Limited Radial Head Pinch Force Characterization | `unmeasured` | Peak breakaway force <= 12.0 N nominal (<= 15.0 N worst-case across orbital angles); post-decouple residual force <= 2.0 N. |
| `BTP-02` | `power_loss_retraction` | Power-Loss Passive Rear Counterweight Detent Swing & Radial Spring Retraction Timing | `unmeasured` | Radial head retracts outward and curved C-arm passively swings clear to rear park detent in <= 0.75 s with zero forward fall onto changing bed. |
| `BTP-03` | `e_stop_latency` | Hardware E-Stop Dual-Channel 24 V STO Safety Relay & Orbital Drive Bus Cutoff Latency | `unmeasured` | Electrical STO <= 25 ms independent of MCU firmware; full mechanical transition to passive rear-detent return verified. |
| `BTP-04` | `scald_pressure_cutoff` | Non-Pressurized Damp Wipe Cartridge Confirmation & Zero-Heater Audit | `unmeasured` | Confirmed zero scald/pressurized-spray paths; accessible frame touch surfaces <= 40 C. |
| `BTP-05` | `uv_shutter_interlock` | UV-C Emitter Non-Applicability Confirmation | `unmeasured` | Confirmed zero UV-C emitters installed. |
| `BTP-06` | `sanitization_barrier` | Seamless Bed Washdown, Quick-Release C-Arm Wipe Head & Rear Pedestal Splash Isolation | `unmeasured` | Zero tracer ingress into rear NEMA-23 motor/trunnion bearings; zero soiled wipe back-feed across 14-tooth ratchet. |
| `BTP-07` | `structural_orbital_bench` | Curved 6061-T6 Orbital Rail Trunnion Roller Preload, Counterweight Torque Margin & Bumper Endurance | `unmeasured` | Trunnion drag <= 30% of minimum net gravity return torque; zero rail galling or bumper tearing after 2,000 return cycles. |
| `BTP-08` | `structural_orbital_bench` | 2.5x Static Bed Proof Load (557 N), 760 mm Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test | `unmeasured` | Clean 760 mm doorway passage (741 mm Y width); deck permanent set <= 0.10 mm; unanchored bump tilt < 3.0 deg; rear wall brackets hold 250 N for 60 s with zero pull-out. |

## 7. Reproduction Commands

```bash
# Regenerate & verify M13 bench-prototype JSON + Markdown dossier (stock python3)
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m13 --generate
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m13 --check

# Build fail-closed M13 drawings, 7 STEPs, 20 multi-layer DXFs, PrusaSlicer-verified STLs & CSV schedules
uv run --extra cad --extra geom python scripts/build_m13_bench_pack.py
```
