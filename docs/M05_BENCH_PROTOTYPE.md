# M05 Counterbalanced WallMount FoldAway — Bench-Prototype Engineering Package

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All tolerance stack-ups, NDS wood-stud lag-bolt calculations, gas-strut single-failure analyses, multi-layer CNC/laser DXFs, exploded drawings, safety-relay schematics, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, `ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or evaluated for clinical or infant use. Every physical protective function, wall-stud anchor rating, fastener joint, and bench test (`BTP-01`–`BTP-08`) remains explicitly **`unmeasured`**.

Generated from [`machines/m05/bench-prototype-pack.json`](../machines/m05/bench-prototype-pack.json) via zero-dependency `PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m05 --check`.

---

## 1. Architecture & Reconciled BOM Summary

- **Selected Home Champion:** `M05` — M05 Counterbalanced WallMount FoldAway + Stowable Assist Arm (**Tier A** — `automated_home` — zero floor footprint)
- **Modeled B-Rep Solids (`standard_tabbed`):** `69` parts (`19` fabricated birch/aluminum, `16` printable PETG/POM [`14` STL exports], `29` modeled COTS hardware, `5` soft contact/consumables).
- **Mass, Compactness & Wall Loads:** `44.431 kg` total (`0.713 kg` stowable SCARA arm moving mass), stowed wall projection **`151.0 mm`** (`1080 x 151 x 1080 mm`, doorway PASS), deployed footprint `1080 x 642 x 1080 mm`, MuJoCo French-cleat shear `662.1 N` (`0.00%` error vs. analytic) & `232.7 N/bolt` 2-stud upper pull-out.

## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`, Deployed 90-deg Pose)

Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m05_bench_pack.py` (output in gitignored `builds/m05_bench_pack/`).

| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |
|---|---|---|---|
| **G1** | Wall Cabinet Backplate, Hollow Surround, French Cleats & Stow Latch | `(+0, +170, +0)` | 18 mm Baltic birch structural backplate, hollow 6061-T6 perimeter channels, vertical wall rails, twin 16-in OC French-cleat stud anchor bars, and top mechanical stow latch. |
| **G2** | Concealed Anti-Pinch Barrel Hinge, Wall Pillows & Knuckles | `(+0, -40, -160)` | Full-width 14 mm stainless hinge shaft, twin rail-anchored 6061-T6 wall hinge pillows, full-span POM anti-pinch barrel guard shroud, and bored table hinge knuckles. |
| **G3** | Counterbalanced Fold-Down Changing Table & Washdown Foam Bed | `(+0, -230, +0)` | Flush 8 mm + 14 mm bonded Baltic birch outer lid & structural deck, seamless closed-cell PU foam pad, front/rear containment bolsters, and side gas-strut standoff bosses. |
| **G4** | Dual SciPy-Balanced Telescoping Gas Struts & Anchor Standoffs | `(+0, -80, -210)` + L/R struts fanned `±150 mm` X | Twin 62.4 N extension-damped gas struts (142.9 mm stroke) with steel ball-studs, aluminum wall standoffs, and flanged clevis collars fanned outward for inspection. |
| **G5** | Upper-Left Slim Wall Diaper Dispenser Magazine | `(-210, -60, +140)` | Flush 112 mm deep wall-mounted pre-spread diaper magazine housing, spring-biased POM follower plate, escapement bar, and dual-mode tab/cassette retention guides. |
| **G6** | Right-Rail Stowable SCARA Assist Arm & Wipe-Web Cassette | `(+220, -50, +120)` | 14 mm hardened vertical shaft, NEMA-17 lift drive + passive upward spring retract, POM carriage, CNC 6061-T6 Link 1 & Link 2, downward quick-release 14-tooth wipe-web cassette, and tab fingers. |

## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`19` Plates)

Every fabricated birch backplate/deck panel, hollow 6061-T6 surround channel (`INNER_CUTOUTS` rear flange opening), French-cleat stud bar, bored hinge pillow/knuckle, SCARA link, and POM ratchet exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:

| DXF File Stem | Material | Thickness (mm) | Fabrication Process |
|---|---|---:|---|
| `m05_wall_cabinet_backplate.dxf` | `birch_ply` | 18.0 | CNC router (Baltic birch, 16-in OC stud pattern) |
| `m05_wall_cabinet_side_left.dxf` | `aluminum_6061` | 3.5 | Laser / waterjet sheet + brake (inner flange cutout) |
| `m05_wall_cabinet_side_right.dxf` | `aluminum_6061` | 3.5 | Laser / waterjet sheet + brake (inner flange cutout) |
| `m05_wall_cabinet_bottom_cap.dxf` | `aluminum_6061` | 3.5 | Laser / waterjet sheet + brake (inner flange cutout) |
| `m05_wall_cabinet_top_cap.dxf` | `aluminum_6061` | 3.5 | Laser / waterjet sheet + brake (inner flange cutout) |
| `m05_wall_vertical_rail_left.dxf` | `aluminum_6061` | 20.0 | CNC bar drill/mill |
| `m05_wall_vertical_rail_right.dxf` | `aluminum_6061` | 20.0 | CNC bar drill/mill |
| `m05_wall_french_cleat_upper.dxf` | `aluminum_6061` | 12.0 | Waterjet / CNC mill (2- & 3-stud 16-in OC pattern) |
| `m05_wall_french_cleat_lower.dxf` | `aluminum_6061` | 12.0 | Waterjet / CNC mill (2- & 3-stud 16-in OC pattern) |
| `m05_murphy_wall_hinge_pillow_left.dxf` | `aluminum_6061` | 16.0 | 3-axis CNC mill (14.5 mm reamed bore) |
| `m05_murphy_wall_hinge_pillow_right.dxf` | `aluminum_6061` | 16.0 | 3-axis CNC mill (14.5 mm reamed bore) |
| `m05_murphy_hinge_knuckle_left.dxf` | `aluminum_6061` | 20.0 | Waterjet / CNC mill (14.5 mm reamed bore) |
| `m05_murphy_hinge_knuckle_right.dxf` | `aluminum_6061` | 20.0 | Waterjet / CNC mill (14.5 mm reamed bore) |
| `m05_murphy_lid_panel.dxf` | `birch_ply` | 8.0 | CNC router (Baltic birch outer lid skin) |
| `m05_murphy_structural_deck.dxf` | `birch_ply` | 14.0 | CNC router (Baltic birch structural deck) |
| `m05_assist_arm_link1.dxf` | `aluminum_6061` | 14.0 | Waterjet / CNC mill (SCARA dogbone link 1) |
| `m05_assist_arm_link2.dxf` | `aluminum_6061` | 12.0 | Waterjet / CNC mill (SCARA dogbone link 2) |
| `arm_wipe_ratchet_wheel.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (14-tooth ratchet) |
| `arm_wipe_ratchet_pawl.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (anti-reverse pawl) |

## 4. Critical 1D Tolerance Stack-Up Analysis (Worst-Case & 3-Sigma RSS)

| ID | Critical Fit / Clearance Loop | Nominal (mm) | WC Range (mm) | RSS Range (mm) | Allowed (mm) | Status | Mitigation |
|---|---|---:|---:|---:|---|---|---|
| **TS-01** | Stowed Wall-Mount Cabinet Depth Envelope (Y-Projection From Wall) | 151.000 | `[148.950, 153.050]` | `[149.750, 152.250]` | `[140.00, 165.00]` | **`pass`** | 151.0 mm nominal stowed projection (153.05 mm WC max) retains >= 11.95 mm margin below the 165 mm flush corridor limit. |
| **TS-02** | Concealed 14 mm Stainless Hinge Shaft to Aluminum Knuckle & Pillow Bore Radial Clearance | 0.253 | `[0.197, 0.308]` | `[0.203, 0.303]` | `[0.05, 0.40]` | **`pass`** | 0.253 mm nominal radial clearance (or bore to 16.00 H7 for COTS 14x16 mm oilite bronze sleeve bushings) guarantees zero galling under heavy cantilevered fold loads. |
| **TS-03** | Anti-Pinch POM Barrel Hinge Shroud Single-Side Axial Finger Gap (With 6 mm Thrust Spacers) | 2.000 | `[1.100, 2.900]` | `[1.448, 2.552]` | `[0.80, 4.00]` | **`pass`** | Without thrust spacers the raw 8.0 mm end gap could admit small fingertips; adding twin 6.0 mm POM thrust spacers closes each end gap to 2.00 mm nominal (2.90 mm WC max < 4.0 mm finger probe limit). |
| **TS-04** | Right-Rail 14 mm Hardened SCARA Guide Shaft to POM Carriage Bore Radial Clearance | 0.253 | `[0.157, 0.348]` | `[0.172, 0.334]` | `[0.05, 0.45]` | **`pass`** | 0.253 mm nominal radial clearance (0.157..0.348 mm WC), or pocket-bore for COTS LM14UU linear bearings to ensure smooth low-friction upward spring retraction on power cut. |
| **TS-05** | Dual Gas-Strut Bottom-Out Compression Reserve at 90-deg Deployed Horizontal Pose | 54.570 | `[50.570, 58.570]` | `[52.020, 57.120]` | `[20.00, +inf]` | **`pass`** | 54.57 mm nominal (50.57 mm WC min) compression reserve prevents gas struts from bottoming out as rigid stops — positive mechanical side fold-stops MUST carry deployed live load instead of the struts. |
| **TS-06** | French-Cleat 5/16-in Lag Bolt Edge Distance Inside 38 mm (2x4) Residential Wood Stud | 15.080 | `[11.480, 18.680]` | `[12.037, 18.123]` | `[10.00, +inf]` | **`pass`** | 15.08 mm nominal (11.48 mm WC min >= 1.45 D; hinge at 122 mm from wall); mill 9 x 24 mm horizontal alignment slots in French cleats and verify stud edges with a fine finish-nail probe before drilling 3/16 in pilots. |

## 5. Closed-Form Wall-Stud Anchoring, Gas-Strut Failure & Structural Sizing

- **Wall-Stud French-Cleat NDS-2018 Lag-Bolt Anchoring (`662.1 N` vertical shear, `359.7 N·m` overturning moment, `465.3 N` upper-cleat pull-out across `0.817 m` cleat spacing; conservative SPF `G=0.42`, `5/16-in` lag `50.8 mm` embedment = `1821.8 N/bolt` NDS allowable, `hardware_status: unmeasured`):**
  - **`drywall_anchors_only_no_studs`:** `4` bolts / `0` studs -> `232.7 N/bolt` upper pull-out (NDS working SF **`0.6x`**, `2.5x` proof SF **`0.3x`**) -> **`REJECTED: CATASTROPHIC PULL-OUT HAZARD — hollow drywall anchors fail below working/proof load; NEVER mount M05 without solid structural wall studs!`**
  - **`4x_5_16_lag_bolts_2_studs_16in_OC`:** `4` bolts / `2` studs -> `232.7 N/bolt` upper pull-out (NDS working SF **`7.8x`**, `2.5x` proof SF **`3.1x`**) -> **`ACCEPTED_MINIMUM: 7.8x NDS SPF allowable withdrawal SF (3.1x at 2.5x proof) across 2 studs; requires 50.8 mm stud embedment & BTP-08 proof pull test.`**
  - **`6x_5_16_lag_bolts_3_studs_16in_OC_recommended`:** `6` bolts / `3` studs -> `155.1 N/bolt` upper pull-out (NDS working SF **`11.8x`**, `2.5x` proof SF **`4.7x`**) -> **`RECOMMENDED_CANDIDATE: 11.8x NDS allowable withdrawal SF (4.7x at 2.5x proof) across 3 studs (812.8 mm French cleat span) with single-stud fault redundancy.`**
- **Dual Gas-Strut Counterbalance & Single-Strut Rupture Safety Analysis (`7.97 kg` B-Rep folding deck, `CG=267.4 mm`, `62.4 N/strut`, stroke `297.1..440.0 mm`):**
  - **`nominal_2_struts` (`2` active):** stow detent `-1.05 N·m`, peak opening `+2.41 N·m`, peak handle effort **`4.63 N`** -> **`NOMINAL_PASS: <= 4.64 N peak handle effort with -1.05 N*m over-center stow detent.`**
  - **`single_strut_rupture_1_strut` (`1` active):** stow detent `-0.13 N·m`, peak opening `+10.52 N·m`, peak handle effort **`20.23 N`** -> **`DEGRADED_CONTROLLABLE: 88% stow-detent loss (-0.13 N*m) proves physical top_stow_latch is MANDATORY; 20.2 N one-hand lowering effort remains <= 25 N.`**
  - **`dual_strut_loss_0_struts` (`0` active):** stow detent `+0.79 N·m`, peak opening `+20.91 N·m`, peak handle effort **`40.22 N`** -> **`HAZARD_WITHOUT_DAMPING: 20.9 J uncontrolled slam (+0.79 N*m opens from stowed); mandate extension-damped slow-close gas struts (<= 0.35 rad/s) + positive deployed mechanical fold-stops.`**
- **Concealed `14 mm` Stainless Hinge Shaft & Bonded `22 mm` Birch Deck:** At `2.5x` proof load (`634.8 N` incl. deck weight), hinge pin shear stress is `2.06 MPa` (**`67.9x`** SF vs. 304 SS). Bonded `14+8 mm` birch deck across `832 mm` span deflects **`0.796 mm`** (`L/1045`) with **`12.3x`** proof bending SF (positive side fold-stops carry live deployed load, never gas-strut pistons).
- **Stowable Right-Rail SCARA Arm (`0.713 kg` overhead mass) & Passive Upward Power-Loss Retraction:** `14.0 N` constant-force upward spring yields **`+7.01 N`** net upward retraction away from the occupant on STO/power cut — requires a **backdrivable vertical lift drive**:
  - **`TR8x2_single_start`:** `tan(lambda)=0.0909` vs. `mu=0.12` -> **`REJECTED: self-locking (tan_lambda=0.0909 < mu=0.12) blocks passive upward spring retraction on power loss!`**
  - **`SFU1204_ballscrew_or_TR8x8_recommended`:** `tan(lambda)=0.1061` vs. `mu=0.008` -> **`RECOMMENDED_CANDIDATE: backdrivable SFU1204 ballscrew (13.3x margin) lets the 14 N constant-force spring retract the 0.71 kg arm upward on STO/power cut; verify in BTP-02.`**

### 5b. Fastener Joint Schedule & Analytical Margins (`hardware_status: unmeasured`)

| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| **FJ-01** | Upper & lower 6061-T6 French cleats into 3x residential 2x4 wood wall studs (16 in OC) | 6x 5/16-in x 4.0-in Grade 5 / A2-70 structural lag bolts + heavy fender washers (50.8 mm wood embedment) | 6 | 662.1 | 110.4 | 137.8x | 14.0 | `unmeasured` |
| **FJ-02** | Hollow aluminum cabinet perimeter channels & vertical wall rails to 18 mm birch backplate | M6x25 ISO 4762 SHCS (A2-70 SS) + steel T-nuts / flanged wood inserts | 24 | 556.6 | 46.4 | 195.0x | 5.5 | `unmeasured` |
| **FJ-03** | Wall hinge pillow brackets & fold-down table aluminum hinge knuckles | M6x20 ISO 4762 SHCS (A2-70 SS) + M6 nyloc nuts & large backup washers | 12 | 634.8 | 105.8 | 85.5x | 6.5 | `unmeasured` |
| **FJ-04** | Dual gas-strut 10 mm steel ball-studs & wall/table aluminum standoff bosses | 4x M8 threaded 10 mm ball-studs (Class 8.8) + 8x M5x16 A2-70 flange bolts | 12 | 200.0 | 50.0 | 127.8x | 8.0 | `unmeasured` |
| **FJ-05** | Right-rail SCARA shaft mounts, NEMA-17 lift motor & pivot retaining hardware | 8x M5x16 A2-70 SHCS + 4x M3x10 motor flange bolts + 2x 10 mm DIN 6799 E-clips | 14 | 60.0 | 15.0 | 426.0x | 4.0 | `unmeasured` |

## 6. Conceptual Hardware-First STO & Deployed-Table Interlock Schematic

Both the physical mushroom E-stop **and** the 90-deg table-deployed mechanical limit switch sit **upstream** in the hardware safety relay loop so the SCARA assist arm can never power while the Murphy table is folded or mid-transition, and cutting power triggers passive upward constant-force spring retraction:

```mermaid
flowchart LR
    AC["120 V Household Outlet (GFCI)"] --> PSU["24 V DC PSU (Isolated)"]
    PSU --> ESTOP["Physical Mushroom E-Stop (Dual NC)"]
    ESTOP --> TSW["90-deg Table-Deployed Mechanical Interlock Switch"]
    TSW --> RELAY["Force-Guided Safety Relay (Hardware STO)"]
    RELAY --> MBUS["Switched 24 V Motor Bus (Cut on Fault or Fold)"]
    MBUS --> LIFT["NEMA-17 Vertical Lift (Backdrivable SFU1204 + 14 N Upward Spring)"]
    MBUS --> SCARA["SCARA Shoulder & Elbow Drives (<= 10 N Stall Cap)"]
    PSU --> LOGIC["5 V Logic Rail + MCU Controller"]
    LOGIC -.->|Step/Dir + End Stops| LIFT
    LOGIC -.->|Current-Limited Control| SCARA
    STUD["3x Residential 2x4 Wood Studs (16 in OC)"] --> CLEAT["Upper & Lower French Cleats (6x 5/16 Lag Bolts)"]
    CLEAT --> CAB["M05 Wall Cabinet + Damped Dual Gas Struts + Top Stow Latch"]
```

## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

All procedures below require inert test mannequins/load-cells and framed test walls only (zero human or infant subjects) and remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.

| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |
|---|---|---|---|---|---|
| **BTP-01** | SCARA Assist-Arm Tip Stall Force Cap & Concealed Barrel Hinge Finger-Probe Audit | `pinch_force_limit` | Calibrated 0-100 N S-beam load cell + Shore 30A silicone compliance puck + 4 mm / 10 mm articulated finger probes around POM hinge shroud. | Peak SCARA tip contact force <= 10.0 N nominal (<= 12.0 N worst-case); zero 4 mm probe ingress or shear pinch points along the concealed barrel hinge. | `unmeasured` |
| **BTP-02** | Unpowered Passive Upward SCARA Arm Spring Retraction & Backdrivable Screw Drop-Free Audit | `power_loss_retraction` | 24 V mains contactor kill-switch + high-speed camera / linear encoder (1 kHz) + 0.71 kg arm load. | 100% passive upward retraction >= 150 mm clear of changing deck in <= 0.60 s across all winding fault states; zero downward sag toward occupant. | `unmeasured` |
| **BTP-03** | Hardware E-Stop Dual-Channel STO & 90-deg Deployed-Table Mechanical Interlock Latency | `e_stop_latency` | 4-channel oscilloscope probing mushroom E-stop NC contact, 90-deg table-deployed hard limit switch, safety relay coil, and 24 V motor bus. | Electrical STO <= 25 ms; full mechanical stop <= 100 ms; SCARA cannot energize whenever table fold angle < 87 deg. | `unmeasured` |
| **BTP-04** | Zero-Heater & Zero-Pressurized-Fluid Subsystem Confirmation | `scald_pressure_cutoff` | Physical BOM & wiring harness inspection checklist. | Confirmed zero thermal or pressurized-fluid wash hazards present. | `unmeasured` |
| **BTP-05** | UV-C Emitter Non-Applicability Confirmation | `uv_shutter_interlock` | Physical BOM inspection checklist. | Confirmed zero UV emitters present. | `unmeasured` |
| **BTP-06** | Washdown Deck Cleanability, Concealed Hinge Ingress & Wipe-Web Anti-Backfeed Audit | `sanitization_barrier` | Food-safe viscous tracer simulant, UV blacklight, household disinfectant wipe-down, and removable wipe-web cassette inspection. | Zero tracer ingress into hinge bushings or right-rail NEMA-17 electronics bay; zero soiled-web back-feed across 14-tooth ratchet; tool-free cassette swap. | `unmeasured` |
| **BTP-07** | Gas-Strut Balance Curve, Single-Strut Rupture & Slow-Close Drop-Arrest Verification | Structural / Wall-Mount | 0-100 N push-pull force gauge at 520 mm handle, digital inclinometer, rotary speed sensor, and controlled strut-disconnect test fixture. | Nominal effort <= 10 N (<= 25 N single-strut); top_stow_latch resists >= 150 N pull when latched; damped descent <= 0.35 rad/s; struts stay >= 20 mm above bottom-out. | `unmeasured` |
| **BTP-08** | Wall-Stud French-Cleat 2.5x Static Proof Load (557 N Deck / 1.65 kN Shear) & Cyclic Fatigue Rig | Structural / Wall-Mount | Full-scale 16 in OC SPF 2x4 framed test wall (1/2 in drywall), 6x 5/16 x 4 in lag bolts torqued to 14 N*m, calibrated 557 N deadweights, and 0.01 mm dial indicators. | Zero lag-bolt withdrawal (> 0.25 mm gap); deck working deflection <= 1.0 mm and permanent set <= 0.15 mm; zero stud splitting or bracket cracking. | `unmeasured` |

## 8. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M05 (or all Tier A) bench-prototype engineering packs:
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m05 --check

# Build full M05 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m05_bench_pack/:
uv run --extra cad --extra geom python scripts/build_m05_bench_pack.py
```
