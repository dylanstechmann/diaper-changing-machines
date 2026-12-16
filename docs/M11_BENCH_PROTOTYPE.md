# M11 Under-Bed 3-Cassette Shuttle — Bench-Prototype Engineering Package

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All tolerance stack-ups, closed-form structural/fastener calculations, exploded CAD drawings, CNC/laser DXF cut profiles, and bench-test protocols below are **agent-run engineering studies pending owner review**.
>
> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`
> - Every physical bench test (`BTP-01`–`BTP-08`) and all six protective functions remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`). This document specifies *how* to instrument and test an inert bench prototype — it is NOT a certification or clinical/infant-use approval.

## 1. Reconciled M11 Home Champion Baseline

- **Home-Fit Classification:** `Tier A` (`automated_home`, see [`docs/HOME_FIT.md`](HOME_FIT.md))
- **Modeled CAD BOM:** `151` B-Rep solids (`55` fabricated structural, `43` 3D-printable PETG/POM `<= 250 mm` bed, `38` modeled COTS hardware/drives, `15` soft contact/consumables)
- **Mass & Overhead Moving Mass:** `65.93 kg` total | **`0.000 kg` moving above changing pad**
- **Residential Envelope & Stability (Sim):** `1301 x 680 x 968 mm` (`doorway_pass: True` <= 760 mm), floating-base tip threshold `277.3 N` + rear ASTM-F2057 wall anti-tip brackets + recessed tilt-and-roll nursery wheels.
- **Machine-Readable Pack:** [`machines/m11/bench-prototype-pack.json`](../machines/m11/bench-prototype-pack.json) | [`machines/m11/sub-bom.json`](../machines/m11/sub-bom.json) | [`machines/m11/subsystem-evidence.json`](../machines/m11/subsystem-evidence.json)

## 2. Six-Group Exploded Subassembly Breakdown

Run `uv run --extra cad --extra geom python scripts/build_m11_bench_pack.py` to generate the full fail-closed fabrication pack under `builds/m11_bench_pack/` (excluded from Git via `.gitignore` to keep the repository lightweight): exploded isometric/front/side SVG+PNG drawings, per-subassembly orthographic drawings, full & subassembly STEP files, all `18` multi-layer R2010 CNC/laser DXFs, all `41` PrusaSlicer-verified printable STLs, CSV cut/fastener lists, and SHA-256 manifest.

| Group | Subassembly Title | Explosion Vector (mm) | Key Mechanical Scope |
|---|---|---|---|
| **G1** | Chassis Frame, Nursery Cladding, Anti-Tip Brackets & Tilt Wheels | `(+0, +0, -140)` | 35x35x3 mm 6061-T6 square tube pedestal, 2 mm washdown PETG panels/drip tray, rear ASTM-F2057 wall anti-tip brackets, and recessed rear tilt-and-roll nursery wheels. |
| **G2** | Seamless Contoured Changing Bed & Cam Thigh-Tilt Bolster | `(+0, +0, +260)` | Aperture-preserving underside-pocketed aluminum deck, seamless PU foam mattress with open 165x175 mm rounded-stadium perineal window, soft silicone collar, and 0-18 deg thigh-tilt bolster. |
| **G3** | Lower-Bay Supply Magazine & Removable Sealed Waste Pail | `(-220, +0, -240)` | Lower-bay pre-spread diaper magazine (left) and unobstructed sealed waste catch pail directly beneath the perineal drop corridor. |
| **G4** | Twin Synchronized Under-Aperture Force-Limited Elevator | `(+0, -280, -60)` | Twin NEMA-17 lift drives, bored aluminum pedestals, telescoping guide barrels, backdrivable lift columns, downward return springs, calibrated <=10 N magnetic breakaway collars, and open-center fork platen. |
| **G5** | Under-Deck Dual-Rail Linear Shuttle & NEMA-23 Belt Drive | `(+0, +280, +40)` | Twin 22 mm hardened steel guide shafts, PETG end supports, shaft stop collars, POM bearing blocks, rear-corridor NEMA-23 GT2 belt drive & idler, aluminum carrier stringers, and cassette pocket cleats. |
| **G6** | Three Quick-Release Washdown Cassettes (A: Peel, B: Wash-Wipe-Dry, C: Apply) | `(+0, +0, +120)` | Three slide-out washdown modular trays seating directly onto shuttle stringers and lifted individually by the open-center elevator fork. |

## 3. Multi-Layer R2010 CNC / Laser DXF Fabrication Catalog (`18` Plates & Mechanism Profiles)

Every flat plate exports with explicit CAD layers (`OUTER_PROFILE`, `INNER_CUTOUTS` for open-center waste-drop windows, and `HOLES` in mm):

| DXF File Stem | Material | Thickness (mm) | Suggested Prototype Process |
|---|---|---:|---|
| `m11_panel_rear_cladding.dxf` | `petg` | 2.0 | Laser / CNC router |
| `m11_panel_side_left.dxf` | `petg` | 2.0 | Laser / CNC router |
| `m11_panel_side_right.dxf` | `petg` | 2.0 | Laser / CNC router |
| `m11_lower_bay_drip_tray.dxf` | `petg` | 2.0 | Laser / CNC router |
| `m11_elevator_base_pedestal_front.dxf` | `aluminum_6061` | 24.0 | 3-axis CNC mill |
| `m11_elevator_base_pedestal_rear.dxf` | `aluminum_6061` | 24.0 | 3-axis CNC mill |
| `m11_elevator_lift_platen.dxf` | `aluminum_6061` | 18.0 | Waterjet / CNC mill (inner cutout) |
| `m11_shuttle_drive_motor_bracket.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill |
| `m11_shuttle_idler_bracket.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill |
| `m11_shuttle_stringer_front.dxf` | `aluminum_6061` | 14.0 | Waterjet / CNC mill |
| `m11_shuttle_stringer_rear.dxf` | `aluminum_6061` | 14.0 | Waterjet / CNC mill |
| `m11_cass_a_carrier_frame.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill (inner cutout) |
| `cass_a_peel_peel_rocker_front.dxf` | `pom_acetal` | 8.0 | CNC / FDM POM (compliant peel rocker) |
| `cass_a_peel_peel_rocker_rear.dxf` | `pom_acetal` | 8.0 | CNC / FDM POM (compliant peel rocker) |
| `m11_cass_b_carrier_tray.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill |
| `cass_b_wipe_ratchet_wheel.dxf` | `pom_acetal` | 8.0 | CNC / FDM POM (14-tooth ratchet) |
| `cass_b_wipe_ratchet_pawl.dxf` | `pom_acetal` | 8.0 | CNC / FDM POM (anti-reverse pawl) |
| `m11_cass_c_carrier_tray.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill |

## 4. Critical 1D Tolerance Stack-Ups (Worst-Case & 3-Sigma RSS)

| ID | Tolerance Loop | Nominal (mm) | WC `+-` (mm) | RSS `+-` (mm) | WC Range (mm) | Status | Design / Assembly Mitigation |
|---|---|---:|---:|---:|---|---|---|
| **TS-01** | Shuttle 22 mm Linear Shaft-to-POM Bearing Radial Clearance | 0.253 | 0.095 | 0.081 | `[0.16, 0.35]` | `pass` | Ream printed POM bearing bores to 22.50 +-0.08 mm (or drop in COTS LM22UU pillow blocks) so radial clearance stays >= 0.15 mm WC with zero binding. |
| **TS-02** | Dual Shuttle Rail Center-to-Center Span Error (Front vs. Rear Rail) | 0.000 | 0.750 | 0.384 | `[-0.75, 0.75]` | `pass` | Master-rail / floating-rail convention: dowel-locate front rail supports tightly and use +-1.0 mm Y-slotted mounting holes on rear bearing blocks to eliminate over-constraint binding. |
| **TS-03** | Shuttle Extreme-Travel End-Stop Reserve (Cassette A Index to Stop Collar) | 13.400 | 1.500 | 0.771 | `[11.90, 14.90]` | `pass` | 13.4 mm nominal reserve (11.9 mm WC min) to clamped shaft stop collars; home optical/micro-switch triggers 5 mm before hard stop. |
| **TS-04** | Elevator Full-Stroke Upper Clearance to Perineal Soft Aperture Collar | 21.000 | 2.300 | 1.187 | `[18.70, 23.30]` | `pass` | 21.0 mm nominal (18.7 mm WC min) vertical buffer below the soft perineal collar; add 0.5 mm brass shim washers under elevator pedestals during commissioning to dial 0.4-0.8 mm unloaded fork clearance. |
| **TS-05** | Washdown Cassette B Drop-In X-Clearance Between POM Indexing Cleats | 12.000 | 0.650 | 0.378 | `[11.35, 12.65]` | `pass` | 12.0 mm nominal (11.35 mm WC min) total bay clearance with 45 deg chamfered cleat tops for effortless one-handed washdown tray insertion. |
| **TS-06** | Perineal Waste-Drop Corridor Concentric Radial Margin (Fork 118 mm to Pail 174 mm) | 28.000 | 2.200 | 1.241 | `[25.80, 30.20]` | `pass` | 28.0 mm nominal radial capture overhang (25.8 mm WC min) around the fork opening guarantees zero snagging into the lower-bay sealed waste pail. |

## 5. Closed-Form Structural, Backdrivability & Drive Sizing Analyses (Analytical Only)

- **Bed Support Rails (`35x35x3 mm` 6061-T6, span `1210 mm`):** Under `222.6 N` working load (`toddler_p95` + `100 N` caregiver lean), mid-span deflection is **`0.902 mm`** (`L/1342`). At `2.5x` static proof (`556.6 N`), peak bending stress is `22.28 MPa` (analytical yield safety factor **`12.4x`** vs. `276 MPa`).
- **Twin `22 mm` Hardened Steel Shuttle Shafts (`1210 mm` span):** Under `83.4 N` loaded 3-cassette shuttle, mid-span Euler-Bernoulli deflection is **`0.669 mm`** (limit `0.80 mm`), stress `12.06 MPa` (`41.4x` yield factor).
- **Twin Elevator Columns (`28 mm` steel plungers, `234 mm`):** Euler critical buckling load `1087.7 kN/column`; net passive downward retraction force on power loss is **`37.5 N`** (`2.4 kg` stage gravity + `14 N` return spring preload).
- **CRITICAL SAFETY SIZING — Elevator Screw Backdrivability for Power-Loss Retraction:**
  - **`TR8x2_single_start`:** helix `5.20 deg` (`tan(lambda) = 0.0909` vs. `mu = 0.12`) -> **`REJECTED: self-locking (tan_lambda < mu) prevents passive downward power-loss retraction!`**
  - **`TR8x8_4start_pom_nut`:** helix `19.99 deg` (`tan(lambda) = 0.3638` vs. `mu = 0.12`) -> **`ACCEPTED_CANDIDATE: backdrivable (3.0x margin); requires BTP-02 physical drop test.`**
  - **`SFU1204_ballscrew_recommended`:** helix `6.06 deg` (`tan(lambda) = 0.1061` vs. `mu = 0.008`) -> **`RECOMMENDED_CANDIDATE: high-efficiency backdrivable ballscrew (13.3x margin); requires BTP-02 bench drop verification.`**
- **Shuttle Drive (`NEMA-23` + `26 mm` GT2 pulley):** Estimated peak force `19.8 N` -> `0.257 N·m` vs. `1.26 N·m` typical NEMA-23 holding torque (**`4.9x`** margin).
- **Elevator Drives (`2x NEMA-17` + `SFU1204` ballscrew):** `23.8 N/column` -> `0.0168 N·m/motor` vs. `0.45 N·m` typical NEMA-17 holding torque (**`26.8x`** margin).

### 5b. Fastener Joint Schedule & Analytical Margins (`hardware_status: unmeasured`)

| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| **FJ-01** | 35 mm structural frame corners & bed-support rails | M6x20 ISO 4762 SHCS (A2-70 SS) + corner gussets | 56 | 556.6 | 69.6 | 130.0x | 6.5 | `unmeasured` |
| **FJ-02** | Rear ASTM-F2057 wall anti-tip tether brackets (2x) | 4x M6x20 SHCS to frame + 2x 5/16 in x 3 in lag screws into wood wall studs | 6 | 277.3 | 138.7 | 65.2x | 6.5 | `unmeasured` |
| **FJ-03** | Twin 22 mm rail end supports & NEMA-23 shuttle drive bracket | M5x16 SHCS (Class 8.8 / A2-70) + M5 nyloc nuts | 24 | 103.2 | 12.9 | 495.4x | 4.2 | `unmeasured` |
| **FJ-04** | Magnetic breakaway elevator collars (2x) -> open-center lift fork | M4x12 non-magnetic 316 SS / brass SHCS (avoids shunting N52 magnetic flux) | 8 | 20.0 | 2.5 | 1580.4x | 2.0 | `unmeasured` |
| **FJ-05** | Lower rear tilt-and-roll nursery transport wheel brackets (2x) | M6x20 SHCS + M8 axle shoulder bolts | 6 | 646.8 | 323.4 | 28.0x | 6.5 | `unmeasured` |

## 6. Conceptual Hardware-First Safety Wiring & Plumbing Block Diagram

Hardware power removal (Safe-Torque-Off) sits **upstream** of firmware so that pressing the physical E-stop or losing AC power cuts the `24 V` motor bus directly and triggers passive downward gravity + spring retraction across the backdrivable `SFU1204` ballscrews:

```mermaid
flowchart LR
    AC["120 V Household Outlet (GFCI)"] --> PSU["24 V DC PSU (Isolated)"]
    PSU --> ESTOP["Physical Mushroom E-Stop (Dual NC)"]
    ESTOP --> RELAY["Force-Guided Safety Relay (Hardware STO)"]
    RELAY --> M_BUS["Switched 24 V Motor Bus (Cut on Fault)"]
    M_BUS --> DRV_X["NEMA-23 Shuttle Stepper Driver"]
    M_BUS --> DRV_Z["2x NEMA-17 Elevator Drivers (Backdrivable SFU1204)"]
    PSU --> LOGIC["5 V Logic Rail + MCU Controller"]
    LOGIC -.->|Step/Dir + Limit Switches| DRV_X
    LOGIC -.->|Step/Dir + End Stops| DRV_Z
    TANK["Gravity-Head Warm Water Tank (<= 15 kPa)"] --> TMV["Mechanical Thermostatic Mixing Valve + Thermal Fuse (<= 38 C)"]
    TMV --> CASSB["Cassette B Mist Bar + Laminar Air Knife"]
```

## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

All procedures below require inert test mannequins/load-cells only (zero human or infant subjects) and remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.

| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |
|---|---|---|---|---|---|
| **BTP-01** | Calibrated <= 10 N Magnetic Elevator Breakaway & Opposing Pinch Force Bench Audit | `pinch_force_limit` | Calibrated 0-100 N S-beam load cell + Shore 30A silicone compliance puck + 1 kHz DAQ mounted in perineal aperture test fixture (no human or animal subjects). | Peak breakaway force <= 10.0 N nominal (<= 12.0 N worst-case across 60 trials); post-decouple residual force <= 2.0 N; zero mechanical jamming. | `unmeasured` |
| **BTP-02** | Unpowered Downward Gravity + Return-Spring Retraction Drop Test | `power_loss_retraction` | 24 V mains contactor kill-switch + high-speed camera / linear potentiometer (1 kHz) + 0.0 to 3.0 kg cassette test weights. | 100% downward retraction away from changing deck in <= 0.50 s across all 3 cassettes and motor-winding fault modes; zero upward jump or mid-stroke hang-up. | `unmeasured` |
| **BTP-03** | Hardware E-Stop Dual-Channel Safety Relay De-Energization Latency | `e_stop_latency` | 4-channel oscilloscope probing mushroom E-stop NC contact, safety relay coil, 24 V motor bus, and stepper phase current shunt. | Electrical Safe-Torque-Off <= 25 ms; full mechanical stop <= 100 ms; elevator simultaneously initiates passive downward retract (BTP-02). | `unmeasured` |
| **BTP-04** | Gravity-Head Warm Mist Thermostatic Scald Cutoff & Air-Knife Thermal Cutoff | `scald_pressure_cutoff` | Calibrated Type-K surface/fluid thermocouples (<= 0.2 C), 0-30 kPa digital manometer, and independent mechanical bimetallic thermal cutoff. | Fluid and air outlet temperatures strictly <= 38.0 C nominal and <= 40.0 C under single-point heater fault (hardware thermal fuse opens); spray pressure <= 15 kPa gravity head. | `unmeasured` |
| **BTP-05** | UV-C Subsystem Non-Applicability Confirmation | `uv_shutter_interlock` | Physical BOM & wiring harness inspection checklist. | Confirmed zero UV emitters present; if a future variant adds UV, dual mechanical shutter switches must be qualified separately. | `unmeasured` |
| **BTP-06** | Washdown Cassette Seal, Bio-Soil Containment & Removable Wipe-Web Audit | `sanitization_barrier` | Food-safe colored viscous simulant, UV-fluorescent tracer dye, household sink/dishwasher wash cycle, and IPX4 splash nozzle. | Zero tracer ingress into drive rails or electronics bay; 100% tool-free cassette and drip-pan removal; one-way 14-tooth wipe ratchet shows zero soiled-web back-feed. | `unmeasured` |
| **BTP-07** | Static Structural Proof Load (2.5x) & Rail Deflection Verification | Structural / Stability | Calibrated deadweights (557 N = 2.5x working load on bed; 85 N on shuttle), 0.01 mm dial indicators, and torque wrench. | Deck permanent set <= 0.10 mm; working-load deflection <= 1.0 mm; shuttle rail deflection <= 0.80 mm; zero fastener loosening. | `unmeasured` |
| **BTP-08** | Residential Stability, Tip-Over & Wall Anti-Tip Tether Pull Test | Structural / Stability | 0-500 N calibrated push-pull force gauge, digital inclinometer, wood wall-stud test rig, and 12.5 kg inert toddler mannequin. | Unanchored lean tilt < 3.0 deg; anchored bracket withstands 250 N static pull with zero bracket deformation or stud pull-out; tilt-and-roll wheels stay >= 2 mm off floor when level. | `unmeasured` |

## 8. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M11 bench-prototype engineering pack:
PYTHONPATH=src python3 -m diaper_machines.bench_pack --check

# Build full exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m11_bench_pack/:
uv run --extra cad --extra geom python scripts/build_m11_bench_pack.py
```
