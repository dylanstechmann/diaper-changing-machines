# M12 Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel — Bench-Prototype Engineering Package

> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, `< 5.0 kPa` mechanical relief valve hysteresis, silicone bladder burst margins, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).

## 1. Reconciled M12 Residential Tier A Baseline

| Metric | Value | Source |
| --- | ---: | --- |
| Home-Fit Tier & Track | `Tier A` / `automated_home` | `machines/home-fit-summary.json` |
| Reconciled CAD Parts (`standard_tabbed`) | `92` (`29` fab, `19` printable, `30` COTS, `14` soft) | `machines/m12/sub-bom.json` |
| Printable STL Export Count | `17` (PrusaSlicer manifold-checked) | `machines/m12/profile.json` |
| Estimated Dry Mass (Two-Person Carry `<= 55 kg`) | `49.648 kg` | `machines/m12/profile.json` |
| Exposed Overhead Moving Mass (`<= 0.75 kg` Cap) | `0.570 kg` (`0.694 kg` incl. enclosed rear hollow torque tubes — both `<= 0.75 kg`!) | `machines/m12/profile.json` |
| Stowed / Deployed Footprint (`<= 760 mm` Doorway) | `1081.0 x 719.5 x 1256.4 mm` (`doorway_pass: true`) | `machines/m12/profile.json` |
| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `230.47 N`, Smooth Slide `214.45 N` (+ ASTM-F2057 rear wall anti-tip brackets) | `machines/home-fit-summary.json` |
| Multi-Layer CNC/Laser DXF Profiles | `18` R2010 DXFs (`OUTER_PROFILE`, `INNER_CUTOUTS`, `HOLES`) | `builds/m12_bench_pack/dxf/` |

## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)

Generated via `uv run --extra cad --extra geom python scripts/build_m12_bench_pack.py` (`builds/m12_bench_pack/drawings/`).

| Group | Subassembly | Explode Offset (mm) | Engineering Scope |
| --- | --- | --- | --- |
| `G1` | Pedestal Frame, Subdecks, Anti-Tip & Tilt Wheels | `(+0, +0, -140)` | 35x35x3 mm 6061-T6 pedestal frame, pocketed top subdeck & lower actuator shelf, Shore-30A leveling feet, ASTM-F2057 rear wall anti-tip tether brackets, and recessed rear tilt-and-roll nursery wheels. |
| `G2` | Contoured Changing Bed & Containment Bolsters | `(+0, -130, +120)` | Pocketed 6061-T6 changing deck pan, sealed POM perimeter drain curbs, seamless closed-cell PU foam washdown mattress, and tapered 92 mm side containment bolsters. |
| `G3` | Blower, <5 kPa Relief Valve & Silicone Bladders | `(-180, +0, +220)` | Zero-rigid-joint 3-chamber Shore-30A silicone hip-lift bladders (floated above bed) fed via riser tube from lower-shelf 12 V low-pressure blower and physical <= 4.5 kPa calibrated mechanical relief valve (fanned downward). |
| `G4` | Dual-Mode Diaper Magazine & Sealed Waste Pail | `(+0, -250, -240)` | Lower-shelf pre-spread dual-mode diaper magazine (fanned -220 mm X) and removable baffled drop chute, compliant tab-peeler rockers, odor-seal interlock flap, twist-seal liner ring, and sealed waste pail (+220 mm X). |
| `G5` | Base Motors, Hollow 12x8 Tubes & 5-Bar Linkage | `(+0, +220, +150)` | Lower-shelf NEMA-23 motors & timing pulleys (fanned -280 mm Z), twin rear hollow drive masts, lightweight hollow 12x8 mm 6061-T6 torque tubes, shoulder bearing housings, 4 CNC 5-bar dogbone links, pins, and drive tendons. |
| `G6` | Upward Retract, 8 N Breakaway & 73 g Head | `(+200, -60, +280)` | Passive upward return spring + hard-stop collar, calibrated 8 N magnetic breakaway micro-wrist, closed-cell PU foam protective bumper shroud, thin-wall PETG wipe-web tray, hollow POM spools, and silicone roller. |

## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)

| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |
| --- | --- | ---: | --- | --- | --- | --- | --- |
| `TS-01` | Stowed Nursery Doorway Depth Margin (vs. 760.0 mm Standard 30-in Interior Doorway) | `40.500` | `[35.700, 45.300]` | `[37.309, 43.691]` | `[25.00, +inf]` | `pass` | 40.50 mm nominal clearance (35.70 mm WC min) allows rolling M12 straight through standard 760 mm interior doorways without disassembling the rear 5-bar masts. |
| `TS-02` | Rear Mast 12.0 mm Hollow 6061-T6 Torque Tube to Shoulder Bearing Bore Radial Clearance | `0.300` | `[0.185, 0.415]` | `[0.228, 0.372]` | `[0.10, 0.50]` | `pass` | 0.300 mm nominal radial clearance (0.185..0.415 mm WC), or step-bore housing to 28.00 H7 for COTS 6001-2RS shielded ball bearings to eliminate radial lash at the 5-bar shoulder. |
| `TS-03` | 5-Bar 8.0 mm Stainless Elbow & Wrist Pivot Pin to Reamed 8.50 mm Aluminum Link Bore Radial Fit | `0.252` | `[0.198, 0.307]` | `[0.202, 0.302]` | `[0.05, 0.40]` | `pass` | 0.252 mm nominal radial clearance (0.198..0.307 mm WC), or counterbore link ends to 22.00 H7 for COTS 608-2RS flanged bearings + PTFE thrust washers to keep 5-bar backlash < 0.2 mm. |
| `TS-04` | Mechanical 4.5 kPa Relief Valve Poppet Pre-Compression Calibration Margin (mm equiv. <= 5.0 kPa) | `1.800` | `[0.700, 2.900]` | `[1.009, 2.591]` | `[0.40, +inf]` | `pass` | 1.80 mm nominal (0.70 mm WC min = 0.175 kPa reserve below 5.0 kPa -> WC cracking <= 4.83 kPa); tamper-evident epoxy lock hex cap after BTP-04 manometer calibration. |
| `TS-05` | 8 N Magnetic Breakaway Micro-Wrist Upper-to-Lower POM Collar Radial Concentricity Clearance | `0.250` | `[0.120, 0.380]` | `[0.156, 0.344]` | `[0.08, 0.45]` | `pass` | 0.250 mm nominal radial clearance (0.12..0.38 mm WC) ensures snag-free magnetic shear/tilt decoupling at <= 8 N across eccentric contact angles. |
| `TS-06` | Ultra-Light (<150 g) Foam-Shrouded Head Vertical Reserve Above toddler_p95 Torso Keep-Out | `19.650` | `[16.150, 23.150]` | `[17.602, 21.698]` | `[12.00, +inf]` | `pass` | 19.65 mm nominal (16.15 mm WC min) reserve above the toddler_p95 torso keep-out envelope; mechanical upper hard-stop collar caps Z plunge independently of firmware. |

## 4. Pneumatic `< 5 kPa` Relief, Hollow Torque-Tube & Ultra-Light Head Screening (Analytical — Unmeasured)

### 4.1 Soft-Pneumatic Pressure Source & Mechanical Relief Valve Venting
- **3-Chamber Bladder Area / Inflated Air Volume:** `0.02184 m²` / `0.524 L` -> `98.28 N` soft distributed lift at `4.5 kPa`.
- **Mechanical Relief Port (`Ø16 mm`):** Analytical orifice vent flow `10.80 L/s` -> passive gravity vent time `~0.097 s` on power loss.

| Pressure Source Candidate | Safe for Nursery Bladder? | Analytical Verdict |
| --- | --- | --- |
| `shop_diaphragm_compressor_200kpa_rejected` | `False` | REJECTED — 200 kPa compressor can exert 4368 N / burst silicone bladders on single regulator failure |
| `pwm_software_cap_no_mechanical_relief_rejected` | `False` | REJECTED — software-only blower PWM limit violates single-fault mechanical safety; stuck MOSFET over-pressurizes bladders |
| `12v_centrifugal_blower_plus_4_5kpa_mechanical_relief_recommended` | `True` | RECOMMENDED — inherently pressure-limited 12 V centrifugal blower (<= 6.5 kPa stall) paired with physical 4.5 kPa calibrated brass relief valve (Ø16 mm orifice, 10.8 L/s -> ~0.10 s vent, unmeasured) |

### 4.2 Hollow `Ø12 x Ø8 mm` `6061-T6` Vertical Torque Tubes vs. Solid Steel Shafts
- **Hollow Torque Tube (`J = 1633.6 mm⁴`, `L = 364.6 mm`):** At `5.0 N·m` stall torque, shear stress is `18.36 MPa` (`SF = 8.71` vs. `6061-T6` `160 MPa` shear yield); nominal `0.5 N·m` working twist is `0.246 deg`.
- **Dual Overhead Mass Audit:** Exposed overhead 5-bar linkage + wrist + breakaway head = **`0.570 kg`**; even including both enclosed rear mast hollow torque tubes = **`0.694 kg`** (both strictly `<= 0.75 kg`).

| Vertical Drive Shaft Candidate | Pair Mass (kg) | Meets `<= 0.75 kg` Target? | Analytical Verdict |
| --- | ---: | --- | --- |
| `solid_12mm_steel_shaft_pair_rejected` | `0.647` | `False` | REJECTED — solid 12 mm steel shafts add 0.647 kg unnecessary mass/inertia (combined 1.217 kg > 0.75 kg cap) |
| `hollow_12x8mm_6061_t6_torque_tube_pair_recommended` | `0.124` | `True` | RECOMMENDED — hollow 12x8 mm 6061-T6 tubes cut shaft mass by 80.9% (0.124 kg pair, SF=8.7 at 5 N·m, 0.25 deg working twist; exposed overhead 0.570 kg and combined 0.694 kg both <= 0.75 kg Tier A cap) |

### 4.3 `< 150 g` Foam-Shrouded `8 N` Breakaway Head & Passive Upward Return
- **Foam-Shrouded Head (`73.0 g < 150 g`):** `18.0 N` upward return spring delivers `+16.65 N` net upward retraction on power loss; worst-case `80 mm` unarrested drop energy is `0.0573 J`.

| Overhead End-Effector Candidate | Moving Mass (kg) | Within 150 g Cap? | Analytical Verdict |
| --- | ---: | --- | --- |
| `rigid_bolted_gantry_carriage_7_6kg_rejected` | `7.643` | `False` | REJECTED — rigid 7.64 kg overhead gantry carriage stores 6.00 J (105x higher impact energy) and exceeds 0.75 kg home cap |
| `foam_shrouded_73g_8n_breakaway_head_recommended` | `0.073` | `True` | RECOMMENDED — 73.0 g PU-foam-shrouded breakaway head (< 150 g cap, 0.0573 J drop energy, +16.6 N upward spring retract, unmeasured) |

### 4.4 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)

| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `FJ-01` | 35x35x3 mm 6061-T6 pedestal frame corners, top subdeck & pocketed bed pan | M6x20 ISO 4762 A2-70 SHCS + corner gussets | `44` | `556.6` | `69.6` | `130.0` | `6.5` | `unmeasured` |
| `FJ-02` | Rear ASTM-F2057 wall anti-tip tether brackets (2x) -> frame & nursery wood studs | 4x M6x20 SHCS to frame + 2x 5/16 in x 3 in lag screws into wood wall studs | `6` | `250.0` | `125.0` | `72.4` | `6.5` | `unmeasured` |
| `FJ-03` | Base NEMA-23 motor mounts, rear 5-bar masts & shoulder bearing housings | M5x16 / M4x14 ISO 4762 A2-70 SHCS + nyloc nuts | `24` | `180.0` | `22.5` | `284.0` | `4.0` | `unmeasured` |
| `FJ-04` | Mechanical 4.5 kPa relief valve manifold & blower mount to lower actuator shelf | M5x16 ISO 4762 A2-70 + elastomer vibration isolators | `8` | `110.0` | `13.8` | `463.0` | `3.5` | `unmeasured` |
| `FJ-05` | Lower rear tilt-and-roll nursery transport wheel brackets (2x) | M6x20 SHCS + M8 axle shoulder bolts | `6` | `487.0` | `243.5` | `37.1` | `6.5` | `unmeasured` |

## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`18` Profiles)

| DXF File | Material | Thickness (mm) | Recommended Process |
| --- | --- | ---: | --- |
| `m12_cabinet_top_subdeck.dxf` | `aluminum_6061` | `12.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes) |
| `m12_lower_actuator_shelf.dxf` | `aluminum_6061` | `6.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes) |
| `m12_bed_structural_deck.dxf` | `aluminum_6061` | `16.0` | 3-axis CNC mill (6 weight-relief pockets on INNER_CUTOUTS + 6 bolt holes) |
| `m12_mechanical_5kpa_relief_manifold.dxf` | `aluminum_6061` | `78.0` | CNC mill manifold block (16 mm relief + 22.4 mm riser bores + 4 M5 holes) |
| `m12_5bar_proximal_left.dxf` | `aluminum_6061` | `10.0` | Waterjet / CNC mill (215 mm 5-bar proximal dogbone + 12.5/8.5 mm bores) |
| `m12_5bar_proximal_right.dxf` | `aluminum_6061` | `10.0` | Waterjet / CNC mill (215 mm 5-bar proximal dogbone + 12.5/8.5 mm bores) |
| `m12_5bar_distal_left.dxf` | `aluminum_6061` | `8.0` | Waterjet / CNC mill (265 mm 5-bar distal dogbone + 8.5/8.5 mm bores) |
| `m12_5bar_distal_right.dxf` | `aluminum_6061` | `8.0` | Waterjet / CNC mill (265 mm 5-bar distal dogbone + 8.5/8.5 mm bores) |
| `m12_shoulder_bearing_housing_left.dxf` | `aluminum_6061` | `12.0` | CNC mill flanged shoulder bearing plate (12.6 mm bore + 4 M4 holes) |
| `m12_shoulder_bearing_housing_right.dxf` | `aluminum_6061` | `12.0` | CNC mill flanged shoulder bearing plate (12.6 mm bore + 4 M4 holes) |
| `m12_base_motor_mount_left.dxf` | `steel` | `10.0` | Laser / waterjet NEMA-23 motor flange plate (38.1 mm pilot + 4 M5 holes) |
| `m12_base_motor_mount_right.dxf` | `steel` | `10.0` | Laser / waterjet NEMA-23 motor flange plate (38.1 mm pilot + 4 M5 holes) |
| `m12_wall_antitip_bracket_left.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes) |
| `m12_wall_antitip_bracket_right.dxf` | `steel` | `12.0` | Laser-cut steel ASTM-F2057 rear wall anti-tip tether bracket (2x M6 holes) |
| `m12_transport_wheel_bracket_left.dxf` | `steel` | `12.0` | Laser-cut steel tilt-wheel bracket (M6 + 8.2 mm axle bore) |
| `m12_transport_wheel_bracket_right.dxf` | `steel` | `12.0` | Laser-cut steel tilt-wheel bracket (M6 + 8.2 mm axle bore) |
| `m12_waste_peel_rocker_front.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant tab-peeler rocker (6.6 mm pivot bore) |
| `m12_waste_peel_rocker_rear.dxf` | `silicone_shore30a` | `24.0` | Molded / FDM compliant tab-peeler rocker (6.6 mm pivot bore) |

## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.

| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |
| --- | --- | --- | --- | --- |
| `BTP-01` | `pinch_force_limit` | 8 N Magnetic Micro-Wrist Breakaway & 5-Bar Opposing Pinch Force Characterization | `unmeasured` | Peak breakaway force <= 8.0 N nominal (<= 10.0 N worst-case across eccentric hits); post-decouple force <= 1.5 N; zero finger pinch along exposed 5-bar elbows. |
| `BTP-02` | `power_loss_retraction` | Power-Loss Passive Upward Head Spring Retraction & Gravity Bladder Deflation Drop Test | `unmeasured` | 73 g head retracts passively upward to upper hard-stop in <= 0.40 s; silicone bladders vent smoothly to <= 0.5 kPa ambient in <= 0.50 s with zero downward plunge. |
| `BTP-03` | `e_stop_latency` | Hardware E-Stop Dual-Channel Safety Relay & Blower Cutoff Latency | `unmeasured` | Safe-Torque-Off <= 25 ms; full mechanical stop <= 100 ms; simultaneous upward spring retract and blower vent initiated (BTP-02). |
| `BTP-04` | `scald_pressure_cutoff` | Mechanical <= 4.5 kPa Relief Valve Cracking/Reseat Hysteresis & Blocked-Line Fault Audit | `unmeasured` | Peak bladder manifold pressure strictly <= 4.85 kPa (< 5.0 kPa ceiling) even under stuck-ON blower fault; outlet air temp <= 35 C; silicone bladder burst margin >= 5x (> 25 kPa). |
| `BTP-05` | `uv_shutter_interlock` | UV-C Emitter Non-Applicability Confirmation | `unmeasured` | Confirmed zero UV-C emitters installed. |
| `BTP-06` | `sanitization_barrier` | Seamless Silicone Bladder Pad Washdown, Removable Wipe Head & Rear Mast Splash Isolation Audit | `unmeasured` | Zero tracer ingress into lower motor/blower bay or hollow rear drive masts; foam-shrouded wipe head detaches tool-free at breakaway wrist for washdown. |
| `BTP-07` | `structural_pneumatic_bench` | Hollow 12x8 mm 6061-T6 Torque-Tube Torsional Stiffness & 5-Bar Backlash Bench Audit | `unmeasured` | Zero permanent twist after 5.0 N·m proof; working twist <= 0.35 deg at 0.5 N·m; 5-bar wrist repeatability <= 1.0 mm across workspace. |
| `BTP-08` | `structural_pneumatic_bench` | 2.5x Static Bed Proof Load (557 N), Doorway Roll-Through & 250 N Rear Wall Anti-Tip Pull Test | `unmeasured` | Clean 760 mm doorway passage; deck permanent set <= 0.10 mm; unanchored bump/lean tilt < 3.0 deg; anchored rear brackets hold 250 N for 60 s with zero pull-out. |

## 7. Reproduction Commands

```bash
# Regenerate & verify M12 bench-prototype JSON + Markdown dossier (stock python3)
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m12 --generate
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m12 --check

# Build fail-closed M12 drawings, 7 STEPs, 18 multi-layer DXFs, 17 PrusaSlicer-verified STLs & CSV schedules
uv run --extra cad --extra geom python scripts/build_m12_bench_pack.py
```
