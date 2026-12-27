# M02 Portable Clamshell ChangePod — Bench-Prototype Engineering Package

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All tolerance stack-ups, 12 V LiFePO4 battery safety screenings, cantilevered head-leaf slide load calculations, multi-layer CNC/laser DXFs, exploded drawings, hardware STO schematics, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, `ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or evaluated for clinical or infant use. Every physical protective function, battery thermal cutoff, fastener joint, and bench test (`BTP-01`–`BTP-08`) remains explicitly **`unmeasured`**.

Generated from [`machines/m02/bench-prototype-pack.json`](../machines/m02/bench-prototype-pack.json) via zero-dependency `PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m02 --check`.

---

## 1. Architecture & Reconciled BOM Summary

- **Selected Home Champion:** `M02` — M02 Portable Clamshell ChangePod (3-Link Telescoping Track Arm) (**Tier A** — `automated_home` — portable single-person carryable tabletop)
- **Modeled B-Rep Solids (`standard_tabbed`):** `45` parts (`6` fabricated PETG/6061-T6, `15` printable PETG/POM [`15` STL exports], `16` modeled COTS hardware, `8` soft contact/consumables).
- **Mass, Portability & Stability:** **`21.655 kg`** (`<= 23 kg` single-person carryable, `0.463 kg` 3-link arm moving mass), stowed envelope `680.0 x 462.2 x 232.8 mm` (doorway PASS), deployed footprint `815.0 x 591.1 x 596.6 mm` (`0.48 m^2`), MuJoCo tabletop tip threshold **`230.5 N`** (`-X_rear`) / smooth slide `119.5 N` / edge-lean `0.00 deg`.

## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`, Deployed 95-deg Open-Lid Pose)

Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m02_bench_pack.py` (output in gitignored `builds/m02_bench_pack/`).

| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |
|---|---|---|---|
| **G1** | Lower Clamshell Base, Rubber Feet, Latches & Shielded 12V Battery Bay | `(+0, +0, -140)` | 680x440 mm slotted PETG lower clamshell shell, 4 Shore-30A tabletop feet, front carry ring, twin over-center toggle latches, and shielded 6061-T6 12V LiFePO4 battery/BMS housing. |
| **G2** | Contoured Washdown Pad, Floor Pedestal & Telescoping Head Extension Leaf | `(+0, -130, +40)` + head extension leaf fanned `-110 mm` X | Seamless PU changing pad, hollow flanged aluminum floor riser, pocketed 6061-T6 slide-out head extension leaf (fanned -110 mm X), and dual drawer slide rails & webs. |
| **G3** | Exterior Rear Barrel Hinge Shaft, Knuckles & Twin Locking Lid Stays | `(+0, +120, +30)` | Full-width 9.6 mm stainless rear clamshell hinge shaft, 3 machined aluminum strap knuckles, and twin mechanical locking steel lid stays arresting accidental slam. |
| **G4** | Hinged Mint-Teal Clamshell Canopy Lid & Dual-Mode Supply Liner | `(+0, +260, +140)` | 95-deg opening mint-teal PETG canopy lid, front latch keepers, removable interior supply liner, and dual-mode standard diaper clips or indexed-cassette channel. |
| **G5** | Rear Traverse Track Rail, NEMA-17 GT2 Drive & Elevation Mast | `(+180, +90, +100)` | 14 mm hardened rear traverse shaft, bored PETG end supports, NEMA-17 GT2 belt drive, sliding POM arm carriage, and vertical telescoping elevation mast. |
| **G6** | 3-Link Telescoping Wipe-Web Arm & Compact Wrist Roller Cartridge | `(+0, -90, +240)` | CNC 6061-T6 Link 1 dogbone, bored POM elbow collar, hollow Link 2 barrel, telescoping Link 3 wrist shaft, distal wrist collar, and downward-facing silicone wipe-web cartridge. |

## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`14` Plates)

Every pocketed aluminum head leaf (`4` relief pockets on `INNER_CUTOUTS`), flanged floor riser and shielded 12 V battery enclosure blank, slide web, PETG lid liner, hinge strap, locking stay, track end block, and dogbone Link 1 exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:

| DXF File Stem | Material | Thickness (mm) | Fabrication Process |
|---|---|---:|---|
| `m02_head_extension_leaf.dxf` | `aluminum_6061` | 18.0 | 3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + slide holes) |
| `m02_pad_support_pedestal_blank.dxf` | `aluminum_6061` | 3.5 | Laser / waterjet sheet + brake (inner flange cutout + 6 bolt holes) |
| `m02_battery_enclosure_blank.dxf` | `aluminum_6061` | 3.0 | Laser / waterjet sheet + brake (shielded LiFePO4 cavity cutout) |
| `m02_head_leaf_slide_riser_front.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC flat bar (3 mounting holes) |
| `m02_head_leaf_slide_riser_rear.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC flat bar (3 mounting holes) |
| `m02_lid_supply_liner.dxf` | `petg` | 8.0 | CNC router / laser-cut PETG sheet (6 perimeter holes) |
| `m02_hinge_knuckle_left.dxf` | `aluminum_6061` | 9.6 | CNC mill / drill hinge strap |
| `m02_hinge_knuckle_center.dxf` | `aluminum_6061` | 9.6 | CNC mill / drill hinge strap |
| `m02_hinge_knuckle_right.dxf` | `aluminum_6061` | 9.6 | CNC mill / drill hinge strap |
| `m02_lid_locking_stay_left.dxf` | `steel` | 4.0 | Laser-cut 304 SS mechanical stay blank |
| `m02_lid_locking_stay_right.dxf` | `steel` | 4.0 | Laser-cut 304 SS mechanical stay blank |
| `m02_track_end_mount_left.dxf` | `petg` | 20.0 | FDM / CNC end block profile (14.5 mm shaft bore) |
| `m02_track_end_mount_right.dxf` | `petg` | 20.0 | FDM / CNC end block profile (14.5 mm shaft bore) |
| `m02_arm_link1.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill (155 mm dogbone link 1 + 16.5/8.5 mm bores) |

## 4. Critical 1D Tolerance Stack-Up Analysis (Worst-Case & 3-Sigma RSS)

| ID | Critical Fit / Clearance Loop | Nominal (mm) | WC Range (mm) | RSS Range (mm) | Allowed (mm) | Status | Mitigation |
|---|---|---:|---:|---:|---|---|---|
| **TS-01** | Stowed Portable Clamshell Total Height Envelope (vs. 250 mm Carry Ceiling) | 232.800 | `[230.650, 234.950]` | `[231.676, 233.924]` | `[220.00, 250.00]` | **`pass`** | 232.8 mm nominal (234.95 mm WC max) keeps >= 15.05 mm reserve below the 250 mm portable clamshell height ceiling and fits easily through 760 mm home doorways. |
| **TS-02** | Rear 14 mm Hardened Traverse Shaft to POM Arm Carriage Bore Radial Clearance | 0.253 | `[0.157, 0.348]` | `[0.172, 0.334]` | `[0.05, 0.45]` | **`pass`** | 0.253 mm nominal radial clearance (0.157..0.348 mm WC), or press-fit COTS LM14UU / Igus RJ4JP-01-14 dry-running polymer linear bushing for splash-resistant travel service. |
| **TS-03** | Telescoping Link 3 Shaft (10.8 mm OD) Inside Link 2 Barrel (11.8 mm ID) Radial Clearance | 0.500 | `[0.390, 0.610]` | `[0.415, 0.585]` | `[0.15, 0.75]` | **`pass`** | 0.500 mm nominal radial clearance (0.39..0.61 mm WC) accommodates a 0.4 mm wall PTFE split-sleeve wiper bushing while preserving 16.4 mm overlap at full 95 mm stroke to prevent cantilever binding. |
| **TS-04** | Head Extension Leaf (18 mm) Single-Side Vertical Clearance Inside Lower Shell Pass-Through Slot | 3.000 | `[2.100, 3.900]` | `[2.448, 3.552]` | `[1.00, 5.00]` | **`pass`** | 3.00 mm nominal top/bottom clearance (2.10..3.90 mm WC) prevents shell scraping during extension; add a snap-in silicone brush wiper strip along the slot mouth for splash protection. |
| **TS-05** | Rear 9.6 mm Stainless Clamshell Hinge Shaft to 10.0 mm Aluminum Knuckle Bore Radial Clearance | 0.203 | `[0.146, 0.259]` | `[0.152, 0.253]` | `[0.05, 0.40]` | **`pass`** | 0.203 mm nominal radial clearance (0.147..0.259 mm WC) paired with twin nylon thrust washers eliminates hinge binding across the 0-95 deg clamshell arc. |
| **TS-06** | 3-Link Telescoping Wipe Arm Vertical Margin Above toddler_p95 Head Keep-Out Ceiling | 18.200 | `[15.000, 21.400]` | `[16.480, 19.921]` | `[12.00, +inf]` | **`pass`** | 18.2 mm nominal (15.0 mm WC min) reserve above the toddler_p95 head keep-out sphere during sweep; physical upper mast hard-stop switch enforces rise-before-swing sequencing. |

## 5. Closed-Form 12 V Battery Screening, Cantilevered Leaf & Arm Backdrivability

- **12 V Portable Battery Chemistry & Shielded 6061-T6 Bay Screening (usable cavity `154 x 56 x 45 mm` = `388.1 cm^3`, `hardware_status: unmeasured`):**
  - **`3S_LiPo_pouch_unshielded_rejected`:** `safe_for_nursery_enclosure=False` -> **`REJECTED — soft-pouch NMC/LiPo chemistry poses thermal-runaway and puncture/swelling hazards inside an infant-adjacent portable shell`**
  - **`4S2P_18650_LiFePO4_recommended`:** `safe_for_nursery_enclosure=True` -> **`RECOMMENDED — thermally stable LiFePO4 (41.0 Wh < 100 Wh limit), 52.2% cavity fill leaving space for BMS/fuse/thermal pad (~72 analytical cycles, unmeasured)`**
  - **`12V_5A_isolated_wall_adapter_primary_or_failover`:** `safe_for_nursery_enclosure=True` -> **`RECOMMENDED — eliminates onboard battery charging heat during stationary nursery tabletop use`**
- **Cantilevered Head Extension Leaf (`165 mm` extension, `95 mm` in-shell overlap):** Under `94.2 N` working (`235.4 N` `2.5x` proof) head + caregiver elbow load, front slide reactions reach **`91.7 N/rail`** working (`229.2 N/rail` proof), pocketed `6061-T6` bending stress is `6.54 MPa` (**`42.2x`** proof yield SF), and working tip deflection is **`0.0114 mm`**. At 165 mm extension only 95 mm remains inside the shell, amplifying front slide reaction to 91.7 N/rail working (229.2 N/rail proof). Dual steel ball-bearing drawer slides (>= 250 N/pair rating) and positive spring-pin lock detents are mandatory so occupant motion cannot push the leaf inward.
- **3-Link Telescoping Arm (`0.463 kg`, min Link-3 barrel overlap `16.4 mm`) & Twin Locking Lid Stays (`d=6.4 mm`, Euler buckling `5971 N/stay`, **`62.2x`** SF under `80 N` accidental bump):** A `12.0 N` upward constant-force return spring delivers **`+7.46 N`** passive upward retraction on `12 V` power cut — requires a **backdrivable elevation drive**:
  - **`TR8x2_single_start`:** `tan(lambda)=0.0909` vs. `mu=0.15` -> **`REJECTED — self-locking (tan_lambda < mu); blocks passive upward spring retraction on 12 V power cut`**
  - **`TR8x8_4start_pom_nut`:** `tan(lambda)=0.3638` vs. `mu=0.15` -> **`ACCEPTABLE — backdrivable under 12 N upward spring with low-friction POM nut`**
  - **`rack_and_pinion_or_SFU1204_recommended`:** `tan(lambda)=0.1061` vs. `mu=0.03` -> **`RECOMMENDED — high backdrive efficiency (~90%) ensures instant passive upward spring retraction away from occupant`**

### 5b. Fastener Joint Schedule & Analytical Margins (`hardware_status: unmeasured`)

| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| **FJ-01** | Head-leaf slide rails & risers to lower PETG shell (with Al backing strip) | M4x16 ISO 7380 A2-70 + fender washers + nyloc nuts | 6 | 458.3 | 30.6 | 34.5x | 1.8 | `unmeasured` |
| **FJ-02** | Rear clamshell barrel hinge strap knuckles (3x) to lower shell & lid | M4x14 ISO 7380 A2-70 + internal steel reinforcement bar | 12 | 200.0 | 19.0 | 118.5x | 1.8 | `unmeasured` |
| **FJ-03** | Pad support pedestal & 12V battery enclosure flanges to lower base | M4x12 ISO 7380 A2-70 + M4 brass heat-set inserts | 10 | 310.0 | 31.0 | 28.0x | 1.6 | `unmeasured` |
| **FJ-04** | Rear traverse rail end mounts & NEMA-17 track drive bracket | M4x16 / M3x10 ISO 4762 A2-70 | 8 | 80.0 | 10.0 | 42.0x | 1.5 | `unmeasured` |
| **FJ-05** | Front over-center toggle draw latches & keepers (carry-ring load) | M4x12 ISO 7380 A2-70 + stainless backing plates | 8 | 531.1 | 53.1 | 29.8x | 1.8 | `unmeasured` |

## 6. Conceptual 12 V LiFePO4 / Wall Failover & Hardware STO Interlock Schematic

```mermaid
flowchart LR
    WALL["12 V / 5 A Isolated Wall Adapter (IEC 62368-1)"] --> ORING["Ideal-Diode OR-ing Power Selector"]
    BATT["4S2P LiFePO4 Pack (12.8 V, 41 Wh, Shielded Al Bay)"] --> FUSE["5 A Inline Blade Fuse + 45 C NTC BMS"]
    FUSE --> ORING
    ORING --> ESTOP["Physical Mushroom E-Stop (Dual NC)"]
    ESTOP --> LIDSW["95-deg Lid-Stay Locked Mechanical Interlock Switch"]
    LIDSW --> RELAY["Force-Guided Safety Relay (Hardware STO)"]
    RELAY --> MBUS["Switched 12 V Motor Bus (Cut on Fault or Lid Close)"]
    MBUS --> LIFT["Backdrivable Elevation Mast + 12 N Upward Spring"]
    MBUS --> ARM["Rear Track NEMA-17 + 3-Link Telescoping Arm (<= 10 N Cap)"]
    ORING --> LOGIC["5 V Logic Rail + MCU Controller"]
    LOGIC -.->|Step/Dir + Rise-First End Stops| LIFT
    LOGIC -.->|Current-Limited Control| ARM
```

## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

All procedures below require inert test mannequins/load-cells only (zero human or infant subjects) and remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.

| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |
|---|---|---|---|---|---|
| **BTP-01** | 3-Link Telescoping Wipe Arm Stall-Force & Pinch Limit Characterization | `pinch_force_limit` | 0-50 N digital force gauge with compliant Shore-30A anvil at mid-pad and full 95 mm Link-3 extension. | Peak transient contact <= 15 N and sustained contact <= 10 N across all arm joints; zero sharp pinch gaps along rear track channel. | `unmeasured` |
| **BTP-02** | 12 V Power-Loss Passive Upward Mast Retraction & Mechanical Lid-Stay Lock Test | `power_loss_retraction` | Switched 12 V DC cut relay, optical travel timer, and 0-100 N push gauge on open 95-deg canopy lid. | Arm retracts passively upward away from mannequin within <= 0.6 s on power cut (zero downward drift); twin lid stays hold 80 N bump with zero collapse. | `unmeasured` |
| **BTP-03** | Hardware E-Stop & Clamshell Lid-Open Interlock Cutoff Latency | `e_stop_latency` | Dual-channel oscilloscope across hardware safety relay, lid-open limit switch, and motor bus. | Hardware cutoff latency <= 50 ms from E-stop or lid-interlock opening, independent of microcontroller firmware. | `unmeasured` |
| **BTP-04** | Fluid/Thermal Non-Pressurized Damp Wipe Cartridge & Battery Thermal Cutoff Audit | `scald_pressure_cutoff` | K-type thermocouple probe, IR thermal camera, and controlled BMS NTC thermal chamber check. | Zero scald/pressurized-spray path present; battery enclosure exterior remains <= 40 C and BMS trips cleanly at 45 C NTC setpoint. | `unmeasured` |
| **BTP-05** | UV-C Emitter Non-Applicability Confirmation | `uv_shutter_interlock` | Physical BOM & electrical wiring inspection. | Confirmed zero UV-C emitters installed. | `unmeasured` |
| **BTP-06** | Washdown Shell Interior Cleanability & Rear-Channel Splash Isolation Audit | `sanitization_barrier` | Food-safe viscous UV tracer simulant, blacklight inspection lamp, and disinfectant wipes. | Zero tracer ingress into shielded battery/BMS housing; compact wipe cartridge detaches tool-free for washdown. | `unmeasured` |
| **BTP-07** | 12 V LiFePO4 Fuse/BMS Short-Circuit & 12 V Wall Failover Bench Test | Battery / Structural | Electronic DC load bank, 5 A inline fuse test harness, thermal camera, and isolated IEC 62368-1 12 V / 5 A adapter. | BMS trips within rated millisecond window on overload; exterior shell temperature rise <= 10 C above ambient; zero back-feed into wall adapter. | `unmeasured` |
| **BTP-08** | Cantilevered Head Extension Leaf 2.5x Static Proof Load (235 N) & Carry-Handle Drop/Endurance Check | Battery / Structural | Calibrated 235 N deadweight set, 0.01 mm dial indicator, and tabletop slip/tip fixture with inert 12.5 kg toddler mannequin. | Leaf elastic tip deflection <= 1.0 mm at working load and <= 0.15 mm permanent set after proof; detent locks resist >= 100 N axial push-in; toggle latches hold zero slip. | `unmeasured` |

## 8. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M02 (or all Tier A) bench-prototype engineering packs:
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m02 --check

# Build full M02 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m02_bench_pack/:
uv run --extra cad --extra geom python scripts/build_m02_bench_pack.py
```
