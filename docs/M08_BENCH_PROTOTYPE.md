# M08 Zero-Electronics Semi-Auto Mechanical Table — Bench-Prototype Engineering Package

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All tolerance stack-ups, Grashof 4-bar stomp-force limiter calculations, 16-tooth POM ratchet Lewis tooth-root stress analyses, multi-layer CNC/router DXFs, exploded drawings, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, `ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or evaluated for clinical or infant use. Every physical protective function, spring-cartridge rating, fastener joint, and bench test (`BTP-01`–`BTP-08`) remains explicitly **`unmeasured`**.

Generated from [`machines/m08/bench-prototype-pack.json`](../machines/m08/bench-prototype-pack.json) via zero-dependency `PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m08 --check`.

---

## 1. Architecture & Reconciled BOM Summary

- **Selected Home Champion:** `M08` — M08 100% Mechanical SemiAuto Budget Table (**Tier A** — `zero_electronics_home` — `0` motors, `0 W`, full spray/wipe washdown)
- **Modeled B-Rep Solids (`standard_tabbed`):** `104` parts (`27` fabricated birch/6061-T6/steel, `28` printable PETG/POM [`26` STL exports], `40` modeled COTS hardware, `9` soft contact/consumables).
- **Mass, Doorway Fit & Stability:** **`41.171 kg`** (`0.000 kg` overhead moving mass), footprint `1020.0 x 744.2 x 1090.2 mm` (**`744.2 mm <= 760 mm`** standard interior doorway PASS), MuJoCo tip threshold **`183.6 N`** (`-X_rear`) / smooth slide `186.3 N`.

## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`)

Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m08_bench_pack.py` (output in gitignored `builds/m08_bench_pack/`).

| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |
|---|---|---|---|
| **G1** | Birch Hardwood Table Frame, Aprons, Stretchers & Solid Deck | `(+0, +0, -140)` | 44x44 mm birch legs, 4 non-slip silicone floor glides, upper aprons, 3 lower stretchers, front floor anchor tie rail, and 1020x580x24 mm Baltic birch tabletop deck. |
| **G2** | Bored Containment Rails, Flanged Conveyor Platen, Rollers & Belt | `(+0, +0, +180)` | Twin bored 94 mm birch containment rails, hollow flanged 6061-T6 belt platen, 28 mm hollow aluminum idler/drive rollers, 12 mm steel axles, bronze pillow caps, and silicone liner belt. |
| **G3** | 16-Tooth One-Way Conveyor Ratchet, Anti-Reverse Pawl & Hand Crank | `(+220, -150, +120)` | CNC POM-C 16-tooth ratchet wheel, spring-biased anti-reverse pawl blocking soiled liner back-feed, steel pivot stud, 66 mm aluminum crank arm, and tucked rotating grip. |
| **G4** | Grashof 4-Bar Foot-Pedal Linkage, Clevis Pushrods & Soft Thigh Bolster | `(+0, -260, -20)` | Front 6061-T6 ground beam, DXF Grashof 4-bar crank/coupler/rocker links, heel-hinged foot pedal, machined forked clevis pull-rod & force-limited pushrod, bell-crank, and soft PU thigh-tilt bolster. |
| **G5** | Tucked Rear Gravity Diaper Magazine & Tabletop Wipe-Web Cassette | `(+0, +220, +200)` + wipe cassette `+170 mm` X / magazine `-60 mm` X | Flush rear birch supply shelf & gravity pre-spread diaper magazine (fanned -60 mm X) plus removable tabletop 14-tooth ratcheted wipe-web roller cassette (fanned +170 mm X). |
| **G6** | Under-Table Sealed Waste Pail, Peel Rockers & Cam Chute Interlock | `(-420, +0, -140)` | Floor-grounded birch waste bin plinth, locator floor tie, drop-chute throat with odor flap & tab-peel rockers, twist-seal pail, and fail-closed mechanical cam chute interlock. |

## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`19` Plates)

Every Baltic birch deck/rail/shelf panel, flanged conveyor platen (`INNER_CUTOUTS` cavity), Grashof 4-bar dogbone link, bolster bell-crank, hand crank, 16-tooth POM ratchet/pawl, wipe-web ratchet/pawl, and soft peel rocker exports an R2010 millimeter DXF with `OUTER_PROFILE`, `INNER_CUTOUTS`, and `HOLES` layers:

| DXF File Stem | Material | Thickness (mm) | Fabrication Process |
|---|---|---:|---|
| `m08_tabletop_deck.dxf` | `birch_ply` | 24.0 | CNC router (1020x580 mm Baltic birch deck + leg/rail holes) |
| `m08_containment_rail_front.dxf` | `birch_ply` | 24.0 | CNC router (bored roller & bolster axle holes) |
| `m08_containment_rail_rear.dxf` | `birch_ply` | 24.0 | CNC router (bored roller & bolster axle holes) |
| `m08_conveyor_bed_platen_blank.dxf` | `aluminum_6061` | 4.0 | Laser / waterjet sheet + brake (inner cavity cutout + flange holes) |
| `m08_gravity_mag_rear_shelf.dxf` | `birch_ply` | 24.0 | CNC router (212x86 mm tucked rear supply shelf) |
| `m08_linkage_ground_beam.dxf` | `aluminum_6061` | 26.0 | CNC mill / drill bar (O2 & O4 4-bar ground bracket holes) |
| `m08_foot_pedal_pad.dxf` | `aluminum_6061` | 14.0 | Waterjet / CNC mill (hinge & toe-lug bores) |
| `m08_foot_pedal_floor_base.dxf` | `steel` | 14.0 | Laser / waterjet steel heel plinth (clevis & anchor holes) |
| `pedal_4bar_crank_link.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill (L2=72 mm Grashof crank) |
| `pedal_4bar_coupler_link.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill (L3=205 mm Grashof coupler) |
| `pedal_4bar_rocker_link.dxf` | `aluminum_6061` | 8.0 | Waterjet / CNC mill (L4=155 mm Grashof rocker) |
| `m08_bolster_bell_crank.dxf` | `aluminum_6061` | 6.0 | Waterjet / CNC mill (52 mm bolster actuation lever) |
| `m08_hand_crank_arm.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill (66 mm manual crank lever) |
| `m08_conveyor_ratchet_wheel.dxf` | `pom_acetal` | 10.0 | CNC mill POM-C Delrin (16-tooth one-way ratchet wheel) |
| `m08_conveyor_pawl.dxf` | `pom_acetal` | 9.0 | CNC mill POM-C Delrin (anti-reverse pawl) |
| `table_wipe_ratchet_wheel.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (tabletop wipe-web 14-tooth ratchet) |
| `table_wipe_ratchet_pawl.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (tabletop wipe-web pawl) |
| `under_waste_peel_rocker_front.dxf` | `silicone_shore30a` | 10.0 | Waterjet / molded soft peel rocker (front) |
| `under_waste_peel_rocker_rear.dxf` | `silicone_shore30a` | 10.0 | Waterjet / molded soft peel rocker (rear) |

## 4. Critical 1D Tolerance Stack-Up Analysis (Worst-Case & 3-Sigma RSS)

| ID | Critical Fit / Clearance Loop | Nominal (mm) | WC Range (mm) | RSS Range (mm) | Allowed (mm) | Status | Mitigation |
|---|---|---:|---:|---:|---|---|---|
| **TS-01** | Standard 760 mm Residential Interior Doorway Depth Clearance Reserve | 15.800 | `[12.600, 19.000]` | `[14.006, 17.594]` | `[8.00, +inf]` | **`pass`** | 15.8 mm nominal doorway clearance (12.6 mm WC min); crank handle also detaches via a single M6 thumbscrew if navigating older 28-in doorways. |
| **TS-02** | Grashof 4-Bar 8.0 mm Stainless Pivot Pin to Reamed Aluminum Link Bore Radial Clearance | 0.252 | `[0.198, 0.307]` | `[0.202, 0.302]` | `[0.05, 0.45]` | **`pass`** | 0.252 mm nominal radial clearance (0.198..0.307 mm WC), or ream links to 12.00 H7 for press-fit 8x12x8 mm oilite bronze flanged bushings to eliminate galling over 10,000 pedal cycles. |
| **TS-03** | Pushrod Upper Machined Forked Clevis Slot Axial Clearance Over 6.0 mm Bell-Crank | 0.800 | `[0.500, 1.100]` | `[0.588, 1.012]` | `[0.25, 1.50]` | **`pass`** | 0.80 mm nominal axial clearance (0.50..1.10 mm WC) prevents binding across the 0-18 deg bolster arc; pair with two 0.2 mm PTFE thrust shims for quiet zero-rattle operation. |
| **TS-04** | Conveyor 12.0 mm Steel Drive Axle to Flanged Pillow-Cap Bore Radial Clearance | 0.253 | `[0.187, 0.318]` | `[0.193, 0.313]` | `[0.05, 0.45]` | **`pass`** | 0.253 mm nominal radial clearance (0.187..0.318 mm WC), or pocket containment rails for COTS 6001-2RS shielded ball bearings for feather-light hand cranking. |
| **TS-05** | 16-Tooth Conveyor Ratchet Wheel & Anti-Reverse Pawl Radial Tooth Engagement Depth | 4.000 | `[3.150, 4.850]` | `[3.502, 4.497]` | `[2.20, 5.40]` | **`pass`** | 4.00 mm nominal engagement (3.15..4.85 mm WC >= 2.20 mm) guarantees positive anti-backfeed lock without pawl root bottoming; coaxial torsion spring maintains continuous tooth contact. |
| **TS-06** | Mechanical Cam Waste-Chute Interlock Bolt Retracted Clear Throat Margin | 13.200 | `[12.200, 14.200]` | `[12.613, 13.787]` | `[10.00, +inf]` | **`pass`** | 13.20 mm nominal retracted clearance (12.20 mm WC min) cleanly unblocks the odor flap during active change while physically locking the chute shut at rest. |

## 5. Closed-Form 4-Bar Stomp Force-Limiter, Ratchet Lewis Bending & Birch Structure

- **Grashof 4-Bar Crank-Rocker (`S+L=312 mm < P+Q=360 mm`, margin `+48 mm`, transmission angle `62.1..89.8 deg`) & Caregiver Foot-Stomp Limiter (`hardware_status: unmeasured`):**
  - **`rigid_unbuffered_steel_pushrod`:** `28 N` pedal -> `15.7 N` bolster; `200 N` foot stomp -> **`112.0 N`** bolster -> **`REJECTED — transmits 112.0 N upward bolster force under a 200 N caregiver foot stomp (> 25 N soft-bolster ceiling)`**
  - **`inline_spring_cartridge_25n_cap_recommended`:** `28 N` pedal -> `15.7 N` bolster; `200 N` foot stomp -> **`21.3 N`** bolster -> **`RECOMMENDED — in-line pushrod spring cartridge + positive 18 deg mechanical hard-stop caps bolster load at 21.3 N even under 200 N stomp`**
- **16-Tooth Conveyor Anti-Backfeed Ratchet Lewis Tooth-Root Bending (`R_root=20.5 mm`, `b=10 mm`, `2.64 N·m` working / `6.60 N·m` 100 N stall abuse -> `11.69` / `29.21 MPa`, `hardware_status: unmeasured`):**
  - **`FDM_PLA_rejected`:** `allow=22 MPa`, working SF **`1.88x`**, abuse SF **`0.75x`** -> **`REJECTED — brittle shear and creep under sustained pawl detent load (abuse SF < 1.0x)`**
  - **`FDM_PETG_bench_mockup_only`:** `allow=32 MPa`, working SF **`2.74x`**, abuse SF **`1.10x`** -> **`CONDITIONAL — adequate for dry kinematics mockup (2.7x working), marginal 1.1x under 100 N stall abuse`**
  - **`CNC_machined_POM_C_Delrin_recommended`:** `allow=65 MPa`, working SF **`5.56x`**, abuse SF **`2.23x`** -> **`RECOMMENDED — isotropic low-friction acetal delivers 5.6x working and 2.2x 100 N abuse tooth-root bending margin`**
- **Baltic Birch Deck (`1020 x 580 x 24 mm`, clear span `896 mm`) & `44x44 mm` Legs:** Conservative midspan sag under `222.6 N` working load is **`0.5256 mm`** with **`20.1x`** `2.5x` proof bending SF; `44x44 mm` birch leg Euler buckling load is `41112 N` (**`171.2x`** proof SF). Optional rear ASTM F2057 anti-tip wall strap recommended on plush carpet.

### 5b. Fastener & Wood-Joinery Schedule (`hardware_status: unmeasured`)

| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| **FJ-01** | Upper birch aprons & lower stretchers to 44x44 mm hardwood legs (corner racking) | M6x45 ISO 4762 A2-70 + M6 steel barrel cross-dowels + glue blocks | 16 | 459.0 | 22.9 | 22.0x | 5.5 | `unmeasured` |
| **FJ-02** | Front 6061-T6 4-bar linkage ground beam & O2/O4 brackets to front legs | M6x40 A2-70 carriage bolts + flanged nyloc nuts | 8 | 245.8 | 8.6 | 38.0x | 6.0 | `unmeasured` |
| **FJ-03** | Solid birch tabletop deck & tucked rear magazine shelf to aprons | M6x35 A2-70 + figure-8 steel tabletop clips / threaded birch inserts | 12 | 556.6 | 18.6 | 34.0x | 5.0 | `unmeasured` |
| **FJ-04** | Bored side containment rails & flanged conveyor platen to tabletop deck | M6x40 A2-70 + fender washers + locknuts | 12 | 350.0 | 29.2 | 40.0x | 5.5 | `unmeasured` |
| **FJ-05** | 4-bar clevis pins, forked rod-ends, pedal heel base & pawl stud retention | 8 mm / 6 mm 304 SS clevis pins + DIN 471 circlips + M6 base anchors | 14 | 245.8 | 17.2 | 31.0x | 4.5 | `unmeasured` |

## 6. Purely Mechanical Force-Flow & Passive Interlock Diagram (`0` Motors, `0 W`)

```mermaid
flowchart LR
    FOOT["Caregiver Foot Pedal (28 N nom / 200 N stomp)"] --> PULL["Forked Clevis Pull-Rod"]
    PULL --> FOURBAR["Grashof 4-Bar Linkage (mu >= 40 deg)"]
    FOURBAR --> CART["In-Line <= 25 N Spring-Cartridge Pushrod + 18 deg Stop"]
    CART --> BELL["52 mm Bell-Crank + Soft PU Thigh-Tilt Bolster"]
    HAND["Caregiver Hand Crank (66 mm Lever)"] --> RATCHET["16-Tooth CNC POM-C One-Way Ratchet + Spring Pawl"]
    RATCHET --> BELT["Washdown Silicone Advancing Belt -> Sealed Waste Chute"]
    CAM["Mechanical Cam Chute Interlock Bolt"] -.->|Blocks Flap When Latched| BELT
```

## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

All procedures below require inert test mannequins/load-cells only (zero human or infant subjects) and remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.

| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |
|---|---|---|---|---|---|
| **BTP-01** | Foot-Pedal 4-Bar Stomp Force-Limiter & Soft Thigh-Bolster Pinch Audit | `pinch_force_limit` | 0-250 N calibrated foot-pedal force cell, 0-50 N bolster contact load cell under inert 12.5 kg mannequin thighs, and 4 mm finger probe. | In-line pushrod spring cartridge caps bolster normal load <= 25 N even under 200 N foot stomp; 18 deg positive travel stop holds zero overshoot; zero pinch traps near bed zone. | `unmeasured` |
| **BTP-02** | Zero-Power Inherent Safe Rest & Bolster Return-Spring Descent Verification | `power_loss_retraction` | Inclinometer on thigh-tilt bolster, stopwatch, and physical inspection checklist. | Bolster settles gently to 0 deg rest on pedal release without snap-back; zero powered hazard energy exists. | `unmeasured` |
| **BTP-03** | Caregiver Immediate Manual Release (Zero-Electronics E-Stop Equivalent) | `e_stop_latency` | Inert mannequin and manual release timing check. | Motion halts immediately upon hand/foot release with zero stored motorized runaway energy; anti-reverse pawl holds liner stationary. | `unmeasured` |
| **BTP-04** | Zero-Pressurized Fluid / Zero-Heater Non-Applicability Verification | `scald_pressure_cutoff` | Physical BOM & inspection checklist. | Confirmed zero scald or pressurized fluid hazard paths exist. | `unmeasured` |
| **BTP-05** | UV-C Emitter Non-Applicability Verification | `uv_shutter_interlock` | Physical BOM & inspection checklist. | Confirmed zero UV-C emitters installed. | `unmeasured` |
| **BTP-06** | One-Way Conveyor Anti-Backfeed, Wipe-Web Cassette & Cam Chute Interlock Washdown Audit | `sanitization_barrier` | Food-safe viscous UV tracer simulant, blacklight lamp, disinfectant spray/wipes, and torque wrench on hand crank. | Zero reverse belt creep under 2.6 N*m back-torque; cam bolt physically blocks odor flap when latched; full spray/wipe cleanability with zero tracer trapped in seams. | `unmeasured` |
| **BTP-07** | 16-Tooth POM Ratchet & Grashof 4-Bar 5,000-Cycle Mechanical Endurance Rig | Endurance / Structural | Bench crank/pedal cycle counter, 100 N abuse torque wrench, and optical tooth-profile micrometer. | Zero tooth cracking, shear, or pawl skip under 6.6 N*m proof torque; radial pin wear <= 0.15 mm after 5,000 cycles. | `unmeasured` |
| **BTP-08** | Birch Table 2.5x Static Proof Load (557 N), Doorway Fit (744 mm) & Lateral Bump Stability Check | Endurance / Structural | Calibrated 557 N deadweights, 0.01 mm dial indicator, 760 mm doorway template frame, and 0-250 N lateral push gauge on hardwood & high-grip floor. | Clean passage through 760 mm doorway; deck elastic deflection <= 1.0 mm and permanent set <= 0.15 mm; zero apron joint racking or tip below 150 N. | `unmeasured` |

## 8. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M08 (or all Tier A) bench-prototype engineering packs:
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m08 --check

# Build full M08 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m08_bench_pack/:
uv run --extra cad --extra geom python scripts/build_m08_bench_pack.py
```
