# M14 Zero-Electronics Mechanical Assist Cradle — Bench-Prototype Engineering Package

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All tolerance stack-ups, closed-form structural/spring/Bowden calculations, multi-layer CNC/laser DXFs, exploded drawings, and bench-test procedures below are **agent-run analytical and simulation studies pending owner review** (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, `ordinary_task_benchmarks_accepted_as_proof: false`). None of these parts have been fabricated, physically safety-tested, or evaluated for clinical or infant use. Every physical protective function, fastener joint, clamp rating, and bench test (`BTP-01`–`BTP-08`) remains explicitly **`unmeasured`**.

Generated from [`machines/m14/bench-prototype-pack.json`](../machines/m14/bench-prototype-pack.json) via zero-dependency `PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m14 --check`.

---

## 1. Architecture & Reconciled BOM Summary

- **Selected Home Champion:** `M14` — M14 Co-Designed Mechanical Assist Cassette Cradle (Zero-Electronics) (**Tier A** — `zero_electronics_home`)
- **Power & Electronics:** **`0 W` / ZERO motors, ZERO batteries, ZERO heaters, ZERO UV** (`0` active DOF / `3` manual DOF — lowest-complexity physical workshop build path, also doubling as the co-designed humanoid benchmark fixture).
- **Modeled B-Rep Solids (`standard_tabbed`):** `85` parts (`18` fabricated birch/aluminum/steel, `26` printable PETG/POM [`26` STL exports], `26` modeled COTS hardware, `15` soft contact/consumables).
- **Mass, Portability & Stability:** `19.721 kg` total (**single-person carryable `< 23 kg`**), `0.000 kg` overhead moving mass, stowed footprint `1029.0 x 527.6 x 336.0 mm` (**doorway PASS**), floating-base MuJoCo tip threshold `273.4 N` + unclamped slide `130.1 N` (+ twin rear dresser C-clamps).

## 2. Six-Group Exploded Subassembly Breakdown (`G1`–`G6`)

Exploded SVG+PNG engineering drawings, per-subassembly STEP files, multi-layer R2010 DXFs, PrusaSlicer-verified STLs, and CSV cut/fastener schedules are exported locally behind the fail-closed CAD validation gate via `uv run --extra cad --extra geom python scripts/build_m14_bench_pack.py` (output in gitignored `builds/m14_bench_pack/`).

| Group | Functional Subassembly | Explode Offset (X, Y, Z mm) | Key Components |
|---|---|---|---|
| **G1** | Baltic Birch Box Chassis, Silicone Grip Feet & Rear Dresser C-Clamps | `(+0, +0, -110)` | 12 mm birch base plinth, 16 mm birch perimeter & split front cheek walls, 4 Shore 30A grip feet with stainless collars, and twin rear 18-38 mm dresser-edge anti-slide C-clamps. |
| **G2** | Ribbed Birch Changing Deck, Seamless PU Foam Bed & Side Bolsters | `(+0, +0, +190)` | 16 mm underside-pocketed Baltic birch deck with open 176x184 mm rounded-stadium perineal aperture, POM drain curbs, seamless closed-cell PU foam mattress, soft elastomer collar, and tapered 92 mm side bolsters. |
| **G3** | Spring-Capped Wrap-Wing Diaper Cradle & Ergonomic / Parallel-Jaw Handles | `(+40, +0, +390)` | Under-deck 6061-T6 stiffener bar, contoured PETG saddle, compliant silicone wrap-wings, calibrated <=8.5 N torsion spring barrels, dual-mode tab clips/pins, and high-contrast 22 mm caregiver / humanoid parallel-jaw release handles. |
| **G4** | Baffled Gravity Drop Chute, Tab-Peel Rockers & Twist-Seal Liner Ring | `(+0, +260, +20)` | Twin aluminum hanger brackets, smooth baffled PETG drop throat, stainless-pinned POM odor-seal interlock flap, compliant silicone tab-peeler rockers, and POM continuous tubular-liner twist-seal ring. |
| **G5** | Slide-Out Sealed Waste Drawer, Aluminum Guide Rails & Cam Interlock | `(+0, -230, -35)` | Removable dishwasher-safe PETG soiled waste drawer with front ergonomic grip handle, twin 6061-T6 lateral guide rails, and bored POM keeper + steel mechanical cam interlock bolt. |
| **G6** | Foot-Treadle, Bowden Conduit & 14-Tooth Wipe Cassette | `(+230, +0, +0)` | Foot-end 6061-T6 side tray, quick-release dishwasher-safe wipe-web cassette with 14-tooth POM one-way ratchet & drag brake, PTFE-lined Bowden conduit & bulkhead ferrules, and steel/aluminum companion foot treadle. |

## 3. Multi-Layer CNC / Router / Laser DXF Cut-Profile Schedule (`19` Plates)

Every fabricated birch plywood panel, 6061-T6 aluminum bracket/tray/pedal, steel treadle plate/clevis, and POM/elastomer mechanism profile exports an R2010 millimeter DXF containing explicit `OUTER_PROFILE`, `INNER_CUTOUTS` (rounded-stadium perineal aperture on `m14_bed_structural_deck`), and `HOLES` layers:

| DXF File Stem | Material | Thickness (mm) | Fabrication Process |
|---|---|---:|---|
| `m14_cradle_base_plinth.dxf` | `birch_ply` | 12.0 | CNC router (Baltic birch) |
| `m14_cradle_end_wall_left.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch) |
| `m14_cradle_end_wall_right.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch) |
| `m14_cradle_rear_wall.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch) |
| `m14_cradle_front_wall_left.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch) |
| `m14_cradle_front_wall_right.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch) |
| `m14_bed_structural_deck.dxf` | `birch_ply` | 16.0 | CNC router (Baltic birch, inner cutout + underside pockets) |
| `m14_wrap_cradle_support_bar.dxf` | `aluminum_6061` | 12.0 | Waterjet / CNC mill |
| `cradle_chute_peel_rocker_front.dxf` | `silicone_shore30a` | 24.0 | Cast mold / waterjet elastomer |
| `cradle_chute_peel_rocker_rear.dxf` | `silicone_shore30a` | 24.0 | Cast mold / waterjet elastomer |
| `m14_cradle_chute_deck_hanger_left.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill |
| `m14_cradle_chute_deck_hanger_right.dxf` | `aluminum_6061` | 10.0 | Waterjet / CNC mill |
| `m14_wipe_cassette_side_tray.dxf` | `aluminum_6061` | 14.0 | Waterjet / CNC mill |
| `foot_wipe_ratchet_wheel.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (14-tooth ratchet) |
| `foot_wipe_ratchet_pawl.dxf` | `pom_acetal` | 6.0 | CNC / FDM POM (anti-reverse pawl) |
| `m14_foot_treadle_baseplate.dxf` | `steel` | 12.0 | Laser / waterjet steel |
| `m14_foot_treadle_clevis_front.dxf` | `steel` | 10.0 | Laser / CNC steel |
| `m14_foot_treadle_clevis_rear.dxf` | `steel` | 10.0 | Laser / CNC steel |
| `m14_foot_treadle_pedal.dxf` | `aluminum_6061` | 50.0 | Bandsaw / CNC 6061 bar |

## 4. Critical 1D Tolerance Stack-Up Analysis (Worst-Case & 3-Sigma RSS)

| ID | Critical Fit / Clearance Loop | Nominal (mm) | WC Range (mm) | RSS Range (mm) | Allowed (mm) | Status | Mitigation |
|---|---|---:|---:|---:|---|---|---|
| **TS-01** | Sealed Waste Drawer Lateral Running Clearance Between Guide Rails (Total X) | 5.000 | `[3.800, 6.200]` | `[4.325, 5.675]` | `[1.50, 8.00]` | **`pass`** | 5.00 mm nominal total running clearance (2.50 mm/side; 3.80 mm WC min) eliminates PETG warpage binding while keeping the drawer aligned beneath the drop chute. |
| **TS-02** | Mechanical Drawer-Presence Interlock Cam Bolt Blocking Overlap (Engaged) | 5.000 | `[3.550, 6.450]` | `[4.205, 5.795]` | `[2.50, 12.00]` | **`pass`** | Even pushed fully right against the opposite guide rail, the steel cam bolt preserves >= 3.55 mm WC blocking overlap (and retracts to 8.0 mm clear when unlatched). |
| **TS-03** | Twist-Seal Liner Ring Underside to Waste Drawer Top Rim Vertical Clearance (Z) | 3.400 | `[1.800, 5.000]` | `[2.572, 4.228]` | `[1.00, 6.50]` | **`pass`** | 3.40 mm nominal vertical gap (1.80 mm WC min) guarantees snag-free drawer pull-out; add a soft silicone brush skirt on the ring underside for odor containment without drag. |
| **TS-04** | Perineal Aperture Birch Cutout to Soft Elastomer Collar Diametral Clearance | 1.000 | `[0.250, 1.750]` | `[0.544, 1.456]` | `[0.10, 2.20]` | **`pass`** | Seal all CNC-routed Baltic birch aperture edges with 3 coats of waterborne marine polyurethane before seating the soft elastomer collar with a continuous food-safe silicone bead. |
| **TS-05** | Foot-Treadle 8 mm Stainless Hinge Pin to Clevis & Pedal Bore Radial Clearance | 0.254 | `[0.196, 0.312]` | `[0.203, 0.305]` | `[0.05, 0.40]` | **`pass`** | 0.254 mm nominal radial clearance (0.196..0.312 mm WC) with nylon thrust washers between pedal flanks and steel clevises prevents galling and guarantees crisp passive spring return. |
| **TS-06** | Rear Dresser-Edge Retention C-Clamp Lip Engagement Depth (18-38 mm Dresser Top) | 14.000 | `[11.500, 16.500]` | `[12.342, 15.658]` | `[9.00, +inf]` | **`pass`** | >= 11.5 mm WC engagement overlap across 18-38 mm dresser tops; verify dresser has a solid rear overhang >= 18 mm (otherwise anchor dresser to wall per ASTM F2057 and use front-lip clamp). |

## 5. Closed-Form Structural, Torsion-Spring, Bowden-Ratchet & Dresser-Clamp Sizing

- **Ribbed Baltic Birch Changing Deck (`448 mm` wall-to-wall clear span + `24x12 mm` 6061-T6 stiffener):** Working load `222.6 N` (`12.5 kg` toddler + `100 N` caregiver lean) -> mid-span deflection **`0.867 mm`** (`L/517`). At `2.5x` static proof load (`556.6 N`), birch bending stress is `6.12 MPa` (**`6.9x`** SF vs. `42 MPa` conservative birch strength). Seal all CNC-routed ply edges with 3 coats of waterborne marine polyurethane.
- **Wrap-Wing Torsion Spring Tactile-Ceiling Safety Analysis (`<= 12.0 N` cap, `8.5 N` target, `36 deg` windup @ `L_eff = 36 mm`):**
  - **`SS302_d2.2mm_D13mm_4.0coils_uncalibrated`:** `d=2.2 mm`, `D=13.0 mm`, `Na=4.0` -> `k=22.36 N·mm/deg`, `F_nom=22.36 N` (`F_WC=24.60 N`, wire SF `1.31x`) -> **`REJECTED: produces 22.4 N nominal (24.6 N WC) at full 26 deg fold — nearly 2x the <= 12.0 N safe tactile cap!`**
  - **`SS302_d1.8mm_D13mm_5.5coils_recommended`:** `d=1.8 mm`, `D=13.0 mm`, `Na=5.5` -> `k=7.29 N·mm/deg`, `F_nom=7.29 N` (`F_WC=8.02 N`, wire SF `2.25x`) -> **`RECOMMENDED_CANDIDATE: 7.29 N nominal (8.02 N WC) stays strictly below 8.5 N design target and 12.0 N safety cap with 2.3x wire yield SF; requires BTP-01 bench verification.`**
  - **`SS302_d1.6mm_D13mm_4.5coils_low_force`:** `d=1.6 mm`, `D=13.0 mm`, `Na=4.5` -> `k=5.56 N·mm/deg`, `F_nom=5.56 N` (`F_WC=6.12 N`, wire SF `2.10x`) -> **`ACCEPTED_CANDIDATE: gentle 5.56 N nominal (6.12 N WC) closure force for ultra-light tactile wrap; requires BTP-01 bench verification.`**
- **Foot-Treadle -> 90-deg Bowden Conduit -> 14-Tooth Wipe-Web Ratchet:** `16 deg` pedal press pulls `26.4 mm` cable (anchor arm `94.7 mm`), rotating the take-up ratchet `189.3 deg` (`~7.4` teeth -> `38 mm` fresh web):
  - **`unlined_bare_steel_conduit`:** `mu=0.25`, 90-deg Capstan `1.481x` (`67.5%` eff.), est. foot effort `21.9 N` -> **`DISCOURAGED: 48% Capstan friction penalty around 90 deg elbow causes jerky wipe advance and cable wear.`**
  - **`ptfe_lined_bicycle_brake_housing_recommended`:** `mu=0.06`, 90-deg Capstan `1.099x` (`91.0%` eff.), est. foot effort `17.3 N` -> **`RECOMMENDED_CANDIDATE: 91.0% transmission efficiency (~17.3 N gentle foot tap); verify over 1,000 presses in BTP-07.`**
- **Rear Dresser-Edge Retention C-Clamps (`18-38 mm` lip, `hardware_status: unmeasured`):** Gentle finger-tight `M8` thumbscrews (`~0.45 N·m` -> `256 N/clamp`) exert `1.07 MPa` on the Shore 30A silicone pad (strictly below `3.0 MPa` hardwood/veneer marring threshold), adding an estimated `+256 N` friction + positive edge-stop beyond the unclamped `130.1 N` silicone-foot slide threshold.

### 5b. Fastener Joint Schedule & Analytical Margins (`hardware_status: unmeasured`)

| Joint ID | Location | Fastener Callout | Qty | Governing Load (N) | Per-Bolt Load (N) | Analytical Proof SF | Rec. Torque (N·m) | Hardware Status |
|---|---|---|---:|---:|---:|---:|---:|---|
| **FJ-01** | Baltic birch enclosure walls to base plinth & changing deck | M5x20 ISO 4762 SHCS (A2-70 SS) into M5 flanged brass wood inserts + glue/dowels | 24 | 556.6 | 46.4 | 137.8x | 2.8 | `unmeasured` |
| **FJ-02** | Twin rear steel dresser-edge retention C-clamp brackets (2x) | 4x M5x20 A2-70 SHCS + fender washers into plinth + 2x M8 nylon-tip hand thumbscrews | 6 | 250.0 | 62.5 | 102.2x | 3.5 | `unmeasured` |
| **FJ-03** | Under-deck 6061-T6 wrap-cradle stiffener bar & drop-chute hanger brackets | M5x16 A2-70 SS SHCS + M5 nyloc nuts / threaded inserts | 12 | 222.6 | 37.1 | 172.2x | 3.5 | `unmeasured` |
| **FJ-04** | Foot-end wipe-web cassette aluminum side tray & Bowden bulkhead ferrules | M5x20 A2-70 SS SHCS + M5 washers (into right birch end wall & deck) | 8 | 60.0 | 15.0 | 426.0x | 3.2 | `unmeasured` |
| **FJ-05** | Foot-treadle steel hinge clevises to baseplate & 8 mm hinge pin clips | 4x M5x16 A2-70 SS SHCS + 2x 8 mm DIN 6799 stainless E-clips | 6 | 150.0 | 37.5 | 170.4x | 4.2 | `unmeasured` |

## 6. Purely Mechanical Zero-Electronics Power-Flow & Interlock Diagram

With **zero electrical power, zero motors, zero heaters, and zero UV**, every motion is directly human- or spring-powered behind hard passive mechanical caps and physical interlocks:

```mermaid
flowchart LR
    HAND["Caregiver / Parallel-Jaw Hand"] --> GRIP["22 mm High-Contrast Release Handles"]
    GRIP --> TORS["Calibrated SS302 Torsion Springs (<= 8.5 N nom / <= 12 N cap)"]
    TORS --> WINGS["Compliant Silicone Diaper Wrap-Wings (Passive Return)"]
    FOOT["Caregiver Foot (~17 N tap)"] --> PEDAL["16 deg Hinged Foot Treadle"]
    PEDAL --> BOWDEN["PTFE-Lined Bowden Conduit (90 deg Elbow, 91% eff.)"]
    BOWDEN --> RATCHET["14-Tooth One-Way POM Ratchet (Zero Back-Feed)"]
    RATCHET --> WIPE["Clean Wipe Supply -> Compliant Roller -> Sealed Take-Up Spool"]
    AP["Open Rounded-Stadium Perineal Aperture"] --> CHUTE["Baffled Drop Chute + Hinged Odor Flap + Twist-Seal Ring"]
    CHUTE --> DRAWER["Slide-Out Sealed Waste Drawer"]
    CAM["Physical Steel Cam Interlock Bolt"] -.->|Blocks Pull While Latched| DRAWER
    CLAMPS["4x Silicone Feet + 2x Rear Dresser C-Clamps (18-38 mm)"] --> DRESSER["Home Nursery Dresser Top (No Wall Drilling)"]
```

## 7. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

All procedures below require inert test mannequins/load-cells only (zero human or infant subjects) and remain **`hardware_status: "unmeasured"`** (`bench_measurements: []`) until physical bench instrumentation is recorded and reviewed by the owner.

| Test ID | Procedure Title | Protective Function | Apparatus | Acceptance Criteria | Hardware Status |
|---|---|---|---|---|---|
| **BTP-01** | Calibrated <= 8.5 N Wrap-Wing Torsion Spring Force Ceiling & Finger-Clearance Pinch Audit | `pinch_force_limit` | Calibrated 0-50 N digital force gauge + Shore 30A silicone compliance puck + 10 mm articulated finger probe mounted on cradle saddle (no human or animal subjects). | Peak wrap-wing closing force <= 8.5 N nominal (<= 12.0 N hard ceiling across 500 cycles); zero rigid hinge pinch points > 10 N. | `unmeasured` |
| **BTP-02** | Passive Mechanical Spring-Return Release & Zero-Snap-Back Audit | `power_loss_retraction` | High-speed camera / rotary encoder + 0-50 N impact force transducer on wing home stops and foot treadle. | 100% passive return to neutral rest in <= 0.40 s; zero mid-stroke hang-up; zero upward rebound impulse > 12 N. | `unmeasured` |
| **BTP-03** | Zero-Electronics / Zero-Motor Architecture & Caregiver Instant-Release Confirmation | `e_stop_latency` | Physical BOM inspection checklist & stopwatch/encoder release-stop check. | Confirmed 0 W / zero electrical actuators present; passive motion ceases immediately upon release. | `unmeasured` |
| **BTP-04** | Zero-Heater & Zero-Pressurized-Fluid Subsystem Confirmation | `scald_pressure_cutoff` | Physical BOM & wipe-cassette inspection checklist. | Confirmed zero thermal or pressurized-fluid hazards present; any future warm-mist add-on requires separate scald/pressure qualification. | `unmeasured` |
| **BTP-05** | UV-C Emitter Non-Applicability Confirmation | `uv_shutter_interlock` | Physical BOM inspection checklist. | Confirmed zero UV emitters present. | `unmeasured` |
| **BTP-06** | Washdown Bio-Soil Containment, Odor-Flap Interlock, Ratchet Anti-Backfeed & Sealed-Birch Moisture Audit | `sanitization_barrier` | Food-safe colored viscous simulant, UV-fluorescent tracer dye, household sink wash cycle, and pin-type wood moisture meter. | Zero tracer seepage onto birch substrate or clean wipe supply; zero soiled-web back-feed across 14-tooth ratchet; 100% tool-free cassette and waste drawer removal; birch moisture delta <= 2%. | `unmeasured` |
| **BTP-07** | Static Birch Deck Proof Load (2.5x) & 1,000-Cycle PTFE Bowden Foot-Treadle Endurance | Structural / Stability | Calibrated deadweights (557 N = 2.5x working load), 0.01 mm dial indicator, 0-100 N foot-pedal load cell, and 1,000-cycle counter. | Deck permanent set <= 0.15 mm; working-load deflection <= 1.0 mm; pedal effort <= 25 N; fresh wipe advance >= 35 mm/press with zero cable fraying. | `unmeasured` |
| **BTP-08** | Dresser-Top Stability, C-Clamp Retention Pull & Parallel-Jaw Fixture Ergonomics Audit | Structural / Stability | Residential wood dresser test top (18-38 mm lip), 0-500 N push-pull force gauge, digital inclinometer, 12.5 kg inert toddler mannequin, and 22 mm parallel-jaw gripper gauge. | Unclamped lean tilt < 3.0 deg; clamped dresser retention resists 250 N with < 2 mm slip and zero veneer denting; 100% unobstructed 22 mm grip clearance. | `unmeasured` |

## 8. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M14 (or all) bench-prototype engineering packs:
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m14 --check

# Build full M14 exploded drawings + STEP/DXF/STL/CSV fabrication pack locally under builds/m14_bench_pack/:
uv run --extra cad --extra geom python scripts/build_m14_bench_pack.py
```
