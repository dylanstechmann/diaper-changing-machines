# M06 Portable Carry-On TravelSuitcase — Bench-Prototype Engineering Package

> **Hobby / Learning AI-Assisted Concept Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical calculations, CadQuery B-Rep CAD, and floating-base MuJoCo 4.1.0 simulations pending owner review. All physical protective functions, outrigger detent pins, 12 V LiFePO4 BMS cutoffs, fastener joints, and bench tests below remain **strictly `unmeasured`** (`bench_measurements: []`).

## 1. Reconciled M06 Carry-On & Deployed Baseline

| Metric | Value | Source |
| --- | ---: | --- |
| Home-Fit Tier & Track | `Tier A` / `automated_home` | `machines/home-fit-summary.json` |
| Reconciled CAD Parts (`standard_tabbed`) | `75` (`14` fab, `11` printable, `35` COTS, `15` soft) | `machines/m06/sub-bom.json` |
| Printable STL Export Count | `11` (PrusaSlicer manifold-checked) | `machines/m06/profile.json` |
| Estimated Dry Mass (One-Hand Carryable `<= 15 kg`) | `12.436 kg` (`single_person_carryable: true`) | `machines/m06/profile.json` |
| Overhead Moving Arm Mass (`assist_arm`) | `0.433 kg` (`<= 0.75 kg` home cap) | `machines/m06/profile.json` |
| Stowed IATA Carry-On Envelope (`<= 560 x 360 x 230 mm`) | `555.4 x 359.4 x 217.4 mm` (`doorway_pass: true`) | `machines/m06/profile.json` |
| Deployed Footprint (Splayed Legs + Outriggers + Wings) | `793.7 x 784.4 x 1126.6 mm` | `machines/m06/profile.json` |
| MuJoCo Floating-Base Stability (`toddler_p95`) | Tip `128.91 N` (`0.039 deg` @ 100 N bump), Smooth Slide `94.92 N`, Edge Lean `0.014 deg` | `machines/home-fit-summary.json` |
| Multi-Layer CNC/Laser DXF Profiles | `16` R2010 DXFs (`OUTER_PROFILE`, `INNER_CUTOUTS`, `HOLES`) | `builds/m06_bench_pack/dxf/` |

## 2. Six-Subassembly Exploded Grouping (`G1`–`G6`)

Generated in the deployed working stance (`-14 deg` splayed legs + extended `255 mm` Y-outriggers + `95 deg` lid + `155 mm` extended head/foot wings + elevated corner arm) via `uv run --extra cad --extra geom python scripts/build_m06_bench_pack.py` (`builds/m06_bench_pack/drawings/`).

| Group | Subassembly | Explode Offset (mm) | Engineering Scope |
| --- | --- | --- | --- |
| `G1` | IATA Carry-On Hard-Shell Lower Base, Carry Handle, Latches & Luggage Wheels | `(+0, +0, +0)` | 538x342x112 mm slotted PETG carry-on lower shell, flush front carry handle, twin snap latches, retractable right-end luggage pull handle, and recessed left-end rolling caster wheels. |
| `G2` | Four -14 deg Splayed Telescoping Legs, Pivots, Twist-Locks & Diagonal Struts | `(+0, +0, -180)` | Under-chassis 6061-T6 pivot pads & trunnions, four 2-stage telescoping aluminum legs splayed -14 deg along +-X, POM twist-lock collars, Shore-30A floor feet, and steel diagonal locking struts. |
| `G3` | Four Fold-Out 2-Stage Telescoping +-Y Stabilizer Outriggers | `(+0, +0, -320)` | Four lower-leg 6061-T6 pivot clevises, 2-stage telescoping stabilizer sleeves & inner rods, and wide Shore-30A floor feet extending to 784 mm Y-span (fanned +-110 mm Y in exploded view). |
| `G4` | Center Washdown Pad, Hollow Floor Riser & Dual Slotted Bed Extension Wings | `(+0, -140, +120)` | Closed-cell PU center changing pad, hollow flanged aluminum floor riser seated between retracted wings, and twin pocketed 6061-T6 head/foot bed wings sliding through shell slots (fanned +-110 mm X). |
| `G5` | Rear Barrel Hinge, 95-deg Clamshell Lid, Twin Locking Stays & Organizer | `(+0, +260, +160)` | Full-width 8.8 mm stainless rear barrel hinge rod, 95-deg clamshell upper PETG lid, twin 304 SS mechanical locking stays, latch keepers, and removable dual-mode interior organizer panel. |
| `G6` | Corner Turret, Mast & 2-Link Fold-Out Wipe Arm | `(+360, +0, +200)` | 6061-T6 corner turret housing, vertical elevation mast with passive upward spring return, CNC dogbone Links 1 & 2, 8 mm steel elbow pin, and compact downward-facing silicone wipe-web roller pod. |

## 3. Critical 1D Worst-Case (WC) & RSS Tolerance Stack-Ups (`TS-01`–`TS-06`)

| ID | Stack-Up Feature | Nominal (mm) | WC Range (mm) | RSS 3-sigma (mm) | Target Bounds | Status | Design Mitigation |
| --- | --- | ---: | --- | --- | --- | --- | --- |
| `TS-01` | Stowed IATA Carry-On Width Envelope (vs. 360.0 mm Airline Sizer Ceiling) | `359.400` | `[358.150, 360.650]` | `[358.598, 360.202]` | `[345.00, 360.00]` | `requires_adjustment_feature` | CRITICAL PROTOTYPE TOLERANCE CATCH: Nominal stowed width is 359.40 mm (only 0.60 mm under 360.0 mm IATA limit), so WC max hits 360.65 mm! Recess the front carry handle 2.5 mm into the PETG front wall (or trim shell_width_mm from 342 mm to 339 mm) on physical prototype tooling to secure >= 1.85 mm WC IATA sizer clearance. |
| `TS-02` | Main Telescoping Leg Inner Shaft (14.4 mm OD) Inside Upper Outer Tube (15.6 mm ID) Radial Clearance | `0.600` | `[0.450, 0.750]` | `[0.504, 0.696]` | `[0.20, 0.85]` | `pass` | 0.600 mm nominal radial clearance (0.45..0.75 mm WC) accepts a 0.45 mm wall split POM/PTFE anti-rattle guide sleeve paired with the POM twist-lock collar and stainless spring-pin detent. |
| `TS-03` | Fold-Out Y-Stabilizer Outrigger Inner Rod (8.0 mm OD) Inside Outer Sleeve (8.8 mm ID) Radial Clearance | `0.400` | `[0.290, 0.510]` | `[0.319, 0.481]` | `[0.15, 0.65]` | `pass` | 0.400 mm nominal radial clearance (0.29..0.51 mm WC) allows smooth tool-free telescoping with a 0.25 mm Delrin wiper ring and positive spring-button stop pin at full 255 mm reach. |
| `TS-04` | Stowed Outrigger Silicone Foot to Folded Main Leg Tube Clearance (Inside IATA Shadow) | `2.400` | `[1.950, 2.850]` | `[2.131, 2.669]` | `[1.50, 4.50]` | `pass` | 2.40 mm nominal stowed gap (1.95..2.85 mm WC) prevents elastomer binding during leg fold while keeping all 4 stowed outriggers 100% inside the 560 x 360 x 230 mm carry-on shadow. |
| `TS-05` | Dual Telescoping Bed Wings (18 mm) Single-Side Vertical Clearance in Lower Shell Pass-Through Slots | `3.000` | `[2.100, 3.900]` | `[2.448, 3.552]` | `[1.00, 5.00]` | `pass` | 3.00 mm nominal top/bottom clearance (2.10..3.90 mm WC) prevents shell scraping during 155 mm wing deployment; add snap-in silicone brush seals at both slot mouths. |
| `TS-06` | Fold-Out Corner 2-Link Wipe Arm Vertical Margin Above toddler_p95 Head Keep-Out Ceiling | `18.300` | `[15.300, 21.300]` | `[16.683, 19.917]` | `[12.00, +inf]` | `pass` | 18.30 mm nominal (15.30 mm WC min) reserve above the toddler_p95 head keep-out sphere during sweep; physical upper mast hard-stop switch enforces rise-before-swing interlock. |

## 4. Splayed-Leg + Fold-Out Y-Outrigger Stability & Structural Screening (Analytical — Unmeasured)

### 4.1 Stance Architecture & Outrigger Sleeve Material Screening
- **Deployed foot stance:** `793.7 x 784.4 mm` (`-14 deg` X-splay + `255 mm` Y-outriggers).
- **Uneven-floor governing single-outrigger peak load (at `128.9 N` tip):** `82.6 N` vertical -> `18.83 N·m` moment at clevis -> `134.8 MPa` bending stress in `Ø12.4 x 1.8 mm` sleeve.
- **Clevis `Ø5.0 mm` 304 SS double-shear pivot pin:** `34.2 MPa` shear stress (analytical `SF = 4.23`); diagonal steel leg struts Euler buckling = `5308.2 N` per strut.

| Stance / Material Candidate | Key Metric | Analytical Verdict |
| --- | --- | --- |
| `vertical_0deg_legs_no_outriggers_rejected` | tip `46.9 N`, bump `18.983 deg` | REJECTED — Wave 7 vertical stance tipped at 46.9 N (18.98 deg bump tilt), failing the >= 100 N residential nursery stability gate |
| `petg_plastic_outrigger_arms_rejected` | `SF = 0.37` (`Sy = 50 MPa`) | REJECTED — FDM PETG/ABS outrigger tubes yield immediately under uneven-floor 129 N tip reaction (SF = 0.37 < 1.0) |
| `splayed_14deg_6061_t6_outriggers_recommended` | tip `128.9 N`, bump `0.039 deg` | RECOMMENDED — -14 deg X-splay + 255 mm 6061-T6 fold-out Y-outriggers raise MuJoCo tip resistance to 128.9 N (0.039 deg at 100 N bump, 12.44 kg <= 15 kg one-hand carry); sleeve SF = 2.05 at full tip (upgrade to 7075-T6 or 14 mm OD tube for >= 2.5x proof reserve during BTP-08). |

### 4.2 Dual Cantilevered Bed-Wing Extension (`155 mm` Stroke / `55 mm` Overlap)
- **In-shell rail overlap:** `55.0 mm` (`2.55x` front-rail reaction amplification!).
- **Working / 2.5x Proof Load:** `84.2 N` / `210.4 N` -> `107.1 N/rail` working (`267.7 N/rail` proof).
- **Pocketed 6061-T6 Wing Plate:** Proof bending stress `6.62 MPa` (`SF = 41.7`), elastic tip sag `0.0103 mm`.
- **Mandatory Detent Note:** At 155 mm extension only 55 mm stays inside the carry-on shell, creating a 2.55x reaction couple (107.1 N/rail working, 267.7 N/rail proof). Steel-backed aluminum guide tracks (>= 250 N/pair) and positive spring-pin detent locks are mandatory on both head and foot wings.

### 4.3 FAA `< 100 Wh` Travel Battery Screening & Passive Arm Retraction
- **Mandatory 12 V protections (unmeasured):** 5 A automotive blade fuse inline at battery positive terminal; 4S BMS with over-current, under-voltage, cell-balance, and 45 C NTC thermal cutoff; Tool-free removable battery cartridge for airline security inspection & USB-C/12 V external charging; IP54 gasketed rear aluminum sub-enclosure isolating battery bay from changing pad.

| Power / Chemistry Candidate | Nominal Rating | Safe for Travel Nursery Shell? | Analytical Verdict |
| --- | --- | --- | --- |
| `3S_LiPo_pouch_unshielded_rejected` | `11.1 V / 33.3 Wh` | `False` | REJECTED — unshielded soft-pouch LiPo risks swelling, baggage crush damage, and thermal runaway inside a travel changing case |
| `4S1P_18650_LiFePO4_recommended` | `12.8 V / 20.5 Wh` | `True` | RECOMMENDED — cylindrical steel-can LiFePO4 (20.5 Wh << 100 Wh FAA carry-on cap, ~40 analytical cycles, unmeasured) |
| `12V_5A_isolated_wall_adapter_primary_or_failover` | `12.0 V / 5.0 A` | `True` | RECOMMENDED — IEC 62368-1 Class II travel adapter powers stationary hotel/home changing with zero onboard cell heat |

- **Corner 2-Link Assist Arm (`0.433 kg`, `4.25 N`):** `12.0 N` upward constant-force spring yields `+7.75 N` net passive upward retraction away from the occupant.
- **Twin `Ø6.0 mm` Clamshell Lid Stays (`L = 148 mm`):** Euler buckling = `5733.0 N/stay` (`SF = 65.1` vs. accidental 80 N lid bump).

| Arm Elevation Drive Candidate | `tan(lambda)` vs. `mu` | Backdrivable? | Analytical Verdict |
| --- | --- | --- | --- |
| `TR8x2_single_start` | `0.0909` vs `0.15` | `False` | REJECTED — self-locking (tan_lambda < mu); blocks passive upward spring retraction on 12 V power cut |
| `TR8x8_4start_pom_nut` | `0.3638` vs `0.15` | `True` | ACCEPTABLE — backdrivable under 12 N upward spring with low-friction POM nut |
| `rack_and_pinion_or_SFU1204_recommended` | `0.1061` vs `0.03` | `True` | RECOMMENDED — ~90% backdrive efficiency guarantees instant passive upward mast retraction away from occupant |

### 4.4 ISO A2-70 Fastener Joint Load Schedule (Analytical — Unmeasured)

| Joint | Location | Fastener | Qty | Governing Load (N) | Per-Bolt Working (N) | Analytical SF | Rec. Torque (N·m) | Status |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `FJ-01` | 4x Under-chassis leg pivot pads & trunnions to lower PETG shell (with Al backing plates) | M4x16 ISO 7380 A2-70 + 6061 internal spreader plate + nyloc nuts | `16` | `611.6` | `15.3` | `51.7` | `1.8` | `unmeasured` |
| `FJ-02` | 4x Fold-out Y-stabilizer outrigger clevises & stainless spring-pin detent locks | M5x18 304 SS clevis pivot pins + Ø5 mm spring detent lock buttons | `16` | `1344.8` | `82.6` | `4.2` | `3.2` | `unmeasured` |
| `FJ-03` | Dual head/foot bed-wing guide tracks & center pad riser flange to lower shell | M4x14 ISO 7380 A2-70 + internal aluminum reinforcement strips + nylocs | `12` | `535.5` | `35.7` | `29.5` | `1.8` | `unmeasured` |
| `FJ-04` | Rear clamshell barrel hinge mounts & twin locking lid stay brackets | M4x12 ISO 7380 A2-70 + stainless washer plates | `12` | `200.0` | `18.3` | `118.5` | `1.8` | `unmeasured` |
| `FJ-05` | Front carry handle, snap latches, luggage caster wheels & corner turret mount | M4x14 ISO 4762 A2-70 + fender washers | `14` | `305.0` | `30.5` | `51.8` | `1.8` | `unmeasured` |

## 5. Multi-Layer R2010 CNC/Laser DXF Plate Catalog (`16` Profiles)

| DXF File | Material | Thickness (mm) | Recommended Process |
| --- | --- | ---: | --- |
| `m06_bed_wing_head.dxf` | `aluminum_6061` | `18.0` | 3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 slide holes) |
| `m06_bed_wing_foot.dxf` | `aluminum_6061` | `18.0` | 3-axis CNC mill (4 weight-relief pockets on INNER_CUTOUTS + 4 slide holes) |
| `m06_center_pad_riser_blank.dxf` | `aluminum_6061` | `3.0` | Laser / waterjet sheet + brake (inner flange cutout + 4 base bolt holes) |
| `m06_lid_organizer_panel.dxf` | `petg` | `8.0` | CNC router / laser-cut PETG sheet (6 perimeter holes) |
| `m06_lid_locking_stay_left.dxf` | `steel` | `4.0` | Laser-cut 304 SS mechanical stay blank (2x 5.2 mm pivot bores) |
| `m06_lid_locking_stay_right.dxf` | `steel` | `4.0` | Laser-cut 304 SS mechanical stay blank (2x 5.2 mm pivot bores) |
| `m06_leg_pivot_pad_left_front.dxf` | `aluminum_6061` | `5.6` | Waterjet / CNC mounting boss (2x 4.5 mm M4 bores) |
| `m06_leg_pivot_pad_left_rear.dxf` | `aluminum_6061` | `5.6` | Waterjet / CNC mounting boss (2x 4.5 mm M4 bores) |
| `m06_leg_pivot_pad_right_front.dxf` | `aluminum_6061` | `5.6` | Waterjet / CNC mounting boss (2x 4.5 mm M4 bores) |
| `m06_leg_pivot_pad_right_rear.dxf` | `aluminum_6061` | `5.6` | Waterjet / CNC mounting boss (2x 4.5 mm M4 bores) |
| `m06_leg_outrigger_clevis_left_front.dxf` | `aluminum_6061` | `6.0` | CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore) |
| `m06_leg_outrigger_clevis_left_rear.dxf` | `aluminum_6061` | `6.0` | CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore) |
| `m06_leg_outrigger_clevis_right_front.dxf` | `aluminum_6061` | `6.0` | CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore) |
| `m06_leg_outrigger_clevis_right_rear.dxf` | `aluminum_6061` | `6.0` | CNC mill outrigger clevis arm (M4 clamp + 5.2 mm hinge bore) |
| `m06_assist_arm_link1.dxf` | `aluminum_6061` | `9.0` | Waterjet / CNC mill (155 mm dogbone link 1 + 16.8/8.5 mm bores) |
| `m06_assist_arm_link2.dxf` | `aluminum_6061` | `8.0` | Waterjet / CNC mill (145 mm dogbone link 2 + 8.5/6.5 mm bores) |

## 6. Unmeasured Hardware Bench-Test Qualification Protocol (`BTP-01`–`BTP-08`)

Every physical qualification step below remains **`unmeasured`** (`bench_measurements: []`) until executed on an instrumented bench prototype with inert nonliving mannequins.

| Test ID | Protective Function | Title | Hardware Status | Acceptance Criteria (Target — Unmeasured) |
| --- | --- | --- | --- | --- |
| `BTP-01` | `pinch_force_limit` | Corner Fold-Out 2-Link Wipe Arm Stall-Force & Pinch Limit Characterization | `unmeasured` | Peak transient contact <= 15 N and sustained contact <= 10 N across all arm joints; zero pinch shear gaps at corner turret. |
| `BTP-02` | `power_loss_retraction` | 12 V Power-Loss Passive Upward Mast Retraction & Mechanical Leg/Lid-Stay Lock Verification | `unmeasured` | Arm retracts passively upward away from mannequin within <= 0.6 s on power cut (zero downward drift); lid stays and leg struts remain positively locked. |
| `BTP-03` | `e_stop_latency` | Hardware E-Stop & Clamshell Lid-Stay Interlock Cutoff Latency | `unmeasured` | Hardware cutoff latency <= 50 ms from E-stop or lid-interlock actuation, independent of microcontroller firmware. |
| `BTP-04` | `scald_pressure_cutoff` | Non-Pressurized Wipe Cartridge Confirmation & 4S LiFePO4 Thermal Cutoff Audit | `unmeasured` | Zero scald/pressurized-spray path present; exterior shell temperature remains <= 40 C and BMS trips cleanly at 45 C NTC setpoint. |
| `BTP-05` | `uv_shutter_interlock` | UV-C Emitter Non-Applicability Confirmation | `unmeasured` | Confirmed zero UV-C emitters installed. |
| `BTP-06` | `sanitization_barrier` | Travel Hard-Shell Cleanability, Wing-Slot Brush Seal & Wipe Cartridge Isolation Audit | `unmeasured` | Zero tracer ingress into battery bay or corner turret motor; compact wipe cartridge detaches tool-free for washdown. |
| `BTP-07` | `structural_carryon_bench` | FAA <100 Wh LiFePO4 BMS/Fuse Short-Circuit & Outrigger Clevis Detent Pin Shear Test | `unmeasured` | BMS trips cleanly on overload with <= 10 C housing rise; outrigger assembly holds 210 N static proof with <= 0.25 mm permanent set and zero detent pop-out. |
| `BTP-08` | `structural_carryon_bench` | Deployed Splayed-Leg >= 100 N Lateral Bump Stability, IATA Sizer Check & Dual Bed-Wing 2.5x Proof Load | `unmeasured` | Clean IATA sizer drop-in; deployed 100 N bump tilt < 3.0 deg in all 4 directions without foot lift; bed wings show <= 1.0 mm working sag, <= 0.15 mm permanent set, and detent pins resist >= 100 N axial push-in. |

## 7. Reproduction Commands

```bash
# Regenerate & verify M06 bench-prototype JSON + Markdown dossier (stock python3)
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m06 --generate
PYTHONPATH=src python3 -m diaper_machines.bench_pack --machine m06 --check

# Build fail-closed M06 drawings, 7 STEPs, 16 multi-layer DXFs, 11 PrusaSlicer-verified STLs & CSV schedules
uv run --extra cad --extra geom python scripts/build_m06_bench_pack.py
```
