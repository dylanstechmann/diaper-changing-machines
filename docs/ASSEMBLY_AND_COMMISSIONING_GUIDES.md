# Step-by-Step Prototype Assembly & Dry-Commissioning Guides (`10/10` Residential + `BTP-RIG`)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. Every build sequence, torque callout, shimming tolerance check, and dry-commissioning gate below is a **conceptual pre-fabrication guide pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: "unmeasured"`, `bench_measurements: []`). All commissioning tests require inert mannequins and calibrated load cells only — never live subjects.

## 1. Portfolio Assembly Order Overview

- **Residential Guides Reconciled:** `10/10` (`6` ordered steps each, `954` total B-Rep parts, 100% `FJ-01..05` fastener, `TS-01..06` stack-up, and `BTP-01..08` gate coverage)
- **Universal `BTP-RIG` Sequence:** `6` modular steps (`R1` -> `R6`, `76` solids)

| Machine | Tier | Physical Build Order (`Step 1` -> `Step 6`) | Total Parts | Est. Mass (kg) | Hardware Status |
|---|---|---|---:|---:|---|
| **M11** | Tier A | `G1 -> G4 -> G5 -> G2 -> G3 -> G6` | `151` | `65.93` | `unmeasured` |
| **M12** | Tier A | `G1 -> G3 -> G5 -> G2 -> G4 -> G6` | `92` | `49.65` | `unmeasured` |
| **M14** | Tier A | `G1 -> G4 -> G5 -> G2 -> G3 -> G6` | `85` | `19.72` | `unmeasured` |
| **M05** | Tier A | `G1 -> G2 -> G3 -> G4 -> G5 -> G6` | `69` | `44.43` | `unmeasured` |
| **M02** | Tier A | `G1 -> G3 -> G4 -> G2 -> G5 -> G6` | `45` | `21.66` | `unmeasured` |
| **M08** | Tier A | `G1 -> G4 -> G2 -> G3 -> G6 -> G5` | `104` | `41.17` | `unmeasured` |
| **M06** | Tier A | `G1 -> G2 -> G3 -> G5 -> G4 -> G6` | `75` | `12.44` | `unmeasured` |
| **M13** | Tier B | `G1 -> G4 -> G5 -> G2 -> G3 -> G6` | `102` | `59.92` | `unmeasured` |
| **M01** | Tier B | `G1 -> G3 -> G2 -> G4 -> G5 -> G6` | `130` | `68.81` | `unmeasured` |
| **M03** | Tier B | `G1 -> G3 -> G2 -> G4 -> G5 -> G6` | `101` | `57.32` | `unmeasured` |
| **BTP-RIG** | Universal Rig | `R1 -> R2 -> R3 -> R4 -> R5 -> R6` | `76` | `41.05` | `unmeasured` |

## 2. Detailed 6-Step Build & Commissioning Schedules

### M11 — M11 Seamless Contoured Cradle + Under-Bed Lift-Shuttle (`G1 -> G4 -> G5 -> G2 -> G3 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Chassis Frame, Nursery Cladding, Anti-Tip Brackets & Tilt Wheels | `+34` (`34`) | `24.99` | FJ-01 (56x @ 6.5 N·m), FJ-02 (6x @ 6.5 N·m), FJ-05 (6x @ 6.5 N·m) | `TS-06` | `BTP-07, BTP-08` |
| `2` | **G4** | Twin Synchronized Under-Aperture Force-Limited Elevator | `+25` (`59`) | `32.77` | FJ-04 (8x @ 2.0 N·m) | `TS-04` | `BTP-01, BTP-02, BTP-03` |
| `3` | **G5** | Under-Deck Dual-Rail Linear Shuttle & NEMA-23 Belt Drive | `+28` (`87`) | `43.70` | FJ-03 (24x @ 4.2 N·m) | `TS-01, TS-02, TS-03` | `BTP-03` |
| `4` | **G2** | Seamless Contoured Changing Bed & Cam Thigh-Tilt Bolster | `+13` (`100`) | `55.80` | FJ-01 (56x @ 6.5 N·m) | `TS-04` | `BTP-06, BTP-07` |
| `5` | **G3** | Lower-Bay Supply Magazine & Removable Sealed Waste Pail | `+7` (`107`) | `59.56` | FJ-01 (56x @ 6.5 N·m) | `TS-06` | `BTP-05, BTP-06` |
| `6` | **G6** | Three Quick-Release Washdown Cassettes (A: Peel, B: Wash-Wipe-Dry, C: Apply) | `+44` (`151`) | `65.93` | FJ-04 (8x @ 2.0 N·m) | `TS-05` | `BTP-04, BTP-06` |

### M12 — M12 Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel Frame (`G1 -> G3 -> G5 -> G2 -> G4 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Pedestal Frame, Subdecks, Anti-Tip & Tilt Wheels | `+24` (`24`) | `24.75` | FJ-01 (44x @ 6.5 N·m), FJ-02 (6x @ 6.5 N·m), FJ-05 (6x @ 6.5 N·m) | `TS-01` | `BTP-07, BTP-08` |
| `2` | **G3** | Blower, <5 kPa Relief Valve & Silicone Bladders | `+8` (`32`) | `28.83` | FJ-03 (24x @ 4.0 N·m) | `TS-02` | `BTP-02, BTP-04` |
| `3` | **G5** | Base Motors, Hollow 12x8 Tubes & 5-Bar Linkage | `+20` (`52`) | `34.41` | FJ-03 (24x @ 4.0 N·m) | `TS-03, TS-04` | `BTP-03` |
| `4` | **G2** | Contoured Changing Bed & Containment Bolsters | `+8` (`60`) | `44.49` | FJ-01 (44x @ 6.5 N·m) | `TS-05` | `BTP-06, BTP-07` |
| `5` | **G4** | Dual-Mode Diaper Magazine & Sealed Waste Pail | `+19` (`79`) | `49.51` | FJ-01 (44x @ 6.5 N·m) | `TS-06` | `BTP-05, BTP-06` |
| `6` | **G6** | Upward Retract, 8 N Breakaway & 73 g Head | `+13` (`92`) | `49.65` | FJ-04 (8x @ 3.5 N·m) | `TS-04` | `BTP-01, BTP-02` |

### M14 — M14 Co-Designed Mechanical Assist Cassette Cradle (Zero-Electronics) (`G1 -> G4 -> G5 -> G2 -> G3 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Baltic Birch Box Chassis, Silicone Grip Feet & Rear Dresser C-Clamps | `+18` (`18`) | `9.25` | FJ-01 (24x @ 2.8 N·m), FJ-02 (6x @ 3.5 N·m) | `TS-01` | `BTP-03, BTP-07, BTP-08` |
| `2` | **G4** | Baffled Gravity Drop Chute, Tab-Peel Rockers & Twist-Seal Liner Ring | `+14` (`32`) | `10.81` | FJ-03 (12x @ 3.5 N·m) | `TS-02` | `BTP-05, BTP-06` |
| `3` | **G5** | Slide-Out Sealed Waste Drawer, Aluminum Guide Rails & Cam Interlock | `+6` (`38`) | `11.69` | FJ-03 (12x @ 3.5 N·m) | `TS-03` | `BTP-06` |
| `4` | **G2** | Ribbed Birch Changing Deck, Seamless PU Foam Bed & Side Bolsters | `+9` (`47`) | `15.95` | FJ-01 (24x @ 2.8 N·m) | `TS-04` | `BTP-06, BTP-07` |
| `5` | **G3** | Spring-Capped Wrap-Wing Diaper Cradle & Ergonomic / Parallel-Jaw Handles | `+12` (`59`) | `16.94` | FJ-04 (8x @ 3.2 N·m) | `TS-05` | `BTP-01, BTP-02` |
| `6` | **G6** | Foot-Treadle, Bowden Conduit & 14-Tooth Wipe Cassette | `+26` (`85`) | `19.72` | FJ-05 (6x @ 4.2 N·m) | `TS-06` | `BTP-04, BTP-06` |

### M05 — M05 Counterbalanced WallMount FoldAway + Stowable Assist Arm (`G1 -> G2 -> G3 -> G4 -> G5 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Wall Cabinet Backplate, Hollow Surround, French Cleats & Stow Latch | `+11` (`11`) | `30.68` | FJ-01 (6x @ 14.0 N·m), FJ-02 (24x @ 5.5 N·m) | `TS-01` | `BTP-07, BTP-08` |
| `2` | **G2** | Concealed Anti-Pinch Barrel Hinge, Wall Pillows & Knuckles | `+6` (`17`) | `32.78` | FJ-03 (12x @ 6.5 N·m) | `TS-02` | `BTP-01, BTP-03` |
| `3` | **G3** | Counterbalanced Fold-Down Changing Table & Washdown Foam Bed | `+7` (`24`) | `40.67` | FJ-01 (6x @ 14.0 N·m) | `TS-03` | `BTP-06, BTP-07` |
| `4` | **G4** | Dual SciPy-Balanced Telescoping Gas Struts & Anchor Standoffs | `+12` (`36`) | `41.61` | FJ-03 (12x @ 6.5 N·m) | `TS-04` | `BTP-02, BTP-08` |
| `5` | **G5** | Upper-Left Slim Wall Diaper Dispenser Magazine | `+6` (`42`) | `42.59` | FJ-05 (14x @ 4.0 N·m) | `TS-05` | `BTP-04, BTP-05, BTP-06` |
| `6` | **G6** | Right-Rail Stowable SCARA Assist Arm & Wipe-Web Cassette | `+27` (`69`) | `44.43` | FJ-04 (12x @ 8.0 N·m) | `TS-06` | `BTP-01, BTP-02, BTP-03` |

### M02 — M02 Portable Clamshell ChangePod (3-Link Telescoping Track Arm) (`G1 -> G3 -> G4 -> G2 -> G5 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Lower Clamshell Base, Rubber Feet, Latches & Shielded 12V Battery Bay | `+9` (`9`) | `7.20` | FJ-01 (6x @ 1.8 N·m) | `TS-01` | `BTP-04, BTP-07, BTP-08` |
| `2` | **G3** | Exterior Rear Barrel Hinge Shaft, Knuckles & Twin Locking Lid Stays | `+6` (`15`) | `7.59` | FJ-02 (12x @ 1.8 N·m) | `TS-02` | `BTP-03` |
| `3` | **G4** | Hinged Mint-Teal Clamshell Canopy Lid & Dual-Mode Supply Liner | `+6` (`21`) | `15.64` | FJ-02 (12x @ 1.8 N·m) | `TS-03` | `BTP-05, BTP-08` |
| `4` | **G2** | Contoured Washdown Pad, Floor Pedestal & Telescoping Head Extension Leaf | `+7` (`28`) | `20.24` | FJ-01 (6x @ 1.8 N·m) | `TS-04` | `BTP-06, BTP-07` |
| `5` | **G5** | Rear Traverse Track Rail, NEMA-17 GT2 Drive & Elevation Mast | `+7` (`35`) | `21.35` | FJ-03 (10x @ 1.6 N·m), FJ-05 (8x @ 1.8 N·m) | `TS-05` | `BTP-02, BTP-03` |
| `6` | **G6** | 3-Link Telescoping Wipe-Web Arm & Compact Wrist Roller Cartridge | `+10` (`45`) | `21.66` | FJ-04 (8x @ 1.5 N·m) | `TS-06` | `BTP-01, BTP-06` |

### M08 — M08 100% Mechanical SemiAuto Budget Table (`G1 -> G4 -> G2 -> G3 -> G6 -> G5`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Birch Hardwood Table Frame, Aprons, Stretchers & Solid Deck | `+17` (`17`) | `18.72` | FJ-01 (16x @ 5.5 N·m), FJ-02 (8x @ 6.0 N·m) | `TS-01` | `BTP-03, BTP-07, BTP-08` |
| `2` | **G4** | Grashof 4-Bar Foot-Pedal Linkage, Clevis Pushrods & Soft Thigh Bolster | `+31` (`48`) | `24.32` | FJ-03 (12x @ 5.0 N·m) | `TS-02, TS-03` | `BTP-01, BTP-02` |
| `3` | **G2** | Bored Containment Rails, Flanged Conveyor Platen, Rollers & Belt | `+12` (`60`) | `35.13` | FJ-01 (16x @ 5.5 N·m) | `TS-04` | `BTP-06, BTP-07` |
| `4` | **G3** | 16-Tooth One-Way Conveyor Ratchet, Anti-Reverse Pawl & Hand Crank | `+6` (`66`) | `35.23` | FJ-04 (12x @ 5.5 N·m) | `TS-05` | `BTP-06` |
| `5` | **G6** | Under-Table Sealed Waste Pail, Peel Rockers & Cam Chute Interlock | `+17` (`83`) | `39.10` | FJ-05 (14x @ 4.5 N·m) | `TS-06` | `BTP-04, BTP-05, BTP-06` |
| `6` | **G5** | Tucked Rear Gravity Diaper Magazine & Tabletop Wipe-Web Cassette | `+21` (`104`) | `41.17` | FJ-05 (14x @ 4.5 N·m) | `TS-06` | `BTP-06` |

### M06 — M06 Portable Carry-On TravelSuitcase Changer (`G1 -> G2 -> G3 -> G5 -> G4 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | IATA Carry-On Hard-Shell Lower Base, Carry Handle, Latches & Luggage Wheels | `+9` (`9`) | `3.61` | FJ-01 (16x @ 1.8 N·m) | `TS-01` | `BTP-04, BTP-07` |
| `2` | **G2** | Four -14 deg Splayed Telescoping Legs, Pivots, Twist-Locks & Diagonal Struts | `+28` (`37`) | `4.31` | FJ-02 (16x @ 3.2 N·m) | `TS-02` | `BTP-07, BTP-08` |
| `3` | **G3** | Four Fold-Out 2-Stage Telescoping +-Y Stabilizer Outriggers | `+16` (`53`) | `4.53` | FJ-02 (16x @ 3.2 N·m) | `TS-03` | `BTP-08` |
| `4` | **G5** | Rear Barrel Hinge, 95-deg Clamshell Lid, Twin Locking Stays & Organizer | `+9` (`62`) | `9.11` | FJ-03 (12x @ 1.8 N·m) | `TS-04` | `BTP-03, BTP-05` |
| `5` | **G4** | Center Washdown Pad, Hollow Floor Riser & Dual Slotted Bed Extension Wings | `+4` (`66`) | `12.00` | FJ-01 (16x @ 1.8 N·m) | `TS-05` | `BTP-06, BTP-07` |
| `6` | **G6** | Corner Turret, Mast & 2-Link Fold-Out Wipe Arm | `+9` (`75`) | `12.44` | FJ-04 (12x @ 1.8 N·m), FJ-05 (14x @ 1.8 N·m) | `TS-06` | `BTP-01, BTP-02, BTP-03` |

### M13 — M13 Counterbalanced 2-DOF C-Arm Orbital Arc Changer (`G1 -> G4 -> G5 -> G2 -> G3 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Pedestal Frame, Subdecks, Anti-Tip & Doorway Tilt Wheels | `+24` (`24`) | `19.95` | FJ-01 (44x @ 6.5 N·m), FJ-02 (12x @ 15.0 N·m), FJ-05 (12x @ 6.5 N·m) | `TS-01` | `BTP-07, BTP-08` |
| `2` | **G4** | Compact Rear Orbital Pedestal, HTD Drive & Trunnion Rollers | `+24` (`48`) | `37.34` | FJ-02 (12x @ 15.0 N·m), FJ-03 (16x @ 12.0 N·m) | `TS-02` | `BTP-03, BTP-07` |
| `3` | **G5** | Curved 6061-T6 Orbital C-Arm Rail & Steel Counterweight | `+2` (`50`) | `43.46` | FJ-03 (16x @ 12.0 N·m) | `TS-03, TS-04` | `BTP-02` |
| `4` | **G2** | Seamless Contoured Changing Bed & Containment Bolsters | `+8` (`58`) | `53.35` | FJ-01 (44x @ 6.5 N·m) | `TS-05` | `BTP-06, BTP-07` |
| `5` | **G3** | Lower-Bay Diaper Magazine & Removable Sealed Waste Pail | `+19` (`77`) | `58.42` | FJ-01 (44x @ 6.5 N·m) | `TS-05` | `BTP-04, BTP-05, BTP-06` |
| `6` | **G6** | Radial Plunge Head, 12 N Breakaway & Wipe-Web Cassette | `+25` (`102`) | `59.92` | FJ-04 (4x @ 22.0 N·m) | `TS-06` | `BTP-01, BTP-02, BTP-03` |

### M01 — M01 Full Normalized 3-DOF Gantry Changer (`G1 -> G3 -> G2 -> G4 -> G5 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Cabinet Frame, Subdecks, Base CoreXY Drives, Anti-Tip & Tilt Wheels | `+30` (`30`) | `37.06` | FJ-01 (48x @ 6.5 N·m), FJ-02 (12x @ 5.0 N·m), FJ-05 (12x @ 6.5 N·m) | `TS-01` | `BTP-07, BTP-08` |
| `2` | **G3** | Left Diaper Magazine & Right Sealed Twist-Bagger Waste Chute | `+24` (`54`) | `45.80` | FJ-01 (48x @ 6.5 N·m) | `TS-04` | `BTP-05, BTP-06` |
| `3` | **G2** | Seamless Contoured Changing Bed & Containment Bolsters | `+8` (`62`) | `55.69` | FJ-01 (48x @ 6.5 N·m) | `TS-06` | `BTP-06, BTP-07` |
| `4` | **G4** | Overhead Gantry Uprights, Y-Rails, Corner Idlers & Console | `+23` (`85`) | `61.16` | FJ-03 (16x @ 6.5 N·m) | `TS-02, TS-03` | `BTP-03` |
| `5` | **G5** | Moving X-Y Bridge, Carriage, Spring-Retract Z-Mast & Bellows | `+17` (`102`) | `66.69` | FJ-03 (16x @ 6.5 N·m) | `TS-02, TS-03, TS-05` | `BTP-02, BTP-03` |
| `6` | **G6** | 12 N Breakaway Collar, Wipe-Web Cassette, Mist/Air Manifold & Gripper | `+28` (`130`) | `68.81` | FJ-04 (12x @ 4.2 N·m) | `TS-05, TS-06` | `BTP-01, BTP-04, BTP-06` |

### M03 — M03 RoboNanny Dual 5-DOF Bench Changer + Magnetic Tool Dock (`G1 -> G3 -> G2 -> G4 -> G5 -> G6`)

| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |
|---:|---|---|---:|---:|---|---|---|
| `1` | **G1** | Bench Cabinet, Countertop, Washdown Drip Tray, Anti-Tip & Tilt Wheels | `+28` (`28`) | `28.25` | FJ-01 (44x @ 6.5 N·m), FJ-02 (16x @ 6.5 N·m), FJ-05 (12x @ 6.5 N·m) | `TS-01, TS-06` | `BTP-06, BTP-07, BTP-08` |
| `2` | **G3** | Under-Bench Diaper Magazine & Sealed Twist-Bagger Waste Pail | `+19` (`47`) | `33.69` | FJ-01 (44x @ 6.5 N·m) | `TS-06` | `BTP-04, BTP-05, BTP-06` |
| `3` | **G2** | Seamless Contoured Changing Bed & Containment Bolsters | `+8` (`55`) | `43.57` | FJ-01 (44x @ 6.5 N·m) | `TS-05` | `BTP-06, BTP-07` |
| `4` | **G4** | Rear Overhead Lighting Arch & 3-Station Magnetic Tool Dock Wall | `+10` (`65`) | `48.40` | FJ-03 (12x @ 4.2 N·m) | `TS-02` | `BTP-03` |
| `5` | **G5** | Front 5-DOF Bench Arm, Column Lift, Splash Collars & Wipe-Web Wrist | `+17` (`82`) | `52.88` | FJ-03 (12x @ 4.2 N·m), FJ-04 (12x @ 6.5 N·m) | `TS-03, TS-04` | `BTP-01, BTP-02, BTP-03` |
| `6` | **G6** | Rear 5-DOF Bench Arm, Column Lift, Splash Collars & Dual-Mode Tab Wrist | `+19` (`101`) | `57.32` | FJ-03 (12x @ 4.2 N·m), FJ-04 (12x @ 6.5 N·m) | `TS-03, TS-04, TS-05` | `BTP-01, BTP-02` |

## 3. Zero-Dependency Verification Command

```bash
PYTHONPATH=src python3 -m diaper_machines.assembly_guide --check
```
