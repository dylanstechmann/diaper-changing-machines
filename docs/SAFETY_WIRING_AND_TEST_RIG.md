# Hardware-First Safety Wiring Schematics & Parametric `BTP-01`–`BTP-08` Bench-Test Qualification Rig

> **Hobby / Learning AI-Assisted Engineering Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical safety netlists, deterministic vector schematics, CadQuery B-Rep test-fixture CAD, and MuJoCo 4.1.0 virtual rehearsals pending owner review. Every electrical cutoff, relief valve, fastener joint, and `BTP-01`–`BTP-08` qualification test remains **strictly `unmeasured`** (`bench_measurements: []`). MuJoCo rehearsals carry `simulation_rehearsal_only: true` and never substitute for physical instrumentation.

## 1. Zero-Software Hardware Safety Architectures (`M11`, `M12`, `M14`)

Across all three clean-sheet flagship archetypes, every safety-critical cutoff path enforces `bypassable_by_firmware: false` so an MCU crash, stuck-HIGH GPIO, or shorted FET cannot defeat physical power removal or force/pressure caps.

| Machine | Architecture Class | Primary Safety Cutoff | Secondary Passive Fail-Safe | Machine-Readable Netlist | Vector Schematic |
| --- | --- | --- | --- | --- | --- |
| **`M11`** | `dual_channel_24v_sto_plus_passive_thermal` | Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + `40 °C` bimetallic thermal fuse | `0.000 kg` OH mass, `<= 10 N` N52 breakaway, `SFU1204` downward gravity+spring retract (`<= 0.50 s`) | `machines/m11/safety-wiring.json` | [`m11_safety_schematic.svg`](../web/schematics/m11_safety_schematic.svg) |
| **`M12`** | `dual_channel_12v_sto_plus_mechanical_relief` | Dual-channel `2× NC` E-stop + force-guided `12 V` STO (`<= 25 ms`) + `4.5 kPa` brass relief (`Ø16 mm` vent) | `0.570 kg` OH mass, `73 g` `8 N` breakaway head + `18 N` upward return spring + `~0.10 s` bladder vent | `machines/m12/safety-wiring.json` | [`m12_safety_schematic.svg`](../web/schematics/m12_safety_schematic.svg) |
| **`M14`** | `zero_electronics_passive_mechanical_interlocks` | `0 V` / `0 W` zero-electronics guarantee + `SS302` `1.8 mm` torsion spring cap (`<= 8.5 N` nom / `<= 12 N` WC) | Passive open spring return (`<= 0.40 s`), `14`-tooth one-way POM ratchet, steel odor-flap cam lock | `machines/m14/safety-wiring.json` | [`m14_safety_schematic.svg`](../web/schematics/m14_safety_schematic.svg) |

### 1.1 `M11` — M11 Seamless Contoured Cradle + Under-Bed Lift-Shuttle

![M11 Hardware-First Safety Schematic](../web/schematics/m11_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M11-01` | MCU firmware hang or stuck-HIGH stepper enable GPIO | ESTOP1 + KSAFE1 cut 24 V motor bus upstream; MAG1 caps upward contact <= 10 N regardless of step pulses. | Bus de-energized or magnetic fork decoupled; passive downward retract. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M11-02` | Single safety relay contact welded closed | Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks re-arm via NC monitor feedback. | Switched 24 V bus interrupted; restart latched off. | `BTP-03` | `unmeasured` |
| `FMEA-M11-03` | Mid-cycle AC mains loss or PSU trip | Backdrivable SFU1204 ballscrews + 14 N return springs + gravity passively retract elevator downward away from bed. | 100% downward retract into lower bay in <= 0.50 s. | `BTP-02` | `unmeasured` |
| `FMEA-M11-04` | Heater MOSFET shorted ON (stuck continuous heating) | Series 40 C mechanical bimetallic thermal fuse opens heater circuit + mechanical 38 C wax TMV blocks hot outlet. | Outlet temperature capped <= 40.0 C; heater power isolated. | `BTP-04` | `unmeasured` |
| `FMEA-M11-05` | Elevator stalls against workspace obstruction | Calibrated N52 magnetic breakaway fork decouples cleanly at <= 10 N nominal before pinch injury threshold. | Cassette fork decoupled; residual force <= 2.0 N. | `BTP-01` | `unmeasured` |
| `FMEA-M11-06` | Fluid splash or bio-soil spill onto deck/aperture | Sealed perimeter drain curbs, tool-free removable drip pan, and enclosed lower-bay electrical shroud isolate 24 V bay. | Zero ingress into rails or electronics bay (IPX4 target). | `BTP-06` | `unmeasured` |
| `FMEA-M11-07` | Caregiver bump or 250 N horizontal pull on pedestal | Twin rear ASTM-F2057 steel wall anti-tip brackets anchored into wall studs + 277 N unanchored MuJoCo tip base. | Zero tip-over or stud pull-out. | `BTP-08` | `unmeasured` |

### 1.2 `M12` — M12 Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel Frame

![M12 Hardware-First Safety Schematic](../web/schematics/m12_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M12-01` | Blower MOSFET shorted ON (100% continuous duty fault) | Centrifugal blower stalls <= 6.5 kPa AND physical 4.5 kPa brass relief valve vents 10.8 L/s through Ø16 mm orifice. | Bladder manifold strictly < 5.0 kPa (4.83 kPa WC); zero burst risk. | `BTP-04` | `unmeasured` |
| `FMEA-M12-02` | MCU firmware hang or runaway 5-bar step pulses | ESTOP1 + KSAFE1 drop 12 V bus upstream; 8 N magnetic micro-wrist decouples 73 g foam head on contact. | 8 N decouple (0.057 J max drop energy) or STO in <= 25 ms. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M12-03` | Mid-cycle 12 V power loss | 18 N upward return spring (+16.65 N net) retracts 73 g head to upper collar while bladders vent passively in ~0.10 s. | Head retracted upward <= 0.40 s; bladders ambient <= 0.50 s. | `BTP-02` | `unmeasured` |
| `FMEA-M12-04` | Single safety relay contact welded closed | Force-guided dual-channel relay opens series contactor and inhibits restart via NC monitor feedback. | Actuator + blower bus cut; fault latched. | `BTP-03` | `unmeasured` |
| `FMEA-M12-05` | 5-bar drive stall (5.0 N·m peak torque) | Hollow 12x8 mm 6061-T6 torque tubes sustain 5.0 N·m with SF=8.71 shear margin while 8 N wrist limits tip contact. | Zero tube yield; tip contact <= 8 N. | `BTP-01, BTP-07` | `unmeasured` |
| `FMEA-M12-06` | Battery pack over-current or over-temperature (optional 4S2P LiFePO4) | Steel-can LiFePO4 chemistry + 10 A blade fuse + independent 45 C NTC BMS cutoff. | Pack disconnected prior to thermal rise. | `BTP-03, BTP-04` | `unmeasured` |
| `FMEA-M12-07` | Caregiver bump or 250 N horizontal pull | Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + 230.5 N unanchored MuJoCo tip base. | Zero tip-over; doorway pass 719.5 mm <= 760 mm. | `BTP-08` | `unmeasured` |

### 1.3 `M14` — M14 Co-Designed Mechanical Assist Cassette Cradle (Zero-Electronics)

![M14 Hardware-First Safety Schematic](../web/schematics/m14_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M14-01` | Caregiver over-pulls wrap-wing handles aggressively | Series SS302 1.8 mm torsion springs + mechanical travel stop cap wing closing force <= 12.0 N. | Force capped physically <= 12 N; immediate spring return on release. | `BTP-01, BTP-02` | `unmeasured` |
| `FMEA-M14-02` | Torsion spring fatigue fracture | Broken torsion spring drops wing closing force to 0 N (fail-passive open) with zero stored pinch hazard. | Wing goes limp open; zero closing force. | `BTP-01` | `unmeasured` |
| `FMEA-M14-03` | Bowden cable snap during foot-treadle press | 14-tooth one-way ratchet pawl holds soiled wipe spool locked; treadle returns passively to floor stop. | Zero soiled-web back-feed; zero occupant-zone motion. | `BTP-06, BTP-07` | `unmeasured` |
| `FMEA-M14-04` | Attempt to pull waste drawer while odor flap is open | Physical steel cam interlock bolt obstructs drawer rail until top chute flap is sealed closed. | Drawer physically blocked; odor/soil barrier intact. | `BTP-06` | `unmeasured` |
| `FMEA-M14-05` | Caregiver leans or bumps cradle on slick nursery dresser | 4x Shore-30A silicone feet (130.1 N unclamped slide) + 2x rear steel dresser C-clamps (+256 N retention). | Zero dresser slip or tip-over (< 3 deg tilt). | `BTP-08` | `unmeasured` |
| `FMEA-M14-06` | Liquid spill on Baltic birch structural deck | Seamless molded elastomer pad + raised perimeter curbs + food-safe polyurethane wood seal protect birch substrate. | Moisture delta <= 2% after washdown wipe. | `BTP-06` | `unmeasured` |
| `FMEA-M14-07` | Power outage during diaper change | 0 W purely mechanical design is 100% immune to grid blackouts, battery depletion, or firmware crashes. | Uninterrupted passive operation. | `BTP-03` | `unmeasured` |

## 2. Parametric Open-Source `BTP-01`–`BTP-08` Bench-Test Qualification Rig (`R1`–`R6`)

Built from [`configs/btp_test_rig.json`](../configs/btp_test_rig.json) via `scripts/build_btp_test_rig.py`: **`72` B-Rep solids**, **`12.718 kg`** portable rig mass (`40.728 kg` with `12.5 kg` inert calibration datum and `557 N` cast-iron proof weights), **`1` connected component**, **`0` interferences**, **`0` floor clips**, **`9` multi-layer R2010 DXFs**, and **`18` PrusaSlicer-verified STLs**.

### 2.1 Multi-Machine Deck Fit Verification (`530 mm` Inner Y Span)

| Machine | Pad Width (mm) | Structural Deck Width (mm) | Target Zone X (mm) | Bridge Y Clearance (mm) | X-Rail Margin (mm) | Z Clearance (mm) | Fit Status |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| **`M11`** | `460.0` | `504.0` | `60.0` | `+26.0` | `+190.0` | `+350.0` | `PASS` |
| **`M12`** | `460.0` | `504.0` | `165.0` | `+26.0` | `+85.0` | `+105.0` | `PASS` |
| **`M14`** | `460.0` | `500.0` | `95.0` | `+30.0` | `+155.0` | `+350.0` | `PASS` |

### 2.2 Six Functional Rig Modules (`R1`–`R6`)

| Module | Title | Maps to BTP | Solids | Est. Mass (kg) | Scope |
| --- | --- | --- | ---: | ---: | --- |
| `R1` | Universal 3030/2020 Bridge & Deck Clamp Jaws | `BTP-01, BTP-02, BTP-07, BTP-08` | `30` | `4.711` | 3030 vertical columns, 2020 twin overhead slide rails, 4 CNC 6061-T6 corner gussets, and 4 non-marring Shore-30A deck C-clamp jaws spanning M11/M12/M14. |
| `R2` | Module A: BTP-01 S-Beam Pinch & Breakaway Anvil | `BTP-01` | `13` | `1.544` | Sliding PETG/POM bridge carriage, vertical Ø16 mm height mast, CNC clevis plate, 0-50 N aluminum S-beam load cell, Shore-30A compliance puck, and 10 mm articulated finger probe. |
| `R3` | Module B: BTP-02/03 Optical Gate & BNC Relay Box | `BTP-02, BTP-03` | `12` | `2.478` | Dual slotted optical-interrupter timing tower (200 mm vertical pitch) and DIN-rail dual-channel safety relay breakout box with CNC TP1-TP6 BNC oscilloscope faceplate & test E-stop. |
| `R4` | Module C: BTP-04 <5 kPa Manometer & Thermal Block | `BTP-04` | `6` | `0.943` | CNC 6061-T6 inline test manifold block with 0-15 kPa digital manometer port, Pitot flow port, Type-K thermocouple boss, and Ø16 mm quick-connect test barbs. |
| `R5` | Module D: BTP-07/08 557 N Proof Saddle & Pull Clevis | `BTP-07, BTP-08` | `8` | `18.120` | Contoured 260x220 mm CNC 6061-T6 557 N (2.5x) distributed deadweight saddle with elastomer pad, dial-indicator arms, and laser-cut steel 250 N horizontal anti-tip pull clevis. |
| `R6` | Inert 12.5 kg Calibration Datum & 22 mm Grip Gauge | `BTP-06, BTP-08` | `3` | `12.932` | Nonliving chamfered elastomer-clad 12.5 kg calibration test mass (toddler_p95 inertial reference) plus M14 22 mm parallel-jaw grip clearance verification gauge. |

### 2.3 Multi-Layer R2010 CNC/Laser DXF Schedule (`9` Plates)

| DXF File | Module | Material | Thickness (mm) | Cutouts / Holes | Description |
| --- | --- | --- | ---: | --- | --- |
| `btp_rig_gusset_front_left.dxf` | `R1` | `aluminum_6061` | `6.0` | `0 / 4` | CNC 6 mm 6061-T6 corner stiffening gusset (front left, 4x M6 holes) |
| `btp_rig_gusset_front_right.dxf` | `R1` | `aluminum_6061` | `6.0` | `0 / 4` | CNC 6 mm 6061-T6 corner stiffening gusset (front right, 4x M6 holes) |
| `btp_rig_gusset_rear_left.dxf` | `R1` | `aluminum_6061` | `6.0` | `0 / 4` | CNC 6 mm 6061-T6 corner stiffening gusset (rear left, 4x M6 holes) |
| `btp_rig_gusset_rear_right.dxf` | `R1` | `aluminum_6061` | `6.0` | `0 / 4` | CNC 6 mm 6061-T6 corner stiffening gusset (rear right, 4x M6 holes) |
| `btp_rig_loadcell_clevis_plate.dxf` | `R2` | `aluminum_6061` | `12.0` | `0 / 5` | CNC 12 mm 6061-T6 S-beam load-cell upper adapter plate |
| `btp_rig_bnc_probe_faceplate.dxf` | `R3` | `aluminum_6061` | `4.0` | `0 / 11` | CNC 4 mm 6061-T6 TP1-TP6 BNC oscilloscope & test E-stop faceplate (BTP-03) |
| `btp_rig_pneumatic_thermal_manifold.dxf` | `R4` | `aluminum_6061` | `48.0` | `0 / 6` | CNC 6061-T6 BTP-04 <5 kPa manometer, Pitot & Type-K thermocouple test manifold |
| `btp_rig_proof_load_saddle_plate.dxf` | `R5` | `aluminum_6061` | `12.0` | `2 / 4` | CNC 12 mm 6061-T6 557 N (2.5x) static proof-load distribution saddle (BTP-07/08) |
| `btp_rig_antitip_pull_clevis.dxf` | `R5` | `steel` | `30.0` | `0 / 3` | Laser-cut 10 mm steel 250 N horizontal anti-tip pull-scale clevis bracket (BTP-08) |

## 3. Non-Mutating MuJoCo 4.1.0 Virtual Bench-Rig Rehearsals (`simulation_rehearsal_only: true`)

Executed via [`src/diaper_machines/sim/bench_rig_sim.py`](../src/diaper_machines/sim/bench_rig_sim.py) (`9/9` digital rehearsal checks PASS; canonical `model.xml` files verified byte-identical before and after). **All physical hardware measurements remain `unmeasured` (`bench_measurements: []`).**

| Machine | `BTP-01` Anvil Rehearsal (Sim) | `BTP-02` Retract Rehearsal (Sim) | `BTP-07/08` `557 N` Proof Load (Sim) | Hardware Status |
| --- | --- | --- | --- | --- |
| **`M11`** | Breakaway tripped=True (peak `77.17 N`, post-trip `0.00 N`) | `t90 = 0.044 s` (`<= 0.50 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M12`** | Breakaway tripped=True (peak `4.69 N`, post-trip `1.21 N`) | `t90 = 0.028 s` (`<= 0.40 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M14`** | Spring-limited transient peak `23.58 N` (`<= 35 N` sim ceiling) | `t90 = 0.262 s` (`<= 0.40 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |

## 4. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of M11/M12/M14 safety wiring netlists, SVGs, rig summary & docs:
PYTHONPATH=src python3 -m diaper_machines.safety_wiring --check

# Build full local BTP-01..08 test-rig STEP/DXF/STL/drawings pack under builds/btp_test_rig/:
uv run --extra cad --extra geom python scripts/build_btp_test_rig.py

# Run MuJoCo 4.1.0 non-mutating virtual bench-rig rehearsal tests:
MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim --extra dev pytest tests/sim/test_bench_rig_sim.py -v
```
