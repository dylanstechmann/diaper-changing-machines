# Hardware-First Safety Wiring Schematics & Parametric `BTP-01`–`BTP-08` Bench-Test Qualification Rig

> **Hobby / Learning AI-Assisted Engineering Study — NOT For Manufacturing Release or Live Operation**  
> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  
> **Provenance:** Agent-run analytical safety netlists, deterministic vector schematics, CadQuery B-Rep test-fixture CAD, and MuJoCo 4.1.0 virtual rehearsals pending owner review. Every electrical cutoff, relief valve, fastener joint, and `BTP-01`–`BTP-08` qualification test remains **strictly `unmeasured`** (`bench_measurements: []`). MuJoCo rehearsals carry `simulation_rehearsal_only: true` and never substitute for physical instrumentation.

## 1. Zero-Software Hardware Safety Architectures (`10/10`: `M11`, `M12`, `M14`, `M05`, `M02`, `M08`, `M06`, `M13`, `M01`, `M03`)

Across all 7 Tier A Home Champions plus all 3 Tier B residential architectures (`10/10` residential bench-prototype machines), every safety-critical cutoff path enforces `bypassable_by_firmware: false` so an MCU crash, stuck-HIGH GPIO, or shorted FET cannot defeat physical power removal or force/pressure caps.

| Machine | Architecture Class | Primary Safety Cutoff | Secondary Passive Fail-Safe | Machine-Readable Netlist | Vector Schematic |
| --- | --- | --- | --- | --- | --- |
| **`M11`** | `dual_channel_24v_sto_plus_passive_thermal` | Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + `40 °C` bimetallic thermal fuse | `0.000 kg` OH mass, `<= 10 N` N52 breakaway, `SFU1204` downward gravity+spring retract (`<= 0.50 s`) | `machines/m11/safety-wiring.json` | [`m11_safety_schematic.svg`](../web/schematics/m11_safety_schematic.svg) |
| **`M12`** | `dual_channel_12v_sto_plus_mechanical_relief` | Dual-channel `2× NC` E-stop + force-guided `12 V` STO (`<= 25 ms`) + `4.5 kPa` brass relief (`Ø16 mm` vent) | `0.570 kg` OH mass, `73 g` `8 N` breakaway head + `18 N` upward return spring + `~0.10 s` bladder vent | `machines/m12/safety-wiring.json` | [`m12_safety_schematic.svg`](../web/schematics/m12_safety_schematic.svg) |
| **`M14`** | `zero_electronics_passive_mechanical_interlocks` | `0 V` / `0 W` zero-electronics guarantee + `SS302` `1.8 mm` torsion spring cap (`<= 8.5 N` nom / `<= 12 N` WC) | Passive open spring return (`<= 0.40 s`), `14`-tooth one-way POM ratchet, steel odor-flap cam lock | `machines/m14/safety-wiring.json` | [`m14_safety_schematic.svg`](../web/schematics/m14_safety_schematic.svg) |
| **`M05`** | `wall_mounted_24v_sto_plus_gas_strut_interlock` | Dual-NC E-stop + positive-opening `90°` table interlock + `24 V` STO (`<= 25 ms`) | Dual counterbalance gas struts (`<= 25 N` 1-strut), upward SCARA retract (`<= 0.60 s`), `16-in OC` French cleats | `machines/m05/safety-wiring.json` | [`m05_safety_schematic.svg`](../web/schematics/m05_safety_schematic.svg) |
| **`M02`** | `portable_12v_lifepo4_bms_sto_plus_lid_interlock` | `12 V` `4S2P` LiFePO4 (`15 A` + `45 °C` BMS) + dual-NC E-stop + `95°` lid-stay interlock (`<= 50 ms`) | Current-limited `<= 10 N` track arm, upward mast spring (`<= 0.60 s`), ideal-diode wall failover | `machines/m02/safety-wiring.json` | [`m02_safety_schematic.svg`](../web/schematics/m02_safety_schematic.svg) |
| **`M08`** | `zero_electronics_0w_4bar_ratchet_interlock` | `0 V` / `0 W` zero-electronics guarantee + in-line pushrod spring limiter (`<= 25 N` @ `200 N` stomp) | Shrouded Grashof 4-bar (`>= 40°`), passive flat bolster return, `16`-tooth one-way POM ratchet | `machines/m08/safety-wiring.json` | [`m08_safety_schematic.svg`](../web/schematics/m08_safety_schematic.svg) |
| **`M06`** | `portable_suitcase_12v_lifepo4_sto_plus_outrigger_lock` | FAA `<100 Wh` LiFePO4 (`10 A` + `45 °C` BMS) + dual-NC + lid-stay & outrigger detent interlock (`<= 50 ms`) | `14°` splayed legs + `255 mm` outriggers (`>= 100 N` bump), `<= 10 N` arm + upward spring retract | `machines/m06/safety-wiring.json` | [`m06_safety_schematic.svg`](../web/schematics/m06_safety_schematic.svg) |
| **`M13`** | `dual_channel_24v_sto_plus_gravity_counterbalance_detent` | Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + backdrivable HTD belt | Negative-torque rear counterweight detent swing (`<= 0.75 s`), `12 N` radial breakaway, `741 mm` doorway | `machines/m13/safety-wiring.json` | [`m13_safety_schematic.svg`](../web/schematics/m13_safety_schematic.svg) |
| **`M01`** | `dual_channel_24v_sto_plus_upward_spring_and_passive_thermal` | Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + `40 °C` bimetallic thermal fuse | Base CoreXY motors, `72 N` upward Z-mast spring (`<= 0.60 s`), `12 N` breakaway + bellows, `643 mm` doorway | `machines/m01/safety-wiring.json` | [`m01_safety_schematic.svg`](../web/schematics/m01_safety_schematic.svg) |
| **`M03`** | `dual_channel_24v_sto_plus_dual_breakaway_and_spring_z_columns` | Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + backdrivable `TR8x8` Z-columns | Twin `26 N` upward springs (`<= 0.65 s`), dual `12 N` magnetic tool wrists, drip tray + 4 collars, `683 mm` doorway | `machines/m03/safety-wiring.json` | [`m03_safety_schematic.svg`](../web/schematics/m03_safety_schematic.svg) |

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

### 1.4 `M05` — M05 Counterbalanced WallMount FoldAway + Stowable Assist Arm

![M05 Hardware-First Safety Schematic](../web/schematics/m05_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M05-01` | Caregiver folds table upward while SCARA is active | Positive-opening LIM90 switch opens KSAFE1 safety chain immediately before 3 deg lift, cutting 24 V bus. | SCARA de-energized in <= 25 ms and passively retracted upward. | `BTP-02, BTP-03` | `unmeasured` |
| `FMEA-M05-02` | Single gas strut seal rupture during opening | Second parallel gas strut + rotary damper cap handle load <= 25 N and prevent uncontrolled drop. | Controlled damped opening <= 25 N. | `BTP-07` | `unmeasured` |
| `FMEA-M05-03` | Mid-cycle 120 V AC mains outage | Backdrivable Z-carriage + upward return spring passively lift SCARA >= 150 mm clear of changing deck. | Arm parked clear in <= 0.60 s; zero drop onto bed. | `BTP-02` | `unmeasured` |
| `FMEA-M05-04` | MCU firmware hang driving SCARA into occupant/anvil | Hardware current ceiling caps tip force <= 10 N; ESTOP1 + KSAFE1 remove 24 V independently of MCU. | Tip force <= 12 N WC or STO <= 25 ms. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M05-05` | Heavy caregiver lean + toddler (557 N proof deck load) | Dual steel French cleats anchored via 4x 5/16-in lag bolts into 2x 16-in OC studs carry 1.65 kN proof shear. | Zero stud pull-out (> 0.25 mm) and deck set <= 0.15 mm. | `BTP-08` | `unmeasured` |
| `FMEA-M05-06` | Liquid spill near fold hinge or right SCARA rail | Concealed barrel hinges + raised washdown deck curb + baffled right-rail NEMA-17 drip shroud. | Zero ingress into hinge bushings or 24 V rail. | `BTP-06` | `unmeasured` |

### 1.5 `M02` — M02 Portable Clamshell ChangePod (3-Link Telescoping Track Arm)

![M02 Hardware-First Safety Schematic](../web/schematics/m02_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M02-01` | Clamshell lid bumped or lowered mid-cycle | Mechanical lid-stay lock resists unintended closure while LID_SW opens KSAFE1 immediately upon unlatch. | 12 V arm bus cut <= 50 ms; passive upward retract. | `BTP-02, BTP-03` | `unmeasured` |
| `FMEA-M02-02` | 12 V wall adapter unplugged mid-cycle | Hardware ideal-diode OR transitions cleanly to LiFePO4 pack or triggers safe passive upward spring retract if pack absent. | Zero uncontrolled drop; smooth retract <= 0.60 s. | `BTP-02, BTP-07` | `unmeasured` |
| `FMEA-M02-03` | Battery pack output short-circuit or thermal rise | Steel-can LiFePO4 chemistry + 15 A fuse + independent 45 C hardware NTC BMS open pack before shell > 40 C. | Pack disconnected; <= 10 C shell rise. | `BTP-04, BTP-07` | `unmeasured` |
| `FMEA-M02-04` | MCU freeze driving 3-link arm into obstacle | Hardware current limit caps sustained contact <= 10 N; ESTOP1 + KSAFE1 remove 12 V directly. | Contact bounded <= 15 N peak / <= 10 N steady. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M02-05` | Splash or wipe-liquid spill inside clamshell deck | Rear-channel shielded battery/BMS housing + raised washdown rim keep liquid away from 12 V bay. | Zero tracer ingress into shielded battery bay. | `BTP-06` | `unmeasured` |
| `FMEA-M02-06` | Heavy load on cantilevered head extension leaf | Dual steel hinge pins + detent stops rated for 235 N leaf proof load (<= 0.15 mm permanent set). | Zero leaf collapse or detent slip. | `BTP-08` | `unmeasured` |

### 1.6 `M08` — M08 100% Mechanical SemiAuto Budget Table

![M08 Hardware-First Safety Schematic](../web/schematics/m08_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M08-01` | Caregiver stomps foot pedal abruptly (200 N) | In-line compliant pushrod spring cartridge saturates bolster normal load <= 25 N + 18 deg mechanical stop. | Bolster force <= 25 N; zero sudden launch. | `BTP-01` | `unmeasured` |
| `FMEA-M08-02` | Return spring breaks while bolster is raised | Gravity lowers bolster gently onto elastomer rest stops with zero upward pinch hazard. | Fail-passive flat rest at 0 deg. | `BTP-02` | `unmeasured` |
| `FMEA-M08-03` | Attempt to crank conveyor belt backward (2.6 N·m) | 16-tooth CNC POM ratchet + spring-biased pawl lock immediately against reverse rotation. | 0 mm soiled belt back-feed. | `BTP-06, BTP-07` | `unmeasured` |
| `FMEA-M08-04` | Hand/finger approaches 4-bar linkage under deck | Full side pinch shrouds enclose all 4-bar pivots + >= 40 deg minimum transmission angle prevents toggle lock. | Zero finger ingress into linkage. | `BTP-01` | `unmeasured` |
| `FMEA-M08-05` | Unlatched waste bin while attempting chute drop | Mechanical steel cam bolt locks odor flap closed whenever waste pail is removed. | Chute sealed; zero spill onto floor. | `BTP-06` | `unmeasured` |
| `FMEA-M08-06` | Household power blackout | 0 W purely mechanical design operates identically without electricity. | 100% uninterrupted manual operation. | `BTP-03` | `unmeasured` |

### 1.7 `M06` — M06 Portable Carry-On TravelSuitcase Changer

![M06 Hardware-First Safety Schematic](../web/schematics/m06_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M06-01` | User deploys suitcase without locking outriggers or lid stay | Series mechanical STAY_SW holds KSAFE1 open until lid stay and outrigger pins lock fully home. | Corner turret arm remains unpowered. | `BTP-03, BTP-07` | `unmeasured` |
| `FMEA-M06-02` | Lateral 100 N caregiver bump on deployed travel stand | 14 deg splayed legs + 255 mm fold-out telescoping outriggers widen tip footprint >= 100 N (< 3 deg tilt). | Zero tip-over or foot lift. | `BTP-08` | `unmeasured` |
| `FMEA-M06-03` | Mid-cycle battery depletion or 12 V cut | Passive upward mast spring lifts corner wipe arm clear in <= 0.60 s while mechanical stays hold lid. | Arm retracted upward; lid locked open. | `BTP-02` | `unmeasured` |
| `FMEA-M06-04` | LiFePO4 pack short-circuit during travel | FAA <100 Wh steel-can LiFePO4 + 10 A fuse + 45 C hardware NTC BMS disconnect cleanly. | Pack isolated; <= 10 C shell rise. | `BTP-04, BTP-07` | `unmeasured` |
| `FMEA-M06-05` | MCU lockup driving 2-link arm into obstacle | Hardware current limit caps sustained tip contact <= 10 N; ESTOP1 + KSAFE1 drop 12 V directly. | Contact bounded <= 15 N peak / <= 10 N steady. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M06-06` | Fluid spill near fold-out wing slot | Wing-slot brush seals + isolated hard-shell battery compartment keep moisture out of 12 V bay. | Zero tracer ingress into battery or turret motor. | `BTP-06` | `unmeasured` |

### 1.8 `M13` — M13 Counterbalanced 2-DOF C-Arm Orbital Arc Changer

![M13 Hardware-First Safety Schematic](../web/schematics/m13_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M13-01` | Mid-cycle AC mains loss at max forward orbital angle (+20 deg) | Non-self-locking HTD belt drive freewheels; steel rear counterweight exerts strictly negative gravity torque swinging arc into rear Shore-30A bumper. | C-arm parked rearward + radial head retracted outward <= 0.75 s. | `BTP-02` | `unmeasured` |
| `FMEA-M13-02` | MCU lockup driving radial head into obstruction | Calibrated 12 N N52 magnetic breakaway decouples wipe head immediately; ESTOP1 + KSAFE1 cut 24 V independently. | Head decoupled <= 12 N; STO <= 25 ms. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M13-03` | Single safety relay contact welded closed | Dual-channel force-guided KSAFE1 opens redundant series contactor and latches restart off. | 24 V orbital & radial bus interrupted. | `BTP-03` | `unmeasured` |
| `FMEA-M13-04` | Orbital belt snap during sweep | Unloaded curved rail swings passively rearward under counterweight gravity into elastomer detent bumper. | Passive rear park; zero forward fall onto bed. | `BTP-02, BTP-07` | `unmeasured` |
| `FMEA-M13-05` | Elevated trunnion roller friction from debris/wear | Counterweight margin sized > 3x rolling friction; BTP-07 verifies free gravity return at +20 deg. | Guaranteed passive return torque < -0.25 N·m. | `BTP-07` | `unmeasured` |
| `FMEA-M13-06` | Caregiver bump or 250 N pull on compact pedestal | Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + weighted steel pedestal plinth. | Zero tip-over; 741 mm doorway roll-through. | `BTP-08` | `unmeasured` |

### 1.9 `M01` — M01 Full Normalized 3-DOF Gantry Changer

![M01 Hardware-First Safety Schematic](../web/schematics/m01_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M01-01` | Mid-cycle AC mains loss at full 110 mm Z-mast plunge | Backdrivable Z-mast drops motor torque instantly; 72 N upward return spring lifts 3.2 kg toolhead clear above bed. | Z-mast retracted upward to home stop <= 0.60 s. | `BTP-02` | `unmeasured` |
| `FMEA-M01-02` | MCU lockup driving Z-mast or X-Y bridge into obstruction | 12 N N52 magnetic breakaway tool collar decouples immediately; ESTOP1 + KSAFE1 cut 24 V bus upstream. | Toolhead decoupled <= 12 N; STO <= 25 ms. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M01-03` | Single safety relay contact welded closed | Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks restart. | 24 V CoreXY/Z and heater bus interrupted. | `BTP-03` | `unmeasured` |
| `FMEA-M01-04` | Warm-mist heater MOSFET shorted ON | Series 40 C bimetallic thermal cutoff opens heater supply directly; 38 C wax TMV and <= 15 kPa gravity tank bound spray. | Mist capped <= 38 C and <= 15 kPa. | `BTP-04` | `unmeasured` |
| `FMEA-M01-05` | Finger intrusion near moving Z-plunge mast | 4-pleat accordion bellows shroud shields Z-mast tube; 110 mm mechanical stop restricts Z travel. | Zero 10 mm probe pinch entry. | `BTP-01` | `unmeasured` |
| `FMEA-M01-06` | Caregiver bump or 250 N pull on 68.8 kg gantry cabinet | Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + left-end tilt wheels (643 mm doorway). | Zero tip-over; clean 760 mm doorway roll. | `BTP-08` | `unmeasured` |

### 1.10 `M03` — M03 RoboNanny Dual 5-DOF Bench Changer + Magnetic Tool Dock

![M03 Hardware-First Safety Schematic](../web/schematics/m03_safety_schematic.svg)

| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |
| --- | --- | --- | --- | --- | --- |
| `FMEA-M03-01` | Mid-cycle AC mains loss with both 5-DOF arms lowered over pad | Backdrivable TR8x8 Z-columns unload immediately; twin 26 N upward springs lift both arms clear above pad. | Front & rear arms retracted upward <= 0.65 s. | `BTP-02` | `unmeasured` |
| `FMEA-M03-02` | MCU lockup driving front or rear SCARA arm into obstacle | Dual 12 N N52 magnetic quick-change wrists decouple toolhead immediately; ESTOP1 + KSAFE1 drop 24 V upstream. | Wrist decoupled <= 12 N; STO <= 25 ms. | `BTP-01, BTP-03` | `unmeasured` |
| `FMEA-M03-03` | Single safety relay contact welded closed | Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks restart. | 24 V dual-arm bus interrupted. | `BTP-03` | `unmeasured` |
| `FMEA-M03-04` | Coordinated trajectory drift threatening arm-to-arm contact | Foot-corner mounting + physical shoulder hard stops + 12 N magnetic wrists bound contact even on software fault. | Head/torso keep-out untouched; wrists yield <= 12 N. | `BTP-01, BTP-07` | `unmeasured` |
| `FMEA-M03-05` | Fluid splash near articulated shoulder/elbow seams or arm bay | 4 snap-on Shore-30A elastomeric joint splash collars + removable CNC 6061-T6 under-arm-bay drip tray contain liquid. | Zero tracer ingress into bearings or cabinet. | `BTP-06` | `unmeasured` |
| `FMEA-M03-06` | Caregiver bump or 250 N pull on stationary bench | Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + left-end doorway tilt wheels (683 mm width). | Zero tip-over; clean 760 mm doorway roll. | `BTP-08` | `unmeasured` |

## 2. Parametric Open-Source `BTP-01`–`BTP-08` Bench-Test Qualification Rig (`R1`–`R6`)

Built from [`configs/btp_test_rig.json`](../configs/btp_test_rig.json) via `scripts/build_btp_test_rig.py`: **`76` B-Rep solids**, **`13.045 kg`** portable rig mass (`41.054 kg` with `12.5 kg` inert calibration datum and `557 N` cast-iron proof weights), **`1` connected component**, **`0` interferences**, **`0` floor clips**, **`9` multi-layer R2010 DXFs**, and **`22` PrusaSlicer-verified STLs**.

### 2.1 Multi-Machine Deck Fit Verification (`620 mm` Inner Y Span, `330–680 mm` Clamp Range)

| Machine | Mount Mode | Pad Width (mm) | Structural Deck Width (mm) | Target Zone X (mm) | Bridge Y Clearance (mm) | X-Rail Margin (mm) | Z Clearance (mm) | Fit Status |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| **`M11`** | `overhead_bridge` | `460.0` | `484.0` | `60.0` | `+136.0` | `+190.0` | `+350.0` | `PASS` |
| **`M12`** | `overhead_bridge` | `460.0` | `484.0` | `165.0` | `+136.0` | `+85.0` | `+105.0` | `PASS` |
| **`M14`** | `overhead_bridge` | `460.0` | `500.0` | `95.0` | `+120.0` | `+155.0` | `+350.0` | `PASS` |
| **`M05`** | `overhead_bridge` | `480.0` | `520.0` | `90.0` | `+100.0` | `+160.0` | `+202.0` | `PASS` |
| **`M02`** | `overhead_bridge` | `420.0` | `440.0` | `185.0` | `+180.0` | `+65.0` | `+200.0` | `PASS` |
| **`M08`** | `overhead_bridge` | `390.0` | `580.0` | `90.0` | `+40.0` | `+160.0` | `+340.0` | `PASS` |
| **`M06`** | `overhead_bridge` | `320.0` | `342.0` | `120.0` | `+278.0` | `+130.0` | `+195.0` | `PASS` |
| **`M13`** | `overhead_bridge` | `460.0` | `484.0` | `175.0` | `+136.0` | `+75.0` | `+95.0` | `PASS` |
| **`M01`** | `bed_level_inverted_anvil` | `460.0` | `484.0` | `190.0` | `+136.0` | `+60.0` | `+260.3` | `PASS` |
| **`M03`** | `bed_level_inverted_anvil` | `460.0` | `484.0` | `205.0` | `+136.0` | `+45.0` | `+144.0` | `PASS` |

> **Mount Mode Note:** `overhead_bridge` (`8` machines) clamps the `460 mm`-clear overhead 2020/3030 bridge across the changing deck and measures `Z Clearance` beneath the bridge cross-rails. On `M01` (overhead gantry Z-mast) and `M03` (dual 5-DOF SCARA arms sweeping across `X = 270..300 mm`), `bed_level_inverted_anvil` clamps Module A inverted directly onto the `860 mm` deck sills (`160 mm` stack height to `Z = 1020 mm`) without overhead posts or cross-rails, measuring `Z Clearance` to the parked toolhead underside (`+260.3 mm` on `M01`, `+144.0 mm` on `M03`).

### 2.2 Six Functional Rig Modules (`R1`–`R6`)

| Module | Title | Maps to BTP | Solids | Est. Mass (kg) | Scope |
| --- | --- | --- | ---: | ---: | --- |
| `R1` | Universal 3030/2020 Bridge & Deck Clamp Jaws | `BTP-01, BTP-02, BTP-07, BTP-08` | `34` | `5.038` | 3030 vertical columns, 2020 twin overhead slide rails, 4 CNC 6061-T6 corner gussets, 4 non-marring Shore-30A deck C-clamp jaws, and 4 reversible stepped PETG narrow-deck spacer blocks spanning all 10 residential machines (330-680 mm: M06..M08, M01, M03). |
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
| `btp_rig_antitip_pull_clevis.dxf` | `R5` | `steel` | `30.0` | `0 / 3` | Machined 30 mm steel 250 N horizontal anti-tip pull-scale clevis block (BTP-08) |

## 3. Non-Mutating MuJoCo 4.1.0 Virtual Bench-Rig Rehearsals (`simulation_rehearsal_only: true`)

Executed via [`src/diaper_machines/sim/bench_rig_sim.py`](../src/diaper_machines/sim/bench_rig_sim.py) (`30/30` digital rehearsal checks PASS; canonical `model.xml` files verified byte-identical before and after). **All physical hardware measurements remain `unmeasured` (`bench_measurements: []`).**

| Machine | `BTP-01` Anvil Rehearsal (Sim) | `BTP-02` Retract Rehearsal (Sim) | `BTP-07/08` `557 N` Proof Load (Sim) | Hardware Status |
| --- | --- | --- | --- | --- |
| **`M11`** | Breakaway tripped=True (peak `77.17 N`, post-trip `0.00 N`) | `t90 = 0.044 s` (`<= 0.50 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M12`** | Breakaway tripped=True (peak `4.69 N`, post-trip `1.23 N`) | `t90 = 0.028 s` (`<= 0.40 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M14`** | Passive spring-limited transient peak `23.58 N` (`<= 65 N` sim ceiling) | `t90 = 0.262 s` (`<= 0.40 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M05`** | Motorized force-capped transient peak `9.74 N` (`<= 65 N` sim ceiling) | `t90 = 0.088 s` (`<= 0.60 s`), post-cut `0.00 N` | Wall-stud shear `991.6 N` (err `0.00%`), `320.2 N`/bolt pull-out, tilt `0.005 deg` | `unmeasured` |
| **`M02`** | Motorized force-capped transient peak `24.04 N` (`<= 65 N` sim ceiling) | `t90 = 0.494 s` (`<= 0.60 s`), post-cut `0.00 N` | Tilt `0.001 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M08`** | Passive spring-limited transient peak `43.76 N` (`<= 65 N` sim ceiling) | `t90 = 0.526 s` (`<= 0.65 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M06`** | Motorized force-capped transient peak `22.96 N` (`<= 65 N` sim ceiling) | `t90 = 0.494 s` (`<= 0.60 s`), post-cut `0.00 N` | Tilt `0.006 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M13`** | Breakaway tripped=True (peak `24.45 N`, post-trip `11.92 N`) | `t90 = 0.552 s` (`<= 0.75 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M01`** | Breakaway tripped=True (peak `17.79 N`, post-trip `5.80 N`) | `t90 = 0.036 s` (`<= 0.60 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |
| **`M03`** | Breakaway tripped=True (peak `14.35 N`, post-trip `5.47 N`) | `t90 = 0.112 s` (`<= 0.65 s`), post-cut `0.00 N` | Tilt `0.000 deg` (`< 3 deg`), slip `0.00 mm` (`< 5 mm`) | `unmeasured` |

## 4. Reproduction & Verification Commands

```bash
# Zero-dependency stock python3 check of all 10 residential bench-pack safety wiring netlists, SVGs, rig summary & docs:
PYTHONPATH=src python3 -m diaper_machines.safety_wiring --check

# Build full local BTP-01..08 test-rig STEP/DXF/STL/drawings pack under builds/btp_test_rig/:
uv run --extra cad --extra geom python scripts/build_btp_test_rig.py

# Run MuJoCo 4.1.0 non-mutating virtual bench-rig rehearsal tests:
MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim --extra dev pytest tests/sim/test_bench_rig_sim.py -v
```
