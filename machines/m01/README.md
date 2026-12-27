# M01 — Full Normalized 3-DOF Gantry Changer

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Separate from the preserved 21-solid 1-DOF pilot in [`cad-studies/m01-gantry/`](../../cad-studies/m01-gantry/README.md). Not fabricated, physically tested, or approved for infant use.

## Engineering Upgrades Over the Blender Concept & 1-DOF Pilot

- **Normalized Scale & Unified Structure:** Rescaled from the oversized `3,285 × 1,366 × 2,410 mm` Blender concept blockout to a realistic stationary footprint (`~1,469 × 643 × 1,687 mm` including rail-mounted left supply magazine, floor-grounded right waste chute plinth, rear ASTM-F2057 wall anti-tip brackets, and recessed left-end doorway tilt wheels, ergonomic `900 mm` pad height). A full-span cabinet top sub-deck anchors both the changing bed and all 4 overhead gantry uprights, while a lower motor shelf bolts the base-driven CoreXY motor envelopes cleanly inside the frame and a rigid mounting arm attaches the caregiver console to the front-right upright.
- **3-DOF Moving Bridge + Spring-Retracted Z-Mast:** Twin `16 mm` hardened X-bridge shafts (`0.40 mm` Euler-Bernoulli midspan deflection under `3.2 kg` cantilevered load, `< 0.50 mm` limit), pinch-guard accordion bellows shroud seated atop the breakaway collar, upward return-spring Z-retract hard stops, and a calibrated magnetic breakaway tool collar (`12 N` nominal simulation assumption).
- **Strict Keep-Out Enforcement:** Active gantry motion is bounded over the perineal service zone (`X in [110, 270] mm`), maintaining `>= 20 mm` clearance from occupant head and torso exclusion volumes across `newborn_p05`, `nominal_12m`, and `toddler_p95` profiles over the full adaptive 5-phase motion cycle.

## Dual Diaper Operating Modes

- `standard_tabbed` (5 active DOF): Dual articulated compliant tab-peeler/gripper fingers mounted on the breakaway toolhead carrier.
- `indexed_cassette` (4 active DOF): Single-cam indexed wing-press yoke and indexed side magazine rails.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m01
uv run --extra cad --extra geom diaper-cad sweep --machine m01
uv run --extra cad --extra geom diaper-cad build --machine m01
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `130` / `129` solids (`68.81 kg` total; `7.643 kg` moving in occupant zone; `5 -> 4` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m01` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 48 | 50.930 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+44 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 33 | 2.272 | `side_mag_escapement_shuttle`, `side_mag_tab_retainer_finger_left`, `side_mag_tab_retainer_finger_right`, `bridge_y_truck_left`, ... (+29 more) |
| Modeled COTS Hardware, Bearings & Drives | 35 | 13.575 | `cabinet_lower_motor_shelf`, `corexy_motor_a`, `corexy_motor_a_pulley`, `corexy_motor_b`, ... (+31 more) |
| Soft Contact, Elastomers & Consumables | 14 | 2.028 | `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, `foot_left_front`, ... (+10 more) |
| **Total Modeled CAD Assembly** | **130** | **68.805** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 ISO 4762 A2-70 SHCS + corner gussets (35x35x3 mm 6061-T6 frame) | 48 | No (`cad_modeled: false`) |
| LM16UU linear ball bearings (X-bridge & Y-rails) | 8 | No (`cad_modeled: false`) |
| GT2 10 mm steel-core timing belt (CoreXY drive) | 1 | No (`cad_modeled: false`) |
| N52 neodymium breakaway magnet set + dowel pins (<=12 N) | 1 | No (`cad_modeled: false`) |
| Stainless compression return spring (Z-mast passive lift) | 1 | No (`cad_modeled: false`) |
| 5/16 in x 3 in wall-stud lag screws + M8 wheel axles (anti-tip & doorway wheels) | 4 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble 35x35x3 mm 6061-T6 aluminum cabinet base, pocketed structural deck, rear ASTM-F2057 wall anti-tip brackets, and left-end doorway tilt wheels.
- 2. Mount base-level CoreXY NEMA-23 motor brackets, corner GT2 idler pulleys, and SK16 rail shaft supports.
- 3. Install dual 16 mm X-bridge shafts, carriage bearing blocks, and spring-returned Z-mast with 12 N magnetic breakaway collar.
- 4. Seat washdown contoured PU pad, warm-mist/air-knife manifold, quick-release wipe-web cassette, and sealed waste chute.
- **Serviceability:** All motors sit in the lower cabinet away from washdown splash; wipe-web cassette and waste chute lift out tool-free; left-end tilt wheels roll lengthwise through 760 mm interior doorways.

<!-- END SUB-BOM DOSSIER -->
