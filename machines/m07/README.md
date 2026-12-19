# M07 — Modular 2-to-4 Bay MultiBay Facility Station with Shared Rail & Gate Interlocks

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M07 models a commercial daycare/facility multi-bay rack designed to serve multiple isolated changing bays with one shared overhead mechanism:

1. **Modular 2-to-4 Bay Changing Rack (`num_bays in {2, 3, 4}`):** Side-by-side washdown changing bays separated by full-height privacy/splash dividers, each oriented head-to-rear (`+Y`) and pelvis-to-front (`-Y`) so the entire overhead service corridor stays strictly over the front perineal lane clear of `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out envelopes.
2. **One Shared Overhead Rail Carriage:** A single overhead linear bridge rail spans all configured bays, carrying one force-limited plunge carriage with magnetic breakaway collar, spring-return Z-retract stop, continuous wipe-web cartridge, and dual-mode effector, flanked by a left-end supply cabinet and right-end sealed waste pail.
3. **Physical Mechanical Bay-Door Rail Interlocks (Fail-Closed):** Every bay features a hinged front safety gate mechanically linked via a vertical pushrod to an overhead rail stop blocker (`bay_*_rail_interlock_blocker`). Unless a bay's front safety gate is physically latched shut, its mechanical stop block drops directly into the overhead rail travel lane, physically blocking carriage entry (enforced both kinematically and via 3D B-Rep solid interference).

## Dual Diaper Operating Modes

- `standard_tabbed`: Compliant tab-clamp jaws on the shared overhead carriage and standard diaper retainers in the supply cabinet.
- `indexed_cassette`: Indexed wing-presser cam bar on the shared carriage and registration channels in the supply cabinet.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m07
uv run --extra cad --extra geom diaper-cad validate --machine m07 --patch '{"num_bays": 2}'
uv run --extra cad --extra geom diaper-cad build --machine m07
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `122` / `121` solids (`167.76 kg` total; `6.859 kg` moving in occupant zone; `4 -> 3` active DOF, `4` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 63v` convex collision hulls, available as Studio preset `m07` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 42 | 137.462 | `bay_1_safety_gate_bar`, `bay_2_safety_gate_bar`, `bay_3_safety_gate_bar`, `bay_4_safety_gate_bar`, ... (+38 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 27 | 1.778 | `multibay_mag_escapement_shuttle`, `multibay_mag_tab_retainer_finger_left`, `multibay_mag_tab_retainer_finger_right`, `overhead_rail_endblock_front_left`, ... (+23 more) |
| Modeled COTS Hardware, Bearings & Drives | 38 | 22.218 | `bay_1_gate_hinge_left`, `bay_1_gate_hinge_right`, `bay_1_interlock_header_bracket`, `bay_1_interlock_link_rod`, ... (+34 more) |
| Soft Contact, Elastomers & Consumables | 15 | 6.302 | `bay_1_changing_pad`, `bay_2_changing_pad`, `bay_3_changing_pad`, `bay_4_changing_pad`, ... (+11 more) |
| **Total Modeled CAD Assembly** | **122** | **167.759** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 SHCS + extrusion corner brackets (2-4 bay modular rack) | 72 | No (`cad_modeled: false`) |
| LM20UU linear carriage bearings + SK20 overhead rail supports | 6 | No (`cad_modeled: false`) |
| GT2 15 mm drive belt + NEMA-23 gantry transfer drive | 1 | No (`cad_modeled: false`) |
| Stainless compression springs (bay-gate rail interlock pushrods) | 4 | No (`cad_modeled: false`) |
| N52 magnetic breakaway collar kit (shared plunge head, <=12 N) | 1 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Bolt modular 4-bay aluminum rack, ribbed structural deck, full-height bay splash dividers, and hollow supply tower.
- 2. Install individual bay safety gates on barrel hinge knuckles coupled to fail-closed mechanical rail interlock pushrods.
- 3. Mount shared overhead transfer rail on SK20 supports, NEMA-23 belt drive, carriage bearing blocks, and rubber end-stops.
- 4. Attach spring-retracted plunge toolhead with 12 N magnetic breakaway, wipe-web cassette, and right-end sealed waste pail.
- **Serviceability:** Each bay safety gate physically blocks the overhead carriage when unlatched; supply tower and waste pail sit at rack ends.

<!-- END SUB-BOM DOSSIER -->
