# M10 — Modular 4-Arch Linear Pallet-Transfer Conveyor Tunnel

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M10 normalizes the linear multi-station tunnel concept into a modular 4-arch pallet-transfer system with explicit physical safety gating:

1. **Modular 4-Arch Roller-Bed Transfer Tunnel (`3,430 x 1,336 x 1,586 mm`):** Aluminum structural frame supporting 17 low-friction transfer rollers, an indexed contoured washdown cradle pallet (oriented head-to-rear `+Y`, pelvis-to-front `-Y`), and four color-coded modular station arches:
   - **Arch 1 (Load / Unload):** Entry zone with hinged physical safety gate.
   - **Arch 2 (Peel & Seal):** Front perineal vertical plunge head + magnetic breakaway collar + under-bed sealed twist-bagger waste pail.
   - **Arch 3 (Wash-Wipe-Dry):** Front perineal plunge stage carrying continuous wipe-web cartridge and warm-mist / air-knife manifold.
   - **Arch 4 (Pre-Spread Apply):** Dual-mode apply head paired with a rear-mounted supply magazine and front operator E-stop pedestal.
2. **Dynamic Occupant Keep-Out Tracking:** Occupant head and torso keep-out envelopes translate dynamically with the indexed cradle pallet across all four arches, verified clear for `newborn_p05`, `nominal_12m`, and `toddler_p95` across the entire cycle.
3. **Physical Mechanical Safety-Gate & E-Stop Pallet Stop Interlock (Fail-Closed):** Twin structural cross-guide beams between Arch 1 and Arch 2 house a vertical steel mechanical pallet stop-pin (`mechanical_pallet_stop_blocker`). If either `entry_gate_latched` is `False` OR `estop_engaged` is `True`, the steel blocker rises directly into the pallet transfer lane (enforced both kinematically and via 3D B-Rep solid interference).

## Dual Diaper Operating Modes

- `standard_tabbed`: Articulated silicone tab clamps under Arch 4 and friction retainers in the Arch 4 supply magazine.
- `indexed_cassette`: Single-stroke indexed wing presser under Arch 4 and deterministic registration guide rails in the magazine.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m10
uv run --extra cad --extra geom diaper-cad sweep --machine m10
uv run --extra cad --extra geom diaper-cad build --machine m10
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `138` / `137` solids (`159.31 kg` total; `7.118 kg` moving in occupant zone; `5 -> 4` active DOF, `1` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m10` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 44 | 94.363 | `arch1_load_column_front`, `arch1_load_column_rear`, `arch1_load_overhead_header`, `arch2_peel_column_front`, ... (+40 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 33 | 2.368 | `arch2_peel_finger_a`, `arch2_peel_finger_b`, `arch2_peel_plunge_guide`, `arch3_clean_plunge_guide`, ... (+29 more) |
| Modeled COTS Hardware, Bearings & Drives | 50 | 61.049 | `arch2_peel_plunge_rod`, `arch3_clean_plunge_rod`, `arch4_apply_plunge_rod`, `conveyor_drive_motor_bracket`, ... (+46 more) |
| Soft Contact, Elastomers & Consumables | 11 | 1.528 | `tunnel_foot_1_front`, `tunnel_foot_1_rear`, `tunnel_foot_2_front`, `tunnel_foot_2_rear`, ... (+7 more) |
| **Total Modeled CAD Assembly** | **138** | **159.308** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M8x25 SHCS + T-nuts (4-arch commercial conveyor frame) | 88 | No (`cad_modeled: false`) |
| 6001-2RS shielded ball bearings (17 conveyor transfer rollers) | 34 | No (`cad_modeled: false`) |
| Conveyor drive timing belt + NEMA-23 geared roller drive | 1 | No (`cad_modeled: false`) |
| POM lateral V-guide rollers (indexed cradle pallet tracking) | 4 | No (`cad_modeled: false`) |
| Hardwired E-stop mushroom switch + mechanical stop-pin spring | 1 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Erect 4-arch modular aluminum frame, hollow operator E-stop pedestal, and side bearing strips housing 17 conveyor rollers.
- 2. Install conveyor drive motor + belt guard, lateral pallet V-guides, and fail-closed mechanical entry-gate/E-stop pallet stop pin.
- 3. Fit Arch 2 peel/seal head, Arch 3 wash/wipe/dry head with 12 N magnetic breakaway collar, and Arch 4 diaper apply head.
- 4. Seat lightweight pocketed washdown cradle pallet, wipe-web cassette, and under-arch sealed twist-bagger waste pail.
- **Serviceability:** Removable cradle pallet lifts off rollers for sanitization; mechanical steel stop-pin blocks pallet indexing when gate or E-stop is active.

<!-- END SUB-BOM DOSSIER -->
