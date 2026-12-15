# M04 — Commercial 4-Station Diaper Carousel with Parametric Geneva Indexer

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M04 normalizes the commercial 4-station rotary table concept into a mechanically deterministic indexing machine:

1. **Parametric 4-Slot Geneva Wheel & Crescent Locking Cam (`GenevaIndexer`):** Exact 4-slot Maltese cross wheel with concave dwell cutouts paired to a coplanar crescent locking cam, achieving a **75% mechanical dwell ratio** (station stays mechanically locked during processing without relying on servo holding torque), verified pin/slot radial clearance, crescent clearance, and angular lug margin.
2. **Four Isolated Stations Separated by Sealed Radial Sanitization Baffles:** A circular hollow plinth base supports a 4-station rotary table (`1,980 mm` diameter) divided into four `90°` isolated quadrants by full-height radial washdown baffles sealed to a central hollow rotary drum:
   - **Station 1 (Load / Unload):** Caregiver-facing operator console mast and open ergonomic access.
   - **Station 2 (Peel & Seal):** Overhead radial cantilever plunge stage with magnetic breakaway collar and peel/waste tooling.
   - **Station 3 (Wash-Wipe-Dry):** Quick-release continuous wipe-web cassette + warm-mist / air-knife manifold strictly over the perineal zone.
   - **Station 4 (Pre-Spread Apply):** Dual-mode diaper application stage fed from an externally tied radial supply tower; waste routes to a radially tied sealed bin.
3. **Clearance & Power-Loss Safety:** Overhead station heads plunge strictly inside the perineal corridor, retracting with `>= 76 mm` baffle clearance prior to every `90°` Geneva index, and clear `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out envelopes.

## Dual Diaper Operating Modes

- `standard_tabbed`: Articulated silicone micro-clamps at Station 4 and friction retainer lips in the radial supply tower magazine.
- `indexed_cassette`: Single-stroke cam presser at Station 4 and deterministic registration guide rails in the supply magazine.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m04
uv run --extra cad --extra geom diaper-cad sweep --machine m04
uv run --extra cad --extra geom diaper-cad build --machine m04
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `131` / `128` solids (`399.94 kg` total; `50.804 kg` moving in occupant zone; `5 -> 4` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m04` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 49 | 322.490 | `carousel_base_plinth`, `carousel_base_plinth_skirt`, `rotary_thrust_pedestal_1`, `rotary_thrust_pedestal_2`, ... (+45 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 35 | 2.821 | `carousel_mag_escapement_shuttle`, `carousel_mag_tab_retainer_finger_left`, `carousel_mag_tab_retainer_finger_right`, `geneva_locking_crescent`, ... (+31 more) |
| Modeled COTS Hardware, Bearings & Drives | 32 | 55.840 | `central_shaft_pedestal`, `rotary_thrust_roller_1`, `rotary_thrust_roller_2`, `rotary_thrust_roller_3`, ... (+28 more) |
| Soft Contact, Elastomers & Consumables | 15 | 18.793 | `plinth_floor_ring`, `station_1_bolster_in`, `station_1_bolster_out`, `station_1_changing_pad`, ... (+11 more) |
| **Total Modeled CAD Assembly** | **131** | **399.944** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M8x25 SHCS + flanged locknuts (circular plinth & overhead ring) | 64 | No (`cad_modeled: false`) |
| Heavy-duty thrust caster rollers (2.2 m rotary table support) | 8 | No (`cad_modeled: false`) |
| 6205-2RS deep-groove ball bearings (central hub + Geneva shaft) | 4 | No (`cad_modeled: false`) |
| NEMA-23 planetary gearbox (Geneva drive pinion) + 12 N breakaways | 1 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Level 8-sector pocketed circular base plinth and install peripheral rotary thrust rollers + central hub bearing housing.
- 2. Mount NEMA-23 Geneva drive gearbox, pillow-block drive shaft bearings, crescent locking cam, and DXF 4-slot Geneva wheel.
- 3. Seat pocketed 4-station rotary table, central drum, and 4 full-height radial sanitization baffles.
- 4. Erect overhead ring, station 2/3/4 plunge guides with 12 N magnetic breakaway collars, wipe-web cassette, and hollow supply tower.
- **Serviceability:** 75% mechanical Geneva dwell locks stations solidly during service; radial baffles isolate clean/soiled quadrants for washdown.

<!-- END SUB-BOM DOSSIER -->
