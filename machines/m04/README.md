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
