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
