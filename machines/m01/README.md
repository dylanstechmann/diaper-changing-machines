# M01 — Full Normalized 3-DOF Gantry Changer

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Separate from the preserved 21-solid 1-DOF pilot in [`cad-studies/m01-gantry/`](../../cad-studies/m01-gantry/README.md). Not fabricated, physically tested, or approved for infant use.

## Engineering Upgrades Over the Blender Concept & 1-DOF Pilot

- **Normalized Scale & Unified Structure:** Rescaled from the oversized `3,285 × 1,366 × 2,410 mm` Blender concept blockout to a realistic stationary footprint (`~1,468 × 641 × 1,687 mm` including rail-mounted left supply magazine & floor-grounded right waste chute plinth, ergonomic `900 mm` pad height). A full-span cabinet top sub-deck anchors both the changing bed and all 4 overhead gantry uprights, while a lower motor shelf bolts the base-driven CoreXY motor envelopes cleanly inside the frame and a rigid mounting arm attaches the caregiver console to the front-right upright.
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
