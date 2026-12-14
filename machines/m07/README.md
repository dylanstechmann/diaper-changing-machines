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
