# M12 — Soft-Pneumatic Bladder Lifter + Base-Driven 5-Bar Parallel Frame

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M12 is a clean-sheet non-humanoid architecture that removes heavy motors from the overhead workspace entirely:

1. **Low-Pressure Soft-Pneumatic Hip-Lift Bladders (`<= 5.0 kPa` Mechanical Relief):** Three parallel closed-cell silicone pneumatic hip-lift lobes recessed into the contoured washdown changing pad gently elevate the pelvis (`0–18°` lift envelope) from a lower-shelf low-pressure blower guarded by an explicit `< 5 kPa` mechanical pressure-relief valve envelope (`4.5 kPa` nominal; air-pressure repeatability and flow curves are simulation assumptions and unmeasured hardware).
2. **Base-Mounted Planar 5-Bar Parallel Linkage (`FiveBarParallelKinematics`):** Both drive motors stay rigidly anchored atop the rear structural tower behind the changing bed, driving lightweight DXF-cut parallel links through an analytic IK/FK workspace verified for Jacobian condition number and distal transmission angle singularity margin (`> 100°`).
3. **Ultra-Lightweight (`< 150 g` B-Rep) Foam-Shrouded End-Effector + Magnetic Breakaway Wrist:** The suspended wipe-web / dual-mode peeler head has a direct volumetric CadQuery B-Rep mass under `150 g` (`~73 g` nominal), shielded in soft PU foam and coupled through a calibrated magnetic breakaway collar so impact inertia stays minimal and all three phantom sizes (`newborn_p05`, `nominal_12m`, `toddler_p95`) clear head/torso keep-out envelopes.

## Dual Diaper Operating Modes

- `standard_tabbed` (4 active DOF): Compliant micro-clamp jaws on the ultra-light distal head and friction retainers in the under-bed magazine.
- `indexed_cassette` (3 active DOF): Single-cam tab folder on the ultra-light distal head and registration guide rails in the under-bed magazine.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m12
uv run --extra cad --extra geom diaper-cad sweep --machine m12
uv run --extra cad --extra geom diaper-cad build --machine m12
```
