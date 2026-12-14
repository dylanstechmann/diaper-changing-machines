# M09 — NeoPod Segmented Continuum-Arm Pod with Mechanical UV Shutter Interlock

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M09 replaces rigid multi-jointed overhead elbows inside an enclosed circular nursery pod with compliant continuum arms and hardware-enforced UV sanitization interlocking:

1. **Constant-Curvature 3-Tendon Segmented Continuum Arms (`ContinuumTendonSegment`):** Twin deck-mounted continuum arms flanking the perineal zone each comprise 5 printable POM spacer discs, a soft Shore-30A compliant elastic central backbone, and 3-channel antagonistic tendon routing verified against minimum bend-radius kinking limits (`R_min > 3 * r_pitch`), remaining clear of `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out zones.
2. **Counterbalanced Clamshell Canopy (`GasStrutBalancer`):** Circular pedestal base (`D = 1,060 mm`) housing an internal dual-mode diaper magazine and sealed waste bin, topped by a rear-hinged arched canopy balanced by twin outboard gas struts (`<= 25 N` handle effort).
3. **Dual Fail-Closed Mechanical UV Sanitization Shutter Interlocks:** A recessed empty-cycle UV sanitization lamp bay inside the canopy crown (bioburden reduction unmeasured) sits behind an opaque spring-closed sliding aluminum shutter blocked by **two independent physical 3D B-Rep steel cams**:
   - **Canopy-Hinge Cam:** Physically blocks the shutter closed whenever `canopy_open_deg > 0.5°`.
   - **Under-Bed Weight-Scale Cam:** Physically blocks the shutter closed whenever `bed_occupancy_kg > 0 kg`.

## Dual Diaper Operating Modes

- `standard_tabbed` (6 active DOF): Compliant silicone micro-gripper tip on the rear continuum arm and friction retainers in the lower magazine.
- `indexed_cassette` (4 active DOF): Single-cam wing-presser tip on the rear continuum arm and registration rails in the lower magazine.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m09
uv run --extra cad --extra geom diaper-cad sweep --machine m09
uv run --extra cad --extra geom diaper-cad build --machine m09
```
