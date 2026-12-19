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

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `113` / `113` solids (`78.02 kg` total; `11.975 kg` moving in occupant zone; `6 -> 4` active DOF, `1` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m09` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 10 | 61.289 | `neopod_arched_canopy_shell`, `neopod_mag_follower_plate`, `neopod_mag_magazine_housing`, `neopod_waste_sealed_waste_pail`, ... (+6 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 22 | 1.405 | `cont_front_spacer_disc_1`, `cont_front_spacer_disc_2`, `cont_front_spacer_disc_3`, `cont_front_spacer_disc_4`, ... (+18 more) |
| Modeled COTS Hardware, Bearings & Drives | 68 | 8.677 | `canopy_hinge_arm_left`, `canopy_hinge_arm_right`, `canopy_hinge_bracket_left`, `canopy_hinge_bracket_right`, ... (+64 more) |
| Soft Contact, Elastomers & Consumables | 13 | 6.651 | `neopod_contoured_mattress`, `cont_front_backbone_seg_1`, `cont_front_backbone_seg_2`, `cont_front_backbone_seg_3`, ... (+9 more) |
| **Total Modeled CAD Assembly** | **113** | **78.022** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 SHCS + M4 brass inserts (pedestal & canopy ribs) | 52 | No (`cad_modeled: false`) |
| 0.8 mm braided UHMWPE/steel continuum drive tendons (6x) | 6 | No (`cad_modeled: false`) |
| 608-2RS bearings (canopy rear hinge & tendon winch shafts) | 8 | No (`cad_modeled: false`) |
| Dual canopy gas struts + 10 mm ball-stud clevises | 2 | No (`cad_modeled: false`) |
| Calibration compression springs (occupancy weight-scale UV cam) | 4 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble pocketed circular pedestal base, service bay, waste pail cradle, and 6-drum continuum tendon winch manifold.
- 2. Install occupancy weight-scale cam plate and canopy-hinge cam linkage driving dual fail-closed mechanical UV shutter locks.
- 3. Mount counterbalanced clamshell canopy on rear pillow-block hinge shaft and gas-strut clevis brackets.
- 4. Thread twin 3-tendon Shore-30A silicone + POM-disc continuum arms, install wipe-web cassette, and verify UV shutter lockout.
- **Serviceability:** Dual independent steel cams physically block UV shutter opening if canopy > 0.5 deg or bed_occupancy_kg > 0 kg.

<!-- END SUB-BOM DOSSIER -->
