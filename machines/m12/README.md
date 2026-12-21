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

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `92` / `91` solids (`49.65 kg` total; `0.570 kg` moving in occupant zone; `4 -> 3` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m12` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 29 | 37.606 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+25 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 19 | 1.400 | `m12_mag_escapement_shuttle`, `m12_mag_tab_retainer_finger_left`, `m12_mag_tab_retainer_finger_right`, `m12_waste_drop_chute_throat`, ... (+15 more) |
| Modeled COTS Hardware, Bearings & Drives | 30 | 8.391 | `transport_wheel_bracket_left`, `transport_wheel_bracket_right`, `transport_wheel_left`, `transport_wheel_right`, ... (+26 more) |
| Soft Contact, Elastomers & Consumables | 14 | 2.251 | `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, `foot_left_front`, ... (+10 more) |
| **Total Modeled CAD Assembly** | **92** | **49.648** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 SHCS + frame gussets (chassis & rear actuator tower) | 44 | No (`cad_modeled: false`) |
| 608-2RS flanged bearings (5-bar shoulder, elbow & wrist joints) | 10 | No (`cad_modeled: false`) |
| Stainless clevis pins + circlips (5-bar parallel clevis joints) | 6 | No (`cad_modeled: false`) |
| 12V centrifugal low-pressure blower + <=5.0 kPa brass relief valve | 1 | No (`cad_modeled: false`) |
| Silicone tubing + barbed quick-disconnect manifold fittings | 3 | No (`cad_modeled: false`) |
| 5/16 in x 3 in rear wall anti-tip stud lag bolts + M8 tilt-wheel shoulder axles | 4 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble chassis frame, ASTM-F2057 rear wall anti-tip brackets, recessed tilt-and-roll nursery wheels, hollow rear actuator/blower pedestal, and pocketed structural bed deck.
- 2. Mount low-pressure blower scroll, mechanical <=5 kPa pressure-relief valve body, and 3-chamber Shore-30A silicone hip-lift bladders.
- 3. Install rear base-mounted NEMA-23 shoulder motors, hollow 12x8 mm 6061-T6 vertical torque tubes, flanged bearing housings, and DXF 5-bar parallel links with clevis pins.
- 4. Attach ultra-light (<150 g B-Rep) foam-shrouded 8 N magnetic breakaway head, wipe-web cassette, and sealed under-bed waste bin.
- **Serviceability:** All motors sit behind the rear structural wall; silicone bladder pad wipes clean seamlessly and vents passively on power cut.

<!-- END SUB-BOM DOSSIER -->
