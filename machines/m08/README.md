# M08 — 100% Mechanical SemiAuto Budget Table

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Zero motors, zero electronics (`active_dof = 0`, `manual_dof = 3`). Not fabricated, physically tested, or approved for infant use.

## Engineering Upgrades Over the Blender Concept

Fixes the Blender blockout's floating `ClampPad` (`380 mm` above the conveyor belt) and clipping linkage rod:

1. **Full Physical Grashof 4-Bar Foot-Pedal-to-Bolster Linkage (`FourBarSynthesizer`):** Floor-anchored heel-hinged foot pedal + steel pull-rod with machined forked clevis rod-ends and coaxial steel clevis pins driving moving crank pin `A` of an exact Grashof crank-rocker (`L1=240, L2=72, L3=205, L4=155 mm`; `48 mm` Grashof margin; all printable links `<= 231 mm` for standard `250 mm` beds; transmission angle `62.1°–89.8° >= 40°` across the full `40°–95°` stroke; DXF-exported dog-bone links), coupled via a clevis-ended vertical steel pushrod from joint `B` up to an external bell-crank lever on the bored bolster pivot shaft actuating the soft under-thigh pelvic tilt bolster (`0°–18°`).
2. **One-Way Hand-Cranked Ratchet Conveyor Bed:** Hollow aluminum conveyor rollers over a flanged hollow aluminum bed platen and bored containment rails with an external 16-tooth POM ratchet wheel and rail-pinned anti-reverse pawl (DXF + printable study parts) preventing soiled liner back-feed, rotating clear of the tabletop edge across `360°`.
3. **Integrated Wipe-Web Cassette & Rear-Mounted Gravity Diaper Magazine:** Tabletop quick-release continuous wipe-web roller cassette seated flush on the right deck corner, plus a rear-cantilevered gravity pre-spread diaper magazine (`standard_tabbed` and `indexed_cassette` modes) mounted behind the rear containment rail so the head end stays 100% open and clear for `newborn_p05`, `nominal_12m`, and `toddler_p95` phantoms.
4. **Mechanical Cam Chute Interlock:** Floor-grounded under-table sealed waste bin tied to the front floor tie rail, with a flush-mounted inward-acting mechanical cam latch interlocking the waste chute odor flap to the cradle detent.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m08
uv run --extra cad --extra geom diaper-cad sweep --machine m08
uv run --extra cad --extra geom diaper-cad build --machine m08
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `104` / `104` solids (`41.17 kg` total; `0.000 kg` moving in occupant zone; `0 -> 0` active DOF, `3` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m08` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 27 | 31.350 | `containment_rail_front`, `containment_rail_rear`, `conveyor_bed_platen`, `manual_hand_crank_arm`, ... (+23 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 28 | 1.771 | `conveyor_anti_reverse_pawl`, `conveyor_oneway_ratchet_wheel`, `manual_hand_crank_grip`, `gravity_mag_escapement_shuttle`, ... (+24 more) |
| Modeled COTS Hardware, Bearings & Drives | 40 | 5.006 | `conveyor_pawl_torsion_spring`, `conveyor_roller_left_idler`, `conveyor_roller_pillow_cap_left_idler_front`, `conveyor_roller_pillow_cap_left_idler_rear`, ... (+36 more) |
| Soft Contact, Elastomers & Consumables | 9 | 3.043 | `conveyor_wipe_clean_belt`, `foot_pedal_pad`, `mechanical_thigh_tilt_bolster`, `glide_foot_left_front`, ... (+5 more) |
| **Total Modeled CAD Assembly** | **104** | **41.171** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x40 carriage bolts + locknuts (birch/aluminum table frame) | 32 | No (`cad_modeled: false`) |
| Flanged bronze sleeve bushings (8x12x10 mm, 4-bar & bolster pivots) | 10 | No (`cad_modeled: false`) |
| Stainless cotter/circlip retaining rings (clevis pins) | 12 | No (`cad_modeled: false`) |
| Extension return springs (foot pedal & ratchet anti-reverse pawl) | 2 | No (`cad_modeled: false`) |
| 608-2RS shielded bearings (conveyor roller axles) | 8 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble birch/aluminum table frame, floor tie rail, flanged hollow conveyor bed platen, and under-table waste bin guides.
- 2. Press bronze flanged bushings into 4-bar stanchions, assemble DXF Grashof 4-bar linkage, and install heel-hinged foot pedal.
- 3. Couple foot pedal to crank pin A and rocker pin B to bolster bell-crank via machined forked clevis rod-ends and coaxial steel pins.
- 4. Mount hollow conveyor rollers in pillow-block caps, fit 16-tooth POM ratchet wheel + spring-loaded pawl, wipe-web cassette, and cam chute latch.
- **Serviceability:** Zero electronics / zero motors enable complete manual spray/wipe washdown and simple hand-tool maintenance.

<!-- END SUB-BOM DOSSIER -->
