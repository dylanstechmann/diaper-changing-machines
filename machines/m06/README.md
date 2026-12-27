# M06 — Portable Hard-Shell TravelSuitcase Changer

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M06 resolves the conceptual geometry issues in the static `.blend` study (oversized `900 x 600 mm` shell and `-25 mm` floor-clipping leg) into a true dual-state portable assembly:

1. **Verified IATA Carry-On Stowed Envelope (`<= 560 x 360 x 230 mm`):** Exact 3D B-Rep stowed bounding box (`538 x 359 x 213 mm`) with flush front luggage carry handle, dual snap latches, exterior rear full-width clamshell hinge, and single-component physical connectivity in both stowed and deployed poses.
2. **Four Two-Stage Folding & Telescoping Legs + Diagonal Locking Struts:** Cylindrical under-chassis trunnion pivots fold the four telescoping aluminum legs flat beneath the shell with zero floor clipping (`deployed_zmin_mm >= 0 mm`), deploying sequentially and bracing via four diagonal mechanical locking struts.
3. **Slotted Telescoping Bed Wings & Dedicated Rear-Channel Assist Arm:** Twin head and foot bed extension wings slide smoothly out through cut pass-through slots in the lower shell, while a 2-link corner wipe-web assist arm nests cleanly inside a dedicated rear stow channel behind the pad and rises strictly above `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out envelopes before swinging across the perineal zone.

## Dual Diaper Operating Modes

- `standard_tabbed` (4 active DOF): Dual elastic diaper retention pockets inside the clamshell lid organizer.
- `indexed_cassette` (3 active DOF): Slim lid-mounted indexed-cassette diaper alignment channel.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m06
uv run --extra cad --extra geom diaper-cad sweep --machine m06
uv run --extra cad --extra geom diaper-cad build --machine m06
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `75` / `74` solids (`12.44 kg` total; `0.433 kg` moving in occupant zone; `4 -> 3` active DOF, `3` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m06` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 14 | 8.367 | `assist_arm_corner_turret`, `assist_arm_link1`, `assist_arm_link2`, `lid_organizer_panel`, ... (+10 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 11 | 0.156 | `assist_arm_compact_wipe_head`, `assist_arm_wipe_spool_supply`, `assist_arm_wipe_spool_takeup`, `lid_std_diaper_pocket_1`, ... (+7 more) |
| Modeled COTS Hardware, Bearings & Drives | 35 | 3.110 | `assist_arm_elbow_pin`, `assist_arm_telescoping_mast`, `telescoping_bed_wing_foot`, `telescoping_bed_wing_head`, ... (+31 more) |
| Soft Contact, Elastomers & Consumables | 15 | 0.803 | `assist_arm_wipe_roller`, `suitcase_center_pad`, `suitcase_center_pad_riser`, `leg_outrigger_foot_left_front`, ... (+11 more) |
| **Total Modeled CAD Assembly** | **75** | **12.436** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M4x10 stainless screws + locknuts (shell hinges & latches) | 32 | No (`cad_modeled: false`) |
| Spring-loaded stainless detent lock pins (4 splayed telescoping legs & 4 fold-out Y-outriggers) | 16 | No (`cad_modeled: false`) |
| 608ZZ luggage caster bearings + telescoping handle detents | 4 | No (`cad_modeled: false`) |
| 12V LiFePO4 pack BMS + inline blade fuse (unmeasured hardware) | 1 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Fit recessed luggage caster wheels, telescoping pull handle, corner bumpers, and snap latches onto hard-shell base.
- 2. Mount four -14 deg splayed folding telescoping aluminum legs with diagonal locking struts, lower fold-out telescoping Y-stabilizer outriggers, and spring detent lock pins.
- 3. Install pocketed carry-on bed deck, slotted slide-out head/foot extension wings, and rear lid hinge knuckles.
- 4. Fit corner rear-channel wipe-web assist arm with passive spring return and compact travel wipe roller.
- **Serviceability:** Folds into IATA carry-on envelope (<= 560x360x230 mm) with stowed outriggers tucked flush; wide splayed + outrigger deployed stance clears >= 100 N lateral bump.

<!-- END SUB-BOM DOSSIER -->
