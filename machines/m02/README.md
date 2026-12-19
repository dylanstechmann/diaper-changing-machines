# M02 — Portable Clamshell ChangePod with 3-Link Telescoping Rear-Track Arm

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M02 upgrades the portable clamshell pod concept by solving the original under-reaching arm and stowed-packing collision defects:

1. **Dual-State Clamshell Pod Envelope (`680 x 462 x 233 mm` Stowed):** Hard-shell white lower base on four rubber tabletop feet with ergonomic front carry ring, twin snap latches, exterior rear clamshell hinge, mint-teal canopy lid, and twin side-channel mechanical locking stays—verified as a single connected component in both stowed and deployed states.
2. **Slotted Slide-Out Head Extension Leaf:** A telescoping aluminum head leaf extends smoothly out through a cut slot in the left shell wall to support full infant body length without bloating the stowed travel box.
3. **Rear-Track 3-Link Telescoping Wipe-Web Arm:** A hardened rear linear traverse rail inside a dedicated rear stow channel carries a vertical elevation mast, DXF-cut Link 1, hollow Link 2 barrel, and concentric telescoping Link 3 wrist extension shaft (`>= 20 mm` reach margin across the entire pad width) rising cleanly above `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out envelopes.

## Dual Diaper Operating Modes

- `standard_tabbed` (5 active DOF): Dual compliant standard diaper retention clips inside the canopy supply liner.
- `indexed_cassette` (4 active DOF): Lid-mounted indexed-cassette diaper alignment channel.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m02
uv run --extra cad --extra geom diaper-cad sweep --machine m02
uv run --extra cad --extra geom diaper-cad build --machine m02
```

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `45` / `44` solids (`21.66 kg` total; `0.463 kg` moving in occupant zone; `5 -> 4` active DOF, `2` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m02` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 6 | 14.812 | `pod_head_extension_leaf`, `changepod_clamshell_lid`, `changepod_lower_base`, `pod_battery_pack_housing`, ... (+2 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 15 | 0.370 | `pod_front_latch_keeper_left`, `pod_front_latch_keeper_right`, `pod_lid_standard_tab_clip_1`, `pod_lid_standard_tab_clip_2`, ... (+11 more) |
| Modeled COTS Hardware, Bearings & Drives | 16 | 2.346 | `pod_head_leaf_slide_front`, `pod_head_leaf_slide_rear`, `pod_lid_hinge_shaft`, `pod_lid_locking_stay_left`, ... (+12 more) |
| Soft Contact, Elastomers & Consumables | 8 | 4.127 | `pod_changing_pad`, `pod_pad_support_pedestal`, `pod_lid_supply_liner`, `pod_rubber_foot_left_front`, ... (+4 more) |
| **Total Modeled CAD Assembly** | **45** | **21.655** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M4x12 stainless button-head screws + heat-set inserts | 28 | No (`cad_modeled: false`) |
| 6 mm stainless rear clamshell hinge pin + nylon washers | 2 | No (`cad_modeled: false`) |
| MGN9H miniature linear carriage + rail (rear arm track) | 1 | No (`cad_modeled: false`) |
| Telescoping arm return torsion/extension spring set | 2 | No (`cad_modeled: false`) |
| Over-center silicone-gasket toggle draw latches | 2 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Install hollow flanged pad support deck, head-leaf linear slide rails, and front toggle-latch catch plates inside lower shell.
- 2. Pin twin rear barrel hinge knuckles and folding mechanical lid stays linking upper clamshell lid to base.
- 3. Mount rear track NEMA-17 drive, linear rail carriage, and 3-link telescoping wipe-web arm with return springs.
- 4. Snap in washdown contoured pad and compact replaceable wipe-web cassette roller.
- **Serviceability:** Clamshell opens 95 deg for full wipe-down; telescoping arm stows cleanly in dedicated rear track channel.

<!-- END SUB-BOM DOSSIER -->
