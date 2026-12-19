# M14 — Co-Designed Zero-Electronics Mechanical Assist Cassette Cradle

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M14 is a compact, tabletop, **zero-electronics (`0` motors, `0` sensors, `0` controllers)** mechanical assist cradle designed both as a standalone caregiver aid and as a shared mechanical fixture for Wave 4 humanoid-vs-non-humanoid benchmarking:

1. **Compact Tabletop Contoured Cradle (`<= 360 mm` Height):** A washdown contoured PU foam changing pad with an open contoured perineal drop aperture and sealed slide-out waste drawer equipped with a mechanical drawer-presence interlock cam.
2. **Curved Spring-Loaded Wrap-Wings (`<= 12 N` Spring Force Ceiling):** Dual curved ergonomic wrap-wings flank the diaper cradle on low-force torsion springs, passively staging and holding the fresh diaper flat or folding tabs upward without pinching or motor drives.
3. **Foot-Actuated Continuous Wipe-Web Roller:** A side-mounted mechanical foot pedal linked via a shielded Bowden conduit and 14-tooth one-way ratchet advances fresh continuous wipe web (`38 mm` per press) one-handed while keeping soiled wipes sealed on the take-up spool.

## Dual Diaper Operating Modes

- `standard_tabbed`: Compliant elastomer tab-holding clips on the curved wrap-wings.
- `indexed_cassette`: Deterministic bayonet registration pins on the wrap-wings aligning pre-indexed diaper cartridges.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m14
uv run --extra cad --extra geom diaper-cad sweep --machine m14
uv run --extra cad --extra geom diaper-cad build --machine m14
uv run --extra cad --extra geom python scripts/build_m14_bench_pack.py
```

## Bench-Prototype Engineering Package

- Detailed tolerance stack-ups (`TS-01`–`TS-06`), Baltic birch deck / Shigley torsion-spring / PTFE Bowden-ratchet / rear dresser C-clamp / fastener calculations, zero-electronics mechanical power-flow schematic, and unmeasured hardware bench-test protocols (`BTP-01`–`BTP-08`): [`docs/M14_BENCH_PROTOTYPE.md`](../../docs/M14_BENCH_PROTOTYPE.md) | [`bench-prototype-pack.json`](bench-prototype-pack.json).

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `85` / `85` solids (`19.72 kg` total; `0.000 kg` moving in occupant zone; `0 -> 0` active DOF, `3` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m14` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 18 | 13.171 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+14 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 26 | 2.528 | `assist_cradle_contoured_saddle`, `assist_cradle_tab_micro_clamp_front_a`, `assist_cradle_tab_micro_clamp_front_b`, `assist_cradle_tab_micro_clamp_rear_a`, ... (+22 more) |
| Modeled COTS Hardware, Bearings & Drives | 26 | 2.227 | `wrap_wing_torsion_spring_front`, `wrap_wing_torsion_spring_rear`, `bowden_bulkhead_ferrule_lower`, `bowden_bulkhead_ferrule_upper`, ... (+22 more) |
| Soft Contact, Elastomers & Consumables | 15 | 1.795 | `bed_aperture_soft_collar`, `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, ... (+11 more) |
| **Total Modeled CAD Assembly** | **85** | **19.720** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M5x16 stainless SHCS + brass heat-set inserts (tabletop frame) | 34 | No (`cad_modeled: false`) |
| Silicone non-slip tabletop foot pads + edge lip bumpers | 4 | No (`cad_modeled: false`) |
| Calibrated stainless torsion springs (<=8.5 N wrap-wing ceiling) | 2 | No (`cad_modeled: false`) |
| 1.5 mm stainless Bowden cable + lined housing + bulkhead ferrules | 1 | No (`cad_modeled: false`) |
| Drawer slide guides + 14-tooth ratchet pawl return spring | 2 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble compact tabletop chassis with non-slip foot pads, slide-out waste drawer rails, and aperture-preserving pocketed deck.
- 2. Fit curved wrap-wings with torsion-spring hinge barrels (<=8.5 N cap) and dual caregiver / parallel-jaw humanoid handles.
- 3. Route Bowden cable through bulkhead ferrules from floor foot-treadle to 14-tooth one-way wipe-web ratchet cassette.
- 4. Seat seamless removable washdown elastomer cradle and verify slide-out waste drawer presence-interlock cam.
- **Serviceability:** Zero electronics, <=360 mm tabletop height; cradle, wipe-web cassette, and sealed waste drawer all detach for sink/dishwasher cleaning.

<!-- END SUB-BOM DOSSIER -->
