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
```
