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
