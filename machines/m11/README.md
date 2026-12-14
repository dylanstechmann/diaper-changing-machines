# M11 — Seamless Contoured Cradle + Under-Bed 3-Cassette Lift-Shuttle

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M11 is a clean-sheet non-humanoid flagship that eliminates overhead robotics entirely (`overhead_moving_mass_kg = 0.0`):

1. **Anti-Pinch Seamless Contoured Cradle:** A one-piece washdown closed-cell PU foam mattress (`860 × 460 mm`) with tapered side containment bolsters, a soft cam-elevated under-thigh pelvic tilt bolster (`0°–18°`) on twin bored pivot clevises, and an **already-open contoured perineal service window** (`165 × 175 mm` rounded stadium with soft elastomer collar — zero closing rigid trapdoor slats near skin), supported on twin longitudinal deck-support rails spanning the top pedestal frame.
2. **100% Under-Deck 3-Cassette Linear Shuttle (`z < z_pad`):** Twin hardened `22 mm` linear guide shafts bolted onto rail-height crossbeams (`<= 0.61 mm` Euler-Bernoulli deflection) index three quick-release washdown cassettes resting directly on the shuttle carrier stringers:
   - **Cassette A (Peel & Twist-Seal):** Open-center carrier frame with compliant dual side tab-peel rockers on bored clevis ears + baffled drop chute + concentrically pinned odor-flap interlock + twist-seal liner ring draining straight down through an unobstructed drop corridor into a removable lower-bay sealed pail.
   - **Cassette B (Wash-Wipe-Dry):** Side-by-side quick-release continuous wipe-web cassette (clean supply roll, drag brake, compliant silicone wiping roller, sealed soiled take-up roll with 14-tooth one-way ratchet pawl) + saddle-mounted gravity-head warm-mist spray bar & laminar warm air-knife duct.
   - **Cassette C (Pre-Spread Apply):** Contoured diaper cradle with upward-folding compliant wrap-wings fed from an under-deck pre-spread magazine.
3. **Passive Downward Power-Loss Retraction:** Twin synchronized side under-aperture elevator columns straddle the central waste-drop corridor and raise an open-center lifting fork (`<= 10 N` calibrated magnetic force-limiting couplings, `100 mm` verified safe lift limit) engaging only the indexed cassette. On power loss, gravity plus dual return springs pull the active stage **downward and away** from the occupant. All 10 motion-cycle phases are continuous (smooth vertical retraction precedes every horizontal shuttle index) and verified clear of `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out volumes.

## Dual Diaper Operating Modes

- `standard_tabbed` (5 active DOF): Articulated spring micro-clamp tab grippers on Cassette C wrap-wings and friction retainer lips in the magazine.
- `indexed_cassette` (4 active DOF): Deterministic registration bayonet pins on Cassette C wrap-wings and twin registration guide rails in the magazine, collapsing tab seating into a single cam fold.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m11
uv run --extra cad --extra geom diaper-cad sweep --machine m11
uv run --extra cad --extra geom diaper-cad build --machine m11
```
