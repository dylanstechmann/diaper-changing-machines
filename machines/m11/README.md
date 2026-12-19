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
uv run --extra cad --extra geom python scripts/build_m11_bench_pack.py
```

- **Bench-Prototype Engineering Package (Tolerance Stack-Ups, Structural/Fastener Loads, Exploded Drawings, 18 Multi-Layer DXFs & Unmeasured `BTP-01`–`BTP-08` Protocol):** [`docs/M11_BENCH_PROTOTYPE.md`](../../docs/M11_BENCH_PROTOTYPE.md) | [`bench-prototype-pack.json`](bench-prototype-pack.json)

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `151` / `151` solids (`65.93 kg` total; `0.000 kg` moving in occupant zone; `5 -> 4` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m11` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 55 | 47.944 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+51 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 43 | 2.397 | `bed_thigh_pivot_bracket_front`, `bed_thigh_pivot_bracket_rear`, `cass_c_apply_contoured_saddle`, `cass_c_apply_tab_micro_clamp_front_a`, ... (+39 more) |
| Modeled COTS Hardware, Bearings & Drives | 38 | 13.697 | `bed_thigh_tilt_pivot_shaft`, `transport_wheel_bracket_left`, `transport_wheel_bracket_right`, `transport_wheel_left`, ... (+34 more) |
| Soft Contact, Elastomers & Consumables | 15 | 1.896 | `bed_aperture_soft_collar`, `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, ... (+11 more) |
| **Total Modeled CAD Assembly** | **151** | **65.933** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 SHCS + 35 mm extrusion corner brackets (chassis) | 56 | No (`cad_modeled: false`) |
| SK22 shaft supports + LM22UU pillow blocks (twin 22 mm shuttle rails) | 8 | No (`cad_modeled: false`) |
| SFU1605 ballscrew / TR12 leadscrew + NEMA-23 shuttle drive | 1 | No (`cad_modeled: false`) |
| N52 magnetic breakaway elevator coupling kit (<=10 N cap) | 1 | No (`cad_modeled: false`) |
| Stainless compression springs (downward power-loss elevator retract) | 2 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Build 35 mm pedestal chassis, 2 mm aluminum cladding, drip pan, and aperture-preserving underside-pocketed structural deck.
- 2. Bolt twin 22 mm hardened shuttle shafts into SK22 end supports, install LM22UU shuttle carriage blocks and NEMA-23 leadscrew drive.
- 3. Assemble vertical elevator column with downward gravity + spring power-loss retraction and calibrated <=10 N magnetic coupling.
- 4. Drop in 3 dishwasher-safe modular cassettes (Peel/Seal, Wash-Wipe-Dry, Pre-Spread Apply), seamless open-aperture PU cradle, and sealed waste pail.
- **Serviceability:** 0.00 kg overhead moving mass; all 3 cassettes slide out from the front bay for washdown without disturbing the drive train.

<!-- END SUB-BOM DOSSIER -->
