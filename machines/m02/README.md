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
