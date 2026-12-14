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
