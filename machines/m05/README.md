# M05 — Counterbalanced WallMount FoldAway + Stowable Assist Arm

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or approved for infant use.

## Engineering Highlights

1. **Slim Flush-Stowing Wall Cabinet (`<= 165 mm` Depth):** A `900 × 520 mm` deployed changing table (`900 mm` ergonomic working height) folds smoothly into a `1,080 × 151 × 1,080 mm` wall-mounted cabinet, with `stowed_wall_depth_mm` measured directly from the full 3D stowed B-Rep bounding box inside `kinematic_analysis`.
2. **B-Rep-Coupled SciPy Dual Gas-Strut Moment Balance (`GasStrutBalancer`):** Directly computes exact B-Rep volumetric mass (`~7.97 kg`, birch-ply lid/deck + closed-cell PU foam pad/bolsters) and exact 3D CG (`cg_radius = 267.4 mm`, `cg_normal = -10.1 mm`) of the folding table, then solves twin bolted telescoping gas struts (`~62.4 N` nominal extended force per strut, `142.9 mm` stroke) anchored via machined standoffs to both the cabinet sides and table deck edges — maintaining `<= 4.65 N` peak handle effort across the entire `0°–90°` fold arc (well below the `25 N` design limit) with a genuine over-center gas-strut stow detent (`-1.05 N·m` wall-closing torque at `0°`).
3. **Anti-Pinch Concealed Barrel Hinge:** Full-width cylindrical POM hinge guard shroud spanning between bored aluminum knuckles on rail-anchored hinge pillows, maintaining positive clearance across the entire `0°–90°` fold arc.
4. **Stowable Right-Rail 2-Link Planar SCARA Assist Arm:** Rides on a vertical linear guide shaft along the right wall rail — parked flush above the folded table when stowed (`<= 151 mm` depth), then descending and swinging a downward-facing compact wipe-web cartridge + dual-mode tab-assist effector directly over the perineal zone without ever crossing `newborn_p05`, `nominal_12m`, or `toddler_p95` head/torso keep-out envelopes.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m05
uv run --extra cad --extra geom diaper-cad sweep --machine m05
uv run --extra cad --extra geom diaper-cad build --machine m05
```
