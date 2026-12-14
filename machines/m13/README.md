# M13 — Counterbalanced 2-DOF C-Arm Orbital Arc Changer

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M13 minimizes active degrees of freedom and achieves guaranteed mechanical power-loss clearing through pure rigid-body static balance:

1. **Single Stationary Pedestal Bearing + Curved Orbital C-Arm (`OrbitalCArmDrive`):** One rear-mounted floor pedestal bearing trunnion guides an arched C-arm rail (`2 primary actuated DOF`: orbital sweep `θ` along the curved arc + spring-limited radial plunge stroke `r`) aligned over the perineal corridor, tracking body contour without multi-link overhead elbows.
2. **Gravity-Biased Counterweight & Passive Rear-Detent Return:** A heavy steel counterweight mounted on the rear/under-bed tail of the C-arm creates a verified negative restoring gravity torque across the entire orbital sweep (`net_gravity_torque < 0 N·m`), so on power loss the entire curved arm **passively swings up and away to its rear mechanical elastomer detent bumper** without software intervention.
3. **Force-Limited Radial Head & Under-Bed Supply/Waste:** A magnetic breakaway wrist collar and spring-return radial guide carry the continuous wipe-web and dual-mode effector strictly clear of `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out zones, while the lower shelf houses the diaper magazine and sealed twist-bagger waste pail.

## Dual Diaper Operating Modes

- `standard_tabbed`: Dual compliant tab-peel/fasten micro-clamps mounted to the radial C-arm head.
- `indexed_cassette`: Compact single-stroke indexed cam bar engaging deterministic diaper registration guides.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m13
uv run --extra cad --extra geom diaper-cad sweep --machine m13
uv run --extra cad --extra geom diaper-cad build --machine m13
```
