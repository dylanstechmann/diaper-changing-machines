# M03 — RoboNanny Stationary Bench with Dual 5-DOF Arms & Magnetic Tool Dock

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M03 normalizes the stationary dual-arm nursery bench into a verified parametric kinematic assembly:

1. **Stationary Nursery Bench Cabinet:** Structural aluminum-tube bench frame (`1,224 x 681 x 1,540 mm` with rear upper hoop frame), three front drawer fascia panels, washdown contoured changing bed, and under-bench diaper magazine and sealed twist-bagger waste pail.
2. **Dual 5-DOF Planar-Plus-Wrist Bench Arms (`Z + θ1 + θ2 + wrist_yaw + wrist_pitch`):** Twin rear-offset vertical column lifts carry dual-bore Z-turrets and DXF-cut SCARA-style Link 1 / Link 2 arms solved via exact closed-form analytic inverse kinematics (`< 0.001 mm` IK residual), with calibrated magnetic breakaway quick-change wrist collars (`arm_front` continuous wipe-web tool, `arm_rear` dual-mode diaper effector).
3. **Arm-to-Arm Anti-Collision & Magnetic Tool Dock:** A dedicated 3-station right-flank magnetic quick-change tool dock parks swappable heads cleanly, while workspace kinematics and 3D B-Rep collision validation enforce both arm-to-arm minimum separation (`>= 45 mm`) and full clearance from `newborn_p05`, `nominal_12m`, and `toddler_p95` head/torso keep-out zones.

## Dual Diaper Operating Modes

- `standard_tabbed` (10 active DOF): Dual micro-finger gripper palm on the rear 5-DOF arm and friction retainers in the lower magazine.
- `indexed_cassette` (8 active DOF): Single-stroke wing-presser cam tool on the rear 5-DOF arm and registration rails in the magazine.

## Run Locally

```bash
uv run --extra cad --extra geom diaper-cad validate --machine m03
uv run --extra cad --extra geom diaper-cad sweep --machine m03
uv run --extra cad --extra geom diaper-cad build --machine m03
```
