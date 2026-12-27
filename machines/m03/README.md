# M03 — RoboNanny Stationary Bench with Dual 5-DOF Arms & Magnetic Tool Dock

> **Status:** Personal hobby and AI-assisted parametric CAD concept study (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`). Not fabricated, physically tested, or medical-device / infant-use approved.

## Non-Humanoid Architecture

M03 normalizes the stationary dual-arm nursery bench into a verified parametric kinematic assembly:

1. **Stationary Nursery Bench Cabinet:** Structural aluminum-tube bench frame (`1,261 × 683 × 1,540 mm` with rear upper hoop frame, rear ASTM-F2057 wall anti-tip brackets, recessed left-end doorway tilt wheels, and a removable CNC under-arm-bay washdown splash tray + 4 snap-on elastomeric joint splash collars for `medium`-tier washdown hygiene), three front drawer fascia panels, washdown contoured changing bed, and under-bench diaper magazine and sealed twist-bagger waste pail.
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

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `101` / `99` solids (`57.32 kg` total; `1.338 kg` moving in occupant zone; `10 -> 8` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 63v` convex collision hulls, available as Studio preset `m03` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 39 | 42.639 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+35 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 26 | 1.885 | `arm_front_elbow_splash_collar`, `arm_front_shoulder_splash_collar`, `arm_front_wipe_web_tool`, `arm_front_z_turret`, ... (+22 more) |
| Modeled COTS Hardware, Bearings & Drives | 29 | 11.218 | `arm_front_column_base_flange`, `arm_front_column_mast`, `arm_front_column_nema17_motor`, `arm_front_elbow_pin`, ... (+25 more) |
| Soft Contact, Elastomers & Consumables | 7 | 1.579 | `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, `foot_left_front`, ... (+3 more) |
| **Total Modeled CAD Assembly** | **101** | **57.322** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M6x20 SHCS + corner gusset fasteners (bench cabinet) | 44 | No (`cad_modeled: false`) |
| Ø32 mm flanged polymer sleeve bushings + TR8x8 leadscrews (twin Z-columns) | 4 | No (`cad_modeled: false`) |
| 608-2RS flanged shoulder/elbow pivot bearings (dual 5-DOF arms) | 8 | No (`cad_modeled: false`) |
| N52 breakaway magnets + kinematic V-groove balls (3-station dock) | 1 | No (`cad_modeled: false`) |
| 5/16 in x 3 in wall-stud lag screws + M8 wheel axles (anti-tip & doorway wheels) | 4 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble aluminum-tube nursery bench cabinet, underside-pocketed structural deck, rear ASTM-F2057 anti-tip brackets, left-end doorway tilt wheels, and under-bench waste pail bay.
- 2. Mount twin Ø32 mm vertical column lift housings, top NEMA-17 lift drives, flanged sleeve bushings, removable under-arm-bay washdown splash tray, and passive lift springs.
- 3. Assemble DXF-cut front/rear SCARA arm links with flanged shoulder/elbow bearing housings, 4 snap-on elastomeric joint splash collars, and 12 N magnetic breakaway wrist.
- 4. Install 3-station magnetic tool dock with kinematic locator pins, washdown pad, and under-bench diaper magazine.
- **Serviceability:** Quick-change magnetic toolheads dock along the right rail; removable CNC under-arm-bay washdown splash tray and 4 snap-on elastomeric joint splash collars shield articulated seams; under-bench twist-bagger pail slides out from rear/front.

<!-- END SUB-BOM DOSSIER -->
