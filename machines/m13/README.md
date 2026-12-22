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

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `102` / `101` solids (`59.92 kg` total; `3.916 kg` moving in occupant zone; `3 -> 2` active DOF, `0` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `0/3` phantom sizes (`15/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m13` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 29 | 34.793 | `bed_drain_rim_foot`, `bed_drain_rim_front`, `bed_drain_rim_head`, `bed_drain_rim_rear`, ... (+25 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 26 | 1.641 | `carm_trunnion_roller_1`, `carm_trunnion_roller_2`, `carm_trunnion_roller_3`, `carm_trunnion_roller_4`, ... (+22 more) |
| Modeled COTS Hardware, Bearings & Drives | 36 | 21.825 | `carm_rear_counterweight`, `carm_orbital_drive_motor`, `carm_orbital_drive_pulley`, `carm_orbital_motor_bracket`, ... (+32 more) |
| Soft Contact, Elastomers & Consumables | 11 | 1.658 | `bed_containment_bolster_front`, `bed_containment_bolster_rear`, `bed_elastomer_mattress`, `carm_rear_park_detent_bumper`, ... (+7 more) |
| **Total Modeled CAD Assembly** | **102** | **59.917** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M8x25 SHCS + frame bolts (rear pedestal & chassis) | 48 | No (`cad_modeled: false`) |
| 7206B angular-contact trunnion bearings (main C-arm pivot) | 2 | No (`cad_modeled: false`) |
| V-groove Delrin guide rollers (orbital arc follower carriage) | 4 | No (`cad_modeled: false`) |
| HTD-5M drive belt + flanged timing pulley (orbital drive) | 1 | No (`cad_modeled: false`) |
| M10 counterweight clamp studs + Shore-70A rear detent bumper | 1 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Assemble table chassis, hollow rear pedestal base, pocketed bed deck, and lower sealed waste pail bay.
- 2. Fit angular-contact trunnion bearing housing, orbital drive timing pulley, NEMA-23 drive bracket, and rear elastomer detent bumper.
- 3. Mount curved aluminum C-arm rail, bolted steel rear static counterweight (verifying negative net gravity torque), and V-roller carriage.
- 4. Attach spring-limited radial plunge head with 12 N magnetic breakaway collar, wipe-web cassette, and rear diaper magazine.
- **Serviceability:** Only 2 active DOF in indexed_cassette mode (3 in standard_tabbed); entire C-arm parks behind the bed for unobstructed access.

<!-- END SUB-BOM DOSSIER -->
