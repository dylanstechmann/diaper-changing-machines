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
uv run --extra cad --extra geom python scripts/build_m05_bench_pack.py
```

## Bench-Prototype Engineering Package

- Detailed tolerance stack-ups (`TS-01`–`TS-06`), NDS-2018 wood-stud French-cleat lag-bolt withdrawal/shear schedule, dual gas-strut counterbalance & single-strut rupture analysis, hardware-first STO + deployed-table interlock schematic, and unmeasured hardware bench-test protocols (`BTP-01`–`BTP-08`): [`docs/M05_BENCH_PROTOTYPE.md`](../../docs/M05_BENCH_PROTOTYPE.md) | [`bench-prototype-pack.json`](bench-prototype-pack.json).

<!-- BEGIN SUB-BOM DOSSIER -->
## Sub-BOM, Hardware Schedule & Assembly Dossier

Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).

- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `69` / `68` solids (`44.43 kg` total; `0.713 kg` moving in occupant zone; `4 -> 3` active DOF, `1` manual DOF).
- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `3/3` phantom sizes (`18/18` scenarios PASS), `max 64v` convex collision hulls, available as Studio preset `m05` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.

### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)

| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |
|---|---:|---:|---|
| Fabricated Structural (CNC / Sheet / Tube / Ply) | 19 | 38.484 | `assist_arm_link1`, `assist_arm_link2`, `assist_arm_wrist_post`, `wall_disp_follower_plate`, ... (+15 more) |
| 3D-Printable Study Parts (PETG / POM, <=250 mm bed) | 16 | 0.324 | `arm_standard_tab_finger_a`, `arm_standard_tab_finger_b`, `assist_arm_rail_carriage`, `assist_arm_shaft_mount_bot`, ... (+12 more) |
| Modeled COTS Hardware, Bearings & Drives | 29 | 4.351 | `assist_arm_elbow_pin`, `assist_arm_lift_nema17_motor`, `assist_arm_shaft_stop_collar`, `assist_arm_shoulder_pin`, ... (+25 more) |
| Soft Contact, Elastomers & Consumables | 5 | 1.273 | `murphy_bolster_front_lip`, `murphy_bolster_rear_wall`, `murphy_elastomer_pad`, `arm_wipe_compliant_silicone_roller`, ... (+1 more) |
| **Total Modeled CAD Assembly** | **69** | **44.432** | Reconciled 100% with `profile.json` |

### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)

| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |
|---|---:|---|
| M8x70 structural wall-stud lag bolts + washers (French cleat) | 8 | No (`cad_modeled: false`) |
| 10 mm gas-strut ball-stud pins + retaining clips (dual struts) | 4 | No (`cad_modeled: false`) |
| 12 mm hardened hinge shaft + bronze sleeve bushings | 2 | No (`cad_modeled: false`) |
| 608-2RS SCARA elbow bearings + over-center stow detent spring | 4 | No (`cad_modeled: false`) |

### Assembly Sequence & Serviceability

- 1. Anchor wall cabinet frame and top/bottom French-cleat stud flanges to verified wall framing.
- 2. Assemble fold-down pocketed deck onto concealed POM anti-pinch barrel hinge shroud and bronze sleeve bushings.
- 3. Pin SciPy-balanced dual gas struts into machined wall and deck clevis brackets, verifying over-center stow detent.
- 4. Install right-rail vertical shaft, SK shaft supports, 2-link stowable SCARA arm, wipe-web cassette, and diaper rack.
- **Serviceability:** 151 mm stowed wall profile; concealed POM hinge shroud eliminates pinch gaps and unbolts for bushing inspection.

<!-- END SUB-BOM DOSSIER -->
