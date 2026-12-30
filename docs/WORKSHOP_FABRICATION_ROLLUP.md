# Workshop Fabrication Stock & Shared Safety-COTS Rollup (`10/10` Residential + `BTP-01`–`BTP-08` Rig)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. This rollup aggregates parametric CAD BOMs, CNC/laser DXF cut lists, printable STL counts, and conceptual safety-hardware commonality strictly for digital comparison and workshop planning (**zero invented pricing or currency**).
>
> - `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`
> - `hardware_status: "unmeasured"` | `bench_measurements: []`

## 1. Portfolio Fabrication Totals

- **Residential Bench Packs Included:** `10/10` (`7` Tier A + `3` Tier B) + `1` Universal `BTP-01`–`BTP-08` Qualification Rig
- **Multi-Layer R2010 CNC/Laser DXF Plates:** **`193`** (`184` machine plates + `9` test-rig plates across `47` material/thickness gauges; `19` shared by `>= 2` packs)
- **PrusaSlicer-Verified Printable STLs (`<= 250 mm` bed):** **`251`** (`229` machine STLs out of `243` printable-flagged CAD parts + `22` rig fixtures; oversized `> 250 mm` pads/liners stay excluded from desktop FDM bed export)
- **Total Modeled B-Rep Solids (10 Machines + Rig):** **`1030`**

## 2. Per-Machine Fabrication Profile (`10/10` Residential + Universal Test Rig)

| Pack | Tier / Track | B-Rep Solids | CNC/Laser DXFs | Printable STLs | Modeled COTS | Fastener Qty | Est. Mass (kg) | OH Moving Mass (kg) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **M11** | Tier A (`automated_home`) | `151` | `18` | `41` | `38` | `100` | `65.93` | `0.000` |
| **M12** | Tier A (`automated_home`) | `92` | `18` | `17` | `30` | `88` | `49.65` | `0.570` |
| **M14** | Tier A (`zero_electronics_home`) | `85` | `19` | `26` | `26` | `56` | `19.72` | `0.000` |
| **M05** | Tier A (`automated_home`) | `69` | `19` | `14` | `29` | `68` | `44.43` | `0.713` |
| **M02** | Tier A (`automated_home`) | `45` | `14` | `15` | `16` | `44` | `21.66` | `0.463` |
| **M08** | Tier A (`zero_electronics_home`) | `104` | `19` | `26` | `40` | `62` | `41.17` | `0.000` |
| **M06** | Tier A (`automated_home`) | `75` | `16` | `11` | `35` | `70` | `12.44` | `0.433` |
| **M13** | Tier B (`automated_home`) | `102` | `20` | `24` | `36` | `88` | `59.92` | `3.916` |
| **M01** | Tier B (`automated_home`) | `130` | `22` | `31` | `35` | `100` | `68.81` | `7.643` |
| **M03** | Tier B (`automated_home`) | `101` | `19` | `24` | `29` | `96` | `57.32` | `1.338` |
| **BTP-RIG** | Universal (10/10 Fit) (`bench_qualification_fixture`) | `76` | `9` | `22` | `0` | `0` | `13.04` | `0.000` |

## 3. Shared Multi-Machine DXF Sheet & Plate Stock Gauges (`>= 2` Packs)

Ordering or nesting common stock thicknesses minimizes setup waste if prototyping multiple concepts alongside the universal `BTP-RIG`:

| Material | Thickness (mm) | Total Plates | Shared Across Packs |
|---|---:|---:|---|
| `aluminum_6061` | `3.0` | `2` | M02, M06 |
| `aluminum_6061` | `3.5` | `5` | M05, M02 |
| `aluminum_6061` | `4.0` | `2` | M08, BTP-RIG |
| `aluminum_6061` | `6.0` | `14` | M12, M08, M06, M13, M01, M03, BTP-RIG |
| `aluminum_6061` | `8.0` | `11` | M11, M12, M02, M08, M06 |
| `aluminum_6061` | `10.0` | `16` | M11, M12, M14, M02, M08, M13, M01, M03 |
| `aluminum_6061` | `12.0` | `14` | M12, M14, M05, M13, M01, M03, BTP-RIG |
| `aluminum_6061` | `14.0` | `8` | M11, M14, M05, M08, M01 |
| `aluminum_6061` | `16.0` | `7` | M12, M05, M13, M01, M03 |
| `aluminum_6061` | `18.0` | `4` | M11, M02, M06 |
| `aluminum_6061` | `24.0` | `4` | M11, M01 |
| `birch_ply` | `16.0` | `7` | M14, M03 |
| `petg` | `8.0` | `2` | M02, M06 |
| `pom_acetal` | `6.0` | `8` | M14, M05, M08, M13 |
| `silicone_shore30a` | `24.0` | `10` | M12, M14, M13, M01, M03 |
| `steel` | `4.0` | `4` | M02, M06 |
| `steel` | `10.0` | `5` | M12, M14, M13 |
| `steel` | `12.0` | `17` | M12, M14, M13, M01, M03 |
| `steel` | `14.0` | `3` | M08, M13 |

### 3b. Total DXF Plates by Material Family

| Material | Total DXF Plates |
|---|---:|
| `aluminum_6061` | `107` |
| `birch_ply` | `18` |
| `petg` | `8` |
| `pom_acetal` | `16` |
| `silicone_shore30a` | `12` |
| `steel` | `32` |

## 4. Shared Zero-Software Safety & Mechanical COTS Hardware Commonality

| Hardware Family | Machine Count | Machines | Hardware Status |
|---|---:|---|---|
| Dual-Channel Force-Guided Safety Relay (PNOZ-class STO) | `8/10` | M11, M12, M05, M02, M06, M13, M01, M03 | `unmeasured` |
| Dual-NC Positive-Opening Mushroom E-Stop | `8/10` | M11, M12, M05, M02, M06, M13, M01, M03 | `unmeasured` |
| Calibrated N52 Non-Shunted Magnetic Breakaway Collar/Wrist | `5/10` | M11, M12, M13, M01, M03 | `unmeasured` |
| Series 40 C Bimetallic Thermal Cutoff + 38 C Wax TMV | `2/10` | M11, M01 | `unmeasured` |
| 4.5 kPa Mechanical Brass Poppet Relief Valve (< 5 kPa) | `1/10` | M12 | `unmeasured` |
| Steel-Can LiFePO4 Pack + Independent 45 C NTC Hardware BMS | `3/10` | M12, M02, M06 | `unmeasured` |
| 0 W Zero-Electronics Purely Mechanical Guarantee | `2/10` | M14, M08 | `unmeasured` |
| ASTM-F2057 Wall Anti-Tip Brackets or Stud French Cleat | `6/10` | M11, M12, M05, M13, M01, M03 | `unmeasured` |
| CNC/FDM POM One-Way Anti-Reverse Wipe/Belt Ratchet | `6/10` | M11, M14, M05, M08, M13, M01 | `unmeasured` |
| Backdrivable Passive-Retract Linear/Belt Drive (SFU1204 / TR8x8 / HTD) | `5/10` | M11, M05, M13, M01, M03 | `unmeasured` |

## 5. Verification Command (Zero Third-Party Dependencies)

```bash
PYTHONPATH=src python3 -m diaper_machines.workshop_bom --check
```
