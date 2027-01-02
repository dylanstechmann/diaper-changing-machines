# 2D True-Polygon CNC/Laser Sheet Nesting & FDM Build-Plate DFM Rollup (`10/10` Residential + `BTP-RIG`)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. Every cut-sheet nest and FDM build-plate layout below is a **deterministic Shapely true-polygon simulation/DFM study pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: "unmeasured"`, `bench_measurements: []`, zero currency/pricing).

## 1. Portfolio Nesting Totals

- **Packs Nested:** `10/10` Residential Bench Packs + Universal `BTP-RIG`
- **Total CNC/Laser DXF Plates Nested:** **`193`** onto **`110`** standard workshop stock blanks (`0` overlaps verified, `38.633 m^2` raw blank area, `44.1%` mean true-polygon utilization)
- **Total `<= 250 mm` Printable STLs Packed:** **`251`** onto **`48`** Prusa-class `250 x 210 mm` FDM build plates (`5.0 mm` brim clearance, `2.0 mm` border)
- **Kerf & Process Rules:** `4.0 mm` CNC/waterjet kerf + `6.0 mm` edge border (metals, birch ply, POM, thick gauges); `2.5 mm` laser/knife kerf + `5.0 mm` edge border (`<= 4.0 mm` PETG/silicone).

## 2. Per-Machine Sheet Nesting & FDM Build-Plate Matrix

| Pack | DXF Plates | Material Gauges | CNC/Laser Stock Sheets | Sheet Utilization (%) | Raw Blank Area (m^2) | FDM Parts Packed | `250x210` FDM Plates | Overlaps | Status |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **M11** | `18` | `9` | `11` | `44.6%` | `6.199` | `41` | `6` | `0` | `PASS` |
| **M12** | `18` | `9` | `9` | `49.9%` | `3.534` | `17` | `4` | `0` | `PASS` |
| **M14** | `19` | `11` | `11` | `44.4%` | `3.133` | `26` | `6` | `0` | `PASS` |
| **M05** | `19` | `10` | `10` | `49.5%` | `5.569` | `14` | `3` | `0` | `PASS` |
| **M02** | `14` | `9` | `9` | `20.7%` | `1.926` | `15` | `3` | `0` | `PASS` |
| **M08** | `19` | `13` | `13` | `28.2%` | `3.877` | `26` | `6` | `0` | `PASS` |
| **M06** | `16` | `8` | `8` | `22.5%` | `1.092` | `11` | `3` | `0` | `PASS` |
| **M13** | `20` | `13` | `13` | `39.0%` | `3.403` | `24` | `5` | `0` | `PASS` |
| **M01** | `22` | `12` | `13` | `51.0%` | `4.822` | `31` | `5` | `0` | `PASS` |
| **M03** | `19` | `8` | `8` | `59.1%` | `4.628` | `24` | `4` | `0` | `PASS` |
| **BTP-RIG** | `9` | `5` | `5` | `22.5%` | `0.450` | `22` | `3` | `0` | `PASS` |

## 3. Reproduction & Zero-Dependency Verification

```bash
# Verify committed nesting summary & Markdown parity (zero third-party deps):
PYTHONPATH=src python3 -m diaper_machines.dfm_ledger --check

# Export nested multi-layer R2010 cut-sheet DXFs for one machine (e.g. M11):
uv run --extra cad --extra geom diaper-cad nest --machine m11
```
