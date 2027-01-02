# Open-Source 3D Direct-Stiffness Frame FEA Verification (`10/10` Residential Frames)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All 3D direct-stiffness Euler-Bernoulli frame FEA results below are **computational pre-fabrication studies pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: "unmeasured"`, `bench_measurements: []`). Physical structural qualification strictly requires `BTP-07` (`557 N` static proof deadweight + dial indicator) and `BTP-08` (tip/wall-pull) bench measurements.

## 1. Solver Verification Against Exact Analytical Benchmarks

- **Solver Engine:** 6-DOF/node 3D Euler-Bernoulli direct-stiffness FEM (`scipy.sparse.linalg.spsolve`), global force equilibrium checked `< 1e-2 N` on every run.
- **Closed-Form Benchmark Parity:** **`PASS`** (max relative error **`3.96e-08`** across 3D axial/biaxial cantilever, simply-supported mid-span `PL^3/48EI`, and fixed-base portal sway `PH^3/24EI`).
- **Proof-Load Gate (`LC2`, `557 N` = `2.5x` Working):** All `10/10` residential frames achieve minimum combined von Mises yield safety factor **`>= 3.0x`**.

## 2. Coupled 3D Load-Case Matrix (`LC1` Working · `LC2` 557 N Proof · `LC3` 150 N Bump)

| Machine | Nodes / Beams | `LC1` Defl (mm) / `L/δ` | `LC2` (557 N) Defl (mm) | `LC2` Peak σ_vM (MPa) | `LC2` Min Yield SF | `LC3` (150 N) Drift (mm) | Max Support Rxn (N) | Governing Member (`LC2`) | Status |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
| **M11** | `20 / 27` | `0.290` (`L/4411`) | `0.300` | `5.09` | **`54.2x`** | `0.803` | `140.2` | `deck_rear_r` | `PASS` |
| **M12** | `18 / 25` | `0.274` (`L/3868`) | `0.230` | `4.41` | **`62.5x`** | `0.822` | `142.5` | `deck_rear_l` | `PASS` |
| **M14** | `14 / 19` | `0.160` (`L/5518`) | `0.106` | `1.02` | **`34.4x`** | `0.386` | `144.7` | `deck_rear_l` | `PASS` |
| **M05** | `14 / 19` | `1.910` (`L/471`) | `3.418` | `33.66` | **`11.0x`** | `1.238` | `243.7` | `hinge_bar_l` | `PASS` |
| **M02** | `14 / 19` | `0.035` (`L/19286`) | `0.049` | `3.97` | **`69.5x`** | `0.058` | `141.0` | `col_fl_hi` | `PASS` |
| **M08** | `14 / 19` | `0.307` (`L/3324`) | `0.126` | `0.77` | **`45.5x`** | `0.894` | `174.2` | `deck_rear_l` | `PASS` |
| **M06** | `14 / 15` | `0.100` (`L/5368`) | `0.192` | `7.47` | **`37.0x`** | `0.363` | `292.6` | `shell_f_r` | `PASS` |
| **M13** | `18 / 24` | `0.284` (`L/3588`) | `0.177` | `3.63` | **`76.0x`** | `0.715` | `143.4` | `deck_front_l` | `PASS` |
| **M01** | `19 / 29` | `0.239` (`L/4357`) | `0.182` | `3.73` | **`73.9x`** | `0.929` | `141.1` | `deck_rear_r` | `PASS` |
| **M03** | `18 / 25` | `0.290` (`L/4136`) | `0.324` | `4.66` | **`59.3x`** | `0.838` | `143.2` | `deck_front_r` | `PASS` |

## 3. Reproduction & Zero-Dependency Verification

```bash
# Verify committed 3D FEA summary & Markdown parity (zero third-party deps):
PYTHONPATH=src python3 -m diaper_machines.dfm_ledger --check

# Re-run 3D SciPy sparse frame FEA across all 10 residential frames:
uv run --extra cad --extra geom diaper-cad fea --machine all --write
```
