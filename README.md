# Diaper-Changing Machines - Concept Designs

10 automated, hands-free diaper-changing machine concepts modeled in Blender (via blender-mcp + Python scripting).

This is a personal hobby and learning project, developed with assistance from AI tools. These are visual concept studies, not fabricated or tested machines.

## Designs

| File | Name | Type | Intended cost tier | Key features |
|------|------|------|------|--------------|
| M01_gantry.blend | Gantry Changer | Stationary | Mid-high | Overhead CNC gantry, gripper/wipe/spray/dryer tool head, supply cartridge, waste chute |
| M02_changepod.blend | ChangePod | Portable | Mid | Clamshell, internal arm, jets, battery, carry handle |
| M03_robonanny.blend | RoboNanny | Stationary | High | Dual articulated robotic arms, vision bar, tool rack |
| M04_carousel.blend | Diaper Carousel | Commercial | Premium | Rotary 4-station throughput |
| M05_wallmount.blend | WallMount FoldAway | Home | Low-mid | Murphy-style fold-down, gas struts, wall-mounted assist arm |
| M06_travelsuitcase.blend | TravelSuitcase | Ultra-portable | Low | Suitcase-sized, folding legs/arm, luggage wheels, 12V |
| M07_multibay.blend | MultiBay Home Station | Home | Mid-high | 4 bays, one shared rail robot services each in sequence |
| M08_semiauto.blend | SemiAuto Budget Table | Home | Lowest | Purely mechanical: conveyor pad, foot-pedal clamp, gravity magazine |
| M09_neopod.blend | NeoPod Premium | Home flagship | Expensive | Futuristic egg pod, soft-robotics tentacle arms, UV sanitize, glow accents |
| M10_conveyor.blend | Conveyor Tunnel | Commercial | Expensive | Linear conveyor: load > remove > clean/dry > apply |

## Files

- `M01..M10_*.blend` - individual machine files (each machine in its own collection, centered at origin)
- `showroom.blend` - all 10 machines assembled as collection instances (2 rows of 5) with stage + lighting
- `renders/` - EEVEE preview renders per machine + group shots

The concepts explore gantry, robot-arm and mechanical-assist layouts, spanning intended budget to premium tiers and portable to commercial formats. Feasibility and cost have not been validated.

## Parametric CAD study

[cad-studies/m01-gantry](cad-studies/m01-gantry) preserves the AI-assisted
CadQuery gantry study originally used to develop the machine-cad-agent tooling.
It includes its source, pinned Docker runtime, geometric tests, and generated
preview. Run its local CLI from that subfolder. The study checks 21 nominal
solids and sampled carriage motion; it is not a complete changing machine.
Reports include the full nominal carriage envelope for comparing layouts digitally.

## Open-Source Multi-Machine Parametric CAD, Mechanism & MuJoCo Simulation Platform (`M01`–`M14`)

> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. All parametric CAD builds, mechanism syntheses, MuJoCo 4.1.0 physics rollouts, and scorecards below are **agent-run simulation analyses pending owner review** (`simulation_only: true`, `physical_operation_authorized: false`, `manufacturing_release: false`, `human_review_required: true`, `ordinary_task_benchmarks_accepted_as_proof: false`). None of these machines have been fabricated, physically safety-tested, or evaluated for clinical or infant use.

Building alongside the preserved `.blend` concepts (`M01`–`M10`) and the untouched `cad-studies/m01-gantry/` pilot, the root Python package (`src/diaper_machines/`) deepens all 10 normalized catalog concepts plus 4 clean-sheet non-humanoid explorations (`M11`–`M14`) on a 100% open-source geometry and simulation stack:

- **14 Parametric Machine Studies (`M01`–`M10` Normalized + `M11`–`M14` Clean-Sheet):**
  - **`M01`–`M10`** normalize the original Blender concept geometries into full multi-phase CadQuery B-Rep assemblies backed by 8 shared mechanical subsystems (`src/diaper_machines/subsystems/`), resolving scale, reach, floor-clip, and floating-part anomalies while keeping all source `.blend` files strictly untouched.
  - **`M11` Under-Bed 3-Cassette Lift-Shuttle:** Zero overhead moving mass (`0.00 kg`), seamless contoured elastomer bed with an already-open perineal service window (no closing rigid shear slats), 100% under-deck 3-cassette shuttle (Peel/Seal, Wash-Wipe-Dry, Pre-Spread Apply), calibrated `<= 10 N` magnetic elevator coupling, and downward gravity + spring power-loss retraction.
  - **`M12` Soft-Pneumatic Bladder + Base-Driven 5-Bar Parallel Frame:** 3-chamber silicone hip-lift bladders capped at `<= 5 kPa` (`4.5 kPa` nominal) paired with twin rear hollow `Ø12 × Ø8 mm` `6061-T6` aluminum torque tubes (`~0.57 kg` exposed overhead moving mass), rear ASTM-F2057 wall anti-tip brackets + tilt-and-roll wheels (`719.5 mm <= 760 mm` doorway pass), and a base-mounted planar 5-bar parallel linkage driving an ultra-lightweight (`73 g` B-Rep) foam-shrouded breakaway head.
  - **`M13` Counterbalanced 2-DOF Orbital C-Arm:** Single stationary pedestal bearing supporting a gravity-counterbalanced curved orbital rail (`2` active DOF in `indexed_cassette`, `3` in `standard_tabbed`) that passively swings clear to its rear detent bumper on power loss.
  - **`M14` Co-Designed Zero-Electronics Mechanical Assist Cassette Cradle:** Compact tabletop purely mechanical aid (`0` motors, `0` controllers, `0.00 kg` overhead moving mass, `<= 8.5 N` spring-capped wrap-wings, foot-treadle one-way ratchet wipe-web cassette, and parallel-jaw handles) serving both as a standalone caregiver aid and as the shared fixture for humanoid-vs-non-humanoid comparison.
- **Dual Diaper Interface Modes & Fail-Closed Exports:** Every machine validates both off-the-shelf `standard_tabbed` diapers and pre-clipped `indexed_cassette` alignment cartridges with AABB-pruned cached B-Rep collision checking, adaptive trajectory subdivision, head/torso keep-out exclusions (`newborn_p05`, `nominal_12m`, `toddler_p95`), DXF linkage/ratchet/Geneva profile exports, fail-closed STEP/STL gating, and headless `prusa-slicer` printability verification.
- **Interactive 3D `<model-viewer>`, Bench-Pack, Safety-Wiring & Home-Fit Explorer (`web/index.html`):** Offline-safe static 4-tab browser workstation built on vendored Apache-2.0 Google `<model-viewer>` (`web/vendor/`), `web/gallery-manifest.json`, tracked vector safety schematics (`web/schematics/`), and `scripts/build_gallery.py` (with light/dark theme toggle, Home-Fit Tier A/B/C catalog filters, multi-phase 3D scrubber + keep-out overlay + interactive **Exploded 3D (G1–G6)** GLB subassembly viewer across all `7/7` Tier A packs, interactive dossiers for all `7/7` Tier A bench-prototype packs, the 14-machine + `REF-H1`/`REF-H2` analytical humanoid comparison scorecard, and a **Safety Wiring & Test Rig** tab showcasing the `M11`/`M12`/`M14` dual-channel safety schematics, single-fault FMEA, and interactive 3D `BTP-01`–`BTP-08` bench-test qualification rig). Binary GLB and orthographic PNG outputs under `web/assets/` are excluded from Git (`.gitignore`) to keep the repository lightweight; run `scripts/build_gallery.py` locally to materialize them (or `--sync-metadata-only` under stock `python3` to refresh manifest metadata):
  ```bash
  uv run --extra cad --extra geom python scripts/build_gallery.py
  python3 -m http.server -d web 8080
  ```
- **MuJoCo 4.1.0 Dynamics, Fail-Safe Gauntlets & `mujoco.studio` Workspace (`src/diaper_machines/sim/`):**
  - Automated CadQuery -> `trimesh` / `manifold3d` -> MJCF compiler (`cad_to_mjcf.py`) enforcing `group="2"` zero-mass visuals, `group="3"` `<= 64`-vertex convex collision hulls preserving open perineal apertures, BOM-matched inertia tensors, and atomic staging/publish safety.
  - Composable non-mutating `MjSpec` safety-monitor rig + nonliving articulated phantom + compliant hinged-flap (and optional deformable `<flexcomp>`) diaper proxy running 6-scenario fail-closed gauntlets (`motors_off`, `powered_hold`, `nominal_cycle`, multi-axis `perturbed_cycle`, `fault_mid_cycle_power_loss`, `fault_workspace_intrusion`) across all 14 machines × 3 phantom sizes (`42/42` runs, `252/252` scenarios PASS), including 8 machines with active `12 N` magnetic breakaway collars (`M01`, `M03`, `M04`, `M07`, `M10`, `M11`, `M12`, `M13`).
  - Live Dear ImGui + ImPlot `mujoco.studio` sidecar plugins (`src/diaper_machines/sim/studio/`) covering all 14 machines (`M01`–`M14`, grouped by archetype with live compiled mass, actuator count, breakaway status, and phantom yaw telemetry) and headless `MUJOCO_GL=osmesa` 6-panel turntable keyframe sheets (`renders_and_audit.py`).
- **Stdlib-Validated Machine Profiles, Hardware Sub-BOMs, Evidence Ledgers & Cross-Morphology Benchmark:**
  - Per-machine profiles, reconciled procurement/hardware sub-BOMs, dossier READMEs, and honest Stage-2 subsystem evidence ledgers live at `machines/m01..m14/{profile.json,sub-bom.json,subsystem-evidence.json,README.md}`, validated by zero-dependency stock `python3` (`src/diaper_machines/ledger.py`, `src/diaper_machines/sub_bom.py`). All physical protective functions (`pinch_force_limit`, `power_loss_retraction`, `e_stop_latency`, `scald_pressure_cutoff`, `uv_shutter_interlock`, `sanitization_barrier`) remain explicitly `unmeasured` on hardware, and unmodeled COTS fasteners/seals are explicitly marked `cad_modeled: false`.
  - Full cross-morphology comparison across all 14 machines (both diaper modes) plus two strictly analytical read-only humanoid reference rows (*Bare Humanoid* and *Humanoid + M14 Cassette Fixture*) and two-track residential Home-Fit scorecard (Automated Home vs. Zero-Electronics Aids + floating-base MuJoCo tip/slide/wall-anchor probes):
    - Cross-morphology scorecard: [`docs/NON_HUMANOID_BENCHMARK.md`](docs/NON_HUMANOID_BENCHMARK.md) (`machines/benchmark-summary.json`)
    - Residential Home-Fit scorecard: [`docs/HOME_FIT.md`](docs/HOME_FIT.md) (`machines/home-fit-summary.json`)
    - M11 Tier A Automated Home Champion bench-prototype engineering package (tolerance stack-ups, structural/backdrivability/fastener calcs, 6-group exploded drawings, 18 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M11_BENCH_PROTOTYPE.md`](docs/M11_BENCH_PROTOTYPE.md) (`machines/m11/bench-prototype-pack.json`)
    - M14 Tier A Zero-Electronics Home Aid bench-prototype engineering package (`0 W`, `19.7 kg` birch cradle + dresser C-clamps, torsion-spring & PTFE Bowden-ratchet calcs, 6-group exploded drawings, 19 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M14_BENCH_PROTOTYPE.md`](docs/M14_BENCH_PROTOTYPE.md) (`machines/m14/bench-prototype-pack.json`)
    - M05 Tier A Wall-Mount Fold-Away bench-prototype engineering package (`151 mm` stowed depth, NDS wood-stud lag-bolt withdrawal/shear schedule, single gas-strut failure analysis, 6-group deployed exploded drawings, 19 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M05_BENCH_PROTOTYPE.md`](docs/M05_BENCH_PROTOTYPE.md) (`machines/m05/bench-prototype-pack.json`)
    - M02 Tier A Portable Clamshell ChangePod bench-prototype engineering package (`21.7 kg` single-person carryable, `4S2P LiFePO4` vs. rejected LiPo battery screening, cantilevered head-leaf slide calcs, 6-group deployed exploded drawings, 14 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M02_BENCH_PROTOTYPE.md`](docs/M02_BENCH_PROTOTYPE.md) (`machines/m02/bench-prototype-pack.json`)
    - M08 Tier A Zero-Electronics Semi-Auto Mechanical Table bench-prototype engineering package (`0 W`, `744.2 mm` doorway pass, Grashof 4-bar `<= 25 N` stomp force-limiter catch, 16-tooth CNC POM-C vs. PLA Lewis tooth stress, 6-group exploded drawings, 19 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M08_BENCH_PROTOTYPE.md`](docs/M08_BENCH_PROTOTYPE.md) (`machines/m08/bench-prototype-pack.json`)
    - M06 Tier A Ultra-Portable TravelSuitcase bench-prototype engineering package (`12.4 kg` IATA carry-on `<= 560 x 360 x 230 mm`, `-14 deg` splayed legs + fold-out `±Y` outriggers lifting MuJoCo tip resistance to `128.9 N`, FAA `< 100 Wh` `4S1P LiFePO4` vs. rejected LiPo screening, dual bed-wing cantilever calcs, 6-group deployed exploded drawings, 16 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M06_BENCH_PROTOTYPE.md`](docs/M06_BENCH_PROTOTYPE.md) (`machines/m06/bench-prototype-pack.json`)
    - M12 Tier A Soft-Pneumatic + Base-Driven 5-Bar Parallel bench-prototype engineering package (completing `7/7` Tier A Home Champions / `123` CNC DXFs: `< 5 kPa` mechanical dead-weight relief manifold + brushless low-pressure blower vs. rejected compressor/PWM screening, hollow `Ø12 × Ø8 mm` `6061-T6` torque tubes cutting overhead moving mass to `~0.57 kg <= 0.75 kg`, `73 g` `8 N` breakaway head drop-energy screening, rear ASTM-F2057 wall anti-tip brackets + tilt wheels, 6-group exploded drawings, 18 multi-layer CNC DXFs & unmeasured `BTP-01`–`BTP-08` protocol): [`docs/M12_BENCH_PROTOTYPE.md`](docs/M12_BENCH_PROTOTYPE.md) (`machines/m12/bench-prototype-pack.json`)
    - Zero-Software Hardware Safety Schematics (`M11`, `M12`, `M14`) & Universal Parametric `BTP-01`–`BTP-08` Bench-Test Qualification Rig (`72` B-Rep solids, `12.7 kg` portable `3030`/`2020` clamp-on test bridge spanning `M11`/`M12`/`M14`, `9` multi-layer CNC DXFs, `18` PrusaSlicer STLs, `3` tracked vector SVG schematics, single-fault FMEA netlists, and `9/9` non-mutating MuJoCo 4.1.0 virtual rehearsals — hardware strictly `unmeasured`): [`docs/SAFETY_WIRING_AND_TEST_RIG.md`](docs/SAFETY_WIRING_AND_TEST_RIG.md) (`machines/btp-test-rig-summary.json`, `machines/{m11,m12,m14}/safety-wiring.json`)

### Quick Verification Commands

```bash
# 1. Zero-dependency stdlib unit tests, evidence ledgers, sub-BOMs, Home-Fit, all 7 Tier A bench packs, safety schematics & benchmark parity (stock python3)
python3 -m unittest discover -s tests/unit -v
PYTHONPATH=src python3 -m diaper_machines.ledger --check
PYTHONPATH=src python3 -m diaper_machines.sub_bom --check
PYTHONPATH=src python3 -m diaper_machines.home_fit --check
PYTHONPATH=src python3 -m diaper_machines.bench_pack --check
PYTHONPATH=src python3 -m diaper_machines.safety_wiring --check
PYTHONPATH=src python3 -m diaper_machines.benchmark.compare --check

# 2. Unified CLI (validate, dual-mode sweep, fail-closed build, benchmark check)
uv run --extra cad --extra geom diaper-cad list
uv run --extra cad --extra geom diaper-cad validate --machine m11
uv run --extra cad --extra geom diaper-cad sweep --machine m11
uv run --extra cad --extra geom diaper-cad benchmark --check

# 3. Parametric CAD, mechanism synthesis, CLI & stdio MCP integration suite
uv run --extra cad --extra geom --extra dev pytest tests/cad -v

# 4. Headless MuJoCo 4.1.0 compiler, static/physical audit, Studio GUI & gauntlets
MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim --extra dev pytest tests/sim -v
```

### Open-Source Software Credits

This hobby study builds on open-source software including [Blender](https://www.blender.org/), [CadQuery](https://github.com/CadQuery/cadquery) and Open CASCADE (OCP), [Shapely](https://shapely.readthedocs.io/), [SciPy](https://scipy.org/), [SymPy](https://www.sympy.org/), [CasADi](https://web.casadi.org/), [NLopt](https://nlopt.readthedocs.io/), [Trimesh](https://trimesh.org/), [Manifold3D](https://github.com/elalish/manifold), [ezdxf](https://ezdxf.readthedocs.io/), [CairoSVG](https://cairosvg.org/), [PrusaSlicer](https://github.com/prusa3d/PrusaSlicer), [MuJoCo](https://mujoco.org/) (`mujoco` & `mujoco.studio`), and Google [`<model-viewer>`](https://modelviewer.dev/).
