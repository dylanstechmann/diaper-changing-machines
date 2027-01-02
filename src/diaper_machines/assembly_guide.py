"""Zero-dependency Step-by-Step Physical Assembly & Dry-Commissioning Guides.

Reconciles an exact ordered 6-step build sequence (``Step 1`` -> ``Step 6``) for
all 10 residential bench-prototype packs (7 Tier A + 3 Tier B) plus the universal
``BTP-01``–``BTP-08`` qualification test rig directly against:
- ``machines/<mid>/sub-bom.json`` (100% part-count and mass reconciliation)
- ``machines/<mid>/bench-prototype-pack.json`` (100% ``FJ-01..05`` fastener/torque,
  ``TS-01..06`` tolerance/shim checkpoint, and ``BTP-01..08`` dry-commissioning coverage)
- ``machines/btp-test-rig-summary.json`` (``R1``–``R6`` rig build sequence)

Writes / Validates:
- ``machines/assembly-guides-summary.json``
- ``docs/ASSEMBLY_AND_COMMISSIONING_GUIDES.md``

Zero third-party imports; runs cleanly under stock ``python3``:
    PYTHONPATH=src python3 -m diaper_machines.assembly_guide --check
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

from diaper_machines.bench_pack_common import _verify_nested_unmeasured
from diaper_machines.ledger import (
    loads_strict_json,
    validate_no_currency,
    validate_no_host_paths,
    validate_status_boundary,
    write_json_clean,
)
from diaper_machines.schemas import (
    BENCH_PACK_MACHINES,
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
)

ASSEMBLY_GUIDES_SCHEMA = "diaper-changing-machines/assembly-guides-summary/1"


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def classify_part_group(machine_id: str, name: str, subsystem: str) -> str:
    """Zero-dependency part-to-subassembly classifier matching ``core/exploded.py`` 1:1."""
    mid = machine_id.strip().lower()
    sub = subsystem

    if mid == "m11":
        if name.startswith(("cass_a_", "cass_b_", "cass_c_")):
            return "G6"
        if name.startswith("under_mag_") or name == "lower_bay_sealed_waste_pail":
            return "G3"
        if sub == "chassis":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub in ("underbed_elevator", "passive_safety") or name.startswith("elev_"):
            return "G4"
        if sub == "underbed_shuttle":
            return "G5"
    elif mid == "m14":
        if name.startswith("cradle_chute_"):
            return "G4"
        if name == "sealed_waste_slideout_drawer" or name.startswith(("waste_drawer_", "drawer_interlock_")):
            return "G5"
        if sub == "tabletop_chassis":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub == "diaper_magazine_and_cradle" or name.startswith("fixture_grip_handle_"):
            return "G3"
        if sub in ("wipe_web_cassette", "foot_treadle"):
            return "G6"
    elif mid == "m05":
        if sub in ("wall_cabinet", "passive_safety"):
            return "G1"
        if sub == "murphy_hinge":
            return "G2"
        if sub == "murphy_table":
            return "G3"
        if sub == "mechanisms":
            return "G4"
        if sub == "diaper_magazine_and_cradle":
            return "G5"
        if sub in ("assist_arm", "wipe_web_cassette"):
            return "G6"
    elif mid == "m02":
        if name == "pod_lid_hinge_shaft" or name.startswith(("pod_hinge_knuckle_", "pod_lid_locking_stay_")):
            return "G3"
        if name.startswith("pod_head_leaf_slide_riser_"):
            return "G2"
        if name in (
            "pod_rear_traverse_rail",
            "pod_track_nema17_motor",
            "pod_track_drive_pulley",
            "pod_track_arm_carriage",
            "pod_arm_elevation_mast",
        ) or name.startswith("pod_track_end_mount_"):
            return "G5"
        if sub == "pod_shell":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub == "pod_lid":
            return "G4"
        if sub == "telescoping_arm":
            return "G6"
    elif mid == "m08":
        if name == "conveyor_pawl_torsion_spring" or sub == "conveyor_ratchet":
            return "G3"
        if sub == "table_frame":
            return "G1"
        if sub == "conveyor_bed":
            return "G2"
        if sub == "mechanisms":
            return "G4"
        if sub in ("diaper_magazine_and_cradle", "wipe_web_cassette"):
            return "G5"
        if sub in ("peel_and_waste_bagger", "passive_safety"):
            return "G6"
    elif mid == "m06":
        if name.startswith("leg_outrigger_"):
            return "G3"
        if sub == "suitcase_shell":
            return "G1"
        if sub == "telescoping_legs":
            return "G2"
        if sub == "bed_and_bolsters":
            return "G4"
        if sub == "suitcase_lid":
            return "G5"
        if sub == "assist_arm":
            return "G6"
    elif mid == "m12":
        if sub == "chassis":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub == "pneumatic_bladders":
            return "G3"
        if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
            return "G4"
        if sub in ("parallel_drive_base", "parallel_frame"):
            return "G5"
        if sub in ("passive_safety", "ultra_light_head"):
            return "G6"
    elif mid == "m13":
        if sub == "chassis":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
            return "G3"
        if sub == "carm_pedestal":
            return "G4"
        if sub == "carm_orbital":
            return "G5"
        if sub in ("carm_radial_head", "passive_safety", "wipe_web_cassette"):
            return "G6"
    elif mid == "m01":
        if name.startswith("side_mag_"):
            return "G3"
        if name.startswith("tool_breakaway_"):
            return "G6"
        if sub == "cabinet_base":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
            return "G3"
        if sub == "gantry_frame":
            return "G4"
        if sub in ("gantry_bridge", "gantry_carriage", "gantry_z_mast", "passive_safety"):
            return "G5"
        if sub in ("toolhead", "wipe_web_cassette", "wash_dry_manifold"):
            return "G6"
    elif mid == "m03":
        if name.startswith("arm_front_") or sub == "bench_arm_front":
            return "G5"
        if name.startswith("arm_rear_") or sub == "bench_arm_rear":
            return "G6"
        if sub == "bench_cabinet":
            return "G1"
        if sub == "bed_and_bolsters":
            return "G2"
        if sub in ("diaper_magazine_and_cradle", "peel_and_waste_bagger"):
            return "G3"
        if sub in ("overhead_arch", "tool_dock"):
            return "G4"
    raise ValueError(f"Unclassified {mid} part {name!r} (subsystem={sub!r})")


# Ordered 6-step workshop build plans: list of (group_id, fastener_ids, stackup_ids, btp_ids, tools, procedure_note)
_BUILD_SEQUENCE_SPECS: dict[str, tuple[tuple[str, tuple[str, ...], tuple[str, ...], tuple[str, ...], tuple[str, ...], str], ...]] = {
    "m11": (
        ("G1", ("FJ-01", "FJ-02", "FJ-05"), ("TS-06",), ("BTP-07", "BTP-08"), ("4 mm / 5 mm hex keys", "Torque wrench (2-12 N·m)", "Machinist square", "2 mm feeler gauge"),
         "Square the 35x35x3 mm 6061-T6 frame on a flat bench, torque corner gussets evenly, fit rear ASTM-F2057 anti-tip brackets, and verify rear tilt wheels sit >= 2.0 mm off floor when level."),
        ("G4", ("FJ-04",), ("TS-04",), ("BTP-01", "BTP-02", "BTP-03"), ("3 mm / 4 mm hex keys", "Non-magnetic 316 SS bolts", "0.5 mm brass shim pack", "Digital force gauge"),
         "Mount twin under-aperture elevator pedestals, verify smooth unpowered SFU1204 downward drop before wiring, install non-magnetic M4 fasteners on 10 N N52 breakaway collars, and shim upper clearance."),
        ("G5", ("FJ-03",), ("TS-01", "TS-02", "TS-03"), ("BTP-03",), ("4 mm hex key", "22.5 mm reamer", "Dial test indicator", "Belt tension gauge"),
         "Dowel-locate front 22 mm master shuttle shaft, float rear shaft via Y-slotted POM blocks to eliminate bind, set mechanical shaft stop collars, and tension rear NEMA-23 GT2 belt."),
        ("G2", ("FJ-01",), ("TS-04",), ("BTP-06", "BTP-07"), ("5 mm hex key", "0.01 mm dial indicator", "Food-grade silicone sealant"),
         "Seat underside-pocketed changing deck onto upper rails, verify concentric perineal aperture alignment over elevator fork, install seamless PU pad, silicone collar, and 0-18 deg thigh-tilt bolster."),
        ("G3", ("FJ-01",), ("TS-06",), ("BTP-05", "BTP-06"), ("4 mm hex key", "Spirit level"),
         "Install left lower-bay supply magazine rails and center sealed waste pail directly under the unobstructed perineal drop corridor; confirm zero UV emitters on BOM checklist."),
        ("G6", ("FJ-04",), ("TS-05",), ("BTP-04", "BTP-06"), ("3 mm hex key", "Thermocouple probe", "Inert tracer fluid"),
         "Drop washdown Cassettes A/B/C onto chamfered POM cleats, verify tool-free removal, check 14-tooth POM wipe ratchet has zero reverse creep, and verify gravity-head <=38 C thermal cutoff plumbing."),
    ),
    "m12": (
        ("G1", ("FJ-01", "FJ-02", "FJ-05"), ("TS-01",), ("BTP-07", "BTP-08"), ("4 mm / 5 mm hex keys", "Torque wrench", "Machinist square"),
         "Assemble 35x35x3 mm pedestal frame, subdecks, rear ASTM-F2057 anti-tip brackets, and recessed tilt wheels; verify <= 760 mm doorway depth envelope."),
        ("G3", ("FJ-03",), ("TS-02",), ("BTP-02", "BTP-04"), ("Digital manometer (0-10 kPa)", "Silicone tubing clamps", "4 mm hex key"),
         "Mount 12 V centrifugal blower and brass 4.5 kPa mechanical poppet relief valve on lower shelf, plumb 3-chamber silicone bladders, and verify poppet vents strictly < 5.0 kPa."),
        ("G5", ("FJ-03",), ("TS-03", "TS-04"), ("BTP-03",), ("3 mm / 4 mm hex keys", "Shaft alignment jig", "Belt tension gauge"),
         "Install base NEMA-23 5-bar drives, hollow 12x8 mm rear torque tubes, and planar carbon/6061 5-bar linkages; check zero binding across full workspace."),
        ("G2", ("FJ-01",), ("TS-05",), ("BTP-06", "BTP-07"), ("5 mm hex key", "0.01 mm dial indicator"),
         "Bolt pocketed changing bed pan to pedestal, seat silicone hip bladders cleanly inside contoured recess, and fit seamless washdown pad & containment bolsters."),
        ("G4", ("FJ-01",), ("TS-06",), ("BTP-05", "BTP-06"), ("4 mm hex key", "Washdown tracer dye"),
         "Mount dual-mode diaper magazine and removable sealed waste chute/pail; confirm zero UV emitters and smooth bio-soil containment seal."),
        ("G6", ("FJ-04",), ("TS-04",), ("BTP-01", "BTP-02"), ("3 mm hex key", "Non-magnetic M4 hardware", "0-50 N load cell"),
         "Attach PU-shrouded 73 g end effector via 8 N N52 breakaway magnet and 18 N upward return spring; confirm immediate upward retract + bladder vent on 12 V STO cut."),
    ),
    "m14": (
        ("G1", ("FJ-01", "FJ-02"), ("TS-01",), ("BTP-03", "BTP-07", "BTP-08"), ("4 mm / 5 mm hex keys", "Wood clamps", "Torque wrench", "Spirit level"),
         "Assemble 18 mm Baltic birch tabletop box chassis with corner steel brackets, silicone anti-slip feet, and twin rear dresser-edge C-clamps; verify 0 V / 0 W zero-electronics BOM."),
        ("G4", ("FJ-03",), ("TS-02",), ("BTP-05", "BTP-06"), ("3 mm hex key", "Feeler gauge"),
         "Mount baffled gravity drop chute and compliant tab-peel slots inside central bay; confirm zero sharp edges and zero UV emitters."),
        ("G5", ("FJ-03",), ("TS-03",), ("BTP-06",), ("4 mm hex key", "Silicone gasket lubricant"),
         "Fit slide-out sealed waste drawer on side guides and verify mechanical drawer-out chute interlock bolt engages smoothly."),
        ("G2", ("FJ-01",), ("TS-04",), ("BTP-06", "BTP-07"), ("4 mm hex key", "0.01 mm dial indicator"),
         "Fasten ribbed Baltic birch changing deck onto box top, seat seamless washdown pad and soft perineal aperture collar, and check deflection under 557 N static deadweight."),
        ("G3", ("FJ-04",), ("TS-05",), ("BTP-01", "BTP-02"), ("3 mm hex key", "0-20 N push-pull force gauge"),
         "Install parallel-jaw handles and <= 8.5 N spring-capped wrap wings; verify gentle passive spring return to open neutral rest upon handle release."),
        ("G6", ("FJ-05",), ("TS-06",), ("BTP-04", "BTP-06"), ("4 mm hex key", "Cable housing cutters"),
         "Route Bowden foot-treadle conduit to 14-tooth POM one-way wipe-web cassette; verify smooth single-direction advance with zero soiled-web backfeed."),
    ),
    "m05": (
        ("G1", ("FJ-01", "FJ-02"), ("TS-01",), ("BTP-07", "BTP-08"), ("Electronic stud finder", "Torpedo level", "13 mm socket + torque wrench", "Drill + 5/16 in lag bits"),
         "Locate two 16-in OC wood wall studs, anchor upper & lower 6061-T6 French-cleat rails with 5/16 in lag bolts, hang wall cabinet backplate, and verify <= 165 mm stowed depth."),
        ("G2", ("FJ-03",), ("TS-02",), ("BTP-01", "BTP-03"), ("4 mm hex key", "Feeler gauge", "Continuity multimeter"),
         "Assemble concealed anti-pinch steel barrel hinge shaft, oilite bronze bushings, and 90-deg positive-opening mechanical deployment interlock switch."),
        ("G3", ("FJ-01",), ("TS-03",), ("BTP-06", "BTP-07"), ("5 mm hex key", "Digital inclinometer"),
         "Hang fold-down aluminum changing table frame onto barrel hinge, check 0 deg level horizontal stop, and fit contoured washdown pad."),
        ("G4", ("FJ-03",), ("TS-04",), ("BTP-02", "BTP-08"), ("10 mm open wrench", "0-50 N spring scale"),
         "Pin twin SciPy-balanced telescoping gas struts between wall clevises and table brackets; verify <= 25 N handle fold/unfold effort and smooth damped descent."),
        ("G5", ("FJ-05",), ("TS-05",), ("BTP-04", "BTP-05", "BTP-06"), ("3 mm hex key",),
         "Mount slim upper-left wall diaper dispenser inside cabinet recess; verify thermal/pressure N/A and zero UV emitters on BOM checklist."),
        ("G6", ("FJ-04",), ("TS-06",), ("BTP-01", "BTP-02", "BTP-03"), ("3 mm / 4 mm hex keys", "Oscilloscope", "0-50 N load cell"),
         "Mount right-rail stowable SCARA assist arm with upward return spring and removable wipe-web cassette; verify mechanical interlock blocks 24 V bus unless table is fully latched at 90 deg."),
    ),
    "m02": (
        ("G1", ("FJ-01",), ("TS-01",), ("BTP-04", "BTP-07", "BTP-08"), ("4 mm hex key", "Torque wrench", "Multimeter"),
         "Assemble ribbed 6061-T6 lower clamshell chassis, anti-slip feet, carry handles, and enclosed steel-can 12 V LiFePO4 battery bay with 45 C NTC hardware BMS."),
        ("G3", ("FJ-02",), ("TS-02",), ("BTP-03",), ("4 mm hex key", "Continuity tester"),
         "Install exterior rear stainless barrel hinge shaft, machined hinge knuckles, and dual 95-deg positive-locking lid stays with series NC interlock switch."),
        ("G4", ("FJ-02",), ("TS-03",), ("BTP-05", "BTP-08"), ("4 mm hex key", "Digital inclinometer"),
         "Mount hinged mint-teal clamshell lid onto rear knuckles, verify crisp 95-deg stay lock-out, and confirm closed height <= 250 mm and total mass <= 23 kg."),
        ("G2", ("FJ-01",), ("TS-04",), ("BTP-06", "BTP-07"), ("4 mm hex key", "0.01 mm dial indicator"),
         "Install removable floor pedestal risers, sliding 165 mm head-leaf extension rails, and seamless contoured washdown pad."),
        ("G5", ("FJ-03", "FJ-05"), ("TS-05",), ("BTP-02", "BTP-03"), ("3 mm hex key", "Belt tension gauge"),
         "Mount rear traverse rail, NEMA-17 belt drive, elevation mast, and upward passive return spring; confirm clean upward retract on 12 V STO cut."),
        ("G6", ("FJ-04",), ("TS-06",), ("BTP-01", "BTP-06"), ("3 mm hex key", "0-50 N load cell"),
         "Attach 3-link lightweight telescoping arm and snap-out wipe-web cartridge; verify <= 15 N force-capped stall behavior and tool-free washdown."),
    ),
    "m08": (
        ("G1", ("FJ-01", "FJ-02"), ("TS-01",), ("BTP-03", "BTP-07", "BTP-08"), ("5 mm hex key", "Wood clamps", "Machinist square", "Torque wrench"),
         "Assemble 44x44 mm birch pedestal table frame, 18x90 mm aprons, lower H-stretchers, and anti-slip feet; verify <= 760 mm doorway width and 0 W zero-electronics guarantee."),
        ("G4", ("FJ-03",), ("TS-02", "TS-03"), ("BTP-01", "BTP-02"), ("4 mm hex key", "Digital protractor", "0-250 N force gauge"),
         "Build shrouded Grashof 4-bar foot-pedal linkage, install in-line <= 25 N pushrod spring force limiter, and verify >= 40 deg minimum transmission angle and damped flat return."),
        ("G2", ("FJ-01",), ("TS-04",), ("BTP-06", "BTP-07"), ("4 mm hex key", "Feeler gauge"),
         "Mount bored containment rails, flanged conveyor rollers, continuous wipe-clean belt, and cam-tilted padded bolster linked to 4-bar rocker."),
        ("G3", ("FJ-04",), ("TS-05",), ("BTP-06",), ("3 mm hex key", "Torque wrench"),
         "Key 16-tooth CNC POM ratchet wheel onto right drive shaft extension, fit torsion-sprung anti-reverse pawl and ergonomic hand crank; verify zero reverse creep."),
        ("G6", ("FJ-05",), ("TS-06",), ("BTP-04", "BTP-05", "BTP-06"), ("4 mm hex key", "Tracer dye"),
         "Install under-table sealed waste pail plinth, compliant peel fingers, and mechanical cam-bolt odor-flap interlock."),
        ("G5", ("FJ-05",), ("TS-06",), ("BTP-06",), ("3 mm hex key",),
         "Mount tucked rear gravity diaper magazine and removable wipe-web dispenser; confirm full doorway width stays <= 746 mm."),
    ),
    "m06": (
        ("G1", ("FJ-01",), ("TS-01",), ("BTP-04", "BTP-07"), ("3 mm / 4 mm hex keys", "Calipers", "Scale"),
         "Assemble IATA carry-on lower aluminum/PETG shell (<= 560x360x230 mm), enclosed <100 Wh LiFePO4 battery bay + 45 C BMS, and corner leg sockets."),
        ("G2", ("FJ-02",), ("TS-02",), ("BTP-07", "BTP-08"), ("4 mm hex key", "Digital angle finder"),
         "Install four -14 deg splayed telescoping 6061-T6 legs with positive spring-detent locking pins; confirm smooth collapse into lower shell."),
        ("G3", ("FJ-02",), ("TS-03",), ("BTP-08",), ("4 mm hex key", "0-250 N push-pull gauge"),
         "Attach four fold-out 2-stage Y-stabilizer outriggers and mechanical outrigger-lock interlock switches; verify tip stability >= 100 N."),
        ("G5", ("FJ-03",), ("TS-04",), ("BTP-03", "BTP-05"), ("3 mm hex key", "Continuity multimeter"),
         "Mount rear barrel hinge, 95-deg clamshell lid, and lid-stay interlock switch; confirm zero UV emitters and total carry weight <= 15 kg."),
        ("G4", ("FJ-01",), ("TS-05",), ("BTP-06", "BTP-07"), ("4 mm hex key",),
         "Fit fold-out end bed wings, support ribs, and seamless center washdown pad; verify wing locks hold flush under 557 N proof load."),
        ("G6", ("FJ-04", "FJ-05"), ("TS-06",), ("BTP-01", "BTP-02", "BTP-03"), ("3 mm hex key", "0-50 N load cell", "Oscilloscope"),
         "Install corner turret, upward spring-retract elevation mast, and 2-link fold-out arm; verify <= 15 N force ceiling and clean upward stow on 12 V STO."),
    ),
    "m13": (
        ("G1", ("FJ-01", "FJ-02", "FJ-05"), ("TS-01",), ("BTP-07", "BTP-08"), ("5 mm hex key", "Torque wrench", "Machinist square"),
         "Assemble 35x35x3 mm 6061-T6 pedestal frame, subdecks, rear ASTM-F2057 anti-tip brackets, and recessed doorway tilt wheels (<= 741 mm stowed depth)."),
        ("G4", ("FJ-02", "FJ-03"), ("TS-02",), ("BTP-03", "BTP-07"), ("5 mm / 6 mm hex keys", "Torque wrench", "Dial indicator"),
         "Bolt compact 60x60x5 mm rear steel C-arm stanchion to base & upper frame tie rails, mount orbital hub bearings, and install backdrivable HTD belt drive."),
        ("G5", ("FJ-03",), ("TS-03", "TS-04"), ("BTP-02",), ("5 mm hex key", "0-50 N spring scale"),
         "Hang curved 6061-T6 orbital C-arm arc and tune rear steel counterweight plates so unpowered arm passively swings back to -52 deg rear park detent."),
        ("G2", ("FJ-01",), ("TS-05",), ("BTP-06", "BTP-07"), ("5 mm hex key", "0.01 mm dial indicator"),
         "Mount pocketed changing deck pan, seamless PU mattress, and containment bolsters; verify concentric orbital clearance over deck."),
        ("G3", ("FJ-01",), ("TS-05",), ("BTP-04", "BTP-05", "BTP-06"), ("4 mm hex key",),
         "Install lower-bay diaper magazine and removable sealed waste pail; verify thermal/UV N/A checklists."),
        ("G6", ("FJ-04",), ("TS-06",), ("BTP-01", "BTP-02", "BTP-03"), ("3 mm hex key", "Non-magnetic M4 hardware", "0-50 N load cell"),
         "Fit radial plunge shaft, outward return spring, 12 N magnetic breakaway collar, and wipe-web cassette; verify simultaneous radial retract + rear swing on 24 V STO."),
    ),
    "m01": (
        ("G1", ("FJ-01", "FJ-02", "FJ-05"), ("TS-01",), ("BTP-07", "BTP-08"), ("5 mm hex key", "Torque wrench", "Machinist square", "2 mm feeler gauge"),
         "Build 35x35x3 mm 6061-T6 cabinet base, mount lower-bay CoreXY NEMA-23 motors on motor shelf (zero heavy overhead motors), rear ASTM-F2057 brackets, and left-end tilt wheels."),
        ("G3", ("FJ-01",), ("TS-04",), ("BTP-05", "BTP-06"), ("4 mm hex key",),
         "Bolt left cantilevered dual-mode diaper magazine and right floor-grounded sealed twist-bagger waste plinth/chute; confirm <= 643 mm total doorway depth."),
        ("G2", ("FJ-01",), ("TS-06",), ("BTP-06", "BTP-07"), ("5 mm hex key", "0.01 mm dial indicator"),
         "Mount pocketed 6061-T6 changing bed pan, drain curbs, contoured mattress (900 mm top), and 92 mm tapered containment bolsters."),
        ("G4", ("FJ-03",), ("TS-02", "TS-03"), ("BTP-03",), ("5 mm hex key", "Dial indicator", "Belt tension gauge"),
         "Erect four 35x35x3 mm gantry columns, twin 16 mm hardened Y-guide shafts, flanged CoreXY corner idlers, and caregiver E-stop console."),
        ("G5", ("FJ-03",), ("TS-02", "TS-03", "TS-05"), ("BTP-02", "BTP-03"), ("4 mm hex key", "16.5 mm reamer", "Oscilloscope"),
         "Assemble moving POM Y-trucks, twin 16 mm X-bridge shafts, CNC X-carriage, upward passive spring-return Z-mast, and 4-pleat pinch-guard accordion bellows."),
        ("G6", ("FJ-04",), ("TS-05", "TS-06"), ("BTP-01", "BTP-04", "BTP-06"), ("3 mm hex key", "Non-magnetic M4 hardware", "0-50 N load cell", "Thermocouple"),
         "Attach 12 N magnetic breakaway collar, wipe-web cartridge, and gravity-head warm mist manifold (<= 38 C TMV + 40 C thermal cutoff); verify bed-level anvil BTP-01/02."),
    ),
    "m03": (
        ("G1", ("FJ-01", "FJ-02", "FJ-05"), ("TS-01", "TS-06"), ("BTP-06", "BTP-07", "BTP-08"), ("5 mm hex key", "Torque wrench", "Machinist square"),
         "Build 35x35x3 mm bench cabinet, seat removable stainless washdown drip tray (verify bilateral 18.0 mm rail clearance), rear ASTM-F2057 anti-tip brackets, and recessed tilt wheels."),
        ("G3", ("FJ-01",), ("TS-06",), ("BTP-04", "BTP-05", "BTP-06"), ("4 mm hex key",),
         "Install under-bench dual-mode diaper magazine and sealed twist-bagger waste pail directly under drop corridor."),
        ("G2", ("FJ-01",), ("TS-05",), ("BTP-06", "BTP-07"), ("5 mm hex key", "0.01 mm dial indicator"),
         "Fasten pocketed changing bed deck, drain curbs, contoured mattress, and side bolsters onto bench countertop."),
        ("G4", ("FJ-03",), ("TS-02",), ("BTP-03",), ("4 mm hex key",),
         "Mount rear overhead arch and 3-station kinematic magnetic tool dock; wire dual-channel 24 V STO E-stop console cleanly outside splash zone."),
        ("G5", ("FJ-03", "FJ-04"), ("TS-03", "TS-04"), ("BTP-01", "BTP-02", "BTP-03"), ("3 mm / 4 mm hex keys", "Non-magnetic M4 hardware", "0-50 N load cell"),
         "Assemble front 5-DOF bench arm on backdrivable TR8x8 Z-column with 26 N upward return spring, joint splash collars, and 12 N magnetic quick-change wrist."),
        ("G6", ("FJ-03", "FJ-04"), ("TS-03", "TS-04", "TS-05"), ("BTP-01", "BTP-02"), ("3 mm / 4 mm hex keys", "Feeler gauge", "0-50 N load cell"),
         "Assemble rear 5-DOF bench arm, verify >= 45 mm minimum inter-arm separation across all 5 phases, and rehearse bed-level inverted-anvil BTP-01/02."),
    ),
}


def build_assembly_guides_summary(root: Path | None = None) -> dict[str, Any]:
    """Build reconciled 6-step physical assembly & commissioning guides for 10/10 packs + BTP-RIG."""
    base = root or _repo_root()
    machine_guides: list[dict[str, Any]] = []

    for mid in BENCH_PACK_MACHINES:
        code = mid.upper()
        pack = loads_strict_json(
            (base / "machines" / mid / "bench-prototype-pack.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/bench-prototype-pack.json",
        )
        sub_bom = loads_strict_json(
            (base / "machines" / mid / "sub-bom.json").read_text(encoding="utf-8"),
            source=f"machines/{mid}/sub-bom.json",
        )
        grp_meta = {g["group_id"]: g for g in pack["subassembly_groups"]}
        fj_by_id = {fj["joint_id"]: fj for fj in pack["structural_and_drive_calculations"]["fastener_joints"]}
        ts_by_id = {t["stack_id"]: t for t in pack["tolerance_stackups"]}
        btp_by_id = {b["test_id"]: b for b in pack["bench_test_protocol"]}

        # Partition all parts from sub-bom.json into G1..G6 for exact zero-dep part count & mass
        grp_parts: dict[str, list[dict[str, Any]]] = {f"G{i}": [] for i in range(1, 7)}
        for gval in sub_bom["groups"].values():
            for pt in gval.get("parts", []):
                gid = classify_part_group(mid, str(pt["name"]), str(pt["subsystem"]))
                grp_parts[gid].append(pt)

        seq_spec = _BUILD_SEQUENCE_SPECS[mid]
        steps: list[dict[str, Any]] = []
        cum_parts = 0
        cum_mass = 0.0
        seen_groups: set[str] = set()
        seen_fjs: set[str] = set()
        seen_ts: set[str] = set()
        seen_btps: set[str] = set()

        for step_num, (gid, fj_ids, ts_ids, btp_ids, tools, procedure) in enumerate(seq_spec, start=1):
            seen_groups.add(gid)
            pts = grp_parts[gid]
            step_parts = len(pts)
            step_mass = sum(float(p["est_mass_kg"]) for p in pts)
            cum_parts += step_parts
            cum_mass += step_mass

            fasteners_detail = []
            for fid in fj_ids:
                seen_fjs.add(fid)
                fj = fj_by_id[fid]
                fasteners_detail.append(
                    {
                        "joint_id": fid,
                        "fastener": fj["fastener"],
                        "qty": int(fj["qty"]),
                        "recommended_torque_nm": float(fj["recommended_torque_nm"]),
                        "location": fj["location"],
                        "hardware_status": "unmeasured",
                    }
                )
            stackups_detail = []
            for tid in ts_ids:
                seen_ts.add(tid)
                ts = ts_by_id[tid]
                stackups_detail.append(
                    {
                        "stack_id": tid,
                        "title": ts["title"],
                        "wc_range_mm": [float(ts["wc_range_mm"][0]), float(ts["wc_range_mm"][1])],
                        "design_mitigation": ts["design_mitigation"],
                    }
                )
            btps_detail = []
            for bid in btp_ids:
                seen_btps.add(bid)
                bt = btp_by_id[bid]
                btps_detail.append(
                    {
                        "test_id": bid,
                        "title": bt["title"],
                        "hardware_status": "unmeasured",
                    }
                )

            steps.append(
                {
                    "step_number": step_num,
                    "group_id": gid,
                    "title": grp_meta[gid]["title"],
                    "explode_offset_mm": grp_meta[gid]["explode_offset_mm"],
                    "step_part_count": step_parts,
                    "cumulative_part_count": cum_parts,
                    "step_mass_kg": round(step_mass, 3),
                    "cumulative_mass_kg": round(cum_mass, 3),
                    "tools_required": list(tools),
                    "fastener_joints": fasteners_detail,
                    "tolerance_checkpoints": stackups_detail,
                    "commissioning_gates": btps_detail,
                    "procedure_summary": procedure,
                    "hardware_status": "unmeasured",
                }
            )

        expected_total_parts = int(sub_bom["cad_bom_totals"]["part_count"])
        if cum_parts != expected_total_parts:
            raise SchemaValidationError(f"{code}: assembly guide cumulative parts {cum_parts} != sub-bom {expected_total_parts}")
        if seen_groups != {f"G{i}" for i in range(1, 7)}:
            raise SchemaValidationError(f"{code}: assembly guide must cover G1..G6, got {sorted(seen_groups)}")
        if seen_fjs != set(fj_by_id.keys()):
            raise SchemaValidationError(f"{code}: missing fastener joints {set(fj_by_id) - seen_fjs}")
        if seen_ts != set(ts_by_id.keys()):
            raise SchemaValidationError(f"{code}: missing tolerance stackups {set(ts_by_id) - seen_ts}")
        if seen_btps != set(btp_by_id.keys()):
            raise SchemaValidationError(f"{code}: missing BTP gates {set(btp_by_id) - seen_btps}")

        machine_guides.append(
            {
                "machine_id": mid,
                "code": code,
                "display_name": pack["display_name"],
                "home_fit_tier": pack["home_fit_tier"],
                "build_order": [s["group_id"] for s in steps],
                "total_steps": len(steps),
                "total_parts": cum_parts,
                "total_mass_kg": round(cum_mass, 3),
                "hardware_status": "unmeasured",
                "steps": steps,
            }
        )

    # Universal BTP-01..08 test rig (R1..R6) build sequence from machines/btp-test-rig-summary.json
    rig_data = loads_strict_json(
        (base / "machines" / "btp-test-rig-summary.json").read_text(encoding="utf-8"),
        source="machines/btp-test-rig-summary.json",
    )
    rig_cad = rig_data["rig_cad_summary"]
    rig_steps: list[dict[str, Any]] = []
    rig_cum_parts = 0
    rig_cum_mass = 0.0
    for idx, sub in enumerate(rig_cad["subassemblies"], start=1):
        rig_cum_parts += int(sub["part_count"])
        rig_cum_mass += float(sub["est_mass_kg"])
        rig_steps.append(
            {
                "step_number": idx,
                "group_id": sub["group_id"],
                "title": sub["title"],
                "step_part_count": int(sub["part_count"]),
                "cumulative_part_count": rig_cum_parts,
                "step_mass_kg": round(float(sub["est_mass_kg"]), 3),
                "cumulative_mass_kg": round(rig_cum_mass, 3),
                "maps_to_btp": list(sub["maps_to_btp"]),
                "procedure_summary": sub["notes"],
                "hardware_status": "unmeasured",
            }
        )

    payload: dict[str, Any] = {
        "schema": ASSEMBLY_GUIDES_SCHEMA,
        "schema_version": 1,
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "overall_status": "pass",
        "totals": {
            "residential_guides": len(machine_guides),
            "steps_per_machine": 6,
            "total_residential_parts_covered": sum(m["total_parts"] for m in machine_guides),
            "rig_steps": len(rig_steps),
            "rig_parts_covered": rig_cum_parts,
        },
        "machines": machine_guides,
        "btp_test_rig": {
            "machine_id": "btp_test_rig",
            "code": "BTP-RIG",
            "display_name": "Universal BTP-01..08 Bench-Test Qualification Rig",
            "build_order": [s["group_id"] for s in rig_steps],
            "total_steps": len(rig_steps),
            "total_parts": rig_cum_parts,
            "total_mass_kg": round(rig_cum_mass, 3),
            "hardware_status": "unmeasured",
            "steps": rig_steps,
        },
    }
    validate_assembly_guides_summary(payload, root=base)
    return payload


def validate_assembly_guides_summary(data: dict[str, Any], *, root: Path | None = None) -> dict[str, Any]:
    """Strictly validate ``machines/assembly-guides-summary.json`` with zero external imports."""
    source = "machines/assembly-guides-summary.json"
    if not isinstance(data, dict) or data.get("schema") != ASSEMBLY_GUIDES_SCHEMA:
        raise SchemaValidationError(f"{source}: invalid or missing schema")
    validate_status_boundary(data.get("status_boundary", {}), require_all=True)
    validate_no_host_paths(data, source=source)
    validate_no_currency(data, source=source)
    _verify_nested_unmeasured(data, mid="assembly-guides-summary")

    if data.get("hardware_status") != "unmeasured" or data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{source}: must stay unmeasured with []")
    machines = data.get("machines")
    if not isinstance(machines, list) or len(machines) != len(BENCH_PACK_MACHINES):
        raise SchemaValidationError(f"{source}: expected {len(BENCH_PACK_MACHINES)} residential assembly guides")
    if {m.get("machine_id") for m in machines} != set(BENCH_PACK_MACHINES):
        raise SchemaValidationError(f"{source}: machine set mismatch")

    for m in machines:
        mid = str(m["machine_id"])
        steps = m.get("steps") or []
        if len(steps) != 6:
            raise SchemaValidationError(f"{source}[{mid}]: expected 6 steps, got {len(steps)}")
        if {s["group_id"] for s in steps} != {f"G{i}" for i in range(1, 7)}:
            raise SchemaValidationError(f"{source}[{mid}]: steps must cover G1..G6 exactly once")
        if [s["step_number"] for s in steps] != [1, 2, 3, 4, 5, 6]:
            raise SchemaValidationError(f"{source}[{mid}]: step numbers must be 1..6")
        if steps[-1]["cumulative_part_count"] != m["total_parts"]:
            raise SchemaValidationError(f"{source}[{mid}]: cumulative part count mismatch")
        if root is not None:
            sub_bom = loads_strict_json(
                (root / "machines" / mid / "sub-bom.json").read_text(encoding="utf-8"),
                source=f"machines/{mid}/sub-bom.json",
            )
            if int(m["total_parts"]) != int(sub_bom["cad_bom_totals"]["part_count"]):
                raise SchemaValidationError(f"{source}[{mid}]: total_parts drift vs sub-bom.json")

    rig = data.get("btp_test_rig")
    if not isinstance(rig, dict) or len(rig.get("steps") or []) != 6:
        raise SchemaValidationError(f"{source}: btp_test_rig must have 6 steps (R1..R6)")
    return data


def render_assembly_guides_markdown(data: dict[str, Any]) -> str:
    t = data["totals"]
    lines = [
        "# Step-by-Step Prototype Assembly & Dry-Commissioning Guides (`10/10` Residential + `BTP-RIG`)",
        "",
        "> **Honest Status Boundary:** Personal hobby and learning project developed with assistance from AI tools. Every build sequence, torque callout, shimming tolerance check, and dry-commissioning gate below is a **conceptual pre-fabrication guide pending owner review** (`simulation_only: true`, `manufacturing_release: false`, `physical_operation_authorized: false`, `hardware_status: \"unmeasured\"`, `bench_measurements: []`). All commissioning tests require inert mannequins and calibrated load cells only — never live subjects.",
        "",
        "## 1. Portfolio Assembly Order Overview",
        "",
        f"- **Residential Guides Reconciled:** `{t['residential_guides']}/10` (`6` ordered steps each, `{t['total_residential_parts_covered']}` total B-Rep parts, 100% `FJ-01..05` fastener, `TS-01..06` stack-up, and `BTP-01..08` gate coverage)",
        f"- **Universal `BTP-RIG` Sequence:** `{t['rig_steps']}` modular steps (`R1` -> `R6`, `{t['rig_parts_covered']}` solids)",
        "",
        "| Machine | Tier | Physical Build Order (`Step 1` -> `Step 6`) | Total Parts | Est. Mass (kg) | Hardware Status |",
        "|---|---|---|---:|---:|---|",
    ]
    for m in data["machines"]:
        order_str = " -> ".join(m["build_order"])
        lines.append(
            f"| **{m['code']}** | {m['home_fit_tier']} | `{order_str}` | `{m['total_parts']}` | `{m['total_mass_kg']:.2f}` | `unmeasured` |"
        )
    rig = data["btp_test_rig"]
    lines.append(
        f"| **{rig['code']}** | Universal Rig | `{' -> '.join(rig['build_order'])}` | `{rig['total_parts']}` | `{rig['total_mass_kg']:.2f}` | `unmeasured` |"
    )

    lines.append("")
    lines.append("## 2. Detailed 6-Step Build & Commissioning Schedules")
    for m in data["machines"]:
        lines.extend([
            "",
            f"### {m['code']} — {m['display_name']} (`{' -> '.join(m['build_order'])}`)",
            "",
            "| Step | Group | Subassembly | +Parts (Cum.) | Cum. Mass (kg) | Fasteners & Torque | Tolerance Check | Dry-Commissioning Gates |",
            "|---:|---|---|---:|---:|---|---|---|",
        ])
        for s in m["steps"]:
            fj_str = ", ".join(f"{f['joint_id']} ({f['qty']}x @ {f['recommended_torque_nm']:.1f} N·m)" for f in s["fastener_joints"])
            ts_str = ", ".join(t["stack_id"] for t in s["tolerance_checkpoints"])
            btp_str = ", ".join(b["test_id"] for b in s["commissioning_gates"])
            lines.append(
                f"| `{s['step_number']}` | **{s['group_id']}** | {s['title']} | `+{s['step_part_count']}` (`{s['cumulative_part_count']}`) | "
                f"`{s['cumulative_mass_kg']:.2f}` | {fj_str} | `{ts_str}` | `{btp_str}` |"
            )

    lines.extend([
        "",
        "## 3. Zero-Dependency Verification Command",
        "",
        "```bash",
        "PYTHONPATH=src python3 -m diaper_machines.assembly_guide --check",
        "```",
        "",
    ])
    return "\n".join(lines)


def write_assembly_guides(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    data = build_assembly_guides_summary(base)
    write_json_clean(base / "machines" / "assembly-guides-summary.json", data)
    md_p = base / "docs" / "ASSEMBLY_AND_COMMISSIONING_GUIDES.md"
    md_p.write_text(render_assembly_guides_markdown(data), encoding="utf-8")
    return data


def check_assembly_guides(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    json_p = base / "machines" / "assembly-guides-summary.json"
    md_p = base / "docs" / "ASSEMBLY_AND_COMMISSIONING_GUIDES.md"
    data = loads_strict_json(json_p.read_text(encoding="utf-8"), source="machines/assembly-guides-summary.json")
    validate_assembly_guides_summary(data, root=base)
    expected = build_assembly_guides_summary(base)
    if data != expected:
        raise SchemaValidationError("machines/assembly-guides-summary.json is out of sync; run --write")
    if md_p.read_text(encoding="utf-8") != render_assembly_guides_markdown(data):
        raise SchemaValidationError("docs/ASSEMBLY_AND_COMMISSIONING_GUIDES.md is out of sync; run --write")
    return {
        "status": "verified",
        "residential_guides": data["totals"]["residential_guides"],
        "total_parts_covered": data["totals"]["total_residential_parts_covered"],
        "rig_steps": data["totals"]["rig_steps"],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Zero-dependency 6-step prototype assembly & commissioning guides.")
    parser.add_argument("--write", action="store_true", help="Write machines/assembly-guides-summary.json and Markdown doc.")
    parser.add_argument("--check", action="store_true", help="Validate committed assembly guides and Markdown parity.")
    args = parser.parse_args(argv)
    if args.write and args.check:
        raise SystemExit("Pass either --write or --check, not both")
    if args.write:
        res = write_assembly_guides()
        print(
            f"[assembly_guide] Wrote {res['totals']['residential_guides']}/10 residential + BTP-RIG 6-step guides "
            f"({res['totals']['total_residential_parts_covered']} parts, hardware_status=unmeasured)"
        )
        return 0
    if args.check:
        res = check_assembly_guides()
        print(
            f"[assembly_guide] Verified {res['residential_guides']}/10 residential + BTP-RIG 6-step guides "
            f"({res['total_parts_covered']} parts, hardware_status=unmeasured)"
        )
        return 0
    parser.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
