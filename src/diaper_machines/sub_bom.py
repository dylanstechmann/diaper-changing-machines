"""Stdlib-only structured per-machine sub-BOM schema validator and builder.

Generates and validates ``machines/<id>/sub-bom.json`` for all 14 machines
(M01..M14), grouping exact CadQuery B-Rep solids into fabrication/procurement
buckets (fabricated structural, 3D-printable PETG/POM, COTS hardware/drives,
and soft-contact/consumables), pairing them with explicit non-modeled COTS
fastener/hardware callouts and assembly sequences, and verifying exact part-count
and mass parity against ``machines/<id>/profile.json``.

Zero third-party imports so stock ``python3`` can validate all 14 sub-BOMs in CI.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from .ledger import (
    EXPECTED_MACHINE_IDS,
    load_machine_profile,
    loads_strict_json,
    validate_no_host_paths,
    write_json_clean,
)
from .schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError, validate_status_boundary

SUB_BOM_SCHEMA = "diaper-changing-machines/machine-sub-bom/1"

SUB_BOM_CATEGORIES: tuple[str, ...] = (
    "fabricated_structural",
    "printable_petg_pom",
    "cots_hardware_and_drive",
    "soft_contact_and_consumables",
)

# Machine-specific non-modeled COTS hardware/fastener schedules and assembly sequences.
# Every item explicitly carries cad_modeled=False so unmodeled fasteners are never confused
# with exact B-Rep solids in the CAD BOM.
MACHINE_SUB_BOM_METADATA: dict[str, dict[str, Any]] = {
    "m01": {
        "cots_fastener_schedule": [
            {"item": "M6x20 ISO 4762 A2-70 SHCS + corner gussets (35x35x3 mm 6061-T6 frame)", "qty_est": 48, "cad_modeled": False},
            {"item": "LM16UU linear ball bearings (X-bridge & Y-rails)", "qty_est": 8, "cad_modeled": False},
            {"item": "GT2 10 mm steel-core timing belt (CoreXY drive)", "qty_est": 1, "cad_modeled": False},
            {"item": "N52 neodymium breakaway magnet set + dowel pins (<=12 N)", "qty_est": 1, "cad_modeled": False},
            {"item": "Stainless compression return spring (Z-mast passive lift)", "qty_est": 1, "cad_modeled": False},
            {"item": "5/16 in x 3 in wall-stud lag screws + M8 wheel axles (anti-tip & doorway wheels)", "qty_est": 4, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble 35x35x3 mm 6061-T6 aluminum cabinet base, pocketed structural deck, rear ASTM-F2057 wall anti-tip brackets, and left-end doorway tilt wheels.",
            "2. Mount base-level CoreXY NEMA-23 motor brackets, corner GT2 idler pulleys, and SK16 rail shaft supports.",
            "3. Install dual 16 mm X-bridge shafts, carriage bearing blocks, and spring-returned Z-mast with 12 N magnetic breakaway collar.",
            "4. Seat washdown contoured PU pad, warm-mist/air-knife manifold, quick-release wipe-web cassette, and sealed waste chute.",
        ],
        "serviceability_notes": "All motors sit in the lower cabinet away from washdown splash; wipe-web cassette and waste chute lift out tool-free; left-end tilt wheels roll lengthwise through 760 mm interior doorways.",
    },
    "m02": {
        "cots_fastener_schedule": [
            {"item": "M4x12 stainless button-head screws + heat-set inserts", "qty_est": 28, "cad_modeled": False},
            {"item": "6 mm stainless rear clamshell hinge pin + nylon washers", "qty_est": 2, "cad_modeled": False},
            {"item": "MGN9H miniature linear carriage + rail (rear arm track)", "qty_est": 1, "cad_modeled": False},
            {"item": "Telescoping arm return torsion/extension spring set", "qty_est": 2, "cad_modeled": False},
            {"item": "Over-center silicone-gasket toggle draw latches", "qty_est": 2, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Install hollow flanged pad support deck, head-leaf linear slide rails, and front toggle-latch catch plates inside lower shell.",
            "2. Pin twin rear barrel hinge knuckles and folding mechanical lid stays linking upper clamshell lid to base.",
            "3. Mount rear track NEMA-17 drive, linear rail carriage, and 3-link telescoping wipe-web arm with return springs.",
            "4. Snap in washdown contoured pad and compact replaceable wipe-web cassette roller.",
        ],
        "serviceability_notes": "Clamshell opens 95 deg for full wipe-down; telescoping arm stows cleanly in dedicated rear track channel.",
    },
    "m03": {
        "cots_fastener_schedule": [
            {"item": "M6x20 SHCS + corner gusset fasteners (bench cabinet)", "qty_est": 44, "cad_modeled": False},
            {"item": "Ø32 mm flanged polymer sleeve bushings + TR8x8 leadscrews (twin Z-columns)", "qty_est": 4, "cad_modeled": False},
            {"item": "608-2RS flanged shoulder/elbow pivot bearings (dual 5-DOF arms)", "qty_est": 8, "cad_modeled": False},
            {"item": "N52 breakaway magnets + kinematic V-groove balls (3-station dock)", "qty_est": 1, "cad_modeled": False},
            {"item": "5/16 in x 3 in wall-stud lag screws + M8 wheel axles (anti-tip & doorway wheels)", "qty_est": 4, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble aluminum-tube nursery bench cabinet, underside-pocketed structural deck, rear ASTM-F2057 anti-tip brackets, left-end doorway tilt wheels, and under-bench waste pail bay.",
            "2. Mount twin Ø32 mm vertical column lift housings, top NEMA-17 lift drives, flanged sleeve bushings, removable under-arm-bay washdown splash tray, and passive lift springs.",
            "3. Assemble DXF-cut front/rear SCARA arm links with flanged shoulder/elbow bearing housings, 4 snap-on elastomeric joint splash collars, and 12 N magnetic breakaway wrist.",
            "4. Install 3-station magnetic tool dock with kinematic locator pins, washdown pad, and under-bench diaper magazine.",
        ],
        "serviceability_notes": "Quick-change magnetic toolheads dock along the right rail; removable CNC under-arm-bay washdown splash tray and 4 snap-on elastomeric joint splash collars shield articulated seams; under-bench twist-bagger pail slides out from rear/front.",
    },
    "m04": {
        "cots_fastener_schedule": [
            {"item": "M8x25 SHCS + flanged locknuts (circular plinth & overhead ring)", "qty_est": 64, "cad_modeled": False},
            {"item": "Heavy-duty thrust caster rollers (2.2 m rotary table support)", "qty_est": 8, "cad_modeled": False},
            {"item": "6205-2RS deep-groove ball bearings (central hub + Geneva shaft)", "qty_est": 4, "cad_modeled": False},
            {"item": "NEMA-23 planetary gearbox (Geneva drive pinion) + 12 N breakaways", "qty_est": 1, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Level 8-sector pocketed circular base plinth and install peripheral rotary thrust rollers + central hub bearing housing.",
            "2. Mount NEMA-23 Geneva drive gearbox, pillow-block drive shaft bearings, crescent locking cam, and DXF 4-slot Geneva wheel.",
            "3. Seat pocketed 4-station rotary table, central drum, and 4 full-height radial sanitization baffles.",
            "4. Erect overhead ring, station 2/3/4 plunge guides with 12 N magnetic breakaway collars, wipe-web cassette, and hollow supply tower.",
        ],
        "serviceability_notes": "75% mechanical Geneva dwell locks stations solidly during service; radial baffles isolate clean/soiled quadrants for washdown.",
    },
    "m05": {
        "cots_fastener_schedule": [
            {"item": "M8x70 structural wall-stud lag bolts + washers (French cleat)", "qty_est": 8, "cad_modeled": False},
            {"item": "10 mm gas-strut ball-stud pins + retaining clips (dual struts)", "qty_est": 4, "cad_modeled": False},
            {"item": "12 mm hardened hinge shaft + bronze sleeve bushings", "qty_est": 2, "cad_modeled": False},
            {"item": "608-2RS SCARA elbow bearings + over-center stow detent spring", "qty_est": 4, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Anchor wall cabinet frame and top/bottom French-cleat stud flanges to verified wall framing.",
            "2. Assemble fold-down pocketed deck onto concealed POM anti-pinch barrel hinge shroud and bronze sleeve bushings.",
            "3. Pin SciPy-balanced dual gas struts into machined wall and deck clevis brackets, verifying over-center stow detent.",
            "4. Install right-rail vertical shaft, SK shaft supports, 2-link stowable SCARA arm, wipe-web cassette, and diaper rack.",
        ],
        "serviceability_notes": "151 mm stowed wall profile; concealed POM hinge shroud eliminates pinch gaps and unbolts for bushing inspection.",
    },
    "m06": {
        "cots_fastener_schedule": [
            {"item": "M4x10 stainless screws + locknuts (shell hinges & latches)", "qty_est": 32, "cad_modeled": False},
            {"item": "Spring-loaded stainless detent lock pins (4 splayed telescoping legs & 4 fold-out Y-outriggers)", "qty_est": 16, "cad_modeled": False},
            {"item": "608ZZ luggage caster bearings + telescoping handle detents", "qty_est": 4, "cad_modeled": False},
            {"item": "12V LiFePO4 pack BMS + inline blade fuse (unmeasured hardware)", "qty_est": 1, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Fit recessed luggage caster wheels, telescoping pull handle, corner bumpers, and snap latches onto hard-shell base.",
            "2. Mount four -14 deg splayed folding telescoping aluminum legs with diagonal locking struts, lower fold-out telescoping Y-stabilizer outriggers, and spring detent lock pins.",
            "3. Install pocketed carry-on bed deck, slotted slide-out head/foot extension wings, and rear lid hinge knuckles.",
            "4. Fit corner rear-channel wipe-web assist arm with passive spring return and compact travel wipe roller.",
        ],
        "serviceability_notes": "Folds into IATA carry-on envelope (<= 560x360x230 mm) with stowed outriggers tucked flush; wide splayed + outrigger deployed stance clears >= 100 N lateral bump.",
    },
    "m07": {
        "cots_fastener_schedule": [
            {"item": "M6x20 SHCS + extrusion corner brackets (2-4 bay modular rack)", "qty_est": 72, "cad_modeled": False},
            {"item": "LM20UU linear carriage bearings + SK20 overhead rail supports", "qty_est": 6, "cad_modeled": False},
            {"item": "GT2 15 mm drive belt + NEMA-23 gantry transfer drive", "qty_est": 1, "cad_modeled": False},
            {"item": "Stainless compression springs (bay-gate rail interlock pushrods)", "qty_est": 4, "cad_modeled": False},
            {"item": "N52 magnetic breakaway collar kit (shared plunge head, <=12 N)", "qty_est": 1, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Bolt modular 4-bay aluminum rack, ribbed structural deck, full-height bay splash dividers, and hollow supply tower.",
            "2. Install individual bay safety gates on barrel hinge knuckles coupled to fail-closed mechanical rail interlock pushrods.",
            "3. Mount shared overhead transfer rail on SK20 supports, NEMA-23 belt drive, carriage bearing blocks, and rubber end-stops.",
            "4. Attach spring-retracted plunge toolhead with 12 N magnetic breakaway, wipe-web cassette, and right-end sealed waste pail.",
        ],
        "serviceability_notes": "Each bay safety gate physically blocks the overhead carriage when unlatched; supply tower and waste pail sit at rack ends.",
    },
    "m08": {
        "cots_fastener_schedule": [
            {"item": "M6x40 carriage bolts + locknuts (birch/aluminum table frame)", "qty_est": 32, "cad_modeled": False},
            {"item": "Flanged bronze sleeve bushings (8x12x10 mm, 4-bar & bolster pivots)", "qty_est": 10, "cad_modeled": False},
            {"item": "Stainless cotter/circlip retaining rings (clevis pins)", "qty_est": 12, "cad_modeled": False},
            {"item": "Extension return springs (foot pedal & ratchet anti-reverse pawl)", "qty_est": 2, "cad_modeled": False},
            {"item": "608-2RS shielded bearings (conveyor roller axles)", "qty_est": 8, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble birch/aluminum table frame, floor tie rail, flanged hollow conveyor bed platen, and under-table waste bin guides.",
            "2. Press bronze flanged bushings into 4-bar stanchions, assemble DXF Grashof 4-bar linkage, and install heel-hinged foot pedal.",
            "3. Couple foot pedal to crank pin A and rocker pin B to bolster bell-crank via machined forked clevis rod-ends and coaxial steel pins.",
            "4. Mount hollow conveyor rollers in pillow-block caps, fit 16-tooth POM ratchet wheel + spring-loaded pawl, wipe-web cassette, and cam chute latch.",
        ],
        "serviceability_notes": "Zero electronics / zero motors enable complete manual spray/wipe washdown and simple hand-tool maintenance.",
    },
    "m09": {
        "cots_fastener_schedule": [
            {"item": "M6x20 SHCS + M4 brass inserts (pedestal & canopy ribs)", "qty_est": 52, "cad_modeled": False},
            {"item": "0.8 mm braided UHMWPE/steel continuum drive tendons (6x)", "qty_est": 6, "cad_modeled": False},
            {"item": "608-2RS bearings (canopy rear hinge & tendon winch shafts)", "qty_est": 8, "cad_modeled": False},
            {"item": "Dual canopy gas struts + 10 mm ball-stud clevises", "qty_est": 2, "cad_modeled": False},
            {"item": "Calibration compression springs (occupancy weight-scale UV cam)", "qty_est": 4, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble pocketed circular pedestal base, service bay, waste pail cradle, and 6-drum continuum tendon winch manifold.",
            "2. Install occupancy weight-scale cam plate and canopy-hinge cam linkage driving dual fail-closed mechanical UV shutter locks.",
            "3. Mount counterbalanced clamshell canopy on rear pillow-block hinge shaft and gas-strut clevis brackets.",
            "4. Thread twin 3-tendon Shore-30A silicone + POM-disc continuum arms, install wipe-web cassette, and verify UV shutter lockout.",
        ],
        "serviceability_notes": "Dual independent steel cams physically block UV shutter opening if canopy > 0.5 deg or bed_occupancy_kg > 0 kg.",
    },
    "m10": {
        "cots_fastener_schedule": [
            {"item": "M8x25 SHCS + T-nuts (4-arch commercial conveyor frame)", "qty_est": 88, "cad_modeled": False},
            {"item": "6001-2RS shielded ball bearings (17 conveyor transfer rollers)", "qty_est": 34, "cad_modeled": False},
            {"item": "Conveyor drive timing belt + NEMA-23 geared roller drive", "qty_est": 1, "cad_modeled": False},
            {"item": "POM lateral V-guide rollers (indexed cradle pallet tracking)", "qty_est": 4, "cad_modeled": False},
            {"item": "Hardwired E-stop mushroom switch + mechanical stop-pin spring", "qty_est": 1, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Erect 4-arch modular aluminum frame, hollow operator E-stop pedestal, and side bearing strips housing 17 conveyor rollers.",
            "2. Install conveyor drive motor + belt guard, lateral pallet V-guides, and fail-closed mechanical entry-gate/E-stop pallet stop pin.",
            "3. Fit Arch 2 peel/seal head, Arch 3 wash/wipe/dry head with 12 N magnetic breakaway collar, and Arch 4 diaper apply head.",
            "4. Seat lightweight pocketed washdown cradle pallet, wipe-web cassette, and under-arch sealed twist-bagger waste pail.",
        ],
        "serviceability_notes": "Removable cradle pallet lifts off rollers for sanitization; mechanical steel stop-pin blocks pallet indexing when gate or E-stop is active.",
    },
    "m11": {
        "cots_fastener_schedule": [
            {"item": "M6x20 SHCS + 35 mm extrusion corner brackets (chassis)", "qty_est": 56, "cad_modeled": False},
            {"item": "SK22 shaft supports + LM22UU pillow blocks (twin 22 mm shuttle rails)", "qty_est": 8, "cad_modeled": False},
            {"item": "SFU1605 ballscrew / TR12 leadscrew + NEMA-23 shuttle drive", "qty_est": 1, "cad_modeled": False},
            {"item": "N52 magnetic breakaway elevator coupling kit (<=10 N cap)", "qty_est": 1, "cad_modeled": False},
            {"item": "Stainless compression springs (downward power-loss elevator retract)", "qty_est": 2, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Build 35 mm pedestal chassis, 2 mm aluminum cladding, drip pan, and aperture-preserving underside-pocketed structural deck.",
            "2. Bolt twin 22 mm hardened shuttle shafts into SK22 end supports, install LM22UU shuttle carriage blocks and NEMA-23 leadscrew drive.",
            "3. Assemble vertical elevator column with downward gravity + spring power-loss retraction and calibrated <=10 N magnetic coupling.",
            "4. Drop in 3 dishwasher-safe modular cassettes (Peel/Seal, Wash-Wipe-Dry, Pre-Spread Apply), seamless open-aperture PU cradle, and sealed waste pail.",
        ],
        "serviceability_notes": "0.00 kg overhead moving mass; all 3 cassettes slide out from the front bay for washdown without disturbing the drive train.",
    },
    "m12": {
        "cots_fastener_schedule": [
            {"item": "M6x20 SHCS + frame gussets (chassis & rear actuator tower)", "qty_est": 44, "cad_modeled": False},
            {"item": "608-2RS flanged bearings (5-bar shoulder, elbow & wrist joints)", "qty_est": 10, "cad_modeled": False},
            {"item": "Stainless clevis pins + circlips (5-bar parallel clevis joints)", "qty_est": 6, "cad_modeled": False},
            {"item": "12V centrifugal low-pressure blower + <=5.0 kPa brass relief valve", "qty_est": 1, "cad_modeled": False},
            {"item": "Silicone tubing + barbed quick-disconnect manifold fittings", "qty_est": 3, "cad_modeled": False},
            {"item": "5/16 in x 3 in rear wall anti-tip stud lag bolts + M8 tilt-wheel shoulder axles", "qty_est": 4, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble chassis frame, ASTM-F2057 rear wall anti-tip brackets, recessed tilt-and-roll nursery wheels, hollow rear actuator/blower pedestal, and pocketed structural bed deck.",
            "2. Mount low-pressure blower scroll, mechanical <=5 kPa pressure-relief valve body, and 3-chamber Shore-30A silicone hip-lift bladders.",
            "3. Install rear base-mounted NEMA-23 shoulder motors, hollow 12x8 mm 6061-T6 vertical torque tubes, flanged bearing housings, and DXF 5-bar parallel links with clevis pins.",
            "4. Attach ultra-light (<150 g B-Rep) foam-shrouded 8 N magnetic breakaway head, wipe-web cassette, and sealed under-bed waste bin.",
        ],
        "serviceability_notes": "All motors sit behind the rear structural wall; silicone bladder pad wipes clean seamlessly and vents passively on power cut.",
    },
    "m13": {
        "cots_fastener_schedule": [
            {"item": "M8x25 SHCS + frame bolts (rear pedestal & chassis)", "qty_est": 48, "cad_modeled": False},
            {"item": "7206B angular-contact trunnion bearings (main C-arm pivot)", "qty_est": 2, "cad_modeled": False},
            {"item": "V-groove Delrin guide rollers (orbital arc follower carriage)", "qty_est": 4, "cad_modeled": False},
            {"item": "HTD-5M drive belt + flanged timing pulley (orbital drive)", "qty_est": 1, "cad_modeled": False},
            {"item": "M10 counterweight clamp studs + Shore-70A rear detent bumper", "qty_est": 1, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble table chassis, hollow rear pedestal base, pocketed bed deck, and lower sealed waste pail bay.",
            "2. Fit angular-contact trunnion bearing housing, orbital drive timing pulley, NEMA-23 drive bracket, and rear elastomer detent bumper.",
            "3. Mount curved aluminum C-arm rail, bolted steel rear static counterweight (verifying negative net gravity torque), and V-roller carriage.",
            "4. Attach spring-limited radial plunge head with 12 N magnetic breakaway collar, wipe-web cassette, and rear diaper magazine.",
        ],
        "serviceability_notes": "Only 2 active DOF in indexed_cassette mode (3 in standard_tabbed); entire C-arm parks behind the bed for unobstructed access.",
    },
    "m14": {
        "cots_fastener_schedule": [
            {"item": "M5x16 stainless SHCS + brass heat-set inserts (tabletop frame)", "qty_est": 34, "cad_modeled": False},
            {"item": "Silicone non-slip tabletop foot pads + edge lip bumpers", "qty_est": 4, "cad_modeled": False},
            {"item": "Calibrated stainless torsion springs (<=8.5 N wrap-wing ceiling)", "qty_est": 2, "cad_modeled": False},
            {"item": "1.5 mm stainless Bowden cable + lined housing + bulkhead ferrules", "qty_est": 1, "cad_modeled": False},
            {"item": "Drawer slide guides + 14-tooth ratchet pawl return spring", "qty_est": 2, "cad_modeled": False},
        ],
        "assembly_sequence": [
            "1. Assemble compact tabletop chassis with non-slip foot pads, slide-out waste drawer rails, and aperture-preserving pocketed deck.",
            "2. Fit curved wrap-wings with torsion-spring hinge barrels (<=8.5 N cap) and dual caregiver / parallel-jaw humanoid handles.",
            "3. Route Bowden cable through bulkhead ferrules from floor foot-treadle to 14-tooth one-way wipe-web ratchet cassette.",
            "4. Seat seamless removable washdown elastomer cradle and verify slide-out waste drawer presence-interlock cam.",
        ],
        "serviceability_notes": "Zero electronics, <=360 mm tabletop height; cradle, wipe-web cassette, and sealed waste drawer all detach for sink/dishwasher cleaning.",
    },
}


def classify_bom_part(row: dict[str, Any]) -> str:
    """Deterministically bucket an exact CAD BOM row into one of 4 sub-BOM procurement categories."""
    name = str(row["name"]).lower()
    mat = str(row["material"]).lower()
    sub = str(row["subsystem"]).lower()
    cat = str(row["category"]).lower()
    printable = bool(row.get("printable", False))

    if printable or cat == "printable-study":
        return "printable_petg_pom"

    soft_tokens = (
        "foam",
        "silicone",
        "elastomer",
        "fabric",
        "diaper",
        "wipe_web",
        "belt",
        "pad",
        "mattress",
        "bolster",
        "bladder",
        "bumper",
        "gasket",
        "bag",
        "liner",
        "rubber",
    )
    if any(tok in mat for tok in ("pu_foam", "silicone", "tpu", "rubber", "fabric", "diaper", "elastomer")):
        return "soft_contact_and_consumables"
    if any(tok in name for tok in ("diaper", "wipe_roll", "wipe_web_strip", "waste_bag", "mattress", "foam_pad", "bladder")):
        return "soft_contact_and_consumables"

    cots_tokens = (
        "bearing",
        "pillow",
        "sk_",
        "shaft_support",
        "motor",
        "nema",
        "pulley",
        "idler",
        "clevis",
        "pin",
        "hinge",
        "knuckle",
        "strut",
        "spring",
        "latch",
        "caster",
        "wheel",
        "valve",
        "blower",
        "roller",
        "shaft",
        "rod",
        "screw",
        "leadscrew",
        "ballscrew",
        "bushing",
        "magnet",
        "breakaway",
        "tendon",
        "winch",
        "bowden",
        "ferrule",
        "foot_pad",
        "stopper",
        "stop_",
        "cam",
        "pawl",
        "ratchet",
        "interlock",
        "collar",
        "coupler",
        "carriage",
        "linear_rail",
        "slide",
        "dock",
    )
    if (
        cat in ("cots-hardware", "actuator", "safety-interlock")
        or any(tok in name for tok in cots_tokens)
        or (mat == "steel" and sub not in ("chassis", "cabinet_base", "table_frame"))
    ):
        return "cots_hardware_and_drive"

    if any(tok in name for tok in soft_tokens):
        return "soft_contact_and_consumables"

    return "fabricated_structural"


def build_machine_sub_bom(
    mid: str,
    profile: dict[str, Any],
    bom_rows: list[dict[str, Any]],
) -> dict[str, Any]:
    """Build and validate a structured ``machines/<id>/sub-bom.json`` payload."""
    key = mid.strip().lower()
    meta = MACHINE_SUB_BOM_METADATA[key]

    buckets: dict[str, list[dict[str, Any]]] = {c: [] for c in SUB_BOM_CATEGORIES}
    for row in bom_rows:
        bucket = classify_bom_part(row)
        buckets[bucket].append(
            {
                "name": str(row["name"]),
                "subsystem": str(row["subsystem"]),
                "material": str(row["material"]),
                "moving": bool(row["moving"]),
                "printable": bool(row["printable"]),
                "est_mass_kg": round(float(row["est_mass_kg"]), 4),
                "description": str(row.get("description") or row["name"]),
            }
        )

    groups_out: dict[str, Any] = {}
    total_parts = 0
    total_mass = 0.0
    for c in SUB_BOM_CATEGORIES:
        parts_list = sorted(buckets[c], key=lambda p: (p["subsystem"], p["name"]))
        g_mass = round(sum(p["est_mass_kg"] for p in parts_list), 3)
        total_parts += len(parts_list)
        total_mass += sum(p["est_mass_kg"] for p in parts_list)
        groups_out[c] = {
            "part_count": len(parts_list),
            "est_mass_kg": g_mass,
            "parts": parts_list,
        }

    payload = {
        "schema": SUB_BOM_SCHEMA,
        "schema_version": 1,
        "machine_id": key,
        "code": key.upper(),
        "display_name": profile["display_name"],
        "short_name": profile["short_name"],
        "archetype_label": profile["archetype_label"],
        "diaper_mode_reference": "standard_tabbed",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "cad_bom_totals": {
            "part_count": total_parts,
            "printable_part_count": groups_out["printable_petg_pom"]["part_count"],
            "cots_modeled_part_count": groups_out["cots_hardware_and_drive"]["part_count"],
            "fabricated_part_count": groups_out["fabricated_structural"]["part_count"],
            "soft_consumable_part_count": groups_out["soft_contact_and_consumables"]["part_count"],
            "total_estimated_mass_kg": round(total_mass, 3),
        },
        "groups": groups_out,
        "cots_fastener_schedule": list(meta["cots_fastener_schedule"]),
        "assembly_sequence": list(meta["assembly_sequence"]),
        "serviceability_notes": str(meta["serviceability_notes"]),
    }
    return validate_machine_sub_bom(payload, profile=profile, expected_machine_id=key)


def validate_machine_sub_bom(
    data: dict[str, Any],
    *,
    profile: dict[str, Any] | None = None,
    expected_machine_id: str | None = None,
) -> dict[str, Any]:
    """Strictly validate ``machines/<id>/sub-bom.json`` and optionally reconcile against ``profile.json``."""
    if not isinstance(data, dict):
        raise SchemaValidationError("sub-bom.json must be a JSON object")
    validate_no_host_paths(data, source="sub-bom.json")

    if data.get("schema") != SUB_BOM_SCHEMA:
        raise SchemaValidationError(f"sub-bom.schema must be {SUB_BOM_SCHEMA!r}")
    if data.get("schema_version") != 1:
        raise SchemaValidationError("sub-bom.schema_version must be 1")

    mid = data.get("machine_id")
    if mid not in EXPECTED_MACHINE_IDS:
        raise SchemaValidationError(f"sub-bom.machine_id invalid: {mid!r}")
    if expected_machine_id is not None and mid != expected_machine_id:
        raise SchemaValidationError(f"sub-bom.machine_id {mid!r} != {expected_machine_id!r}")
    if data.get("code") != mid.upper():
        raise SchemaValidationError(f"sub-bom.code must be {mid.upper()!r}")

    validate_status_boundary(data.get("status_boundary", {}), require_all=True)

    groups = data.get("groups")
    if not isinstance(groups, dict) or set(groups.keys()) != set(SUB_BOM_CATEGORIES):
        raise SchemaValidationError(f"sub-bom.groups must contain exact keys {SUB_BOM_CATEGORIES}")

    sum_parts = 0
    sum_mass = 0.0
    for cat in SUB_BOM_CATEGORIES:
        grp = groups[cat]
        if not isinstance(grp, dict) or not isinstance(grp.get("parts"), list):
            raise SchemaValidationError(f"sub-bom.groups.{cat} invalid")
        if grp.get("part_count") != len(grp["parts"]):
            raise SchemaValidationError(f"sub-bom.groups.{cat}.part_count mismatch")
        sum_parts += len(grp["parts"])
        sum_mass += sum(float(p["est_mass_kg"]) for p in grp["parts"])

    totals = data.get("cad_bom_totals")
    if not isinstance(totals, dict):
        raise SchemaValidationError("sub-bom.cad_bom_totals must be an object")
    if totals.get("part_count") != sum_parts:
        raise SchemaValidationError(f"sub-bom total part_count {totals.get('part_count')} != {sum_parts}")
    if abs(float(totals.get("total_estimated_mass_kg", -1.0)) - sum_mass) > 0.05:
        raise SchemaValidationError("sub-bom total_estimated_mass_kg does not match sum of parts")

    sched = data.get("cots_fastener_schedule")
    if not isinstance(sched, list) or not sched:
        raise SchemaValidationError("sub-bom.cots_fastener_schedule must be a non-empty list")
    for idx, item in enumerate(sched):
        if not isinstance(item, dict) or item.get("cad_modeled") is not False:
            raise SchemaValidationError(
                f"sub-bom.cots_fastener_schedule[{idx}] must explicitly set cad_modeled=false"
            )

    seq = data.get("assembly_sequence")
    if not isinstance(seq, list) or len(seq) < 3:
        raise SchemaValidationError("sub-bom.assembly_sequence must have at least 3 ordered steps")

    if profile is not None:
        std = profile["diaper_mode_metrics"]["standard_tabbed"]
        if totals["part_count"] != int(std["bom_part_count"]):
            raise SchemaValidationError(
                f"{mid}: sub-bom part_count {totals['part_count']} != profile bom_part_count {std['bom_part_count']}"
            )
        if abs(float(totals["total_estimated_mass_kg"]) - float(std["total_estimated_mass_kg"])) > 0.08:
            raise SchemaValidationError(
                f"{mid}: sub-bom mass {totals['total_estimated_mass_kg']} != profile mass {std['total_estimated_mass_kg']}"
            )

    return data


def validate_all_sub_boms(root: Path) -> dict[str, dict[str, Any]]:
    """Validate all 14 ``machines/<id>/sub-bom.json`` files against their profiles."""
    out: dict[str, dict[str, Any]] = {}
    for mid in EXPECTED_MACHINE_IDS:
        prof = load_machine_profile(root, mid)
        path = root / "machines" / mid / "sub-bom.json"
        raw = loads_strict_json(path.read_text(encoding="utf-8"), source=f"machines/{mid}/sub-bom.json")
        out[mid] = validate_machine_sub_bom(raw, profile=prof, expected_machine_id=mid)
    return out


def generate_sub_boms_from_gallery_manifest(root: Path) -> dict[str, dict[str, Any]]:
    """Generate and validate all 14 ``machines/<id>/sub-bom.json`` files from ``web/gallery-manifest.json`` + profiles."""
    gm_path = root / "web" / "gallery-manifest.json"
    gm = loads_strict_json(gm_path.read_text(encoding="utf-8"), source="web/gallery-manifest.json")
    gm_by_id = {m["machine_id"]: m for m in gm["machines"]}
    out: dict[str, dict[str, Any]] = {}
    for mid in EXPECTED_MACHINE_IDS:
        prof = load_machine_profile(root, mid)
        sub_bom = build_machine_sub_bom(mid, prof, gm_by_id[mid]["bom"])
        write_json_clean(root / "machines" / mid / "sub-bom.json", sub_bom)
        out[mid] = sub_bom
    return validate_all_sub_boms(root)


def render_sub_bom_readme_section(sub_bom: dict[str, Any], profile: dict[str, Any]) -> str:
    """Render a concise, exact-data-backed Sub-BOM, Hardware Schedule & Studio section for machines/<id>/README.md."""
    mid = sub_bom["machine_id"]
    totals = sub_bom["cad_bom_totals"]
    groups = sub_bom["groups"]
    sim = profile["simulation_summary"]
    std = profile["diaper_mode_metrics"]["standard_tabbed"]
    idx = profile["diaper_mode_metrics"]["indexed_cassette"]

    bucket_labels = (
        ("fabricated_structural", "Fabricated Structural (CNC / Sheet / Tube / Ply)"),
        ("printable_petg_pom", "3D-Printable Study Parts (PETG / POM, <=250 mm bed)"),
        ("cots_hardware_and_drive", "Modeled COTS Hardware, Bearings & Drives"),
        ("soft_contact_and_consumables", "Soft Contact, Elastomers & Consumables"),
    )
    lines = [
        "<!-- BEGIN SUB-BOM DOSSIER -->",
        "## Sub-BOM, Hardware Schedule & Assembly Dossier",
        "",
        f"Structured machine-readable artifacts: [`profile.json`](profile.json) | [`sub-bom.json`](sub-bom.json) | [`subsystem-evidence.json`](subsystem-evidence.json).",
        "",
        f"- **Exact CAD BOM (`standard_tabbed` / `indexed_cassette`):** `{std['bom_part_count']}` / `{idx['bom_part_count']}` solids (`{totals['total_estimated_mass_kg']:.2f} kg` total; `{std['moving_mass_in_occupant_zone_kg']:.3f} kg` moving in occupant zone; `{std['active_dof']} -> {idx['active_dof']}` active DOF, `{std['manual_dof']}` manual DOF).",
        f"- **MuJoCo 4.1.0 & Studio Verification (Simulation Only):** `{sim['gauntlet_passed_runs']}/{sim['gauntlet_total_runs']}` phantom sizes (`{sim['gauntlet_passed_scenarios']}/{sim['gauntlet_total_scenarios']}` scenarios PASS), `max {sim['mjcf_max_collision_hull_verts']}v` convex collision hulls, available as Studio preset `{mid}` (`STUDIO_PRESET_MACHINES`). All 6 physical protective functions remain `unmeasured` on hardware.",
        "",
        "### Modeled CAD Sub-BOM Breakdown (`standard_tabbed`)",
        "",
        "| Procurement / Fabrication Bucket | Modeled Solids | Est. Mass (kg) | Sample Key Components |",
        "|---|---:|---:|---|",
    ]
    for key, label in bucket_labels:
        grp = groups[key]
        sample = ", ".join(f"`{p['name']}`" for p in grp["parts"][:4])
        if len(grp["parts"]) > 4:
            sample += f", ... (+{len(grp['parts']) - 4} more)"
        lines.append(f"| {label} | {grp['part_count']} | {grp['est_mass_kg']:.3f} | {sample or 'none'} |")
    lines.append(
        f"| **Total Modeled CAD Assembly** | **{totals['part_count']}** | **{totals['total_estimated_mass_kg']:.3f}** | Reconciled 100% with `profile.json` |"
    )
    lines.extend(
        [
            "",
            "### Unmodeled COTS Fastener & Hardware Schedule (`cad_modeled: false`)",
            "",
            "| COTS Component / Fastener Callout | Est. Qty | Modeled in B-Rep? |",
            "|---|---:|---|",
        ]
    )
    for row in sub_bom["cots_fastener_schedule"]:
        lines.append(f"| {row['item']} | {row['qty_est']} | No (`cad_modeled: false`) |")

    lines.extend(
        [
            "",
            "### Assembly Sequence & Serviceability",
            "",
        ]
    )
    for step in sub_bom["assembly_sequence"]:
        lines.append(f"- {step}")
    lines.extend(
        [
            f"- **Serviceability:** {sub_bom['serviceability_notes']}",
            "",
            "<!-- END SUB-BOM DOSSIER -->",
        ]
    )
    text = "\n".join(lines) + "\n"
    validate_no_host_paths(text, source=f"machines/{mid}/README.md")
    return text


def sync_machine_readmes(root: Path) -> int:
    """Idempotently update the Sub-BOM & Assembly Dossier block in all 14 ``machines/<id>/README.md`` files."""
    sub_boms = validate_all_sub_boms(root)
    updated = 0
    begin_marker = "<!-- BEGIN SUB-BOM DOSSIER -->"
    end_marker = "<!-- END SUB-BOM DOSSIER -->"
    for mid in EXPECTED_MACHINE_IDS:
        prof = load_machine_profile(root, mid)
        readme_path = root / "machines" / mid / "README.md"
        orig = readme_path.read_text(encoding="utf-8")
        section = render_sub_bom_readme_section(sub_boms[mid], prof)
        if begin_marker in orig and end_marker in orig:
            pre = orig.split(begin_marker, 1)[0].rstrip()
            post = orig.split(end_marker, 1)[1].lstrip("\n")
            new_text = f"{pre}\n\n{section}" + (f"\n{post}" if post else "")
        else:
            new_text = orig.rstrip() + "\n\n" + section
        validate_no_host_paths(new_text, source=f"machines/{mid}/README.md")
        readme_path.write_text(new_text, encoding="utf-8")
        updated += 1
    return updated


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.sub_bom",
        description="Stdlib-only generator and validator for M01..M14 structured sub-BOM files.",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="Validate all 14 machines/<id>/sub-bom.json files")
    group.add_argument(
        "--generate",
        action="store_true",
        help="Generate all 14 machines/<id>/sub-bom.json files from web/gallery-manifest.json and profiles",
    )
    parser.add_argument(
        "--sync-readmes",
        action="store_true",
        help="Update the Sub-BOM & Assembly Dossier block in all 14 machines/<id>/README.md files",
    )
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else Path(__file__).resolve().parents[2]

    try:
        if args.generate:
            res = generate_sub_boms_from_gallery_manifest(base)
            readmes_synced = sync_machine_readmes(base) if args.sync_readmes else 0
            print(
                json.dumps(
                    {
                        "status": "generated",
                        "sub_boms_validated": len(res),
                        "total_cad_parts": sum(v["cad_bom_totals"]["part_count"] for v in res.values()),
                        "readmes_synced": readmes_synced,
                    },
                    indent=2,
                )
            )
            return 0
        res = validate_all_sub_boms(base)
        readmes_synced = sync_machine_readmes(base) if args.sync_readmes else 0
        print(
            json.dumps(
                {
                    "status": "verified",
                    "sub_boms_validated": len(res),
                    "total_cad_parts": sum(v["cad_bom_totals"]["part_count"] for v in res.values()),
                    "readmes_synced": readmes_synced,
                },
                indent=2,
            )
        )
        return 0
    except (SchemaValidationError, FileNotFoundError, KeyError, OSError) as exc:
        print(json.dumps({"status": "error", "error": str(exc)}, indent=2), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = [
    "MACHINE_SUB_BOM_METADATA",
    "SUB_BOM_CATEGORIES",
    "SUB_BOM_SCHEMA",
    "build_machine_sub_bom",
    "classify_bom_part",
    "generate_sub_boms_from_gallery_manifest",
    "render_sub_bom_readme_section",
    "sync_machine_readmes",
    "validate_all_sub_boms",
    "validate_machine_sub_bom",
]
