"""Zero-dependency Hardware Safety Wiring Netlists, Single-Fault FMEA & Vector SVG Schematics.

Covers all 10 residential bench-pack machines (7 Tier A residential champions + 3 Tier B residential architectures):
- ``M11`` Under-Bed 3-Cassette Lift-Shuttle (120 V AC GFCI -> 24 V DC Dual-Channel STO + Passive Thermal Cutoff)
- ``M12`` Soft-Pneumatic <5 kPa + Base-Driven 5-Bar (12 V / 4S2P LiFePO4 Dual-Channel STO + 4.5 kPa Mechanical Relief)
- ``M14`` Zero-Electronics Mechanical Assist Cradle (0 W Purely Mechanical Energy-Flow & Physical Cam Interlocks)
- ``M05`` Wall-Mount Foldaway Changer (120 V AC GFCI -> 24 V DC Dual-Channel STO + Fold-Stow Limit Switch)
- ``M02`` Portable Clamshell ChangePod (12 V LiFePO4 / Adapter Dual-Channel STO + Clamshell Lid Interlock)
- ``M08`` Zero-Electronics Semi-Auto Mechanical Table (0 W Mechanical Linkage & Pedal Ratchet Interlocks)
- ``M06`` TravelSuitcase IATA Carry-On Automated Changer (12 V Battery Dual-Channel STO + Leg/Outrigger Interlock)
- ``M13`` Doorway-Passing 2-DOF Counterbalanced C-Arm (120 V AC GFCI -> 24 V DC Dual-Channel STO + Magnetic Breakaway)
- ``M01`` Full Normalized 3-DOF Gantry Changer (120 V AC GFCI -> 24 V DC Dual-Channel STO + Upward Spring Z-Mast + Passive Thermal Cutoff)
- ``M03`` RoboNanny Dual 5-DOF Bench Changer (120 V AC GFCI -> 24 V DC Dual-Channel STO + Dual 12 N Quick-Change Wrists + Upward Z-Columns)

Also validates ``machines/btp-test-rig-summary.json`` and renders:
- ``machines/{m01,m02,m03,m05,m06,m08,m11,m12,m13,m14}/safety-wiring.json``
- ``web/schematics/{m01,m02,m03,m05,m06,m08,m11,m12,m13,m14}_safety_schematic.svg`` (tracked crisp vector schematics)
- ``docs/SAFETY_WIRING_AND_TEST_RIG.md``

Zero third-party imports; runs cleanly under stock ``python3``.
Status boundary: strictly simulation-only / analytical hobby studies pending owner review
(``simulation_only: true``, ``physical_operation_authorized: false``,
``manufacturing_release: false``, ``hardware_status: "unmeasured"``).
"""

from __future__ import annotations

import argparse
import html
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from diaper_machines.ledger import (
    REQUIRED_PROTECTIVE_FUNCTIONS,
    load_machine_profile,
    load_subsystem_evidence,
    loads_strict_json,
    validate_no_currency as _check_no_currency,
    validate_no_host_paths,
    write_json_clean,
)
from diaper_machines.schemas import (
    BENCH_PACK_MACHINES,
    REQUIRED_STATUS_BOUNDARY,
    SchemaValidationError,
    validate_status_boundary,
)

SAFETY_WIRING_SCHEMA = "diaper-changing-machines/safety-wiring-netlist/1"
BTP_TEST_RIG_SUMMARY_SCHEMA = "diaper-changing-machines/btp-test-rig-summary/1"
SAFETY_SCHEMATIC_MACHINES: tuple[str, ...] = BENCH_PACK_MACHINES
_SHA256_HEX_RE = re.compile(r"^[0-9a-f]{64}$")
VALID_SAFETY_ROLES: tuple[str, ...] = (
    "hardware_cutoff",
    "passive_mechanical",
    "power_source",
    "actuator",
    "logic_non_safety",
    "test_point",
)


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def _load_bench_pack(root: Path, mid: str) -> dict[str, Any]:
    path = root / "machines" / mid / "bench-prototype-pack.json"
    return loads_strict_json(path.read_text(encoding="utf-8"), source=f"machines/{mid}/bench-prototype-pack.json")


def _btp_traceability_from_pack(
    pack: dict[str, Any],
    module_map: dict[str, tuple[str, list[str], list[str]]],
) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    for btp in pack["bench_test_protocol"]:
        tid = str(btp["test_id"])
        rig_mod, tps, nets = module_map[tid]
        rows.append(
            {
                "test_id": tid,
                "title": str(btp["title"]),
                "maps_to_protective_function": btp["maps_to_protective_function"],
                "rig_module": rig_mod,
                "test_points": list(tps),
                "verified_nets": list(nets),
                "acceptance_criteria": str(btp["acceptance_criteria"]),
                "hardware_status": "unmeasured",
                "bench_measurements": [],
            }
        )
    return rows


def build_m11_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m11")
    load_subsystem_evidence(base, "m11")
    pack = _load_bench_pack(base, "m11")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil)", ["TP5"], ["NET-M11-MECH-BREAKAWAY"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M11-24V-SW", "NET-M11-MECH-RETRACT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M11-ESTOP-CH1", "NET-M11-ESTOP-CH2", "NET-M11-24V-SW"]),
        "BTP-04": ("R4 (Module C Thermal/Pressure Block)", ["TP6"], ["NET-M11-THERM-CUTOFF", "NET-M11-GRAV-MIST"]),
        "BTP-05": ("Physical BOM / Wiring Audit", [], ["NET-M11-NO-UVC"]),
        "BTP-06": ("R6 (Inert Datum + Tracer Audit)", [], ["NET-M11-IPX4-BARRIER"]),
        "BTP-07": ("R5 (Module D 557 N Proof Saddle)", [], ["NET-M11-FRAME-LOAD"]),
        "BTP-08": ("R5 + R6 (250 N Pull Clevis & Datum)", [], ["NET-M11-WALL-ANTITIP"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m11",
        "code": "M11",
        "display_name": prof["display_name"],
        "architecture_class": "dual_channel_24v_sto_plus_passive_thermal",
        "schematic_svg_path": "web/schematics/m11_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {
                "domain_id": "DOM-AC-IN",
                "name": "120 V AC Residential GFCI Input",
                "nominal_rating": "120 V AC, 15 A GFCI outlet -> 5 A slow-blow inlet fuse",
                "safety_isolated": True,
                "notes": "Double-insulated Class-II enclosed PSU; zero mains wiring inside changing bay.",
            },
            {
                "domain_id": "DOM-24V-SAFE",
                "name": "Switched 24 V DC Hardware-STO Actuator Bus",
                "nominal_rating": "24 V DC, 8 A fuse, cut upstream by force-guided dual-channel safety relay",
                "safety_isolated": True,
                "notes": "De-energizes all 3 stepper drivers in <= 25 ms independently of MCU firmware; triggers downward gravity+spring retract on SFU1204 elevators.",
            },
            {
                "domain_id": "DOM-THERM-PASSIVE",
                "name": "Gravity-Head Warm Mist & Mechanical Thermal Cutoff",
                "nominal_rating": "<= 15 kPa gravity head, <= 38 C wax TMV + 40 C series bimetallic thermal fuse",
                "safety_isolated": True,
                "notes": "Heater power passes through series mechanical 40 C snap-action thermal fuse independent of firmware.",
            },
            {
                "domain_id": "DOM-5V-LOGIC",
                "name": "Isolated 5 V DC Non-Safety MCU Logic Rail",
                "nominal_rating": "5 V DC, 2 A isolated buck converter (step/dir & limit switches only)",
                "safety_isolated": False,
                "notes": "Strictly non-safety: MCU firmware cannot override E-stop, safety relay, thermal fuse, or 10 N magnetic breakaway.",
            },
        ],
        "components": [
            {"id": "GFCI1", "label": "120 V AC GFCI + 5 A Fuse", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "120 V AC residential GFCI receptacle + IEC C14 5 A fuse", "hardware_status": "unmeasured"},
            {"id": "PSU1", "label": "24 V DC 10 A Class-II PSU", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "UL-listed enclosed 24 V DC 240 W isolated supply", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts (CH1 + CH2), latching twist-release", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "Dual-channel redundant NO force-guided contactors (PNOZ-class, STO <= 25 ms)", "hardware_status": "unmeasured"},
            {"id": "DRV_X", "label": "NEMA-23 Shuttle Driver", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "24 V stepper driver for 3-cassette under-bed linear shuttle", "hardware_status": "unmeasured"},
            {"id": "DRV_Z", "label": "2x NEMA-17 Elevator Drivers", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "24 V drivers on backdrivable SFU1204 ballscrews + 14 N downward return springs", "hardware_status": "unmeasured"},
            {"id": "MAG1", "label": "10 N Magnetic Breakaway", "domain": "DOM-24V-SAFE", "safety_role": "passive_mechanical", "spec": "Calibrated N52 non-shunted magnetic elevator fork decouple <= 10 N", "hardware_status": "unmeasured"},
            {"id": "THRM1", "label": "40 C Bimetallic Thermal Fuse", "domain": "DOM-THERM-PASSIVE", "safety_role": "hardware_cutoff", "spec": "Series mechanical snap-action thermal cutoff on 24 V heater rail (<= 40 C)", "hardware_status": "unmeasured"},
            {"id": "TMV1", "label": "38 C Wax Thermostatic Valve", "domain": "DOM-THERM-PASSIVE", "safety_role": "passive_mechanical", "spec": "Gravity-fed (<= 15 kPa) mechanical wax mixing valve capping mist <= 38 C", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V MCU Motion Controller", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled Step/Dir signals only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M11-AC-IN", "from": "GFCI1", "to": "PSU1", "medium": "16 AWG L/N/PE", "rating": "120 V AC / 5 A", "channel": "MAINS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-ESTOP-CH1", "from": "PSU1", "to": "KSAFE1", "medium": "20 AWG via ESTOP1 NC1", "rating": "24 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-ESTOP-CH2", "from": "PSU1", "to": "KSAFE1", "medium": "20 AWG via ESTOP1 NC2", "rating": "24 V DC / 0.2 A", "channel": "CH2", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-24V-SW", "from": "KSAFE1", "to": "DRV_X,DRV_Z", "medium": "14 AWG switched bus (8 A fuse)", "rating": "24 V DC / 8 A", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-THERM-CUTOFF", "from": "KSAFE1", "to": "THRM1", "medium": "18 AWG via 40 C thermal fuse", "rating": "24 V DC / 3 A", "channel": "THERM", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-GRAV-MIST", "from": "TMV1", "to": "Cassette B Mist Bar", "medium": "6 mm food-grade silicone tube", "rating": "<= 15 kPa, <= 38 C", "channel": "FLUID", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-MECH-BREAKAWAY", "from": "DRV_Z", "to": "MAG1", "medium": "Calibrated N52 magnetic fork", "rating": "<= 10.0 N decouple", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-MECH-RETRACT", "from": "MAG1", "to": "Lower Park Stop", "medium": "SFU1204 + 14 N return springs", "rating": "Downward <= 0.50 s", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M11-STEP-DIR", "from": "MCU1", "to": "DRV_X,DRV_Z", "medium": "24 AWG optocoupled signals", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 CH1 NC Contact Sense", "instrument": "Oscilloscope CH1 (10x probe)", "expected_range": "24 V -> 0 V on press (< 2 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Safety Relay Coil Drive", "instrument": "Oscilloscope CH2", "expected_range": "24 V -> 0 V (redundant CH1/CH2 drop)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 24 V Motor Bus (Post-STO)", "instrument": "Oscilloscope CH3", "expected_range": "24 V -> < 1 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "Elevator Stepper Phase Shunt (0.1 Ohm)", "instrument": "Oscilloscope CH4", "expected_range": "< 5% current in <= 25 ms; SFU1204 freewheels", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam Load Cell (0-50 N Bridge)", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 10.0 N nominal breakaway (<= 12.0 N WC)", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "R4 Type-K Mist Temp + 0-15 kPa Manometer", "instrument": "Thermocouple + Digital Manometer", "expected_range": "<= 38.0 C nom / <= 40.0 C fault; <= 15 kPa", "maps_to_btp": "BTP-04"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M11-01", "fault_mode": "MCU firmware hang or stuck-HIGH stepper enable GPIO", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "ESTOP1 + KSAFE1 cut 24 V motor bus upstream; MAG1 caps upward contact <= 10 N regardless of step pulses.", "firmware_required": False, "safe_state": "Bus de-energized or magnetic fork decoupled; passive downward retract.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-02", "fault_mode": "Single safety relay contact welded closed", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks re-arm via NC monitor feedback.", "firmware_required": False, "safe_state": "Switched 24 V bus interrupted; restart latched off.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-03", "fault_mode": "Mid-cycle AC mains loss or PSU trip", "affected_domain": "DOM-AC-IN", "hardware_mitigation": "Backdrivable SFU1204 ballscrews + 14 N return springs + gravity passively retract elevator downward away from bed.", "firmware_required": False, "safe_state": "100% downward retract into lower bay in <= 0.50 s.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-04", "fault_mode": "Heater MOSFET shorted ON (stuck continuous heating)", "affected_domain": "DOM-THERM-PASSIVE", "hardware_mitigation": "Series 40 C mechanical bimetallic thermal fuse opens heater circuit + mechanical 38 C wax TMV blocks hot outlet.", "firmware_required": False, "safe_state": "Outlet temperature capped <= 40.0 C; heater power isolated.", "verification_btp": "BTP-04", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-05", "fault_mode": "Elevator stalls against workspace obstruction", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Calibrated N52 magnetic breakaway fork decouples cleanly at <= 10 N nominal before pinch injury threshold.", "firmware_required": False, "safe_state": "Cassette fork decoupled; residual force <= 2.0 N.", "verification_btp": "BTP-01", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-06", "fault_mode": "Fluid splash or bio-soil spill onto deck/aperture", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Sealed perimeter drain curbs, tool-free removable drip pan, and enclosed lower-bay electrical shroud isolate 24 V bay.", "firmware_required": False, "safe_state": "Zero ingress into rails or electronics bay (IPX4 target).", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M11-07", "fault_mode": "Caregiver bump or 250 N horizontal pull on pedestal", "affected_domain": "Structural", "hardware_mitigation": "Twin rear ASTM-F2057 steel wall anti-tip brackets anchored into wall studs + 277 N unanchored MuJoCo tip base.", "firmware_required": False, "safe_state": "Zero tip-over or stud pull-out.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M11-SW-ESTOP", "description": "Routing E-stop through MCU interrupt pin only", "reason": "REJECTED — frozen firmware or shorted driver FET leaves 24 V motor bus energized."},
            {"pattern_id": "REJ-M11-TR8X2", "description": "Self-locking TR8x2 single-start elevator leadscrew", "reason": "REJECTED — cannot backdrive downward on power loss; replaced by SFU1204 ballscrew."},
            {"pattern_id": "REJ-M11-PID-ONLY-HEATER", "description": "Software PID thermostat without series mechanical thermal fuse", "reason": "REJECTED — single shorted heater MOSFET causes scald hazard."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m12_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m12")
    load_subsystem_evidence(base, "m12")
    pack = _load_bench_pack(base, "m12")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil)", ["TP5"], ["NET-M12-MECH-BREAKAWAY"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M12-12V-SW", "NET-M12-MECH-UPRETRACT", "NET-M12-PNEU-RELIEF"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M12-ESTOP-CH1", "NET-M12-ESTOP-CH2", "NET-M12-12V-SW"]),
        "BTP-04": ("R4 (Module C <5 kPa Manometer Block)", ["TP6"], ["NET-M12-BLOWER-AIR", "NET-M12-PNEU-RELIEF"]),
        "BTP-05": ("Physical BOM / Wiring Audit", [], ["NET-M12-NO-UVC"]),
        "BTP-06": ("R6 (Inert Datum + Tracer Audit)", [], ["NET-M12-SPLASH-BARRIER"]),
        "BTP-07": ("R1 + Torque/Dial Audit", [], ["NET-M12-TORQUE-TUBES"]),
        "BTP-08": ("R5 + R6 (557 N Saddle & 250 N Pull)", [], ["NET-M12-WALL-ANTITIP"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m12",
        "code": "M12",
        "display_name": prof["display_name"],
        "architecture_class": "dual_channel_12v_sto_plus_mechanical_relief",
        "schematic_svg_path": "web/schematics/m12_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {
                "domain_id": "DOM-12V-SRC",
                "name": "12 V DC Isolated Supply (or 4S2P LiFePO4 + 10 A Fuse + 45 C BMS)",
                "nominal_rating": "12.0-12.8 V DC, 10 A blade fuse (zero unshielded LiPo pouches)",
                "safety_isolated": True,
                "notes": "Extra-low-voltage (SELV) architecture; zero AC mains inside frame.",
            },
            {
                "domain_id": "DOM-12V-SAFE",
                "name": "Switched 12 V DC Hardware-STO Actuator & Blower Bus",
                "nominal_rating": "12 V DC, 8 A fuse, cut upstream by force-guided dual-channel safety relay",
                "safety_isolated": True,
                "notes": "De-energizes both base NEMA-23 5-bar drivers and 12 V centrifugal blower in <= 25 ms; triggers upward 18 N spring retract on 73 g head + gravity bladder vent.",
            },
            {
                "domain_id": "DOM-PNEU-5KPA",
                "name": "Inherently Low-Pressure (< 5 kPa) Mechanical Relief Pneumatic Loop",
                "nominal_rating": "<= 6.5 kPa centrifugal blower stall -> 4.5 kPa calibrated brass relief (Ø16 mm vent, 10.8 L/s)",
                "safety_isolated": True,
                "notes": "Physical brass poppet relief caps silicone bladder pressure strictly < 5.0 kPa (4.83 kPa WC) even under stuck-ON blower fault.",
            },
            {
                "domain_id": "DOM-5V-LOGIC",
                "name": "Isolated 5 V DC Non-Safety MCU Logic Rail",
                "nominal_rating": "5 V DC, 1.5 A isolated buck (5-bar Step/Dir & blower PWM only)",
                "safety_isolated": False,
                "notes": "Strictly non-safety: firmware cannot hold actuator bus energized or exceed 4.5 kPa mechanical relief ceiling.",
            },
        ],
        "components": [
            {"id": "SRC12", "label": "12 V SELV PSU / 4S2P LiFePO4", "domain": "DOM-12V-SRC", "safety_role": "power_source", "spec": "Class-II 12 V PSU or 4S2P 18650 LiFePO4 + 10 A fuse + 45 C NTC BMS", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts (CH1 + CH2), latching twist-release", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "12 V dual-channel force-guided safety relay (STO <= 25 ms)", "hardware_status": "unmeasured"},
            {"id": "DRV_5B", "label": "2x Base NEMA-23 Drivers", "domain": "DOM-12V-SAFE", "safety_role": "actuator", "spec": "Lower-shelf drivers coupled to hollow 12x8 mm 6061-T6 rear torque tubes", "hardware_status": "unmeasured"},
            {"id": "BLOW1", "label": "12 V Centrifugal Blower", "domain": "DOM-12V-SAFE", "safety_role": "actuator", "spec": "Inherently pressure-limited brushless blower (<= 6.5 kPa deadhead stall)", "hardware_status": "unmeasured"},
            {"id": "RV45", "label": "4.5 kPa Brass Relief Valve", "domain": "DOM-PNEU-5KPA", "safety_role": "hardware_cutoff", "spec": "Calibrated mechanical dead-weight/spring poppet (Ø16 mm orifice, 10.8 L/s vent)", "hardware_status": "unmeasured"},
            {"id": "BLAD3", "label": "3-Chamber Silicone Bladders", "domain": "DOM-PNEU-5KPA", "safety_role": "passive_mechanical", "spec": "Shore-30A cast silicone bladders (0.524 L vol; >25 kPa burst target; ~0.10 s vent)", "hardware_status": "unmeasured"},
            {"id": "HEAD8N", "label": "73 g 8 N Breakaway + 18 N Spring", "domain": "DOM-12V-SAFE", "safety_role": "passive_mechanical", "spec": "PU-foam-shrouded 73 g head with 8 N N52 breakaway & +16.65 N upward retract", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V MCU 5-Bar Controller", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller outputting optocoupled Step/Dir + blower speed", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M12-12V-MAIN", "from": "SRC12", "to": "ESTOP1", "medium": "14 AWG + 10 A blade fuse", "rating": "12 V DC / 10 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-ESTOP-CH1", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC1 loop", "rating": "12 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-ESTOP-CH2", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC2 loop", "rating": "12 V DC / 0.2 A", "channel": "CH2", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-12V-SW", "from": "KSAFE1", "to": "DRV_5B,BLOW1", "medium": "14 AWG switched bus (8 A fuse)", "rating": "12 V DC / 8 A", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-BLOWER-AIR", "from": "BLOW1", "to": "RV45", "medium": "Ø16 mm silicone duct", "rating": "<= 6.5 kPa blower stall", "channel": "PNEU", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-PNEU-RELIEF", "from": "RV45", "to": "BLAD3", "medium": "Ø16 mm riser + mechanical vent", "rating": "<= 4.5 kPa nom / < 5.0 kPa cap", "channel": "PNEU", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-MECH-BREAKAWAY", "from": "DRV_5B", "to": "HEAD8N", "medium": "Hollow 12x8 tubes + 8 N wrist", "rating": "<= 8.0 N breakaway", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-MECH-UPRETRACT", "from": "HEAD8N", "to": "Upper Hard-Stop Collar", "medium": "18 N upward return spring", "rating": "+16.65 N upward <= 0.40 s", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M12-LOGIC-CTRL", "from": "MCU1", "to": "DRV_5B,BLOW1", "medium": "24 AWG optocoupled Step/Dir + PWM", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 CH1/CH2 NC Loop Voltage", "instrument": "Oscilloscope CH1", "expected_range": "12 V -> 0 V (< 2 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Force-Guided Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "12 V -> 0 V on E-stop open", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 12 V Actuator + Blower Bus", "instrument": "Oscilloscope CH3", "expected_range": "12 V -> < 0.5 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "Blower + NEMA-23 Bus Current Shunt", "instrument": "Oscilloscope CH4", "expected_range": "< 5% current in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam Load Cell (8 N Micro-Wrist)", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 8.0 N nom (<= 10.0 N WC); residual <= 1.5 N", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "R4 0-15 kPa Manometer + Type-K Outlet Air", "instrument": "Digital Manometer + Thermocouple", "expected_range": "<= 4.85 kPa peak under stuck-ON blower; <= 35 C", "maps_to_btp": "BTP-04"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M12-01", "fault_mode": "Blower MOSFET shorted ON (100% continuous duty fault)", "affected_domain": "DOM-PNEU-5KPA", "hardware_mitigation": "Centrifugal blower stalls <= 6.5 kPa AND physical 4.5 kPa brass relief valve vents 10.8 L/s through Ø16 mm orifice.", "firmware_required": False, "safe_state": "Bladder manifold strictly < 5.0 kPa (4.83 kPa WC); zero burst risk.", "verification_btp": "BTP-04", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-02", "fault_mode": "MCU firmware hang or runaway 5-bar step pulses", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "ESTOP1 + KSAFE1 drop 12 V bus upstream; 8 N magnetic micro-wrist decouples 73 g foam head on contact.", "firmware_required": False, "safe_state": "8 N decouple (0.057 J max drop energy) or STO in <= 25 ms.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-03", "fault_mode": "Mid-cycle 12 V power loss", "affected_domain": "DOM-12V-SRC", "hardware_mitigation": "18 N upward return spring (+16.65 N net) retracts 73 g head to upper collar while bladders vent passively in ~0.10 s.", "firmware_required": False, "safe_state": "Head retracted upward <= 0.40 s; bladders ambient <= 0.50 s.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-04", "fault_mode": "Single safety relay contact welded closed", "affected_domain": "DOM-12V-SAFE", "hardware_mitigation": "Force-guided dual-channel relay opens series contactor and inhibits restart via NC monitor feedback.", "firmware_required": False, "safe_state": "Actuator + blower bus cut; fault latched.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-05", "fault_mode": "5-bar drive stall (5.0 N·m peak torque)", "affected_domain": "DOM-12V-SAFE", "hardware_mitigation": "Hollow 12x8 mm 6061-T6 torque tubes sustain 5.0 N·m with SF=8.71 shear margin while 8 N wrist limits tip contact.", "firmware_required": False, "safe_state": "Zero tube yield; tip contact <= 8 N.", "verification_btp": "BTP-01, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-06", "fault_mode": "Battery pack over-current or over-temperature (optional 4S2P LiFePO4)", "affected_domain": "DOM-12V-SRC", "hardware_mitigation": "Steel-can LiFePO4 chemistry + 10 A blade fuse + independent 45 C NTC BMS cutoff.", "firmware_required": False, "safe_state": "Pack disconnected prior to thermal rise.", "verification_btp": "BTP-03, BTP-04", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M12-07", "fault_mode": "Caregiver bump or 250 N horizontal pull", "affected_domain": "Structural", "hardware_mitigation": "Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + 230.5 N unanchored MuJoCo tip base.", "firmware_required": False, "safe_state": "Zero tip-over; doorway pass 719.5 mm <= 760 mm.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M12-COMPRESSOR", "description": "200 kPa shop or diaphragm compressor with electronic regulator", "reason": "REJECTED — single regulator failure delivers 4,368 N / bursts silicone bladders."},
            {"pattern_id": "REJ-M12-PWM-ONLY", "description": "Software-only blower PWM limit without mechanical relief valve", "reason": "REJECTED — stuck-ON MOSFET over-pressurizes bladders."},
            {"pattern_id": "REJ-M12-SOLID-STEEL", "description": "Solid Ø12 mm steel vertical shafts", "reason": "REJECTED — adds 0.647 kg unnecessary inertia (exceeds 0.75 kg combined target); replaced by hollow 12x8 mm 6061-T6 tubes."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m14_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m14")
    load_subsystem_evidence(base, "m14")
    pack = _load_bench_pack(base, "m14")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil + 10 mm Finger Probe)", ["TP5"], ["NET-M14-TORSION-CAP"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3"], ["NET-M14-PASSIVE-RETURN"]),
        "BTP-03": ("Physical Zero-Voltage Inspection + Release Audit", ["TP1"], ["NET-M14-ZERO-POWER"]),
        "BTP-04": ("Physical Zero-Heater / Zero-Pressure Audit", [], ["NET-M14-ZERO-THERM"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M14-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + Tracer & Moisture Audit)", ["TP6"], ["NET-M14-CAM-INTERLOCK", "NET-M14-RATCHET-ONEWAY"]),
        "BTP-07": ("R5 (Module D 557 N Proof Saddle + Treadle Force)", ["TP4"], ["NET-M14-BOWDEN-DRIVE", "NET-M14-BIRCH-DECK"]),
        "BTP-08": ("R5 + R6 (250 N Pull Clevis + 22 mm Grip Gauge)", ["TP2"], ["NET-M14-DRESSER-CLAMPS"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m14",
        "code": "M14",
        "display_name": prof["display_name"],
        "architecture_class": "zero_electronics_passive_mechanical_interlocks",
        "schematic_svg_path": "web/schematics/m14_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {
                "domain_id": "DOM-ZERO-ELEC",
                "name": "Zero-Voltage / Zero-Electronics Guarantee (0 V, 0 W)",
                "nominal_rating": "0 V, 0 W, 0 motors, 0 heaters, 0 batteries, 0 UV emitters",
                "safety_isolated": True,
                "notes": "Eliminates electrocution, firmware runaway, battery thermal runaway, scald, and UV exposure failure classes by physical absence.",
            },
            {
                "domain_id": "DOM-MECH-WRAP",
                "name": "Spring-Capped Manual Wrap-Wing Mechanism",
                "nominal_rating": "SS302 torsion springs (d=1.8 mm, 5.5 coils) <= 8.5 N nom / <= 12.0 N hard cap",
                "safety_isolated": True,
                "notes": "Human/parallel-jaw release immediately returns wrap-wings to neutral rest in <= 0.40 s.",
            },
            {
                "domain_id": "DOM-MECH-WIPE",
                "name": "Foot-Treadle PTFE Bowden & One-Way 14-Tooth Ratchet",
                "nominal_rating": "~17.3 N foot tap (91% PTFE Bowden efficiency), 38 mm/press one-way wipe advance",
                "safety_isolated": True,
                "notes": "14-tooth CNC POM-C ratchet physically blocks reverse soiled-web back-feed.",
            },
            {
                "domain_id": "DOM-MECH-WASTE",
                "name": "Physical Cam-Interlocked Sealed Waste Drawer & Dresser Clamps",
                "nominal_rating": "Steel cam lock blocks drawer pull while lid unlatched; 2x rear C-clamps (18-38 mm lip)",
                "safety_isolated": True,
                "notes": "No wall drilling required; Shore-30A clamp pads keep veneer stress <= 1.07 MPa (< 3.0 MPa mar limit).",
            },
        ],
        "components": [
            {"id": "HAND1", "label": "22 mm Parallel-Jaw Handles", "domain": "DOM-MECH-WRAP", "safety_role": "power_source", "spec": "High-contrast 22 mm caregiver/robot grasp handles", "hardware_status": "unmeasured"},
            {"id": "SPR1", "label": "SS302 1.8 mm Torsion Springs", "domain": "DOM-MECH-WRAP", "safety_role": "hardware_cutoff", "spec": "Calibrated 5.5-coil springs capping wrap force <= 8.5 N nom / <= 12.0 N WC", "hardware_status": "unmeasured"},
            {"id": "WING1", "label": "Compliant Silicone Wrap-Wings", "domain": "DOM-MECH-WRAP", "safety_role": "passive_mechanical", "spec": "Shore-30A flexible wings with passive return to neutral home stop", "hardware_status": "unmeasured"},
            {"id": "PED1", "label": "16 deg Hinged Foot Treadle", "domain": "DOM-MECH-WIPE", "safety_role": "power_source", "spec": "Spring-returned foot treadle (~17.3 N gentle press)", "hardware_status": "unmeasured"},
            {"id": "BOW1", "label": "PTFE-Lined Bowden Conduit", "domain": "DOM-MECH-WIPE", "safety_role": "passive_mechanical", "spec": "90 deg PTFE-lined cable (mu=0.06, 91.0% efficiency)", "hardware_status": "unmeasured"},
            {"id": "RAT1", "label": "14-Tooth One-Way POM Ratchet", "domain": "DOM-MECH-WIPE", "safety_role": "hardware_cutoff", "spec": "CNC POM-C ratchet + spring pawl preventing soiled wipe back-feed", "hardware_status": "unmeasured"},
            {"id": "CAM1", "label": "Steel Odor-Flap Cam Interlock", "domain": "DOM-MECH-WASTE", "safety_role": "hardware_cutoff", "spec": "Mechanical cam bolt locking waste drawer unless odor flap is sealed", "hardware_status": "unmeasured"},
            {"id": "CLMP1", "label": "2x Rear Dresser C-Clamps", "domain": "DOM-MECH-WASTE", "safety_role": "passive_mechanical", "spec": "18-38 mm lip steel clamps + Shore-30A pads (250 N retention target)", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M14-ZERO-POWER", "from": "DOM-ZERO-ELEC", "to": "Entire M14 Cradle", "medium": "Physical absence of electrical wiring", "rating": "0 V / 0 W", "channel": "ZERO_ELEC", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-TORSION-CAP", "from": "HAND1", "to": "WING1", "medium": "Series SS302 1.8 mm torsion springs", "rating": "<= 8.5 N nom / <= 12.0 N cap", "channel": "MECH_FORCE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-PASSIVE-RETURN", "from": "WING1", "to": "Neutral Home Stops", "medium": "Unpowered spring return", "rating": "<= 0.40 s passive return", "channel": "MECH_RET", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-BOWDEN-DRIVE", "from": "PED1", "to": "RAT1", "medium": "1.6 mm SS cable in PTFE liner", "rating": "~17.3 N input (91% eff.)", "channel": "MECH_WIPE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-RATCHET-ONEWAY", "from": "RAT1", "to": "Wipe Take-Up Spool", "medium": "14-tooth CNC POM-C ratchet", "rating": "0 mm soiled back-feed", "channel": "HYGIENE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-CAM-INTERLOCK", "from": "CAM1", "to": "Sealed Waste Drawer", "medium": "Hardened steel cam bolt", "rating": "Blocks pull while unsealed", "channel": "HYGIENE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M14-DRESSER-CLAMPS", "from": "CLMP1", "to": "Nursery Dresser Lip", "medium": "2x M8 thumbscrews + Shore-30A pads", "rating": ">= 250 N retention, <= 1.07 MPa", "channel": "STABILITY", "safety_critical": True, "bypassable_by_firmware": False},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "Zero-Electronics Continuity / BOM Audit", "instrument": "Visual BOM + Multimeter Check", "expected_range": "0 W / 0 electrical conductors", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "Dresser C-Clamp 250 N Horizontal Pull + 22 mm Gauge", "instrument": "R5 Pull Clevis + R6 22 mm Gauge", "expected_range": "< 2 mm slip at 250 N; 100% grip clearance", "maps_to_btp": "BTP-08"},
            {"tp_id": "TP3", "signal": "Wrap-Wing Passive Spring-Return Timing", "instrument": "R3 Optical Retract Gate", "expected_range": "<= 0.40 s to rest; <= 12 N rebound", "maps_to_btp": "BTP-02"},
            {"tp_id": "TP4", "signal": "Bowden Foot-Treadle Effort & 557 N Deck Deflection", "instrument": "R5 Proof Saddle + Dial Indicator", "expected_range": "<= 25 N pedal; <= 0.15 mm perm. set", "maps_to_btp": "BTP-07"},
            {"tp_id": "TP5", "signal": "Wrap-Wing S-Beam Force Cap & 10 mm Finger Probe", "instrument": "R2 S-Beam 0-50 N Anvil + Finger Probe", "expected_range": "<= 8.5 N nom (<= 12.0 N hard cap)", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "UV Fluorescent Tracer & Birch Moisture Delta", "instrument": "Blacklight + Pin Moisture Meter", "expected_range": "0 tracer seepage; moisture delta <= 2%", "maps_to_btp": "BTP-06"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M14-01", "fault_mode": "Caregiver over-pulls wrap-wing handles aggressively", "affected_domain": "DOM-MECH-WRAP", "hardware_mitigation": "Series SS302 1.8 mm torsion springs + mechanical travel stop cap wing closing force <= 12.0 N.", "firmware_required": False, "safe_state": "Force capped physically <= 12 N; immediate spring return on release.", "verification_btp": "BTP-01, BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-02", "fault_mode": "Torsion spring fatigue fracture", "affected_domain": "DOM-MECH-WRAP", "hardware_mitigation": "Broken torsion spring drops wing closing force to 0 N (fail-passive open) with zero stored pinch hazard.", "firmware_required": False, "safe_state": "Wing goes limp open; zero closing force.", "verification_btp": "BTP-01", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-03", "fault_mode": "Bowden cable snap during foot-treadle press", "affected_domain": "DOM-MECH-WIPE", "hardware_mitigation": "14-tooth one-way ratchet pawl holds soiled wipe spool locked; treadle returns passively to floor stop.", "firmware_required": False, "safe_state": "Zero soiled-web back-feed; zero occupant-zone motion.", "verification_btp": "BTP-06, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-04", "fault_mode": "Attempt to pull waste drawer while odor flap is open", "affected_domain": "DOM-MECH-WASTE", "hardware_mitigation": "Physical steel cam interlock bolt obstructs drawer rail until top chute flap is sealed closed.", "firmware_required": False, "safe_state": "Drawer physically blocked; odor/soil barrier intact.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-05", "fault_mode": "Caregiver leans or bumps cradle on slick nursery dresser", "affected_domain": "DOM-MECH-WASTE", "hardware_mitigation": "4x Shore-30A silicone feet (130.1 N unclamped slide) + 2x rear steel dresser C-clamps (+256 N retention).", "firmware_required": False, "safe_state": "Zero dresser slip or tip-over (< 3 deg tilt).", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-06", "fault_mode": "Liquid spill on Baltic birch structural deck", "affected_domain": "DOM-MECH-WASTE", "hardware_mitigation": "Seamless molded elastomer pad + raised perimeter curbs + food-safe polyurethane wood seal protect birch substrate.", "firmware_required": False, "safe_state": "Moisture delta <= 2% after washdown wipe.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M14-07", "fault_mode": "Power outage during diaper change", "affected_domain": "DOM-ZERO-ELEC", "hardware_mitigation": "0 W purely mechanical design is 100% immune to grid blackouts, battery depletion, or firmware crashes.", "firmware_required": False, "safe_state": "Uninterrupted passive operation.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M14-SPRING-22MM", "description": "Uncalibrated 2.2 mm wire torsion springs on wrap-wings", "reason": "REJECTED — exceeds 12.0 N tactile closing cap; replaced by 1.8 mm / 5.5-coil SS302 springs."},
            {"pattern_id": "REJ-M14-UNLINED-BOWDEN", "description": "Unlined steel spiral Bowden conduit around 90 deg bend", "reason": "REJECTED — Capstan friction doubles foot effort; replaced by PTFE-lined conduit (91% eff.)."},
            {"pattern_id": "REJ-M14-ADD-MOTOR", "description": "Adding an auxiliary DC motor without dual-channel STO", "reason": "REJECTED — destroys zero-electronics safety simplicity and adds pinch/electrical fault trees."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m05_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m05")
    load_subsystem_evidence(base, "m05")
    pack = _load_bench_pack(base, "m05")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil + 4 mm Finger Probe)", ["TP5"], ["NET-M05-SCARA-FORCE"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M05-24V-SW", "NET-M05-UP-SPRING"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box + 90-deg Interlock)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M05-ESTOP-CH1", "NET-M05-LID-INTERLOCK", "NET-M05-24V-SW"]),
        "BTP-04": ("Physical Zero-Heater / Zero-Spray Audit", [], ["NET-M05-ZERO-THERM"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M05-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + Tracer & Hinge Ingress Audit)", ["TP6"], ["NET-M05-SPLASH-SEAL"]),
        "BTP-07": ("R2 Force Gauge + Gas-Strut Drop-Arrest Rig", [], ["NET-M05-GAS-STRUTS"]),
        "BTP-08": ("R5 (Module D 557 N Wall-Stud French-Cleat Shear Rig)", [], ["NET-M05-FRENCH-CLEAT"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m05",
        "code": "M05",
        "display_name": prof["display_name"],
        "architecture_class": "wall_mounted_24v_sto_plus_gas_strut_interlock",
        "schematic_svg_path": "web/schematics/m05_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-AC-IN", "name": "120 V AC Residential GFCI -> 24 V DC Class-II PSU", "nominal_rating": "120 V AC GFCI -> 24 V DC 5 A enclosed PSU + 5 A fuse", "safety_isolated": True, "notes": "Zero AC mains wiring on folding table or SCARA arm."},
            {"domain_id": "DOM-24V-SAFE", "name": "Switched 24 V DC STO Bus + 90-deg Deployed-Table Interlock", "nominal_rating": "24 V DC, dual-channel NC E-stop in series with positive-opening fold-table limit switch", "safety_isolated": True, "notes": "SCARA arm cannot energize unless table is locked horizontal at 90 deg; STO <= 25 ms triggers passive upward spring retract."},
            {"domain_id": "DOM-MECH-WALL", "name": "Dual Counterbalance Gas Struts & 16-in OC French-Cleat Wall Anchor", "nominal_rating": "<= 10 N nominal handle effort (<= 25 N single-strut), >= 150 N top stow latch, 4x 5/16-in lag bolts", "safety_isolated": True, "notes": "Mechanical gas struts & friction dampers arrest table descent independently of electricity."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety MCU Logic Rail", "nominal_rating": "5 V DC, 1.5 A isolated buck (SCARA Step/Dir only)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot bypass E-stop, 90-deg table interlock, or upward return spring."},
        ],
        "components": [
            {"id": "GFCI1", "label": "120 V AC GFCI + 24 V PSU", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "120 V AC GFCI receptacle + UL Class-II 24 V 5 A supply", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts mounted on cabinet side", "hardware_status": "unmeasured"},
            {"id": "LIM90", "label": "90-deg Table Deployed Switch", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "Positive-opening mechanical limit switch wired in series with E-stop safety chain", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "24 V dual-channel force-guided STO relay (<= 25 ms cut)", "hardware_status": "unmeasured"},
            {"id": "DRV_SC", "label": "SCARA Assist-Arm Drives", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "Current-limited 24 V NEMA-17 drives on right vertical rail (<= 10 N tip stall cap)", "hardware_status": "unmeasured"},
            {"id": "SPR_UP", "label": "Upward Retract Spring + Ballscrew", "domain": "DOM-24V-SAFE", "safety_role": "passive_mechanical", "spec": "Backdrivable Z-carriage + upward return spring retracting >= 150 mm in <= 0.60 s", "hardware_status": "unmeasured"},
            {"id": "STRUT2", "label": "Dual Counterbalance Gas Struts", "domain": "DOM-MECH-WALL", "safety_role": "passive_mechanical", "spec": "Twin matched gas springs + rotary slow-close damper + 150 N stow latch", "hardware_status": "unmeasured"},
            {"id": "CLEAT2", "label": "Upper/Lower Steel French Cleats", "domain": "DOM-MECH-WALL", "safety_role": "passive_mechanical", "spec": "4x 5/16-in lag bolts into 2x 16-in OC studs (557 N deck / 1.65 kN proof shear)", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V SCARA Motion MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled Step/Dir only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M05-AC-IN", "from": "GFCI1", "to": "ESTOP1", "medium": "16 AWG + 5 A fuse", "rating": "24 V DC / 5 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-ESTOP-CH1", "from": "ESTOP1", "to": "LIM90", "medium": "20 AWG dual-channel NC1/NC2", "rating": "24 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-LID-INTERLOCK", "from": "LIM90", "to": "KSAFE1", "medium": "20 AWG series positive-opening", "rating": "Closed ONLY at 90 deg", "channel": "INTERLOCK", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-24V-SW", "from": "KSAFE1", "to": "DRV_SC", "medium": "16 AWG switched STO bus", "rating": "24 V DC / 4 A (<= 25 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-SCARA-FORCE", "from": "DRV_SC", "to": "Wipe Tip", "medium": "Current-capped SCARA + concealed hinges", "rating": "<= 10 N nom / <= 12 N WC", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-UP-SPRING", "from": "DRV_SC", "to": "SPR_UP", "medium": "Passive upward spring return", "rating": ">= 150 mm in <= 0.60 s", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-GAS-STRUTS", "from": "STRUT2", "to": "Fold-Down Deck", "medium": "Twin gas struts + slow-close damper", "rating": "<= 10 N nom / <= 25 N 1-strut", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-FRENCH-CLEAT", "from": "CLEAT2", "to": "16-in OC Wood Wall Studs", "medium": "4x 5/16-in lag bolts", "rating": "557 N deck / 1.65 kN proof", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M05-LOGIC-CTRL", "from": "MCU1", "to": "DRV_SC", "medium": "24 AWG optocoupled Step/Dir", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 + LIM90 Series NC Chain", "instrument": "Oscilloscope CH1", "expected_range": "24 V -> 0 V when table lifts > 3 deg", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Safety Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "24 V -> 0 V on E-stop or fold lift", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 24 V SCARA Bus", "instrument": "Oscilloscope CH3", "expected_range": "24 V -> < 1 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "SCARA Z-Rail Current Shunt & Optical Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current <= 25 ms; retract <= 0.60 s", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam SCARA Tip Force + 4 mm Probe", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 10.0 N nom (<= 12.0 N WC); 0 pinch", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "Hinge & Right-Rail UV Tracer Inspection", "instrument": "Blacklight + Dial Gauge", "expected_range": "0 ingress; <= 0.15 mm deck perm. set", "maps_to_btp": "BTP-06, BTP-08"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M05-01", "fault_mode": "Caregiver folds table upward while SCARA is active", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Positive-opening LIM90 switch opens KSAFE1 safety chain immediately before 3 deg lift, cutting 24 V bus.", "firmware_required": False, "safe_state": "SCARA de-energized in <= 25 ms and passively retracted upward.", "verification_btp": "BTP-02, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M05-02", "fault_mode": "Single gas strut seal rupture during opening", "affected_domain": "DOM-MECH-WALL", "hardware_mitigation": "Second parallel gas strut + rotary damper cap handle load <= 25 N and prevent uncontrolled drop.", "firmware_required": False, "safe_state": "Controlled damped opening <= 25 N.", "verification_btp": "BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M05-03", "fault_mode": "Mid-cycle 120 V AC mains outage", "affected_domain": "DOM-AC-IN", "hardware_mitigation": "Backdrivable Z-carriage + upward return spring passively lift SCARA >= 150 mm clear of changing deck.", "firmware_required": False, "safe_state": "Arm parked clear in <= 0.60 s; zero drop onto bed.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M05-04", "fault_mode": "MCU firmware hang driving SCARA into occupant/anvil", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "Hardware current ceiling caps tip force <= 10 N; ESTOP1 + KSAFE1 remove 24 V independently of MCU.", "firmware_required": False, "safe_state": "Tip force <= 12 N WC or STO <= 25 ms.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M05-05", "fault_mode": "Heavy caregiver lean + toddler (557 N proof deck load)", "affected_domain": "DOM-MECH-WALL", "hardware_mitigation": "Dual steel French cleats anchored via 4x 5/16-in lag bolts into 2x 16-in OC studs carry 1.65 kN proof shear.", "firmware_required": False, "safe_state": "Zero stud pull-out (> 0.25 mm) and deck set <= 0.15 mm.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M05-06", "fault_mode": "Liquid spill near fold hinge or right SCARA rail", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Concealed barrel hinges + raised washdown deck curb + baffled right-rail NEMA-17 drip shroud.", "firmware_required": False, "safe_state": "Zero ingress into hinge bushings or 24 V rail.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M05-DRYWALL-ANCHOR", "description": "Hollow-wall drywall toggles instead of 16-in OC stud lag bolts", "reason": "REJECTED — insufficient pull-out resistance under 557 N deck overturning moment."},
            {"pattern_id": "REJ-M05-SW-LID-SENSE", "description": "Reading fold-table Hall sensor in firmware only", "reason": "REJECTED — frozen MCU leaves SCARA powered while folding; replaced by series positive-opening LIM90."},
            {"pattern_id": "REJ-M05-SINGLE-STRUT", "description": "Single gas strut with no rotary slow-close damper", "reason": "REJECTED — single seal failure causes full-weight fold-down slam hazard."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m02_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m02")
    load_subsystem_evidence(base, "m02")
    pack = _load_bench_pack(base, "m02")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil)", ["TP5"], ["NET-M02-ARM-FORCE"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M02-12V-SW", "NET-M02-UP-RETRACT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box + Lid Interlock)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M02-ESTOP-CH1", "NET-M02-LID-SW", "NET-M02-12V-SW"]),
        "BTP-04": ("R4 (Module C Thermal Probe — Battery BMS <=45 C)", ["TP6"], ["NET-M02-LIFEPO4-BMS"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M02-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + Shell Splash Tracer Audit)", [], ["NET-M02-IPX4-BAY"]),
        "BTP-07": ("R3 + BMS Short-Circuit & 12 V Wall Failover Rig", ["TP3", "TP6"], ["NET-M02-LIFEPO4-BMS", "NET-M02-WALL-OR"]),
        "BTP-08": ("R5 (Module D 235 N Leaf / 557 N Deck Proof Saddle)", [], ["NET-M02-LEAF-PROOF"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m02",
        "code": "M02",
        "display_name": prof["display_name"],
        "architecture_class": "portable_12v_lifepo4_bms_sto_plus_lid_interlock",
        "schematic_svg_path": "web/schematics/m02_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-12V-BATT", "name": "12 V 4S2P LiFePO4 Pack + Hardware BMS & 12 V Wall Ideal-Diode OR", "nominal_rating": "12.8 V LiFePO4 (steel cans), 15 A fuse, 45 C NTC hardware BMS cutoff (zero LiPo pouches)", "safety_isolated": True, "notes": "Extra-low-voltage SELV portable supply with automatic wall/battery failover."},
            {"domain_id": "DOM-12V-SAFE", "name": "Switched 12 V DC STO Bus + Clamshell Lid-Open Interlock", "nominal_rating": "12 V DC cut in <= 50 ms via dual-NC E-stop + mechanical lid-stay switch + safety relay", "safety_isolated": True, "notes": "De-energizes 3-link telescoping track arm immediately on E-stop or lid close; passive upward spring retract."},
            {"domain_id": "DOM-MECH-POD", "name": "Mechanical Lid-Stay Lock, Upward Mast Spring & Non-Pressurized Wipe Cartridge", "nominal_rating": "<= 10 N sustained arm force, <= 0.6 s upward retract, zero heaters/sprayers", "safety_isolated": True, "notes": "Mechanical lid-stay detents physically prevent lid slam during power loss."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety MCU Controller", "nominal_rating": "5 V DC, 1 A buck (track arm commands only)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot override BMS cutoff, E-stop, or lid-stay interlock."},
        ],
        "components": [
            {"id": "BATT1", "label": "12 V 4S2P LiFePO4 + BMS", "domain": "DOM-12V-BATT", "safety_role": "power_source", "spec": "Steel-can 4S2P LiFePO4 + 15 A fuse + 45 C hardware NTC BMS", "hardware_status": "unmeasured"},
            {"id": "WALL1", "label": "12 V Wall PSU OR-Diode", "domain": "DOM-12V-BATT", "safety_role": "power_source", "spec": "Class-II 12 V wall adapter with hardware ideal-diode failover", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC E-Stop Switch", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC recessed shell E-stop", "hardware_status": "unmeasured"},
            {"id": "LID_SW", "label": "Clamshell Lid-Open Interlock", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "Positive-opening switch closed only when lid stay is locked at 95 deg", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "12 V Force-Guided Relay", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "Dual-channel 12 V safety relay cutting arm bus <= 50 ms", "hardware_status": "unmeasured"},
            {"id": "DRV_ARM", "label": "3-Link Track Arm Drives", "domain": "DOM-12V-SAFE", "safety_role": "actuator", "spec": "Current-limited 12 V micro-actuators (<= 10 N sustained tip force)", "hardware_status": "unmeasured"},
            {"id": "SPR_UP", "label": "Upward Mast Return Spring", "domain": "DOM-MECH-POD", "safety_role": "passive_mechanical", "spec": "Passive spring lifting telescoping mast clear within <= 0.60 s", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V Pod Motion MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller outputting optocoupled drive commands only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M02-LIFEPO4-BMS", "from": "BATT1", "to": "ESTOP1", "medium": "16 AWG + 15 A fuse + 45 C BMS", "rating": "12.8 V DC / 15 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-WALL-OR", "from": "WALL1", "to": "ESTOP1", "medium": "16 AWG hardware OR-diode", "rating": "12 V DC / 6 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-ESTOP-CH1", "from": "ESTOP1", "to": "LID_SW", "medium": "20 AWG dual-NC loop", "rating": "12 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-LID-SW", "from": "LID_SW", "to": "KSAFE1", "medium": "20 AWG series positive-opening", "rating": "Closed ONLY @ 95 deg stay", "channel": "INTERLOCK", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-12V-SW", "from": "KSAFE1", "to": "DRV_ARM", "medium": "16 AWG switched STO bus", "rating": "12 V DC / 6 A (<= 50 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-ARM-FORCE", "from": "DRV_ARM", "to": "Wipe Head", "medium": "Current-limited 3-link arm", "rating": "<= 10 N sustained / <= 15 N peak", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-UP-RETRACT", "from": "DRV_ARM", "to": "SPR_UP", "medium": "Passive upward mast spring", "rating": "<= 0.60 s upward clear", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M02-LOGIC-CTRL", "from": "MCU1", "to": "DRV_ARM", "medium": "24 AWG optocoupled signals", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 + LID_SW NC Chain", "instrument": "Oscilloscope CH1", "expected_range": "12 V -> 0 V on E-stop or lid close", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 12 V Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "12 V -> 0 V (< 5 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 12 V Arm Bus + Wall Failover", "instrument": "Oscilloscope CH3", "expected_range": "< 0.5 V in <= 50 ms; clean OR-diode handover", "maps_to_btp": "BTP-02, BTP-03, BTP-07"},
            {"tp_id": "TP4", "signal": "Arm Current Shunt & R3 Retract Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current; upward retract <= 0.60 s", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam 3-Link Arm Stall Force", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 15 N transient / <= 10 N sustained", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "R4 Type-K LiFePO4 Enclosure & BMS Trip", "instrument": "Thermocouple + Short Rig", "expected_range": "Exterior <= 40 C; BMS trips <= 45 C", "maps_to_btp": "BTP-04, BTP-07"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M02-01", "fault_mode": "Clamshell lid bumped or lowered mid-cycle", "affected_domain": "DOM-12V-SAFE", "hardware_mitigation": "Mechanical lid-stay lock resists unintended closure while LID_SW opens KSAFE1 immediately upon unlatch.", "firmware_required": False, "safe_state": "12 V arm bus cut <= 50 ms; passive upward retract.", "verification_btp": "BTP-02, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M02-02", "fault_mode": "12 V wall adapter unplugged mid-cycle", "affected_domain": "DOM-12V-BATT", "hardware_mitigation": "Hardware ideal-diode OR transitions cleanly to LiFePO4 pack or triggers safe passive upward spring retract if pack absent.", "firmware_required": False, "safe_state": "Zero uncontrolled drop; smooth retract <= 0.60 s.", "verification_btp": "BTP-02, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M02-03", "fault_mode": "Battery pack output short-circuit or thermal rise", "affected_domain": "DOM-12V-BATT", "hardware_mitigation": "Steel-can LiFePO4 chemistry + 15 A fuse + independent 45 C hardware NTC BMS open pack before shell > 40 C.", "firmware_required": False, "safe_state": "Pack disconnected; <= 10 C shell rise.", "verification_btp": "BTP-04, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M02-04", "fault_mode": "MCU freeze driving 3-link arm into obstacle", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "Hardware current limit caps sustained contact <= 10 N; ESTOP1 + KSAFE1 remove 12 V directly.", "firmware_required": False, "safe_state": "Contact bounded <= 15 N peak / <= 10 N steady.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M02-05", "fault_mode": "Splash or wipe-liquid spill inside clamshell deck", "affected_domain": "DOM-12V-BATT", "hardware_mitigation": "Rear-channel shielded battery/BMS housing + raised washdown rim keep liquid away from 12 V bay.", "firmware_required": False, "safe_state": "Zero tracer ingress into shielded battery bay.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M02-06", "fault_mode": "Heavy load on cantilevered head extension leaf", "affected_domain": "DOM-MECH-POD", "hardware_mitigation": "Dual steel hinge pins + detent stops rated for 235 N leaf proof load (<= 0.15 mm permanent set).", "firmware_required": False, "safe_state": "Zero leaf collapse or detent slip.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M02-LIPO-POUCH", "description": "Unshielded high-C LiPo pouch cells inside nursery shell", "reason": "REJECTED — thermal runaway/puncture risk; replaced by steel-can 4S2P LiFePO4 + 45 C BMS."},
            {"pattern_id": "REJ-M02-HEATED-SPRAY", "description": "Pressurized heated water pump inside portable clamshell", "reason": "REJECTED — scald/leak hazard; replaced by zero-pressure room-temp damp wipe cartridge."},
            {"pattern_id": "REJ-M02-MCU-ESTOP", "description": "Software-polled E-stop without hardware safety relay", "reason": "REJECTED — frozen firmware leaves 12 V arm actuators energized."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m08_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m08")
    load_subsystem_evidence(base, "m08")
    pack = _load_bench_pack(base, "m08")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil + 200 N Pedal Stomp)", ["TP5"], ["NET-M08-SPRING-LIMIT"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3"], ["NET-M08-BOLSTER-RETURN"]),
        "BTP-03": ("Physical Zero-Voltage BOM & Instant-Release Audit", ["TP1"], ["NET-M08-ZERO-POWER"]),
        "BTP-04": ("Physical Zero-Heater / Zero-Pressure Audit", [], ["NET-M08-ZERO-THERM"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M08-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + One-Way Belt & Cam Chute Audit)", ["TP6"], ["NET-M08-RATCHET-ONEWAY", "NET-M08-CAM-CHUTE"]),
        "BTP-07": ("16-Tooth Ratchet & 4-Bar 5,000-Cycle Endurance Rig", ["TP4"], ["NET-M08-4BAR-GRASHOF", "NET-M08-RATCHET-ONEWAY"]),
        "BTP-08": ("R5 (Module D 557 N Proof Saddle + 760 mm Doorway Frame)", ["TP2"], ["NET-M08-BIRCH-TABLE"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m08",
        "code": "M08",
        "display_name": prof["display_name"],
        "architecture_class": "zero_electronics_0w_4bar_ratchet_interlock",
        "schematic_svg_path": "web/schematics/m08_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-ZERO-ELEC", "name": "Zero-Electronics / Zero-Voltage Guarantee (0 V, 0 W)", "nominal_rating": "0 V, 0 W, 0 motors, 0 heaters, 0 batteries, 0 UV emitters", "safety_isolated": True, "notes": "Eliminates all electrical, battery, firmware, and scald failure modes by physical absence."},
            {"domain_id": "DOM-MECH-4BAR", "name": "Foot-Pedal Grashof 4-Bar & In-Line Pushrod Spring Force Limiter", "nominal_rating": "Transmission angle >= 40 deg; pushrod spring caps bolster load <= 25 N even under 200 N stomp", "safety_isolated": True, "notes": "Pedal release immediately returns thigh bolster gently to 0 deg flat rest."},
            {"domain_id": "DOM-MECH-CONV", "name": "Hand-Crank 16-Tooth POM Ratchet One-Way Conveyor & Cam Chute", "nominal_rating": "16-tooth POM ratchet (6.6 N·m proof, 0 mm back-feed) + steel odor-flap cam bolt", "safety_isolated": True, "notes": "Anti-reverse pawl physically prevents soiled belt creep back toward clean zone."},
            {"domain_id": "DOM-STRUCT-HOME", "name": "Doorway-Passing (744 mm) Baltic Birch Pedestal Table", "nominal_rating": "557 N (2.5x) deck proof load, 744 mm <= 760 mm doorway, >= 100 N lateral bump stability", "safety_isolated": True, "notes": "Full standing-height zero-electronics budget table requiring zero wall outlets."},
        ],
        "components": [
            {"id": "PED4B", "label": "Foot Pedal Input (40-95 deg)", "domain": "DOM-MECH-4BAR", "safety_role": "power_source", "spec": "Direct caregiver foot pedal with floor travel stop", "hardware_status": "unmeasured"},
            {"id": "SPR25", "label": "Pushrod Spring Limiter", "domain": "DOM-MECH-4BAR", "safety_role": "hardware_cutoff", "spec": "In-line compliant spring cartridge capping bolster load <= 25 N @ 200 N stomp", "hardware_status": "unmeasured"},
            {"id": "LINK4", "label": "Grashof 4-Bar & Soft Bolster", "domain": "DOM-MECH-4BAR", "safety_role": "passive_mechanical", "spec": "Shrouded 4-bar (>= 40 deg trans. angle) tilting padded bolster 0-18 deg", "hardware_status": "unmeasured"},
            {"id": "CRNK1", "label": "Manual Side Hand Crank", "domain": "DOM-MECH-CONV", "safety_role": "power_source", "spec": "Ergonomic side crank advancing clean pad/wipe web on demand", "hardware_status": "unmeasured"},
            {"id": "RAT16", "label": "16-Tooth CNC POM Ratchet", "domain": "DOM-MECH-CONV", "safety_role": "hardware_cutoff", "spec": "Anti-reverse pawl rated to 6.6 N·m proof torque (0 mm reverse belt creep)", "hardware_status": "unmeasured"},
            {"id": "CAM1", "label": "Steel Chute Cam Interlock", "domain": "DOM-MECH-CONV", "safety_role": "hardware_cutoff", "spec": "Physical cam bolt locking odor flap sealed when waste bin unlatched", "hardware_status": "unmeasured"},
            {"id": "DECK8", "label": "Baltic Birch 744 mm Table", "domain": "DOM-STRUCT-HOME", "safety_role": "passive_mechanical", "spec": "557 N static proof frame passing 760 mm interior doorways", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M08-ZERO-POWER", "from": "DOM-ZERO-ELEC", "to": "Entire M08 Table", "medium": "Physical absence of wiring/motors", "rating": "0 V / 0 W", "channel": "ZERO_ELEC", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-SPRING-LIMIT", "from": "PED4B", "to": "SPR25", "medium": "In-line calibrated spring pushrod", "rating": "<= 25 N bolster @ 200 N stomp", "channel": "MECH_FORCE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-4BAR-GRASHOF", "from": "SPR25", "to": "LINK4", "medium": "Shrouded 4-bar linkage", "rating": "Trans. angle >= 40 deg, 0-18 deg", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-BOLSTER-RETURN", "from": "LINK4", "to": "0-deg Flat Rest Stop", "medium": "Gravity + return spring", "rating": "<= 0.65 s gentle descent", "channel": "MECH_RET", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-RATCHET-ONEWAY", "from": "CRNK1", "to": "RAT16", "medium": "16-tooth CNC POM ratchet", "rating": "0 mm back-feed @ 2.6 N·m", "channel": "HYGIENE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-CAM-CHUTE", "from": "CAM1", "to": "Waste Chute Flap", "medium": "Hardened steel cam bolt", "rating": "Physical odor-barrier lock", "channel": "HYGIENE", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M08-BIRCH-TABLE", "from": "DECK8", "to": "Floor Feet", "medium": "Baltic birch + rubber feet", "rating": "557 N proof, 744 mm width", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "Zero-Electronics BOM & Immediate Release Check", "instrument": "Visual Audit + Multimeter", "expected_range": "0 W / 0 V; motion halts on release", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "557 N Deck Proof Load & 760 mm Doorway Check", "instrument": "R5 Saddle + Doorway Frame", "expected_range": "744 mm pass; <= 0.15 mm perm. set", "maps_to_btp": "BTP-08"},
            {"tp_id": "TP3", "signal": "Bolster Passive Return-Spring Descent Time", "instrument": "R3 Optical Retract Gate", "expected_range": "<= 0.65 s gentle settle to 0 deg", "maps_to_btp": "BTP-02"},
            {"tp_id": "TP4", "signal": "16-Tooth Ratchet 6.6 N·m Torque & 5k-Cycle Wear", "instrument": "Torque Wrench + Pin Gauge", "expected_range": "0 tooth crack; pin wear <= 0.15 mm", "maps_to_btp": "BTP-07"},
            {"tp_id": "TP5", "signal": "R2 S-Beam Bolster Load under 200 N Foot Stomp", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 25 N bolster normal cap; 0 pinch", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "Conveyor Anti-Backfeed & Cam Interlock Tracer", "instrument": "2.6 N·m Back-Torque + Blacklight", "expected_range": "0 mm reverse creep; 0 tracer bypass", "maps_to_btp": "BTP-06"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M08-01", "fault_mode": "Caregiver stomps foot pedal abruptly (200 N)", "affected_domain": "DOM-MECH-4BAR", "hardware_mitigation": "In-line compliant pushrod spring cartridge saturates bolster normal load <= 25 N + 18 deg mechanical stop.", "firmware_required": False, "safe_state": "Bolster force <= 25 N; zero sudden launch.", "verification_btp": "BTP-01", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M08-02", "fault_mode": "Return spring breaks while bolster is raised", "affected_domain": "DOM-MECH-4BAR", "hardware_mitigation": "Gravity lowers bolster gently onto elastomer rest stops with zero upward pinch hazard.", "firmware_required": False, "safe_state": "Fail-passive flat rest at 0 deg.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M08-03", "fault_mode": "Attempt to crank conveyor belt backward (2.6 N·m)", "affected_domain": "DOM-MECH-CONV", "hardware_mitigation": "16-tooth CNC POM ratchet + spring-biased pawl lock immediately against reverse rotation.", "firmware_required": False, "safe_state": "0 mm soiled belt back-feed.", "verification_btp": "BTP-06, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M08-04", "fault_mode": "Hand/finger approaches 4-bar linkage under deck", "affected_domain": "DOM-MECH-4BAR", "hardware_mitigation": "Full side pinch shrouds enclose all 4-bar pivots + >= 40 deg minimum transmission angle prevents toggle lock.", "firmware_required": False, "safe_state": "Zero finger ingress into linkage.", "verification_btp": "BTP-01", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M08-05", "fault_mode": "Unlatched waste bin while attempting chute drop", "affected_domain": "DOM-MECH-CONV", "hardware_mitigation": "Mechanical steel cam bolt locks odor flap closed whenever waste pail is removed.", "firmware_required": False, "safe_state": "Chute sealed; zero spill onto floor.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M08-06", "fault_mode": "Household power blackout", "affected_domain": "DOM-ZERO-ELEC", "hardware_mitigation": "0 W purely mechanical design operates identically without electricity.", "firmware_required": False, "safe_state": "100% uninterrupted manual operation.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M08-RIGID-ROD", "description": "Solid rigid pedal-to-bolster rod with no in-line force spring", "reason": "REJECTED — foot stomp transfers > 150 N shock directly to occupant bolster."},
            {"pattern_id": "REJ-M08-OPEN-BELT", "description": "Friction-only conveyor roller without one-way mechanical ratchet", "reason": "REJECTED — soiled belt creeps backward into clean zone under load."},
            {"pattern_id": "REJ-M08-LOW-TRANS", "description": "4-bar linkage dipping below 40 deg transmission angle", "reason": "REJECTED — approaches toggle singularity with erratic force multiplication."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m06_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m06")
    load_subsystem_evidence(base, "m06")
    pack = _load_bench_pack(base, "m06")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil)", ["TP5"], ["NET-M06-ARM-FORCE"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M06-12V-SW", "NET-M06-UP-RETRACT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box + Lid/Stay Interlock)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M06-ESTOP-CH1", "NET-M06-STAY-SW", "NET-M06-12V-SW"]),
        "BTP-04": ("R4 (Module C Thermal Probe — <100 Wh LiFePO4 BMS)", ["TP6"], ["NET-M06-FAA-BMS"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M06-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + Suitcase Brush-Seal Tracer Audit)", [], ["NET-M06-WING-SEAL"]),
        "BTP-07": ("R3 + BMS Short-Circuit & Outrigger Detent Pin Shear Rig", ["TP3", "TP6"], ["NET-M06-FAA-BMS", "NET-M06-OUTRIGGERS"]),
        "BTP-08": ("R5 (Module D 557 N Proof Saddle + IATA Sizer + 100 N Bump)", ["TP2"], ["NET-M06-OUTRIGGERS"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m06",
        "code": "M06",
        "display_name": prof["display_name"],
        "architecture_class": "portable_suitcase_12v_lifepo4_sto_plus_outrigger_lock",
        "schematic_svg_path": "web/schematics/m06_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-12V-FAA", "name": "FAA Carry-On (<100 Wh) 12 V 4S LiFePO4 + Hardware BMS", "nominal_rating": "12.8 V, <100 Wh steel-can LiFePO4, 10 A fuse, 45 C NTC hardware BMS cutoff", "safety_isolated": True, "notes": "Carry-on compliant chemistry with zero unshielded LiPo pouches."},
            {"domain_id": "DOM-12V-SAFE", "name": "Switched 12 V STO Bus + Lid-Stay & Outrigger Detent Interlock", "nominal_rating": "12 V DC cut <= 50 ms by dual-NC E-stop + series lid-stay/leg-lock switch + safety relay", "safety_isolated": True, "notes": "Corner fold-out 2-link arm cannot energize unless lid stay and splayed legs/outriggers are pinned."},
            {"domain_id": "DOM-MECH-LEGS", "name": "Splayed Telescoping Legs, Fold-Out Outriggers & Dual Wing Detents", "nominal_rating": "14 deg leg splay + 255 mm outriggers (210 N pin proof, >=100 N lateral bump stability, 12.4 kg IATA)", "safety_isolated": True, "notes": "Spring-loaded steel clevis detent pins lock legs & outriggers mechanically without power."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety Turret Controller", "nominal_rating": "5 V DC, 1 A buck (corner 2-link arm Step/Dir only)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot bypass BMS, E-stop, or stay/outrigger interlocks."},
        ],
        "components": [
            {"id": "BATT_F", "label": "<100 Wh 4S LiFePO4 + BMS", "domain": "DOM-12V-FAA", "safety_role": "power_source", "spec": "FAA carry-on <100 Wh steel-can pack + 10 A fuse + 45 C NTC BMS", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Suitcase E-Stop", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts recessed in suitcase rim", "hardware_status": "unmeasured"},
            {"id": "STAY_SW", "label": "Lid-Stay & Outrigger Interlock", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "Series mechanical limit switches confirming lid stay & outrigger lock", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "12 V Force-Guided Relay", "domain": "DOM-12V-SAFE", "safety_role": "hardware_cutoff", "spec": "Dual-channel 12 V safety relay (STO <= 50 ms)", "hardware_status": "unmeasured"},
            {"id": "DRV_T", "label": "Corner Turret 2-Link Drives", "domain": "DOM-12V-SAFE", "safety_role": "actuator", "spec": "Current-limited 12 V drives (<= 10 N sustained / <= 15 N peak)", "hardware_status": "unmeasured"},
            {"id": "SPR_UP", "label": "Upward Mast Return Spring", "domain": "DOM-12V-SAFE", "safety_role": "passive_mechanical", "spec": "Passive spring retracting corner wipe arm upward <= 0.60 s", "hardware_status": "unmeasured"},
            {"id": "OUTRG4", "label": "Splayed Legs & Outriggers", "domain": "DOM-MECH-LEGS", "safety_role": "passive_mechanical", "spec": "4x telescoping splayed legs + 255 mm outriggers w/ steel detent pins (>=100 N bump)", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V Travel Arm MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled commands only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M06-FAA-BMS", "from": "BATT_F", "to": "ESTOP1", "medium": "16 AWG + 10 A fuse + 45 C BMS", "rating": "12.8 V DC / <100 Wh", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-ESTOP-CH1", "from": "ESTOP1", "to": "STAY_SW", "medium": "20 AWG dual-NC loop", "rating": "12 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-STAY-SW", "from": "STAY_SW", "to": "KSAFE1", "medium": "20 AWG series stay/outrigger NC", "rating": "Closed ONLY when locked", "channel": "INTERLOCK", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-12V-SW", "from": "KSAFE1", "to": "DRV_T", "medium": "16 AWG switched STO bus", "rating": "12 V DC / 5 A (<= 50 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-ARM-FORCE", "from": "DRV_T", "to": "Wipe Tip", "medium": "Current-capped 2-link arm", "rating": "<= 10 N sustained / <= 15 N peak", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-UP-RETRACT", "from": "DRV_T", "to": "SPR_UP", "medium": "Passive upward spring return", "rating": "<= 0.60 s upward clear", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-OUTRIGGERS", "from": "OUTRG4", "to": "Floor Contact Pads", "medium": "Steel detent clevis pins", "rating": "210 N proof / >= 100 N bump", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M06-LOGIC-CTRL", "from": "MCU1", "to": "DRV_T", "medium": "24 AWG optocoupled signals", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 + STAY_SW Series Interlock", "instrument": "Oscilloscope CH1", "expected_range": "12 V -> 0 V on E-stop or stay release", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "Outrigger Bump Tilt & 557 N Proof Deflection", "instrument": "Inclinometer + R5 Saddle", "expected_range": "< 3.0 deg @ 100 N bump; IATA pass", "maps_to_btp": "BTP-08"},
            {"tp_id": "TP3", "signal": "Switched 12 V Turret Bus + BMS Short Trip", "instrument": "Oscilloscope CH3", "expected_range": "< 0.5 V in <= 50 ms; clean BMS trip", "maps_to_btp": "BTP-02, BTP-03, BTP-07"},
            {"tp_id": "TP4", "signal": "Arm Current Shunt & R3 Retract Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current; upward retract <= 0.60 s", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam Corner 2-Link Stall Force", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 15 N transient / <= 10 N sustained", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "R4 Type-K <100 Wh LiFePO4 Thermal Audit", "instrument": "Thermocouple + Load Rig", "expected_range": "Shell <= 40 C; BMS trips <= 45 C", "maps_to_btp": "BTP-04, BTP-07"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M06-01", "fault_mode": "User deploys suitcase without locking outriggers or lid stay", "affected_domain": "DOM-12V-SAFE", "hardware_mitigation": "Series mechanical STAY_SW holds KSAFE1 open until lid stay and outrigger pins lock fully home.", "firmware_required": False, "safe_state": "Corner turret arm remains unpowered.", "verification_btp": "BTP-03, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M06-02", "fault_mode": "Lateral 100 N caregiver bump on deployed travel stand", "affected_domain": "DOM-MECH-LEGS", "hardware_mitigation": "14 deg splayed legs + 255 mm fold-out telescoping outriggers widen tip footprint >= 100 N (< 3 deg tilt).", "firmware_required": False, "safe_state": "Zero tip-over or foot lift.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M06-03", "fault_mode": "Mid-cycle battery depletion or 12 V cut", "affected_domain": "DOM-12V-FAA", "hardware_mitigation": "Passive upward mast spring lifts corner wipe arm clear in <= 0.60 s while mechanical stays hold lid.", "firmware_required": False, "safe_state": "Arm retracted upward; lid locked open.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M06-04", "fault_mode": "LiFePO4 pack short-circuit during travel", "affected_domain": "DOM-12V-FAA", "hardware_mitigation": "FAA <100 Wh steel-can LiFePO4 + 10 A fuse + 45 C hardware NTC BMS disconnect cleanly.", "firmware_required": False, "safe_state": "Pack isolated; <= 10 C shell rise.", "verification_btp": "BTP-04, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M06-05", "fault_mode": "MCU lockup driving 2-link arm into obstacle", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "Hardware current limit caps sustained tip contact <= 10 N; ESTOP1 + KSAFE1 drop 12 V directly.", "firmware_required": False, "safe_state": "Contact bounded <= 15 N peak / <= 10 N steady.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M06-06", "fault_mode": "Fluid spill near fold-out wing slot", "affected_domain": "DOM-12V-FAA", "hardware_mitigation": "Wing-slot brush seals + isolated hard-shell battery compartment keep moisture out of 12 V bay.", "firmware_required": False, "safe_state": "Zero tracer ingress into battery or turret motor.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M06-NO-OUTRIGGER", "description": "Vertical narrow suitcase legs without splayed outriggers", "reason": "REJECTED — fails >= 100 N lateral caregiver bump stability gate."},
            {"pattern_id": "REJ-M06-GT100WH-LIPO", "description": ">100 Wh soft-pouch LiPo battery pack", "reason": "REJECTED — violates FAA carry-on limits and introduces pouch thermal-runaway hazard."},
            {"pattern_id": "REJ-M06-SW-INTERLOCK", "description": "Software-only leg/lid status check", "reason": "REJECTED — firmware crash permits arm actuation on unlocked stand."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m13_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m13")
    load_subsystem_evidence(base, "m13")
    pack = _load_bench_pack(base, "m13")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil)", ["TP5"], ["NET-M13-MECH-BREAKAWAY"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M13-24V-SW", "NET-M13-GRAV-DETENT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M13-ESTOP-CH1", "NET-M13-ESTOP-CH2", "NET-M13-24V-SW"]),
        "BTP-04": ("Physical Zero-Heater / Non-Pressurized Damp Wipe Audit", ["TP6"], ["NET-M13-ZERO-THERM"]),
        "BTP-05": ("Physical Zero-UV Audit", [], ["NET-M13-ZERO-UV"]),
        "BTP-06": ("R6 (Inert Datum + Tracer & Trunnion Splash Audit)", [], ["NET-M13-SPLASH-ISOL"]),
        "BTP-07": ("Trunnion Roller Torque, Counterweight Margin & Detent Bumper Rig", ["TP6"], ["NET-M13-GRAV-DETENT"]),
        "BTP-08": ("R5 + R6 (557 N Saddle, 760 mm Doorway & 250 N Pull)", [], ["NET-M13-WALL-ANTITIP"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m13",
        "code": "M13",
        "display_name": prof["display_name"],
        "architecture_class": "dual_channel_24v_sto_plus_gravity_counterbalance_detent",
        "schematic_svg_path": "web/schematics/m13_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-AC-IN", "name": "120 V AC Residential GFCI -> 24 V DC Class-II PSU", "nominal_rating": "120 V AC GFCI + 5 A inlet fuse -> UL Class-II 24 V 10 A supply", "safety_isolated": True, "notes": "Zero AC mains wiring on moving C-arm or bed deck."},
            {"domain_id": "DOM-24V-SAFE", "name": "Switched 24 V DC Hardware-STO Orbital & Radial Drive Bus", "nominal_rating": "24 V DC, 8 A fuse, cut <= 25 ms by dual-NC E-stop + force-guided safety relay", "safety_isolated": True, "notes": "De-energizing orbital drive immediately hands control to passive negative-torque steel counterweight."},
            {"domain_id": "DOM-GRAV-CB", "name": "Passive Steel Counterweight & Radial Breakaway Mechanical Loop", "nominal_rating": "Strictly negative gravity torque across [-52, +20] deg -> Shore-30A rear detent bumper; <= 12 N N52 radial breakaway", "safety_isolated": True, "notes": "Power loss passively swings C-arm clear rearward into its detent while radial spring retracts head outward."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety 2-DOF Motion Controller", "nominal_rating": "5 V DC, 2 A isolated buck (orbital & radial Step/Dir only)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot hold orbital drive energized or defeat counterweight return / 12 N breakaway."},
        ],
        "components": [
            {"id": "GFCI1", "label": "120 V AC GFCI + 24 V PSU", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "120 V AC GFCI + 5 A fuse + enclosed Class-II 24 V 10 A PSU", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts (CH1 + CH2), latching twist-release", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "24 V dual-channel force-guided STO relay (<= 25 ms cut)", "hardware_status": "unmeasured"},
            {"id": "DRV_OB", "label": "Rear Pedestal NEMA-23 Drive", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "Non-self-locking HTD belt orbital drive + radial plunge driver", "hardware_status": "unmeasured"},
            {"id": "CW_DET", "label": "Steel Counterweight + Detent", "domain": "DOM-GRAV-CB", "safety_role": "passive_mechanical", "spec": "Weighted tail slug guaranteeing tau_net < -0.25 N·m into Shore-30A rear bumper", "hardware_status": "unmeasured"},
            {"id": "MAG12", "label": "12 N N52 Breakaway + Spring", "domain": "DOM-GRAV-CB", "safety_role": "passive_mechanical", "spec": "Radial head 12 N magnetic decouple + outward retraction spring", "hardware_status": "unmeasured"},
            {"id": "ANTIP2", "label": "Wall Anti-Tip + Tilt Wheels", "domain": "DOM-GRAV-CB", "safety_role": "passive_mechanical", "spec": "2x rear ASTM-F2057 wall brackets + left-end tilt wheels (741 mm doorway)", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V 2-DOF Motion MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled Step/Dir only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M13-AC-IN", "from": "GFCI1", "to": "ESTOP1", "medium": "16 AWG + 8 A fuse", "rating": "24 V DC / 8 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-ESTOP-CH1", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC1 loop", "rating": "24 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-ESTOP-CH2", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC2 loop", "rating": "24 V DC / 0.2 A", "channel": "CH2", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-24V-SW", "from": "KSAFE1", "to": "DRV_OB", "medium": "14 AWG switched STO bus", "rating": "24 V DC / 8 A (<= 25 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-GRAV-DETENT", "from": "CW_DET", "to": "Rear Park Bumper", "medium": "Negative gravity torque arc", "rating": "tau_net < -0.25 N·m (<= 0.75 s)", "channel": "MECH_RET", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-MECH-BREAKAWAY", "from": "DRV_OB", "to": "MAG12", "medium": "Radial plunge + 12 N N52 collar", "rating": "<= 12.0 N decouple", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-WALL-ANTITIP", "from": "ANTIP2", "to": "Nursery Wall Studs", "medium": "2x ASTM-F2057 steel brackets", "rating": ">= 250 N pull, 741 mm width", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M13-LOGIC-CTRL", "from": "MCU1", "to": "DRV_OB", "medium": "24 AWG optocoupled Step/Dir", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 CH1/CH2 NC Loop", "instrument": "Oscilloscope CH1", "expected_range": "24 V -> 0 V (< 2 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Safety Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "24 V -> 0 V on E-stop open", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 24 V Orbital & Radial Bus", "instrument": "Oscilloscope CH3", "expected_range": "24 V -> < 1 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "Orbital Motor Shunt & R3 Retract Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current; rear-detent swing <= 0.75 s", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam 12 N Radial Breakaway Anvil", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 12.0 N nom decouple; residual <= 2.0 N", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "Trunnion Drag Torque & Zero-Heater Audit", "instrument": "Torque Gauge + BOM Check", "expected_range": "Drag < 30% net gravity margin; 0 heaters", "maps_to_btp": "BTP-04, BTP-07"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M13-01", "fault_mode": "Mid-cycle AC mains loss at max forward orbital angle (+20 deg)", "affected_domain": "DOM-GRAV-CB", "hardware_mitigation": "Non-self-locking HTD belt drive freewheels; steel rear counterweight exerts strictly negative gravity torque swinging arc into rear Shore-30A bumper.", "firmware_required": False, "safe_state": "C-arm parked rearward + radial head retracted outward <= 0.75 s.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M13-02", "fault_mode": "MCU lockup driving radial head into obstruction", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "Calibrated 12 N N52 magnetic breakaway decouples wipe head immediately; ESTOP1 + KSAFE1 cut 24 V independently.", "firmware_required": False, "safe_state": "Head decoupled <= 12 N; STO <= 25 ms.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M13-03", "fault_mode": "Single safety relay contact welded closed", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Dual-channel force-guided KSAFE1 opens redundant series contactor and latches restart off.", "firmware_required": False, "safe_state": "24 V orbital & radial bus interrupted.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M13-04", "fault_mode": "Orbital belt snap during sweep", "affected_domain": "DOM-GRAV-CB", "hardware_mitigation": "Unloaded curved rail swings passively rearward under counterweight gravity into elastomer detent bumper.", "firmware_required": False, "safe_state": "Passive rear park; zero forward fall onto bed.", "verification_btp": "BTP-02, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M13-05", "fault_mode": "Elevated trunnion roller friction from debris/wear", "affected_domain": "DOM-GRAV-CB", "hardware_mitigation": "Counterweight margin sized > 3x rolling friction; BTP-07 verifies free gravity return at +20 deg.", "firmware_required": False, "safe_state": "Guaranteed passive return torque < -0.25 N·m.", "verification_btp": "BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M13-06", "fault_mode": "Caregiver bump or 250 N pull on compact pedestal", "affected_domain": "DOM-GRAV-CB", "hardware_mitigation": "Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + weighted steel pedestal plinth.", "firmware_required": False, "safe_state": "Zero tip-over; 741 mm doorway roll-through.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M13-WORM-DRIVE", "description": "Self-locking worm gearbox on orbital C-arm trunnion", "reason": "REJECTED — blocks passive counterweight gravity return on power loss; replaced by backdrivable HTD belt."},
            {"pattern_id": "REJ-M13-ACTIVE-BAL", "description": "Removing rear steel counterweight and relying on motor holding brake", "reason": "REJECTED — brake failure drops heavy C-arm forward over changing bed."},
            {"pattern_id": "REJ-M13-SW-ESTOP", "description": "Firmware-polled E-stop without force-guided dual-channel STO relay", "reason": "REJECTED — frozen MCU leaves 24 V orbital motor energized."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m01_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m01")
    load_subsystem_evidence(base, "m01")
    pack = _load_bench_pack(base, "m01")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil + 10 mm Finger Probe)", ["TP5"], ["NET-M01-MECH-BREAKAWAY"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate)", ["TP3", "TP4"], ["NET-M01-24V-SW", "NET-M01-UP-RETRACT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M01-ESTOP-CH1", "NET-M01-ESTOP-CH2", "NET-M01-24V-SW"]),
        "BTP-04": ("R4 (Module C Thermal/Pressure Block — Warm Mist & Air Knife)", ["TP6"], ["NET-M01-THERM-CUTOFF", "NET-M01-GRAV-MIST"]),
        "BTP-05": ("Physical Zero-UV Audit", [], []),
        "BTP-06": ("R6 (Inert Datum + Tracer & Lower-Cabinet Splash Audit)", [], []),
        "BTP-07": ("Dial Indicator X-Bridge Deflection & CoreXY Belt Endurance Rig", ["TP4"], ["NET-M01-24V-SW"]),
        "BTP-08": ("R5 + R6 (557 N Saddle, 760 mm Doorway & 250 N Pull)", [], ["NET-M01-WALL-ANTITIP"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m01",
        "code": "M01",
        "display_name": prof["display_name"],
        "architecture_class": "dual_channel_24v_sto_plus_upward_spring_and_passive_thermal",
        "schematic_svg_path": "web/schematics/m01_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-AC-IN", "name": "120 V AC Residential GFCI -> 24 V DC Class-II PSU", "nominal_rating": "120 V AC GFCI + 5 A fuse -> UL Class-II 24 V 10 A supply", "safety_isolated": True, "notes": "Double-insulated enclosed PSU in dry lower cabinet; zero AC mains on overhead gantry."},
            {"domain_id": "DOM-24V-SAFE", "name": "Switched 24 V DC Hardware-STO CoreXY & Z-Mast Bus", "nominal_rating": "24 V DC, 8 A fuse, cut <= 25 ms by dual-NC E-stop + force-guided safety relay", "safety_isolated": True, "notes": "De-energizes lower-cabinet CoreXY NEMA-23 drives and Z-plunge actuator simultaneously; triggers passive upward Z-mast spring retraction."},
            {"domain_id": "DOM-THERM-PASSIVE", "name": "Gravity-Head Warm Mist, 40 C Thermal Fuse & 38 C Mixing Valve", "nominal_rating": "<= 15 kPa static gravity head, 40 C bimetallic heater cutoff, 38 C mechanical wax TMV", "safety_isolated": True, "notes": "Prevents scald or high-pressure spray even on shorted heater MOSFET; zero firmware in thermal safety loop."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety 3-DOF Gantry Controller", "nominal_rating": "5 V DC, 2 A isolated buck (optocoupled Step/Dir + console)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot hold 24 V bus energized or defeat 12 N magnetic breakaway / thermal cutoff."},
        ],
        "components": [
            {"id": "GFCI1", "label": "120 V AC GFCI + 24 V PSU", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "120 V AC GFCI + 5 A fuse + enclosed Class-II 24 V 10 A PSU", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts (CH1 + CH2), latching twist-release", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "24 V dual-channel force-guided STO relay (<= 25 ms cut)", "hardware_status": "unmeasured"},
            {"id": "DRV_XY", "label": "Base CoreXY + Z-Mast Drives", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "2x lower-cabinet NEMA-23 CoreXY drives + backdrivable Z-plunge actuator", "hardware_status": "unmeasured"},
            {"id": "MAG12", "label": "12 N Breakaway + Upward Spring", "domain": "DOM-24V-SAFE", "safety_role": "passive_mechanical", "spec": "12 N N52 magnetic tool collar + 72 N upward return spring + bellows shroud", "hardware_status": "unmeasured"},
            {"id": "THRM1", "label": "40 C Thermal Fuse + 38 C TMV", "domain": "DOM-THERM-PASSIVE", "safety_role": "hardware_cutoff", "spec": "Series bimetallic thermal cutoff + mechanical wax mixing valve + <= 15 kPa gravity tank", "hardware_status": "unmeasured"},
            {"id": "ANTIP2", "label": "Wall Anti-Tip + Tilt Wheels", "domain": "DOM-24V-SAFE", "safety_role": "passive_mechanical", "spec": "2x rear ASTM-F2057 wall brackets + left-end tilt wheels (643 mm doorway)", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V 3-DOF Gantry MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled Step/Dir only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M01-AC-IN", "from": "GFCI1", "to": "ESTOP1", "medium": "16 AWG + 8 A fuse", "rating": "24 V DC / 8 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-ESTOP-CH1", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC1 loop", "rating": "24 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-ESTOP-CH2", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC2 loop", "rating": "24 V DC / 0.2 A", "channel": "CH2", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-24V-SW", "from": "KSAFE1", "to": "DRV_XY", "medium": "14 AWG switched STO bus", "rating": "24 V DC / 8 A (<= 25 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-UP-RETRACT", "from": "DRV_XY", "to": "MAG12", "medium": "72 N upward spring return", "rating": "+40.6 N net lift (<= 0.60 s)", "channel": "MECH_RET", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-MECH-BREAKAWAY", "from": "MAG12", "to": "Toolhead Carrier", "medium": "N52 collar + 4-pleat bellows", "rating": "<= 12.0 N decouple", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-THERM-CUTOFF", "from": "KSAFE1", "to": "THRM1", "medium": "16 AWG + 40 C bimetallic fuse", "rating": "24 V / 3 A heater cut <= 40 C", "channel": "THERM", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-GRAV-MIST", "from": "THRM1", "to": "Toolhead Mist Bar", "medium": "Gravity silicone tube + 38 C TMV", "rating": "<= 38 C / <= 15 kPa", "channel": "FLUID", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-WALL-ANTITIP", "from": "ANTIP2", "to": "Nursery Wall Studs", "medium": "2x ASTM-F2057 steel brackets", "rating": ">= 250 N pull, 643 mm width", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M01-LOGIC-CTRL", "from": "MCU1", "to": "DRV_XY", "medium": "24 AWG optocoupled Step/Dir", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 CH1/CH2 NC Loop", "instrument": "Oscilloscope CH1", "expected_range": "24 V -> 0 V (< 2 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Safety Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "24 V -> 0 V on E-stop open", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 24 V CoreXY & Z Bus", "instrument": "Oscilloscope CH3", "expected_range": "24 V -> < 1 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "CoreXY/Z Shunt & R3 Upward Retract Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current; upward Z retract <= 0.60 s", "maps_to_btp": "BTP-02, BTP-03, BTP-07"},
            {"tp_id": "TP5", "signal": "R2 S-Beam 12 N Toolhead Breakaway Anvil", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 12.0 N nom decouple; residual <= 2.0 N", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "R4 Inline Type-K & 0-15 kPa Mist Block", "instrument": "Thermocouple + Manometer", "expected_range": "<= 38 C outlet / <= 15 kPa gravity head", "maps_to_btp": "BTP-04"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M01-01", "fault_mode": "Mid-cycle AC mains loss at full 110 mm Z-mast plunge", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Backdrivable Z-mast drops motor torque instantly; 72 N upward return spring lifts 3.2 kg toolhead clear above bed.", "firmware_required": False, "safe_state": "Z-mast retracted upward to home stop <= 0.60 s.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M01-02", "fault_mode": "MCU lockup driving Z-mast or X-Y bridge into obstruction", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "12 N N52 magnetic breakaway tool collar decouples immediately; ESTOP1 + KSAFE1 cut 24 V bus upstream.", "firmware_required": False, "safe_state": "Toolhead decoupled <= 12 N; STO <= 25 ms.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M01-03", "fault_mode": "Single safety relay contact welded closed", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks restart.", "firmware_required": False, "safe_state": "24 V CoreXY/Z and heater bus interrupted.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M01-04", "fault_mode": "Warm-mist heater MOSFET shorted ON", "affected_domain": "DOM-THERM-PASSIVE", "hardware_mitigation": "Series 40 C bimetallic thermal cutoff opens heater supply directly; 38 C wax TMV and <= 15 kPa gravity tank bound spray.", "firmware_required": False, "safe_state": "Mist capped <= 38 C and <= 15 kPa.", "verification_btp": "BTP-04", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M01-05", "fault_mode": "Finger intrusion near moving Z-plunge mast", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "4-pleat accordion bellows shroud shields Z-mast tube; 110 mm mechanical stop restricts Z travel.", "firmware_required": False, "safe_state": "Zero 10 mm probe pinch entry.", "verification_btp": "BTP-01", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M01-06", "fault_mode": "Caregiver bump or 250 N pull on 68.8 kg gantry cabinet", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + left-end tilt wheels (643 mm doorway).", "firmware_required": False, "safe_state": "Zero tip-over; clean 760 mm doorway roll.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M01-TR8X2-Z", "description": "Self-locking TR8x2 leadscrew on overhead Z-plunge mast", "reason": "REJECTED — blocks passive upward spring retraction on power loss."},
            {"pattern_id": "REJ-M01-PID-HEATER", "description": "MCU PID-only water heater without series 40 C bimetallic thermal fuse", "reason": "REJECTED — shorted FET creates scald hazard independent of software."},
            {"pattern_id": "REJ-M01-SW-ESTOP", "description": "Firmware-polled E-stop without force-guided dual-channel STO relay", "reason": "REJECTED — frozen MCU leaves 24 V CoreXY and Z motors energized."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def build_m03_safety_wiring(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    prof = load_machine_profile(base, "m03")
    load_subsystem_evidence(base, "m03")
    pack = _load_bench_pack(base, "m03")

    module_map = {
        "BTP-01": ("R2 (Module A S-Beam 0-50 N Anvil — Both Arms)", ["TP5"], ["NET-M03-MECH-BREAKAWAY"]),
        "BTP-02": ("R3 (Module B Optical Retract Gate — Twin Z-Columns)", ["TP3", "TP4"], ["NET-M03-24V-SW", "NET-M03-UP-RETRACT"]),
        "BTP-03": ("R3 (Module B BNC Relay Probe Box)", ["TP1", "TP2", "TP3", "TP4"], ["NET-M03-ESTOP-CH1", "NET-M03-ESTOP-CH2", "NET-M03-24V-SW"]),
        "BTP-04": ("Physical Zero-Heater Audit + Type-K Column Motor Check", ["TP6"], []),
        "BTP-05": ("Physical Zero-UV Audit", [], []),
        "BTP-06": ("R6 (Inert Datum + Tracer, Drip Tray & 4 Splash Collars Audit)", [], ["NET-M03-WASHDOWN-MED"]),
        "BTP-07": ("3-Station Magnetic Dock Repeatability & Arm Separation Rig", ["TP6"], ["NET-M03-MECH-BREAKAWAY"]),
        "BTP-08": ("R5 + R6 (557 N Saddle, 760 mm Doorway & 250 N Pull)", [], ["NET-M03-WALL-ANTITIP"]),
    }

    return {
        "schema": SAFETY_WIRING_SCHEMA,
        "schema_version": 1,
        "machine_id": "m03",
        "code": "M03",
        "display_name": prof["display_name"],
        "architecture_class": "dual_channel_24v_sto_plus_dual_breakaway_and_spring_z_columns",
        "schematic_svg_path": "web/schematics/m03_safety_schematic.svg",
        "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "power_domains": [
            {"domain_id": "DOM-AC-IN", "name": "120 V AC Residential GFCI -> 24 V DC Class-II PSU", "nominal_rating": "120 V AC GFCI + 5 A fuse -> UL Class-II 24 V 10 A supply", "safety_isolated": True, "notes": "Enclosed PSU inside lower bench cabinet; zero AC mains on tabletop or dual 5-DOF arms."},
            {"domain_id": "DOM-24V-SAFE", "name": "Switched 24 V DC Hardware-STO Dual 5-DOF Arm Bus", "nominal_rating": "24 V DC, 8 A fuse, cut <= 25 ms by dual-NC E-stop + force-guided safety relay", "safety_isolated": True, "notes": "De-energizes front and rear arm Z-column and SCARA drives together; triggers passive upward spring lift on both TR8x8 columns."},
            {"domain_id": "DOM-MECH-ARMS", "name": "Dual 12 N Magnetic Quick-Change Wrists, Splash Collars & Wall Anti-Tip", "nominal_rating": "2x 12 N N52 magnetic tool wrists, >= 45 mm arm separation, 4 joint splash collars + removable drip tray", "safety_isolated": True, "notes": "Purely passive impact decoupling and washdown barrier requiring zero software."},
            {"domain_id": "DOM-5V-LOGIC", "name": "Isolated 5 V DC Non-Safety Dual-Arm Analytic IK Controller", "nominal_rating": "5 V DC, 2 A isolated buck (optocoupled Step/Dir only)", "safety_isolated": False, "notes": "Strictly non-safety: firmware cannot keep 24 V bus powered or defeat 12 N quick-change wrist breakaways."},
        ],
        "components": [
            {"id": "GFCI1", "label": "120 V AC GFCI + 24 V PSU", "domain": "DOM-AC-IN", "safety_role": "power_source", "spec": "120 V AC GFCI + 5 A fuse + enclosed Class-II 24 V 10 A PSU", "hardware_status": "unmeasured"},
            {"id": "ESTOP1", "label": "Dual-NC Mushroom E-Stop", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "2x positive-opening NC contacts (CH1 + CH2), latching twist-release", "hardware_status": "unmeasured"},
            {"id": "KSAFE1", "label": "Force-Guided Safety Relay", "domain": "DOM-24V-SAFE", "safety_role": "hardware_cutoff", "spec": "24 V dual-channel force-guided STO relay (<= 25 ms cut)", "hardware_status": "unmeasured"},
            {"id": "DRV_2A", "label": "Dual 5-DOF Arm + Z Drives", "domain": "DOM-24V-SAFE", "safety_role": "actuator", "spec": "Front & rear backdrivable TR8x8 Z-column NEMA-17 + SCARA joint drives", "hardware_status": "unmeasured"},
            {"id": "SPR_Z2", "label": "Twin Upward Column Springs", "domain": "DOM-MECH-ARMS", "safety_role": "passive_mechanical", "spec": "2x 26 N passive upward column return springs (+19.3 N net lift/arm)", "hardware_status": "unmeasured"},
            {"id": "MAG_2W", "label": "2x 12 N Quick-Change Wrists", "domain": "DOM-MECH-ARMS", "safety_role": "passive_mechanical", "spec": "Dual 12 N N52 magnetic breakaway tool collars + 3-station kinematic dock", "hardware_status": "unmeasured"},
            {"id": "WASH_M", "label": "Drip Tray, Collars & Anti-Tip", "domain": "DOM-MECH-ARMS", "safety_role": "passive_mechanical", "spec": "Removable CNC washdown tray + 4 elastomeric joint collars + rear wall brackets", "hardware_status": "unmeasured"},
            {"id": "MCU1", "label": "5 V Dual-Arm IK MCU", "domain": "DOM-5V-LOGIC", "safety_role": "logic_non_safety", "spec": "Isolated 5 V controller emitting optocoupled Step/Dir only", "hardware_status": "unmeasured"},
        ],
        "nets": [
            {"net_id": "NET-M03-AC-IN", "from": "GFCI1", "to": "ESTOP1", "medium": "16 AWG + 8 A fuse", "rating": "24 V DC / 8 A", "channel": "DC_IN", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-ESTOP-CH1", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC1 loop", "rating": "24 V DC / 0.2 A", "channel": "CH1", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-ESTOP-CH2", "from": "ESTOP1", "to": "KSAFE1", "medium": "20 AWG NC2 loop", "rating": "24 V DC / 0.2 A", "channel": "CH2", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-24V-SW", "from": "KSAFE1", "to": "DRV_2A", "medium": "14 AWG switched STO bus", "rating": "24 V DC / 8 A (<= 25 ms)", "channel": "STO_BUS", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-UP-RETRACT", "from": "DRV_2A", "to": "SPR_Z2", "medium": "2x TR8x8 + 26 N upward spring", "rating": "+19.3 N/arm lift (<= 0.65 s)", "channel": "MECH_RET", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-MECH-BREAKAWAY", "from": "DRV_2A", "to": "MAG_2W", "medium": "Dual 12 N N52 quick-change wrists", "rating": "<= 12.0 N decouple/arm", "channel": "MECH", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-WASHDOWN-MED", "from": "WASH_M", "to": "Arm Joint Seams & Bay", "medium": "4x Shore-30A collars + CNC drip tray", "rating": "Medium washdown tier", "channel": "BARRIER", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-WALL-ANTITIP", "from": "WASH_M", "to": "Nursery Wall Studs", "medium": "2x ASTM-F2057 steel brackets", "rating": ">= 250 N pull, 683 mm width", "channel": "STRUCT", "safety_critical": True, "bypassable_by_firmware": False},
            {"net_id": "NET-M03-LOGIC-CTRL", "from": "MCU1", "to": "DRV_2A", "medium": "24 AWG optocoupled Step/Dir", "rating": "5 V DC logic", "channel": "LOGIC", "safety_critical": False, "bypassable_by_firmware": True},
        ],
        "test_points": [
            {"tp_id": "TP1", "signal": "ESTOP1 CH1/CH2 NC Loop", "instrument": "Oscilloscope CH1", "expected_range": "24 V -> 0 V (< 2 ms)", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP2", "signal": "KSAFE1 Safety Relay Coil", "instrument": "Oscilloscope CH2", "expected_range": "24 V -> 0 V on E-stop open", "maps_to_btp": "BTP-03"},
            {"tp_id": "TP3", "signal": "Switched 24 V Dual-Arm Bus", "instrument": "Oscilloscope CH3", "expected_range": "24 V -> < 1 V in <= 25 ms", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP4", "signal": "Dual Z-Column Shunt & R3 Upward Gate", "instrument": "Oscilloscope CH4 + R3 Gate", "expected_range": "< 5% current; twin upward retract <= 0.65 s", "maps_to_btp": "BTP-02, BTP-03"},
            {"tp_id": "TP5", "signal": "R2 S-Beam Dual 12 N Breakaway Wrist Anvil", "instrument": "1 kHz Strain DAQ", "expected_range": "<= 12.0 N nom decouple; residual <= 2.0 N", "maps_to_btp": "BTP-01"},
            {"tp_id": "TP6", "signal": "3-Station Dock Repeatability & Zero-Heater Audit", "instrument": "Dial Indicator + Type-K", "expected_range": "<= 0.30 mm dock repeat; <= 40 C motors; 0 heaters", "maps_to_btp": "BTP-04, BTP-07"},
        ],
        "single_fault_fmea": [
            {"fault_id": "FMEA-M03-01", "fault_mode": "Mid-cycle AC mains loss with both 5-DOF arms lowered over pad", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Backdrivable TR8x8 Z-columns unload immediately; twin 26 N upward springs lift both arms clear above pad.", "firmware_required": False, "safe_state": "Front & rear arms retracted upward <= 0.65 s.", "verification_btp": "BTP-02", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M03-02", "fault_mode": "MCU lockup driving front or rear SCARA arm into obstacle", "affected_domain": "DOM-5V-LOGIC", "hardware_mitigation": "Dual 12 N N52 magnetic quick-change wrists decouple toolhead immediately; ESTOP1 + KSAFE1 drop 24 V upstream.", "firmware_required": False, "safe_state": "Wrist decoupled <= 12 N; STO <= 25 ms.", "verification_btp": "BTP-01, BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M03-03", "fault_mode": "Single safety relay contact welded closed", "affected_domain": "DOM-24V-SAFE", "hardware_mitigation": "Dual-channel force-guided KSAFE1 opens redundant series contactor and blocks restart.", "firmware_required": False, "safe_state": "24 V dual-arm bus interrupted.", "verification_btp": "BTP-03", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M03-04", "fault_mode": "Coordinated trajectory drift threatening arm-to-arm contact", "affected_domain": "DOM-MECH-ARMS", "hardware_mitigation": "Foot-corner mounting + physical shoulder hard stops + 12 N magnetic wrists bound contact even on software fault.", "firmware_required": False, "safe_state": "Head/torso keep-out untouched; wrists yield <= 12 N.", "verification_btp": "BTP-01, BTP-07", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M03-05", "fault_mode": "Fluid splash near articulated shoulder/elbow seams or arm bay", "affected_domain": "DOM-MECH-ARMS", "hardware_mitigation": "4 snap-on Shore-30A elastomeric joint splash collars + removable CNC 6061-T6 under-arm-bay drip tray contain liquid.", "firmware_required": False, "safe_state": "Zero tracer ingress into bearings or cabinet.", "verification_btp": "BTP-06", "hardware_status": "unmeasured"},
            {"fault_id": "FMEA-M03-06", "fault_mode": "Caregiver bump or 250 N pull on stationary bench", "affected_domain": "DOM-MECH-ARMS", "hardware_mitigation": "Twin rear ASTM-F2057 wall anti-tip brackets anchored to wood studs + left-end doorway tilt wheels (683 mm width).", "firmware_required": False, "safe_state": "Zero tip-over; clean 760 mm doorway roll.", "verification_btp": "BTP-08", "hardware_status": "unmeasured"},
        ],
        "rejected_safety_antipatterns": [
            {"pattern_id": "REJ-M03-TR8X2-COL", "description": "Self-locking TR8x2 leadscrews on twin Z-columns", "reason": "REJECTED — prevents passive upward arm retraction when 24 V bus drops."},
            {"pattern_id": "REJ-M03-RIGID-WRIST", "description": "Bolting wipe/peel tools rigidly without 12 N magnetic quick-change breakaways", "reason": "REJECTED — exposes changing zone to rigid SCARA stall spikes."},
            {"pattern_id": "REJ-M03-OPEN-JOINTS", "description": "Leaving shoulder/elbow seams and arm bay unshielded during washdown", "reason": "REJECTED — replaced with removable CNC drip tray + 4 snap-on elastomeric joint splash collars."},
        ],
        "btp_traceability": _btp_traceability_from_pack(pack, module_map),
    }


def validate_safety_wiring(data: dict[str, Any], *, expected_machine_id: str | None = None, root: Path | None = None) -> dict[str, Any]:
    """Strictly validate one safety-wiring netlist JSON."""
    if not isinstance(data, dict):
        raise SchemaValidationError("safety-wiring payload must be a JSON object")
    if data.get("schema") != SAFETY_WIRING_SCHEMA:
        raise SchemaValidationError(f"Expected schema {SAFETY_WIRING_SCHEMA!r}, got {data.get('schema')!r}")
    validate_status_boundary(data.get("status_boundary"))
    validate_no_host_paths(data, source=f"machines/{data.get('machine_id')}/safety-wiring.json")
    _check_no_currency(data, f"machines/{data.get('machine_id')}/safety-wiring.json")

    mid = str(data.get("machine_id", ""))
    if mid not in SAFETY_SCHEMATIC_MACHINES:
        raise SchemaValidationError(f"Unsupported safety-wiring machine_id {mid!r}")
    if expected_machine_id is not None and mid != expected_machine_id:
        raise SchemaValidationError(f"Expected machine_id {expected_machine_id!r}, got {mid!r}")
    if data.get("code") != mid.upper():
        raise SchemaValidationError(f"{mid} safety-wiring code must be {mid.upper()!r}, got {data.get('code')!r}")
    expected_svg_path = f"web/schematics/{mid}_safety_schematic.svg"
    if data.get("schematic_svg_path") != expected_svg_path:
        raise SchemaValidationError(
            f"{mid} schematic_svg_path must be {expected_svg_path!r}, got {data.get('schematic_svg_path')!r}"
        )
    if data.get("hardware_status") != "unmeasured" or data.get("bench_measurements") != []:
        raise SchemaValidationError(f"{mid} safety-wiring top-level hardware_status must stay 'unmeasured' with []")

    comps = data.get("components", [])
    if not isinstance(comps, list) or len(comps) < 6:
        raise SchemaValidationError(f"{mid} safety-wiring must define >= 6 components")
    for c in comps:
        if c.get("safety_role") not in VALID_SAFETY_ROLES:
            raise SchemaValidationError(f"{mid} component {c.get('id')} invalid safety_role {c.get('safety_role')!r}")
        if c.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{mid} component {c.get('id')} hardware_status must stay 'unmeasured'")

    nets = data.get("nets", [])
    if not isinstance(nets, list) or len(nets) < 6:
        raise SchemaValidationError(f"{mid} safety-wiring must define >= 6 nets")
    net_ids: set[str] = set()
    hw_safe_nets = 0
    for n in nets:
        nid = str(n.get("net_id", ""))
        if not nid:
            raise SchemaValidationError(f"{mid} net missing net_id")
        net_ids.add(nid)
        if not isinstance(n.get("safety_critical"), bool) or not isinstance(n.get("bypassable_by_firmware"), bool):
            raise SchemaValidationError(f"{mid} net {nid} safety_critical/bypassable_by_firmware must be booleans")
        if n["safety_critical"]:
            if n["bypassable_by_firmware"] is not False:
                raise SchemaValidationError(f"{mid} safety-critical net {nid} must have bypassable_by_firmware=False")
            hw_safe_nets += 1
        elif n["bypassable_by_firmware"] and n.get("channel") != "LOGIC":
            raise SchemaValidationError(f"{mid} non-LOGIC net {nid} cannot set bypassable_by_firmware=True")
    if hw_safe_nets < 1:
        raise SchemaValidationError(f"{mid} safety-wiring must include at least one hardware safety-critical net")

    tps = data.get("test_points", [])
    if not isinstance(tps, list) or len(tps) < 4:
        raise SchemaValidationError(f"{mid} safety-wiring must define >= 4 test_points")
    tp_ids = {str(t.get("tp_id", "")) for t in tps if t.get("tp_id")}

    fmea = data.get("single_fault_fmea", [])
    if not isinstance(fmea, list) or len(fmea) < 6:
        raise SchemaValidationError(f"{mid} single_fault_fmea must contain >= 6 single-fault scenarios")
    for row in fmea:
        if row.get("firmware_required") is not False:
            raise SchemaValidationError(f"{mid} FMEA {row.get('fault_id')} cannot rely on firmware_required=True")
        if row.get("hardware_status") != "unmeasured":
            raise SchemaValidationError(f"{mid} FMEA {row.get('fault_id')} hardware_status must stay 'unmeasured'")

    btps = data.get("btp_traceability", [])
    if not isinstance(btps, list) or len(btps) != 8:
        raise SchemaValidationError(f"{mid} btp_traceability must contain exactly 8 entries (BTP-01..BTP-08)")
    mapped_funcs = {b["maps_to_protective_function"] for b in btps if b.get("maps_to_protective_function")}
    if mapped_funcs != set(REQUIRED_PROTECTIVE_FUNCTIONS):
        raise SchemaValidationError(f"{mid} btp_traceability protective functions mismatch: {mapped_funcs}")
    for b in btps:
        if b.get("hardware_status") != "unmeasured" or b.get("bench_measurements") != []:
            raise SchemaValidationError(f"{mid} {b.get('test_id')} must stay hardware_status='unmeasured' with []")
        for tp_ref in b.get("test_points", []):
            if tp_ref not in tp_ids:
                raise SchemaValidationError(f"{mid} {b.get('test_id')} references unknown test point {tp_ref!r}")
        if mid in ("m01", "m03"):
            for net_ref in b.get("verified_nets", []):
                if net_ref not in net_ids:
                    raise SchemaValidationError(f"{mid} {b.get('test_id')} references unknown net_id {net_ref!r}")

    if root is not None:
        pack = _load_bench_pack(root, mid)
        pack_ids = [b["test_id"] for b in pack["bench_test_protocol"]]
        sw_ids = [b["test_id"] for b in btps]
        if pack_ids != sw_ids:
            raise SchemaValidationError(f"{mid} btp_traceability IDs {sw_ids} != bench pack {pack_ids}")

    return data


def validate_btp_test_rig_summary(data: dict[str, Any]) -> dict[str, Any]:
    """Strictly validate ``machines/btp-test-rig-summary.json``."""
    if not isinstance(data, dict):
        raise SchemaValidationError("btp-test-rig-summary must be a JSON object")
    if data.get("schema") != BTP_TEST_RIG_SUMMARY_SCHEMA:
        raise SchemaValidationError(f"Expected schema {BTP_TEST_RIG_SUMMARY_SCHEMA!r}, got {data.get('schema')!r}")
    validate_status_boundary(data.get("status_boundary"))
    validate_no_host_paths(data, source="machines/btp-test-rig-summary.json")
    _check_no_currency(data, "machines/btp-test-rig-summary.json")
    if data.get("simulation_rehearsal_only") is not True:
        raise SchemaValidationError("btp-test-rig-summary must enforce simulation_rehearsal_only=True")
    if data.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("btp-test-rig-summary hardware_status must stay 'unmeasured'")
    if not isinstance(data.get("mujoco_version"), str) or not data["mujoco_version"].strip():
        raise SchemaValidationError("btp-test-rig-summary must record a non-empty mujoco_version string")

    cad = data.get("rig_cad_summary", {})
    if cad.get("connectivity_components") != 1 or cad.get("floor_clip_count") != 0 or cad.get("interference_count") != 0:
        raise SchemaValidationError("BTP test rig CAD must have 1 component, 0 floor clips, 0 interferences")
    if cad.get("dxf_plate_count", 0) < 8 or cad.get("printable_stl_count", 0) < 10:
        raise SchemaValidationError("BTP test rig CAD missing expected DXF/STL counts")
    deck_fit = cad.get("deck_fit_verification", {})
    if not isinstance(deck_fit, dict) or set(deck_fit.keys()) != set(SAFETY_SCHEMATIC_MACHINES):
        raise SchemaValidationError(
            f"deck_fit_verification must cover {SAFETY_SCHEMATIC_MACHINES}, got {sorted(deck_fit.keys()) if isinstance(deck_fit, dict) else deck_fit!r}"
        )
    for mid in SAFETY_SCHEMATIC_MACHINES:
        if deck_fit[mid].get("fit_pass") is not True:
            raise SchemaValidationError(f"deck_fit_verification[{mid}] must have fit_pass=True")

    sim = data.get("mujoco_virtual_rehearsals", {})
    if sim.get("simulation_rehearsal_only") is not True or sim.get("hardware_status") != "unmeasured":
        raise SchemaValidationError("mujoco_virtual_rehearsals must enforce simulation_rehearsal_only=True & unmeasured")
    expected_checks = 3 * len(SAFETY_SCHEMATIC_MACHINES)
    if sim.get("total_checks") != expected_checks or sim.get("passed_checks") != expected_checks:
        raise SchemaValidationError(
            f"mujoco_virtual_rehearsals must report {expected_checks}/{expected_checks} checks passing, "
            f"got {sim.get('passed_checks')}/{sim.get('total_checks')}"
        )
    machines = sim.get("machines", {})
    if set(machines.keys()) != set(SAFETY_SCHEMATIC_MACHINES):
        raise SchemaValidationError(f"Expected rehearsals for {SAFETY_SCHEMATIC_MACHINES}, got {sorted(machines)}")
    expected_rehearsal_keys = {
        "btp_01_pinch_breakaway",
        "btp_02_power_loss_retract",
        "btp_07_08_proof_load_557n",
    }
    for mid, mrec in machines.items():
        if mrec.get("model_xml_unmutated") is not True or mrec.get("simulation_rehearsal_only") is not True:
            raise SchemaValidationError(f"{mid} rehearsal must preserve model_xml_unmutated & simulation_rehearsal_only")
        if not isinstance(mrec.get("model_xml_sha256"), str) or not _SHA256_HEX_RE.match(mrec["model_xml_sha256"]):
            raise SchemaValidationError(f"{mid} rehearsal must record a valid 64-hex model_xml_sha256")
        if mrec.get("hardware_status") != "unmeasured" or mrec.get("overall_rehearsal_status") != "pass":
            raise SchemaValidationError(f"{mid} rehearsal must pass digitally while staying unmeasured on hardware")
        rehearsals = mrec.get("rehearsals", {})
        if not isinstance(rehearsals, dict) or set(rehearsals.keys()) != expected_rehearsal_keys:
            raise SchemaValidationError(
                f"{mid} rehearsals keys must be {sorted(expected_rehearsal_keys)}, got {sorted(rehearsals.keys()) if isinstance(rehearsals, dict) else rehearsals!r}"
            )
        for rname, rec in rehearsals.items():
            if rec.get("rehearsal_status") != "pass":
                raise SchemaValidationError(f"{mid}.{rname} must have rehearsal_status='pass'")
            if rec.get("nan_free") is not True:
                raise SchemaValidationError(f"{mid}.{rname} must report nan_free=True")
            if rec.get("failures") != []:
                raise SchemaValidationError(f"{mid}.{rname} must have empty failures list, got {rec.get('failures')!r}")
            if rec.get("hardware_status") != "unmeasured" or rec.get("bench_measurements") != []:
                raise SchemaValidationError(f"{mid}.{rname} must remain hardware_status='unmeasured' with []")
            if rec.get("simulation_rehearsal_only") is not True:
                raise SchemaValidationError(f"{mid}.{rname} missing simulation_rehearsal_only=True")
    return data


# =============================================================================
# Pure-Stdlib Vector SVG Engineering Schematic Renderer (1280 x 720 viewBox)
# =============================================================================

def _svg_esc(s: str) -> str:
    return html.escape(str(s), quote=True)


def _svg_box(
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    sub1: str,
    sub2: str = "",
    *,
    fill: str = "#ffffff",
    stroke: str = "#1e293b",
    badge: str = "",
    badge_fill: str = "#0f4fa8",
) -> str:
    parts = [
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="2"/>'
    ]
    if badge:
        bw = max(46, len(badge) * 7 + 14)
        parts.append(f'<rect x="{x + 8}" y="{y + 7}" width="{bw}" height="17" rx="4" fill="{badge_fill}"/>')
        parts.append(
            f'<text x="{x + 8 + bw / 2:.1f}" y="{y + 19}" text-anchor="middle" '
            f'font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="10" font-weight="700" fill="#ffffff">{_svg_esc(badge)}</text>'
        )
        ty = y + 40
    else:
        ty = y + 24
    parts.append(
        f'<text x="{x + 10}" y="{ty}" font-family="system-ui,-apple-system,Segoe UI,sans-serif" '
        f'font-size="13" font-weight="700" fill="#0f172a">{_svg_esc(title)}</text>'
    )
    if sub1:
        parts.append(
            f'<text x="{x + 10}" y="{ty + 17}" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" '
            f'font-size="10.5" fill="#334155">{_svg_esc(sub1)}</text>'
        )
    if sub2:
        parts.append(
            f'<text x="{x + 10}" y="{ty + 32}" font-family="system-ui,-apple-system,Segoe UI,sans-serif" '
            f'font-size="10.5" fill="#475569">{_svg_esc(sub2)}</text>'
        )
    return "\n  ".join(parts)


def _svg_arrow(points: list[tuple[float, float]], *, color: str = "#b91c1c", width: float = 2.6, dashed: bool = False, label: str = "", lx: float = 0.0, ly: float = 0.0) -> str:
    pts = " ".join(f"{px:.1f},{py:.1f}" for px, py in points)
    dash_attr = ' stroke-dasharray="6,4"' if dashed else ""
    marker = "arr-red" if color == "#b91c1c" else ("arr-amber" if color == "#b45309" else ("arr-teal" if color == "#0f766e" else "arr-slate"))
    out = [f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{width}"{dash_attr} marker-end="url(#{marker})"/>']
    if label:
        out.append(
            f'<text x="{lx:.1f}" y="{ly:.1f}" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" '
            f'font-size="10" font-weight="700" fill="{color}">{_svg_esc(label)}</text>'
        )
    return "\n  ".join(out)


def _svg_tp(cx: float, cy: float, label: str) -> str:
    return (
        f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="12" fill="#6d28d9" stroke="#ffffff" stroke-width="2"/>'
        f'<text x="{cx:.1f}" y="{cy + 3.5:.1f}" text-anchor="middle" '
        f'font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="9.5" font-weight="700" fill="#ffffff">{_svg_esc(label)}</text>'
    )


def render_safety_schematic_svg(netlist: dict[str, Any]) -> str:
    """Deterministically render a crisp 1280x720 engineering vector SVG schematic for any of the 10 residential bench-pack machines."""
    mid = netlist["machine_id"]
    code = netlist["code"]

    if mid == "m11":
        header_title = "M11 Under-Bed 3-Cassette Lift-Shuttle — Hardware-First Dual-Channel Safety & Thermal Schematic"
        header_sub = "120 V AC GFCI -> 24 V DC STO (<=25 ms) | 0.000 kg OH Mass | SFU1204 Gravity Retract | 40 C Mechanical Thermal Fuse"
        body = [
            # Domain frames
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF DOMAIN (ZERO MCU / ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT ENERGIZE 24 V MOTOR BUS)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R4 RIG PROBES · HARDWARE STATUS: UNMEASURED)</text>',
            # Safety row 1: Mains -> PSU -> Dual-NC E-Stop -> Safety Relay -> Motor Bus -> Drivers -> Breakaway/Retract
            _svg_box(42, 130, 175, 88, "120 V AC GFCI", "15 A GFCI + 5 A Fuse", "Class-II Enclosed PSU", fill="#ffffff", stroke="#b91c1c", badge="GFCI1 / PSU1", badge_fill="#b91c1c"),
            _svg_box(258, 130, 185, 88, "Mushroom E-Stop", "2x Pos-Opening NC", "CH1 + CH2 Redundant", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(492, 130, 200, 88, "Safety Relay (STO)", "2x Force-Guided NO", "Hardware Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(748, 130, 215, 88, "Switched 24 V Drives", "NEMA-23 + 2x NEMA-17", "Backdrivable SFU1204", fill="#ffffff", stroke="#0f4fa8", badge="DRV_X / DRV_Z", badge_fill="#0f4fa8"),
            _svg_box(1015, 130, 220, 88, "Passive Fail-Safe", "<=10 N N52 Breakaway", "14 N Downward Retract", fill="#ecfdf5", stroke="#0d7049", badge="MAG1 + SPR", badge_fill="#0d7049"),
            # Safety row 2: Thermal & Gravity Mist branch
            _svg_box(258, 305, 225, 92, "Gravity Warm Water Tank", "<= 15 kPa Static Head", "Zero High-Pressure Pump", fill="#f0fdfa", stroke="#0f766e", badge="GRAV-TANK", badge_fill="#0f766e"),
            _svg_box(540, 305, 215, 92, "40 C Bimetallic Fuse", "Series Heater Cutoff", "Opens on Shorted FET", fill="#fee2e2", stroke="#b91c1c", badge="THRM1", badge_fill="#b91c1c"),
            _svg_box(815, 305, 205, 92, "38 C Wax Mixing Valve", "Mechanical TMV Cap", "Zero Firmware Control", fill="#f0fdfa", stroke="#0f766e", badge="TMV1", badge_fill="#0f766e"),
            _svg_box(1062, 305, 173, 92, "Cassette B Mist", "<= 38 C / <= 15 kPa", "Zero UV-C Emitters", fill="#ecfdf5", stroke="#0d7049", badge="MIST BAR", badge_fill="#0d7049"),
            # Logic row
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "24 V -> 5 V DC (2 A)", "Galvanic Logic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "MCU Motion Controller", "Optocoupled Step/Dir Only", "Limit Switches + Status LED", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            # Connections
            _svg_arrow([(217, 174), (258, 174)], color="#b91c1c", label="24 V DC", lx=220, ly=166),
            _svg_arrow([(443, 162), (492, 162)], color="#b45309", label="CH1", lx=455, ly=154),
            _svg_arrow([(443, 188), (492, 188)], color="#b45309", label="CH2", lx=455, ly=204),
            _svg_arrow([(692, 174), (748, 174)], color="#b91c1c", width=3.2, label="SW 24V", lx=698, ly=164),
            _svg_arrow([(963, 174), (1015, 174)], color="#0f766e", label="MECH", lx=972, ly=165),
            # Heater branch from KSAFE1 down to THRM1
            _svg_arrow([(592, 218), (592, 305)], color="#b91c1c", label="24V HTR (3A)", lx=600, ly=265),
            _svg_arrow([(483, 351), (540, 351)], color="#0f766e", label="GRAV", lx=494, ly=343),
            _svg_arrow([(755, 351), (815, 351)], color="#0f766e", label="<=40C", lx=764, ly=343),
            _svg_arrow([(1020, 351), (1062, 351)], color="#0f766e", label="<=38C", lx=1022, ly=343),
            # Logic non-safety arrows
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True, label="24V LOGIC TAP", lx=136, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True, label="5V", lx=276, ly=551),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (785, 430), (785, 262), (855, 262), (855, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR ONLY (NO BUS POWER)", lx=616, ly=424),
            # Test Points TP1..TP6
            _svg_tp(468, 134, "TP1"),
            _svg_tp(592, 128, "TP2"),
            _svg_tp(720, 198, "TP3"),
            _svg_tp(855, 128, "TP4"),
            _svg_tp(1125, 128, "TP5"),
            _svg_tp(915, 302, "TP6"),
            # TP legend text inside purple box
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 CH1/CH2 NC sense (BTP-03)   |   TP4: Stepper phase shunt &lt;=25 ms (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 relay coil drop (BTP-03)    |   TP5: R2 S-beam anvil &lt;=10 N trip (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 24 V bus STO (BTP-02/03)  |   TP6: R4 Type-K &lt;=38 C &amp; &lt;=15 kPa (BTP-04)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Software-only E-stop, self-locking TR8x2 screw, PID-only heater without thermal fuse.</text>',
        ]
    elif mid == "m12":
        header_title = "M12 Soft-Pneumatic <5 kPa + 5-Bar Parallel — Hardware-First STO & Mechanical Relief Schematic"
        header_sub = "12 V SELV / 4S2P LiFePO4 -> Dual-NC STO (<=25 ms) | 4.5 kPa Brass Relief (10.8 L/s) | 73 g 8 N Breakaway + 18 N Spring"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF &amp; &lt;5 kPa MECHANICAL RELIEF DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE STO OR 4.5 kPa VALVE)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R4 RIG PROBES · HARDWARE STATUS: UNMEASURED)</text>',
            # Top row: 12 V Source -> Dual-NC E-Stop -> Safety Relay -> 5-Bar Base Drivers -> Hollow Tubes + 73g 8N Breakaway
            _svg_box(42, 130, 185, 88, "12 V SELV / LiFePO4", "10 A Fuse + 45 C BMS", "Zero LiPo Pouches", fill="#ffffff", stroke="#b91c1c", badge="SRC12", badge_fill="#b91c1c"),
            _svg_box(268, 130, 185, 88, "Mushroom E-Stop", "2x Pos-Opening NC", "CH1 + CH2 Redundant", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(500, 130, 195, 88, "Safety Relay (STO)", "2x Force-Guided NO", "12 V Bus Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(752, 130, 212, 88, "2x Base NEMA-23", "Hollow 12x8 6061 Tubes", "0.570 kg Exposed OH", fill="#ffffff", stroke="#0f4fa8", badge="DRV_5B", badge_fill="#0f4fa8"),
            _svg_box(1015, 130, 220, 88, "73 g Breakaway Head", "8 N N52 Wrist + 18 N Spr", "+16.6 N Upward Retract", fill="#ecfdf5", stroke="#0d7049", badge="HEAD8N", badge_fill="#0d7049"),
            # Pneumatic row: Centrifugal Blower -> 4.5 kPa Mechanical Relief Valve -> 3-Chamber Silicone Bladders
            _svg_box(492, 305, 220, 92, "12 V Centrifugal Blower", "<= 6.5 kPa Deadhead Cap", "No High-Press Compressor", fill="#f0fdfa", stroke="#0f766e", badge="BLOW1", badge_fill="#0f766e"),
            _svg_box(768, 305, 225, 92, "4.5 kPa Brass Relief", "Ø16 mm Port (10.8 L/s)", "WC <= 4.83 kPa (< 5 kPa)", fill="#fee2e2", stroke="#b91c1c", badge="RV45 (MECH)", badge_fill="#b91c1c"),
            _svg_box(1045, 305, 190, 92, "3x Silicone Bladders", "0.524 L Vol (98 N Lift)", "~0.10 s Passive Vent", fill="#ecfdf5", stroke="#0d7049", badge="BLAD3", badge_fill="#0d7049"),
            # Logic row
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "12 V -> 5 V DC (1.5 A)", "Logic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "MCU 5-Bar Controller", "Optocoupled Step/Dir", "Blower Speed (Non-Safety)", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            # Connections
            _svg_arrow([(227, 174), (268, 174)], color="#b91c1c", label="12 V", lx=236, ly=166),
            _svg_arrow([(453, 162), (500, 162)], color="#b45309", label="CH1", lx=465, ly=154),
            _svg_arrow([(453, 188), (500, 188)], color="#b45309", label="CH2", lx=465, ly=204),
            _svg_arrow([(695, 174), (752, 174)], color="#b91c1c", width=3.2, label="SW 12V", lx=701, ly=164),
            _svg_arrow([(964, 174), (1015, 174)], color="#0f766e", label="TUBES", lx=968, ly=165),
            _svg_arrow([(598, 218), (598, 305)], color="#b91c1c", width=2.8, label="SW 12V BLOWER", lx=606, ly=265),
            _svg_arrow([(712, 351), (768, 351)], color="#0f766e", label="<=6.5kPa", lx=716, ly=343),
            _svg_arrow([(993, 351), (1045, 351)], color="#0f766e", label="<=4.5kPa", lx=995, ly=343),
            # Logic arrows
            _svg_arrow([(134, 218), (134, 512)], color="#475569", width=1.8, dashed=True, label="12V LOGIC TAP", lx=140, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True, label="5V", lx=276, ly=551),
            _svg_arrow([(583, 559), (605, 559), (605, 430), (738, 430), (738, 262), (855, 262), (855, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR + PWM (CANNOT BYPASS STO OR RV45)", lx=616, ly=424),
            # Test Points TP1..TP6
            _svg_tp(476, 134, "TP1"),
            _svg_tp(598, 128, "TP2"),
            _svg_tp(724, 198, "TP3"),
            _svg_tp(858, 128, "TP4"),
            _svg_tp(1125, 128, "TP5"),
            _svg_tp(880, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 CH1/CH2 NC loop (BTP-03)     |   TP4: Blower + NEMA-23 shunt (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 relay coil drop (BTP-03)     |   TP5: R2 S-beam 8 N breakaway (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 12 V bus STO (BTP-02/03)   |   TP6: R4 0-15 kPa &lt;=4.85 kPa fault (BTP-04)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: 200 kPa shop compressor (4368 N), PWM-only pressure limit, solid Ø12 mm steel shafts.</text>',
        ]
    elif mid == "m14":
        header_title = "M14 Zero-Electronics Mechanical Assist Cradle — 0 W Passive Force-Limiting & Interlock Schematic"
        header_sub = "0 V / 0 W / 0 Motors / 0 Heaters / 0 UV | SS302 <=8.5 N Torsion Springs | PTFE Bowden + 14-T Ratchet | Steel Cam Lock"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#f0fdf4" stroke="#0d7049" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#065f46">100% PASSIVE MECHANICAL SAFETY DOMAIN (0 V · 0 W · ZERO ELECTRICAL OR FIRMWARE FAULT MODES)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f0fdfa" stroke="#0f766e" stroke-width="1.8"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#115e59">DRESSER RETENTION &amp; HYGIENE INTERLOCK DOMAIN (NO WALL DRILLING)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 MECHANICAL TEST-POINT MAP (R2-R6 RIG PROBES · UNMEASURED)</text>',
            # Path 1: Wrap-Wing Force Cap
            _svg_box(42, 132, 225, 90, "Caregiver / 22 mm Grip", "Parallel-Jaw Handles", "Direct Manual Input", fill="#ffffff", stroke="#0f4fa8", badge="HAND1", badge_fill="#0f4fa8"),
            _svg_box(336, 132, 255, 90, "SS302 1.8 mm Springs", "5.5 Coils (<=8.5 N Nom)", "Hard Mechanical Cap <=12 N", fill="#fef3c7", stroke="#b45309", badge="SPR1 (FORCE CAP)", badge_fill="#b45309"),
            _svg_box(662, 132, 245, 90, "Silicone Wrap-Wings", "Shore-30A Compliant", "26 deg Controlled Fold", fill="#ffffff", stroke="#0d7049", badge="WING1", badge_fill="#0d7049"),
            _svg_box(978, 132, 255, 90, "Passive Neutral Return", "Zero-Snap Home Stops", "<= 0.40 s Instant Release", fill="#ecfdf5", stroke="#0d7049", badge="FAIL-OPEN", badge_fill="#0d7049"),
            # Path 2: Foot Treadle -> PTFE Bowden -> 14-Tooth Ratchet -> Wipe Roller
            _svg_box(42, 305, 225, 90, "16 deg Foot Treadle", "~17.3 N Gentle Tap", "Spring Floor Return", fill="#ffffff", stroke="#0f4fa8", badge="PED1", badge_fill="#0f4fa8"),
            _svg_box(336, 305, 255, 90, "PTFE Bowden Conduit", "90 deg Bend (mu=0.06)", "91.0% Efficiency", fill="#ffffff", stroke="#0f766e", badge="BOW1", badge_fill="#0f766e"),
            _svg_box(662, 305, 245, 90, "14-Tooth POM Ratchet", "CNC Acetal + Pawl", "0 mm Soiled Back-Feed", fill="#fee2e2", stroke="#b91c1c", badge="RAT1 (ONE-WAY)", badge_fill="#b91c1c"),
            _svg_box(978, 305, 255, 90, "Sealed Wipe Roller", "38 mm / Press Advance", "Tool-Free Cassette", fill="#ecfdf5", stroke="#0d7049", badge="WIPE WEB", badge_fill="#0d7049"),
            # Path 3: Cam Interlock & Dresser Clamps
            _svg_box(42, 512, 258, 94, "Steel Cam Interlock Bolt", "Blocks Drawer Pull", "Unless Odor Flap Sealed", fill="#fee2e2", stroke="#b91c1c", badge="CAM1", badge_fill="#b91c1c"),
            _svg_box(336, 512, 255, 94, "2x Rear Dresser Clamps", "18-38 mm Lip + Shore-30A", ">=250 N Pull (<=1.07 MPa)", fill="#ffffff", stroke="#0f766e", badge="CLMP1", badge_fill="#0f766e"),
            # Arrows
            _svg_arrow([(267, 177), (336, 177)], color="#0f766e", label="MANUAL", lx=276, ly=169),
            _svg_arrow([(591, 177), (662, 177)], color="#b45309", label="<=8.5 N", lx=602, ly=169),
            _svg_arrow([(907, 177), (978, 177)], color="#0f766e", label="RELEASE", lx=916, ly=169),
            _svg_arrow([(267, 350), (336, 350)], color="#0f766e", label="~17 N", lx=284, ly=342),
            _svg_arrow([(591, 350), (662, 350)], color="#0f766e", label="91% EFF", lx=600, ly=342),
            _svg_arrow([(907, 350), (978, 350)], color="#b91c1c", label="1-WAY", lx=920, ly=342),
            # Test Points TP1..TP6
            _svg_tp(150, 128, "TP1"),
            _svg_tp(464, 510, "TP2"),
            _svg_tp(1105, 128, "TP3"),
            _svg_tp(150, 302, "TP4"),
            _svg_tp(784, 128, "TP5"),
            _svg_tp(170, 510, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: 0 W / 0 V BOM audit (BTP-03)        |   TP4: 557 N birch proof + treadle (BTP-07)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: R5 250 N pull + 22 mm gauge (BTP-08)|   TP5: R2 &lt;=8.5 N wing + 10 mm probe (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: R3 &lt;=0.40 s spring return (BTP-02)  |   TP6: Tracer + &lt;=2% birch moisture (BTP-06)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Uncalibrated 2.2 mm springs (&gt;12 N), unlined steel Bowden, auxiliary motors without STO.</text>',
        ]
    elif mid == "m05":
        header_title = "M05 WallMount FoldAway + SCARA Assist — 24 V STO, 90-deg Interlock & Gas-Strut Schematic"
        header_sub = "120 V GFCI -> 24 V STO (<=25 ms) + 90-deg Table Interlock | Dual Gas Struts (<=25 N) | 16-in OC French Cleats (1.65 kN)"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF &amp; WALL-MOUNT MECHANICAL INTERLOCK DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE E-STOP OR 90-DEG SWITCH)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 WALL-STUD RIG PROBES · UNMEASURED)</text>',
            _svg_box(42, 130, 170, 88, "120 V GFCI + PSU", "24 V DC 5 A Class-II", "5 A Inlet Fuse", fill="#ffffff", stroke="#b91c1c", badge="GFCI1", badge_fill="#b91c1c"),
            _svg_box(248, 130, 175, 88, "Dual-NC E-Stop", "2x Pos-Opening NC", "Cabinet Side Mount", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(460, 130, 185, 88, "90-deg Fold Switch", "Pos-Opening Series", "Open if Tilt > 3 deg", fill="#fef3c7", stroke="#b45309", badge="LIM90", badge_fill="#b45309"),
            _svg_box(682, 130, 175, 88, "Safety Relay", "Force-Guided NO", "24 V Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(894, 130, 160, 88, "SCARA Drives", "<=10 N Tip Cap", "Right-Rail Mount", fill="#ffffff", stroke="#0f4fa8", badge="DRV_SC", badge_fill="#0f4fa8"),
            _svg_box(1084, 130, 152, 88, "Upward Spring", ">=150 mm Clear", "<= 0.60 s Retract", fill="#ecfdf5", stroke="#0d7049", badge="SPR_UP", badge_fill="#0d7049"),
            _svg_box(180, 305, 290, 92, "Dual Counterbalance Gas Struts", "<= 10 N Nom / <= 25 N 1-Strut", "Rotary Slow-Close + 150 N Latch", fill="#f0fdfa", stroke="#0f766e", badge="STRUT2 (MECH)", badge_fill="#0f766e"),
            _svg_box(530, 305, 315, 92, "16-in OC Steel French Cleats", "4x 5/16-in Lag Bolts in Wood Studs", "557 N Deck / 1.65 kN Proof Shear", fill="#ecfdf5", stroke="#0d7049", badge="CLEAT2 (WALL)", badge_fill="#0d7049"),
            _svg_box(905, 305, 330, 92, "Concealed Hinges & Zero-Spray", "0 Heaters / 0 Pressurized Fluid / 0 UV", "Washdown Curb + Right-Rail Shroud", fill="#f0fdfa", stroke="#0f766e", badge="IPX4 BARRIER", badge_fill="#0f766e"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "24 V -> 5 V DC (1.5 A)", "Galvanic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "SCARA Motion MCU", "Optocoupled Step/Dir", "Cannot Defeat LIM90/STO", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(212, 174), (248, 174)], color="#b91c1c", label="24V", lx=218, ly=166),
            _svg_arrow([(423, 174), (460, 174)], color="#b45309", label="NC1/2", lx=425, ly=166),
            _svg_arrow([(645, 174), (682, 174)], color="#b45309", label="90deg", lx=647, ly=166),
            _svg_arrow([(857, 174), (894, 174)], color="#b91c1c", width=3.0, label="SW", lx=866, ly=164),
            _svg_arrow([(1054, 174), (1084, 174)], color="#0f766e"),
            _svg_arrow([(125, 218), (125, 512)], color="#475569", width=1.8, dashed=True, label="LOGIC TAP", lx=131, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (875, 430), (875, 262), (968, 262), (968, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR ONLY (NO BUS POWER)", lx=620, ly=424),
            _svg_tp(442, 134, "TP1"),
            _svg_tp(768, 128, "TP2"),
            _svg_tp(876, 200, "TP3"),
            _svg_tp(974, 128, "TP4"),
            _svg_tp(1160, 128, "TP5"),
            _svg_tp(1070, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 + LIM90 chain (BTP-03)       |   TP4: Z-rail shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 coil drop (BTP-03)           |   TP5: R2 S-beam &lt;=10 N + 4 mm probe (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 24 V bus &lt;=25 ms (BTP-03)  |   TP6: Tracer + 1.65 kN cleat proof (BTP-06/08)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Drywall toggle anchors, software-only fold Hall sensor, single strut without damper.</text>',
        ]
    elif mid == "m02":
        header_title = "M02 Portable Clamshell ChangePod — 12 V LiFePO4 BMS, Lid Interlock & STO Schematic"
        header_sub = "4S2P LiFePO4 (15 A Fuse + 45 C BMS) + 12 V Wall OR-Diode | Dual-NC + Lid Interlock (<=50 ms) | <=10 N Arm + Upward Spring"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">12 V SELV PORTABLE SAFETY CUTOFF &amp; HARDWARE BMS DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT BYPASS BMS OR LID INTERLOCK)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 RIG + NARROW SPACERS · UNMEASURED)</text>',
            _svg_box(42, 130, 185, 88, "4S2P LiFePO4 + BMS", "15 A Fuse + 45 C NTC", "Steel Cans (0 LiPo)", fill="#ffffff", stroke="#b91c1c", badge="BATT1", badge_fill="#b91c1c"),
            _svg_box(262, 130, 175, 88, "Dual-NC E-Stop", "Recessed Shell NC", "CH1 + CH2 Series", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(472, 130, 180, 88, "Lid-Open Switch", "Locked @ 95 deg Stay", "Pos-Opening Interlock", fill="#fef3c7", stroke="#b45309", badge="LID_SW", badge_fill="#b45309"),
            _svg_box(688, 130, 170, 88, "12 V Safety Relay", "Force-Guided NO", "STO Cut <= 50 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(892, 130, 165, 88, "3-Link Track Arm", "<=10 N Sustained", "Current-Limited 12 V", fill="#ffffff", stroke="#0f4fa8", badge="DRV_ARM", badge_fill="#0f4fa8"),
            _svg_box(1086, 130, 150, 88, "Upward Spring", "Passive Mast Lift", "<= 0.60 s Retract", fill="#ecfdf5", stroke="#0d7049", badge="SPR_UP", badge_fill="#0d7049"),
            _svg_box(42, 305, 275, 92, "12 V Wall PSU + Ideal-Diode OR", "Class-II External Adapter", "Seamless Battery Failover", fill="#f0fdfa", stroke="#0f766e", badge="WALL1 (OR)", badge_fill="#0f766e"),
            _svg_box(375, 305, 390, 92, "Shielded IPX4 Battery Bay & Zero-Heater", "Exterior <= 40 C | Zero Pressurized Spray", "Tool-Free Room-Temp Damp Wipe Cartridge", fill="#ecfdf5", stroke="#0d7049", badge="THERM + IPX4", badge_fill="#0d7049"),
            _svg_box(820, 305, 415, 92, "Mechanical Lid-Stay Lock & 235 N Head Leaf", "Twin Steel Hinge Pins + Detent Stops", "557 N Centered Deck Proof / 440 mm Narrow Rig Fit", fill="#f0fdfa", stroke="#0f766e", badge="MECH SHELL", badge_fill="#0f766e"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "12 V -> 5 V DC (1 A)", "Logic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "Pod Motion MCU", "Optocoupled Arm Ctrl", "Non-Safety Supervisory", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(227, 174), (262, 174)], color="#b91c1c", label="12V", lx=232, ly=166),
            _svg_arrow([(180, 305), (180, 255), (295, 255), (295, 218)], color="#0f766e", label="OR-DIODE", lx=188, ly=248),
            _svg_arrow([(437, 174), (472, 174)], color="#b45309", label="NC", lx=445, ly=166),
            _svg_arrow([(652, 174), (688, 174)], color="#b45309", label="95deg", lx=654, ly=166),
            _svg_arrow([(858, 174), (892, 174)], color="#b91c1c", width=3.0, label="SW", lx=866, ly=164),
            _svg_arrow([(1057, 174), (1086, 174)], color="#0f766e"),
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (792, 430), (792, 262), (968, 262), (968, 218)], color="#475569", width=1.8, dashed=True, label="COMMANDS ONLY (NO BUS POWER)", lx=612, ly=424),
            _svg_tp(454, 134, "TP1"),
            _svg_tp(772, 128, "TP2"),
            _svg_tp(874, 200, "TP3"),
            _svg_tp(974, 128, "TP4"),
            _svg_tp(1160, 128, "TP5"),
            _svg_tp(560, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 + LID_SW chain (BTP-03)      |   TP4: Arm shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 12 V coil drop (BTP-03)      |   TP5: R2 S-beam &lt;=10 N steady (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 12 V + OR handover (BTP-07)|   TP6: R4 Type-K &lt;=40 C / 45 C BMS (BTP-04)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Unshielded LiPo pouches, pressurized heated spray pump, firmware-only E-stop.</text>',
        ]
    elif mid == "m08":
        header_title = "M08 100% Mechanical SemiAuto Budget Table — 0 W Grashof 4-Bar & Ratchet Safety Schematic"
        header_sub = "0 V / 0 W / 0 Motors / 0 Heaters / 0 UV | Pushrod Spring <=25 N @ 200 N Stomp | 16-T POM Ratchet | 744 mm Doorway"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#f0fdf4" stroke="#0d7049" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#065f46">100% PASSIVE MECHANICAL SAFETY DOMAIN (0 V · 0 W · ZERO ELECTRICAL OR FIRMWARE FAULT MODES)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f0fdfa" stroke="#0f766e" stroke-width="1.8"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#115e59">STRUCTURAL DOORWAY &amp; HYGIENE INTERLOCK DOMAIN (STANDING BUDGET TABLE)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 MECHANICAL TEST-POINT MAP (R2-R6 620 MM BRIDGE RIG · UNMEASURED)</text>',
            _svg_box(42, 132, 225, 90, "Foot Pedal Input", "40-95 deg Swing", "Floor Travel Hard Stop", fill="#ffffff", stroke="#0f4fa8", badge="PED4B", badge_fill="#0f4fa8"),
            _svg_box(336, 132, 255, 90, "Pushrod Spring Limiter", "In-Line Compliant Cart.", "<= 25 N @ 200 N Stomp", fill="#fef3c7", stroke="#b45309", badge="SPR25 (FORCE CAP)", badge_fill="#b45309"),
            _svg_box(662, 132, 245, 90, "Shrouded Grashof 4-Bar", "Trans. Angle >= 40 deg", "0-18 deg Soft Bolster", fill="#ffffff", stroke="#0d7049", badge="LINK4", badge_fill="#0d7049"),
            _svg_box(978, 132, 255, 90, "Passive Flat Return", "Gravity + Return Spring", "<= 0.65 s Gentle Settle", fill="#ecfdf5", stroke="#0d7049", badge="FAIL-FLAT", badge_fill="#0d7049"),
            _svg_box(42, 305, 225, 90, "Manual Side Crank", "120 deg Index Stroke", "Zero Motor Runaway", fill="#ffffff", stroke="#0f4fa8", badge="CRNK1", badge_fill="#0f4fa8"),
            _svg_box(336, 305, 255, 90, "16-Tooth POM Ratchet", "CNC Acetal + Spring Pawl", "6.6 N·m Proof / 0 Backfeed", fill="#fee2e2", stroke="#b91c1c", badge="RAT16 (ONE-WAY)", badge_fill="#b91c1c"),
            _svg_box(662, 305, 245, 90, "One-Way Conveyor", "390 mm Wipe-Clean Belt", "0 mm Creep @ 2.6 N·m", fill="#ffffff", stroke="#0f766e", badge="CONV-BELT", badge_fill="#0f766e"),
            _svg_box(978, 305, 255, 90, "Sealed Chute + Wipe", "Steel Cam Odor Lock", "Quick-Swap Web Roll", fill="#ecfdf5", stroke="#0d7049", badge="CAM1 + WIPE", badge_fill="#0d7049"),
            _svg_box(42, 512, 258, 94, "Steel Chute Cam Bolt", "Locks Odor Flap Closed", "When Waste Bin Removed", fill="#fee2e2", stroke="#b91c1c", badge="CAM1", badge_fill="#b91c1c"),
            _svg_box(336, 512, 255, 94, "Baltic Birch 744 mm Frame", "557 N Proof / >=100 N Bump", "Fits 760 mm Doorways", fill="#ffffff", stroke="#0f766e", badge="DECK8", badge_fill="#0f766e"),
            _svg_arrow([(267, 177), (336, 177)], color="#0f766e", label="PEDAL", lx=278, ly=169),
            _svg_arrow([(591, 177), (662, 177)], color="#b45309", label="<=25 N", lx=604, ly=169),
            _svg_arrow([(907, 177), (978, 177)], color="#0f766e", label="RELEASE", lx=916, ly=169),
            _svg_arrow([(267, 350), (336, 350)], color="#0f766e", label="CRANK", lx=278, ly=342),
            _svg_arrow([(591, 350), (662, 350)], color="#b91c1c", label="1-WAY", lx=606, ly=342),
            _svg_arrow([(907, 350), (978, 350)], color="#0f766e", label="ADVANCE", lx=914, ly=342),
            _svg_tp(150, 128, "TP1"),
            _svg_tp(464, 510, "TP2"),
            _svg_tp(1105, 128, "TP3"),
            _svg_tp(464, 302, "TP4"),
            _svg_tp(784, 128, "TP5"),
            _svg_tp(170, 510, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: 0 W / 0 V BOM + release (BTP-03)    |   TP4: 16-T ratchet 6.6 N·m / 5k cyc (BTP-07)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: R5 557 N proof + 744 mm fit (BTP-08)|   TP5: R2 &lt;=25 N @ 200 N stomp (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: R3 &lt;=0.65 s flat settle (BTP-02)    |   TP6: 2.6 N·m back-torque + cam (BTP-06)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Rigid pedal rod (no spring cap), friction-only belt (no ratchet), &lt;40 deg toggle linkage.</text>',
        ]
    elif mid == "m06":
        header_title = "M06 Portable Carry-On TravelSuitcase — <100 Wh LiFePO4 STO & Outrigger Interlock Schematic"
        header_sub = "FAA <100 Wh 4S LiFePO4 (10 A + 45 C BMS) | Dual-NC + Lid/Outrigger Interlock (<=50 ms) | Splayed Legs >=100 N Bump"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">FAA &lt;100 Wh SELV SAFETY CUTOFF &amp; OUTRIGGER INTERLOCK DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE STAY/OUTRIGGER SWITCH)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 RIG + 342 MM NARROW SPACERS · UNMEASURED)</text>',
            _svg_box(42, 130, 185, 88, "<100 Wh LiFePO4", "10 A Fuse + 45 C BMS", "FAA Carry-On Steel Cans", fill="#ffffff", stroke="#b91c1c", badge="BATT_F", badge_fill="#b91c1c"),
            _svg_box(262, 130, 170, 88, "Dual-NC E-Stop", "Recessed Rim NC", "CH1 + CH2 Series", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(468, 130, 188, 88, "Stay/Outrigger Sw", "Lid + Leg Pin Interlock", "Open Until Locked", fill="#fef3c7", stroke="#b45309", badge="STAY_SW", badge_fill="#b45309"),
            _svg_box(690, 130, 170, 88, "12 V Safety Relay", "Force-Guided NO", "STO Cut <= 50 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(894, 130, 162, 88, "Corner 2-Link Arm", "<=10 N Sustained", "Current-Limited 12 V", fill="#ffffff", stroke="#0f4fa8", badge="DRV_T", badge_fill="#0f4fa8"),
            _svg_box(1086, 130, 150, 88, "Upward Spring", "Passive Mast Lift", "<= 0.60 s Retract", fill="#ecfdf5", stroke="#0d7049", badge="SPR_UP", badge_fill="#0d7049"),
            _svg_box(42, 305, 385, 92, "14-deg Splayed Legs & 255 mm Outriggers", "Steel Clevis Detent Pins (210 N Proof Shear)", ">= 100 N 4-Direction Bump (< 3 deg) | 12.4 kg IATA", fill="#ecfdf5", stroke="#0d7049", badge="OUTRG4 (STABILITY)", badge_fill="#0d7049"),
            _svg_box(482, 305, 345, 92, "Zero-Heater & Shielded Battery Bay", "Exterior <= 40 C | Zero Pressurized Spray", "Room-Temp Quick-Detach Wipe Cartridge", fill="#f0fdfa", stroke="#0f766e", badge="THERM + IPX4", badge_fill="#0f766e"),
            _svg_box(882, 305, 353, 92, "Dual Bed-Wing Detents & Brush Seals", "2.5x Proof Load Rated Fold-Out Wings", "Wing-Slot Brush Seals Isolate Lower Shell", fill="#f0fdfa", stroke="#0f766e", badge="WING SEAL", badge_fill="#0f766e"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "12 V -> 5 V DC (1 A)", "Logic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "Travel Arm MCU", "Optocoupled Arm Ctrl", "Non-Safety Supervisory", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(227, 174), (262, 174)], color="#b91c1c", label="12V", lx=232, ly=166),
            _svg_arrow([(432, 174), (468, 174)], color="#b45309", label="NC", lx=441, ly=166),
            _svg_arrow([(656, 174), (690, 174)], color="#b45309", label="LOCK", lx=658, ly=166),
            _svg_arrow([(860, 174), (894, 174)], color="#b91c1c", width=3.0, label="SW", lx=868, ly=164),
            _svg_arrow([(1056, 174), (1086, 174)], color="#0f766e"),
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (854, 430), (854, 262), (968, 262), (968, 218)], color="#475569", width=1.8, dashed=True, label="COMMANDS ONLY (NO BUS POWER)", lx=620, ly=424),
            _svg_tp(450, 134, "TP1"),
            _svg_tp(235, 302, "TP2"),
            _svg_tp(876, 200, "TP3"),
            _svg_tp(974, 128, "TP4"),
            _svg_tp(1160, 128, "TP5"),
            _svg_tp(655, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 + STAY_SW chain (BTP-03)     |   TP4: Arm shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: Outrigger 100 N bump + IATA (BTP-08)|   TP5: R2 S-beam &lt;=10 N steady (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 12 V + BMS short (BTP-07)  |   TP6: R4 Type-K &lt;=40 C / 45 C BMS (BTP-04)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Narrow vertical legs (no outriggers), &gt;100 Wh LiPo pouches, firmware-only stay check.</text>',
        ]
    elif mid == "m13":
        # M13 Counterbalanced 2-DOF Orbital C-Arm
        header_title = "M13 Counterbalanced 2-DOF Orbital C-Arm — 24 V STO & Passive Gravity-Detent Schematic"
        header_sub = "120 V GFCI -> 24 V STO (<=25 ms) | Backdrivable HTD Belt + Negative-Torque Counterweight | 12 N Breakaway | 741 mm Doorway"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF &amp; GRAVITY COUNTERBALANCE DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE STO OR COUNTERWEIGHT)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 RIG PROBES · TIER B HONEST OH MASS · UNMEASURED)</text>',
            _svg_box(42, 130, 175, 88, "120 V AC GFCI", "5 A Fuse + Class-II PSU", "24 V DC 10 A Supply", fill="#ffffff", stroke="#b91c1c", badge="GFCI1", badge_fill="#b91c1c"),
            _svg_box(258, 130, 185, 88, "Mushroom E-Stop", "2x Pos-Opening NC", "CH1 + CH2 Redundant", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(492, 130, 200, 88, "Safety Relay (STO)", "2x Force-Guided NO", "24 V Bus Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(748, 130, 215, 88, "Rear Pedestal Drives", "Backdrivable HTD Belt", "NEMA-23 Orbital + Radial", fill="#ffffff", stroke="#0f4fa8", badge="DRV_OB", badge_fill="#0f4fa8"),
            _svg_box(1015, 130, 220, 88, "12 N Breakaway Head", "N52 Collar + Outward Spr", "Quick-Release Wipe Head", fill="#ecfdf5", stroke="#0d7049", badge="MAG12", badge_fill="#0d7049"),
            _svg_box(258, 305, 290, 92, "Steel Rear Counterweight", "Strictly Negative Torque (< -0.25 N·m)", "Freewheels Rearward on Power Loss", fill="#fef3c7", stroke="#b45309", badge="CW_DET (PASSIVE)", badge_fill="#b45309"),
            _svg_box(608, 305, 270, 92, "Shore-30A Rear Detent Cap", "Stops Passive Return Swing", "Trunnion Margin >= 10 deg", fill="#ecfdf5", stroke="#0d7049", badge="PARK BUMPER", badge_fill="#0d7049"),
            _svg_box(938, 305, 297, 92, "ASTM-F2057 Wall Brackets", "2x Rear Stud Tethers + Tilt Wheels", "741 mm Doorway / 0 Heaters / 0 UV", fill="#f0fdfa", stroke="#0f766e", badge="ANTIP2 (741 MM)", badge_fill="#0f766e"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "24 V -> 5 V DC (2 A)", "Galvanic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "2-DOF Orbital MCU", "Optocoupled Step/Dir", "Non-Safety Supervisory", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(217, 174), (258, 174)], color="#b91c1c", label="24V", lx=224, ly=166),
            _svg_arrow([(443, 162), (492, 162)], color="#b45309", label="CH1", lx=455, ly=154),
            _svg_arrow([(443, 188), (492, 188)], color="#b45309", label="CH2", lx=455, ly=204),
            _svg_arrow([(692, 174), (748, 174)], color="#b91c1c", width=3.2, label="SW 24V", lx=698, ly=164),
            _svg_arrow([(963, 174), (1015, 174)], color="#0f766e", label="RADIAL", lx=968, ly=165),
            _svg_arrow([(855, 218), (855, 262), (403, 262), (403, 305)], color="#b45309", width=2.4, label="HTD FREEWHEEL ON POWER CUT", lx=495, ly=255),
            _svg_arrow([(548, 351), (608, 351)], color="#0f766e", label="GRAV", lx=560, ly=343),
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True, label="LOGIC TAP", lx=136, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (910, 430), (910, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR ONLY (NO BUS POWER)", lx=620, ly=424),
            _svg_tp(468, 134, "TP1"),
            _svg_tp(592, 128, "TP2"),
            _svg_tp(720, 198, "TP3"),
            _svg_tp(855, 128, "TP4"),
            _svg_tp(1125, 128, "TP5"),
            _svg_tp(742, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 CH1/CH2 NC loop (BTP-03)     |   TP4: Orbital shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 relay coil drop (BTP-03)     |   TP5: R2 S-beam 12 N breakaway (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 24 V bus &lt;=25 ms (BTP-03)  |   TP6: Trunnion drag + 0 heaters (BTP-04/07)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Self-locking worm drive (blocks gravity return), removing counterweight, software E-stop.</text>',
        ]
    elif mid == "m01":
        header_title = "M01 Full Normalized 3-DOF Gantry — 24 V STO, Upward Spring Z-Mast & Passive Thermal Schematic"
        header_sub = "120 V GFCI -> 24 V STO (<=25 ms) | Base CoreXY + 72 N Upward Z Spring | 12 N Breakaway | 40 C Fuse / 38 C TMV | 643 mm Doorway"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF &amp; PASSIVE THERMAL DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE STO OR THERMAL FUSE)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 RIG PROBES · TIER B HONEST OH MASS · UNMEASURED)</text>',
            _svg_box(42, 130, 175, 88, "120 V AC GFCI", "5 A Fuse + Class-II PSU", "24 V DC 10 A Supply", fill="#ffffff", stroke="#b91c1c", badge="GFCI1", badge_fill="#b91c1c"),
            _svg_box(258, 130, 185, 88, "Mushroom E-Stop", "2x Pos-Opening NC", "CH1 + CH2 Redundant", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(492, 130, 200, 88, "Safety Relay (STO)", "2x Force-Guided NO", "24 V Bus Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(748, 130, 215, 88, "Base CoreXY + Z", "2x Lower-Cab NEMA-23", "Backdrivable Z-Plunge", fill="#ffffff", stroke="#0f4fa8", badge="DRV_XY", badge_fill="#0f4fa8"),
            _svg_box(1015, 130, 220, 88, "12 N Breakaway + Spr", "72 N Upward Z Retract", "4-Pleat Bellows Shroud", fill="#ecfdf5", stroke="#0d7049", badge="MAG12 + SPR", badge_fill="#0d7049"),
            _svg_box(258, 305, 225, 92, "Gravity Warm Tank", "<= 15 kPa Static Head", "Zero High-Press Pump", fill="#f0fdfa", stroke="#0f766e", badge="GRAV-TANK", badge_fill="#0f766e"),
            _svg_box(540, 305, 215, 92, "40 C Bimetallic Fuse", "Series Heater Cutoff", "Opens on Shorted FET", fill="#fee2e2", stroke="#b91c1c", badge="THRM1", badge_fill="#b91c1c"),
            _svg_box(815, 305, 205, 92, "38 C Wax TMV + Mist", "<= 38 C / <= 15 kPa", "Zero UV-C Emitters", fill="#f0fdfa", stroke="#0f766e", badge="TMV1", badge_fill="#0f766e"),
            _svg_box(1055, 305, 180, 92, "Anti-Tip + Wheels", "2x ASTM-F2057 Stud", "643 mm Doorway Roll", fill="#ecfdf5", stroke="#0d7049", badge="ANTIP2", badge_fill="#0d7049"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "24 V -> 5 V DC (2 A)", "Galvanic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "3-DOF Gantry MCU", "Optocoupled Step/Dir", "Non-Safety Supervisory", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(217, 174), (258, 174)], color="#b91c1c", label="24V", lx=224, ly=166),
            _svg_arrow([(443, 162), (492, 162)], color="#b45309", label="CH1", lx=455, ly=154),
            _svg_arrow([(443, 188), (492, 188)], color="#b45309", label="CH2", lx=455, ly=204),
            _svg_arrow([(692, 174), (748, 174)], color="#b91c1c", width=3.2, label="SW 24V", lx=698, ly=164),
            _svg_arrow([(963, 174), (1015, 174)], color="#0f766e", label="UP SPR", lx=968, ly=165),
            _svg_arrow([(592, 218), (592, 305)], color="#b91c1c", label="24V HTR (3A)", lx=600, ly=265),
            _svg_arrow([(483, 351), (540, 351)], color="#0f766e", label="GRAV", lx=494, ly=343),
            _svg_arrow([(755, 351), (815, 351)], color="#0f766e", label="<=40C", lx=764, ly=343),
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True, label="LOGIC TAP", lx=136, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (1037, 430), (1037, 262), (855, 262), (855, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR ONLY (NO BUS POWER)", lx=620, ly=424),
            _svg_tp(468, 128, "TP1"),
            _svg_tp(592, 128, "TP2"),
            _svg_tp(720, 198, "TP3"),
            _svg_tp(855, 128, "TP4"),
            _svg_tp(1125, 128, "TP5"),
            _svg_tp(915, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 CH1/CH2 NC loop (BTP-03)     |   TP4: CoreXY/Z shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 relay coil drop (BTP-03)     |   TP5: R2 S-beam 12 N + probe (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 24 V bus &lt;=25 ms (BTP-03)  |   TP6: R4 &lt;=38 C / &lt;=15 kPa mist (BTP-04)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Self-locking TR8x2 Z screw, PID-only heater without 40 C fuse, software-only E-stop.</text>',
        ]
    elif mid == "m03":
        # M03 RoboNanny Dual 5-DOF Bench Changer
        header_title = "M03 RoboNanny Dual 5-DOF Bench — 24 V STO, Dual 12 N Breakaway & Upward Z-Column Schematic"
        header_sub = "120 V GFCI -> 24 V STO (<=25 ms) | 2x TR8x8 Upward Spring Columns | Dual 12 N Quick-Change Wrists | Medium Washdown | 683 mm"
        body = [
            '<rect x="24" y="88" width="1232" height="365" rx="10" fill="#fff7f7" stroke="#dc2626" stroke-width="2" stroke-dasharray="8,5"/>',
            '<text x="40" y="110" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12" font-weight="700" fill="#991b1b">HARDWARE SAFETY CUTOFF &amp; DUAL 5-DOF PASSIVE FAIL-SAFE DOMAIN (ZERO FIRMWARE IN SAFETY LOOP)</text>',
            '<rect x="24" y="470" width="585" height="160" rx="10" fill="#f1f5f9" stroke="#64748b" stroke-width="1.8" stroke-dasharray="6,4"/>',
            '<text x="40" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#334155">NON-SAFETY LOGIC DOMAIN (ISOLATED 5 V — CANNOT OVERRIDE STO OR BREAKAWAY WRISTS)</text>',
            '<rect x="628" y="470" width="628" height="160" rx="10" fill="#f5f3ff" stroke="#7c3aed" stroke-width="1.8"/>',
            '<text x="644" y="492" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" font-weight="700" fill="#5b21b6">BTP-01..08 TEST-POINT MAP (R2-R5 RIG PROBES · TIER B HONEST OH MASS · UNMEASURED)</text>',
            _svg_box(42, 130, 175, 88, "120 V AC GFCI", "5 A Fuse + Class-II PSU", "24 V DC 10 A Supply", fill="#ffffff", stroke="#b91c1c", badge="GFCI1", badge_fill="#b91c1c"),
            _svg_box(258, 130, 185, 88, "Mushroom E-Stop", "2x Pos-Opening NC", "CH1 + CH2 Redundant", fill="#fef3c7", stroke="#b45309", badge="ESTOP1", badge_fill="#b45309"),
            _svg_box(492, 130, 200, 88, "Safety Relay (STO)", "2x Force-Guided NO", "24 V Bus Cut <= 25 ms", fill="#fee2e2", stroke="#b91c1c", badge="KSAFE1", badge_fill="#b91c1c"),
            _svg_box(748, 130, 215, 88, "Dual 5-DOF Drives", "Front + Rear TR8x8 Z", "Foot-Corner SCARA Mount", fill="#ffffff", stroke="#0f4fa8", badge="DRV_2A", badge_fill="#0f4fa8"),
            _svg_box(1015, 130, 220, 88, "2x 12 N Tool Wrists", "N52 Quick-Change Dock", "Decouple <= 12 N / Arm", fill="#ecfdf5", stroke="#0d7049", badge="MAG_2W", badge_fill="#0d7049"),
            _svg_box(258, 305, 280, 92, "Twin Upward Z Springs", "2x 26 N (+19.3 N Net Lift)", "Passive Retract <= 0.65 s", fill="#fef3c7", stroke="#b45309", badge="SPR_Z2 (PASSIVE)", badge_fill="#b45309"),
            _svg_box(596, 305, 290, 92, "Medium Washdown Upgrade", "CNC Drip Tray + 4 Splash Collars", "0 Heaters / 0 Spray / 0 UV", fill="#f0fdfa", stroke="#0f766e", badge="WASH_M (MED)", badge_fill="#0f766e"),
            _svg_box(942, 305, 293, 92, "ASTM-F2057 Wall Brackets", "2x Rear Stud Tethers + Tilt Wheels", "683 mm Doorway / >=45 mm Arm Sep", fill="#ecfdf5", stroke="#0d7049", badge="ANTIP2 (683 MM)", badge_fill="#0d7049"),
            _svg_box(42, 512, 215, 94, "5 V Isolated Buck", "24 V -> 5 V DC (2 A)", "Galvanic Isolation", fill="#ffffff", stroke="#64748b", badge="BUCK5V", badge_fill="#475569"),
            _svg_box(315, 512, 268, 94, "Dual-Arm IK MCU", "Optocoupled Step/Dir", "Analytic 5-DOF Non-Safety", fill="#ffffff", stroke="#64748b", badge="MCU1 (NON-SAFETY)", badge_fill="#475569"),
            _svg_arrow([(217, 174), (258, 174)], color="#b91c1c", label="24V", lx=224, ly=166),
            _svg_arrow([(443, 162), (492, 162)], color="#b45309", label="CH1", lx=455, ly=154),
            _svg_arrow([(443, 188), (492, 188)], color="#b45309", label="CH2", lx=455, ly=204),
            _svg_arrow([(692, 174), (748, 174)], color="#b91c1c", width=3.2, label="SW 24V", lx=698, ly=164),
            _svg_arrow([(963, 174), (1015, 174)], color="#0f766e", label="2x WRIST", lx=964, ly=165),
            _svg_arrow([(855, 218), (855, 262), (398, 262), (398, 305)], color="#b45309", width=2.4, label="TR8x8 PASSIVE UPWARD LIFT ON POWER CUT", lx=465, ly=255),
            _svg_arrow([(130, 218), (130, 512)], color="#475569", width=1.8, dashed=True, label="LOGIC TAP", lx=136, ly=428),
            _svg_arrow([(257, 559), (315, 559)], color="#475569", width=1.8, dashed=True),
            _svg_arrow([(583, 559), (602, 559), (602, 430), (910, 430), (910, 218)], color="#475569", width=1.8, dashed=True, label="STEP/DIR ONLY (NO BUS POWER)", lx=620, ly=424),
            _svg_tp(468, 128, "TP1"),
            _svg_tp(592, 128, "TP2"),
            _svg_tp(720, 198, "TP3"),
            _svg_tp(855, 128, "TP4"),
            _svg_tp(1125, 128, "TP5"),
            _svg_tp(740, 302, "TP6"),
            '<text x="644" y="518" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP1: ESTOP1 CH1/CH2 NC loop (BTP-03)     |   TP4: Twin Z-col shunt + R3 gate (BTP-02/03)</text>',
            '<text x="644" y="542" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP2: KSAFE1 relay coil drop (BTP-03)     |   TP5: R2 S-beam 2x 12 N wrists (BTP-01)</text>',
            '<text x="644" y="566" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" fill="#1e1b4b">TP3: Switched 24 V bus &lt;=25 ms (BTP-03)  |   TP6: Dock repeat + 0 heaters (BTP-04/07)</text>',
            '<text x="644" y="600" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="11.5" font-weight="700" fill="#991b1b">Rejected: Self-locking TR8x2 columns, rigid non-breakaway wrists, unshielded arm joint seams.</text>',
        ]
    else:
        raise SchemaValidationError(f"Unsupported safety schematic machine_id: {mid!r}")

    svg_lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1280 720" width="1280" height="720" role="img" aria-labelledby="title desc">',
        f'  <title id="title">{_svg_esc(header_title)}</title>',
        f'  <desc id="desc">{_svg_esc(header_sub)} — Simulation-only hobby engineering schematic; physical hardware unmeasured.</desc>',
        '  <defs>',
        '    <marker id="arr-red" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#b91c1c"/></marker>',
        '    <marker id="arr-amber" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#b45309"/></marker>',
        '    <marker id="arr-teal" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#0f766e"/></marker>',
        '    <marker id="arr-slate" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M 0 1 L 10 5 L 0 9 z" fill="#475569"/></marker>',
        '  </defs>',
        '  <rect x="0" y="0" width="1280" height="720" fill="#fbfaf6"/>',
        '  <rect x="0" y="0" width="1280" height="72" fill="#0f172a"/>',
        f'  <text x="24" y="30" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="18" font-weight="700" fill="#f8fafc">{_svg_esc(header_title)}</text>',
        f'  <text x="24" y="54" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11.5" fill="#94a3b8">{_svg_esc(header_sub)}</text>',
        '  <rect x="985" y="18" width="271" height="36" rx="6" fill="#78350f" stroke="#f59e0b" stroke-width="1.5"/>',
        '  <text x="1120.5" y="34" text-anchor="middle" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="10.5" font-weight="700" fill="#fef3c7">SIMULATION ONLY · UNMEASURED</text>',
        '  <text x="1120.5" y="48" text-anchor="middle" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="9.5" fill="#fde68a">manufacturing_release: false</text>',
        *[f"  {item}" for item in body],
        '  <rect x="24" y="648" width="1232" height="54" rx="8" fill="#0f172a"/>',
        f'  <text x="40" y="670" font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="11" font-weight="700" fill="#e2e8f0">SCHEMATIC REF: machines/{_svg_esc(code.lower())}/safety-wiring.json  |  SCHEMA: {SAFETY_WIRING_SCHEMA}  |  BTP RIG: configs/btp_test_rig.json</text>',
        '  <text x="40" y="690" font-family="system-ui,-apple-system,Segoe UI,sans-serif" font-size="10.5" fill="#94a3b8">Personal hobby &amp; learning AI-assisted engineering study — physical_operation_authorized: false | human_review_required: true | hardware_status: unmeasured</text>',
        '</svg>',
    ]
    svg_text = "\n".join(svg_lines) + "\n"
    ET.fromstring(svg_text)  # Strict XML well-formedness gate (stdlib)
    validate_no_host_paths(svg_text, source=f"web/schematics/{mid}_safety_schematic.svg")
    _check_no_currency(svg_text, f"web/schematics/{mid}_safety_schematic.svg")
    return svg_text


def render_safety_wiring_and_test_rig_markdown(
    netlists: dict[str, dict[str, Any]],
    rig_summary: dict[str, Any],
) -> str:
    """Deterministically render ``docs/SAFETY_WIRING_AND_TEST_RIG.md``."""
    cad = rig_summary["rig_cad_summary"]
    sim = rig_summary["mujoco_virtual_rehearsals"]

    lines = [
        "# Hardware-First Safety Wiring Schematics & Parametric `BTP-01`–`BTP-08` Bench-Test Qualification Rig",
        "",
        "> **Hobby / Learning AI-Assisted Engineering Study — NOT For Manufacturing Release or Live Operation**  ",
        "> `simulation_only: true` | `physical_operation_authorized: false` | `manufacturing_release: false` | `human_review_required: true` | `ordinary_task_benchmarks_accepted_as_proof: false`  ",
        "> **Provenance:** Agent-run analytical safety netlists, deterministic vector schematics, CadQuery B-Rep test-fixture CAD, and MuJoCo 4.1.0 virtual rehearsals pending owner review. Every electrical cutoff, relief valve, fastener joint, and `BTP-01`–`BTP-08` qualification test remains **strictly `unmeasured`** (`bench_measurements: []`). MuJoCo rehearsals carry `simulation_rehearsal_only: true` and never substitute for physical instrumentation.",
        "",
        "## 1. Zero-Software Hardware Safety Architectures (`10/10`: `M11`, `M12`, `M14`, `M05`, `M02`, `M08`, `M06`, `M13`, `M01`, `M03`)",
        "",
        "Across all 7 Tier A Home Champions plus all 3 Tier B residential architectures (`10/10` residential bench-prototype machines), every safety-critical cutoff path enforces `bypassable_by_firmware: false` so an MCU crash, stuck-HIGH GPIO, or shorted FET cannot defeat physical power removal or force/pressure caps.",
        "",
        "| Machine | Architecture Class | Primary Safety Cutoff | Secondary Passive Fail-Safe | Machine-Readable Netlist | Vector Schematic |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    summary_rows = [
        ("m11", "Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + `40 °C` bimetallic thermal fuse", "`0.000 kg` OH mass, `<= 10 N` N52 breakaway, `SFU1204` downward gravity+spring retract (`<= 0.50 s`)"),
        ("m12", "Dual-channel `2× NC` E-stop + force-guided `12 V` STO (`<= 25 ms`) + `4.5 kPa` brass relief (`Ø16 mm` vent)", "`0.570 kg` OH mass, `73 g` `8 N` breakaway head + `18 N` upward return spring + `~0.10 s` bladder vent"),
        ("m14", "`0 V` / `0 W` zero-electronics guarantee + `SS302` `1.8 mm` torsion spring cap (`<= 8.5 N` nom / `<= 12 N` WC)", "Passive open spring return (`<= 0.40 s`), `14`-tooth one-way POM ratchet, steel odor-flap cam lock"),
        ("m05", "Dual-NC E-stop + positive-opening `90°` table interlock + `24 V` STO (`<= 25 ms`)", "Dual counterbalance gas struts (`<= 25 N` 1-strut), upward SCARA retract (`<= 0.60 s`), `16-in OC` French cleats"),
        ("m02", "`12 V` `4S2P` LiFePO4 (`15 A` + `45 °C` BMS) + dual-NC E-stop + `95°` lid-stay interlock (`<= 50 ms`)", "Current-limited `<= 10 N` track arm, upward mast spring (`<= 0.60 s`), ideal-diode wall failover"),
        ("m08", "`0 V` / `0 W` zero-electronics guarantee + in-line pushrod spring limiter (`<= 25 N` @ `200 N` stomp)", "Shrouded Grashof 4-bar (`>= 40°`), passive flat bolster return, `16`-tooth one-way POM ratchet"),
        ("m06", "FAA `<100 Wh` LiFePO4 (`10 A` + `45 °C` BMS) + dual-NC + lid-stay & outrigger detent interlock (`<= 50 ms`)", "`14°` splayed legs + `255 mm` outriggers (`>= 100 N` bump), `<= 10 N` arm + upward spring retract"),
        ("m13", "Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + backdrivable HTD belt", "Negative-torque rear counterweight detent swing (`<= 0.75 s`), `12 N` radial breakaway, `741 mm` doorway"),
        ("m01", "Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + `40 °C` bimetallic thermal fuse", "Base CoreXY motors, `72 N` upward Z-mast spring (`<= 0.60 s`), `12 N` breakaway + bellows, `643 mm` doorway"),
        ("m03", "Dual-channel `2× NC` E-stop + force-guided `24 V` STO (`<= 25 ms`) + backdrivable `TR8x8` Z-columns", "Twin `26 N` upward springs (`<= 0.65 s`), dual `12 N` magnetic tool wrists, drip tray + 4 collars, `683 mm` doorway"),
    ]
    for mid, cut, sec in summary_rows:
        nl = netlists[mid]
        lines.append(
            f"| **`{nl['code']}`** | `{nl['architecture_class']}` | {cut} | {sec} | `machines/{mid}/safety-wiring.json` | [`{mid}_safety_schematic.svg`](../web/schematics/{mid}_safety_schematic.svg) |"
        )

    for mid in SAFETY_SCHEMATIC_MACHINES:
        nl = netlists[mid]
        lines.extend(
            [
                "",
                f"### 1.{SAFETY_SCHEMATIC_MACHINES.index(mid) + 1} `{nl['code']}` — {nl['display_name']}",
                "",
                f"![{nl['code']} Hardware-First Safety Schematic](../web/schematics/{mid}_safety_schematic.svg)",
                "",
                "| Fault ID | Single-Point Fault Scenario | Hardware Mitigation (Zero Firmware) | Safe State | BTP Check | Status |",
                "| --- | --- | --- | --- | --- | --- |",
            ]
        )
        for row in nl["single_fault_fmea"]:
            lines.append(
                f"| `{row['fault_id']}` | {row['fault_mode']} | {row['hardware_mitigation']} | {row['safe_state']} | `{row['verification_btp']}` | `{row['hardware_status']}` |"
            )

    lines.extend(
        [
            "",
            "## 2. Parametric Open-Source `BTP-01`–`BTP-08` Bench-Test Qualification Rig (`R1`–`R6`)",
            "",
            f"Built from [`configs/btp_test_rig.json`](../configs/btp_test_rig.json) via `scripts/build_btp_test_rig.py`: **`{cad['part_count']}` B-Rep solids**, **`{cad['portable_rig_mass_kg']:.3f} kg`** portable rig mass (`{cad['total_kit_mass_with_deadweights_kg']:.3f} kg` with `12.5 kg` inert calibration datum and `557 N` cast-iron proof weights), **`{cad['connectivity_components']}` connected component**, **`{cad['interference_count']}` interferences**, **`{cad['floor_clip_count']}` floor clips**, **`{cad['dxf_plate_count']}` multi-layer R2010 DXFs**, and **`{cad['printable_stl_count']}` PrusaSlicer-verified STLs**.",
            "",
            "### 2.1 Multi-Machine Deck Fit Verification (`620 mm` Inner Y Span, `330–680 mm` Clamp Range)",
            "",
            "| Machine | Mount Mode | Pad Width (mm) | Structural Deck Width (mm) | Target Zone X (mm) | Bridge Y Clearance (mm) | X-Rail Margin (mm) | Z Clearance (mm) | Fit Status |",
            "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |",
        ]
    )
    for mid in SAFETY_SCHEMATIC_MACHINES:
        df = cad["deck_fit_verification"][mid]
        mmode = str(df.get("mount_mode", "overhead_bridge"))
        lines.append(
            f"| **`{mid.upper()}`** | `{mmode}` | `{df['pad_width_mm']:.1f}` | `{df['structural_deck_width_mm']:.1f}` | `{df['target_zone_x_mm']:.1f}` | `+{df['bridge_y_clearance_mm']:.1f}` | `+{df['rail_x_travel_margin_mm']:.1f}` | `+{df['bridge_z_clearance_mm']:.1f}` | `{'PASS' if df['fit_pass'] else 'FAIL'}` |"
        )
    lines.extend(
        [
            "",
            "> **Mount Mode Note:** `overhead_bridge` (`8` machines) clamps the `460 mm`-clear overhead 2020/3030 bridge across the changing deck and measures `Z Clearance` beneath the bridge cross-rails. On `M01` (overhead gantry Z-mast) and `M03` (dual 5-DOF SCARA arms sweeping across `X = 270..300 mm`), `bed_level_inverted_anvil` clamps Module A inverted directly onto the `860 mm` deck sills (`160 mm` stack height to `Z = 1020 mm`) without overhead posts or cross-rails, measuring `Z Clearance` to the parked toolhead underside (`+260.3 mm` on `M01`, `+144.0 mm` on `M03`).",
        ]
    )

    lines.extend(
        [
            "",
            "### 2.2 Six Functional Rig Modules (`R1`–`R6`)",
            "",
            "| Module | Title | Maps to BTP | Solids | Est. Mass (kg) | Scope |",
            "| --- | --- | --- | ---: | ---: | --- |",
        ]
    )
    for sa in cad["subassemblies"]:
        btp_str = ", ".join(sa["maps_to_btp"])
        lines.append(
            f"| `{sa['group_id']}` | {sa['title']} | `{btp_str}` | `{sa['part_count']}` | `{sa['est_mass_kg']:.3f}` | {sa['notes']} |"
        )

    lines.extend(
        [
            "",
            f"### 2.3 Multi-Layer R2010 CNC/Laser DXF Schedule (`{cad['dxf_plate_count']}` Plates)",
            "",
            "| DXF File | Module | Material | Thickness (mm) | Cutouts / Holes | Description |",
            "| --- | --- | --- | ---: | --- | --- |",
        ]
    )
    for dxf in cad["dxf_plate_catalog"]:
        lines.append(
            f"| `{dxf['dxf_name']}.dxf` | `{dxf['group_id']}` | `{dxf['material']}` | `{dxf['thickness_mm']:.1f}` | `{dxf['cutout_count']} / {dxf['hole_count']}` | {dxf['description']} |"
        )

    lines.extend(
        [
            "",
            "## 3. Non-Mutating MuJoCo 4.1.0 Virtual Bench-Rig Rehearsals (`simulation_rehearsal_only: true`)",
            "",
            f"Executed via [`src/diaper_machines/sim/bench_rig_sim.py`](../src/diaper_machines/sim/bench_rig_sim.py) (`{sim['passed_checks']}/{sim['total_checks']}` digital rehearsal checks PASS; canonical `model.xml` files verified byte-identical before and after). **All physical hardware measurements remain `unmeasured` (`bench_measurements: []`).**",
            "",
            "| Machine | `BTP-01` Anvil Rehearsal (Sim) | `BTP-02` Retract Rehearsal (Sim) | `BTP-07/08` `557 N` Proof Load (Sim) | Hardware Status |",
            "| --- | --- | --- | --- | --- |",
        ]
    )
    for mid in SAFETY_SCHEMATIC_MACHINES:
        mrec = sim["machines"][mid]
        r1 = mrec["rehearsals"]["btp_01_pinch_breakaway"]
        r2 = mrec["rehearsals"]["btp_02_power_loss_retract"]
        r3 = mrec["rehearsals"]["btp_07_08_proof_load_557n"]
        if r1["has_magnetic_breakaway"]:
            btp1_txt = (
                f"Breakaway tripped={r1['sim_breakaway_tripped']} "
                f"(peak `{r1['sim_peak_anvil_contact_n']:.2f} N`, post-trip `{r1['sim_post_trip_residual_n']:.2f} N`)"
            )
        elif mid in ("m08", "m14"):
            btp1_txt = (
                f"Passive spring-limited transient peak `{r1['sim_peak_anvil_contact_n']:.2f} N` "
                f"(`<= 65 N` sim ceiling)"
            )
        else:
            btp1_txt = (
                f"Motorized force-capped transient peak `{r1['sim_peak_anvil_contact_n']:.2f} N` "
                f"(`<= 65 N` sim ceiling)"
            )
        btp2_txt = f"`t90 = {r2['sim_90pct_retract_time_s']:.3f} s` (`<= {r2['target_max_retract_time_s']:.2f} s`), post-cut `{r2['sim_post_cut_peak_contact_n']:.2f} N`"
        if r3.get("wall_mount_proof_mode") == "french_cleat_wall_stud_weld":
            btp3_txt = (
                f"Wall-stud shear `{r3['sim_wall_vertical_shear_n']:.1f} N` (err `{r3['shear_equilibrium_error_pct']:.2f}%`), "
                f"`{r3['sim_per_upper_lag_bolt_pullout_n']:.1f} N`/bolt pull-out, tilt `{r3['sim_max_chassis_tilt_deg']:.3f} deg`"
            )
        else:
            btp3_txt = f"Tilt `{r3['sim_max_chassis_tilt_deg']:.3f} deg` (`< 3 deg`), slip `{r3['sim_max_horizontal_slip_mm']:.2f} mm` (`< 5 mm`)"
        lines.append(f"| **`{mid.upper()}`** | {btp1_txt} | {btp2_txt} | {btp3_txt} | `unmeasured` |")

    lines.extend(
        [
            "",
            "## 4. Reproduction & Verification Commands",
            "",
            "```bash",
            "# Zero-dependency stock python3 check of all 10 residential bench-pack safety wiring netlists, SVGs, rig summary & docs:",
            "PYTHONPATH=src python3 -m diaper_machines.safety_wiring --check",
            "",
            "# Build full local BTP-01..08 test-rig STEP/DXF/STL/drawings pack under builds/btp_test_rig/:",
            "uv run --extra cad --extra geom python scripts/build_btp_test_rig.py",
            "",
            "# Run MuJoCo 4.1.0 non-mutating virtual bench-rig rehearsal tests:",
            "MUJOCO_GL=osmesa uv run --extra cad --extra geom --extra sim --extra dev pytest tests/sim/test_bench_rig_sim.py -v",
            "```",
            "",
        ]
    )
    text = "\n".join(lines)
    validate_no_host_paths(text, source="docs/SAFETY_WIRING_AND_TEST_RIG.md")
    _check_no_currency(text, "docs/SAFETY_WIRING_AND_TEST_RIG.md")
    return text


def build_all_safety_wiring(root: Path | None = None) -> dict[str, dict[str, Any]]:
    base = root or _repo_root()
    builders = {
        "m11": build_m11_safety_wiring,
        "m12": build_m12_safety_wiring,
        "m14": build_m14_safety_wiring,
        "m05": build_m05_safety_wiring,
        "m02": build_m02_safety_wiring,
        "m08": build_m08_safety_wiring,
        "m06": build_m06_safety_wiring,
        "m13": build_m13_safety_wiring,
        "m01": build_m01_safety_wiring,
        "m03": build_m03_safety_wiring,
    }
    if set(builders.keys()) != set(SAFETY_SCHEMATIC_MACHINES):
        raise RuntimeError(f"safety_wiring builders mismatch: {sorted(builders)} vs {sorted(SAFETY_SCHEMATIC_MACHINES)}")
    return {
        mid: validate_safety_wiring(builders[mid](base), expected_machine_id=mid, root=base)
        for mid in SAFETY_SCHEMATIC_MACHINES
    }


def write_safety_wiring_artifacts(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    rig_path = base / "machines" / "btp-test-rig-summary.json"
    rig_summary = validate_btp_test_rig_summary(
        loads_strict_json(rig_path.read_text(encoding="utf-8"), source="machines/btp-test-rig-summary.json")
    )
    netlists = build_all_safety_wiring(base)
    svg_dir = base / "web" / "schematics"
    svg_dir.mkdir(parents=True, exist_ok=True)
    for mid, nl in netlists.items():
        write_json_clean(base / "machines" / mid / "safety-wiring.json", nl)
        (svg_dir / f"{mid}_safety_schematic.svg").write_text(render_safety_schematic_svg(nl), encoding="utf-8")

    md = render_safety_wiring_and_test_rig_markdown(netlists, rig_summary)
    (base / "docs" / "SAFETY_WIRING_AND_TEST_RIG.md").write_text(md, encoding="utf-8")
    return {"netlists": netlists, "rig_summary": rig_summary}


def check_safety_wiring_artifacts(root: Path | None = None) -> dict[str, Any]:
    base = root or _repo_root()
    rig_path = base / "machines" / "btp-test-rig-summary.json"
    if not rig_path.is_file():
        raise SchemaValidationError("Missing machines/btp-test-rig-summary.json")
    rig_summary = validate_btp_test_rig_summary(
        loads_strict_json(rig_path.read_text(encoding="utf-8"), source="machines/btp-test-rig-summary.json")
    )
    expected_netlists = build_all_safety_wiring(base)
    checked: dict[str, Any] = {}
    for mid in SAFETY_SCHEMATIC_MACHINES:
        json_p = base / "machines" / mid / "safety-wiring.json"
        svg_p = base / "web" / "schematics" / f"{mid}_safety_schematic.svg"
        if not json_p.is_file():
            raise SchemaValidationError(f"Missing machines/{mid}/safety-wiring.json")
        if not svg_p.is_file():
            raise SchemaValidationError(f"Missing web/schematics/{mid}_safety_schematic.svg")
        actual = validate_safety_wiring(
            loads_strict_json(json_p.read_text(encoding="utf-8"), source=f"machines/{mid}/safety-wiring.json"),
            expected_machine_id=mid,
            root=base,
        )
        if actual != expected_netlists[mid]:
            diff_keys = sorted({k for k in set(actual) | set(expected_netlists[mid]) if actual.get(k) != expected_netlists[mid].get(k)})
            raise SchemaValidationError(
                f"machines/{mid}/safety-wiring.json out of sync (differing keys: {diff_keys}); "
                "run `PYTHONPATH=src python3 -m diaper_machines.safety_wiring --write`"
            )
        expected_svg = render_safety_schematic_svg(actual)
        if svg_p.read_text(encoding="utf-8") != expected_svg:
            raise SchemaValidationError(
                f"web/schematics/{mid}_safety_schematic.svg out of sync; "
                "run `PYTHONPATH=src python3 -m diaper_machines.safety_wiring --write`"
            )
        checked[mid] = {
            "components": len(actual["components"]),
            "nets": len(actual["nets"]),
            "fmea_scenarios": len(actual["single_fault_fmea"]),
            "btp_traced": len(actual["btp_traceability"]),
        }

    doc_p = base / "docs" / "SAFETY_WIRING_AND_TEST_RIG.md"
    if not doc_p.is_file():
        raise SchemaValidationError("Missing docs/SAFETY_WIRING_AND_TEST_RIG.md")
    expected_md = render_safety_wiring_and_test_rig_markdown(expected_netlists, rig_summary)
    if doc_p.read_text(encoding="utf-8") != expected_md:
        raise SchemaValidationError(
            "docs/SAFETY_WIRING_AND_TEST_RIG.md out of sync; "
            "run `PYTHONPATH=src python3 -m diaper_machines.safety_wiring --write`"
        )

    return {
        "status": "verified",
        "machines": checked,
        "rig_parts": rig_summary["rig_cad_summary"]["part_count"],
        "rig_dxfs": rig_summary["rig_cad_summary"]["dxf_plate_count"],
        "virtual_rehearsals": f"{rig_summary['mujoco_virtual_rehearsals']['passed_checks']}/{rig_summary['mujoco_virtual_rehearsals']['total_checks']}",
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python3 -m diaper_machines.safety_wiring",
        description="Stdlib-only generator and verifier for all 10 residential bench-pack hardware safety schematics & BTP test-rig summary.",
    )
    parser.add_argument("--root", type=Path, default=None, help="Repository root directory")
    grp = parser.add_mutually_exclusive_group(required=True)
    grp.add_argument("--write", action="store_true", help="Write safety-wiring JSONs, vector SVGs, and docs")
    grp.add_argument("--check", action="store_true", help="Verify checked-in safety-wiring JSONs, SVGs, rig summary, and docs")
    args = parser.parse_args(argv)
    base = args.root.resolve() if args.root is not None else _repo_root()

    try:
        if args.write:
            res = write_safety_wiring_artifacts(base)
            print(
                json.dumps(
                    {
                        "status": "generated",
                        "machines": sorted(res["netlists"].keys()),
                        "rig_parts": res["rig_summary"]["rig_cad_summary"]["part_count"],
                        "rig_dxfs": res["rig_summary"]["rig_cad_summary"]["dxf_plate_count"],
                    },
                    indent=2,
                )
            )
            return 0
        out = check_safety_wiring_artifacts(base)
        print(json.dumps(out, indent=2))
        return 0
    except Exception as exc:  # noqa: BLE001
        print(json.dumps({"status": "error", "error_type": type(exc).__name__, "error": str(exc)}, indent=2), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
