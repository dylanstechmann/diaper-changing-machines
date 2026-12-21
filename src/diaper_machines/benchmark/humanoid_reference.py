"""Zero-dependency read-only humanoid architectural reference snapshot & failure-mode comparison.

Provides cited structural metrics and failure-mode comparisons grounded in a dated,
read-only textual review of the sibling hobby repository ``humanoid-robotics``
(``Anthro-01`` model audit, XML segment masses, archetypes, subsystem evidence ledger,
Milestone 22 ``laundry_handling_qp.py`` / ``SafetyHarnessRig``, and ``Pocket Pal``
digital concept).

Strict isolation & honesty boundaries:
- Zero runtime imports from ``humanoid-robotics``.
- Zero cross-repo SHA-256 coupling (``cross_repo_sha_coupled: False``).
- Zero simulated diaper-changing rollouts for humanoid concepts in this repository
  (``measured_in_this_repo: False``, ``reference_only: True``).
- Strictly personal hobby & AI-assisted simulation-only framing
  (``simulation_only: True``, ``physical_operation_authorized: False``,
  ``manufacturing_release: False``).
"""

from __future__ import annotations

import copy
from typing import Any

from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError, validate_status_boundary

HUMANOID_REFERENCE_SCHEMA = "diaper-changing-machines/humanoid-analytical-reference/1"

HUMANOID_REFERENCE_SNAPSHOT: dict[str, Any] = {
    "schema": HUMANOID_REFERENCE_SCHEMA,
    "schema_version": 1,
    "snapshot_date_utc": "2026-12-15",
    "reference_only": True,
    "measured_in_this_repo": False,
    "cross_repo_sha_coupled": False,
    "status_boundary": dict(REQUIRED_STATUS_BOUNDARY),
    "provenance_note": (
        "Dated read-only textual snapshot of sibling hobby repository humanoid-robotics "
        "(docs/anthro-01-model-audit.md, robots/anthro-01/model/anthro01_physics.xml, "
        "robots/anthro-01/archetypes.json, robots/anthro-01/subsystem-evidence.json, "
        "tools/anthro/laundry_handling_qp.py, tools/anthro/safety_harness_rig.py, and "
        "robots/pocket-pal/profile.json). Zero runtime imports, zero cross-repo SHA pins, "
        "and zero caregiving physics rollouts."
    ),
    "anthro_01": {
        "model_engine": "MuJoCo 4.1.0",
        "total_mass_kg": 84.265,
        "body_count": 104,
        "positive_mass_bodies": 96,
        "joint_count": 123,
        "dof_count": 128,
        "muscle_actuator_count": 416,
        "spatial_tendon_count": 424,
        "equality_constraint_count": 51,
        "sensor_count": 110,
        "arm_segment_masses_kg": {
            "humerus": 1.998,
            "ulna": 1.105,
            "radius": 0.234,
            "hand_carpal_metacarpal_est": 0.50,
        },
        "torso_mass_kg": 18.619,
        "pelvis_mass_kg": 10.960,
        "head_mass_kg": 2.126,
        "standing_envelope_mm": [600.0, 450.0, 1700.0],
        "reach_envelope_mm": [900.0, 850.0, 1700.0],
        "battery_pack_wh_range": [1200, 2400],
        "payload_class_kg_range": [6.0, 28.0],
        "caregiving_profile_present": False,
        "unresolved_blocking_gates": 15,
        "blocking_gate_range": "BG-001..BG-015",
        "protective_functions": {
            "e_stop_latency": "unmeasured",
            "safe_torque_off_passive_limp": "unmeasured",
            "stopping_distance_and_time": "unmeasured",
            "thermal_current_cutoffs": "unmeasured",
        },
        "textile_folding_lesson": (
            "In humanoid-robotics Milestone 22 (laundry_handling_qp.py), folding a dry 0.18 kg "
            "6x6 flexcomp cloth sheet with bare floating-base Anthro-01 hands relied on a passive "
            "3D-printable 3-wing hinged folding board (0 motors) while still suspending the 84.26 kg "
            "biped under an overhead 3.60 m fall-arrest tether (SafetyHarnessRig, 0.28 m slack, "
            "0.60 m pelvis arrest height) with elastomer_rubber non-marking soles."
        ),
    },
    "pocket_pal": {
        "stage": "digital_concept",
        "scope": "inert_farm_and_lab_totes_only",
        "caregiving_profile_present": False,
        "whole_body_simulation": "missing",
        "balance_and_contact": "missing",
        "measured_stopping": "missing",
        "protective_functions": "missing",
        "manufacturing_release": "missing",
    },
}


def single_arm_mass_kg() -> float:
    """Derive single upper-limb mass (kg) from cited Anthro-01 XML segment masses."""
    segs = HUMANOID_REFERENCE_SNAPSHOT["anthro_01"]["arm_segment_masses_kg"]
    return round(sum(float(v) for v in segs.values()), 2)


def bilateral_arm_mass_kg() -> float:
    """Derive bilateral upper-limb mass (kg) suspended over a changing pad."""
    return round(2.0 * single_arm_mass_kg(), 2)


def get_humanoid_snapshot() -> dict[str, Any]:
    """Return a validated deep copy of the read-only humanoid reference snapshot."""
    snap = copy.deepcopy(HUMANOID_REFERENCE_SNAPSHOT)
    validate_humanoid_snapshot(snap)
    return snap


def validate_humanoid_snapshot(snap: dict[str, Any]) -> dict[str, Any]:
    """Enforce honesty and non-coupling invariants on the humanoid analytical snapshot."""
    if not isinstance(snap, dict):
        raise SchemaValidationError("humanoid reference snapshot must be a dict")
    if snap.get("schema") != HUMANOID_REFERENCE_SCHEMA:
        raise SchemaValidationError(f"humanoid reference schema must be {HUMANOID_REFERENCE_SCHEMA!r}")
    if snap.get("reference_only") is not True:
        raise SchemaValidationError("humanoid reference must keep reference_only == true")
    if snap.get("measured_in_this_repo") is not False:
        raise SchemaValidationError("humanoid reference must keep measured_in_this_repo == false")
    if snap.get("cross_repo_sha_coupled") is not False:
        raise SchemaValidationError("humanoid reference must keep cross_repo_sha_coupled == false")
    validate_status_boundary(snap.get("status_boundary", {}), require_all=True)

    anthro = snap.get("anthro_01", {})
    if anthro.get("caregiving_profile_present") is not False:
        raise SchemaValidationError("anthro_01.caregiving_profile_present must be false")
    for fn, st in anthro.get("protective_functions", {}).items():
        if st != "unmeasured":
            raise SchemaValidationError(f"anthro_01.protective_functions.{fn} must remain 'unmeasured'")
    return snap


def build_humanoid_failure_mode_matrix(m11_mass_kg: float, m14_mass_kg: float) -> list[dict[str, str]]:
    """Return an 8-axis engineering & failure-mode comparison across home tracks vs. humanoids."""
    anthro = HUMANOID_REFERENCE_SNAPSHOT["anthro_01"]
    arm_pair = bilateral_arm_mass_kg()
    return [
        {
            "axis": "Actuation & DOF Complexity",
            "automated_home_track": "2–5 active DOF (M11: 5->4, M12: 4->3, M13: 3->2, M05: 4->3, M02/M06: 4–5->3–4)",
            "zero_electronics_home_track": "0 active DOF, 0 motors, 3 manual mechanical DOF (M14, M08)",
            "humanoid_bare_ref": (
                f"Anthro-01 class: {anthro['joint_count']} joints / {anthro['dof_count']} DOF / "
                f"{anthro['muscle_actuator_count']} actuators (Pocket Pal: concept only, no whole-body sim)"
            ),
            "humanoid_plus_m14_ref": (
                f"Same {anthro['dof_count']}-DOF biped + M14 3-DOF passive cradle (eliminates finger tabbing, "
                "retains full humanoid drivetrain)"
            ),
        },
        {
            "axis": "Overhead Moving Mass Over Occupant",
            "automated_home_track": "0.000 kg on M11 (under-bed); 0.43–0.71 kg on M06/M02/M12/M05 (all <= 0.75 kg Tier A)",
            "zero_electronics_home_track": "0.000 kg (M14 and M08 have zero powered overhead links)",
            "humanoid_bare_ref": (
                f"~{arm_pair:.2f} kg bilateral arms suspended over pad + {anthro['torso_mass_kg']:.2f} kg torso "
                f"& {anthro['total_mass_kg']:.2f} kg standing biped beside table"
            ),
            "humanoid_plus_m14_ref": (
                f"Still ~{arm_pair:.2f} kg overhead humanoid arms (M14 adds 0.000 kg overhead; "
                f"{m14_mass_kg:.2f} kg static tabletop cradle)"
            ),
        },
        {
            "axis": "Power-Loss Failure Mode",
            "automated_home_track": (
                "Passive geometric retraction: M11 drops downward (gravity+spring); M12 vents <5 kPa bladder; "
                "M13 swings to rear counterweight detent; M05/M02/M06 spring-retract upward"
            ),
            "zero_electronics_home_track": "Inherently unpowered; springs return gently to open rest (0 failure states from outage)",
            "humanoid_bare_ref": (
                "Loss of active bipedal balance or overhead arm droop/brake-lock; requires ceiling fall-arrest "
                "tether (3.60 m SafetyHarnessRig in sim) or unmeasured STO brakes"
            ),
            "humanoid_plus_m14_ref": "M14 cradle stays passively safe, but standing humanoid arms/torso still lack passive away-retraction",
        },
        {
            "axis": "Home Tip, Bump & Balance Envelope",
            "automated_home_track": (
                f"Static 4-foot pedestal (M11 {m11_mass_kg:.1f} kg + rear wall anti-tip brackets) or "
                "stud-anchored French cleat (M05); zero bipedal falling hazard"
            ),
            "zero_electronics_home_track": (
                f"Low-CoG tabletop cradle with dresser-edge clamps (M14 {m14_mass_kg:.1f} kg) or "
                "4-leg birch table (M08); zero active balance control"
            ),
            "humanoid_bare_ref": (
                f"{anthro['total_mass_kg']:.2f} kg inverted pendulum; Milestone 22 domestic sim used overhead "
                "fall-arrest tether + elastomer floor protection"
            ),
            "humanoid_plus_m14_ref": "Bipedal balance envelope unchanged beside the nursery dresser",
        },
        {
            "axis": "Soft Textile / Diaper Handling Strategy",
            "automated_home_track": (
                "Continuous ratcheted wipe-web cassette + indexed diaper registration guides "
                "(saves 1.17 active DOF on average vs. standard tabbed)"
            ),
            "zero_electronics_home_track": (
                "Foot-treadle Bowden wipe-web ratchet + <=8.5 N spring wrap-wings (M14) or "
                "hand-crank belt + gravity magazine (M08)"
            ),
            "humanoid_bare_ref": (
                "Requires closed-loop tactile slip control on wet wipes & adhesive tabs; "
                "even dry cloth folding in Anthro-01 needed a passive 3-wing board"
            ),
            "humanoid_plus_m14_ref": (
                "Parallels Anthro-01 Milestone 22 folding board: M14 parallel-jaw handles turn fine tabbing "
                "into gross wing-flips, showing the passive fixture does the hard work"
            ),
        },
        {
            "axis": "Bio-Soil Washdown & Sanitization",
            "automated_home_track": "Seamless contoured elastomer beds + slide-out washdown cassettes & sealed waste pails (M11/M12/M13 high)",
            "zero_electronics_home_track": "Sink/dishwasher-removable wipe cassette, seamless pad, and sealed slide waste drawer (high)",
            "humanoid_bare_ref": "Low: exposed multi-DOF finger joints, tendons, and hand coverings complicate wet bio-soil decontamination",
            "humanoid_plus_m14_ref": "Medium: M14 contains bio-soil in washdown cradle/drawer, reducing hand contamination vs. bare humanoid",
        },
        {
            "axis": "Household Doorway, Storage & Power",
            "automated_home_track": (
                "Fits standard 760 mm doorways (M11 641 mm, M05 151 mm wall-stowed, M02 462 mm, M06 359 mm); "
                "12 V battery (M02/M06) or single 120 V household outlet"
            ),
            "zero_electronics_home_track": (
                f"Zero power (0 W); M14 ({m14_mass_kg:.1f} kg) is single-person tabletop carryable; "
                "M08 fits 760 mm interior doorway"
            ),
            "humanoid_bare_ref": (
                "Walks through doorways when powered, but requires 1200–2400 Wh charging dock, "
                "separate changing table, and unobstructed room clearance"
            ),
            "humanoid_plus_m14_ref": "Requires humanoid charging/standing space PLUS tabletop M14 cradle on nursery dresser",
        },
        {
            "axis": "Unmeasured Physical Qualification Burden",
            "automated_home_track": (
                "6 protective functions currently unmeasured on hardware, but bounded by passive mechanical "
                "breakaways (8–12 N), <5 kPa caps, and fixed workspace limits"
            ),
            "zero_electronics_home_track": (
                "Smallest qualification surface: zero electrical/firmware/motor faults; mechanical pinch, "
                "spring cap (<=8.5 N), and material hygiene still require bench measurement"
            ),
            "humanoid_bare_ref": (
                f"Highest qualification surface: Anthro-01 carries {anthro['unresolved_blocking_gates']} "
                f"unresolved gates ({anthro['blocking_gate_range']}) and 4 unmeasured whole-body safety functions"
            ),
            "humanoid_plus_m14_ref": "Inherits full humanoid whole-body safety qualification burden plus M14 interface validation",
        },
    ]
