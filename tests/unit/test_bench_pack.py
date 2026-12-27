"""Stdlib-only unit tests for the M11 bench-prototype engineering package.

Must run cleanly under stock ``python3`` with zero third-party packages installed.
"""

from __future__ import annotations

import copy
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from diaper_machines.bench_pack import (  # noqa: E402
    BENCH_PACK_SCHEMA,
    render_m11_bench_pack_markdown,
    validate_m11_bench_pack,
)
from diaper_machines.bench_pack_m01 import (  # noqa: E402
    render_m01_bench_pack_markdown,
    validate_m01_bench_pack,
)
from diaper_machines.bench_pack_m02 import (  # noqa: E402
    render_m02_bench_pack_markdown,
    validate_m02_bench_pack,
)
from diaper_machines.bench_pack_m03 import (  # noqa: E402
    render_m03_bench_pack_markdown,
    validate_m03_bench_pack,
)
from diaper_machines.bench_pack_m05 import (  # noqa: E402
    render_m05_bench_pack_markdown,
    validate_m05_bench_pack,
)
from diaper_machines.bench_pack_m06 import (  # noqa: E402
    render_m06_bench_pack_markdown,
    validate_m06_bench_pack,
)
from diaper_machines.bench_pack_m08 import (  # noqa: E402
    render_m08_bench_pack_markdown,
    validate_m08_bench_pack,
)
from diaper_machines.bench_pack_m12 import (  # noqa: E402
    render_m12_bench_pack_markdown,
    validate_m12_bench_pack,
)
from diaper_machines.bench_pack_m13 import (  # noqa: E402
    render_m13_bench_pack_markdown,
    validate_m13_bench_pack,
)
from diaper_machines.bench_pack_m14 import (  # noqa: E402
    render_m14_bench_pack_markdown,
    validate_m14_bench_pack,
)
from diaper_machines.ledger import REQUIRED_PROTECTIVE_FUNCTIONS, loads_strict_json  # noqa: E402
from diaper_machines.schemas import REQUIRED_STATUS_BOUNDARY, SchemaValidationError  # noqa: E402


class StdlibM11BenchPackTests(unittest.TestCase):
    def test_zero_third_party_imports(self):
        for forbidden_pkg in ("cadquery", "OCP", "mujoco", "pydantic", "numpy", "scipy", "trimesh", "ezdxf"):
            self.assertNotIn(forbidden_pkg, sys.modules)

    def test_checked_in_m11_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m11" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M11_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m11/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M11_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m11/bench-prototype-pack.json")
        validate_m11_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m11_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"{st['stack_id']} did not pass WC bounds")

        # Verify critical backdrivable screw safety distinction
        screws = data["structural_and_drive_calculations"]["elevator_columns_and_backdrivability"]["leadscrew_options"]
        self.assertFalse(screws["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(screws["TR8x8_4start_pom_nut"]["backdrivable"])
        self.assertTrue(screws["SFU1204_ballscrew_recommended"]["backdrivable"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative test 1: marking a bench test measured must fail
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_meas)

        # Negative test 2: injecting synthetic bench measurements must fail
        bad_list = copy.deepcopy(data)
        bad_list["bench_test_protocol"][0]["bench_measurements"] = [{"peak_n": 9.4}]
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_list)

        # Negative test 3: injecting currency string must fail
        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$250 load cell"
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_curr)

        # Negative test 4: flipping status boundary must fail
        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["manufacturing_release"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m11_bench_pack(bad_sb)

    def test_checked_in_m14_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m14" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M14_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m14/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M14_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m14/bench-prototype-pack.json")
        validate_m14_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m14")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m14_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M14 {st['stack_id']} did not pass WC bounds")

        # Verify critical wrap-wing torsion spring safety distinction (<= 12 N cap)
        springs = data["structural_and_drive_calculations"]["wrap_wing_torsion_spring_sizing"]["spring_options"]
        self.assertFalse(springs["SS302_d2.2mm_D13mm_4.0coils_uncalibrated"]["within_12n_tactile_cap"])
        self.assertTrue(springs["SS302_d1.8mm_D13mm_5.5coils_recommended"]["within_12n_tactile_cap"])
        self.assertTrue(springs["SS302_d1.6mm_D13mm_4.5coils_low_force"]["within_12n_tactile_cap"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative test 1: marking a bench test measured must fail
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_meas)

        # Negative test 2: injecting synthetic bench measurements must fail
        bad_list = copy.deepcopy(data)
        bad_list["bench_test_protocol"][0]["bench_measurements"] = [{"peak_n": 7.3}]
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_list)

        # Negative test 3: injecting currency string must fail
        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$120 force gauge"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_curr)

        # Negative test 4: flipping clamp hardware status or manufacturing_release must fail
        bad_clp = copy.deepcopy(data)
        bad_clp["structural_and_drive_calculations"]["dresser_edge_retention_clamps"]["hardware_status"] = "verified"
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_clp)

        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["manufacturing_release"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m14_bench_pack(bad_sb)

    def test_checked_in_m05_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m05" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M05_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m05/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M05_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m05/bench-prototype-pack.json")
        validate_m05_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m05")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m05_bench_pack_markdown(data))

        # Verify all 6 critical tolerance stack-ups pass worst-case bounds
        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M05 {st['stack_id']} did not pass WC bounds")

        # Verify wall-mount stud anchoring, single-strut failure, and SCARA lift backdrivability invariants
        loads = data["structural_and_drive_calculations"]
        anchors = loads["wall_stud_french_cleat_anchoring"]["anchor_options"]
        self.assertFalse(anchors["drywall_anchors_only_no_studs"]["safe_for_wall_mount"])
        self.assertTrue(anchors["4x_5_16_lag_bolts_2_studs_16in_OC"]["safe_for_wall_mount"])
        self.assertTrue(anchors["6x_5_16_lag_bolts_3_studs_16in_OC_recommended"]["safe_for_wall_mount"])
        self.assertTrue(loads["gas_strut_balance_and_failure_modes"]["cases"]["single_strut_rupture_1_strut"]["requires_mechanical_stow_latch"])
        self.assertFalse(loads["scara_vertical_lift_and_retract"]["leadscrew_options"]["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(loads["scara_vertical_lift_and_retract"]["leadscrew_options"]["SFU1204_ballscrew_or_TR8x8_recommended"]["backdrivable"])

        # Verify all 6 protective functions are mapped and remain strictly unmeasured
        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_meas)

        bad_wall = copy.deepcopy(data)
        bad_wall["structural_and_drive_calculations"]["wall_stud_french_cleat_anchoring"]["hardware_status"] = "certified"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_wall)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$300 pull tester"
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_curr)

        bad_sb = copy.deepcopy(data)
        bad_sb["status_boundary"]["physical_operation_authorized"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m05_bench_pack(bad_sb)

    def test_checked_in_m02_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m02" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M02_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m02/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M02_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m02/bench-prototype-pack.json")
        validate_m02_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m02")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m02_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M02 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        chem = loads["battery_pack_and_power_budget"]["chemistry_options"]
        self.assertFalse(chem["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"])
        self.assertTrue(chem["4S2P_18650_LiFePO4_recommended"]["safe_for_nursery_enclosure"])
        self.assertTrue(loads["head_extension_leaf_cantilever"]["positive_mechanical_detent_required"])
        screws = loads["telescoping_arm_and_lid_stays"]["leadscrew_options"]
        self.assertFalse(screws["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(screws["rack_and_pinion_or_SFU1204_recommended"]["backdrivable"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_batt = copy.deepcopy(data)
        bad_batt["structural_and_drive_calculations"]["battery_pack_and_power_budget"]["chemistry_options"]["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m02_bench_pack(bad_batt)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m02_bench_pack(bad_meas)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$99 battery pack"
        with self.assertRaises(SchemaValidationError):
            validate_m02_bench_pack(bad_curr)

    def test_checked_in_m08_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m08" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M08_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m08/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M08_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m08/bench-prototype-pack.json")
        validate_m08_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m08")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m08_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M08 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        pr = loads["four_bar_and_stomp_limiter"]["pushrod_options"]
        self.assertFalse(pr["rigid_unbuffered_steel_pushrod"]["within_25n_bolster_cap"])
        self.assertTrue(pr["inline_spring_cartridge_25n_cap_recommended"]["within_25n_bolster_cap"])
        rat = loads["ratchet_wheel_lewis_stress"]["material_options"]
        self.assertFalse(rat["FDM_PLA_rejected"]["suitable_for_endurance"])
        self.assertTrue(rat["CNC_machined_POM_C_Delrin_recommended"]["suitable_for_endurance"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_pr = copy.deepcopy(data)
        bad_pr["structural_and_drive_calculations"]["four_bar_and_stomp_limiter"]["pushrod_options"]["rigid_unbuffered_steel_pushrod"]["within_25n_bolster_cap"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m08_bench_pack(bad_pr)

        bad_rat = copy.deepcopy(data)
        bad_rat["structural_and_drive_calculations"]["ratchet_wheel_lewis_stress"]["material_options"]["FDM_PLA_rejected"]["suitable_for_endurance"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m08_bench_pack(bad_rat)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m08_bench_pack(bad_meas)

    def test_checked_in_m06_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m06" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M06_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m06/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M06_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m06/bench-prototype-pack.json")
        validate_m06_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m06")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m06_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        by_ts = {st["stack_id"]: st for st in data["tolerance_stackups"]}
        # TS-01 legitimately catches 359.4 +- 1.25 -> 360.65 mm WC vs 360.0 mm IATA limit
        self.assertEqual(by_ts["TS-01"]["analytical_status"], "requires_adjustment_feature")
        for sid in ("TS-02", "TS-03", "TS-04", "TS-05", "TS-06"):
            self.assertEqual(by_ts[sid]["analytical_status"], "pass", f"M06 {sid} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        stance = loads["splayed_legs_and_outrigger_stability"]["stance_and_material_options"]
        self.assertFalse(stance["vertical_0deg_legs_no_outriggers_rejected"]["passes_100n_home_gate"])
        self.assertFalse(stance["petg_plastic_outrigger_arms_rejected"]["passes_structural_margin"])
        self.assertTrue(stance["splayed_14deg_6061_t6_outriggers_recommended"]["passes_100n_home_gate"])
        self.assertTrue(loads["dual_bed_wing_cantilever"]["positive_mechanical_detent_required"])
        chem = loads["battery_pack_and_faa_carryon_screening"]["chemistry_options"]
        self.assertFalse(chem["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"])
        self.assertTrue(chem["4S1P_18650_LiFePO4_recommended"]["faa_carryon_under_100wh"])
        screws = loads["assist_arm_and_lid_stays"]["leadscrew_options"]
        self.assertFalse(screws["TR8x2_single_start"]["backdrivable"])
        self.assertTrue(screws["rack_and_pinion_or_SFU1204_recommended"]["backdrivable"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_stance = copy.deepcopy(data)
        bad_stance["structural_and_drive_calculations"]["splayed_legs_and_outrigger_stability"]["stance_and_material_options"]["vertical_0deg_legs_no_outriggers_rejected"]["passes_100n_home_gate"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m06_bench_pack(bad_stance)

        bad_batt = copy.deepcopy(data)
        bad_batt["structural_and_drive_calculations"]["battery_pack_and_faa_carryon_screening"]["chemistry_options"]["3S_LiPo_pouch_unshielded_rejected"]["safe_for_nursery_enclosure"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m06_bench_pack(bad_batt)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m06_bench_pack(bad_meas)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$180 IATA sizer"
        with self.assertRaises(SchemaValidationError):
            validate_m06_bench_pack(bad_curr)

    def test_checked_in_m12_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m12" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M12_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m12/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M12_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m12/bench-prototype-pack.json")
        validate_m12_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m12")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m12_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M12 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        pneu = loads["pneumatic_bladder_and_relief_valve"]["source_options"]
        self.assertFalse(pneu["shop_diaphragm_compressor_200kpa_rejected"]["safe_for_nursery_bladder"])
        self.assertFalse(pneu["pwm_software_cap_no_mechanical_relief_rejected"]["safe_for_nursery_bladder"])
        self.assertTrue(pneu["12v_centrifugal_blower_plus_4_5kpa_mechanical_relief_recommended"]["safe_for_nursery_bladder"])
        shafts = loads["hollow_torque_tube_and_five_bar"]["shaft_options"]
        self.assertFalse(shafts["solid_12mm_steel_shaft_pair_rejected"]["meets_tier_a_mass_target"])
        self.assertTrue(shafts["hollow_12x8mm_6061_t6_torque_tube_pair_recommended"]["meets_tier_a_mass_target"])
        heads = loads["ultralight_head_and_breakaway"]["head_options"]
        self.assertFalse(heads["rigid_bolted_gantry_carriage_7_6kg_rejected"]["within_150g_ultralight_cap"])
        self.assertTrue(heads["foam_shrouded_73g_8n_breakaway_head_recommended"]["within_150g_ultralight_cap"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_pneu = copy.deepcopy(data)
        bad_pneu["structural_and_drive_calculations"]["pneumatic_bladder_and_relief_valve"]["source_options"]["shop_diaphragm_compressor_200kpa_rejected"]["safe_for_nursery_bladder"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m12_bench_pack(bad_pneu)

        bad_shaft = copy.deepcopy(data)
        bad_shaft["structural_and_drive_calculations"]["hollow_torque_tube_and_five_bar"]["shaft_options"]["solid_12mm_steel_shaft_pair_rejected"]["meets_tier_a_mass_target"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m12_bench_pack(bad_shaft)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m12_bench_pack(bad_meas)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$150 manometer"
        with self.assertRaises(SchemaValidationError):
            validate_m12_bench_pack(bad_curr)

    def test_checked_in_m13_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m13" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M13_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m13/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M13_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m13/bench-prototype-pack.json")
        validate_m13_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m13")
        self.assertEqual(data["home_fit_tier"], "Tier B")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m13_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M13 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        cb = loads["orbital_counterbalance_and_drive"]
        self.assertTrue(cb["passive_rear_return_verified"])
        dopts = cb["drive_and_balance_options"]
        self.assertFalse(dopts["uncounterweighted_active_brake_rejected"]["passive_rear_return_safe"])
        self.assertFalse(dopts["self_locking_worm_gearbox_rejected"]["passive_rear_return_safe"])
        self.assertTrue(dopts["steel_counterweight_plus_backdrivable_htd_belt_recommended"]["passive_rear_return_safe"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_worm = copy.deepcopy(data)
        bad_worm["structural_and_drive_calculations"]["orbital_counterbalance_and_drive"]["drive_and_balance_options"]["self_locking_worm_gearbox_rejected"]["passive_rear_return_safe"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m13_bench_pack(bad_worm)

        bad_tier = copy.deepcopy(data)
        bad_tier["home_fit_tier"] = "Tier A"
        with self.assertRaises(SchemaValidationError):
            validate_m13_bench_pack(bad_tier)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m13_bench_pack(bad_meas)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$220 torque gauge"
        with self.assertRaises(SchemaValidationError):
            validate_m13_bench_pack(bad_curr)

    def test_checked_in_m01_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m01" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M01_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m01/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M01_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m01/bench-prototype-pack.json")
        validate_m01_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m01")
        self.assertEqual(data["home_fit_tier"], "Tier B")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m01_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M01 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        br = loads["bridge_rails_and_corexy_drive"]
        self.assertLessEqual(br["euler_bernoulli_deflection_mm"], 0.50)
        zopts = br["z_mast_retraction_options"]
        self.assertFalse(zopts["self_locking_tr8x2_z_screw_rejected"]["passive_upward_retract_safe"])
        self.assertTrue(zopts["base_corexy_plus_spring_return_z_mast_recommended"]["passive_upward_retract_safe"])

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_tier = copy.deepcopy(data)
        bad_tier["home_fit_tier"] = "Tier A"
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_tier)

        bad_defl = copy.deepcopy(data)
        bad_defl["structural_and_drive_calculations"]["bridge_rails_and_corexy_drive"]["euler_bernoulli_deflection_mm"] = 0.55
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_defl)

        bad_screw = copy.deepcopy(data)
        bad_screw["structural_and_drive_calculations"]["bridge_rails_and_corexy_drive"]["z_mast_retraction_options"]["self_locking_tr8x2_z_screw_rejected"]["passive_upward_retract_safe"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_screw)

        bad_audit = copy.deepcopy(data)
        bad_audit["structural_and_drive_calculations"]["gantry_frame_and_honest_tier_audit"]["honest_home_fit_tier"] = "Tier A"
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_audit)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_meas)

        bad_curr = copy.deepcopy(data)
        bad_curr["bench_test_protocol"][0]["apparatus"] = "$199 belt meter"
        with self.assertRaises(SchemaValidationError):
            validate_m01_bench_pack(bad_curr)

    def test_checked_in_m03_bench_pack_reconciles_and_enforces_honesty(self):
        json_path = ROOT / "machines" / "m03" / "bench-prototype-pack.json"
        md_path = ROOT / "docs" / "M03_BENCH_PROTOTYPE.md"
        self.assertTrue(json_path.is_file(), "Missing machines/m03/bench-prototype-pack.json")
        self.assertTrue(md_path.is_file(), "Missing docs/M03_BENCH_PROTOTYPE.md")

        data = loads_strict_json(json_path.read_text(encoding="utf-8"), source="machines/m03/bench-prototype-pack.json")
        validate_m03_bench_pack(data, root=ROOT)
        self.assertEqual(data["schema"], BENCH_PACK_SCHEMA)
        self.assertEqual(data["machine_id"], "m03")
        self.assertEqual(data["home_fit_tier"], "Tier B")
        self.assertEqual(data["status_boundary"], REQUIRED_STATUS_BOUNDARY)
        self.assertEqual(md_path.read_text(encoding="utf-8"), render_m03_bench_pack_markdown(data))

        self.assertEqual(len(data["tolerance_stackups"]), 6)
        for st in data["tolerance_stackups"]:
            self.assertEqual(st["analytical_status"], "pass", f"M03 {st['stack_id']} did not pass WC bounds")

        loads = data["structural_and_drive_calculations"]
        arm = loads["dual_5dof_arm_kinematics_and_drive"]
        opts = arm["column_lift_and_wrist_options"]
        self.assertFalse(opts["self_locking_tr8x2_column_screw_rejected"]["passive_upward_retract_safe"])
        self.assertFalse(opts["rigid_bolted_tool_no_breakaway_rejected"]["passive_upward_retract_safe"])
        self.assertTrue(opts["backdrivable_tr8x8_plus_upward_spring_and_12n_magnetic_dock_recommended"]["passive_upward_retract_safe"])
        self.assertEqual(loads["washdown_upgrade_and_honest_tier_audit"]["washdown_tier"], "medium")

        mapped = {btp["maps_to_protective_function"] for btp in data["bench_test_protocol"] if btp["maps_to_protective_function"]}
        self.assertEqual(mapped, set(REQUIRED_PROTECTIVE_FUNCTIONS))
        for btp in data["bench_test_protocol"]:
            self.assertEqual(btp["hardware_status"], "unmeasured")
            self.assertEqual(btp["bench_measurements"], [])

        # Negative tampering tests
        bad_tier = copy.deepcopy(data)
        bad_tier["home_fit_tier"] = "Tier A"
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_tier)

        bad_screw = copy.deepcopy(data)
        bad_screw["structural_and_drive_calculations"]["dual_5dof_arm_kinematics_and_drive"]["column_lift_and_wrist_options"]["self_locking_tr8x2_column_screw_rejected"]["passive_upward_retract_safe"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_screw)

        bad_rigid = copy.deepcopy(data)
        bad_rigid["structural_and_drive_calculations"]["dual_5dof_arm_kinematics_and_drive"]["column_lift_and_wrist_options"]["rigid_bolted_tool_no_breakaway_rejected"]["passive_upward_retract_safe"] = True
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_rigid)

        bad_wash = copy.deepcopy(data)
        bad_wash["structural_and_drive_calculations"]["washdown_upgrade_and_honest_tier_audit"]["washdown_tier"] = "low"
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_wash)

        bad_oh = copy.deepcopy(data)
        bad_oh["reconciled_bom_snapshot"]["overhead_moving_mass_kg"] = 0.50
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_oh)

        bad_meas = copy.deepcopy(data)
        bad_meas["bench_test_protocol"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_m03_bench_pack(bad_meas)


class StdlibBenchPackCommonTests(unittest.TestCase):
    def test_compute_stackup_stats_pass_and_bounds_failure(self):
        from diaper_machines.bench_pack_common import compute_stackup_stats

        contribs = [
            {"feature": "A", "sign": 1, "nominal_mm": 10.0, "tol_plus_minus_mm": 0.30, "process": "CNC"},
            {"feature": "B", "sign": -1, "nominal_mm": 9.0, "tol_plus_minus_mm": 0.40, "process": "FDM"},
        ]
        ok = compute_stackup_stats("TS-OK", "Ok", contribs, min_acceptable_mm=0.20, max_acceptable_mm=2.0, mitigation="none")
        self.assertEqual(ok["analytical_status"], "pass")
        self.assertAlmostEqual(ok["nominal_mm"], 1.0, places=4)
        self.assertAlmostEqual(ok["wc_plus_minus_mm"], 0.7, places=4)
        self.assertAlmostEqual(ok["rss_plus_minus_mm"], 0.5, places=4)

        low_fail = compute_stackup_stats("TS-LO", "Low fail", contribs, min_acceptable_mm=0.50, max_acceptable_mm=None, mitigation="shim")
        self.assertEqual(low_fail["analytical_status"], "requires_adjustment_feature")

        hi_fail = compute_stackup_stats("TS-HI", "High fail", contribs, min_acceptable_mm=0.0, max_acceptable_mm=1.50, mitigation="slot")
        self.assertEqual(hi_fail["analytical_status"], "requires_adjustment_feature")

    def test_validate_bench_pack_common_negative_guards_and_write_roundtrip(self):
        import tempfile
        from diaper_machines.bench_pack_common import (
            BENCH_PACK_MACHINES,
            finalize_bench_pack_markdown,
            validate_bench_pack_common,
            write_bench_pack_files,
        )

        self.assertEqual(len(BENCH_PACK_MACHINES), 10)
        self.assertEqual(set(BENCH_PACK_MACHINES), {"m01", "m02", "m03", "m05", "m06", "m08", "m11", "m12", "m13", "m14"})

        data = loads_strict_json(
            (ROOT / "machines" / "m01" / "bench-prototype-pack.json").read_text(encoding="utf-8"),
            source="machines/m01/bench-prototype-pack.json",
        )

        # Wrong machine_id
        bad_id = copy.deepcopy(data)
        bad_id["machine_id"] = "m99"
        with self.assertRaises(SchemaValidationError) as ctx:
            validate_bench_pack_common(bad_id, machine_id="m01")
        self.assertIn("m01:", str(ctx.exception))

        # Missing protective function
        bad_prot = copy.deepcopy(data)
        bad_prot["bench_test_protocol"][0]["maps_to_protective_function"] = None
        with self.assertRaises(SchemaValidationError):
            validate_bench_pack_common(bad_prot, machine_id="m01")

        # Tampered fastener_joints hardware_status
        bad_fj = copy.deepcopy(data)
        bad_fj["structural_and_drive_calculations"]["fastener_joints"][0]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_bench_pack_common(bad_fj, machine_id="m01")

        # Deeply nested hardware_status tampering
        bad_nested = copy.deepcopy(data)
        bad_nested["structural_and_drive_calculations"]["bridge_rails_and_corexy_drive"]["hardware_status"] = "measured"
        with self.assertRaises(SchemaValidationError):
            validate_bench_pack_common(bad_nested, machine_id="m01")

        # Stale pack detection against fresh builder reports differing top-level section
        stale = copy.deepcopy(data)
        stale["display_name"] = "Stale Name"
        with self.assertRaises(SchemaValidationError) as stale_ctx:
            validate_bench_pack_common(stale, machine_id="m01", root=ROOT, builder=lambda _r: data)
        self.assertIn("display_name", str(stale_ctx.exception))

        # Host-path leak in finalize_bench_pack_markdown must fail
        with self.assertRaises(SchemaValidationError):
            finalize_bench_pack_markdown(["# Bad", "/workspace/diaper-changing-machines/secret"], code="M01")

        # write_bench_pack_files round-trip into isolated tempdir (without double-building)
        build_calls = {"n": 0}

        def _fake_builder(_r):
            build_calls["n"] += 1
            return copy.deepcopy(data)

        with tempfile.TemporaryDirectory() as td:
            td_root = Path(td)
            written = write_bench_pack_files(
                machine_id="m01",
                code="M01",
                builder=_fake_builder,
                validator=lambda p, r: validate_bench_pack_common(p, machine_id="m01", root=r, builder=_fake_builder),
                renderer=lambda _p: finalize_bench_pack_markdown(["# M01 Test Dossier", ""], code="M01"),
                root=td_root,
            )
            self.assertEqual(build_calls["n"], 1)
            self.assertEqual(written["machine_id"], "m01")
            self.assertTrue((td_root / "machines" / "m01" / "bench-prototype-pack.json").is_file())
            self.assertTrue((td_root / "docs" / "M01_BENCH_PROTOTYPE.md").is_file())


if __name__ == "__main__":
    unittest.main()
