"""MuJoCo 4.1.0 non-mutating virtual bench-rig rehearsal tests for all 10 residential bench-pack machines (M01, M02, M03, M05, M06, M08, M11, M12, M13, M14)."""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.sim.bench_rig_sim import FLAGSHIP_RIG_MACHINES, run_machine_bench_rig_rehearsal

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize("mid", FLAGSHIP_RIG_MACHINES)
def test_virtual_bench_rig_rehearsals_pass_and_stay_unmeasured(mid: str, sim_mjcf_cache):
    asset = sim_mjcf_cache(mid)
    res = run_machine_bench_rig_rehearsal(mid, root=ROOT, asset=asset)
    assert res["machine_id"] == mid
    assert res["model_xml_unmutated"] is True
    assert res["simulation_rehearsal_only"] is True
    assert res["hardware_status"] == "unmeasured"
    assert res["overall_rehearsal_status"] == "pass", f"Rehearsal failed for {mid}: {res}"

    r1 = res["rehearsals"]["btp_01_pinch_breakaway"]
    r2 = res["rehearsals"]["btp_02_power_loss_retract"]
    r3 = res["rehearsals"]["btp_07_08_proof_load_557n"]

    for rec in (r1, r2, r3):
        assert rec["rehearsal_status"] == "pass"
        assert rec["simulation_rehearsal_only"] is True
        assert rec["hardware_status"] == "unmeasured"
        assert rec["bench_measurements"] == []

    if mid in ("m11", "m12", "m13", "m01", "m03"):
        assert r1["has_magnetic_breakaway"] is True
        assert r1["sim_breakaway_tripped"] is True
    else:
        assert r1["has_magnetic_breakaway"] is False
        assert r1["sim_peak_anvil_contact_n"] <= 65.0

    assert r2["sim_90pct_retract_time_s"] <= r2["target_max_retract_time_s"]
    assert r3["applied_total_vertical_load_n"] == pytest.approx(557.0, abs=0.5)
    assert r3["sim_max_chassis_tilt_deg"] < 3.0
    assert r3["sim_max_horizontal_slip_mm"] < 5.0
    if mid == "m05":
        assert r3["wall_mount_proof_mode"] == "french_cleat_wall_stud_weld"
        assert r3["shear_equilibrium_error_pct"] <= 2.5
