"""MuJoCo 4.1.0 tests for floating-base Home-Use stability & M05 wall-anchor probes."""

from __future__ import annotations

from pathlib import Path

from diaper_machines.sim.home_scenarios import (
    run_floating_base_stability_probe,
    run_wall_anchor_probe_m05,
)

ROOT = Path(__file__).resolve().parents[2]


def test_m14_and_m11_pass_floating_base_home_stability_and_edge_lean():
    for mid in ("m14", "m11"):
        res = run_floating_base_stability_probe(mid, phantom_size="toddler_p95", root=ROOT)
        assert res["finite"] is True
        assert res["stability_scope"] == "floating_base_home_sim"
        assert res["edge_lean_pass"] is True
        assert res["edge_lean_max_tilt_deg"] < 3.0
        assert res["slide_threshold_n"] >= 100.0
        assert res["tip_threshold_n"] >= 150.0
        # Pure geometric tip on high-grip floor should be >= smooth-floor slide (or very close for tall frames)
        assert res["tip_threshold_n"] >= 0.85 * res["slide_threshold_n"]


def test_m06_splayed_legs_and_foldout_outriggers_pass_tier_a_tip_stability():
    res = run_floating_base_stability_probe("m06", phantom_size="toddler_p95", root=ROOT)
    assert res["finite"] is True
    assert res["stability_scope"] == "floating_base_home_sim"
    assert res["edge_lean_pass"] is True
    assert res["edge_lean_max_tilt_deg"] < 3.0
    # Wave 11 splayed legs + fold-out telescoping Y-outriggers lift all 4 directions above 100 N Tier A gate
    assert res["tip_threshold_n"] >= 100.0
    assert all(val >= 100.0 for val in res["per_direction_tip_n"].values())


def test_m05_wall_stud_french_cleat_probe_matches_static_vertical_equilibrium():
    res = run_wall_anchor_probe_m05(phantom_size="toddler_p95", root=ROOT)
    assert res["finite"] is True
    assert res["stability_scope"] == "wall_stud_french_cleat_sim"
    assert res["edge_lean_pass"] is True
    assert res["total_vertical_shear_n"] > 500.0
    assert res["upper_cleat_pullout_n"] > 200.0
    # Floor is disabled under wall-mounted M05 so weld vertical shear matches analytic weight + 100 N lean within 2%
    assert res["shear_equilibrium_error_pct"] <= 2.0


def test_m01_and_m03_pass_floating_base_tier_b_residential_stability(sim_mjcf_cache):
    for mid in ("m01", "m03"):
        res = run_floating_base_stability_probe(mid, phantom_size="toddler_p95", root=ROOT, asset=sim_mjcf_cache(mid))
        assert res["finite"] is True
        assert res["stability_scope"] == "floating_base_home_sim"
        assert res["edge_lean_pass"] is True
        assert res["edge_lean_max_tilt_deg"] < 3.0
        assert res["tip_threshold_n"] >= 100.0
        assert res["slide_threshold_n"] >= 100.0


def test_commercial_machines_report_not_home_class():
    for mid in ("m04", "m07", "m10"):
        res = run_floating_base_stability_probe(mid, root=ROOT)
        assert res["stability_scope"] == "not_home_class"
        assert res["tip_threshold_n"] is None
