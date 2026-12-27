"""Unit and parity tests for core B-Rep collision engine, adaptive trajectories,
analytical mechanism synthesizers, and strict Pydantic parameter validation."""

from __future__ import annotations

import json
import math

import cadquery as cq
import pytest
from pydantic import ValidationError

from diaper_machines.core.collisions import ShapeCache, check_assembly_connectivity, validate_assembly_pose
from diaper_machines.core.params import (
    AssemblyGraph,
    ContactRule,
    KeepOutZone,
    MachinePose,
    MotionPhase,
    PartNode,
    make_location,
    project_root,
)
from diaper_machines.core.registry import get_builder
from diaper_machines.core.trajectory import subdivide_motion_cycle
from diaper_machines.subsystems.mechanisms import (
    ContinuumTendonSegment,
    FourBarSynthesizer,
    GasStrutBalancer,
    GenevaIndexer,
    OrbitalCArmDrive,
)


def _sample_graph(*, colliding: bool) -> AssemblyGraph:
    box = cq.Workplane("XY").box(20.0, 20.0, 20.0).val()
    parts = [
        PartNode("base_a", box, make_location((0.0, 0.0, 10.0)), "stock", "aluminum_6061", "base a", moving=False),
        PartNode("base_b", box, make_location((20.0, 0.0, 10.0)), "stock", "aluminum_6061", "base b touching", moving=False),
        PartNode("far_static", box, make_location((200.0, 200.0, 10.0)), "stock", "aluminum_6061", "far", moving=False),
        PartNode(
            "slider",
            box,
            make_location((10.0 if colliding else 50.0, 0.0, 10.0)),
            "printable-study",
            "pom_acetal",
            "moving slider",
            moving=True,
        ),
    ]
    keepout = KeepOutZone(
        name="head_test",
        shape=box,
        location=make_location((0.0, 80.0, 10.0)),
        zone_type="head",
        min_clearance_mm=15.0,
    )
    return AssemblyGraph(
        machine_id="test",
        diaper_mode="standard_tabbed",
        parts=parts,
        intentional_contacts=[ContactRule("base_a", "base_b", "mating")],
        keepout_zones=[keepout],
        pose=MachinePose(phase="test", t=0.0),
    )


def test_aabb_pruned_matches_brute_force_parity_pass_and_fail():
    for colliding in (False, True):
        graph = _sample_graph(colliding=colliding)
        pruned = validate_assembly_pose(graph, min_clearance_mm=2.0, cache=ShapeCache(), brute_force=False)
        brute = validate_assembly_pose(graph, min_clearance_mm=2.0, cache=ShapeCache(), brute_force=True)
        assert pruned["status"] == brute["status"]
        assert pruned["status"] == ("fail" if colliding else "pass")
        pruned_pairs = sorted((f["check"], tuple(f.get("parts", ()))) for f in pruned["failures"])
        brute_pairs = sorted((f["check"], tuple(f.get("parts", ()))) for f in brute["failures"])
        assert pruned_pairs == brute_pairs
        assert pruned["min_moving_clearance_mm"] == brute["min_moving_clearance_mm"]
        assert pruned["keepout_clearances"] == brute["keepout_clearances"]
        assert pruned["pruned_pairs"] > 0
        assert brute["pruned_pairs"] == 0

    # Rotated thin bar: AABB-pruned min_moving_clearance_mm must match brute-force exact B-Rep distance!
    box = cq.Workplane("XY").box(20.0, 20.0, 20.0).val()
    bar = cq.Workplane("XY").box(100.0, 4.0, 4.0).val()
    g_rot = AssemblyGraph(
        machine_id="test_rot",
        diaper_mode="standard_tabbed",
        parts=[
            PartNode("target", box, make_location((50.0, 50.0, 0.0)), "stock", "steel", "target", moving=False),
            PartNode("bar", bar, make_location((0.0, 0.0, 0.0), rot_axis=(0.0, 0.0, 1.0), rot_deg=-45.0), "stock", "steel", "bar", moving=True),
        ],
    )
    rp = validate_assembly_pose(g_rot, min_clearance_mm=2.0, cache=ShapeCache(), brute_force=False)
    rb = validate_assembly_pose(g_rot, min_clearance_mm=2.0, cache=ShapeCache(), brute_force=True)
    assert rp["min_moving_clearance_mm"] == rb["min_moving_clearance_mm"]


def test_shapecache_detects_dynamic_shape_change_at_same_location():
    sc = ShapeCache()
    target = cq.Workplane("XY").box(20.0, 20.0, 20.0).val()
    rod_short = cq.Workplane("XY").box(40.0, 10.0, 10.0).val()
    rod_long = cq.Workplane("XY").box(120.0, 10.0, 10.0).val()

    g1 = AssemblyGraph(
        machine_id="dyn",
        diaper_mode="standard_tabbed",
        parts=[
            PartNode("target", target, make_location((50.0, 0.0, 0.0)), "stock", "steel", "t", moving=False),
            PartNode("dyn_rod", rod_short, make_location((0.0, 0.0, 0.0)), "stock", "steel", "r", moving=True),
        ],
        pose=MachinePose("p1", 0.0),
    )
    g2 = AssemblyGraph(
        machine_id="dyn",
        diaper_mode="standard_tabbed",
        parts=[
            PartNode("target", target, make_location((50.0, 0.0, 0.0)), "stock", "steel", "t", moving=False),
            PartNode("dyn_rod", rod_long, make_location((0.0, 0.0, 0.0)), "stock", "steel", "r", moving=True),
        ],
        pose=MachinePose("p2", 1.0),
    )
    r1 = validate_assembly_pose(g1, min_clearance_mm=2.0, cache=sc)
    r2 = validate_assembly_pose(g2, min_clearance_mm=2.0, cache=sc)
    assert r1["status"] == "pass"
    assert r2["status"] == "fail"
    assert any(f["check"] == "solid_interference" and f["overlap_mm3"] > 1000.0 for f in r2["failures"])


def test_adaptive_trajectory_subdivision_thresholds_and_budget_cap():
    phases = [
        MotionPhase("p1", {"x_mm": 0.0, "rot_deg": 0.0, "lift_z_mm": 0.0}, {"x_mm": 100.0, "rot_deg": 0.0, "lift_z_mm": 0.0}),
        MotionPhase("p2", {"x_mm": 100.0, "rot_deg": 0.0, "lift_z_mm": 0.0}, {"x_mm": 100.0, "rot_deg": 60.0, "lift_z_mm": 0.0}),
        MotionPhase("p3", {"x_mm": 100.0, "rot_deg": 60.0, "lift_z_mm": 0.0}, {"x_mm": 100.0, "rot_deg": 60.0, "lift_z_mm": 50.0}),
    ]
    poses, meta = subdivide_motion_cycle(phases, max_samples=100)
    # p1: 100/20=5 intervals, p2: 60/15=4 intervals, p3 (lift): 50/5=10 intervals -> 19 intervals -> 20 poses
    assert not meta["budget_capped"]
    assert meta["per_phase_intervals"] == {"p1": 5, "p2": 4, "p3": 10}
    assert len(poses) == 20

    # Budget cap keeps deterministic total <= max_samples and retains every phase boundary
    capped_poses, capped_meta = subdivide_motion_cycle(phases, max_samples=10)
    assert capped_meta["budget_capped"]
    assert len(capped_poses) == 10
    assert capped_poses[0].dof_values == {"lift_z_mm": 0.0, "rot_deg": 0.0, "x_mm": 0.0}
    assert capped_poses[-1].dof_values == {"lift_z_mm": 50.0, "rot_deg": 60.0, "x_mm": 100.0}

    # Discontinuous phase start boundaries MUST NOT be dropped
    disc = [
        MotionPhase("a", {"x_mm": 0.0}, {"x_mm": 10.0}),
        MotionPhase("b", {"x_mm": 50.0}, {"x_mm": 60.0}),
    ]
    dposes, dmeta = subdivide_motion_cycle(disc, max_samples=20)
    assert dmeta["discontinuous_phase_junctions"] == 1
    assert any(p.phase == "b" and p.t == 0.0 and p.dof_values["x_mm"] == 50.0 for p in dposes)


def test_four_bar_synthesizer_grashof_and_transmission_angle():
    good = FourBarSynthesizer(240.0, 72.0, 205.0, 155.0)
    rep = good.analyze_stroke(40.0, 95.0, min_transmission_deg=40.0)
    assert rep["status"] == "pass"
    assert rep["grashof"]["is_grashof"] is True
    assert rep["grashof"]["classification"] == "crank_rocker"
    assert rep["min_transmission_angle_deg"] >= 40.0
    assert rep["max_transmission_angle_deg"] <= 140.0
    assert rep["swept_2d_area_mm2"] > 0.0

    # Non-Grashof / poor transmission angle linkage must fail
    bad = FourBarSynthesizer(280.0, 150.0, 140.0, 110.0)
    bad_rep = bad.analyze_stroke(10.0, 80.0, min_transmission_deg=40.0)
    assert bad_rep["status"] == "fail"
    assert any(f["check"] in ("four_bar_grashof", "four_bar_transmission_angle", "four_bar_assembly") for f in bad_rep["failures"])


def test_geneva_indexer_dwell_ratio_and_solid():
    gen = GenevaIndexer(slots=4, center_distance_mm=160.0, pin_diameter_mm=14.0, slot_clearance_mm=0.4)
    prof = gen.kinematic_profile()
    assert abs(prof["dwell_ratio"] - 0.75) < 1e-6
    assert abs(prof["index_angle_deg"] - 90.0) < 1e-6
    assert prof["peak_velocity_ratio"] > 0.0
    assert prof["peak_accel_ratio"] > 0.0
    wheel = gen.build_wheel_solid()
    assert wheel.isValid() and len(wheel.Solids()) == 1 and wheel.Volume() > 0.0


def test_gas_strut_balancer_optimal_and_overloaded_failure():
    # Real M05 B-Rep table mass/CG where cg_normal is negative (-10.1 mm): gas struts must achieve genuine over-center detent!
    bal = GasStrutBalancer(
        table_mass_kg=8.0,
        cg_radius_mm=267.4,
        cg_normal_mm=-10.1,
        handle_radius_mm=520.0,
        wall_anchor_yz_mm=(-15.0, -180.0),
        table_anchor_rh_mm=(260.0, -12.0),
        num_struts=2,
        strut_min_length_mm=240.0,
        strut_max_length_mm=540.0,
    )
    rep = bal.solve_and_verify(max_handle_effort_n=25.0)
    assert rep["status"] == "pass"
    assert rep["max_handle_effort_n"] <= 10.0
    assert rep["has_overcenter_stow_detent"] is True
    assert rep["stow_detent_torque_nm"] < -0.5

    # Deliberately underpowered explicit gas force must fail handle effort cap
    weak = GasStrutBalancer(
        table_mass_kg=8.0,
        cg_radius_mm=267.4,
        cg_normal_mm=-10.1,
        handle_radius_mm=520.0,
        wall_anchor_yz_mm=(-15.0, -180.0),
        table_anchor_rh_mm=(260.0, -12.0),
        num_struts=2,
        strut_min_length_mm=240.0,
        strut_max_length_mm=540.0,
        force_per_strut_n=15.0,
    )
    weak_rep = weak.solve_and_verify(max_handle_effort_n=25.0)
    assert weak_rep["status"] == "fail"
    assert any(f["check"] == "gas_strut_handle_effort" for f in weak_rep["failures"])


def test_wave2_kinematics_helpers_carm_and_continuum():
    carm = OrbitalCArmDrive(arc_radius_mm=420.0, arc_span_deg=130.0)
    x, y, z = carm.end_effector_pose(30.0, 20.0)
    assert abs(math.hypot(x, z) - 400.0) < 1e-6
    assert y == 0.0

    seg = ContinuumTendonSegment(length_mm=180.0, tendon_pitch_radius_mm=16.0)
    lengths = seg.tendon_lengths_mm(45.0, 0.0)
    assert len(lengths) == 3
    assert abs(sum(lengths) / 3.0 - 180.0) < 1e-3


@pytest.mark.parametrize("mid", ["m11", "m01", "m08", "m05"])
def test_strict_pydantic_parameters_reject_invalid_inputs(mid: str):
    root = project_root()
    builder = get_builder(mid)
    for bad_patch in (
        {"unknown_key": 1.0},
        {"minimum_clearance_mm": float("nan")},
        {"minimum_clearance_mm": "2.0"},
        {"max_trajectory_samples": True},
        {"diaper_mode": "unsupported_mode"},
    ):
        with pytest.raises(ValidationError):
            builder.load_params(root, bad_patch)


def test_connectivity_checker_handles_single_and_disconnected_assemblies_json_safely():
    box = cq.Workplane("XY").box(10.0, 10.0, 10.0).val()
    g_single = AssemblyGraph(
        machine_id="single",
        diaper_mode="standard_tabbed",
        parts=[PartNode("only_part", box, make_location((0.0, 0.0, 5.0)), "stock", "steel", "single")],
    )
    c_single = check_assembly_connectivity(g_single, max_gap_mm=2.5)
    assert c_single["status"] == "pass"
    assert c_single["component_count"] == 1
    assert c_single["isolated_parts"] == []
    json.dumps(c_single, allow_nan=False)

    g_disc = AssemblyGraph(
        machine_id="disc",
        diaper_mode="standard_tabbed",
        parts=[
            PartNode("a", box, make_location((0.0, 0.0, 5.0)), "stock", "steel", "a"),
            PartNode("b", box, make_location((11.0, 0.0, 5.0)), "stock", "steel", "b"),
            PartNode("c", box, make_location((50.0, 0.0, 5.0)), "stock", "steel", "c"),
        ],
    )
    c_disc = check_assembly_connectivity(g_disc, max_gap_mm=2.5)
    assert c_disc["status"] == "fail"
    assert c_disc["component_count"] == 2
    assert c_disc["isolated_parts"] == [{"part": "c", "nearest_gap_mm": 29.0, "nearest_part": "b"}]
    json.dumps(c_disc, allow_nan=False)


def test_aabb_of_shape_ignores_occt_triangulation_deflection_padding():
    """Regression test: tessellating a cached cylindrical B-Rep solid must never inflate aabb_of_shape."""
    from diaper_machines.core.collisions import aabb_of_shape
    from diaper_machines.subsystems._geom import pocketed_disc

    disc = pocketed_disc(1120.0, 90.0, skin_t_mm=10.0, rim_mm=110.0, hub_r_mm=190.0, n_sectors=8, spoke_w_mm=56.0)
    bb_before = aabb_of_shape(disc)
    disc.tessellate(0.8)
    bb_after = aabb_of_shape(disc)
    assert abs(bb_before[2] - (-45.0)) < 1e-3
    assert abs(bb_after[2] - (-45.0)) < 1e-3
    assert abs(bb_after[5] - 45.0) < 1e-3
    assert abs(bb_after[0] - (-1120.0)) < 1e-3
    assert abs(bb_after[3] - 1120.0) < 1e-3
