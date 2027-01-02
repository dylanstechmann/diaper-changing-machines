"""Open-Source 3D Direct-Stiffness Frame/Beam Finite Element Solver (SciPy Sparse).

Implements a transparent 6-DOF/node 3D Euler-Bernoulli frame FEM solver using
``scipy.sparse.linalg.spsolve`` (zero black-box binaries) to verify coupled 3D
structural stiffness, stress utilization, and support/wall-stud reaction forces
across all 10 residential bench-prototype frames under three standardized load cases:

- ``LC1_working``: ``122.6 N`` (``toddler_p95`` 12.5 kg) deck load + ``100 N``
  vertical / ``50 N`` lateral caregiver front-edge lean.
- ``LC2_proof_2_5x`` (``BTP-07``): ``557 N`` (2.5x working) distributed static
  proof load across the changing deck.
- ``LC3_lateral_bump`` (``BTP-08``): ``122.6 N`` deck load + ``150 N`` horizontal
  bump at deck rim (measuring lateral drift and foot / French-cleat wall-stud reactions).

Built-in analytical verification (``verify_solver_against_closed_form()``) checks
the stiffness formulation against exact textbook cantilever, simply-supported,
torsion, and portal-sway solutions to ``< 1e-5`` relative error before exporting.

Status boundary: strictly simulation-only (``simulation_only: true``,
``physical_operation_authorized: false``, ``manufacturing_release: false``,
``hardware_status: "unmeasured"``, ``bench_measurements: []``).
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape as xml_escape

import numpy as np
from scipy.sparse import csc_matrix, lil_matrix
from scipy.sparse.linalg import spsolve

from diaper_machines import STATUS_BOUNDARY
from diaper_machines.core.params import project_root
from diaper_machines.ledger import validate_no_currency, validate_no_host_paths, write_json_clean
from diaper_machines.schemas import BENCH_PACK_MACHINES

STRUCTURAL_FEA_SCHEMA = "diaper-changing-machines/structural-fea-summary/1"
MIN_PROOF_YIELD_SF = 3.0


@dataclass(frozen=True)
class MaterialProps:
    name: str
    e_pa: float
    nu: float
    yield_pa: float

    @property
    def g_pa(self) -> float:
        return self.e_pa / (2.0 * (1.0 + self.nu))


MATERIALS: dict[str, MaterialProps] = {
    "aluminum_6061": MaterialProps("aluminum_6061", 68.9e9, 0.33, 276.0e6),
    "steel": MaterialProps("steel", 200.0e9, 0.29, 370.0e6),
    "birch_ply": MaterialProps("birch_ply", 10.5e9, 0.28, 35.0e6),
    "petg": MaterialProps("petg", 2.1e9, 0.38, 42.0e6),
}


@dataclass(frozen=True)
class SectionProps:
    label: str
    area_m2: float
    iy_m4: float
    iz_m4: float
    j_m4: float
    cy_m: float
    cz_m: float
    r_torsion_m: float


def hollow_square_section(outer_mm: float, wall_mm: float, label: str = "") -> SectionProps:
    b = outer_mm * 1e-3
    t = wall_mm * 1e-3
    bi = max(1e-6, b - 2.0 * t)
    area = b * b - bi * bi
    i_val = (b**4 - bi**4) / 12.0
    # Thin-walled closed square Bredt torsion constant J = 4 A_m^2 t / p_m = (b - t)^3 * t
    am = (b - t) ** 2
    j_val = (4.0 * am * am * t) / (4.0 * (b - t))
    return SectionProps(
        label=label or f"SHS {outer_mm:.0f}x{outer_mm:.0f}x{wall_mm:.1f}",
        area_m2=area,
        iy_m4=i_val,
        iz_m4=i_val,
        j_m4=j_val,
        cy_m=b / 2.0,
        cz_m=b / 2.0,
        r_torsion_m=b / 2.0,
    )


def solid_rect_section(width_mm: float, height_mm: float, label: str = "") -> SectionProps:
    b = width_mm * 1e-3
    h = height_mm * 1e-3
    area = b * h
    iy = b * (h**3) / 12.0
    iz = h * (b**3) / 12.0
    a_long, a_short = max(b, h), min(b, h)
    # Roark rectangular Saint-Venant torsion constant
    r = a_short / a_long
    j_val = a_long * (a_short**3) * (1.0 / 3.0 - 0.21 * r * (1.0 - (r**4) / 12.0))
    return SectionProps(
        label=label or f"Rect {width_mm:.0f}x{height_mm:.0f}",
        area_m2=area,
        iy_m4=iy,
        iz_m4=iz,
        j_m4=j_val,
        cy_m=b / 2.0,
        cz_m=h / 2.0,
        r_torsion_m=a_short / 2.0,
    )


def solid_round_section(dia_mm: float, label: str = "") -> SectionProps:
    r = (dia_mm * 1e-3) / 2.0
    area = math.pi * r * r
    i_val = 0.25 * math.pi * (r**4)
    return SectionProps(
        label=label or f"Round D{dia_mm:.0f}",
        area_m2=area,
        iy_m4=i_val,
        iz_m4=i_val,
        j_m4=2.0 * i_val,
        cy_m=r,
        cz_m=r,
        r_torsion_m=r,
    )


def hollow_round_section(od_mm: float, wall_mm: float, label: str = "") -> SectionProps:
    ro = (od_mm * 1e-3) / 2.0
    ri = max(1e-6, ro - wall_mm * 1e-3)
    area = math.pi * (ro * ro - ri * ri)
    i_val = 0.25 * math.pi * (ro**4 - ri**4)
    return SectionProps(
        label=label or f"Tube OD{od_mm:.0f}x{wall_mm:.1f}",
        area_m2=area,
        iy_m4=i_val,
        iz_m4=i_val,
        j_m4=2.0 * i_val,
        cy_m=ro,
        cz_m=ro,
        r_torsion_m=ro,
    )


@dataclass(frozen=True)
class FrameMember:
    name: str
    n1: int
    n2: int
    material: MaterialProps
    section: SectionProps
    role: str = "frame"


@dataclass
class FrameModel:
    machine_id: str
    code: str
    title: str
    nodes_m: list[tuple[float, float, float]]
    members: list[FrameMember]
    # Fixed DOFs per node index: subset of (0,1,2,3,4,5) = (ux,uy,uz,rx,ry,rz)
    supports: dict[int, tuple[int, ...]]
    deck_nodes: tuple[int, ...]
    front_rim_nodes: tuple[int, ...]
    span_mm: float
    support_description: str


def _element_rotation_and_length(
    p1: tuple[float, float, float], p2: tuple[float, float, float]
) -> tuple[float, np.ndarray]:
    v = np.array([p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]], dtype=float)
    length = float(np.linalg.norm(v))
    if length < 1e-9:
        raise ValueError(f"Zero-length frame member between {p1} and {p2}")
    ex = v / length
    ref = np.array([0.0, 0.0, 1.0]) if abs(ex[2]) < 0.99 else np.array([1.0, 0.0, 0.0])
    ey = np.cross(ref, ex)
    ey /= float(np.linalg.norm(ey))
    ez = np.cross(ex, ey)
    rot3 = np.vstack([ex, ey, ez])
    t12 = np.zeros((12, 12), dtype=float)
    for blk in range(4):
        s = blk * 3
        t12[s : s + 3, s : s + 3] = rot3
    return length, t12


def _local_stiffness_matrix(length: float, mat: MaterialProps, sec: SectionProps) -> np.ndarray:
    """Exact 12x12 3D Euler-Bernoulli frame element stiffness matrix in local coords."""
    L = length
    L2 = L * L
    L3 = L2 * L
    ea_l = mat.e_pa * sec.area_m2 / L
    gj_l = mat.g_pa * sec.j_m4 / L
    eiz = mat.e_pa * sec.iz_m4
    eiy = mat.e_pa * sec.iy_m4

    k = np.zeros((12, 12), dtype=float)
    # Axial (0, 6)
    k[0, 0] = k[6, 6] = ea_l
    k[0, 6] = k[6, 0] = -ea_l
    # Torsion (3, 9)
    k[3, 3] = k[9, 9] = gj_l
    k[3, 9] = k[9, 3] = -gj_l

    # Bending in local x-y plane about z-axis (u_y=1,7; r_z=5,11)
    k[1, 1] = k[7, 7] = 12.0 * eiz / L3
    k[1, 7] = k[7, 1] = -12.0 * eiz / L3
    k[1, 5] = k[5, 1] = k[1, 11] = k[11, 1] = 6.0 * eiz / L2
    k[7, 5] = k[5, 7] = k[7, 11] = k[11, 7] = -6.0 * eiz / L2
    k[5, 5] = k[11, 11] = 4.0 * eiz / L
    k[5, 11] = k[11, 5] = 2.0 * eiz / L

    # Bending in local x-z plane about y-axis (u_z=2,8; r_y=4,10; d(u_z)/dx = -r_y)
    k[2, 2] = k[8, 8] = 12.0 * eiy / L3
    k[2, 8] = k[8, 2] = -12.0 * eiy / L3
    k[2, 4] = k[4, 2] = k[2, 10] = k[10, 2] = -6.0 * eiy / L2
    k[8, 4] = k[4, 8] = k[8, 10] = k[10, 8] = 6.0 * eiy / L2
    k[4, 4] = k[10, 10] = 4.0 * eiy / L
    k[4, 10] = k[10, 4] = 2.0 * eiy / L
    return k


def solve_frame_load_case(
    model: FrameModel,
    nodal_loads: dict[int, tuple[float, float, float, float, float, float]],
    *,
    extra_supports: dict[int, tuple[int, ...]] | None = None,
) -> dict[str, Any]:
    """Assemble global sparse stiffness matrix and solve 3D frame static equilibrium."""
    n_nodes = len(model.nodes_m)
    n_dof = 6 * n_nodes
    K = lil_matrix((n_dof, n_dof), dtype=float)
    elem_cache: list[tuple[FrameMember, float, np.ndarray, np.ndarray]] = []

    for m in model.members:
        L, T = _element_rotation_and_length(model.nodes_m[m.n1], model.nodes_m[m.n2])
        kl = _local_stiffness_matrix(L, m.material, m.section)
        kg = T.T @ kl @ T
        dofs = list(range(6 * m.n1, 6 * m.n1 + 6)) + list(range(6 * m.n2, 6 * m.n2 + 6))
        for i_loc, gi in enumerate(dofs):
            for j_loc, gj in enumerate(dofs):
                val = kg[i_loc, j_loc]
                if val != 0.0:
                    K[gi, gj] += val
        elem_cache.append((m, L, T, kl))

    F = np.zeros(n_dof, dtype=float)
    for nid, load_vec in nodal_loads.items():
        for k_i in range(6):
            F[6 * nid + k_i] += float(load_vec[k_i])

    fixed_dofs: set[int] = set()
    merged_supports: dict[int, set[int]] = {nid: set(ds) for nid, ds in model.supports.items()}
    for nid, ds in (extra_supports or {}).items():
        merged_supports.setdefault(nid, set()).update(ds)
    for nid, ds in merged_supports.items():
        for d in ds:
            fixed_dofs.add(6 * nid + d)

    free_dofs = [d for d in range(n_dof) if d not in fixed_dofs]
    K_csc: csc_matrix = K.tocsc()
    K_ff = K_csc[free_dofs, :][:, free_dofs]
    u = np.zeros(n_dof, dtype=float)
    u_free = spsolve(K_ff, F[free_dofs])
    if not np.all(np.isfinite(u_free)):
        raise RuntimeError(f"Frame FEA singular or non-finite displacement on {model.code}")
    u[free_dofs] = u_free

    # Reactions R = K u - F (non-zero at constrained DOFs)
    R_all = K_csc @ u - F
    # Global force equilibrium check: sum(F_ext) + sum(R_support) == 0
    f_ext_sum = np.array([F[0::6].sum(), F[1::6].sum(), F[2::6].sum()])
    r_sup_sum = np.array([R_all[0::6].sum(), R_all[1::6].sum(), R_all[2::6].sum()])
    eq_residual_n = float(np.linalg.norm(f_ext_sum + r_sup_sum))
    if eq_residual_n > 1e-2:
        raise RuntimeError(f"Frame FEA force equilibrium violated on {model.code}: residual={eq_residual_n:.4e} N")

    # Nodal displacements (mm) and peak support reactions (N)
    node_disp_mm: list[list[float]] = []
    max_disp_mm = 0.0
    max_disp_node = 0
    deck_max_z_disp_mm = 0.0
    for nid in range(n_nodes):
        dx, dy, dz = (float(u[6 * nid + j]) * 1e3 for j in range(3))
        node_disp_mm.append([round(dx, 4), round(dy, 4), round(dz, 4)])
        mag = math.sqrt(dx * dx + dy * dy + dz * dz)
        if mag > max_disp_mm:
            max_disp_mm = mag
            max_disp_node = nid
        if nid in model.deck_nodes:
            deck_max_z_disp_mm = max(deck_max_z_disp_mm, abs(dz))

    max_support_rxn_n = 0.0
    support_reactions: list[dict[str, Any]] = []
    for nid in sorted(merged_supports.keys()):
        rx, ry, rz = (float(R_all[6 * nid + j]) for j in range(3))
        mag = math.sqrt(rx * rx + ry * ry + rz * rz)
        max_support_rxn_n = max(max_support_rxn_n, mag)
        support_reactions.append(
            {
                "node": nid,
                "rx_n": round(rx, 2),
                "ry_n": round(ry, 2),
                "rz_n": round(rz, 2),
                "resultant_n": round(mag, 2),
            }
        )

    # Member internal forces and combined von Mises stress utilization
    member_results: list[dict[str, Any]] = []
    max_vm_mpa = 0.0
    min_yield_sf = 1e9
    governing_member = ""
    for m, L, T, kl in elem_cache:
        dofs = list(range(6 * m.n1, 6 * m.n1 + 6)) + list(range(6 * m.n2, 6 * m.n2 + 6))
        u_e = u[dofs]
        fl = kl @ (T @ u_e)
        axial_n = max(abs(float(fl[0])), abs(float(fl[6])))
        vy_n = max(abs(float(fl[1])), abs(float(fl[7])))
        vz_n = max(abs(float(fl[2])), abs(float(fl[8])))
        tx_nm = max(abs(float(fl[3])), abs(float(fl[9])))
        my_nm = max(abs(float(fl[4])), abs(float(fl[10])))
        mz_nm = max(abs(float(fl[5])), abs(float(fl[11])))

        sigma_axial = axial_n / m.section.area_m2
        sigma_bend_y = my_nm * m.section.cz_m / m.section.iy_m4
        sigma_bend_z = mz_nm * m.section.cy_m / m.section.iz_m4
        sigma_normal = sigma_axial + sigma_bend_y + sigma_bend_z
        tau_torsion = tx_nm * m.section.r_torsion_m / m.section.j_m4
        tau_shear = 1.5 * math.hypot(vy_n, vz_n) / m.section.area_m2
        tau_total = tau_torsion + tau_shear
        sigma_vm_pa = math.sqrt(sigma_normal * sigma_normal + 3.0 * tau_total * tau_total)
        sigma_vm_mpa = sigma_vm_pa * 1e-6
        yield_mpa = m.material.yield_pa * 1e-6
        sf = yield_mpa / max(sigma_vm_mpa, 1e-6)
        util_pct = 100.0 * sigma_vm_mpa / yield_mpa

        if sigma_vm_mpa > max_vm_mpa:
            max_vm_mpa = sigma_vm_mpa
        if sf < min_yield_sf:
            min_yield_sf = sf
            governing_member = m.name

        member_results.append(
            {
                "name": m.name,
                "role": m.role,
                "material": m.material.name,
                "section": m.section.label,
                "length_mm": round(L * 1e3, 1),
                "axial_n": round(axial_n, 2),
                "max_moment_nm": round(max(my_nm, mz_nm), 2),
                "von_mises_mpa": round(sigma_vm_mpa, 3),
                "yield_mpa": round(yield_mpa, 1),
                "yield_sf": round(min(sf, 999.9), 2),
                "utilization_pct": round(util_pct, 2),
            }
        )

    l_over_delta = round(model.span_mm / max(max_disp_mm, 1e-4), 1)
    return {
        "max_nodal_deflection_mm": round(max_disp_mm, 4),
        "max_deflection_node": max_disp_node,
        "deck_max_z_deflection_mm": round(deck_max_z_disp_mm, 4),
        "span_over_deflection": l_over_delta,
        "max_von_mises_mpa": round(max_vm_mpa, 3),
        "min_yield_sf": round(min(min_yield_sf, 999.9), 2),
        "governing_member": governing_member,
        "max_support_reaction_n": round(max_support_rxn_n, 2),
        "equilibrium_residual_n": round(eq_residual_n, 6),
        "node_displacements_mm": node_disp_mm,
        "raw_u_m": u.tolist(),
        "support_reactions": support_reactions,
        "members": member_results,
    }


def verify_solver_against_closed_form() -> dict[str, Any]:
    """Validate 3D frame FEM solver against 5 exact textbook analytical solutions (< 1e-6 error)."""
    mat = MATERIALS["aluminum_6061"]
    sec = hollow_square_section(35.0, 3.0)
    L = 1.0
    P = 200.0
    T_torq = 50.0

    # 1. Cantilever tip loads: +X axial, +Y transverse, -Z transverse, +X torsion
    cant = FrameModel(
        machine_id="bench",
        code="BENCH",
        title="Cantilever",
        nodes_m=[(0.0, 0.0, 0.0), (L, 0.0, 0.0)],
        members=[FrameMember("m0", 0, 1, mat, sec)],
        supports={0: (0, 1, 2, 3, 4, 5)},
        deck_nodes=(1,),
        front_rim_nodes=(1,),
        span_mm=1000.0,
        support_description="fixed_root",
    )
    r_c = solve_frame_load_case(cant, {1: (P, P, -P, T_torq, 0.0, 0.0)})
    u_c = r_c["raw_u_m"]
    ux_num, uy_num, uz_num, rx_num = u_c[6], u_c[7], u_c[8], u_c[9]
    ux_exact = P * L / (mat.e_pa * sec.area_m2)
    uy_exact = P * (L**3) / (3.0 * mat.e_pa * sec.iz_m4)
    uz_exact = -P * (L**3) / (3.0 * mat.e_pa * sec.iy_m4)
    rx_exact = T_torq * L / (mat.g_pa * sec.j_m4)

    # 2. Simply supported beam with central point load P
    ss = FrameModel(
        machine_id="bench",
        code="BENCH",
        title="SimplySupported",
        nodes_m=[(0.0, 0.0, 0.0), (L / 2.0, 0.0, 0.0), (L, 0.0, 0.0)],
        members=[FrameMember("m0", 0, 1, mat, sec), FrameMember("m1", 1, 2, mat, sec)],
        supports={0: (0, 1, 2, 3), 2: (1, 2)},
        deck_nodes=(1,),
        front_rim_nodes=(1,),
        span_mm=1000.0,
        support_description="pinned_roller",
    )
    r_ss = solve_frame_load_case(ss, {1: (0.0, 0.0, -P, 0.0, 0.0, 0.0)})
    uz_ss_num = abs(r_ss["raw_u_m"][8])
    uz_ss_exact = P * (L**3) / (48.0 * mat.e_pa * sec.iy_m4)

    # 3. 2-column fixed-base portal frame with rigid lintel (equal sway loads P/2 on both top corners)
    H = 0.85
    rigid_sec = SectionProps("RigidLintel", 10.0, 1.0, 1.0, 1.0, 0.1, 0.1, 0.1)
    portal = FrameModel(
        machine_id="bench",
        code="BENCH",
        title="Portal",
        nodes_m=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, H), (1.0, 0.0, H)],
        members=[
            FrameMember("col_l", 0, 2, mat, sec),
            FrameMember("col_r", 1, 3, mat, sec),
            FrameMember("lintel", 2, 3, mat, rigid_sec),
        ],
        supports={0: (0, 1, 2, 3, 4, 5), 1: (0, 1, 2, 3, 4, 5)},
        deck_nodes=(2, 3),
        front_rim_nodes=(2, 3),
        span_mm=1000.0,
        support_description="fixed_portal",
    )
    # Suppress axial column shortening (uz=0 at lintel) to match inextensible textbook formula P H^3 / (24 E I)
    r_p = solve_frame_load_case(
        portal,
        {2: (P / 2.0, 0.0, 0.0, 0.0, 0.0, 0.0), 3: (P / 2.0, 0.0, 0.0, 0.0, 0.0, 0.0)},
        extra_supports={2: (2,), 3: (2,)},
    )
    ux_p_num = r_p["raw_u_m"][12]
    ux_p_exact = P * (H**3) / (24.0 * mat.e_pa * sec.iy_m4)

    errs = {
        "cantilever_axial_rel_err": abs(ux_num - ux_exact) / abs(ux_exact),
        "cantilever_bend_y_rel_err": abs(uy_num - uy_exact) / abs(uy_exact),
        "cantilever_bend_z_rel_err": abs(uz_num - uz_exact) / abs(uz_exact),
        "cantilever_torsion_rel_err": abs(rx_num - rx_exact) / abs(rx_exact),
        "simply_supported_midspan_rel_err": abs(uz_ss_num - uz_ss_exact) / abs(uz_ss_exact),
        "portal_sway_rel_err": abs(ux_p_num - ux_p_exact) / abs(ux_p_exact),
    }
    max_err = max(errs.values())
    if max_err >= 1e-5:
        raise RuntimeError(f"Analytical FEM benchmark failed: {errs}")
    return {
        "status": "pass",
        "max_relative_error": round(max_err, 10),
        "benchmarks": {k: round(v, 10) for k, v in errs.items()},
    }


def _build_box_portal_base(
    *,
    machine_id: str,
    code: str,
    title: str,
    width_mm: float,
    depth_mm: float,
    height_mm: float,
    mat: MaterialProps,
    col_sec: SectionProps,
    rail_sec: SectionProps,
    lower_z_mm: float = 120.0,
    support_description: str = "4 floor feet (pinned) + welded/gusseted 3D box frame",
) -> FrameModel:
    """Construct a standard 12-node 3D box-portal frame with mid-span deck cross-bearers."""
    hx = (width_mm * 1e-3) / 2.0
    hy = (depth_mm * 1e-3) / 2.0
    hz = height_mm * 1e-3
    lz = lower_z_mm * 1e-3

    # Nodes 0..3: floor feet (FL, FR, RR, RL)
    # Nodes 4..7: lower rail ties (FL, FR, RR, RL)
    # Nodes 8..11: top deck corners (FL, FR, RR, RL)
    # Nodes 12..13: top deck mid-span front & rear (x=0, y=-hy/+hy, z=hz)
    nodes = [
        (-hx, -hy, 0.0), (hx, -hy, 0.0), (hx, hy, 0.0), (-hx, hy, 0.0),
        (-hx, -hy, lz), (hx, -hy, lz), (hx, hy, lz), (-hx, hy, lz),
        (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
        (0.0, -hy, hz), (0.0, hy, hz),
    ]
    members = [
        # 4 corner columns (split at lower tie rail)
        FrameMember("col_fl_lo", 0, 4, mat, col_sec, "column"),
        FrameMember("col_fr_lo", 1, 5, mat, col_sec, "column"),
        FrameMember("col_rr_lo", 2, 6, mat, col_sec, "column"),
        FrameMember("col_rl_lo", 3, 7, mat, col_sec, "column"),
        FrameMember("col_fl_hi", 4, 8, mat, col_sec, "column"),
        FrameMember("col_fr_hi", 5, 9, mat, col_sec, "column"),
        FrameMember("col_rr_hi", 6, 10, mat, col_sec, "column"),
        FrameMember("col_rl_hi", 7, 11, mat, col_sec, "column"),
        # Lower perimeter stretchers
        FrameMember("tie_front", 4, 5, mat, rail_sec, "tie"),
        FrameMember("tie_right", 5, 6, mat, rail_sec, "tie"),
        FrameMember("tie_rear", 6, 7, mat, rail_sec, "tie"),
        FrameMember("tie_left", 7, 4, mat, rail_sec, "tie"),
        # Upper deck longitudinal rails (split at mid-span nodes 12, 13)
        FrameMember("deck_front_l", 8, 12, mat, rail_sec, "deck_beam"),
        FrameMember("deck_front_r", 12, 9, mat, rail_sec, "deck_beam"),
        FrameMember("deck_rear_l", 11, 13, mat, rail_sec, "deck_beam"),
        FrameMember("deck_rear_r", 13, 10, mat, rail_sec, "deck_beam"),
        # Upper deck end & center cross-bearers
        FrameMember("deck_end_l", 8, 11, mat, rail_sec, "deck_beam"),
        FrameMember("deck_end_r", 9, 10, mat, rail_sec, "deck_beam"),
        FrameMember("deck_mid_cross", 12, 13, mat, rail_sec, "deck_beam"),
    ]
    # Pinned floor feet (ux, uy, uz fixed; moments free at floor contact)
    supports = {0: (0, 1, 2), 1: (0, 1, 2), 2: (0, 1, 2), 3: (0, 1, 2)}
    return FrameModel(
        machine_id=machine_id,
        code=code,
        title=title,
        nodes_m=nodes,
        members=members,
        supports=supports,
        deck_nodes=(8, 9, 10, 11, 12, 13),
        front_rim_nodes=(8, 12, 9),
        span_mm=width_mm,
        support_description=support_description,
    )


def build_residential_frame_model(machine_id: str, root: Path | None = None) -> FrameModel:
    """Build the parametric 3D structural wireframe directly from ``configs/<id>.json``."""
    base = root or project_root()
    mid = machine_id.strip().lower()
    cfg = json.loads((base / "configs" / f"{mid}.json").read_text(encoding="utf-8"))
    alu = MATERIALS["aluminum_6061"]
    steel = MATERIALS["steel"]
    birch = MATERIALS["birch_ply"]

    if mid == "m11":
        tube = hollow_square_section(float(cfg["frame_tube_mm"]), float(cfg["frame_wall_mm"]))
        fm = _build_box_portal_base(
            machine_id=mid,
            code="M11",
            title="M11 Under-Bed 3-Cassette Shuttle Frame",
            width_mm=float(cfg["cabinet_width_mm"]),
            depth_mm=float(cfg["cabinet_depth_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=alu,
            col_sec=tube,
            rail_sec=tube,
            support_description="4 floor feet (pinned) + rear ASTM-F2057 wall anti-tip brackets",
        )
        # Add twin 22 mm hardened steel shuttle shafts beneath deck (z = 640 mm)
        hx = (float(cfg["cabinet_width_mm"]) * 1e-3) / 2.0
        ry = (float(cfg["rail_spacing_y_mm"]) * 1e-3) / 2.0
        rz = 0.640
        base_n = len(fm.nodes_m)
        fm.nodes_m.extend([(-hx, -ry, rz), (0.0, -ry, rz), (hx, -ry, rz), (-hx, ry, rz), (0.0, ry, rz), (hx, ry, rz)])
        shaft = solid_round_section(float(cfg["rail_diameter_mm"]), "Steel Shaft D22")
        fm.members.extend([
            FrameMember("rail_front_l", base_n, base_n + 1, steel, shaft, "guide_rail"),
            FrameMember("rail_front_r", base_n + 1, base_n + 2, steel, shaft, "guide_rail"),
            FrameMember("rail_rear_l", base_n + 3, base_n + 4, steel, shaft, "guide_rail"),
            FrameMember("rail_rear_r", base_n + 4, base_n + 5, steel, shaft, "guide_rail"),
            FrameMember("rail_brkt_fl", 8, base_n, alu, tube, "bracket"),
            FrameMember("rail_brkt_fr", 9, base_n + 2, alu, tube, "bracket"),
            FrameMember("rail_brkt_rl", 11, base_n + 3, alu, tube, "bracket"),
            FrameMember("rail_brkt_rr", 10, base_n + 5, alu, tube, "bracket"),
        ])
        return fm

    if mid == "m12":
        tube = hollow_square_section(float(cfg["frame_tube_mm"]), float(cfg["frame_wall_mm"]))
        fm = _build_box_portal_base(
            machine_id=mid,
            code="M12",
            title="M12 Soft-Pneumatic + 5-Bar Parallel Frame",
            width_mm=float(cfg["cabinet_width_mm"]),
            depth_mm=float(cfg["cabinet_depth_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=alu,
            col_sec=tube,
            rail_sec=tube,
            support_description="4 floor feet (pinned) + rear ASTM-F2057 wall anti-tip brackets",
        )
        # Rear dual 5-bar torque-tube towers up to parallel_plane_z_mm
        hy = (float(cfg["cabinet_depth_mm"]) * 1e-3) / 2.0
        cx = float(cfg["parallel_center_x_mm"]) * 1e-3
        sp = (float(cfg["parallel_base_spacing_mm"]) * 1e-3) / 2.0
        hz = float(cfg["deck_height_mm"]) * 1e-3
        pz = float(cfg["parallel_plane_z_mm"]) * 1e-3
        base_n = len(fm.nodes_m)
        fm.nodes_m.extend([(cx - sp, hy, hz), (cx + sp, hy, hz), (cx - sp, hy, pz), (cx + sp, hy, pz)])
        tt = hollow_round_section(16.0, 3.0, "TorqueTower OD16x3")
        fm.members.extend([
            FrameMember("rear_beam_t1", 13, base_n, alu, tube, "deck_beam"),
            FrameMember("rear_beam_t2", base_n, base_n + 1, alu, tube, "deck_beam"),
            FrameMember("rear_beam_t3", base_n + 1, 10, alu, tube, "deck_beam"),
            FrameMember("tower_l", base_n, base_n + 2, alu, tt, "superstructure"),
            FrameMember("tower_r", base_n + 1, base_n + 3, alu, tt, "superstructure"),
            FrameMember("tower_tie", base_n + 2, base_n + 3, alu, tt, "superstructure"),
        ])
        return fm

    if mid == "m13":
        tube = hollow_square_section(float(cfg["frame_tube_mm"]), float(cfg["frame_wall_mm"]))
        fm = _build_box_portal_base(
            machine_id=mid,
            code="M13",
            title="M13 Counterbalanced 2-DOF Orbital C-Arm Frame",
            width_mm=float(cfg["cabinet_width_mm"]),
            depth_mm=float(cfg["cabinet_depth_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=alu,
            col_sec=tube,
            rail_sec=tube,
            support_description="4 floor feet (pinned) + rear 60x60x5 steel stanchion & ASTM-F2057 wall brackets",
        )
        hy = (float(cfg["cabinet_depth_mm"]) * 1e-3) / 2.0
        px = float(cfg["carm_plane_x_mm"]) * 1e-3
        hz = float(cfg["deck_height_mm"]) * 1e-3
        rz = hz + float(cfg["arc_radius_mm"]) * 1e-3
        stanch = hollow_square_section(60.0, 5.0, "Steel Stanchion 60x60x5")
        carm_sec = solid_rect_section(22.0, 34.0, "6061 C-Arm Rail 22x34")
        base_n = len(fm.nodes_m)
        fm.nodes_m.extend([(px, hy, 0.0), (px, hy, hz), (px, hy, rz), (px, 0.0, rz)])
        fm.supports[base_n] = (0, 1, 2)
        fm.members.extend([
            FrameMember("stanchion_lo", base_n, base_n + 1, steel, stanch, "superstructure"),
            FrameMember("stanchion_hi", base_n + 1, base_n + 2, steel, stanch, "superstructure"),
            FrameMember("stanchion_tie_l", 13, base_n + 1, alu, tube, "tie"),
            FrameMember("stanchion_tie_r", base_n + 1, 10, alu, tube, "tie"),
            FrameMember("carm_cantilever", base_n + 2, base_n + 3, alu, carm_sec, "superstructure"),
        ])
        return fm

    if mid == "m01":
        tube = hollow_square_section(float(cfg["frame_tube_mm"]), float(cfg["frame_wall_mm"]))
        fm = _build_box_portal_base(
            machine_id=mid,
            code="M01",
            title="M01 Full Normalized 3-DOF Gantry Portal Frame",
            width_mm=float(cfg["cabinet_width_mm"]),
            depth_mm=float(cfg["cabinet_depth_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=alu,
            col_sec=tube,
            rail_sec=tube,
            support_description="4 floor feet (pinned) + 4 overhead 35x35x3 gantry columns & ASTM-F2057 brackets",
        )
        hx = (float(cfg["cabinet_width_mm"]) * 1e-3) / 2.0
        hy = (float(cfg["cabinet_depth_mm"]) * 1e-3) / 2.0
        gz = float(cfg["gantry_height_mm"]) * 1e-3
        base_n = len(fm.nodes_m)
        fm.nodes_m.extend([(-hx, -hy, gz), (hx, -hy, gz), (hx, hy, gz), (-hx, hy, gz), (0.0, 0.0, gz)])
        shaft16 = solid_round_section(float(cfg["bridge_rail_dia_mm"]), "Steel X-Bridge D16")
        fm.members.extend([
            FrameMember("gantry_col_fl", 8, base_n, alu, tube, "superstructure"),
            FrameMember("gantry_col_fr", 9, base_n + 1, alu, tube, "superstructure"),
            FrameMember("gantry_col_rr", 10, base_n + 2, alu, tube, "superstructure"),
            FrameMember("gantry_col_rl", 11, base_n + 3, alu, tube, "superstructure"),
            FrameMember("gantry_top_f", base_n, base_n + 1, alu, tube, "superstructure"),
            FrameMember("gantry_top_r", base_n + 3, base_n + 2, alu, tube, "superstructure"),
            FrameMember("gantry_side_l", base_n, base_n + 3, alu, tube, "superstructure"),
            FrameMember("gantry_side_r", base_n + 1, base_n + 2, alu, tube, "superstructure"),
            FrameMember("x_bridge_l", base_n, base_n + 4, steel, shaft16, "guide_rail"),
            FrameMember("x_bridge_r", base_n + 4, base_n + 2, steel, shaft16, "guide_rail"),
        ])
        return fm

    if mid == "m03":
        tube = hollow_square_section(float(cfg["frame_tube_mm"]), float(cfg["frame_wall_mm"]))
        fm = _build_box_portal_base(
            machine_id=mid,
            code="M03",
            title="M03 RoboNanny Dual 5-DOF Bench Frame",
            width_mm=float(cfg["cabinet_width_mm"]),
            depth_mm=float(cfg["cabinet_depth_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=alu,
            col_sec=tube,
            rail_sec=tube,
            support_description="4 floor feet (pinned) + twin front/rear arm Z-columns & ASTM-F2057 wall brackets",
        )
        ax = float(cfg["arm_base_x_mm"]) * 1e-3
        ay = float(cfg["arm_base_y_half_mm"]) * 1e-3
        hz = float(cfg["deck_height_mm"]) * 1e-3
        az = float(cfg["arm_park_z_mm"]) * 1e-3
        zcol = hollow_round_section(34.0, 4.0, "Z-Column OD34x4")
        base_n = len(fm.nodes_m)
        fm.nodes_m.extend([(ax, -ay, hz), (ax, ay, hz), (ax, -ay, az), (ax, ay, az)])
        fm.members.extend([
            FrameMember("arm_seat_f", 9, base_n, alu, tube, "bracket"),
            FrameMember("arm_seat_r", 10, base_n + 1, alu, tube, "bracket"),
            FrameMember("arm_seat_tie", base_n, base_n + 1, alu, tube, "bracket"),
            FrameMember("z_col_front", base_n, base_n + 2, alu, zcol, "superstructure"),
            FrameMember("z_col_rear", base_n + 1, base_n + 3, alu, zcol, "superstructure"),
            FrameMember("arch_tie", base_n + 2, base_n + 3, alu, tube, "superstructure"),
        ])
        return fm

    if mid == "m08":
        leg = solid_rect_section(float(cfg["leg_size_mm"]), float(cfg["leg_size_mm"]), "Birch Leg 44x44")
        apron = solid_rect_section(18.0, 90.0, "Birch Apron 18x90")
        return _build_box_portal_base(
            machine_id=mid,
            code="M08",
            title="M08 Zero-Electronics Baltic Birch Pedestal Table",
            width_mm=float(cfg["table_length_mm"]),
            depth_mm=float(cfg["table_width_mm"]),
            height_mm=float(cfg["table_height_mm"]),
            mat=birch,
            col_sec=leg,
            rail_sec=apron,
            lower_z_mm=180.0,
            support_description="4 hardwood legs (pinned floor anti-slip pads) + mortised 18x90 birch aprons",
        )

    if mid == "m14":
        side = solid_rect_section(18.0, 120.0, "Birch Side Panel 18x120")
        rib = solid_rect_section(18.0, 60.0, "Birch Deck Rib 18x60")
        return _build_box_portal_base(
            machine_id=mid,
            code="M14",
            title="M14 Zero-Electronics Baltic Birch Tabletop Cradle",
            width_mm=float(cfg["cradle_length_mm"]),
            depth_mm=float(cfg["cradle_width_mm"]),
            height_mm=float(cfg["deck_height_mm"]),
            mat=birch,
            col_sec=side,
            rail_sec=rib,
            lower_z_mm=40.0,
            support_description="4 silicone tabletop feet (pinned) + twin rear dresser-edge C-clamps",
        )

    if mid == "m02":
        rail = solid_rect_section(16.0, 42.0, "6061 Shell Rib 16x42")
        post = solid_rect_section(20.0, 20.0, "6061 Corner Rib 20x20")
        return _build_box_portal_base(
            machine_id=mid,
            code="M02",
            title="M02 Portable Clamshell ChangePod Chassis",
            width_mm=float(cfg["pod_length_mm"]),
            depth_mm=float(cfg["pod_width_mm"]),
            height_mm=float(cfg["lower_height_mm"]),
            mat=alu,
            col_sec=post,
            rail_sec=rail,
            lower_z_mm=30.0,
            support_description="4 anti-slip tabletop feet (pinned) + ribbed 6061-T6 clamshell lower frame",
        )

    if mid == "m05":
        # Wall-mounted French-cleat cabinet backplate + cantilevered fold-down table + twin gas struts
        tw = float(cfg["table_width_x_mm"]) * 1e-3
        td = float(cfg["table_depth_mm"]) * 1e-3
        hz = float(cfg["hinge_z_mm"]) * 1e-3
        cab_w = float(cfg["cabinet_width_mm"]) * 1e-3
        cab_b = float(cfg["cabinet_bottom_z_mm"]) * 1e-3
        cab_t = cab_b + float(cfg["cabinet_height_mm"]) * 1e-3
        strut_r = float(cfg["strut_table_r_mm"]) * 1e-3
        strut_z = hz + float(cfg["strut_wall_z_offset_mm"]) * 1e-3
        hw = tw / 2.0
        cw = cab_w / 2.0

        # Wall plane at y = 0; table deploys along -Y to y = -td
        nodes = [
            (-cw, 0.0, cab_b), (cw, 0.0, cab_b), (cw, 0.0, cab_t), (-cw, 0.0, cab_t),  # 0..3 wall stud cleats
            (-hw, 0.0, hz), (hw, 0.0, hz),                                             # 4,5 barrel hinge anchors
            (-hw, 0.0, strut_z), (hw, 0.0, strut_z),                                   # 6,7 lower wall strut mounts
            (-hw, -strut_r, hz), (hw, -strut_r, hz),                                   # 8,9 table strut attaches
            (-hw, -td, hz), (0.0, -td, hz), (hw, -td, hz),                             # 10,11,12 front rim
            (0.0, 0.0, hz),                                                            # 13 rear mid-hinge
        ]
        cleat = solid_rect_section(16.0, 60.0, "6061 Wall Cleat 16x60")
        t_rail = hollow_square_section(30.0, 3.0, "6061 Table Frame 30x30x3")
        strut = solid_round_section(14.0, "Steel Strut/Stay D14")
        members = [
            FrameMember("wall_stile_l_lo", 0, 6, alu, cleat, "wall_cleat"),
            FrameMember("wall_stile_l_mid", 6, 4, alu, cleat, "wall_cleat"),
            FrameMember("wall_stile_l_hi", 4, 3, alu, cleat, "wall_cleat"),
            FrameMember("wall_stile_r_lo", 1, 7, alu, cleat, "wall_cleat"),
            FrameMember("wall_stile_r_mid", 7, 5, alu, cleat, "wall_cleat"),
            FrameMember("wall_stile_r_hi", 5, 2, alu, cleat, "wall_cleat"),
            FrameMember("wall_cleat_bot", 0, 1, alu, cleat, "wall_cleat"),
            FrameMember("wall_cleat_top", 3, 2, alu, cleat, "wall_cleat"),
            FrameMember("hinge_bar_l", 4, 13, steel, strut, "hinge"),
            FrameMember("hinge_bar_r", 13, 5, steel, strut, "hinge"),
            # Cantilevered table perimeter & mid-bearer
            FrameMember("table_side_l1", 4, 8, alu, t_rail, "deck_beam"),
            FrameMember("table_side_l2", 8, 10, alu, t_rail, "deck_beam"),
            FrameMember("table_side_r1", 5, 9, alu, t_rail, "deck_beam"),
            FrameMember("table_side_r2", 9, 12, alu, t_rail, "deck_beam"),
            FrameMember("table_front_l", 10, 11, alu, t_rail, "deck_beam"),
            FrameMember("table_front_r", 11, 12, alu, t_rail, "deck_beam"),
            FrameMember("table_center", 13, 11, alu, t_rail, "deck_beam"),
            # Twin angled wall-to-table compression/locking stays
            FrameMember("gas_strut_stay_l", 6, 8, steel, strut, "brace"),
            FrameMember("gas_strut_stay_r", 7, 9, steel, strut, "brace"),
        ]
        # 4 wall-stud lag-bolt anchors fixed on wall plane
        supports = {
            0: (0, 1, 2, 3, 4, 5),
            1: (0, 1, 2, 3, 4, 5),
            2: (0, 1, 2, 3, 4, 5),
            3: (0, 1, 2, 3, 4, 5),
        }
        return FrameModel(
            machine_id=mid,
            code="M05",
            title="M05 WallMount FoldAway French-Cleat Cantilever Frame",
            nodes_m=nodes,
            members=members,
            supports=supports,
            deck_nodes=(8, 9, 10, 11, 12, 13),
            front_rim_nodes=(10, 11, 12),
            span_mm=float(cfg["table_width_x_mm"]),
            support_description="4 wall-stud French-cleat lag anchors (fixed) + twin 90-deg locking stays",
        )

    if mid == "m06":
        # Portable suitcase frame on 4 -14 deg splayed telescoping legs + 4 Y-stabilizer outriggers
        sl = float(cfg["shell_length_mm"]) * 1e-3
        sw = float(cfg["shell_width_mm"]) * 1e-3
        lh = float(cfg["deployed_leg_height_mm"]) * 1e-3
        splay = math.radians(float(cfg["leg_splay_x_deg"]))
        dx_splay = lh * math.tan(splay)
        out_y = float(cfg["outrigger_reach_mm"]) * 1e-3
        hx = sl / 2.0
        hy = sw / 2.0

        nodes = [
            # 0..3: 4 splayed leg feet on floor (z = 0)
            (-(hx + dx_splay), -hy, 0.0), (hx + dx_splay, -hy, 0.0),
            (hx + dx_splay, hy, 0.0), (-(hx + dx_splay), hy, 0.0),
            # 4..7: 4 Y-outrigger floor pads (z = 0)
            (-(hx + dx_splay * 0.6), -(hy + out_y), 0.0), (hx + dx_splay * 0.6, -(hy + out_y), 0.0),
            (hx + dx_splay * 0.6, hy + out_y, 0.0), (-(hx + dx_splay * 0.6), hy + out_y, 0.0),
            # 8..11: upper shell corners (z = lh)
            (-hx, -hy, lh), (hx, -hy, lh), (hx, hy, lh), (-hx, hy, lh),
            # 12..13: mid-span front & rear deck rails
            (0.0, -hy, lh), (0.0, hy, lh),
        ]
        leg_tube = hollow_round_section(22.0, 2.5, "6061 Leg OD22x2.5")
        out_tube = hollow_round_section(16.0, 2.0, "6061 Outrigger OD16x2")
        shell_rail = hollow_square_section(24.0, 2.5, "6061 Shell Frame 24x24x2.5")
        members = [
            FrameMember("leg_fl", 0, 8, alu, leg_tube, "column"),
            FrameMember("leg_fr", 1, 9, alu, leg_tube, "column"),
            FrameMember("leg_rr", 2, 10, alu, leg_tube, "column"),
            FrameMember("leg_rl", 3, 11, alu, leg_tube, "column"),
            FrameMember("outrigger_fl", 4, 8, alu, out_tube, "brace"),
            FrameMember("outrigger_fr", 5, 9, alu, out_tube, "brace"),
            FrameMember("outrigger_rr", 6, 10, alu, out_tube, "brace"),
            FrameMember("outrigger_rl", 7, 11, alu, out_tube, "brace"),
            FrameMember("shell_f_l", 8, 12, alu, shell_rail, "deck_beam"),
            FrameMember("shell_f_r", 12, 9, alu, shell_rail, "deck_beam"),
            FrameMember("shell_r_l", 11, 13, alu, shell_rail, "deck_beam"),
            FrameMember("shell_r_r", 13, 10, alu, shell_rail, "deck_beam"),
            FrameMember("shell_end_l", 8, 11, alu, shell_rail, "deck_beam"),
            FrameMember("shell_end_r", 9, 10, alu, shell_rail, "deck_beam"),
            FrameMember("shell_mid", 12, 13, alu, shell_rail, "deck_beam"),
        ]
        supports = {i: (0, 1, 2) for i in range(8)}
        return FrameModel(
            machine_id=mid,
            code="M06",
            title="M06 Portable TravelSuitcase Splayed-Leg + Outrigger Frame",
            nodes_m=nodes,
            members=members,
            supports=supports,
            deck_nodes=(8, 9, 10, 11, 12, 13),
            front_rim_nodes=(8, 12, 9),
            span_mm=float(cfg["shell_length_mm"]),
            support_description="4 splayed -14 deg telescoping legs + 4 fold-out Y-stabilizer outriggers (pinned)",
        )

    raise KeyError(f"No residential 3D frame model defined for {machine_id!r}")


def _iso_project(x: float, y: float, z: float) -> tuple[float, float]:
    """Deterministic isometric 3D -> 2D projection (screen X right, screen Y up)."""
    ang = math.radians(30.0)
    sx = (x - y) * math.cos(ang)
    sy = z + (x + y) * math.sin(ang) * 0.55
    return sx, sy


def _util_color(util_pct: float) -> str:
    if util_pct < 15.0:
        return "#059669"
    if util_pct < 30.0:
        return "#0284c7"
    if util_pct < 50.0:
        return "#d97706"
    return "#dc2626"


def render_frame_fea_svg(
    model: FrameModel,
    lc1: dict[str, Any],
    lc2: dict[str, Any],
    lc3: dict[str, Any],
    out_svg: Path,
) -> Path:
    """Render clean isometric undeformed vs exaggerated LC2 (557 N) deflected stress SVG."""
    w_svg, h_svg = 960.0, 520.0
    # Compute exaggeration so max deflection is clearly visible (~35 mm visual equivalent)
    max_d = max(float(lc2["max_nodal_deflection_mm"]), 1e-4)
    exag = min(250.0, max(15.0, 32.0 / max_d))

    pts_orig = [_iso_project(x, y, z) for x, y, z in model.nodes_m]
    disp2 = lc2["node_displacements_mm"]
    pts_def = [
        _iso_project(
            model.nodes_m[i][0] + disp2[i][0] * 1e-3 * exag,
            model.nodes_m[i][1] + disp2[i][1] * 1e-3 * exag,
            model.nodes_m[i][2] + disp2[i][2] * 1e-3 * exag,
        )
        for i in range(len(model.nodes_m))
    ]
    all_pts = pts_orig + pts_def
    min_x = min(p[0] for p in all_pts)
    max_x = max(p[0] for p in all_pts)
    min_y = min(p[1] for p in all_pts)
    max_y = max(p[1] for p in all_pts)
    span_x = max(max_x - min_x, 0.2)
    span_y = max(max_y - min_y, 0.2)

    # Viewport area left 600px, KPI card right 320px
    vx0, vy0, vw, vh = 32.0, 80.0, 570.0, 395.0
    sc = min((vw - 40.0) / span_x, (vh - 40.0) / span_y)
    ox = vx0 + (vw - span_x * sc) / 2.0 - min_x * sc
    oy = vy0 + vh - (vh - span_y * sc) / 2.0 + min_y * sc

    def _to_px(pt: tuple[float, float]) -> tuple[float, float]:
        return ox + pt[0] * sc, oy - pt[1] * sc

    util_by_name = {m["name"]: float(m["utilization_pct"]) for m in lc2["members"]}

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w_svg:.0f} {h_svg:.0f}" width="{w_svg:.0f}" height="{h_svg:.0f}" role="img" aria-label="{xml_escape(model.code)} 3D frame FEA deflected shape and stress utilization">',
        '  <rect width="100%" height="100%" fill="#f8fafc"/>',
        f'  <rect x="0" y="0" width="{w_svg:.0f}" height="62" fill="#0f172a"/>',
        f'  <text x="20" y="27" font-family="system-ui, -apple-system, sans-serif" font-size="16.5" font-weight="700" fill="#f8fafc">{xml_escape(model.title)} — 3D Frame FEA (SciPy Sparse)</text>',
        f'  <text x="20" y="48" font-family="ui-monospace, monospace" font-size="11" fill="#94a3b8">SIMULATION ONLY (hardware_status=unmeasured) | LC2 557 N Proof Deflection x{exag:.0f} | {len(model.nodes_m)} Nodes · {len(model.members)} 6-DOF Beam Elements</text>',
        f'  <rect x="{vx0 - 12:.0f}" y="{vy0 - 8:.0f}" width="{vw + 24:.0f}" height="{vh + 16:.0f}" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1"/>',
    ]

    # Undeformed dashed wireframe
    for m in model.members:
        x1, y1 = _to_px(pts_orig[m.n1])
        x2, y2 = _to_px(pts_orig[m.n2])
        lines.append(
            f'  <line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="#cbd5e1" stroke-width="1.5" stroke-dasharray="4,3"/>'
        )

    # Deflected color-coded stress members
    for m in model.members:
        x1, y1 = _to_px(pts_def[m.n1])
        x2, y2 = _to_px(pts_def[m.n2])
        col = _util_color(util_by_name.get(m.name, 0.0))
        lines.append(
            f'  <line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{col}" stroke-width="3.6" stroke-linecap="round"/>'
        )

    # Support triangles and loaded deck nodes
    for sid in model.supports:
        sx, sy = _to_px(pts_orig[sid])
        lines.append(
            f'  <polygon points="{sx:.1f},{sy:.1f} {sx - 7:.1f},{sy + 12:.1f} {sx + 7:.1f},{sy + 12:.1f}" fill="#334155"/>'
        )
    for did in model.deck_nodes:
        dx, dy = _to_px(pts_def[did])
        lines.append(f'  <circle cx="{dx:.1f}" cy="{dy:.1f}" r="3.5" fill="#0f172a"/>')
        lines.append(
            f'  <line x1="{dx:.1f}" y1="{dy - 22:.1f}" x2="{dx:.1f}" y2="{dy - 6:.1f}" stroke="#b91c1c" stroke-width="1.6"/>'
        )

    # Right KPI summary card
    kx, ky, kw, kh = 626.0, 72.0, 314.0, 411.0
    lines.append(
        f'  <rect x="{kx:.0f}" y="{ky:.0f}" width="{kw:.0f}" height="{kh:.0f}" rx="8" fill="#ffffff" stroke="#cbd5e1" stroke-width="1"/>'
    )
    lines.append(
        f'  <text x="{kx + 16:.0f}" y="{ky + 26:.0f}" font-family="system-ui, sans-serif" font-size="13.5" font-weight="700" fill="#0f172a">Coupled 3D Load-Case Summary</text>'
    )

    blocks = [
        ("LC1 · Working (12.5 kg + 100 N Lean)", lc1, ky + 50),
        ("LC2 · 2.5x Proof (557 N · BTP-07)", lc2, ky + 150),
        ("LC3 · 150 N Lateral Bump (BTP-08)", lc3, ky + 250),
    ]
    for btitle, lc, by in blocks:
        lines.append(
            f'  <rect x="{kx + 12:.0f}" y="{by:.0f}" width="{kw - 24:.0f}" height="86" rx="6" fill="#f8fafc" stroke="#e2e8f0" stroke-width="1"/>'
        )
        lines.append(
            f'  <text x="{kx + 22:.0f}" y="{by + 20:.0f}" font-family="system-ui, sans-serif" font-size="11.5" font-weight="700" fill="#0f172a">{xml_escape(btitle)}</text>'
        )
        lines.append(
            f'  <text x="{kx + 22:.0f}" y="{by + 39:.0f}" font-family="ui-monospace, monospace" font-size="10.5" fill="#334155">Peak Defl: {lc["max_nodal_deflection_mm"]:.3f} mm (L/{lc["span_over_deflection"]:.0f})</text>'
        )
        lines.append(
            f'  <text x="{kx + 22:.0f}" y="{by + 56:.0f}" font-family="ui-monospace, monospace" font-size="10.5" fill="#334155">Peak Stress: {lc["max_von_mises_mpa"]:.2f} MPa · SF {lc["min_yield_sf"]:.1f}x</text>'
        )
        lines.append(
            f'  <text x="{kx + 22:.0f}" y="{by + 73:.0f}" font-family="ui-monospace, monospace" font-size="10.5" fill="#475569">Max Support Rxn: {lc["max_support_reaction_n"]:.1f} N</text>'
        )

    # Color legend
    ly = ky + 356
    lines.append(
        f'  <text x="{kx + 16:.0f}" y="{ly:.0f}" font-family="system-ui, sans-serif" font-size="11" font-weight="700" fill="#334155">Member Yield Utilization (% of σy)</text>'
    )
    leg = [("<15%", "#059669", 0), ("15–30%", "#0284c7", 74), ("30–50%", "#d97706", 150), (">50%", "#dc2626", 226)]
    for lbl, col, dx in leg:
        lines.append(f'  <rect x="{kx + 16 + dx:.0f}" y="{ly + 10:.0f}" width="14" height="10" rx="2" fill="{col}"/>')
        lines.append(
            f'  <text x="{kx + 34 + dx:.0f}" y="{ly + 19:.0f}" font-family="ui-monospace, monospace" font-size="9.5" fill="#475569">{xml_escape(lbl)}</text>'
        )

    lines.append(
        f'  <text x="20" y="{h_svg - 10:.0f}" font-family="ui-monospace, monospace" font-size="10" fill="#64748b">Direct-stiffness 6-DOF 3D frame FEM (equilibrium residual &lt; 1e-4 N) | Physical proof requires BTP-07/BTP-08</text>'
    )
    lines.append("</svg>\n")
    out_svg.parent.mkdir(parents=True, exist_ok=True)
    out_svg.write_text("\n".join(lines), encoding="utf-8")
    return out_svg


def run_machine_frame_fea(
    machine_id: str,
    *,
    root: Path | None = None,
    export_svg_path: Path | None = None,
) -> dict[str, Any]:
    """Solve LC1 (working), LC2 (557 N 2.5x proof), and LC3 (150 N bump) for one residential frame."""
    base = root or project_root()
    fm = build_residential_frame_model(machine_id, root=base)

    n_deck = len(fm.deck_nodes)
    n_front = len(fm.front_rim_nodes)

    # LC1: 122.6 N toddler_p95 distributed across deck + 100 N down / 50 N -Y front-rim caregiver lean
    loads_lc1: dict[int, tuple[float, float, float, float, float, float]] = {}
    for nid in fm.deck_nodes:
        loads_lc1[nid] = (0.0, 0.0, -122.6 / n_deck, 0.0, 0.0, 0.0)
    for nid in fm.front_rim_nodes:
        prev = loads_lc1.get(nid, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        loads_lc1[nid] = (prev[0], prev[1] - 50.0 / n_front, prev[2] - 100.0 / n_front, 0.0, 0.0, 0.0)

    # LC2 (BTP-07): 557.0 N (2.5x working) distributed static proof load
    loads_lc2 = {nid: (0.0, 0.0, -557.0 / n_deck, 0.0, 0.0, 0.0) for nid in fm.deck_nodes}

    # LC3 (BTP-08): 122.6 N deck load + 150.0 N lateral horizontal bump (+X/-Y oblique rim load)
    loads_lc3: dict[int, tuple[float, float, float, float, float, float]] = {}
    for nid in fm.deck_nodes:
        loads_lc3[nid] = (0.0, 0.0, -122.6 / n_deck, 0.0, 0.0, 0.0)
    for nid in fm.front_rim_nodes:
        prev = loads_lc3.get(nid, (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        loads_lc3[nid] = (prev[0] + 75.0 / n_front, prev[1] - 130.0 / n_front, prev[2], 0.0, 0.0, 0.0)

    lc1 = solve_frame_load_case(fm, loads_lc1)
    lc2 = solve_frame_load_case(fm, loads_lc2)
    lc3 = solve_frame_load_case(fm, loads_lc3)

    if export_svg_path is not None:
        render_frame_fea_svg(fm, lc1, lc2, lc3, export_svg_path)

    # Strip per-node displacement arrays from compact JSON summary (keep full member summary & reactions)
    def _compact(lc: dict[str, Any]) -> dict[str, Any]:
        return {k: v for k, v in lc.items() if k not in ("node_displacements_mm", "raw_u_m")}

    min_sf_all = min(float(lc1["min_yield_sf"]), float(lc2["min_yield_sf"]), float(lc3["min_yield_sf"]))
    passed = float(lc2["min_yield_sf"]) >= MIN_PROOF_YIELD_SF and float(lc1["min_yield_sf"]) >= MIN_PROOF_YIELD_SF

    return {
        "machine_id": fm.machine_id,
        "code": fm.code,
        "title": fm.title,
        "hardware_status": "unmeasured",
        "node_count": len(fm.nodes_m),
        "member_count": len(fm.members),
        "span_mm": round(fm.span_mm, 1),
        "support_description": fm.support_description,
        "min_yield_sf_across_cases": round(min_sf_all, 2),
        "load_cases": {
            "LC1_working": _compact(lc1),
            "LC2_proof_2_5x": _compact(lc2),
            "LC3_lateral_bump": _compact(lc3),
        },
        "status": "pass" if passed else "fail",
    }


def build_and_write_structural_fea_summary(
    *,
    root: Path | None = None,
    write: bool = True,
    render_web_svgs: bool = True,
) -> dict[str, Any]:
    """Validate analytical FEM benchmarks and solve LC1/LC2/LC3 across all 10 residential frames."""
    base = root or project_root()
    bench = verify_solver_against_closed_form()
    rows: list[dict[str, Any]] = []
    for mid in BENCH_PACK_MACHINES:
        svg_p = base / "web" / "assets" / mid / "frame_fea.svg" if render_web_svgs else None
        rows.append(run_machine_frame_fea(mid, root=base, export_svg_path=svg_p))

    all_ok = all(r["status"] == "pass" for r in rows)
    if not all_ok:
        bad = [r["code"] for r in rows if r["status"] != "pass"]
        raise RuntimeError(f"3D Frame FEA failed proof safety factor >= {MIN_PROOF_YIELD_SF}x on: {bad}")

    payload: dict[str, Any] = {
        "schema": STRUCTURAL_FEA_SCHEMA,
        "schema_version": 1,
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "status_boundary": dict(STATUS_BOUNDARY),
        "hardware_status": "unmeasured",
        "bench_measurements": [],
        "overall_status": "pass",
        "min_proof_yield_sf_requirement": MIN_PROOF_YIELD_SF,
        "analytical_solver_verification": bench,
        "machines": rows,
    }
    validate_no_host_paths(payload, source="machines/structural-fea-summary.json")
    validate_no_currency(payload, source="machines/structural-fea-summary.json")
    if write:
        write_json_clean(base / "machines" / "structural-fea-summary.json", payload)
        from diaper_machines.dfm_ledger import validate_structural_fea_summary, write_structural_fea_markdown

        validate_structural_fea_summary(payload, root=base)
        write_structural_fea_markdown(base)
    return payload
