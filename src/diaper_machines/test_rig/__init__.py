"""Open-source parametric BTP-01..BTP-08 bench-test qualification rig CAD package.

Status boundary: strictly simulation-only / analytical hobby prototype tooling
(``simulation_only=True``, ``physical_operation_authorized=False``,
``manufacturing_release=False``).
"""

from __future__ import annotations

from .btp_rig_cad import (
    BTP_RIG_SUBASSEMBLY_GROUPS,
    BTPTestRigParams,
    build_btp_test_rig,
    build_exploded_btp_rig_graph,
    check_rig_deck_fit,
    classify_btp_rig_part_group,
    export_btp_test_rig_pack,
    load_btp_rig_params,
    partition_btp_rig_subassemblies,
)

__all__ = [
    "BTP_RIG_SUBASSEMBLY_GROUPS",
    "BTPTestRigParams",
    "build_btp_test_rig",
    "build_exploded_btp_rig_graph",
    "check_rig_deck_fit",
    "classify_btp_rig_part_group",
    "export_btp_test_rig_pack",
    "load_btp_rig_params",
    "partition_btp_rig_subassemblies",
]
