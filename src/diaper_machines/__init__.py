"""Open-source parametric CAD, mechanism synthesis, and simulation platform
for non-humanoid diaper-changing machine concept studies.

Default imports are strictly stdlib-only. Optional CAD, geometry, and MuJoCo
simulation modules live under ``diaper_machines.core``,
``diaper_machines.subsystems``, ``diaper_machines.machines``, and
``diaper_machines.sim``.
"""

__all__ = ["__version__", "STATUS_BOUNDARY"]

__version__ = "0.1.0"

STATUS_BOUNDARY = {
    "simulation_only": True,
    "physical_operation_authorized": False,
    "manufacturing_release": False,
    "human_review_required": True,
    "ordinary_task_benchmarks_accepted_as_proof": False,
}
