"""Session-scoped isolated MJCF compilation fixture for MuJoCo simulation tests.

Compiles each unique machine at most once per pytest session into a temporary
directory owned by ``tmp_path_factory``, preventing shared-directory ``model.xml``
SHA races across ``tests/sim`` and eliminating redundant CadQuery->MJCF rebuilds.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from diaper_machines.core.params import project_root
from diaper_machines.sim.cad_to_mjcf import CompiledMachineAsset, compile_machine_mjcf


@pytest.fixture(scope="session")
def sim_mjcf_cache(tmp_path_factory: pytest.TempPathFactory):
    """Return a lazy memoized compiler ``get_asset(machine_id) -> CompiledMachineAsset``."""
    base_root = project_root()
    cache_dir = tmp_path_factory.mktemp("mjcf_sim_cache")
    compiled: dict[str, CompiledMachineAsset] = {}

    def _get(machine_id: str, *, diaper_mode: str = "standard_tabbed") -> CompiledMachineAsset:
        key = f"{machine_id.strip().lower()}_{diaper_mode}"
        if key not in compiled:
            out_dir = Path(cache_dir) / key
            compiled[key] = compile_machine_mjcf(
                machine_id,
                root=base_root,
                diaper_mode=diaper_mode,
                out_dir=out_dir,
            )
        return compiled[key]

    return _get
