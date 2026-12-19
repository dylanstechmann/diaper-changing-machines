"""Machine builder registry mapping canonical machine IDs (m11, m01, m08, m05, ...)."""

from __future__ import annotations

from typing import Callable

from .params import MachineBuilder

_REGISTRY: dict[str, Callable[[], MachineBuilder]] = {}
_BOOTSTRAPPED = False


def register_machine(machine_id: str, factory: Callable[[], MachineBuilder]) -> None:
    _REGISTRY[machine_id.lower()] = factory


def _bootstrap() -> None:
    global _BOOTSTRAPPED
    if _BOOTSTRAPPED:
        return
    _BOOTSTRAPPED = True
    # Import machine builders lazily to keep stdlib-only top-level imports intact.
    from diaper_machines.machines.m01_gantry_full import M01GantryFullBuilder
    from diaper_machines.machines.m02_changepod import M02ChangePodBuilder
    from diaper_machines.machines.m03_robonanny_bench import M03RoboNannyBenchBuilder
    from diaper_machines.machines.m04_carousel_geneva import M04CarouselGenevaBuilder
    from diaper_machines.machines.m05_wallmount_foldaway import M05WallMountBuilder
    from diaper_machines.machines.m06_travel_suitcase import M06TravelSuitcaseBuilder
    from diaper_machines.machines.m07_multibay import M07MultiBayBuilder
    from diaper_machines.machines.m08_semiauto_mechanical import M08SemiAutoMechanicalBuilder
    from diaper_machines.machines.m09_neopod_continuum import M09NeoPodContinuumBuilder
    from diaper_machines.machines.m10_conveyor_tunnel import M10ConveyorTunnelBuilder
    from diaper_machines.machines.m11_underbed_shuttle import M11UnderbedShuttleBuilder
    from diaper_machines.machines.m12_pneumatic_parallel import M12PneumaticParallelBuilder
    from diaper_machines.machines.m13_carm_orbital import M13CArmOrbitalBuilder
    from diaper_machines.machines.m14_assist_cassette import M14AssistCassetteBuilder

    register_machine("m01", M01GantryFullBuilder)
    register_machine("m02", M02ChangePodBuilder)
    register_machine("m03", M03RoboNannyBenchBuilder)
    register_machine("m04", M04CarouselGenevaBuilder)
    register_machine("m05", M05WallMountBuilder)
    register_machine("m06", M06TravelSuitcaseBuilder)
    register_machine("m07", M07MultiBayBuilder)
    register_machine("m08", M08SemiAutoMechanicalBuilder)
    register_machine("m09", M09NeoPodContinuumBuilder)
    register_machine("m10", M10ConveyorTunnelBuilder)
    register_machine("m11", M11UnderbedShuttleBuilder)
    register_machine("m12", M12PneumaticParallelBuilder)
    register_machine("m13", M13CArmOrbitalBuilder)
    register_machine("m14", M14AssistCassetteBuilder)


def list_machine_ids() -> list[str]:
    _bootstrap()
    return sorted(_REGISTRY.keys())


def get_builder(machine_id: str) -> MachineBuilder:
    _bootstrap()
    key = machine_id.strip().lower()
    if key not in _REGISTRY:
        available = ", ".join(sorted(_REGISTRY))
        raise KeyError(f"Unknown machine_id {machine_id!r}. Available: {available}")
    return _REGISTRY[key]()
