"""Shared parametric mechanical subsystems for M01..M14 non-humanoid machines."""

from .bed_and_bolsters import build_changing_bed
from .diaper_magazine_and_cradle import build_diaper_cradle, build_diaper_magazine
from .mechanisms import (
    ContinuumTendonSegment,
    FiveBarParallelKinematics,
    FourBarPose,
    FourBarSynthesizer,
    GasStrutBalancer,
    GenevaIndexer,
    OrbitalCArmDrive,
)
from .passive_safety import (
    build_bay_interlock_latch,
    build_bellows_shroud,
    build_magnetic_breakaway_collar,
    build_spring_retract_stop,
)
from .peel_and_waste_bagger import build_peel_and_waste_bagger
from .phantom_and_diaper import build_phantom_keepouts, build_phantom_reference_parts
from .wash_dry_manifold import build_wash_dry_manifold
from .wipe_web_cassette import build_wipe_web_cassette

__all__ = [
    "ContinuumTendonSegment",
    "FiveBarParallelKinematics",
    "FourBarPose",
    "FourBarSynthesizer",
    "GasStrutBalancer",
    "GenevaIndexer",
    "OrbitalCArmDrive",
    "build_bay_interlock_latch",
    "build_bellows_shroud",
    "build_changing_bed",
    "build_diaper_cradle",
    "build_diaper_magazine",
    "build_magnetic_breakaway_collar",
    "build_peel_and_waste_bagger",
    "build_phantom_keepouts",
    "build_phantom_reference_parts",
    "build_spring_retract_stop",
    "build_wash_dry_manifold",
    "build_wipe_web_cassette",
]
