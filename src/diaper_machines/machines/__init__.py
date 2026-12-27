"""Parametric non-humanoid machine builders (Wave 1 flagships: M11, M01, M08, M05)."""

from .m01_gantry_full import M01GantryFullBuilder, M01Params
from .m05_wallmount_foldaway import M05Params, M05WallMountBuilder
from .m08_semiauto_mechanical import M08Params, M08SemiAutoMechanicalBuilder
from .m11_underbed_shuttle import M11Params, M11UnderbedShuttleBuilder

__all__ = [
    "M01GantryFullBuilder",
    "M01Params",
    "M05Params",
    "M05WallMountBuilder",
    "M08Params",
    "M08SemiAutoMechanicalBuilder",
    "M11Params",
    "M11UnderbedShuttleBuilder",
]
