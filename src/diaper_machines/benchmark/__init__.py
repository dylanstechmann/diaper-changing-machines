"""Stdlib-only cross-morphology non-humanoid benchmark comparison and scorecard generation."""

from __future__ import annotations

from typing import Any

__all__ = [
    "BENCHMARK_SCHEMA",
    "build_benchmark_summary",
    "render_benchmark_markdown",
    "validate_benchmark_summary",
    "write_benchmark_artifacts",
]


def __getattr__(name: str) -> Any:
    if name in __all__:
        from . import compare

        return getattr(compare, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
