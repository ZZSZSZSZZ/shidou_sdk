"""Optional nanobind-backed native extension discovery.

The pure-Python implementation in :mod:`shidou_sdk` is the default surface and
has no binary dependency. When ``sdk/python/build_native.py`` has built the
``_native`` extension (requires ``nanobind`` 2.x and a C++20 compiler), the
compiled bindings around the C++20 SDK are importable from here as well.
"""

from __future__ import annotations

try:
    from . import _native as native
except ImportError:  # pragma: no cover - depends on an optional native build
    native = None

NATIVE_AVAILABLE = native is not None

__all__ = ["NATIVE_AVAILABLE", "native"]
