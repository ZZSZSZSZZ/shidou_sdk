#!/usr/bin/env python3
"""Builds the optional nanobind extension for the Python SDK.

The pure-Python client has no binary dependency. When ``nanobind`` 2.x is
installed, this script configures and builds ``sdk/python/nanobind`` against
the local ``spec/`` and ``sdk/cpp`` sources and places the compiled ``_native``
module next to ``shidou_sdk``.

Exit codes:
  0  extension built, or skipped cleanly because nanobind is unavailable
  1  a build was attempted (nanobind present) and failed, or --require was set
     while nanobind is unavailable
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parents[1]


def _find_tool(env_name: str, fallback: str) -> str | None:
    override = os.environ.get(env_name, "").strip()
    if override:
        return override
    return shutil.which(fallback)


def _nanobind_available(python: str) -> bool:
    cmd = [python]
    if sys.flags.no_site:
        cmd.append("-S")
    cmd.extend(["-c", "import nanobind; assert callable(getattr(nanobind, 'cmake_dir', None))"])
    completed = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    return completed.returncode == 0


def _module_outputs(output_dir: Path) -> list[Path]:
    patterns = ("_native*.pyd", "_native*.so", "_native*.dylib")
    found: list[Path] = []
    for pattern in patterns:
        found.extend(output_dir.glob(pattern))
    return sorted(found)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--build-dir",
        type=Path,
        default=REPO_ROOT / "build" / "python_native",
        help="CMake build directory for the native extension",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=SCRIPT_DIR / "shidou_sdk",
        help="directory that receives the compiled _native module",
    )
    parser.add_argument("--clean", action="store_true", help="remove the build directory before configuring")
    parser.add_argument(
        "--require",
        action="store_true",
        help="fail instead of skipping when nanobind is not installed",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    python = sys.executable
    if not _nanobind_available(python):
        message = (
            "nanobind 2.x is not installed; skipping native extension build. "
            "Install it with: python -m pip install 'nanobind>=2.0'"
        )
        if args.require:
            print(f"ERROR: {message}", file=sys.stderr)
            return 1
        print(message)
        return 0

    cmake = _find_tool("SHIDOU_CMAKE", "cmake")
    if not cmake:
        print("ERROR: cmake 3.25+ is required to build the native extension", file=sys.stderr)
        return 1
    ninja = _find_tool("SHIDOU_NINJA", "ninja")

    build_dir = args.build_dir.resolve()
    output_dir = args.output_dir.resolve()
    if args.clean and build_dir.exists():
        shutil.rmtree(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)
    output_dir.mkdir(parents=True, exist_ok=True)

    configure = [
        cmake,
        "-S",
        str(SCRIPT_DIR / "nanobind"),
        "-B",
        str(build_dir),
        f"-DPython_EXECUTABLE={python}",
        f"-DPython3_EXECUTABLE={python}",
        f"-DSHIDOU_NATIVE_OUTPUT_DIR={output_dir}",
        "-DCMAKE_BUILD_TYPE=Release",
    ]
    if ninja:
        configure.extend(["-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={ninja}"])
    completed = subprocess.run(configure, check=False)
    if completed.returncode != 0:
        print("ERROR: CMake configure failed for the native extension", file=sys.stderr)
        return 1

    parallel = str(os.cpu_count() or 2)
    completed = subprocess.run(
        [cmake, "--build", str(build_dir), "--target", "_native", "--parallel", parallel],
        check=False,
    )
    if completed.returncode != 0:
        print("ERROR: building the native extension failed", file=sys.stderr)
        return 1

    outputs = _module_outputs(output_dir)
    if not outputs:
        print(f"ERROR: build finished but no _native module was found in {output_dir}", file=sys.stderr)
        return 1
    for path in outputs:
        print(f"built native extension: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
