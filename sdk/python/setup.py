"""Setuptools build hook that generates and bundles ``shidou_spec`` into wheels."""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from setuptools import setup
from setuptools.command.build_py import build_py

try:
    from setuptools.command.editable_wheel import editable_wheel
except ImportError:  # pragma: no cover - setuptools < 64
    editable_wheel = None


def _resolve_spec_source(sdk_python_dir: Path) -> tuple[str, Path]:
    """Finds the contract generator root or a pre-generated ``shidou_spec`` package."""
    parents = sdk_python_dir.parents
    if len(parents) >= 2:
        repo_root = parents[1]
        if (
            (repo_root / "spec" / "scripts" / "gen_contracts.py").is_file()
            and (repo_root / "spec" / "VERSION").is_file()
        ):
            return ("generate", repo_root)

    env_dir = os.environ.get("SHIDOU_SPEC_PYTHON_DIR", "").strip()
    if env_dir:
        candidate = Path(env_dir)
        if (candidate / "shidou_spec" / "messages.py").is_file():
            return ("copy", candidate / "shidou_spec")
        if (candidate / "messages.py").is_file():
            return ("copy", candidate)

    local_pkg = sdk_python_dir / "shidou_spec"
    if (local_pkg / "messages.py").is_file():
        return ("copy", local_pkg)

    raise RuntimeError(
        "cannot locate spec/scripts/gen_contracts.py or pre-generated shidou_spec; "
        "set SHIDOU_SPEC_PYTHON_DIR"
    )


def _copy_spec_py_files(src_pkg: Path, dst_pkg: Path) -> list[str]:
    dst_pkg.mkdir(parents=True, exist_ok=True)
    src_files = sorted(
        path for path in src_pkg.glob("*.py") if path.is_file() and path.parent.name != "__pycache__"
    )
    valid_names = {path.name for path in src_files}
    for existing in list(dst_pkg.glob("*.py")):
        if existing.name not in valid_names:
            existing.unlink()
    outputs: list[str] = []
    for src in src_files:
        dst = dst_pkg / src.name
        shutil.copy2(src, dst)
        outputs.append(str(dst))
    return outputs


def _generate_spec_package(repo_root: Path, out_parent: Path) -> Path:
    generator = repo_root / "spec" / "scripts" / "gen_contracts.py"
    completed = subprocess.run(
        [
            sys.executable,
            "-B",
            str(generator),
            "--root",
            str(repo_root / "spec"),
            "--out",
            str(out_parent),
            "--lang",
            "python",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if completed.returncode != 0:
        detail = (completed.stderr or completed.stdout or "").strip()
        raise RuntimeError(f"shidou_spec generation failed (exit {completed.returncode}): {detail}")
    produced = out_parent / "python" / "shidou_spec"
    if not (produced / "messages.py").is_file():
        raise RuntimeError(f"shidou_spec generation produced no package under {out_parent}")
    return produced


def _populate_spec_into(build_lib: Path) -> list[str]:
    sdk_python_dir = Path(__file__).resolve().parent
    mode, source = _resolve_spec_source(sdk_python_dir)
    dst_pkg = build_lib / "shidou_spec"
    if mode == "copy":
        return _copy_spec_py_files(source, dst_pkg)
    with tempfile.TemporaryDirectory(prefix="shidou-spec-build-") as tmp:
        produced = _generate_spec_package(source, Path(tmp))
        return _copy_spec_py_files(produced, dst_pkg)


class _BuildPyWithSpec(build_py):
    def initialize_options(self) -> None:
        super().initialize_options()
        self._spec_outputs: list[str] = []

    def run(self) -> None:
        super().run()
        self._spec_outputs = _populate_spec_into(Path(self.build_lib))

    def get_outputs(self, include_bytecode: int = 1) -> list[str]:
        outputs = list(super().get_outputs(include_bytecode=include_bytecode))
        seen = set(outputs)
        for path in getattr(self, "_spec_outputs", []):
            if path not in seen:
                outputs.append(path)
                seen.add(path)
        return outputs


cmdclass: dict[str, type] = {"build_py": _BuildPyWithSpec}

if editable_wheel is not None:

    class _EditableWheelWithSpec(editable_wheel):
        def run(self) -> None:
            sdk_python_dir = Path(__file__).resolve().parent
            mode, source = _resolve_spec_source(sdk_python_dir)
            if mode == "generate":
                build_env = os.environ.get("SHIDOU_SPEC_PYTHON_BUILD", "").strip()
                target_root = Path(build_env) if build_env else source / "build" / "spec_python"
                with tempfile.TemporaryDirectory(prefix="shidou-spec-editable-") as tmp:
                    produced = _generate_spec_package(source, Path(tmp))
                    _copy_spec_py_files(produced, target_root / "shidou_spec")
            super().run()

    cmdclass["editable_wheel"] = _EditableWheelWithSpec


setup(cmdclass=cmdclass)
