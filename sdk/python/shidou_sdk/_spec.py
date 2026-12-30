"""Locate or build-time generate the ``shidou_spec`` contract package.

The generated bindings are never committed. When no pre-generated package is importable,
this module runs the repository code generator into ``build/spec_python`` (or the directory
named by ``SHIDOU_SPEC_PYTHON_BUILD``) and imports from there. A generated package inside a
source checkout is regenerated automatically when the contract inputs are newer than the
generated modules.
"""

from __future__ import annotations

import importlib
import os
import shutil
import subprocess
import sys
import uuid
from pathlib import Path

_GENERATED_MODULES = (
    "__init__.py",
    "fault_codes.py",
    "messages.py",
    "registry.py",
    "schema_hash.py",
    "wire.py",
)


def _repo_root() -> Path:
    # sdk/python/shidou_sdk/_spec.py -> repository root
    parents = Path(__file__).resolve().parents
    return parents[3] if len(parents) > 3 else parents[-1]


def _generator_script(root: Path) -> Path:
    return root / "spec" / "scripts" / "gen_contracts.py"


def _has_package(directory: Path) -> bool:
    return (directory / "shidou_spec" / "messages.py").is_file()


def _is_repo_local(root: Path, directory: Path) -> bool:
    try:
        directory.resolve().relative_to(root.resolve())
    except (OSError, ValueError):
        return False
    return True


def _spec_source_mtimes(root: Path) -> list[int]:
    spec_dir = root / "spec"
    sources = [spec_dir / "VERSION"]
    proto_dir = spec_dir / "proto" / "shidou" / "v1"
    if proto_dir.is_dir():
        sources.extend(proto_dir.glob("*.proto"))
    registry_dir = spec_dir / "registry"
    if registry_dir.is_dir():
        sources.extend(registry_dir.glob("*.yaml"))
    scripts_dir = spec_dir / "scripts"
    if scripts_dir.is_dir():
        sources.extend(scripts_dir.glob("*.py"))
    mtimes: list[int] = []
    for source in sources:
        try:
            if source.is_file():
                mtimes.append(source.stat().st_mtime_ns)
        except OSError:
            continue
    return mtimes


def _package_is_stale(root: Path, directory: Path) -> bool:
    package_dir = directory / "shidou_spec"
    if not _has_package(directory):
        return True
    if any(not (package_dir / name).is_file() for name in _GENERATED_MODULES):
        return True
    source_mtimes = _spec_source_mtimes(root)
    if not source_mtimes:
        return False
    generated_mtimes: list[int] = []
    for generated in package_dir.glob("*.py"):
        try:
            generated_mtimes.append(generated.stat().st_mtime_ns)
        except OSError:
            return True
    if not generated_mtimes:
        return True
    return max(source_mtimes) > max(generated_mtimes)


def _purge_spec_modules() -> None:
    for name in list(sys.modules):
        if name == "shidou_spec" or name.startswith("shidou_spec."):
            del sys.modules[name]
    importlib.invalidate_caches()


def _generate_spec(root: Path, out_dir: Path) -> None:
    script = _generator_script(root)
    if not script.is_file():
        raise ImportError(
            "shidou_spec is not installed and the source tree generator was not found at "
            f"{script}. Install the generated shidou_spec package or set SHIDOU_SPEC_PYTHON_DIR."
        )
    try:
        out_dir.parent.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise ImportError(f"cannot create spec build directory {out_dir.parent}: {exc}") from exc
    token = f"{os.getpid()}-{uuid.uuid4().hex[:8]}"
    staging_parent = out_dir.parent / f".spec_python_tmp_{token}"
    produced = staging_parent / "python" / "shidou_spec"
    target = out_dir / "shidou_spec"
    backup = out_dir / f".shidou_spec_old_{token}"
    moved_old = False
    try:
        completed = subprocess.run(
            [
                sys.executable,
                str(script),
                "--root",
                str(root / "spec"),
                "--out",
                str(staging_parent),
                "--lang",
                "python",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "").strip()
            raise ImportError(f"shidou_spec generation failed (exit {completed.returncode}): {detail}")
        if not (produced / "messages.py").is_file():
            raise ImportError(f"shidou_spec generation produced no package under {staging_parent}")
        if target.exists():
            try:
                os.replace(str(target), str(backup))
                moved_old = True
            except OSError:
                # Another process may be replacing the package concurrently; fall back
                # to filling the target in place below.
                pass
        try:
            os.replace(str(produced), str(target))
        except OSError:
            try:
                shutil.copytree(str(produced), str(target), dirs_exist_ok=True)
            except OSError as exc:
                if moved_old and not _has_package(out_dir):
                    try:
                        os.replace(str(backup), str(target))
                        moved_old = False
                    except OSError:
                        pass
                raise ImportError(
                    f"cannot install generated shidou_spec into {target}: {exc}"
                ) from exc
    finally:
        shutil.rmtree(staging_parent, ignore_errors=True)
        if moved_old:
            shutil.rmtree(backup, ignore_errors=True)
    shutil.rmtree(target / "__pycache__", ignore_errors=True)


def _refresh_if_stale(root: Path, directory: Path) -> None:
    if not _generator_script(root).is_file():
        return
    if not _is_repo_local(root, directory):
        return
    if not _has_package(directory):
        return
    if not _package_is_stale(root, directory):
        return
    _generate_spec(root, directory)
    _purge_spec_modules()


def _ensure_spec_importable() -> None:
    root = _repo_root()
    try:
        import shidou_spec

        module_file = getattr(shidou_spec, "__file__", None)
        if module_file:
            package_dir = Path(module_file).resolve().parent
            if package_dir.name == "shidou_spec":
                _refresh_if_stale(root, package_dir.parent)
        return
    except ImportError:
        pass

    candidates: list[Path] = []
    env_dir = os.environ.get("SHIDOU_SPEC_PYTHON_DIR", "").strip()
    if env_dir:
        env_path = Path(env_dir)
        if env_path.name == "shidou_spec":
            candidates.append(env_path.parent)
        else:
            candidates.append(env_path)
    build_env = os.environ.get("SHIDOU_SPEC_PYTHON_BUILD", "").strip()
    out_dir = Path(build_env) if build_env else root / "build" / "spec_python"
    candidates.append(out_dir)
    for candidate in candidates:
        if _has_package(candidate):
            _refresh_if_stale(root, candidate)
            if str(candidate) not in sys.path:
                sys.path.insert(0, str(candidate))
            return
    if _generator_script(root).is_file():
        _generate_spec(root, out_dir)
        if _has_package(out_dir):
            if str(out_dir) not in sys.path:
                sys.path.insert(0, str(out_dir))
            return
    raise ImportError(
        "shidou_spec is unavailable: install the generated bindings, set SHIDOU_SPEC_PYTHON_DIR, "
        "or run from a source checkout that contains spec/scripts/gen_contracts.py"
    )


_ensure_spec_importable()

from shidou_spec import fault_codes as fault_codes  # noqa: E402
from shidou_spec import messages as messages  # noqa: E402
from shidou_spec import registry as registry  # noqa: E402
from shidou_spec.schema_hash import (  # noqa: E402
    PROTOCOL_MAJOR,
    SCHEMA_HASH,
    SCHEMA_HASH64,
    SPEC_SEMVER,
)

__all__ = [
    "PROTOCOL_MAJOR",
    "SCHEMA_HASH",
    "SCHEMA_HASH64",
    "SPEC_SEMVER",
    "fault_codes",
    "messages",
    "registry",
]
