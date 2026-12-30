#!/usr/bin/env python3
"""Deterministic build-time code generator for C++20, Python and Rust contracts.

Reads the single-source proto contracts and YAML registries under --root and
emits language bindings containing wire encode/decode, enums, fault codes,
schema hash constants and registry tables into --out.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import contract_model  # noqa: E402
import codegen_python  # noqa: E402

DEFAULT_ROOT = Path(__file__).resolve().parents[1]


def render_all(contract: contract_model.ContractModel, lang: str) -> dict[str, str]:
    normalized = lang.lower()
    if normalized not in {"all", "cpp", "python", "rust"}:
        raise ValueError(f"unsupported language {lang!r}; expected all, cpp, python or rust")
    files: dict[str, str] = {}
    if normalized in {"all", "python"}:
        files.update(codegen_python.render_python_package(contract))
    if normalized in {"all", "cpp"}:
        try:
            import codegen_cpp
        except ImportError as exc:
            raise ValueError(f"C++ generator unavailable: {exc}") from exc
        files.update(codegen_cpp.render_cpp_package(contract))
    if normalized in {"all", "rust"}:
        try:
            import codegen_rust
        except ImportError as exc:
            raise ValueError(f"Rust generator unavailable: {exc}") from exc
        files.update(codegen_rust.render_rust_package(contract))
    return files


def generate_contracts(
    root: Path, out: Path, *, lang: str = "all", check: bool = False
) -> list[Path]:
    contract = contract_model.load_contract(root.resolve())
    files = render_all(contract, lang)
    written: list[Path] = []
    drift: list[str] = []
    for relative, content in sorted(files.items()):
        target = out / relative
        data = content.encode("utf-8")
        if check:
            if not target.is_file():
                drift.append(f"missing generated file {relative}")
            elif target.read_bytes() != data:
                drift.append(f"generated drift in {relative}")
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        written.append(target)
    if check and drift:
        raise ValueError("; ".join(drift))
    return written


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        default=DEFAULT_ROOT,
        help="spec directory containing VERSION, proto/ and registry/",
    )
    parser.add_argument(
        "--out",
        type=Path,
        required=True,
        help="output directory for generated bindings",
    )
    parser.add_argument(
        "--lang",
        default="all",
        help="target language: all, cpp, python or rust",
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="verify that --out matches freshly generated bindings",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        generate_contracts(
            args.root, args.out.resolve(), lang=args.lang, check=args.check
        )
    except Exception as exc:  # noqa: BLE001 - CLI boundary reports all failures
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    if args.check:
        print("contract bindings up to date")
    else:
        print("contract bindings generated")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
