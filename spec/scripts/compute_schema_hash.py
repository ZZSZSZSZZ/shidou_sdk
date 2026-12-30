#!/usr/bin/env python3
"""Computes the deterministic byte-identical schema_hash for the shidou spec.

Deterministic contract digest algorithm:
  1. collect VERSION, proto/shidou/v1/*.proto and registry/{topics,fault_codes,ports}.yaml
  2. normalize relative paths to POSIX and sort them in ASCII order
  3. read UTF-8 bytes and normalize CRLF to LF
  4. feed sha256.update(f"{rel_path}\\n{len(data)}\\n".encode() + data + b"\\n")
  5. output lowercase 64-hex; the first 8 bytes big-endian are schema_hash64
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from pathlib import Path

DEFAULT_ROOT = Path(__file__).resolve().parents[1]
REGISTRY_FILES = (
    "registry/fault_codes.yaml",
    "registry/ports.yaml",
    "registry/topics.yaml",
)


def collect_schema_files(spec_root: Path) -> list[tuple[str, Path]]:
    """Returns the sorted (posix_relative_path, absolute_path) contract inputs."""
    root = spec_root.resolve()
    entries: list[tuple[str, Path]] = [("VERSION", root / "VERSION")]
    proto_dir = root / "proto" / "shidou" / "v1"
    if not proto_dir.is_dir():
        entries.extend((relative, root / relative) for relative in REGISTRY_FILES)
    else:
        for path in proto_dir.glob("*.proto"):
            if path.is_file():
                entries.append((path.relative_to(root).as_posix(), path))
        entries.extend((relative, root / relative) for relative in REGISTRY_FILES)
    entries.sort(key=lambda item: item[0].encode("ascii"))
    return entries


def normalized_bytes(path: Path) -> bytes:
    return path.read_bytes().replace(b"\r\n", b"\n")


def compute_schema_hash(spec_root: Path) -> str:
    """Computes the lowercase 64-hex SHA-256 schema hash for a spec root."""
    digest = hashlib.sha256()
    for relative, path in collect_schema_files(spec_root):
        data = normalized_bytes(path)
        header = f"{relative}\n{len(data)}\n".encode("ascii")
        digest.update(header)
        digest.update(data)
        digest.update(b"\n")
    return digest.hexdigest()


def schema_hash_bytes(hex_digest: str) -> bytes:
    raw = bytes.fromhex(hex_digest)
    if len(raw) != 32:
        raise ValueError("schema hash must be 32 bytes (64 hex characters)")
    return raw


def schema_hash64_from_hex(hex_digest: str) -> int:
    return int.from_bytes(schema_hash_bytes(hex_digest)[:8], "big")


def schema_hash64_hex_from_hex(hex_digest: str) -> str:
    return schema_hash_bytes(hex_digest)[:8].hex()


def schema_hash64(spec_root: Path) -> int:
    return schema_hash64_from_hex(compute_schema_hash(spec_root))


def _normalize_expected(value: str) -> str:
    cleaned = value.strip().lower()
    if cleaned.startswith("0x"):
        cleaned = cleaned[2:]
    return cleaned


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        default=DEFAULT_ROOT,
        help="spec directory containing VERSION, proto/ and registry/",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="print a JSON document with schema_hash, schema_hash64 and schema_hash64_hex",
    )
    parser.add_argument(
        "--schema-hash64",
        action="store_true",
        help="print only the decimal uint64 schema_hash64 value",
    )
    parser.add_argument(
        "--check",
        metavar="EXPECTED_HEX",
        default=None,
        help="exit non-zero unless the computed hash equals EXPECTED_HEX",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    spec_root = args.root.resolve()
    try:
        digest = compute_schema_hash(spec_root)
    except OSError as exc:
        print(f"ERROR: cannot read schema inputs: {exc}", file=sys.stderr)
        return 1

    if args.check is not None:
        expected = _normalize_expected(args.check)
        if expected != digest:
            print(
                f"ERROR: schema_hash mismatch: expected {expected}, got {digest}",
                file=sys.stderr,
            )
            return 1

    hash64 = schema_hash64_from_hex(digest)
    if args.json:
        payload = {
            "schema_hash": digest,
            "schema_hash64": hash64,
            "schema_hash64_hex": schema_hash64_hex_from_hex(digest),
        }
        print(json.dumps(payload, sort_keys=True))
    elif args.schema_hash64:
        print(hash64)
    else:
        print(digest)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
