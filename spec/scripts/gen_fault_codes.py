#!/usr/bin/env python3
"""Generates C++20, Python and Rust fault-code bindings from fault_codes.yaml.

The registry is the single source of truth for both the 32-bit numeric fault
codes and the human-readable short codes, action policies, titles and hints.
RPC status code enums and metadata tables are emitted from the same registry.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

import yaml

DEFAULT_ROOT = Path(__file__).resolve().parents[1]

FAULT_TABLE_NAME = "kFaultCodeTable"
RPC_TABLE_NAME = "kRpcStatusCodeTable"


def _fail(message: str) -> None:
    raise ValueError(message)


def load_fault_registry(root: Path) -> dict[str, Any]:
    path = root / "registry" / "fault_codes.yaml"
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        _fail(f"{path}: registry root must be a mapping")
    validate_fault_registry(data, source=str(path))
    return data


def validate_fault_registry(data: dict[str, Any], *, source: str = "fault_codes.yaml") -> None:
    if data.get("schema_version") != 1:
        _fail(f"{source}: schema_version must be 1")
    codes = data.get("codes")
    if not isinstance(codes, list) or not codes:
        _fail(f"{source}: codes must be a non-empty list")
    seen_codes: set[str] = set()
    seen_numeric: set[int] = set()
    seen_identifiers: set[str] = set()
    required = (
        "code",
        "domain",
        "domain_id",
        "subsystem",
        "subsystem_id",
        "number",
        "severity",
        "numeric",
        "action_policy",
        "title_zh",
        "hint_zh",
    )
    for index, entry in enumerate(codes):
        if not isinstance(entry, dict):
            _fail(f"{source}: codes[{index}] must be a mapping")
        for key in required:
            if key not in entry:
                _fail(f"{source}: codes[{index}] missing key {key}")
        code = entry["code"]
        if not isinstance(code, str):
            _fail(f"{source}: codes[{index}].code must be a string")
        if code in seen_codes:
            _fail(f"{source}: duplicate fault code {code}")
        seen_codes.add(code)
        numeric = entry["numeric"]
        if not isinstance(numeric, int) or numeric < 0 or numeric > 0xFFFFFFFF:
            _fail(f"{source}: {code} numeric must be a uint32")
        if numeric in seen_numeric:
            _fail(f"{source}: duplicate numeric fault code 0x{numeric:08X}")
        seen_numeric.add(numeric)
        computed = (
            (int(entry["severity"]) << 28)
            | (int(entry["domain_id"]) << 20)
            | (int(entry["subsystem_id"]) << 16)
            | int(entry["number"])
        )
        if computed != numeric:
            _fail(
                f"{source}: {code} numeric 0x{numeric:08X} does not match encoding formula 0x{computed:08X}"
            )
        identifier = fault_identifier(code)
        if identifier in seen_identifiers:
            _fail(f"{source}: duplicate generated identifier {identifier} for {code}")
        seen_identifiers.add(identifier)
        for text_key in ("title_zh", "hint_zh"):
            text = entry[text_key]
            if not isinstance(text, str) or not text.strip():
                _fail(f"{source}: {code} {text_key} must be non-empty")

    rpc_codes = data.get("rpc_status_codes")
    if not isinstance(rpc_codes, list) or not rpc_codes:
        _fail(f"{source}: rpc_status_codes must be a non-empty list")
    seen_names: set[str] = set()
    seen_rpc_values: set[int] = set()
    for index, entry in enumerate(rpc_codes):
        if not isinstance(entry, dict):
            _fail(f"{source}: rpc_status_codes[{index}] must be a mapping")
        for key in ("name", "code", "category", "retryable", "cli_exit_code", "description_zh"):
            if key not in entry:
                _fail(f"{source}: rpc_status_codes[{index}] missing key {key}")
        name = entry["name"]
        if not isinstance(name, str) or name in seen_names:
            _fail(f"{source}: duplicate rpc status code name {name!r}")
        seen_names.add(name)
        value = entry["code"]
        if not isinstance(value, int):
            _fail(f"{source}: rpc status code {name} code must be an int")
        if value in seen_rpc_values:
            _fail(f"{source}: duplicate rpc status code value {value}")
        seen_rpc_values.add(value)
        if not isinstance(entry["retryable"], bool):
            _fail(f"{source}: rpc status code {name} retryable must be a bool")
        if not isinstance(entry["description_zh"], str) or not entry["description_zh"].strip():
            _fail(f"{source}: rpc status code {name} description_zh must be non-empty")


def fault_identifier(code: str) -> str:
    parts = code.split("-")
    if len(parts) != 3 or not all(part for part in parts):
        _fail(f"invalid fault code {code!r}")
    return "".join(part.capitalize() for part in parts)


def _sorted_codes(registry: dict[str, Any]) -> list[dict[str, Any]]:
    return sorted(registry["codes"], key=lambda item: int(item["numeric"]))


def _sorted_rpc_codes(registry: dict[str, Any]) -> list[dict[str, Any]]:
    return sorted(registry["rpc_status_codes"], key=lambda item: int(item["code"]))


def _cpp_string(value: str) -> str:
    escaped = (
        value.replace("\\", "\\\\")
        .replace('"', '\\"')
        .replace("\n", "\\n")
        .replace("\r", "\\r")
        .replace("\t", "\\t")
    )
    return f'"{escaped}"'


def _rust_string(value: str) -> str:
    return _cpp_string(value)


def _python_string(value: str) -> str:
    return json.dumps(value, ensure_ascii=False)


def render_cpp_header(registry: dict[str, Any]) -> str:
    codes = _sorted_codes(registry)
    rpc_codes = _sorted_rpc_codes(registry)
    lines: list[str] = []
    lines.append("// Generated from spec/registry/fault_codes.yaml. Do not edit by hand.")
    lines.append("#pragma once")
    lines.append("")
    lines.append("#include <array>")
    lines.append("#include <cstdint>")
    lines.append("#include <optional>")
    lines.append("#include <string_view>")
    lines.append("")
    lines.append("namespace shidou::v1 {")
    lines.append("")
    lines.append("enum class FaultCode : std::uint32_t {")
    for entry in codes:
        lines.append(
            f"  {fault_identifier(entry['code'])} = 0x{int(entry['numeric']):08X}u,"
        )
    lines.append("};")
    lines.append("")
    lines.append("struct FaultCodeInfo {")
    lines.append("  FaultCode code;")
    lines.append("  std::uint32_t numeric;")
    lines.append("  std::string_view short_code;")
    lines.append("  std::string_view identifier;")
    lines.append("  std::string_view domain;")
    lines.append("  std::uint8_t severity;")
    lines.append("  std::string_view action_policy;")
    lines.append("  std::string_view title_zh;")
    lines.append("  std::string_view hint_zh;")
    lines.append("};")
    lines.append("")
    lines.append(
        f"inline constexpr std::array<FaultCodeInfo, {len(codes)}> {FAULT_TABLE_NAME}{{{{"
    )
    for entry in codes:
        ident = fault_identifier(entry["code"])
        lines.append(
            "  FaultCodeInfo{"
            f"FaultCode::{ident}, 0x{int(entry['numeric']):08X}u, "
            f"{_cpp_string(entry['code'])}, {_cpp_string(ident)}, "
            f"{_cpp_string(entry['domain'])}, "
            f"{int(entry['severity'])}, {_cpp_string(entry['action_policy'])}, "
            f"{_cpp_string(entry['title_zh'])}, {_cpp_string(entry['hint_zh'])}"
            "},"
        )
    lines.append("}};")
    lines.append("")
    lines.append("const FaultCodeInfo* find_fault_code(std::uint32_t numeric) noexcept;")
    lines.append(
        "const FaultCodeInfo* find_fault_code_by_short(std::string_view short_code) noexcept;"
    )
    lines.append("std::string_view fault_code_short(std::uint32_t numeric) noexcept;")
    lines.append("std::string_view fault_code_title_zh(std::uint32_t numeric) noexcept;")
    lines.append("std::string_view fault_code_hint_zh(std::uint32_t numeric) noexcept;")
    lines.append("std::string_view fault_code_action_policy(std::uint32_t numeric) noexcept;")
    lines.append(
        "std::optional<std::uint32_t> fault_code_numeric_from_short("
        "std::string_view short_code) noexcept;"
    )
    lines.append("")
    lines.append("enum class RpcStatusCode : std::int32_t {")
    for entry in rpc_codes:
        lines.append(f"  {entry['name']} = {int(entry['code'])},")
    lines.append("};")
    lines.append("")
    lines.append("struct RpcStatusCodeInfo {")
    lines.append("  RpcStatusCode code;")
    lines.append("  std::int32_t numeric;")
    lines.append("  std::string_view name;")
    lines.append("  std::string_view category;")
    lines.append("  bool retryable;")
    lines.append("  std::int32_t cli_exit_code;")
    lines.append("  std::string_view description_zh;")
    lines.append("};")
    lines.append("")
    lines.append(
        f"inline constexpr std::array<RpcStatusCodeInfo, {len(rpc_codes)}> {RPC_TABLE_NAME}{{{{"
    )
    for entry in rpc_codes:
        retryable = "true" if entry["retryable"] else "false"
        lines.append(
            "  RpcStatusCodeInfo{"
            f"RpcStatusCode::{entry['name']}, {int(entry['code'])}, "
            f"{_cpp_string(entry['name'])}, {_cpp_string(entry['category'])}, "
            f"{retryable}, {int(entry['cli_exit_code'])}, "
            f"{_cpp_string(entry['description_zh'])}"
            "},"
        )
    lines.append("}};")
    lines.append("")
    lines.append(
        "const RpcStatusCodeInfo* find_rpc_status_code(RpcStatusCode code) noexcept;"
    )
    lines.append(
        "const RpcStatusCodeInfo* find_rpc_status_code_by_numeric("
        "std::int32_t numeric) noexcept;"
    )
    lines.append(
        "const RpcStatusCodeInfo* find_rpc_status_code_by_name("
        "std::string_view name) noexcept;"
    )
    lines.append("")
    lines.append("}  // namespace shidou::v1")
    lines.append("")
    return "\n".join(lines)


def render_cpp_source() -> str:
    return """// Generated from spec/registry/fault_codes.yaml. Do not edit by hand.
#include "shidou/spec/fault_codes.hpp"

#include <algorithm>

namespace shidou::v1 {

const FaultCodeInfo* find_fault_code(std::uint32_t numeric) noexcept {
  const auto it = std::lower_bound(
      kFaultCodeTable.begin(), kFaultCodeTable.end(), numeric,
      [](const FaultCodeInfo& info, std::uint32_t value) { return info.numeric < value; });
  if (it == kFaultCodeTable.end() || it->numeric != numeric) {
    return nullptr;
  }
  return &*it;
}

const FaultCodeInfo* find_fault_code_by_short(std::string_view short_code) noexcept {
  const auto it = std::find_if(
      kFaultCodeTable.begin(), kFaultCodeTable.end(),
      [short_code](const FaultCodeInfo& info) { return info.short_code == short_code; });
  if (it == kFaultCodeTable.end()) {
    return nullptr;
  }
  return &*it;
}

std::string_view fault_code_short(std::uint32_t numeric) noexcept {
  const auto* info = find_fault_code(numeric);
  return info == nullptr ? std::string_view{} : info->short_code;
}

std::string_view fault_code_title_zh(std::uint32_t numeric) noexcept {
  const auto* info = find_fault_code(numeric);
  return info == nullptr ? std::string_view{} : info->title_zh;
}

std::string_view fault_code_hint_zh(std::uint32_t numeric) noexcept {
  const auto* info = find_fault_code(numeric);
  return info == nullptr ? std::string_view{} : info->hint_zh;
}

std::string_view fault_code_action_policy(std::uint32_t numeric) noexcept {
  const auto* info = find_fault_code(numeric);
  return info == nullptr ? std::string_view{} : info->action_policy;
}

std::optional<std::uint32_t> fault_code_numeric_from_short(
    std::string_view short_code) noexcept {
  const auto* info = find_fault_code_by_short(short_code);
  if (info == nullptr) {
    return std::nullopt;
  }
  return info->numeric;
}

const RpcStatusCodeInfo* find_rpc_status_code(RpcStatusCode code) noexcept {
  const auto it = std::find_if(
      kRpcStatusCodeTable.begin(), kRpcStatusCodeTable.end(),
      [code](const RpcStatusCodeInfo& info) { return info.code == code; });
  if (it == kRpcStatusCodeTable.end()) {
    return nullptr;
  }
  return &*it;
}

const RpcStatusCodeInfo* find_rpc_status_code_by_numeric(std::int32_t numeric) noexcept {
  const auto it = std::lower_bound(
      kRpcStatusCodeTable.begin(), kRpcStatusCodeTable.end(), numeric,
      [](const RpcStatusCodeInfo& info, std::int32_t value) { return info.numeric < value; });
  if (it == kRpcStatusCodeTable.end() || it->numeric != numeric) {
    return nullptr;
  }
  return &*it;
}

const RpcStatusCodeInfo* find_rpc_status_code_by_name(std::string_view name) noexcept {
  const auto it = std::find_if(
      kRpcStatusCodeTable.begin(), kRpcStatusCodeTable.end(),
      [name](const RpcStatusCodeInfo& info) { return info.name == name; });
  if (it == kRpcStatusCodeTable.end()) {
    return nullptr;
  }
  return &*it;
}

}  // namespace shidou::v1
"""


def render_python_module(registry: dict[str, Any]) -> str:
    codes = _sorted_codes(registry)
    rpc_codes = _sorted_rpc_codes(registry)
    lines: list[str] = []
    lines.append('"""Generated from spec/registry/fault_codes.yaml. Do not edit by hand."""')
    lines.append("")
    lines.append("from __future__ import annotations")
    lines.append("")
    lines.append("from dataclasses import dataclass")
    lines.append("from enum import IntEnum")
    lines.append("")
    lines.append("FAULT_CODES_SCHEMA_VERSION = 1")
    lines.append("")
    lines.append("")
    lines.append("class FaultCode(IntEnum):")
    for entry in codes:
        lines.append(
            f"    {fault_identifier(entry['code'])} = 0x{int(entry['numeric']):08X}"
        )
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class FaultCodeInfo:")
    lines.append("    code: FaultCode")
    lines.append("    numeric: int")
    lines.append("    short_code: str")
    lines.append("    identifier: str")
    lines.append("    domain: str")
    lines.append("    severity: int")
    lines.append("    action_policy: str")
    lines.append("    title_zh: str")
    lines.append("    hint_zh: str")
    lines.append("")
    lines.append("")
    lines.append(f"FAULT_CODES: tuple[FaultCodeInfo, ...] = (")
    for entry in codes:
        ident = fault_identifier(entry["code"])
        lines.append("    FaultCodeInfo(")
        lines.append(f"        code=FaultCode.{ident},")
        lines.append(f"        numeric=0x{int(entry['numeric']):08X},")
        lines.append(f"        short_code={_python_string(entry['code'])},")
        lines.append(f"        identifier={_python_string(ident)},")
        lines.append(f"        domain={_python_string(entry['domain'])},")
        lines.append(f"        severity={int(entry['severity'])},")
        lines.append(f"        action_policy={_python_string(entry['action_policy'])},")
        lines.append(f"        title_zh={_python_string(entry['title_zh'])},")
        lines.append(f"        hint_zh={_python_string(entry['hint_zh'])},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append(
        "FAULT_CODES_BY_NUMERIC: dict[int, FaultCodeInfo] = "
        "{info.numeric: info for info in FAULT_CODES}"
    )
    lines.append(
        "FAULT_CODES_BY_SHORT: dict[str, FaultCodeInfo] = "
        "{info.short_code: info for info in FAULT_CODES}"
    )
    lines.append("")
    lines.append("")
    lines.append("def lookup_fault_code(numeric: int) -> FaultCodeInfo | None:")
    lines.append("    return FAULT_CODES_BY_NUMERIC.get(int(numeric))")
    lines.append("")
    lines.append("")
    lines.append(
        "def lookup_fault_code_by_short(short_code: str) -> FaultCodeInfo | None:"
    )
    lines.append("    return FAULT_CODES_BY_SHORT.get(short_code)")
    lines.append("")
    lines.append("")
    lines.append("def fault_code_short(numeric: int) -> str:")
    lines.append("    info = lookup_fault_code(numeric)")
    lines.append('    return "" if info is None else info.short_code')
    lines.append("")
    lines.append("")
    lines.append("def fault_code_title_zh(numeric: int) -> str:")
    lines.append("    info = lookup_fault_code(numeric)")
    lines.append('    return "" if info is None else info.title_zh')
    lines.append("")
    lines.append("")
    lines.append("def fault_code_hint_zh(numeric: int) -> str:")
    lines.append("    info = lookup_fault_code(numeric)")
    lines.append('    return "" if info is None else info.hint_zh')
    lines.append("")
    lines.append("")
    lines.append("def fault_code_action_policy(numeric: int) -> str:")
    lines.append("    info = lookup_fault_code(numeric)")
    lines.append('    return "" if info is None else info.action_policy')
    lines.append("")
    lines.append("")
    lines.append("def fault_code_numeric_from_short(short_code: str) -> int | None:")
    lines.append("    info = lookup_fault_code_by_short(short_code)")
    lines.append("    return None if info is None else info.numeric")
    lines.append("")
    lines.append("")
    lines.append("class RpcStatusCode(IntEnum):")
    for entry in rpc_codes:
        lines.append(f"    {entry['name']} = {int(entry['code'])}")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class RpcStatusCodeInfo:")
    lines.append("    code: RpcStatusCode")
    lines.append("    numeric: int")
    lines.append("    name: str")
    lines.append("    category: str")
    lines.append("    retryable: bool")
    lines.append("    cli_exit_code: int")
    lines.append("    description_zh: str")
    lines.append("")
    lines.append("")
    lines.append("RPC_STATUS_CODES: tuple[RpcStatusCodeInfo, ...] = (")
    for entry in rpc_codes:
        retryable = "True" if entry["retryable"] else "False"
        lines.append("    RpcStatusCodeInfo(")
        lines.append(f"        code=RpcStatusCode.{entry['name']},")
        lines.append(f"        numeric={int(entry['code'])},")
        lines.append(f"        name={_python_string(entry['name'])},")
        lines.append(f"        category={_python_string(entry['category'])},")
        lines.append(f"        retryable={retryable},")
        lines.append(f"        cli_exit_code={int(entry['cli_exit_code'])},")
        lines.append(f"        description_zh={_python_string(entry['description_zh'])},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append(
        "RPC_STATUS_CODES_BY_NUMERIC: dict[int, RpcStatusCodeInfo] = "
        "{info.numeric: info for info in RPC_STATUS_CODES}"
    )
    lines.append(
        "RPC_STATUS_CODES_BY_NAME: dict[str, RpcStatusCodeInfo] = "
        "{info.name: info for info in RPC_STATUS_CODES}"
    )
    lines.append("")
    lines.append("")
    lines.append("def lookup_rpc_status_code(numeric: int) -> RpcStatusCodeInfo | None:")
    lines.append("    return RPC_STATUS_CODES_BY_NUMERIC.get(int(numeric))")
    lines.append("")
    lines.append("")
    lines.append(
        "def lookup_rpc_status_code_by_name(name: str) -> RpcStatusCodeInfo | None:"
    )
    lines.append("    return RPC_STATUS_CODES_BY_NAME.get(name)")
    lines.append("")
    return "\n".join(lines)


def render_rust_module(registry: dict[str, Any]) -> str:
    codes = _sorted_codes(registry)
    rpc_codes = _sorted_rpc_codes(registry)
    lines: list[str] = []
    lines.append("// Generated from spec/registry/fault_codes.yaml. Do not edit by hand.")
    lines.append("")
    lines.append("#[allow(non_camel_case_types)]")
    lines.append(
        "#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]"
    )
    lines.append("#[repr(i32)]")
    lines.append("pub enum RpcStatusCode {")
    for entry in rpc_codes:
        lines.append(f"    {entry['name']} = {int(entry['code'])},")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct RpcStatusCodeInfo {")
    lines.append("    pub code: RpcStatusCode,")
    lines.append("    pub numeric: i32,")
    lines.append("    pub name: &'static str,")
    lines.append("    pub category: &'static str,")
    lines.append("    pub retryable: bool,")
    lines.append("    pub cli_exit_code: i32,")
    lines.append("    pub description_zh: &'static str,")
    lines.append("}")
    lines.append("")
    lines.append(
        f"pub const RPC_STATUS_CODES: &[RpcStatusCodeInfo] = &["
    )
    for entry in rpc_codes:
        retryable = "true" if entry["retryable"] else "false"
        lines.append("    RpcStatusCodeInfo {")
        lines.append(f"        code: RpcStatusCode::{entry['name']},")
        lines.append(f"        numeric: {int(entry['code'])},")
        lines.append(f"        name: {_rust_string(entry['name'])},")
        lines.append(f"        category: {_rust_string(entry['category'])},")
        lines.append(f"        retryable: {retryable},")
        lines.append(f"        cli_exit_code: {int(entry['cli_exit_code'])},")
        lines.append(
            f"        description_zh: {_rust_string(entry['description_zh'])},")
        lines.append("    },")
    lines.append("];")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]")
    lines.append("#[repr(u32)]")
    lines.append("pub enum FaultCode {")
    for entry in codes:
        lines.append(
            f"    {fault_identifier(entry['code'])} = 0x{int(entry['numeric']):08X},"
        )
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct FaultCodeInfo {")
    lines.append("    pub code: FaultCode,")
    lines.append("    pub numeric: u32,")
    lines.append("    pub short_code: &'static str,")
    lines.append("    pub identifier: &'static str,")
    lines.append("    pub domain: &'static str,")
    lines.append("    pub severity: u8,")
    lines.append("    pub action_policy: &'static str,")
    lines.append("    pub title_zh: &'static str,")
    lines.append("    pub hint_zh: &'static str,")
    lines.append("}")
    lines.append("")
    lines.append("pub const FAULT_CODES: &[FaultCodeInfo] = &[")
    for entry in codes:
        ident = fault_identifier(entry["code"])
        lines.append("    FaultCodeInfo {")
        lines.append(f"        code: FaultCode::{ident},")
        lines.append(f"        numeric: 0x{int(entry['numeric']):08X},")
        lines.append(f"        short_code: {_rust_string(entry['code'])},")
        lines.append(f"        identifier: {_rust_string(ident)},")
        lines.append(f"        domain: {_rust_string(entry['domain'])},")
        lines.append(f"        severity: {int(entry['severity'])},")
        lines.append(f"        action_policy: {_rust_string(entry['action_policy'])},")
        lines.append(f"        title_zh: {_rust_string(entry['title_zh'])},")
        lines.append(f"        hint_zh: {_rust_string(entry['hint_zh'])},")
        lines.append("    },")
    lines.append("];")
    lines.append("")
    lines.append(
        "pub fn lookup_fault_code(numeric: u32) -> Option<&'static FaultCodeInfo> {"
    )
    lines.append("    FAULT_CODES.iter().find(|info| info.numeric == numeric)")
    lines.append("}")
    lines.append("")
    lines.append(
        "pub fn lookup_fault_code_by_short(short_code: &str) "
        "-> Option<&'static FaultCodeInfo> {"
    )
    lines.append("    FAULT_CODES.iter().find(|info| info.short_code == short_code)")
    lines.append("}")
    lines.append("")
    lines.append("pub fn fault_code_short(numeric: u32) -> &'static str {")
    lines.append("    match lookup_fault_code(numeric) {")
    lines.append("        Some(info) => info.short_code,")
    lines.append('        None => "",')
    lines.append("    }")
    lines.append("}")
    lines.append("")
    lines.append("pub fn fault_code_title_zh(numeric: u32) -> &'static str {")
    lines.append("    match lookup_fault_code(numeric) {")
    lines.append("        Some(info) => info.title_zh,")
    lines.append('        None => "",')
    lines.append("    }")
    lines.append("}")
    lines.append("")
    lines.append("pub fn fault_code_hint_zh(numeric: u32) -> &'static str {")
    lines.append("    match lookup_fault_code(numeric) {")
    lines.append("        Some(info) => info.hint_zh,")
    lines.append('        None => "",')
    lines.append("    }")
    lines.append("}")
    lines.append("")
    lines.append("pub fn fault_code_action_policy(numeric: u32) -> &'static str {")
    lines.append("    match lookup_fault_code(numeric) {")
    lines.append("        Some(info) => info.action_policy,")
    lines.append('        None => "",')
    lines.append("    }")
    lines.append("}")
    lines.append("")
    lines.append(
        "pub fn fault_code_numeric_from_short(short_code: &str) -> Option<u32> {"
    )
    lines.append(
        "    lookup_fault_code_by_short(short_code).map(|info| info.numeric)"
    )
    lines.append("}")
    lines.append("")
    lines.append(
        "pub fn lookup_rpc_status_code(code: RpcStatusCode) "
        "-> Option<&'static RpcStatusCodeInfo> {"
    )
    lines.append("    RPC_STATUS_CODES.iter().find(|info| info.code == code)")
    lines.append("}")
    lines.append("")
    lines.append(
        "pub fn lookup_rpc_status_code_by_numeric(numeric: i32) "
        "-> Option<&'static RpcStatusCodeInfo> {"
    )
    lines.append("    RPC_STATUS_CODES.iter().find(|info| info.numeric == numeric)")
    lines.append("}")
    lines.append("")
    lines.append(
        "pub fn lookup_rpc_status_code_by_name(name: &str) "
        "-> Option<&'static RpcStatusCodeInfo> {"
    )
    lines.append("    RPC_STATUS_CODES.iter().find(|info| info.name == name)")
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def _selected_langs(lang: str) -> set[str]:
    normalized = lang.lower()
    if normalized == "all":
        return {"cpp", "python", "rust"}
    if normalized in {"py", "python"}:
        return {"python"}
    if normalized in {"rs", "rust"}:
        return {"rust"}
    if normalized == "cpp":
        return {"cpp"}
    _fail(f"unsupported language {lang!r}; expected all, cpp, python or rust")
    return set()


def render_fault_code_files(registry: dict[str, Any], lang: str = "all") -> dict[str, str]:
    langs = _selected_langs(lang)
    files: dict[str, str] = {}
    if "cpp" in langs:
        files["cpp/include/shidou/spec/fault_codes.hpp"] = render_cpp_header(registry)
        files["cpp/src/fault_codes.cpp"] = render_cpp_source()
    if "python" in langs:
        files["python/shidou_spec/fault_codes.py"] = render_python_module(registry)
    if "rust" in langs:
        files["rust/fault_codes.rs"] = render_rust_module(registry)
    return files


def generate_fault_codes(
    root: Path, out: Path, *, lang: str = "all", check: bool = False
) -> list[Path]:
    registry = load_fault_registry(root.resolve())
    files = render_fault_code_files(registry, lang)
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
        _fail("; ".join(drift))
    return written


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--root",
        type=Path,
        default=DEFAULT_ROOT,
        help="spec directory containing registry/fault_codes.yaml",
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
        help="verify that --out matches the freshly generated bindings",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        generate_fault_codes(
            args.root, args.out.resolve(), lang=args.lang, check=args.check
        )
    except (OSError, ValueError, yaml.YAMLError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    if args.check:
        print("fault code bindings up to date")
    else:
        print("fault code bindings generated")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
