#!/usr/bin/env python3
"""Generates the C++20 shidou_spec contract package from the contract model.

The generated code has no dependencies beyond the C++20 standard library and
provides typed structs, enums, protobuf wire encode/decode, schema identity,
registry tables and fault-code bindings.
"""

from __future__ import annotations

from typing import Sequence

import contract_model
import gen_fault_codes
import proto_parser

SCALAR_CPP_TYPES = {
    "double": "double",
    "float": "float",
    "int32": "std::int32_t",
    "int64": "std::int64_t",
    "uint32": "std::uint32_t",
    "uint64": "std::uint64_t",
    "sint32": "std::int32_t",
    "sint64": "std::int64_t",
    "fixed32": "std::uint32_t",
    "sfixed32": "std::int32_t",
    "fixed64": "std::uint64_t",
    "sfixed64": "std::int64_t",
    "bool": "bool",
    "string": "std::string",
    "bytes": "std::vector<std::uint8_t>",
}

SCALAR_CPP_DEFAULTS = {
    "double": "0.0",
    "float": "0.0F",
    "int32": "0",
    "int64": "0",
    "uint32": "0",
    "uint64": "0",
    "sint32": "0",
    "sint64": "0",
    "fixed32": "0",
    "sfixed32": "0",
    "fixed64": "0",
    "sfixed64": "0",
    "bool": "false",
    "string": "",
    "bytes": "",
}

WIRE_TYPES = {
    "double": 1,
    "float": 5,
    "int32": 0,
    "int64": 0,
    "uint32": 0,
    "uint64": 0,
    "sint32": 0,
    "sint64": 0,
    "fixed32": 5,
    "sfixed32": 5,
    "fixed64": 1,
    "sfixed64": 1,
    "bool": 0,
    "string": 2,
    "bytes": 2,
    "enum": 0,
    "message": 2,
    "map": 2,
}

PACKABLE_SCALARS = frozenset(
    {
        "double",
        "float",
        "int32",
        "int64",
        "uint32",
        "uint64",
        "sint32",
        "sint64",
        "fixed32",
        "sfixed32",
        "fixed64",
        "sfixed64",
        "bool",
    }
)


def short_name(full_name: str) -> str:
    return full_name.rsplit(".", 1)[-1]


def cpp_string_literal(value: str) -> str:
    """Encodes string as a C++ narrow literal with non-ASCII bytes escaped."""

    parts = ['"']
    for byte in value.encode("utf-8"):
        if byte == 0x5C:
            parts.append("\\\\")
        elif byte == 0x22:
            parts.append('\\"')
        elif 0x20 <= byte <= 0x7E:
            parts.append(chr(byte))
        else:
            parts.append(f"\\{byte:03o}")
    parts.append('"')
    return "".join(parts)


def field_wire_type(field: proto_parser.ProtoField) -> int:
    if field.kind in ("enum", "message", "map"):
        return WIRE_TYPES[field.kind]
    if field.kind == "scalar":
        return WIRE_TYPES[field.resolved_type]
    raise ValueError(f"unsupported field kind {field.kind!r}")


def field_cpp_type(field: proto_parser.ProtoField) -> str:
    if field.is_map:
        if field.map_key != "string" or field.map_value != "string":
            raise ValueError(
                f"{field.file}:{field.line}: only map<string, string> is supported"
            )
        return "std::map<std::string, std::string>"
    if field.kind == "message":
        base = short_name(field.resolved_type)
    elif field.kind == "enum":
        base = short_name(field.resolved_type)
    elif field.kind == "scalar":
        base = SCALAR_CPP_TYPES[field.resolved_type]
    else:
        raise ValueError(f"unsupported field kind {field.kind!r}")
    if field.repeated:
        return f"std::vector<{base}>"
    if field.kind == "message" or field.optional:
        return f"std::optional<{base}>"
    return base


def is_packable(field: proto_parser.ProtoField) -> bool:
    if field.kind == "enum":
        return True
    return field.kind == "scalar" and field.resolved_type in PACKABLE_SCALARS


def _enum_zero_member(enum_decl: proto_parser.ProtoEnum) -> str:
    zero = enum_decl.zero_value
    if zero is None:
        raise ValueError(f"enum {enum_decl.full_name} has no zero value")
    return zero.name


def render_wire_header() -> str:
    return """// Generated protobuf wire runtime for shidou_spec. Do not edit by hand.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace shidou::v1 {

inline constexpr std::uint8_t kWireVarint = 0;
inline constexpr std::uint8_t kWireFixed64 = 1;
inline constexpr std::uint8_t kWireLengthDelimited = 2;
inline constexpr std::uint8_t kWireStartGroup = 3;
inline constexpr std::uint8_t kWireEndGroup = 4;
inline constexpr std::uint8_t kWireFixed32 = 5;

class Writer {
 public:
  void write_varint(std::uint64_t value);
  void write_tag(std::uint32_t field_number, std::uint8_t wire_type);
  void write_length_delimited(std::span<const std::uint8_t> payload);
  void write_length_delimited(std::string_view payload);
  void write_bytes(std::span<const std::uint8_t> payload) {
    write_length_delimited(payload);
  }
  void write_string(std::string_view value) { write_length_delimited(value); }
  void write_int32(std::int32_t value);
  void write_int64(std::int64_t value);
  void write_uint32(std::uint32_t value);
  void write_uint64(std::uint64_t value);
  void write_sint32(std::int32_t value);
  void write_sint64(std::int64_t value);
  void write_bool(bool value);
  void write_fixed32(std::uint32_t value);
  void write_sfixed32(std::int32_t value);
  void write_fixed64(std::uint64_t value);
  void write_sfixed64(std::int64_t value);
  void write_float(float value);
  void write_double(double value);

  std::span<const std::uint8_t> bytes() const noexcept {
    return std::span<const std::uint8_t>(buffer_);
  }
  const std::vector<std::uint8_t>& buffer() const noexcept { return buffer_; }
  std::vector<std::uint8_t> take() noexcept { return std::move(buffer_); }
  void clear() noexcept { buffer_.clear(); }

 private:
  std::vector<std::uint8_t> buffer_;
};

class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> data) noexcept : data_(data) {}

  bool eof() const noexcept { return pos_ >= data_.size(); }
  std::size_t position() const noexcept { return pos_; }

  bool read_varint(std::uint64_t& out) noexcept;
  bool read_tag(std::uint32_t& field_number, std::uint8_t& wire_type) noexcept;
  bool read_fixed32(std::uint32_t& out) noexcept;
  bool read_fixed64(std::uint64_t& out) noexcept;
  bool read_bytes(std::span<const std::uint8_t>& out) noexcept;
  bool read_string(std::string& out);
  bool read_int32(std::int32_t& out) noexcept;
  bool read_int64(std::int64_t& out) noexcept;
  bool read_uint32(std::uint32_t& out) noexcept;
  bool read_uint64(std::uint64_t& out) noexcept;
  bool read_sint32(std::int32_t& out) noexcept;
  bool read_sint64(std::int64_t& out) noexcept;
  bool read_bool(bool& out) noexcept;
  bool read_sfixed32(std::int32_t& out) noexcept;
  bool read_sfixed64(std::int64_t& out) noexcept;
  bool read_float(float& out) noexcept;
  bool read_double(double& out) noexcept;
  bool skip(std::uint32_t field_number, std::uint8_t wire_type);

 private:
  bool skip_impl(std::uint32_t field_number, std::uint8_t wire_type, int depth);

  std::span<const std::uint8_t> data_;
  std::size_t pos_ = 0;
};

inline std::int32_t ToInt32(std::uint64_t raw) noexcept {
  return static_cast<std::int32_t>(static_cast<std::uint32_t>(raw));
}

inline std::int64_t ToInt64(std::uint64_t raw) noexcept {
  return static_cast<std::int64_t>(raw);
}

bool IsValidUtf8(std::string_view text) noexcept;

}  // namespace shidou::v1
"""


def render_wire_source() -> str:
    return """// Generated protobuf wire runtime for shidou_spec. Do not edit by hand.
#include "shidou/spec/wire.hpp"

#include <bit>

namespace shidou::v1 {

void Writer::write_varint(std::uint64_t value) {
  while (value >= 0x80U) {
    buffer_.push_back(static_cast<std::uint8_t>((value & 0x7FU) | 0x80U));
    value >>= 7U;
  }
  buffer_.push_back(static_cast<std::uint8_t>(value));
}

void Writer::write_tag(std::uint32_t field_number, std::uint8_t wire_type) {
  write_varint((static_cast<std::uint64_t>(field_number) << 3U) | wire_type);
}

void Writer::write_length_delimited(std::span<const std::uint8_t> payload) {
  write_varint(static_cast<std::uint64_t>(payload.size()));
  buffer_.insert(buffer_.end(), payload.begin(), payload.end());
}

void Writer::write_length_delimited(std::string_view payload) {
  write_varint(static_cast<std::uint64_t>(payload.size()));
  const auto* bytes = reinterpret_cast<const std::uint8_t*>(payload.data());
  buffer_.insert(buffer_.end(), bytes, bytes + payload.size());
}

void Writer::write_int32(std::int32_t value) {
  write_varint(static_cast<std::uint64_t>(static_cast<std::int64_t>(value)));
}

void Writer::write_int64(std::int64_t value) {
  write_varint(static_cast<std::uint64_t>(value));
}

void Writer::write_uint32(std::uint32_t value) {
  write_varint(static_cast<std::uint64_t>(value));
}

void Writer::write_uint64(std::uint64_t value) { write_varint(value); }

void Writer::write_sint32(std::int32_t value) {
  const std::uint32_t raw = static_cast<std::uint32_t>(value);
  const std::uint32_t sign = (raw & 0x80000000U) != 0U ? 0xFFFFFFFFU : 0U;
  write_varint(static_cast<std::uint64_t>((raw << 1U) ^ sign));
}

void Writer::write_sint64(std::int64_t value) {
  const std::uint64_t raw = static_cast<std::uint64_t>(value);
  const std::uint64_t sign =
      (raw & 0x8000000000000000ULL) != 0ULL ? 0xFFFFFFFFFFFFFFFFULL : 0ULL;
  write_varint((raw << 1U) ^ sign);
}

void Writer::write_bool(bool value) { write_varint(value ? 1U : 0U); }

void Writer::write_fixed32(std::uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8) {
    buffer_.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
  }
}

void Writer::write_sfixed32(std::int32_t value) {
  write_fixed32(static_cast<std::uint32_t>(value));
}

void Writer::write_fixed64(std::uint64_t value) {
  for (int shift = 0; shift < 64; shift += 8) {
    buffer_.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
  }
}

void Writer::write_sfixed64(std::int64_t value) {
  write_fixed64(static_cast<std::uint64_t>(value));
}

void Writer::write_float(float value) {
  write_fixed32(std::bit_cast<std::uint32_t>(value));
}

void Writer::write_double(double value) {
  write_fixed64(std::bit_cast<std::uint64_t>(value));
}

bool Reader::read_varint(std::uint64_t& out) noexcept {
  std::uint64_t result = 0;
  int shift = 0;
  while (true) {
    if (pos_ >= data_.size()) {
      return false;
    }
    const std::uint8_t byte = data_[pos_++];
    if (shift == 63 && byte > 1U) {
      return false;
    }
    result |= static_cast<std::uint64_t>(byte & 0x7FU) << shift;
    if ((byte & 0x80U) == 0U) {
      out = result;
      return true;
    }
    shift += 7;
    if (shift >= 70) {
      return false;
    }
  }
}

bool Reader::read_tag(std::uint32_t& field_number,
                      std::uint8_t& wire_type) noexcept {
  std::uint64_t key = 0;
  if (!read_varint(key)) {
    return false;
  }
  const std::uint64_t number = key >> 3U;
  const std::uint8_t type = static_cast<std::uint8_t>(key & 7U);
  if (number == 0U || number > 536870911U || type > 5U) {
    return false;
  }
  field_number = static_cast<std::uint32_t>(number);
  wire_type = type;
  return true;
}

bool Reader::read_fixed32(std::uint32_t& out) noexcept {
  if (data_.size() - pos_ < 4U) {
    return false;
  }
  const std::uint8_t* p = data_.data() + pos_;
  out = static_cast<std::uint32_t>(p[0]) |
        (static_cast<std::uint32_t>(p[1]) << 8U) |
        (static_cast<std::uint32_t>(p[2]) << 16U) |
        (static_cast<std::uint32_t>(p[3]) << 24U);
  pos_ += 4U;
  return true;
}

bool Reader::read_fixed64(std::uint64_t& out) noexcept {
  if (data_.size() - pos_ < 8U) {
    return false;
  }
  const std::uint8_t* p = data_.data() + pos_;
  std::uint64_t value = 0;
  for (int index = 7; index >= 0; --index) {
    value = (value << 8U) | static_cast<std::uint64_t>(p[index]);
  }
  out = value;
  pos_ += 8U;
  return true;
}

bool Reader::read_bytes(std::span<const std::uint8_t>& out) noexcept {
  std::uint64_t length = 0;
  if (!read_varint(length)) {
    return false;
  }
  const std::size_t remaining = data_.size() - pos_;
  if (length > static_cast<std::uint64_t>(remaining)) {
    return false;
  }
  const std::size_t count = static_cast<std::size_t>(length);
  out = data_.subspan(pos_, count);
  pos_ += count;
  return true;
}

bool Reader::read_string(std::string& out) {
  std::span<const std::uint8_t> raw;
  if (!read_bytes(raw)) {
    return false;
  }
  if (raw.empty()) {
    out.clear();
    return true;
  }
  const std::string_view text(reinterpret_cast<const char*>(raw.data()),
                              raw.size());
  if (!IsValidUtf8(text)) {
    return false;
  }
  out.assign(text);
  return true;
}

bool Reader::read_int32(std::int32_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  out = ToInt32(raw);
  return true;
}

bool Reader::read_int64(std::int64_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  out = static_cast<std::int64_t>(raw);
  return true;
}

bool Reader::read_uint32(std::uint32_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  out = static_cast<std::uint32_t>(raw);
  return true;
}

bool Reader::read_uint64(std::uint64_t& out) noexcept {
  return read_varint(out);
}

bool Reader::read_sint32(std::int32_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  const std::uint32_t value = static_cast<std::uint32_t>(raw);
  out = static_cast<std::int32_t>((value >> 1U) ^ (0U - (value & 1U)));
  return true;
}

bool Reader::read_sint64(std::int64_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  out = static_cast<std::int64_t>((raw >> 1U) ^ (0ULL - (raw & 1ULL)));
  return true;
}

bool Reader::read_bool(bool& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_varint(raw)) {
    return false;
  }
  out = raw != 0U;
  return true;
}

bool Reader::read_sfixed32(std::int32_t& out) noexcept {
  std::uint32_t raw = 0;
  if (!read_fixed32(raw)) {
    return false;
  }
  out = static_cast<std::int32_t>(raw);
  return true;
}

bool Reader::read_sfixed64(std::int64_t& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_fixed64(raw)) {
    return false;
  }
  out = static_cast<std::int64_t>(raw);
  return true;
}

bool Reader::read_float(float& out) noexcept {
  std::uint32_t raw = 0;
  if (!read_fixed32(raw)) {
    return false;
  }
  out = std::bit_cast<float>(raw);
  return true;
}

bool Reader::read_double(double& out) noexcept {
  std::uint64_t raw = 0;
  if (!read_fixed64(raw)) {
    return false;
  }
  out = std::bit_cast<double>(raw);
  return true;
}

bool Reader::skip(std::uint32_t field_number, std::uint8_t wire_type) {
  return skip_impl(field_number, wire_type, 0);
}

bool Reader::skip_impl(std::uint32_t field_number, std::uint8_t wire_type,
                       int depth) {
  if (depth > 100) {
    return false;
  }
  switch (wire_type) {
    case kWireVarint: {
      std::uint64_t value = 0;
      return read_varint(value);
    }
    case kWireFixed64: {
      std::uint64_t value = 0;
      return read_fixed64(value);
    }
    case kWireLengthDelimited: {
      std::span<const std::uint8_t> payload;
      return read_bytes(payload);
    }
    case kWireFixed32: {
      std::uint32_t value = 0;
      return read_fixed32(value);
    }
    case kWireStartGroup: {
      while (true) {
        std::uint32_t nested_field = 0;
        std::uint8_t nested_wire = 0;
        if (!read_tag(nested_field, nested_wire)) {
          return false;
        }
        if (nested_wire == kWireEndGroup) {
          return nested_field == field_number;
        }
        if (!skip_impl(nested_field, nested_wire, depth + 1)) {
          return false;
        }
      }
    }
    default:
      return false;
  }
}

bool IsValidUtf8(std::string_view text) noexcept {
  std::size_t index = 0;
  const std::size_t size = text.size();
  while (index < size) {
    const unsigned char first = static_cast<unsigned char>(text[index]);
    if (first < 0x80U) {
      ++index;
      continue;
    }
    int extra = 0;
    std::uint32_t code_point = 0;
    if ((first & 0xE0U) == 0xC0U) {
      extra = 1;
      code_point = first & 0x1FU;
    } else if ((first & 0xF0U) == 0xE0U) {
      extra = 2;
      code_point = first & 0x0FU;
    } else if ((first & 0xF8U) == 0xF0U) {
      extra = 3;
      code_point = first & 0x07U;
    } else {
      return false;
    }
    if (index + static_cast<std::size_t>(extra) >= size) {
      return false;
    }
    for (int offset = 1; offset <= extra; ++offset) {
      const unsigned char cont = static_cast<unsigned char>(
          text[index + static_cast<std::size_t>(offset)]);
      if ((cont & 0xC0U) != 0x80U) {
        return false;
      }
      code_point = (code_point << 6U) | (cont & 0x3FU);
    }
    if ((extra == 1 && code_point < 0x80U) ||
        (extra == 2 && code_point < 0x800U) ||
        (extra == 3 && code_point < 0x10000U) ||
        code_point > 0x10FFFFU ||
        (code_point >= 0xD800U && code_point <= 0xDFFFU)) {
      return false;
    }
    index += static_cast<std::size_t>(extra) + 1U;
  }
  return true;
}

}  // namespace shidou::v1
"""


def render_schema_hash_header(contract: contract_model.ContractModel) -> str:
    lines: list[str] = []
    lines.append("// Generated from spec/VERSION and contract digests. Do not edit by hand.")
    lines.append("#pragma once")
    lines.append("")
    lines.append("#include <cstdint>")
    lines.append("#include <string_view>")
    lines.append("")
    lines.append("namespace shidou::v1 {")
    lines.append("")
    lines.append(f"inline constexpr std::string_view kSpecSemver = {cpp_string_literal(contract.version)};")
    lines.append(f"inline constexpr std::uint32_t kProtocolMajor = {contract.protocol_major}U;")
    lines.append(
        f"inline constexpr std::string_view kSchemaHash = {cpp_string_literal(contract.schema_hash)};"
    )
    lines.append(
        f"inline constexpr std::uint64_t kSchemaHash64 = {contract.schema_hash64}ULL;"
    )
    lines.append(
        f"inline constexpr std::string_view kSchemaHash64Hex = {cpp_string_literal(contract.schema_hash64_hex)};"
    )
    lines.append("")
    lines.append("inline constexpr std::string_view schema_hash = kSchemaHash;")
    lines.append("inline constexpr std::uint64_t schema_hash64 = kSchemaHash64;")
    lines.append("inline constexpr std::string_view schema_hash64_hex = kSchemaHash64Hex;")
    lines.append("inline constexpr std::string_view spec_semver = kSpecSemver;")
    lines.append("inline constexpr std::uint32_t protocol_major = kProtocolMajor;")
    lines.append("")
    lines.append("}  // namespace shidou::v1")
    lines.append("")
    return "\n".join(lines)


def render_registry_header(contract: contract_model.ContractModel) -> str:
    registry = contract.registry
    lines: list[str] = []
    lines.append("// Generated from spec/registry/topics.yaml and ports.yaml. Do not edit by hand.")
    lines.append("#pragma once")
    lines.append("")
    lines.append("#include <cstdint>")
    lines.append("#include <span>")
    lines.append("#include <string_view>")
    lines.append("")
    lines.append("namespace shidou::v1 {")
    lines.append("")
    lines.append("struct TopicSpec {")
    lines.append("  std::string_view id;")
    lines.append("  std::string_view key_expr;")
    lines.append("  std::string_view msg;")
    lines.append("  std::string_view plane;")
    lines.append("  std::uint32_t max_hz;")
    lines.append("  std::string_view reliability;")
    lines.append("  std::string_view congestion;")
    lines.append("  std::string_view priority;")
    lines.append("  std::span<const std::string_view> publishers;")
    lines.append("  bool offboard_exposed;")
    lines.append("  bool retained;")
    lines.append("};")
    lines.append("")
    lines.append("struct QueryableSpec {")
    lines.append("  std::string_view key_expr;")
    lines.append("  std::string_view service;")
    lines.append("  std::string_view req;")
    lines.append("  std::string_view resp;")
    lines.append("  std::string_view lane;")
    lines.append("  std::string_view min_role;")
    lines.append("  bool requires_lease;")
    lines.append("  bool requires_all_disabled;")
    lines.append("  bool requires_dev_profile;")
    lines.append("};")
    lines.append("")
    lines.append("struct NetworkPortSpec {")
    lines.append("  std::string_view name;")
    lines.append("  std::uint32_t port;")
    lines.append("  std::string_view proto;")
    lines.append("  std::string_view bind;")
    lines.append("  std::string_view service;")
    lines.append("  std::string_view firewall;")
    lines.append("  std::string_view tls;")
    lines.append("  std::string_view description;")
    lines.append("};")
    lines.append("")
    lines.append("struct HostLocalPortSpec {")
    lines.append("  std::string_view name;")
    lines.append("  std::uint32_t port;")
    lines.append("  std::string_view proto;")
    lines.append("  std::string_view bind;")
    lines.append("  std::string_view service;")
    lines.append("  std::string_view description;")
    lines.append("};")
    lines.append("")
    lines.append("struct UnixSocketSpec {")
    lines.append("  std::string_view path;")
    lines.append("  std::string_view mode;")
    lines.append("  std::string_view service;")
    lines.append("  std::string_view description;")
    lines.append("};")
    lines.append("")
    lines.append("struct EnumValueInfo {")
    lines.append("  std::string_view name;")
    lines.append("  std::int32_t number;")
    lines.append("};")
    lines.append("")
    lines.append("struct EnumInfo {")
    lines.append("  std::string_view name;")
    lines.append("  std::string_view full_name;")
    lines.append("  std::span<const EnumValueInfo> values;")
    lines.append("};")
    lines.append("")

    for index, topic in enumerate(registry.topics):
        values = ", ".join(cpp_string_literal(item) for item in topic.publishers)
        lines.append(
            f"inline constexpr std::string_view kTopic{index}Publishers[] = {{{values}}};"
        )
    if registry.topics:
        lines.append("")
    lines.append("inline constexpr TopicSpec kTopics[] = {")
    for index, topic in enumerate(registry.topics):
        lines.append(
            "  TopicSpec{"
            f"{cpp_string_literal(topic.id)}, {cpp_string_literal(topic.key_expr)}, "
            f"{cpp_string_literal(topic.msg)}, {cpp_string_literal(topic.plane)}, "
            f"{topic.max_hz}U, {cpp_string_literal(topic.reliability)}, "
            f"{cpp_string_literal(topic.congestion)}, {cpp_string_literal(topic.priority)}, "
            f"std::span<const std::string_view>(kTopic{index}Publishers), "
            f"{'true' if topic.offboard_exposed else 'false'}, "
            f"{'true' if topic.retained else 'false'}}},"
        )
    lines.append("};")
    lines.append("")
    lines.append("inline constexpr QueryableSpec kQueryables[] = {")
    for queryable in registry.queryables:
        lines.append(
            "  QueryableSpec{"
            f"{cpp_string_literal(queryable.key_expr)}, {cpp_string_literal(queryable.service)}, "
            f"{cpp_string_literal(queryable.req)}, {cpp_string_literal(queryable.resp)}, "
            f"{cpp_string_literal(queryable.lane)}, {cpp_string_literal(queryable.min_role)}, "
            f"{'true' if queryable.requires_lease else 'false'}, "
            f"{'true' if queryable.requires_all_disabled else 'false'}, "
            f"{'true' if queryable.requires_dev_profile else 'false'}}},"
        )
    lines.append("};")
    lines.append("")
    lines.append("inline constexpr NetworkPortSpec kNetworkPorts[] = {")
    for port in registry.network_ports:
        lines.append(
            "  NetworkPortSpec{"
            f"{cpp_string_literal(port.name)}, {port.port}U, "
            f"{cpp_string_literal(port.proto)}, {cpp_string_literal(port.bind)}, "
            f"{cpp_string_literal(port.service)}, {cpp_string_literal(port.firewall)}, "
            f"{cpp_string_literal(port.tls)}, {cpp_string_literal(port.description)}}},"
        )
    lines.append("};")
    lines.append("")
    lines.append("inline constexpr HostLocalPortSpec kHostLocalPorts[] = {")
    for port in registry.host_local_ports:
        lines.append(
            "  HostLocalPortSpec{"
            f"{cpp_string_literal(port.name)}, {port.port}U, "
            f"{cpp_string_literal(port.proto)}, {cpp_string_literal(port.bind)}, "
            f"{cpp_string_literal(port.service)}, {cpp_string_literal(port.description)}}},"
        )
    lines.append("};")
    lines.append("")
    lines.append("inline constexpr UnixSocketSpec kUnixSockets[] = {")
    for socket in registry.unix_sockets:
        lines.append(
            "  UnixSocketSpec{"
            f"{cpp_string_literal(socket.path)}, {cpp_string_literal(socket.mode)}, "
            f"{cpp_string_literal(socket.service)}, {cpp_string_literal(socket.description)}}},"
        )
    lines.append("};")
    lines.append("")
    forbidden = ", ".join(f"{port}U" for port in registry.forbidden_board_ports)
    lines.append("inline constexpr std::uint32_t kForbiddenBoardPorts[] = {" + forbidden + "};")
    lines.append("")
    lines.append("}  // namespace shidou::v1")
    lines.append("")
    return "\n".join(lines)


def render_enums(contract: contract_model.ContractModel) -> list[str]:
    lines: list[str] = []
    for enum_decl in contract.ordered_enums():
        lines.append(f"enum class {enum_decl.name} : std::int32_t {{")
        for value in enum_decl.values:
            lines.append(f"  {value.name} = {value.number},")
        lines.append("};")
        lines.append("")
    for enum_decl in contract.ordered_enums():
        lines.append(f"inline constexpr EnumValueInfo k{enum_decl.name}Values[] = {{")
        for value in enum_decl.values:
            lines.append(
                f"  EnumValueInfo{{{cpp_string_literal(value.name)}, {value.number}}},"
            )
        lines.append("};")
    if contract.ordered_enums():
        lines.append("")
    lines.append("inline constexpr EnumInfo kEnumValues[] = {")
    for enum_decl in contract.ordered_enums():
        lines.append(
            "  EnumInfo{"
            f"{cpp_string_literal(enum_decl.name)}, {cpp_string_literal(enum_decl.full_name)}, "
            f"std::span<const EnumValueInfo>(k{enum_decl.name}Values)}},"
        )
    lines.append("};")
    lines.append("")
    return lines


def render_messages_header(contract: contract_model.ContractModel) -> str:
    lines: list[str] = []
    lines.append("// Generated from spec/proto/shidou/v1/*.proto. Do not edit by hand.")
    lines.append("#pragma once")
    lines.append("")
    lines.append("#include <cstdint>")
    lines.append("#include <map>")
    lines.append("#include <optional>")
    lines.append("#include <span>")
    lines.append("#include <string>")
    lines.append("#include <string_view>")
    lines.append("#include <vector>")
    lines.append("")
    lines.append('#include "shidou/spec/registry.hpp"')
    lines.append("")
    lines.append("namespace shidou::v1 {")
    lines.append("")
    lines.extend(render_enums(contract))
    enums_by_name = {enum.full_name: enum for enum in contract.ordered_enums()}
    for message in contract.ordered_messages():
        lines.append(f"struct {message.name} {{")
        for field in sorted(message.fields, key=lambda item: item.number):
            cpp_type = field_cpp_type(field)
            if field.is_map or field.kind == "message" or field.repeated or field.optional:
                lines.append(f"  {cpp_type} {field.name};")
            elif field.kind == "enum":
                enum_decl = enums_by_name[field.resolved_type]
                zero_member = _enum_zero_member(enum_decl)
                lines.append(
                    f"  {cpp_type} {field.name} = {short_name(field.resolved_type)}::{zero_member};"
                )
            elif field.resolved_type == "string":
                lines.append(f"  {cpp_type} {field.name};")
            elif field.resolved_type == "bytes":
                lines.append(f"  {cpp_type} {field.name};")
            else:
                default = SCALAR_CPP_DEFAULTS[field.resolved_type]
                lines.append(f"  {cpp_type} {field.name} = {default};")
        lines.append(f"  bool operator==(const {message.name}&) const = default;")
        lines.append("  std::vector<std::uint8_t> encode() const;")
        lines.append(
            f"  static std::optional<{message.name}> decode(std::span<const std::uint8_t> data);"
        )
        lines.append("};")
        lines.append("")
    lines.append("}  // namespace shidou::v1")
    lines.append("")
    return "\n".join(lines)


def _emit_encode_field(
    lines: list[str], field: proto_parser.ProtoField, enums_by_name: dict[str, proto_parser.ProtoEnum]
) -> None:
    name = field.name
    number = field.number
    wire_type = field_wire_type(field)
    lines.append("  // field: " + name)

    if field.is_map:
        lines.append(f"  if (!message.{name}.empty()) {{")
        lines.append(f"    for (const auto& [key, value] : message.{name}) {{")
        lines.append("      Writer entry;")
        lines.append("      entry.write_tag(1, kWireLengthDelimited);")
        lines.append("      entry.write_string(key);")
        lines.append("      entry.write_tag(2, kWireLengthDelimited);")
        lines.append("      entry.write_string(value);")
        lines.append(f"      writer.write_tag({number}, kWireLengthDelimited);")
        lines.append("      writer.write_length_delimited(entry.bytes());")
        lines.append("    }")
        lines.append("  }")
        return

    if field.repeated:
        lines.append(f"  if (!message.{name}.empty()) {{")
        if is_packable(field):
            lines.append("    Writer packed;")
            lines.append(f"    for (const auto& item : message.{name}) {{")
            if field.kind == "enum":
                lines.append(
                    f"      packed.write_int32(static_cast<std::int32_t>(item));"
                )
            else:
                lines.append(f"      packed.write_{field.resolved_type}(item);")
            lines.append("    }")
            lines.append(f"    writer.write_tag({number}, kWireLengthDelimited);")
            lines.append("    writer.write_length_delimited(packed.bytes());")
        else:
            lines.append(f"    for (const auto& item : message.{name}) {{")
            lines.append(f"      writer.write_tag({number}, kWireLengthDelimited);")
            if field.kind == "message":
                lines.append("      const auto nested = item.encode();")
                lines.append("      writer.write_length_delimited(nested);")
            elif field.resolved_type == "string":
                lines.append("      writer.write_string(item);")
            elif field.resolved_type == "bytes":
                lines.append(
                    "      writer.write_length_delimited(std::span<const std::uint8_t>(item));"
                )
            else:
                raise ValueError(f"unsupported repeated field type {field.kind}")
            lines.append("    }")
        lines.append("  }")
        return

    if field.kind == "message":
        lines.append(f"  if (message.{name}.has_value()) {{")
        lines.append(f"    writer.write_tag({number}, kWireLengthDelimited);")
        lines.append(f"    const auto nested = message.{name}->encode();")
        lines.append("    writer.write_length_delimited(nested);")
        lines.append("  }")
        return

    if field.optional:
        lines.append(f"  if (message.{name}.has_value()) {{")
        lines.append(f"    writer.write_tag({number}, {wire_type});")
        if field.kind == "enum":
            lines.append(
                f"    writer.write_int32(static_cast<std::int32_t>(*message.{name}));"
            )
        elif field.resolved_type == "string":
            lines.append(f"    writer.write_string(*message.{name});")
        elif field.resolved_type == "bytes":
            lines.append(
                f"    writer.write_length_delimited(std::span<const std::uint8_t>(*message.{name}));"
            )
        else:
            lines.append(
                f"    writer.write_{field.resolved_type}(*message.{name});"
            )
        lines.append("  }")
        return

    if field.kind == "enum":
        lines.append(f"  if (static_cast<std::int32_t>(message.{name}) != 0) {{")
        lines.append(f"    writer.write_tag({number}, kWireVarint);")
        lines.append(
            f"    writer.write_int32(static_cast<std::int32_t>(message.{name}));"
        )
        lines.append("  }")
        return

    if field.resolved_type == "string":
        lines.append(f"  if (!message.{name}.empty()) {{")
        lines.append(f"    writer.write_tag({number}, kWireLengthDelimited);")
        lines.append(f"    writer.write_string(message.{name});")
        lines.append("  }")
        return

    if field.resolved_type == "bytes":
        lines.append(f"  if (!message.{name}.empty()) {{")
        lines.append(f"    writer.write_tag({number}, kWireLengthDelimited);")
        lines.append(
            f"    writer.write_length_delimited(std::span<const std::uint8_t>(message.{name}));"
        )
        lines.append("  }")
        return

    if field.resolved_type == "bool":
        lines.append(f"  if (message.{name}) {{")
        lines.append(f"    writer.write_tag({number}, kWireVarint);")
        lines.append(f"    writer.write_bool(message.{name});")
        lines.append("  }")
        return

    default = SCALAR_CPP_DEFAULTS[field.resolved_type]
    lines.append(f"  if (message.{name} != {default}) {{")
    lines.append(f"    writer.write_tag({number}, {wire_type});")
    lines.append(f"    writer.write_{field.resolved_type}(message.{name});")
    lines.append("  }")


def _read_scalar_lines(
    reader_name: str, kind: str, target: str, indent: str
) -> list[str]:
    return [
        f"{indent}if (!{reader_name}.read_{kind}({target})) {{",
        f"{indent}  return std::nullopt;",
        f"{indent}}}",
    ]


def _emit_decode_field(
    lines: list[str],
    field: proto_parser.ProtoField,
    enums_by_name: dict[str, proto_parser.ProtoEnum],
) -> None:
    name = field.name
    number = field.number
    wire_type = field_wire_type(field)

    if field.is_map:
        lines.append(f"    case {number}: {{")
        lines.append(f"      if (wire_type != kWireLengthDelimited) {{")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      std::span<const std::uint8_t> entry_bytes;")
        lines.append("      if (!reader.read_bytes(entry_bytes)) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      Reader entry_reader(entry_bytes);")
        lines.append("      std::string entry_key;")
        lines.append("      std::string entry_value;")
        lines.append("      while (!entry_reader.eof()) {")
        lines.append("        std::uint32_t entry_field = 0;")
        lines.append("        std::uint8_t entry_wire = 0;")
        lines.append("        if (!entry_reader.read_tag(entry_field, entry_wire)) {")
        lines.append("          return std::nullopt;")
        lines.append("        }")
        lines.append("        if (entry_field == 1) {")
        lines.append(
            "          if (entry_wire != kWireLengthDelimited || "
            "!entry_reader.read_string(entry_key)) {"
        )
        lines.append("            return std::nullopt;")
        lines.append("          }")
        lines.append("        } else if (entry_field == 2) {")
        lines.append(
            "          if (entry_wire != kWireLengthDelimited || "
            "!entry_reader.read_string(entry_value)) {"
        )
        lines.append("            return std::nullopt;")
        lines.append("          }")
        lines.append("        } else if (!entry_reader.skip(entry_field, entry_wire)) {")
        lines.append("          return std::nullopt;")
        lines.append("        }")
        lines.append("      }")
        lines.append(
            f"      message.{name}[std::move(entry_key)] = std::move(entry_value);"
        )
        lines.append("      break;")
        lines.append("    }")
        return

    if field.repeated:
        lines.append(f"    case {number}: {{")
        if is_packable(field):
            lines.append(
                f"      if (wire_type == kWireLengthDelimited) {{"
            )
            lines.append("        std::span<const std::uint8_t> packed_bytes;")
            lines.append("        if (!reader.read_bytes(packed_bytes)) {")
            lines.append("          return std::nullopt;")
            lines.append("        }")
            lines.append("        Reader packed_reader(packed_bytes);")
            lines.append("        while (!packed_reader.eof()) {")
            if field.kind == "enum":
                enum_name = short_name(field.resolved_type)
                lines.append("          std::int32_t raw = 0;")
                lines.append("          if (!packed_reader.read_int32(raw)) {")
                lines.append("            return std::nullopt;")
                lines.append("          }")
                lines.append(
                    f"          message.{name}.push_back(static_cast<{enum_name}>(raw));"
                )
            else:
                default = SCALAR_CPP_DEFAULTS[field.resolved_type]
                if default:
                    lines.append(f"          {SCALAR_CPP_TYPES[field.resolved_type]} item = {default};")
                else:
                    lines.append(f"          {SCALAR_CPP_TYPES[field.resolved_type]} item;")
                lines.extend(
                    _read_scalar_lines(
                        "packed_reader", field.resolved_type, "item", "          "
                    )
                )
                lines.append(f"          message.{name}.push_back(item);")
            lines.append("        }")
            lines.append(f"      }} else if (wire_type == {wire_type}) {{")
            if field.kind == "enum":
                enum_name = short_name(field.resolved_type)
                lines.append("        std::int32_t raw = 0;")
                lines.append("        if (!reader.read_int32(raw)) {")
                lines.append("          return std::nullopt;")
                lines.append("        }")
                lines.append(
                    f"        message.{name}.push_back(static_cast<{enum_name}>(raw));"
                )
            else:
                default = SCALAR_CPP_DEFAULTS[field.resolved_type]
                if default:
                    lines.append(f"        {SCALAR_CPP_TYPES[field.resolved_type]} item = {default};")
                else:
                    lines.append(f"        {SCALAR_CPP_TYPES[field.resolved_type]} item;")
                lines.extend(
                    _read_scalar_lines("reader", field.resolved_type, "item", "        ")
                )
                lines.append(f"        message.{name}.push_back(item);")
            lines.append("      } else {")
            lines.append("        return std::nullopt;")
            lines.append("      }")
        else:
            lines.append(f"      if (wire_type != kWireLengthDelimited) {{")
            lines.append("        return std::nullopt;")
            lines.append("      }")
            if field.kind == "message":
                message_name = short_name(field.resolved_type)
                lines.append("      std::span<const std::uint8_t> payload;")
                lines.append("      if (!reader.read_bytes(payload)) {")
                lines.append("        return std::nullopt;")
                lines.append("      }")
                lines.append(f"      auto nested = {message_name}::decode(payload);")
                lines.append("      if (!nested.has_value()) {")
                lines.append("        return std::nullopt;")
                lines.append("      }")
                lines.append(f"      message.{name}.push_back(std::move(*nested));")
            elif field.resolved_type == "string":
                lines.append("      std::string value;")
                lines.append("      if (!reader.read_string(value)) {")
                lines.append("        return std::nullopt;")
                lines.append("      }")
                lines.append(f"      message.{name}.push_back(std::move(value));")
            elif field.resolved_type == "bytes":
                lines.append("      std::span<const std::uint8_t> payload;")
                lines.append("      if (!reader.read_bytes(payload)) {")
                lines.append("        return std::nullopt;")
                lines.append("      }")
                lines.append(
                    f"      message.{name}.emplace_back(payload.begin(), payload.end());"
                )
            else:
                raise ValueError(f"unsupported repeated field type {field.kind}")
        lines.append("      break;")
        lines.append("    }")
        return

    lines.append(f"    case {number}: {{")
    if field.kind == "message":
        message_name = short_name(field.resolved_type)
        lines.append(f"      if (wire_type != kWireLengthDelimited) {{")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      std::span<const std::uint8_t> payload;")
        lines.append("      if (!reader.read_bytes(payload)) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append(f"      auto nested = {message_name}::decode(payload);")
        lines.append("      if (!nested.has_value()) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append(f"      message.{name} = std::move(*nested);")
    elif field.kind == "enum":
        enum_name = short_name(field.resolved_type)
        lines.append("      if (wire_type != kWireVarint) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      std::int32_t raw = 0;")
        lines.append("      if (!reader.read_int32(raw)) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        if field.optional:
            lines.append(f"      message.{name} = static_cast<{enum_name}>(raw);")
        else:
            lines.append(f"      message.{name} = static_cast<{enum_name}>(raw);")
    elif field.resolved_type == "string":
        lines.append("      if (wire_type != kWireLengthDelimited) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      std::string value;")
        lines.append("      if (!reader.read_string(value)) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        if field.optional:
            lines.append(f"      message.{name} = std::move(value);")
        else:
            lines.append(f"      message.{name} = std::move(value);")
    elif field.resolved_type == "bytes":
        lines.append("      if (wire_type != kWireLengthDelimited) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        lines.append("      std::span<const std::uint8_t> payload;")
        lines.append("      if (!reader.read_bytes(payload)) {")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        if field.optional:
            lines.append(
                f"      message.{name} = std::vector<std::uint8_t>(payload.begin(), payload.end());"
            )
        else:
            lines.append(f"      message.{name}.assign(payload.begin(), payload.end());")
    else:
        lines.append(f"      if (wire_type != {wire_type}) {{")
        lines.append("        return std::nullopt;")
        lines.append("      }")
        if field.optional:
            default = SCALAR_CPP_DEFAULTS[field.resolved_type]
            lines.append(
                f"      {SCALAR_CPP_TYPES[field.resolved_type]} value = {default};"
            )
            lines.extend(
                _read_scalar_lines("reader", field.resolved_type, "value", "      ")
            )
            lines.append(f"      message.{name} = value;")
        else:
            lines.extend(
                _read_scalar_lines("reader", field.resolved_type, f"message.{name}", "      ")
            )
    lines.append("      break;")
    lines.append("    }")


def render_messages_source(contract: contract_model.ContractModel) -> str:
    enums_by_name = {enum.full_name: enum for enum in contract.ordered_enums()}
    lines: list[str] = []
    lines.append("// Generated from spec/proto/shidou/v1/*.proto. Do not edit by hand.")
    lines.append('#include "shidou/spec/messages.hpp"')
    lines.append("")
    lines.append('#include "shidou/spec/wire.hpp"')
    lines.append("")
    lines.append("#include <utility>")
    lines.append("")
    lines.append("namespace shidou::v1 {")
    lines.append("")
    for message in contract.ordered_messages():
        sorted_fields = sorted(message.fields, key=lambda item: item.number)
        lines.append(f"std::vector<std::uint8_t> {message.name}::encode() const {{")
        lines.append("  [[maybe_unused]] const auto& message = *this;")
        lines.append("  Writer writer;")
        for field in sorted_fields:
            _emit_encode_field(lines, field, enums_by_name)
        lines.append("  return writer.take();")
        lines.append("}")
        lines.append("")
        lines.append(
            f"std::optional<{message.name}> {message.name}::decode("
            "std::span<const std::uint8_t> data) {"
        )
        lines.append(f"  {message.name} message;")
        lines.append("  Reader reader(data);")
        lines.append("  while (!reader.eof()) {")
        lines.append("    std::uint32_t field_number = 0;")
        lines.append("    std::uint8_t wire_type = 0;")
        lines.append("    if (!reader.read_tag(field_number, wire_type)) {")
        lines.append("      return std::nullopt;")
        lines.append("    }")
        lines.append("    switch (field_number) {")
        for field in sorted_fields:
            _emit_decode_field(lines, field, enums_by_name)
        lines.append("      default:")
        lines.append("        if (!reader.skip(field_number, wire_type)) {")
        lines.append("          return std::nullopt;")
        lines.append("        }")
        lines.append("        break;")
        lines.append("    }")
        lines.append("  }")
        lines.append("  return message;")
        lines.append("}")
        lines.append("")
    lines.append("}  // namespace shidou::v1")
    lines.append("")
    return "\n".join(lines)


def render_umbrella_header() -> str:
    return """// Umbrella header for the generated shidou_spec C++ contract package.
#pragma once

#include "shidou/spec/fault_codes.hpp"
#include "shidou/spec/messages.hpp"
#include "shidou/spec/registry.hpp"
#include "shidou/spec/schema_hash.hpp"
#include "shidou/spec/wire.hpp"
"""


def render_cpp_package(contract: contract_model.ContractModel) -> dict[str, str]:
    return {
        "cpp/include/shidou/spec/shidou_spec.hpp": render_umbrella_header(),
        "cpp/include/shidou/spec/schema_hash.hpp": render_schema_hash_header(contract),
        "cpp/include/shidou/spec/wire.hpp": render_wire_header(),
        "cpp/include/shidou/spec/messages.hpp": render_messages_header(contract),
        "cpp/include/shidou/spec/registry.hpp": render_registry_header(contract),
        "cpp/include/shidou/spec/fault_codes.hpp": gen_fault_codes.render_cpp_header(
            contract.fault_registry
        ),
        "cpp/src/wire.cpp": render_wire_source(),
        "cpp/src/messages.cpp": render_messages_source(contract),
        "cpp/src/fault_codes.cpp": gen_fault_codes.render_cpp_source(),
    }
