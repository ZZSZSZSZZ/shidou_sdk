#!/usr/bin/env python3
"""Generates the Rust shidou-spec contract crate sources from the contract model.

The generated code has no external dependencies and is included at build time
from OUT_DIR by spec/rust/src/lib.rs.
"""

from __future__ import annotations

import contract_model
import gen_fault_codes
import proto_parser

SCALAR_RUST_TYPES = {
    "double": "f64",
    "float": "f32",
    "int32": "i32",
    "int64": "i64",
    "uint32": "u32",
    "uint64": "u64",
    "sint32": "i32",
    "sint64": "i64",
    "fixed32": "u32",
    "sfixed32": "i32",
    "fixed64": "u64",
    "sfixed64": "i64",
    "bool": "bool",
    "string": "String",
    "bytes": "Vec<u8>",
}

SCALAR_RUST_DEFAULTS = {
    "double": "0.0",
    "float": "0.0",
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

WIRE_CONSTANTS = {
    0: "crate::wire::WIRE_VARINT",
    1: "crate::wire::WIRE_FIXED64",
    2: "crate::wire::WIRE_LENGTH_DELIMITED",
    5: "crate::wire::WIRE_FIXED32",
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


def rust_string_literal(value: str) -> str:
    parts = ['"']
    for ch in value:
        code = ord(ch)
        if ch == "\\":
            parts.append("\\\\")
        elif ch == '"':
            parts.append('\\"')
        elif ch == "\n":
            parts.append("\\n")
        elif ch == "\r":
            parts.append("\\r")
        elif ch == "\t":
            parts.append("\\t")
        elif code < 0x20:
            parts.append(f"\\u{{{code:x}}}")
        else:
            parts.append(ch)
    parts.append('"')
    return "".join(parts)


def field_wire_type(field: proto_parser.ProtoField) -> int:
    if field.kind == "enum":
        return 0
    if field.kind in ("message", "map"):
        return 2
    if field.kind == "scalar":
        if field.resolved_type in ("double", "fixed64", "sfixed64"):
            return 1
        if field.resolved_type in ("float", "fixed32", "sfixed32"):
            return 5
        if field.resolved_type in ("string", "bytes"):
            return 2
        return 0
    raise ValueError(f"unsupported field kind {field.kind!r}")


def field_rust_type(field: proto_parser.ProtoField) -> str:
    if field.is_map:
        if field.map_key != "string" or field.map_value != "string":
            raise ValueError(
                f"{field.file}:{field.line}: only map<string, string> is supported"
            )
        return "std::collections::BTreeMap<String, String>"
    if field.kind == "message":
        base = short_name(field.resolved_type)
    elif field.kind == "enum":
        base = short_name(field.resolved_type)
    elif field.kind == "scalar":
        base = SCALAR_RUST_TYPES[field.resolved_type]
    else:
        raise ValueError(f"unsupported field kind {field.kind!r}")
    if field.repeated:
        return f"Vec<{base}>"
    if field.kind == "message" or field.optional:
        return f"Option<{base}>"
    return base


def is_packable(field: proto_parser.ProtoField) -> bool:
    if field.kind == "enum":
        return True
    return field.kind == "scalar" and field.resolved_type in PACKABLE_SCALARS


def render_wire() -> str:
    return """// Generated protobuf wire runtime for shidou_spec. Do not edit by hand.

use std::fmt;

pub const WIRE_VARINT: u8 = 0;
pub const WIRE_FIXED64: u8 = 1;
pub const WIRE_LENGTH_DELIMITED: u8 = 2;
pub const WIRE_START_GROUP: u8 = 3;
pub const WIRE_END_GROUP: u8 = 4;
pub const WIRE_FIXED32: u8 = 5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DecodeError(pub &'static str);

impl fmt::Display for DecodeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.0)
    }
}

impl std::error::Error for DecodeError {}

#[derive(Debug, Default, Clone)]
pub struct Writer {
    buffer: Vec<u8>,
}

impl Writer {
    pub fn new() -> Self {
        Self { buffer: Vec::new() }
    }

    pub fn into_vec(self) -> Vec<u8> {
        self.buffer
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buffer
    }

    pub fn write_varint(&mut self, mut value: u64) {
        while value >= 0x80 {
            self.buffer.push(((value & 0x7f) as u8) | 0x80);
            value >>= 7;
        }
        self.buffer.push(value as u8);
    }

    pub fn write_tag(&mut self, field_number: u32, wire_type: u8) {
        self.write_varint(((field_number as u64) << 3) | wire_type as u64);
    }

    pub fn write_length_delimited(&mut self, payload: &[u8]) {
        self.write_varint(payload.len() as u64);
        self.buffer.extend_from_slice(payload);
    }

    pub fn write_bytes(&mut self, payload: &[u8]) {
        self.write_length_delimited(payload);
    }

    pub fn write_string(&mut self, value: &str) {
        self.write_length_delimited(value.as_bytes());
    }

    pub fn write_int32(&mut self, value: i32) {
        self.write_varint(value as i64 as u64);
    }

    pub fn write_int64(&mut self, value: i64) {
        self.write_varint(value as u64);
    }

    pub fn write_uint32(&mut self, value: u32) {
        self.write_varint(value as u64);
    }

    pub fn write_uint64(&mut self, value: u64) {
        self.write_varint(value);
    }

    pub fn write_sint32(&mut self, value: i32) {
        let raw = value as u32;
        let zigzag = (raw << 1) ^ ((value >> 31) as u32);
        self.write_varint(zigzag as u64);
    }

    pub fn write_sint64(&mut self, value: i64) {
        let raw = value as u64;
        let zigzag = (raw << 1) ^ ((value >> 63) as u64);
        self.write_varint(zigzag);
    }

    pub fn write_bool(&mut self, value: bool) {
        self.write_varint(if value { 1 } else { 0 });
    }

    pub fn write_fixed32(&mut self, value: u32) {
        self.buffer.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_sfixed32(&mut self, value: i32) {
        self.write_fixed32(value as u32);
    }

    pub fn write_fixed64(&mut self, value: u64) {
        self.buffer.extend_from_slice(&value.to_le_bytes());
    }

    pub fn write_sfixed64(&mut self, value: i64) {
        self.write_fixed64(value as u64);
    }

    pub fn write_float(&mut self, value: f32) {
        self.write_fixed32(value.to_bits());
    }

    pub fn write_double(&mut self, value: f64) {
        self.write_fixed64(value.to_bits());
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn eof(&self) -> bool {
        self.pos >= self.data.len()
    }

    pub fn position(&self) -> usize {
        self.pos
    }

    pub fn read_varint(&mut self) -> Result<u64, DecodeError> {
        let mut result: u64 = 0;
        let mut shift: u32 = 0;
        loop {
            if self.pos >= self.data.len() {
                return Err(DecodeError("truncated varint"));
            }
            let byte = self.data[self.pos];
            self.pos += 1;
            if shift == 63 && byte > 1 {
                return Err(DecodeError("varint overflow"));
            }
            result |= ((byte & 0x7f) as u64) << shift;
            if byte & 0x80 == 0 {
                return Ok(result);
            }
            shift += 7;
            if shift >= 70 {
                return Err(DecodeError("varint too long"));
            }
        }
    }

    pub fn read_tag(&mut self) -> Result<(u32, u8), DecodeError> {
        let key = self.read_varint()?;
        let number = key >> 3;
        let wire_type = (key & 7) as u8;
        if number == 0 || number > 536_870_911 || wire_type > 5 {
            return Err(DecodeError("invalid field tag"));
        }
        Ok((number as u32, wire_type))
    }

    pub fn read_fixed32(&mut self) -> Result<u32, DecodeError> {
        if self.data.len() - self.pos < 4 {
            return Err(DecodeError("truncated fixed32"));
        }
        let bytes = [
            self.data[self.pos],
            self.data[self.pos + 1],
            self.data[self.pos + 2],
            self.data[self.pos + 3],
        ];
        self.pos += 4;
        Ok(u32::from_le_bytes(bytes))
    }

    pub fn read_fixed64(&mut self) -> Result<u64, DecodeError> {
        if self.data.len() - self.pos < 8 {
            return Err(DecodeError("truncated fixed64"));
        }
        let mut bytes = [0u8; 8];
        bytes.copy_from_slice(&self.data[self.pos..self.pos + 8]);
        self.pos += 8;
        Ok(u64::from_le_bytes(bytes))
    }

    pub fn read_bytes(&mut self) -> Result<&'a [u8], DecodeError> {
        let length = self.read_varint()?;
        let remaining = self.data.len() - self.pos;
        if length > remaining as u64 {
            return Err(DecodeError("length-delimited field exceeds input"));
        }
        let count = length as usize;
        let start = self.pos;
        self.pos += count;
        Ok(&self.data[start..start + count])
    }

    pub fn read_string(&mut self) -> Result<String, DecodeError> {
        let raw = self.read_bytes()?;
        let text =
            std::str::from_utf8(raw).map_err(|_| DecodeError("invalid utf-8 in string field"))?;
        Ok(text.to_owned())
    }

    pub fn read_int32(&mut self) -> Result<i32, DecodeError> {
        Ok(self.read_varint()? as u32 as i32)
    }

    pub fn read_int64(&mut self) -> Result<i64, DecodeError> {
        Ok(self.read_varint()? as i64)
    }

    pub fn read_uint32(&mut self) -> Result<u32, DecodeError> {
        Ok(self.read_varint()? as u32)
    }

    pub fn read_uint64(&mut self) -> Result<u64, DecodeError> {
        self.read_varint()
    }

    pub fn read_sint32(&mut self) -> Result<i32, DecodeError> {
        let raw = self.read_varint()? as u32;
        Ok(((raw >> 1) ^ (0u32.wrapping_sub(raw & 1))) as i32)
    }

    pub fn read_sint64(&mut self) -> Result<i64, DecodeError> {
        let raw = self.read_varint()?;
        Ok(((raw >> 1) ^ (0u64.wrapping_sub(raw & 1))) as i64)
    }

    pub fn read_bool(&mut self) -> Result<bool, DecodeError> {
        Ok(self.read_varint()? != 0)
    }

    pub fn read_sfixed32(&mut self) -> Result<i32, DecodeError> {
        Ok(self.read_fixed32()? as i32)
    }

    pub fn read_sfixed64(&mut self) -> Result<i64, DecodeError> {
        Ok(self.read_fixed64()? as i64)
    }

    pub fn read_float(&mut self) -> Result<f32, DecodeError> {
        Ok(f32::from_bits(self.read_fixed32()?))
    }

    pub fn read_double(&mut self) -> Result<f64, DecodeError> {
        Ok(f64::from_bits(self.read_fixed64()?))
    }

    pub fn skip(&mut self, field_number: u32, wire_type: u8) -> Result<(), DecodeError> {
        self.skip_impl(field_number, wire_type, 0)
    }

    fn skip_impl(
        &mut self,
        field_number: u32,
        wire_type: u8,
        depth: u32,
    ) -> Result<(), DecodeError> {
        if depth > 100 {
            return Err(DecodeError("group nesting too deep"));
        }
        match wire_type {
            WIRE_VARINT => {
                self.read_varint()?;
                Ok(())
            }
            WIRE_FIXED64 => {
                self.read_fixed64()?;
                Ok(())
            }
            WIRE_LENGTH_DELIMITED => {
                self.read_bytes()?;
                Ok(())
            }
            WIRE_FIXED32 => {
                self.read_fixed32()?;
                Ok(())
            }
            WIRE_START_GROUP => loop {
                let (nested_field, nested_wire) = self.read_tag()?;
                if nested_wire == WIRE_END_GROUP {
                    if nested_field != field_number {
                        return Err(DecodeError("mismatched end-group tag"));
                    }
                    return Ok(());
                }
                self.skip_impl(nested_field, nested_wire, depth + 1)?;
            },
            _ => Err(DecodeError("unsupported wire type")),
        }
    }
}
"""


def render_schema_hash(contract: contract_model.ContractModel) -> str:
    return "\n".join(
        [
            "// Generated from spec/VERSION and contract digests. Do not edit by hand.",
            "",
            f"pub const SPEC_SEMVER: &str = {rust_string_literal(contract.version)};",
            f"pub const PROTOCOL_MAJOR: u32 = {contract.protocol_major};",
            f"pub const SCHEMA_HASH: &str = {rust_string_literal(contract.schema_hash)};",
            f"pub const SCHEMA_HASH64: u64 = {contract.schema_hash64};",
            f"pub const SCHEMA_HASH64_HEX: &str = {rust_string_literal(contract.schema_hash64_hex)};",
            "",
        ]
    )


def render_registry(contract: contract_model.ContractModel) -> str:
    registry = contract.registry
    lines: list[str] = []
    lines.append("// Generated from spec/registry/topics.yaml and ports.yaml. Do not edit by hand.")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct TopicSpec {")
    for name, ctype in (
        ("id", "&'static str"),
        ("key_expr", "&'static str"),
        ("msg", "&'static str"),
        ("plane", "&'static str"),
        ("max_hz", "u32"),
        ("reliability", "&'static str"),
        ("congestion", "&'static str"),
        ("priority", "&'static str"),
        ("publishers", "&'static [&'static str]"),
        ("offboard_exposed", "bool"),
        ("retained", "bool"),
    ):
        lines.append(f"    pub {name}: {ctype},")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct QueryableSpec {")
    for name, ctype in (
        ("key_expr", "&'static str"),
        ("service", "&'static str"),
        ("req", "&'static str"),
        ("resp", "&'static str"),
        ("lane", "&'static str"),
        ("min_role", "&'static str"),
        ("requires_lease", "bool"),
        ("requires_all_disabled", "bool"),
        ("requires_dev_profile", "bool"),
    ):
        lines.append(f"    pub {name}: {ctype},")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct NetworkPortSpec {")
    for name, ctype in (
        ("name", "&'static str"),
        ("port", "u32"),
        ("proto", "&'static str"),
        ("bind", "&'static str"),
        ("service", "&'static str"),
        ("firewall", "&'static str"),
        ("tls", "&'static str"),
        ("description", "&'static str"),
    ):
        lines.append(f"    pub {name}: {ctype},")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct HostLocalPortSpec {")
    for name, ctype in (
        ("name", "&'static str"),
        ("port", "u32"),
        ("proto", "&'static str"),
        ("bind", "&'static str"),
        ("service", "&'static str"),
        ("description", "&'static str"),
    ):
        lines.append(f"    pub {name}: {ctype},")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct UnixSocketSpec {")
    for name, ctype in (
        ("path", "&'static str"),
        ("mode", "&'static str"),
        ("service", "&'static str"),
        ("description", "&'static str"),
    ):
        lines.append(f"    pub {name}: {ctype},")
    lines.append("}")
    lines.append("")

    lines.append("pub const TOPICS: &[TopicSpec] = &[")
    for topic in registry.topics:
        publishers = ", ".join(rust_string_literal(item) for item in topic.publishers)
        lines.append("    TopicSpec {")
        lines.append(f"        id: {rust_string_literal(topic.id)},")
        lines.append(f"        key_expr: {rust_string_literal(topic.key_expr)},")
        lines.append(f"        msg: {rust_string_literal(topic.msg)},")
        lines.append(f"        plane: {rust_string_literal(topic.plane)},")
        lines.append(f"        max_hz: {topic.max_hz},")
        lines.append(f"        reliability: {rust_string_literal(topic.reliability)},")
        lines.append(f"        congestion: {rust_string_literal(topic.congestion)},")
        lines.append(f"        priority: {rust_string_literal(topic.priority)},")
        lines.append(f"        publishers: &[{publishers}],")
        lines.append(
            f"        offboard_exposed: {'true' if topic.offboard_exposed else 'false'},"
        )
        lines.append(f"        retained: {'true' if topic.retained else 'false'},")
        lines.append("    },")
    lines.append("];")
    lines.append("")

    lines.append("pub const QUERYABLES: &[QueryableSpec] = &[")
    for queryable in registry.queryables:
        lines.append("    QueryableSpec {")
        lines.append(f"        key_expr: {rust_string_literal(queryable.key_expr)},")
        lines.append(f"        service: {rust_string_literal(queryable.service)},")
        lines.append(f"        req: {rust_string_literal(queryable.req)},")
        lines.append(f"        resp: {rust_string_literal(queryable.resp)},")
        lines.append(f"        lane: {rust_string_literal(queryable.lane)},")
        lines.append(f"        min_role: {rust_string_literal(queryable.min_role)},")
        lines.append(
            f"        requires_lease: {'true' if queryable.requires_lease else 'false'},"
        )
        lines.append(
            "        requires_all_disabled: "
            f"{'true' if queryable.requires_all_disabled else 'false'},"
        )
        lines.append(
            "        requires_dev_profile: "
            f"{'true' if queryable.requires_dev_profile else 'false'},"
        )
        lines.append("    },")
    lines.append("];")
    lines.append("")

    lines.append("pub const NETWORK_PORTS: &[NetworkPortSpec] = &[")
    for port in registry.network_ports:
        lines.append("    NetworkPortSpec {")
        lines.append(f"        name: {rust_string_literal(port.name)},")
        lines.append(f"        port: {port.port},")
        lines.append(f"        proto: {rust_string_literal(port.proto)},")
        lines.append(f"        bind: {rust_string_literal(port.bind)},")
        lines.append(f"        service: {rust_string_literal(port.service)},")
        lines.append(f"        firewall: {rust_string_literal(port.firewall)},")
        lines.append(f"        tls: {rust_string_literal(port.tls)},")
        lines.append(f"        description: {rust_string_literal(port.description)},")
        lines.append("    },")
    lines.append("];")
    lines.append("")

    lines.append("pub const HOST_LOCAL_PORTS: &[HostLocalPortSpec] = &[")
    for port in registry.host_local_ports:
        lines.append("    HostLocalPortSpec {")
        lines.append(f"        name: {rust_string_literal(port.name)},")
        lines.append(f"        port: {port.port},")
        lines.append(f"        proto: {rust_string_literal(port.proto)},")
        lines.append(f"        bind: {rust_string_literal(port.bind)},")
        lines.append(f"        service: {rust_string_literal(port.service)},")
        lines.append(f"        description: {rust_string_literal(port.description)},")
        lines.append("    },")
    lines.append("];")
    lines.append("")

    lines.append("pub const UNIX_SOCKETS: &[UnixSocketSpec] = &[")
    for socket in registry.unix_sockets:
        lines.append("    UnixSocketSpec {")
        lines.append(f"        path: {rust_string_literal(socket.path)},")
        lines.append(f"        mode: {rust_string_literal(socket.mode)},")
        lines.append(f"        service: {rust_string_literal(socket.service)},")
        lines.append(f"        description: {rust_string_literal(socket.description)},")
        lines.append("    },")
    lines.append("];")
    lines.append("")
    forbidden = ", ".join(str(port) for port in registry.forbidden_board_ports)
    lines.append(f"pub const FORBIDDEN_BOARD_PORTS: &[u32] = &[{forbidden}];")
    lines.append("")
    return "\n".join(lines)


def render_messages(contract: contract_model.ContractModel) -> str:
    enums = contract.ordered_enums()
    enums_by_name = {enum.full_name: enum for enum in enums}
    lines: list[str] = []
    lines.append("// Generated from spec/proto/shidou/v1/*.proto. Do not edit by hand.")
    lines.append("")
    lines.append("use crate::wire::{DecodeError, Reader, Writer};")
    lines.append("")

    for enum_decl in enums:
        lines.append(
            "#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]"
        )
        lines.append(f"pub struct {enum_decl.name}(pub i32);")
        lines.append("")
        lines.append(f"impl {enum_decl.name} {{")
        for value in enum_decl.values:
            lines.append(
                f"    pub const {value.name}: Self = Self({value.number});"
            )
        lines.append("")
        lines.append("    pub const fn value(self) -> i32 {")
        lines.append("        self.0")
        lines.append("    }")
        lines.append("")
        lines.append("    pub const fn from_i32(value: i32) -> Self {")
        lines.append("        Self(value)")
        lines.append("    }")
        lines.append("}")
        lines.append("")
        lines.append(f"impl From<i32> for {enum_decl.name} {{")
        lines.append("    fn from(value: i32) -> Self {")
        lines.append("        Self(value)")
        lines.append("    }")
        lines.append("}")
        lines.append("")
        lines.append(f"impl From<{enum_decl.name}> for i32 {{")
        lines.append(f"    fn from(value: {enum_decl.name}) -> Self {{")
        lines.append("        value.0")
        lines.append("    }")
        lines.append("}")
        lines.append("")

    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct EnumValueInfo {")
    lines.append("    pub name: &'static str,")
    lines.append("    pub number: i32,")
    lines.append("}")
    lines.append("")
    lines.append("#[derive(Debug, Clone, Copy, PartialEq, Eq)]")
    lines.append("pub struct EnumInfo {")
    lines.append("    pub name: &'static str,")
    lines.append("    pub full_name: &'static str,")
    lines.append("    pub values: &'static [EnumValueInfo],")
    lines.append("}")
    lines.append("")
    lines.append("pub const ENUM_VALUES: &[EnumInfo] = &[")
    for enum_decl in enums:
        lines.append("    EnumInfo {")
        lines.append(f"        name: {rust_string_literal(enum_decl.name)},")
        lines.append(f"        full_name: {rust_string_literal(enum_decl.full_name)},")
        lines.append("        values: &[")
        for value in enum_decl.values:
            lines.append(
                "            EnumValueInfo { name: "
                f"{rust_string_literal(value.name)}, number: {value.number} }},"
            )
        lines.append("        ],")
        lines.append("    },")
    lines.append("];")
    lines.append("")

    for message in contract.ordered_messages():
        lines.append("#[derive(Clone, Debug, Default, PartialEq)]")
        lines.append(f"pub struct {message.name} {{")
        for field in sorted(message.fields, key=lambda item: item.number):
            lines.append(f"    pub {field.name}: {field_rust_type(field)},")
        lines.append("}")
        lines.append("")
        lines.append(f"impl {message.name} {{")
        if not message.fields:
            lines.append("    #[allow(unused_mut)]")
        lines.append("    pub fn encode(&self) -> Vec<u8> {")
        lines.append("        let mut writer = Writer::new();")
        for field in sorted(message.fields, key=lambda item: item.number):
            _emit_encode(lines, field, enums_by_name)
        lines.append("        writer.into_vec()")
        lines.append("    }")
        lines.append("")
        if not message.fields:
            lines.append("    #[allow(unused_mut)]")
        lines.append("    pub fn decode(data: &[u8]) -> Result<Self, DecodeError> {")
        lines.append("        let mut reader = Reader::new(data);")
        lines.append("        let mut message = Self::default();")
        lines.append("        while !reader.eof() {")
        lines.append("            let (field_number, wire_type) = reader.read_tag()?;")
        lines.append("            match field_number {")
        for field in sorted(message.fields, key=lambda item: item.number):
            _emit_decode(lines, field, enums_by_name)
        lines.append("                _ => reader.skip(field_number, wire_type)?,")
        lines.append("            }")
        lines.append("        }")
        lines.append("        Ok(message)")
        lines.append("    }")
        lines.append("}")
        lines.append("")

    return "\n".join(lines)


def _emit_encode(
    lines: list[str],
    field: proto_parser.ProtoField,
    enums_by_name: dict[str, proto_parser.ProtoEnum],
) -> None:
    name = field.name
    number = field.number
    wire = WIRE_CONSTANTS[field_wire_type(field)]
    pad = "        "
    lines.append(f"{pad}// field: {name}")

    if field.is_map:
        lines.append(f"{pad}if !self.{name}.is_empty() {{")
        lines.append(f"{pad}    for (key, value) in &self.{name} {{")
        lines.append(f"{pad}        let mut entry = Writer::new();")
        lines.append(f"{pad}        entry.write_tag(1, crate::wire::WIRE_LENGTH_DELIMITED);")
        lines.append(f"{pad}        entry.write_string(key);")
        lines.append(f"{pad}        entry.write_tag(2, crate::wire::WIRE_LENGTH_DELIMITED);")
        lines.append(f"{pad}        entry.write_string(value);")
        lines.append(f"{pad}        writer.write_tag({number}, {wire});")
        lines.append(f"{pad}        writer.write_length_delimited(entry.bytes());")
        lines.append(f"{pad}    }}")
        lines.append(f"{pad}}}")
        return

    if field.repeated:
        lines.append(f"{pad}if !self.{name}.is_empty() {{")
        if is_packable(field):
            lines.append(f"{pad}    let mut packed = Writer::new();")
            lines.append(f"{pad}    for item in &self.{name} {{")
            if field.kind == "enum":
                lines.append(f"{pad}        packed.write_int32(item.0);")
            else:
                lines.append(f"{pad}        packed.write_{field.resolved_type}(*item);")
            lines.append(f"{pad}    }}")
            lines.append(
                f"{pad}    writer.write_tag({number}, crate::wire::WIRE_LENGTH_DELIMITED);"
            )
            lines.append(f"{pad}    writer.write_length_delimited(packed.bytes());")
        else:
            lines.append(f"{pad}    for item in &self.{name} {{")
            lines.append(f"{pad}        writer.write_tag({number}, {wire});")
            if field.kind == "message":
                lines.append(f"{pad}        let nested = item.encode();")
                lines.append(f"{pad}        writer.write_length_delimited(&nested);")
            elif field.resolved_type == "string":
                lines.append(f"{pad}        writer.write_string(item.as_str());")
            elif field.resolved_type == "bytes":
                lines.append(f"{pad}        writer.write_length_delimited(item.as_slice());")
            else:
                raise ValueError(f"unsupported repeated field type {field.kind}")
            lines.append(f"{pad}    }}")
        lines.append(f"{pad}}}")
        return

    if field.kind == "message":
        lines.append(f"{pad}if let Some(value) = &self.{name} {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        lines.append(f"{pad}    let nested = value.encode();")
        lines.append(f"{pad}    writer.write_length_delimited(&nested);")
        lines.append(f"{pad}}}")
        return

    if field.optional:
        lines.append(f"{pad}if let Some(value) = &self.{name} {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        if field.kind == "enum":
            lines.append(f"{pad}    writer.write_int32(value.0);")
        elif field.resolved_type == "string":
            lines.append(f"{pad}    writer.write_string(value.as_str());")
        elif field.resolved_type == "bytes":
            lines.append(f"{pad}    writer.write_length_delimited(value.as_slice());")
        else:
            lines.append(f"{pad}    writer.write_{field.resolved_type}(*value);")
        lines.append(f"{pad}}}")
        return

    if field.kind == "enum":
        lines.append(f"{pad}if self.{name}.0 != 0 {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        lines.append(f"{pad}    writer.write_int32(self.{name}.0);")
        lines.append(f"{pad}}}")
        return

    if field.resolved_type == "string":
        lines.append(f"{pad}if !self.{name}.is_empty() {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        lines.append(f"{pad}    writer.write_string(&self.{name});")
        lines.append(f"{pad}}}")
        return

    if field.resolved_type == "bytes":
        lines.append(f"{pad}if !self.{name}.is_empty() {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        lines.append(f"{pad}    writer.write_length_delimited(self.{name}.as_slice());")
        lines.append(f"{pad}}}")
        return

    if field.resolved_type == "bool":
        lines.append(f"{pad}if self.{name} {{")
        lines.append(f"{pad}    writer.write_tag({number}, {wire});")
        lines.append(f"{pad}    writer.write_bool(self.{name});")
        lines.append(f"{pad}}}")
        return

    default = SCALAR_RUST_DEFAULTS[field.resolved_type]
    lines.append(f"{pad}if self.{name} != {default} {{")
    lines.append(f"{pad}    writer.write_tag({number}, {wire});")
    lines.append(f"{pad}    writer.write_{field.resolved_type}(self.{name});")
    lines.append(f"{pad}}}")


def _emit_decode(
    lines: list[str],
    field: proto_parser.ProtoField,
    enums_by_name: dict[str, proto_parser.ProtoEnum],
) -> None:
    name = field.name
    number = field.number
    wire = WIRE_CONSTANTS[field_wire_type(field)]
    pad = "                "
    body = "                    "
    lines.append(f"{pad}{number} => {{")

    if field.is_map:
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        lines.append(f"{body}let entry_payload = reader.read_bytes()?;")
        lines.append(f"{body}let mut entry_reader = Reader::new(entry_payload);")
        lines.append(f"{body}let mut entry_key = String::new();")
        lines.append(f"{body}let mut entry_value = String::new();")
        lines.append(f"{body}while !entry_reader.eof() {{")
        lines.append(f"{body}    let (entry_field, entry_wire) = entry_reader.read_tag()?;")
        lines.append(f"{body}    if entry_field == 1 {{")
        lines.append(
            f"{body}        if entry_wire != crate::wire::WIRE_LENGTH_DELIMITED {{"
        )
        lines.append(
            f"{body}            return Err(DecodeError(\"unexpected wire type\"));"
        )
        lines.append(f"{body}        }}")
        lines.append(f"{body}        entry_key = entry_reader.read_string()?;")
        lines.append(f"{body}    }} else if entry_field == 2 {{")
        lines.append(
            f"{body}        if entry_wire != crate::wire::WIRE_LENGTH_DELIMITED {{"
        )
        lines.append(
            f"{body}            return Err(DecodeError(\"unexpected wire type\"));"
        )
        lines.append(f"{body}        }}")
        lines.append(f"{body}        entry_value = entry_reader.read_string()?;")
        lines.append(f"{body}    }} else {{")
        lines.append(f"{body}        entry_reader.skip(entry_field, entry_wire)?;")
        lines.append(f"{body}    }}")
        lines.append(f"{body}}}")
        lines.append(f"{body}message.{name}.insert(entry_key, entry_value);")
        lines.append(f"{pad}}}")
        return

    if field.repeated:
        if is_packable(field):
            lines.append(
                f"{body}if wire_type == crate::wire::WIRE_LENGTH_DELIMITED {{"
            )
            lines.append(f"{body}    let packed = reader.read_bytes()?;")
            lines.append(f"{body}    let mut packed_reader = Reader::new(packed);")
            lines.append(f"{body}    while !packed_reader.eof() {{")
            if field.kind == "enum":
                enum_name = short_name(field.resolved_type)
                lines.append(
                    f"{body}        message.{name}.push({enum_name}(packed_reader.read_int32()?));"
                )
            else:
                lines.append(
                    f"{body}        message.{name}.push(packed_reader.read_{field.resolved_type}()?);"
                )
            lines.append(f"{body}    }}")
            lines.append(f"{body}}} else if wire_type == {wire} {{")
            if field.kind == "enum":
                enum_name = short_name(field.resolved_type)
                lines.append(
                    f"{body}    message.{name}.push({enum_name}(reader.read_int32()?));"
                )
            else:
                lines.append(
                    f"{body}    message.{name}.push(reader.read_{field.resolved_type}()?);"
                )
            lines.append(f"{body}}} else {{")
            lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
            lines.append(f"{body}}}")
        else:
            lines.append(f"{body}if wire_type != {wire} {{")
            lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
            lines.append(f"{body}}}")
            if field.kind == "message":
                message_name = short_name(field.resolved_type)
                lines.append(f"{body}let payload = reader.read_bytes()?;")
                lines.append(
                    f"{body}message.{name}.push({message_name}::decode(payload)?);"
                )
            elif field.resolved_type == "string":
                lines.append(f"{body}message.{name}.push(reader.read_string()?);")
            elif field.resolved_type == "bytes":
                lines.append(
                    f"{body}message.{name}.push(reader.read_bytes()?.to_vec());"
                )
            else:
                raise ValueError(f"unsupported repeated field type {field.kind}")
        lines.append(f"{pad}}}")
        return

    if field.kind == "message":
        message_name = short_name(field.resolved_type)
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        lines.append(f"{body}let payload = reader.read_bytes()?;")
        lines.append(f"{body}message.{name} = Some({message_name}::decode(payload)?);")
    elif field.kind == "enum":
        enum_name = short_name(field.resolved_type)
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        if field.optional:
            lines.append(
                f"{body}message.{name} = Some({enum_name}(reader.read_int32()?));"
            )
        else:
            lines.append(f"{body}message.{name} = {enum_name}(reader.read_int32()?);")
    elif field.resolved_type == "string":
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        if field.optional:
            lines.append(f"{body}message.{name} = Some(reader.read_string()?);")
        else:
            lines.append(f"{body}message.{name} = reader.read_string()?;")
    elif field.resolved_type == "bytes":
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        if field.optional:
            lines.append(f"{body}message.{name} = Some(reader.read_bytes()?.to_vec());")
        else:
            lines.append(f"{body}message.{name} = reader.read_bytes()?.to_vec();")
    else:
        lines.append(f"{body}if wire_type != {wire} {{")
        lines.append(f"{body}    return Err(DecodeError(\"unexpected wire type\"));")
        lines.append(f"{body}}}")
        if field.optional:
            lines.append(
                f"{body}message.{name} = Some(reader.read_{field.resolved_type}()?);"
            )
        else:
            lines.append(
                f"{body}message.{name} = reader.read_{field.resolved_type}()?;"
            )
    lines.append(f"{pad}}}")


def render_rust_package(contract: contract_model.ContractModel) -> dict[str, str]:
    return {
        "rust/wire.rs": render_wire(),
        "rust/schema_hash.rs": render_schema_hash(contract),
        "rust/registry.rs": render_registry(contract),
        "rust/messages.rs": render_messages(contract),
        "rust/fault_codes.rs": gen_fault_codes.render_rust_module(
            contract.fault_registry
        ),
    }
