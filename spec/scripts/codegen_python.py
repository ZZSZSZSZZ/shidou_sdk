#!/usr/bin/env python3
"""Generates the pure-Python shidou_spec contract package from the contract model."""

from __future__ import annotations

import json
from typing import Any

import contract_model
import gen_fault_codes
import proto_parser

SCALAR_PY_TYPES = {
    "double": "float",
    "float": "float",
    "int32": "int",
    "int64": "int",
    "uint32": "int",
    "uint64": "int",
    "sint32": "int",
    "sint64": "int",
    "fixed32": "int",
    "fixed64": "int",
    "sfixed32": "int",
    "sfixed64": "int",
    "bool": "bool",
    "string": "str",
    "bytes": "bytes",
}

SCALAR_PY_DEFAULTS = {
    "double": "0.0",
    "float": "0.0",
    "int32": "0",
    "int64": "0",
    "uint32": "0",
    "uint64": "0",
    "sint32": "0",
    "sint64": "0",
    "fixed32": "0",
    "fixed64": "0",
    "sfixed32": "0",
    "sfixed64": "0",
    "bool": "False",
    "string": '""',
    "bytes": 'b""',
}


def _q(value: str) -> str:
    return json.dumps(value, ensure_ascii=False)


def short_name(full_name: str) -> str:
    return full_name.rsplit(".", 1)[-1]


def _field_spec_expr(field: proto_parser.ProtoField) -> str:
    parts = [f"name={_q(field.name)}", f"number={field.number}"]
    if field.is_map:
        if field.map_key != "string" or field.map_value != "string":
            raise ValueError(
                f"{field.file}:{field.line}: only map<string, string> is supported, got "
                f"map<{field.map_key}, {field.map_value}>"
            )
        parts.append('kind="map"')
        parts.append(f"map_key={_q(field.map_key)}")
        parts.append(f"map_value={_q(field.map_value)}")
    elif field.kind in ("scalar",):
        parts.append(f"kind={_q(field.resolved_type)}")
    elif field.kind in ("enum", "message"):
        parts.append(f"kind={_q(field.kind)}")
        parts.append(f"type_name={_q(field.resolved_type)}")
    else:
        raise ValueError(f"unsupported field kind {field.kind!r}")
    if field.repeated:
        parts.append("repeated=True")
    if field.optional:
        parts.append("optional=True")
    if field.sensitive:
        parts.append("sensitive=True")
    return "FieldSpec(" + ", ".join(parts) + ")"


def _py_field_annotation(
    field: proto_parser.ProtoField,
    enums_by_name: dict[str, proto_parser.ProtoEnum],
) -> tuple[str, str | None]:
    """Returns (annotation, default expression or None for dataclass_field)."""
    if field.is_map:
        return "dict[str, str]", "dataclass_field(default_factory=dict)"
    if field.kind == "message":
        type_name = short_name(field.resolved_type)
        if field.repeated:
            return f"list[{type_name}]", "dataclass_field(default_factory=list)"
        return f"{type_name} | None", "None"
    if field.kind == "enum":
        enum_decl = enums_by_name[field.resolved_type]
        assert enum_decl.zero_value is not None
        type_name = short_name(enum_decl.full_name)
        zero_member = f"{type_name}.{enum_decl.zero_value.name}"
        if field.repeated:
            return (
                f"list[{type_name} | int]",
                "dataclass_field(default_factory=list)",
            )
        if field.optional:
            return f"{type_name} | int | None", "None"
        return f"{type_name} | int", zero_member
    if field.kind == "scalar":
        scalar = field.resolved_type
        py_type = SCALAR_PY_TYPES[scalar]
        default = SCALAR_PY_DEFAULTS[scalar]
        if field.repeated:
            return f"list[{py_type}]", "dataclass_field(default_factory=list)"
        if field.optional:
            return f"{py_type} | None", "None"
        return py_type, default
    raise ValueError(f"unsupported field kind {field.kind!r}")


def render_messages(contract: contract_model.ContractModel) -> str:
    enums = contract.ordered_enums()
    enums_by_name = {enum.full_name: enum for enum in enums}
    lines: list[str] = []
    lines.append('"""Generated protobuf messages and enums. Do not edit by hand."""')
    lines.append("")
    lines.append("from __future__ import annotations")
    lines.append("")
    lines.append("from dataclasses import dataclass, field as dataclass_field")
    lines.append("from enum import IntEnum")
    lines.append("from typing import ClassVar")
    lines.append("")
    lines.append("from .wire import FieldSpec, Message")
    lines.append("")
    lines.append("")

    for enum_decl in enums:
        lines.append(f"class {enum_decl.name}(IntEnum):")
        for value in enum_decl.values:
            lines.append(f"    {value.name} = {value.number}")
        lines.append("")
        lines.append("")

    lines.append("ENUM_TYPES: dict[str, type[IntEnum]] = {")
    for enum_decl in enums:
        lines.append(f"    {_q(enum_decl.full_name)}: {enum_decl.name},")
    lines.append("}")
    lines.append("")
    lines.append("ENUM_VALUES: dict[str, tuple[tuple[str, int], ...]] = {")
    for enum_decl in enums:
        values = ", ".join(
            f"({_q(value.name)}, {value.number})" for value in enum_decl.values
        )
        lines.append(f"    {_q(enum_decl.full_name)}: ({values},),")
    lines.append("}")
    lines.append("")
    lines.append("")

    for message in contract.ordered_messages():
        lines.append("@dataclass")
        lines.append(f"class {message.name}(Message):")
        lines.append(
            f"    PROTO_NAME: ClassVar[str] = {_q(message.full_name)}"
        )
        for field_spec in sorted(message.fields, key=lambda item: item.number):
            annotation, default = _py_field_annotation(field_spec, enums_by_name)
            assert default is not None
            lines.append(f"    {field_spec.name}: {annotation} = {default}")
        lines.append("")
        lines.append("")

    lines.append("MESSAGE_FIELDS: dict[str, tuple[FieldSpec, ...]] = {")
    for message in contract.ordered_messages():
        lines.append(f"    {_q(message.full_name)}: (")
        for field_spec in sorted(message.fields, key=lambda item: item.number):
            lines.append(f"        {_field_spec_expr(field_spec)},")
        lines.append("    ),")
    lines.append("}")
    lines.append("")
    lines.append("MESSAGE_TYPES: dict[str, type[Message]] = {")
    for message in contract.ordered_messages():
        lines.append(f"    {_q(message.full_name)}: {message.name},")
    lines.append("}")
    lines.append("")
    return "\n".join(lines)


def render_schema_hash(contract: contract_model.ContractModel) -> str:
    lines: list[str] = []
    lines.append('"""Generated schema identity constants. Do not edit by hand."""')
    lines.append("")
    lines.append("from __future__ import annotations")
    lines.append("")
    lines.append(f"SPEC_SEMVER = {_q(contract.version)}")
    lines.append(f"PROTOCOL_MAJOR = {contract.protocol_major}")
    lines.append(f"SCHEMA_HASH = {_q(contract.schema_hash)}")
    lines.append(f"SCHEMA_HASH64 = {contract.schema_hash64}")
    lines.append(f"SCHEMA_HASH64_HEX = {_q(contract.schema_hash64_hex)}")
    lines.append("schema_hash = SCHEMA_HASH")
    lines.append("schema_hash64 = SCHEMA_HASH64")
    lines.append("")
    return "\n".join(lines)


def render_registry(contract: contract_model.ContractModel) -> str:
    registry = contract.registry
    lines: list[str] = []
    lines.append('"""Generated topic, queryable, port and UDS registry tables. Do not edit by hand."""')
    lines.append("")
    lines.append("from __future__ import annotations")
    lines.append("")
    lines.append("from dataclasses import dataclass")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class TopicSpec:")
    lines.append("    id: str")
    lines.append("    key_expr: str")
    lines.append("    msg: str")
    lines.append("    plane: str")
    lines.append("    max_hz: int")
    lines.append("    reliability: str")
    lines.append("    congestion: str")
    lines.append("    priority: str")
    lines.append("    publishers: tuple[str, ...]")
    lines.append("    offboard_exposed: bool")
    lines.append("    retained: bool")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class QueryableSpec:")
    lines.append("    key_expr: str")
    lines.append("    service: str")
    lines.append("    req: str")
    lines.append("    resp: str")
    lines.append("    lane: str")
    lines.append("    min_role: str")
    lines.append("    requires_lease: bool")
    lines.append("    requires_all_disabled: bool")
    lines.append("    requires_dev_profile: bool")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class NetworkPortSpec:")
    lines.append("    name: str")
    lines.append("    port: int")
    lines.append("    proto: str")
    lines.append("    bind: str")
    lines.append("    service: str")
    lines.append("    firewall: str")
    lines.append("    tls: str")
    lines.append("    description: str")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class HostLocalPortSpec:")
    lines.append("    name: str")
    lines.append("    port: int")
    lines.append("    proto: str")
    lines.append("    bind: str")
    lines.append("    service: str")
    lines.append("    description: str")
    lines.append("")
    lines.append("")
    lines.append("@dataclass(frozen=True)")
    lines.append("class UnixSocketSpec:")
    lines.append("    path: str")
    lines.append("    mode: str")
    lines.append("    service: str")
    lines.append("    description: str")
    lines.append("")
    lines.append("")
    lines.append("TOPICS: tuple[TopicSpec, ...] = (")
    for topic in registry.topics:
        publishers = ", ".join(_q(item) for item in topic.publishers)
        lines.append("    TopicSpec(")
        lines.append(f"        id={_q(topic.id)},")
        lines.append(f"        key_expr={_q(topic.key_expr)},")
        lines.append(f"        msg={_q(topic.msg)},")
        lines.append(f"        plane={_q(topic.plane)},")
        lines.append(f"        max_hz={topic.max_hz},")
        lines.append(f"        reliability={_q(topic.reliability)},")
        lines.append(f"        congestion={_q(topic.congestion)},")
        lines.append(f"        priority={_q(topic.priority)},")
        lines.append(f"        publishers=({publishers},),")
        lines.append(f"        offboard_exposed={topic.offboard_exposed!r},")
        lines.append(f"        retained={topic.retained!r},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append("QUERYABLES: tuple[QueryableSpec, ...] = (")
    for queryable in registry.queryables:
        lines.append("    QueryableSpec(")
        lines.append(f"        key_expr={_q(queryable.key_expr)},")
        lines.append(f"        service={_q(queryable.service)},")
        lines.append(f"        req={_q(queryable.req)},")
        lines.append(f"        resp={_q(queryable.resp)},")
        lines.append(f"        lane={_q(queryable.lane)},")
        lines.append(f"        min_role={_q(queryable.min_role)},")
        lines.append(f"        requires_lease={queryable.requires_lease!r},")
        lines.append(f"        requires_all_disabled={queryable.requires_all_disabled!r},")
        lines.append(f"        requires_dev_profile={queryable.requires_dev_profile!r},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append("NETWORK_PORTS: tuple[NetworkPortSpec, ...] = (")
    for port in registry.network_ports:
        lines.append("    NetworkPortSpec(")
        lines.append(f"        name={_q(port.name)},")
        lines.append(f"        port={port.port},")
        lines.append(f"        proto={_q(port.proto)},")
        lines.append(f"        bind={_q(port.bind)},")
        lines.append(f"        service={_q(port.service)},")
        lines.append(f"        firewall={_q(port.firewall)},")
        lines.append(f"        tls={_q(port.tls)},")
        lines.append(f"        description={_q(port.description)},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append("HOST_LOCAL_PORTS: tuple[HostLocalPortSpec, ...] = (")
    for port in registry.host_local_ports:
        lines.append("    HostLocalPortSpec(")
        lines.append(f"        name={_q(port.name)},")
        lines.append(f"        port={port.port},")
        lines.append(f"        proto={_q(port.proto)},")
        lines.append(f"        bind={_q(port.bind)},")
        lines.append(f"        service={_q(port.service)},")
        lines.append(f"        description={_q(port.description)},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    lines.append("UNIX_SOCKETS: tuple[UnixSocketSpec, ...] = (")
    for socket in registry.unix_sockets:
        lines.append("    UnixSocketSpec(")
        lines.append(f"        path={_q(socket.path)},")
        lines.append(f"        mode={_q(socket.mode)},")
        lines.append(f"        service={_q(socket.service)},")
        lines.append(f"        description={_q(socket.description)},")
        lines.append("    ),")
    lines.append(")")
    lines.append("")
    forbidden = ", ".join(str(port) for port in registry.forbidden_board_ports)
    lines.append(
        "FORBIDDEN_BOARD_PORTS: tuple[int, ...] = (" + forbidden + ("," if forbidden else "") + ")"
    )
    lines.append("")
    lines.append("TOPIC_SPECS = TOPICS")
    lines.append("QUERYABLE_SPECS = QUERYABLES")
    lines.append("")
    return "\n".join(lines)


def render_init(contract: contract_model.ContractModel) -> str:
    enums = [enum.name for enum in contract.ordered_enums()]
    messages = [message.name for message in contract.ordered_messages()]
    lines: list[str] = []
    lines.append('"""Generated single-source contract package for shidou.v1. Do not edit by hand."""')
    lines.append("")
    lines.append("from __future__ import annotations")
    lines.append("")
    fault_names = [
        "FAULT_CODES",
        "FAULT_CODES_BY_NUMERIC",
        "FAULT_CODES_BY_SHORT",
        "FAULT_CODES_SCHEMA_VERSION",
        "FaultCode",
        "FaultCodeInfo",
        "RPC_STATUS_CODES",
        "RPC_STATUS_CODES_BY_NAME",
        "RPC_STATUS_CODES_BY_NUMERIC",
        "RpcStatusCode",
        "RpcStatusCodeInfo",
        "fault_code_action_policy",
        "fault_code_hint_zh",
        "fault_code_numeric_from_short",
        "fault_code_short",
        "fault_code_title_zh",
        "lookup_fault_code",
        "lookup_fault_code_by_short",
        "lookup_rpc_status_code",
        "lookup_rpc_status_code_by_name",
    ]
    lines.append("from .fault_codes import (")
    for name in fault_names:
        lines.append(f"    {name},")
    lines.append(")")
    lines.append("from .messages import (")
    for name in enums:
        lines.append(f"    {name},")
    for name in [
        "ENUM_TYPES",
        "ENUM_VALUES",
        "MESSAGE_FIELDS",
        "MESSAGE_TYPES",
    ]:
        lines.append(f"    {name},")
    for name in messages:
        lines.append(f"    {name},")
    lines.append(")")
    lines.append("from .registry import (")
    for name in [
        "FORBIDDEN_BOARD_PORTS",
        "HOST_LOCAL_PORTS",
        "NETWORK_PORTS",
        "QUERYABLES",
        "QUERYABLE_SPECS",
        "TOPICS",
        "TOPIC_SPECS",
        "UNIX_SOCKETS",
        "HostLocalPortSpec",
        "NetworkPortSpec",
        "QueryableSpec",
        "TopicSpec",
        "UnixSocketSpec",
    ]:
        lines.append(f"    {name},")
    lines.append(")")
    lines.append("from .schema_hash import (")
    for name in [
        "PROTOCOL_MAJOR",
        "SCHEMA_HASH",
        "SCHEMA_HASH64",
        "SCHEMA_HASH64_HEX",
        "SPEC_SEMVER",
        "schema_hash",
        "schema_hash64",
    ]:
        lines.append(f"    {name},")
    lines.append(")")
    lines.append("from .wire import DecodeError, FieldSpec, Message")
    lines.append("")
    return "\n".join(lines)


WIRE_PY = '''"""Generated protobuf wire runtime for shidou_spec. Do not edit by hand."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum
from typing import Any, ClassVar, TypeVar

T = TypeVar("T", bound="Message")

_VARINT_KINDS = frozenset(
    {"int32", "int64", "uint32", "uint64", "sint32", "sint64", "bool"}
)
_FIXED64_KINDS = frozenset({"double", "fixed64", "sfixed64"})
_FIXED32_KINDS = frozenset({"float", "fixed32", "sfixed32"})
_PACKABLE_KINDS = _VARINT_KINDS | _FIXED64_KINDS | _FIXED32_KINDS | {"enum"}


class DecodeError(ValueError):
    """Raised when protobuf wire data is malformed or has an incompatible type."""


@dataclass(frozen=True)
class FieldSpec:
    name: str
    number: int
    kind: str
    repeated: bool = False
    optional: bool = False
    type_name: str | None = None
    map_key: str | None = None
    map_value: str | None = None
    sensitive: bool = False


class Message:
    PROTO_NAME: ClassVar[str] = ""

    def encode(self) -> bytes:
        return encode_message(self)

    @classmethod
    def decode(cls: type[T], data: bytes | bytearray | memoryview) -> T:
        return decode_message(cls, bytes(data))


def _registry() -> tuple[
    dict[str, tuple[FieldSpec, ...]],
    dict[str, type[Message]],
    dict[str, type[IntEnum]],
]:
    from . import messages

    return messages.MESSAGE_FIELDS, messages.MESSAGE_TYPES, messages.ENUM_TYPES


def _encode_varint(value: int) -> bytes:
    if value < 0:
        value &= 0xFFFFFFFFFFFFFFFF
    out = bytearray()
    while value >= 0x80:
        out.append((value & 0x7F) | 0x80)
        value >>= 7
    out.append(value)
    return bytes(out)


def _tag(field_number: int, wire_type: int) -> bytes:
    return _encode_varint((field_number << 3) | wire_type)


def _encode_scalar_raw(kind: str, value: Any) -> bytes:
    if kind in ("int32", "int64", "enum"):
        return _encode_varint(int(value) & 0xFFFFFFFFFFFFFFFF)
    if kind in ("uint32", "uint64"):
        return _encode_varint(int(value) & 0xFFFFFFFFFFFFFFFF)
    if kind == "sint32":
        raw = int(value)
        zigzag = ((raw << 1) ^ (raw >> 31)) & 0xFFFFFFFF
        return _encode_varint(zigzag)
    if kind == "sint64":
        raw = int(value)
        zigzag = ((raw << 1) ^ (raw >> 63)) & 0xFFFFFFFFFFFFFFFF
        return _encode_varint(zigzag)
    if kind == "bool":
        return _encode_varint(1 if value else 0)
    if kind == "fixed32":
        return struct.pack("<I", int(value) & 0xFFFFFFFF)
    if kind == "sfixed32":
        return struct.pack("<i", int(value))
    if kind == "fixed64":
        return struct.pack("<Q", int(value) & 0xFFFFFFFFFFFFFFFF)
    if kind == "sfixed64":
        return struct.pack("<q", int(value))
    if kind == "float":
        return struct.pack("<f", float(value))
    if kind == "double":
        return struct.pack("<d", float(value))
    raise ValueError(f"unsupported scalar kind {kind!r}")


def _wire_type(kind: str) -> int:
    if kind in _VARINT_KINDS or kind == "enum":
        return 0
    if kind in _FIXED64_KINDS:
        return 1
    if kind in _FIXED32_KINDS:
        return 5
    if kind in ("string", "bytes", "message", "map"):
        return 2
    raise ValueError(f"unsupported field kind {kind!r}")


def _is_default(spec: FieldSpec, value: Any) -> bool:
    if spec.kind == "enum":
        return int(value) == 0
    if spec.kind in ("double", "float"):
        return float(value) == 0.0
    if spec.kind == "bool":
        return not bool(value)
    if spec.kind in ("string", "bytes"):
        return len(value) == 0
    if spec.kind in _VARINT_KINDS or spec.kind in _FIXED32_KINDS or spec.kind in _FIXED64_KINDS:
        return int(value) == 0
    return False


def _encode_length_delimited(field_number: int, payload: bytes) -> bytes:
    return _tag(field_number, 2) + _encode_varint(len(payload)) + payload


def _encode_map_entry(key: str, value: str) -> bytes:
    key_bytes = key.encode("utf-8")
    value_bytes = value.encode("utf-8")
    return _encode_length_delimited(1, key_bytes) + _encode_length_delimited(2, value_bytes)


def _encode_singular(spec: FieldSpec, value: Any) -> bytes:
    if spec.kind == "message":
        payload = value.encode()
        return _encode_length_delimited(spec.number, bytes(payload))
    if spec.kind == "string":
        return _encode_length_delimited(spec.number, value.encode("utf-8"))
    if spec.kind == "bytes":
        return _encode_length_delimited(spec.number, bytes(value))
    return _tag(spec.number, _wire_type(spec.kind)) + _encode_scalar_raw(spec.kind, value)


def encode_message(message: Message) -> bytes:
    fields_by_name, _, _ = _registry()
    parts: list[bytes] = []
    for spec in sorted(fields_by_name[message.PROTO_NAME], key=lambda item: item.number):
        value = getattr(message, spec.name)
        if spec.kind == "map":
            if not value:
                continue
            for key in sorted(value):
                payload = _encode_map_entry(key, value[key])
                parts.append(_encode_length_delimited(spec.number, payload))
            continue
        if spec.repeated:
            if not value:
                continue
            if spec.kind in _PACKABLE_KINDS:
                packed = b"".join(_encode_scalar_raw(spec.kind, item) for item in value)
                parts.append(_encode_length_delimited(spec.number, packed))
            else:
                for item in value:
                    parts.append(_encode_singular(spec, item))
            continue
        if spec.kind == "message" or spec.optional:
            if value is None:
                continue
            parts.append(_encode_singular(spec, value))
            continue
        if _is_default(spec, value):
            continue
        parts.append(_encode_singular(spec, value))
    return b"".join(parts)


class _Reader:
    def __init__(self, data: bytes) -> None:
        self.data = data
        self.pos = 0

    def eof(self) -> bool:
        return self.pos >= len(self.data)

    def read_varint(self) -> int:
        result = 0
        shift = 0
        while True:
            if self.pos >= len(self.data):
                raise DecodeError("truncated varint")
            byte = self.data[self.pos]
            self.pos += 1
            if shift == 63 and byte > 1:
                raise DecodeError("varint overflow")
            result |= (byte & 0x7F) << shift
            if not (byte & 0x80):
                return result
            shift += 7
            if shift >= 70:
                raise DecodeError("varint too long")

    def read_fixed32(self) -> int:
        if len(self.data) - self.pos < 4:
            raise DecodeError("truncated fixed32")
        value = struct.unpack_from("<I", self.data, self.pos)[0]
        self.pos += 4
        return value

    def read_fixed64(self) -> int:
        if len(self.data) - self.pos < 8:
            raise DecodeError("truncated fixed64")
        value = struct.unpack_from("<Q", self.data, self.pos)[0]
        self.pos += 8
        return value

    def read_bytes(self) -> bytes:
        length = self.read_varint()
        if length > len(self.data) - self.pos:
            raise DecodeError("length-delimited field exceeds input")
        start = self.pos
        self.pos += length
        return self.data[start : start + length]

    def read_string(self) -> str:
        raw = self.read_bytes()
        try:
            return raw.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise DecodeError("invalid utf-8 in string field") from exc

    def read_tag(self) -> tuple[int, int]:
        key = self.read_varint()
        field_number = key >> 3
        wire_type = key & 7
        if field_number == 0 or field_number > 536870911:
            raise DecodeError(f"invalid field number {field_number}")
        if wire_type not in (0, 1, 2, 3, 4, 5):
            raise DecodeError(f"invalid wire type {wire_type}")
        return field_number, wire_type

    def skip(self, field_number: int, wire_type: int, depth: int = 0) -> None:
        if depth > 100:
            raise DecodeError("group nesting too deep")
        if wire_type == 0:
            self.read_varint()
        elif wire_type == 1:
            self.read_fixed64()
        elif wire_type == 2:
            self.read_bytes()
        elif wire_type == 5:
            self.read_fixed32()
        elif wire_type == 3:
            while True:
                nested_field, nested_wire = self.read_tag()
                if nested_wire == 4:
                    if nested_field != field_number:
                        raise DecodeError("mismatched end-group tag")
                    return
                self.skip(nested_field, nested_wire, depth + 1)
        else:
            raise DecodeError(f"unsupported wire type {wire_type}")


def _to_int32(raw: int) -> int:
    value = raw & 0xFFFFFFFF
    if value >= 0x80000000:
        value -= 0x100000000
    return value


def _to_int64(raw: int) -> int:
    value = raw & 0xFFFFFFFFFFFFFFFF
    if value >= 0x8000000000000000:
        value -= 0x10000000000000000
    return value


def _decode_enum_value(
    enum_types: dict[str, type[IntEnum]], type_name: str, raw: int
) -> IntEnum | int:
    value = _to_int32(raw)
    enum_cls = enum_types[type_name]
    try:
        return enum_cls(value)
    except ValueError:
        return value


def _decode_scalar_reader(reader: _Reader, kind: str) -> Any:
    if kind == "int32":
        return _to_int32(reader.read_varint())
    if kind == "int64":
        return _to_int64(reader.read_varint())
    if kind == "uint32":
        return reader.read_varint() & 0xFFFFFFFF
    if kind == "uint64":
        return reader.read_varint()
    if kind == "sint32":
        raw = reader.read_varint() & 0xFFFFFFFF
        return (raw >> 1) ^ -(raw & 1)
    if kind == "sint64":
        raw = reader.read_varint() & 0xFFFFFFFFFFFFFFFF
        return (raw >> 1) ^ -(raw & 1)
    if kind == "bool":
        return reader.read_varint() != 0
    if kind == "fixed32":
        return reader.read_fixed32()
    if kind == "sfixed32":
        return struct.unpack("<i", struct.pack("<I", reader.read_fixed32()))[0]
    if kind == "fixed64":
        return reader.read_fixed64()
    if kind == "sfixed64":
        return struct.unpack("<q", struct.pack("<Q", reader.read_fixed64()))[0]
    if kind == "float":
        return struct.unpack("<f", struct.pack("<I", reader.read_fixed32()))[0]
    if kind == "double":
        return struct.unpack("<d", struct.pack("<Q", reader.read_fixed64()))[0]
    raise DecodeError(f"unsupported scalar kind {kind!r}")


def _read_single_value(
    reader: _Reader,
    spec: FieldSpec,
    wire_type: int,
    message_types: dict[str, type[Message]],
    enum_types: dict[str, type[IntEnum]],
) -> Any:
    if spec.kind == "message":
        if wire_type != 2:
            raise DecodeError(f"field {spec.name}: expected wire type 2")
        assert spec.type_name is not None
        raw = reader.read_bytes()
        return decode_message(message_types[spec.type_name], raw)
    if spec.kind == "string":
        if wire_type != 2:
            raise DecodeError(f"field {spec.name}: expected wire type 2")
        return reader.read_string()
    if spec.kind == "bytes":
        if wire_type != 2:
            raise DecodeError(f"field {spec.name}: expected wire type 2")
        return reader.read_bytes()
    if spec.kind == "enum":
        if wire_type != 0:
            raise DecodeError(f"field {spec.name}: expected wire type 0")
        assert spec.type_name is not None
        return _decode_enum_value(enum_types, spec.type_name, reader.read_varint())
    expected = _wire_type(spec.kind)
    if wire_type != expected:
        raise DecodeError(
            f"field {spec.name}: expected wire type {expected}, got {wire_type}"
        )
    return _decode_scalar_reader(reader, spec.kind)


def _decode_packed_element(
    reader: _Reader,
    spec: FieldSpec,
    enum_types: dict[str, type[IntEnum]],
) -> Any:
    if spec.kind == "enum":
        assert spec.type_name is not None
        return _decode_enum_value(enum_types, spec.type_name, reader.read_varint())
    return _decode_scalar_reader(reader, spec.kind)


def _decode_map_entry(data: bytes) -> tuple[str, str]:
    reader = _Reader(data)
    key = ""
    value = ""
    while not reader.eof():
        field_number, wire_type = reader.read_tag()
        if field_number == 1:
            if wire_type != 2:
                raise DecodeError("map entry key must be length-delimited")
            key = reader.read_string()
        elif field_number == 2:
            if wire_type != 2:
                raise DecodeError("map entry value must be length-delimited")
            value = reader.read_string()
        else:
            reader.skip(field_number, wire_type)
    return key, value


def decode_message(cls: type[T], data: bytes) -> T:
    fields_by_name, message_types, enum_types = _registry()
    specs_by_number = {
        spec.number: spec for spec in fields_by_name.get(cls.PROTO_NAME, ())
    }
    instance = cls()
    reader = _Reader(bytes(data))
    while not reader.eof():
        field_number, wire_type = reader.read_tag()
        spec = specs_by_number.get(field_number)
        if spec is None:
            reader.skip(field_number, wire_type)
            continue
        if spec.kind == "map":
            if wire_type != 2:
                raise DecodeError(f"field {spec.name}: expected wire type 2")
            key, value = _decode_map_entry(reader.read_bytes())
            getattr(instance, spec.name)[key] = value
            continue
        if spec.repeated:
            target = getattr(instance, spec.name)
            if spec.kind in _PACKABLE_KINDS:
                expected = _wire_type(spec.kind)
                if wire_type == 2:
                    packed = _Reader(reader.read_bytes())
                    while not packed.eof():
                        target.append(_decode_packed_element(packed, spec, enum_types))
                elif wire_type == expected:
                    target.append(
                        _decode_packed_element(reader, spec, enum_types)
                    )
                else:
                    raise DecodeError(
                        f"field {spec.name}: expected wire type {expected} or 2, got {wire_type}"
                    )
            else:
                target.append(
                    _read_single_value(
                        reader, spec, wire_type, message_types, enum_types
                    )
                )
            continue
        value = _read_single_value(reader, spec, wire_type, message_types, enum_types)
        setattr(instance, spec.name, value)
    return instance
'''


def render_python_package(contract: contract_model.ContractModel) -> dict[str, str]:
    enums = contract.ordered_enums()
    return {
        "python/shidou_spec/__init__.py": render_init(contract),
        "python/shidou_spec/fault_codes.py": gen_fault_codes.render_python_module(
            contract.fault_registry
        ),
        "python/shidou_spec/messages.py": render_messages(contract),
        "python/shidou_spec/registry.py": render_registry(contract),
        "python/shidou_spec/schema_hash.py": render_schema_hash(contract),
        "python/shidou_spec/wire.py": WIRE_PY,
    }
