#!/usr/bin/env python3
"""Loads and normalizes the single-source contract model used by codegen and validation."""

from __future__ import annotations

import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import compute_schema_hash  # noqa: E402
import gen_fault_codes  # noqa: E402
import proto_parser  # noqa: E402

DEFAULT_ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class TopicSpec:
    id: str
    key_expr: str
    msg: str
    plane: str
    max_hz: int
    reliability: str
    congestion: str
    priority: str
    publishers: tuple[str, ...]
    offboard_exposed: bool
    retained: bool = False


@dataclass(frozen=True)
class QueryableSpec:
    key_expr: str
    service: str
    req: str
    resp: str
    lane: str
    min_role: str
    requires_lease: bool = False
    requires_all_disabled: bool = False
    requires_dev_profile: bool = False


@dataclass(frozen=True)
class NetworkPortSpec:
    name: str
    port: int
    proto: str
    bind: str
    service: str
    firewall: str
    tls: str
    description: str


@dataclass(frozen=True)
class HostLocalPortSpec:
    name: str
    port: int
    proto: str
    bind: str
    service: str
    description: str


@dataclass(frozen=True)
class UnixSocketSpec:
    path: str
    mode: str
    service: str
    description: str


@dataclass(frozen=True)
class RegistrySpec:
    topics: tuple[TopicSpec, ...]
    queryables: tuple[QueryableSpec, ...]
    network_ports: tuple[NetworkPortSpec, ...]
    host_local_ports: tuple[HostLocalPortSpec, ...]
    unix_sockets: tuple[UnixSocketSpec, ...]
    forbidden_board_ports: tuple[int, ...]


def _load_yaml(path: Path) -> dict[str, Any]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a YAML mapping at the root")
    return data


def _require(mapping: dict[str, Any], key: str, source: str) -> Any:
    if key not in mapping:
        raise ValueError(f"{source}: missing required key {key!r}")
    return mapping[key]


def load_registry(spec_root: Path) -> RegistrySpec:
    root = spec_root.resolve()
    topics_doc = _load_yaml(root / "registry" / "topics.yaml")
    ports_doc = _load_yaml(root / "registry" / "ports.yaml")

    topics: list[TopicSpec] = []
    for index, raw in enumerate(_require(topics_doc, "topics", "topics.yaml")):
        source = f"topics.yaml topics[{index}]"
        topics.append(
            TopicSpec(
                id=str(_require(raw, "id", source)),
                key_expr=str(_require(raw, "key_expr", source)),
                msg=str(_require(raw, "msg", source)),
                plane=str(_require(raw, "plane", source)),
                max_hz=int(_require(raw, "max_hz", source)),
                reliability=str(_require(raw, "reliability", source)),
                congestion=str(_require(raw, "congestion", source)),
                priority=str(_require(raw, "priority", source)),
                publishers=tuple(str(item) for item in _require(raw, "publishers", source)),
                offboard_exposed=bool(_require(raw, "offboard_exposed", source)),
                retained=bool(raw.get("retained", False)),
            )
        )

    queryables: list[QueryableSpec] = []
    for index, raw in enumerate(_require(topics_doc, "queryables", "topics.yaml")):
        source = f"topics.yaml queryables[{index}]"
        queryables.append(
            QueryableSpec(
                key_expr=str(_require(raw, "key_expr", source)),
                service=str(_require(raw, "service", source)),
                req=str(_require(raw, "req", source)),
                resp=str(_require(raw, "resp", source)),
                lane=str(_require(raw, "lane", source)),
                min_role=str(_require(raw, "min_role", source)),
                requires_lease=bool(raw.get("requires_lease", False)),
                requires_all_disabled=bool(raw.get("requires_all_disabled", False)),
                requires_dev_profile=bool(raw.get("requires_dev_profile", False)),
            )
        )

    network_ports: list[NetworkPortSpec] = []
    for index, raw in enumerate(_require(ports_doc, "network_ports", "ports.yaml")):
        source = f"ports.yaml network_ports[{index}]"
        network_ports.append(
            NetworkPortSpec(
                name=str(_require(raw, "name", source)),
                port=int(_require(raw, "port", source)),
                proto=str(_require(raw, "proto", source)),
                bind=str(_require(raw, "bind", source)),
                service=str(_require(raw, "service", source)),
                firewall=str(_require(raw, "firewall", source)),
                tls=str(raw.get("tls", "")),
                description=str(_require(raw, "description", source)),
            )
        )

    host_local_ports: list[HostLocalPortSpec] = []
    for index, raw in enumerate(ports_doc.get("host_local_ports", [])):
        source = f"ports.yaml host_local_ports[{index}]"
        host_local_ports.append(
            HostLocalPortSpec(
                name=str(_require(raw, "name", source)),
                port=int(_require(raw, "port", source)),
                proto=str(_require(raw, "proto", source)),
                bind=str(_require(raw, "bind", source)),
                service=str(_require(raw, "service", source)),
                description=str(_require(raw, "description", source)),
            )
        )

    unix_sockets: list[UnixSocketSpec] = []
    for index, raw in enumerate(ports_doc.get("unix_sockets", [])):
        source = f"ports.yaml unix_sockets[{index}]"
        unix_sockets.append(
            UnixSocketSpec(
                path=str(_require(raw, "path", source)),
                mode=str(_require(raw, "mode", source)),
                service=str(_require(raw, "service", source)),
                description=str(_require(raw, "description", source)),
            )
        )

    forbidden = ports_doc.get("forbidden_board_ports", [])
    if not isinstance(forbidden, list):
        raise ValueError("ports.yaml: forbidden_board_ports must be a list")
    return RegistrySpec(
        topics=tuple(topics),
        queryables=tuple(queryables),
        network_ports=tuple(network_ports),
        host_local_ports=tuple(host_local_ports),
        unix_sockets=tuple(unix_sockets),
        forbidden_board_ports=tuple(int(item) for item in forbidden),
    )


@dataclass
class ContractModel:
    root: Path
    version: str
    protocol_major: int
    schema_hash: str
    schema_hash64: int
    schema_hash64_hex: str
    proto: proto_parser.ProtoModel
    fault_registry: dict[str, Any]
    registry: RegistrySpec

    def ordered_enums(self) -> list[proto_parser.ProtoEnum]:
        enums: list[proto_parser.ProtoEnum] = []
        for proto in self.proto.files:
            enums.extend(proto.enums)
        return enums

    def ordered_messages(self) -> list[proto_parser.ProtoMessage]:
        """Returns messages in dependency order, stable against proto declaration order."""
        ordered: list[proto_parser.ProtoMessage] = []
        state: dict[str, int] = {}

        def visit(full_name: str, stack: list[str]) -> None:
            status = state.get(full_name, 0)
            if status == 2:
                return
            if status == 1:
                cycle = " -> ".join([*stack, full_name])
                raise ValueError(f"protobuf message dependency cycle detected: {cycle}")
            message = self.proto.messages[full_name]
            state[full_name] = 1
            stack.append(full_name)
            for field_spec in sorted(message.fields, key=lambda item: item.number):
                if field_spec.kind == "message":
                    visit(field_spec.resolved_type, stack)
                elif field_spec.is_map and field_spec.map_value_kind == "message":
                    visit(field_spec.map_value or "", stack)
            stack.pop()
            state[full_name] = 2
            ordered.append(message)

        for proto in self.proto.files:
            for message in proto.messages:
                visit(message.full_name, [])
        return ordered


def load_contract(spec_root: Path | None = None) -> ContractModel:
    root = (spec_root or DEFAULT_ROOT).resolve()
    version_text = (root / "VERSION").read_text(encoding="utf-8").strip()
    if not version_text:
        raise ValueError("spec/VERSION is empty")
    try:
        protocol_major = int(version_text.split(".")[0])
    except ValueError as exc:
        raise ValueError(f"invalid spec/VERSION value {version_text!r}") from exc
    schema_hash = compute_schema_hash.compute_schema_hash(root)
    proto = proto_parser.load_proto_model(root)
    fault_registry = gen_fault_codes.load_fault_registry(root)
    registry = load_registry(root)
    return ContractModel(
        root=root,
        version=version_text,
        protocol_major=protocol_major,
        schema_hash=schema_hash,
        schema_hash64=compute_schema_hash.schema_hash64_from_hex(schema_hash),
        schema_hash64_hex=compute_schema_hash.schema_hash64_hex_from_hex(schema_hash),
        proto=proto,
        fault_registry=fault_registry,
        registry=registry,
    )
