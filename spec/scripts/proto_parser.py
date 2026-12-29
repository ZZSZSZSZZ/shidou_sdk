#!/usr/bin/env python3
"""Self-contained proto3 lexer/parser and resolved contract model.

This module deliberately has no dependency on protoc, buf or google.protobuf.
It covers the proto3 subset used by the shidou contracts (messages, enums,
imports, maps, proto3 optional fields, field options and extensions) and
resolves every field type to a scalar, enum or message fully qualified name.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

SCALAR_TYPES = frozenset(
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
        "fixed64",
        "sfixed32",
        "sfixed64",
        "bool",
        "string",
        "bytes",
    }
)

MAP_KEY_TYPES = frozenset(
    {
        "int32",
        "int64",
        "uint32",
        "uint64",
        "sint32",
        "sint64",
        "fixed32",
        "fixed64",
        "sfixed32",
        "sfixed64",
        "bool",
        "string",
    }
)


class ProtoParseError(ValueError):
    """Raised for syntax errors, unsupported constructs or unresolved types."""


@dataclass
class Token:
    kind: str
    text: str
    line: int


@dataclass
class ProtoField:
    name: str
    number: int
    type_name: str
    label: str = "singular"
    map_key: str | None = None
    map_value: str | None = None
    map_value_kind: str = ""
    options: dict[str, Any] = field(default_factory=dict)
    line: int = 0
    file: str = ""
    kind: str = ""
    resolved_type: str = ""

    @property
    def repeated(self) -> bool:
        return self.label == "repeated"

    @property
    def optional(self) -> bool:
        return self.label == "optional"

    @property
    def is_map(self) -> bool:
        return self.label == "map"

    @property
    def sensitive(self) -> bool:
        for key in ("(shidou.v1.sensitive)", "shidou.v1.sensitive"):
            if self.options.get(key) is True:
                return True
        return False


@dataclass
class ProtoMessage:
    name: str
    full_name: str
    fields: list[ProtoField]
    file: str = ""
    line: int = 0


@dataclass
class ProtoEnumValue:
    name: str
    number: int
    line: int = 0


@dataclass
class ProtoEnum:
    name: str
    full_name: str
    values: list[ProtoEnumValue]
    file: str = ""
    line: int = 0

    @property
    def zero_value(self) -> ProtoEnumValue | None:
        for value in self.values:
            if value.number == 0:
                return value
        return None


@dataclass
class ProtoExtension:
    extendee: str
    name: str
    type_name: str
    number: int
    file: str = ""
    line: int = 0
    resolved_type: str = ""
    kind: str = ""


@dataclass
class ProtoFile:
    filename: str
    syntax: str = ""
    package: str = ""
    imports: list[str] = field(default_factory=list)
    messages: list[ProtoMessage] = field(default_factory=list)
    enums: list[ProtoEnum] = field(default_factory=list)
    extensions: list[ProtoExtension] = field(default_factory=list)
    options: dict[str, Any] = field(default_factory=dict)

    @property
    def name(self) -> str:
        return Path(self.filename).name


@dataclass
class ProtoModel:
    files: list[ProtoFile]
    messages: dict[str, ProtoMessage]
    enums: dict[str, ProtoEnum]
    extensions: list[ProtoExtension]
    files_by_name: dict[str, ProtoFile]

    def message(self, full_name: str) -> ProtoMessage:
        return self.messages[full_name]

    def enum(self, full_name: str) -> ProtoEnum:
        return self.enums[full_name]


def tokenize(text: str, filename: str) -> list[Token]:
    tokens: list[Token] = []
    index = 0
    line = 1
    length = len(text)
    while index < length:
        ch = text[index]
        if ch == "\n":
            line += 1
            index += 1
            continue
        if ch in " \t\r\f\v":
            index += 1
            continue
        if ch == "/" and index + 1 < length and text[index + 1] == "/":
            index += 2
            while index < length and text[index] != "\n":
                index += 1
            continue
        if ch == "/" and index + 1 < length and text[index + 1] == "*":
            start_line = line
            index += 2
            closed = False
            while index + 1 < length:
                if text[index] == "*" and text[index + 1] == "/":
                    index += 2
                    closed = True
                    break
                if text[index] == "\n":
                    line += 1
                index += 1
            if not closed:
                raise ProtoParseError(
                    f"{filename}:{start_line}: unterminated block comment"
                )
            continue
        if ch == '"' or ch == "'":
            quote = ch
            start_line = line
            index += 1
            chars: list[str] = []
            closed = False
            while index < length:
                current = text[index]
                if current == quote:
                    index += 1
                    closed = True
                    break
                if current == "\n":
                    raise ProtoParseError(
                        f"{filename}:{start_line}: unterminated string literal"
                    )
                if current == "\\":
                    index += 1
                    if index >= length:
                        break
                    escape = text[index]
                    mapping = {
                        "n": "\n",
                        "r": "\r",
                        "t": "\t",
                        "\\": "\\",
                        '"': '"',
                        "'": "'",
                        "0": "\0",
                    }
                    chars.append(mapping.get(escape, escape))
                    index += 1
                    continue
                chars.append(current)
                index += 1
            if not closed:
                raise ProtoParseError(
                    f"{filename}:{start_line}: unterminated string literal"
                )
            tokens.append(Token("STRING", "".join(chars), start_line))
            continue
        if ch.isalpha() or ch == "_":
            start = index
            start_line = line
            index += 1
            while index < length and (text[index].isalnum() or text[index] == "_"):
                index += 1
            tokens.append(Token("IDENT", text[start:index], start_line))
            continue
        if ch.isdigit():
            start = index
            start_line = line
            index += 1
            if ch == "0" and index < length and text[index] in "xX":
                index += 1
                while index < length and text[index] in "0123456789abcdefABCDEF":
                    index += 1
            else:
                while index < length and text[index].isdigit():
                    index += 1
            tokens.append(Token("NUMBER", text[start:index], start_line))
            continue
        if ch in "{}[]()=,.;<>-+":
            tokens.append(Token("SYMBOL", ch, line))
            index += 1
            continue
        raise ProtoParseError(f"{filename}:{line}: unexpected character {ch!r}")
    tokens.append(Token("EOF", "", line))
    return tokens


class _Parser:
    def __init__(self, text: str, filename: str) -> None:
        self.filename = filename
        self.tokens = tokenize(text, filename)
        self.pos = 0

    def peek(self, offset: int = 0) -> Token:
        index = min(self.pos + offset, len(self.tokens) - 1)
        return self.tokens[index]

    def advance(self) -> Token:
        token = self.peek()
        if token.kind != "EOF":
            self.pos += 1
        return token

    def error(self, message: str, token: Token | None = None) -> ProtoParseError:
        tok = token if token is not None else self.peek()
        return ProtoParseError(f"{self.filename}:{tok.line}: {message}")

    def at_symbol(self, text: str, offset: int = 0) -> bool:
        token = self.peek(offset)
        return token.kind == "SYMBOL" and token.text == text

    def at_ident(self, text: str | None = None, offset: int = 0) -> bool:
        token = self.peek(offset)
        return token.kind == "IDENT" and (text is None or token.text == text)

    def expect_symbol(self, text: str) -> Token:
        token = self.peek()
        if token.kind != "SYMBOL" or token.text != text:
            raise self.error(f"expected '{text}', got {token.text!r}")
        return self.advance()

    def expect_ident(self, what: str = "identifier") -> Token:
        token = self.peek()
        if token.kind != "IDENT":
            raise self.error(f"expected {what}, got {token.text!r}")
        return self.advance()

    def expect_string(self, what: str = "string literal") -> str:
        token = self.peek()
        if token.kind != "STRING":
            raise self.error(f"expected {what}, got {token.text!r}")
        self.advance()
        return token.text

    def expect_int(self) -> tuple[int, Token]:
        token = self.peek()
        sign = 1
        if token.kind == "SYMBOL" and token.text in ("-", "+"):
            if token.text == "-":
                sign = -1
            self.advance()
            token = self.peek()
        if token.kind != "NUMBER":
            raise self.error(f"expected integer, got {token.text!r}", token)
        self.advance()
        try:
            value = int(token.text, 0) * sign
        except ValueError as exc:
            raise self.error(f"invalid integer literal {token.text!r}", token) from exc
        return value, token

    def parse_full_name(self) -> str:
        leading_dot = False
        if self.at_symbol("."):
            self.advance()
            leading_dot = True
        parts = [self.expect_ident("type name").text]
        while self.at_symbol("."):
            self.advance()
            parts.append(self.expect_ident("name segment").text)
        name = ".".join(parts)
        return ("." + name) if leading_dot else name

    def skip_statement(self) -> None:
        while True:
            token = self.peek()
            if token.kind == "EOF":
                raise self.error("unterminated statement")
            if token.kind == "SYMBOL" and token.text == ";":
                self.advance()
                return
            if token.kind == "SYMBOL" and token.text == "}":
                raise self.error("expected ';' before '}'")
            self.advance()

    def parse_option_value(self) -> Any:
        token = self.peek()
        if token.kind == "STRING":
            self.advance()
            return token.text
        if token.kind == "SYMBOL" and token.text in ("-", "+"):
            sign = -1 if token.text == "-" else 1
            self.advance()
            number = self.peek()
            if number.kind != "NUMBER":
                raise self.error("expected number after sign", number)
            self.advance()
            return sign * int(number.text, 0)
        if token.kind == "NUMBER":
            self.advance()
            return int(token.text, 0)
        if token.kind == "IDENT":
            self.advance()
            if token.text == "true":
                return True
            if token.text == "false":
                return False
            return token.text
        if token.kind == "SYMBOL" and token.text == "{":
            depth = 0
            parts: list[str] = []
            while True:
                current = self.peek()
                if current.kind == "EOF":
                    raise self.error("unterminated aggregate option value")
                self.advance()
                if current.kind == "SYMBOL" and current.text == "{":
                    depth += 1
                elif current.kind == "SYMBOL" and current.text == "}":
                    depth -= 1
                    if depth == 0:
                        break
                parts.append(current.text)
            return "{" + " ".join(parts) + "}"
        raise self.error(f"unsupported option value {token.text!r}", token)

    def parse_field_options(self) -> dict[str, Any]:
        options: dict[str, Any] = {}
        if not self.at_symbol("["):
            return options
        self.advance()
        while not self.at_symbol("]"):
            token = self.peek()
            if token.kind == "SYMBOL" and token.text == "(":
                self.advance()
                name = "(" + self.parse_full_name() + ")"
                self.expect_symbol(")")
            else:
                name = self.parse_full_name()
            value: Any = True
            if self.at_symbol("="):
                self.advance()
                value = self.parse_option_value()
            options[name] = value
            if self.at_symbol(","):
                self.advance()
                continue
            if self.at_symbol("]"):
                break
            raise self.error(f"expected ',' or ']' in field options, got {self.peek().text!r}")
        self.expect_symbol("]")
        return options

    def parse_field(self, label: str = "") -> ProtoField:
        start = self.peek()
        if not label:
            if self.at_ident("repeated"):
                label = "repeated"
                self.advance()
            elif self.at_ident("optional"):
                label = "optional"
                self.advance()
            elif self.at_ident("required"):
                raise self.error("'required' is not allowed in proto3")
        if self.at_ident("map") and self.at_symbol("<", 1):
            if label:
                raise self.error("map fields cannot have a label")
            self.advance()
            self.expect_symbol("<")
            key_type = self.parse_full_name()
            self.expect_symbol(",")
            value_type = self.parse_full_name()
            self.expect_symbol(">")
            name_token = self.expect_ident("field name")
            self.expect_symbol("=")
            number, number_token = self.expect_int()
            options = self.parse_field_options()
            self.expect_symbol(";")
            return ProtoField(
                name=name_token.text,
                number=number,
                type_name=f"map<{key_type}, {value_type}>",
                label="map",
                map_key=key_type,
                map_value=value_type,
                options=options,
                line=number_token.line,
                file=self.filename,
            )
        type_name = self.parse_full_name()
        name_token = self.expect_ident("field name")
        self.expect_symbol("=")
        number, number_token = self.expect_int()
        options = self.parse_field_options()
        self.expect_symbol(";")
        return ProtoField(
            name=name_token.text,
            number=number,
            type_name=type_name,
            label=label or "singular",
            options=options,
            line=start.line,
            file=self.filename,
        )

    def parse_enum(self) -> ProtoEnum:
        keyword = self.expect_ident("enum")
        name_token = self.expect_ident("enum name")
        self.expect_symbol("{")
        values: list[ProtoEnumValue] = []
        while not self.at_symbol("}"):
            token = self.peek()
            if token.kind == "EOF":
                raise self.error("unterminated enum")
            if token.kind == "SYMBOL" and token.text == ";":
                self.advance()
                continue
            if token.kind == "IDENT" and token.text in ("option", "reserved"):
                self.skip_statement()
                continue
            value_name = self.expect_ident("enum value name")
            self.expect_symbol("=")
            number, _ = self.expect_int()
            if self.at_symbol("["):
                self.parse_field_options()
            self.expect_symbol(";")
            values.append(
                ProtoEnumValue(value_name.text, number, value_name.line)
            )
        self.expect_symbol("}")
        return ProtoEnum(
            name=name_token.text,
            full_name="",  # filled in once the package is known
            values=values,
            file=self.filename,
            line=keyword.line,
        )

    def parse_message(self) -> ProtoMessage:
        keyword = self.expect_ident("message")
        name_token = self.expect_ident("message name")
        self.expect_symbol("{")
        fields: list[ProtoField] = []
        while not self.at_symbol("}"):
            token = self.peek()
            if token.kind == "EOF":
                raise self.error("unterminated message")
            if token.kind == "SYMBOL" and token.text == ";":
                self.advance()
                continue
            if token.kind == "IDENT" and token.text in ("option", "reserved", "extensions"):
                self.skip_statement()
                continue
            if token.kind == "IDENT" and token.text in ("message", "enum", "oneof", "extend"):
                raise self.error(
                    f"nested '{token.text}' declarations are not supported by the contract parser"
                )
            fields.append(self.parse_field())
        self.expect_symbol("}")
        return ProtoMessage(
            name=name_token.text,
            full_name="",
            fields=fields,
            file=self.filename,
            line=keyword.line,
        )

    def parse_extend(self) -> list[ProtoExtension]:
        keyword = self.expect_ident("extend")
        extendee = self.parse_full_name().lstrip(".")
        self.expect_symbol("{")
        extensions: list[ProtoExtension] = []
        while not self.at_symbol("}"):
            token = self.peek()
            if token.kind == "EOF":
                raise self.error("unterminated extend block")
            if token.kind == "SYMBOL" and token.text == ";":
                self.advance()
                continue
            field = self.parse_field()
            extensions.append(
                ProtoExtension(
                    extendee=extendee,
                    name=field.name,
                    type_name=field.type_name,
                    number=field.number,
                    file=self.filename,
                    line=field.line,
                )
            )
        self.expect_symbol("}")
        return extensions

    def parse(self) -> ProtoFile:
        proto = ProtoFile(filename=self.filename)
        while self.peek().kind != "EOF":
            token = self.peek()
            if token.kind == "SYMBOL" and token.text == ";":
                self.advance()
                continue
            if token.kind != "IDENT":
                raise self.error(f"unexpected token {token.text!r}")
            keyword = token.text
            if keyword == "syntax":
                self.advance()
                self.expect_symbol("=")
                proto.syntax = self.expect_string()
                self.expect_symbol(";")
            elif keyword == "package":
                self.advance()
                proto.package = self.parse_full_name()
                self.expect_symbol(";")
            elif keyword == "import":
                self.advance()
                if self.at_ident("public") or self.at_ident("weak"):
                    self.advance()
                proto.imports.append(self.expect_string("import path"))
                self.expect_symbol(";")
            elif keyword == "option":
                self.advance()
                name = self.parse_full_name()
                self.expect_symbol("=")
                proto.options[name] = self.parse_option_value()
                self.expect_symbol(";")
            elif keyword == "message":
                proto.messages.append(self.parse_message())
            elif keyword == "enum":
                proto.enums.append(self.parse_enum())
            elif keyword == "extend":
                proto.extensions.extend(self.parse_extend())
            else:
                raise self.error(f"unsupported top-level declaration {keyword!r}")
        return proto


def _assign_full_names(proto: ProtoFile) -> None:
    prefix = f"{proto.package}." if proto.package else ""
    for message in proto.messages:
        message.full_name = prefix + message.name
    for enum_decl in proto.enums:
        enum_decl.full_name = prefix + enum_decl.name


def _resolve_type_name(
    raw: str,
    package: str,
    message_names: set[str],
    enum_names: set[str],
    *,
    filename: str,
    line: int,
) -> tuple[str, str]:
    if raw in SCALAR_TYPES:
        return "scalar", raw
    cleaned = raw.lstrip(".")
    candidates: list[str] = []
    if "." in cleaned:
        candidates.append(cleaned)
        if package and not cleaned.startswith(package + "."):
            candidates.append(f"{package}.{cleaned}")
    else:
        if package:
            candidates.append(f"{package}.{cleaned}")
        candidates.append(cleaned)
    for candidate in candidates:
        if candidate in message_names:
            return "message", candidate
        if candidate in enum_names:
            return "enum", candidate
    raise ProtoParseError(f"{filename}:{line}: unknown type {raw!r}")


def _resolve_files(files: Iterable[ProtoFile]) -> tuple[dict[str, ProtoMessage], dict[str, ProtoEnum], list[ProtoExtension]]:
    file_list = list(files)
    messages: dict[str, ProtoMessage] = {}
    enums: dict[str, ProtoEnum] = {}
    for proto in file_list:
        _assign_full_names(proto)
        for message in proto.messages:
            messages[message.full_name] = message
        for enum_decl in proto.enums:
            enums[enum_decl.full_name] = enum_decl

    message_names = set(messages)
    enum_names = set(enums)
    all_extensions: list[ProtoExtension] = []
    for proto in file_list:
        for message in proto.messages:
            for field_spec in message.fields:
                if field_spec.is_map:
                    key_type = field_spec.map_key or ""
                    if key_type not in MAP_KEY_TYPES:
                        raise ProtoParseError(
                            f"{field_spec.file}:{field_spec.line}: invalid map key type {key_type!r}"
                        )
                    value_type = field_spec.map_value or ""
                    kind, resolved = _resolve_type_name(
                        value_type,
                        proto.package,
                        message_names,
                        enum_names,
                        filename=field_spec.file,
                        line=field_spec.line,
                    )
                    field_spec.kind = "map"
                    field_spec.resolved_type = f"map<{key_type}, {resolved}>"
                    field_spec.map_key = key_type
                    field_spec.map_value = resolved
                    field_spec.map_value_kind = kind
                    continue
                kind, resolved = _resolve_type_name(
                    field_spec.type_name,
                    proto.package,
                    message_names,
                    enum_names,
                    filename=field_spec.file,
                    line=field_spec.line,
                )
                field_spec.kind = kind
                field_spec.resolved_type = resolved
        for extension in proto.extensions:
            kind, resolved = _resolve_type_name(
                extension.type_name,
                proto.package,
                message_names,
                enum_names,
                filename=extension.file,
                line=extension.line,
            )
            extension.kind = kind
            extension.resolved_type = resolved
            all_extensions.append(extension)
    return messages, enums, all_extensions


def parse_proto_text(text: str, filename: str = "<string>", *, resolve: bool = False) -> ProtoFile:
    proto = _Parser(text, filename).parse()
    if resolve:
        _resolve_files([proto])
    return proto


def parse_proto_file(path: Path, *, filename: str | None = None) -> ProtoFile:
    text = path.read_text(encoding="utf-8")
    return _Parser(text, filename or path.name).parse()


def load_proto_model(spec_root: Path) -> ProtoModel:
    root = spec_root.resolve()
    proto_root = root / "proto" / "shidou" / "v1"
    files: list[ProtoFile] = []
    for path in sorted(proto_root.glob("*.proto")):
        relative = path.relative_to(root).as_posix()
        files.append(parse_proto_file(path, filename=relative))
    messages, enums, extensions = _resolve_files(files)
    return ProtoModel(
        files=files,
        messages=messages,
        enums=enums,
        extensions=extensions,
        files_by_name={proto.name: proto for proto in files},
    )
