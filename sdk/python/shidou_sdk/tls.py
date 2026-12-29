"""TLS 1.3 transport trust: leaf pinning, ``Shidou Device CA`` chains and dev TOFU."""

from __future__ import annotations

import calendar
import hashlib
import hmac
import json
import os
import re
import socket
import ssl
import tempfile
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .errors import SdkError, TlsPinError

_HEX64 = re.compile(r"^[0-9a-f]{64}$")
DEVICE_CA_CN = "Shidou Device CA"
_CA_CERT_MARKER = "-----BEGIN CERTIFICATE-----"
_CA_END_MARKER = "-----END CERTIFICATE-----"

# Public Shidou Device CA root certificate embedded for zero-config TLS 1.3
# verification of provisioned production gateways. No private key is shipped.
BUILTIN_DEVICE_CA_PEM = (
    "-----BEGIN CERTIFICATE-----\n"
    "MIIBfDCCASKgAwIBAgIUIm7D8cslovls0I6MAP3Dj5CKE+wwCgYIKoZIzj0EAwIw\n"
    "GzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTAgFw0yMDAxMDEwMDAwMDBaGA8y\n"
    "MDUwMDEwMTAwMDAwMFowGzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTBZMBMG\n"
    "ByqGSM49AgEGCCqGSM49AwEHA0IABAxObneNmc4dVn0jNCAJv3xxSMPm3JmKmLhr\n"
    "rXVLFoD924qCmssa3a5YeO09XowHswMPc2fj1d0/GCgb08o8cHGjQjBAMA8GA1Ud\n"
    "EwEB/wQFMAMBAf8wDgYDVR0PAQH/BAQDAgKEMB0GA1UdDgQWBBSEGapgebqpKJQk\n"
    "vfaogPTBa2wDAjAKBggqhkjOPQQDAgNIADBFAiBJECw8c6VwEut7vlBqJzMPEo3X\n"
    "86BxsX4+HXNfL8gIrgIhAJF8k33EZVZbhJeL6ZAasUPWTSJ+BSExlkWHYeff9xKb\n"
    "-----END CERTIFICATE-----\n"
)


def default_device_ca_pem() -> str:
    """Return the built-in public ``Shidou Device CA`` PEM certificate."""
    return BUILTIN_DEVICE_CA_PEM

_OID_ECDSA_SHA256 = bytes.fromhex("2a8648ce3d040302")
_OID_ECDSA_SHA384 = bytes.fromhex("2a8648ce3d040303")
_OID_EC_PUBLIC_KEY = bytes.fromhex("2a8648ce3d0201")
_OID_P256 = bytes.fromhex("2a8648ce3d030107")
_OID_P384 = bytes.fromhex("2b81040022")
_OID_COMMON_NAME = bytes.fromhex("550403")
_OID_BASIC_CONSTRAINTS = bytes.fromhex("551d13")


def normalize_fingerprint(value: str) -> str:
    text = value.strip().lower()
    if text.startswith("sha256:"):
        text = text[len("sha256:") :]
    text = text.replace(":", "").replace(" ", "").replace("-", "")
    if not _HEX64.match(text):
        raise TlsPinError("certificate fingerprint must be a SHA-256 hex digest")
    return text


def fingerprint_from_der(der: bytes) -> str:
    return hashlib.sha256(der).hexdigest()


def pem_to_der_blocks(raw: bytes) -> list[bytes]:
    blocks: list[bytes] = []
    text = raw.decode("ascii", errors="ignore")
    start = 0
    while True:
        begin = text.find(_CA_CERT_MARKER, start)
        if begin < 0:
            break
        end = text.find(_CA_END_MARKER, begin)
        if end < 0:
            break
        block = text[begin : end + len(_CA_END_MARKER)]
        try:
            blocks.append(ssl.PEM_cert_to_DER_cert(block))
        except Exception:  # pragma: no cover - ssl raises ValueError variants
            pass
        start = end + len(_CA_END_MARKER)
    return blocks


def load_certificate_der(cert_path: str | Path) -> bytes:
    path = Path(cert_path)
    try:
        raw = path.read_bytes()
    except OSError as exc:
        raise TlsPinError(f"cannot read certificate pin source {path}: {exc}") from exc
    blocks = pem_to_der_blocks(raw)
    if blocks:
        return blocks[0]
    if _CA_CERT_MARKER.encode() in raw:
        raise TlsPinError(f"malformed PEM certificate in {path}")
    if not raw:
        raise TlsPinError(f"empty certificate file {path}")
    return raw


def load_certificate_chain(cert_path: str | Path) -> list[bytes]:
    path = Path(cert_path)
    try:
        raw = path.read_bytes()
    except OSError as exc:
        raise TlsPinError(f"cannot read certificate {path}: {exc}") from exc
    blocks = pem_to_der_blocks(raw)
    if blocks:
        return blocks
    if _CA_CERT_MARKER.encode() in raw:
        raise TlsPinError(f"malformed PEM certificate in {path}")
    if not raw:
        raise TlsPinError(f"empty certificate file {path}")
    return [raw]


# ---------------------------------------------------------------------------
# Minimal DER / X.509 inspection
# ---------------------------------------------------------------------------


class _Tlv:
    __slots__ = ("tag", "value", "raw")

    def __init__(self, tag: int, value: bytes, raw: bytes) -> None:
        self.tag = tag
        self.value = value
        self.raw = raw


def _read_tlv(data: bytes, offset: int) -> tuple[_Tlv, int]:
    if offset + 2 > len(data):
        raise TlsPinError("truncated DER certificate")
    start = offset
    tag = data[offset]
    offset += 1
    first = data[offset]
    offset += 1
    if first & 0x80:
        count = first & 0x7F
        if count == 0 or count > 4 or offset + count > len(data):
            raise TlsPinError("unsupported DER length in certificate")
        length = 0
        for _ in range(count):
            length = (length << 8) | data[offset]
            offset += 1
    else:
        length = first
    end = offset + length
    if end > len(data):
        raise TlsPinError("truncated DER certificate value")
    return _Tlv(tag, data[offset:end], data[start:end]), end


def _children(tlv: _Tlv) -> list[_Tlv]:
    out: list[_Tlv] = []
    pos = 0
    while pos < len(tlv.value):
        child, pos = _read_tlv(tlv.value, pos)
        out.append(child)
    return out


def _decode_dir_string(tlv: _Tlv) -> str:
    if tlv.tag == 0x1E:  # BMPString
        return tlv.value.decode("utf-16-be", errors="replace")
    return tlv.value.decode("utf-8", errors="replace")


def _name_cn(name_tlv: _Tlv) -> str:
    cn = ""
    for rdn in _children(name_tlv):
        if rdn.tag != 0x31:
            continue
        for atv in _children(rdn):
            if atv.tag != 0x30:
                continue
            parts = _children(atv)
            if len(parts) >= 2 and parts[0].tag == 0x06 and parts[0].value == _OID_COMMON_NAME:
                cn = _decode_dir_string(parts[1])
    return cn


def _asn1_time_epoch(tlv: _Tlv) -> int:
    text = tlv.value.decode("ascii", errors="replace").strip()
    if text.endswith("Z"):
        text = text[:-1]
    if tlv.tag == 0x17 and len(text) >= 12:
        year = int(text[0:2])
        year += 1900 if year >= 50 else 2000
        rest = text[2:]
    elif tlv.tag == 0x18 and len(text) >= 14:
        year = int(text[0:4])
        rest = text[4:]
    else:
        raise TlsPinError("unsupported certificate validity timestamp")
    try:
        tm = (
            year,
            int(rest[0:2]),
            int(rest[2:4]),
            int(rest[4:6]),
            int(rest[6:8]),
            int(rest[8:10]),
            0,
            0,
            0,
        )
        return int(calendar.timegm(tm))
    except (ValueError, OverflowError) as exc:
        raise TlsPinError("invalid certificate validity timestamp") from exc


@dataclass(frozen=True)
class ParsedCertificate:
    der: bytes
    tbs: bytes
    signature_algorithm: bytes
    signature: bytes
    issuer_raw: bytes
    subject_raw: bytes
    issuer_cn: str
    subject_cn: str
    not_before: int
    not_after: int
    spki_algorithm: bytes
    spki_curve: bytes
    public_key_bits: bytes
    is_ca: bool = False

    @property
    def self_issued(self) -> bool:
        return self.issuer_raw == self.subject_raw


def parse_certificate(der: bytes) -> ParsedCertificate:
    cert, end = _read_tlv(der, 0)
    if cert.tag != 0x30 or end != len(der):
        raise TlsPinError("certificate is not a single DER SEQUENCE")
    top = _children(cert)
    if len(top) < 3 or top[0].tag != 0x30 or top[1].tag != 0x30 or top[2].tag != 0x03:
        raise TlsPinError("malformed X.509 certificate structure")
    tbs_raw = top[0].raw
    sig_alg_children = _children(top[1])
    if not sig_alg_children or sig_alg_children[0].tag != 0x06:
        raise TlsPinError("malformed certificate signature algorithm")
    sig_alg = sig_alg_children[0].value
    sig_bits = top[2].value
    if not sig_bits:
        raise TlsPinError("malformed certificate signature")
    signature = sig_bits[1:]

    tbs = _children(top[0])
    index = 0
    if tbs and tbs[0].tag == 0xA0:
        index = 1
    if len(tbs) < index + 6:
        raise TlsPinError("truncated TBSCertificate")
    issuer = tbs[index + 2]
    validity = tbs[index + 3]
    subject = tbs[index + 4]
    spki = tbs[index + 5]
    times = _children(validity)
    if len(times) < 2:
        raise TlsPinError("malformed certificate validity")
    not_before = _asn1_time_epoch(times[0])
    not_after = _asn1_time_epoch(times[1])

    spki_parts = _children(spki)
    if len(spki_parts) < 2 or spki_parts[0].tag != 0x30 or spki_parts[1].tag != 0x03:
        raise TlsPinError("malformed SubjectPublicKeyInfo")
    alg_parts = _children(spki_parts[0])
    if not alg_parts or alg_parts[0].tag != 0x06:
        raise TlsPinError("malformed subject public key algorithm")
    spki_algorithm = alg_parts[0].value
    spki_curve = alg_parts[1].value if len(alg_parts) > 1 and alg_parts[1].tag == 0x06 else b""
    key_bits = spki_parts[1].value[1:] if spki_parts[1].value else b""
    is_ca = False
    for extra in tbs[index + 6 :]:
        if extra.tag != 0xA3:
            continue
        try:
            ext_seq, _ = _read_tlv(extra.value, 0)
        except TlsPinError:
            continue
        if ext_seq.tag != 0x30:
            continue
        for extension in _children(ext_seq):
            if extension.tag != 0x30:
                continue
            ext_parts = _children(extension)
            if (
                len(ext_parts) < 2
                or ext_parts[0].tag != 0x06
                or ext_parts[0].value != _OID_BASIC_CONSTRAINTS
            ):
                continue
            value_tlv = next((part for part in ext_parts if part.tag == 0x04), None)
            if value_tlv is None:
                continue
            try:
                bc, _ = _read_tlv(value_tlv.value, 0)
            except TlsPinError:
                continue
            if bc.tag != 0x30:
                continue
            bc_parts = _children(bc)
            if bc_parts and bc_parts[0].tag == 0x01 and bc_parts[0].value:
                is_ca = bc_parts[0].value[0] != 0
    return ParsedCertificate(
        der=der,
        tbs=tbs_raw,
        signature_algorithm=sig_alg,
        signature=signature,
        issuer_raw=issuer.raw,
        subject_raw=subject.raw,
        issuer_cn=_name_cn(issuer),
        subject_cn=_name_cn(subject),
        not_before=not_before,
        not_after=not_after,
        spki_algorithm=spki_algorithm,
        spki_curve=spki_curve,
        public_key_bits=key_bits,
        is_ca=is_ca,
    )


# ---------------------------------------------------------------------------
# Pure-Python ECDSA verification for self-signed leaf validation
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class _Curve:
    p: int
    a: int
    b: int
    n: int
    gx: int
    gy: int


_P256 = _Curve(
    p=0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFF,
    a=0xFFFFFFFF00000001000000000000000000000000FFFFFFFFFFFFFFFFFFFFFFFC,
    b=0x5AC635D8AA3A93E7B3EBBD55769886BC651D06B0CC53B0F63BCE3C3E27D2604B,
    n=0xFFFFFFFF00000000FFFFFFFFFFFFFFFFBCE6FAADA7179E84F3B9CAC2FC632551,
    gx=0x6B17D1F2E12C4247F8BCE6E563A440F277037D812DEB33A0F4A13945D898C296,
    gy=0x4FE342E2FE1A7F9B8EE7EB4A7C0F9E162BCE33576B315ECECBB6406837BF51F5,
)
_P384 = _Curve(
    p=0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFEFFFFFFFF0000000000000000FFFFFFFF,
    a=0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFEFFFFFFFF0000000000000000FFFFFFFC,
    b=0xB3312FA7E23EE7E4988E056BE3F82D19181D9C6EFE8141120314088F5013875AC656398D8A2ED19D2A85C8EDD3EC2AEF,
    n=0xFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFFC7634D81F4372DDF581A0DB248B0A77AECEC196ACCC52973,
    gx=0xAA87CA22BE8B05378EB1C71EF320AD746E1D3B628BA79B9859F741E082542A385502F25DBF55296C3A545E3872760AB7,
    gy=0x3617DE4A96262C6F5D9E98BF9292DC29F8F41DBD289A147CE9DA3113B5F0B8C00A60B1CE1D7E819D7A431D7C90EA0E5F,
)


def _point_add(curve: _Curve, p1: tuple[int, int] | None, p2: tuple[int, int] | None):
    if p1 is None:
        return p2
    if p2 is None:
        return p1
    x1, y1 = p1
    x2, y2 = p2
    if x1 == x2 and (y1 + y2) % curve.p == 0:
        return None
    if p1 == p2:
        lam = (3 * x1 * x1 + curve.a) * pow(2 * y1, -1, curve.p) % curve.p
    else:
        lam = (y2 - y1) * pow(x2 - x1, -1, curve.p) % curve.p
    x3 = (lam * lam - x1 - x2) % curve.p
    y3 = (lam * (x1 - x3) - y1) % curve.p
    return (x3, y3)


def _scalar_mul(curve: _Curve, k: int, point: tuple[int, int]):
    result = None
    addend: tuple[int, int] | None = point
    while k:
        if k & 1:
            result = _point_add(curve, result, addend)
        addend = _point_add(curve, addend, addend)
        k >>= 1
    return result


def _der_ecdsa_signature(raw: bytes) -> tuple[int, int]:
    seq, end = _read_tlv(raw, 0)
    if seq.tag != 0x30 or end != len(raw):
        raise TlsPinError("malformed ECDSA signature")
    parts = _children(seq)
    if len(parts) != 2 or parts[0].tag != 0x02 or parts[1].tag != 0x02:
        raise TlsPinError("malformed ECDSA signature")
    r = int.from_bytes(parts[0].value, "big")
    s = int.from_bytes(parts[1].value, "big")
    return r, s


def _ecdsa_verify(
    curve: _Curve, hash_name: str, pub_point: bytes, message: bytes, der_sig: bytes
) -> bool:
    if len(pub_point) != 1 + 2 * ((curve.p.bit_length() + 7) // 8) or pub_point[0] != 0x04:
        return False
    size = (curve.p.bit_length() + 7) // 8
    qx = int.from_bytes(pub_point[1 : 1 + size], "big")
    qy = int.from_bytes(pub_point[1 + size :], "big")
    if not (0 <= qx < curve.p and 0 <= qy < curve.p):
        return False
    if (qy * qy - (qx * qx * qx + curve.a * qx + curve.b)) % curve.p != 0:
        return False
    try:
        r, s = _der_ecdsa_signature(der_sig)
    except TlsPinError:
        return False
    if not (1 <= r < curve.n and 1 <= s < curve.n):
        return False
    digest = hashlib.new(hash_name, message).digest()
    z = int.from_bytes(digest, "big")
    w = pow(s, -1, curve.n)
    u1 = (z * w) % curve.n
    u2 = (r * w) % curve.n
    point = _point_add(
        curve,
        _scalar_mul(curve, u1, (curve.gx, curve.gy)),
        _scalar_mul(curve, u2, (qx, qy)),
    )
    if point is None:
        return False
    return point[0] % curve.n == r


def _verify_signature(parsed: ParsedCertificate, issuer: ParsedCertificate) -> bool:
    if parsed.spki_algorithm != _OID_EC_PUBLIC_KEY or issuer.spki_algorithm != _OID_EC_PUBLIC_KEY:
        return False
    if issuer.spki_curve == _OID_P256:
        curve = _P256
    elif issuer.spki_curve == _OID_P384:
        curve = _P384
    else:
        return False
    if parsed.signature_algorithm == _OID_ECDSA_SHA256:
        hash_name = "sha256"
    elif parsed.signature_algorithm == _OID_ECDSA_SHA384:
        hash_name = "sha384"
    else:
        return False
    return _ecdsa_verify(curve, hash_name, issuer.public_key_bits, parsed.tbs, parsed.signature)


def _ensure_current_validity(parsed: ParsedCertificate, label: str) -> None:
    now = int(time.time())
    if now < parsed.not_before or now > parsed.not_after:
        raise TlsPinError(f"{label} certificate is outside its validity window")


def validate_self_signed_certificate(der: bytes) -> ParsedCertificate:
    parsed = parse_certificate(der)
    if not parsed.self_issued:
        raise TlsPinError("gateway certificate is not self-signed and no Shidou Device CA was provided")
    _ensure_current_validity(parsed, "gateway")
    if not parsed.subject_cn:
        raise TlsPinError("gateway certificate is missing a subject CN")
    if not _verify_signature(parsed, parsed):
        raise TlsPinError("gateway self-signed certificate signature is invalid")
    return parsed


# ---------------------------------------------------------------------------
# TOFU pin store (``sn -> cert_sha256``)
# ---------------------------------------------------------------------------

_TOFU_LOCK = threading.Lock()


def default_tofu_store(cache_dir: str | Path | None = None, explicit: str | Path | None = None) -> Path:
    if explicit:
        return Path(explicit)
    env_store = os.environ.get("SHIDOU_TOFU_STORE", "").strip() or os.environ.get(
        "SHIDOU_KNOWN_HOSTS", ""
    ).strip()
    if env_store:
        return Path(env_store)
    if cache_dir:
        return Path(cache_dir) / "tofu_pins.json"
    env_cache = os.environ.get("SHIDOU_CACHE_DIR", "").strip()
    if env_cache:
        return Path(env_cache) / "tofu_pins.json"
    if os.name == "nt":
        base = os.environ.get("LOCALAPPDATA") or os.environ.get("USERPROFILE") or ""
        if base:
            return Path(base) / ".cache" / "shidou" / "tofu_pins.json"
    else:
        base = os.environ.get("XDG_CACHE_HOME") or (
            os.path.join(os.environ.get("HOME", ""), ".cache") if os.environ.get("HOME") else ""
        )
        if base:
            return Path(base) / "shidou" / "tofu_pins.json"
    return Path(tempfile.gettempdir()) / "shidou-cache" / "tofu_pins.json"


def _load_pins(path: Path) -> dict[str, str]:
    if not path.exists():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise TlsPinError(f"cannot read TOFU pin store {path}: {exc}") from exc
    if not isinstance(data, dict) or data.get("version") != 1 or not isinstance(data.get("pins"), dict):
        raise TlsPinError(f"malformed TOFU pin store {path}")
    pins: dict[str, str] = {}
    for key, value in data["pins"].items():
        if not isinstance(key, str) or not isinstance(value, str) or not _HEX64.match(value.lower()):
            raise TlsPinError(f"malformed TOFU pin entry in {path}")
        pins[key] = value.lower()
    return pins


def _store_pin(path: Path, sn: str, digest: str) -> None:
    pins = _load_pins(path)
    pins[sn] = digest
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps({"version": 1, "pins": pins}, sort_keys=True, indent=2) + "\n"
    fd, temp_name = tempfile.mkstemp(prefix=".tofu-", dir=str(path.parent))
    try:
        os.chmod(temp_name, 0o600)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, path)
    except BaseException:
        try:
            os.unlink(temp_name)
        except OSError:
            pass
        raise


def verify_or_store_tofu(store_path: Path, sn: str, der: bytes) -> str:
    digest = fingerprint_from_der(der)
    with _TOFU_LOCK:
        pins = _load_pins(store_path)
        existing = pins.get(sn)
        if existing is not None:
            if not hmac.compare_digest(existing, digest):
                raise TlsPinError(
                    f"TOFU pinned fingerprint mismatch for sn {sn}: expected {existing}, got {digest}"
                )
            return digest
        try:
            _store_pin(store_path, sn, digest)
        except OSError as exc:
            raise TlsPinError(f"cannot persist TOFU pin store {store_path}: {exc}") from exc
    return digest


# ---------------------------------------------------------------------------
# Trust configuration and TLS handshake
# ---------------------------------------------------------------------------


def _validate_device_ca_der(ca_der: bytes, source_label: str) -> bytes:
    try:
        parsed = parse_certificate(ca_der)
    except TlsPinError as exc:
        raise TlsPinError(f"invalid device CA certificate {source_label}: {exc}") from exc
    if parsed.subject_cn != DEVICE_CA_CN:
        raise TlsPinError(
            f"device CA certificate {source_label} CN must be '{DEVICE_CA_CN}', got '{parsed.subject_cn}'"
        )
    _ensure_current_validity(parsed, "device CA")
    if not parsed.self_issued:
        raise TlsPinError(f"device CA certificate {source_label} is not self-issued")
    if not parsed.is_ca:
        raise TlsPinError(f"device CA certificate {source_label} is not marked CA:TRUE")
    if not _verify_signature(parsed, parsed):
        raise TlsPinError(f"device CA certificate {source_label} self-signature is invalid")
    return ca_der


@dataclass(frozen=True)
class TlsConfig:
    pin: str = ""
    mode: str = "pin"
    device_ca_der: bytes = b""
    device_ca_pem: str = ""
    allow_dev_tofu: bool = False
    tofu_store: str = ""

    @classmethod
    def from_options(
        cls,
        cert_path: str | Path | None,
        cert_fingerprint: str = "",
        *,
        device_ca: str | Path | None = None,
        ca_cert: str | Path | None = None,
        tofu: bool = False,
        tofu_store: str | Path | None = None,
        cache_dir: str | Path | None = None,
        allow_dev_tofu: bool = False,
    ) -> "TlsConfig":
        ca_path = device_ca or ca_cert
        if cert_fingerprint:
            return cls(pin=normalize_fingerprint(cert_fingerprint), mode="pin")
        if cert_path:
            return cls(pin=fingerprint_from_der(load_certificate_der(cert_path)), mode="pin")
        store = str(default_tofu_store(cache_dir=cache_dir, explicit=tofu_store))
        if ca_path:
            blocks = load_certificate_chain(ca_path)
            if not blocks:
                raise TlsPinError(f"device CA file {ca_path} contains no certificate")
            ca_der = _validate_device_ca_der(blocks[0], str(ca_path))
            return cls(
                mode="device_ca",
                device_ca_der=ca_der,
                device_ca_pem=ssl.DER_cert_to_PEM_cert(ca_der),
                allow_dev_tofu=bool(allow_dev_tofu),
                tofu_store=store,
            )
        if tofu:
            return cls(mode="tofu", tofu_store=store)
        builtin_pem = default_device_ca_pem().strip()
        if builtin_pem:
            blocks = pem_to_der_blocks(builtin_pem.encode("ascii"))
            if not blocks:
                raise TlsPinError("built-in Shidou Device CA contains no certificate")
            ca_der = _validate_device_ca_der(blocks[0], "built-in Shidou Device CA")
            return cls(
                mode="device_ca",
                device_ca_der=ca_der,
                device_ca_pem=ssl.DER_cert_to_PEM_cert(ca_der),
                allow_dev_tofu=True,
                tofu_store=store,
            )
        return cls(mode="auto", allow_dev_tofu=True, tofu_store=store)

    def matches(self, der: bytes) -> bool:
        if not self.pin:
            return False
        return hmac.compare_digest(self.pin, fingerprint_from_der(der))


@dataclass
class _TrustOutcome:
    leaf_der: bytes
    leaf_cn: str
    trust_kind: str  # pin | device_ca | self_signed
    fallback_allowed: bool
    tofu_store: str


_TRUST_OUTCOMES: dict[int, _TrustOutcome] = {}
_TRUST_LOCK = threading.Lock()


def _pinned_context() -> ssl.SSLContext:
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.minimum_version = ssl.TLSVersion.TLSv1_3
    context.maximum_version = ssl.TLSVersion.TLSv1_3
    context.check_hostname = False
    context.verify_mode = ssl.CERT_NONE
    try:
        context.set_ciphers("TLS_AES_256_GCM_SHA384:TLS_CHACHA20_POLY1305_SHA256")
    except ssl.SSLError:
        pass
    return context


def _ca_context(ca_pem: str) -> ssl.SSLContext:
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    context.minimum_version = ssl.TLSVersion.TLSv1_3
    context.maximum_version = ssl.TLSVersion.TLSv1_3
    context.check_hostname = False
    context.verify_mode = ssl.CERT_REQUIRED
    try:
        context.set_ciphers("TLS_AES_256_GCM_SHA384:TLS_CHACHA20_POLY1305_SHA256")
    except ssl.SSLError:
        pass
    context.load_verify_locations(cadata=ca_pem)
    return context


def _tcp_connect(host: str, port: int, timeout_s: float) -> socket.socket:
    raw = socket.create_connection((host, int(port)), timeout=timeout_s)
    raw.settimeout(timeout_s)
    return raw


def _wrap(
    raw: socket.socket,
    context: ssl.SSLContext,
    host: str,
    port: int,
) -> ssl.SSLSocket:
    try:
        conn = context.wrap_socket(raw, server_hostname="shidou-device.local")
    except ssl.SSLError as exc:
        raise TlsPinError(f"TLS 1.3 handshake with {host}:{port} failed: {exc}") from exc
    if conn.version() != "TLSv1.3":
        version = conn.version()
        conn.close()
        raise TlsPinError(f"gateway negotiated {version or 'unknown'} instead of TLSv1.3")
    return conn


def _remember(conn: ssl.SSLSocket, outcome: _TrustOutcome) -> None:
    with _TRUST_LOCK:
        _TRUST_OUTCOMES[id(conn)] = outcome


def _take_outcome(conn: Any) -> _TrustOutcome:
    with _TRUST_LOCK:
        outcome = _TRUST_OUTCOMES.pop(id(conn), None)
    if outcome is None:
        raise TlsPinError("gateway TLS peer identity was not recorded for this connection")
    return outcome


def open_pinned_socket(
    host: str,
    port: int,
    tls: TlsConfig,
    timeout_s: float,
) -> ssl.SSLSocket:
    if tls.mode == "pin":
        return _open_pinned(host, port, tls, timeout_s)
    if tls.mode == "device_ca":
        return _open_device_ca(host, port, tls, timeout_s)
    if tls.mode in ("tofu", "auto"):
        return _open_self_signed(host, port, tls, timeout_s)
    raise TlsPinError(f"unsupported TLS trust mode {tls.mode!r}")


def _open_pinned(host: str, port: int, tls: TlsConfig, timeout_s: float) -> ssl.SSLSocket:
    raw = _tcp_connect(host, port, timeout_s)
    conn: ssl.SSLSocket | None = None
    try:
        conn = _wrap(raw, _pinned_context(), host, port)
        der = conn.getpeercert(binary_form=True)
        if not der or not tls.matches(der):
            conn.close()
            raise TlsPinError("gateway certificate fingerprint does not match the configured pin")
        parsed = parse_certificate(der)
        _remember(
            conn,
            _TrustOutcome(
                leaf_der=der,
                leaf_cn=parsed.subject_cn,
                trust_kind="pin",
                fallback_allowed=False,
                tofu_store="",
            ),
        )
        return conn
    except BaseException:
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass
        try:
            raw.close()
        except OSError:
            pass
        raise


def _open_device_ca(host: str, port: int, tls: TlsConfig, timeout_s: float) -> ssl.SSLSocket:
    raw = _tcp_connect(host, port, timeout_s)
    conn: ssl.SSLSocket | None = None
    try:
        context = _ca_context(tls.device_ca_pem)
        try:
            conn = context.wrap_socket(raw, server_hostname="shidou-device.local")
        except ssl.SSLError as exc:
            try:
                raw.close()
            except OSError:
                pass
            if not tls.allow_dev_tofu:
                raise TlsPinError(
                    f"gateway certificate chain verification against '{DEVICE_CA_CN}' failed: {exc}"
                ) from exc
            # Dev boards without factory provisioning present a self-signed leaf; retry without
            # chain verification, validate the self-signature, and require profile=dev + TOFU.
            return _open_self_signed(
                host,
                port,
                TlsConfig(mode="tofu", tofu_store=tls.tofu_store, allow_dev_tofu=True),
                timeout_s,
                trust_kind_override="self_signed",
                fallback_allowed=True,
                ca_failure=exc,
            )
        if conn.version() != "TLSv1.3":
            version = conn.version()
            conn.close()
            raise TlsPinError(f"gateway negotiated {version or 'unknown'} instead of TLSv1.3")
        der = conn.getpeercert(binary_form=True)
        if not der:
            conn.close()
            raise TlsPinError("gateway did not present a certificate")
        parsed = parse_certificate(der)
        _remember(
            conn,
            _TrustOutcome(
                leaf_der=der,
                leaf_cn=parsed.subject_cn,
                trust_kind="device_ca",
                fallback_allowed=False,
                tofu_store="",
            ),
        )
        return conn
    except BaseException:
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass
        try:
            raw.close()
        except OSError:
            pass
        raise


def _open_self_signed(
    host: str,
    port: int,
    tls: TlsConfig,
    timeout_s: float,
    *,
    trust_kind_override: str = "",
    fallback_allowed: bool = False,
    ca_failure: Exception | None = None,
) -> ssl.SSLSocket:
    try:
        raw = _tcp_connect(host, port, timeout_s)
    except OSError as exc:
        if ca_failure is not None:
            raise TlsPinError(
                f"gateway certificate chain verification against '{DEVICE_CA_CN}' failed: {ca_failure}"
            ) from ca_failure
        raise TlsPinError(f"cannot connect to {host}:{port}: {exc}") from exc
    conn: ssl.SSLSocket | None = None
    try:
        conn = _wrap(raw, _pinned_context(), host, port)
        der = conn.getpeercert(binary_form=True)
        if not der:
            conn.close()
            raise TlsPinError("gateway did not present a certificate")
        parsed = validate_self_signed_certificate(der)
        trust_kind = trust_kind_override or "self_signed"
        _remember(
            conn,
            _TrustOutcome(
                leaf_der=der,
                leaf_cn=parsed.subject_cn,
                trust_kind=trust_kind,
                fallback_allowed=fallback_allowed or tls.allow_dev_tofu,
                tofu_store=tls.tofu_store,
            ),
        )
        return conn
    except BaseException:
        if conn is not None:
            try:
                conn.close()
            except OSError:
                pass
        try:
            raw.close()
        except OSError:
            pass
        raise


def verify_handshake_identity(conn: ssl.SSLSocket, hello_ack: dict[str, Any]) -> None:
    outcome = _take_outcome(conn)
    if outcome.trust_kind == "pin":
        return
    ack_sn = hello_ack.get("sn")
    if not isinstance(ack_sn, str) or not ack_sn:
        raise TlsPinError("gateway hello_ack does not report a serial number")
    if outcome.leaf_cn != ack_sn:
        raise TlsPinError(
            f"gateway certificate CN mismatch: certificate CN '{outcome.leaf_cn}' "
            f"does not match handshake sn '{ack_sn}'"
        )
    if outcome.trust_kind == "device_ca":
        return
    profile = hello_ack.get("profile")
    if profile != "dev":
        raise TlsPinError(
            f"self-signed gateway certificate on profile {profile!r} is rejected; "
            f"provision a '{DEVICE_CA_CN}' chain or pin the certificate"
        )
    if not outcome.tofu_store:
        raise TlsPinError("TOFU pin store path is not configured")
    verify_or_store_tofu(Path(outcome.tofu_store), ack_sn, outcome.leaf_der)


def verify_https_peer(
    conn: ssl.SSLSocket,
    *,
    expected_sn: str = "",
    header_sn: str = "",
    header_profile: str = "",
) -> str:
    """Verifies the peer identity for HTTPS asset/download connections.

    Returns the resolved gateway serial number (empty when pin-only).
    """
    outcome = _take_outcome(conn)
    if outcome.trust_kind == "pin":
        return ""
    sn = expected_sn or header_sn
    if not sn:
        raise TlsPinError("gateway serial number is required to verify the TLS peer identity")
    if header_sn and header_sn != sn:
        raise TlsPinError(
            f"gateway certificate CN mismatch: expected sn '{sn}', response header reports '{header_sn}'"
        )
    if outcome.leaf_cn != sn:
        raise TlsPinError(
            f"gateway certificate CN mismatch: certificate CN '{outcome.leaf_cn}' does not match sn '{sn}'"
        )
    if outcome.trust_kind == "device_ca":
        return sn
    if header_profile != "dev":
        raise TlsPinError(
            f"self-signed gateway certificate on profile {header_profile or 'unknown'!r} is rejected"
        )
    if not outcome.tofu_store:
        raise TlsPinError("TOFU pin store path is not configured")
    verify_or_store_tofu(Path(outcome.tofu_store), sn, outcome.leaf_der)
    return sn


__all__ = [
    "BUILTIN_DEVICE_CA_PEM",
    "DEVICE_CA_CN",
    "SdkError",
    "TlsConfig",
    "default_device_ca_pem",
    "default_tofu_store",
    "fingerprint_from_der",
    "load_certificate_chain",
    "load_certificate_der",
    "normalize_fingerprint",
    "open_pinned_socket",
    "parse_certificate",
    "validate_self_signed_certificate",
    "verify_handshake_identity",
    "verify_https_peer",
    "verify_or_store_tofu",
]
