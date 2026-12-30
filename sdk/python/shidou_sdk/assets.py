"""Model asset discovery, verification, and content-addressed local cache."""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from urllib.parse import quote

from .errors import AssetError
from .tls import TlsConfig, open_pinned_socket, verify_https_peer

MAX_MANIFEST_BYTES = 4 * 1024 * 1024
MAX_RELATIVE_PATH_BYTES = 256
MAX_HEADER_BYTES = 64 * 1024
MARKER_FILENAME = ".shidou_assets_complete.json"
MARKER_VERSION = 1
_HEX64 = re.compile(r"^[0-9a-f]{64}$")


def normalize_sha256(value: Any) -> str | None:
    """规范化 SHA-256 摘要（剥离可选 ``sha256:`` 前缀并转小写，非法时返回 ``None``）。"""
    if not isinstance(value, str):
        return None
    text = value.strip().lower()
    if text.startswith("sha256:"):
        text = text[len("sha256:") :]
    return text if _HEX64.match(text) else None


def is_safe_relative_path(path: Any) -> bool:
    """校验资产清单中的相对路径是否安全（拒绝绝对路径、反斜杠及 ``..``）。"""
    if not isinstance(path, str) or not path or len(path.encode("utf-8")) > MAX_RELATIVE_PATH_BYTES:
        return False
    if path.startswith("/") or "\\" in path or "\0" in path or ":" in path:
        return False
    for segment in path.split("/"):
        if not segment or segment in (".", ".."):
            return False
        if any(ord(ch) < 0x20 or ord(ch) > 0x7E for ch in segment):
            return False
    return True


def compute_assets_sha256(files: dict[str, str]) -> str:
    """根据文件清单映射计算聚合 ``assets_sha256`` 摘要。"""
    hasher = hashlib.sha256()
    for path in sorted(files):
        hasher.update(f"{files[path]}  {path}\n".encode("utf-8"))
    return hasher.hexdigest()


@dataclass(frozen=True)
class AssetManifest:
    """模型资产清单（由网关 HTTPS ``:8443`` 下发并校验 SHA-256）。"""

    assets_sha256: str
    model_code: str
    variant: str
    files: dict[str, str]
    manifest_sha256: str
    raw: dict[str, Any]


@dataclass(frozen=True)
class AssetSyncResult:
    """模型资产同步与本地缓存结果。"""

    assets_sha256: str
    cache_hit: bool
    cache_path: str
    manifest: AssetManifest
    files_downloaded: int
    bytes_downloaded: int
    elapsed_ms: float
    model_code: str
    variant: str


def parse_manifest(raw_bytes: bytes, *, header_assets_sha256: str = "") -> AssetManifest:
    """解析并校验网关返回的模型资产 JSON 清单。"""
    if len(raw_bytes) > MAX_MANIFEST_BYTES:
        raise AssetError("asset manifest exceeds maximum size")
    try:
        data = json.loads(raw_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise AssetError(f"asset manifest is not valid UTF-8 JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise AssetError("asset manifest must be a JSON object")
    schema_version = data.get("schema_version")
    if isinstance(schema_version, bool) or schema_version != 1:
        raise AssetError("asset manifest schema_version must be 1")
    if data.get("algorithm") != "sha256":
        raise AssetError("asset manifest algorithm must be sha256")
    assets_sha256 = normalize_sha256(data.get("assets_sha256"))
    if assets_sha256 is None:
        raise AssetError("asset manifest assets_sha256 is not a SHA-256 digest")
    if not isinstance(data.get("model_code"), str) or not isinstance(data.get("variant"), str):
        raise AssetError("asset manifest model_code and variant must be strings")
    raw_files = data.get("files")
    if not isinstance(raw_files, dict):
        raise AssetError("asset manifest files must be an object")
    files: dict[str, str] = {}
    for rel_path, value in raw_files.items():
        if not is_safe_relative_path(rel_path):
            raise AssetError(f"asset manifest contains unsafe path: {rel_path!r}")
        digest = normalize_sha256(value)
        if digest is None:
            raise AssetError(f"asset manifest hash for {rel_path!r} is invalid")
        files[rel_path] = digest
    if compute_assets_sha256(files) != assets_sha256:
        raise AssetError("asset manifest aggregate assets_sha256 does not match its file list")
    if header_assets_sha256 and normalize_sha256(header_assets_sha256) != assets_sha256:
        raise AssetError("asset manifest hash does not match the served X-Shidou-Assets-Sha256 header")
    return AssetManifest(
        assets_sha256=assets_sha256,
        model_code=data["model_code"],
        variant=data["variant"],
        files=files,
        manifest_sha256=hashlib.sha256(raw_bytes).hexdigest(),
        raw=data,
    )


def _http_get(
    tls: TlsConfig,
    host: str,
    port: int,
    target: str,
    timeout_s: float,
    *,
    expected_sn: str = "",
    on_chunk: Any = None,
    max_bytes: int | None = None,
) -> tuple[int, dict[str, str], Any]:
    conn = open_pinned_socket(host, port, tls, timeout_s)
    try:
        conn.settimeout(timeout_s)
        request = (
            f"GET {target} HTTP/1.1\r\n"
            f"Host: {host}:{port}\r\n"
            "Accept: */*\r\n"
            "Connection: close\r\n"
            "\r\n"
        ).encode("ascii")
        conn.sendall(request)
        buffer = bytearray()
        while b"\r\n\r\n" not in buffer:
            chunk = conn.recv(4096)
            if not chunk:
                raise AssetError("truncated HTTP response from gateway")
            buffer.extend(chunk)
            if len(buffer) > MAX_HEADER_BYTES:
                raise AssetError("HTTP response headers exceed maximum size")
        head, rest = bytes(buffer).split(b"\r\n\r\n", 1)
        lines = head.decode("latin-1").split("\r\n")
        if not lines or not lines[0].startswith("HTTP/1.1 "):
            raise AssetError("malformed HTTP response status line")
        try:
            status = int(lines[0].split(" ", 2)[1])
        except (IndexError, ValueError) as exc:
            raise AssetError("malformed HTTP response status line") from exc
        headers: dict[str, str] = {}
        for line in lines[1:]:
            if ":" not in line:
                continue
            name, value = line.split(":", 1)
            headers[name.strip().lower()] = value.strip()
        verify_https_peer(
            conn,
            expected_sn=expected_sn,
            header_sn=headers.get("x-shidou-sn", ""),
            header_profile=headers.get("x-shidou-profile", ""),
        )
        if "transfer-encoding" in headers:
            raise AssetError("chunked HTTP responses are not supported by the asset client")
        content_length: int | None = None
        if "content-length" in headers:
            try:
                content_length = int(headers["content-length"])
            except ValueError as exc:
                raise AssetError("invalid Content-Length from gateway") from exc
            if content_length < 0:
                raise AssetError("invalid Content-Length from gateway")
        if on_chunk is not None and status == 200:
            if content_length is None:
                raise AssetError("asset response is missing Content-Length")
            received = 0
            if rest:
                piece = rest[:content_length]
                if piece:
                    on_chunk(piece)
                    received += len(piece)
            while received < content_length:
                chunk = conn.recv(min(65536, content_length - received))
                if not chunk:
                    raise AssetError("truncated asset download from gateway")
                on_chunk(chunk)
                received += len(chunk)
            if max_bytes is not None and received > max_bytes:
                raise AssetError("asset exceeds configured maximum size")
            return status, headers, received
        body = bytearray(rest)
        if content_length is not None:
            if len(body) > content_length:
                body = bytearray(body[:content_length])
            while len(body) < content_length:
                chunk = conn.recv(min(65536, content_length - len(body)))
                if not chunk:
                    raise AssetError("truncated HTTP response body from gateway")
                body.extend(chunk)
            return status, headers, bytes(body)
        while True:
            chunk = conn.recv(65536)
            if not chunk:
                break
            body.extend(chunk)
            if max_bytes is not None and len(body) > max_bytes:
                raise AssetError("HTTP response body exceeds maximum size")
        return status, headers, bytes(body)
    except TimeoutError:
        raise AssetError(f"timed out talking to gateway at {host}:{port}") from None
    finally:
        try:
            conn.close()
        except OSError:
            pass


def _raise_http_error(action: str, status: int, body: bytes) -> None:
    detail = ""
    code = ""
    try:
        parsed = json.loads(body.decode("utf-8"))
        if isinstance(parsed, dict):
            code = str(parsed.get("error") or "")
            current = parsed.get("current_assets_sha256")
            if current:
                detail = f" current_assets_sha256={current}"
    except (UnicodeDecodeError, json.JSONDecodeError):
        detail = " " + body[:200].decode("utf-8", errors="replace")
    error = AssetError(f"{action} failed with HTTP {status}{(' ' + code) if code else ''}{detail}")
    error.status = status
    error.code = code
    raise error


def _valid_cache_entry(entry_dir: Path, manifest: AssetManifest) -> bool:
    marker_path = entry_dir / MARKER_FILENAME
    try:
        if marker_path.stat().st_size > 16 * 1024 * 1024:
            return False
        marker = json.loads(marker_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError):
        return False
    if not isinstance(marker, dict):
        return False
    if marker.get("marker_version") != MARKER_VERSION:
        return False
    if marker.get("assets_sha256") != manifest.assets_sha256:
        return False
    if marker.get("manifest_sha256") != manifest.manifest_sha256:
        return False
    marker_files = marker.get("files")
    if not isinstance(marker_files, dict) or set(marker_files) != set(manifest.files):
        return False
    for rel_path, digest in manifest.files.items():
        info = marker_files.get(rel_path)
        if not isinstance(info, dict):
            return False
        if info.get("sha256") != digest:
            return False
        size = info.get("size")
        if isinstance(size, bool) or not isinstance(size, int) or size < 0:
            return False
        target = entry_dir / rel_path
        try:
            if not target.is_file() or target.stat().st_size != size:
                return False
        except OSError:
            return False
    return True


def _install_staging(staging: Path, entry: Path, manifest: AssetManifest) -> None:
    try:
        os.rename(staging, entry)
        return
    except OSError:
        pass
    if _valid_cache_entry(entry, manifest):
        shutil.rmtree(staging, ignore_errors=True)
        return
    trash = entry.parent / f".trash-{manifest.assets_sha256[:12]}-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    moved = False
    try:
        if entry.exists():
            os.rename(entry, trash)
            moved = True
    except OSError as exc:
        shutil.rmtree(staging, ignore_errors=True)
        raise AssetError(f"cannot replace invalid cache entry {entry}: {exc}") from exc
    try:
        os.rename(staging, entry)
    except OSError as exc:
        if moved:
            try:
                os.rename(trash, entry)
            except OSError:
                pass
        shutil.rmtree(staging, ignore_errors=True)
        raise AssetError(f"cannot install asset cache entry {entry}: {exc}") from exc
    if moved:
        shutil.rmtree(trash, ignore_errors=True)


def sync_model_assets(
    *,
    host: str,
    https_port: int,
    tls: TlsConfig,
    cache_dir: str | Path | None,
    timeout_s: float = 20.0,
    expected_sn: str | None = None,
) -> AssetSyncResult:
    """经 HTTPS ``:8443`` 同步模型资产并按 ``assets_sha256`` 原子写入本地缓存目录。"""
    if not cache_dir:
        raise AssetError("cache_dir is required to synchronize model assets")
    cache_root = Path(cache_dir)
    expected = (expected_sn or "").strip()
    started = time.perf_counter()
    status, headers, body = _http_get(
        tls,
        host,
        int(https_port),
        "/api/v1/assets/manifest",
        timeout_s,
        expected_sn=expected,
        max_bytes=MAX_MANIFEST_BYTES,
    )
    if not expected:
        expected = headers.get("x-shidou-sn", "").strip()
    if status != 200:
        _raise_http_error("asset manifest request", status, body if isinstance(body, bytes) else b"")
    manifest = parse_manifest(body, header_assets_sha256=headers.get("x-shidou-assets-sha256", ""))
    entry = cache_root / manifest.assets_sha256
    if _valid_cache_entry(entry, manifest):
        elapsed_ms = (time.perf_counter() - started) * 1000.0
        return AssetSyncResult(
            assets_sha256=manifest.assets_sha256,
            cache_hit=True,
            cache_path=str(entry),
            manifest=manifest,
            files_downloaded=0,
            bytes_downloaded=0,
            elapsed_ms=elapsed_ms,
            model_code=manifest.model_code,
            variant=manifest.variant,
        )

    try:
        cache_root.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise AssetError(f"cannot create asset cache directory {cache_root}: {exc}") from exc
    staging = cache_root / f".staging-{manifest.assets_sha256[:12]}-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    try:
        staging.mkdir(parents=True, exist_ok=False)
    except OSError as exc:
        raise AssetError(f"cannot create asset staging directory: {exc}") from exc

    files_downloaded = 0
    total_bytes = 0
    actual_files: dict[str, dict[str, Any]] = {}
    try:
        for rel_path in sorted(manifest.files):
            expected_sha = manifest.files[rel_path]
            target_path = staging.joinpath(*rel_path.split("/"))
            target_path.parent.mkdir(parents=True, exist_ok=True)
            hasher = hashlib.sha256()
            size_box = [0]

            # Open the destination before streaming so each response goes straight to disk.
            with open(target_path, "wb") as handle:

                def sink(chunk: bytes, _handle: Any = handle, _hasher: Any = hasher, _box: list[int] = size_box) -> None:
                    _handle.write(chunk)
                    _hasher.update(chunk)
                    _box[0] += len(chunk)

                target = f"/api/v1/assets/file/{manifest.assets_sha256}/{quote(rel_path, safe='')}"
                status, _headers, received = _http_get(
                    tls,
                    host,
                    int(https_port),
                    target,
                    timeout_s,
                    expected_sn=expected,
                    on_chunk=sink,
                    max_bytes=None,
                )
                if status != 200:
                    _raise_http_error(f"asset download {rel_path}", status, received if isinstance(received, bytes) else b"")
            actual_sha = hasher.hexdigest()
            if actual_sha != expected_sha:
                raise AssetError(
                    f"downloaded asset {rel_path} hash mismatch: expected {expected_sha}, got {actual_sha}"
                )
            if size_box[0] != received:
                raise AssetError(f"downloaded asset {rel_path} size mismatch")
            actual_files[rel_path] = {"sha256": actual_sha, "size": size_box[0]}
            total_bytes += size_box[0]
            files_downloaded += 1
        computed_aggregate = compute_assets_sha256({k: v["sha256"] for k, v in actual_files.items()})
        if computed_aggregate != manifest.assets_sha256:
            raise AssetError("downloaded asset set does not match manifest assets_sha256")
        marker = {
            "marker_version": MARKER_VERSION,
            "assets_sha256": manifest.assets_sha256,
            "manifest_sha256": manifest.manifest_sha256,
            "model_code": manifest.model_code,
            "variant": manifest.variant,
            "files": {key: actual_files[key] for key in sorted(actual_files)},
        }
        marker_path = staging / MARKER_FILENAME
        marker_path.write_text(json.dumps(marker, indent=2, sort_keys=True) + "\n", encoding="utf-8", newline="\n")
        _install_staging(staging, entry, manifest)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    elapsed_ms = (time.perf_counter() - started) * 1000.0
    return AssetSyncResult(
        assets_sha256=manifest.assets_sha256,
        cache_hit=False,
        cache_path=str(entry),
        manifest=manifest,
        files_downloaded=files_downloaded,
        bytes_downloaded=total_bytes,
        elapsed_ms=elapsed_ms,
        model_code=manifest.model_code,
        variant=manifest.variant,
    )
