//! Model asset discovery, verification and `assets_sha256`-keyed local cache.

use std::collections::{BTreeMap, HashMap};
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use ring::digest::{Context as Sha256Context, SHA256};

use crate::error::Error;
use crate::json::{self, Map, Number, Value};
use crate::tls::{self, TlsConfig};

const MAX_MANIFEST_BYTES: usize = 4 * 1024 * 1024;
const MAX_RELATIVE_PATH_BYTES: usize = 256;
const MAX_HEADER_BYTES: usize = 64 * 1024;
const MAX_MARKER_BYTES: u64 = 16 * 1024 * 1024;
const MARKER_FILENAME: &str = ".shidou_assets_complete.json";
const MARKER_VERSION: i64 = 1;

/// 模型资产清单（由网关 HTTPS `:8443` 下发并校验 SHA-256）。
#[derive(Clone, Debug, PartialEq)]
pub struct AssetManifest {
    pub assets_sha256: String,
    pub model_code: String,
    pub variant: String,
    pub files: BTreeMap<String, String>,
    pub manifest_sha256: String,
}

/// 模型资产同步与本地缓存结果。
#[derive(Clone, Debug)]
pub struct AssetSyncResult {
    pub assets_sha256: String,
    pub cache_hit: bool,
    pub cache_path: PathBuf,
    pub manifest: AssetManifest,
    pub files_downloaded: u64,
    pub bytes_downloaded: u64,
    pub elapsed_ms: f64,
    pub model_code: String,
    pub variant: String,
}

// ---------------------------------------------------------------------------
// Pure helpers
// ---------------------------------------------------------------------------

/// 规范化 SHA-256 摘要字符串（剥离可选 `sha256:` 前缀并转小写，非法时返回空串）。
pub fn normalize_sha256(value: &str) -> String {
    let mut text = value.trim().to_ascii_lowercase();
    if let Some(rest) = text.strip_prefix("sha256:") {
        text = rest.to_string();
    }
    if text.len() == 64 && text.chars().all(|c| c.is_ascii_hexdigit() && !c.is_ascii_uppercase()) {
        text
    } else {
        String::new()
    }
}

/// 根据文件清单映射计算聚合 `assets_sha256` 摘要。
pub fn compute_assets_sha256(files: &BTreeMap<String, String>) -> String {
    let mut payload = String::new();
    for (path, digest) in files {
        payload.push_str(digest);
        payload.push_str("  ");
        payload.push_str(path);
        payload.push('\n');
    }
    tls::sha256_hex(payload.as_bytes())
}

/// 校验资产清单中的相对路径是否安全（拒绝绝对路径、反斜杠及 `..`）。
pub fn is_safe_relative_path(path: &str) -> bool {
    if path.is_empty() || path.len() > MAX_RELATIVE_PATH_BYTES {
        return false;
    }
    if path.starts_with('/')
        || path.contains('\\')
        || path.contains('\0')
        || path.contains(':')
    {
        return false;
    }
    for segment in path.split('/') {
        if segment.is_empty() || segment == "." || segment == ".." {
            return false;
        }
        if segment.bytes().any(|b| !(0x20..=0x7E).contains(&b)) {
            return false;
        }
    }
    true
}

/// 对 URL 路径片段执行百分号编码。
pub fn url_encode_component(text: &str) -> String {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    let mut out = String::with_capacity(text.len() * 3);
    for byte in text.bytes() {
        let unreserved = byte.is_ascii_alphanumeric()
            || matches!(byte, b'-' | b'_' | b'.' | b'~');
        if unreserved {
            out.push(byte as char);
        } else {
            out.push('%');
            out.push(HEX[(byte >> 4) as usize] as char);
            out.push(HEX[(byte & 0x0F) as usize] as char);
        }
    }
    out
}

fn integer_value(value: &Value) -> Option<i64> {
    match value {
        Value::Number(Number::PosInt(raw)) => i64::try_from(*raw).ok(),
        Value::Number(Number::NegInt(raw)) => Some(*raw),
        _ => None,
    }
}

/// 解析并校验网关返回的 JSON 模型资产清单。
pub fn parse_manifest(raw_bytes: &[u8], header_assets_sha256: &str) -> Result<AssetManifest, Error> {
    if raw_bytes.len() > MAX_MANIFEST_BYTES {
        return Err(Error::Asset(
            "asset manifest exceeds maximum size".to_string(),
        ));
    }
    let data: Value = json::from_slice(raw_bytes)
        .map_err(|e| Error::Asset(format!("asset manifest is not valid UTF-8 JSON: {e}")))?;
    if !data.is_object() {
        return Err(Error::Asset(
            "asset manifest must be a JSON object".to_string(),
        ));
    }
    let schema_version = data
        .get("schema_version")
        .and_then(integer_value)
        .unwrap_or(-1);
    if schema_version != 1 {
        return Err(Error::Asset(
            "asset manifest schema_version must be 1".to_string(),
        ));
    }
    match data.get("algorithm").and_then(Value::as_str) {
        Some("sha256") => {}
        _ => {
            return Err(Error::Asset(
                "asset manifest algorithm must be sha256".to_string(),
            ))
        }
    }
    let assets_sha256 = data
        .get("assets_sha256")
        .and_then(Value::as_str)
        .map(normalize_sha256)
        .filter(|sha| !sha.is_empty())
        .ok_or_else(|| {
            Error::Asset("asset manifest assets_sha256 is not a SHA-256 digest".to_string())
        })?;
    let model_code = match data.get("model_code").and_then(Value::as_str) {
        Some(value) => value.to_string(),
        None => {
            return Err(Error::Asset(
                "asset manifest model_code and variant must be strings".to_string(),
            ))
        }
    };
    let variant = match data.get("variant").and_then(Value::as_str) {
        Some(value) => value.to_string(),
        None => {
            return Err(Error::Asset(
                "asset manifest model_code and variant must be strings".to_string(),
            ))
        }
    };
    let raw_files = match data.get("files").and_then(Value::as_object) {
        Some(files) => files,
        None => {
            return Err(Error::Asset(
                "asset manifest files must be an object".to_string(),
            ))
        }
    };
    let mut files = BTreeMap::new();
    for (rel_path, value) in raw_files {
        if !is_safe_relative_path(rel_path) {
            return Err(Error::Asset(format!(
                "asset manifest contains unsafe path: {rel_path}"
            )));
        }
        let digest = value
            .as_str()
            .map(normalize_sha256)
            .filter(|sha| !sha.is_empty())
            .ok_or_else(|| {
                Error::Asset(format!("asset manifest hash for {rel_path} is invalid"))
            })?;
        files.insert(rel_path.clone(), digest);
    }
    if compute_assets_sha256(&files) != assets_sha256 {
        return Err(Error::Asset(
            "asset manifest aggregate assets_sha256 does not match its file list".to_string(),
        ));
    }
    if !header_assets_sha256.is_empty()
        && normalize_sha256(header_assets_sha256) != assets_sha256
    {
        return Err(Error::Asset(
            "asset manifest hash does not match the served X-Shidou-Assets-Sha256 header"
                .to_string(),
        ));
    }
    Ok(AssetManifest {
        assets_sha256,
        model_code,
        variant,
        files,
        manifest_sha256: tls::sha256_hex(raw_bytes),
    })
}

// ---------------------------------------------------------------------------
// HTTPS client
// ---------------------------------------------------------------------------

struct HttpHead {
    status: i32,
    headers: HashMap<String, String>,
}

struct GetResponse {
    head: HttpHead,
    body: Vec<u8>,
}

fn timeout_asset(host: &str, port: u16) -> Error {
    Error::Asset(format!(
        "timed out talking to gateway at {host}:{port}"
    ))
}

fn map_stream_error(err: Error, host: &str, port: u16, prefix: &str) -> Error {
    match err {
        Error::TlsPin(_) => err,
        Error::Timeout(_) => timeout_asset(host, port),
        other => Error::Asset(format!("{prefix}: {}", other.message())),
    }
}

fn read_some(stream: &mut tls::TlsStream, buf: &mut [u8]) -> Result<usize, std::io::Error> {
    loop {
        match stream.read(buf) {
            Err(err) if err.kind() == std::io::ErrorKind::Interrupted => continue,
            other => return other,
        }
    }
}

fn read_exact_stream(
    stream: &mut tls::TlsStream,
    buf: &mut [u8],
    host: &str,
    port: u16,
    eof_message: &str,
) -> Result<(), Error> {
    let mut offset = 0usize;
    while offset < buf.len() {
        match read_some(stream, &mut buf[offset..]) {
            Ok(0) => return Err(Error::Asset(eof_message.to_string())),
            Ok(n) => offset += n,
            Err(err) => {
                let mapped = tls::map_stream_error(err, Duration::from_secs(5), "asset HTTP");
                return Err(match mapped {
                    Error::Timeout(_) => timeout_asset(host, port),
                    other => Error::Asset(other.message().to_string()),
                });
            }
        }
    }
    Ok(())
}

fn read_http_head(
    stream: &mut tls::TlsStream,
    host: &str,
    port: u16,
    timeout: Duration,
) -> Result<HttpHead, Error> {
    let mut raw: Vec<u8> = Vec::with_capacity(512);
    let mut byte = [0u8; 1];
    loop {
        if raw.len() >= MAX_HEADER_BYTES {
            return Err(Error::Asset(
                "HTTP response headers exceed maximum size".to_string(),
            ));
        }
        match read_some(stream, &mut byte) {
            Ok(0) => return Err(Error::Asset("truncated HTTP response from gateway".to_string())),
            Ok(_) => raw.push(byte[0]),
            Err(err) => {
                let mapped = tls::map_stream_error(err, timeout, "asset HTTP");
                return Err(match mapped {
                    Error::Timeout(_) => timeout_asset(host, port),
                    Error::TlsPin(pin) => Error::TlsPin(pin),
                    other => Error::Asset(other.message().to_string()),
                });
            }
        }
        if raw.len() >= 4 && &raw[raw.len() - 4..] == b"\r\n\r\n" {
            break;
        }
    }
    raw.truncate(raw.len() - 4);
    let text = String::from_utf8_lossy(&raw);
    let mut lines = text.split("\r\n");
    let status_line = lines
        .next()
        .ok_or_else(|| Error::Asset("malformed HTTP response status line".to_string()))?;
    if !status_line.starts_with("HTTP/1.1 ") {
        return Err(Error::Asset(
            "malformed HTTP response status line".to_string(),
        ));
    }
    let mut parts = status_line.splitn(3, ' ');
    let _version = parts.next();
    let status_text = parts
        .next()
        .ok_or_else(|| Error::Asset("malformed HTTP response status line".to_string()))?;
    let status = status_text
        .parse::<i32>()
        .map_err(|_| Error::Asset("malformed HTTP response status line".to_string()))?;
    let mut headers = HashMap::new();
    for line in lines {
        let Some((name, value)) = line.split_once(':') else {
            continue;
        };
        headers.insert(
            name.trim().to_ascii_lowercase(),
            value.trim().to_string(),
        );
    }
    if headers.contains_key("transfer-encoding") {
        return Err(Error::Asset(
            "chunked HTTP responses are not supported by the asset client".to_string(),
        ));
    }
    Ok(HttpHead { status, headers })
}

fn parse_content_length(head: &HttpHead) -> Result<Option<u64>, Error> {
    let Some(text) = head.headers.get("content-length") else {
        return Ok(None);
    };
    if text.is_empty() {
        return Err(Error::Asset(
            "invalid Content-Length from gateway".to_string(),
        ));
    }
    let mut value: u64 = 0;
    for byte in text.bytes() {
        if !byte.is_ascii_digit() {
            return Err(Error::Asset(
                "invalid Content-Length from gateway".to_string(),
            ));
        }
        value = value
            .checked_mul(10)
            .and_then(|v| v.checked_add((byte - b'0') as u64))
            .filter(|v| *v <= (1u64 << 50))
            .ok_or_else(|| Error::Asset("invalid Content-Length from gateway".to_string()))?;
    }
    Ok(Some(value))
}

fn read_body_bounded(
    stream: &mut tls::TlsStream,
    head: &HttpHead,
    host: &str,
    port: u16,
    timeout: Duration,
    max_bytes: usize,
) -> Result<Vec<u8>, Error> {
    if let Some(content_length) = parse_content_length(head)? {
        if content_length > max_bytes as u64 {
            return Err(Error::Asset(
                "HTTP response body exceeds maximum size".to_string(),
            ));
        }
        let mut body = vec![0u8; content_length as usize];
        if !body.is_empty() {
            read_exact_stream(
                stream,
                &mut body,
                host,
                port,
                "truncated HTTP response body from gateway",
            )?;
        }
        return Ok(body);
    }
    let mut body: Vec<u8> = Vec::new();
    let mut buffer = [0u8; 65536];
    loop {
        match read_some(stream, &mut buffer) {
            Ok(0) => break,
            Ok(n) => {
                if body.len() + n > max_bytes {
                    return Err(Error::Asset(
                        "HTTP response body exceeds maximum size".to_string(),
                    ));
                }
                body.extend_from_slice(&buffer[..n]);
            }
            Err(err) => {
                let mapped = tls::map_stream_error(err, timeout, "asset HTTP");
                return Err(match mapped {
                    Error::Timeout(_) => timeout_asset(host, port),
                    Error::TlsPin(pin) => Error::TlsPin(pin),
                    other => Error::Asset(other.message().to_string()),
                });
            }
        }
    }
    Ok(body)
}

fn raise_http_error(action: &str, status: i32, body: &[u8]) -> Error {
    let mut detail = String::new();
    let mut code = String::new();
    let parsed: Option<Value> = json::from_slice(body).ok();
    match parsed {
        Some(value) if value.is_object() => {
            if let Some(text) = value.get("error").and_then(Value::as_str) {
                code = text.to_string();
            }
            if let Some(text) = value.get("current_assets_sha256").and_then(Value::as_str) {
                detail = format!(" current_assets_sha256={text}");
            }
        }
        _ => {
            if !body.is_empty() {
                let snippet = String::from_utf8_lossy(&body[..body.len().min(200)]);
                detail = format!(" {snippet}");
            }
        }
    }
    let mut message = format!("{action} failed with HTTP {status}");
    if !code.is_empty() {
        message.push(' ');
        message.push_str(&code);
    }
    message.push_str(&detail);
    Error::Asset(message)
}

fn http_get(
    host: &str,
    port: u16,
    tls_config: &TlsConfig,
    expected_sn: &str,
    target: &str,
    timeout_s: f64,
    max_bytes: usize,
) -> Result<GetResponse, Error> {
    let timeout = Duration::from_secs_f64(timeout_s.max(0.001));
    let mut stream = tls::connect_stream(host, port, timeout, tls_config)
        .map_err(|err| map_stream_error(err, host, port, "HTTP request failed"))?;
    let request = format!(
        "GET {target} HTTP/1.1\r\nHost: {host}:{port}\r\nAccept: */*\r\nConnection: close\r\n\r\n"
    );
    let write_result = stream
        .write_all(request.as_bytes())
        .and_then(|_| stream.flush());
    if let Err(err) = write_result {
        let mapped = tls::map_stream_error(err, timeout, "asset HTTP");
        return Err(map_stream_error(mapped, host, port, "HTTP request failed"));
    }
    let head = read_http_head(&mut stream, host, port, timeout)?;
    let header_sn = head
        .headers
        .get("x-shidou-sn")
        .map(String::as_str)
        .unwrap_or("");
    let header_profile = head
        .headers
        .get("x-shidou-profile")
        .map(String::as_str)
        .unwrap_or("");
    tls_config.verify_https_peer(&stream.conn, expected_sn, header_sn, header_profile)?;
    if head.status != 200 {
        let body = read_body_bounded(&mut stream, &head, host, port, timeout, 65536)
            .unwrap_or_default();
        return Ok(GetResponse { head, body });
    }
    let body = read_body_bounded(&mut stream, &head, host, port, timeout, max_bytes)?;
    Ok(GetResponse { head, body })
}

fn download_file(
    host: &str,
    port: u16,
    tls_config: &TlsConfig,
    expected_sn: &str,
    target: &str,
    destination: &Path,
    expected_sha256: &str,
    timeout_s: f64,
) -> Result<u64, Error> {
    let timeout = Duration::from_secs_f64(timeout_s.max(0.001));
    let mut stream = tls::connect_stream(host, port, timeout, tls_config)
        .map_err(|err| map_stream_error(err, host, port, "asset download failed"))?;
    let request = format!(
        "GET {target} HTTP/1.1\r\nHost: {host}:{port}\r\nAccept: */*\r\nConnection: close\r\n\r\n"
    );
    let write_result = stream
        .write_all(request.as_bytes())
        .and_then(|_| stream.flush());
    if let Err(err) = write_result {
        let mapped = tls::map_stream_error(err, timeout, "asset HTTP");
        return Err(map_stream_error(mapped, host, port, "asset download failed"));
    }
    let head = read_http_head(&mut stream, host, port, timeout)?;
    let header_sn = head
        .headers
        .get("x-shidou-sn")
        .map(String::as_str)
        .unwrap_or("");
    let header_profile = head
        .headers
        .get("x-shidou-profile")
        .map(String::as_str)
        .unwrap_or("");
    tls_config.verify_https_peer(&stream.conn, expected_sn, header_sn, header_profile)?;
    let file_name = destination
        .file_name()
        .map(|name| name.to_string_lossy().into_owned())
        .unwrap_or_else(|| "asset".to_string());
    if head.status != 200 {
        let body = read_body_bounded(&mut stream, &head, host, port, timeout, 65536)
            .unwrap_or_default();
        return Err(raise_http_error(
            &format!("asset download {file_name}"),
            head.status,
            &body,
        ));
    }
    let content_length = parse_content_length(&head)?
        .ok_or_else(|| Error::Asset("asset response is missing Content-Length".to_string()))?;
    let mut file = File::create(destination).map_err(|err| {
        Error::Asset(format!(
            "cannot open asset staging file {}: {err}",
            destination.display()
        ))
    })?;
    let mut hasher = Sha256Context::new(&SHA256);
    let mut received: u64 = 0;
    let mut buffer = [0u8; 65536];
    while received < content_length {
        let want = ((content_length - received) as usize).min(buffer.len());
        read_exact_stream(
            &mut stream,
            &mut buffer[..want],
            host,
            port,
            "truncated asset download from gateway",
        )?;
        file.write_all(&buffer[..want]).map_err(|err| {
            Error::Asset(format!(
                "failed writing asset staging file {}: {err}",
                destination.display()
            ))
        })?;
        hasher.update(&buffer[..want]);
        received += want as u64;
    }
    drop(file);
    let actual_sha = hex::encode(hasher.finish().as_ref());
    if actual_sha != expected_sha256 {
        return Err(Error::Asset(format!(
            "downloaded asset {file_name} hash mismatch: expected {expected_sha256}, got {actual_sha}"
        )));
    }
    Ok(received)
}

// ---------------------------------------------------------------------------
// Cache validation and installation
// ---------------------------------------------------------------------------

fn valid_cache_entry(entry_dir: &Path, manifest: &AssetManifest) -> bool {
    let marker_path = entry_dir.join(MARKER_FILENAME);
    match fs::metadata(&marker_path) {
        Ok(metadata) if metadata.is_file() && metadata.len() <= MAX_MARKER_BYTES => {}
        _ => return false,
    }
    let marker_text = match fs::read(&marker_path) {
        Ok(bytes) => bytes,
        Err(_) => return false,
    };
    let marker: Value = match json::from_slice(&marker_text) {
        Ok(value) => value,
        Err(_) => return false,
    };
    if !marker.is_object() {
        return false;
    }
    let version = match marker.get("marker_version").and_then(integer_value) {
        Some(value) => value,
        None => return false,
    };
    if version != MARKER_VERSION {
        return false;
    }
    if marker.get("assets_sha256").and_then(Value::as_str) != Some(manifest.assets_sha256.as_str()) {
        return false;
    }
    if marker.get("manifest_sha256").and_then(Value::as_str)
        != Some(manifest.manifest_sha256.as_str())
    {
        return false;
    }
    let marker_files = match marker.get("files").and_then(Value::as_object) {
        Some(files) => files,
        None => return false,
    };
    if marker_files.len() != manifest.files.len() {
        return false;
    }
    for (rel_path, digest) in &manifest.files {
        let Some(Value::Object(info)) = marker_files.get(rel_path) else {
            return false;
        };
        if info.get("sha256").and_then(Value::as_str) != Some(digest.as_str()) {
            return false;
        }
        let size = match info.get("size").and_then(integer_value) {
            Some(value) if value >= 0 => value as u64,
            _ => return false,
        };
        let target = entry_dir.join(rel_path);
        match fs::metadata(&target) {
            Ok(metadata) if metadata.is_file() && metadata.len() == size => {}
            _ => return false,
        }
    }
    true
}

fn unique_suffix() -> String {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let sequence = COUNTER.fetch_add(1, Ordering::SeqCst);
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_nanos() as u64)
        .unwrap_or(0);
    format!("{}-{}-{:x}", std::process::id(), sequence, nanos)
}

fn install_staging(staging: &Path, entry: &Path, manifest: &AssetManifest) -> Result<(), Error> {
    if fs::rename(staging, entry).is_ok() {
        return Ok(());
    }
    if valid_cache_entry(entry, manifest) {
        let _ = fs::remove_dir_all(staging);
        return Ok(());
    }
    let trash = entry
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .join(format!(
            ".trash-{}-{}",
            &manifest.assets_sha256[..12],
            unique_suffix()
        ));
    let mut moved = false;
    if entry.exists() {
        if let Err(err) = fs::rename(entry, &trash) {
            let _ = fs::remove_dir_all(staging);
            return Err(Error::Asset(format!(
                "cannot replace invalid cache entry {}: {err}",
                entry.display()
            )));
        }
        moved = true;
    }
    if let Err(err) = fs::rename(staging, entry) {
        if moved {
            let _ = fs::rename(&trash, entry);
        }
        let _ = fs::remove_dir_all(staging);
        return Err(Error::Asset(format!(
            "cannot install asset cache entry {}: {err}",
            entry.display()
        )));
    }
    if moved {
        let _ = fs::remove_dir_all(&trash);
    }
    Ok(())
}

fn write_marker(
    staging: &Path,
    manifest: &AssetManifest,
    actual_hashes: &BTreeMap<String, String>,
    sizes: &BTreeMap<String, u64>,
) -> Result<(), Error> {
    let mut marker_files = Map::new();
    for (rel_path, digest) in actual_hashes {
        let size = sizes.get(rel_path).copied().unwrap_or(0);
        let mut info = Map::new();
        info.insert("sha256".to_string(), Value::String(digest.clone()));
        info.insert("size".to_string(), Value::from(size));
        marker_files.insert(rel_path.clone(), Value::Object(info));
    }
    let mut marker = Map::new();
    marker.insert(
        "marker_version".to_string(),
        Value::from(MARKER_VERSION),
    );
    marker.insert(
        "assets_sha256".to_string(),
        Value::String(manifest.assets_sha256.clone()),
    );
    marker.insert(
        "manifest_sha256".to_string(),
        Value::String(manifest.manifest_sha256.clone()),
    );
    marker.insert(
        "model_code".to_string(),
        Value::String(manifest.model_code.clone()),
    );
    marker.insert(
        "variant".to_string(),
        Value::String(manifest.variant.clone()),
    );
    marker.insert("files".to_string(), Value::Object(marker_files));
    let pretty = json::to_string_pretty(&Value::Object(marker))
        .map_err(|e| Error::Asset(format!("cannot write asset cache marker: {e}")))?;
    let text = format!("{pretty}\n");
    let marker_path = staging.join(MARKER_FILENAME);
    fs::write(&marker_path, text.as_bytes())
        .map_err(|e| Error::Asset(format!("cannot write asset cache marker: {e}")))?;
    Ok(())
}

/// Synchronizes model assets from the gateway HTTPS port into `cache_dir/<assets_sha256>`.
pub fn sync_model_assets(
    host: &str,
    https_port: u16,
    tls_config: &TlsConfig,
    cache_dir: &Path,
    timeout_s: f64,
) -> Result<AssetSyncResult, Error> {
    sync_model_assets_with_sn(host, https_port, tls_config, cache_dir, timeout_s, None)
}

/// Synchronizes model assets and verifies the gateway leaf identity against optional `expected_sn`.
pub fn sync_model_assets_with_sn(
    host: &str,
    https_port: u16,
    tls_config: &TlsConfig,
    cache_dir: &Path,
    timeout_s: f64,
    expected_sn: Option<&str>,
) -> Result<AssetSyncResult, Error> {
    if cache_dir.as_os_str().is_empty() {
        return Err(Error::Asset(
            "cache_dir is required to synchronize model assets".to_string(),
        ));
    }
    let started = Instant::now();
    let requested_sn = expected_sn.unwrap_or("").trim();
    let manifest_response = http_get(
        host,
        https_port,
        tls_config,
        requested_sn,
        "/api/v1/assets/manifest",
        timeout_s,
        MAX_MANIFEST_BYTES,
    )?;
    if manifest_response.head.status != 200 {
        return Err(raise_http_error(
            "asset manifest request",
            manifest_response.head.status,
            &manifest_response.body,
        ));
    }
    let header_sn = manifest_response
        .head
        .headers
        .get("x-shidou-sn")
        .map(|value| value.trim().to_string())
        .unwrap_or_default();
    let expected_sn = if requested_sn.is_empty() {
        header_sn.as_str()
    } else {
        requested_sn
    };
    let header_sha = manifest_response
        .head
        .headers
        .get("x-shidou-assets-sha256")
        .cloned()
        .unwrap_or_default();
    let manifest = parse_manifest(&manifest_response.body, &header_sha)?;
    let entry = cache_dir.join(&manifest.assets_sha256);
    if valid_cache_entry(&entry, &manifest) {
        return Ok(AssetSyncResult {
            assets_sha256: manifest.assets_sha256.clone(),
            cache_hit: true,
            cache_path: entry,
            model_code: manifest.model_code.clone(),
            variant: manifest.variant.clone(),
            manifest,
            files_downloaded: 0,
            bytes_downloaded: 0,
            elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
        });
    }
    fs::create_dir_all(cache_dir).map_err(|e| {
        Error::Asset(format!(
            "cannot create asset cache directory {}: {e}",
            cache_dir.display()
        ))
    })?;
    let staging = cache_dir.join(format!(
        ".staging-{}-{}",
        &manifest.assets_sha256[..12],
        unique_suffix()
    ));
    fs::create_dir(&staging).map_err(|e| {
        Error::Asset(format!("cannot create asset staging directory: {e}"))
    })?;
    let mut files_downloaded: u64 = 0;
    let mut total_bytes: u64 = 0;
    let mut actual_hashes: BTreeMap<String, String> = BTreeMap::new();
    let mut sizes: BTreeMap<String, u64> = BTreeMap::new();
    let staged = (|| -> Result<(), Error> {
        for (rel_path, expected_sha) in &manifest.files {
            let target_path = staging.join(rel_path);
            if let Some(parent) = target_path.parent() {
                fs::create_dir_all(parent).map_err(|e| {
                    Error::Asset(format!("cannot create asset staging directory: {e}"))
                })?;
            }
            let url = format!(
                "/api/v1/assets/file/{}/{}",
                manifest.assets_sha256,
                url_encode_component(rel_path)
            );
            let received = download_file(
                host,
                https_port,
                tls_config,
                expected_sn,
                &url,
                &target_path,
                expected_sha,
                timeout_s,
            )?;
            actual_hashes.insert(rel_path.clone(), expected_sha.clone());
            sizes.insert(rel_path.clone(), received);
            total_bytes += received;
            files_downloaded += 1;
        }
        if compute_assets_sha256(&actual_hashes) != manifest.assets_sha256 {
            return Err(Error::Asset(
                "downloaded asset set does not match manifest assets_sha256".to_string(),
            ));
        }
        write_marker(&staging, &manifest, &actual_hashes, &sizes)?;
        install_staging(&staging, &entry, &manifest)
    })();
    if let Err(err) = staged {
        let _ = fs::remove_dir_all(&staging);
        return Err(err);
    }
    Ok(AssetSyncResult {
        assets_sha256: manifest.assets_sha256.clone(),
        cache_hit: false,
        cache_path: entry,
        model_code: manifest.model_code.clone(),
        variant: manifest.variant.clone(),
        manifest,
        files_downloaded,
        bytes_downloaded: total_bytes,
        elapsed_ms: started.elapsed().as_secs_f64() * 1000.0,
    })
}
