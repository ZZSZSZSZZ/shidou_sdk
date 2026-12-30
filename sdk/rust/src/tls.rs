//! TLS 1.3 transport with certificate pinning, `Shidou Device CA` chains and dev TOFU.

use std::fs;
use std::io;
use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use base64::engine::general_purpose::{STANDARD, STANDARD_NO_PAD};
use base64::Engine;
use ring::digest::{digest, SHA256};
use rustls::client::danger::{HandshakeSignatureValid, ServerCertVerified, ServerCertVerifier};
use rustls::crypto::{verify_tls12_signature, verify_tls13_signature, WebPkiSupportedAlgorithms};
use rustls::pki_types::{CertificateDer, ServerName, UnixTime};
use rustls::{
    ClientConfig, ClientConnection, DigitallySignedStruct, SignatureScheme, StreamOwned,
};

use crate::error::Error;
use crate::json::Value;
use crate::trust;

/// Marker embedded in rustls verifier errors so the pin failure can be classified
/// after the error crosses the `io::Error` boundary.
pub(crate) const PIN_FAILURE_MARKER: &str = "SHIDOU_TLS_PIN_MISMATCH: ";

/// Public `Shidou Device CA` root certificate embedded for zero-config TLS 1.3
/// verification of provisioned production gateways. No private key is shipped.
pub const BUILTIN_DEVICE_CA_PEM: &str = concat!(
    "-----BEGIN CERTIFICATE-----\n",
    "MIIBfDCCASKgAwIBAgIUIm7D8cslovls0I6MAP3Dj5CKE+wwCgYIKoZIzj0EAwIw\n",
    "GzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTAgFw0yMDAxMDEwMDAwMDBaGA8y\n",
    "MDUwMDEwMTAwMDAwMFowGzEZMBcGA1UEAwwQU2hpZG91IERldmljZSBDQTBZMBMG\n",
    "ByqGSM49AgEGCCqGSM49AwEHA0IABAxObneNmc4dVn0jNCAJv3xxSMPm3JmKmLhr\n",
    "rXVLFoD924qCmssa3a5YeO09XowHswMPc2fj1d0/GCgb08o8cHGjQjBAMA8GA1Ud\n",
    "EwEB/wQFMAMBAf8wDgYDVR0PAQH/BAQDAgKEMB0GA1UdDgQWBBSEGapgebqpKJQk\n",
    "vfaogPTBa2wDAjAKBggqhkjOPQQDAgNIADBFAiBJECw8c6VwEut7vlBqJzMPEo3X\n",
    "86BxsX4+HXNfL8gIrgIhAJF8k33EZVZbhJeL6ZAasUPWTSJ+BSExlkWHYeff9xKb\n",
    "-----END CERTIFICATE-----\n",
);

/// Returns the built-in public `Shidou Device CA` PEM certificate.
pub fn default_device_ca_pem() -> &'static str {
    BUILTIN_DEVICE_CA_PEM
}

pub type TlsStream = StreamOwned<ClientConnection, TcpStream>;

pub fn sha256_bytes(data: &[u8]) -> [u8; 32] {
    let out = digest(&SHA256, data);
    let mut result = [0u8; 32];
    result.copy_from_slice(out.as_ref());
    result
}

pub fn sha256_hex(data: &[u8]) -> String {
    hex::encode(sha256_bytes(data))
}

/// Returns the SHA-256 fingerprint of a DER-encoded certificate.
pub fn fingerprint_from_der(der: &[u8]) -> [u8; 32] {
    sha256_bytes(der)
}

/// Parses a 64-hex SHA-256 fingerprint, tolerating a `sha256:` prefix and
/// `:`, `-` or space separators.
pub fn normalize_fingerprint(raw: &str) -> Result<[u8; 32], Error> {
    let lower = raw.trim().to_ascii_lowercase();
    let stripped = lower.strip_prefix("sha256:").unwrap_or(&lower);
    let cleaned: String = stripped
        .chars()
        .filter(|c| !matches!(c, ':' | '-' | ' ' | '\t' | '\n' | '\r'))
        .collect();
    if cleaned.len() != 64 || !cleaned.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(Error::TlsPin(
            "certificate fingerprint must be a 64-character hex SHA-256 digest".to_string(),
        ));
    }
    let bytes = hex::decode(&cleaned)
        .map_err(|_| Error::TlsPin("certificate fingerprint is not valid hex".to_string()))?;
    let mut out = [0u8; 32];
    out.copy_from_slice(&bytes);
    Ok(out)
}

fn decode_b64(text: &str) -> Result<Vec<u8>, String> {
    let trimmed = text.trim();
    STANDARD
        .decode(trimmed)
        .or_else(|_| STANDARD_NO_PAD.decode(trimmed))
        .map_err(|e| format!("invalid base64: {e}"))
}

/// Decodes a PEM or raw DER certificate into DER bytes.
pub fn decode_certificate_der(bytes: &[u8]) -> Result<Vec<u8>, String> {
    if bytes.starts_with(b"-----BEGIN") {
        let text = std::str::from_utf8(bytes).map_err(|_| "certificate PEM is not utf-8")?;
        let mut b64 = String::new();
        let mut inside = false;
        for line in text.lines() {
            let line = line.trim();
            if line.starts_with("-----BEGIN") {
                inside = true;
                continue;
            }
            if line.starts_with("-----END") {
                inside = false;
                continue;
            }
            if inside {
                b64.push_str(line);
            }
        }
        if b64.is_empty() {
            return Err("PEM certificate block not found".to_string());
        }
        return decode_b64(&b64);
    }
    Ok(bytes.to_vec())
}

/// Trust mode negotiated for gateway TLS and HTTPS asset connections.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TlsTrustMode {
    Pin,
    DeviceCa,
    Tofu,
    Auto,
}

/// Certificate trust configuration used for both the gateway control plane and asset HTTPS port.
#[derive(Clone, Debug)]
pub struct TlsConfig {
    mode: TlsTrustMode,
    pin_sha256: Option<[u8; 32]>,
    device_ca: Option<Arc<trust::ParsedCert>>,
    self_signed: Arc<AtomicBool>,
    allow_dev_tofu: bool,
    tofu_store: PathBuf,
}

impl TlsConfig {
    fn pinned(pin_sha256: [u8; 32]) -> Self {
        Self {
            mode: TlsTrustMode::Pin,
            pin_sha256: Some(pin_sha256),
            device_ca: None,
            self_signed: Arc::new(AtomicBool::new(false)),
            allow_dev_tofu: false,
            tofu_store: trust::default_tofu_store(None, None),
        }
    }

    /// Resolves the pin from a fingerprint string or certificate file path.
    pub fn from_options(cert_path: Option<&Path>, cert_fingerprint: &str) -> Result<Self, Error> {
        if !cert_fingerprint.trim().is_empty() {
            return Ok(Self::pinned(normalize_fingerprint(cert_fingerprint)?));
        }
        let path = cert_path.ok_or_else(|| {
            Error::Sdk(
                "no certificate pin configured: pass cert_path or cert_fingerprint".to_string(),
            )
        })?;
        let raw = fs::read(path).map_err(|e| {
            Error::TlsPin(format!("read certificate {}: {e}", path.display()))
        })?;
        let der = decode_certificate_der(&raw).map_err(|e| {
            Error::TlsPin(format!("parse certificate {}: {e}", path.display()))
        })?;
        Ok(Self::pinned(fingerprint_from_der(&der)))
    }

    /// Resolves explicit pin, `Shidou Device CA`, TOFU or automatic dev TOFU trust.
    pub fn from_trust_options(
        cert_path: Option<&Path>,
        cert_fingerprint: &str,
        device_ca_path: Option<&Path>,
        tofu: bool,
        tofu_store: Option<&Path>,
        cache_dir: Option<&Path>,
    ) -> Result<Self, Error> {
        Self::from_trust_options_with_fallback(
            cert_path,
            cert_fingerprint,
            device_ca_path,
            tofu,
            tofu_store,
            cache_dir,
            false,
        )
    }

    /// Resolves trust options with explicit control over Device CA -> dev TOFU fallback.
    pub fn from_trust_options_with_fallback(
        cert_path: Option<&Path>,
        cert_fingerprint: &str,
        device_ca_path: Option<&Path>,
        tofu: bool,
        tofu_store: Option<&Path>,
        cache_dir: Option<&Path>,
        allow_dev_tofu: bool,
    ) -> Result<Self, Error> {
        if !cert_fingerprint.trim().is_empty() {
            return Ok(Self::pinned(normalize_fingerprint(cert_fingerprint)?));
        }
        if let Some(path) = cert_path.filter(|path| !path.as_os_str().is_empty()) {
            let raw = fs::read(path).map_err(|e| {
                Error::TlsPin(format!("read certificate {}: {e}", path.display()))
            })?;
            let der = decode_certificate_der(&raw).map_err(|e| {
                Error::TlsPin(format!("parse certificate {}: {e}", path.display()))
            })?;
            return Ok(Self::pinned(fingerprint_from_der(&der)));
        }
        let explicit_device_ca = device_ca_path
            .filter(|path| !path.as_os_str().is_empty())
            .map(|path| -> Result<Arc<trust::ParsedCert>, Error> {
                let raw = fs::read(path).map_err(|e| {
                    Error::TlsPin(format!("read device CA {}: {e}", path.display()))
                })?;
                let der = decode_certificate_der(&raw).map_err(|e| {
                    Error::TlsPin(format!("parse device CA {}: {e}", path.display()))
                })?;
                let parsed = trust::validate_device_ca(&der).map_err(|e| {
                    Error::TlsPin(format!("invalid device CA {}: {e}", path.display()))
                })?;
                Ok(Arc::new(parsed))
            })
            .transpose()?;
        let (mode, device_ca, effective_fallback) = if let Some(ca) = explicit_device_ca {
            (TlsTrustMode::DeviceCa, Some(ca), allow_dev_tofu)
        } else if tofu {
            (TlsTrustMode::Tofu, None, allow_dev_tofu)
        } else {
            let builtin = default_device_ca_pem().trim();
            if !builtin.is_empty() {
                let der = decode_certificate_der(builtin.as_bytes()).map_err(|e| {
                    Error::TlsPin(format!("parse built-in Shidou Device CA: {e}"))
                })?;
                let parsed = trust::validate_device_ca(&der).map_err(|e| {
                    Error::TlsPin(format!("invalid built-in Shidou Device CA: {e}"))
                })?;
                (TlsTrustMode::DeviceCa, Some(Arc::new(parsed)), true)
            } else {
                (TlsTrustMode::Auto, None, true)
            }
        };
        Ok(Self {
            mode,
            pin_sha256: None,
            device_ca,
            self_signed: Arc::new(AtomicBool::new(false)),
            allow_dev_tofu: effective_fallback,
            tofu_store: trust::default_tofu_store(cache_dir, tofu_store),
        })
    }

    pub fn trust_mode(&self) -> TlsTrustMode {
        self.mode
    }

    pub fn pin_sha256(&self) -> [u8; 32] {
        self.pin_sha256.unwrap_or([0u8; 32])
    }

    pub fn pin_hex(&self) -> String {
        hex::encode(self.pin_sha256())
    }

    pub(crate) fn verify_handshake_identity(
        &self,
        conn: &ClientConnection,
        hello_ack: &Value,
    ) -> Result<(), Error> {
        if self.mode == TlsTrustMode::Pin {
            return Ok(());
        }
        let sn = hello_ack
            .get("sn")
            .and_then(Value::as_str)
            .map(str::trim)
            .unwrap_or("");
        if sn.is_empty() {
            return Err(Error::TlsPin(
                "gateway hello_ack did not include a serial for certificate identity verification"
                    .to_string(),
            ));
        }
        let leaf = conn
            .peer_certificates()
            .and_then(|certs| certs.first())
            .ok_or_else(|| Error::TlsPin("gateway did not present a TLS certificate".to_string()))?;
        self.verify_leaf_identity(leaf.as_ref(), sn, hello_ack.get("profile").and_then(Value::as_str))
    }

    pub(crate) fn verify_https_peer(
        &self,
        conn: &ClientConnection,
        expected_sn: &str,
        header_sn: &str,
        header_profile: &str,
    ) -> Result<(), Error> {
        if self.mode == TlsTrustMode::Pin {
            return Ok(());
        }
        let expected = expected_sn.trim();
        let header = header_sn.trim();
        let sn = if !expected.is_empty() { expected } else { header };
        if sn.is_empty() {
            return Err(Error::TlsPin(
                "gateway HTTPS response did not include X-Shidou-Sn for certificate identity verification"
                    .to_string(),
            ));
        }
        if !expected.is_empty() && !header.is_empty() && !header.eq_ignore_ascii_case(expected) {
            return Err(Error::TlsPin(format!(
                "gateway HTTPS response serial mismatch: expected {expected}, response reports {header}"
            )));
        }
        let leaf = conn
            .peer_certificates()
            .and_then(|certs| certs.first())
            .ok_or_else(|| Error::TlsPin("gateway did not present a TLS certificate".to_string()))?;
        let profile = if header_profile.trim().is_empty() {
            None
        } else {
            Some(header_profile.trim())
        };
        self.verify_leaf_identity(leaf.as_ref(), sn, profile)
    }

    fn verify_leaf_identity(
        &self,
        leaf_der: &[u8],
        sn: &str,
        profile: Option<&str>,
    ) -> Result<(), Error> {
        let parsed = trust::parse_certificate(leaf_der).map_err(Error::TlsPin)?;
        if parsed.subject_cn != sn {
            return Err(Error::TlsPin(format!(
                "gateway certificate CN mismatch: certificate CN '{}' does not match handshake sn '{sn}'",
                parsed.subject_cn
            )));
        }
        if self.self_signed.load(Ordering::SeqCst) {
            let profile_label = match profile {
                Some(value) if !value.is_empty() => value,
                _ => "unknown",
            };
            if profile_label != "dev" {
                return Err(Error::TlsPin(format!(
                    "self-signed gateway certificate on profile '{profile_label}' is rejected; provision a Shidou Device CA chain or pin the certificate"
                )));
            }
            trust::verify_or_store_tofu(&self.tofu_store, sn, leaf_der).map_err(Error::TlsPin)?;
        }
        Ok(())
    }
}

#[derive(Debug)]
struct PinnedCertVerifier {
    mode: TlsTrustMode,
    pin_sha256: [u8; 32],
    device_ca: Option<Arc<trust::ParsedCert>>,
    self_signed: Arc<AtomicBool>,
    allow_dev_tofu: bool,
    algs: WebPkiSupportedAlgorithms,
}

impl PinnedCertVerifier {
    #[allow(deprecated)]
    fn new(tls: &TlsConfig) -> Self {
        let provider = rustls::crypto::ring::default_provider();
        Self {
            mode: tls.mode,
            pin_sha256: tls.pin_sha256(),
            device_ca: tls.device_ca.clone(),
            self_signed: Arc::clone(&tls.self_signed),
            allow_dev_tofu: tls.allow_dev_tofu,
            algs: provider.signature_verification_algorithms,
        }
    }
}

impl ServerCertVerifier for PinnedCertVerifier {
    fn verify_server_cert(
        &self,
        end_entity: &CertificateDer<'_>,
        _intermediates: &[CertificateDer<'_>],
        _server_name: &ServerName<'_>,
        _ocsp_response: &[u8],
        _now: UnixTime,
    ) -> Result<ServerCertVerified, rustls::Error> {
        let der = end_entity.as_ref();
        match self.mode {
            TlsTrustMode::Pin => {
                let actual = sha256_bytes(der);
                if actual != self.pin_sha256 {
                    return Err(rustls::Error::General(format!(
                        "{PIN_FAILURE_MARKER}server certificate fingerprint mismatch: expected {}, got {}",
                        hex::encode(self.pin_sha256),
                        hex::encode(actual)
                    )));
                }
                Ok(ServerCertVerified::assertion())
            }
            TlsTrustMode::DeviceCa => {
                let Some(ca) = &self.device_ca else {
                    return Err(rustls::Error::General(format!(
                        "{PIN_FAILURE_MARKER}device CA trust configured without a CA certificate"
                    )));
                };
                match trust::validate_leaf_against_ca(der, ca) {
                    Ok(_) => {
                        self.self_signed.store(false, Ordering::SeqCst);
                        Ok(ServerCertVerified::assertion())
                    }
                    Err(chain_err) => {
                        if !self.allow_dev_tofu {
                            return Err(rustls::Error::General(format!(
                                "{PIN_FAILURE_MARKER}gateway certificate verification against '{}' failed: {chain_err}",
                                trust::DEVICE_CA_CN
                            )));
                        }
                        match trust::validate_self_signed(der) {
                            Ok(_) => {
                                self.self_signed.store(true, Ordering::SeqCst);
                                Ok(ServerCertVerified::assertion())
                            }
                            Err(self_err) => Err(rustls::Error::General(format!(
                                "{PIN_FAILURE_MARKER}gateway certificate verification against '{}' failed: {chain_err}; {self_err}",
                                trust::DEVICE_CA_CN
                            ))),
                        }
                    }
                }
            }
            TlsTrustMode::Tofu => match trust::validate_self_signed(der) {
                Ok(_) => {
                    self.self_signed.store(true, Ordering::SeqCst);
                    Ok(ServerCertVerified::assertion())
                }
                Err(e) => Err(rustls::Error::General(format!(
                    "{PIN_FAILURE_MARKER}gateway certificate is not a valid self-signed dev certificate: {e}"
                ))),
            },
            TlsTrustMode::Auto => match trust::validate_self_signed(der) {
                Ok(_) => {
                    self.self_signed.store(true, Ordering::SeqCst);
                    Ok(ServerCertVerified::assertion())
                }
                Err(e) => Err(rustls::Error::General(format!(
                    "{PIN_FAILURE_MARKER}{e}"
                ))),
            },
        }
    }

    fn verify_tls12_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls12_signature(message, cert, dss, &self.algs)
    }

    fn verify_tls13_signature(
        &self,
        message: &[u8],
        cert: &CertificateDer<'_>,
        dss: &DigitallySignedStruct,
    ) -> Result<HandshakeSignatureValid, rustls::Error> {
        verify_tls13_signature(message, cert, dss, &self.algs)
    }

    fn supported_verify_schemes(&self) -> Vec<SignatureScheme> {
        self.algs.supported_schemes()
    }
}

#[allow(deprecated)]
fn build_client_config(tls: &TlsConfig) -> Result<Arc<ClientConfig>, Error> {
    let verifier = Arc::new(PinnedCertVerifier::new(tls));
    let provider = Arc::new(rustls::crypto::ring::default_provider());
    let config = ClientConfig::builder_with_provider(provider)
        .with_protocol_versions(&[&rustls::version::TLS13])
        .map_err(|e| Error::TlsPin(format!("configure TLS 1.3: {e}")))?
        .dangerous()
        .with_custom_certificate_verifier(verifier)
        .with_no_client_auth();
    Ok(Arc::new(config))
}

fn is_timeout_kind(kind: io::ErrorKind) -> bool {
    matches!(kind, io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut)
}

fn map_io_error(err: io::Error, timeout: Duration, context: &str) -> Error {
    let text = err.to_string();
    if let Some((_, detail)) = text.split_once(PIN_FAILURE_MARKER) {
        return Error::TlsPin(detail.trim().to_string());
    }
    if is_timeout_kind(err.kind()) {
        return Error::Timeout(format!(
            "{context} timed out after {:.3}s",
            timeout.as_secs_f64()
        ));
    }
    Error::ConnectionClosed(format!("{context} transport failed: {err}"))
}

fn connect_tcp(host: &str, port: u16, timeout: Duration) -> Result<TcpStream, Error> {
    let addrs = (host, port)
        .to_socket_addrs()
        .map_err(|e| Error::ConnectionClosed(format!("resolve {host}:{port}: {e}")))?;
    let mut last_error: Option<io::Error> = None;
    for addr in addrs {
        match TcpStream::connect_timeout(&addr, timeout) {
            Ok(stream) => {
                let _ = stream.set_nodelay(true);
                let _ = stream.set_read_timeout(Some(timeout));
                let _ = stream.set_write_timeout(Some(timeout));
                return Ok(stream);
            }
            Err(err) => last_error = Some(err),
        }
    }
    match last_error {
        Some(err) => Err(map_io_error(err, timeout, "connect")),
        None => Err(Error::ConnectionClosed(format!(
            "no socket addresses resolved for {host}:{port}"
        ))),
    }
}

/// Opens a TLS 1.3 connection pinned to the configured certificate.
pub(crate) fn connect_stream(
    host: &str,
    port: u16,
    timeout: Duration,
    tls: &TlsConfig,
) -> Result<TlsStream, Error> {
    let config = build_client_config(tls)?;
    let tcp = connect_tcp(host, port, timeout)?;
    let server_name = ServerName::try_from(host.to_string())
        .or_else(|_| ServerName::try_from("localhost".to_string()))
        .map_err(|e| Error::Sdk(format!("invalid server name '{host}': {e}")))?;
    let conn = ClientConnection::new(config, server_name)
        .map_err(|e| Error::TlsPin(format!("create TLS client: {e}")))?;
    Ok(StreamOwned::new(conn, tcp))
}

/// Maps an I/O error raised while reading or writing on an established stream.
pub(crate) fn map_stream_error(err: io::Error, timeout: Duration, context: &str) -> Error {
    map_io_error(err, timeout, context)
}
