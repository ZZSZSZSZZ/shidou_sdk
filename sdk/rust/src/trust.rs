//! X.509 chain verification for `Shidou Device CA` and local TOFU pin storage.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use ring::signature::{
    UnparsedPublicKey, ECDSA_P256_SHA256_ASN1, ECDSA_P256_SHA384_ASN1, ECDSA_P384_SHA256_ASN1,
    ECDSA_P384_SHA384_ASN1,
};

use crate::json::{self, Map, Value};

pub const DEVICE_CA_CN: &str = "Shidou Device CA";

const OID_ECDSA_SHA256: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x02];
const OID_ECDSA_SHA384: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x03];
const OID_EC_PUBLIC_KEY: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x02, 0x01];
const OID_P256: &[u8] = &[0x2a, 0x86, 0x48, 0xce, 0x3d, 0x03, 0x01, 0x07];
const OID_P384: &[u8] = &[0x2b, 0x81, 0x04, 0x00, 0x22];
const OID_COMMON_NAME: &[u8] = &[0x55, 0x04, 0x03];
const OID_BASIC_CONSTRAINTS: &[u8] = &[0x55, 0x1d, 0x13];

fn err(message: impl Into<String>) -> String {
    message.into()
}

struct Tlv<'a> {
    tag: u8,
    value: &'a [u8],
    raw: &'a [u8],
}

fn read_tlv<'a>(data: &'a [u8], pos: &mut usize) -> Result<Tlv<'a>, String> {
    let start = *pos;
    if start + 2 > data.len() {
        return Err(err("truncated DER certificate"));
    }
    let tag = data[start];
    let mut offset = start + 1;
    let first = data[offset];
    offset += 1;
    let length = if first & 0x80 != 0 {
        let count = (first & 0x7f) as usize;
        if count == 0 || count > 4 || offset + count > data.len() {
            return Err(err("unsupported DER length"));
        }
        let mut value = 0usize;
        for _ in 0..count {
            value = (value << 8) | data[offset] as usize;
            offset += 1;
        }
        value
    } else {
        first as usize
    };
    if offset + length > data.len() {
        return Err(err("truncated DER value"));
    }
    let end = offset + length;
    *pos = end;
    Ok(Tlv {
        tag,
        value: &data[offset..end],
        raw: &data[start..end],
    })
}

fn read_one(data: &[u8]) -> Result<Tlv<'_>, String> {
    let mut pos = 0usize;
    let tlv = read_tlv(data, &mut pos)?;
    if pos != data.len() {
        return Err(err("trailing bytes in DER element"));
    }
    Ok(tlv)
}

fn children<'a>(tlv: &Tlv<'a>) -> Result<Vec<Tlv<'a>>, String> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    while pos < tlv.value.len() {
        out.push(read_tlv(tlv.value, &mut pos)?);
    }
    Ok(out)
}

fn decode_directory_string(tlv: &Tlv<'_>) -> String {
    if tlv.tag == 0x1e {
        let units: Vec<u16> = tlv
            .value
            .chunks_exact(2)
            .map(|pair| u16::from_be_bytes([pair[0], pair[1]]))
            .collect();
        return String::from_utf16_lossy(&units);
    }
    String::from_utf8_lossy(tlv.value).to_string()
}

fn name_cn(name: &Tlv<'_>) -> Result<String, String> {
    let mut cn = String::new();
    for rdn in children(name)? {
        if rdn.tag != 0x31 {
            continue;
        }
        for atv in children(&rdn)? {
            if atv.tag != 0x30 {
                continue;
            }
            let parts = children(&atv)?;
            if parts.len() >= 2 && parts[0].tag == 0x06 && parts[0].value == OID_COMMON_NAME {
                cn = decode_directory_string(&parts[1]);
            }
        }
    }
    Ok(cn)
}

fn parse_decimal(text: &str) -> Result<i64, String> {
    text.parse::<i64>()
        .map_err(|_| err("invalid certificate time"))
}

fn days_from_civil(year: i64, month: i64, day: i64) -> i64 {
    let y = year - if month <= 2 { 1 } else { 0 };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let mp = month + if month > 2 { -3 } else { 9 };
    let doy = (153 * mp + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

fn parse_asn1_time(tlv: &Tlv<'_>) -> Result<i64, String> {
    let text = std::str::from_utf8(tlv.value).map_err(|_| err("non-utf8 certificate time"))?;
    let trimmed = text.trim().trim_end_matches('Z');
    let (year, rest) = if tlv.tag == 0x17 {
        if trimmed.len() < 12 {
            return Err(err("truncated UTCTime"));
        }
        let two = parse_decimal(&trimmed[0..2])?;
        let year = if two >= 50 { 1900 + two } else { 2000 + two };
        (year, &trimmed[2..])
    } else if tlv.tag == 0x18 {
        if trimmed.len() < 14 {
            return Err(err("truncated GeneralizedTime"));
        }
        (parse_decimal(&trimmed[0..4])?, &trimmed[4..])
    } else {
        return Err(err("unsupported certificate time type"));
    };
    let month = parse_decimal(&rest[0..2])?;
    let day = parse_decimal(&rest[2..4])?;
    let hour = parse_decimal(&rest[4..6])?;
    let minute = parse_decimal(&rest[6..8])?;
    let second = parse_decimal(&rest[8..10])?;
    if !(1..=12).contains(&month)
        || !(1..=31).contains(&day)
        || !(0..=23).contains(&hour)
        || !(0..=59).contains(&minute)
        || !(0..=60).contains(&second)
    {
        return Err(err("certificate time out of range"));
    }
    Ok(days_from_civil(year, month, day) * 86_400 + hour * 3600 + minute * 60 + second)
}

#[derive(Clone, Debug)]
pub struct ParsedCert {
    pub der: Vec<u8>,
    pub tbs: Vec<u8>,
    pub sig_alg: Vec<u8>,
    pub signature: Vec<u8>,
    pub issuer_raw: Vec<u8>,
    pub subject_raw: Vec<u8>,
    pub issuer_cn: String,
    pub subject_cn: String,
    pub not_before: i64,
    pub not_after: i64,
    pub spki_alg: Vec<u8>,
    pub spki_curve: Vec<u8>,
    pub pubkey: Vec<u8>,
    pub is_ca: bool,
}

impl ParsedCert {
    pub fn self_issued(&self) -> bool {
        self.issuer_raw == self.subject_raw
    }
}

pub fn parse_certificate(der: &[u8]) -> Result<ParsedCert, String> {
    let cert = read_one(der)?;
    if cert.tag != 0x30 {
        return Err(err("certificate is not a DER SEQUENCE"));
    }
    let top = children(&cert)?;
    if top.len() < 3 || top[0].tag != 0x30 || top[1].tag != 0x30 || top[2].tag != 0x03 {
        return Err(err("malformed X.509 certificate"));
    }
    let tbs_raw = top[0].raw.to_vec();
    let sig_alg_parts = children(&top[1])?;
    if sig_alg_parts.is_empty() || sig_alg_parts[0].tag != 0x06 {
        return Err(err("malformed certificate signature algorithm"));
    }
    let sig_alg = sig_alg_parts[0].value.to_vec();
    if top[2].value.is_empty() {
        return Err(err("malformed certificate signature"));
    }
    let signature = top[2].value[1..].to_vec();
    let tbs = children(&top[0])?;
    let mut index = 0usize;
    if !tbs.is_empty() && tbs[0].tag == 0xa0 {
        index = 1;
    }
    if tbs.len() < index + 6 {
        return Err(err("truncated TBSCertificate"));
    }
    let issuer = &tbs[index + 2];
    let validity = &tbs[index + 3];
    let subject = &tbs[index + 4];
    let spki = &tbs[index + 5];
    let times = children(validity)?;
    if times.len() < 2 {
        return Err(err("malformed validity"));
    }
    let not_before = parse_asn1_time(&times[0])?;
    let not_after = parse_asn1_time(&times[1])?;
    let spki_parts = children(spki)?;
    if spki_parts.len() < 2 || spki_parts[0].tag != 0x30 || spki_parts[1].tag != 0x03 {
        return Err(err("malformed SubjectPublicKeyInfo"));
    }
    let alg_parts = children(&spki_parts[0])?;
    if alg_parts.is_empty() || alg_parts[0].tag != 0x06 {
        return Err(err("malformed subject public key algorithm"));
    }
    let spki_alg = alg_parts[0].value.to_vec();
    let spki_curve = alg_parts
        .get(1)
        .filter(|part| part.tag == 0x06)
        .map(|part| part.value.to_vec())
        .unwrap_or_default();
    let pubkey = if spki_parts[1].value.len() > 1 {
        spki_parts[1].value[1..].to_vec()
    } else {
        Vec::new()
    };
    let mut is_ca = false;
    for extra in tbs.iter().skip(index + 6) {
        if extra.tag != 0xa3 {
            continue;
        }
        let extensions = read_one(extra.value)?;
        if extensions.tag != 0x30 {
            continue;
        }
        for extension in children(&extensions)? {
            if extension.tag != 0x30 {
                continue;
            }
            let ext_parts = children(&extension)?;
            if ext_parts.len() < 2 || ext_parts[0].tag != 0x06 {
                continue;
            }
            if ext_parts[0].value != OID_BASIC_CONSTRAINTS {
                continue;
            }
            let value_tlv = ext_parts
                .iter()
                .find(|part| part.tag == 0x04)
                .ok_or_else(|| err("malformed basic constraints extension"))?;
            let bc = read_one(value_tlv.value)?;
            if bc.tag == 0x30 {
                let bc_parts = children(&bc)?;
                if let Some(first) = bc_parts.first() {
                    if first.tag == 0x01 {
                        is_ca = first.value.first().copied().unwrap_or(0) != 0;
                    }
                }
            }
        }
    }
    Ok(ParsedCert {
        der: der.to_vec(),
        tbs: tbs_raw,
        sig_alg,
        signature,
        issuer_raw: issuer.raw.to_vec(),
        subject_raw: subject.raw.to_vec(),
        issuer_cn: name_cn(issuer)?,
        subject_cn: name_cn(subject)?,
        not_before,
        not_after,
        spki_alg,
        spki_curve,
        pubkey,
        is_ca,
    })
}

pub fn unix_now() -> i64 {
    match SystemTime::now().duration_since(UNIX_EPOCH) {
        Ok(duration) => duration.as_secs() as i64,
        Err(_) => 0,
    }
}

fn verify_signature(cert: &ParsedCert, signer: &ParsedCert) -> Result<(), String> {
    if cert.spki_alg != OID_EC_PUBLIC_KEY || signer.spki_alg != OID_EC_PUBLIC_KEY {
        return Err(err("unsupported certificate public key algorithm"));
    }
    let curve_is_p256 = signer.spki_curve == OID_P256;
    let curve_is_p384 = signer.spki_curve == OID_P384;
    let sig_is_sha256 = cert.sig_alg == OID_ECDSA_SHA256;
    let sig_is_sha384 = cert.sig_alg == OID_ECDSA_SHA384;
    let algorithm: &'static dyn ring::signature::VerificationAlgorithm = if curve_is_p256
        && sig_is_sha256
    {
        &ECDSA_P256_SHA256_ASN1
    } else if curve_is_p256 && sig_is_sha384 {
        &ECDSA_P256_SHA384_ASN1
    } else if curve_is_p384 && sig_is_sha256 {
        &ECDSA_P384_SHA256_ASN1
    } else if curve_is_p384 && sig_is_sha384 {
        &ECDSA_P384_SHA384_ASN1
    } else {
        return Err(err("unsupported certificate signature algorithm"));
    };
    UnparsedPublicKey::new(algorithm, &signer.pubkey)
        .verify(&cert.tbs, &cert.signature)
        .map_err(|_| err("certificate signature is invalid"))
}

fn check_validity(cert: &ParsedCert, now: i64, label: &str) -> Result<(), String> {
    if now < cert.not_before || now > cert.not_after {
        return Err(err(format!("{label} certificate is outside its validity window")));
    }
    Ok(())
}

pub fn validate_device_ca(der: &[u8]) -> Result<ParsedCert, String> {
    let ca = parse_certificate(der)?;
    if ca.subject_cn != DEVICE_CA_CN {
        return Err(err(format!(
            "device CA certificate CN must be '{DEVICE_CA_CN}', got '{}'",
            ca.subject_cn
        )));
    }
    if !ca.self_issued() {
        return Err(err("device CA certificate is not self-issued"));
    }
    if !ca.is_ca {
        return Err(err("device CA certificate is not marked CA:TRUE"));
    }
    verify_signature(&ca, &ca).map_err(|e| err(format!("device CA self-signature invalid: {e}")))?;
    check_validity(&ca, unix_now(), "device CA")?;
    Ok(ca)
}

pub fn validate_self_signed(der: &[u8]) -> Result<ParsedCert, String> {
    let cert = parse_certificate(der)?;
    if !cert.self_issued() {
        return Err(err(
            "gateway certificate is not self-signed and no trusted Shidou Device CA chain was provided",
        ));
    }
    if cert.subject_cn.is_empty() {
        return Err(err("gateway certificate is missing a subject CN"));
    }
    check_validity(&cert, unix_now(), "gateway")?;
    verify_signature(&cert, &cert).map_err(|e| err(format!("gateway self-signature invalid: {e}")))?;
    Ok(cert)
}

pub fn validate_leaf_against_ca(leaf_der: &[u8], ca: &ParsedCert) -> Result<ParsedCert, String> {
    let leaf = parse_certificate(leaf_der)?;
    if leaf.self_issued() {
        return Err(err("gateway presented a self-signed certificate"));
    }
    if leaf.subject_cn.is_empty() {
        return Err(err("gateway certificate is missing a subject CN"));
    }
    if leaf.issuer_raw != ca.subject_raw {
        return Err(err(format!(
            "gateway certificate issuer '{}' does not match '{DEVICE_CA_CN}'",
            leaf.issuer_cn
        )));
    }
    check_validity(&leaf, unix_now(), "gateway")?;
    verify_signature(&leaf, ca)
        .map_err(|e| err(format!("gateway certificate chain verification failed: {e}")))?;
    Ok(leaf)
}

fn default_cache_dir() -> PathBuf {
    if let Ok(value) = std::env::var("SHIDOU_CACHE_DIR") {
        if !value.trim().is_empty() {
            return PathBuf::from(value.trim());
        }
    }
    if cfg!(windows) {
        if let Ok(base) = std::env::var("LOCALAPPDATA").or_else(|_| std::env::var("USERPROFILE")) {
            if !base.trim().is_empty() {
                return PathBuf::from(base).join(".cache").join("shidou");
            }
        }
    } else {
        if let Ok(base) = std::env::var("XDG_CACHE_HOME") {
            if !base.trim().is_empty() {
                return PathBuf::from(base).join("shidou");
            }
        }
        if let Ok(home) = std::env::var("HOME") {
            if !home.trim().is_empty() {
                return PathBuf::from(home).join(".cache").join("shidou");
            }
        }
    }
    std::env::temp_dir().join("shidou-cache")
}

pub fn default_tofu_store(cache_dir: Option<&Path>, explicit: Option<&Path>) -> PathBuf {
    if let Some(path) = explicit {
        return path.to_path_buf();
    }
    for name in ["SHIDOU_TOFU_STORE", "SHIDOU_KNOWN_HOSTS"] {
        if let Ok(value) = std::env::var(name) {
            let trimmed = value.trim();
            if !trimmed.is_empty() {
                return PathBuf::from(trimmed);
            }
        }
    }
    if let Some(dir) = cache_dir {
        if !dir.as_os_str().is_empty() {
            return dir.join("tofu_pins.json");
        }
    }
    default_cache_dir().join("tofu_pins.json")
}

fn atomic_replace(path: &Path, data: &[u8]) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)?;
        }
    }
    let parent = path.parent().unwrap_or_else(|| Path::new("."));
    let name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("tofu_pins.json");
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_nanos())
        .unwrap_or(0);
    let tmp = parent.join(format!(".{name}.tmp.{}.{nanos}", std::process::id()));
    fs::write(&tmp, data)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&tmp, fs::Permissions::from_mode(0o600));
    }
    if path.exists() {
        let _ = fs::remove_file(path);
    }
    match fs::rename(&tmp, path) {
        Ok(()) => Ok(()),
        Err(err) => {
            let _ = fs::remove_file(&tmp);
            Err(err)
        }
    }
}

fn load_pins(path: &Path) -> Result<Map, String> {
    if !path.exists() {
        return Ok(Map::new());
    }
    let text = fs::read_to_string(path)
        .map_err(|e| err(format!("cannot read TOFU pin store {}: {e}", path.display())))?;
    let value: Value = json::from_str(&text)
        .map_err(|e| err(format!("malformed TOFU pin store {}: {e}", path.display())))?;
    let version = value.get("version").and_then(Value::as_u64);
    let pins = value.get("pins").and_then(Value::as_object);
    let (Some(version), Some(pins)) = (version, pins) else {
        return Err(err(format!("malformed TOFU pin store {}", path.display())));
    };
    if version != 1 {
        return Err(err(format!(
            "unsupported TOFU pin store version {} in {}",
            version,
            path.display()
        )));
    }
    for (sn, value) in pins {
        let Some(text) = value.as_str() else {
            return Err(err(format!("malformed TOFU pin entry for {sn}")));
        };
        let normalized = text.trim().to_ascii_lowercase();
        if normalized.len() != 64 || !normalized.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(err(format!("malformed TOFU pin entry for {sn}")));
        }
    }
    Ok(pins.clone())
}

/// Returns the pinned fingerprint for `sn`, storing a first-use pin when absent.
pub fn verify_or_store_tofu(store_path: &Path, sn: &str, der: &[u8]) -> Result<String, String> {
    let actual = hex::encode(crate::tls::sha256_bytes(der));
    let mut pins = load_pins(store_path)?;
    if let Some(value) = pins.get(sn) {
        let expected = value
            .as_str()
            .map(|text| text.trim().to_ascii_lowercase())
            .unwrap_or_default();
        if expected != actual {
            return Err(err(format!(
                "TOFU pinned fingerprint mismatch for sn {sn}: expected {expected}, got {actual}"
            )));
        }
        return Ok(actual);
    }
    pins.insert(sn.to_string(), Value::String(actual.clone()));
    let mut root = Map::new();
    root.insert("version".to_string(), Value::from(1u64));
    root.insert("pins".to_string(), Value::Object(pins));
    let text = json::to_string(&Value::Object(root))
        .map_err(|e| err(format!("cannot encode TOFU pin store: {e}")))?;
    atomic_replace(store_path, format!("{text}\n").as_bytes())
        .map_err(|e| err(format!("cannot write TOFU pin store {}: {e}", store_path.display())))?;
    Ok(actual)
}
