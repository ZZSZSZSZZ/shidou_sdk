//! Unit tests for the SDK contract constants, JSON codec, TLS pinning and errors.

use std::path::Path;

use shidou_sdk::json::{self, Value};
use shidou_sdk::{
    fingerprint_from_der, normalize_fingerprint, TlsConfig, Error, PROTOCOL_MAJOR, SCHEMA_HASH,
    SPEC_SEMVER,
};

#[test]
fn contract_constants_match_shidou_spec() {
    assert_eq!(PROTOCOL_MAJOR, shidou_spec::PROTOCOL_MAJOR);
    assert_eq!(PROTOCOL_MAJOR, 4);
    assert_eq!(SCHEMA_HASH, shidou_spec::SCHEMA_HASH);
    assert_eq!(SCHEMA_HASH.len(), 64);
    assert_eq!(SPEC_SEMVER, shidou_spec::SPEC_SEMVER);
    assert_eq!(SPEC_SEMVER, "4.0.0");
}

#[test]
fn sha256_vectors_and_fingerprint_normalization() {
    assert_eq!(
        shidou_sdk::tls::sha256_hex(b"abc"),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let digest = fingerprint_from_der(b"abc");
    assert_eq!(
        digest,
        shidou_sdk::tls::sha256_bytes(b"abc"),
        "fingerprint_from_der must hash the DER bytes with SHA-256"
    );
    let upper = "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD";
    assert_eq!(normalize_fingerprint(upper).unwrap(), digest);
    assert_eq!(
        normalize_fingerprint(&format!("sha256:{}", hex::encode(digest))).unwrap(),
        digest
    );
    let grouped = "ba:78:16:bf:8f:01:cf:ea:41:41:40:de:5d:ae:22:23:b0:03:61:a3:96:17:7a:9c:b4:10:ff:61:f2:00:15:ad";
    assert_eq!(normalize_fingerprint(grouped).unwrap(), digest);
    assert_eq!(
        normalize_fingerprint("ba-78-16-bf-8f-01-cf-ea-41-41-40-de-5d-ae-22-23-b0-03-61-a3-96-17-7a-9c-b4-10-ff-61-f2-00-15-ad").unwrap(),
        digest
    );
    assert!(matches!(normalize_fingerprint("zz").unwrap_err(), Error::TlsPin(_)));
    assert!(matches!(
        normalize_fingerprint(&"ab".repeat(31)).unwrap_err(),
        Error::TlsPin(_)
    ));
    assert!(matches!(
        normalize_fingerprint(&"gg".repeat(32)).unwrap_err(),
        Error::TlsPin(_)
    ));
}

#[test]
fn certificate_der_decoding_accepts_pem_and_raw_der() {
    // "ZGVyLWJ5dGVz" is base64 for "der-bytes".
    let pem = b"-----BEGIN CERTIFICATE-----\nZGVyLWJ5dGVz\n-----END CERTIFICATE-----\n";
    assert_eq!(
        shidou_sdk::tls::decode_certificate_der(pem).unwrap(),
        b"der-bytes".to_vec()
    );
    assert_eq!(
        shidou_sdk::tls::decode_certificate_der(b"der-bytes").unwrap(),
        b"der-bytes".to_vec()
    );
    assert!(shidou_sdk::tls::decode_certificate_der(b"-----BEGIN CERTIFICATE-----\n-----END CERTIFICATE-----\n").is_err());
}

#[test]
fn tls_config_resolves_fingerprint_and_certificate_file() {
    let fingerprint = "BA7816BF8F01CFEA414140DE5DAE2223B00361A396177A9CB410FF61F20015AD";
    let config = TlsConfig::from_options(None, fingerprint).unwrap();
    assert_eq!(
        config.pin_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    assert!(matches!(
        TlsConfig::from_options(None, "").unwrap_err(),
        Error::Sdk(_)
    ));

    let unique = format!(
        "shidou-sdk-test-cert-{}-{}.pem",
        std::process::id(),
        shidou_sdk::mapping::monotonic_now_ns()
    );
    let path = std::env::temp_dir().join(unique);
    let pem = "-----BEGIN CERTIFICATE-----\nZGVyLWJ5dGVz\n-----END CERTIFICATE-----\n";
    std::fs::write(&path, pem).unwrap();
    let from_file = TlsConfig::from_options(Some(Path::new(&path)), "").unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(
        from_file.pin_hex(),
        shidou_sdk::tls::sha256_hex(b"der-bytes")
    );
    assert!(matches!(
        TlsConfig::from_options(Some(Path::new("definitely/missing/cert.pem")), "").unwrap_err(),
        Error::TlsPin(_)
    ));
    assert!(matches!(
        TlsConfig::from_options(None, "not-a-fingerprint").unwrap_err(),
        Error::TlsPin(_)
    ));
}

#[test]
fn default_tls_config_uses_valid_builtin_device_ca() {
    let pem = shidou_sdk::default_device_ca_pem();
    assert!(pem.contains("-----BEGIN CERTIFICATE-----"));
    assert!(pem.contains("-----END CERTIFICATE-----"));
    let der = shidou_sdk::tls::decode_certificate_der(pem.as_bytes()).unwrap();
    let parsed = shidou_sdk::trust::validate_device_ca(&der).unwrap();
    assert_eq!(parsed.subject_cn, shidou_sdk::trust::DEVICE_CA_CN);
    assert!(parsed.is_ca);

    let cfg = TlsConfig::from_trust_options(None, "", None, false, None, None).unwrap();
    assert_eq!(cfg.trust_mode(), shidou_sdk::TlsTrustMode::DeviceCa);
}

#[test]
fn status_error_decodes_gateway_payload() {
    let status: Value = json::from_str(
        r#"{"code":2002,"name":"RPC_ERR_LEASE_REQUIRED","message":"lease required","retryable":false,"fault_code":42,"fault_short_code":"E42"}"#,
    )
    .unwrap();
    let payload: Value = json::from_str(r#"{"ok":false}"#).unwrap();
    let error = Error::status_from(&status, &payload, "shidou/rpc/control/move_preset");
    assert_eq!(error.code(), Some(2002));
    assert_eq!(error.name(), "RPC_ERR_LEASE_REQUIRED");
    assert_eq!(error.message(), "lease required");
    assert!(!error.is_protocol_mismatch());
    assert!(!error.is_tls_pin());
    assert!(!error.is_asset());
    let detail = error.status().expect("status detail");
    assert_eq!(detail.method, "shidou/rpc/control/move_preset");
    assert_eq!(detail.retryable, Some(false));
    assert_eq!(detail.fault_code, Some(42));
    assert_eq!(detail.fault_short_code, "E42");
    assert_eq!(detail.payload, payload);
    let text = error.to_string();
    assert!(text.contains("shidou/rpc/control/move_preset"));
    assert!(text.contains("lease required"));
    assert!(text.contains("2002"));

    let minimal: Value = json::from_str(r#"{"code":1234}"#).unwrap();
    let error = Error::status_from(&minimal, &payload, "shidou/rpc/x");
    assert_eq!(error.code(), Some(1234));
    assert_eq!(error.name(), "");
    assert_eq!(error.message(), "gateway RPC failed");
}

#[test]
fn handshake_and_protocol_mismatch_errors_expose_expected_contract() {
    let mismatch = Error::protocol_mismatch_parts(
        "protocol major mismatch",
        1005,
        "RPC_ERR_PROTOCOL_MISMATCH",
        Some(4),
        "abc",
    );
    assert!(mismatch.is_protocol_mismatch());
    assert_eq!(mismatch.code(), Some(1005));
    assert_eq!(mismatch.name(), "RPC_ERR_PROTOCOL_MISMATCH");
    assert_eq!(mismatch.message(), "protocol major mismatch");
    assert_eq!(mismatch.expected_protocol_major(), Some(4));
    assert_eq!(mismatch.expected_schema_hash(), "abc");
    assert_eq!(mismatch.to_string(), "protocol major mismatch");
    assert!(mismatch.status().is_none());

    let handshake = Error::handshake_parts("busy", 1001, "RPC_ERR_BUSY", None, "");
    assert!(!handshake.is_protocol_mismatch());
    assert_eq!(handshake.code(), Some(1001));
    assert_eq!(handshake.name(), "RPC_ERR_BUSY");
    assert_eq!(handshake.expected_protocol_major(), None);
    assert_eq!(handshake.expected_schema_hash(), "");

    let asset = Error::Asset("manifest missing".to_string());
    assert!(asset.is_asset());
    assert_eq!(asset.message(), "manifest missing");
    assert_eq!(asset.to_string(), "manifest missing");
    assert_eq!(asset.code(), None);
}

#[test]
fn json_value_round_trips_and_exposes_accessors() {
    let text = r#"{"a":1,"b":-2,"c":1.5,"d":"x","e":true,"f":[1,2],"g":null,"h":{"nested":3}}"#;
    let value: Value = json::from_str(text).unwrap();
    assert_eq!(json::to_string(&value).unwrap(), text);
    assert_eq!(value.get("a").and_then(Value::as_i64), Some(1));
    assert_eq!(value.get("b").and_then(Value::as_i64), Some(-2));
    assert_eq!(value.get("c").and_then(Value::as_f64), Some(1.5));
    assert_eq!(value.get("d").and_then(Value::as_str), Some("x"));
    assert_eq!(value.get("e").and_then(Value::as_bool), Some(true));
    assert_eq!(value.get("f").and_then(Value::as_array).map(Vec::len), Some(2));
    assert!(value.get("g").map(Value::is_null).unwrap_or(false));
    assert!(value.is_object());
    assert_eq!(
        value.get("h").and_then(|h| h.get("nested")).and_then(Value::as_u64),
        Some(3)
    );
    assert!(json::from_str::<Value>("{bad").is_err());
}
