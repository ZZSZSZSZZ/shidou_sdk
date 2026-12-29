//! Unit tests for model asset verification helpers.

use std::collections::BTreeMap;

use shidou_sdk::assets::{
    compute_assets_sha256, is_safe_relative_path, normalize_sha256, parse_manifest,
    url_encode_component,
};
use shidou_sdk::json::{self, Map, Value};
use shidou_sdk::Error;

const ROBOT_DIGEST: &str = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
const MESH_DIGEST: &str = "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb";
const AGGREGATE: &str = "b840e67c2717a47e651415ca9e75f227830c4cc76c1cc2c5f4f151f0228af8fc";

fn reference_files() -> BTreeMap<String, String> {
    let mut files = BTreeMap::new();
    files.insert("robot.urdf".to_string(), ROBOT_DIGEST.to_string());
    files.insert("meshes/base.glb".to_string(), MESH_DIGEST.to_string());
    files
}

fn manifest_json(files: &BTreeMap<String, String>, aggregate: &str) -> String {
    let mut file_map = Map::new();
    for (path, digest) in files {
        file_map.insert(path.clone(), Value::String(digest.clone()));
    }
    let mut root = Map::new();
    root.insert("schema_version".to_string(), Value::from(1u64));
    root.insert("algorithm".to_string(), Value::String("sha256".to_string()));
    root.insert("model_code".to_string(), Value::String("S1".to_string()));
    root.insert(
        "variant".to_string(),
        Value::String("dual_7x7".to_string()),
    );
    root.insert(
        "assets_sha256".to_string(),
        Value::String(aggregate.to_string()),
    );
    root.insert("files".to_string(), Value::Object(file_map));
    json::to_string(&Value::Object(root)).unwrap()
}

#[test]
fn sha256_normalization_and_aggregate() {
    assert_eq!(normalize_sha256(ROBOT_DIGEST), ROBOT_DIGEST);
    let upper = ROBOT_DIGEST.to_ascii_uppercase();
    assert_eq!(normalize_sha256(&format!("  sha256:{upper} ")), ROBOT_DIGEST);
    assert_eq!(normalize_sha256(""), "");
    assert_eq!(normalize_sha256(&"a".repeat(63)), "");
    assert_eq!(normalize_sha256(&"g".repeat(64)), "");
    assert_eq!(
        compute_assets_sha256(&reference_files()),
        AGGREGATE,
        "aggregate must hash sorted '<sha256>  <path>\\n' lines"
    );
}

#[test]
fn relative_path_safety_and_url_encoding() {
    assert!(is_safe_relative_path("robot.urdf"));
    assert!(is_safe_relative_path("meshes/base.glb"));
    assert!(is_safe_relative_path("a/b/c-d_e.f~g"));
    assert!(!is_safe_relative_path(""));
    assert!(!is_safe_relative_path("/etc/passwd"));
    assert!(!is_safe_relative_path("../escape"));
    assert!(!is_safe_relative_path("meshes/../escape"));
    assert!(!is_safe_relative_path("meshes//base.glb"));
    assert!(!is_safe_relative_path("meshes/./base.glb"));
    assert!(!is_safe_relative_path("meshes\\base.glb"));
    assert!(!is_safe_relative_path("C:/windows"));
    assert!(!is_safe_relative_path("stream:name"));
    assert!(!is_safe_relative_path("bad\u{0000}name"));
    assert!(!is_safe_relative_path("bad\u{00e9}name"));
    assert!(!is_safe_relative_path(&"a".repeat(257)));
    assert!(is_safe_relative_path(&"a".repeat(256)));

    assert_eq!(url_encode_component("meshes/base.glb"), "meshes%2Fbase.glb");
    assert_eq!(url_encode_component("a b~-_."), "a%20b~-_.");
    assert_eq!(url_encode_component("robot.urdf"), "robot.urdf");
}

#[test]
fn manifest_parsing_succeeds_with_matching_aggregate_and_header() {
    let raw = manifest_json(&reference_files(), AGGREGATE);
    let manifest = parse_manifest(raw.as_bytes(), AGGREGATE).unwrap();
    assert_eq!(manifest.assets_sha256, AGGREGATE);
    assert_eq!(manifest.model_code, "S1");
    assert_eq!(manifest.variant, "dual_7x7");
    assert_eq!(manifest.files, reference_files());
    assert_eq!(
        manifest.manifest_sha256,
        shidou_sdk::tls::sha256_hex(raw.as_bytes())
    );
    // An empty header skips the header comparison.
    let no_header = parse_manifest(raw.as_bytes(), "").unwrap();
    assert_eq!(no_header.assets_sha256, AGGREGATE);
    // Header digests are normalized.
    let prefixed_header = format!("SHA256:{}", AGGREGATE.to_ascii_uppercase());
    let normalized = parse_manifest(raw.as_bytes(), &prefixed_header).unwrap();
    assert_eq!(normalized.assets_sha256, AGGREGATE);
}

#[test]
fn manifest_parsing_rejects_invalid_inputs() {
    let raw = manifest_json(&reference_files(), AGGREGATE);

    let bad_schema = raw.replace("\"schema_version\":1", "\"schema_version\":2");
    let err = parse_manifest(bad_schema.as_bytes(), AGGREGATE).unwrap_err();
    assert!(matches!(err, Error::Asset(_)));
    assert!(err.message().contains("schema_version"));

    let bad_algorithm = raw.replace("\"algorithm\":\"sha256\"", "\"algorithm\":\"md5\"");
    let err = parse_manifest(bad_algorithm.as_bytes(), AGGREGATE).unwrap_err();
    assert!(err.message().contains("algorithm"));

    let header_mismatch = parse_manifest(raw.as_bytes(), &"0".repeat(64)).unwrap_err();
    assert!(header_mismatch.message().contains("X-Shidou-Assets-Sha256"));

    let wrong_aggregate = manifest_json(&reference_files(), &"c".repeat(64));
    let err = parse_manifest(wrong_aggregate.as_bytes(), "").unwrap_err();
    assert!(err.message().contains("aggregate"));

    let mut files = reference_files();
    files.insert("../evil".to_string(), MESH_DIGEST.to_string());
    let aggregate = compute_assets_sha256(&files);
    let unsafe_manifest = manifest_json(&files, &aggregate);
    let err = parse_manifest(unsafe_manifest.as_bytes(), "").unwrap_err();
    assert!(err.message().contains("unsafe path"));

    let mut bad_digest_files = reference_files();
    bad_digest_files.insert("robot.urdf".to_string(), "not-a-digest".to_string());
    let bad_digest_manifest = manifest_json(&bad_digest_files, AGGREGATE);
    let err = parse_manifest(bad_digest_manifest.as_bytes(), "").unwrap_err();
    assert!(err.message().contains("hash"));

    assert!(matches!(
        parse_manifest(b"not json", "").unwrap_err(),
        Error::Asset(_)
    ));
    assert!(matches!(
        parse_manifest(b"[]", "").unwrap_err(),
        Error::Asset(_)
    ));
    let missing_files = raw.replace(
        &format!(",\"files\":{{\"meshes/base.glb\":\"{MESH_DIGEST}\",\"robot.urdf\":\"{ROBOT_DIGEST}\"}}"),
        "",
    );
    assert!(matches!(
        parse_manifest(missing_files.as_bytes(), "").unwrap_err(),
        Error::Asset(_)
    ));
}
