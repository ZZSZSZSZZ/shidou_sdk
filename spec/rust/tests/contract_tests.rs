use std::collections::BTreeMap;

use shidou_spec::*;

#[test]
fn schema_hash_constants_are_consistent() {
    assert_eq!(SPEC_SEMVER, "4.0.0");
    assert_eq!(PROTOCOL_MAJOR, 4);
    assert_eq!(
        SCHEMA_HASH,
        "82bdf3a2c9f3d16fb8770c6c0f4998e64277a5036885321f253df31bf0d3d33c"
    );
    assert_eq!(SCHEMA_HASH.len(), 64);
    assert!(SCHEMA_HASH
        .bytes()
        .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte)));
    assert_eq!(SCHEMA_HASH64, 9_420_953_876_027_396_463);
    assert_eq!(SCHEMA_HASH64_HEX, &SCHEMA_HASH[..16]);
    assert_eq!(SCHEMA_HASH64_HEX, "82bdf3a2c9f3d16f");
    let parsed = u64::from_str_radix(&SCHEMA_HASH[..16], 16).expect("hex prefix");
    assert_eq!(parsed, SCHEMA_HASH64);
}

#[test]
fn enum_and_fault_code_metadata_is_consistent() {
    assert_eq!(SystemMode::SYSTEM_MODE_OPERATIONAL.0, 2);
    assert_eq!(ControlMode::CONTROL_MODE_MIT.0, 1);
    assert_eq!(ControlMode::CONTROL_MODE_CSP.0, 2);
    assert_eq!(ControlMode::CONTROL_MODE_DAMPING.0, 6);
    assert_eq!(FaultCode::MotTmp009 as u32, 0x2013_0009);
    assert_eq!(RpcStatusCode::RPC_OK as i32, 0);

    assert_eq!(ENUM_VALUES.len(), 15);
    let system_mode = ENUM_VALUES
        .iter()
        .find(|info| info.name == "SystemMode")
        .expect("SystemMode metadata");
    assert_eq!(system_mode.full_name, "shidou.v1.SystemMode");
    assert!(system_mode
        .values
        .iter()
        .any(|value| value.name == "SYSTEM_MODE_OPERATIONAL" && value.number == 2));

    assert_eq!(FAULT_CODES.len(), 41);
    assert_eq!(RPC_STATUS_CODES.len(), 26);
    let wdt = lookup_fault_code_by_short("SAF-WDT-001").expect("heartbeat fault code");
    assert_eq!(wdt.numeric, 0x4022_0001);
    assert_eq!(wdt.identifier, "SafWdt001");
    assert_eq!(wdt.severity, 4);
    assert_eq!(wdt.action_policy, "ESTOP");
    assert_eq!(lookup_fault_code(0x4022_0001).map(|info| info.short_code), Some("SAF-WDT-001"));
    assert_eq!(fault_code_short(0x4022_0001), "SAF-WDT-001");
    assert!(lookup_fault_code(0xFFFF_FFFF).is_none());

    let timeout = lookup_rpc_status_code_by_name("RPC_ERR_TIMEOUT").expect("timeout code");
    assert_eq!(timeout.numeric, 1001);
    assert_eq!(timeout.code, RpcStatusCode::RPC_ERR_TIMEOUT);
    assert!(timeout.retryable);
    assert_eq!(
        lookup_rpc_status_code(RpcStatusCode::RPC_OK).map(|info| info.name),
        Some("RPC_OK")
    );
    assert!(lookup_rpc_status_code_by_numeric(999_999).is_none());
}

#[test]
fn registry_metadata_matches_contract_tables() {
    assert_eq!(TOPICS.len(), 26);
    assert_eq!(QUERYABLES.len(), 122);
    assert_eq!(NETWORK_PORTS.len(), 4);
    assert_eq!(HOST_LOCAL_PORTS.len(), 1);
    assert_eq!(UNIX_SOCKETS.len(), 2);
    assert_eq!(
        FORBIDDEN_BOARD_PORTS,
        &[22, 80, 8012, 8080, 8081, 7446, 7447, 8765, 8766, 9200]
    );

    let motion_command = TOPICS
        .iter()
        .find(|topic| topic.id == "motion_command")
        .expect("motion_command topic");
    assert_eq!(motion_command.key_expr, "shidou/motion/command/{group}");
    assert_eq!(motion_command.max_hz, 500);
    assert_eq!(motion_command.publishers, &["shidou_control", "shidou_gateway"]);
    assert!(motion_command.offboard_exposed);
    assert!(!motion_command.retained);

    let lease = QUERYABLES
        .iter()
        .find(|queryable| queryable.key_expr == "shidou/rpc/lease/acquire_lease")
        .expect("lease acquire queryable");
    assert_eq!(lease.req, "shidou.v1.LeaseAcquireRequest");
    assert_eq!(lease.resp, "shidou.v1.LeaseAcquireResponse");
    assert!(!lease.requires_lease);

    let select_variant = QUERYABLES
        .iter()
        .find(|queryable| queryable.key_expr == "shidou/rpc/model/select_variant")
        .expect("select_variant queryable");
    assert!(!select_variant.requires_dev_profile);
    assert!(select_variant.requires_all_disabled);
    assert_eq!(select_variant.req, "shidou.v1.ModelSelectVariantRequest");
    assert_eq!(select_variant.resp, "shidou.v1.ModelSelectVariantResponse");

    let set_wiring = QUERYABLES
        .iter()
        .find(|queryable| queryable.key_expr == "shidou/rpc/model/set_wiring")
        .expect("set_wiring queryable");
    assert!(!set_wiring.requires_dev_profile);
    assert!(set_wiring.requires_all_disabled);

    let gateway = NETWORK_PORTS
        .iter()
        .find(|port| port.name == "gateway_zenoh_tls")
        .expect("gateway zenoh port");
    assert_eq!(gateway.port, 7443);
    assert_eq!(gateway.tls, "1.3");
    assert_eq!(gateway.firewall, "allow_lan");
    for port in NETWORK_PORTS.iter().map(|spec| spec.port) {
        assert!(!FORBIDDEN_BOARD_PORTS.contains(&port));
    }
}

#[test]
fn wire_codec_round_trips_and_rejects_malformed_input() {
    assert!(Empty::default().encode().is_empty());
    assert_eq!(Empty::decode(&[]).expect("empty decode"), Empty::default());

    let ack = AckResponse {
        ok: true,
        detail: "完成 ok".to_string(),
    };
    let encoded = ack.encode();
    assert_eq!(
        encoded,
        vec![0x08, 0x01, 0x12, 0x09, 0xe5, 0xae, 0x8c, 0xe6, 0x88, 0x90, 0x20, 0x6f, 0x6b]
    );
    assert_eq!(AckResponse::decode(&encoded).expect("ack decode"), ack);

    let mut with_unknown = encoded.clone();
    with_unknown.extend_from_slice(&[0x18, 0x96, 0x01, 0x22, 0x03, 0x61, 0x62, 0x63]);
    let decoded = AckResponse::decode(&with_unknown).expect("unknown fields skipped");
    assert_eq!(decoded, ack);
    assert_eq!(decoded.encode(), encoded);

    assert!(AckResponse::decode(&[0x0a, 0x01, 0xff]).is_err());
    assert!(Vector3::decode(&[0x09, 0x00]).is_err());
    assert!(AckResponse::decode(&[0x08, 0x80]).is_err());

    let absent = SetSoftLimitRequest {
        joint_name: "j".to_string(),
        lower: None,
        upper: None,
        hard_lower: None,
        hard_upper: None,
    };
    assert_eq!(hex(&absent.encode()), "0a016a");
    let zero = SetSoftLimitRequest::decode(&[
        0x0a, 0x01, 0x6a, 0x11, 0, 0, 0, 0, 0, 0, 0, 0,
    ])
    .expect("zero presence decode");
    assert_eq!(zero.lower, Some(0.0));
    assert_eq!(zero.upper, None);
    assert_eq!(
        hex(&zero.encode()),
        "0a016a110000000000000000"
    );
}

#[test]
fn wire_codec_is_deterministic_for_maps_and_unpacked_repeated_fields() {
    let mut first = OtaVersionInventory {
        app_versions: BTreeMap::new(),
        fw_versions: BTreeMap::new(),
        ..Default::default()
    };
    first
        .app_versions
        .insert("shidou.cap.slam".to_string(), "2.0.0".to_string());
    first
        .app_versions
        .insert("a".to_string(), "z".to_string());
    first
        .app_versions
        .insert("shidou.cap.nav".to_string(), "1.2.3".to_string());

    let mut second = OtaVersionInventory::default();
    second
        .app_versions
        .insert("a".to_string(), "z".to_string());
    second
        .app_versions
        .insert("shidou.cap.nav".to_string(), "1.2.3".to_string());
    second
        .app_versions
        .insert("shidou.cap.slam".to_string(), "2.0.0".to_string());

    let encoded_first = first.encode();
    let encoded_second = second.encode();
    assert_eq!(encoded_first, encoded_second);

    let decoded = OtaVersionInventory::decode(&encoded_first).expect("map decode");
    assert_eq!(decoded, first);
    assert_eq!(
        decoded.app_versions.keys().map(String::as_str).collect::<Vec<_>>(),
        vec!["a", "shidou.cap.nav", "shidou.cap.slam"]
    );

    let mut writer = Writer::new();
    writer.write_tag(5, WIRE_FIXED64);
    writer.write_double(1.5);
    writer.write_tag(5, WIRE_FIXED64);
    writer.write_double(-0.25);
    let unpacked = JointAngleTarget::decode(writer.bytes()).expect("unpacked repeated");
    assert_eq!(unpacked.positions, vec![1.5, -0.25]);
    let repacked = unpacked.encode();
    assert_eq!(&repacked[..2], &[0x2a, 0x10]);
    assert_eq!(
        JointAngleTarget::decode(&repacked).expect("packed decode").positions,
        vec![1.5, -0.25]
    );

    let unknown_enum = HandshakeInfo::decode(&[0x40, 0x63]).expect("unknown enum");
    assert_eq!(unknown_enum.build_profile.0, 99);
    assert_eq!(unknown_enum.encode(), vec![0x40, 0x63]);
}

fn hex(bytes: &[u8]) -> String {
    const DIGITS: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::new();
    for byte in bytes {
        out.push(DIGITS[(byte >> 4) as usize] as char);
        out.push(DIGITS[(byte & 0x0f) as usize] as char);
    }
    out
}
