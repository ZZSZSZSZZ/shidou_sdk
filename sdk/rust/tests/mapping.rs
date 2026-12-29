//! Unit tests for JSON <-> contract message mapping.

use shidou_sdk::json::{self, Value};
use shidou_sdk::mapping::{
    self, global_state_from_payload, actuator_feedback_from_payload, cartesian_move_multi_to_wire,
    cartesian_move_single_to_wire, cartesian_target_to_wire, control_mode_value,
    control_mode_value_mode, derive_system_health, group_mask_from_name, group_name_from_mask,
    group_names_from_mask, joint_angle_target_to_wire, joint_names_for_group,
    motion_summary_from_payload, nav_pose_from_payload, parse_system_health_value,
    parse_system_mode_value, pose_to_wire, set_gripper_to_wire, snapshot_payload,
    system_mode_name, twist_to_wire,
};
use shidou_spec::messages as M;

fn value(text: &str) -> Value {
    json::from_str(text).expect("valid test JSON")
}

#[test]
fn group_names_and_masks() {
    assert_eq!(group_mask_from_name("left_arm").unwrap(), 1);
    assert_eq!(group_mask_from_name(" RIGHT_ARM ").unwrap(), 2);
    assert_eq!(group_mask_from_name("grippers").unwrap(), 4);
    assert_eq!(group_mask_from_name("lift").unwrap(), 8);
    assert_eq!(group_mask_from_name("chassis").unwrap(), 16);
    assert_eq!(group_mask_from_name("whole_body").unwrap(), 31);
    assert!(group_mask_from_name("tail").is_err());
    assert_eq!(group_name_from_mask(1), "left_arm");
    assert_eq!(group_name_from_mask(31), "whole_body");
    assert_eq!(group_name_from_mask(64), "mask_64");
    assert_eq!(
        group_names_from_mask(31),
        vec!["left_arm", "right_arm", "grippers", "lift", "chassis"]
    );
    assert_eq!(group_names_from_mask(0), Vec::<String>::new());
    assert_eq!(group_mask_from_name("whole_body").unwrap(), mapping::GROUP_WHOLE_BODY);
    let left = joint_names_for_group("left_arm");
    assert_eq!(left.len(), 7);
    assert_eq!(left[0], "left_arm_joint_1");
    assert_eq!(left[6], "left_arm_joint_7");
    assert_eq!(joint_names_for_group("grippers").len(), 2);
    assert_eq!(joint_names_for_group("lift"), vec!["lift_joint"]);
    assert!(joint_names_for_group("unknown").is_empty());
}

#[test]
fn control_mode_and_monotonic_clock() {
    assert_eq!(control_mode_value_mode("CSP"), 2);
    assert_eq!(control_mode_value_mode("csp"), 2);
    assert_eq!(control_mode_value_mode("CONTROL_MODE_MIT"), 1);
    assert_eq!(control_mode_value_mode("PP"), 3);
    assert_eq!(control_mode_value_mode("vel"), 4);
    assert_eq!(control_mode_value_mode("ZERO_TORQUE"), 5);
    assert_eq!(control_mode_value_mode("DAMPING"), 6);
    assert_eq!(control_mode_value_mode("bogus"), 0);
    assert_eq!(control_mode_value(&value(r#""CSP""#)), 2);
    assert_eq!(control_mode_value(&value(r#""CONTROL_MODE_MIT""#)), 1);
    assert_eq!(control_mode_value(&value("3")), 3);
    assert_eq!(control_mode_value(&value(r#""DAMPING""#)), 6);
    assert_eq!(control_mode_value(&value("6")), 6);
    let first = mapping::monotonic_now_ns();
    let second = mapping::monotonic_now_ns();
    assert!(first > 0);
    assert!(second >= first);
}

#[test]
fn enum_parsers_accept_strings_and_integers() {
    assert_eq!(parse_system_mode_value(Some(&value(r#""OPERATIONAL""#))), M::SystemMode::SYSTEM_MODE_OPERATIONAL);
    assert_eq!(parse_system_mode_value(Some(&value(r#""system_mode_estop""#))), M::SystemMode::SYSTEM_MODE_ESTOP);
    assert_eq!(parse_system_mode_value(Some(&value("3"))), M::SystemMode(3));
    assert_eq!(parse_system_mode_value(Some(&value(r#""bogus""#))), M::SystemMode::SYSTEM_MODE_UNSPECIFIED);
    assert_eq!(parse_system_mode_value(Some(&value("99"))), M::SystemMode::SYSTEM_MODE_UNSPECIFIED);
    assert_eq!(parse_system_mode_value(None), M::SystemMode::SYSTEM_MODE_UNSPECIFIED);
    assert_eq!(system_mode_name(M::SystemMode::SYSTEM_MODE_OPERATIONAL), "OPERATIONAL");
    assert_eq!(system_mode_name(M::SystemMode::SYSTEM_MODE_ESTOP), "ESTOP");
    assert_eq!(system_mode_name(M::SystemMode::SYSTEM_MODE_UNSPECIFIED), "UNSPECIFIED");
    assert_eq!(mapping::system_health_name(M::SystemHealth::SYSTEM_HEALTH_READY), "READY");
    assert_eq!(mapping::system_health_name(M::SystemHealth::SYSTEM_HEALTH_ESTOP), "ESTOP");
    assert_eq!(mapping::group_state_name(M::GroupState::GROUP_STATE_HOLD), "HOLD");
    assert_eq!(mapping::control_mode_name(M::ControlMode::CONTROL_MODE_MIT), "MIT");
    assert_eq!(mapping::control_mode_name(M::ControlMode::CONTROL_MODE_DAMPING), "DAMPING");

    assert_eq!(
        parse_system_health_value(Some(&value(r#""ACTIVE""#))),
        M::SystemHealth::SYSTEM_HEALTH_ACTIVE
    );
    assert_eq!(
        parse_system_health_value(Some(&value(r#""SYSTEM_HEALTH_READY""#))),
        M::SystemHealth::SYSTEM_HEALTH_READY
    );
    assert_eq!(parse_system_health_value(Some(&value("1"))), M::SystemHealth::SYSTEM_HEALTH_ESTOP);
    assert_eq!(
        parse_system_health_value(Some(&value(r#""unknown""#))),
        M::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED
    );
}

#[test]
fn health_derivation_prioritizes_estop_and_fault() {
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_OPERATIONAL, true, true),
        M::SystemHealth::SYSTEM_HEALTH_ESTOP
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_ESTOP, false, false),
        M::SystemHealth::SYSTEM_HEALTH_ESTOP
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_FAULT, false, false),
        M::SystemHealth::SYSTEM_HEALTH_FAULT
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_MAINTENANCE, false, false),
        M::SystemHealth::SYSTEM_HEALTH_MAINTENANCE
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_OPERATIONAL, false, true),
        M::SystemHealth::SYSTEM_HEALTH_ACTIVE
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_OPERATIONAL, false, false),
        M::SystemHealth::SYSTEM_HEALTH_READY
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_INIT, false, false),
        M::SystemHealth::SYSTEM_HEALTH_READY
    );
    assert_eq!(
        derive_system_health(M::SystemMode::SYSTEM_MODE_UNSPECIFIED, false, false),
        M::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED
    );
}

#[test]
fn global_state_maps_motion_power_and_derives_health() {
    let payload = value(
        r#"{
            "sn": "SHIDOU-SN-1",
            "hardware_sku": "S1_SIM",
            "system_mode": "OPERATIONAL",
            "motion_enabled": true,
            "estop_latched": false,
            "mono_time_ns": 1234,
            "wall_time_ns": 5678,
            "power_source": "battery",
            "battery_present": true,
            "bus_voltage_v": 24.2,
            "mem_total_mb": 4096.0,
            "motion": {
                "system_mode": "OPERATIONAL",
                "park_before_disable": true,
                "groups": [
                    {"group_bit": 1, "group_name": "left_arm", "state": "RUNNING", "active_mode": "CSP"}
                ],
                "joints": [
                    {"joint_name": "left_arm_joint_1", "group_bit": 1, "state": "ENABLED", "active_mode": "CSP", "position": 0.5}
                ]
            }
        }"#,
    );
    let state = global_state_from_payload(&payload, None, None);
    assert_eq!(state.sn, "SHIDOU-SN-1");
    assert_eq!(state.hardware_sku, "S1_SIM");
    assert_eq!(state.system_health, M::SystemHealth::SYSTEM_HEALTH_ACTIVE);
    assert_eq!(state.mono_time_ns, 1234);
    assert_eq!(state.wall_time_ns, 5678);
    assert_eq!(state.mem_total_mb, 4096.0);
    let motion = state.motion.expect("motion summary");
    assert_eq!(motion.system_mode, M::SystemMode::SYSTEM_MODE_OPERATIONAL);
    assert!(motion.park_before_disable);
    assert_eq!(motion.mono_time_ns, 1234, "summary inherits state timestamp");
    assert_eq!(motion.groups.len(), 1);
    assert_eq!(motion.groups[0].state, M::GroupState::GROUP_STATE_RUNNING);
    assert_eq!(motion.groups[0].active_mode, M::ControlMode::CONTROL_MODE_CSP);
    assert_eq!(motion.joints.len(), 1);
    assert_eq!(motion.joints[0].joint_name, "left_arm_joint_1");
    assert_eq!(motion.joints[0].position, 0.5);
    let power = state.power.expect("power status");
    assert_eq!(power.power_source, "battery");
    assert!(power.battery_present);
    assert!((power.bus_voltage_v - 24.2).abs() < 1e-3);
    assert!(!power.estop_hw_asserted);

    let hello = value(r#"{"sn":"HELLO-SN"}"#);
    let empty = value("{}");
    let with_hello = global_state_from_payload(&empty, Some(&hello), None);
    assert_eq!(with_hello.sn, "HELLO-SN");
    assert_eq!(with_hello.system_health, M::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED);
    assert!(with_hello.motion.is_some());
    assert!(with_hello.power.is_some());

    let event = value(r#"{"ts_mono_ns": 9999}"#);
    let timed = global_state_from_payload(&value("{}"), None, Some(&event));
    assert_eq!(timed.mono_time_ns, 9999);

    let explicit = global_state_from_payload(
        &value(r#"{"system_health":"DEGRADED","estop_latched":true,"ts_mono_ns":7}"#),
        None,
        None,
    );
    assert_eq!(explicit.system_health, M::SystemHealth::SYSTEM_HEALTH_DEGRADED);
    assert!(explicit.power.as_ref().unwrap().estop_hw_asserted);

    let estop = global_state_from_payload(&value(r#"{"system_mode":"ESTOP"}"#), None, None);
    assert_eq!(estop.system_health, M::SystemHealth::SYSTEM_HEALTH_ESTOP);
}

#[test]
fn unwraps_rpc_snapshot_state_envelope() {
    let payload = value(
        r#"{
            "ok": true,
            "health": "READY",
            "state": {
                "sn": "SHIDOU-SN-WRAPPED",
                "hardware_sku": "S1",
                "system_health": "READY",
                "mono_time_ns": 222333,
                "motion": {
                    "system_mode": "OPERATIONAL",
                    "park_before_disable": false,
                    "groups": [
                        {"group_bit": 1, "group_name": "left_arm", "state": "DISABLED", "active_mode": ""}
                    ]
                },
                "power": {
                    "power_source": "EXTERNAL_DC",
                    "battery_present": false,
                    "bus_voltage_v": 24.0,
                    "bus_current_a": 1.5,
                    "estop_hw_asserted": false
                }
            }
        }"#,
    );
    let normalized = snapshot_payload(&payload);
    assert_eq!(normalized.get("sn").and_then(Value::as_str), Some("SHIDOU-SN-WRAPPED"));
    assert_eq!(normalized.get("ok").and_then(Value::as_bool), Some(true));
    assert_eq!(
        normalized.get("motion_enabled").and_then(Value::as_bool),
        Some(false)
    );
    assert_eq!(
        normalized.get("estop_latched").and_then(Value::as_bool),
        Some(false)
    );
    assert_eq!(snapshot_payload(&value(r#"{"sn":"FLAT"}"#)).get("sn").and_then(Value::as_str), Some("FLAT"));

    let state = global_state_from_payload(&payload, None, None);
    assert_eq!(state.sn, "SHIDOU-SN-WRAPPED");
    assert_eq!(state.system_health, M::SystemHealth::SYSTEM_HEALTH_READY);
    assert_eq!(state.mono_time_ns, 222333);
    let motion = state.motion.expect("motion summary");
    assert_eq!(motion.system_mode, M::SystemMode::SYSTEM_MODE_OPERATIONAL);
    assert_eq!(motion.groups.len(), 1);
    assert_eq!(motion.groups[0].state, M::GroupState::GROUP_STATE_DISABLED);
    let power = state.power.expect("power status");
    assert_eq!(power.power_source, "EXTERNAL_DC");
    assert!((power.bus_voltage_v - 24.0).abs() < 1e-3);
    assert!((power.bus_current_a - 1.5).abs() < 1e-3);
    assert!(!power.estop_hw_asserted);
}

#[test]
fn motion_summary_and_actuator_feedback_decode_items() {
    let summary = motion_summary_from_payload(
        &value(r#"{"groups":[{"group_bit":2,"group_name":"right_arm","state":"HOLD","active_mode":"MIT"}],"joints":[{"joint_name":"right_arm_joint_1","group_bit":2,"state":"ENABLED","active_mode":"CSP"}]}"#),
        Some(&value(r#"{"mono_time_ns":42}"#)),
    );
    assert_eq!(summary.mono_time_ns, 42);
    assert_eq!(summary.groups[0].group_bit, 2);
    assert_eq!(summary.groups[0].state, M::GroupState::GROUP_STATE_HOLD);
    assert_eq!(summary.groups[0].active_mode, M::ControlMode::CONTROL_MODE_MIT);
    assert_eq!(summary.joints[0].joint_name, "right_arm_joint_1");

    let feedback = actuator_feedback_from_payload(
        &value(
            r#"{
                "tick_seq": 77,
                "system_mode": "OPERATIONAL",
                "items": [
                    {"joint_name": "left_arm_joint_1", "group_bit": 1, "state": "ENABLED", "active_mode": "CSP", "position": 0.25, "temp_winding_c": 35.5},
                    {"motor_id": 9, "joint_name": "left_arm_joint_2", "group_bit": 1, "state": "FAULT", "active_mode": "MIT", "unexpected_disable": true}
                ]
            }"#,
        ),
        None,
        Some(&value(r#"{"ts_mono_ns": 88}"#)),
    );
    assert_eq!(feedback.mono_time_ns, 88);
    assert_eq!(feedback.tick_seq, 77);
    assert_eq!(feedback.system_mode, M::SystemMode::SYSTEM_MODE_OPERATIONAL);
    assert_eq!(feedback.items.len(), 2);
    assert_eq!(feedback.items[0].motor_id, 1, "missing motor_id falls back to index + 1");
    assert_eq!(feedback.items[0].state, M::ActuatorState::ACTUATOR_STATE_ENABLED);
    assert_eq!(feedback.items[0].active_mode, M::ControlMode::CONTROL_MODE_CSP);
    assert_eq!(feedback.items[0].position, 0.25);
    assert!((feedback.items[0].temp_winding_c - 35.5).abs() < 1e-3);
    assert_eq!(feedback.items[1].motor_id, 9);
    assert_eq!(feedback.items[1].state, M::ActuatorState::ACTUATOR_STATE_FAULT);
    assert!(feedback.items[1].unexpected_disable);

    let joints_fallback = actuator_feedback_from_payload(
        &value(r#"{"joints":[{"joint_name":"lift_joint","group_bit":8,"state":"DISABLED","active_mode":"PP"}]}"#),
        None,
        None,
    );
    assert_eq!(joints_fallback.items.len(), 1);
    assert_eq!(joints_fallback.items[0].joint_name, "lift_joint");
    assert_eq!(joints_fallback.items[0].state, M::ActuatorState::ACTUATOR_STATE_DISABLED);
    assert_eq!(joints_fallback.items[0].active_mode, M::ControlMode::CONTROL_MODE_PP);
}

#[test]
fn nav_pose_maps_pose_3d_and_flat_fallback() {
    let full = nav_pose_from_payload(
        &value(
            r#"{
                "map_frame": "map",
                "pose_3d": {"position": {"x": 1.5, "y": -2.5, "z": 0.5}, "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
                "velocity_body": {"linear": {"x": 0.2, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.1}},
                "relocalized": true,
                "localization_score": 0.95,
                "mono_time_ns": 10
            }"#,
        ),
        None,
        None,
    );
    assert_eq!(full.map_frame, "map");
    assert_eq!(full.mono_time_ns, 10);
    let pose = full.pose_3d.expect("pose");
    let position = pose.position.expect("position");
    assert_eq!((position.x, position.y, position.z), (1.5, -2.5, 0.5));
    assert_eq!(pose.orientation.unwrap().w, 1.0);
    let velocity = full.velocity_body.expect("velocity");
    assert_eq!(velocity.linear.unwrap().x, 0.2);
    assert_eq!(velocity.angular.unwrap().z, 0.1);
    assert!(full.relocalized);
    assert!((full.localization_score - 0.95).abs() < 1e-4);

    let flat = nav_pose_from_payload(
        &value(r#"{"frame_id":"odom","x":1.0,"y":2.0,"z":0.0,"yaw":1.5707963267948966}"#),
        None,
        Some(&value(r#"{"ts_mono_ns": 5}"#)),
    );
    assert_eq!(flat.map_frame, "odom");
    assert_eq!(flat.mono_time_ns, 5);
    let pose = flat.pose_3d.expect("pose");
    assert_eq!(pose.position.unwrap().y, 2.0);
    let quaternion = pose.orientation.expect("orientation");
    assert!((quaternion.z - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);
    assert!((quaternion.w - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-6);
    assert!(flat.velocity_body.is_none());
}

#[test]
fn outbound_targets_encode_to_wire_shape() {
    let target = M::JointAngleTarget {
        sequence: 0,
        sender_mono_ns: 0,
        planning_group: "left_arm".to_string(),
        joint_names: vec!["left_arm_joint_1".to_string()],
        positions: vec![0.25],
        max_vel: vec![0.5],
        max_accel: vec![2.0],
        duration_sec: 0.4,
        ..Default::default()
    };
    let wire = joint_angle_target_to_wire(&target, 7, 123456);
    assert_eq!(wire.get("sequence").and_then(Value::as_u64), Some(7));
    assert_eq!(wire.get("sender_mono_ns").and_then(Value::as_u64), Some(123456));
    assert_eq!(wire.get("planning_group").and_then(Value::as_str), Some("left_arm"));
    assert_eq!(
        wire.get("joint_names").and_then(Value::as_array).map(Vec::len),
        Some(1)
    );
    assert_eq!(
        wire.get("positions")
            .and_then(Value::as_array)
            .and_then(|items| items[0].as_f64()),
        Some(0.25)
    );
    assert_eq!(wire.get("duration_sec").and_then(Value::as_f64), Some(0.4));

    let explicit = M::JointAngleTarget {
        sequence: 99,
        sender_mono_ns: 555,
        ..target.clone()
    };
    let explicit_wire = joint_angle_target_to_wire(&explicit, 7, 123456);
    assert_eq!(explicit_wire.get("sequence").and_then(Value::as_u64), Some(99));
    assert_eq!(explicit_wire.get("sender_mono_ns").and_then(Value::as_u64), Some(555));
    let text = json::to_string(&wire).unwrap();
    assert!(text.contains("\"max_vel\":[0.5]"));
    assert!(text.contains("\"max_accel\":[2]") || text.contains("\"max_accel\":[2.0]"));

    let pose = M::Pose {
        position: Some(M::Vector3 {
            x: 0.3,
            y: 0.1,
            z: 0.4,
        }),
        orientation: Some(M::Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        }),
    };
    let encoded_pose = pose_to_wire(Some(&pose));
    assert_eq!(
        encoded_pose
            .get("position")
            .and_then(|p| p.get("x"))
            .and_then(Value::as_f64),
        Some(0.3)
    );
    assert_eq!(
        encoded_pose
            .get("orientation")
            .and_then(|o| o.get("w"))
            .and_then(Value::as_f64),
        Some(1.0)
    );
    assert!(pose_to_wire(None).is_null());
    let twist = M::Twist {
        linear: Some(M::Vector3 {
            x: 0.2,
            y: 0.0,
            z: 0.0,
        }),
        angular: None,
    };
    let encoded_twist = twist_to_wire(Some(&twist));
    assert_eq!(
        encoded_twist
            .get("linear")
            .and_then(|l| l.get("x"))
            .and_then(Value::as_f64),
        Some(0.2)
    );
    assert!(encoded_twist.get("angular").map(Value::is_null).unwrap_or(false));

    let cartesian = M::CartesianTarget {
        sequence: 0,
        sender_mono_ns: 0,
        planning_group: "left_arm".to_string(),
        base_frame: "base_link".to_string(),
        ee_frame: "left_ee".to_string(),
        target_pose: Some(pose.clone()),
        feedforward_vel: Some(twist),
        velocity_scale: 0.5,
    };
    let cartesian_wire = cartesian_target_to_wire(&cartesian, 11, 222);
    assert_eq!(cartesian_wire.get("sequence").and_then(Value::as_u64), Some(11));
    assert_eq!(cartesian_wire.get("base_frame").and_then(Value::as_str), Some("base_link"));
    assert_eq!(cartesian_wire.get("ee_frame").and_then(Value::as_str), Some("left_ee"));
    assert_eq!(
        cartesian_wire
            .get("feedforward_vel")
            .and_then(|v| v.get("linear"))
            .and_then(|l| l.get("x"))
            .and_then(Value::as_f64),
        Some(0.2)
    );
    assert_eq!(cartesian_wire.get("velocity_scale").and_then(Value::as_f64), Some(0.5));

    let gripper = set_gripper_to_wire(&M::SetGripperRequest {
        side: "left".to_string(),
        position: 0.5,
        max_effort: 1.0,
        max_vel: 0.2,
    });
    assert_eq!(gripper.get("side").and_then(Value::as_str), Some("left"));
    assert_eq!(gripper.get("position").and_then(Value::as_f64), Some(0.5));
    assert_eq!(gripper.get("max_effort").and_then(Value::as_f64), Some(1.0));
    assert_eq!(gripper.get("max_vel").and_then(Value::as_f64), Some(0.2));

    let single = cartesian_move_single_to_wire(&M::CartesianMoveSingleRequest {
        planning_group: "left_arm".to_string(),
        base_frame: "base_link".to_string(),
        ee_frame: "left_ee".to_string(),
        target_pose: Some(pose.clone()),
        motion_type: "JOINT".to_string(),
        velocity_scale: 0.5,
        accel_scale: 0.4,
        check_env_collision: true,
    });
    assert_eq!(single.get("motion_type").and_then(Value::as_str), Some("JOINT"));
    assert_eq!(single.get("accel_scale").and_then(Value::as_f64), Some(0.4));
    assert_eq!(single.get("check_env_collision").and_then(Value::as_bool), Some(true));
    assert!(single.get("target_pose").map(Value::is_object).unwrap_or(false));

    let multi = cartesian_move_multi_to_wire(&M::CartesianMoveMultiRequest {
        planning_group: "left_arm".to_string(),
        base_frame: "base_link".to_string(),
        ee_frame: "left_ee".to_string(),
        waypoints: vec![M::CartesianWaypoint {
            pose: Some(pose),
            blend_radius_m: 0.05,
            velocity_scale: 0.3,
        }],
        accel_scale: 0.5,
        jerk_scale: 0.25,
        check_env_collision: false,
    });
    assert_eq!(multi.get("jerk_scale").and_then(Value::as_f64), Some(0.25));
    let waypoints = multi.get("waypoints").and_then(Value::as_array).expect("waypoints");
    assert_eq!(waypoints.len(), 1);
    assert_eq!(waypoints[0].get("blend_radius_m").and_then(Value::as_f64), Some(0.05));
    assert_eq!(waypoints[0].get("velocity_scale").and_then(Value::as_f64), Some(0.3));
}
