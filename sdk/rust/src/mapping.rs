//! Lenient JSON <-> contract message mapping.
//!
//! Inbound telemetry payloads are decoded into generated `shidou_spec` message
//! types; outbound targets are encoded into the gateway's JSON wire shape.

use std::sync::OnceLock;
use std::time::Instant;

use shidou_spec::messages as M;

use crate::error::Error;
use crate::json::{Map, Number, Value};

pub const GROUP_LEFT_ARM: u32 = 1;
pub const GROUP_RIGHT_ARM: u32 = 2;
pub const GROUP_DUAL_ARM: u32 = 3;
pub const GROUP_GRIPPERS: u32 = 4;
pub const GROUP_LIFT: u32 = 8;
pub const GROUP_CHASSIS: u32 = 16;
pub const GROUP_WHOLE_BODY: u32 = 31;

const MONOTONIC_EPOCH_OFFSET_NS: u64 = 1_000_000_000;

/// Monotonic timestamp in nanoseconds (nonzero origin, never wall-clock).
pub fn monotonic_now_ns() -> u64 {
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    let epoch = EPOCH.get_or_init(Instant::now);
    MONOTONIC_EPOCH_OFFSET_NS.saturating_add(epoch.elapsed().as_nanos() as u64)
}

pub fn normalize_group_name(name: &str) -> String {
    name.trim().to_ascii_lowercase()
}

pub fn group_mask_from_name(name: &str) -> Result<u32, Error> {
    let key = normalize_group_name(name);
    match key.as_str() {
        "left_arm" => Ok(GROUP_LEFT_ARM),
        "right_arm" => Ok(GROUP_RIGHT_ARM),
        "dual_arm" => Ok(GROUP_DUAL_ARM),
        "grippers" => Ok(GROUP_GRIPPERS),
        "lift" => Ok(GROUP_LIFT),
        "chassis" => Ok(GROUP_CHASSIS),
        "whole_body" => Ok(GROUP_WHOLE_BODY),
        _ => Err(Error::Sdk(format!("unknown actuator group: {name}"))),
    }
}

pub fn group_name_from_mask(mask: u32) -> String {
    match mask {
        GROUP_LEFT_ARM => "left_arm".to_string(),
        GROUP_RIGHT_ARM => "right_arm".to_string(),
        GROUP_DUAL_ARM => "dual_arm".to_string(),
        GROUP_GRIPPERS => "grippers".to_string(),
        GROUP_LIFT => "lift".to_string(),
        GROUP_CHASSIS => "chassis".to_string(),
        GROUP_WHOLE_BODY => "whole_body".to_string(),
        other => format!("mask_{other}"),
    }
}

pub fn group_names_from_mask(mask: u32) -> Vec<String> {
    let mut names = Vec::new();
    if mask == 0 {
        return names;
    }
    for (bit, name) in [
        (GROUP_LEFT_ARM, "left_arm"),
        (GROUP_RIGHT_ARM, "right_arm"),
        (GROUP_GRIPPERS, "grippers"),
        (GROUP_LIFT, "lift"),
        (GROUP_CHASSIS, "chassis"),
    ] {
        if mask & bit != 0 {
            names.push(name.to_string());
        }
    }
    names
}

pub fn joint_names_for_group(group: &str) -> Vec<String> {
    match normalize_group_name(group).as_str() {
        "left_arm" => (1..=7).map(|i| format!("left_arm_joint_{i}")).collect(),
        "right_arm" => (1..=7).map(|i| format!("right_arm_joint_{i}")).collect(),
        "dual_arm" => (1..=7)
            .map(|i| format!("left_arm_joint_{i}"))
            .chain((1..=7).map(|i| format!("right_arm_joint_{i}")))
            .collect(),
        "grippers" => vec![
            "left_gripper_joint".to_string(),
            "right_gripper_joint".to_string(),
        ],
        "lift" => vec!["lift_joint".to_string()],
        "chassis" => vec![
            "chassis_left_wheel_joint".to_string(),
            "chassis_right_wheel_joint".to_string(),
        ],
        _ => Vec::new(),
    }
}

pub fn control_mode_value_mode(mode: &str) -> i32 {
    let mut key = mode.trim().to_ascii_uppercase();
    if let Some(rest) = key.strip_prefix("CONTROL_MODE_") {
        key = rest.to_string();
    }
    match key.as_str() {
        "MIT" => 1,
        "CSP" => 2,
        "PP" => 3,
        "VEL" => 4,
        "ZERO_TORQUE" => 5,
        "DAMPING" => 6,
        _ => 0,
    }
}

// ---------------------------------------------------------------------------
// Lenient readers
// ---------------------------------------------------------------------------

fn number_or(object: &Value, key: &str, fallback: f64) -> f64 {
    match object.get(key).and_then(Value::as_f64) {
        Some(value) if value.is_finite() => value,
        _ => fallback,
    }
}

fn int_or(object: &Value, key: &str, fallback: i64) -> i64 {
    object.get(key).and_then(Value::as_i64).unwrap_or(fallback)
}

fn uint_or(object: &Value, key: &str, fallback: u64) -> u64 {
    match object.get(key) {
        Some(Value::Number(Number::PosInt(value))) => *value,
        Some(Value::Number(Number::NegInt(value))) => {
            if *value < 0 {
                fallback
            } else {
                *value as u64
            }
        }
        Some(Value::Number(Number::Float(value))) => {
            if value.is_finite() && *value >= 0.0 {
                *value as u64
            } else {
                fallback
            }
        }
        _ => fallback,
    }
}

fn nonneg_u32(object: &Value, key: &str, fallback: u32) -> u32 {
    let raw = int_or(object, key, fallback as i64);
    if raw < 0 {
        0
    } else {
        raw as u32
    }
}

fn string_or<'a>(object: &'a Value, key: &str, fallback: &'a str) -> &'a str {
    object.get(key).and_then(Value::as_str).unwrap_or(fallback)
}

fn bool_or(object: &Value, key: &str, fallback: bool) -> bool {
    match object.get(key) {
        Some(Value::Bool(value)) => *value,
        Some(Value::Number(Number::PosInt(value))) => *value != 0,
        Some(Value::Number(Number::NegInt(value))) => *value != 0,
        Some(Value::Number(Number::Float(value))) => *value != 0.0,
        _ => fallback,
    }
}

fn enum_int(value: Option<&Value>) -> Option<i64> {
    let value = value?;
    if let Some(raw) = value.as_i64() {
        return Some(raw);
    }
    if let Some(raw) = value.as_f64() {
        if raw.is_finite() && raw.fract() == 0.0 {
            return Some(raw as i64);
        }
    }
    None
}

fn trim_upper(value: &str) -> String {
    value.trim().to_ascii_uppercase()
}

fn timestamp_ns(payload: &Value, event: Option<&Value>) -> u64 {
    if payload.get("ts_mono_ns").is_some() {
        return uint_or(payload, "ts_mono_ns", 0);
    }
    if payload.get("mono_time_ns").is_some() {
        return uint_or(payload, "mono_time_ns", 0);
    }
    if let Some(event) = event {
        if event.get("ts_mono_ns").is_some() {
            return uint_or(event, "ts_mono_ns", 0);
        }
        return uint_or(event, "mono_time_ns", 0);
    }
    0
}

pub fn parse_system_mode_value(value: Option<&Value>) -> M::SystemMode {
    match value {
        Some(Value::String(text)) => {
            let mut key = trim_upper(text);
            if let Some(rest) = key.strip_prefix("SYSTEM_MODE_") {
                key = rest.to_string();
            }
            M::SystemMode(match key.as_str() {
                "INIT" => 1,
                "OPERATIONAL" => 2,
                "MAINTENANCE" => 3,
                "FAULT" => 4,
                "ESTOP" => 5,
                _ => 0,
            })
        }
        other => match enum_int(other) {
            Some(raw) if (0..=5).contains(&raw) => M::SystemMode(raw as i32),
            _ => M::SystemMode(0),
        },
    }
}

pub fn parse_system_health_value(value: Option<&Value>) -> M::SystemHealth {
    match value {
        Some(Value::String(text)) => {
            let mut key = trim_upper(text);
            if let Some(rest) = key.strip_prefix("SYSTEM_HEALTH_") {
                key = rest.to_string();
            }
            M::SystemHealth(match key.as_str() {
                "ESTOP" => 1,
                "FAULT" => 2,
                "SAFE_STOP" => 3,
                "UPDATING" => 4,
                "MAINTENANCE" => 5,
                "DEGRADED" => 6,
                "ACTIVE" => 7,
                "READY" => 8,
                "BOOTING" => 9,
                _ => 0,
            })
        }
        other => match enum_int(other) {
            Some(raw) if (0..=9).contains(&raw) => M::SystemHealth(raw as i32),
            _ => M::SystemHealth(0),
        },
    }
}

fn parse_actuator_state_value(value: Option<&Value>) -> M::ActuatorState {
    match value {
        Some(Value::String(text)) => {
            let mut key = trim_upper(text);
            if let Some(rest) = key.strip_prefix("ACTUATOR_STATE_") {
                key = rest.to_string();
            }
            M::ActuatorState(match key.as_str() {
                "DISABLED" => 1,
                "ENABLING" => 2,
                "ENABLED" => 3,
                "DISABLING" => 4,
                "FAULT" => 5,
                "COMM_LOST" => 6,
                _ => 0,
            })
        }
        other => match enum_int(other) {
            Some(raw) if (0..=6).contains(&raw) => M::ActuatorState(raw as i32),
            _ => M::ActuatorState(0),
        },
    }
}

fn parse_control_mode_value(value: Option<&Value>) -> M::ControlMode {
    match value {
        Some(Value::String(text)) => {
            let mut key = trim_upper(text);
            if let Some(rest) = key.strip_prefix("CONTROL_MODE_") {
                key = rest.to_string();
            }
            M::ControlMode(match key.as_str() {
                "MIT" => 1,
                "CSP" => 2,
                "PP" => 3,
                "VEL" => 4,
                "ZERO_TORQUE" => 5,
                "DAMPING" => 6,
                _ => 0,
            })
        }
        other => match enum_int(other) {
            Some(raw) if (0..=6).contains(&raw) => M::ControlMode(raw as i32),
            _ => M::ControlMode(0),
        },
    }
}

fn parse_group_state_value(value: Option<&Value>) -> M::GroupState {
    match value {
        Some(Value::String(text)) => {
            let mut key = trim_upper(text);
            if let Some(rest) = key.strip_prefix("GROUP_STATE_") {
                key = rest.to_string();
            }
            M::GroupState(match key.as_str() {
                "DISABLED" => 1,
                "ENABLING" => 2,
                "HOLD" => 3,
                "RUNNING" => 4,
                "STOPPING" => 5,
                "GROUP_FAULT" => 6,
                _ => 0,
            })
        }
        other => match enum_int(other) {
            Some(raw) if (0..=6).contains(&raw) => M::GroupState(raw as i32),
            _ => M::GroupState(0),
        },
    }
}

pub fn control_mode_value(value: &Value) -> i32 {
    parse_control_mode_value(Some(value)).value()
}

pub fn system_mode_name(mode: M::SystemMode) -> &'static str {
    match mode.value() {
        1 => "INIT",
        2 => "OPERATIONAL",
        3 => "MAINTENANCE",
        4 => "FAULT",
        5 => "ESTOP",
        _ => "UNSPECIFIED",
    }
}

pub fn system_health_name(health: M::SystemHealth) -> &'static str {
    match health.value() {
        1 => "ESTOP",
        2 => "FAULT",
        3 => "SAFE_STOP",
        4 => "UPDATING",
        5 => "MAINTENANCE",
        6 => "DEGRADED",
        7 => "ACTIVE",
        8 => "READY",
        9 => "BOOTING",
        _ => "UNSPECIFIED",
    }
}

pub fn group_state_name(state: M::GroupState) -> &'static str {
    match state.value() {
        1 => "DISABLED",
        2 => "ENABLING",
        3 => "HOLD",
        4 => "RUNNING",
        5 => "STOPPING",
        6 => "GROUP_FAULT",
        _ => "UNSPECIFIED",
    }
}

pub fn control_mode_name(mode: M::ControlMode) -> &'static str {
    match mode.value() {
        1 => "MIT",
        2 => "CSP",
        3 => "PP",
        4 => "VEL",
        5 => "ZERO_TORQUE",
        6 => "DAMPING",
        _ => "UNSPECIFIED",
    }
}

pub fn derive_system_health(
    mode: M::SystemMode,
    estop_latched: bool,
    motion_enabled: bool,
) -> M::SystemHealth {
    if estop_latched || mode == M::SystemMode::SYSTEM_MODE_ESTOP {
        return M::SystemHealth::SYSTEM_HEALTH_ESTOP;
    }
    match mode.value() {
        4 => M::SystemHealth::SYSTEM_HEALTH_FAULT,
        3 => M::SystemHealth::SYSTEM_HEALTH_MAINTENANCE,
        2 => {
            if motion_enabled {
                M::SystemHealth::SYSTEM_HEALTH_ACTIVE
            } else {
                M::SystemHealth::SYSTEM_HEALTH_READY
            }
        }
        1 => M::SystemHealth::SYSTEM_HEALTH_READY,
        _ => M::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED,
    }
}

// ---------------------------------------------------------------------------
// Inbound mapping
// ---------------------------------------------------------------------------

fn parse_rotation(value: &Value) -> M::Quaternion {
    let mut quaternion = M::Quaternion {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    };
    if value.is_object() {
        if value.get("w").is_some() || value.get("x").is_some() {
            quaternion.x = number_or(value, "x", 0.0);
            quaternion.y = number_or(value, "y", 0.0);
            quaternion.z = number_or(value, "z", 0.0);
            quaternion.w = number_or(value, "w", 1.0);
            return quaternion;
        }
        let half = number_or(value, "yaw", 0.0) * 0.5;
        quaternion.z = half.sin();
        quaternion.w = half.cos();
        return quaternion;
    }
    if let Some(items) = value.as_array() {
        if items.len() >= 4 {
            quaternion.x = items[0].as_f64().unwrap_or(0.0);
            quaternion.y = items[1].as_f64().unwrap_or(0.0);
            quaternion.z = items[2].as_f64().unwrap_or(0.0);
            quaternion.w = items[3].as_f64().unwrap_or(1.0);
        }
    }
    quaternion
}

fn parse_feedback_item(item: &Value, index: usize, fallback_motor_id: bool) -> M::ActuatorFeedbackItem {
    let motor_id = match item.get("motor_id").and_then(Value::as_i64) {
        Some(raw) => raw.max(0) as u32,
        None => {
            if fallback_motor_id {
                (index + 1) as u32
            } else {
                0
            }
        }
    };
    M::ActuatorFeedbackItem {
        motor_id,
        joint_name: string_or(item, "joint_name", "").to_string(),
        group_bit: nonneg_u32(item, "group_bit", 0),
        state: parse_actuator_state_value(item.get("state")),
        active_mode: parse_control_mode_value(item.get("active_mode")),
        position: number_or(item, "position", 0.0),
        velocity: number_or(item, "velocity", 0.0),
        torque: number_or(item, "torque", 0.0),
        motor_raw_position: number_or(item, "motor_raw_position", 0.0),
        temp_winding_c: number_or(item, "temp_winding_c", 0.0) as f32,
        temp_driver_c: number_or(item, "temp_driver_c", 0.0) as f32,
        bus_voltage_v: number_or(item, "bus_voltage_v", 0.0) as f32,
        raw_vendor_fault: nonneg_u32(item, "raw_vendor_fault", 0),
        unexpected_disable: bool_or(item, "unexpected_disable", false),
        drive_reboot_detected: bool_or(item, "drive_reboot_detected", false),
    }
}

pub fn motion_summary_from_payload(payload: &Value, event: Option<&Value>) -> M::MotionSummary {
    let empty = Value::Object(Map::new());
    let data = if payload.is_object() { payload } else { &empty };
    let mut summary = M::MotionSummary {
        mono_time_ns: timestamp_ns(data, event),
        system_mode: parse_system_mode_value(data.get("system_mode")),
        maint_submode: M::MaintenanceSubmode::MAINTENANCE_SUBMODE_UNSPECIFIED,
        calibration_state: M::CalibrationState::CALIBRATION_STATE_UNSPECIFIED,
        park_before_disable: bool_or(data, "park_before_disable", false),
        groups: Vec::new(),
        joints: Vec::new(),
    };
    if let Some(groups) = data.get("groups").and_then(Value::as_array) {
        for item in groups {
            if !item.is_object() {
                continue;
            }
            summary.groups.push(M::MotionGroupStatus {
                group_bit: nonneg_u32(item, "group_bit", 0),
                group_name: string_or(item, "group_name", "").to_string(),
                state: parse_group_state_value(item.get("state")),
                active_mode: parse_control_mode_value(item.get("active_mode")),
                active_fault_code: nonneg_u32(item, "active_fault_code", 0),
                active_fault_short: string_or(item, "active_fault_short", "").to_string(),
            });
        }
    }
    if let Some(joints) = data.get("joints").and_then(Value::as_array) {
        for (index, item) in joints.iter().enumerate() {
            if item.is_object() {
                summary.joints.push(parse_feedback_item(item, index, false));
            }
        }
    }
    summary
}

pub fn snapshot_payload(payload: &Value) -> Value {
    let raw = match payload.as_object() {
        Some(map) => map,
        None => return payload.clone(),
    };
    let mut snapshot = match raw.get("state").filter(|value| value.is_object()) {
        Some(state) => state.clone(),
        None => return payload.clone(),
    };
    let snapshot_map = match snapshot.as_object_mut() {
        Some(map) => map,
        None => return payload.clone(),
    };
    for key in [
        "caller_auth",
        "ok",
        "health",
        "summary_zh",
        "mono_ns",
        "wall_ns",
        "ts_mono_ns",
        "routed_via",
    ] {
        if !snapshot_map.contains_key(key) {
            if let Some(value) = raw.get(key) {
                snapshot_map.insert(key.to_string(), value.clone());
            }
        }
    }
    let motion = snapshot_map
        .get("motion")
        .filter(|value| value.is_object())
        .cloned();
    if !snapshot_map.contains_key("motion_enabled") {
        let mut motion_enabled = false;
        if let Some(groups) = motion
            .as_ref()
            .and_then(|value| value.get("groups"))
            .and_then(Value::as_array)
        {
            for group in groups {
                if !group.is_object() {
                    continue;
                }
                let group_state = string_or(group, "state", "").trim().to_ascii_uppercase();
                let group_state_key = group_state
                    .strip_prefix("GROUP_STATE_")
                    .unwrap_or(group_state.as_str());
                if matches!(
                    group_state_key,
                    "ENABLING" | "HOLD" | "RUNNING" | "STOPPING"
                ) {
                    motion_enabled = true;
                    break;
                }
            }
        }
        snapshot_map.insert(
            "motion_enabled".to_string(),
            Value::Bool(motion_enabled),
        );
    }
    if !snapshot_map.contains_key("estop_latched") {
        let health = snapshot_map
            .get("system_health")
            .and_then(Value::as_str)
            .or_else(|| raw.get("health").and_then(Value::as_str))
            .unwrap_or("")
            .trim()
            .to_ascii_uppercase();
        let health_key = health
            .strip_prefix("SYSTEM_HEALTH_")
            .unwrap_or(health.as_str());
        let mode = motion
            .as_ref()
            .and_then(|value| value.get("system_mode"))
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_ascii_uppercase();
        let mode_key = mode
            .strip_prefix("SYSTEM_MODE_")
            .unwrap_or(mode.as_str());
        let power_estop = snapshot_map
            .get("power")
            .filter(|value| value.is_object())
            .map(|power| bool_or(power, "estop_hw_asserted", false))
            .unwrap_or(false);
        snapshot_map.insert(
            "estop_latched".to_string(),
            Value::Bool(health_key == "ESTOP" || mode_key == "ESTOP" || power_estop),
        );
    }
    snapshot
}

pub fn global_state_from_payload(
    payload: &Value,
    hello: Option<&Value>,
    event: Option<&Value>,
) -> M::RobotGlobalState {
    let empty = Value::Object(Map::new());
    let raw = if payload.is_object() { payload } else { &empty };
    let data = raw
        .get("state")
        .filter(|value| value.is_object())
        .unwrap_or(raw);
    let motion_data = data.get("motion").filter(|value| value.is_object());
    let power_data = data
        .get("power")
        .filter(|value| value.is_object())
        .unwrap_or(data);
    let power_string = |keys: &[&str]| -> String {
        for source in [power_data, data] {
            for key in keys {
                if let Some(value) = source.get(key) {
                    if !value.is_null() {
                        return value.as_str().unwrap_or("").to_string();
                    }
                }
            }
        }
        String::new()
    };
    let power_number = |keys: &[&str], fallback: f64| -> f64 {
        for source in [power_data, data] {
            for key in keys {
                if let Some(value) = source.get(key) {
                    if !value.is_null() {
                        return match value.as_f64() {
                            Some(number) if number.is_finite() => number,
                            _ => fallback,
                        };
                    }
                }
            }
        }
        fallback
    };
    let power_bool = |keys: &[&str], fallback: bool| -> bool {
        for source in [power_data, data] {
            for key in keys {
                if let Some(value) = source.get(key) {
                    if !value.is_null() {
                        return match value {
                            Value::Bool(number) => *number,
                            _ => bool_or(source, key, fallback),
                        };
                    }
                }
            }
        }
        fallback
    };
    let power_optional = |keys: &[&str]| -> Option<f32> {
        for source in [power_data, data] {
            for key in keys {
                if let Some(value) = source.get(key) {
                    if !value.is_null() {
                        return value
                            .as_f64()
                            .filter(|number| number.is_finite())
                            .map(|number| number as f32);
                    }
                }
            }
        }
        None
    };
    let mut sn = string_or(data, "sn", "").to_string();
    if sn.is_empty() {
        if let Some(hello) = hello {
            sn = string_or(hello, "sn", "").to_string();
        }
    }
    let mode = match data.get("system_mode") {
        Some(value) if !value.is_null() => parse_system_mode_value(Some(value)),
        _ => parse_system_mode_value(motion_data.and_then(|motion| motion.get("system_mode"))),
    };
    let estop = match data.get("estop_latched") {
        Some(value) if !value.is_null() => bool_or(data, "estop_latched", false),
        _ => power_bool(&["estop_hw_asserted"], false),
    };
    let motion_enabled = if let Some(value) = data.get("motion_enabled") {
        if value.is_null() {
            false
        } else {
            bool_or(data, "motion_enabled", false)
        }
    } else if let Some(motion) = motion_data {
        motion
            .get("groups")
            .and_then(Value::as_array)
            .map(|groups| {
                groups.iter().any(|group| {
                    if !group.is_object() {
                        return false;
                    }
                    let group_state = string_or(group, "state", "").trim().to_ascii_uppercase();
                    let group_state_key = group_state
                        .strip_prefix("GROUP_STATE_")
                        .unwrap_or(group_state.as_str());
                    matches!(
                        group_state_key,
                        "ENABLING" | "HOLD" | "RUNNING" | "STOPPING"
                    )
                })
            })
            .unwrap_or(false)
    } else {
        false
    };
    let health = match data.get("system_health") {
        Some(value) if !value.is_null() => parse_system_health_value(Some(value)),
        _ => derive_system_health(mode, estop, motion_enabled),
    };
    let mono_time_ns = timestamp_ns(data, event);
    let motion = match motion_data {
        Some(value) => {
            let mut summary = motion_summary_from_payload(value, event);
            if summary.mono_time_ns == 0 {
                summary.mono_time_ns = mono_time_ns;
            }
            summary
        }
        None => M::MotionSummary {
            mono_time_ns,
            system_mode: mode,
            ..Default::default()
        },
    };
    let power = M::PowerStatus {
        mono_time_ns,
        power_source: power_string(&["power_source"]),
        battery_present: power_bool(&["battery_present"], false),
        bus_voltage_v: power_number(&["bus_voltage_v", "voltage_v"], 0.0) as f32,
        bus_current_a: power_number(&["bus_current_a", "current_a"], 0.0) as f32,
        soc_pct: power_optional(&["soc_pct", "battery_pct"]),
        battery_temp_c: power_optional(&["battery_temp_c"]),
        estop_hw_asserted: power_bool(&["estop_hw_asserted"], estop),
        ..Default::default()
    };
    M::RobotGlobalState {
        mono_time_ns,
        wall_time_ns: uint_or(data, "wall_time_ns", 0),
        sn,
        alias: string_or(data, "alias", "").to_string(),
        hardware_sku: string_or(data, "hardware_sku", "").to_string(),
        system_health: health,
        active_summary_zh: string_or(data, "active_summary_zh", "").to_string(),
        motion: Some(motion),
        power: Some(power),
        var_disk_used_pct: number_or(data, "var_disk_used_pct", 0.0) as f32,
        mem_used_mb: number_or(data, "mem_used_mb", 0.0) as f32,
        mem_total_mb: number_or(data, "mem_total_mb", 0.0) as f32,
        ..Default::default()
    }
}

pub fn actuator_feedback_from_payload(
    payload: &Value,
    _hello: Option<&Value>,
    event: Option<&Value>,
) -> M::ActuatorFeedback {
    let empty = Value::Object(Map::new());
    let data = if payload.is_object() { payload } else { &empty };
    let mut feedback = M::ActuatorFeedback {
        mono_time_ns: timestamp_ns(data, event),
        tick_seq: uint_or(data, "tick_seq", 0),
        system_mode: parse_system_mode_value(data.get("system_mode")),
        maint_submode: M::MaintenanceSubmode::MAINTENANCE_SUBMODE_UNSPECIFIED,
        items: Vec::new(),
    };
    let raw_items = data
        .get("items")
        .and_then(Value::as_array)
        .or_else(|| data.get("joints").and_then(Value::as_array))
        .or_else(|| data.get("actuators").and_then(Value::as_array));
    if let Some(items) = raw_items {
        for (index, item) in items.iter().enumerate() {
            if item.is_object() {
                feedback.items.push(parse_feedback_item(item, index, true));
            }
        }
    }
    feedback
}

pub fn nav_pose_from_payload(
    payload: &Value,
    _hello: Option<&Value>,
    event: Option<&Value>,
) -> M::NavPoseState {
    let empty = Value::Object(Map::new());
    let data = if payload.is_object() { payload } else { &empty };
    let map_frame = if data.get("frame_id").is_some() {
        string_or(data, "frame_id", "")
    } else {
        string_or(data, "map_frame", "")
    };
    let pose_3d = match data.get("pose_3d") {
        Some(raw_pose) if raw_pose.is_object() => {
            let raw_pos = raw_pose
                .get("position")
                .filter(|value| value.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(Map::new()));
            let position = M::Vector3 {
                x: number_or(&raw_pos, "x", 0.0),
                y: number_or(&raw_pos, "y", 0.0),
                z: number_or(&raw_pos, "z", 0.0),
            };
            let orientation = raw_pose.get("orientation").map(parse_rotation);
            M::Pose {
                position: Some(position),
                orientation,
            }
        }
        _ => {
            let position = M::Vector3 {
                x: number_or(data, "x", 0.0),
                y: number_or(data, "y", 0.0),
                z: number_or(data, "z", 0.0),
            };
            let half = number_or(data, "yaw", 0.0) * 0.5;
            M::Pose {
                position: Some(position),
                orientation: Some(M::Quaternion {
                    x: 0.0,
                    y: 0.0,
                    z: half.sin(),
                    w: half.cos(),
                }),
            }
        }
    };
    let velocity_body = data
        .get("velocity_body")
        .filter(|value| value.is_object())
        .map(|raw_velocity| {
            let raw_linear = raw_velocity
                .get("linear")
                .filter(|value| value.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(Map::new()));
            let raw_angular = raw_velocity
                .get("angular")
                .filter(|value| value.is_object())
                .cloned()
                .unwrap_or_else(|| Value::Object(Map::new()));
            M::Twist {
                linear: Some(M::Vector3 {
                    x: number_or(&raw_linear, "x", 0.0),
                    y: number_or(&raw_linear, "y", 0.0),
                    z: number_or(&raw_linear, "z", 0.0),
                }),
                angular: Some(M::Vector3 {
                    x: number_or(&raw_angular, "x", 0.0),
                    y: number_or(&raw_angular, "y", 0.0),
                    z: number_or(&raw_angular, "z", 0.0),
                }),
            }
        });
    M::NavPoseState {
        mono_time_ns: timestamp_ns(data, event),
        map_frame: map_frame.to_string(),
        pose_3d: Some(pose_3d),
        velocity_body,
        relocalized: bool_or(data, "relocalized", false),
        localization_score: number_or(data, "localization_score", 0.0) as f32,
    }
}

// ---------------------------------------------------------------------------
// Outbound mapping
// ---------------------------------------------------------------------------

pub(crate) fn f64_value(value: f64) -> Value {
    Value::Number(Number::Float(if value.is_finite() { value } else { 0.0 }))
}

fn f64_array(values: &[f64]) -> Value {
    Value::Array(values.iter().map(|value| f64_value(*value)).collect())
}

fn string_array(values: &[String]) -> Value {
    Value::Array(
        values
            .iter()
            .map(|value| Value::String(value.clone()))
            .collect(),
    )
}

fn object(pairs: Vec<(&str, Value)>) -> Value {
    let mut map = Map::new();
    for (key, value) in pairs {
        map.insert(key.to_string(), value);
    }
    Value::Object(map)
}

pub fn vector3_to_wire(value: &M::Vector3) -> Value {
    object(vec![
        ("x", f64_value(value.x)),
        ("y", f64_value(value.y)),
        ("z", f64_value(value.z)),
    ])
}

pub fn quaternion_to_wire(value: &M::Quaternion) -> Value {
    object(vec![
        ("x", f64_value(value.x)),
        ("y", f64_value(value.y)),
        ("z", f64_value(value.z)),
        ("w", f64_value(value.w)),
    ])
}

pub fn pose_to_wire(pose: Option<&M::Pose>) -> Value {
    match pose {
        None => Value::Null,
        Some(pose) => object(vec![
            (
                "position",
                pose.position
                    .as_ref()
                    .map(vector3_to_wire)
                    .unwrap_or(Value::Null),
            ),
            (
                "orientation",
                pose.orientation
                    .as_ref()
                    .map(quaternion_to_wire)
                    .unwrap_or(Value::Null),
            ),
        ]),
    }
}

pub fn twist_to_wire(twist: Option<&M::Twist>) -> Value {
    match twist {
        None => Value::Null,
        Some(twist) => object(vec![
            (
                "linear",
                twist
                    .linear
                    .as_ref()
                    .map(vector3_to_wire)
                    .unwrap_or(Value::Null),
            ),
            (
                "angular",
                twist
                    .angular
                    .as_ref()
                    .map(vector3_to_wire)
                    .unwrap_or(Value::Null),
            ),
        ]),
    }
}

pub fn joint_angle_target_to_wire(
    target: &M::JointAngleTarget,
    sequence: u64,
    sender_mono_ns: u64,
) -> Value {
    let mut entries = vec![
        (
            "sequence",
            Value::from(if target.sequence != 0 {
                target.sequence
            } else {
                sequence
            }),
        ),
        (
            "sender_mono_ns",
            Value::from(if target.sender_mono_ns != 0 {
                target.sender_mono_ns
            } else {
                sender_mono_ns
            }),
        ),
        (
            "planning_group",
            Value::String(target.planning_group.clone()),
        ),
        ("joint_names", string_array(&target.joint_names)),
        ("positions", f64_array(&target.positions)),
        ("max_vel", f64_array(&target.max_vel)),
        ("max_accel", f64_array(&target.max_accel)),
        ("duration_sec", f64_value(target.duration_sec)),
    ];
    if !target.velocities.is_empty() {
        entries.push(("velocities", f64_array(&target.velocities)));
    }
    if !target.effort_ff.is_empty() {
        entries.push(("effort_ff", f64_array(&target.effort_ff)));
    }
    if !target.kp.is_empty() {
        entries.push(("kp", f64_array(&target.kp)));
    }
    if !target.kd.is_empty() {
        entries.push(("kd", f64_array(&target.kd)));
    }
    if !target.max_torque.is_empty() {
        entries.push(("max_torque", f64_array(&target.max_torque)));
    }
    if let Some(grav) = target.gravity_comp {
        entries.push(("gravity_comp", Value::Bool(grav)));
    }
    object(entries)
}

pub fn cartesian_target_to_wire(
    target: &M::CartesianTarget,
    sequence: u64,
    sender_mono_ns: u64,
) -> Value {
    object(vec![
        (
            "sequence",
            Value::from(if target.sequence != 0 {
                target.sequence
            } else {
                sequence
            }),
        ),
        (
            "sender_mono_ns",
            Value::from(if target.sender_mono_ns != 0 {
                target.sender_mono_ns
            } else {
                sender_mono_ns
            }),
        ),
        (
            "planning_group",
            Value::String(target.planning_group.clone()),
        ),
        ("base_frame", Value::String(target.base_frame.clone())),
        ("ee_frame", Value::String(target.ee_frame.clone())),
        ("target_pose", pose_to_wire(target.target_pose.as_ref())),
        (
            "feedforward_vel",
            twist_to_wire(target.feedforward_vel.as_ref()),
        ),
        ("velocity_scale", f64_value(target.velocity_scale)),
    ])
}

pub fn set_gripper_to_wire(request: &M::SetGripperRequest) -> Value {
    object(vec![
        ("side", Value::String(request.side.clone())),
        ("position", f64_value(request.position)),
        ("max_effort", f64_value(request.max_effort)),
        ("max_vel", f64_value(request.max_vel)),
    ])
}

pub fn cartesian_move_single_to_wire(request: &M::CartesianMoveSingleRequest) -> Value {
    object(vec![
        (
            "planning_group",
            Value::String(request.planning_group.clone()),
        ),
        ("base_frame", Value::String(request.base_frame.clone())),
        ("ee_frame", Value::String(request.ee_frame.clone())),
        ("target_pose", pose_to_wire(request.target_pose.as_ref())),
        ("motion_type", Value::String(request.motion_type.clone())),
        ("velocity_scale", f64_value(request.velocity_scale)),
        ("accel_scale", f64_value(request.accel_scale)),
        (
            "check_env_collision",
            Value::Bool(request.check_env_collision),
        ),
    ])
}

pub fn cartesian_move_multi_to_wire(request: &M::CartesianMoveMultiRequest) -> Value {
    let waypoints = request
        .waypoints
        .iter()
        .map(|waypoint| {
            object(vec![
                ("pose", pose_to_wire(waypoint.pose.as_ref())),
                ("blend_radius_m", f64_value(waypoint.blend_radius_m)),
                ("velocity_scale", f64_value(waypoint.velocity_scale)),
            ])
        })
        .collect();
    object(vec![
        (
            "planning_group",
            Value::String(request.planning_group.clone()),
        ),
        ("base_frame", Value::String(request.base_frame.clone())),
        ("ee_frame", Value::String(request.ee_frame.clone())),
        ("waypoints", Value::Array(waypoints)),
        ("accel_scale", f64_value(request.accel_scale)),
        ("jerk_scale", f64_value(request.jerk_scale)),
        (
            "check_env_collision",
            Value::Bool(request.check_env_collision),
        ),
    ])
}
