//! High-level object-oriented [`Robot`] facade with automatic per-group leases.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use shidou_spec::messages as M;

use crate::assets::AssetSyncResult;
use crate::client::{ConnectOptions, RobotClient, DEFAULT_TIMEOUT_S};
use crate::error::Error;
use crate::json::{Map, Value};
use crate::lease::{LeaseGuard, LeaseOptions};
use crate::mapping::{self, f64_value};
use crate::transport::Subscription;

/// 3D pose with position in meters and unit quaternion orientation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub qx: f64,
    pub qy: f64,
    pub qz: f64,
    pub qw: f64,
}

impl Default for Pose {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
        }
    }
}

impl Pose {
    pub fn xyz(x: f64, y: f64, z: f64) -> Self {
        Self {
            x,
            y,
            z,
            ..Self::default()
        }
    }

    pub fn to_proto(&self) -> M::Pose {
        M::Pose {
            position: Some(M::Vector3 {
                x: self.x,
                y: self.y,
                z: self.z,
            }),
            orientation: Some(M::Quaternion {
                x: self.qx,
                y: self.qy,
                z: self.qz,
                w: self.qw,
            }),
        }
    }
}

/// Typed return value for high-level robot commands.
#[derive(Clone, Debug)]
pub struct CommandResult {
    pub ok: bool,
    pub code: i32,
    pub message: String,
    pub action_id: String,
    pub data: Value,
}

impl CommandResult {
    pub fn from_payload(payload: Value) -> Self {
        let data = if payload.is_object() {
            payload
        } else {
            Value::Object(Map::new())
        };
        let action_id = data
            .get("action_id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let message = data
            .get("message")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        Self {
            ok: true,
            code: 0,
            message,
            action_id,
            data,
        }
    }
}

/// Options for [`Robot::connect_with`].
#[derive(Clone, Debug)]
pub struct RobotOptions {
    pub connect: ConnectOptions,
    pub lease_ttl_ms: u64,
    pub default_mode: String,
    pub delegated: bool,
    pub stop_before_release: bool,
    pub renew_interval_s: f64,
}

impl Default for RobotOptions {
    fn default() -> Self {
        Self {
            connect: ConnectOptions::default(),
            lease_ttl_ms: 3000,
            default_mode: "CSP".to_string(),
            delegated: true,
            stop_before_release: false,
            renew_interval_s: 0.3,
        }
    }
}

impl From<&str> for RobotOptions {
    fn from(host: &str) -> Self {
        Self {
            connect: ConnectOptions::with_host(host),
            ..Self::default()
        }
    }
}

impl From<String> for RobotOptions {
    fn from(host: String) -> Self {
        Self {
            connect: ConnectOptions::with_host(host),
            ..Self::default()
        }
    }
}

impl From<(&str, u16)> for RobotOptions {
    fn from((host, port): (&str, u16)) -> Self {
        let mut connect = ConnectOptions::with_host(host);
        connect.port = port;
        Self {
            connect,
            ..Self::default()
        }
    }
}

impl From<(String, u16)> for RobotOptions {
    fn from((host, port): (String, u16)) -> Self {
        let mut connect = ConnectOptions::with_host(host);
        connect.port = port;
        Self {
            connect,
            ..Self::default()
        }
    }
}

impl From<ConnectOptions> for RobotOptions {
    fn from(connect: ConnectOptions) -> Self {
        Self {
            connect,
            ..Self::default()
        }
    }
}

impl RobotOptions {
    pub fn with_host(host: impl Into<String>) -> Self {
        Self {
            connect: ConnectOptions::with_host(host),
            ..Self::default()
        }
    }

    pub fn host(mut self, host: impl Into<String>) -> Self {
        self.connect.host = host.into();
        self
    }

    pub fn port(mut self, port: u16) -> Self {
        self.connect.port = port;
        self
    }

    pub fn https_port(mut self, https_port: u16) -> Self {
        self.connect.https_port = https_port;
        self
    }

    pub fn cert_path(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.cert_path = Some(path.into());
        self
    }

    pub fn cert_fingerprint(mut self, fingerprint: impl Into<String>) -> Self {
        self.connect.cert_fingerprint = fingerprint.into();
        self
    }

    pub fn device_ca(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.device_ca = Some(path.into());
        self
    }

    pub fn tofu(mut self, enabled: bool) -> Self {
        self.connect.tofu = enabled;
        self
    }

    pub fn tofu_store(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.tofu_store = Some(path.into());
        self
    }

    pub fn allow_dev_tofu(mut self, enabled: bool) -> Self {
        self.connect.allow_dev_tofu = enabled;
        self
    }

    pub fn cache_dir(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.cache_dir = Some(path.into());
        self
    }

    pub fn read_only(mut self, enabled: bool) -> Self {
        self.connect.read_only = enabled;
        self
    }

    pub fn timeout_s(mut self, timeout_s: f64) -> Self {
        self.connect.timeout_s = timeout_s;
        self
    }

    pub fn client_name(mut self, name: impl Into<String>) -> Self {
        self.connect.client_name = name.into();
        self
    }

    pub fn queue_size(mut self, queue_size: usize) -> Self {
        self.connect.queue_size = queue_size;
        self
    }

    pub fn lease_ttl_ms(mut self, lease_ttl_ms: u64) -> Self {
        self.lease_ttl_ms = lease_ttl_ms;
        self
    }

    pub fn default_mode(mut self, mode: impl Into<String>) -> Self {
        self.default_mode = mode.into();
        self
    }

    pub fn delegated(mut self, delegated: bool) -> Self {
        self.delegated = delegated;
        self
    }

    pub fn stop_before_release(mut self, enabled: bool) -> Self {
        self.stop_before_release = enabled;
        self
    }

    pub fn renew_interval_s(mut self, interval_s: f64) -> Self {
        self.renew_interval_s = interval_s;
        self
    }

    pub fn connect(self) -> Result<Robot, Error> {
        Robot::connect_with(self)
    }
}

/// Axis A: mode-independent motion constraint envelope (all fields optional).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionLimits {
    pub max_vel: Option<f64>,
    pub max_accel: Option<f64>,
    pub max_decel: Option<f64>,
    pub max_jerk: Option<f64>,
    pub max_torque: Option<f64>,
}

impl MotionLimits {
    pub fn to_wire(&self) -> Value {
        let mut map = Map::new();
        if let Some(v) = self.max_vel {
            map.insert("max_vel".to_string(), f64_value(v));
        }
        if let Some(v) = self.max_accel {
            map.insert("max_accel".to_string(), f64_value(v));
        }
        if let Some(v) = self.max_decel {
            map.insert("max_decel".to_string(), f64_value(v));
        }
        if let Some(v) = self.max_jerk {
            map.insert("max_jerk".to_string(), f64_value(v));
        }
        if let Some(v) = self.max_torque {
            map.insert("max_torque".to_string(), f64_value(v));
        }
        Value::Object(map)
    }
}

/// Axis B: strongly typed per-actuator target paired with optional [`MotionLimits`].
#[derive(Clone, Debug, PartialEq)]
pub enum ActuatorTarget {
    Mit {
        motor_id: u32,
        pos: f64,
        vel: f64,
        kp: f64,
        kd: f64,
        tau_ff: f64,
        limits: Option<MotionLimits>,
    },
    Csp {
        motor_id: u32,
        pos: f64,
        vel_ff: f64,
        tau_ff: f64,
        limits: Option<MotionLimits>,
    },
    Pp {
        motor_id: u32,
        pos: f64,
        limits: Option<MotionLimits>,
    },
    Vel {
        motor_id: u32,
        vel: f64,
        tau_ff: f64,
        limits: Option<MotionLimits>,
    },
    Torque {
        motor_id: u32,
        tau: f64,
        limits: Option<MotionLimits>,
    },
    Damping {
        motor_id: u32,
        kd: f64,
        limits: Option<MotionLimits>,
    },
    ZeroTorque {
        motor_id: u32,
        limits: Option<MotionLimits>,
    },
}

impl ActuatorTarget {
    pub fn to_wire(&self) -> Value {
        let (motor_id, mode, pos, vel, tau, kp, kd, limits) = match self {
            Self::Mit { motor_id, pos, vel, kp, kd, tau_ff, limits } => {
                (*motor_id, "MIT", *pos, *vel, *tau_ff, *kp, *kd, limits)
            }
            Self::Csp { motor_id, pos, vel_ff, tau_ff, limits } => {
                (*motor_id, "CSP", *pos, *vel_ff, *tau_ff, 0.0, 0.0, limits)
            }
            Self::Pp { motor_id, pos, limits } => {
                (*motor_id, "PP", *pos, 0.0, 0.0, 0.0, 0.0, limits)
            }
            Self::Vel { motor_id, vel, tau_ff, limits } => {
                (*motor_id, "VEL", 0.0, *vel, *tau_ff, 0.0, 0.0, limits)
            }
            Self::Torque { motor_id, tau, limits } => {
                (*motor_id, "MIT", 0.0, 0.0, *tau, 0.0, 0.0, limits)
            }
            Self::Damping { motor_id, kd, limits } => {
                (*motor_id, "DAMPING", 0.0, 0.0, 0.0, 0.0, *kd, limits)
            }
            Self::ZeroTorque { motor_id, limits } => {
                (*motor_id, "ZERO_TORQUE", 0.0, 0.0, 0.0, 0.0, 0.0, limits)
            }
        };
        let mut map = Map::new();
        map.insert("motor_id".to_string(), Value::from(motor_id as u64));
        map.insert("mode".to_string(), Value::String(mode.to_string()));
        map.insert("target_pos".to_string(), f64_value(pos));
        map.insert("target_vel".to_string(), f64_value(vel));
        map.insert("target_tau".to_string(), f64_value(tau));
        map.insert("kp".to_string(), f64_value(kp));
        map.insert("kd".to_string(), f64_value(kd));
        let mut max_accel = 0.0;
        if let Some(lim) = limits {
            if let Some(acc) = lim.max_accel {
                max_accel = acc;
            }
            let wire_lim = lim.to_wire();
            if let Some(obj) = wire_lim.as_object() {
                if !obj.is_empty() {
                    map.insert("limits".to_string(), wire_lim);
                }
            }
        }
        map.insert("max_accel".to_string(), f64_value(max_accel));
        Value::Object(map)
    }
}

/// Self-reported physical limits and default MIT gains for one actuator.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JointCapability {
    pub motor_id: u32,
    pub joint_name: String,
    pub group_name: String,
    pub driver: String,
    pub has_brake: bool,
    pub continuous: bool,
    pub soft_lower: f64,
    pub soft_upper: f64,
    pub max_vel: f64,
    pub max_torque: f64,
    pub default_accel: f64,
    pub default_mit_kp: f64,
    pub default_mit_kd: f64,
    pub mit_kp_max: f64,
    pub mit_kd_max: f64,
}

/// Self-reported mode matrix and joints for one actuator group.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GroupCapability {
    pub group_bit: u32,
    pub group_name: String,
    pub default_mode: String,
    pub supported_modes: Vec<String>,
    pub bumpless_modes: Vec<String>,
    pub has_brake: bool,
    pub joints: Vec<JointCapability>,
}

/// Device-reported model capabilities.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Capabilities {
    pub model_code: String,
    pub variant: String,
    pub groups: Vec<GroupCapability>,
}

impl Capabilities {
    pub fn group(&self, name: &str) -> Option<&GroupCapability> {
        let key = mapping::normalize_group_name(name);
        self.groups
            .iter()
            .find(|entry| mapping::normalize_group_name(&entry.group_name) == key)
    }
}

pub(crate) fn capabilities_from_payload(payload: &Value) -> Capabilities {
    let mode_name = |v: &Value| -> String {
        if let Some(s) = v.as_str() {
            return s.to_string();
        }
        match mapping::control_mode_value(v) {
            1 => "MIT".to_string(),
            2 => "CSP".to_string(),
            3 => "PP".to_string(),
            4 => "VEL".to_string(),
            5 => "ZERO_TORQUE".to_string(),
            6 => "DAMPING".to_string(),
            _ => "UNSPECIFIED".to_string(),
        }
    };
    let mut caps = Capabilities {
        model_code: payload.get("model_code").and_then(Value::as_str).unwrap_or("").to_string(),
        variant: payload.get("variant").and_then(Value::as_str).unwrap_or("").to_string(),
        groups: Vec::new(),
    };
    if let Some(raw_groups) = payload.get("groups").and_then(Value::as_array) {
        for g in raw_groups {
            let mut gc = GroupCapability {
                group_bit: g.get("group_bit").and_then(Value::as_u64).unwrap_or(0) as u32,
                group_name: g.get("group_name").and_then(Value::as_str).unwrap_or("").to_string(),
                default_mode: g.get("default_mode").map(mode_name).unwrap_or_else(|| "UNSPECIFIED".to_string()),
                supported_modes: g.get("supported_modes").and_then(Value::as_array)
                    .map(|arr| arr.iter().map(mode_name).collect()).unwrap_or_default(),
                bumpless_modes: g.get("bumpless_modes").and_then(Value::as_array)
                    .map(|arr| arr.iter().map(mode_name).collect()).unwrap_or_default(),
                has_brake: g.get("has_brake").and_then(Value::as_bool).unwrap_or(false),
                joints: Vec::new(),
            };
            if let Some(raw_joints) = g.get("joints").and_then(Value::as_array) {
                for j in raw_joints {
                    let rd = |k: &str| j.get(k).and_then(Value::as_f64).unwrap_or(0.0);
                    gc.joints.push(JointCapability {
                        motor_id: j.get("motor_id").and_then(Value::as_u64).unwrap_or(0) as u32,
                        joint_name: j.get("joint_name").and_then(Value::as_str).unwrap_or("").to_string(),
                        group_name: j.get("group_name").and_then(Value::as_str).unwrap_or("").to_string(),
                        driver: j.get("driver").and_then(Value::as_str).unwrap_or("").to_string(),
                        has_brake: j.get("has_brake").and_then(Value::as_bool).unwrap_or(false),
                        continuous: j.get("continuous").and_then(Value::as_bool).unwrap_or(false),
                        soft_lower: rd("soft_lower"),
                        soft_upper: rd("soft_upper"),
                        max_vel: rd("max_vel"),
                        max_torque: rd("max_torque"),
                        default_accel: rd("default_accel"),
                        default_mit_kp: rd("default_mit_kp"),
                        default_mit_kd: rd("default_mit_kd"),
                        mit_kp_max: rd("mit_kp_max"),
                        mit_kd_max: rd("mit_kd_max"),
                    });
                }
            }
            caps.groups.push(gc);
        }
    }
    caps
}

/// Session-level MIT impedance overrides for an arm controller.
#[derive(Clone, Debug, Default)]
pub struct ArmImpedance {
    pub kp: Vec<f64>,
    pub kd: Vec<f64>,
    pub gravity_comp: Option<bool>,
}

/// Optional parameters for arm joint commands.
#[derive(Clone, Debug)]
pub struct JointMoveOptions {
    pub joint_names: Vec<String>,
    pub max_vel: Vec<f64>,
    pub max_accel: Vec<f64>,
    pub duration_s: f64,
    pub velocities: Vec<f64>,
    pub effort_ff: Vec<f64>,
    pub kp: Vec<f64>,
    pub kd: Vec<f64>,
    pub max_torque: Vec<f64>,
    pub gravity_comp: Option<bool>,
    pub timeout_s: f64,
}

impl Default for JointMoveOptions {
    fn default() -> Self {
        Self {
            joint_names: Vec::new(),
            max_vel: Vec::new(),
            max_accel: Vec::new(),
            duration_s: 0.0,
            velocities: Vec::new(),
            effort_ff: Vec::new(),
            kp: Vec::new(),
            kd: Vec::new(),
            max_torque: Vec::new(),
            gravity_comp: None,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// Optional parameters for single-pose Cartesian moves.
#[derive(Clone, Debug)]
pub struct PoseMoveOptions {
    pub base_frame: String,
    pub ee_frame: String,
    pub motion_type: String,
    pub speed: f64,
    pub accel: f64,
    pub check_env_collision: bool,
    pub timeout_s: f64,
}

impl Default for PoseMoveOptions {
    fn default() -> Self {
        Self {
            base_frame: "base_link".to_string(),
            ee_frame: String::new(),
            motion_type: "move_l".to_string(),
            speed: 0.5,
            accel: 0.5,
            check_env_collision: true,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// Waypoint entry for multi-waypoint Cartesian moves.
#[derive(Clone, Copy, Debug)]
pub struct Waypoint {
    pub pose: Pose,
    pub blend_radius_m: f64,
    pub velocity_scale: f64,
}

impl Waypoint {
    pub fn new(pose: Pose) -> Self {
        Self {
            pose,
            blend_radius_m: 0.0,
            velocity_scale: 0.0,
        }
    }
}

/// Optional parameters for multi-waypoint Cartesian moves.
#[derive(Clone, Debug)]
pub struct WaypointMoveOptions {
    pub base_frame: String,
    pub ee_frame: String,
    pub accel: f64,
    pub jerk: f64,
    pub check_env_collision: bool,
    pub timeout_s: f64,
}

impl Default for WaypointMoveOptions {
    fn default() -> Self {
        Self {
            base_frame: "base_link".to_string(),
            ee_frame: String::new(),
            accel: 0.5,
            jerk: 0.5,
            check_env_collision: true,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// Optional parameters for gripper commands.
#[derive(Clone, Debug)]
pub struct GripperOptions {
    pub side: String,
    pub max_effort: f64,
    pub max_vel: f64,
    pub timeout_s: f64,
}

impl Default for GripperOptions {
    fn default() -> Self {
        Self {
            side: "both".to_string(),
            max_effort: 20.0,
            max_vel: 1.0,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// Concise live status summary for a single actuator group.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GroupStatus {
    pub group: String,
    pub state: String,
    pub active_mode: String,
    pub fault_code: u32,
    pub fault_short: String,
    pub enabled: bool,
    pub faulted: bool,
}

impl Default for GroupStatus {
    fn default() -> Self {
        Self {
            group: String::new(),
            state: "UNSPECIFIED".to_string(),
            active_mode: "UNSPECIFIED".to_string(),
            fault_code: 0,
            fault_short: String::new(),
            enabled: false,
            faulted: false,
        }
    }
}

/// Optional parameters for [`ArmController::set_mode`].
#[derive(Clone, Debug)]
pub struct ModeSwitchOptions {
    pub damping_scale: f64,
    pub kd: f64,
    pub ee_frame: String,
    pub max_linear_vel: f64,
    pub max_angular_vel: f64,
    pub app_id: String,
    pub timeout_s: f64,
}

impl Default for ModeSwitchOptions {
    fn default() -> Self {
        Self {
            damping_scale: 1.0,
            kd: 2.5,
            ee_frame: String::new(),
            max_linear_vel: 0.0,
            max_angular_vel: 0.0,
            app_id: String::new(),
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

fn group_state_label(state: M::GroupState) -> &'static str {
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

fn control_mode_label(mode: M::ControlMode) -> &'static str {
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

fn extract_group_status(global: &M::RobotGlobalState, group: &str) -> GroupStatus {
    let mut out = GroupStatus {
        group: group.to_string(),
        ..GroupStatus::default()
    };
    let Some(motion) = global.motion.as_ref() else {
        return out;
    };
    for entry in &motion.groups {
        if mapping::normalize_group_name(&entry.group_name) == group {
            let st = group_state_label(entry.state);
            let md = control_mode_label(entry.active_mode);
            out.state = st.to_string();
            out.active_mode = md.to_string();
            out.fault_code = entry.active_fault_code;
            out.fault_short = entry.active_fault_short.clone();
            out.enabled = matches!(st, "ENABLING" | "HOLD" | "RUNNING" | "STOPPING");
            out.faulted = st == "GROUP_FAULT" || entry.active_fault_code != 0;
            return out;
        }
    }
    out
}

fn build_joint_target(
    group: &str,
    positions: &[f64],
    options: &JointMoveOptions,
) -> M::JointAngleTarget {
    let joint_names = if options.joint_names.is_empty() {
        let canonical = mapping::joint_names_for_group(group);
        if canonical.len() == positions.len() {
            canonical
        } else {
            Vec::new()
        }
    } else {
        options.joint_names.clone()
    };
    M::JointAngleTarget {
        sequence: 0,
        sender_mono_ns: 0,
        planning_group: group.to_string(),
        joint_names,
        positions: positions.to_vec(),
        max_vel: options.max_vel.clone(),
        max_accel: options.max_accel.clone(),
        duration_sec: options.duration_s,
        velocities: options.velocities.clone(),
        effort_ff: options.effort_ff.clone(),
        kp: options.kp.clone(),
        kd: options.kd.clone(),
        max_torque: options.max_torque.clone(),
        gravity_comp: options.gravity_comp,
    }
}

/// Customer-facing robot handle with automatic per-group lease management.
pub struct Robot {
    client: RobotClient,
    options: RobotOptions,
    leases: Mutex<HashMap<String, Arc<LeaseGuard>>>,
    impedances: Mutex<HashMap<String, ArmImpedance>>,
}

impl Robot {
    /// Connects using a host string, `(host, port)`, [`ConnectOptions`], or [`RobotOptions`].
    pub fn connect(options: impl Into<RobotOptions>) -> Result<Self, Error> {
        Self::connect_with(options.into())
    }

    /// Connects with default host, ports, trust settings, and lease options.
    pub fn connect_default() -> Result<Self, Error> {
        Self::connect_with(RobotOptions::default())
    }

    /// Starts a fluent [`RobotOptions`] builder targeting `host`.
    pub fn builder(host: impl Into<String>) -> RobotOptions {
        RobotOptions::with_host(host)
    }

    /// Connects with explicit [`RobotOptions`].
    pub fn connect_with(options: RobotOptions) -> Result<Self, Error> {
        let client = RobotClient::connect(options.connect.clone())?;
        Ok(Self {
            client,
            options,
            leases: Mutex::new(HashMap::new()),
            impedances: Mutex::new(HashMap::new()),
        })
    }

    /// Wraps an already connected [`RobotClient`] with default lease options.
    pub fn from_client(client: RobotClient) -> Self {
        let options = RobotOptions {
            connect: client.options().clone(),
            ..RobotOptions::default()
        };
        Self {
            client,
            options,
            leases: Mutex::new(HashMap::new()),
            impedances: Mutex::new(HashMap::new()),
        }
    }

    /// Wraps an already connected [`RobotClient`] with custom [`RobotOptions`].
    pub fn from_client_with(client: RobotClient, options: RobotOptions) -> Self {
        Self {
            client,
            options,
            leases: Mutex::new(HashMap::new()),
            impedances: Mutex::new(HashMap::new()),
        }
    }

    pub fn capabilities(&self) -> Result<Capabilities, Error> {
        self.client.get_capabilities(DEFAULT_TIMEOUT_S)
    }

    /// Escape hatch to the underlying low-level [`RobotClient`].
    pub fn client(&self) -> &RobotClient {
        &self.client
    }

    pub fn connected(&self) -> bool {
        self.client.connected()
    }

    pub fn sn(&self) -> String {
        self.client.sn()
    }

    pub fn role(&self) -> String {
        self.client.role()
    }

    pub fn session_id(&self) -> String {
        self.client.session_id()
    }

    pub fn protocol_major(&self) -> u32 {
        self.client.protocol_major()
    }

    pub fn schema_hash(&self) -> String {
        self.client.schema_hash()
    }

    pub fn spec_semver(&self) -> String {
        self.client.spec_semver()
    }

    pub fn left_arm(&self) -> ArmController<'_> {
        ArmController {
            robot: self,
            group: "left_arm".to_string(),
        }
    }

    pub fn right_arm(&self) -> ArmController<'_> {
        ArmController {
            robot: self,
            group: "right_arm".to_string(),
        }
    }

    pub fn arm(&self, group: &str) -> Result<ArmController<'_>, Error> {
        let name = mapping::normalize_group_name(group);
        mapping::group_mask_from_name(&name)?;
        Ok(ArmController {
            robot: self,
            group: name,
        })
    }

    pub fn gripper(&self) -> GripperController<'_> {
        GripperController { robot: self }
    }

    pub fn lift(&self) -> LiftController<'_> {
        LiftController { robot: self }
    }

    pub fn chassis(&self) -> ChassisController<'_> {
        ChassisController { robot: self }
    }

    fn ensure_lease(&self, group: &str, mode: Option<&str>) -> Result<Arc<LeaseGuard>, Error> {
        let name = mapping::normalize_group_name(group);
        let mask = mapping::group_mask_from_name(&name)?;
        {
            let leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(existing) = leases.get(&name) {
                if existing.active() && !existing.released() {
                    return Ok(Arc::clone(existing));
                }
            }
        }
        // Acquire without silently enabling motors; do not hold the mutex during RPC.
        let opts = LeaseOptions {
            group_mask: Some(mask),
            groups: vec![name.clone()],
            mode: mode
                .filter(|m| !m.trim().is_empty())
                .unwrap_or(&self.options.default_mode)
                .to_string(),
            delegated: self.options.delegated,
            delegate_to: None,
            ttl_ms: self.options.lease_ttl_ms,
            display_name: None,
            stop_before_release: self.options.stop_before_release,
            renew_interval_s: self.options.renew_interval_s,
        };
        let acquired = Arc::new(self.client.acquire_control(opts)?);
        let mut discarded: Option<Arc<LeaseGuard>> = None;
        let active = {
            let mut leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(existing) = leases.get(&name) {
                if existing.active() && !existing.released() {
                    discarded = Some(acquired);
                    Arc::clone(existing)
                } else {
                    leases.insert(name, Arc::clone(&acquired));
                    acquired
                }
            } else {
                leases.insert(name, Arc::clone(&acquired));
                acquired
            }
        };
        if let Some(extra) = discarded {
            extra.release();
        }
        Ok(active)
    }

    pub fn estop(&self, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.estop(reason, DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.clear_fault(reason, DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn disable_all(&self, immediate: bool) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(self.client.disable_motion_mask(
            0,
            immediate,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn stop_all(&self) -> Result<CommandResult, Error> {
        let existing = {
            let leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            leases
                .values()
                .find(|guard| guard.active() && !guard.released())
                .cloned()
        };
        let lease = match existing {
            Some(guard) => guard,
            None => self.ensure_lease("left_arm", None)?,
        };
        Ok(CommandResult::from_payload(
            self.client.stop_group(&lease, "", DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn enter_maintenance(&self, submode: &str, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(self.client.enter_maintenance(
            submode,
            reason,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn exit_maintenance(&self) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.exit_maintenance(DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn is_estopped(&self) -> Result<bool, Error> {
        let snap = self.snapshot()?;
        Ok(snap
            .get("estop_latched")
            .and_then(Value::as_bool)
            .unwrap_or(false))
    }

    pub fn is_ready(&self) -> Result<bool, Error> {
        let global = self.state()?;
        Ok(matches!(global.system_health.value(), 7 | 8))
    }

    pub fn action_status(&self, action_id: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.get_action_status(action_id, DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn cancel_action(&self, action_id: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.cancel_action(action_id, DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn active_actions(&self) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.list_active_actions(DEFAULT_TIMEOUT_S)?,
        ))
    }

    pub fn state(&self) -> Result<M::RobotGlobalState, Error> {
        self.client.get_global_state(DEFAULT_TIMEOUT_S)
    }

    pub fn snapshot(&self) -> Result<Value, Error> {
        self.client.get_snapshot(DEFAULT_TIMEOUT_S)
    }

    pub fn on_global_state<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::RobotGlobalState) + Send + Sync + 'static,
    {
        self.client.on_global_state(callback, queue_size)
    }

    pub fn on_motion_summary<F>(
        &self,
        callback: F,
        queue_size: usize,
    ) -> Result<Subscription, Error>
    where
        F: Fn(&M::MotionSummary) + Send + Sync + 'static,
    {
        self.client.on_motion_summary(callback, queue_size)
    }

    pub fn on_motion_feedback<F>(
        &self,
        callback: F,
        queue_size: usize,
    ) -> Result<Subscription, Error>
    where
        F: Fn(&M::ActuatorFeedback) + Send + Sync + 'static,
    {
        self.client.on_motion_feedback(callback, queue_size)
    }

    pub fn on_nav_pose<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::NavPoseState) + Send + Sync + 'static,
    {
        self.client.on_nav_pose(callback, queue_size)
    }

    pub fn fetch_model_assets_cached(
        &self,
        https_port: Option<u16>,
        timeout_s: f64,
    ) -> Result<AssetSyncResult, Error> {
        self.client.fetch_model_assets_cached(https_port, timeout_s)
    }

    pub fn release_control(&self, group: Option<&str>) {
        let to_release: Vec<Arc<LeaseGuard>> = {
            let mut leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            match group {
                None => leases.drain().map(|(_, guard)| guard).collect(),
                Some(name) => {
                    let key = mapping::normalize_group_name(name);
                    leases.remove(&key).into_iter().collect()
                }
            }
        };
        for lease in to_release {
            lease.release();
        }
    }

    pub fn close(&self) {
        self.release_control(None);
        self.client.close();
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        self.release_control(None);
    }
}

/// High-level controller for an arm actuator group.
pub struct ArmController<'a> {
    robot: &'a Robot,
    group: String,
}

impl<'a> ArmController<'a> {
    pub fn group(&self) -> &str {
        &self.group
    }

    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group(&self.group, immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self
            .robot
            .client
            .stop_group(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .switch_mode(&lease, &self.group, mode, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn status(&self) -> Result<GroupStatus, Error> {
        let global = self.robot.state()?;
        Ok(extract_group_status(&global, &self.group))
    }

    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group(&self.group).cloned())
    }

    pub fn set_impedance(&self, impedance: ArmImpedance) {
        let mut map = self.robot.impedances.lock().unwrap_or_else(|e| e.into_inner());
        map.insert(self.group.clone(), impedance);
    }

    pub fn clear_impedance(&self) {
        let mut map = self.robot.impedances.lock().unwrap_or_else(|e| e.into_inner());
        map.remove(&self.group);
    }

    fn merge_impedance(&self, options: &JointMoveOptions) -> JointMoveOptions {
        let mut eff = options.clone();
        if let Some(imp) = self
            .robot
            .impedances
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .get(&self.group)
            .cloned()
        {
            if eff.kp.is_empty() && !imp.kp.is_empty() {
                eff.kp = imp.kp;
            }
            if eff.kd.is_empty() && !imp.kd.is_empty() {
                eff.kd = imp.kd;
            }
            if eff.gravity_comp.is_none() && imp.gravity_comp.is_some() {
                eff.gravity_comp = imp.gravity_comp;
            }
        }
        eff
    }

    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault(&self.group, reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn move_joints(
        &self,
        positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let eff = self.merge_impedance(options);
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let target = build_joint_target(&self.group, positions, &eff);
        let payload =
            self.robot
                .client
                .set_joint_angles(&lease, &target, &self.group, eff.timeout_s)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn set_joint_target(
        &self,
        positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let eff = self.merge_impedance(options);
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let target = build_joint_target(&self.group, positions, &eff);
        let payload =
            self.robot
                .client
                .set_joint_target(&lease, &target, &self.group, eff.timeout_s)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn stream_joints(
        &self,
        positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        self.set_joint_target(positions, options)
    }

    pub fn move_preset(&self, preset: &str, speed: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .move_preset(&lease, &self.group, preset, speed, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn move_pose(
        &self,
        pose: Pose,
        options: &PoseMoveOptions,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let req = M::CartesianMoveSingleRequest {
            planning_group: self.group.clone(),
            base_frame: options.base_frame.clone(),
            ee_frame: options.ee_frame.clone(),
            target_pose: Some(pose.to_proto()),
            motion_type: options.motion_type.clone(),
            velocity_scale: options.speed,
            accel_scale: options.accel,
            check_env_collision: options.check_env_collision,
        };
        let payload = self
            .robot
            .client
            .cartesian_move_single(&lease, &req, options.timeout_s)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn move_waypoints(
        &self,
        waypoints: &[Waypoint],
        options: &WaypointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let items = waypoints
            .iter()
            .map(|wp| M::CartesianWaypoint {
                pose: Some(wp.pose.to_proto()),
                blend_radius_m: wp.blend_radius_m,
                velocity_scale: wp.velocity_scale,
            })
            .collect();
        let req = M::CartesianMoveMultiRequest {
            planning_group: self.group.clone(),
            base_frame: options.base_frame.clone(),
            ee_frame: options.ee_frame.clone(),
            waypoints: items,
            accel_scale: options.accel,
            jerk_scale: options.jerk,
            check_env_collision: options.check_env_collision,
        };
        let payload = self
            .robot
            .client
            .cartesian_move_multi(&lease, &req, options.timeout_s)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn set_cartesian_target(
        &self,
        pose: Pose,
        base_frame: &str,
        ee_frame: &str,
        speed: f64,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let target = M::CartesianTarget {
            sequence: 0,
            sender_mono_ns: 0,
            planning_group: self.group.clone(),
            base_frame: base_frame.to_string(),
            ee_frame: ee_frame.to_string(),
            target_pose: Some(pose.to_proto()),
            feedforward_vel: None,
            velocity_scale: speed,
        };
        let payload = self.robot.client.set_cartesian_target(
            &lease,
            &target,
            &self.group,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn enter_teach(&self, damping_scale: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .enter_teach(&lease, &self.group, damping_scale, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn exit_teach(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self
            .robot
            .client
            .exit_teach(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn enter_servo(
        &self,
        ee_frame: &str,
        max_linear_vel: f64,
        max_angular_vel: f64,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self.robot.client.enter_cartesian_servo(
            &lease,
            &self.group,
            ee_frame,
            max_linear_vel,
            max_angular_vel,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn exit_servo(&self, ee_frame: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self.robot.client.exit_cartesian_servo(
            &lease,
            &self.group,
            ee_frame,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn enter_damping(&self, kd: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .enter_damping(&lease, &self.group, kd, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn exit_damping(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .exit_damping(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn safe_disable(&self, damping_s: f64, kd: f64) -> Result<CommandResult, Error> {
        let damp_res = self.enter_damping(kd)?;
        if !damp_res.ok {
            return Ok(damp_res);
        }
        if damping_s > 0.0 {
            std::thread::sleep(Duration::from_secs_f64(damping_s));
        }
        self.disable(false)
    }

    pub fn activate_policy(&self, app_id: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .activate_policy(&lease, &self.group, app_id, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn deactivate_policy(&self, app_id: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .deactivate_policy(&lease, &self.group, app_id, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn set_mode(
        &self,
        mode: &str,
        options: &ModeSwitchOptions,
    ) -> Result<CommandResult, Error> {
        match mode.trim().to_ascii_lowercase().as_str() {
            "position" | "normal" | "hold" => self.stop(),
            "teach" => self.enter_teach(options.damping_scale),
            "servo" => self.enter_servo(
                &options.ee_frame,
                options.max_linear_vel,
                options.max_angular_vel,
            ),
            "damping" => self.enter_damping(options.kd),
            "policy" => self.activate_policy(&options.app_id),
            other => Err(Error::Sdk(format!("unsupported arm mode: {other}"))),
        }
    }

    pub fn release_control(&self) {
        self.robot.release_control(Some(&self.group));
    }
}

/// High-level controller for the `grippers` actuator group.
pub struct GripperController<'a> {
    robot: &'a Robot,
}

impl<'a> GripperController<'a> {
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("grippers", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("grippers", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn set_position(
        &self,
        position: f64,
        options: &GripperOptions,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        let req = M::SetGripperRequest {
            side: options.side.clone(),
            position,
            max_effort: options.max_effort,
            max_vel: options.max_vel,
        };
        let payload = self
            .robot
            .client
            .set_gripper(&lease, &req, options.timeout_s)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn open(&self, options: &GripperOptions) -> Result<CommandResult, Error> {
        self.set_position(1.0, options)
    }

    pub fn close(&self, options: &GripperOptions) -> Result<CommandResult, Error> {
        self.set_position(0.0, options)
    }

    pub fn release_control(&self) {
        self.robot.release_control(Some("grippers"));
    }

    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        Ok(CommandResult::from_payload(self.robot.client.stop_group(
            &lease,
            "grippers",
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "grippers",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn enter_damping(&self, kd: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        let payload =
            self.robot
                .client
                .enter_damping(&lease, "grippers", kd, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn exit_damping(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        let payload =
            self.robot
                .client
                .exit_damping(&lease, "grippers", DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn safe_disable(&self, damping_s: f64, kd: f64) -> Result<CommandResult, Error> {
        let damp_res = self.enter_damping(kd)?;
        if !damp_res.ok {
            return Ok(damp_res);
        }
        if damping_s > 0.0 {
            std::thread::sleep(Duration::from_secs_f64(damping_s));
        }
        self.disable(false)
    }

    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group("grippers").cloned())
    }

    pub fn status(&self) -> Result<GroupStatus, Error> {
        Ok(extract_group_status(&self.robot.state()?, "grippers"))
    }
}

/// High-level controller for the `lift` actuator group.
pub struct LiftController<'a> {
    robot: &'a Robot,
}

impl<'a> LiftController<'a> {
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("lift", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("lift", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn move_to(&self, height_m: f64, max_vel: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        let payload =
            self.robot
                .client
                .set_lift(&lease, height_m, max_vel, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn release_control(&self) {
        self.robot.release_control(Some("lift"));
    }

    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        Ok(CommandResult::from_payload(self.robot.client.stop_group(
            &lease,
            "lift",
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "lift",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group("lift").cloned())
    }

    pub fn status(&self) -> Result<GroupStatus, Error> {
        Ok(extract_group_status(&self.robot.state()?, "lift"))
    }
}

/// High-level controller for the `chassis` actuator group.
pub struct ChassisController<'a> {
    robot: &'a Robot,
}

impl<'a> ChassisController<'a> {
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("chassis", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("chassis", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn set_velocity(
        &self,
        vx: f64,
        wz: f64,
        hold_ms: u32,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", None)?;
        let payload =
            self.robot
                .client
                .set_chassis_velocity(&lease, vx, wz, hold_ms, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    pub fn stop(&self) -> Result<CommandResult, Error> {
        self.set_velocity(0.0, 0.0, 0)
    }

    pub fn release_control(&self) {
        self.robot.release_control(Some("chassis"));
    }

    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "chassis",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    pub fn status(&self) -> Result<GroupStatus, Error> {
        Ok(extract_group_status(&self.robot.state()?, "chassis"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pose_default_is_identity() {
        let pose = Pose::default();
        assert_eq!(pose.qw, 1.0);
        assert_eq!(pose.qx, 0.0);
        let proto = pose.to_proto();
        let pos = proto.position.expect("position");
        let ori = proto.orientation.expect("orientation");
        assert_eq!(pos.x, 0.0);
        assert_eq!(ori.w, 1.0);
    }

    #[test]
    fn command_result_extracts_action_id_and_message() {
        let mut map = Map::new();
        map.insert("action_id".to_string(), Value::String("act-42".to_string()));
        map.insert("message".to_string(), Value::String("queued".to_string()));
        let result = CommandResult::from_payload(Value::Object(map));
        assert!(result.ok);
        assert_eq!(result.code, 0);
        assert_eq!(result.action_id, "act-42");
        assert_eq!(result.message, "queued");
    }

    #[test]
    fn connect_options_with_host_sets_defaults() {
        let opts = ConnectOptions::with_host("gateway.local");
        assert_eq!(opts.host, "gateway.local");
        assert_eq!(opts.port, 7443);
        assert_eq!(opts.https_port, 8443);
    }

    #[test]
    fn joint_target_autofills_canonical_names() {
        let target = build_joint_target("right_arm", &[0.0; 7], &JointMoveOptions::default());
        assert_eq!(target.joint_names.len(), 7);
        assert_eq!(target.joint_names[0], "right_arm_joint_1");
        assert_eq!(target.joint_names[6], "right_arm_joint_7");
    }

    #[test]
    fn options_accept_flexible_inputs() {
        let from_str: RobotOptions = "gateway.local".into();
        assert_eq!(from_str.connect.host, "gateway.local");
        assert_eq!(from_str.connect.port, 7443);

        let from_tuple: RobotOptions = ("gateway.local", 7555).into();
        assert_eq!(from_tuple.connect.host, "gateway.local");
        assert_eq!(from_tuple.connect.port, 7555);

        let from_connect: RobotOptions = ConnectOptions::with_host("gateway.local").into();
        assert_eq!(from_connect.connect.host, "gateway.local");

        let built = Robot::builder("gateway.local")
            .port(7443)
            .timeout_s(2.0)
            .lease_ttl_ms(1500)
            .default_mode("MIT");
        assert_eq!(built.connect.host, "gateway.local");
        assert_eq!(built.connect.port, 7443);
        assert_eq!(built.connect.timeout_s, 2.0);
        assert_eq!(built.lease_ttl_ms, 1500);
        assert_eq!(built.default_mode, "MIT");
    }

    #[test]
    fn extract_group_status_reads_state_and_mode() {
        let global = M::RobotGlobalState {
            motion: Some(M::MotionSummary {
                groups: vec![M::MotionGroupStatus {
                    group_bit: 2,
                    group_name: "right_arm".to_string(),
                    state: M::GroupState(3),
                    active_mode: M::ControlMode(6),
                    active_fault_code: 0,
                    active_fault_short: String::new(),
                }],
                ..Default::default()
            }),
            ..Default::default()
        };
        let status = extract_group_status(&global, "right_arm");
        assert_eq!(status.state, "HOLD");
        assert_eq!(status.active_mode, "DAMPING");
        assert!(status.enabled);
        assert!(!status.faulted);
    }

    #[test]
    fn two_axis_targets_and_capabilities_parse() {
        let mit = ActuatorTarget::Mit {
            motor_id: 1,
            pos: 0.1,
            vel: 0.2,
            kp: 60.0,
            kd: 2.0,
            tau_ff: 1.0,
            limits: Some(MotionLimits {
                max_vel: Some(2.0),
                max_accel: Some(12.0),
                max_torque: Some(10.0),
                ..MotionLimits::default()
            }),
        };
        let wire = mit.to_wire();
        assert_eq!(wire["mode"], "MIT");
        assert_eq!(wire["kp"], 60.0);
        assert_eq!(wire["max_accel"], 12.0);
        assert_eq!(wire["limits"]["max_torque"], 10.0);

        let torque = ActuatorTarget::Torque {
            motor_id: 3,
            tau: 0.4,
            limits: None,
        }
        .to_wire();
        assert_eq!(torque["mode"], "MIT");
        assert_eq!(torque["kp"], 0.0);
        assert_eq!(torque["target_tau"], 0.4);

        let payload = crate::json!({
            "model_code": "S1",
            "variant": "full_19dof",
            "groups": [{
                "group_bit": 1,
                "group_name": "left_arm",
                "default_mode": 1,
                "supported_modes": [1, 2, 3, 6],
                "bumpless_modes": [1, 5, 6],
                "has_brake": false,
                "joints": [{
                    "motor_id": 1,
                    "joint_name": "left_joint_1",
                    "group_name": "left_arm",
                    "default_mit_kp": 80.0,
                    "default_mit_kd": 3.0
                }]
            }]
        });
        let caps = capabilities_from_payload(&payload);
        assert_eq!(caps.model_code, "S1");
        let left = caps.group("left_arm").unwrap();
        assert_eq!(left.default_mode, "MIT");
        assert!(!left.has_brake);
        assert_eq!(left.joints[0].default_mit_kp, 80.0);
    }
}
