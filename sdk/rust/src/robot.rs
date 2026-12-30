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
use crate::transport::{Subscription, TypedSubscription};

/// 三维位姿：位置单位为米（m），姿态为单位四元数 `(qx, qy, qz, qw)`。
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
    /// 构造仅指定位置 `(x, y, z)`（单位 `m`）且姿态为单位四元数的位姿。
    pub fn xyz(x: f64, y: f64, z: f64) -> Self {
        Self {
            x,
            y,
            z,
            ..Self::default()
        }
    }

    /// 转换为协议层 `Pose` 消息。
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

    /// 从协议位姿 JSON 构造 [`Pose`]（兼容嵌套 `"pose"` 与扁平 `"position"` / `"orientation"`）。
    pub fn from_json(payload: &Value) -> Self {
        if !payload.is_object() {
            return Self::default();
        }
        let pose_obj = payload
            .get("pose")
            .filter(|v| v.is_object())
            .unwrap_or(payload);
        let pos = pose_obj
            .get("position")
            .filter(|v| v.is_object())
            .unwrap_or(pose_obj);
        let rd = |obj: &Value, key: &str, fallback: f64| -> f64 {
            obj.get(key)
                .and_then(Value::as_f64)
                .filter(|v| v.is_finite())
                .unwrap_or(fallback)
        };
        let (qx, qy, qz, qw) = if let Some(ori) = pose_obj.get("orientation").filter(|v| v.is_object()) {
            (
                rd(ori, "x", 0.0),
                rd(ori, "y", 0.0),
                rd(ori, "z", 0.0),
                rd(ori, "w", 1.0),
            )
        } else {
            (
                rd(pose_obj, "qx", 0.0),
                rd(pose_obj, "qy", 0.0),
                rd(pose_obj, "qz", 0.0),
                rd(pose_obj, "qw", 1.0),
            )
        };
        Self {
            x: rd(pos, "x", 0.0),
            y: rd(pos, "y", 0.0),
            z: rd(pos, "z", 0.0),
            qx,
            qy,
            qz,
            qw,
        }
    }
}

/// 逆运动学（IK）求解结果。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct IkSolution {
    /// 是否成功收敛求得有效逆解。
    pub ok: bool,
    /// 求得的各关节目标角（`rad`）。
    pub positions: Vec<f64>,
    /// 对应的规范关节名列表。
    pub joint_names: Vec<String>,
    /// 数值求解迭代次数。
    pub iterations: u32,
    /// 位置残差（`m`）。
    pub pos_error_m: f64,
    /// 姿态残差（`rad`）。
    pub ori_error_rad: f64,
    /// 状态或失败原因说明。
    pub message: String,
}

/// 高层机器人指令的结构化返回结果（`ok`、`code`、`message`、`action_id`、`data`）。
#[derive(Clone, Debug)]
pub struct CommandResult {
    pub ok: bool,
    pub code: i32,
    pub message: String,
    pub action_id: String,
    pub data: Value,
}

impl CommandResult {
    /// 从网关成功载荷构造 [`CommandResult`]。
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

/// `Robot::connect_with` 使用的高层连接与托管租约配置选项。
///
/// `stop_before_release = true` 时释放租约前会先软停各组至 `HOLD`（不断使能）。
#[derive(Clone, Debug)]
pub struct RobotOptions {
    pub connect: ConnectOptions,
    pub lease_ttl_ms: u64,
    pub default_mode: String,
    pub delegated: bool,
    pub stop_before_release: bool,
    pub renew_interval_s: f64,
    /// 是否在连接后自动订阅 `shidou/telemetry/snapshot` 维护本地状态缓存。
    pub enable_state_cache: bool,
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
            enable_state_cache: false,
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
    /// 创建指向指定主机名或 IP 的默认高层选项。
    pub fn with_host(host: impl Into<String>) -> Self {
        Self {
            connect: ConnectOptions::with_host(host),
            ..Self::default()
        }
    }

    /// 设置网关主机名或 IP 地址。
    pub fn host(mut self, host: impl Into<String>) -> Self {
        self.connect.host = host.into();
        self
    }

    /// 设置网关控制面 TLS 端口（默认 `7443`）。
    pub fn port(mut self, port: u16) -> Self {
        self.connect.port = port;
        self
    }

    /// 设置网关 HTTPS 资产下载端口（默认 `8443`）。
    pub fn https_port(mut self, https_port: u16) -> Self {
        self.connect.https_port = https_port;
        self
    }

    /// 仅高级场景可选：钉扎网关证书 PEM 路径。
    pub fn cert_path(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.cert_path = Some(path.into());
        self
    }

    /// 仅高级场景可选：钉扎网关证书 SHA-256 指纹。
    pub fn cert_fingerprint(mut self, fingerprint: impl Into<String>) -> Self {
        self.connect.cert_fingerprint = fingerprint.into();
        self
    }

    /// 仅高级场景可选：指定自定义设备 CA 证书 PEM 路径。
    pub fn device_ca(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.device_ca = Some(path.into());
        self
    }

    /// 仅高级场景可选：启用首次连接信任（TOFU）。
    pub fn tofu(mut self, enabled: bool) -> Self {
        self.connect.tofu = enabled;
        self
    }

    /// 仅高级场景可选：指定 TOFU 指纹存储路径。
    pub fn tofu_store(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.tofu_store = Some(path.into());
        self
    }

    /// 仅高级场景可选：允许对开发机证书执行 TOFU。
    pub fn allow_dev_tofu(mut self, enabled: bool) -> Self {
        self.connect.allow_dev_tofu = enabled;
        self
    }

    /// 设置本地模型资产缓存目录（调用 `sync_assets` 前必设）。
    pub fn cache_dir(mut self, path: impl Into<std::path::PathBuf>) -> Self {
        self.connect.cache_dir = Some(path.into());
        self
    }

    /// 设置是否以只读身份连接。
    pub fn read_only(mut self, enabled: bool) -> Self {
        self.connect.read_only = enabled;
        self
    }

    /// 设置握手与默认 RPC 超时时间（秒）。
    pub fn timeout_s(mut self, timeout_s: f64) -> Self {
        self.connect.timeout_s = timeout_s;
        self
    }

    /// 设置上报给网关的客户端名称。
    pub fn client_name(mut self, name: impl Into<String>) -> Self {
        self.connect.client_name = name.into();
        self
    }

    /// 设置遥测订阅默认有界队列长度。
    pub fn queue_size(mut self, queue_size: usize) -> Self {
        self.connect.queue_size = queue_size;
        self
    }

    /// 设置托管控制租约 TTL（毫秒）。
    pub fn lease_ttl_ms(mut self, lease_ttl_ms: u64) -> Self {
        self.lease_ttl_ms = lease_ttl_ms;
        self
    }

    /// 设置默认控制模式（如 `"CSP"` / `"MIT"` / `"PP"`）。
    pub fn default_mode(mut self, mode: impl Into<String>) -> Self {
        self.default_mode = mode.into();
        self
    }

    /// 设置是否启用高层委托控制（直控须设为 `false`）。
    pub fn delegated(mut self, delegated: bool) -> Self {
        self.delegated = delegated;
        self
    }

    /// 设置释放租约前是否先软停至 `HOLD`（不断使能）。
    pub fn stop_before_release(mut self, enabled: bool) -> Self {
        self.stop_before_release = enabled;
        self
    }

    /// 设置租约后台自动续期周期（秒）。
    pub fn renew_interval_s(mut self, interval_s: f64) -> Self {
        self.renew_interval_s = interval_s;
        self
    }

    /// 设置是否在连接后自动开启后台状态缓存。
    pub fn enable_state_cache(mut self, enabled: bool) -> Self {
        self.enable_state_cache = enabled;
        self
    }

    /// 使用当前构建的选项建立连接并返回 [`Robot`]。
    pub fn connect(self) -> Result<Robot, Error> {
        Robot::connect_with(self)
    }
}

/// 轴 A：与模式无关的运动安全限幅（单位：`rad/s`、`rad/s²`、`Nm`；所有字段可选）。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionLimits {
    pub max_vel: Option<f64>,
    pub max_accel: Option<f64>,
    pub max_decel: Option<f64>,
    pub max_jerk: Option<f64>,
    pub max_torque: Option<f64>,
}

impl MotionLimits {
    /// 序列化为控制面线格式 JSON 对象（仅包含已设置的字段）。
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

/// 轴 B：强类型单执行器直控目标，配合可选的 [`MotionLimits`] 使用。
///
/// - `Mit`：阻抗混合控制；`kp`/`kd` 应钳位在 `mit_kp_max`/`mit_kd_max` 之内
/// - `Csp`：周期同步位置控制（大多数驱动器不带力控前馈）
/// - `Pp`：驱动器轮廓位置控制
/// - `Torque`：纯力矩控制（底层编码为 `MIT` 且 `kp=0, kd=0`）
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
    /// 序列化为执行器直控命令的线格式 JSON 对象。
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

/// 单个执行器关节上报的物理限位、抱闸信息与默认 MIT 增益。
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

/// 单个执行器组上报的默认模式、支持模式、可无扰切换集合与关节列表。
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

/// 机器人上报的机型能力矩阵。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Capabilities {
    pub model_code: String,
    pub variant: String,
    pub groups: Vec<GroupCapability>,
}

impl Capabilities {
    /// 按组名查找执行器组能力描述，未找到时返回 `None`。
    ///
    /// 当查询 `"dual_arm"` 且设备未单独上报该条目时，若左右臂均存在则自动合成双臂复合能力。
    pub fn group(&self, name: &str) -> Option<GroupCapability> {
        let key = mapping::normalize_group_name(name);
        if let Some(found) = self
            .groups
            .iter()
            .find(|entry| mapping::normalize_group_name(&entry.group_name) == key)
        {
            return Some(found.clone());
        }
        if key == "dual_arm" {
            let left = self.group("left_arm")?;
            let right = self.group("right_arm")?;
            let supported_modes: Vec<String> = left
                .supported_modes
                .iter()
                .filter(|m| right.supported_modes.contains(*m))
                .cloned()
                .collect();
            let bumpless_modes: Vec<String> = left
                .bumpless_modes
                .iter()
                .filter(|m| right.bumpless_modes.contains(*m))
                .cloned()
                .collect();
            let default_mode = if supported_modes.contains(&left.default_mode) {
                left.default_mode.clone()
            } else if supported_modes.contains(&right.default_mode) {
                right.default_mode.clone()
            } else {
                supported_modes
                    .first()
                    .cloned()
                    .unwrap_or_else(|| "UNSPECIFIED".to_string())
            };
            let mut joints = left.joints;
            joints.extend(right.joints);
            return Some(GroupCapability {
                group_bit: mapping::GROUP_DUAL_ARM,
                group_name: "dual_arm".to_string(),
                default_mode,
                supported_modes,
                bumpless_modes,
                has_brake: left.has_brake && right.has_brake,
                joints,
            });
        }
        None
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

/// 机械臂会话级 MIT 阻抗默认值（`kp`/`kd` 与重力补偿开关）。
#[derive(Clone, Debug, Default)]
pub struct ArmImpedance {
    pub kp: Vec<f64>,
    pub kd: Vec<f64>,
    pub gravity_comp: Option<bool>,
}

/// 关节空间运动与渐进式覆写选项（单位：`rad`、`rad/s`、`Nm`）。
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
    /// 为 `true` 时阻塞等待点到点动作到达终态。
    pub wait: bool,
    /// `wait = true` 时的最大等待超时（秒）。
    pub wait_timeout_s: f64,
    /// 为 `true` 时使用 `no_ack` 非阻塞写入（仅流式指令生效）。
    pub nowait: bool,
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
            wait: false,
            wait_timeout_s: 30.0,
            nowait: false,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// 单目标笛卡尔规划运动选项（`base_frame` 默认 `"base_link"`）。
#[derive(Clone, Debug)]
pub struct PoseMoveOptions {
    pub base_frame: String,
    pub ee_frame: String,
    pub motion_type: String,
    pub speed: f64,
    pub accel: f64,
    pub check_env_collision: bool,
    /// 为 `true` 时阻塞等待动作到达终态。
    pub wait: bool,
    /// `wait = true` 时的最大等待超时（秒）。
    pub wait_timeout_s: f64,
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
            wait: false,
            wait_timeout_s: 30.0,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// 多路点融合笛卡尔轨迹中的单个路点（`blend_radius_m` 单位 `m`）。
#[derive(Clone, Copy, Debug)]
pub struct Waypoint {
    pub pose: Pose,
    pub blend_radius_m: f64,
    pub velocity_scale: f64,
}

impl Waypoint {
    /// 用指定目标位姿创建默认路点（`blend_radius_m = 0.0`）。
    pub fn new(pose: Pose) -> Self {
        Self {
            pose,
            blend_radius_m: 0.0,
            velocity_scale: 0.0,
        }
    }
}

/// 多路点融合笛卡尔轨迹执行选项。
#[derive(Clone, Debug)]
pub struct WaypointMoveOptions {
    pub base_frame: String,
    pub ee_frame: String,
    pub accel: f64,
    pub jerk: f64,
    pub check_env_collision: bool,
    /// 为 `true` 时阻塞等待动作到达终态。
    pub wait: bool,
    /// `wait = true` 时的最大等待超时（秒）。
    pub wait_timeout_s: f64,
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
            wait: false,
            wait_timeout_s: 30.0,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// 夹爪控制选项：`side` 为 `"left"` / `"right"` / `"both"`；`max_effort` 同时限制规划加速度与硬件力矩上限。
#[derive(Clone, Debug)]
pub struct GripperOptions {
    pub side: String,
    pub max_effort: f64,
    pub max_vel: f64,
    /// 为 `true` 时阻塞等待动作到达终态。
    pub wait: bool,
    /// `wait = true` 时的最大等待超时（秒）。
    pub wait_timeout_s: f64,
    pub timeout_s: f64,
}

impl Default for GripperOptions {
    fn default() -> Self {
        Self {
            side: "both".to_string(),
            max_effort: 20.0,
            max_vel: 1.0,
            wait: false,
            wait_timeout_s: 30.0,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// 升降推杆移动选项（`max_vel` 单位 `m/s`）。
#[derive(Clone, Debug)]
pub struct LiftMoveOptions {
    pub max_vel: f64,
    /// 为 `true` 时阻塞等待动作到达终态。
    pub wait: bool,
    /// `wait = true` 时的最大等待超时（秒）。
    pub wait_timeout_s: f64,
    pub timeout_s: f64,
}

impl Default for LiftMoveOptions {
    fn default() -> Self {
        Self {
            max_vel: 0.05,
            wait: false,
            wait_timeout_s: 30.0,
            timeout_s: DEFAULT_TIMEOUT_S,
        }
    }
}

/// 单个执行器组的精简实时状态摘要。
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

/// [`ArmController::set_mode`] 的可选参数。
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
    let find_one = |target: &str| -> Option<GroupStatus> {
        for entry in &motion.groups {
            if mapping::normalize_group_name(&entry.group_name) == target {
                let st = group_state_label(entry.state);
                let md = control_mode_label(entry.active_mode);
                return Some(GroupStatus {
                    group: target.to_string(),
                    state: st.to_string(),
                    active_mode: md.to_string(),
                    fault_code: entry.active_fault_code,
                    fault_short: entry.active_fault_short.clone(),
                    enabled: matches!(st, "ENABLING" | "HOLD" | "RUNNING" | "STOPPING"),
                    faulted: st == "GROUP_FAULT" || entry.active_fault_code != 0,
                });
            }
        }
        None
    };
    if let Some(direct) = find_one(group) {
        return direct;
    }
    if group == "dual_arm" {
        let (Some(left), Some(right)) = (find_one("left_arm"), find_one("right_arm")) else {
            return out;
        };
        let state = if left.state == "GROUP_FAULT" || right.state == "GROUP_FAULT" {
            "GROUP_FAULT"
        } else if left.state == "STOPPING" || right.state == "STOPPING" {
            "STOPPING"
        } else if left.state == "ENABLING" || right.state == "ENABLING" {
            "ENABLING"
        } else if left.state == "RUNNING" || right.state == "RUNNING" {
            "RUNNING"
        } else if left.state == "HOLD" && right.state == "HOLD" {
            "HOLD"
        } else if left.state == "DISABLED" && right.state == "DISABLED" {
            "DISABLED"
        } else {
            left.state.as_str()
        };
        out.state = state.to_string();
        out.active_mode = if left.active_mode == right.active_mode {
            left.active_mode
        } else {
            "MIXED".to_string()
        };
        out.fault_code = if left.fault_code != 0 {
            left.fault_code
        } else {
            right.fault_code
        };
        out.fault_short = if !left.fault_short.is_empty() {
            left.fault_short
        } else {
            right.fault_short
        };
        out.enabled = left.enabled && right.enabled;
        out.faulted = left.faulted || right.faulted;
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

#[derive(Default)]
struct StateCache {
    snapshot: Option<Value>,
    state: Option<M::RobotGlobalState>,
    sub: Option<Subscription>,
}

/// Customer-facing robot handle with automatic per-group lease management.
pub struct Robot {
    client: RobotClient,
    options: RobotOptions,
    leases: Mutex<HashMap<String, Arc<LeaseGuard>>>,
    impedances: Mutex<HashMap<String, ArmImpedance>>,
    cache: Arc<Mutex<StateCache>>,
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
        Ok(Self::from_client_with(client, options))
    }

    /// Wraps an already connected [`RobotClient`] with default lease options.
    pub fn from_client(client: RobotClient) -> Self {
        let options = RobotOptions {
            connect: client.options().clone(),
            ..RobotOptions::default()
        };
        Self::from_client_with(client, options)
    }

    /// Wraps an already connected [`RobotClient`] with custom [`RobotOptions`].
    pub fn from_client_with(client: RobotClient, options: RobotOptions) -> Self {
        let enable_cache = options.enable_state_cache;
        let robot = Self {
            client,
            options,
            leases: Mutex::new(HashMap::new()),
            impedances: Mutex::new(HashMap::new()),
            cache: Arc::new(Mutex::new(StateCache::default())),
        };
        if enable_cache {
            let _ = robot.enable_state_cache(64);
        }
        robot
    }

    /// 查询设备上报的机型能力矩阵（支持模式、可无扰切换集合、`has_brake` 与关节限位）。
    pub fn capabilities(&self) -> Result<Capabilities, Error> {
        self.client.get_capabilities(DEFAULT_TIMEOUT_S)
    }

    /// Escape hatch to the underlying low-level [`RobotClient`].
    pub fn client(&self) -> &RobotClient {
        &self.client
    }

    /// 返回当前连接是否仍处于已连接状态。
    pub fn is_connected(&self) -> bool {
        self.client.is_connected()
    }

    /// 返回握手得到的机器人唯一序列号 `sn`。
    pub fn sn(&self) -> String {
        self.client.sn()
    }

    /// 返回当前会话角色（`viewer` / `operator` / `admin`）。
    pub fn role(&self) -> String {
        self.client.role()
    }

    /// 返回当前网关会话 ID。
    pub fn session_id(&self) -> String {
        self.client.session_id()
    }

    /// 返回协议主版本号。
    pub fn protocol_major(&self) -> u32 {
        self.client.protocol_major()
    }

    /// 返回接口契约哈希 `schema_hash`。
    pub fn schema_hash(&self) -> String {
        self.client.schema_hash()
    }

    /// 返回接口契约语义版本号 `spec_semver`。
    pub fn spec_semver(&self) -> String {
        self.client.spec_semver()
    }

    /// 返回左臂控制器（`left_arm`）。
    pub fn left_arm(&self) -> ArmController<'_> {
        ArmController {
            robot: self,
            group: "left_arm".to_string(),
        }
    }

    /// 返回右臂控制器（`right_arm`）。
    pub fn right_arm(&self) -> ArmController<'_> {
        ArmController {
            robot: self,
            group: "right_arm".to_string(),
        }
    }

    /// 返回双臂协同控制器（`dual_arm`，掩码 `3`，14 自由度）。
    pub fn dual_arm(&self) -> DualArmController<'_> {
        DualArmController { robot: self }
    }

    /// 按组名获取手臂控制器（支持 `"left_arm"` / `"right_arm"` / `"dual_arm"`）。
    ///
    /// 传入 `"dual_arm"` 时返回统一的 14 自由度 [`ArmController`]（不支持单末端笛卡尔接口）。
    pub fn arm(&self, group: &str) -> Result<ArmController<'_>, Error> {
        let name = mapping::normalize_group_name(group);
        if !matches!(name.as_str(), "left_arm" | "right_arm" | "dual_arm") {
            return Err(Error::Sdk(format!(
                "arm() only accepts 'left_arm', 'right_arm', or 'dual_arm', got {group:?}"
            )));
        }
        Ok(ArmController {
            robot: self,
            group: name,
        })
    }

    /// 返回夹爪控制器（`grippers`）。
    pub fn gripper(&self) -> GripperController<'_> {
        GripperController { robot: self }
    }

    /// 返回升降推杆控制器（`lift`）。
    pub fn lift(&self) -> LiftController<'_> {
        LiftController { robot: self }
    }

    /// 返回差速底盘控制器（`chassis`）。
    pub fn chassis(&self) -> ChassisController<'_> {
        ChassisController { robot: self }
    }

    fn ensure_lease(&self, group: &str, mode: Option<&str>) -> Result<Arc<LeaseGuard>, Error> {
        let name = mapping::normalize_group_name(group);
        let mask = mapping::group_mask_from_name(&name)?;
        {
            let leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(existing) = leases.get(&name) {
                if existing.is_active() && !existing.is_released() {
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
                if existing.is_active() && !existing.is_released() {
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

    /// 触发整机急停（无需租约，跳过回零瞬断动力并锁存）。
    pub fn estop(&self, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.estop(reason, DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 清除整机故障/急停锁存（绝不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.clear_fault(reason, DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 失能所有执行器组。
    pub fn disable_all(&self, immediate: bool) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(self.client.disable_motion_mask(
            0,
            immediate,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 软停止所有执行器组并保持在 `HOLD` 态不断使能。
    pub fn stop_all(&self) -> Result<CommandResult, Error> {
        let existing = {
            let leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
            leases
                .values()
                .find(|guard| guard.is_active() && !guard.is_released())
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

    /// 进入系统维护态（要求所有执行器组均处于失能状态）。
    pub fn enter_maintenance(&self, submode: &str, reason: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(self.client.enter_maintenance(
            submode,
            reason,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 退出系统维护态并恢复运行就绪态。
    pub fn exit_maintenance(&self) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.exit_maintenance(DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 返回整机是否处于急停锁存态。
    pub fn is_estopped(&self) -> Result<bool, Error> {
        let snap = self.snapshot()?;
        Ok(snap
            .get("estop_latched")
            .and_then(Value::as_bool)
            .unwrap_or(false))
    }

    /// 返回整机是否未急停且健康态为 `READY` 或 `ACTIVE`。
    pub fn is_ready(&self) -> Result<bool, Error> {
        let global = self.state()?;
        Ok(matches!(global.system_health.value(), 7 | 8))
    }

    /// 查询异步动作状态。
    pub fn action_status(&self, action_id: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.get_action_status(action_id, DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 轮询等待异步动作到达终态（`SUCCEEDED` / `DONE` / `COMPLETED`）。
    pub fn wait_action(
        &self,
        action_id: &str,
        timeout: Duration,
        poll_interval: Duration,
    ) -> Result<CommandResult, Error> {
        let deadline = std::time::Instant::now() + timeout;
        loop {
            let rem = deadline.saturating_duration_since(std::time::Instant::now());
            let rpc_timeout = rem.as_secs_f64().clamp(0.2, 5.0);
            let payload = self.client.get_action_status(action_id, rpc_timeout)?;
            let mut res = CommandResult::from_payload(payload);
            let raw_state = res
                .data
                .get("state")
                .or_else(|| res.data.get("status"))
                .and_then(Value::as_str)
                .unwrap_or("");
            let trimmed = raw_state.trim().to_ascii_uppercase();
            let last_state = trimmed
                .strip_prefix("ACTION_STATE_")
                .unwrap_or(&trimmed)
                .to_string();
            if matches!(last_state.as_str(), "SUCCEEDED" | "DONE" | "COMPLETED") {
                res.ok = true;
                res.code = 0;
                res.action_id = action_id.to_string();
                if res.message.is_empty() {
                    res.message = last_state;
                }
                return Ok(res);
            }
            if matches!(
                last_state.as_str(),
                "FAILED" | "CANCELED" | "CANCELLED" | "ABORTED" | "REJECTED"
            ) {
                return Err(Error::Sdk(format!(
                    "action {action_id} ended in state {last_state}"
                )));
            }
            let now = std::time::Instant::now();
            if now >= deadline {
                return Err(Error::Timeout(format!(
                    "timed out waiting for action {action_id} (last={last_state})"
                )));
            }
            let sleep_for = poll_interval.max(Duration::from_millis(5)).min(deadline - now);
            std::thread::sleep(sleep_for);
        }
    }

    /// 请求取消指定异步动作。
    pub fn cancel_action(&self, action_id: &str) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.cancel_action(action_id, DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 列出当前活跃异步动作。
    pub fn active_actions(&self) -> Result<CommandResult, Error> {
        Ok(CommandResult::from_payload(
            self.client.list_active_actions(DEFAULT_TIMEOUT_S)?,
        ))
    }

    /// 开启后台 `shidou/telemetry/snapshot` 状态缓存订阅。
    pub fn enable_state_cache(&self, queue_size: usize) -> Result<(), Error> {
        {
            let cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(sub) = &cache.sub {
                if !sub.is_closed() {
                    return Ok(());
                }
            }
        }
        let cache_arc = Arc::clone(&self.cache);
        let hello = self.client.hello_ack().clone();
        let sub = self.client.on_topic(
            "shidou/telemetry/snapshot",
            move |payload| {
                if !payload.is_object() {
                    return;
                }
                let snap = payload
                    .get("state")
                    .filter(|v| v.is_object())
                    .cloned()
                    .unwrap_or_else(|| payload.clone());
                let mapped = mapping::global_state_from_payload(&snap, Some(&hello), None);
                let mut cache = cache_arc.lock().unwrap_or_else(|e| e.into_inner());
                cache.snapshot = Some(snap);
                cache.state = Some(mapped);
            },
            queue_size.max(1),
        )?;
        let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
        cache.sub = Some(sub);
        Ok(())
    }

    /// 关闭后台状态缓存订阅并清空本地缓存。
    pub fn disable_state_cache(&self) {
        let sub = {
            let mut cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            cache.snapshot = None;
            cache.state = None;
            cache.sub.take()
        };
        if let Some(sub) = sub {
            sub.close();
        }
    }

    fn joint_feedback_field(&self, group: &str, field: &str, fresh: bool) -> Result<Vec<f64>, Error> {
        let names = mapping::joint_names_for_group(group);
        let snap = self.snapshot_fresh(fresh)?;
        let joints = snap
            .get("motion")
            .and_then(|m| m.get("joints"))
            .and_then(Value::as_array)
            .or_else(|| snap.get("joints").and_then(Value::as_array));
        let mut by_name = HashMap::new();
        if let Some(items) = joints {
            for item in items {
                if let Some(jname) = item.get("joint_name").and_then(Value::as_str) {
                    let val = item.get(field).and_then(Value::as_f64).unwrap_or(0.0);
                    by_name.insert(jname.to_string(), val);
                }
            }
        }
        Ok(names
            .iter()
            .map(|n| *by_name.get(n).unwrap_or(&0.0))
            .collect())
    }

    /// 获取全局状态快照（开启缓存时优先返回缓存）。
    pub fn state(&self) -> Result<M::RobotGlobalState, Error> {
        self.state_fresh(false)
    }

    /// 获取全局状态快照（`fresh = true` 时强制发起 RPC 拉取）。
    pub fn state_fresh(&self, fresh: bool) -> Result<M::RobotGlobalState, Error> {
        if !fresh {
            let cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(state) = &cache.state {
                return Ok(state.clone());
            }
        }
        self.client.get_global_state(DEFAULT_TIMEOUT_S)
    }

    /// 获取原始 JSON 状态快照（开启缓存时优先返回缓存）。
    pub fn snapshot(&self) -> Result<Value, Error> {
        self.snapshot_fresh(false)
    }

    /// 获取原始 JSON 状态快照（`fresh = true` 时强制发起 RPC 拉取）。
    pub fn snapshot_fresh(&self, fresh: bool) -> Result<Value, Error> {
        if !fresh {
            let cache = self.cache.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(snap) = &cache.snapshot {
                return Ok(snap.clone());
            }
        }
        self.client.get_snapshot(DEFAULT_TIMEOUT_S)
    }

    /// 订阅全局状态 [`M::RobotGlobalState`] 更新。
    pub fn on_global_state<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::RobotGlobalState) + Send + Sync + 'static,
    {
        self.client.on_global_state(callback, queue_size)
    }

    /// 订阅运动汇总状态 [`M::MotionSummary`] 更新。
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

    /// 订阅实时执行器反馈 [`M::ActuatorFeedback`]（已归一化至 URDF 方向）。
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

    /// 订阅底盘导航位姿 [`M::NavPoseState`] 更新。
    pub fn on_nav_pose<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::NavPoseState) + Send + Sync + 'static,
    {
        self.client.on_nav_pose(callback, queue_size)
    }

    /// 订阅整机安全故障告警事件（`shidou/safety/fault`）。
    pub fn on_fault<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&Value) + Send + Sync + 'static,
    {
        self.client.on_fault(callback, queue_size)
    }

    /// 以轮询模式订阅整机安全故障告警事件（`shidou/safety/fault`）。
    pub fn poll_faults(&self, queue_size: usize) -> Result<Subscription, Error> {
        self.client.poll_faults(queue_size)
    }

    /// 以强类型轮询模式订阅全局状态 [`M::RobotGlobalState`]。
    pub fn poll_global_state(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::RobotGlobalState>, Error> {
        self.client.poll_global_state(queue_size)
    }

    /// 以强类型轮询模式订阅运动汇总状态 [`M::MotionSummary`]。
    pub fn poll_motion_summary(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::MotionSummary>, Error> {
        self.client.poll_motion_summary(queue_size)
    }

    /// 以强类型轮询模式订阅实时执行器反馈 [`M::ActuatorFeedback`]。
    pub fn poll_motion_feedback(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::ActuatorFeedback>, Error> {
        self.client.poll_motion_feedback(queue_size)
    }

    /// 以强类型轮询模式订阅底盘导航位姿 [`M::NavPoseState`]。
    pub fn poll_nav_pose(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::NavPoseState>, Error> {
        self.client.poll_nav_pose(queue_size)
    }

    /// 经 HTTPS `:8443` 同步模型资产并按 `assets_sha256` 本地缓存（须先设置 `cache_dir`）。
    pub fn sync_assets(
        &self,
        https_port: Option<u16>,
        timeout_s: f64,
    ) -> Result<AssetSyncResult, Error> {
        self.client.sync_assets(https_port, timeout_s)
    }

    /// 释放指定执行器组或全部托管控制租约（`None` 表示全部）。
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

    /// 释放全部托管租约并关闭底层连接。
    pub fn close(&self) {
        self.disable_state_cache();
        self.release_control(None);
        self.client.close();
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        self.release_control(None);
    }
}

/// 单条机械臂组（`left_arm` / `right_arm`）的高层控制器。
pub struct ArmController<'a> {
    robot: &'a Robot,
    group: String,
}

impl<'a> ArmController<'a> {
    /// 当前执行器组名。
    pub fn group(&self) -> &str {
        &self.group
    }

    /// 申请（或复用）该组租约并显式使能电机；`mode` 为 `None` 时使用设备默认模式。
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 失能该臂组。带抱闸手臂直接调用 `disable(false)`；无抱闸手臂建议优先用 `safe_disable`。
    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group(&self.group, immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 软停止当前运动并保持使能停留在 `HOLD` 态。
    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self
            .robot
            .client
            .stop_group(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 在线切换控制模式（须位于设备上报的 `supported_modes` 内）。
    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .switch_mode(&lease, &self.group, mode, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 查询该臂组当前的精简实时状态。
    pub fn status(&self) -> Result<GroupStatus, Error> {
        let global = self.robot.state()?;
        Ok(extract_group_status(&global, &self.group))
    }

    /// 查询该臂组上报的能力描述（默认模式、支持模式、`has_brake` 与关节限位）。
    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group(&self.group))
    }

    /// 设置会话级 MIT 阻抗默认值，自动合并到后续 `move_joints` / `stream_joints` 调用中。
    pub fn set_impedance(&self, impedance: ArmImpedance) {
        let mut map = self.robot.impedances.lock().unwrap_or_else(|e| e.into_inner());
        map.insert(self.group.clone(), impedance);
    }

    /// 清除会话级 MIT 阻抗覆写，恢复为机型默认。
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

    /// 清除该臂组的故障锁存（不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault(&self.group, reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 下发关节空间点到点运动（单位 `rad`）；`MIT` 未传 `kp`/`kd` 时自动补全机型默认增益。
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
                .move_joints(&lease, &target, &self.group, eff.timeout_s)?;
        let res = CommandResult::from_payload(payload);
        if eff.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(eff.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 读取该机械臂当前各关节位置（`rad`，按规范关节序返回）。
    pub fn current_joints(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field(&self.group, "position", fresh)
    }

    /// 读取该机械臂当前各关节速度（`rad/s`，按规范关节序返回）。
    pub fn current_velocities(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field(&self.group, "velocity", fresh)
    }

    /// 读取该机械臂当前各关节力矩（`Nm`，按规范关节序返回）。
    pub fn current_torques(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field(&self.group, "torque", fresh)
    }

    fn require_single_arm(&self) -> Result<(), Error> {
        if self.group == "dual_arm" {
            return Err(Error::Sdk(
                "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm"
                    .to_string(),
            ));
        }
        Ok(())
    }

    /// 查询当前末端 TCP 位姿（只读 RPC）。
    pub fn current_pose(&self, base_frame: &str, ee_frame: &str) -> Result<Pose, Error> {
        self.require_single_arm()?;
        let payload =
            self.robot
                .client
                .get_tcp_pose(&self.group, base_frame, ee_frame, DEFAULT_TIMEOUT_S)?;
        Ok(Pose::from_json(&payload))
    }

    /// 计算给定关节角（`rad`）的正运动学末端位姿（只读 RPC）。
    pub fn fk(
        &self,
        positions: &[f64],
        base_frame: &str,
        ee_frame: &str,
    ) -> Result<Pose, Error> {
        self.require_single_arm()?;
        let payload = self.robot.client.compute_fk(
            &self.group,
            positions,
            base_frame,
            ee_frame,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(Pose::from_json(&payload))
    }

    /// 求解目标末端位姿的逆运动学关节角（只读 RPC）。
    pub fn ik(
        &self,
        pose: Pose,
        seed: &[f64],
        base_frame: &str,
        ee_frame: &str,
    ) -> Result<IkSolution, Error> {
        self.require_single_arm()?;
        let payload = self.robot.client.compute_ik(
            &self.group,
            &pose.to_proto(),
            seed,
            base_frame,
            ee_frame,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(IkSolution {
            ok: payload.get("ok").and_then(Value::as_bool).unwrap_or(true),
            positions: payload
                .get("positions")
                .and_then(Value::as_array)
                .map(|arr| arr.iter().filter_map(Value::as_f64).collect())
                .unwrap_or_default(),
            joint_names: payload
                .get("joint_names")
                .and_then(Value::as_array)
                .map(|arr| {
                    arr.iter()
                        .filter_map(Value::as_str)
                        .map(ToString::to_string)
                        .collect()
                })
                .unwrap_or_default(),
            iterations: payload
                .get("iterations")
                .and_then(Value::as_u64)
                .unwrap_or(0) as u32,
            pos_error_m: payload
                .get("pos_error_m")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            ori_error_rad: payload
                .get("ori_error_rad")
                .and_then(Value::as_f64)
                .unwrap_or(0.0),
            message: payload
                .get("message")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
        })
    }

    /// 在当前关节角基础上按相对增量 `deltas`（`rad`）运动。
    pub fn move_joints_relative(
        &self,
        deltas: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let mut cur = self.current_joints(true)?;
        if deltas.len() != cur.len() {
            return Err(Error::Sdk(format!(
                "deltas length ({}) must match joint count ({})",
                deltas.len(),
                cur.len()
            )));
        }
        for (a, b) in cur.iter_mut().zip(deltas.iter()) {
            *a += *b;
        }
        self.move_joints(&cur, options)
    }

    /// 在当前末端 TCP 位姿基础上按基坐标系偏移 `(dx, dy, dz)`（`m`）运动。
    pub fn move_pose_relative(
        &self,
        dx: f64,
        dy: f64,
        dz: f64,
        options: &PoseMoveOptions,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
        let mut cur = self.current_pose(&options.base_frame, &options.ee_frame)?;
        cur.x += dx;
        cur.y += dy;
        cur.z += dz;
        self.move_pose(cur, options)
    }

    /// 发送实时流式关节目标设定点（推荐 `50 Hz` 连续跟踪，支持会话级阻抗默认与单次覆写）。
    pub fn stream_joints(
        &self,
        positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let eff = self.merge_impedance(options);
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let target = build_joint_target(&self.group, positions, &eff);
        let payload = if eff.nowait {
            self.robot
                .client
                .stream_joints_nowait(&lease, &target, &self.group)?
        } else {
            self.robot
                .client
                .stream_joints(&lease, &target, &self.group, eff.timeout_s)?
        };
        Ok(CommandResult::from_payload(payload))
    }

    /// 非阻塞（`no_ack`）发送实时流式关节目标设定点，适合高频伺服回路。
    pub fn stream_joints_nowait(
        &self,
        positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let mut eff = options.clone();
        eff.nowait = true;
        self.stream_joints(positions, &eff)
    }

    /// 移动到机型定义的命名预设姿态（如 `"home"` / `"ready"` / `"park"`）。
    pub fn move_preset(&self, preset: &str, speed: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .move_preset(&lease, &self.group, preset, speed, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 将末端移动到指定笛卡尔位姿（基座右手系：`+x` 前、`+y` 左、`+z` 上，单位 `m`）。
    pub fn move_pose(
        &self,
        pose: Pose,
        options: &PoseMoveOptions,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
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
            .move_pose(&lease, &req, options.timeout_s)?;
        let res = CommandResult::from_payload(payload);
        if options.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(options.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 执行多路点平滑融合的笛卡尔轨迹。
    pub fn move_waypoints(
        &self,
        waypoints: &[Waypoint],
        options: &WaypointMoveOptions,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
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
            .move_waypoints(&lease, &req, options.timeout_s)?;
        let res = CommandResult::from_payload(payload);
        if options.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(options.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 发送实时流式笛卡尔末端位姿目标（需先调用 [`Self::enter_servo`]）。
    pub fn stream_pose(
        &self,
        pose: Pose,
        base_frame: &str,
        ee_frame: &str,
        speed: f64,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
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
        let payload = self.robot.client.stream_pose(
            &lease,
            &target,
            &self.group,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 非阻塞（`no_ack`）发送实时流式笛卡尔末端位姿目标（需先调用 [`Self::enter_servo`]）。
    pub fn stream_pose_nowait(
        &self,
        pose: Pose,
        base_frame: &str,
        ee_frame: &str,
        speed: f64,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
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
        let payload =
            self.robot
                .client
                .stream_pose_nowait(&lease, &target, &self.group)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 进入重力补偿拖拽示教模式。
    pub fn enter_teach(&self, damping_scale: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .enter_teach(&lease, &self.group, damping_scale, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 退出拖拽示教模式并回到正常受控状态。
    pub fn exit_teach(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self
            .robot
            .client
            .exit_teach(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 进入实时笛卡尔伺服模式，可限制线速度（`m/s`）与角速度（`rad/s`）。
    pub fn enter_servo(
        &self,
        ee_frame: &str,
        max_linear_vel: f64,
        max_angular_vel: f64,
    ) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self.robot.client.enter_servo(
            &lease,
            &self.group,
            ee_frame,
            max_linear_vel,
            max_angular_vel,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 退出实时笛卡尔伺服模式。
    pub fn exit_servo(&self, ee_frame: &str) -> Result<CommandResult, Error> {
        self.require_single_arm()?;
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload = self.robot.client.exit_servo(
            &lease,
            &self.group,
            ee_frame,
            DEFAULT_TIMEOUT_S,
        )?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 进入纯粘性阻尼模式（不断电，无抱闸手臂常用）。
    pub fn enter_damping(&self, kd: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .enter_damping(&lease, &self.group, kd, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 退出纯粘性阻尼模式并保持当前姿态。
    pub fn exit_damping(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .exit_damping(&lease, &self.group, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 无抱闸手臂受控软着陆失能：先阻尼维持 `damping_s` 秒消耗动能再失能。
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

    /// 为该臂组激活已部署策略包。
    pub fn enter_policy(&self, app_id: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .enter_policy(&lease, &self.group, app_id, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 停用该臂组上正在运行的策略包。
    pub fn exit_policy(&self, app_id: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease(&self.group, None)?;
        let payload =
            self.robot
                .client
                .exit_policy(&lease, &self.group, app_id, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 高层工作模式切换（`position` / `teach` / `servo` / `damping` / `policy`）。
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
            "policy" => self.enter_policy(&options.app_id),
            other => Err(Error::Sdk(format!("unsupported arm mode: {other}"))),
        }
    }

    /// 释放该臂组对应的托管控制租约。
    pub fn release_control(&self) {
        self.robot.release_control(Some(&self.group));
    }
}

/// 双臂协同组（`dual_arm`，掩码 `3`，共 14 自由度）的高层控制器。
pub struct DualArmController<'a> {
    robot: &'a Robot,
}

impl<'a> DualArmController<'a> {
    /// 返回双臂协同组名（`"dual_arm"`）。
    pub fn group(&self) -> &str {
        "dual_arm"
    }

    /// 申请（或复用）双臂协同租约并显式使能双臂电机。
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("dual_arm", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 失能双臂执行器。
    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("dual_arm", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 软停止双臂协同运动并保持在 `HOLD` 态。
    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("dual_arm", None)?;
        let payload =
            self.robot
                .client
                .stop_group(&lease, "dual_arm", DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 在线切换双臂协同组控制模式。
    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("dual_arm", None)?;
        let payload =
            self.robot
                .client
                .switch_mode(&lease, "dual_arm", mode, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 查询双臂协同组当前的精简实时状态。
    pub fn status(&self) -> Result<GroupStatus, Error> {
        let global = self.robot.state()?;
        Ok(extract_group_status(&global, "dual_arm"))
    }

    /// 查询双臂协同组上报的能力描述。
    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group("dual_arm"))
    }

    /// 清除双臂协同组故障锁存（不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("dual_arm", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 同步下发双臂 14 自由度关节空间点到点运动（先左臂 7 轴，后右臂 7 轴）。
    pub fn move_joints(
        &self,
        left_positions: &[f64],
        right_positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let mut combined = Vec::with_capacity(left_positions.len() + right_positions.len());
        combined.extend_from_slice(left_positions);
        combined.extend_from_slice(right_positions);
        let lease = self.robot.ensure_lease("dual_arm", None)?;
        let target = build_joint_target("dual_arm", &combined, options);
        let payload =
            self.robot
                .client
                .move_joints(&lease, &target, "dual_arm", options.timeout_s)?;
        let res = CommandResult::from_payload(payload);
        if options.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(options.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 同步发送双臂 14 自由度流式关节目标。
    pub fn stream_joints(
        &self,
        left_positions: &[f64],
        right_positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let mut combined = Vec::with_capacity(left_positions.len() + right_positions.len());
        combined.extend_from_slice(left_positions);
        combined.extend_from_slice(right_positions);
        let lease = self.robot.ensure_lease("dual_arm", None)?;
        let target = build_joint_target("dual_arm", &combined, options);
        let payload = if options.nowait {
            self.robot
                .client
                .stream_joints_nowait(&lease, &target, "dual_arm")?
        } else {
            self.robot
                .client
                .stream_joints(&lease, &target, "dual_arm", options.timeout_s)?
        };
        Ok(CommandResult::from_payload(payload))
    }

    /// 非阻塞（`no_ack`）同步发送双臂 14 自由度流式关节目标。
    pub fn stream_joints_nowait(
        &self,
        left_positions: &[f64],
        right_positions: &[f64],
        options: &JointMoveOptions,
    ) -> Result<CommandResult, Error> {
        let mut eff = options.clone();
        eff.nowait = true;
        self.stream_joints(left_positions, right_positions, &eff)
    }

    /// 双臂协同移动至命名预设姿态。
    pub fn move_preset(&self, preset: &str, speed: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("dual_arm", None)?;
        let payload =
            self.robot
                .client
                .move_preset(&lease, "dual_arm", preset, speed, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 读取双臂 14 个关节当前位置（`rad`）。
    pub fn current_joints(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field("dual_arm", "position", fresh)
    }

    /// 读取双臂 14 个关节当前速度（`rad/s`）。
    pub fn current_velocities(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field("dual_arm", "velocity", fresh)
    }

    /// 读取双臂 14 个关节当前力矩（`Nm`）。
    pub fn current_torques(&self, fresh: bool) -> Result<Vec<f64>, Error> {
        self.robot.joint_feedback_field("dual_arm", "torque", fresh)
    }

    /// 释放双臂协同组托管控制租约。
    pub fn release_control(&self) {
        self.robot.release_control(Some("dual_arm"));
    }
}

/// 夹爪组（`grippers`）高层控制器。
///
/// 高层 `position` 使用归一化开合度 `[0.0, 1.0]`（按关节软限位线性映射）；
/// `max_effort` 同时限制规划加速度与硬件力矩上限（`max_torque_override`）。
/// 如需物理位置、MIT 刚度或纯力矩恒力夹持，请使用 `client.send_actuators`。
pub struct GripperController<'a> {
    robot: &'a Robot,
}

impl<'a> GripperController<'a> {
    /// 申请（或复用）夹爪组租约并显式使能电机。
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 失能夹爪组（无抱闸夹爪建议优先用 `safe_disable`）。
    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("grippers", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 清除夹爪组故障锁存（不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("grippers", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 设置夹爪归一化开合度 `[0.0, 1.0]`（`0.0` 全闭，`1.0` 全开）。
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
        let res = CommandResult::from_payload(payload);
        if options.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(options.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 读取左右夹爪当前关节位置（键为 `"left"` / `"right"`）。
    pub fn current_positions(&self, fresh: bool) -> Result<HashMap<String, f64>, Error> {
        let snap = self.robot.snapshot_fresh(fresh)?;
        let joints = snap
            .get("motion")
            .and_then(|m| m.get("joints"))
            .and_then(Value::as_array)
            .or_else(|| snap.get("joints").and_then(Value::as_array));
        let mut out = HashMap::new();
        if let Some(items) = joints {
            for item in items {
                let jname = item
                    .get("joint_name")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if jname.contains("gripper") {
                    let pos = item.get("position").and_then(Value::as_f64).unwrap_or(0.0);
                    if jname.contains("left") {
                        out.insert("left".to_string(), pos);
                    } else if jname.contains("right") {
                        out.insert("right".to_string(), pos);
                    }
                }
            }
        }
        Ok(out)
    }

    /// 读取指定侧夹爪当前关节位置（`side` 为 `"left"` 或 `"right"`）。
    pub fn current_position(&self, side: &str, fresh: bool) -> Result<f64, Error> {
        let key = side.trim().to_ascii_lowercase();
        Ok(*self.current_positions(fresh)?.get(&key).unwrap_or(&0.0))
    }

    /// 张开夹爪（等价于 `set_position(1.0, options)`）。
    pub fn open(&self, options: &GripperOptions) -> Result<CommandResult, Error> {
        self.set_position(1.0, options)
    }

    /// 闭合夹爪（等价于 `set_position(0.0, options)`）。
    pub fn close(&self, options: &GripperOptions) -> Result<CommandResult, Error> {
        self.set_position(0.0, options)
    }

    /// 释放夹爪组托管控制租约。
    pub fn release_control(&self) {
        self.robot.release_control(Some("grippers"));
    }

    /// 软停止夹爪当前运动并保持在 `HOLD` 态。
    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        Ok(CommandResult::from_payload(self.robot.client.stop_group(
            &lease,
            "grippers",
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 在线切换夹爪组控制模式。
    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "grippers",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 使夹爪进入纯粘性阻尼模式（不断电）。
    pub fn enter_damping(&self, kd: f64) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        let payload =
            self.robot
                .client
                .enter_damping(&lease, "grippers", kd, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 退出夹爪阻尼模式并保持当前位置。
    pub fn exit_damping(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("grippers", None)?;
        let payload =
            self.robot
                .client
                .exit_damping(&lease, "grippers", DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 无抱闸手臂受控软着陆失能：先阻尼维持 `damping_s` 秒消耗动能再失能。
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

    /// 查询夹爪组上报的能力描述。
    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group("grippers"))
    }

    /// 查询夹爪组当前的精简实时状态。
    pub fn status(&self) -> Result<GroupStatus, Error> {
        Ok(extract_group_status(&self.robot.state()?, "grippers"))
    }
}

/// 升降推杆组（`lift`）高层控制器（不支持 `DAMPING` / `ZERO_TORQUE`，结束时直接 `disable(false)`）。
pub struct LiftController<'a> {
    robot: &'a Robot,
}

impl<'a> LiftController<'a> {
    /// 申请（或复用）升降推杆组租约并显式使能电机。
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 失能升降推杆组（结束时直接调用 `disable(false)`）。
    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("lift", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 清除升降推杆组故障锁存（不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("lift", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 驱动升降推杆移动至目标高度（单位 `m`），支持可选 `wait` 与超时设置。
    pub fn move_to(&self, height_m: f64, options: &LiftMoveOptions) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        let payload = self
            .robot
            .client
            .set_lift(&lease, height_m, options.max_vel, options.timeout_s)?;
        let res = CommandResult::from_payload(payload);
        if options.wait && res.ok && !res.action_id.is_empty() {
            return self.robot.wait_action(
                &res.action_id,
                Duration::from_secs_f64(options.wait_timeout_s.max(0.1)),
                Duration::from_millis(50),
            );
        }
        Ok(res)
    }

    /// 读取升降推杆当前高度（单位 `m`）。
    pub fn current_height(&self, fresh: bool) -> Result<f64, Error> {
        let snap = self.robot.snapshot_fresh(fresh)?;
        let joints = snap
            .get("motion")
            .and_then(|m| m.get("joints"))
            .and_then(Value::as_array)
            .or_else(|| snap.get("joints").and_then(Value::as_array));
        if let Some(items) = joints {
            for item in items {
                let jname = item
                    .get("joint_name")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .to_ascii_lowercase();
                if jname.contains("lift") || jname.contains("pushrod") {
                    return Ok(item.get("position").and_then(Value::as_f64).unwrap_or(0.0));
                }
            }
        }
        Ok(0.0)
    }

    /// 释放升降推杆组托管控制租约。
    pub fn release_control(&self) {
        self.robot.release_control(Some("lift"));
    }

    /// 软停止升降推杆运动并保持在 `HOLD` 态。
    pub fn stop(&self) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        Ok(CommandResult::from_payload(self.robot.client.stop_group(
            &lease,
            "lift",
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 在线切换升降推杆组控制模式。
    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("lift", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "lift",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 查询升降推杆组上报的能力描述。
    pub fn capabilities(&self) -> Result<Option<GroupCapability>, Error> {
        let caps = self.robot.capabilities()?;
        Ok(caps.group("lift"))
    }

    /// 查询升降推杆组当前的精简实时状态。
    pub fn status(&self) -> Result<GroupStatus, Error> {
        Ok(extract_group_status(&self.robot.state()?, "lift"))
    }
}

/// 差速底盘组（`chassis`）高层控制器。
pub struct ChassisController<'a> {
    robot: &'a Robot,
}

impl<'a> ChassisController<'a> {
    /// 申请（或复用）底盘组租约并显式使能电机。
    pub fn enable(&self, mode: Option<&str>) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", mode)?;
        let payload =
            self.robot
                .client
                .enable_motion_with_mode(&lease, mode.unwrap_or(""), DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 失能差速底盘组。
    pub fn disable(&self, immediate: bool) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .disable_motion_group("chassis", immediate, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 清除差速底盘组故障锁存（不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str) -> Result<CommandResult, Error> {
        let payload =
            self.robot
                .client
                .clear_group_fault("chassis", reason, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 下发底盘线速度 `vx`（`m/s`）与角速度 `wz`（`rad/s`）；`hold_ms` 为安全看门狗窗口（默认推荐 `250 ms`、`10 Hz` 刷新）。
    pub fn stream_velocity(
        &self,
        vx: f64,
        wz: f64,
        hold_ms: u32,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", None)?;
        let payload =
            self.robot
                .client
                .stream_chassis_velocity(&lease, vx, wz, hold_ms, DEFAULT_TIMEOUT_S)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 非阻塞（`no_ack`）下发底盘速度指令。
    pub fn stream_velocity_nowait(
        &self,
        vx: f64,
        wz: f64,
        hold_ms: u32,
    ) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", None)?;
        let payload =
            self.robot
                .client
                .stream_chassis_velocity_nowait(&lease, vx, wz, hold_ms)?;
        Ok(CommandResult::from_payload(payload))
    }

    /// 读取底盘当前位姿（优先读取快照中的导航/里程计字段）。
    pub fn current_pose(&self, fresh: bool) -> Result<Pose, Error> {
        let snap = self.robot.snapshot_fresh(fresh)?;
        for key in ["nav_pose", "chassis_pose", "odom"] {
            if let Some(sub) = snap.get(key).filter(|v| v.is_object()) {
                return Ok(Pose::from_json(sub));
            }
        }
        Ok(Pose::default())
    }

    /// 立即将底盘速度清零刹停。
    pub fn stop(&self) -> Result<CommandResult, Error> {
        self.stream_velocity(0.0, 0.0, 0)
    }

    /// 释放底盘组托管控制租约。
    pub fn release_control(&self) {
        self.robot.release_control(Some("chassis"));
    }

    /// 在线切换底盘组控制模式。
    pub fn switch_mode(&self, mode: &str) -> Result<CommandResult, Error> {
        let lease = self.robot.ensure_lease("chassis", None)?;
        Ok(CommandResult::from_payload(self.robot.client.switch_mode(
            &lease,
            "chassis",
            mode,
            DEFAULT_TIMEOUT_S,
        )?))
    }

    /// 查询底盘组当前的精简实时状态。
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

    #[test]
    fn dual_arm_mapping_and_pose_from_json() {
        assert_eq!(mapping::group_mask_from_name("dual_arm").unwrap(), 3);
        assert_eq!(mapping::group_name_from_mask(3), "dual_arm");
        assert_eq!(mapping::group_names_from_mask(3), vec!["left_arm", "right_arm"]);
        assert_eq!(mapping::joint_names_for_group("dual_arm").len(), 14);

        let nested = crate::json!({
            "pose": {
                "position": { "x": 0.25, "y": -0.1, "z": 0.5 },
                "orientation": { "x": 0.0, "y": 0.0, "z": 0.707, "w": 0.707 }
            }
        });
        let pose = Pose::from_json(&nested);
        assert!((pose.x - 0.25).abs() < 1e-9);
        assert!((pose.y + 0.1).abs() < 1e-9);
        assert!((pose.z - 0.5).abs() < 1e-9);
        assert!((pose.qz - 0.707).abs() < 1e-9);
        assert!((pose.qw - 0.707).abs() < 1e-9);
    }

    #[test]
    fn dual_arm_capabilities_and_status_aggregation() {
        let payload = crate::json!({
            "model_code": "S1",
            "variant": "dual_7x7",
            "groups": [
                {
                    "group_bit": 1,
                    "group_name": "left_arm",
                    "default_mode": "MIT",
                    "supported_modes": ["MIT", "CSP", "DAMPING"],
                    "bumpless_modes": ["MIT", "DAMPING"],
                    "has_brake": true,
                    "joints": [{"joint_name": "left_joint_1"}, {"joint_name": "left_joint_2"}]
                },
                {
                    "group_bit": 2,
                    "group_name": "right_arm",
                    "default_mode": "CSP",
                    "supported_modes": ["CSP", "MIT"],
                    "bumpless_modes": ["MIT"],
                    "has_brake": false,
                    "joints": [{"joint_name": "right_joint_1"}, {"joint_name": "right_joint_2"}]
                }
            ]
        });
        let caps = capabilities_from_payload(&payload);
        let dual = caps.group("dual_arm").expect("dual_arm synthesized");
        assert_eq!(dual.group_bit, mapping::GROUP_DUAL_ARM);
        assert_eq!(dual.group_name, "dual_arm");
        assert_eq!(dual.default_mode, "MIT");
        assert_eq!(dual.supported_modes, vec!["MIT", "CSP"]);
        assert_eq!(dual.bumpless_modes, vec!["MIT"]);
        assert!(!dual.has_brake);
        assert_eq!(dual.joints.len(), 4);

        let one_arm_caps = Capabilities {
            model_code: "S1".to_string(),
            variant: "left_only".to_string(),
            groups: vec![caps.group("left_arm").unwrap()],
        };
        assert!(one_arm_caps.group("dual_arm").is_none());

        let mut motion = M::MotionSummary::default();
        motion.groups.push(M::MotionGroupStatus {
            group_bit: 1,
            group_name: "left_arm".to_string(),
            state: M::GroupState(3),
            active_mode: M::ControlMode(1),
            active_fault_code: 0,
            active_fault_short: String::new(),
        });
        motion.groups.push(M::MotionGroupStatus {
            group_bit: 2,
            group_name: "right_arm".to_string(),
            state: M::GroupState(3),
            active_mode: M::ControlMode(1),
            active_fault_code: 0,
            active_fault_short: String::new(),
        });
        let mut global = M::RobotGlobalState::default();
        global.motion = Some(motion);
        let st_ok = extract_group_status(&global, "dual_arm");
        assert_eq!(st_ok.state, "HOLD");
        assert_eq!(st_ok.active_mode, "MIT");
        assert!(st_ok.enabled && !st_ok.faulted);

        if let Some(m) = global.motion.as_mut() {
            m.groups[1].active_mode = M::ControlMode(2);
            m.groups[1].state = M::GroupState(6);
            m.groups[1].active_fault_code = 42;
            m.groups[1].active_fault_short = "MOT-DRV-001".to_string();
        }
        let st_fault = extract_group_status(&global, "dual_arm");
        assert_eq!(st_fault.state, "GROUP_FAULT");
        assert_eq!(st_fault.active_mode, "MIXED");
        assert!(st_fault.faulted && !st_fault.enabled);
        assert_eq!(st_fault.fault_code, 42);
        assert_eq!(st_fault.fault_short, "MOT-DRV-001");
    }
}
