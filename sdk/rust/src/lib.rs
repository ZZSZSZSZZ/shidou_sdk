//! 面向板外应用的 Shidou v4 Rust 客户端 SDK。
//!
//! 基于 `shidou_spec` 单源契约构建，通过 TLS 1.3 直连机器人网关：
//!
//! - [`Robot`]：面向对象高层门面，自动管理各分组控制租约与后台续期。
//! - [`RobotClient`]：底层连接、契约握手、显式租约、执行器直控、遥测订阅与模型资产缓存。
//! - [`LeaseGuard`]：RAII 控制租约守卫，默认每 `300 ms` 自动续期，释放或析构时归还。
//! - [`Subscription`]：每主题独立有界事件队列，支持回调或 `next_event()` 轮询。

pub mod assets;
pub mod client;
pub mod error;
pub mod json;
pub mod lease;
pub mod mapping;
pub mod pacer;
pub mod robot;
pub mod tls;
pub mod transport;
pub mod trust;

pub use assets::{AssetManifest, AssetSyncResult};
pub use client::{
    ConnectOptions, RobotClient, DEFAULT_TIMEOUT_S, GROUP_DUAL_ARM, GROUP_LEFT_ARM,
    GROUP_RIGHT_ARM,
};
pub use error::{Error, StatusError};
pub use lease::{LeaseGuard, LeaseOptions};
pub use mapping::{control_mode_name, group_state_name, system_health_name, system_mode_name};
pub use pacer::LoopPacer;
pub use robot::{
    ActuatorTarget, ArmController, ArmImpedance, Capabilities, ChassisController, CommandResult,
    DualArmController, GripperController, GripperOptions, GroupCapability, GroupStatus,
    IkSolution, JointCapability, JointMoveOptions, LiftController, LiftMoveOptions,
    ModeSwitchOptions, MotionLimits, Pose, PoseMoveOptions, Robot, RobotOptions, Waypoint,
    WaypointMoveOptions,
};
pub use tls::{
    default_device_ca_pem, fingerprint_from_der, normalize_fingerprint, TlsConfig, TlsTrustMode,
    BUILTIN_DEVICE_CA_PEM,
};
pub use transport::{RawCallback, Subscription, TypedSubscription};

pub use shidou_spec::{PROTOCOL_MAJOR, SCHEMA_HASH, SPEC_SEMVER};
