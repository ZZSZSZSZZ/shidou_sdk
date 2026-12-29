//! Off-board Rust client SDK for Shidou v4 robots.
//!
//! The SDK is generated on top of the `shidou_spec` single-source contract and
//! connects to the robot's `shidou_gateway` over pinned LAN TLS 1.3.
//!
//! - [`RobotClient`]: connect/handshake, leases with automatic renewal, control
//!   publishing, telemetry subscriptions, queries and cached model assets.
//! - [`LeaseGuard`]: RAII control lease; renews every 300 ms by default and
//!   releases automatically on drop.
//! - [`Subscription`]: bounded per-topic event queue with an optional callback.

pub mod assets;
pub mod client;
pub mod error;
pub mod json;
pub mod lease;
pub mod mapping;
pub mod robot;
pub mod tls;
pub mod transport;
pub mod trust;

pub use assets::{AssetManifest, AssetSyncResult};
pub use client::{ConnectOptions, RobotClient, DEFAULT_TIMEOUT_S};
pub use error::{Error, StatusError};
pub use lease::{LeaseGuard, LeaseOptions};
pub use mapping::{control_mode_name, group_state_name, system_health_name, system_mode_name};
pub use robot::{
    ActuatorTarget, ArmController, ArmImpedance, Capabilities, ChassisController, CommandResult,
    GripperController, GripperOptions, GroupCapability, GroupStatus, JointCapability,
    JointMoveOptions, LiftController, ModeSwitchOptions, MotionLimits, Pose, PoseMoveOptions,
    Robot, RobotOptions, Waypoint, WaypointMoveOptions,
};
pub use tls::{
    default_device_ca_pem, fingerprint_from_der, normalize_fingerprint, TlsConfig, TlsTrustMode,
    BUILTIN_DEVICE_CA_PEM,
};
pub use transport::{RawCallback, Subscription};

pub use shidou_spec::{PROTOCOL_MAJOR, SCHEMA_HASH, SPEC_SEMVER};
