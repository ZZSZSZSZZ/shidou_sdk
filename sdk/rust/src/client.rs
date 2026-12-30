//! High-level topic-first robot client over the gateway TLS 1.3 control plane.

use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, Weak};

use shidou_spec::messages as M;

use crate::assets::{self, AssetSyncResult};
use crate::error::Error;
use crate::json::{Map, Number, Value};
use crate::lease::{LeaseGuard, LeaseOptions, LeaseState};
use crate::mapping;
use crate::tls::TlsConfig;
use crate::transport::{self, FrameConnection, RawCallback, Subscription, TypedSubscription};

/// 左臂组掩码（`0x01`）。
pub use crate::mapping::GROUP_LEFT_ARM;
/// 右臂组掩码（`0x02`）。
pub use crate::mapping::GROUP_RIGHT_ARM;
/// 双臂协同组掩码（`0x03`）。
pub use crate::mapping::GROUP_DUAL_ARM;

/// 默认 RPC 与握手超时时间（秒）。
pub const DEFAULT_TIMEOUT_S: f64 = 5.0;

/// [`RobotClient::connect`] 连接与 TLS 1.3 信任配置（默认零配置直连，无需传证书参数）。
#[derive(Clone, Debug)]
pub struct ConnectOptions {
    pub host: String,
    pub port: u16,
    pub https_port: u16,
    pub cert_path: Option<PathBuf>,
    pub cert_fingerprint: String,
    pub device_ca: Option<PathBuf>,
    pub ca_cert: Option<PathBuf>,
    pub tofu: bool,
    pub trust_on_first_use: bool,
    pub tofu_store: Option<PathBuf>,
    pub allow_dev_tofu: bool,
    pub cache_dir: Option<PathBuf>,
    pub read_only: bool,
    pub timeout_s: f64,
    pub protocol_major: Option<u32>,
    pub schema_hash: Option<String>,
    pub client_name: String,
    pub queue_size: usize,
}

impl ConnectOptions {
    /// Creates connection options targeting `host` with default ports and trust rules.
    pub fn with_host(host: impl Into<String>) -> Self {
        Self {
            host: host.into(),
            ..Self::default()
        }
    }
}

impl Default for ConnectOptions {
    fn default() -> Self {
        Self {
            host: "127.0.0.1".to_string(),
            port: 7443,
            https_port: 8443,
            cert_path: None,
            cert_fingerprint: String::new(),
            device_ca: None,
            ca_cert: None,
            tofu: false,
            trust_on_first_use: false,
            tofu_store: None,
            allow_dev_tofu: false,
            cache_dir: None,
            read_only: false,
            timeout_s: DEFAULT_TIMEOUT_S,
            protocol_major: None,
            schema_hash: None,
            client_name: "shidou_sdk_rust".to_string(),
            queue_size: 1024,
        }
    }
}

fn env_non_empty(name: &str) -> Option<String> {
    std::env::var(name)
        .ok()
        .map(|value| value.trim().to_string())
        .filter(|value| !value.is_empty())
}

fn env_flag(name: &str) -> bool {
    matches!(
        env_non_empty(name).as_deref(),
        Some("1") | Some("true") | Some("yes") | Some("on")
    )
}

fn string_field<'a>(value: &'a Value, key: &str, fallback: &'a str) -> &'a str {
    value.get(key).and_then(Value::as_str).unwrap_or(fallback)
}

fn status_code(status: &Value) -> i64 {
    status.get("code").and_then(Value::as_i64).unwrap_or(-1)
}

fn empty_object() -> Value {
    Value::Object(Map::new())
}

fn payload_or_empty(frame: &Value) -> Value {
    frame
        .get("payload")
        .cloned()
        .unwrap_or_else(empty_object)
}

fn f64_value(value: f64) -> Value {
    Value::Number(Number::Float(if value.is_finite() { value } else { 0.0 }))
}

fn drop_zero_scale(map: &mut Map, key: &str) {
    if map.get(key).and_then(Value::as_f64) == Some(0.0) {
        map.remove(key);
    }
}

/// Internal shared state of a connected [`RobotClient`].
pub(crate) struct ClientInner {
    pub(crate) options: ConnectOptions,
    pub(crate) hello_ack: Value,
    pub(crate) connection: Arc<FrameConnection>,
    pub(crate) tls: TlsConfig,
    closed: AtomicBool,
    leases: Mutex<Vec<Weak<LeaseState>>>,
    sequences: Mutex<HashMap<String, u64>>,
}

impl ClientInner {
    pub(crate) fn is_connected(&self) -> bool {
        !self.closed.load(Ordering::SeqCst) && !self.connection.closed()
    }

    fn next_sequence(&self, key: &str) -> u64 {
        let mut sequences = self.sequences.lock().unwrap_or_else(|e| e.into_inner());
        let entry = sequences.entry(key.to_string()).or_insert(0);
        *entry += 1;
        *entry
    }

    fn remember_lease(&self, state: &Arc<LeaseState>) {
        let mut leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
        leases.retain(|entry| entry.strong_count() > 0);
        leases.push(Arc::downgrade(state));
    }

    pub(crate) fn forget_lease_state(&self, state: &LeaseState) {
        let mut leases = self.leases.lock().unwrap_or_else(|e| e.into_inner());
        leases.retain(|entry| match entry.upgrade() {
            Some(existing) => !std::ptr::eq(Arc::as_ptr(&existing), state as *const LeaseState),
            None => false,
        });
    }

    pub(crate) fn rpc_payload(
        &self,
        method: &str,
        params: Value,
        token: Option<&Map>,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mut frame = Map::new();
        frame.insert("type".to_string(), Value::String("rpc".to_string()));
        frame.insert("method".to_string(), Value::String(method.to_string()));
        frame.insert(
            "params".to_string(),
            if params.is_object() {
                params
            } else {
                empty_object()
            },
        );
        if let Some(token) = token {
            frame.insert("lease".to_string(), Value::Object(token.clone()));
        }
        let reply = self
            .connection
            .request(Value::Object(frame), timeout_s)?;
        let frame_type = string_field(&reply, "type", "");
        if frame_type == "error" {
            let status = reply.get("status").cloned().unwrap_or(Value::Null);
            return Err(Error::status_from(&status, &reply, method));
        }
        if frame_type != "rpc_result" {
            return Err(Error::Sdk(format!(
                "{method}: unexpected reply type '{frame_type}'"
            )));
        }
        let status = reply.get("status").cloned().unwrap_or(Value::Null);
        if status_code(&status) != 0 {
            let payload = payload_or_empty(&reply);
            return Err(Error::status_from(&status, &payload, method));
        }
        Ok(payload_or_empty(&reply))
    }

    pub(crate) fn publish_payload(
        &self,
        key_expr: &str,
        payload: Value,
        token: Option<&Map>,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mut frame = Map::new();
        frame.insert("type".to_string(), Value::String("publish".to_string()));
        frame.insert(
            "key_expr".to_string(),
            Value::String(key_expr.to_string()),
        );
        frame.insert(
            "payload".to_string(),
            if payload.is_object() {
                payload
            } else {
                empty_object()
            },
        );
        if let Some(token) = token {
            frame.insert("lease".to_string(), Value::Object(token.clone()));
        }
        let reply = self
            .connection
            .request(Value::Object(frame), timeout_s)?;
        let method = format!("publish {key_expr}");
        let frame_type = string_field(&reply, "type", "");
        if frame_type == "error" {
            let status = reply.get("status").cloned().unwrap_or(Value::Null);
            return Err(Error::status_from(&status, &reply, &method));
        }
        if frame_type != "publish_result" {
            return Err(Error::Sdk(format!(
                "{method}: unexpected reply type '{frame_type}'"
            )));
        }
        let status = reply.get("status").cloned().unwrap_or(Value::Null);
        if status_code(&status) != 0 {
            let payload = payload_or_empty(&reply);
            return Err(Error::status_from(&status, &payload, &method));
        }
        Ok(payload_or_empty(&reply))
    }

    pub(crate) fn publish_nowait(
        &self,
        key_expr: &str,
        payload: Value,
        token: Option<&Map>,
    ) -> Result<Value, Error> {
        let lease_val = token.map(|m| Value::Object(m.clone()));
        self.connection
            .publish_frame_nowait(key_expr, payload, lease_val.as_ref())?;
        let mut out = Map::new();
        out.insert("queued".to_string(), Value::Bool(true));
        out.insert("no_ack".to_string(), Value::Bool(true));
        Ok(Value::Object(out))
    }
}

/// Connected Shidou robot client.
pub struct RobotClient {
    inner: Arc<ClientInner>,
}

impl RobotClient {
    /// Connects to `host` using default ports and trust settings.
    pub fn connect_host(host: impl Into<String>) -> Result<Self, Error> {
        Self::connect(ConnectOptions::with_host(host))
    }

    /// Connects over TLS 1.3 and performs the protocol/schema handshake.
    pub fn connect(mut options: ConnectOptions) -> Result<Self, Error> {
        let has_cert_path = options
            .cert_path
            .as_ref()
            .map(|path| !path.as_os_str().is_empty())
            .unwrap_or(false);
        if !has_cert_path && options.cert_fingerprint.trim().is_empty() {
            if let Some(trimmed) = env_non_empty("SHIDOU_GATEWAY_CERT_PATH") {
                options.cert_path = Some(PathBuf::from(trimmed));
            }
        }
        let device_ca_path = options
            .device_ca
            .clone()
            .filter(|path| !path.as_os_str().is_empty())
            .or_else(|| {
                options
                    .ca_cert
                    .clone()
                    .filter(|path| !path.as_os_str().is_empty())
            })
            .or_else(|| env_non_empty("SHIDOU_DEVICE_CA").map(PathBuf::from))
            .or_else(|| env_non_empty("SHIDOU_CA_CERT").map(PathBuf::from))
            .or_else(|| env_non_empty("SHIDOU_DEVICE_CA_CERT").map(PathBuf::from));
        let tofu = options.tofu
            || options.trust_on_first_use
            || env_flag("SHIDOU_TLS_TOFU");
        let tofu_store = options
            .tofu_store
            .clone()
            .filter(|path| !path.as_os_str().is_empty())
            .or_else(|| env_non_empty("SHIDOU_TOFU_STORE").map(PathBuf::from))
            .or_else(|| env_non_empty("SHIDOU_KNOWN_HOSTS").map(PathBuf::from));
        let allow_dev_tofu = options.allow_dev_tofu || env_flag("SHIDOU_TLS_ALLOW_DEV_TOFU");
        let tls = TlsConfig::from_trust_options_with_fallback(
            options.cert_path.as_deref(),
            &options.cert_fingerprint,
            device_ca_path.as_deref(),
            tofu,
            tofu_store.as_deref(),
            options.cache_dir.as_deref(),
            allow_dev_tofu,
        )?;
        let mode = if options.read_only { "viewer" } else { "admin" };
        let (connection, hello_ack) = transport::open_connection(
            &options.host,
            options.port,
            &tls,
            mode,
            options.timeout_s,
            options.protocol_major,
            options.schema_hash.clone(),
        )?;
        Ok(Self {
            inner: Arc::new(ClientInner {
                options,
                hello_ack,
                connection,
                tls,
                closed: AtomicBool::new(false),
                leases: Mutex::new(Vec::new()),
                sequences: Mutex::new(HashMap::new()),
            }),
        })
    }

    /// LAN discovery is disabled; the transport hard-locks `scouting.multicast.enabled = false`.
    pub fn discover(_timeout_ms: u32) -> Vec<Value> {
        Vec::new()
    }

    /// 返回当前连接是否仍处于已连接状态。
    pub fn is_connected(&self) -> bool {
        self.inner.is_connected()
    }

    /// 返回当前会话角色（`viewer` 只读 / `operator` 或 `admin` 可控）。
    pub fn role(&self) -> String {
        let role = string_field(&self.inner.hello_ack, "role", "");
        if !role.is_empty() {
            return role.to_string();
        }
        let mode = string_field(&self.inner.hello_ack, "mode", "");
        if mode.is_empty() {
            "admin".to_string()
        } else {
            mode.to_string()
        }
    }

    /// 返回握手得到的机器人唯一序列号 `sn`。
    pub fn sn(&self) -> String {
        string_field(&self.inner.hello_ack, "sn", "").to_string()
    }

    /// 返回当前网关会话 ID。
    pub fn session_id(&self) -> String {
        string_field(&self.inner.hello_ack, "session_id", "").to_string()
    }

    /// 返回协议主版本号（须与网关一致）。
    pub fn protocol_major(&self) -> u32 {
        match self
            .inner
            .hello_ack
            .get("protocol_major")
            .and_then(Value::as_i64)
        {
            Some(value) if value >= 0 => value as u32,
            _ => shidou_spec::PROTOCOL_MAJOR,
        }
    }

    /// 返回接口契约哈希 `schema_hash`。
    pub fn schema_hash(&self) -> String {
        let value = string_field(&self.inner.hello_ack, "schema_hash", "");
        if value.is_empty() {
            shidou_spec::SCHEMA_HASH.to_string()
        } else {
            value.to_string()
        }
    }

    /// 返回接口契约语义版本号 `spec_semver`。
    pub fn spec_semver(&self) -> String {
        let value = string_field(&self.inner.hello_ack, "spec_semver", "");
        if value.is_empty() {
            shidou_spec::SPEC_SEMVER.to_string()
        } else {
            value.to_string()
        }
    }

    /// 返回网关握手响应 `hello_ack` 原始 JSON。
    pub fn hello_ack(&self) -> &Value {
        &self.inner.hello_ack
    }

    /// 返回当前连接配置 [`ConnectOptions`]。
    pub fn options(&self) -> &ConnectOptions {
        &self.inner.options
    }

    /// Releases active leases and closes the connection. Idempotent.
    pub fn close(&self) {
        if self.inner.closed.swap(true, Ordering::SeqCst) {
            return;
        }
        let states: Vec<Arc<LeaseState>> = {
            let mut leases = self.inner.leases.lock().unwrap_or_else(|e| e.into_inner());
            let collected = leases
                .iter()
                .filter_map(Weak::upgrade)
                .collect::<Vec<_>>();
            leases.clear();
            collected
        };
        for state in states {
            state.release();
        }
        self.inner.connection.close(1.5);
    }

    /// 发送心跳探测帧以验证连接活性与往返延迟。
    pub fn ping(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.connection.ping(timeout_s)
    }

    /// Calls an arbitrary gateway RPC, optionally carrying a lease token.
    pub fn call_rpc(
        &self,
        method: &str,
        params: Value,
        lease: Option<&LeaseGuard>,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let token = match lease {
            Some(lease) => Some(lease.token_any()?),
            None => None,
        };
        self.inner
            .rpc_payload(method, params, token.as_ref(), timeout_s)
    }

    /// Subscribes to a key expression with an optional raw callback.
    pub fn subscribe(
        &self,
        key_expr: &str,
        callback: Option<RawCallback>,
        queue_size: usize,
    ) -> Result<Subscription, Error> {
        let effective = if queue_size == 0 {
            self.inner.options.queue_size.max(1)
        } else {
            queue_size
        };
        self.inner.connection.subscribe(key_expr, callback, effective)
    }

    /// Subscribes to a key expression, invoking `callback` with each mapped payload.
    pub fn on_topic<F>(
        &self,
        key_expr: &str,
        callback: F,
        queue_size: usize,
    ) -> Result<Subscription, Error>
    where
        F: Fn(&Value) + Send + Sync + 'static,
    {
        let raw: RawCallback = Box::new(move |payload, _frame| callback(payload));
        self.subscribe(key_expr, Some(raw), queue_size)
    }

    /// Subscribes to live [`M::RobotGlobalState`] snapshots.
    pub fn on_global_state<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::RobotGlobalState) + Send + Sync + 'static,
    {
        let hello = self.inner.hello_ack.clone();
        let raw: RawCallback = Box::new(move |payload, frame| {
            let state = mapping::global_state_from_payload(payload, Some(&hello), Some(frame));
            callback(&state);
        });
        self.subscribe("shidou/telemetry/snapshot", Some(raw), queue_size)
    }

    /// Subscribes to live [`M::MotionSummary`] updates.
    pub fn on_motion_summary<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::MotionSummary) + Send + Sync + 'static,
    {
        let hello = self.inner.hello_ack.clone();
        let raw: RawCallback = Box::new(move |payload, frame| {
            let summary = mapping::motion_summary_from_payload(payload, Some(frame));
            let _ = &hello;
            callback(&summary);
        });
        self.subscribe("shidou/telemetry/motion", Some(raw), queue_size)
    }

    /// Subscribes to live [`M::ActuatorFeedback`] updates.
    pub fn on_motion_feedback<F>(
        &self,
        callback: F,
        queue_size: usize,
    ) -> Result<Subscription, Error>
    where
        F: Fn(&M::ActuatorFeedback) + Send + Sync + 'static,
    {
        let hello = self.inner.hello_ack.clone();
        let raw: RawCallback = Box::new(move |payload, frame| {
            let feedback = mapping::actuator_feedback_from_payload(payload, Some(&hello), Some(frame));
            callback(&feedback);
        });
        self.subscribe("shidou/telemetry/motion", Some(raw), queue_size)
    }

    /// Subscribes to live [`M::NavPoseState`] updates.
    pub fn on_nav_pose<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&M::NavPoseState) + Send + Sync + 'static,
    {
        let hello = self.inner.hello_ack.clone();
        let raw: RawCallback = Box::new(move |payload, frame| {
            let pose = mapping::nav_pose_from_payload(payload, Some(&hello), Some(frame));
            callback(&pose);
        });
        self.subscribe("shidou/nav/pose", Some(raw), queue_size)
    }

    /// 订阅整机安全故障告警事件（`shidou/safety/fault`）。
    pub fn on_fault<F>(&self, callback: F, queue_size: usize) -> Result<Subscription, Error>
    where
        F: Fn(&Value) + Send + Sync + 'static,
    {
        self.on_topic("shidou/safety/fault", callback, queue_size)
    }

    /// 以轮询模式订阅整机安全故障告警事件（`shidou/safety/fault`）。
    pub fn poll_faults(&self, queue_size: usize) -> Result<Subscription, Error> {
        self.subscribe("shidou/safety/fault", None, queue_size)
    }

    /// 以强类型轮询模式订阅全局状态快照 [`M::RobotGlobalState`]。
    pub fn poll_global_state(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::RobotGlobalState>, Error> {
        let hello = self.inner.hello_ack.clone();
        let sub = self.subscribe("shidou/telemetry/snapshot", None, queue_size)?;
        Ok(TypedSubscription::new(sub, move |payload, frame| {
            mapping::global_state_from_payload(payload, Some(&hello), Some(frame))
        }))
    }

    /// 以强类型轮询模式订阅运动汇总状态 [`M::MotionSummary`]。
    pub fn poll_motion_summary(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::MotionSummary>, Error> {
        let sub = self.subscribe("shidou/telemetry/motion", None, queue_size)?;
        Ok(TypedSubscription::new(sub, |payload, frame| {
            mapping::motion_summary_from_payload(payload, Some(frame))
        }))
    }

    /// 以强类型轮询模式订阅实时执行器反馈 [`M::ActuatorFeedback`]。
    pub fn poll_motion_feedback(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::ActuatorFeedback>, Error> {
        let hello = self.inner.hello_ack.clone();
        let sub = self.subscribe("shidou/telemetry/motion", None, queue_size)?;
        Ok(TypedSubscription::new(sub, move |payload, frame| {
            mapping::actuator_feedback_from_payload(payload, Some(&hello), Some(frame))
        }))
    }

    /// 以强类型轮询模式订阅底盘导航位姿 [`M::NavPoseState`]。
    pub fn poll_nav_pose(
        &self,
        queue_size: usize,
    ) -> Result<TypedSubscription<M::NavPoseState>, Error> {
        let hello = self.inner.hello_ack.clone();
        let sub = self.subscribe("shidou/nav/pose", None, queue_size)?;
        Ok(TypedSubscription::new(sub, move |payload, frame| {
            mapping::nav_pose_from_payload(payload, Some(&hello), Some(frame))
        }))
    }

    // -----------------------------------------------------------------------
    // Leases
    // -----------------------------------------------------------------------

    /// Acquires a control lease; the returned guard auto-renews until released or dropped.
    pub fn acquire_control(&self, options: LeaseOptions) -> Result<LeaseGuard, Error> {
        let mut mask: u32;
        let names: Vec<String>;
        if options.group_mask.unwrap_or(0) == 0 {
            if options.groups.is_empty() {
                return Err(Error::Sdk(
                    "group_mask, groups, or group is required".to_string(),
                ));
            }
            let mut combined = 0u32;
            for name in &options.groups {
                combined |= mapping::group_mask_from_name(name)?;
            }
            mask = combined;
            names = options.groups.clone();
        } else {
            mask = options.group_mask.unwrap_or(0);
            if (mask & !mapping::GROUP_WHOLE_BODY) != 0 {
                return Err(Error::Sdk(
                    "group_mask must be a non-zero subset of ActuatorGroupBit".to_string(),
                ));
            }
            names = mapping::group_names_from_mask(mask);
        }
        let delegate = match &options.delegate_to {
            Some(value) => value.clone(),
            None => {
                if options.delegated {
                    "shidou_control".to_string()
                } else {
                    String::new()
                }
            }
        };
        let mut params = Map::new();
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        params.insert(
            "groups".to_string(),
            Value::Array(names.iter().map(|name| Value::String(name.clone())).collect()),
        );
        params.insert("ttl_ms".to_string(), Value::from(options.ttl_ms));
        params.insert(
            "requested_mode".to_string(),
            Value::from(mapping::control_mode_value_mode(&options.mode) as i64),
        );
        params.insert(
            "display_name".to_string(),
            Value::String(
                options
                    .display_name
                    .clone()
                    .unwrap_or_else(|| self.inner.options.client_name.clone()),
            ),
        );
        if !delegate.is_empty() {
            params.insert("delegate_to".to_string(), Value::String(delegate));
        }
        let response = self.inner.rpc_payload(
            "shidou/rpc/lease/acquire_lease",
            Value::Object(params.clone()),
            None,
            5.0,
        )?;
        let token = response
            .get("token")
            .and_then(Value::as_object)
            .cloned()
            .ok_or_else(|| Error::Sdk("acquire_lease reply is missing token".to_string()))?;
        let mut granted_ttl_ms = options.ttl_ms;
        if let Some(granted) = response
            .get("granted_ttl_ms")
            .and_then(Value::as_i64)
            .filter(|value| *value > 0)
        {
            granted_ttl_ms = granted as u64;
        }
        let renew_interval_s = if options.renew_interval_s > 0.0 {
            options.renew_interval_s
        } else {
            0.3
        };
        let state = LeaseState::new(
            Arc::clone(&self.inner),
            token,
            mask,
            options.ttl_ms,
            granted_ttl_ms,
            params,
            options.stop_before_release,
            renew_interval_s,
        );
        self.inner.remember_lease(&state);
        state.start();
        let _ = &mut mask;
        Ok(LeaseGuard::new(state))
    }

    /// 按执行器组名申请默认委托控制租约（不会自动使能电机）。
    pub fn acquire_control_group(&self, group: &str, ttl_ms: u64) -> Result<LeaseGuard, Error> {
        let mut options = LeaseOptions::default();
        options.groups.push(group.to_string());
        options.ttl_ms = ttl_ms;
        self.acquire_control(options)
    }

    /// 按执行器组位掩码申请默认委托控制租约（不会自动使能电机）。
    pub fn acquire_control_mask(&self, group_mask: u32, ttl_ms: u64) -> Result<LeaseGuard, Error> {
        let mut options = LeaseOptions::default();
        options.group_mask = Some(group_mask);
        options.ttl_ms = ttl_ms;
        self.acquire_control(options)
    }

    // -----------------------------------------------------------------------
    // Control
    // -----------------------------------------------------------------------

    /// 显式使能租约覆盖的执行器组（使用设备默认模式）。
    pub fn enable_motion(&self, lease: &LeaseGuard, timeout_s: f64) -> Result<Value, Error> {
        self.enable_motion_with_mode(lease, "", timeout_s)
    }

    /// 显式使能租约覆盖的执行器组并指定初始控制模式。
    pub fn enable_motion_with_mode(
        &self,
        lease: &LeaseGuard,
        mode: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let token = lease.token_any()?;
        let mut params = Map::new();
        params.insert(
            "group_mask".to_string(),
            Value::from(lease.group_mask() as u64),
        );
        if !mode.trim().is_empty() {
            params.insert(
                "initial_mode".to_string(),
                Value::from(mapping::control_mode_value_mode(mode) as i64),
            );
        }
        self.inner.rpc_payload(
            "shidou/rpc/motion/enable",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 失能所有执行器组。
    pub fn disable_motion(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner
            .rpc_payload("shidou/rpc/motion/disable", empty_object(), None, timeout_s)
    }

    /// 失能指定执行器组（无抱闸手臂建议先切阻尼缓冲）。
    pub fn disable_motion_group(
        &self,
        group: &str,
        immediate: bool,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        self.disable_motion_mask(mask, immediate, timeout_s)
    }

    /// 按位掩码失能执行器组（`group_mask = 0` 表示全部）。
    pub fn disable_motion_mask(
        &self,
        group_mask: u32,
        immediate: bool,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        if (group_mask & !mapping::GROUP_WHOLE_BODY) != 0 {
            return Err(Error::Sdk(
                "group_mask must be a subset of ActuatorGroupBit".to_string(),
            ));
        }
        let mut params = Map::new();
        if group_mask != 0 {
            params.insert("group_mask".to_string(), Value::from(group_mask as u64));
        }
        if immediate {
            params.insert("immediate".to_string(), Value::Bool(true));
        }
        self.inner.rpc_payload(
            "shidou/rpc/motion/disable",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 清除整机故障/急停锁存（绝不会自动重新使能电机）。
    pub fn clear_fault(&self, reason: &str, timeout_s: f64) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert("reason".to_string(), Value::String(reason.to_string()));
        self.inner.rpc_payload(
            "shidou/rpc/motion/clear_fault",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 清除指定执行器组的故障锁存（不会自动重新使能电机）。
    pub fn clear_group_fault(
        &self,
        group: &str,
        reason: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        self.clear_group_fault_mask(mask, reason, timeout_s)
    }

    /// 按位掩码清除执行器组故障锁存（不会自动重新使能电机）。
    pub fn clear_group_fault_mask(
        &self,
        group_mask: u32,
        reason: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        if group_mask == 0 || (group_mask & !mapping::GROUP_WHOLE_BODY) != 0 {
            return Err(Error::Sdk(
                "group_mask must be a non-zero subset of ActuatorGroupBit".to_string(),
            ));
        }
        let mut params = Map::new();
        params.insert("group_mask".to_string(), Value::from(group_mask as u64));
        params.insert("reason".to_string(), Value::String(reason.to_string()));
        self.inner.rpc_payload(
            "shidou/rpc/motion/clear_group_fault",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 在线切换指定执行器组的控制模式。
    pub fn switch_mode(
        &self,
        lease: &LeaseGuard,
        group: &str,
        mode: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        self.switch_mode_mask(lease, mask, mode, timeout_s)
    }

    /// 按位掩码在线切换控制模式。
    pub fn switch_mode_mask(
        &self,
        lease: &LeaseGuard,
        group_mask: u32,
        mode: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        if group_mask == 0 || (group_mask & !mapping::GROUP_WHOLE_BODY) != 0 {
            return Err(Error::Sdk(
                "group_mask must be a non-zero subset of ActuatorGroupBit".to_string(),
            ));
        }
        let token = lease.token_for_mask(group_mask)?;
        let mut params = Map::new();
        params.insert("group_mask".to_string(), Value::from(group_mask as u64));
        params.insert(
            "target_mode".to_string(),
            Value::from(mapping::control_mode_value_mode(mode) as i64),
        );
        self.inner.rpc_payload(
            "shidou/rpc/motion/switch_mode",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 软停止指定执行器组（`group` 为空时停止全部）并保持在 `HOLD` 态不断使能。
    pub fn stop_group(
        &self,
        lease: &LeaseGuard,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let (group_name, token) = if group.trim().is_empty() {
            (String::new(), lease.token_any()?)
        } else {
            let name = mapping::normalize_group_name(group);
            let mask = mapping::group_mask_from_name(&name)?;
            (name, lease.token_for_mask(mask)?)
        };
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        self.inner.rpc_payload(
            "shidou/rpc/control/stop",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 使指定执行器组进入纯粘性阻尼模式（不断电，无抱闸手臂软着陆常用）。
    pub fn enter_damping(
        &self,
        lease: &LeaseGuard,
        group: &str,
        kd: f64,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("enable".to_string(), Value::Bool(true));
        params.insert("kd".to_string(), f64_value(kd));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/damping_enter",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 退出纯粘性阻尼模式并保持当前姿态。
    pub fn exit_damping(
        &self,
        lease: &LeaseGuard,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("enable".to_string(), Value::Bool(false));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/damping_exit",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 为指定执行器组激活已部署的策略包。
    pub fn enter_policy(
        &self,
        lease: &LeaseGuard,
        group: &str,
        app_id: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("app_id".to_string(), Value::String(app_id.to_string()));
        params.insert("enable".to_string(), Value::Bool(true));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/policy_activate",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 停用指定执行器组上正在运行的策略包。
    pub fn exit_policy(
        &self,
        lease: &LeaseGuard,
        group: &str,
        app_id: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("app_id".to_string(), Value::String(app_id.to_string()));
        params.insert("enable".to_string(), Value::Bool(false));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/policy_activate",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 进入系统维护态（要求所有执行器组均处于失能状态）。
    pub fn enter_maintenance(
        &self,
        submode: &str,
        reason: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert(
            "submode".to_string(),
            Value::String(submode.trim().to_ascii_uppercase()),
        );
        params.insert("reason".to_string(), Value::String(reason.to_string()));
        self.inner.rpc_payload(
            "shidou/rpc/motion/enter_maintenance",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 退出系统维护态并恢复正常运行就绪态。
    pub fn exit_maintenance(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/motion/exit_maintenance",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 查询设备上报的机型能力矩阵（支持模式、可无扰切换集合、`has_brake` 与关节限位）。
    pub fn get_capabilities(&self, timeout_s: f64) -> Result<crate::robot::Capabilities, Error> {
        let payload = self.inner.rpc_payload(
            "shidou/rpc/motion/capabilities",
            empty_object(),
            None,
            timeout_s,
        )?;
        Ok(crate::robot::capabilities_from_payload(&payload))
    }

    /// 打包同步下发单轴或多轴直控目标帧（绕过高层控制服务）。
    ///
    /// - 必须使用 `delegated = false` 申请的租约
    /// - 不会自动叠加重力补偿；`MIT` 模式下如需悬停请自行在 `tau_ff` 填入前馈力矩
    /// - `MIT` / `CSP` 模式下需在 `100 ms` 安全看门狗窗口内刷新（推荐 `50 Hz` / `20 ms`）
    pub fn send_actuators(
        &self,
        lease: &LeaseGuard,
        group: &str,
        items: &[crate::robot::ActuatorTarget],
        sequence: Option<u64>,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        if items.is_empty() {
            return Err(Error::Sdk("items must not be empty".to_string()));
        }
        let group_name = mapping::normalize_group_name(group);
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let wire_items: Vec<Value> = items.iter().map(|it| it.to_wire()).collect();
        let seq = sequence
            .filter(|s| *s > 0)
            .unwrap_or_else(|| self.inner.next_sequence(&format!("act:{group_name}")));
        let mut params = Map::new();
        params.insert("sequence".to_string(), Value::from(seq));
        params.insert(
            "sender_mono_ns".to_string(),
            Value::from(mapping::monotonic_now_ns()),
        );
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        params.insert("items".to_string(), Value::Array(wire_items));
        let key_expr = format!("shidou/motion/command/{group_name}");
        self.inner
            .publish_payload(&key_expr, Value::Object(params), Some(&token), timeout_s)
    }

    /// 非阻塞（`no_ack`）打包同步下发单轴或多轴直控目标帧。
    pub fn send_actuators_nowait(
        &self,
        lease: &LeaseGuard,
        group: &str,
        items: &[crate::robot::ActuatorTarget],
        sequence: Option<u64>,
    ) -> Result<Value, Error> {
        if items.is_empty() {
            return Err(Error::Sdk("items must not be empty".to_string()));
        }
        let group_name = mapping::normalize_group_name(group);
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let wire_items: Vec<Value> = items.iter().map(|it| it.to_wire()).collect();
        let seq = sequence
            .filter(|s| *s > 0)
            .unwrap_or_else(|| self.inner.next_sequence(&format!("act:{group_name}")));
        let mut params = Map::new();
        params.insert("sequence".to_string(), Value::from(seq));
        params.insert(
            "sender_mono_ns".to_string(),
            Value::from(mapping::monotonic_now_ns()),
        );
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        params.insert("items".to_string(), Value::Array(wire_items));
        let key_expr = format!("shidou/motion/command/{group_name}");
        self.inner
            .publish_nowait(&key_expr, Value::Object(params), Some(&token))
    }

    fn resolve_group(&self, preferred: &str, fallback: &str) -> Result<String, Error> {
        let candidate = if preferred.is_empty() {
            fallback
        } else {
            preferred
        };
        if candidate.trim().is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        Ok(mapping::normalize_group_name(candidate))
    }

    /// 发布实时流式关节目标设定点（推荐 `50 Hz` 连续跟踪，单位 `rad` / `rad/s` / `Nm`）。
    pub fn stream_joints(
        &self,
        lease: &LeaseGuard,
        target: &M::JointAngleTarget,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = self.resolve_group(group, &target.planning_group)?;
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let sequence = if target.sequence != 0 {
            target.sequence
        } else {
            self.inner.next_sequence(&format!("joint:{group_name}"))
        };
        let sender = if target.sender_mono_ns != 0 {
            target.sender_mono_ns
        } else {
            mapping::monotonic_now_ns()
        };
        let mut payload = mapping::joint_angle_target_to_wire(target, sequence, sender);
        if payload
            .get("planning_group")
            .and_then(Value::as_str)
            .unwrap_or("")
            .is_empty()
        {
            if let Some(map) = payload.as_object_mut() {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name.clone()),
                );
            }
        }
        self.inner.publish_payload(
            &format!("shidou/control/joint/target/{group_name}"),
            payload,
            Some(&token),
            timeout_s,
        )
    }

    /// 非阻塞（`no_ack`）发布实时流式关节目标设定点。
    pub fn stream_joints_nowait(
        &self,
        lease: &LeaseGuard,
        target: &M::JointAngleTarget,
        group: &str,
    ) -> Result<Value, Error> {
        let group_name = self.resolve_group(group, &target.planning_group)?;
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let sequence = if target.sequence != 0 {
            target.sequence
        } else {
            self.inner.next_sequence(&format!("joint:{group_name}"))
        };
        let sender = if target.sender_mono_ns != 0 {
            target.sender_mono_ns
        } else {
            mapping::monotonic_now_ns()
        };
        let mut payload = mapping::joint_angle_target_to_wire(target, sequence, sender);
        if payload
            .get("planning_group")
            .and_then(Value::as_str)
            .unwrap_or("")
            .is_empty()
        {
            if let Some(map) = payload.as_object_mut() {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name.clone()),
                );
            }
        }
        self.inner.publish_nowait(
            &format!("shidou/control/joint/target/{group_name}"),
            payload,
            Some(&token),
        )
    }

    /// 通过 RPC 发起关节空间点到点运动（异步返回 `action_id`，单位 `rad`）。
    pub fn move_joints(
        &self,
        lease: &LeaseGuard,
        target: &M::JointAngleTarget,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = self.resolve_group(group, &target.planning_group)?;
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let sequence = if target.sequence != 0 {
            target.sequence
        } else {
            self.inner.next_sequence(&format!("joint_rpc:{group_name}"))
        };
        let sender = if target.sender_mono_ns != 0 {
            target.sender_mono_ns
        } else {
            mapping::monotonic_now_ns()
        };
        let mut params = mapping::joint_angle_target_to_wire(target, sequence, sender);
        if let Some(map) = params.as_object_mut() {
            if map
                .get("planning_group")
                .and_then(Value::as_str)
                .unwrap_or("")
                .is_empty()
            {
                map.insert("planning_group".to_string(), Value::String(group_name));
            }
            map.insert("group_mask".to_string(), Value::from(mask as u64));
        }
        self.inner.rpc_payload(
            "shidou/rpc/control/set_joint_angles",
            params,
            Some(&token),
            timeout_s,
        )
    }

    /// 发布实时流式笛卡尔末端位姿目标（需先调用 [`Self::enter_servo`]）。
    pub fn stream_pose(
        &self,
        lease: &LeaseGuard,
        target: &M::CartesianTarget,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = self.resolve_group(group, &target.planning_group)?;
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let sequence = if target.sequence != 0 {
            target.sequence
        } else {
            self.inner.next_sequence(&format!("cartesian:{group_name}"))
        };
        let sender = if target.sender_mono_ns != 0 {
            target.sender_mono_ns
        } else {
            mapping::monotonic_now_ns()
        };
        let mut payload = mapping::cartesian_target_to_wire(target, sequence, sender);
        if payload
            .get("planning_group")
            .and_then(Value::as_str)
            .unwrap_or("")
            .is_empty()
        {
            if let Some(map) = payload.as_object_mut() {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name.clone()),
                );
            }
        }
        self.inner.publish_payload(
            &format!("shidou/control/cartesian/target/{group_name}"),
            payload,
            Some(&token),
            timeout_s,
        )
    }

    /// 非阻塞（`no_ack`）发布实时流式笛卡尔末端位姿目标。
    pub fn stream_pose_nowait(
        &self,
        lease: &LeaseGuard,
        target: &M::CartesianTarget,
        group: &str,
    ) -> Result<Value, Error> {
        let group_name = self.resolve_group(group, &target.planning_group)?;
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let sequence = if target.sequence != 0 {
            target.sequence
        } else {
            self.inner.next_sequence(&format!("cartesian:{group_name}"))
        };
        let sender = if target.sender_mono_ns != 0 {
            target.sender_mono_ns
        } else {
            mapping::monotonic_now_ns()
        };
        let mut payload = mapping::cartesian_target_to_wire(target, sequence, sender);
        if payload
            .get("planning_group")
            .and_then(Value::as_str)
            .unwrap_or("")
            .is_empty()
        {
            if let Some(map) = payload.as_object_mut() {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name.clone()),
                );
            }
        }
        self.inner.publish_nowait(
            &format!("shidou/control/cartesian/target/{group_name}"),
            payload,
            Some(&token),
        )
    }

    /// 进入重力补偿拖拽示教模式（`damping_scale` 调节拖动阻尼比例）。
    pub fn enter_teach(
        &self,
        lease: &LeaseGuard,
        group: &str,
        damping_scale: f64,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("enable".to_string(), Value::Bool(true));
        params.insert("damping_scale".to_string(), f64_value(damping_scale));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/teach_enter",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 退出拖拽示教模式并回到正常受控状态。
    pub fn exit_teach(
        &self,
        lease: &LeaseGuard,
        group: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("enable".to_string(), Value::Bool(false));
        params.insert("damping_scale".to_string(), f64_value(1.0));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/teach_exit",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 进入实时笛卡尔伺服模式，可限制线速度（`m/s`）与角速度（`rad/s`）上限。
    pub fn enter_servo(
        &self,
        lease: &LeaseGuard,
        group: &str,
        ee_frame: &str,
        max_linear_vel: f64,
        max_angular_vel: f64,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("ee_frame".to_string(), Value::String(ee_frame.to_string()));
        params.insert("enable".to_string(), Value::Bool(true));
        params.insert("max_linear_vel".to_string(), f64_value(max_linear_vel));
        params.insert("max_angular_vel".to_string(), f64_value(max_angular_vel));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/cartesian_servo_enter",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 退出实时笛卡尔伺服模式。
    pub fn exit_servo(
        &self,
        lease: &LeaseGuard,
        group: &str,
        ee_frame: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert("ee_frame".to_string(), Value::String(ee_frame.to_string()));
        params.insert("enable".to_string(), Value::Bool(false));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/cartesian_servo_exit",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 查询指定 `action_id` 对应的异步动作执行状态与进度。
    pub fn get_action_status(&self, action_id: &str, timeout_s: f64) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert(
            "action_id".to_string(),
            Value::String(action_id.to_string()),
        );
        self.inner.rpc_payload(
            "shidou/rpc/action/status",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 请求取消指定 `action_id` 对应的异步动作。
    pub fn cancel_action(&self, action_id: &str, timeout_s: f64) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert(
            "action_id".to_string(),
            Value::String(action_id.to_string()),
        );
        self.inner.rpc_payload(
            "shidou/rpc/action/cancel",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 列出当前正在执行的活跃异步动作。
    pub fn list_active_actions(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/action/list_active",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 查询指定机械臂组当前末端 TCP 笛卡尔位姿（只读 RPC）。
    pub fn get_tcp_pose(
        &self,
        group: &str,
        base_frame: &str,
        ee_frame: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        mapping::group_mask_from_name(&group_name)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert(
            "base_frame".to_string(),
            Value::String(base_frame.to_string()),
        );
        params.insert("ee_frame".to_string(), Value::String(ee_frame.to_string()));
        self.inner.rpc_payload(
            "shidou/rpc/control/get_tcp_pose",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 计算给定关节角（`rad`）的正运动学末端位姿（只读 RPC）。
    pub fn compute_fk(
        &self,
        group: &str,
        positions: &[f64],
        base_frame: &str,
        ee_frame: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        mapping::group_mask_from_name(&group_name)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert(
            "base_frame".to_string(),
            Value::String(base_frame.to_string()),
        );
        params.insert("ee_frame".to_string(), Value::String(ee_frame.to_string()));
        params.insert(
            "positions".to_string(),
            Value::Array(positions.iter().copied().map(f64_value).collect()),
        );
        self.inner.rpc_payload(
            "shidou/rpc/control/compute_fk",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 求解目标末端位姿的逆运动学关节角（只读 RPC）。
    pub fn compute_ik(
        &self,
        group: &str,
        target_pose: &M::Pose,
        seed_positions: &[f64],
        base_frame: &str,
        ee_frame: &str,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        mapping::group_mask_from_name(&group_name)?;
        let mut params = Map::new();
        params.insert("planning_group".to_string(), Value::String(group_name));
        params.insert(
            "base_frame".to_string(),
            Value::String(base_frame.to_string()),
        );
        params.insert("ee_frame".to_string(), Value::String(ee_frame.to_string()));
        let mut pos_map = Map::new();
        if let Some(p) = &target_pose.position {
            pos_map.insert("x".to_string(), f64_value(p.x));
            pos_map.insert("y".to_string(), f64_value(p.y));
            pos_map.insert("z".to_string(), f64_value(p.z));
        } else {
            pos_map.insert("x".to_string(), f64_value(0.0));
            pos_map.insert("y".to_string(), f64_value(0.0));
            pos_map.insert("z".to_string(), f64_value(0.0));
        }
        let mut ori_map = Map::new();
        if let Some(o) = &target_pose.orientation {
            ori_map.insert("x".to_string(), f64_value(o.x));
            ori_map.insert("y".to_string(), f64_value(o.y));
            ori_map.insert("z".to_string(), f64_value(o.z));
            ori_map.insert("w".to_string(), f64_value(o.w));
        } else {
            ori_map.insert("x".to_string(), f64_value(0.0));
            ori_map.insert("y".to_string(), f64_value(0.0));
            ori_map.insert("z".to_string(), f64_value(0.0));
            ori_map.insert("w".to_string(), f64_value(1.0));
        }
        let mut pose_map = Map::new();
        pose_map.insert("position".to_string(), Value::Object(pos_map));
        pose_map.insert("orientation".to_string(), Value::Object(ori_map));
        params.insert("target_pose".to_string(), Value::Object(pose_map));
        if !seed_positions.is_empty() {
            params.insert(
                "seed_positions".to_string(),
                Value::Array(seed_positions.iter().copied().map(f64_value).collect()),
            );
        }
        self.inner.rpc_payload(
            "shidou/rpc/control/compute_ik",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 移动到机型定义的命名预设姿态（如 `"home"` / `"ready"` / `"park"`，`vel_scale` 范围 `(0, 1]`）。
    pub fn move_preset(
        &self,
        lease: &LeaseGuard,
        group: &str,
        preset: &str,
        vel_scale: f64,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert(
            "planning_group".to_string(),
            Value::String(group_name),
        );
        params.insert("preset_name".to_string(), Value::String(preset.to_string()));
        params.insert("velocity_scale".to_string(), f64_value(vel_scale));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/move_preset",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 设置夹爪归一化开合度 `[0.0, 1.0]`，`max_effort` 同时限制规划加速度与硬件力矩上限。
    pub fn set_gripper(
        &self,
        lease: &LeaseGuard,
        request: &M::SetGripperRequest,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mask = mapping::GROUP_GRIPPERS;
        let token = lease.token_for_mask(mask)?;
        let mut params = mapping::set_gripper_to_wire(request);
        if let Some(map) = params.as_object_mut() {
            map.insert("group_mask".to_string(), Value::from(mask as u64));
        }
        self.inner.rpc_payload(
            "shidou/rpc/control/set_gripper",
            params,
            Some(&token),
            timeout_s,
        )
    }

    /// 控制升降推杆目标高度（单位 `m`）与最大速度（`m/s`）。
    pub fn set_lift(
        &self,
        lease: &LeaseGuard,
        height_m: f64,
        max_vel_mps: f64,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mask = mapping::GROUP_LIFT;
        let token = lease.token_for_mask(mask)?;
        let mut params = Map::new();
        params.insert("height_m".to_string(), f64_value(height_m));
        params.insert("max_vel_mps".to_string(), f64_value(max_vel_mps));
        params.insert("group_mask".to_string(), Value::from(mask as u64));
        self.inner.rpc_payload(
            "shidou/rpc/control/set_lift",
            Value::Object(params),
            Some(&token),
            timeout_s,
        )
    }

    /// 下发底盘线速度 `vx`（`m/s`）与角速度 `wz`（`rad/s`）；`hold_ms` 为安全看门狗毫秒窗口。
    pub fn stream_chassis_velocity(
        &self,
        lease: &LeaseGuard,
        vx: f64,
        wz: f64,
        hold_ms: u32,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let mask = mapping::GROUP_CHASSIS;
        let token = lease.token_for_mask(mask)?;
        let mut payload = Map::new();
        payload.insert(
            "sequence".to_string(),
            Value::from(self.inner.next_sequence("chassis")),
        );
        payload.insert(
            "sender_mono_ns".to_string(),
            Value::from(mapping::monotonic_now_ns()),
        );
        payload.insert("linear_x_mps".to_string(), f64_value(vx));
        payload.insert("angular_z_rps".to_string(), f64_value(wz));
        payload.insert("hold_ms".to_string(), Value::from(hold_ms as u64));
        self.inner.publish_payload(
            "shidou/control/chassis/vel",
            Value::Object(payload),
            Some(&token),
            timeout_s,
        )
    }

    /// 非阻塞（`no_ack`）下发底盘速度指令，适合高频遥操作或闭环控制。
    pub fn stream_chassis_velocity_nowait(
        &self,
        lease: &LeaseGuard,
        vx: f64,
        wz: f64,
        hold_ms: u32,
    ) -> Result<Value, Error> {
        let mask = mapping::GROUP_CHASSIS;
        let token = lease.token_for_mask(mask)?;
        let mut payload = Map::new();
        payload.insert(
            "sequence".to_string(),
            Value::from(self.inner.next_sequence("chassis")),
        );
        payload.insert(
            "sender_mono_ns".to_string(),
            Value::from(mapping::monotonic_now_ns()),
        );
        payload.insert("linear_x_mps".to_string(), f64_value(vx));
        payload.insert("angular_z_rps".to_string(), f64_value(wz));
        payload.insert("hold_ms".to_string(), Value::from(hold_ms as u64));
        self.inner.publish_nowait(
            "shidou/control/chassis/vel",
            Value::Object(payload),
            Some(&token),
        )
    }

    /// 发起单目标笛卡尔规划运动。
    pub fn move_pose(
        &self,
        lease: &LeaseGuard,
        request: &M::CartesianMoveSingleRequest,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(&request.planning_group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = mapping::cartesian_move_single_to_wire(request);
        if let Some(map) = params.as_object_mut() {
            if map
                .get("planning_group")
                .and_then(Value::as_str)
                .unwrap_or("")
                .is_empty()
            {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name),
                );
            }
            map.insert("group_mask".to_string(), Value::from(mask as u64));
            drop_zero_scale(map, "velocity_scale");
            drop_zero_scale(map, "accel_scale");
        }
        self.inner.rpc_payload(
            "shidou/rpc/control/cartesian_move_single",
            params,
            Some(&token),
            timeout_s,
        )
    }

    /// 发起多路点平滑融合笛卡尔轨迹运动。
    pub fn move_waypoints(
        &self,
        lease: &LeaseGuard,
        request: &M::CartesianMoveMultiRequest,
        timeout_s: f64,
    ) -> Result<Value, Error> {
        let group_name = mapping::normalize_group_name(&request.planning_group);
        if group_name.is_empty() {
            return Err(Error::Sdk("an actuator group name is required".to_string()));
        }
        let mask = mapping::group_mask_from_name(&group_name)?;
        let token = lease.token_for_mask(mask)?;
        let mut params = mapping::cartesian_move_multi_to_wire(request);
        if let Some(map) = params.as_object_mut() {
            if map
                .get("planning_group")
                .and_then(Value::as_str)
                .unwrap_or("")
                .is_empty()
            {
                map.insert(
                    "planning_group".to_string(),
                    Value::String(group_name),
                );
            }
            map.insert("group_mask".to_string(), Value::from(mask as u64));
            drop_zero_scale(map, "accel_scale");
            drop_zero_scale(map, "jerk_scale");
            if let Some(waypoints) = map.get_mut("waypoints").and_then(Value::as_array_mut) {
                for waypoint in waypoints.iter_mut() {
                    if let Some(waypoint_map) = waypoint.as_object_mut() {
                        drop_zero_scale(waypoint_map, "velocity_scale");
                    }
                }
            }
        }
        self.inner.rpc_payload(
            "shidou/rpc/control/cartesian_move_multi",
            params,
            Some(&token),
            timeout_s,
        )
    }

    /// Publishes an emergency stop. Requires no lease.
    pub fn estop(&self, reason: &str, timeout_s: f64) -> Result<Value, Error> {
        let mut payload = Map::new();
        payload.insert("reason".to_string(), Value::String(reason.to_string()));
        payload.insert(
            "source".to_string(),
            Value::String(self.inner.options.client_name.clone()),
        );
        self.inner.publish_payload(
            "shidou/safety/estop",
            Value::Object(payload),
            None,
            timeout_s,
        )
    }

    // -----------------------------------------------------------------------
    // Queries
    // -----------------------------------------------------------------------

    /// 获取原始 JSON 全局状态快照（只读）。
    pub fn get_snapshot(&self, timeout_s: f64) -> Result<Value, Error> {
        let payload = self.inner.rpc_payload(
            "shidou/rpc/telemetry/get_snapshot",
            empty_object(),
            None,
            timeout_s,
        )?;
        Ok(mapping::snapshot_payload(&payload))
    }

    /// 获取结构化全局状态快照 [`M::RobotGlobalState`]（只读）。
    pub fn get_global_state(&self, timeout_s: f64) -> Result<M::RobotGlobalState, Error> {
        let payload = self.get_snapshot(timeout_s)?;
        Ok(mapping::global_state_from_payload(
            &payload,
            Some(&self.inner.hello_ack),
            None,
        ))
    }

    /// 查询近期故障账本历史（`limit = 0` 使用服务端默认条数）。
    pub fn get_fault_history(&self, limit: u32, timeout_s: f64) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert("limit".to_string(), Value::from(limit as u64));
        self.inner.rpc_payload(
            "shidou/rpc/telemetry/get_fault_history",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    /// 查询设备运行与通信诊断信息。
    pub fn get_diagnostics(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/telemetry/get_diagnostics",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 列出已注册传感器及其状态。
    pub fn list_sensors(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/sensor/list_sensors",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 列出当前控制引擎注册的控制器信息。
    pub fn list_controllers(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/control/list_controllers",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 查询机器人身份信息（含唯一序列号 `sn` 与机型变体）。
    pub fn get_identity(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner
            .rpc_payload("shidou/rpc/identity/get", empty_object(), None, timeout_s)
    }

    /// 查询各执行器组当前租约与控制权归属。
    pub fn get_ownership(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner.rpc_payload(
            "shidou/rpc/lease/get_ownership",
            empty_object(),
            None,
            timeout_s,
        )
    }

    /// 查询网关服务状态与连接统计。
    pub fn get_gateway_status(&self, timeout_s: f64) -> Result<Value, Error> {
        self.inner
            .rpc_payload("shidou/rpc/gateway/status", empty_object(), None, timeout_s)
    }

    /// 查询近期转发至下游的控制命令记录（用于调试排障）。
    pub fn get_forwarded_commands(&self, limit: u32, timeout_s: f64) -> Result<Value, Error> {
        let mut params = Map::new();
        params.insert("limit".to_string(), Value::from(limit as u64));
        self.inner.rpc_payload(
            "shidou/rpc/gateway/forwarded_commands",
            Value::Object(params),
            None,
            timeout_s,
        )
    }

    // -----------------------------------------------------------------------
    // Model assets
    // -----------------------------------------------------------------------

    /// Downloads and verifies model assets into `cache_dir/<assets_sha256>`.
    pub fn sync_assets(
        &self,
        https_port: Option<u16>,
        timeout_s: f64,
    ) -> Result<AssetSyncResult, Error> {
        let cache_dir = self
            .inner
            .options
            .cache_dir
            .clone()
            .filter(|path| !path.as_os_str().is_empty())
            .ok_or_else(|| {
                Error::Asset("cache_dir is required to cache model assets".to_string())
            })?;
        let port = https_port.unwrap_or(self.inner.options.https_port);
        assets::sync_model_assets_with_sn(
            &self.inner.options.host,
            port,
            &self.inner.tls,
            &cache_dir,
            timeout_s,
            Some(self.sn().as_str()),
        )
    }
}

impl Drop for RobotClient {
    fn drop(&mut self) {
        self.close();
    }
}
