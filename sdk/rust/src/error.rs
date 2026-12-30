//! Shidou Rust SDK 错误类型与常用状态码定义。

use std::fmt;

use crate::json::Value;

/// 协议主版本或 `schema_hash` 不匹配错误码。
pub const PROTOCOL_MISMATCH_CODE: i64 = 1005;
/// 缺少必需控制租约错误码。
pub const LEASE_REQUIRED_CODE: i64 = 2002;
/// 租约被拒绝或权限不足错误码。
pub const LEASE_DENIED_CODE: i64 = 2003;
/// 租约已过期错误码。
pub const LEASE_EXPIRED_CODE: i64 = 2004;
/// 当前状态不允许执行该操作错误码。
pub const INVALID_STATE_CODE: i64 = 3002;

/// 网关返回的结构化 RPC 状态错误。
#[derive(Debug, Clone, PartialEq)]
pub struct StatusError {
    pub code: i64,
    pub name: String,
    pub message: String,
    pub method: String,
    pub retryable: Option<bool>,
    pub fault_code: Option<u64>,
    pub fault_short_code: String,
    pub payload: Value,
}

/// Shidou Rust SDK 顶层错误枚举。
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// 本地参数校验、租约覆盖不足或协议形状错误。
    Sdk(String),
    /// 操作完成前网关连接已断开。
    ConnectionClosed(String),
    /// 握手或 RPC 等待超时。
    Timeout(String),
    /// 握手阶段被网关拒绝。
    Handshake {
        message: String,
        code: i64,
        name: String,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: String,
    },
    /// 网关与 SDK 的 `protocol_major` 或 `schema_hash` 不一致。
    ProtocolMismatch {
        message: String,
        code: i64,
        name: String,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: String,
    },
    /// TLS 证书钉扎、CA 链或 TOFU 指纹校验失败。
    TlsPin(String),
    /// 网关 RPC 或 publish 返回非零业务状态码。
    Status(StatusError),
    /// 模型资产清单获取、校验或本地缓存安装失败。
    Asset(String),
}

impl Error {
    /// 从网关状态对象构造 [`Error::Status`]。
    pub fn status_from(status: &Value, payload: &Value, method: &str) -> Self {
        let code = status.get("code").and_then(Value::as_i64).unwrap_or(-1);
        let name = status
            .get("name")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_string();
        let message = status
            .get("message")
            .and_then(Value::as_str)
            .unwrap_or("gateway RPC failed")
            .to_string();
        Error::Status(StatusError {
            code,
            name,
            message,
            method: method.to_string(),
            retryable: status.get("retryable").and_then(Value::as_bool),
            fault_code: status.get("fault_code").and_then(Value::as_u64),
            fault_short_code: status
                .get("fault_short_code")
                .and_then(Value::as_str)
                .unwrap_or("")
                .to_string(),
            payload: payload.clone(),
        })
    }

    /// 构造 [`Error::Handshake`] 变体。
    pub fn handshake_parts(
        message: impl Into<String>,
        code: i64,
        name: impl Into<String>,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: impl Into<String>,
    ) -> Self {
        Error::Handshake {
            message: message.into(),
            code,
            name: name.into(),
            expected_protocol_major,
            expected_schema_hash: expected_schema_hash.into(),
        }
    }

    /// 构造 [`Error::ProtocolMismatch`] 变体。
    pub fn protocol_mismatch_parts(
        message: impl Into<String>,
        code: i64,
        name: impl Into<String>,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: impl Into<String>,
    ) -> Self {
        Error::ProtocolMismatch {
            message: message.into(),
            code,
            name: name.into(),
            expected_protocol_major,
            expected_schema_hash: expected_schema_hash.into(),
        }
    }

    /// 返回关联的数值状态码（若有）。
    pub fn code(&self) -> Option<i64> {
        match self {
            Error::Status(status) => Some(status.code),
            Error::Handshake { code, .. } | Error::ProtocolMismatch { code, .. } => Some(*code),
            _ => None,
        }
    }

    /// 返回关联的状态码名称（若无则返回空串）。
    pub fn name(&self) -> &str {
        match self {
            Error::Status(status) => &status.name,
            Error::Handshake { name, .. } | Error::ProtocolMismatch { name, .. } => name,
            _ => "",
        }
    }

    /// 返回可读错误描述信息。
    pub fn message(&self) -> &str {
        match self {
            Error::Sdk(message)
            | Error::ConnectionClosed(message)
            | Error::Timeout(message)
            | Error::TlsPin(message)
            | Error::Asset(message) => message,
            Error::Handshake { message, .. } | Error::ProtocolMismatch { message, .. } => message,
            Error::Status(status) => &status.message,
        }
    }

    /// 若为握手/契约不匹配错误，返回网关期望的协议主版本号。
    pub fn expected_protocol_major(&self) -> Option<u32> {
        match self {
            Error::Handshake {
                expected_protocol_major,
                ..
            }
            | Error::ProtocolMismatch {
                expected_protocol_major,
                ..
            } => *expected_protocol_major,
            _ => None,
        }
    }

    /// 若为握手/契约不匹配错误，返回网关期望的 `schema_hash`。
    pub fn expected_schema_hash(&self) -> &str {
        match self {
            Error::Handshake {
                expected_schema_hash, ..
            }
            | Error::ProtocolMismatch {
                expected_schema_hash, ..
            } => expected_schema_hash,
            _ => "",
        }
    }

    /// 是否为协议/契约不匹配错误。
    pub fn is_protocol_mismatch(&self) -> bool {
        matches!(self, Error::ProtocolMismatch { .. })
    }

    /// 是否为 TLS 校验失败错误。
    pub fn is_tls_pin(&self) -> bool {
        matches!(self, Error::TlsPin(_))
    }

    /// 是否为模型资产同步或校验错误。
    pub fn is_asset(&self) -> bool {
        matches!(self, Error::Asset(_))
    }

    /// 若为业务状态错误，返回内部 [`StatusError`] 引用。
    pub fn status(&self) -> Option<&StatusError> {
        match self {
            Error::Status(status) => Some(status),
            _ => None,
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Status(status) => {
                write!(
                    f,
                    "{}: {} ({} code {})",
                    status.method, status.message, status.name, status.code
                )
            }
            Error::Handshake { message, .. } | Error::ProtocolMismatch { message, .. } => {
                write!(f, "{message}")
            }
            other => write!(f, "{}", other.message()),
        }
    }
}

impl std::error::Error for Error {}
