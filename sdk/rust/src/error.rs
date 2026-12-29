//! Error model for the Shidou Rust SDK.

use std::fmt;

use crate::json::Value;

pub const PROTOCOL_MISMATCH_CODE: i64 = 1005;
pub const LEASE_REQUIRED_CODE: i64 = 2002;
pub const LEASE_DENIED_CODE: i64 = 2003;
pub const LEASE_EXPIRED_CODE: i64 = 2004;
pub const INVALID_STATE_CODE: i64 = 3002;

/// Structured gateway RPC error decoded from a status payload.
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

/// Top-level SDK error type.
#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    /// Local usage or protocol-shape error (for example, insufficient lease coverage).
    Sdk(String),
    /// The gateway connection closed before the operation completed.
    ConnectionClosed(String),
    /// An RPC or handshake reply did not arrive before the timeout.
    Timeout(String),
    /// The gateway rejected the handshake for a reason other than identity mismatch.
    Handshake {
        message: String,
        code: i64,
        name: String,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: String,
    },
    /// The gateway and SDK disagree on `protocol_major` or `schema_hash`.
    ProtocolMismatch {
        message: String,
        code: i64,
        name: String,
        expected_protocol_major: Option<u32>,
        expected_schema_hash: String,
    },
    /// TLS certificate pinning failed.
    TlsPin(String),
    /// The gateway returned a non-zero RPC or publish status.
    Status(StatusError),
    /// Model asset discovery, verification or caching failed.
    Asset(String),
}

impl Error {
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

    pub fn code(&self) -> Option<i64> {
        match self {
            Error::Status(status) => Some(status.code),
            Error::Handshake { code, .. } | Error::ProtocolMismatch { code, .. } => Some(*code),
            _ => None,
        }
    }

    pub fn name(&self) -> &str {
        match self {
            Error::Status(status) => &status.name,
            Error::Handshake { name, .. } | Error::ProtocolMismatch { name, .. } => name,
            _ => "",
        }
    }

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

    pub fn is_protocol_mismatch(&self) -> bool {
        matches!(self, Error::ProtocolMismatch { .. })
    }

    pub fn is_tls_pin(&self) -> bool {
        matches!(self, Error::TlsPin(_))
    }

    pub fn is_asset(&self) -> bool {
        matches!(self, Error::Asset(_))
    }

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
