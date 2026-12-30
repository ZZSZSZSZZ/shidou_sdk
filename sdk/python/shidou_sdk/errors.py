"""Exception types raised by the shidou Python SDK."""

from __future__ import annotations

from typing import Any


class SdkError(Exception):
    """Base class for all SDK failures."""


class ConnectionClosedError(SdkError):
    """The control transport is no longer usable."""


class TlsPinError(SdkError):
    """The gateway certificate did not match the configured pin."""


class TimeoutError(SdkError):
    """An RPC or handshake did not finish before its deadline."""


class HandshakeError(SdkError):
    """The gateway rejected or did not complete the hello exchange."""

    def __init__(
        self,
        message: str,
        *,
        code: int | None = None,
        name: str = "",
        expected_protocol_major: int | None = None,
        expected_schema_hash: str = "",
    ) -> None:
        super().__init__(message)
        self.code = code
        self.name = name
        self.message = message
        self.expected_protocol_major = expected_protocol_major
        self.expected_schema_hash = expected_schema_hash


class ProtocolMismatchError(HandshakeError):
    """The gateway protocol major or schema hash does not match this SDK."""


class StatusError(SdkError):
    """A gateway RPC or publish returned a non-zero status code."""

    def __init__(
        self,
        code: int,
        name: str,
        message: str,
        *,
        retryable: bool = False,
        fault_code: int = 0,
        fault_short_code: str = "",
        payload: Any = None,
        method: str = "",
    ) -> None:
        text = f"{name or 'RPC_ERROR'} ({code}): {message}" if message else f"{name or 'RPC_ERROR'} ({code})"
        if method:
            text = f"{method}: {text}"
        super().__init__(text)
        self.code = int(code)
        self.name = name
        self.message = message
        self.retryable = bool(retryable)
        self.fault_code = int(fault_code or 0)
        self.fault_short_code = fault_short_code or ""
        self.payload = payload
        self.method = method

    @classmethod
    def from_status(cls, status: dict[str, Any], *, payload: Any = None, method: str = "") -> "StatusError":
        """从网关返回的状态字典构造 ``StatusError``。"""
        return cls(
            int(status.get("code", -1)),
            str(status.get("name", "")),
            str(status.get("message", "")),
            retryable=bool(status.get("retryable", False)),
            fault_code=int(status.get("fault_code", 0) or 0),
            fault_short_code=str(status.get("fault_short_code", "") or ""),
            payload=payload,
            method=method,
        )


class AssetError(SdkError):
    """Model asset download, verification, or cache installation failed."""
