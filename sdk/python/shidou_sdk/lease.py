"""带 RAII 生命周期与 300 ms 自动续期的控制租约守卫。"""

from __future__ import annotations

import threading
import weakref
from typing import Any

from . import errors as _errors

RENEW_INTERVAL_S = 0.3
LEASE_EXPIRED_CODE = 2004
LEASE_DENIED_CODE = 2003
LEASE_REQUIRED_CODE = 2002
INVALID_STATE_CODE = 3002


def _renew_thread_main(guard_proxy: Any, interval_s: float) -> None:
    """Renewal loop holding only a weak reference to the guard.

    A thread that referenced the guard strongly would keep it alive and prevent ``__del__``
    from releasing the lease when the caller drops the last explicit reference.
    """
    try:
        stop = guard_proxy._stop
    except ReferenceError:
        return
    while not stop.wait(interval_s):
        try:
            guard_proxy._renew_once(background=True)
        except ReferenceError:
            return
        except BaseException as exc:  # keep renewing across transient transport errors
            try:
                if not guard_proxy.is_released:
                    guard_proxy.renew_errors += 1
                    guard_proxy.last_renew_error = exc
            except ReferenceError:
                return


class LeaseGuard:
    """持有网关控制租约并在后台默认每 ``300 ms`` 自动续期，直到释放或对象销毁。

    支持 ``with client.acquire_control(...) as lease:`` 上下文管理器，也可显式调用 ``release()``。
    若 ``stop_before_release=True``，释放前会先软停所辖组并保持在 ``HOLD`` 态（不切断使能）。
    常用诊断计数属性：``renewals``、``renew_errors``、``reacquisitions``、``last_remaining_ms``、``last_renew_error``。
    """

    def __init__(
        self,
        client: Any,
        *,
        token: dict[str, Any],
        group_mask: int,
        requested_ttl_ms: int,
        granted_ttl_ms: int,
        acquire_params: dict[str, Any],
        stop_before_release: bool = False,
        renew_interval_s: float = RENEW_INTERVAL_S,
    ) -> None:
        self._client = client
        self._lock = threading.RLock()
        self.token: dict[str, Any] = dict(token)
        self.group_mask = int(group_mask)
        self.requested_ttl_ms = int(requested_ttl_ms)
        self.granted_ttl_ms = int(granted_ttl_ms)
        self.stop_before_release = bool(stop_before_release)
        self._acquire_params = dict(acquire_params)
        self._renew_interval_s = float(renew_interval_s)
        self._released = False
        self._stop = threading.Event()
        self.renewals = 0
        self.renew_errors = 0
        self.reacquisitions = 0
        self.last_remaining_ms = 0
        self.last_renew_error: BaseException | None = None
        self._thread = threading.Thread(
            target=_renew_thread_main,
            args=(weakref.proxy(self), self._renew_interval_s),
            name="shidou-sdk-lease-renew",
            daemon=True,
        )
        self._thread.start()

    @property
    def lease_id(self) -> str:
        """租约唯一 ID。"""
        return str(self.token.get("lease_id", ""))

    @property
    def epoch(self) -> int:
        """租约单调代次（抢占或重申请后递增）。"""
        try:
            return int(self.token.get("epoch", 0))
        except (TypeError, ValueError):
            return 0

    @property
    def is_released(self) -> bool:
        """租约是否已经释放。"""
        with self._lock:
            return self._released

    @property
    def is_active(self) -> bool:
        """租约是否处于有效且连接未断开状态。"""
        return not self.is_released and self._client.is_connected

    def token_dict(self) -> dict[str, Any]:
        """返回当前租约令牌字典副本。"""
        with self._lock:
            return dict(self.token)

    def _lease_token(self) -> dict[str, Any] | None:
        with self._lock:
            if self._released:
                return None
            return dict(self.token)

    def _renew_once(self, *, background: bool = False) -> None:
        token = self._lease_token()
        if token is None:
            return
        try:
            payload = self._client._rpc_payload(
                "shidou/rpc/lease/renew_lease",
                {"ttl_ms": self.requested_ttl_ms},
                lease=token,
                timeout_s=2.0,
            )
        except _errors.StatusError as exc:
            if exc.code in (LEASE_DENIED_CODE, LEASE_EXPIRED_CODE):
                self._reacquire(allow_transient_invalid_state=background)
                return
            raise
        with self._lock:
            if self._released:
                return
            self.renewals += 1
            try:
                self.last_remaining_ms = int(payload.get("remaining_ms", 0))
            except (TypeError, ValueError):
                self.last_remaining_ms = 0
            self.last_renew_error = None

    def _reacquire(self, *, allow_transient_invalid_state: bool = False) -> None:
        attempts = 2 if allow_transient_invalid_state else 1
        response: dict[str, Any] | None = None
        for attempt in range(attempts):
            with self._lock:
                if self._released:
                    return
                params = dict(self._acquire_params)
            try:
                response = self._client._rpc_payload(
                    "shidou/rpc/lease/acquire_lease",
                    params,
                    timeout_s=2.0,
                )
                break
            except _errors.StatusError as exc:
                if allow_transient_invalid_state and exc.code == INVALID_STATE_CODE:
                    if attempt == 0:
                        if self._stop.wait(0.1):
                            return
                        continue
                    return
                raise
        if response is None:
            return
        token = response.get("token")
        if not isinstance(token, dict):
            raise _errors.SdkError("acquire_lease reply is missing token")
        with self._lock:
            if self._released:
                return
            self.token = dict(token)
            try:
                self.granted_ttl_ms = int(response.get("granted_ttl_ms", self.granted_ttl_ms))
            except (TypeError, ValueError):
                pass
            self.reacquisitions += 1
            self.last_renew_error = None

    def refresh(self) -> int:
        """立即同步续租一次，并返回网关报告的剩余 TTL（毫秒）。"""
        self._renew_once(background=False)
        return self.last_remaining_ms

    def release(self) -> None:
        """停止续期线程并释放租约（可重复调用；若开启 ``stop_before_release`` 会先软停至 ``HOLD``）。"""
        with self._lock:
            if self._released:
                return
            self._released = True
            self._stop.set()
            token = dict(self.token)
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)
        client = self._client
        if client.is_connected:
            if self.stop_before_release:
                try:
                    client._stop_groups_for_lease(token, self.group_mask)
                except BaseException:
                    pass
            try:
                client._rpc_payload(
                    "shidou/rpc/lease/release_lease",
                    {},
                    lease=token,
                    timeout_s=2.0,
                )
            except BaseException:
                pass
        try:
            client._forget_lease(self)
        except BaseException:
            pass

    close = release

    def __enter__(self) -> "LeaseGuard":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.release()

    def __del__(self) -> None:
        try:
            self.release()
        except BaseException:
            pass
