"""RAII lease guard with automatic 300 ms renewal."""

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
                if not guard_proxy.released:
                    guard_proxy.renew_errors += 1
                    guard_proxy.last_renew_error = exc
            except ReferenceError:
                return


class LeaseGuard:
    """Holds a gateway lease and renews it every 300 ms until released or dropped.

    Use as a context manager (``with client.acquire_control(...) as lease:``) or call
    ``release()`` explicitly. Destruction and ``close()`` both release the lease.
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
        return str(self.token.get("lease_id", ""))

    @property
    def epoch(self) -> int:
        try:
            return int(self.token.get("epoch", 0))
        except (TypeError, ValueError):
            return 0

    @property
    def released(self) -> bool:
        with self._lock:
            return self._released

    @property
    def active(self) -> bool:
        return not self.released and self._client.connected

    def token_dict(self) -> dict[str, Any]:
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
        """Renews once synchronously and returns the server-reported remaining TTL in ms."""
        self._renew_once(background=False)
        return self.last_remaining_ms

    def release(self) -> None:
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
        if client.connected:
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
