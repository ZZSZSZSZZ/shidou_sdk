"""Topic-first ``RobotClient`` for Python."""

from __future__ import annotations

import os
import threading
import time
import weakref
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Callable

from . import _spec, assets as _assets, errors as _errors, mapping as _mapping, transport as _transport
from .lease import LeaseGuard
from .tls import TlsConfig
from .transport import FrameConnection, Subscription

DEFAULT_PORT = 7443
DEFAULT_HTTPS_PORT = 8443
DEFAULT_JOINT_GROUP = "left_arm"
GROUP_WHOLE_BODY = 31
GROUP_GRIPPERS = 4
GROUP_LIFT = 8
GROUP_CHASSIS = 16


@dataclass
class ConnectOptions:
    host: str = "127.0.0.1"
    port: int = DEFAULT_PORT
    read_only: bool = False
    cache_dir: str | None = None
    https_port: int = DEFAULT_HTTPS_PORT
    cert_path: str | None = None
    cert_fingerprint: str = ""
    device_ca: str | None = None
    ca_cert: str | None = None
    tofu: bool = False
    trust_on_first_use: bool = False
    tofu_store: str | None = None
    allow_dev_tofu: bool = False
    timeout_s: float = 5.0
    protocol_major: int | None = None
    schema_hash: str | None = None
    queue_size: int = 1024
    client_name: str = "shidou_sdk_python"


def _field(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


class RobotClient:
    def __init__(
        self,
        *,
        options: ConnectOptions,
        connection: FrameConnection,
        hello_ack: dict[str, Any],
        tls: TlsConfig,
    ) -> None:
        self.options = options
        self.hello_ack = dict(hello_ack)
        self.connection = connection
        self._tls = tls
        self._hello_obj = _HelloView(self.hello_ack)
        self._closed = False
        self._lease_lock = threading.Lock()
        self._leases: "weakref.WeakSet[LeaseGuard]" = weakref.WeakSet()
        self._sub_lock = threading.Lock()
        self._subscriptions: list[Subscription] = []
        self._seq_lock = threading.Lock()
        self._sequences: dict[str, int] = {}

    # ------------------------------------------------------------------ lifecycle
    @classmethod
    def connect(
        cls,
        options: ConnectOptions | Mapping[str, Any] | str | None = None,
        port: int | None = None,
        **kwargs: Any,
    ) -> "RobotClient":
        if options is None:
            merged: dict[str, Any] = {}
        elif isinstance(options, str):
            if "host" in kwargs:
                raise TypeError("host specified both positionally and as a keyword argument")
            merged = {"host": options}
        elif isinstance(options, ConnectOptions):
            merged = dict(options.__dict__)
        elif isinstance(options, Mapping):
            merged = dict(options)
        else:
            raise TypeError("options must be a ConnectOptions, mapping, host str, or None")
        merged.update(kwargs)
        if port is not None:
            merged["port"] = int(port)
        options = ConnectOptions(**merged)
        if not options.cert_path and not options.cert_fingerprint:
            env_cert = os.environ.get("SHIDOU_GATEWAY_CERT_PATH", "").strip()
            if env_cert:
                options = ConnectOptions(**{**options.__dict__, "cert_path": env_cert})
        device_ca = options.device_ca or options.ca_cert
        tofu = options.tofu or options.trust_on_first_use
        if not options.cert_path and not options.cert_fingerprint and not device_ca and not tofu:
            env_ca = (
                os.environ.get("SHIDOU_DEVICE_CA", "").strip()
                or os.environ.get("SHIDOU_CA_CERT", "").strip()
                or os.environ.get("SHIDOU_DEVICE_CA_CERT", "").strip()
            )
            if env_ca:
                device_ca = env_ca
            if os.environ.get("SHIDOU_TLS_TOFU", "").strip().lower() in ("1", "true", "yes", "on"):
                tofu = True
        allow_dev_tofu = bool(
            options.allow_dev_tofu
            or os.environ.get("SHIDOU_TLS_ALLOW_DEV_TOFU", "").strip().lower()
            in ("1", "true", "yes", "on")
        )
        tls = TlsConfig.from_options(
            options.cert_path,
            options.cert_fingerprint,
            device_ca=device_ca,
            tofu=tofu,
            tofu_store=options.tofu_store
            or os.environ.get("SHIDOU_TOFU_STORE", "").strip()
            or os.environ.get("SHIDOU_KNOWN_HOSTS", "").strip()
            or None,
            cache_dir=options.cache_dir,
            allow_dev_tofu=allow_dev_tofu,
        )
        if device_ca and not options.device_ca:
            options = ConnectOptions(**{**options.__dict__, "device_ca": device_ca})
        mode = "viewer" if options.read_only else "admin"
        connection, hello_ack = _transport.open_connection(
            options.host,
            int(options.port),
            tls,
            mode=mode,
            timeout_s=float(options.timeout_s),
            protocol_major=options.protocol_major,
            schema_hash=options.schema_hash,
        )
        return cls(options=options, connection=connection, hello_ack=hello_ack, tls=tls)

    @staticmethod
    def discover(timeout_ms: int = 1500) -> list[dict[str, Any]]:
        """Returns discovered robots. mDNS discovery is host-provided; this build returns none."""
        return []

    @property
    def connected(self) -> bool:
        return not self._closed and not self.connection.closed

    @property
    def role(self) -> str:
        return str(self.hello_ack.get("role", self.hello_ack.get("mode", "admin")))

    @property
    def sn(self) -> str:
        return str(self.hello_ack.get("sn", ""))

    @property
    def session_id(self) -> str:
        return str(self.hello_ack.get("session_id", ""))

    @property
    def protocol_major(self) -> int:
        try:
            return int(self.hello_ack.get("protocol_major", _spec.PROTOCOL_MAJOR))
        except (TypeError, ValueError):
            return _spec.PROTOCOL_MAJOR

    @property
    def schema_hash(self) -> str:
        return str(self.hello_ack.get("schema_hash", _spec.SCHEMA_HASH))

    @property
    def spec_semver(self) -> str:
        return str(self.hello_ack.get("spec_semver", _spec.SPEC_SEMVER))

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        with self._lease_lock:
            leases = list(self._leases)
        for lease in leases:
            try:
                lease.release()
            except BaseException:
                pass
        with self._sub_lock:
            subs = list(self._subscriptions)
        for sub in subs:
            try:
                sub.close()
            except BaseException:
                pass
        try:
            self.connection.close()
        except BaseException:
            pass

    def __enter__(self) -> "RobotClient":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    # ------------------------------------------------------------------ subscriptions
    def subscribe(
        self,
        key_expr: str,
        callback: Callable[[Any], None] | None = None,
        *,
        mapper: Callable[[Any, dict[str, Any]], Any] | None = None,
        queue_size: int | None = None,
    ) -> Subscription:
        sub = self.connection.subscribe(
            key_expr,
            callback=callback,
            mapper=mapper,
            queue_size=int(queue_size or self.options.queue_size),
        )
        with self._sub_lock:
            self._subscriptions.append(sub)
        return sub

    def on_global_state(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        mapper = lambda payload, frame: _mapping.global_state_from_payload(  # noqa: E731
            payload, hello=self._hello_obj, event=frame
        )
        return self.subscribe("shidou/telemetry/snapshot", callback=callback, mapper=mapper, queue_size=queue_size)

    def on_motion_summary(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        mapper = lambda payload, frame: _mapping.motion_summary_from_payload(  # noqa: E731
            payload, hello=self._hello_obj, event=frame
        )
        return self.subscribe("shidou/telemetry/motion", callback=callback, mapper=mapper, queue_size=queue_size)

    def on_motion_feedback(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        mapper = lambda payload, frame: _mapping.actuator_feedback_from_payload(  # noqa: E731
            payload, hello=self._hello_obj, event=frame
        )
        return self.subscribe("shidou/telemetry/motion", callback=callback, mapper=mapper, queue_size=queue_size)

    def on_nav_pose(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        mapper = lambda payload, frame: _mapping.nav_pose_from_payload(  # noqa: E731
            payload, hello=self._hello_obj, event=frame
        )
        return self.subscribe("shidou/nav/pose", callback=callback, mapper=mapper, queue_size=queue_size)

    # ------------------------------------------------------------------ RPC plumbing
    @staticmethod
    def _lease_token_arg(lease: Any) -> dict[str, Any] | None:
        if lease is None:
            return None
        if isinstance(lease, LeaseGuard):
            if lease.released:
                raise _errors.SdkError("lease has been released")
            return lease.token_dict()
        if isinstance(lease, dict):
            return dict(lease)
        raise TypeError("lease must be a LeaseGuard or a lease token dict")

    def _rpc_frame(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        lease: Any = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        token = self._lease_token_arg(lease)
        frame = self.connection.rpc_frame(method, params, lease=token, timeout_s=timeout_s)
        frame_type = frame.get("type")
        if frame_type == "error":
            raise _errors.StatusError.from_status(frame.get("status") or {}, payload=frame, method=method)
        if frame_type != "rpc_result":
            raise _errors.SdkError(f"{method}: unexpected reply type {frame_type!r}")
        status = frame.get("status") or {}
        try:
            code = int(status.get("code", -1))
        except (TypeError, ValueError):
            code = -1
        if code != 0:
            raise _errors.StatusError.from_status(status, payload=frame.get("payload"), method=method)
        return frame

    def _rpc_payload(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        lease: Any = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        frame = self._rpc_frame(method, params, lease=lease, timeout_s=timeout_s)
        payload = frame.get("payload")
        return payload if isinstance(payload, dict) else {}

    def call_rpc(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        lease: Any = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        return self._rpc_payload(method, params, lease=lease, timeout_s=timeout_s)

    def ping(self, timeout_s: float = 5.0) -> dict[str, Any]:
        return self.connection.ping(timeout_s=timeout_s)

    def _publish(
        self,
        key_expr: str,
        payload: dict[str, Any],
        *,
        lease: Any = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        token = self._lease_token_arg(lease)
        frame = self.connection.publish_frame(key_expr, payload, lease=token, timeout_s=timeout_s)
        frame_type = frame.get("type")
        if frame_type == "error":
            raise _errors.StatusError.from_status(
                frame.get("status") or {}, payload=frame, method=f"publish {key_expr}"
            )
        if frame_type != "publish_result":
            raise _errors.SdkError(f"publish {key_expr}: unexpected reply type {frame_type!r}")
        status = frame.get("status") or {}
        try:
            code = int(status.get("code", -1))
        except (TypeError, ValueError):
            code = -1
        if code != 0:
            raise _errors.StatusError.from_status(
                status, payload=frame.get("payload"), method=f"publish {key_expr}"
            )
        payload_out = frame.get("payload")
        return payload_out if isinstance(payload_out, dict) else {}

    # ------------------------------------------------------------------ leases
    def _forget_lease(self, lease: LeaseGuard) -> None:
        with self._lease_lock:
            try:
                self._leases.discard(lease)
            except TypeError:
                pass

    def acquire_control(
        self,
        group_mask: int | None = None,
        *,
        groups: list[str] | None = None,
        group: str | None = None,
        mode: Any = "CSP",
        delegated: bool = True,
        delegate_to: str | None = None,
        ttl_ms: int = 1000,
        display_name: str | None = None,
        stop_before_release: bool = False,
        renew_interval_s: float = 0.3,
    ) -> LeaseGuard:
        if group_mask is None:
            names: list[str] = []
            if groups:
                names = [str(name) for name in groups]
            elif group:
                names = [str(group)]
            if not names:
                raise ValueError("group_mask, groups, or group is required")
            mask = 0
            for name in names:
                mask |= _mapping.group_mask_from_name(name)
        else:
            mask = int(group_mask)
            if mask <= 0 or mask & ~GROUP_WHOLE_BODY:
                raise ValueError("group_mask must be a non-zero subset of ActuatorGroupBit")
            names = _mapping.group_names_from_mask(mask)
        if delegate_to is None:
            delegate = "shidou_control" if delegated else ""
        else:
            delegate = str(delegate_to)
        params: dict[str, Any] = {
            "group_mask": mask,
            "groups": names,
            "ttl_ms": int(ttl_ms),
            "requested_mode": _mapping.control_mode_value(mode),
            "display_name": display_name or self.options.client_name,
        }
        if delegate:
            params["delegate_to"] = delegate
        response = self._rpc_payload("shidou/rpc/lease/acquire_lease", params, timeout_s=5.0)
        token = response.get("token")
        if not isinstance(token, dict):
            raise _errors.SdkError("acquire_lease reply is missing token")
        guard = LeaseGuard(
            self,
            token=token,
            group_mask=mask,
            requested_ttl_ms=int(ttl_ms),
            granted_ttl_ms=int(response.get("granted_ttl_ms", ttl_ms) or ttl_ms),
            acquire_params=params,
            stop_before_release=stop_before_release,
            renew_interval_s=renew_interval_s,
        )
        with self._lease_lock:
            self._leases.add(guard)
        return guard

    def enable_motion(
        self,
        lease: Any,
        *,
        mode: Any = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        token = self._lease_for_group(lease, 0)
        try:
            group_mask = int(token.get("group_mask", 0))
        except (TypeError, ValueError):
            group_mask = 0
        if group_mask <= 0:
            raise _errors.SdkError("lease group_mask is required")
        params: dict[str, Any] = {"group_mask": group_mask}
        if mode is not None:
            params["initial_mode"] = _mapping.control_mode_value(mode)
        return self._rpc_payload(
            "shidou/rpc/motion/enable",
            params,
            lease=token,
            timeout_s=timeout_s,
        )

    def disable_motion(
        self,
        *,
        group: str | None = None,
        group_mask: int = 0,
        immediate: bool = False,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {}
        if group is not None:
            _, mask = self._resolve_group(group, None)
            params["group_mask"] = mask
        elif group_mask:
            mask = int(group_mask)
            if mask < 0 or mask & ~GROUP_WHOLE_BODY:
                raise ValueError("group_mask must be a subset of ActuatorGroupBit")
            params["group_mask"] = mask
        if immediate:
            params["immediate"] = True
        return self._rpc_payload("shidou/rpc/motion/disable", params, timeout_s=timeout_s)

    def clear_fault(self, reason: str = "", *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload(
            "shidou/rpc/motion/clear_fault",
            {"reason": str(reason)},
            timeout_s=timeout_s,
        )

    def clear_group_fault(
        self,
        group: str | int,
        reason: str = "",
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        if isinstance(group, int) and not isinstance(group, bool):
            mask = int(group)
            if mask <= 0 or mask & ~GROUP_WHOLE_BODY:
                raise ValueError("group_mask must be a non-zero subset of ActuatorGroupBit")
        else:
            _, mask = self._resolve_group(str(group), None)
        return self._rpc_payload(
            "shidou/rpc/motion/clear_group_fault",
            {"group_mask": mask, "reason": str(reason)},
            timeout_s=timeout_s,
        )

    def switch_mode(
        self,
        lease: Any,
        group: str | int,
        mode: Any,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        if isinstance(group, int) and not isinstance(group, bool):
            mask = int(group)
            if mask <= 0 or mask & ~GROUP_WHOLE_BODY:
                raise ValueError("group_mask must be a non-zero subset of ActuatorGroupBit")
        else:
            _, mask = self._resolve_group(str(group), None)
        token = self._lease_for_group(lease, mask)
        return self._rpc_payload(
            "shidou/rpc/motion/switch_mode",
            {"group_mask": mask, "target_mode": _mapping.control_mode_value(mode)},
            lease=token,
            timeout_s=timeout_s,
        )

    def stop_group(
        self,
        lease: Any,
        group: str = "",
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        if group:
            group_name, mask = self._resolve_group(group, None)
            token = self._lease_for_group(lease, mask)
        else:
            group_name = ""
            token = self._lease_for_group(lease, 0)
        return self._rpc_payload(
            "shidou/rpc/control/stop",
            {"planning_group": group_name},
            lease=token,
            timeout_s=timeout_s,
        )

    def enter_damping(
        self,
        lease: Any,
        group: str,
        kd: float = 2.5,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        return self._rpc_payload(
            "shidou/rpc/control/damping_enter",
            {
                "planning_group": group_name,
                "enable": True,
                "kd": float(kd),
                "group_mask": mask,
            },
            lease=token,
            timeout_s=timeout_s,
        )

    def exit_damping(
        self,
        lease: Any,
        group: str,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        return self._rpc_payload(
            "shidou/rpc/control/damping_exit",
            {
                "planning_group": group_name,
                "enable": False,
                "group_mask": mask,
            },
            lease=token,
            timeout_s=timeout_s,
        )

    def activate_policy(
        self,
        lease: Any,
        group: str,
        app_id: str,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        return self._rpc_payload(
            "shidou/rpc/control/policy_activate",
            {
                "planning_group": group_name,
                "app_id": str(app_id),
                "enable": True,
                "group_mask": mask,
            },
            lease=token,
            timeout_s=timeout_s,
        )

    def deactivate_policy(
        self,
        lease: Any,
        group: str,
        app_id: str,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        return self._rpc_payload(
            "shidou/rpc/control/policy_activate",
            {
                "planning_group": group_name,
                "app_id": str(app_id),
                "enable": False,
                "group_mask": mask,
            },
            lease=token,
            timeout_s=timeout_s,
        )

    def enter_maintenance(
        self,
        submode: str | int,
        reason: str = "",
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        if isinstance(submode, int) and not isinstance(submode, bool):
            sub_val: str | int = int(submode)
        else:
            sub_val = str(submode).strip().upper()
        return self._rpc_payload(
            "shidou/rpc/motion/enter_maintenance",
            {"submode": sub_val, "reason": str(reason)},
            timeout_s=timeout_s,
        )

    def exit_maintenance(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/motion/exit_maintenance", {}, timeout_s=timeout_s)

    def get_capabilities(self, *, timeout_s: float = 5.0) -> Any:
        payload = self._rpc_payload("shidou/rpc/motion/capabilities", {}, timeout_s=timeout_s)
        return _mapping.capabilities_from_payload(payload)

    def send_actuators(
        self,
        lease: Any,
        group: str,
        items: Any,
        *,
        sequence: int | None = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        wire_items = [_mapping.actuator_target_to_wire(item) for item in items]
        if not wire_items:
            raise ValueError("items must not be empty")
        seq = int(sequence) if sequence and int(sequence) > 0 else self._next_sequence(f"act:{group_name}")
        payload: dict[str, Any] = {
            "sequence": seq,
            "sender_mono_ns": time.monotonic_ns(),
            "group_mask": mask,
            "items": wire_items,
        }
        return self._publish(
            f"shidou/motion/command/{group_name}", payload, lease=token, timeout_s=timeout_s
        )

    def _lease_for_group(self, lease: Any, required_mask: int) -> dict[str, Any]:
        if isinstance(lease, LeaseGuard):
            if lease.released:
                raise _errors.SdkError("lease has been released")
            token = lease.token_dict()
            mask = lease.group_mask
        elif isinstance(lease, dict):
            token = dict(lease)
            try:
                mask = int(token.get("group_mask", 0))
            except (TypeError, ValueError):
                mask = 0
        else:
            raise TypeError("lease must be a LeaseGuard or a lease token dict")
        if required_mask and (mask & required_mask) != required_mask:
            raise _errors.SdkError(
                f"lease group_mask {mask} does not cover required group mask {required_mask}"
            )
        return token

    # ------------------------------------------------------------------ control streams
    def _next_sequence(self, key: str) -> int:
        with self._seq_lock:
            value = self._sequences.get(key, 0) + 1
            self._sequences[key] = value
            return value

    @staticmethod
    def _resolve_group(group: str | None, target: Any, field: str = "planning_group") -> tuple[str, int]:
        name = group
        if not name and target is not None:
            name = _field(target, field, "")
        if not name:
            raise ValueError("an actuator group name is required")
        name = str(name).strip().lower()
        return name, _mapping.group_mask_from_name(name)

    def set_joint_target(
        self,
        lease: Any,
        target: Any,
        group: str | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, target, "planning_group")
        token = self._lease_for_group(lease, mask)
        sequence = int(_field(target, "sequence", 0) or 0)
        if sequence <= 0:
            sequence = self._next_sequence(f"joint:{group_name}")
        payload = _mapping.joint_angle_target_to_wire(
            target, sequence=sequence, sender_mono_ns=time.monotonic_ns()
        )
        if not payload.get("planning_group"):
            payload["planning_group"] = group_name
        return self._publish(
            f"shidou/control/joint/target/{group_name}", payload, lease=token, timeout_s=timeout_s
        )

    def publish_joint_target(
        self,
        lease: Any,
        target: Any,
        group: str | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Compatibility alias for :meth:`set_joint_target`."""
        return self.set_joint_target(lease, target, group=group, timeout_s=timeout_s)

    def calibrate_start(
        self,
        joint_mask: int,
        *,
        zero_torque_assist: bool = False,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Starts a software zero-offset calibration session for the selected joint bitmask."""
        mask = int(joint_mask)
        if mask <= 0:
            raise ValueError("joint_mask must be a positive integer")
        return self._rpc_payload(
            "shidou/rpc/motion/calibrate_start",
            {"joint_mask": mask, "zero_torque_assist": bool(zero_torque_assist)},
            timeout_s=timeout_s,
        )

    def calibrate_step(
        self,
        joint_name: str,
        reference_joint_q: float = 0.0,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Samples the current motor reading for one joint against reference_joint_q."""
        return self._rpc_payload(
            "shidou/rpc/motion/calibrate_step",
            {"joint_name": str(joint_name), "reference_joint_q": float(reference_joint_q)},
            timeout_s=timeout_s,
        )

    def calibrate_commit(
        self,
        operator_note: str = "",
        *,
        timeout_s: float = 10.0,
    ) -> dict[str, Any]:
        """Atomically signs, persists, and hot-reloads staged calibration offsets."""
        return self._rpc_payload(
            "shidou/rpc/motion/calibrate_commit",
            {"operator_note": str(operator_note)},
            timeout_s=timeout_s,
        )

    def calibrate_rollback(
        self,
        reason: str = "",
        *,
        timeout_s: float = 10.0,
    ) -> dict[str, Any]:
        """Rolls back calibration to the backup file or DEFAULT_ZERO."""
        return self._rpc_payload(
            "shidou/rpc/motion/calibrate_rollback",
            {"reason": str(reason)},
            timeout_s=timeout_s,
        )

    def set_soft_limit(
        self,
        joint_name: str,
        *,
        lower: float | None = None,
        upper: float | None = None,
        hard_lower: float | None = None,
        hard_upper: float | None = None,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Updates and persists software and optional hardware joint limits for one joint."""
        import math

        name = str(joint_name).strip()
        if not name:
            raise ValueError("joint_name is required")
        if lower is None and upper is None and hard_lower is None and hard_upper is None:
            raise ValueError("at least one of lower, upper, hard_lower, or hard_upper is required")
        params: dict[str, Any] = {"joint_name": name}
        for key, raw in (
            ("lower", lower),
            ("upper", upper),
            ("hard_lower", hard_lower),
            ("hard_upper", hard_upper),
        ):
            if raw is not None:
                val = float(raw)
                if not math.isfinite(val):
                    raise ValueError(f"{key} must be finite")
                params[key] = val
        if "lower" in params and "upper" in params and not (params["lower"] < params["upper"]):
            raise ValueError("lower must be less than upper")
        if (
            "hard_lower" in params
            and "hard_upper" in params
            and not (params["hard_lower"] < params["hard_upper"])
        ):
            raise ValueError("hard_lower must be less than hard_upper")
        return self._rpc_payload(
            "shidou/rpc/motion/set_soft_limit",
            params,
            timeout_s=timeout_s,
        )

    def set_joint_angles(
        self,
        lease: Any,
        target: Any,
        group: str | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, target, "planning_group")
        token = self._lease_for_group(lease, mask)
        sequence = int(_field(target, "sequence", 0) or 0)
        if sequence <= 0:
            sequence = self._next_sequence(f"joint_rpc:{group_name}")
        params = _mapping.joint_angle_target_to_wire(
            target, sequence=sequence, sender_mono_ns=time.monotonic_ns()
        )
        if not params.get("planning_group"):
            params["planning_group"] = group_name
        params["group_mask"] = mask
        return self._rpc_payload(
            "shidou/rpc/control/set_joint_angles", params, lease=token, timeout_s=timeout_s
        )

    def set_cartesian_target(
        self,
        lease: Any,
        target: Any,
        group: str | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, target, "planning_group")
        token = self._lease_for_group(lease, mask)
        sequence = int(_field(target, "sequence", 0) or 0)
        if sequence <= 0:
            sequence = self._next_sequence(f"cartesian:{group_name}")
        payload = _mapping.cartesian_target_to_wire(
            target, sequence=sequence, sender_mono_ns=time.monotonic_ns()
        )
        if not payload.get("planning_group"):
            payload["planning_group"] = group_name
        return self._publish(
            f"shidou/control/cartesian/target/{group_name}", payload, lease=token, timeout_s=timeout_s
        )

    def publish_cartesian_target(
        self,
        lease: Any,
        target: Any,
        group: str | None = None,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        """Compatibility alias for :meth:`set_cartesian_target`."""
        return self.set_cartesian_target(lease, target, group=group, timeout_s=timeout_s)

    def enter_teach(
        self,
        lease: Any,
        group: str,
        damping_scale: float = 1.0,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        params = {
            "planning_group": group_name,
            "enable": True,
            "damping_scale": float(damping_scale),
            "group_mask": mask,
        }
        return self._rpc_payload("shidou/rpc/control/teach_enter", params, lease=token, timeout_s=timeout_s)

    def exit_teach(
        self,
        lease: Any,
        group: str,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        params = {
            "planning_group": group_name,
            "enable": False,
            "damping_scale": 1.0,
            "group_mask": mask,
        }
        return self._rpc_payload("shidou/rpc/control/teach_exit", params, lease=token, timeout_s=timeout_s)

    def enter_cartesian_servo(
        self,
        lease: Any,
        group: str,
        *,
        ee_frame: str = "",
        max_linear_vel: float = 0.0,
        max_angular_vel: float = 0.0,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        params = {
            "planning_group": group_name,
            "ee_frame": str(ee_frame),
            "enable": True,
            "max_linear_vel": float(max_linear_vel),
            "max_angular_vel": float(max_angular_vel),
            "group_mask": mask,
        }
        return self._rpc_payload(
            "shidou/rpc/control/cartesian_servo_enter", params, lease=token, timeout_s=timeout_s
        )

    def exit_cartesian_servo(
        self,
        lease: Any,
        group: str,
        *,
        ee_frame: str = "",
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        params = {
            "planning_group": group_name,
            "ee_frame": str(ee_frame),
            "enable": False,
            "group_mask": mask,
        }
        return self._rpc_payload(
            "shidou/rpc/control/cartesian_servo_exit", params, lease=token, timeout_s=timeout_s
        )

    def get_action_status(self, action_id: str, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload(
            "shidou/rpc/action/status",
            {"action_id": str(action_id)},
            timeout_s=timeout_s,
        )

    def cancel_action(self, action_id: str, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload(
            "shidou/rpc/action/cancel",
            {"action_id": str(action_id)},
            timeout_s=timeout_s,
        )

    def list_active_actions(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/action/list_active", {}, timeout_s=timeout_s)

    def move_preset(
        self,
        lease: Any,
        group: str,
        preset: str,
        vel_scale: float = 0.5,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        group_name, mask = self._resolve_group(group, None)
        token = self._lease_for_group(lease, mask)
        params = {
            "planning_group": group_name,
            "preset_name": str(preset),
            "velocity_scale": float(vel_scale),
            "group_mask": mask,
        }
        return self._rpc_payload("shidou/rpc/control/move_preset", params, lease=token, timeout_s=timeout_s)

    def set_gripper(self, lease: Any, request: Any, *, timeout_s: float = 5.0) -> dict[str, Any]:
        token = self._lease_for_group(lease, GROUP_GRIPPERS)
        params = _mapping.set_gripper_to_wire(request)
        params["group_mask"] = GROUP_GRIPPERS
        return self._rpc_payload("shidou/rpc/control/set_gripper", params, lease=token, timeout_s=timeout_s)

    def set_lift(
        self,
        lease: Any,
        height_m: float,
        max_vel_mps: float = 0.05,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        token = self._lease_for_group(lease, GROUP_LIFT)
        params = {
            "height_m": float(height_m),
            "max_vel_mps": float(max_vel_mps),
            "group_mask": GROUP_LIFT,
        }
        return self._rpc_payload("shidou/rpc/control/set_lift", params, lease=token, timeout_s=timeout_s)

    def set_chassis_velocity(
        self,
        lease: Any,
        vx: float,
        wz: float,
        hold_ms: int = 0,
        *,
        timeout_s: float = 5.0,
    ) -> dict[str, Any]:
        token = self._lease_for_group(lease, GROUP_CHASSIS)
        payload = {
            "sequence": self._next_sequence("chassis"),
            "sender_mono_ns": time.monotonic_ns(),
            "linear_x_mps": float(vx),
            "angular_z_rps": float(wz),
            "hold_ms": int(hold_ms),
        }
        return self._publish("shidou/control/chassis/vel", payload, lease=token, timeout_s=timeout_s)

    @staticmethod
    def _drop_unset_scales(params: dict[str, Any], *, waypoints: bool = False) -> None:
        for key in ("velocity_scale", "accel_scale", "jerk_scale"):
            if key in params and params[key] == 0.0:
                params.pop(key, None)
        if waypoints and isinstance(params.get("waypoints"), list):
            for waypoint in params["waypoints"]:
                if isinstance(waypoint, dict) and waypoint.get("velocity_scale") == 0.0:
                    waypoint.pop("velocity_scale", None)

    def cartesian_move_single(self, lease: Any, request: Any, *, timeout_s: float = 5.0) -> dict[str, Any]:
        group_name, mask = self._resolve_group(None, request, "planning_group")
        token = self._lease_for_group(lease, mask)
        params = _mapping.cartesian_move_single_to_wire(request)
        if not params.get("planning_group"):
            params["planning_group"] = group_name
        params["group_mask"] = mask
        self._drop_unset_scales(params)
        return self._rpc_payload(
            "shidou/rpc/control/cartesian_move_single", params, lease=token, timeout_s=timeout_s
        )

    def cartesian_move_multi(self, lease: Any, request: Any, *, timeout_s: float = 5.0) -> dict[str, Any]:
        group_name, mask = self._resolve_group(None, request, "planning_group")
        token = self._lease_for_group(lease, mask)
        params = _mapping.cartesian_move_multi_to_wire(request)
        if not params.get("planning_group"):
            params["planning_group"] = group_name
        params["group_mask"] = mask
        self._drop_unset_scales(params, waypoints=True)
        return self._rpc_payload(
            "shidou/rpc/control/cartesian_move_multi", params, lease=token, timeout_s=timeout_s
        )

    def estop(self, reason: str = "sdk_estop", *, timeout_s: float = 5.0) -> dict[str, Any]:
        payload = {"reason": str(reason), "source": self.options.client_name}
        return self._publish("shidou/safety/estop", payload, timeout_s=timeout_s)

    def _stop_groups_for_lease(self, token: dict[str, Any], group_mask: int) -> None:
        for group_name in _mapping.group_names_from_mask(group_mask):
            self._rpc_payload(
                "shidou/rpc/control/stop",
                {"planning_group": group_name},
                lease=token,
                timeout_s=1.0,
            )

    # ------------------------------------------------------------------ queries
    def get_snapshot(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        payload = self._rpc_payload("shidou/rpc/telemetry/get_snapshot", {}, timeout_s=timeout_s)
        state = payload.get("state")
        if not isinstance(state, dict):
            return payload
        snapshot = dict(state)
        for key in (
            "caller_auth",
            "ok",
            "health",
            "summary_zh",
            "mono_ns",
            "wall_ns",
            "ts_mono_ns",
            "routed_via",
        ):
            if key not in snapshot and key in payload:
                snapshot[key] = payload[key]
        motion = snapshot.get("motion") if isinstance(snapshot.get("motion"), dict) else {}
        groups = motion.get("groups") if isinstance(motion.get("groups"), list) else []
        if "motion_enabled" not in snapshot:
            snapshot["motion_enabled"] = any(
                isinstance(group, dict)
                and str(group.get("state", "")).strip().upper().removeprefix("GROUP_STATE_")
                in ("ENABLING", "HOLD", "RUNNING", "STOPPING")
                for group in groups
            )
        if "estop_latched" not in snapshot:
            health = (
                str(snapshot.get("system_health", payload.get("health", "")))
                .strip()
                .upper()
                .removeprefix("SYSTEM_HEALTH_")
            )
            mode = (
                str(motion.get("system_mode", ""))
                .strip()
                .upper()
                .removeprefix("SYSTEM_MODE_")
            )
            power = snapshot.get("power") if isinstance(snapshot.get("power"), dict) else {}
            snapshot["estop_latched"] = (
                health == "ESTOP"
                or mode == "ESTOP"
                or bool(power.get("estop_hw_asserted", False))
            )
        return snapshot

    def get_global_state(self, *, timeout_s: float = 5.0) -> Any:
        payload = self.get_snapshot(timeout_s=timeout_s)
        return _mapping.global_state_from_payload(payload, hello=self._hello_obj)

    def get_fault_history(self, limit: int = 0, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload(
            "shidou/rpc/telemetry/get_fault_history", {"limit": int(limit)}, timeout_s=timeout_s
        )

    def get_diagnostics(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/telemetry/get_diagnostics", {}, timeout_s=timeout_s)

    def list_sensors(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/sensor/list_sensors", {}, timeout_s=timeout_s)

    def list_controllers(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/control/list_controllers", {}, timeout_s=timeout_s)

    def get_identity(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/identity/get", {}, timeout_s=timeout_s)

    def get_ownership(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/lease/get_ownership", {}, timeout_s=timeout_s)

    def get_gateway_status(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload("shidou/rpc/gateway/status", {}, timeout_s=timeout_s)

    def get_forwarded_commands(self, limit: int = 16, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._rpc_payload(
            "shidou/rpc/gateway/forwarded_commands", {"limit": int(limit)}, timeout_s=timeout_s
        )

    # ------------------------------------------------------------------ assets
    def fetch_model_assets_cached(
        self,
        https_port: int | None = None,
        *,
        timeout_s: float = 20.0,
    ) -> _assets.AssetSyncResult:
        if not self.options.cache_dir:
            raise _errors.AssetError("cache_dir is required to cache model assets")
        port = self.options.https_port if https_port is None else int(https_port)
        return _assets.sync_model_assets(
            host=self.options.host,
            https_port=port,
            tls=self._tls,
            cache_dir=self.options.cache_dir,
            timeout_s=timeout_s,
            expected_sn=self.sn,
        )


class _HelloView:
    """Attribute view over the hello_ack JSON for tolerant payload mappers."""

    def __init__(self, data: dict[str, Any]) -> None:
        self._data = data

    def __getattr__(self, name: str) -> Any:
        return self._data.get(name)
