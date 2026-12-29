"""High-level object-oriented ``Robot`` facade for Python."""

from __future__ import annotations

import atexit
import math
import threading
import time
import weakref
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Callable, Sequence

from . import assets as _assets, errors as _errors, mapping as _mapping
from .client import ConnectOptions, RobotClient
from .lease import LeaseGuard
from .targets import (
    Capabilities,
    CspTarget,
    DampingTarget,
    GroupCapability,
    JointCapability,
    MitTarget,
    MotionLimits,
    PpTarget,
    TorqueTarget,
    VelTarget,
    ZeroTorqueTarget,
)
from .transport import Subscription

_GROUP_STATE_NAMES = {
    0: "UNSPECIFIED",
    1: "DISABLED",
    2: "ENABLING",
    3: "HOLD",
    4: "RUNNING",
    5: "STOPPING",
    6: "GROUP_FAULT",
}

_CONTROL_MODE_NAMES = {
    0: "UNSPECIFIED",
    1: "MIT",
    2: "CSP",
    3: "PP",
    4: "VEL",
    5: "ZERO_TORQUE",
    6: "DAMPING",
}


@dataclass(frozen=True)
class GroupStatus:
    """Concise live status summary for a single actuator group."""

    group: str
    state: str = "UNSPECIFIED"
    active_mode: str = "UNSPECIFIED"
    fault_code: int = 0
    fault_short: str = ""
    enabled: bool = False
    faulted: bool = False


def _enum_name(value: Any, table: dict[int, str], prefix: str) -> str:
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith(prefix):
            key = key[len(prefix) :]
        return key or "UNSPECIFIED"
    raw = int(getattr(value, "value", value))
    return table.get(raw, "UNSPECIFIED")

_ROBOT_CONNECT_FIELDS = frozenset(
    {
        "lease_ttl_ms",
        "default_mode",
        "delegated",
        "stop_before_release",
        "renew_interval_s",
        "raise_on_error",
    }
)


@dataclass(frozen=True)
class Pose:
    """3D pose with position (meters) and unit quaternion orientation."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def to_wire(self) -> dict[str, dict[str, float]]:
        return {
            "position": {"x": float(self.x), "y": float(self.y), "z": float(self.z)},
            "orientation": {
                "x": float(self.qx),
                "y": float(self.qy),
                "z": float(self.qz),
                "w": float(self.qw),
            },
        }


@dataclass(frozen=True)
class CommandResult:
    """Typed return value for high-level robot commands."""

    ok: bool
    code: int = 0
    message: str = ""
    action_id: str = ""
    data: dict[str, Any] = field(default_factory=dict)

    def __bool__(self) -> bool:
        return self.ok

    @classmethod
    def from_payload(cls, payload: dict[str, Any] | None) -> "CommandResult":
        data = dict(payload) if isinstance(payload, dict) else {}
        action_id = str(data.get("action_id", "") or "")
        message = str(data.get("message", "") or "")
        return cls(ok=True, code=0, message=message, action_id=action_id, data=data)

    @classmethod
    def from_error(cls, exc: _errors.SdkError) -> "CommandResult":
        code = exc.code if isinstance(exc, _errors.StatusError) else -1
        payload = exc.payload if isinstance(exc, _errors.StatusError) and isinstance(exc.payload, dict) else {}
        return cls(ok=False, code=int(code), message=str(exc), action_id="", data=dict(payload))


def _broadcast_override(
    value: float | Sequence[float] | None, count: int, name: str
) -> list[float] | None:
    if value is None:
        return None
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return [float(value)] * count
    seq = [float(v) for v in value]
    if len(seq) != count:
        raise ValueError(f"{name} length ({len(seq)}) must match positions length ({count})")
    return seq


def _joint_target_payload(
    group: str,
    positions: Sequence[float],
    *,
    joint_names: Sequence[str] | None = None,
    max_vel: float | Sequence[float] | None = None,
    max_accel: float | Sequence[float] | None = None,
    duration_s: float = 0.0,
    velocities: float | Sequence[float] | None = None,
    effort_ff: float | Sequence[float] | None = None,
    kp: float | Sequence[float] | None = None,
    kd: float | Sequence[float] | None = None,
    max_torque: float | Sequence[float] | None = None,
    gravity_comp: bool | None = None,
) -> dict[str, Any]:
    count = len(positions)
    if joint_names is None:
        canonical = _mapping.joint_names_for_group(group)
        names = canonical if len(canonical) == count else []
    else:
        names = [str(name) for name in joint_names]
    out: dict[str, Any] = {
        "planning_group": group,
        "joint_names": names,
        "positions": [float(v) for v in positions],
        "max_vel": _broadcast_override(max_vel, count, "max_vel") or [],
        "max_accel": _broadcast_override(max_accel, count, "max_accel") or [],
        "duration_sec": float(duration_s),
    }
    for key, val in (
        ("velocities", velocities),
        ("effort_ff", effort_ff),
        ("kp", kp),
        ("kd", kd),
        ("max_torque", max_torque),
    ):
        arr = _broadcast_override(val, count, key)
        if arr is not None:
            out[key] = arr
    if gravity_comp is not None:
        out["gravity_comp"] = bool(gravity_comp)
    return out


def _pose_to_wire(pose: Pose | dict[str, Any]) -> dict[str, Any]:
    if isinstance(pose, Pose):
        return pose.to_wire()
    if isinstance(pose, dict):
        return pose
    raise TypeError("pose must be a Pose or dict")


class _GroupController:
    """Shared subsystem lifecycle backed by an auto-managed group lease."""

    def __init__(self, robot: "Robot", group: str) -> None:
        self._robot = robot
        self.group = group

    def enable(self, mode: Any = None, *, timeout_s: float = 5.0) -> CommandResult:
        """Acquires (or reuses) this group's lease and enables its actuators."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group, mode=mode)
            return self._robot.client.enable_motion(lease, mode=mode, timeout_s=timeout_s)

        return self._robot._run(_call)

    def disable(self, immediate: bool = False, *, timeout_s: float = 5.0) -> CommandResult:
        """Disables actuators belonging to this group."""
        return self._robot._run(
            lambda: self._robot.client.disable_motion(
                group=self.group, immediate=immediate, timeout_s=timeout_s
            )
        )

    def stop(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Soft-stops active motion for this group while keeping actuators energized in HOLD."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.stop_group(lease, self.group, timeout_s=timeout_s)

        return self._robot._run(_call)

    def switch_mode(self, mode: Any, *, timeout_s: float = 5.0) -> CommandResult:
        """Switches control mode online when supported by the group's hardware."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.switch_mode(lease, self.group, mode, timeout_s=timeout_s)

        return self._robot._run(_call)

    def status(self, *, timeout_s: float = 5.0) -> GroupStatus:
        """Returns the current concise status of this actuator group."""
        global_state = self._robot.state(timeout_s=timeout_s)
        motion = getattr(global_state, "motion", None)
        groups = getattr(motion, "groups", None) or []
        for entry in groups:
            if str(getattr(entry, "group_name", "")).strip().lower() == self.group:
                st = _enum_name(getattr(entry, "state", 0), _GROUP_STATE_NAMES, "GROUP_STATE_")
                md = _enum_name(getattr(entry, "active_mode", 0), _CONTROL_MODE_NAMES, "CONTROL_MODE_")
                fcode = int(getattr(entry, "active_fault_code", 0) or 0)
                fshort = str(getattr(entry, "active_fault_short", "") or "")
                return GroupStatus(
                    group=self.group,
                    state=st,
                    active_mode=md,
                    fault_code=fcode,
                    fault_short=fshort,
                    enabled=st in ("ENABLING", "HOLD", "RUNNING", "STOPPING"),
                    faulted=(st == "GROUP_FAULT") or (fcode != 0),
                )
        return GroupStatus(group=self.group)

    def capabilities(self, *, timeout_s: float = 5.0) -> GroupCapability | None:
        """Returns self-reported capabilities and default mode for this group."""
        return self._robot.capabilities(timeout_s=timeout_s).group(self.group)

    def clear_fault(self, reason: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """Clears latched faults for this actuator group."""
        return self._robot._run(
            lambda: self._robot.client.clear_group_fault(
                self.group, reason=reason, timeout_s=timeout_s
            )
        )

    def release_control(self) -> None:
        """Releases the managed control lease for this group."""
        self._robot.release_control(self.group)


class ArmController(_GroupController):
    """High-level controller for a single arm group (``left_arm`` or ``right_arm``)."""

    def __init__(self, robot: "Robot", group: str) -> None:
        super().__init__(robot, group)
        self._imp_kp: float | Sequence[float] | None = None
        self._imp_kd: float | Sequence[float] | None = None
        self._imp_gravity_comp: bool | None = None

    def set_impedance(
        self,
        *,
        kp: float | Sequence[float] | None = None,
        kd: float | Sequence[float] | None = None,
        gravity_comp: bool | None = None,
    ) -> None:
        """Sets session-level MIT impedance defaults merged into subsequent joint commands."""
        self._imp_kp = kp
        self._imp_kd = kd
        self._imp_gravity_comp = gravity_comp

    def clear_impedance(self) -> None:
        """Clears session-level MIT impedance defaults back to model profile defaults."""
        self._imp_kp = None
        self._imp_kd = None
        self._imp_gravity_comp = None

    def _merge_impedance(
        self,
        kp: float | Sequence[float] | None,
        kd: float | Sequence[float] | None,
        gravity_comp: bool | None,
    ) -> tuple[float | Sequence[float] | None, float | Sequence[float] | None, bool | None]:
        return (
            self._imp_kp if kp is None else kp,
            self._imp_kd if kd is None else kd,
            self._imp_gravity_comp if gravity_comp is None else gravity_comp,
        )

    def move_joints(
        self,
        positions: Sequence[float],
        *,
        joint_names: Sequence[str] | None = None,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        velocities: float | Sequence[float] | None = None,
        effort_ff: float | Sequence[float] | None = None,
        kp: float | Sequence[float] | None = None,
        kd: float | Sequence[float] | None = None,
        max_torque: float | Sequence[float] | None = None,
        gravity_comp: bool | None = None,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Commands a joint-space move via ``set_joint_angles`` RPC."""
        eff_kp, eff_kd, eff_grav = self._merge_impedance(kp, kd, gravity_comp)
        target = _joint_target_payload(
            self.group,
            positions,
            joint_names=joint_names,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
            velocities=velocities,
            effort_ff=effort_ff,
            kp=eff_kp,
            kd=eff_kd,
            max_torque=max_torque,
            gravity_comp=eff_grav,
        )

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_joint_angles(
                lease, target, group=self.group, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def set_joint_target(
        self,
        positions: Sequence[float],
        *,
        joint_names: Sequence[str] | None = None,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        velocities: float | Sequence[float] | None = None,
        effort_ff: float | Sequence[float] | None = None,
        kp: float | Sequence[float] | None = None,
        kd: float | Sequence[float] | None = None,
        max_torque: float | Sequence[float] | None = None,
        gravity_comp: bool | None = None,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Sends a real-time streaming joint target setpoint."""
        eff_kp, eff_kd, eff_grav = self._merge_impedance(kp, kd, gravity_comp)
        target = _joint_target_payload(
            self.group,
            positions,
            joint_names=joint_names,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
            velocities=velocities,
            effort_ff=effort_ff,
            kp=eff_kp,
            kd=eff_kd,
            max_torque=max_torque,
            gravity_comp=eff_grav,
        )

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_joint_target(
                lease, target, group=self.group, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def stream_joints(
        self,
        positions: Sequence[float],
        *,
        joint_names: Sequence[str] | None = None,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        velocities: float | Sequence[float] | None = None,
        effort_ff: float | Sequence[float] | None = None,
        kp: float | Sequence[float] | None = None,
        kd: float | Sequence[float] | None = None,
        max_torque: float | Sequence[float] | None = None,
        gravity_comp: bool | None = None,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Alias for :meth:`set_joint_target` with progressive override parameters."""
        return self.set_joint_target(
            positions,
            joint_names=joint_names,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
            velocities=velocities,
            effort_ff=effort_ff,
            kp=kp,
            kd=kd,
            max_torque=max_torque,
            gravity_comp=gravity_comp,
            timeout_s=timeout_s,
        )

    def move_preset(
        self,
        preset: str,
        speed: float = 0.5,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Moves the arm to a named preset (e.g. ``home``, ``ready``, ``dock``, ``park``)."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.move_preset(
                lease, self.group, preset, vel_scale=speed, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def move_pose(
        self,
        x: float | Pose,
        y: float | None = None,
        z: float | None = None,
        qx: float = 0.0,
        qy: float = 0.0,
        qz: float = 0.0,
        qw: float = 1.0,
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        motion_type: str = "move_l",
        speed: float = 0.5,
        accel: float = 0.5,
        check_env_collision: bool = True,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Moves the end effector to a Cartesian pose."""
        if isinstance(x, Pose):
            target_pose = x.to_wire()
        else:
            if y is None or z is None:
                raise TypeError("move_pose requires (x, y, z, ...) or a Pose instance")
            target_pose = Pose(x=x, y=y, z=z, qx=qx, qy=qy, qz=qz, qw=qw).to_wire()
        request = {
            "planning_group": self.group,
            "base_frame": str(base_frame),
            "ee_frame": str(ee_frame),
            "target_pose": target_pose,
            "motion_type": str(motion_type),
            "velocity_scale": float(speed),
            "accel_scale": float(accel),
            "check_env_collision": bool(check_env_collision),
        }

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.cartesian_move_single(lease, request, timeout_s=timeout_s)

        return self._robot._run(_call)

    def move_waypoints(
        self,
        waypoints: Sequence[Pose | dict[str, Any]],
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        accel: float = 0.5,
        jerk: float = 0.5,
        check_env_collision: bool = True,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Executes a blended multi-waypoint Cartesian trajectory."""
        items: list[dict[str, Any]] = []
        for waypoint in waypoints:
            if isinstance(waypoint, Pose):
                items.append({"pose": waypoint.to_wire(), "blend_radius_m": 0.0, "velocity_scale": 0.0})
            elif isinstance(waypoint, dict):
                items.append(waypoint)
            else:
                raise TypeError("each waypoint must be a Pose or dict")
        request = {
            "planning_group": self.group,
            "base_frame": str(base_frame),
            "ee_frame": str(ee_frame),
            "waypoints": items,
            "accel_scale": float(accel),
            "jerk_scale": float(jerk),
            "check_env_collision": bool(check_env_collision),
        }

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.cartesian_move_multi(lease, request, timeout_s=timeout_s)

        return self._robot._run(_call)

    def set_cartesian_target(
        self,
        pose: Pose | dict[str, Any],
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        speed: float = 0.5,
        feedforward_vel: Any = None,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Sends a real-time streaming Cartesian pose target."""
        target = {
            "planning_group": self.group,
            "base_frame": str(base_frame),
            "ee_frame": str(ee_frame),
            "target_pose": _pose_to_wire(pose),
            "feedforward_vel": feedforward_vel,
            "velocity_scale": float(speed),
        }

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_cartesian_target(
                lease, target, group=self.group, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def enter_teach(self, damping_scale: float = 1.0, *, timeout_s: float = 5.0) -> CommandResult:
        """Enters gravity-compensated teach mode."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_teach(
                lease, self.group, damping_scale=damping_scale, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def exit_teach(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Exits teach mode."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_teach(lease, self.group, timeout_s=timeout_s)

        return self._robot._run(_call)

    def enter_servo(
        self,
        ee_frame: str = "",
        max_linear_vel: float = 0.0,
        max_angular_vel: float = 0.0,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Enters real-time Cartesian servo mode."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_cartesian_servo(
                lease,
                self.group,
                ee_frame=ee_frame,
                max_linear_vel=max_linear_vel,
                max_angular_vel=max_angular_vel,
                timeout_s=timeout_s,
            )

        return self._robot._run(_call)

    def exit_servo(self, ee_frame: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """Exits Cartesian servo mode."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_cartesian_servo(
                lease, self.group, ee_frame=ee_frame, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def enter_damping(self, kd: float = 2.5, *, timeout_s: float = 5.0) -> CommandResult:
        """Enters pure viscous damping mode without dropping motor power."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_damping(lease, self.group, kd=kd, timeout_s=timeout_s)

        return self._robot._run(_call)

    def exit_damping(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Exits viscous damping mode and holds the current pose."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_damping(lease, self.group, timeout_s=timeout_s)

        return self._robot._run(_call)

    def safe_disable(
        self,
        damping_s: float = 1.5,
        kd: float = 3.0,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Controlled soft-landing disable suited for brakeless arms (e.g. Lingzu).

        Engages viscous damping, waits ``damping_s`` seconds for kinetic energy to
        dissipate, then disables actuators. If entering damping fails, returns that
        failure without abruptly dropping power.
        """
        damp_res = self.enter_damping(kd=kd, timeout_s=timeout_s)
        if not damp_res.ok:
            return damp_res
        if damping_s > 0.0:
            time.sleep(float(damping_s))
        return self.disable(timeout_s=timeout_s)

    def activate_policy(self, app_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """Activates a deployed policy package for this arm group."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.activate_policy(
                lease, self.group, app_id, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def deactivate_policy(self, app_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """Deactivates a running policy package for this arm group."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.deactivate_policy(
                lease, self.group, app_id, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def set_mode(
        self,
        mode: str,
        *,
        damping_scale: float = 1.0,
        kd: float = 2.5,
        ee_frame: str = "",
        max_linear_vel: float = 0.0,
        max_angular_vel: float = 0.0,
        app_id: str = "",
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """High-level working mode switch (``position``, ``teach``, ``servo``, ``damping``, ``policy``)."""
        key = str(mode).strip().lower()
        if key in ("position", "normal", "hold"):
            return self.stop(timeout_s=timeout_s)
        if key == "teach":
            return self.enter_teach(damping_scale=damping_scale, timeout_s=timeout_s)
        if key == "servo":
            return self.enter_servo(
                ee_frame=ee_frame,
                max_linear_vel=max_linear_vel,
                max_angular_vel=max_angular_vel,
                timeout_s=timeout_s,
            )
        if key == "damping":
            return self.enter_damping(kd=kd, timeout_s=timeout_s)
        if key == "policy":
            return self.activate_policy(app_id, timeout_s=timeout_s)
        err = _errors.SdkError(f"unsupported arm mode: {mode!r}")
        if self._robot._raise_on_error:
            raise err
        return CommandResult.from_error(err)


class GripperController(_GroupController):
    """High-level controller for the ``grippers`` actuator group."""

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "grippers")

    def set_position(
        self,
        position: float,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        request = {
            "side": str(side),
            "position": float(position),
            "max_effort": float(max_effort),
            "max_vel": float(max_vel),
        }

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_gripper(lease, request, timeout_s=timeout_s)

        return self._robot._run(_call)

    def open(
        self,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        return self.set_position(1.0, side=side, max_effort=max_effort, max_vel=max_vel, timeout_s=timeout_s)

    def close(
        self,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        return self.set_position(0.0, side=side, max_effort=max_effort, max_vel=max_vel, timeout_s=timeout_s)

    def enter_damping(self, kd: float = 2.5, *, timeout_s: float = 5.0) -> CommandResult:
        """Enters pure viscous damping mode without dropping motor power."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_damping(lease, self.group, kd=kd, timeout_s=timeout_s)

        return self._robot._run(_call)

    def exit_damping(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Exits viscous damping mode and holds the current pose."""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_damping(lease, self.group, timeout_s=timeout_s)

        return self._robot._run(_call)

    def safe_disable(
        self,
        damping_s: float = 1.5,
        kd: float = 3.0,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Controlled soft-landing disable suited for brakeless grippers (e.g. Lingzu EL05)."""
        damp_res = self.enter_damping(kd=kd, timeout_s=timeout_s)
        if not damp_res.ok:
            return damp_res
        if damping_s > 0.0:
            time.sleep(float(damping_s))
        return self.disable(timeout_s=timeout_s)


class LiftController(_GroupController):
    """High-level controller for the ``lift`` actuator group."""

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "lift")

    def move_to(
        self,
        height_m: float,
        max_vel: float = 0.05,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_lift(lease, height_m, max_vel_mps=max_vel, timeout_s=timeout_s)

        return self._robot._run(_call)


class ChassisController(_GroupController):
    """High-level controller for the ``chassis`` actuator group."""

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "chassis")

    def set_velocity(
        self,
        vx: float,
        wz: float,
        hold_ms: int = 250,
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_chassis_velocity(lease, vx, wz, hold_ms=hold_ms, timeout_s=timeout_s)

        return self._robot._run(_call)

    def stop(self, *, timeout_s: float = 5.0) -> CommandResult:
        return self.set_velocity(0.0, 0.0, hold_ms=0, timeout_s=timeout_s)


class Robot:
    """Customer-facing Shidou robot object with automatic per-group lease management.

    Designed for direct use without requiring a ``with`` block::

        robot = Robot.connect("gateway.local")
        try:
            robot.right_arm.enable()
            res = robot.right_arm.move_joints([0.0] * 7, duration_s=1.0)
        finally:
            robot.close()

    Set ``raise_on_error=False`` to receive ``CommandResult(ok=False, ...)`` instead
    of raising ``SdkError`` / ``StatusError`` on command failures. Context-manager
    usage (``with Robot.connect(...) as robot:``) is also supported.
    """

    def __init__(
        self,
        client: RobotClient,
        *,
        lease_ttl_ms: int = 3000,
        default_mode: str = "CSP",
        delegated: bool = True,
        stop_before_release: bool = False,
        renew_interval_s: float = 0.3,
        raise_on_error: bool = True,
        owns_client: bool = False,
    ) -> None:
        self._client = client
        self._lease_ttl_ms = int(lease_ttl_ms)
        self._default_mode = str(default_mode)
        self._delegated = bool(delegated)
        self._stop_before_release = bool(stop_before_release)
        self._renew_interval_s = float(renew_interval_s)
        self._raise_on_error = bool(raise_on_error)
        self._owns_client = bool(owns_client)
        self._closed = False
        self._lease_lock = threading.Lock()
        self._leases: dict[str, LeaseGuard] = {}
        self._left_arm = ArmController(self, "left_arm")
        self._right_arm = ArmController(self, "right_arm")
        self._gripper = GripperController(self)
        self._lift = LiftController(self)
        self._chassis = ChassisController(self)

        weak_self = weakref.ref(self)

        def _cleanup_on_exit() -> None:
            inst = weak_self()
            if inst is not None:
                inst.close()

        self._atexit_cb: Callable[[], None] | None = _cleanup_on_exit
        atexit.register(_cleanup_on_exit)

    @classmethod
    def connect(
        cls,
        host_or_options: ConnectOptions | Mapping[str, Any] | str | None = None,
        port: int | None = None,
        **kwargs: Any,
    ) -> "Robot":
        facade_kwargs: dict[str, Any] = {}
        connect_kwargs: dict[str, Any] = {}
        if isinstance(host_or_options, Mapping):
            base_connect: dict[str, Any] = {}
            for key, value in host_or_options.items():
                if key in _ROBOT_CONNECT_FIELDS:
                    facade_kwargs[key] = value
                else:
                    base_connect[key] = value
            host_or_options = base_connect
        for key, value in kwargs.items():
            if key in _ROBOT_CONNECT_FIELDS:
                facade_kwargs[key] = value
            else:
                connect_kwargs[key] = value
        client = RobotClient.connect(host_or_options, port=port, **connect_kwargs)
        return cls(client, owns_client=True, **facade_kwargs)

    # ------------------------------------------------------------------ properties
    @property
    def client(self) -> RobotClient:
        return self._client

    @property
    def connected(self) -> bool:
        return not self._closed and self._client.connected

    @property
    def sn(self) -> str:
        return self._client.sn

    @property
    def role(self) -> str:
        return self._client.role

    @property
    def session_id(self) -> str:
        return self._client.session_id

    @property
    def protocol_major(self) -> int:
        return self._client.protocol_major

    @property
    def schema_hash(self) -> str:
        return self._client.schema_hash

    @property
    def spec_semver(self) -> str:
        return self._client.spec_semver

    @property
    def left_arm(self) -> ArmController:
        return self._left_arm

    @property
    def right_arm(self) -> ArmController:
        return self._right_arm

    @property
    def gripper(self) -> GripperController:
        return self._gripper

    @property
    def lift(self) -> LiftController:
        return self._lift

    @property
    def chassis(self) -> ChassisController:
        return self._chassis

    def arm(self, group: str) -> ArmController:
        name = str(group).strip().lower()
        _mapping.group_mask_from_name(name)
        if name == "left_arm":
            return self._left_arm
        if name == "right_arm":
            return self._right_arm
        return ArmController(self, name)

    # ------------------------------------------------------------------ internals
    def _run(self, fn: Callable[[], dict[str, Any]]) -> CommandResult:
        try:
            payload = fn()
            return CommandResult.from_payload(payload)
        except _errors.SdkError as exc:
            if self._raise_on_error:
                raise
            return CommandResult.from_error(exc)

    def _ensure_lease(self, group: str, *, mode: Any = None) -> LeaseGuard:
        name = str(group).strip().lower()
        _mapping.group_mask_from_name(name)
        with self._lease_lock:
            existing = self._leases.get(name)
            if existing is not None and existing.active and not existing.released:
                return existing
            # Acquire without silently enabling motors.
            lease = self._client.acquire_control(
                group=name,
                mode=self._default_mode if mode is None else mode,
                delegated=self._delegated,
                ttl_ms=self._lease_ttl_ms,
                stop_before_release=self._stop_before_release,
                renew_interval_s=self._renew_interval_s,
            )
            self._leases[name] = lease
            return lease

    # ------------------------------------------------------------------ top-level commands
    def estop(self, reason: str = "sdk_estop", *, timeout_s: float = 5.0) -> CommandResult:
        """Triggers an emergency stop. Requires no lease."""
        return self._run(lambda: self._client.estop(reason=reason, timeout_s=timeout_s))

    def clear_fault(self, reason: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """Clears system-wide latched motion faults."""
        return self._run(lambda: self._client.clear_fault(reason=reason, timeout_s=timeout_s))

    def disable_all(self, immediate: bool = False, *, timeout_s: float = 5.0) -> CommandResult:
        """Disables all actuator groups."""
        return self._run(lambda: self._client.disable_motion(immediate=immediate, timeout_s=timeout_s))

    def stop_all(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Soft-stops all actuator groups while keeping motors energized in HOLD."""

        def _call() -> dict[str, Any]:
            with self._lease_lock:
                lease = next(
                    (g for g in self._leases.values() if g.active and not g.released),
                    None,
                )
            if lease is None:
                lease = self._ensure_lease("left_arm")
            return self._client.stop_group(lease, "", timeout_s=timeout_s)

        return self._run(_call)

    def enter_maintenance(
        self,
        submode: str | int,
        reason: str = "",
        *,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """Enters system maintenance mode (requires all actuators disabled)."""
        return self._run(
            lambda: self._client.enter_maintenance(submode, reason=reason, timeout_s=timeout_s)
        )

    def exit_maintenance(self, *, timeout_s: float = 5.0) -> CommandResult:
        """Exits system maintenance mode back to operational readiness."""
        return self._run(lambda: self._client.exit_maintenance(timeout_s=timeout_s))

    def is_estopped(self, *, timeout_s: float = 5.0) -> bool:
        """Returns True if E-STOP is currently latched."""
        snap = self.snapshot(timeout_s=timeout_s)
        return bool(snap.get("estop_latched", False))

    def is_ready(self, *, timeout_s: float = 5.0) -> bool:
        """Returns True if the system is not E-STOPped and health is READY or ACTIVE."""
        global_state = self.state(timeout_s=timeout_s)
        health = str(getattr(global_state, "system_health", "")).upper()
        if health in ("SYSTEM_HEALTH_ESTOP", "SYSTEM_HEALTH_FAULT", "ESTOP", "FAULT"):
            return False
        raw = int(getattr(getattr(global_state, "system_health", 0), "value", 0) or 0)
        if raw in (1, 2):
            return False
        return raw in (7, 8) or health in ("ACTIVE", "READY", "SYSTEM_HEALTH_ACTIVE", "SYSTEM_HEALTH_READY")

    def action_status(self, action_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        return self._run(lambda: self._client.get_action_status(action_id, timeout_s=timeout_s))

    def cancel_action(self, action_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        return self._run(lambda: self._client.cancel_action(action_id, timeout_s=timeout_s))

    def active_actions(self, *, timeout_s: float = 5.0) -> CommandResult:
        return self._run(lambda: self._client.list_active_actions(timeout_s=timeout_s))

    # ------------------------------------------------------------------ telemetry & assets
    def state(self, *, timeout_s: float = 5.0) -> Any:
        return self._client.get_global_state(timeout_s=timeout_s)

    def capabilities(self, *, timeout_s: float = 5.0) -> Capabilities:
        """Queries device-reported mode support, bumpless sets, and actuator limits."""
        return self._client.get_capabilities(timeout_s=timeout_s)

    def calibrate_zero(
        self,
        group: str | None = None,
        joints: Sequence[str] | None = None,
        reference: float | Mapping[str, float] = 0.0,
        *,
        assist: bool = False,
        note: str = "",
        keep_maintenance: bool = False,
        timeout_s: float = 10.0,
    ) -> CommandResult:
        """Runs the software zero-offset calibration workflow for selected joints.

        Resolves joint bitmasks from ``capabilities()``, enters ``MAINTENANCE(CALIBRATING)``,
        starts a calibration session (optionally enabling ``ZERO_TORQUE`` / ``DAMPING`` assist),
        samples each selected joint, commits atomically, and exits maintenance unless
        ``keep_maintenance=True``.
        """

        def _execute() -> dict[str, Any]:
            caps = self._client.get_capabilities(timeout_s=timeout_s)
            ordered_joints: list[tuple[int, str]] = []
            next_index = 0
            group_filter = str(group).strip().lower() if group is not None else None
            joint_filter = {str(j).strip() for j in joints} if joints is not None else None
            selected: list[tuple[int, str]] = []
            for grp in caps.groups:
                grp_name = str(grp.group_name).strip().lower()
                for jc in grp.joints:
                    idx = next_index
                    next_index += 1
                    ordered_joints.append((idx, jc.joint_name))
                    if group_filter and group_filter != "all" and grp_name != group_filter:
                        continue
                    if joint_filter is not None and jc.joint_name not in joint_filter:
                        continue
                    selected.append((idx, jc.joint_name))
            if not selected:
                raise ValueError("no matching joints found for calibration")
            joint_mask = 0
            for idx, _ in selected:
                joint_mask |= 1 << idx
            self.release_control()
            entered = self._client.enter_maintenance("calibrating", timeout_s=timeout_s)
            maintenance_entered = True
            try:
                started = self._client.calibrate_start(
                    joint_mask, zero_torque_assist=assist, timeout_s=timeout_s
                )
                steps: list[dict[str, Any]] = []
                for _, joint_name in selected:
                    if isinstance(reference, Mapping):
                        ref_q = float(reference.get(joint_name, 0.0))
                    else:
                        ref_q = float(reference)
                    steps.append(
                        self._client.calibrate_step(joint_name, ref_q, timeout_s=timeout_s)
                    )
                committed = self._client.calibrate_commit(note, timeout_s=timeout_s)
                exited: dict[str, Any] | None = None
                if not keep_maintenance:
                    exited = self._client.exit_maintenance(timeout_s=timeout_s)
                    maintenance_entered = False
                return {
                    "joint_mask": joint_mask,
                    "joints": [name for _, name in selected],
                    "enter_maintenance": entered,
                    "calibrate_start": started,
                    "steps": steps,
                    "commit": committed,
                    "exit_maintenance": exited,
                }
            except BaseException:
                if maintenance_entered:
                    try:
                        self._client.exit_maintenance(timeout_s=timeout_s)
                    except BaseException:
                        pass
                raise

        return self._run(_execute)

    def calibrate_limits(
        self,
        group: str | None = None,
        joints: Sequence[str] | None = None,
        *,
        assist: bool = False,
        hard_margin: float = 0.05,
        soft_margin: float = 0.05,
        prompt: Callable[[str], str] | None = None,
        confirm: Callable[[str], bool] | None = None,
        keep_maintenance: bool = False,
        timeout_s: float = 10.0,
    ) -> CommandResult:
        """Measures real asymmetric mechanical end-stops and persists hard/soft limits.

        Operates strictly in the already-calibrated joint coordinate frame (never modifies
        ``zero_offset`` and never calls ``calibrate_step`` or ``calibrate_commit``). For
        each selected non-continuous joint, records physical ``[q_lo, q_hi]`` and applies:

        - ``hard_limit = [q_lo - hard_margin, q_hi + hard_margin]``
        - ``soft_limit = [q_lo + soft_margin, q_hi - soft_margin]``
        """

        def _default_prompt(message: str) -> str:
            return input(message)

        def _default_confirm(message: str) -> bool:
            raw = input(message).strip().lower()
            return raw in ("", "y", "yes", "ok")

        def _parse_action(raw: str | None) -> str:
            if raw is None:
                return "abort"
            ans = str(raw).strip().lower()
            if ans in ("", "ok", "y", "yes"):
                return "sample"
            if ans in ("r", "redo"):
                return "redo"
            if ans in ("q", "quit", "abort", "exit"):
                return "abort"
            return "redo"

        def _sample_joint_position(joint_name: str) -> float:
            snap = self._client.get_snapshot(timeout_s=timeout_s)
            motion = snap.get("motion") if isinstance(snap.get("motion"), Mapping) else None
            joint_items = (
                motion.get("joints")
                if isinstance(motion, Mapping) and isinstance(motion.get("joints"), Sequence)
                else snap.get("joints")
            )
            if not isinstance(joint_items, Sequence):
                raise RuntimeError("snapshot is missing joint feedback")
            for item in joint_items:
                if not isinstance(item, Mapping):
                    continue
                if str(item.get("joint_name", "")) != joint_name:
                    continue
                if item.get("motor_pos_valid") is False:
                    raise RuntimeError(f"motor position feedback for {joint_name!r} is not valid")
                pos = float(item.get("position"))
                if not math.isfinite(pos):
                    raise RuntimeError(f"joint position for {joint_name!r} is not finite")
                return pos
            raise RuntimeError(f"joint {joint_name!r} not found in snapshot feedback")

        def _execute() -> CommandResult:
            hm = float(hard_margin)
            sm = float(soft_margin)
            if not math.isfinite(hm) or hm < 0.0:
                raise ValueError("hard_margin must be a non-negative finite number")
            if not math.isfinite(sm) or sm < 0.0:
                raise ValueError("soft_margin must be a non-negative finite number")

            prompt_fn = prompt if prompt is not None else _default_prompt
            confirm_fn = confirm if confirm is not None else _default_confirm

            caps = self._client.get_capabilities(timeout_s=timeout_s)
            group_filter = str(group).strip().lower() if group is not None else None
            joint_filter = {str(j).strip() for j in joints} if joints is not None else None
            selected: list[tuple[int, str, Any]] = []
            next_index = 0
            for grp in caps.groups:
                grp_name = str(grp.group_name).strip().lower()
                for jc in grp.joints:
                    idx = next_index
                    next_index += 1
                    explicit = joint_filter is not None and jc.joint_name in joint_filter
                    if group_filter and group_filter != "all" and grp_name != group_filter:
                        continue
                    if joint_filter is not None and not explicit:
                        continue
                    if jc.continuous:
                        if explicit:
                            raise ValueError(
                                f"continuous joint {jc.joint_name!r} has no mechanical end-stops"
                            )
                        continue
                    selected.append((idx, grp_name, jc))

            if not selected:
                raise ValueError("no matching non-continuous joints found for limit calibration")
            joint_mask = 0
            for idx, _, _ in selected:
                joint_mask |= 1 << idx

            self.release_control()
            entered = self._client.enter_maintenance("calibrating", timeout_s=timeout_s)
            maintenance_entered = True
            try:
                started: dict[str, Any] | None = None
                if assist:
                    started = self._client.calibrate_start(
                        joint_mask, zero_torque_assist=True, timeout_s=timeout_s
                    )
                results: list[dict[str, Any]] = []
                total = len(selected)
                aborted = False

                for pos, (_, grp_name, jc) in enumerate(selected):
                    if aborted:
                        break
                    name = jc.joint_name
                    while True:
                        act = _parse_action(
                            prompt_fn(
                                f"[{pos + 1}/{total}] {name} ({grp_name}): "
                                "请将关节轻推至【下限位】机械止挡，按 Enter 采样 (r=重做, q=退出): "
                            )
                        )
                        if act == "redo":
                            continue
                        if act == "abort":
                            aborted = True
                            break
                        q_lo = _sample_joint_position(name)

                        act = _parse_action(
                            prompt_fn(
                                f"[{pos + 1}/{total}] {name} ({grp_name}): "
                                "请将关节轻推至【上限位】机械止挡，按 Enter 采样 (r=重做本关节, q=退出): "
                            )
                        )
                        if act == "redo":
                            continue
                        if act == "abort":
                            aborted = True
                            break
                        q_hi = _sample_joint_position(name)

                        span_meas = q_hi - q_lo
                        if span_meas < -0.05:
                            act_err = _parse_action(
                                prompt_fn(
                                    f"警告: {name} 实测行程为负 ({span_meas:.4f} rad)，"
                                    "可能推反或方向配置反向。按 Enter 重做本关节，q 退出: "
                                )
                            )
                            if act_err == "abort":
                                aborted = True
                                break
                            continue
                        if span_meas <= 0.05 or span_meas <= 2.0 * sm + 1e-4:
                            act_err = _parse_action(
                                prompt_fn(
                                    f"警告: {name} 实测物理行程过小 ({span_meas:.4f} rad)。"
                                    "按 Enter 重做本关节，q 退出: "
                                )
                            )
                            if act_err == "abort":
                                aborted = True
                                break
                            continue

                        hard_lo = q_lo - hm
                        hard_hi = q_hi + hm
                        soft_lo = q_lo + sm
                        soft_hi = q_hi - sm
                        results.append(
                            {
                                "joint_name": name,
                                "physical_lower": q_lo,
                                "physical_upper": q_hi,
                                "measured_span": span_meas,
                                "hard_lower": hard_lo,
                                "hard_upper": hard_hi,
                                "soft_lower": soft_lo,
                                "soft_upper": soft_hi,
                            }
                        )
                        break

                if aborted:
                    exited = self._client.exit_maintenance(timeout_s=timeout_s)
                    maintenance_entered = False
                    return CommandResult(
                        ok=False,
                        code=0,
                        message="limit calibration aborted by operator",
                        data={
                            "aborted": True,
                            "joint_mask": joint_mask,
                            "joints": [jc.joint_name for _, _, jc in selected],
                            "results": results,
                            "limit_updates": [],
                            "exit_maintenance": exited,
                        },
                    )

                if confirm is not None and not confirm_fn(
                    "确认写入上述非对称 hard_limit 与 soft_limit（不修改 zero_offset）？[Y/n]: "
                ):
                    exited = self._client.exit_maintenance(timeout_s=timeout_s)
                    maintenance_entered = False
                    return CommandResult(
                        ok=False,
                        code=0,
                        message="limit calibration aborted by operator",
                        data={
                            "aborted": True,
                            "joint_mask": joint_mask,
                            "joints": [jc.joint_name for _, _, jc in selected],
                            "results": results,
                            "limit_updates": [],
                            "exit_maintenance": exited,
                        },
                    )

                limit_updates: list[dict[str, Any]] = []
                for item in results:
                    limit_updates.append(
                        self._client.set_soft_limit(
                            item["joint_name"],
                            lower=item["soft_lower"],
                            upper=item["soft_upper"],
                            hard_lower=item["hard_lower"],
                            hard_upper=item["hard_upper"],
                            timeout_s=timeout_s,
                        )
                    )

                exited: dict[str, Any] | None = None
                if not keep_maintenance:
                    exited = self._client.exit_maintenance(timeout_s=timeout_s)
                    maintenance_entered = False

                return CommandResult.from_payload(
                    {
                        "aborted": False,
                        "joint_mask": joint_mask,
                        "joints": [jc.joint_name for _, _, jc in selected],
                        "enter_maintenance": entered,
                        "calibrate_start": started,
                        "results": results,
                        "limit_updates": limit_updates,
                        "exit_maintenance": exited,
                    }
                )
            except BaseException:
                if maintenance_entered:
                    try:
                        self._client.exit_maintenance(timeout_s=timeout_s)
                    except BaseException:
                        pass
                raise

        if self._raise_on_error:
            return _execute()
        try:
            return _execute()
        except _errors.SdkError as exc:
            return CommandResult.from_error(exc)

    def snapshot(self, *, timeout_s: float = 5.0) -> dict[str, Any]:
        return self._client.get_snapshot(timeout_s=timeout_s)

    def on_global_state(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        return self._client.on_global_state(callback=callback, queue_size=queue_size)

    def on_motion_summary(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        return self._client.on_motion_summary(callback=callback, queue_size=queue_size)

    def on_motion_feedback(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        return self._client.on_motion_feedback(callback=callback, queue_size=queue_size)

    def on_nav_pose(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        return self._client.on_nav_pose(callback=callback, queue_size=queue_size)

    def fetch_model_assets_cached(
        self,
        https_port: int | None = None,
        *,
        timeout_s: float = 20.0,
    ) -> _assets.AssetSyncResult:
        return self._client.fetch_model_assets_cached(https_port=https_port, timeout_s=timeout_s)

    # ------------------------------------------------------------------ lifecycle
    def release_control(self, group: str | None = None) -> None:
        with self._lease_lock:
            if group is None:
                leases = list(self._leases.values())
                self._leases.clear()
            else:
                name = str(group).strip().lower()
                lease = self._leases.pop(name, None)
                leases = [lease] if lease is not None else []
        for lease in leases:
            try:
                lease.release()
            except BaseException:
                pass

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        cb = self._atexit_cb
        self._atexit_cb = None
        if cb is not None:
            try:
                atexit.unregister(cb)
            except BaseException:
                pass
        self.release_control()
        if self._owns_client:
            try:
                self._client.close()
            except BaseException:
                pass

    def __enter__(self) -> "Robot":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()
