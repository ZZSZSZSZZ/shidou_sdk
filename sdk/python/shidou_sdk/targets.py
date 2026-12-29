"""Orthogonal two-axis actuator command targets and capability discovery types."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class MotionLimits:
    """Axis A: mode-independent motion constraint envelope (all fields optional)."""

    max_vel: float | None = None
    max_accel: float | None = None
    max_decel: float | None = None
    max_jerk: float | None = None
    max_torque: float | None = None

    def to_wire(self) -> dict[str, float]:
        out: dict[str, float] = {}
        if self.max_vel is not None:
            out["max_vel"] = float(self.max_vel)
        if self.max_accel is not None:
            out["max_accel"] = float(self.max_accel)
        if self.max_decel is not None:
            out["max_decel"] = float(self.max_decel)
        if self.max_jerk is not None:
            out["max_jerk"] = float(self.max_jerk)
        if self.max_torque is not None:
            out["max_torque"] = float(self.max_torque)
        return out


def _attach_limits(item: dict[str, Any], limits: MotionLimits | None) -> dict[str, Any]:
    if limits is not None:
        wire_limits = limits.to_wire()
        if wire_limits:
            item["limits"] = wire_limits
        if limits.max_accel is not None:
            item["max_accel"] = float(limits.max_accel)
    return item


@dataclass(frozen=True)
class MitTarget:
    """Axis B target for impedance / MIT control."""

    motor_id: int
    pos: float
    kp: float
    kd: float
    vel: float = 0.0
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "MIT",
                "target_pos": float(self.pos),
                "target_vel": float(self.vel),
                "target_tau": float(self.tau_ff),
                "kp": float(self.kp),
                "kd": float(self.kd),
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class CspTarget:
    """Axis B target for cyclic synchronous position control."""

    motor_id: int
    pos: float
    vel_ff: float = 0.0
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "CSP",
                "target_pos": float(self.pos),
                "target_vel": float(self.vel_ff),
                "target_tau": float(self.tau_ff),
                "kp": 0.0,
                "kd": 0.0,
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class PpTarget:
    """Axis B target for drive-interpolated profile position control."""

    motor_id: int
    pos: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "PP",
                "target_pos": float(self.pos),
                "target_vel": 0.0,
                "target_tau": 0.0,
                "kp": 0.0,
                "kd": 0.0,
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class VelTarget:
    """Axis B target for velocity control."""

    motor_id: int
    vel: float
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "VEL",
                "target_pos": 0.0,
                "target_vel": float(self.vel),
                "target_tau": float(self.tau_ff),
                "kp": 0.0,
                "kd": 0.0,
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class TorqueTarget:
    """Axis B target for pure torque control (encoded as MIT with kp=0, kd=0)."""

    motor_id: int
    tau: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "MIT",
                "target_pos": 0.0,
                "target_vel": 0.0,
                "target_tau": float(self.tau),
                "kp": 0.0,
                "kd": 0.0,
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class DampingTarget:
    """Axis B target for pure velocity damping control."""

    motor_id: int
    kd: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "DAMPING",
                "target_pos": 0.0,
                "target_vel": 0.0,
                "target_tau": 0.0,
                "kp": 0.0,
                "kd": float(self.kd),
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class ZeroTorqueTarget:
    """Axis B target for zero-torque freewheel mode."""

    motor_id: int
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        return _attach_limits(
            {
                "motor_id": int(self.motor_id),
                "mode": "ZERO_TORQUE",
                "target_pos": 0.0,
                "target_vel": 0.0,
                "target_tau": 0.0,
                "kp": 0.0,
                "kd": 0.0,
                "max_accel": 0.0,
            },
            self.limits,
        )


@dataclass(frozen=True)
class JointCapability:
    """Self-reported physical limits and default MIT gains for one actuator."""

    motor_id: int
    joint_name: str
    group_name: str
    driver: str = ""
    has_brake: bool = False
    continuous: bool = False
    soft_lower: float = 0.0
    soft_upper: float = 0.0
    max_vel: float = 0.0
    max_torque: float = 0.0
    default_accel: float = 0.0
    default_mit_kp: float = 0.0
    default_mit_kd: float = 0.0
    mit_kp_max: float = 0.0
    mit_kd_max: float = 0.0


@dataclass(frozen=True)
class GroupCapability:
    """Self-reported modes, bumpless switching set, and joints for one group."""

    group_bit: int
    group_name: str
    default_mode: str = "UNSPECIFIED"
    supported_modes: tuple[str, ...] = ()
    bumpless_modes: tuple[str, ...] = ()
    has_brake: bool = False
    joints: tuple[JointCapability, ...] = ()


@dataclass(frozen=True)
class Capabilities:
    """Device-reported model capabilities and mode matrix."""

    model_code: str = ""
    variant: str = ""
    groups: tuple[GroupCapability, ...] = field(default_factory=tuple)

    def group(self, name: str) -> GroupCapability | None:
        key = str(name).strip().lower()
        for entry in self.groups:
            if entry.group_name.strip().lower() == key:
                return entry
        return None


ActuatorTarget = (
    MitTarget
    | CspTarget
    | PpTarget
    | VelTarget
    | TorqueTarget
    | DampingTarget
    | ZeroTorqueTarget
)
