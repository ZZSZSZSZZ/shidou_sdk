"""正交双轴执行器直控目标与机型能力发现数据结构。

控制参数拆分为两条独立轴：
- 轴 A（``MotionLimits``）：与模式无关的安全限幅（速度、加速度、加加速度、力矩上限）；
- 轴 B（``MitTarget`` / ``CspTarget`` / ``PpTarget`` 等）：具体控制模式的目标指令。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class MotionLimits:
    """轴 A：与控制模式无关的运动安全限幅（所有字段均可选）。

    单位（已归一化至 URDF 关节方向）：
    - ``max_vel``：最大速度（``rad/s`` 或 ``m/s``）
    - ``max_accel`` / ``max_decel``：最大加/减速度（``rad/s²`` 或 ``m/s²``）
    - ``max_jerk``：最大加加速度（``rad/s³`` 或 ``m/s³``）
    - ``max_torque``：最大输出力矩上限（``Nm``）
    """

    max_vel: float | None = None
    max_accel: float | None = None
    max_decel: float | None = None
    max_jerk: float | None = None
    max_torque: float | None = None

    def to_wire(self) -> dict[str, float]:
        """序列化为协议线格式字典（仅包含已设置的限幅字段）。"""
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
    """轴 B：MIT 阻抗混合控制目标（``tau = kp*(pos - q) + kd*(vel - dq) + tau_ff``）。

    ``kp`` / ``kd`` 应钳位在 ``capabilities()`` 上报的 ``mit_kp_max`` / ``mit_kd_max`` 之内；
    ``pos`` 单位为 ``rad``（或归一化位置），``vel`` 为 ``rad/s``，``tau_ff`` 为前馈力矩（``Nm``）。
    """

    motor_id: int
    pos: float
    kp: float
    kd: float
    vel: float = 0.0
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``MIT`` 直控命令线格式字典。"""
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
    """轴 B：CSP 周期同步位置控制目标（驱动器内部刚性位置闭环）。

    需按周期连续刷新（推荐 ``50 Hz``，须短于 ``100 ms`` 安全看门狗窗口）。
    注意：大多数驱动器的 ``CSP`` 帧不直接承载力控前馈，如需柔顺力控请改用 ``MitTarget``。
    """

    motor_id: int
    pos: float
    vel_ff: float = 0.0
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``CSP`` 直控命令线格式字典。"""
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
    """轴 B：PP 轮廓位置控制目标（由驱动器内部规划加减速，通常单次下发终点即可）。"""

    motor_id: int
    pos: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``PP`` 直控命令线格式字典。"""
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
    """轴 B：VEL 速度控制目标（单位 ``rad/s`` 或 ``m/s``，部分机械臂机型关闭该模式）。"""

    motor_id: int
    vel: float
    tau_ff: float = 0.0
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``VEL`` 直控命令线格式字典。"""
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
    """轴 B：纯力矩控制目标（底层编码为 ``MIT`` 且 ``kp=0, kd=0``，``tau`` 单位为 ``Nm``）。"""

    motor_id: int
    tau: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为纯力矩控制（底层 ``MIT`` 且 ``kp=0, kd=0``）线格式字典。"""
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
    """轴 B：纯粘性阻尼控制目标（保持使能、按 ``kd`` 消耗动能，适用于无抱闸手臂软着陆）。"""

    motor_id: int
    kd: float
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``DAMPING`` 直控命令线格式字典。"""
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
    """轴 B：零力矩自由拖动目标（无抱闸手臂在重力下会下垂，使用前请人工扶稳）。"""

    motor_id: int
    limits: MotionLimits | None = None

    def to_wire(self) -> dict[str, Any]:
        """序列化为 ``ZERO_TORQUE`` 直控命令线格式字典。"""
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
    """单个执行器关节上报的物理限位、抱闸信息与默认 MIT 增益。"""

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
    """单个执行器组上报的默认模式、支持模式集合、可在线无扰切换集合与关节列表。"""

    group_bit: int
    group_name: str
    default_mode: str = "UNSPECIFIED"
    supported_modes: tuple[str, ...] = ()
    bumpless_modes: tuple[str, ...] = ()
    has_brake: bool = False
    joints: tuple[JointCapability, ...] = ()


@dataclass(frozen=True)
class Capabilities:
    """机器人上报的机型能力矩阵（含机型编码、变体名与各执行器组能力）。"""

    model_code: str = ""
    variant: str = ""
    groups: tuple[GroupCapability, ...] = field(default_factory=tuple)

    def group(self, name: str) -> GroupCapability | None:
        """按组名（如 ``left_arm``、``right_arm``、``dual_arm``、``grippers``、``lift``、``chassis``）查询能力；不存在返回 ``None``。

        当查询 ``dual_arm`` 且设备未单独上报该条目时，若左右臂均存在则自动合成双臂复合能力。
        """
        key = str(name).strip().lower()
        for entry in self.groups:
            if entry.group_name.strip().lower() == key:
                return entry
        if key == "dual_arm":
            left = self.group("left_arm")
            right = self.group("right_arm")
            if left is None or right is None:
                return None
            right_supported = set(right.supported_modes)
            supported = tuple(m for m in left.supported_modes if m in right_supported)
            right_bumpless = set(right.bumpless_modes)
            bumpless = tuple(m for m in left.bumpless_modes if m in right_bumpless)
            if left.default_mode in supported:
                default_mode = left.default_mode
            elif right.default_mode in supported:
                default_mode = right.default_mode
            elif supported:
                default_mode = supported[0]
            else:
                default_mode = "UNSPECIFIED"
            return GroupCapability(
                group_bit=3,
                group_name="dual_arm",
                default_mode=default_mode,
                supported_modes=supported,
                bumpless_modes=bumpless,
                has_brake=bool(left.has_brake and right.has_brake),
                joints=tuple(left.joints) + tuple(right.joints),
            )
        return None


@dataclass(frozen=True)
class IkSolution:
    """逆运动学（IK）求解结果。"""

    ok: bool = False
    converged: bool = False
    unreachable: bool = False
    singular: bool = False
    iterations: int = 0
    position_error: float = 0.0
    orientation_error: float = 0.0
    min_singular_value: float = 0.0
    joint_names: tuple[str, ...] = ()
    positions: tuple[float, ...] = ()
    detail: str = ""


ActuatorTarget = (
    MitTarget
    | CspTarget
    | PpTarget
    | VelTarget
    | TorqueTarget
    | DampingTarget
    | ZeroTorqueTarget
)
