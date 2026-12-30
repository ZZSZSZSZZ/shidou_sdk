"""面向应用层的高层面向对象 ``Robot`` 门面（自动管理分组控制租约）。"""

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
    IkSolution,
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
    """单个执行器组的精简实时状态摘要（状态、当前模式、故障码与使能标志）。"""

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
        "enable_state_cache",
    }
)


@dataclass(frozen=True)
class Pose:
    """三维位姿：位置单位为米（``m``），姿态为单位四元数 ``(qx, qy, qz, qw)``。"""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0

    def to_wire(self) -> dict[str, dict[str, float]]:
        """序列化为协议线格式字典。"""
        return {
            "position": {"x": float(self.x), "y": float(self.y), "z": float(self.z)},
            "orientation": {
                "x": float(self.qx),
                "y": float(self.qy),
                "z": float(self.qz),
                "w": float(self.qw),
            },
        }

    @classmethod
    def from_wire(cls, payload: Mapping[str, Any] | None) -> "Pose":
        """从协议位姿字典构造 ``Pose``（兼容 ``pose`` 嵌套与扁平字段）。"""
        if not isinstance(payload, Mapping):
            return cls()
        pose_obj = payload.get("pose") if isinstance(payload.get("pose"), Mapping) else payload
        pos = pose_obj.get("position") if isinstance(pose_obj.get("position"), Mapping) else pose_obj
        ori = pose_obj.get("orientation") if isinstance(pose_obj.get("orientation"), Mapping) else {}
        return cls(
            x=float(pos.get("x", 0.0) or 0.0),
            y=float(pos.get("y", 0.0) or 0.0),
            z=float(pos.get("z", 0.0) or 0.0),
            qx=float(ori.get("x", pose_obj.get("qx", 0.0)) or 0.0),
            qy=float(ori.get("y", pose_obj.get("qy", 0.0)) or 0.0),
            qz=float(ori.get("z", pose_obj.get("qz", 0.0)) or 0.0),
            qw=float(ori.get("w", pose_obj.get("qw", 1.0)) if ori.get("w", pose_obj.get("qw")) is not None else 1.0),
        )


@dataclass(frozen=True)
class CommandResult:
    """高层机器人指令的结构化返回结果（``ok``、``code``、``message``、``action_id``、``data``）。"""

    ok: bool
    code: int = 0
    message: str = ""
    action_id: str = ""
    data: dict[str, Any] = field(default_factory=dict)

    def __bool__(self) -> bool:
        return self.ok

    @classmethod
    def from_payload(cls, payload: dict[str, Any] | None) -> "CommandResult":
        """从网关成功响应载荷构造 ``CommandResult``。"""
        data = dict(payload) if isinstance(payload, dict) else {}
        action_id = str(data.get("action_id", "") or "")
        message = str(data.get("message", "") or "")
        return cls(ok=True, code=0, message=message, action_id=action_id, data=data)

    @classmethod
    def from_error(cls, exc: _errors.SdkError) -> "CommandResult":
        """从 ``SdkError`` 异常构造失败的 ``CommandResult``。"""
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
    """由自动托管分组租约支撑的子系统公共生命周期接口。"""

    def __init__(self, robot: "Robot", group: str) -> None:
        self._robot = robot
        self.group = group

    def enable(self, mode: Any = None, *, timeout_s: float = 5.0) -> CommandResult:
        """申请（或复用）该组控制租约并显式使能电机。

        注意：托管租约绝不会自动给电机上电，发起运动前必须先调用本方法。
        ``mode`` 留空时使用设备 ``default_mode``。
        """

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group, mode=mode)
            return self._robot.client.enable_motion(lease, mode=mode, timeout_s=timeout_s)

        return self._robot._run(_call)

    def disable(self, immediate: bool = False, *, timeout_s: float = 5.0) -> CommandResult:
        """失能该组执行器。

        带机械抱闸手臂（``has_brake=True``）直接调用 ``disable(False)`` 会自动吸合抱闸锁止；
        无抱闸手臂建议优先调用 ``safe_disable()`` 先阻尼缓降。
        """
        return self._robot._run(
            lambda: self._robot.client.disable_motion(
                group=self.group, immediate=immediate, timeout_s=timeout_s
            )
        )

    def stop(self, *, timeout_s: float = 5.0) -> CommandResult:
        """软停止该组当前运动并停留在 ``HOLD`` 态（保持使能不断电，与 ``disable()`` 不同）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.stop_group(lease, self.group, timeout_s=timeout_s)

        return self._robot._run(_call)

    def switch_mode(self, mode: Any, *, timeout_s: float = 5.0) -> CommandResult:
        """在线切换控制模式（如 ``MIT`` / ``CSP`` / ``DAMPING`` / ``ZERO_TORQUE``，须受硬件支持）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.switch_mode(lease, self.group, mode, timeout_s=timeout_s)

        return self._robot._run(_call)

    def status(self, *, timeout_s: float = 5.0) -> GroupStatus:
        """查询并返回该执行器组当前的精简实时状态。

        对于 ``dual_arm``，当设备未单独上报该条目时自动聚合 ``left_arm`` 与 ``right_arm`` 状态。
        """
        global_state = self._robot.state(timeout_s=timeout_s)
        motion = getattr(global_state, "motion", None)
        groups = getattr(motion, "groups", None) or []

        def _find(target: str) -> GroupStatus | None:
            for entry in groups:
                if str(getattr(entry, "group_name", "")).strip().lower() == target:
                    st = _enum_name(getattr(entry, "state", 0), _GROUP_STATE_NAMES, "GROUP_STATE_")
                    md = _enum_name(getattr(entry, "active_mode", 0), _CONTROL_MODE_NAMES, "CONTROL_MODE_")
                    fcode = int(getattr(entry, "active_fault_code", 0) or 0)
                    fshort = str(getattr(entry, "active_fault_short", "") or "")
                    return GroupStatus(
                        group=target,
                        state=st,
                        active_mode=md,
                        fault_code=fcode,
                        fault_short=fshort,
                        enabled=st in ("ENABLING", "HOLD", "RUNNING", "STOPPING"),
                        faulted=(st == "GROUP_FAULT") or (fcode != 0),
                    )
            return None

        direct = _find(self.group)
        if direct is not None:
            return direct
        if self.group == "dual_arm":
            left = _find("left_arm")
            right = _find("right_arm")
            if left is None or right is None:
                return GroupStatus(group="dual_arm")
            states = {left.state, right.state}
            if "GROUP_FAULT" in states:
                state = "GROUP_FAULT"
            elif "STOPPING" in states:
                state = "STOPPING"
            elif "ENABLING" in states:
                state = "ENABLING"
            elif "RUNNING" in states:
                state = "RUNNING"
            elif left.state == "HOLD" and right.state == "HOLD":
                state = "HOLD"
            elif left.state == "DISABLED" and right.state == "DISABLED":
                state = "DISABLED"
            else:
                state = left.state
            return GroupStatus(
                group="dual_arm",
                state=state,
                active_mode=left.active_mode if left.active_mode == right.active_mode else "MIXED",
                fault_code=left.fault_code if left.fault_code != 0 else right.fault_code,
                fault_short=left.fault_short if left.fault_short else right.fault_short,
                enabled=bool(left.enabled and right.enabled),
                faulted=bool(left.faulted or right.faulted),
            )
        return GroupStatus(group=self.group)

    def capabilities(self, *, timeout_s: float = 5.0) -> GroupCapability | None:
        """返回该执行器组上报的能力描述（默认模式、支持模式、``has_brake`` 与关节限位）。"""
        return self._robot.capabilities(timeout_s=timeout_s).group(self.group)

    def clear_fault(self, reason: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """清除该执行器组的故障锁存（不会自动重新使能电机）。"""
        return self._robot._run(
            lambda: self._robot.client.clear_group_fault(
                self.group, reason=reason, timeout_s=timeout_s
            )
        )

    def release_control(self) -> None:
        """释放该执行器组对应的托管控制租约。"""
        self._robot.release_control(self.group)


class ArmController(_GroupController):
    """单条机械臂组（``left_arm`` 或 ``right_arm``）的高层控制器。"""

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
        """设置会话级 MIT 阻抗默认值，自动合并到后续 ``move_joints`` / ``stream_joints`` 调用中。

        使用完毕后请在 ``finally`` 中调用 ``clear_impedance()``，以免影响同一会话的后续动作。
        """
        self._imp_kp = kp
        self._imp_kd = kd
        self._imp_gravity_comp = gravity_comp

    def clear_impedance(self) -> None:
        """清除会话级 MIT 阻抗覆写，恢复为机型默认增益与重力补偿策略。"""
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

    def _joint_feedback_field(
        self,
        group_name: str,
        field_name: str,
        *,
        fresh: bool = False,
        timeout_s: float = 5.0,
    ) -> list[float]:
        names = _mapping.joint_names_for_group(group_name)
        items = self._robot._joint_feedback_items(fresh=fresh, timeout_s=timeout_s)
        by_name: dict[str, float] = {}
        for item in items:
            if not isinstance(item, Mapping):
                continue
            jname = str(item.get("joint_name", "")).strip()
            if jname:
                by_name[jname] = float(item.get(field_name, 0.0) or 0.0)
        return [by_name.get(n, 0.0) for n in names]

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
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """下发关节空间点到点运动（单位 ``rad``）。

        - ``wait=False``（默认）：异步立即返回含 ``action_id`` 的 ``CommandResult``
        - ``wait=True``：阻塞等待动作进入终态后返回最终 ``CommandResult``
        - 在 ``MIT`` 模式下未传 ``kp`` / ``kd`` 时，控制服务会自动补全机型默认增益
        """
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
            return self._robot.client.move_joints(
                lease, target, group=self.group, timeout_s=timeout_s
            )

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def current_joints(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取该机械臂当前各关节位置（单位 ``rad``，按规范关节序返回）。"""
        return self._joint_feedback_field(self.group, "position", fresh=fresh, timeout_s=timeout_s)

    def current_velocities(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取该机械臂当前各关节速度（单位 ``rad/s``，按规范关节序返回）。"""
        return self._joint_feedback_field(self.group, "velocity", fresh=fresh, timeout_s=timeout_s)

    def current_torques(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取该机械臂当前各关节力矩（单位 ``Nm``，按规范关节序返回）。"""
        return self._joint_feedback_field(self.group, "torque", fresh=fresh, timeout_s=timeout_s)

    def _require_single_arm(self) -> None:
        if self.group == "dual_arm":
            raise _errors.SdkError(
                "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm"
            )

    def current_pose(
        self,
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        timeout_s: float = 5.0,
    ) -> Pose:
        """查询当前末端 TCP 笛卡尔位姿（只读 RPC）。"""
        self._require_single_arm()
        payload = self._robot.client.get_tcp_pose(
            self.group, base_frame=base_frame, ee_frame=ee_frame, timeout_s=timeout_s
        )
        return Pose.from_wire(payload)

    def fk(
        self,
        positions: Sequence[float],
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        timeout_s: float = 5.0,
    ) -> Pose:
        """计算给定关节角（``rad``）的正运动学末端位姿（只读 RPC）。"""
        self._require_single_arm()
        payload = self._robot.client.compute_fk(
            self.group, positions, base_frame=base_frame, ee_frame=ee_frame, timeout_s=timeout_s
        )
        return Pose.from_wire(payload)

    def ik(
        self,
        pose: Pose | dict[str, Any],
        *,
        seed: Sequence[float] | None = None,
        base_frame: str = "base_link",
        ee_frame: str = "",
        timeout_s: float = 5.0,
    ) -> IkSolution:
        """求解目标末端位姿的逆运动学关节角（只读 RPC）。"""
        self._require_single_arm()
        payload = self._robot.client.compute_ik(
            self.group,
            _pose_to_wire(pose),
            seed_positions=seed,
            base_frame=base_frame,
            ee_frame=ee_frame,
            timeout_s=timeout_s,
        )
        raw_pos = payload.get("positions") or []
        pos_err = payload.get("position_error", payload.get("pos_error_m", 0.0)) or 0.0
        ori_err = payload.get("orientation_error", payload.get("ori_error_rad", 0.0)) or 0.0
        detail = payload.get("detail", payload.get("message", "")) or ""
        return IkSolution(
            ok=bool(payload.get("ok", True)),
            converged=bool(payload.get("converged", payload.get("ok", True))),
            unreachable=bool(payload.get("unreachable", False)),
            singular=bool(payload.get("singular", False)),
            iterations=int(payload.get("iterations", 0) or 0),
            position_error=float(pos_err),
            orientation_error=float(ori_err),
            min_singular_value=float(payload.get("min_singular_value", 0.0) or 0.0),
            joint_names=tuple(str(n) for n in (payload.get("joint_names") or [])),
            positions=tuple(float(v) for v in raw_pos),
            detail=str(detail),
        )

    def move_joints_relative(
        self,
        deltas: Sequence[float],
        *,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """在当前关节角基础上按相对增量 ``deltas``（``rad``）运动。"""
        cur = self.current_joints(fresh=True, timeout_s=timeout_s)
        if len(deltas) != len(cur):
            raise ValueError(f"deltas length ({len(deltas)}) must match joint count ({len(cur)})")
        target = [a + float(b) for a, b in zip(cur, deltas)]
        return self.move_joints(
            target,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
            wait=wait,
            wait_timeout_s=wait_timeout_s,
            timeout_s=timeout_s,
        )

    def move_pose_relative(
        self,
        dx: float = 0.0,
        dy: float = 0.0,
        dz: float = 0.0,
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        motion_type: str = "move_l",
        speed: float = 0.5,
        accel: float = 0.5,
        check_env_collision: bool = True,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """在当前末端 TCP 位姿基础上按基坐标系偏移 ``(dx, dy, dz)``（``m``）运动。"""
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]
        cur = self.current_pose(base_frame=base_frame, ee_frame=ee_frame, timeout_s=timeout_s)
        return self.move_pose(
            Pose(
                x=cur.x + float(dx),
                y=cur.y + float(dy),
                z=cur.z + float(dz),
                qx=cur.qx,
                qy=cur.qy,
                qz=cur.qz,
                qw=cur.qw,
            ),
            base_frame=base_frame,
            ee_frame=ee_frame,
            motion_type=motion_type,
            speed=speed,
            accel=accel,
            check_env_collision=check_env_collision,
            wait=wait,
            wait_timeout_s=wait_timeout_s,
            timeout_s=timeout_s,
        )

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
        nowait: bool = False,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """发送实时流式关节目标设定点（适合 ``50 Hz`` 连续跟踪，支持会话级阻抗默认与单次覆写）。

        ``nowait=True`` 使用 ``no_ack`` 非阻塞写入，避免等待网关回执。
        """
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
            return self._robot.client.stream_joints(
                lease, target, group=self.group, nowait=nowait, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def move_preset(
        self,
        preset: str,
        speed: float = 0.5,
        *,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """移动到机型模型中定义的命名预设姿态（如 ``home``、``ready``、``park``；``speed`` 为 ``0..1`` 归一化比例）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.move_preset(
                lease, self.group, preset, vel_scale=speed, timeout_s=timeout_s
            )

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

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
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """将末端移动到指定笛卡尔位姿（机器人基座右手坐标系：``+x`` 向前、``+y`` 向左、``+z`` 向上，单位 ``m``）。"""
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]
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
            return self._robot.client.move_pose(lease, request, timeout_s=timeout_s)

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def move_waypoints(
        self,
        waypoints: Sequence[Pose | dict[str, Any]],
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        accel: float = 0.5,
        jerk: float = 0.5,
        check_env_collision: bool = True,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """执行多路点平滑融合的笛卡尔轨迹（可通过 ``blend_radius_m`` 设置拐角融合半径，单位 ``m``）。"""
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]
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
            return self._robot.client.move_waypoints(lease, request, timeout_s=timeout_s)

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def stream_pose(
        self,
        pose: Pose | dict[str, Any],
        *,
        base_frame: str = "base_link",
        ee_frame: str = "",
        speed: float = 0.5,
        feedforward_vel: Any = None,
        nowait: bool = False,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """发送实时流式笛卡尔末端位姿目标（需先调用 ``enter_servo()`` 进入伺服态）。

        ``nowait=True`` 使用 ``no_ack`` 非阻塞写入，避免等待网关回执。
        """
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]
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
            return self._robot.client.stream_pose(
                lease, target, group=self.group, nowait=nowait, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def enter_teach(self, damping_scale: float = 1.0, *, timeout_s: float = 5.0) -> CommandResult:
        """进入重力补偿拖拽示教模式（``damping_scale`` 调节拖动阻尼比例）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_teach(
                lease, self.group, damping_scale=damping_scale, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def exit_teach(self, *, timeout_s: float = 5.0) -> CommandResult:
        """退出示教模式并回到正常受控状态。"""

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
        """进入实时笛卡尔伺服模式，可显式限制线速度（``m/s``）与角速度（``rad/s``）上限。"""
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_servo(
                lease,
                self.group,
                ee_frame=ee_frame,
                max_linear_vel=max_linear_vel,
                max_angular_vel=max_angular_vel,
                timeout_s=timeout_s,
            )

        return self._robot._run(_call)

    def exit_servo(self, ee_frame: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """退出实时笛卡尔伺服模式。"""
        if self.group == "dual_arm":
            return self._robot._run(lambda: self._require_single_arm())  # type: ignore[return-value]

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_servo(
                lease, self.group, ee_frame=ee_frame, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def enter_damping(self, kd: float = 2.5, *, timeout_s: float = 5.0) -> CommandResult:
        """进入纯粘性阻尼模式（保持使能并消耗动能，无抱闸手臂常用；带抱闸手臂通常不启用）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_damping(lease, self.group, kd=kd, timeout_s=timeout_s)

        return self._robot._run(_call)

    def exit_damping(self, *, timeout_s: float = 5.0) -> CommandResult:
        """退出纯粘性阻尼模式并保持当前姿态。"""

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
        """受控软着陆失能（推荐用于无抱闸机械臂）。

        先切入粘性阻尼维持 ``damping_s`` 秒消耗动能，再切断使能。
        若进入阻尼失败会直接返回错误而不会突然掉电。带抱闸手臂请直接调用 ``disable(False)``。
        """
        damp_res = self.enter_damping(kd=kd, timeout_s=timeout_s)
        if not damp_res.ok:
            return damp_res
        if damping_s > 0.0:
            time.sleep(float(damping_s))
        return self.disable(timeout_s=timeout_s)

    def enter_policy(self, app_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """为该机械臂组激活已部署的策略包（``app_id``）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_policy(
                lease, self.group, app_id, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def exit_policy(self, app_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """停用该机械臂组上正在运行的策略包（``app_id``）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.exit_policy(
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
        """高层工作模式切换（可选 ``position`` / ``teach`` / ``servo`` / ``damping`` / ``policy``）。"""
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
            return self.enter_policy(app_id, timeout_s=timeout_s)
        err = _errors.SdkError(f"unsupported arm mode: {mode!r}")
        if self._robot._raise_on_error:
            raise err
        return CommandResult.from_error(err)


class DualArmController(_GroupController):
    """双臂协同组（``dual_arm``，掩码 ``3``，共 14 自由度）的高层控制器。"""

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "dual_arm")

    def move_joints(
        self,
        left_positions: Sequence[float],
        right_positions: Sequence[float],
        *,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """同步下发双臂 14 自由度关节空间点到点运动（先左臂 7 轴，后右臂 7 轴）。"""
        combined = [float(v) for v in left_positions] + [float(v) for v in right_positions]
        target = _joint_target_payload(
            self.group,
            combined,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
        )

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.move_joints(
                lease, target, group=self.group, timeout_s=timeout_s
            )

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def stream_joints(
        self,
        left_positions: Sequence[float],
        right_positions: Sequence[float],
        *,
        max_vel: float | Sequence[float] | None = None,
        max_accel: float | Sequence[float] | None = None,
        duration_s: float = 0.0,
        nowait: bool = False,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """同步发送双臂 14 自由度流式关节目标（``nowait=True`` 走 ``no_ack`` 通道）。"""
        combined = [float(v) for v in left_positions] + [float(v) for v in right_positions]
        target = _joint_target_payload(
            self.group,
            combined,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=duration_s,
        )

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.stream_joints(
                lease, target, group=self.group, nowait=nowait, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def move_preset(
        self,
        preset: str,
        speed: float = 0.5,
        *,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """双臂协同移动至命名预设姿态。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.move_preset(
                lease, self.group, preset, vel_scale=speed, timeout_s=timeout_s
            )

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def current_joints(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取双臂 14 个关节当前位置（``rad``）。"""
        return self._robot.left_arm._joint_feedback_field(
            self.group, "position", fresh=fresh, timeout_s=timeout_s
        )

    def current_velocities(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取双臂 14 个关节当前速度（``rad/s``）。"""
        return self._robot.left_arm._joint_feedback_field(
            self.group, "velocity", fresh=fresh, timeout_s=timeout_s
        )

    def current_torques(self, *, fresh: bool = False, timeout_s: float = 5.0) -> list[float]:
        """读取双臂 14 个关节当前力矩（``Nm``）。"""
        return self._robot.left_arm._joint_feedback_field(
            self.group, "torque", fresh=fresh, timeout_s=timeout_s
        )


class GripperController(_GroupController):
    """夹爪组（``grippers``）的高层控制器。

    高层接口使用归一化开合度 ``position``（``0.0`` 全闭 .. ``1.0`` 全开），按关节软限位线性映射；
    ``max_effort`` 同时作用于规划加速度缩放与硬件力矩上限覆写（``max_torque_override``）。
    如需物理关节坐标、刚度控制（``MIT``）或恒力纯力矩夹持（``TorqueTarget``），
    请使用底层 ``robot.client.send_actuators()``。
    """

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "grippers")

    def set_position(
        self,
        position: float,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """设置夹爪目标开合度。

        - ``position``：归一化开合度，``0.0`` 为闭合，``1.0`` 为全开（按关节软限位线性映射）
        - ``side``：``"left"``、``"right"`` 或 ``"both"``
        - ``max_effort``：夹持力/力矩上限（``Nm`` 或等效夹持力），同时限制规划加速度与底层力矩包络
        - ``max_vel``：最大开合速度比例
        """
        request = {
            "side": str(side),
            "position": float(position),
            "max_effort": float(max_effort),
            "max_vel": float(max_vel),
        }

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_gripper(lease, request, timeout_s=timeout_s)

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def open(
        self,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """张开夹爪（等价于 ``set_position(1.0, ...)``，同样支持 ``side`` / ``max_effort`` / ``max_vel``）。"""
        return self.set_position(
            1.0,
            side=side,
            max_effort=max_effort,
            max_vel=max_vel,
            wait=wait,
            wait_timeout_s=wait_timeout_s,
            timeout_s=timeout_s,
        )

    def close(
        self,
        *,
        side: str = "both",
        max_effort: float = 20.0,
        max_vel: float = 1.0,
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """闭合夹爪（等价于 ``set_position(0.0, ...)``，同样支持 ``side`` / ``max_effort`` / ``max_vel``）。"""
        return self.set_position(
            0.0,
            side=side,
            max_effort=max_effort,
            max_vel=max_vel,
            wait=wait,
            wait_timeout_s=wait_timeout_s,
            timeout_s=timeout_s,
        )

    def current_positions(self, *, fresh: bool = False, timeout_s: float = 5.0) -> dict[str, float]:
        """读取左右夹爪当前关节位置（键为 ``"left"`` / ``"right"``）。"""
        items = self._robot._joint_feedback_items(fresh=fresh, timeout_s=timeout_s)
        out: dict[str, float] = {}
        for item in items:
            if not isinstance(item, Mapping):
                continue
            jname = str(item.get("joint_name", "")).strip().lower()
            if "gripper" in jname:
                if "left" in jname:
                    out["left"] = float(item.get("position", 0.0) or 0.0)
                elif "right" in jname:
                    out["right"] = float(item.get("position", 0.0) or 0.0)
        return out

    def current_position(
        self,
        side: str = "left",
        *,
        fresh: bool = False,
        timeout_s: float = 5.0,
    ) -> float:
        """读取指定侧夹爪当前关节位置（``side`` 为 ``"left"`` 或 ``"right"``）。"""
        key = str(side).strip().lower()
        return self.current_positions(fresh=fresh, timeout_s=timeout_s).get(key, 0.0)

    def enter_damping(self, kd: float = 2.5, *, timeout_s: float = 5.0) -> CommandResult:
        """使夹爪进入纯粘性阻尼模式（不断电）。"""

        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.enter_damping(lease, self.group, kd=kd, timeout_s=timeout_s)

        return self._robot._run(_call)

    def exit_damping(self, *, timeout_s: float = 5.0) -> CommandResult:
        """退出阻尼模式并保持当前夹爪位置。"""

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
        """受控软着陆失能，适用于无抱闸夹爪（先阻尼维持 ``damping_s`` 秒再断使能）。"""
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
        wait: bool = False,
        wait_timeout_s: float = 30.0,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """驱动升降推杆移动至目标高度（单位 ``m``，``max_vel`` 单位 ``m/s``）。

        推杆不支持 ``DAMPING`` / ``ZERO_TORQUE``，结束时直接调用 ``disable()``。
        """
        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.set_lift(lease, height_m, max_vel_mps=max_vel, timeout_s=timeout_s)

        res = self._robot._run(_call)
        if wait and res.ok and res.action_id:
            return self._robot.wait_action(res.action_id, timeout_s=wait_timeout_s)
        return res

    def current_height(self, *, fresh: bool = False, timeout_s: float = 5.0) -> float:
        """读取升降推杆当前高度（单位 ``m``）。"""
        items = self._robot._joint_feedback_items(fresh=fresh, timeout_s=timeout_s)
        for item in items:
            if not isinstance(item, Mapping):
                continue
            jname = str(item.get("joint_name", "")).strip().lower()
            if "lift" in jname or "pushrod" in jname:
                return float(item.get("position", 0.0) or 0.0)
        return 0.0


class ChassisController(_GroupController):
    """差速底盘组（``chassis``）的高层控制器。"""

    def __init__(self, robot: "Robot") -> None:
        super().__init__(robot, "chassis")

    def stream_velocity(
        self,
        vx: float,
        wz: float,
        hold_ms: int = 250,
        *,
        nowait: bool = False,
        timeout_s: float = 5.0,
    ) -> CommandResult:
        """下发底盘线速度 ``vx``（``m/s``）与角速度 ``wz``（``rad/s``）。

        内置安全看门狗（默认 ``hold_ms=250`` ms）：超过该时间未续喂会自动刹停，
        推荐以 ``10 Hz``（``100 ms``）周期循环刷新。``nowait=True`` 走 ``no_ack`` 非阻塞通道。
        """
        def _call() -> dict[str, Any]:
            lease = self._robot._ensure_lease(self.group)
            return self._robot.client.stream_chassis_velocity(
                lease, vx, wz, hold_ms=hold_ms, nowait=nowait, timeout_s=timeout_s
            )

        return self._robot._run(_call)

    def current_pose(self, *, fresh: bool = False, timeout_s: float = 5.0) -> Pose:
        """读取底盘当前位姿（优先读取快照中的导航/里程计字段）。"""
        snap = self._robot.snapshot(fresh=fresh, timeout_s=timeout_s)
        for key in ("nav_pose", "chassis_pose", "odom"):
            sub = snap.get(key)
            if isinstance(sub, Mapping):
                return Pose.from_wire(sub)
        return Pose()

    def stop(self, *, timeout_s: float = 5.0) -> CommandResult:
        """立即将底盘速度清零刹停。"""
        return self.stream_velocity(0.0, 0.0, hold_ms=0, timeout_s=timeout_s)


class Robot:
    """面向应用层的 Shidou 机器人门面对象，自动管理各分组控制租约与续期。

    可直接调用，也支持 ``with`` 上下文管理器::

        robot = Robot.connect("gateway.local")
        try:
            robot.right_arm.enable()
            res = robot.right_arm.move_joints([0.0] * 7, duration_s=1.0)
        finally:
            robot.close()

    传入 ``raise_on_error=False`` 后，业务指令失败会返回 ``CommandResult(ok=False, ...)``
    而不抛出异常（TLS / 握手 / 断链错误仍会抛出 ``SdkError``）。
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
        enable_state_cache: bool = False,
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
        self._cache_lock = threading.Lock()
        self._cached_snapshot: dict[str, Any] | None = None
        self._cached_state: Any = None
        self._state_cache_sub: Subscription | None = None
        self._left_arm = ArmController(self, "left_arm")
        self._right_arm = ArmController(self, "right_arm")
        self._dual_arm_ctrl = ArmController(self, "dual_arm")
        self._dual_arm = DualArmController(self)
        self._gripper = GripperController(self)
        self._lift = LiftController(self)
        self._chassis = ChassisController(self)
        if enable_state_cache:
            self.enable_state_cache()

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
        """连接机器人网关并完成 TLS 1.3 信任校验与契约握手。

        支持传入主机名/IP、``(host, port)``、``ConnectOptions``、字典或关键字参数；
        默认零配置直连，无需传入证书参数。
        """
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
        """底层 ``RobotClient`` 实例（用于显式租约、直控 ``send_actuators`` 与只读诊断查询）。"""
        return self._client

    @property
    def is_connected(self) -> bool:
        """当前会话是否仍处于已连接状态。"""
        return not self._closed and self._client.is_connected

    @property
    def sn(self) -> str:
        """握手返回的机器人唯一序列号 ``sn``。"""
        return self._client.sn

    @property
    def role(self) -> str:
        """当前会话角色（``viewer`` 只读 / ``operator`` 或 ``admin`` 可控）。"""
        return self._client.role

    @property
    def session_id(self) -> str:
        """当前网关会话 ID。"""
        return self._client.session_id

    @property
    def protocol_major(self) -> int:
        """协议主版本（必须与网关一致）。"""
        return self._client.protocol_major

    @property
    def schema_hash(self) -> str:
        """接口契约哈希 ``schema_hash``。"""
        return self._client.schema_hash

    @property
    def spec_semver(self) -> str:
        """接口契约语义版本号 ``spec_semver``。"""
        return self._client.spec_semver

    @property
    def left_arm(self) -> ArmController:
        """左臂控制器（``left_arm``）。"""
        return self._left_arm

    @property
    def right_arm(self) -> ArmController:
        """右臂控制器（``right_arm``）。"""
        return self._right_arm

    @property
    def dual_arm(self) -> DualArmController:
        """双臂协同控制器（``dual_arm``，掩码 ``3``，14 自由度）。"""
        return self._dual_arm

    @property
    def gripper(self) -> GripperController:
        """夹爪控制器（``grippers``）。"""
        return self._gripper

    @property
    def lift(self) -> LiftController:
        """升降推杆控制器（``lift``）。"""
        return self._lift

    @property
    def chassis(self) -> ChassisController:
        """差速底盘控制器（``chassis``）。"""
        return self._chassis

    def arm(self, group: str) -> ArmController:
        """按组名获取手臂控制器（支持 ``"left_arm"`` / ``"right_arm"`` / ``"dual_arm"``）。

        传入 ``"dual_arm"`` 时返回统一的 14 自由度 ``ArmController``（支持关节空间与组级控制；
        单末端笛卡尔接口仅用于单臂）；传入非手臂组名将抛出 ``SdkError``。
        """
        name = str(group).strip().lower()
        if name == "left_arm":
            return self._left_arm
        if name == "right_arm":
            return self._right_arm
        if name == "dual_arm":
            return self._dual_arm_ctrl
        raise _errors.SdkError(
            f"arm() only accepts 'left_arm', 'right_arm', or 'dual_arm', got {group!r}"
        )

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
            if existing is not None and existing.is_active and not existing.is_released:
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
        """触发急停：立即跳过回零瞬断动力并锁存故障（无需控制租约）。"""
        return self._run(lambda: self._client.estop(reason=reason, timeout_s=timeout_s))

    def clear_fault(self, reason: str = "", *, timeout_s: float = 5.0) -> CommandResult:
        """清除整机故障/急停锁存（绝不会在清故障后自动重新使能电机）。"""
        return self._run(lambda: self._client.clear_fault(reason=reason, timeout_s=timeout_s))

    def disable_all(self, immediate: bool = False, *, timeout_s: float = 5.0) -> CommandResult:
        """失能所有执行器组。"""
        return self._run(lambda: self._client.disable_motion(immediate=immediate, timeout_s=timeout_s))

    def stop_all(self, *, timeout_s: float = 5.0) -> CommandResult:
        """软停止所有执行器组并保持在 ``HOLD`` 态（不断使能）。"""

        def _call() -> dict[str, Any]:
            with self._lease_lock:
                lease = next(
                    (g for g in self._leases.values() if g.is_active and not g.is_released),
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
        """进入系统维护态（要求所有执行器组均处于失能状态）。"""
        return self._run(
            lambda: self._client.enter_maintenance(submode, reason=reason, timeout_s=timeout_s)
        )

    def exit_maintenance(self, *, timeout_s: float = 5.0) -> CommandResult:
        """退出系统维护态并恢复正常运行就绪态。"""
        return self._run(lambda: self._client.exit_maintenance(timeout_s=timeout_s))

    def is_estopped(self, *, timeout_s: float = 5.0) -> bool:
        """返回当前整机是否处于急停锁存状态。"""
        snap = self.snapshot(timeout_s=timeout_s)
        return bool(snap.get("estop_latched", False))

    def is_ready(self, *, timeout_s: float = 5.0) -> bool:
        """返回整机是否未急停且健康态为 ``READY`` 或 ``ACTIVE``。"""
        global_state = self.state(timeout_s=timeout_s)
        health = str(getattr(global_state, "system_health", "")).upper()
        if health in ("SYSTEM_HEALTH_ESTOP", "SYSTEM_HEALTH_FAULT", "ESTOP", "FAULT"):
            return False
        raw = int(getattr(getattr(global_state, "system_health", 0), "value", 0) or 0)
        if raw in (1, 2):
            return False
        return raw in (7, 8) or health in ("ACTIVE", "READY", "SYSTEM_HEALTH_ACTIVE", "SYSTEM_HEALTH_READY")

    def action_status(self, action_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """查询异步动作执行状态（终态为 ``SUCCEEDED`` / ``DONE`` / ``FAILED`` / ``CANCELED`` / ``ABORTED``）。"""
        return self._run(lambda: self._client.get_action_status(action_id, timeout_s=timeout_s))

    def wait_action(
        self,
        action_id: str,
        *,
        timeout_s: float = 30.0,
        poll_interval_s: float = 0.05,
    ) -> CommandResult:
        """轮询等待指定 ``action_id`` 到达终态并返回最终 ``CommandResult``。"""
        deadline = time.monotonic() + float(timeout_s)
        last: CommandResult | None = None
        while True:
            rem = deadline - time.monotonic()
            rpc_timeout = max(0.2, min(5.0, rem))
            res = self.action_status(action_id, timeout_s=rpc_timeout)
            last = res
            if not res.ok:
                return res
            state = (
                str(res.data.get("state", res.data.get("status", "")))
                .strip()
                .upper()
                .removeprefix("ACTION_STATE_")
            )
            if state in ("SUCCEEDED", "DONE", "COMPLETED"):
                return CommandResult(
                    ok=True,
                    code=0,
                    message=res.message or state,
                    action_id=action_id,
                    data=res.data,
                )
            if state in ("FAILED", "CANCELED", "CANCELLED", "ABORTED", "REJECTED"):
                err = _errors.SdkError(f"action {action_id} ended in state {state}")
                if self._raise_on_error:
                    raise err
                return CommandResult(
                    ok=False,
                    code=-1,
                    message=str(err),
                    action_id=action_id,
                    data=res.data,
                )
            if time.monotonic() >= deadline:
                err = _errors.TimeoutError(f"timed out waiting for action {action_id} (last={state or last.message})")
                if self._raise_on_error:
                    raise err
                return CommandResult.from_error(err)
            time.sleep(min(float(poll_interval_s), max(0.0, deadline - time.monotonic())))

    def cancel_action(self, action_id: str, *, timeout_s: float = 5.0) -> CommandResult:
        """请求取消指定 ``action_id`` 对应的异步动作。"""
        return self._run(lambda: self._client.cancel_action(action_id, timeout_s=timeout_s))

    def active_actions(self, *, timeout_s: float = 5.0) -> CommandResult:
        """列出当前正在执行的异步动作。"""
        return self._run(lambda: self._client.list_active_actions(timeout_s=timeout_s))

    # ------------------------------------------------------------------ telemetry & assets
    def enable_state_cache(self, *, queue_size: int = 64) -> None:
        """开启后台 ``shidou/telemetry/snapshot`` 状态缓存（供 ``current_joints()`` 等一键读取复用）。"""
        with self._cache_lock:
            if self._state_cache_sub is not None and not self._state_cache_sub.is_closed:
                return

        def _on_snap(payload: Any) -> None:
            if not isinstance(payload, Mapping):
                return
            snap = dict(payload.get("state")) if isinstance(payload.get("state"), Mapping) else dict(payload)
            mapped = _mapping.global_state_from_payload(snap, hello=self._client._hello_obj)
            with self._cache_lock:
                self._cached_snapshot = snap
                self._cached_state = mapped

        sub = self._client.subscribe(
            "shidou/telemetry/snapshot", callback=_on_snap, queue_size=queue_size
        )
        with self._cache_lock:
            self._state_cache_sub = sub

    def disable_state_cache(self) -> None:
        """关闭后台状态缓存订阅并清空本地缓存。"""
        with self._cache_lock:
            sub = self._state_cache_sub
            self._state_cache_sub = None
            self._cached_snapshot = None
            self._cached_state = None
        if sub is not None:
            try:
                sub.close()
            except BaseException:
                pass

    def _joint_feedback_items(self, *, fresh: bool = False, timeout_s: float = 5.0) -> Sequence[Any]:
        snap = self.snapshot(fresh=fresh, timeout_s=timeout_s)
        motion = snap.get("motion") if isinstance(snap.get("motion"), Mapping) else None
        items = (
            motion.get("joints")
            if isinstance(motion, Mapping) and isinstance(motion.get("joints"), Sequence)
            else snap.get("joints")
        )
        return items if isinstance(items, Sequence) else ()

    def state(self, *, fresh: bool = False, timeout_s: float = 5.0) -> Any:
        """获取全局状态 ``RobotGlobalState``；开启缓存且 ``fresh=False`` 时优先返回缓存值。"""
        if not fresh:
            with self._cache_lock:
                if self._cached_state is not None:
                    return self._cached_state
        return self._client.get_global_state(timeout_s=timeout_s)

    def capabilities(self, *, timeout_s: float = 5.0) -> Capabilities:
        """查询设备上报的机型能力矩阵（支持模式、可无扰切换集合、``has_brake`` 与关节限位）。"""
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
        """执行软件零位偏移标定（请在机械臂装好对零工装后调用）。

        自动进入 ``MAINTENANCE(CALIBRATING)``、采集并提交 ``zero_offset``，
        除非 ``keep_maintenance=True``，否则完成后自动退出维护态。
        开启 ``assist=True`` 时，无抱闸手臂可能会在重力下下垂，请全程扶稳。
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
        """交互式测量真实非对称机械止挡并持久化 ``hard_limit`` / ``soft_limit``（须在零位标定后执行）。

        仅在已标零坐标系下更新非对称限位，绝不修改 ``zero_offset``：
        - ``hard_limit = [q_lo - hard_margin, q_hi + hard_margin]``
        - ``soft_limit = [q_lo + soft_margin, q_hi - soft_margin]``

        开启 ``assist=True`` 时，无抱闸手臂在重力下会下垂，操作员必须全程扶稳。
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

    def snapshot(self, *, fresh: bool = False, timeout_s: float = 5.0) -> dict[str, Any]:
        """返回网关原始状态快照字典；开启缓存且 ``fresh=False`` 时优先返回缓存值。"""
        if not fresh:
            with self._cache_lock:
                if self._cached_snapshot is not None:
                    return dict(self._cached_snapshot)
        return self._client.get_snapshot(timeout_s=timeout_s)

    def on_global_state(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        """订阅全局状态。传 ``callback`` 为回调模式；传 ``None`` 为轮询模式（勿在同一订阅上混用）。"""
        return self._client.on_global_state(callback=callback, queue_size=queue_size)

    def on_motion_summary(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        """订阅运动汇总状态。传 ``callback`` 为回调模式；传 ``None`` 为轮询模式。"""
        return self._client.on_motion_summary(callback=callback, queue_size=queue_size)

    def on_motion_feedback(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        """订阅执行器实时反馈（位置/速度/力矩已归一化至 URDF 方向）。"""
        return self._client.on_motion_feedback(callback=callback, queue_size=queue_size)

    def on_nav_pose(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        """订阅底盘导航位姿状态。"""
        return self._client.on_nav_pose(callback=callback, queue_size=queue_size)

    def on_fault(
        self,
        callback: Callable[[Any], None] | None = None,
        *,
        queue_size: int | None = None,
    ) -> Subscription:
        """订阅整机安全故障告警事件（``shidou/safety/fault``）。"""
        return self._client.on_fault(callback=callback, queue_size=queue_size)

    def sync_assets(
        self,
        https_port: int | None = None,
        *,
        timeout_s: float = 20.0,
    ) -> _assets.AssetSyncResult:
        """经 HTTPS ``:8443`` 同步模型资产并按 ``assets_sha256`` 本地缓存复用（须先设置 ``cache_dir``）。"""
        return self._client.sync_assets(https_port=https_port, timeout_s=timeout_s)

    # ------------------------------------------------------------------ lifecycle
    def release_control(self, group: str | None = None) -> None:
        """释放指定组或全部托管控制租约（``group=None`` 表示全部）。"""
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
        """释放全部托管租约并关闭底层连接（可重复调用）。"""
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
        self.disable_state_cache()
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
