"""Lenient JSON-to-contract mapping built on the generated ``shidou_spec`` types."""

from __future__ import annotations

import math
from dataclasses import fields as dataclass_fields, is_dataclass
from typing import Any

from shidou_spec import messages as M

_GROUP_BY_NAME = {
    "left_arm": 1,
    "right_arm": 2,
    "dual_arm": 3,
    "grippers": 4,
    "lift": 8,
    "chassis": 16,
    "whole_body": 31,
}

_SYSTEM_MODE_BY_NAME = {
    "UNSPECIFIED": M.SystemMode.SYSTEM_MODE_UNSPECIFIED,
    "INIT": M.SystemMode.SYSTEM_MODE_INIT,
    "OPERATIONAL": M.SystemMode.SYSTEM_MODE_OPERATIONAL,
    "MAINTENANCE": M.SystemMode.SYSTEM_MODE_MAINTENANCE,
    "FAULT": M.SystemMode.SYSTEM_MODE_FAULT,
    "ESTOP": M.SystemMode.SYSTEM_MODE_ESTOP,
}

_SYSTEM_MODE_STRINGS = {
    M.SystemMode.SYSTEM_MODE_UNSPECIFIED: "UNSPECIFIED",
    M.SystemMode.SYSTEM_MODE_INIT: "INIT",
    M.SystemMode.SYSTEM_MODE_OPERATIONAL: "OPERATIONAL",
    M.SystemMode.SYSTEM_MODE_MAINTENANCE: "MAINTENANCE",
    M.SystemMode.SYSTEM_MODE_FAULT: "FAULT",
    M.SystemMode.SYSTEM_MODE_ESTOP: "ESTOP",
}

_SYSTEM_HEALTH_BY_NAME = {
    "UNSPECIFIED": M.SystemHealth.SYSTEM_HEALTH_UNSPECIFIED,
    "ESTOP": M.SystemHealth.SYSTEM_HEALTH_ESTOP,
    "FAULT": M.SystemHealth.SYSTEM_HEALTH_FAULT,
    "SAFE_STOP": M.SystemHealth.SYSTEM_HEALTH_SAFE_STOP,
    "UPDATING": M.SystemHealth.SYSTEM_HEALTH_UPDATING,
    "MAINTENANCE": M.SystemHealth.SYSTEM_HEALTH_MAINTENANCE,
    "DEGRADED": M.SystemHealth.SYSTEM_HEALTH_DEGRADED,
    "ACTIVE": M.SystemHealth.SYSTEM_HEALTH_ACTIVE,
    "READY": M.SystemHealth.SYSTEM_HEALTH_READY,
    "BOOTING": M.SystemHealth.SYSTEM_HEALTH_BOOTING,
}

_ACTUATOR_STATE_BY_NAME = {
    "UNSPECIFIED": M.ActuatorState.ACTUATOR_STATE_UNSPECIFIED,
    "DISABLED": M.ActuatorState.ACTUATOR_STATE_DISABLED,
    "ENABLING": M.ActuatorState.ACTUATOR_STATE_ENABLING,
    "ENABLED": M.ActuatorState.ACTUATOR_STATE_ENABLED,
    "DISABLING": M.ActuatorState.ACTUATOR_STATE_DISABLING,
    "FAULT": M.ActuatorState.ACTUATOR_STATE_FAULT,
    "COMM_LOST": M.ActuatorState.ACTUATOR_STATE_COMM_LOST,
}

_CONTROL_MODE_BY_NAME = {
    "UNSPECIFIED": M.ControlMode.CONTROL_MODE_UNSPECIFIED,
    "MIT": M.ControlMode.CONTROL_MODE_MIT,
    "CSP": M.ControlMode.CONTROL_MODE_CSP,
    "PP": M.ControlMode.CONTROL_MODE_PP,
    "VEL": M.ControlMode.CONTROL_MODE_VEL,
    "ZERO_TORQUE": M.ControlMode.CONTROL_MODE_ZERO_TORQUE,
    "DAMPING": M.ControlMode.CONTROL_MODE_DAMPING,
}


def group_mask_from_name(name: str) -> int:
    key = str(name).strip().lower()
    if key not in _GROUP_BY_NAME:
        raise ValueError(f"unknown actuator group: {name!r}")
    return _GROUP_BY_NAME[key]


def group_name_from_mask(mask: int) -> str:
    for name, bit in _GROUP_BY_NAME.items():
        if bit == int(mask):
            return name
    return "whole_body" if int(mask) == 31 else f"mask_{int(mask)}"


def group_names_from_mask(mask: int) -> list[str]:
    value = int(mask)
    if value <= 0:
        return []
    names = [name for name, bit in _GROUP_BY_NAME.items() if bit not in (3, 31) and value & bit]
    return names


def parse_control_mode(value: Any) -> M.ControlMode:
    return _parse_control_mode(value)


def control_mode_value(value: Any) -> int:
    return int(_parse_control_mode(value))


const_GROUP_JOINT_NAMES = {
    "left_arm": [f"left_arm_joint_{index}" for index in range(1, 8)],
    "right_arm": [f"right_arm_joint_{index}" for index in range(1, 8)],
    "dual_arm": [f"left_arm_joint_{index}" for index in range(1, 8)]
    + [f"right_arm_joint_{index}" for index in range(1, 8)],
    "grippers": ["left_gripper_joint", "right_gripper_joint"],
    "lift": ["lift_joint"],
    "chassis": ["chassis_left_wheel_joint", "chassis_right_wheel_joint"],
}


def joint_names_for_group(group: str) -> list[str]:
    return list(const_GROUP_JOINT_NAMES.get(str(group).strip().lower(), []))


def _parse_group_state(value: Any) -> M.GroupState:
    if isinstance(value, M.GroupState):
        return value
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith("GROUP_STATE_"):
            key = key[len("GROUP_STATE_") :]
        names = {
            "UNSPECIFIED": M.GroupState.GROUP_STATE_UNSPECIFIED,
            "DISABLED": M.GroupState.GROUP_STATE_DISABLED,
            "ENABLING": M.GroupState.GROUP_STATE_ENABLING,
            "HOLD": M.GroupState.GROUP_STATE_HOLD,
            "RUNNING": M.GroupState.GROUP_STATE_RUNNING,
            "STOPPING": M.GroupState.GROUP_STATE_STOPPING,
            "GROUP_FAULT": M.GroupState.GROUP_STATE_GROUP_FAULT,
        }
        return names.get(key, M.GroupState.GROUP_STATE_UNSPECIFIED)
    try:
        return M.GroupState(int(value))
    except (TypeError, ValueError):
        return M.GroupState.GROUP_STATE_UNSPECIFIED


def parse_system_mode(value: Any) -> M.SystemMode:
    if isinstance(value, M.SystemMode):
        return value
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith("SYSTEM_MODE_"):
            key = key[len("SYSTEM_MODE_") :]
        return _SYSTEM_MODE_BY_NAME.get(key, M.SystemMode.SYSTEM_MODE_UNSPECIFIED)
    try:
        return M.SystemMode(int(value))
    except (TypeError, ValueError):
        return M.SystemMode.SYSTEM_MODE_UNSPECIFIED


_SYSTEM_HEALTH_STRINGS = {
    M.SystemHealth.SYSTEM_HEALTH_UNSPECIFIED: "UNSPECIFIED",
    M.SystemHealth.SYSTEM_HEALTH_ESTOP: "ESTOP",
    M.SystemHealth.SYSTEM_HEALTH_FAULT: "FAULT",
    M.SystemHealth.SYSTEM_HEALTH_SAFE_STOP: "SAFE_STOP",
    M.SystemHealth.SYSTEM_HEALTH_UPDATING: "UPDATING",
    M.SystemHealth.SYSTEM_HEALTH_MAINTENANCE: "MAINTENANCE",
    M.SystemHealth.SYSTEM_HEALTH_DEGRADED: "DEGRADED",
    M.SystemHealth.SYSTEM_HEALTH_ACTIVE: "ACTIVE",
    M.SystemHealth.SYSTEM_HEALTH_READY: "READY",
    M.SystemHealth.SYSTEM_HEALTH_BOOTING: "BOOTING",
}

_GROUP_STATE_STRINGS = {
    M.GroupState.GROUP_STATE_UNSPECIFIED: "UNSPECIFIED",
    M.GroupState.GROUP_STATE_DISABLED: "DISABLED",
    M.GroupState.GROUP_STATE_ENABLING: "ENABLING",
    M.GroupState.GROUP_STATE_HOLD: "HOLD",
    M.GroupState.GROUP_STATE_RUNNING: "RUNNING",
    M.GroupState.GROUP_STATE_STOPPING: "STOPPING",
    M.GroupState.GROUP_STATE_GROUP_FAULT: "GROUP_FAULT",
}

_CONTROL_MODE_STRINGS = {
    M.ControlMode.CONTROL_MODE_UNSPECIFIED: "UNSPECIFIED",
    M.ControlMode.CONTROL_MODE_MIT: "MIT",
    M.ControlMode.CONTROL_MODE_CSP: "CSP",
    M.ControlMode.CONTROL_MODE_PP: "PP",
    M.ControlMode.CONTROL_MODE_VEL: "VEL",
    M.ControlMode.CONTROL_MODE_ZERO_TORQUE: "ZERO_TORQUE",
    M.ControlMode.CONTROL_MODE_DAMPING: "DAMPING",
}


def system_mode_name(value: Any) -> str:
    return _SYSTEM_MODE_STRINGS.get(parse_system_mode(value), "UNSPECIFIED")


def system_health_name(value: Any) -> str:
    return _SYSTEM_HEALTH_STRINGS.get(parse_system_health(value), "UNSPECIFIED")


def group_state_name(value: Any) -> str:
    return _GROUP_STATE_STRINGS.get(_parse_group_state(value), "UNSPECIFIED")


def control_mode_name(value: Any) -> str:
    return _CONTROL_MODE_STRINGS.get(_parse_control_mode(value), "UNSPECIFIED")


def parse_system_health(value: Any) -> M.SystemHealth:
    if isinstance(value, M.SystemHealth):
        return value
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith("SYSTEM_HEALTH_"):
            key = key[len("SYSTEM_HEALTH_") :]
        return _SYSTEM_HEALTH_BY_NAME.get(key, M.SystemHealth.SYSTEM_HEALTH_UNSPECIFIED)
    try:
        return M.SystemHealth(int(value))
    except (TypeError, ValueError):
        return M.SystemHealth.SYSTEM_HEALTH_UNSPECIFIED


def derive_system_health(mode: M.SystemMode, estop_latched: bool, motion_enabled: bool) -> M.SystemHealth:
    if estop_latched or mode == M.SystemMode.SYSTEM_MODE_ESTOP:
        return M.SystemHealth.SYSTEM_HEALTH_ESTOP
    if mode == M.SystemMode.SYSTEM_MODE_FAULT:
        return M.SystemHealth.SYSTEM_HEALTH_FAULT
    if mode == M.SystemMode.SYSTEM_MODE_MAINTENANCE:
        return M.SystemHealth.SYSTEM_HEALTH_MAINTENANCE
    if mode == M.SystemMode.SYSTEM_MODE_OPERATIONAL:
        return M.SystemHealth.SYSTEM_HEALTH_ACTIVE if motion_enabled else M.SystemHealth.SYSTEM_HEALTH_READY
    if mode == M.SystemMode.SYSTEM_MODE_INIT:
        return M.SystemHealth.SYSTEM_HEALTH_READY
    return M.SystemHealth.SYSTEM_HEALTH_UNSPECIFIED


def _parse_control_mode(value: Any) -> M.ControlMode:
    if isinstance(value, M.ControlMode):
        return value
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith("CONTROL_MODE_"):
            key = key[len("CONTROL_MODE_") :]
        return _CONTROL_MODE_BY_NAME.get(key, M.ControlMode.CONTROL_MODE_UNSPECIFIED)
    try:
        return M.ControlMode(int(value))
    except (TypeError, ValueError):
        return M.ControlMode.CONTROL_MODE_UNSPECIFIED


def _parse_actuator_state(value: Any) -> M.ActuatorState:
    if isinstance(value, M.ActuatorState):
        return value
    if isinstance(value, str):
        key = value.strip().upper()
        if key.startswith("ACTUATOR_STATE_"):
            key = key[len("ACTUATOR_STATE_") :]
        return _ACTUATOR_STATE_BY_NAME.get(key, M.ActuatorState.ACTUATOR_STATE_UNSPECIFIED)
    try:
        return M.ActuatorState(int(value))
    except (TypeError, ValueError):
        return M.ActuatorState.ACTUATOR_STATE_UNSPECIFIED


def _int(value: Any, default: int = 0) -> int:
    try:
        if value is None or isinstance(value, bool):
            return default
        return int(value)
    except (TypeError, ValueError):
        return default


def _float(value: Any, default: float = 0.0) -> float:
    try:
        if value is None or isinstance(value, bool):
            return default
        result = float(value)
        if math.isnan(result) or math.isinf(result):
            return default
        return result
    except (TypeError, ValueError):
        return default


def _bool(value: Any, default: bool = False) -> bool:
    return bool(value) if value is not None else default


def _str(value: Any, default: str = "") -> str:
    return value if isinstance(value, str) else default


def _int_list(value: Any) -> list[int]:
    if not isinstance(value, (list, tuple)):
        return []
    return [_int(item) for item in value]


def _float_list(value: Any) -> list[float]:
    if not isinstance(value, (list, tuple)):
        return []
    return [_float(item) for item in value]


def _str_list(value: Any) -> list[str]:
    if not isinstance(value, (list, tuple)):
        return []
    return [item for item in value if isinstance(item, str)]


def parse_rotation(value: Any) -> M.Quaternion:
    if isinstance(value, dict):
        if "w" in value or "x" in value:
            return M.Quaternion(
                x=_float(value.get("x")),
                y=_float(value.get("y")),
                z=_float(value.get("z")),
                w=_float(value.get("w"), 1.0),
            )
        yaw = _float(value.get("yaw"))
        return yaw_quaternion(yaw)
    if isinstance(value, (list, tuple)) and len(value) >= 4:
        return M.Quaternion(x=_float(value[0]), y=_float(value[1]), z=_float(value[2]), w=_float(value[3], 1.0))
    return M.Quaternion(w=1.0)


def yaw_quaternion(yaw: float) -> M.Quaternion:
    half = yaw * 0.5
    return M.Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))


def motion_summary_from_payload(
    payload: Any,
    *,
    hello: Any = None,
    event: Any = None,
) -> M.MotionSummary:
    data = payload if isinstance(payload, dict) else {}
    ts = _int(data.get("ts_mono_ns", data.get("mono_time_ns", getattr(event, "ts_mono_ns", 0))))
    mode = parse_system_mode(data.get("system_mode"))
    groups: list[M.MotionGroupStatus] = []
    raw_groups = data.get("groups")
    if isinstance(raw_groups, list):
        for item in raw_groups:
            if not isinstance(item, dict):
                continue
            groups.append(
                M.MotionGroupStatus(
                    group_bit=_int(item.get("group_bit")),
                    group_name=_str(item.get("group_name")),
                    state=_parse_group_state(item.get("state")),
                    active_mode=_parse_control_mode(item.get("active_mode")),
                    active_fault_code=_int(item.get("active_fault_code")),
                    active_fault_short=_str(item.get("active_fault_short")),
                )
            )
    joints: list[M.ActuatorFeedbackItem] = []
    raw_joints = data.get("joints")
    if isinstance(raw_joints, list):
        for item in raw_joints:
            if not isinstance(item, dict):
                continue
            joints.append(
                M.ActuatorFeedbackItem(
                    motor_id=_int(item.get("motor_id")),
                    joint_name=_str(item.get("joint_name")),
                    group_bit=_int(item.get("group_bit")),
                    state=_parse_actuator_state(item.get("state")),
                    active_mode=_parse_control_mode(item.get("active_mode")),
                    position=_float(item.get("position")),
                    velocity=_float(item.get("velocity")),
                    torque=_float(item.get("torque")),
                    motor_raw_position=_float(item.get("motor_raw_position")),
                    temp_winding_c=_float(item.get("temp_winding_c")),
                    temp_driver_c=_float(item.get("temp_driver_c")),
                    bus_voltage_v=_float(item.get("bus_voltage_v")),
                    raw_vendor_fault=_int(item.get("raw_vendor_fault")),
                    unexpected_disable=_bool(item.get("unexpected_disable")),
                    drive_reboot_detected=_bool(item.get("drive_reboot_detected")),
                )
            )
    return M.MotionSummary(
        mono_time_ns=ts,
        system_mode=mode,
        maint_submode=M.MaintenanceSubmode.MAINTENANCE_SUBMODE_UNSPECIFIED,
        calibration_state=M.CalibrationState.CALIBRATION_STATE_UNSPECIFIED,
        park_before_disable=_bool(data.get("park_before_disable")),
        groups=groups,
        joints=joints,
    )


def global_state_from_payload(
    payload: Any,
    *,
    hello: Any = None,
    event: Any = None,
) -> M.RobotGlobalState:
    raw = payload if isinstance(payload, dict) else {}
    nested = raw.get("state")
    data = nested if isinstance(nested, dict) else raw
    motion_data = data.get("motion") if isinstance(data.get("motion"), dict) else None
    power_data = data.get("power") if isinstance(data.get("power"), dict) else data
    power_sources = (power_data,) if power_data is data else (power_data, data)

    def power_field(*keys: str) -> Any:
        for source in power_sources:
            for key in keys:
                value = source.get(key)
                if value is not None:
                    return value
        return None

    ts = _int(data.get("ts_mono_ns", data.get("mono_time_ns", getattr(event, "ts_mono_ns", 0))))
    wall = _int(data.get("wall_time_ns", 0))
    sn = _str(data.get("sn")) or _str(getattr(hello, "sn", ""))
    mode = parse_system_mode(
        data.get("system_mode")
        if data.get("system_mode") is not None
        else (motion_data.get("system_mode") if motion_data is not None else None)
    )
    estop = _bool(
        data.get("estop_latched"),
        _bool(power_data.get("estop_hw_asserted"), False),
    )
    motion_enabled = _bool(data.get("motion_enabled"), False)
    if motion_data is not None and "motion_enabled" not in data:
        raw_groups = motion_data.get("groups")
        if isinstance(raw_groups, list):
            motion_enabled = any(
                isinstance(group, dict)
                and str(group.get("state", "")).strip().upper().removeprefix("GROUP_STATE_")
                in ("ENABLING", "HOLD", "RUNNING", "STOPPING")
                for group in raw_groups
            )
    health_value = data.get("system_health")
    if health_value is not None:
        health = parse_system_health(health_value)
    else:
        health = derive_system_health(mode, estop, motion_enabled)
    if motion_data is not None:
        motion = motion_summary_from_payload(motion_data, hello=hello, event=event)
        if motion.mono_time_ns == 0:
            motion.mono_time_ns = ts
    else:
        motion = M.MotionSummary(mono_time_ns=ts, system_mode=mode)
    power = M.PowerStatus(
        mono_time_ns=ts,
        power_source=_str(power_field("power_source")),
        battery_present=_bool(power_field("battery_present")),
        bus_voltage_v=_float(power_field("bus_voltage_v", "voltage_v")),
        bus_current_a=_float(power_field("bus_current_a", "current_a")),
        soc_pct=power_field("soc_pct", "battery_pct"),
        battery_temp_c=power_field("battery_temp_c"),
        estop_hw_asserted=_bool(power_field("estop_hw_asserted"), estop),
    )
    return M.RobotGlobalState(
        mono_time_ns=ts,
        wall_time_ns=wall,
        sn=sn,
        alias=_str(data.get("alias")),
        hardware_sku=_str(data.get("hardware_sku")),
        system_health=health,
        active_summary_zh=_str(data.get("active_summary_zh")),
        motion=motion,
        power=power,
        var_disk_used_pct=_float(data.get("var_disk_used_pct"), 0.0),
        mem_used_mb=_float(data.get("mem_used_mb"), 0.0),
        mem_total_mb=_float(data.get("mem_total_mb"), 0.0),
    )


def nav_pose_from_payload(
    payload: Any,
    *,
    hello: Any = None,
    event: Any = None,
) -> M.NavPoseState:
    data = payload if isinstance(payload, dict) else {}
    ts = _int(data.get("ts_mono_ns", data.get("mono_time_ns", getattr(event, "ts_mono_ns", 0))))
    x = _float(data.get("x"))
    y = _float(data.get("y"))
    yaw = _float(data.get("yaw"))
    if isinstance(data.get("pose_3d"), dict):
        raw_pose = data["pose_3d"]
        raw_pos = raw_pose.get("position") if isinstance(raw_pose.get("position"), dict) else {}
        pose = M.Pose(
            position=M.Vector3(x=_float(raw_pos.get("x")), y=_float(raw_pos.get("y")), z=_float(raw_pos.get("z"))),
            orientation=parse_rotation(raw_pose.get("orientation")),
        )
    else:
        pose = M.Pose(position=M.Vector3(x=x, y=y, z=_float(data.get("z"))), orientation=yaw_quaternion(yaw))
    velocity = None
    raw_vel = data.get("velocity_body")
    if isinstance(raw_vel, dict):
        raw_linear = raw_vel.get("linear") if isinstance(raw_vel.get("linear"), dict) else {}
        raw_angular = raw_vel.get("angular") if isinstance(raw_vel.get("angular"), dict) else {}
        velocity = M.Twist(
            linear=M.Vector3(
                x=_float(raw_linear.get("x")),
                y=_float(raw_linear.get("y")),
                z=_float(raw_linear.get("z")),
            ),
            angular=M.Vector3(
                x=_float(raw_angular.get("x")),
                y=_float(raw_angular.get("y")),
                z=_float(raw_angular.get("z")),
            ),
        )
    return M.NavPoseState(
        mono_time_ns=ts,
        map_frame=_str(data.get("frame_id", data.get("map_frame"))),
        pose_3d=pose,
        velocity_body=velocity,
        relocalized=_bool(data.get("relocalized")),
        localization_score=_float(data.get("localization_score")),
    )


def actuator_feedback_from_payload(
    payload: Any,
    *,
    hello: Any = None,
    event: Any = None,
) -> M.ActuatorFeedback:
    data = payload if isinstance(payload, dict) else {}
    ts = _int(data.get("ts_mono_ns", data.get("mono_time_ns", getattr(event, "ts_mono_ns", 0))))
    raw_items = data.get("items")
    if not isinstance(raw_items, list):
        raw_items = data.get("joints") if isinstance(data.get("joints"), list) else data.get("actuators")
    items: list[M.ActuatorFeedbackItem] = []
    if isinstance(raw_items, list):
        for index, item in enumerate(raw_items):
            if not isinstance(item, dict):
                continue
            items.append(
                M.ActuatorFeedbackItem(
                    motor_id=_int(item.get("motor_id"), index + 1),
                    joint_name=_str(item.get("joint_name")),
                    group_bit=_int(item.get("group_bit")),
                    state=_parse_actuator_state(item.get("state")),
                    active_mode=_parse_control_mode(item.get("active_mode")),
                    position=_float(item.get("position")),
                    velocity=_float(item.get("velocity")),
                    torque=_float(item.get("torque")),
                    motor_raw_position=_float(item.get("motor_raw_position")),
                    temp_winding_c=_float(item.get("temp_winding_c")),
                    temp_driver_c=_float(item.get("temp_driver_c")),
                    bus_voltage_v=_float(item.get("bus_voltage_v")),
                    raw_vendor_fault=_int(item.get("raw_vendor_fault")),
                    unexpected_disable=_bool(item.get("unexpected_disable")),
                    drive_reboot_detected=_bool(item.get("drive_reboot_detected")),
                )
            )
    return M.ActuatorFeedback(
        mono_time_ns=ts,
        tick_seq=_int(data.get("tick_seq")),
        system_mode=parse_system_mode(data.get("system_mode")),
        maint_submode=M.MaintenanceSubmode.MAINTENANCE_SUBMODE_UNSPECIFIED,
        items=items,
    )


# ---------------------------------------------------------------------------
# Outbound message mapping (generated dataclasses or plain dicts)
# ---------------------------------------------------------------------------


def _read(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, dict):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _vector3_to_wire(value: Any) -> dict[str, float] | None:
    if value is None:
        return None
    return {
        "x": _float(_read(value, "x")),
        "y": _float(_read(value, "y")),
        "z": _float(_read(value, "z")),
    }


def _quaternion_to_wire(value: Any) -> dict[str, float] | None:
    if value is None:
        return None
    return {
        "x": _float(_read(value, "x")),
        "y": _float(_read(value, "y")),
        "z": _float(_read(value, "z")),
        "w": _float(_read(value, "w"), 1.0),
    }


def pose_to_wire(value: Any) -> dict[str, Any] | None:
    if value is None:
        return None
    if isinstance(value, dict):
        out: dict[str, Any] = {}
        pos = value.get("position")
        if pos is not None:
            out["position"] = _vector3_to_wire(pos)
        ori = value.get("orientation")
        if ori is not None:
            out["orientation"] = _quaternion_to_wire(ori)
        return out
    return {
        "position": _vector3_to_wire(_read(value, "position")),
        "orientation": _quaternion_to_wire(_read(value, "orientation")),
    }


def twist_to_wire(value: Any) -> dict[str, Any] | None:
    if value is None:
        return None
    return {
        "linear": _vector3_to_wire(_read(value, "linear")),
        "angular": _vector3_to_wire(_read(value, "angular")),
    }


def joint_angle_target_to_wire(target: Any, *, sequence: int, sender_mono_ns: int) -> dict[str, Any]:
    out: dict[str, Any] = {
        "sequence": _int(_read(target, "sequence", 0), sequence) or sequence,
        "sender_mono_ns": _int(_read(target, "sender_mono_ns", 0)) or sender_mono_ns,
        "planning_group": _str(_read(target, "planning_group", "")),
        "joint_names": _str_list(_read(target, "joint_names", [])),
        "positions": _float_list(_read(target, "positions", [])),
        "max_vel": _float_list(_read(target, "max_vel", [])),
        "max_accel": _float_list(_read(target, "max_accel", [])),
        "duration_sec": _float(_read(target, "duration_sec", 0.0)),
    }
    for key in ("velocities", "effort_ff", "kp", "kd", "max_torque"):
        vals = _float_list(_read(target, key, []))
        if vals:
            out[key] = vals
    grav = _read(target, "gravity_comp", None)
    if grav is not None:
        out["gravity_comp"] = bool(grav)
    return out


def control_mode_label(value: Any) -> str:
    mode = _parse_control_mode(value)
    name = getattr(mode, "name", "")
    if isinstance(name, str) and name.startswith("CONTROL_MODE_"):
        return name[len("CONTROL_MODE_") :]
    return "UNSPECIFIED"


def actuator_target_to_wire(item: Any) -> dict[str, Any]:
    if hasattr(item, "to_wire") and callable(item.to_wire):
        return dict(item.to_wire())
    if isinstance(item, dict):
        return dict(item)
    raise TypeError("actuator target must be a typed target object or dict")


def capabilities_from_payload(payload: Any) -> Any:
    from .targets import Capabilities, GroupCapability, JointCapability

    data = payload if isinstance(payload, dict) else {}
    raw_groups = data.get("groups")
    groups: list[GroupCapability] = []
    if isinstance(raw_groups, list):
        for g in raw_groups:
            if not isinstance(g, dict):
                continue
            raw_joints = g.get("joints")
            joints: list[JointCapability] = []
            if isinstance(raw_joints, list):
                for j in raw_joints:
                    if not isinstance(j, dict):
                        continue
                    joints.append(
                        JointCapability(
                            motor_id=_int(j.get("motor_id")),
                            joint_name=_str(j.get("joint_name")),
                            group_name=_str(j.get("group_name")),
                            driver=_str(j.get("driver")),
                            has_brake=_bool(j.get("has_brake")),
                            continuous=_bool(j.get("continuous")),
                            soft_lower=_float(j.get("soft_lower")),
                            soft_upper=_float(j.get("soft_upper")),
                            max_vel=_float(j.get("max_vel")),
                            max_torque=_float(j.get("max_torque")),
                            default_accel=_float(j.get("default_accel")),
                            default_mit_kp=_float(j.get("default_mit_kp")),
                            default_mit_kd=_float(j.get("default_mit_kd")),
                            mit_kp_max=_float(j.get("mit_kp_max")),
                            mit_kd_max=_float(j.get("mit_kd_max")),
                        )
                    )
            sup_raw = g.get("supported_modes")
            bmp_raw = g.get("bumpless_modes")
            sup = tuple(control_mode_label(m) for m in sup_raw) if isinstance(sup_raw, list) else ()
            bmp = tuple(control_mode_label(m) for m in bmp_raw) if isinstance(bmp_raw, list) else ()
            groups.append(
                GroupCapability(
                    group_bit=_int(g.get("group_bit")),
                    group_name=_str(g.get("group_name")),
                    default_mode=control_mode_label(g.get("default_mode")),
                    supported_modes=sup,
                    bumpless_modes=bmp,
                    has_brake=_bool(g.get("has_brake")),
                    joints=tuple(joints),
                )
            )
    return Capabilities(
        model_code=_str(data.get("model_code")),
        variant=_str(data.get("variant")),
        groups=tuple(groups),
    )


def cartesian_target_to_wire(target: Any, *, sequence: int, sender_mono_ns: int) -> dict[str, Any]:
    return {
        "sequence": _int(_read(target, "sequence", 0), sequence) or sequence,
        "sender_mono_ns": _int(_read(target, "sender_mono_ns", 0)) or sender_mono_ns,
        "planning_group": _str(_read(target, "planning_group", "")),
        "base_frame": _str(_read(target, "base_frame", "")),
        "ee_frame": _str(_read(target, "ee_frame", "")),
        "target_pose": pose_to_wire(_read(target, "target_pose")),
        "feedforward_vel": twist_to_wire(_read(target, "feedforward_vel")),
        "velocity_scale": _float(_read(target, "velocity_scale", 0.0)),
    }


def move_preset_to_wire(request: Any) -> dict[str, Any]:
    return {
        "planning_group": _str(_read(request, "planning_group", "")),
        "preset_name": _str(_read(request, "preset_name", "")),
        "velocity_scale": _float(_read(request, "velocity_scale", 0.0)),
    }


def set_gripper_to_wire(request: Any) -> dict[str, Any]:
    return {
        "side": _str(_read(request, "side", "")),
        "position": _float(_read(request, "position", 0.0)),
        "max_effort": _float(_read(request, "max_effort", 0.0)),
        "max_vel": _float(_read(request, "max_vel", 0.0)),
    }


def set_lift_to_wire(request: Any) -> dict[str, Any]:
    return {
        "height_m": _float(_read(request, "height_m", 0.0)),
        "max_vel_mps": _float(_read(request, "max_vel_mps", 0.0)),
    }


def set_chassis_vel_to_wire(request: Any) -> dict[str, Any]:
    return {
        "linear_x_mps": _float(_read(request, "linear_x_mps", 0.0)),
        "angular_z_rps": _float(_read(request, "angular_z_rps", 0.0)),
        "hold_ms": _int(_read(request, "hold_ms", 0)),
    }


def cartesian_move_single_to_wire(request: Any) -> dict[str, Any]:
    return {
        "planning_group": _str(_read(request, "planning_group", "")),
        "base_frame": _str(_read(request, "base_frame", "")),
        "ee_frame": _str(_read(request, "ee_frame", "")),
        "target_pose": pose_to_wire(_read(request, "target_pose")),
        "motion_type": _str(_read(request, "motion_type", "")),
        "velocity_scale": _float(_read(request, "velocity_scale", 0.0)),
        "accel_scale": _float(_read(request, "accel_scale", 0.0)),
        "check_env_collision": _bool(_read(request, "check_env_collision", False)),
    }


def _waypoint_pose(waypoint: Any) -> Any:
    if isinstance(waypoint, dict):
        if "pose" in waypoint:
            return waypoint.get("pose")
        if "position" in waypoint or "orientation" in waypoint:
            return waypoint
        return None
    pose = getattr(waypoint, "pose", None)
    if pose is None and (
        hasattr(waypoint, "position") or hasattr(waypoint, "orientation")
    ):
        return waypoint
    return pose


def cartesian_move_multi_to_wire(request: Any) -> dict[str, Any]:
    raw_waypoints = _read(request, "waypoints", [])
    waypoints: list[dict[str, Any]] = []
    if isinstance(raw_waypoints, (list, tuple)):
        for waypoint in raw_waypoints:
            waypoints.append(
                {
                    "pose": pose_to_wire(_waypoint_pose(waypoint)),
                    "blend_radius_m": _float(_read(waypoint, "blend_radius_m", 0.0)),
                    "velocity_scale": _float(_read(waypoint, "velocity_scale", 0.0)),
                }
            )
    return {
        "planning_group": _str(_read(request, "planning_group", "")),
        "base_frame": _str(_read(request, "base_frame", "")),
        "ee_frame": _str(_read(request, "ee_frame", "")),
        "waypoints": waypoints,
        "accel_scale": _float(_read(request, "accel_scale", 0.0)),
        "jerk_scale": _float(_read(request, "jerk_scale", 0.0)),
        "check_env_collision": _bool(_read(request, "check_env_collision", False)),
    }


def dataclass_to_dict(obj: Any) -> Any:
    if is_dataclass(obj):
        return {field.name: dataclass_to_dict(getattr(obj, field.name)) for field in dataclass_fields(obj)}
    if isinstance(obj, (list, tuple)):
        return [dataclass_to_dict(item) for item in obj]
    if hasattr(obj, "value") and isinstance(obj.value, int):
        return int(obj.value)
    return obj
