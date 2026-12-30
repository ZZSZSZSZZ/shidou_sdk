#!/usr/bin/env python3
"""06_robot_motion — 使用高层 Robot 门面安全微动机械臂单关节（推荐业务层写法）。

适用场景：
    绝大多数上层应用推荐直接参考本例的高层 Robot 对象接口：
    无需手动申请/续租/释放租约，也无需拼装底层 RPC JSON；
    只需检查预检状态 -> arm.enable() -> arm.move_joints() -> 轮询 action_id -> safe_disable()。
    如果需要 50 Hz 高频直控单电机或自定义租约作用域，请改看 07_lease_actuators.py。

安全说明：
    - 默认空跑（dry run）：仅以只读方式做预检并打印即将使用的模式，不会使能或运动。
    - 传入 --allow-motion 后才会真正使能并往返微动首关节（start -> start±delta -> start，
      默认 0.03 rad ≈ 1.7°，上限 0.2 rad），自动在软限位 [soft_lower, soft_upper] 内反向/钳位避免撞限位。
    - 运行真机前请确认工作空间无人、无遮挡，急停开关在手边。
    - 无论成功或异常，finally 都会优先执行 safe_disable()（先阻尼缓降再失能，保护无抱闸手臂）、
      释放租约并关闭连接。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 先空跑做只读预检（安全，不动电机）
    python sdk/python/examples/06_robot_motion.py gateway.local

    # 2. 确认周边安全后，微动右臂首关节 0.03 rad
    python sdk/python/examples/06_robot_motion.py gateway.local --group right_arm --delta 0.03 --allow-motion

退出码：
    0 = 成功 / 空跑 / 跳过（组不存在或处于故障/急停态）；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import sys
import time

from shidou_sdk import Robot, SdkError, system_health_name, system_mode_name

MAX_DELTA_RAD = 0.2
POSITION_MODES = ("CSP", "MIT", "PP")
TERMINAL_ACTION_STATES = frozenset({"SUCCEEDED", "DONE", "FAILED", "CANCELED", "CANCELLED", "ABORTED"})


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def delta_radians(text: str) -> float:
    value = float(text)
    if not (0.0 < value <= MAX_DELTA_RAD):
        raise argparse.ArgumentTypeError(f"delta must be in (0, {MAX_DELTA_RAD}]")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="使用高层 Robot 接口将指定手臂的首关节微动一小段距离（默认空跑，不运动）。",
        epilog=(
            "使用示例：\n"
            "  # 仅做预检（默认安全空跑）\n"
            "  python sdk/python/examples/06_robot_motion.py gateway.local\n"
            "  # 真实执行：右臂首关节微动 0.03 rad\n"
            "  python sdk/python/examples/06_robot_motion.py gateway.local --group right_arm --delta 0.03 --allow-motion\n"
            "\n"
            "退出码：0=成功/空跑/跳过，2=参数错误，1=SDK/运行错误"
        ),
    )
    parser.add_argument(
        "host",
        nargs="?",
        default="127.0.0.1",
        help="网关主机名或 IP（默认：127.0.0.1）",
    )
    parser.add_argument(
        "--port",
        type=port_number,
        default=7443,
        help="网关控制面 TLS 端口，范围 1..65535（默认：7443）",
    )
    parser.add_argument(
        "--group",
        choices=("left_arm", "right_arm", "dual_arm"),
        default="left_arm",
        help="目标手臂组：left_arm、right_arm 或 dual_arm（默认：left_arm）",
    )
    parser.add_argument(
        "--delta",
        type=delta_radians,
        default=0.03,
        help="首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认：0.03，约 1.7°）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="确认周边安全后真正使能并移动手臂（不传则仅空跑预检）",
    )
    return parser.parse_args()


def select_mode(group) -> str | None:
    # 优先采用设备声明的 default_mode，若不支持位置类控制则按 CSP/MIT/PP 顺序兜底选择。
    default_mode = str(group.default_mode).upper()
    if default_mode in POSITION_MODES and default_mode in group.supported_modes:
        return default_mode
    for candidate in POSITION_MODES:
        if candidate in group.supported_modes:
            return candidate
    return None


def wait_for_action(robot: Robot, action_id: str, timeout_s: float = 5.0) -> None:
    # move_joints() 返回异步 action_id；轮询直到终态或超时，防止无限等待。
    if not action_id:
        print("Action id not returned (simulated/sync); waiting 0.5 s")
        time.sleep(0.5)
        return
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        res = robot.action_status(action_id)
        state = str(res.data.get("state", "")).strip().upper()
        if state in TERMINAL_ACTION_STATES:
            print(f"Action {action_id} finished: state={state}")
            return
        time.sleep(0.1)
    print(f"Action {action_id} wait timed out after {timeout_s:.1f} s")


def cleanup(robot: Robot, group_name: str, group_cap) -> None:
    # 安全收尾顺序：失能 -> 释放控制租约 -> 关闭连接。
    # 无抱闸手臂（如 S1 灵足）且支持 DAMPING 时，safe_disable() 会先阻尼缓降避免手臂失力下坠；
    # 带抱闸手臂（has_brake=True，如 H1 EYOU PHU）disable() 会自动抱闸锁止，直接失能即可。
    try:
        arm = robot.arm(group_name)
        result = None
        if not group_cap.has_brake and "DAMPING" in group_cap.supported_modes:
            try:
                result = arm.safe_disable(1.0, 3.0)
            except Exception:
                result = None
        if result is None or not result.ok:
            result = arm.disable(immediate=False)
        print(f"Disable: ok={'true' if result.ok else 'false'}")
    except Exception as err:
        print(f"Warning: disable failed: {err}", file=sys.stderr)
    try:
        robot.release_control(group_name)
    except Exception as err:
        print(f"Warning: release failed: {err}", file=sys.stderr)
    try:
        robot.close()
    except Exception as err:
        print(f"Warning: close failed: {err}", file=sys.stderr)
    print("Connection closed")


def main() -> int:
    args = parse_args()
    robot = None
    group_cap = None
    try:
        # 未传 --allow-motion 时强制只读连接，从源头上杜绝误触发运动。
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=not args.allow_motion,
        )
        # 预检 1：确认目标执行器组存在于当前机型变体中。
        caps = robot.capabilities()
        group_cap = caps.group(args.group)
        if group_cap is None:
            print(f"Skipped: group {args.group} is not reported by the robot")
            return 0
        # 预检 2：确认整机未处于急停、故障或安全停机状态。
        state = robot.state()
        motion = state.motion
        health = system_health_name(state.system_health)
        sys_mode = system_mode_name(motion.system_mode) if motion is not None else "UNSPECIFIED"
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0
        # 预检 3：选择受支持的位置类模式（CSP / MIT / PP）。
        mode = select_mode(group_cap)
        if mode is None:
            print(f"Skipped: group {args.group} supports none of {', '.join(POSITION_MODES)}")
            return 0
        print(
            f"Preflight: group={args.group} mode={mode} "
            f"supported={', '.join(group_cap.supported_modes)} "
            f"has_brake={'true' if group_cap.has_brake else 'false'}"
        )
        if not args.allow_motion:
            print("Dry run: pass --allow-motion to enable and move the arm")
            return 0

        arm = robot.arm(args.group)
        print(f"Connected to {robot.sn} as {robot.role}")
        # 托管租约绝不会自动给电机上电，必须显式调用 enable()。
        result = arm.enable(mode)
        print(f"Enable: ok={'true' if result.ok else 'false'}")
        if not result.ok:
            return 0

        joint_caps = [joint for joint in group_cap.joints if joint.joint_name]
        if motion is None or not joint_caps:
            print("Skipped: no joint state available")
            return 0
        joint_names = [joint.joint_name for joint in joint_caps]
        positions = {item.joint_name: item.position for item in motion.joints}
        current = []
        for name in joint_names:
            if name not in positions:
                print(f"Skipped: joint {name} is missing from state")
                return 0
            current.append(positions[name])

        # 基于当前实际角度计算微幅目标：单臂微动首关节；dual_arm 同步微动左右首关节（0 与 7）。
        indices = [0, 7] if args.group == "dual_arm" and len(joint_caps) >= 14 else [0]
        targets = list(current)
        moved_desc = []
        for idx in indices:
            cap_j = joint_caps[idx]
            tgt = current[idx] + args.delta
            if not cap_j.continuous and cap_j.soft_upper > cap_j.soft_lower:
                if tgt > cap_j.soft_upper:
                    tgt = current[idx] - args.delta
                tgt = max(cap_j.soft_lower, min(cap_j.soft_upper, tgt))
            if abs(tgt - current[idx]) < 1e-9:
                print(f"Skipped: target equals current position for {joint_names[idx]}")
                return 0
            targets[idx] = tgt
            moved_desc.append(f"{joint_names[idx]}({tgt - current[idx]:+.4f} rad)")

        # 保守限速与限加速度，避免测试微动时产生过快冲击。
        max_vel = [min(j.max_vel if j.max_vel > 0 else 0.3, 0.3) for j in joint_caps]
        max_accel = [min(j.default_accel if j.default_accel > 0 else 1.0, 1.0) for j in joint_caps]
        print(f"Moving {', '.join(moved_desc)} with mode {mode}")
        move_res = arm.move_joints(
            targets,
            joint_names=joint_names,
            max_vel=max_vel,
            max_accel=max_accel,
            duration_s=1.0,
        )
        print(f"Move: ok={'true' if move_res.ok else 'false'} action_id={move_res.action_id or '-'}")
        wait_for_action(robot, move_res.action_id)
        if move_res.ok:
            print(f"Returning {', '.join(joint_names[i] for i in indices)} to start position")
            return_res = arm.move_joints(
                current,
                joint_names=joint_names,
                max_vel=max_vel,
                max_accel=max_accel,
                duration_s=1.0,
            )
            print(
                f"Return: ok={'true' if return_res.ok else 'false'} "
                f"action_id={return_res.action_id or '-'}"
            )
            wait_for_action(robot, return_res.action_id)
        status = arm.status()
        print(
            f"Status: state={status.state} active_mode={status.active_mode} "
            f"fault_code={status.fault_code}"
        )
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            if args.allow_motion and group_cap is not None:
                cleanup(robot, args.group, group_cap)
            else:
                try:
                    robot.close()
                except Exception as err:
                    print(f"Warning: close failed: {err}", file=sys.stderr)
                print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
