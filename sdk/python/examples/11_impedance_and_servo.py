#!/usr/bin/env python3
"""11_impedance_and_servo — 柔顺阻抗流式控制、笛卡尔伺服与多路点轨迹示例。

适用场景：
    在高层 Robot 门面下演示三种常用进阶运动能力（通过 --mode 切换）：
    - joints（默认）：使用 set_impedance() 设置会话级 MIT 刚度/阻尼与重力补偿，
      以 50 Hz（20 ms）调用 stream_joints() 往返余弦平滑微动首关节（去 → 回原位），结束后 clear_impedance()。
    - servo：进入笛卡尔实时伺服（enter_servo），以 20 Hz（50 ms）连续刷新末端微幅轨迹，
      适合遥操作或视觉伺服追踪。
    - waypoints：下发带融合半径的多路点笛卡尔轨迹（move_waypoints），
      并查询 active_actions() 与轮询 action_status()。

安全说明：
    - 默认空跑（dry run）：仅以只读方式做预检，不会使能或运动。
    - 传入 --allow-motion 后才会真正使能并运动，运行前请确认工作空间安全、急停在手边。
    - 退出或异常时按 has_brake 选择收尾方式：无抱闸手臂且支持 DAMPING 时先阻尼缓降，
      带抱闸手臂直接 disable() 自动抱闸锁止。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/11_impedance_and_servo.py gateway.local
    python sdk/python/examples/11_impedance_and_servo.py gateway.local --group right_arm --mode joints --allow-motion
    python sdk/python/examples/11_impedance_and_servo.py gateway.local --group right_arm --mode servo --allow-motion
    python sdk/python/examples/11_impedance_and_servo.py gateway.local --group right_arm --mode waypoints --allow-motion

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from shidou_sdk import Pose, Robot, SdkError, system_health_name, system_mode_name

MAX_DELTA_RAD = 0.2
JOINT_STREAM_FRAMES = 25
JOINT_STREAM_DT_S = 0.02  # 50 Hz 下发周期（20 ms）
SERVO_FRAMES = 10
SERVO_DT_S = 0.05  # 20 Hz 笛卡尔伺服刷新周期（50 ms）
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
        description="演示会话级阻抗流式关节控制、笛卡尔实时伺服与多路点融合轨迹（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/11_impedance_and_servo.py gateway.local\n"
            "  python sdk/python/examples/11_impedance_and_servo.py gateway.local --mode joints --allow-motion\n"
            "  python sdk/python/examples/11_impedance_and_servo.py gateway.local --mode servo --allow-motion\n"
            "  python sdk/python/examples/11_impedance_and_servo.py gateway.local --mode waypoints --allow-motion\n"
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
        choices=("left_arm", "right_arm"),
        default="left_arm",
        help="目标手臂组：left_arm 或 right_arm（默认：left_arm）",
    )
    parser.add_argument(
        "--mode",
        choices=("joints", "servo", "waypoints"),
        default="joints",
        help="演示子模式：joints（阻抗流式）/ servo（笛卡尔伺服）/ waypoints（多路点）（默认：joints）",
    )
    parser.add_argument(
        "--delta",
        type=delta_radians,
        default=0.03,
        help="joints 模式下首关节微动幅值（rad），范围 (0, 0.2]（默认：0.03）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="确认周边安全后真正使能手臂并执行运动演示",
    )
    return parser.parse_args()


def clamp_gain(default_val: float, max_val: float, scale: float, fallback: float) -> float:
    base = default_val if default_val > 0.0 else fallback
    scaled = base * scale
    return min(scaled, max_val) if max_val > 0.0 else scaled


def wait_for_action(robot: Robot, action_id: str, timeout_s: float = 5.0) -> None:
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


def run_joints_demo(robot: Robot, arm, group_cap, state, delta: float) -> None:
    joint_caps = [j for j in group_cap.joints if j.joint_name]
    if state.motion is None or not joint_caps:
        print("Skipped: no joint state available")
        return
    positions = {item.joint_name: item.position for item in state.motion.joints}
    for jcap in joint_caps:
        if jcap.joint_name not in positions:
            print(f"Skipped: joint {jcap.joint_name} is missing from state")
            return

    joint_names = [j.joint_name for j in joint_caps]
    current = [positions[name] for name in joint_names]
    first = joint_caps[0]
    target = current[0] + delta
    if not first.continuous and first.soft_upper > first.soft_lower:
        if target > first.soft_upper:
            target = current[0] - delta
        target = max(first.soft_lower, min(first.soft_upper, target))

    # 以模型默认 MIT 增益的 60% 构造更柔顺的阻抗参数，并严格钳位到设备上报上限之内。
    kp = [clamp_gain(j.default_mit_kp, j.mit_kp_max, 0.6, 30.0) for j in joint_caps]
    kd = [clamp_gain(j.default_mit_kd, j.mit_kd_max, 0.6, 1.5) for j in joint_caps]
    max_vel = [min(j.max_vel if j.max_vel > 0.0 else 0.3, 0.3) for j in joint_caps]
    max_accel = [min(j.default_accel if j.default_accel > 0.0 else 1.0, 1.0) for j in joint_caps]

    # 会话级阻抗设置会自动合并到后续 stream_joints() / move_joints() 调用中。
    arm.set_impedance(kp=kp, kd=kd, gravity_comp=True)
    try:
        for idx in range(1, JOINT_STREAM_FRAMES + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * idx / JOINT_STREAM_FRAMES))
            cmd = list(current)
            cmd[0] = current[0] + (target - current[0]) * alpha
            arm.stream_joints(
                cmd,
                joint_names=joint_names,
                max_vel=max_vel,
                max_accel=max_accel,
                duration_s=0.04,
            )
            time.sleep(JOINT_STREAM_DT_S)
        for idx in range(1, JOINT_STREAM_FRAMES + 1):
            alpha = 0.5 * (1.0 + math.cos(math.pi * idx / JOINT_STREAM_FRAMES))
            cmd = list(current)
            cmd[0] = current[0] + (target - current[0]) * alpha
            arm.stream_joints(
                cmd,
                joint_names=joint_names,
                max_vel=max_vel,
                max_accel=max_accel,
                duration_s=0.04,
            )
            time.sleep(JOINT_STREAM_DT_S)
    finally:
        # 退出前务必清除会话级阻抗覆写，避免影响同一会话内的后续刚性控制指令。
        arm.clear_impedance()
    arm.stop()
    print(f"Joint streaming complete: frames={JOINT_STREAM_FRAMES * 2} (round-trip)")


def run_servo_demo(arm, group_name: str) -> None:
    y_pos = 0.15 if group_name == "left_arm" else -0.15
    # 进入笛卡尔实时伺服时显式限制线速度（0.15 m/s）与角速度（0.5 rad/s）上限。
    arm.enter_servo("", 0.15, 0.5)
    try:
        for idx in range(1, SERVO_FRAMES + 1):
            offset_z = 0.01 * math.sin(2.0 * math.pi * idx / SERVO_FRAMES)
            arm.stream_pose(Pose(x=0.35, y=y_pos, z=0.45 + offset_z), speed=0.3)
            time.sleep(SERVO_DT_S)
    finally:
        arm.exit_servo("")
    print(f"Cartesian servo complete: frames={SERVO_FRAMES}")


def run_waypoints_demo(robot: Robot, arm, group_name: str) -> None:
    y_pos = 0.15 if group_name == "left_arm" else -0.15
    # 多路点笛卡尔轨迹：blend_radius_m 控制拐角平滑融合半径（单位 m）。
    waypoints = [
        {"pose": Pose(x=0.35, y=y_pos, z=0.45).to_wire(), "blend_radius_m": 0.01, "velocity_scale": 0.3},
        {"pose": Pose(x=0.35, y=y_pos, z=0.48).to_wire(), "blend_radius_m": 0.01, "velocity_scale": 0.3},
    ]
    res = arm.move_waypoints(waypoints)
    print(f"Waypoints: ok={'true' if res.ok else 'false'} action_id={res.action_id or '-'}")
    active = robot.active_actions()
    actions = active.data.get("actions", []) if isinstance(active.data, dict) else []
    print(f"Active actions: {len(actions) if isinstance(actions, list) else 0}")
    wait_for_action(robot, res.action_id)


def cleanup(robot: Robot, group_name: str, group_cap) -> None:
    # 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
    try:
        arm = robot.arm(group_name)
        res = (
            arm.safe_disable(0.5, 3.0)
            if (not group_cap.has_brake and "DAMPING" in group_cap.supported_modes)
            else arm.disable(False)
        )
        print(f"Disable: ok={'true' if res.ok else 'false'}")
    except Exception as err:
        print(f"Warning: disable failed: {err}", file=sys.stderr)
    try:
        robot.release_control(group_name)
    except Exception:
        pass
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
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=not args.allow_motion,
        )
        group_cap = robot.capabilities().group(args.group)
        if group_cap is None:
            print(f"Skipped: group {args.group} is not reported by the robot")
            return 0
        state = robot.state()
        health = system_health_name(state.system_health)
        sys_mode = system_mode_name(state.motion.system_mode) if state.motion is not None else "UNSPECIFIED"
        print(
            f"Preflight: group={args.group} demo={args.mode} "
            f"default_mode={group_cap.default_mode} "
            f"has_brake={'true' if group_cap.has_brake else 'false'} health={health}"
        )
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0
        if not args.allow_motion:
            print(f"Dry run: pass --allow-motion to run {args.mode} demo")
            return 0

        arm = robot.arm(args.group)
        arm.enable()
        if args.mode == "joints":
            run_joints_demo(robot, arm, group_cap, state, args.delta)
        elif args.mode == "servo":
            run_servo_demo(arm, args.group)
        else:
            run_waypoints_demo(robot, arm, args.group)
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
