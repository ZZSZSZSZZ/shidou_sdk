#!/usr/bin/env python3
"""07_lease_actuators — 使用底层 RobotClient 以 50 Hz 流式直控执行器（进阶示例）。

适用场景：
    当你需要高频轨迹流、遥操作、自定义阻抗/力矩控制律，或需要精确控制租约生命周期时使用。
    与高层 Robot 门面不同，本例显式演示：
    1. 申请非托管租约（delegated=False，直控单电机指令必须关闭托管）；
    2. 后台每 300 ms 自动续租（ttl_ms=1500，断网超时后板端自动失能防止失控运动）；
    3. 正交两轴控制参数：MotionLimits（安全限幅）+ MitTarget/CspTarget/PpTarget（模式目标）；
    4. 50 Hz（20 ms 周期）往返余弦插值流式下发（去 → 回原位），稳居 100 ms 手臂安全看门狗窗口内。

安全说明：
    - 默认空跑（dry run）：仅做只读预检，不申请租约、不使能电机。
    - 传入 --allow-motion 后才会真正使能并发送目标流，请确保工作空间安全、急停在手边。
    - 结束或异常时，若支持在线切阻尼则先切 DAMPING 缓降 0.3 s，再失能并释放租约。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 空跑预检
    python sdk/python/examples/07_lease_actuators.py gateway.local

    # 2. 真实 50 Hz 流式微动右臂首关节 0.03 rad（可选 --mode MIT/CSP/PP）
    python sdk/python/examples/07_lease_actuators.py gateway.local --group right_arm --mode MIT --delta 0.03 --allow-motion

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from shidou_sdk import (
    ConnectOptions,
    CspTarget,
    MitTarget,
    MotionLimits,
    PpTarget,
    RobotClient,
    SdkError,
    control_mode_name,
    group_state_name,
    system_health_name,
    system_mode_name,
)

MAX_DELTA_RAD = 0.2
POSITION_MODES = ("CSP", "MIT", "PP")
STREAM_STEPS = 50
STREAM_DT_S = 0.02  # 50 Hz 下发周期（20 ms），稳居手臂 100 ms 安全看门狗窗口内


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
        description="使用底层 RobotClient 在显式非托管租约下以 50 Hz 流式直控执行器（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/07_lease_actuators.py gateway.local\n"
            "  python sdk/python/examples/07_lease_actuators.py gateway.local --group right_arm --mode MIT --delta 0.03 --allow-motion\n"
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
        "--delta",
        type=delta_radians,
        default=0.03,
        help="首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认：0.03）",
    )
    parser.add_argument(
        "--mode",
        type=str.upper,
        choices=POSITION_MODES,
        default=None,
        help="显式指定控制模式：MIT / CSP / PP（默认按设备 default_mode 自动选择）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="确认周边安全后真正申请租约、使能并流式下发目标",
    )
    return parser.parse_args()


def select_mode(group) -> str | None:
    default_mode = str(group.default_mode).upper()
    if default_mode in POSITION_MODES and default_mode in group.supported_modes:
        return default_mode
    for candidate in POSITION_MODES:
        if candidate in group.supported_modes:
            return candidate
    return None


def positive_or(value: float, fallback: float) -> float:
    return value if value > 0 else fallback


def mit_gain(default_value: float, max_value: float, fallback: float) -> float:
    # 将默认 MIT 刚度/阻尼增益钳位在设备上报的上限之内，防止越界被拒或过激响应。
    value = positive_or(default_value, fallback)
    return min(value, max_value) if max_value > 0 else value


def stream_target(client: RobotClient, lease, group_name: str, group_cap, mode: str, delta: float) -> None:
    motion = client.get_global_state().motion
    joint_caps = [joint for joint in group_cap.joints if joint.joint_name]
    if motion is None or not joint_caps:
        print("Skipped: no joint state available")
        return
    positions = {joint.joint_name: joint.position for joint in motion.joints}
    for joint in joint_caps:
        if joint.joint_name not in positions:
            print(f"Skipped: joint {joint.joint_name} is missing from state")
            return
    first_cap = joint_caps[0]
    start = positions[first_cap.joint_name]
    target = start + delta
    if not first_cap.continuous and first_cap.soft_upper > first_cap.soft_lower:
        if target > first_cap.soft_upper:
            target = start - delta
        target = max(first_cap.soft_lower, min(first_cap.soft_upper, target))
    if abs(target - start) < 1e-9:
        print("Skipped: target equals current position")
        return

    # 两轴正交设计：MotionLimits 统一描述安全限幅，与具体控制模式目标（Mit/Csp/Pp）解耦。
    motor_id = first_cap.motor_id if first_cap.motor_id > 0 else 1
    limits = MotionLimits(
        max_vel=min(positive_or(first_cap.max_vel, 0.3), 0.3),
        max_accel=min(positive_or(first_cap.default_accel, 1.0), 1.0),
        max_torque=min(positive_or(first_cap.max_torque, 5.0), 5.0),
    )

    if mode == "PP":
        # PP 为驱动器本地轮廓位置模式：去程与返程各下发一次终点，由驱动器内部规划加减速。
        print(f"Sending PP target for motor {motor_id} ({first_cap.joint_name}): {target:.4f} rad")
        client.send_actuators(lease, group_name, [PpTarget(motor_id, target, limits=limits)])
        time.sleep(1.0)
        print(f"Returning PP target for motor {motor_id} ({first_cap.joint_name}): {start:.4f} rad")
        client.send_actuators(lease, group_name, [PpTarget(motor_id, start, limits=limits)])
        time.sleep(1.0)
    else:
        # MIT / CSP 为周期流式模式：使用往返余弦平滑曲线（启停加速度为 0）以 50 Hz 连续刷新。
        kp = mit_gain(first_cap.default_mit_kp, first_cap.mit_kp_max, 40.0)
        kd = mit_gain(first_cap.default_mit_kd, first_cap.mit_kd_max, 1.0)
        if mode == "MIT":
            print(f"MIT gains: kp={kp:.2f} kd={kd:.2f}")
        print(
            f"Streaming {STREAM_STEPS} {mode} frames per leg (round-trip) at 50 Hz for motor {motor_id} "
            f"({first_cap.joint_name}): {start:.4f} -> {target:.4f} -> {start:.4f} rad"
        )
        for frame_idx in range(1, STREAM_STEPS + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * frame_idx / STREAM_STEPS))
            pos = start + (target - start) * alpha
            if mode == "MIT":
                item = MitTarget(motor_id, pos, kp, kd, limits=limits)
            else:
                item = CspTarget(motor_id, pos, limits=limits)
            client.send_actuators(lease, group_name, [item])
            time.sleep(STREAM_DT_S)
        for frame_idx in range(1, STREAM_STEPS + 1):
            alpha = 0.5 * (1.0 + math.cos(math.pi * frame_idx / STREAM_STEPS))
            pos = start + (target - start) * alpha
            if mode == "MIT":
                item = MitTarget(motor_id, pos, kp, kd, limits=limits)
            else:
                item = CspTarget(motor_id, pos, limits=limits)
            client.send_actuators(lease, group_name, [item])
            time.sleep(STREAM_DT_S)

    state = client.get_global_state()
    if state.motion is not None:
        for group in state.motion.groups:
            if group.group_name == group_name:
                print(
                    f"Group: {group.group_name} state={group_state_name(group.state)} "
                    f"active_mode={control_mode_name(group.active_mode)}"
                )
                break


def cleanup_lease(client: RobotClient, lease, group_name: str, group_cap, mode: str) -> None:
    # 无抱闸手臂且支持在线无扰切阻尼（或当前本就是 MIT 模式）时，先切 DAMPING 缓冲 0.3 s 再失能。
    # 带抱闸手臂（has_brake=True）disable() 会自动抱闸锁止，无需先切阻尼。
    can_damp = (
        not group_cap.has_brake
        and "DAMPING" in group_cap.supported_modes
        and ("DAMPING" in group_cap.bumpless_modes or mode == "MIT")
    )
    if can_damp:
        try:
            client.switch_mode(lease, group_name, "DAMPING")
            time.sleep(0.3)
        except Exception:
            pass
    try:
        client.disable_motion(group=group_name)
        print("Disable: ok=true")
    except Exception as err:
        print(f"Warning: disable failed: {err}", file=sys.stderr)
    # 释放前打印续租健康统计，便于排查网络抖动或续租异常。
    print(
        f"Lease stats: renewals={lease.renewals} renew_errors={lease.renew_errors} "
        f"last_remaining_ms={lease.last_remaining_ms}"
    )
    try:
        lease.release()
        print("Lease released")
    except Exception as err:
        print(f"Warning: lease release failed: {err}", file=sys.stderr)


def main() -> int:
    args = parse_args()
    options = ConnectOptions(
        host=args.host,
        port=args.port,
        read_only=not args.allow_motion,
    )
    client = None
    lease = None
    group_cap = None
    mode = ""
    try:
        client = RobotClient.connect(options)
        caps = client.get_capabilities()
        group_cap = caps.group(args.group)
        if group_cap is None:
            print(f"Skipped: group {args.group} is not reported by the robot")
            return 0
        state = client.get_global_state()
        motion = state.motion
        health = system_health_name(state.system_health)
        sys_mode = system_mode_name(motion.system_mode) if motion is not None else "UNSPECIFIED"
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0
        if args.mode is not None:
            if args.mode not in group_cap.supported_modes:
                print(
                    f"Skipped: group {args.group} does not support mode {args.mode} "
                    f"(supported: {', '.join(group_cap.supported_modes)})"
                )
                return 0
            mode = args.mode
        else:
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
            print("Dry run: pass --allow-motion to enable and stream targets")
            return 0

        # 直控执行器（send_actuators）必须传 delegated=False，确保执行绑定校验与租约匹配。
        # ttl_ms=1500 配 renew_interval_s=0.3：后台每 300 ms 续租；若客户端崩溃或断网，1.5 s 后自动失能。
        # stop_before_release=False：本例由 cleanup_lease() 自行控制阻尼缓降与失能顺序。
        lease = client.acquire_control(
            group=args.group,
            mode=mode,
            delegated=False,
            ttl_ms=1500,
            stop_before_release=False,
            renew_interval_s=0.3,
        )
        print(f"Connected to {client.sn} as {client.role}")
        print(f"Lease: id={lease.lease_id} group_mask=0x{lease.group_mask:x}")
        client.enable_motion(lease, mode=mode)
        print("Enable: ok=true")
        stream_target(client, lease, args.group, group_cap, mode, args.delta)
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        if client is not None and lease is not None and group_cap is not None:
            cleanup_lease(client, lease, args.group, group_cap, mode)
        if client is not None:
            try:
                client.close()
            except Exception as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
