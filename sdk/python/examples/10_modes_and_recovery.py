#!/usr/bin/env python3
"""10_modes_and_recovery — 阻尼/示教模式切换、分层错误处理与急停恢复演示。

适用场景：
    1. 演示在线控制模式切换：enter_damping()/exit_damping()（阻尼柔顺）、
       enter_teach()/exit_teach()（拖拽示教）、stop()（柔和停机并保持 HOLD 不断使能）。
    2. 演示推荐的分层异常捕获写法（ProtocolMismatchError / TlsPinError / StatusError / SdkError），
       便于快速定位是版本不匹配、证书问题还是业务码拒绝。
    3. 可选通过 --demo-estop-recovery 演示急停锁存与显式 clear_fault 恢复流程。

安全说明：
    - 默认空跑（dry run）：仅做只读预检，不使能电机、不切换模式、不触发急停。
    - 传入 --allow-motion 才会使能手臂并执行模式切换。
    - --demo-estop-recovery 会真实触发一次 estop()（瞬断动力并锁存）再调用 clear_fault()；
      注意：清故障后系统不会自动重新使能电机，防止意外失控运动。真机上请扶稳无抱闸手臂后再测试。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 空跑预检
    python sdk/python/examples/10_modes_and_recovery.py gateway.local

    # 2. 仅演示阻尼/零力矩/示教切换
    python sdk/python/examples/10_modes_and_recovery.py gateway.local --group left_arm --allow-motion

    # 3. 含急停与故障恢复完整流程（仅建议台架/仿真）
    python sdk/python/examples/10_modes_and_recovery.py gateway.local --allow-motion --demo-estop-recovery

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import sys

from shidou_sdk import (
    ProtocolMismatchError,
    Robot,
    SdkError,
    StatusError,
    TlsPinError,
    system_health_name,
    system_mode_name,
)


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="演示阻尼/示教模式切换、分层错误处理与可选急停恢复流程（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/10_modes_and_recovery.py gateway.local\n"
            "  python sdk/python/examples/10_modes_and_recovery.py gateway.local --allow-motion\n"
            "  python sdk/python/examples/10_modes_and_recovery.py gateway.local --allow-motion --demo-estop-recovery\n"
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
        "--allow-motion",
        action="store_true",
        help="确认周边安全后使能手臂并执行模式切换",
    )
    parser.add_argument(
        "--demo-estop-recovery",
        action="store_true",
        help="额外触发一次急停（瞬断动力）并演示 clear_fault 恢复（需配合 --allow-motion）",
    )
    return parser.parse_args()


def cleanup(robot: Robot, group_name: str, group_cap) -> None:
    # 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
    try:
        arm = robot.arm(group_name)
        res = (
            arm.safe_disable(0.3, 2.5)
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
            f"Preflight: group={args.group} default_mode={group_cap.default_mode} "
            f"supported={', '.join(group_cap.supported_modes)} "
            f"bumpless={', '.join(group_cap.bumpless_modes)} "
            f"has_brake={'true' if group_cap.has_brake else 'false'} health={health}"
        )
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0
        if not args.allow_motion:
            print("Dry run: pass --allow-motion to run mode transitions")
            return 0

        arm = robot.arm(args.group)
        arm.enable()
        # 阻尼模式（DAMPING）：输出与速度反向的阻尼力矩，适合无抱闸手臂手扶缓降。
        # 带抱闸手臂（如 H1 EYOU PHU）因高减速比本身已有较大阻尼感，通常不启用 DAMPING。
        if "DAMPING" in group_cap.supported_modes:
            arm.enter_damping(kd=2.5)
            status = arm.status()
            print(f"Damping status: state={status.state} active_mode={status.active_mode}")
            arm.exit_damping()
        else:
            print(
                "Damping skipped: not supported on this group "
                f"(has_brake={'true' if group_cap.has_brake else 'false'})"
            )
        # 零力矩模式（ZERO_TORQUE）：若支持在线无扰切换则演示。
        # 注意：带抱闸高减速比手臂在 ZERO_TORQUE 下仍有明显阻力；无抱闸手臂请人工扶稳避免下垂。
        if "ZERO_TORQUE" in group_cap.supported_modes and "ZERO_TORQUE" in group_cap.bumpless_modes:
            arm.switch_mode("ZERO_TORQUE")
            zt_status = arm.status()
            print(f"Zero-torque status: state={zt_status.state} active_mode={zt_status.active_mode}")
            arm.stop()
        # 示教模式（teach）：重力补偿 + 轻阻尼，方便人工拖动示教；退出后恢复正常受控。
        arm.enter_teach(damping_scale=1.0)
        arm.exit_teach()
        # stop() 为柔和停机并停留在 HOLD 状态（不断使能，与 disable 不同）。
        arm.stop()
        print("Mode transitions complete")

        if args.demo_estop_recovery:
            # estop() 会立即跳过回零并瞬断动力、锁存故障状态；
            # 必须显式调用 clear_fault() 才能解除整机锁存，且系统绝不会自动重使能防止失控运动。
            robot.estop("example_demo")
            print(f"After estop: estop_latched={'true' if robot.is_estopped() else 'false'}")
            robot.clear_fault("example_recovery")
            recovered = robot.state()
            print(
                f"After clear_fault: health={system_health_name(recovered.system_health)} "
                f"ready={'true' if robot.is_ready() else 'false'}"
            )
            # 若仅单个执行器组发生驱动故障或硬限位锁存（非整机急停），可使用组级 clear_fault()。
            grp_res = arm.clear_fault("example_group_recovery")
            print(f"After group clear_fault: ok={'true' if grp_res.ok else 'false'}")
        return 0
    # 推荐按由具体到通用的顺序捕获异常，方便给出精准排查提示：
    except ProtocolMismatchError as err:
        # 协议主版本不一致：升级或回退 SDK / 网关至匹配的 protocol_major。
        print(f"Protocol mismatch (expected major {err.expected_protocol_major}): {err}", file=sys.stderr)
        return 1
    except TlsPinError as err:
        # TLS 安全校验失败：请核对所连网关地址及证书配置。
        print(f"TLS trust error: {err}", file=sys.stderr)
        return 1
    except StatusError as err:
        # 业务状态/权限错误：打印错误码与名称，便于对照契约错误码表排查。
        print(f"RPC error {err.code} ({err.name}): {err}", file=sys.stderr)
        return 1
    except SdkError as err:
        print(f"SDK error: {err}", file=sys.stderr)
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
