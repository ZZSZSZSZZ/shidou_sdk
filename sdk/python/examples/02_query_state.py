#!/usr/bin/env python3
"""02_query_state — 查询机器人全局状态快照（只读示例）。

适用场景：
    在发起任何运动指令前，一次性拉取机器人健康状态、系统模式、就绪标志、
    急停锁存状态以及各执行器组（left_arm / right_arm / grippers / lift / chassis）状态。
    注：本例是一次性快照查询；如果需要高频持续接收反馈，请参考 04_subscribe.py。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制权或使能电机。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/02_query_state.py gateway.local
    python sdk/python/examples/02_query_state.py gateway.local --joints

退出码：
    0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
"""

from __future__ import annotations

import argparse
import sys

from shidou_sdk import (
    Robot,
    SdkError,
    control_mode_name,
    group_state_name,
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
        description="一次性查询机器人全局状态、就绪标志、急停状态与各执行器组状态（只读）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/02_query_state.py gateway.local\n"
            "  python sdk/python/examples/02_query_state.py gateway.local --joints\n"
            "  python sdk/python/examples/02_query_state.py 127.0.0.1 --port 7443\n"
            "\n"
            "退出码：0=成功，2=参数错误，1=SDK/运行错误"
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
        "--joints",
        action="store_true",
        help="展开打印所有在线关节的当前位置/速度/力矩",
    )
    return parser.parse_args()


def _state_label(value) -> str:
    name = getattr(value, "name", None)
    return str(name) if name else str(value)


def main() -> int:
    args = parse_args()
    robot = None
    try:
        # 只读角色建连，适合监控、看板或运动前预检脚本。
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=True,
        )
        # state() 返回一次性快照；连续监听状态变化请使用 04_subscribe.py。
        state = robot.state()
        # is_ready() 与 is_estopped() 是发起运动前最常用的两个快速判断。
        ready = robot.is_ready()
        estopped = robot.is_estopped()
        motion = state.motion
        groups = motion.groups if motion is not None else ()
        joints = motion.joints if motion is not None else ()
        # 始终使用 SDK 提供的 *_name() 辅助函数把枚举转为可读文本，避免业务代码硬编码数字枚举值。
        sys_mode = system_mode_name(motion.system_mode) if motion is not None else "UNSPECIFIED"

        print(f"Machine: {state.sn}")
        print(f"  health: {system_health_name(state.system_health)}")
        print(f"  system_mode: {sys_mode}")
        print(f"  ready: {'true' if ready else 'false'}")
        print(f"  estop_latched: {'true' if estopped else 'false'}")
        print(f"  groups: {len(groups)}")
        for group in groups:
            # active_mode 为当前硬件真正生效的控制模式（如 MIT / CSP / PP / DAMPING）。
            fault_code = int(getattr(group, "active_fault_code", 0) or 0)
            fault_short = str(getattr(group, "active_fault_short", "") or "").strip()
            fault_suffix = ""
            if fault_code != 0:
                fault_suffix = (
                    f" fault=0x{fault_code:x} ({fault_short})"
                    if fault_short
                    else f" fault=0x{fault_code:x}"
                )
            print(
                f"    {group.group_name}: state={group_state_name(group.state)} "
                f"active_mode={control_mode_name(group.active_mode)}{fault_suffix}"
            )
        print(f"  joints: {len(joints)}")
        if args.joints and motion is not None:
            # 过滤掉 COMM_LOST 掉线关节，仅打印当前在线关节的实时反馈（已归一化至 URDF 坐标系）。
            online = [
                item
                for item in joints
                if _state_label(item.state) != "ACTUATOR_STATE_COMM_LOST"
            ]
            if not online:
                print("    No online joints")
            else:
                for item in online:
                    print(
                        f"    {item.joint_name}: pos={item.position:.4f} "
                        f"vel={item.velocity:.4f} torque={item.torque:.4f}"
                    )
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            try:
                robot.close()
            except SdkError as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
