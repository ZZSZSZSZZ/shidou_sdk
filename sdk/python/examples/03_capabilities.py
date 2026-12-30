#!/usr/bin/env python3
"""03_capabilities — 查询机型变体、各组支持模式与关节物理限位（只读示例）。

适用场景：
    不同机型、不同出厂变体或不同电机型号（如灵足 / EYOU），其支持的模式集合、
    可在线无扰切换的模式、软限位、速度/力矩上限及 MIT 增益上限都可能不同。
    在编写控制逻辑或做参数钳位前，应优先读取 capabilities()，不要硬编码参数。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制权或使能电机。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/03_capabilities.py gateway.local
    python sdk/python/examples/03_capabilities.py gateway.local --group right_arm

退出码：
    0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
"""

from __future__ import annotations

import argparse
import sys

from shidou_sdk import Robot, SdkError


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="打印机器人机型变体、各执行器组支持的控制模式与指定组的关节限位（只读）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/03_capabilities.py gateway.local\n"
            "  python sdk/python/examples/03_capabilities.py gateway.local --group right_arm\n"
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
        "--group",
        default="left_arm",
        help="要展开打印关节限位的执行器组名，如 left_arm / right_arm / grippers / lift / chassis（默认：left_arm）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    robot = None
    try:
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=True,
        )
        # 始终以设备实时上报的 capabilities() 为准，避免按机型硬编码限位或增益上限。
        caps = robot.capabilities()
        print(f"Model: {caps.model_code} (variant: {caps.variant})")
        print("Groups:")
        for group in caps.groups:
            # default_mode：不指定模式时 enable() 采用的默认控制模式
            # supported_modes：该组支持的全部控制模式
            # bumpless_modes：支持在线无扰切换（无需先失能）的模式集合
            # has_brake：带抱闸手臂（如 H1 EYOU PHU）disable() 会自动抱闸锁止，无需阻尼缓降；
            #            无抱闸手臂（如 S1 灵足）收尾时建议使用 safe_disable() 先阻尼缓降。
            print(f"  {group.group_name}:")
            print(f"    default_mode: {group.default_mode}")
            print(f"    supported_modes: {', '.join(str(m) for m in group.supported_modes)}")
            print(f"    bumpless_modes: {', '.join(str(m) for m in group.bumpless_modes)}")
            print(f"    has_brake: {'true' if group.has_brake else 'false'}")
        selected = caps.group(args.group)
        if selected is None:
            print(f"{args.group}: not reported")
        else:
            print(f"{args.group} joints:")
            for joint in selected.joints:
                # 单位说明（已由底层统一归一化到 URDF 坐标系正方向）：
                #   driver：执行器驱动型号；brake：是否带机械抱闸
                #   soft=[lower, upper]：软限位（旋转关节 rad；夹爪 0..1；升降推杆 m）
                #   max_vel / max_torque：最大速度（rad/s 或 m/s）与最大力矩（Nm）
                #   default_mit=[kp, kd]：模型推荐的默认 MIT 刚度/阻尼增益
                #   mit_kp_max / mit_kd_max：MIT 模式刚度/阻尼增益上限，下发前建议据此钳位
                driver_part = f" driver={joint.driver}" if joint.driver else ""
                print(
                    f"  {joint.joint_name}: motor_id={joint.motor_id}{driver_part} "
                    f"brake={'true' if joint.has_brake else 'false'} "
                    f"soft=[{joint.soft_lower:.2f}, {joint.soft_upper:.2f}] "
                    f"max_vel={joint.max_vel:.2f} max_torque={joint.max_torque:.2f} "
                    f"default_mit=[{joint.default_mit_kp:.1f}, {joint.default_mit_kd:.1f}] "
                    f"mit_kp_max={joint.mit_kp_max:.1f} mit_kd_max={joint.mit_kd_max:.1f}"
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
