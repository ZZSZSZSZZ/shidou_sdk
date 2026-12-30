#!/usr/bin/env python3
"""09_gripper_lift_chassis — 控制夹爪、升降推杆与差速底盘子系统（高层 Robot 接口）。

适用场景：
    演示除双臂外的三个常用执行器组及各自的收尾安全差异：
    - 夹爪（grippers）：支持 side="left" / "right" / "both" 开合，支持阻尼时优先 safe_disable()；
    - 升降推杆（lift）：目标高度单位为米（如 0.10 m），不支持 DAMPING / ZERO_TORQUE，直接 disable()；
    - 差速底盘（chassis）：带有 250 ms 安全看门狗，必须以短于 hold_ms 的周期持续刷新速度，
      结束时必须显式 stop() 再 disable()。

安全说明：
    - 默认空跑（dry run）：仅做只读预检，打印当前机型存在的子系统，不运动。
    - 传入 --allow-motion 后才会驱动所选子系统；运行底盘前请确保车辆周边宽敞、急停在手边。
    - 无论成功或异常，都会对已使能的每个子系统执行对应的安全收尾、释放租约并断开连接。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 空跑预检
    python sdk/python/examples/09_gripper_lift_chassis.py gateway.local

    # 2. 单独测试夹爪 / 升降 / 底盘，或全部依次演示
    python sdk/python/examples/09_gripper_lift_chassis.py gateway.local --subsystem gripper --allow-motion
    python sdk/python/examples/09_gripper_lift_chassis.py gateway.local --subsystem all --allow-motion

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import sys
import time

from shidou_sdk import Robot, SdkError, system_health_name, system_mode_name


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="演示夹爪（gripper）、升降推杆（lift）与差速底盘（chassis）的控制与安全收尾（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/09_gripper_lift_chassis.py gateway.local\n"
            "  python sdk/python/examples/09_gripper_lift_chassis.py gateway.local --subsystem gripper --allow-motion\n"
            "  python sdk/python/examples/09_gripper_lift_chassis.py gateway.local --subsystem all --allow-motion\n"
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
        "--subsystem",
        choices=("all", "gripper", "lift", "chassis"),
        default="all",
        help="要测试的子系统：all / gripper / lift / chassis（默认：all）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="确认周边安全后真正使能并驱动所选子系统",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    robot = None
    enabled_groups: list[tuple[str, object]] = []
    try:
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=not args.allow_motion,
        )
        caps = robot.capabilities()
        state = robot.state()
        health = system_health_name(state.system_health)
        sys_mode = system_mode_name(state.motion.system_mode) if state.motion is not None else "UNSPECIFIED"
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0

        # 根据机型实际变体过滤可用子系统（例如无底盘变体会自动跳过 chassis）。
        wanted = ("grippers", "lift", "chassis") if args.subsystem == "all" else (
            "grippers" if args.subsystem == "gripper" else args.subsystem,
        )
        available = [(name, caps.group(name)) for name in wanted if caps.group(name) is not None]
        if not available:
            print(f"Skipped: none of {', '.join(wanted)} reported by the robot")
            return 0
        print(f"Preflight: available={', '.join(name for name, _ in available)}")
        if not args.allow_motion:
            print("Dry run: pass --allow-motion to exercise subsystems")
            return 0

        for name, group_cap in available:
            if name == "grippers":
                # 夹爪支持 left / right / both 三种选择。
                print("Gripper: enable -> open -> close")
                robot.gripper.enable()
                enabled_groups.append((name, group_cap))
                res = robot.gripper.open(side="both")
                print(f"  open: ok={'true' if res.ok else 'false'}")
                time.sleep(0.3)
                res = robot.gripper.close(side="both")
                print(f"  close: ok={'true' if res.ok else 'false'}")
                time.sleep(0.3)
            elif name == "lift":
                # 升降推杆仅支持位置模式（CSP/PP），不支持 DAMPING / ZERO_TORQUE。
                # 基于当前位置仅做 0.02 m（2 cm）相对微动，避免真机因绝对目标过低发生大幅下降。
                target_h = 0.10
                if group_cap.joints and state.motion is not None:
                    jcap = group_cap.joints[0]
                    for item in state.motion.joints:
                        if item.joint_name == jcap.joint_name:
                            target_h = item.position + 0.02
                            if jcap.soft_upper > jcap.soft_lower:
                                if target_h > jcap.soft_upper:
                                    target_h = item.position - 0.02
                                target_h = max(jcap.soft_lower, min(jcap.soft_upper, target_h))
                            break
                # move_to 参数单位：目标高度 m，max_vel 为最大速度 m/s。
                print(f"Lift: enable -> move_to({target_h:.3f} m)")
                robot.lift.enable()
                enabled_groups.append((name, group_cap))
                res = robot.lift.move_to(target_h, max_vel=0.05)
                print(f"  move_to: ok={'true' if res.ok else 'false'}")
                time.sleep(0.3)
            elif name == "chassis":
                # 底盘内置 250 ms 安全看门狗：需以低于 hold_ms 的周期持续续喂速度（本例每 100 ms 喂一次）。
                # stream_velocity(linear_x_mps, angular_z_rps, hold_ms=250)：本例为 0.05 m/s 低速微动。
                print("Chassis: enable -> 500 ms velocity stream -> stop")
                robot.chassis.enable()
                enabled_groups.append((name, group_cap))
                for _ in range(5):
                    robot.chassis.stream_velocity(0.05, 0.0, hold_ms=250)
                    time.sleep(0.1)
                res = robot.chassis.stop()
                print(f"  stop: ok={'true' if res.ok else 'false'}")
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            # 按不同子系统的物理特性执行安全收尾：
            #   夹爪支持 DAMPING 时先阻尼缓降；升降推杆直接 disable；底盘先 stop 再 disable。
            for name, group_cap in enabled_groups:
                try:
                    if name == "grippers" and "DAMPING" in group_cap.supported_modes:
                        res = robot.gripper.safe_disable(0.3, 2.5)
                        if not res.ok:
                            robot.gripper.disable(False)
                    elif name == "grippers":
                        robot.gripper.disable(False)
                    elif name == "lift":
                        robot.lift.disable(False)
                    elif name == "chassis":
                        robot.chassis.stop()
                        robot.chassis.disable(False)
                except Exception as err:
                    print(f"Warning: {name} cleanup failed: {err}", file=sys.stderr)
            try:
                robot.release_control()
            except Exception:
                pass
            try:
                robot.close()
            except Exception as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
