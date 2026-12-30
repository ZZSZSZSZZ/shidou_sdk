#!/usr/bin/env python3
"""08_cartesian_and_presets — 命名预设姿态与笛卡尔位姿控制（非抛异常返回码风格）。

适用场景：
    1. 演示不依赖 try/except 的返回码风格：连接时传入 raise_on_error=False，
       每次业务调用都返回 CommandResult(ok, code, message, action_id, data)。
    2. 演示两个常用高层动作：move_preset()（走 home/ready/park 等预设姿态）与
       move_pose()（按机器人基座坐标系移动末端位姿，单位米）。

安全说明：
    - 默认空跑（dry run）：仅做只读预检，不会使能或运动。
    - 传入 --allow-motion 后才会真正执行预设姿态和笛卡尔位姿运动，
      请确认手臂运动包络内无障碍物且急停开关在手边。
    - 无论成功或异常，都会自动执行安全失能（支持阻尼时先阻尼缓降）、释放租约并断开连接。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 空跑预检
    python sdk/python/examples/08_cartesian_and_presets.py gateway.local

    # 2. 真实执行右臂回 home 并移动到目标笛卡尔位姿
    python sdk/python/examples/08_cartesian_and_presets.py gateway.local --group right_arm --preset home --allow-motion

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = 使能失败或 SDK/运行错误。
"""

from __future__ import annotations

import argparse
import sys
import time

from shidou_sdk import Pose, Robot, SdkError, system_health_name, system_mode_name

TERMINAL_ACTION_STATES = frozenset({"SUCCEEDED", "DONE", "FAILED", "CANCELED", "CANCELLED", "ABORTED"})


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="使用非抛异常返回码风格（raise_on_error=False）执行命名预设姿态与笛卡尔位姿移动（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/08_cartesian_and_presets.py gateway.local\n"
            "  python sdk/python/examples/08_cartesian_and_presets.py gateway.local --group right_arm --preset home --allow-motion\n"
            "\n"
            "退出码：0=成功/空跑/跳过，2=参数错误，1=使能失败或运行错误"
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
        "--preset",
        default="home",
        help="要移动到的命名预设姿态，如 home / ready / park（默认：home）",
    )
    parser.add_argument(
        "--allow-motion",
        action="store_true",
        help="确认周边安全后真正执行预设姿态和笛卡尔位姿移动",
    )
    return parser.parse_args()


def wait_for_action(robot: Robot, action_id: str, timeout_s: float = 5.0) -> None:
    if not action_id:
        time.sleep(0.5)
        return
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        res = robot.action_status(action_id)
        # raise_on_error=False 模式下不抛业务异常，需手动检查 res.ok。
        if not res.ok:
            print(f"Action status error ({res.code}): {res.message}")
            return
        state = str(res.data.get("state", "")).strip().upper()
        if state in TERMINAL_ACTION_STATES:
            print(f"Action {action_id} finished: state={state}")
            return
        time.sleep(0.1)
    print(f"Action {action_id} wait timed out after {timeout_s:.1f} s")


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
        # raise_on_error=False：业务接口失败时返回 CommandResult(ok=False, code=..., message=...)，
        # 而不是抛出异常（连接握手/传输层错误仍会抛出 SdkError）。
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=not args.allow_motion,
            raise_on_error=False,
        )
        group_cap = robot.capabilities().group(args.group)
        if group_cap is None:
            print(f"Skipped: group {args.group} is not reported by the robot")
            return 0
        state = robot.state()
        health = system_health_name(state.system_health)
        sys_mode = system_mode_name(state.motion.system_mode) if state.motion is not None else "UNSPECIFIED"
        if health in ("ESTOP", "FAULT", "SAFE_STOP") or sys_mode in ("ESTOP", "FAULT"):
            print(f"Skipped: robot health={health} system_mode={sys_mode}")
            return 0
        print(f"Preflight: group={args.group} preset={args.preset} health={health}")
        if not args.allow_motion:
            print("Dry run: pass --allow-motion to run preset and Cartesian move")
            return 0

        arm = robot.arm(args.group)
        res = arm.enable()
        if not res.ok:
            print(f"Enable failed ({res.code}): {res.message}", file=sys.stderr)
            return 1
        print(f"Enable: ok=true")

        # speed 为 0..1 的归一化速度比例；命名预设姿态由机型模型文件定义。
        preset_res = arm.move_preset(args.preset, speed=0.3)
        print(
            f"Preset {args.preset}: ok={'true' if preset_res.ok else 'false'} "
            f"code={preset_res.code} action_id={preset_res.action_id or '-'}"
        )
        if preset_res.ok:
            wait_for_action(robot, preset_res.action_id)

        # 笛卡尔位姿使用机器人基座右手坐标系（单位：米 m）：x 向前、y 向左、z 向上。
        # 因此左臂目标 y=+0.15 m，右臂目标 y=-0.15 m。
        y_pos = 0.15 if args.group == "left_arm" else -0.15
        pose = Pose(x=0.35, y=y_pos, z=0.45)
        pose_res = arm.move_pose(pose, speed=0.3)
        print(
            f"Move pose ({pose.x:.2f}, {pose.y:.2f}, {pose.z:.2f}): "
            f"ok={'true' if pose_res.ok else 'false'} code={pose_res.code} "
            f"action_id={pose_res.action_id or '-'}"
        )
        if pose_res.ok:
            wait_for_action(robot, pose_res.action_id)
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
