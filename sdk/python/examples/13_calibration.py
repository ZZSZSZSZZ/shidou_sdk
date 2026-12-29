#!/usr/bin/env python3
"""13_calibration — 解耦零位标定、非对称限位标定与回滚示例（Python SDK）。

适用场景：
    Shidou 将“零位标定”与“限位标定”严格解耦为两个独立流程：
    - --task zero：使用机械工装对零后，采集并提交软件 zero_offset（calibrate_zero）。
    - --task limits：在已标零坐标系下，按交互提示将各关节轻推至真实机械上下止挡，
      只更新非对称 hard_limit / soft_limit，绝不修改 zero_offset（calibrate_limits）。
    - --task rollback：将标定参数回滚至备份文件或 DEFAULT_ZERO。

安全说明：
    - 默认空跑（dry run）：仅以只读方式打印预检信息和当前各关节软限位，不会进入维护态或改写参数。
    - 传入 --allow-calibration 后才会进入 MAINTENANCE(CALIBRATING) 执行真实标定或回滚。
    - 开启 --assist（零力矩辅助拖动）时，无抱闸手臂可能会在重力下垂，请操作员全程扶稳！

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 1. 空跑预检（安全，查看当前软限位）
    python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task zero
    python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task limits

    # 2. 真实工装对零（请在机械臂装好对零工装后执行）
    python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task zero --allow-calibration

    # 3. 真实交互式限位标定（带零力矩辅助拖动时请扶稳无抱闸手臂）
    python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task limits --assist --hard-margin 0.05 --soft-margin 0.05 --allow-calibration

    # 4. 回滚至上次备份
    python sdk/python/examples/13_calibration.py gateway.local --task rollback --note "restore_prev" --allow-calibration

退出码：
    0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
"""

from __future__ import annotations

import argparse
import math
import sys

from shidou_sdk import Robot, SdkError, system_health_name, system_mode_name


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def non_negative_rad(text: str) -> float:
    value = float(text)
    if not (math.isfinite(value) and value >= 0.0):
        raise argparse.ArgumentTypeError("margin must be a non-negative finite number")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="演示解耦零位标定（zero）、非对称限位标定（limits）与回滚（rollback）（默认空跑）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task zero\n"
            "  python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task limits\n"
            "  python sdk/python/examples/13_calibration.py gateway.local --group left_arm --task limits --assist --allow-calibration\n"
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
        "--task",
        choices=("zero", "limits", "rollback"),
        default="zero",
        help="标定任务：zero（零位偏移）/ limits（非对称限位）/ rollback（回滚）（默认：zero）",
    )
    parser.add_argument(
        "--assist",
        action="store_true",
        help="标定期间开启零力矩辅助拖动（无抱闸手臂请人工扶稳）",
    )
    parser.add_argument(
        "--hard-margin",
        type=non_negative_rad,
        default=0.05,
        help="limits 任务在实测止挡外侧预留的硬限位裕度（rad，默认：0.05）",
    )
    parser.add_argument(
        "--soft-margin",
        type=non_negative_rad,
        default=0.05,
        help="limits 任务在实测止挡内侧收紧的软限位裕度（rad，默认：0.05）",
    )
    parser.add_argument(
        "--note",
        default="sdk_example",
        help="提交备注或回滚原因（默认：sdk_example）",
    )
    parser.add_argument(
        "--allow-calibration",
        action="store_true",
        help="确认已完成安全准备后，真正进入维护态执行标定或回滚",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    robot = None
    try:
        # 未传 --allow-calibration 时强制只读建连，确保不会误改板端标定参数。
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=not args.allow_calibration,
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

        print(
            f"Preflight: group={args.group} task={args.task} "
            f"has_brake={'true' if group_cap.has_brake else 'false'} "
            f"joints={len(group_cap.joints)}"
        )
        for joint in group_cap.joints:
            print(
                f"  {joint.joint_name}: soft=[{joint.soft_lower:.4f}, {joint.soft_upper:.4f}]"
            )

        if not args.allow_calibration:
            print(f"Dry run: pass --allow-calibration to execute {args.task} calibration")
            return 0

        if args.task == "zero":
            # 零位标定：请在机械臂已对齐零位工装后再执行。
            res = robot.calibrate_zero(
                group=args.group,
                assist=args.assist,
                note=args.note,
            )
            joints = res.data.get("joints", [])
            print(
                f"Zero calibration: ok={'true' if res.ok else 'false'} "
                f"joints={', '.join(str(j) for j in joints)}"
            )
        elif args.task == "limits":
            # 非对称限位标定：按提示将各关节轻推至物理上下止挡，不修改 zero_offset。
            res = robot.calibrate_limits(
                group=args.group,
                assist=args.assist,
                hard_margin=args.hard_margin,
                soft_margin=args.soft_margin,
            )
            print(f"Limit calibration: ok={'true' if res.ok else 'false'}")
            for item in res.data.get("results", []):
                print(
                    f"  {item['joint_name']}: "
                    f"hard=[{item['hard_lower']:.4f}, {item['hard_upper']:.4f}] "
                    f"soft=[{item['soft_lower']:.4f}, {item['soft_upper']:.4f}]"
                )
        else:
            # 回滚标定参数前必须先进入维护态，且无论成功或失败都要在 finally 中退出维护态。
            robot.enter_maintenance("calibrating", args.note)
            try:
                res = robot.client.calibrate_rollback(reason=args.note)
                print(f"Calibration rollback: {res}")
            finally:
                try:
                    robot.exit_maintenance()
                except Exception as err:
                    print(f"Warning: exit_maintenance failed: {err}", file=sys.stderr)
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            try:
                robot.close()
            except Exception as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
