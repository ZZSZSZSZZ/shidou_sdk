#!/usr/bin/env python3
"""04_subscribe — 实时订阅全局状态与关节反馈（回调 / 轮询双模式，只读示例）。

适用场景：
    需要持续获取机器人状态和关节位置/速度/力矩时使用。本例演示两种消费方式：
    - 回调模式（默认）：SDK 后台分发线程收到消息即触发回调，适合事件驱动/界面刷新；
      注意回调里共享数据要加锁，且切忌做耗时阻塞操作。
    - 轮询模式（--poll）：业务主循环自行调用 next_message() 拉取最新帧，
      无回调线程竞争，最适合集成到自有控制主循环或确定性仿真循环。
    两种模式都会列出最新反馈中所有在线关节（过滤掉 COMM_LOST 关节）。

重要提示：
    回调与轮询共享同一个有界队列，请勿对同一个订阅对象混用两种方式；
    队列满时会自动丢弃最旧帧，保证网络接收线程不被拖慢。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制权或使能电机。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    # 回调模式（默认监听 2 秒）
    python sdk/python/examples/04_subscribe.py gateway.local

    # 轮询模式并指定监听 5 秒
    python sdk/python/examples/04_subscribe.py gateway.local --poll --duration 5.0

退出码：
    0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
"""

from __future__ import annotations

import argparse
import sys
import threading
import time

from shidou_sdk import Robot, SdkError, system_health_name, system_mode_name


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def duration_seconds(text: str) -> float:
    value = float(text)
    if not (0.0 < value <= 30.0):
        raise argparse.ArgumentTypeError("duration must be in (0, 30]")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="实时订阅全局状态与关节反馈，演示回调模式（默认）与无锁轮询模式（--poll）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/04_subscribe.py gateway.local\n"
            "  python sdk/python/examples/04_subscribe.py gateway.local --poll --duration 5\n"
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
        "--poll",
        action="store_true",
        help="改用轮询模式（next_message）接收，适合自有控制主循环",
    )
    parser.add_argument(
        "--duration",
        type=duration_seconds,
        default=2.0,
        help="监听时长（秒），范围 (0, 30]（默认：2.0）",
    )
    return parser.parse_args()


def state_label(value) -> str:
    name = getattr(value, "name", None)
    return str(name) if name else str(value)


def print_summary(state_count: int, feedback_count: int, state, feedback) -> None:
    print(f"Global state updates: {state_count}")
    print(f"Motion feedback updates: {feedback_count}")
    if state is None:
        print("No global state received")
    else:
        motion = state.motion
        sys_mode = system_mode_name(motion.system_mode) if motion is not None else "UNSPECIFIED"
        print(f"Latest state: health={system_health_name(state.system_health)} system_mode={sys_mode}")
    if feedback is None:
        print("No motion feedback received")
    else:
        online_items = [
            item
            for item in feedback.items
            if state_label(item.state) != "ACTUATOR_STATE_COMM_LOST"
        ]
        print(
            f"Latest feedback: tick_seq={feedback.tick_seq} items={len(feedback.items)} "
            f"online={len(online_items)}"
        )
        # pos/vel/torque 已归一化至 URDF 关节方向（旋转关节 rad、rad/s、Nm）。
        for item in online_items:
            print(
                f"  {item.joint_name}: pos={item.position:.4f} "
                f"vel={item.velocity:.4f} torque={item.torque:.4f}"
            )
        if not online_items:
            print("  No online joints")


def main() -> int:
    args = parse_args()
    robot = None
    state_sub = None
    feedback_sub = None
    try:
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=True,
        )
        if args.poll:
            # 轮询模式：回调传 None，queue_size=64 为有界队列容量（满时丢弃最旧帧防阻塞）。
            # 切勿对同一个订阅对象同时注册回调又调用 next_message()。
            state_sub = robot.on_global_state(None, queue_size=64)
            feedback_sub = robot.on_motion_feedback(None, queue_size=64)
            print(f"Polling for {args.duration:.1f} seconds...")
            deadline = time.monotonic() + args.duration
            state_count = 0
            feedback_count = 0
            latest_state = None
            latest_feedback = None
            while time.monotonic() < deadline:
                state_msg = state_sub.next_message(timeout=0.05)
                if state_msg is not None:
                    state_count += 1
                    latest_state = state_msg
                fb_msg = feedback_sub.next_message(timeout=0.05)
                if fb_msg is not None:
                    feedback_count += 1
                    latest_feedback = fb_msg
            state_dropped = state_sub.dropped
            feedback_dropped = feedback_sub.dropped
            state_sub.close()
            feedback_sub.close()
            state_sub = None
            feedback_sub = None
            print_summary(state_count, feedback_count, latest_state, latest_feedback)
            # 若 dropped > 0，说明业务消费速度跟不上推送频率，可增大 queue_size 或精简处理逻辑。
            print(f"Queue stats: state_dropped={state_dropped} feedback_dropped={feedback_dropped}")
        else:
            # 回调模式：回调在后台分发线程执行，读写共享变量时必须加锁，且勿做耗时操作。
            lock = threading.Lock()
            counts = {"state": 0, "feedback": 0}
            latest_state = None
            latest_feedback = None

            def on_state(state):
                nonlocal latest_state
                with lock:
                    counts["state"] += 1
                    latest_state = state

            def on_feedback(feedback):
                nonlocal latest_feedback
                with lock:
                    counts["feedback"] += 1
                    latest_feedback = feedback

            state_sub = robot.on_global_state(on_state, queue_size=64)
            feedback_sub = robot.on_motion_feedback(on_feedback, queue_size=64)
            print(f"Listening for {args.duration:.1f} seconds...")
            time.sleep(args.duration)
            # 先关闭订阅停止回调线程，再读取汇总数据，确保无并发写入竞争。
            state_dropped = state_sub.dropped
            feedback_dropped = feedback_sub.dropped
            state_sub.close()
            feedback_sub.close()
            state_sub = None
            feedback_sub = None
            with lock:
                print_summary(counts["state"], counts["feedback"], latest_state, latest_feedback)
            # 若 dropped > 0，说明回调处理耗时偏长或队列偏小，请精简回调逻辑或增大 queue_size。
            print(f"Queue stats: state_dropped={state_dropped} feedback_dropped={feedback_dropped}")
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        # 推荐收尾顺序：先关闭所有订阅，再关闭机器人连接。
        for sub in (state_sub, feedback_sub):
            if sub is not None:
                try:
                    sub.close()
                except Exception as err:
                    print(f"Warning: subscription close failed: {err}", file=sys.stderr)
        if robot is not None:
            try:
                robot.close()
            except Exception as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
