#!/usr/bin/env python3
"""01_connect — 连接机器人网关并打印握手身份信息（只读入门示例）。

适用场景：
    第一次接入 Shidou 机器人时，用来验证网络可达、TLS 信任校验是否通过，
    以及本机 SDK 与网关的协议契约（protocol_major / schema_hash）是否兼容。
    业务开发初始化连接时，也可参考本例的建连与收尾写法。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制租约，
    也不会使能或驱动任何电机，可放心在真机上直接运行。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/01_connect.py gateway.local
    python sdk/python/examples/01_connect.py gateway.local --port 7443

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
        description="连接机器人网关并打印握手身份信息（只读，不获取控制权、不使能电机）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/01_connect.py gateway.local\n"
            "  python sdk/python/examples/01_connect.py 127.0.0.1 --port 7443\n"
            "\n"
            "退出码：0=成功，2=参数错误，1=SDK/运行错误"
        ),
    )
    parser.add_argument(
        "host",
        nargs="?",
        default="127.0.0.1",
        help="网关主机名或 IP（默认：127.0.0.1，真机常用 gateway.local）",
    )
    parser.add_argument(
        "--port",
        type=port_number,
        default=7443,
        help="网关控制面 TLS 端口，范围 1..65535（默认：7443）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    robot = None
    try:
        # read_only=True 以 viewer 角色只读建连，避免抢占他人正在持有的控制权。
        # connect() 内部会自动完成 TLS 1.3 信任链校验与 hello 协议握手校验。
        robot = Robot.connect(
            args.host,
            port=args.port,
            read_only=True,
        )
        # 排查连不上或版本不匹配时，优先核对这 4 个握手字段：
        #   sn / role：当前连到哪台机器人、当前会话角色（viewer 只读 / operator 可控）
        #   protocol_major：主协议版本，必须与网关一致，否则握手阶段直接拒绝
        #   schema_hash / spec_semver：契约哈希与语义化版本，用于确认接口定义是否同步
        print(f"Connected to {robot.sn} as {robot.role}")
        print(f"  protocol_major: {robot.protocol_major}")
        print(f"  schema_hash: {robot.schema_hash}")
        print(f"  spec_semver: {robot.spec_semver}")
        return 0
    except SdkError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    finally:
        # 无论成功或异常，务必显式 close() 释放 TLS 连接与后台线程资源。
        if robot is not None:
            try:
                robot.close()
            except SdkError as err:
                print(f"Warning: close failed: {err}", file=sys.stderr)
            print("Connection closed")


if __name__ == "__main__":
    raise SystemExit(main())
