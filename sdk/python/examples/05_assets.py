#!/usr/bin/env python3
"""05_assets — 拉取并缓存机器人模型资源（URDF / SRDF / 网格，只读示例）。

适用场景：
    可视化界面、运动规划器或仿真器需要读取机器人 URDF/SRDF 与网格文件时使用。
    资源通过网关 :8443 HTTPS 资产面下载，并按整体摘要 assets_sha256 校验落盘：
    - 首次调用：下载缺失文件并校验后原子写入 <cache_dir>/<assets_sha256>/；
    - 再次调用：只要机型模型摘要未变化，直接命中本地缓存（cache_hit=true，零下载）。

    注意：本例不传 --cache-dir 时默认落在系统临时目录；
    正式业务应用建议指定持久化目录（例如 /var/cache/shidou_assets），避免重启后重复下载。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制权或使能电机。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/05_assets.py gateway.local
    python sdk/python/examples/05_assets.py gateway.local --cache-dir /var/cache/shidou_assets
    python sdk/python/examples/05_assets.py gateway.local --https-port 8443

退出码：
    0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
"""

from __future__ import annotations

import argparse
import os
import sys
import tempfile

from shidou_sdk import Robot, SdkError


def port_number(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return value


def default_cache_dir() -> str:
    # 未指定时回落到系统临时目录，便于开箱演示；正式程序请使用持久化缓存路径。
    return os.path.join(tempfile.gettempdir(), "shidou-assets-example")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="从网关 HTTPS 资产面拉取 URDF/SRDF/网格模型资源，并演示本地缓存命中（只读）。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/05_assets.py gateway.local\n"
            "  python sdk/python/examples/05_assets.py gateway.local --cache-dir /var/cache/shidou_assets\n"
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
        "--https-port",
        type=port_number,
        default=8443,
        help="网关模型资源 HTTPS 端口，范围 1..65535（默认：8443）",
    )
    parser.add_argument(
        "--cache-dir",
        default=None,
        help="本地模型缓存目录（默认：<系统临时目录>/shidou-assets-example）",
    )
    args = parser.parse_args()
    if args.cache_dir is not None and not args.cache_dir.strip():
        parser.error("--cache-dir must not be empty")
    return args


def print_result(result) -> None:
    print(f"  cache_hit: {'true' if result.cache_hit else 'false'}")
    print(f"  files_downloaded: {result.files_downloaded}")
    print(f"  cache_path: {result.cache_path}")


def main() -> int:
    args = parse_args()
    cache_dir = args.cache_dir if args.cache_dir is not None else default_cache_dir()
    robot = None
    try:
        # 必须同时传入 https_port 与 cache_dir，fetch_model_assets_cached() 才能按 SHA-256 校验缓存。
        robot = Robot.connect(
            args.host,
            port=args.port,
            https_port=args.https_port,
            read_only=True,
            cache_dir=cache_dir,
        )
        # 首次调用：若本地尚无对应 assets_sha256 目录，则下载校验并原子落盘。
        print("First call (downloads if needed):")
        print_result(robot.fetch_model_assets_cached())
        # 第二次调用：摘要未变时直接命中缓存（cache_hit=true, files_downloaded=0）。
        print("Second call:")
        print_result(robot.fetch_model_assets_cached())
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
