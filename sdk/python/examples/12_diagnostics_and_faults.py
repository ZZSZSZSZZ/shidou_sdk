#!/usr/bin/env python3
"""12_diagnostics_and_faults — 一键读取身份、控制归属、网关状态、传感器、控制器、故障历史与诊断（只读）。

适用场景：
    日常巡检、排查“是谁占着控制租约”、查看最近故障记录或确认网关/传感器在线状态时使用。
    可安全运行在生产真机或联调机上，无需申请任何控制租约。

安全说明：
    本示例以 read_only=True（viewer 角色）只读连接，不会抢占控制权，也不会使能或驱动任何电机。

运行用法（复制即用）：
    # 先安装 SDK：pip install ./sdk/python
    python sdk/python/examples/12_diagnostics_and_faults.py gateway.local
    python sdk/python/examples/12_diagnostics_and_faults.py gateway.local --fault-limit 20

退出码：
    0 = 成功；2 = 参数错误；1 = SDK/运行错误。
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


def fault_limit_value(text: str) -> int:
    value = int(text)
    if not 1 <= value <= 100:
        raise argparse.ArgumentTypeError("fault-limit must be in 1..100")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="只读汇总机器人身份、控制权归属、网关状态、传感器、控制器、活跃动作、故障历史与诊断。",
        epilog=(
            "使用示例：\n"
            "  python sdk/python/examples/12_diagnostics_and_faults.py gateway.local\n"
            "  python sdk/python/examples/12_diagnostics_and_faults.py gateway.local --fault-limit 20\n"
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
        "--fault-limit",
        type=fault_limit_value,
        default=10,
        help="拉取最近故障历史的最大条数，范围 1..100（默认：10）",
    )
    return parser.parse_args()


def _names_from_items(items, fallback_key: str = "id") -> list[str]:
    names: list[str] = []
    if not isinstance(items, list):
        return names
    for item in items:
        if isinstance(item, dict):
            name = item.get("name") or item.get(fallback_key) or ""
            state = item.get("state")
            if name and state:
                names.append(f"{name}({state})")
            elif name:
                names.append(str(name))
        elif item:
            names.append(str(item))
    return names


def main() -> int:
    args = parse_args()
    robot = None
    try:
        # 使用 read_only=True（viewer 角色），对正在运行任务的机器人完全零干扰。
        robot = Robot.connect(args.host, port=args.port, read_only=True)
        client = robot.client

        # 1. 设备身份（sn / 别名 / 硬件型号）
        identity = client.get_identity()
        print(
            f"Identity: sn={identity.get('sn', robot.sn)} "
            f"alias={identity.get('alias', identity.get('model', '-'))} "
            f"sku={identity.get('hardware_sku', identity.get('variant', '-'))}"
        )

        # 2. 控制租约归属（排查“为什么 acquire_control 被拒绝 / 被谁占用”）
        ownership = client.get_ownership()
        leases = ownership.get("leases", []) if isinstance(ownership, dict) else []
        print(f"Ownership: active_leases={len(leases) if isinstance(leases, list) else 0}")
        if isinstance(leases, list):
            for entry in leases:
                if isinstance(entry, dict):
                    owner = entry.get("owner_id") or entry.get("display_name") or "-"
                    mask = entry.get("group_mask", 0)
                    print(f"  lease owner={owner} group_mask=0x{int(mask):x}")

        # 3. 网关自身状态与 HTTPS 资产服务健康度
        gw_status = client.get_gateway_status()
        gw_state = gw_status.get("status", "ok") if isinstance(gw_status, dict) else "unknown"
        sessions = gw_status.get("sessions", gw_status.get("active_sessions", "-")) if isinstance(gw_status, dict) else "-"
        https_info = gw_status.get("https") if isinstance(gw_status, dict) else None
        https_state = (
            "enabled" if isinstance(https_info, dict) and https_info.get("enabled", True) else "n/a"
        )
        print(f"Gateway: status={gw_state} sessions={sessions} https={https_state}")

        # 4. 传感器列表
        sensors_resp = client.list_sensors()
        sensors = sensors_resp.get("sensors", []) if isinstance(sensors_resp, dict) else []
        sensor_names = _names_from_items(sensors)
        print(
            f"Sensors: {len(sensors) if isinstance(sensors, list) else 0}"
            + (f" [{', '.join(sensor_names)}]" if sensor_names else "")
        )

        # 5. 控制器列表
        ctrl_resp = client.list_controllers()
        controllers = ctrl_resp.get("controllers", []) if isinstance(ctrl_resp, dict) else []
        ctrl_names = _names_from_items(controllers)
        print(
            f"Controllers: {len(controllers) if isinstance(controllers, list) else 0}"
            + (f" [{', '.join(ctrl_names)}]" if ctrl_names else "")
        )

        # 6. 当前活跃异步动作
        active_resp = client.list_active_actions()
        actions = active_resp.get("actions", []) if isinstance(active_resp, dict) else []
        print(f"Active actions: {len(actions) if isinstance(actions, list) else 0}")

        # 7. 最近故障历史账本
        faults_resp = client.get_fault_history(args.fault_limit)
        faults = faults_resp.get("faults", []) if isinstance(faults_resp, dict) else []
        fault_count = len(faults) if isinstance(faults, list) else 0
        print(f"Fault history (limit={args.fault_limit}): {fault_count}")
        if isinstance(faults, list):
            for entry in faults[:5]:
                if isinstance(entry, dict):
                    code = entry.get("code", entry.get("fault_code", "-"))
                    summary = entry.get("message") or entry.get("short_code") or entry.get("summary") or ""
                    print(f"  fault code={code} {summary}".rstrip())

        # 8. 综合诊断快照
        diag = client.get_diagnostics()
        diag_status = diag.get("status", "ok") if isinstance(diag, dict) else "unknown"
        checks = diag.get("checks", []) if isinstance(diag, dict) else []
        print(
            f"Diagnostics: status={diag_status} "
            f"checks={len(checks) if isinstance(checks, list) else 0}"
        )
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
