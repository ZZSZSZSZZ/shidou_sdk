"""Launch file for the off-board shidou_bridge ROS 2 / MoveIt 2 adapter."""

from __future__ import annotations

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    def cfg(name: str) -> str:
        return LaunchConfiguration(name).perform(context).strip()

    bridge_args = [
        "--backend",
        "ros2",
        "--adapter",
        "ros2",
        "--host",
        cfg("host"),
        "--port",
        cfg("port"),
        "--https-port",
        cfg("https_port"),
        "--default-mode",
        cfg("default_mode"),
        "--trajectory-rate-hz",
        cfg("trajectory_rate_hz"),
        "--lidar-rate-hz",
        cfg("lidar_rate_hz"),
        "--cmd-vel-watchdog-ms",
        cfg("cmd_vel_watchdog_ms"),
    ]

    for flag, key in (
        ("--sn", "sn"),
        ("--cert-path", "cert_path"),
        ("--cert-fingerprint", "cert_fingerprint"),
        ("--cache-dir", "cache_dir"),
        ("--urdf-out", "urdf_out"),
        ("--srdf-out", "srdf_out"),
    ):
        value = cfg(key)
        if value:
            bridge_args.extend([flag, value])

    sync_assets = cfg("sync_assets").lower() in ("true", "1", "yes")
    bridge_args.append("--sync-assets" if sync_assets else "--no-sync-assets")

    if cfg("verbose").lower() in ("true", "1", "yes"):
        bridge_args.append("--verbose")

    actions = [
        Node(
            package="shidou_bridge",
            executable="shidou_bridge",
            name="shidou_bridge",
            output="screen",
            arguments=bridge_args,
        )
    ]

    start_rsp = cfg("start_robot_state_publisher").lower() in ("true", "1", "yes")
    urdf_file = cfg("urdf_file") or cfg("urdf_out")
    if start_rsp and urdf_file:
        urdf_path = Path(urdf_file)
        if not urdf_path.is_file():
            raise RuntimeError(f"urdf_file does not exist: {urdf_path}")
        rsp_kwargs = {
            "package": "robot_state_publisher",
            "executable": "robot_state_publisher",
            "name": "robot_state_publisher",
            "output": "screen",
            "parameters": [{"robot_description": urdf_path.read_text(encoding="utf-8")}],
        }
        ns = cfg("namespace")
        if ns:
            rsp_kwargs["namespace"] = ns
        actions.append(Node(**rsp_kwargs))

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="7443"),
            DeclareLaunchArgument("https_port", default_value="8443"),
            DeclareLaunchArgument("sn", default_value=""),
            DeclareLaunchArgument("cert_path", default_value=""),
            DeclareLaunchArgument("cert_fingerprint", default_value=""),
            DeclareLaunchArgument("sync_assets", default_value="true"),
            DeclareLaunchArgument("cache_dir", default_value=""),
            DeclareLaunchArgument("urdf_out", default_value=""),
            DeclareLaunchArgument("srdf_out", default_value=""),
            DeclareLaunchArgument("default_mode", default_value="CSP"),
            DeclareLaunchArgument("trajectory_rate_hz", default_value="50.0"),
            DeclareLaunchArgument("lidar_rate_hz", default_value="5.0"),
            DeclareLaunchArgument("cmd_vel_watchdog_ms", default_value="250"),
            DeclareLaunchArgument("verbose", default_value="false"),
            DeclareLaunchArgument("start_robot_state_publisher", default_value="false"),
            DeclareLaunchArgument("urdf_file", default_value=""),
            DeclareLaunchArgument("namespace", default_value=""),
            OpaqueFunction(function=_launch_setup),
        ]
    )
