from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _positive_int(value: str, label: str) -> int:
    parsed = int(value)
    if not 1 <= parsed <= 65535:
        raise ValueError(f"{label} 必须在 1..65535 之间")
    return parsed


def _launch_nodes(context):
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if mode not in {"mock", "real"}:
        raise ValueError("mode 只能是 mock 或 real")

    share = get_package_share_directory("otis_cabinet_bridge")
    config_file = os.path.join(share, "config", f"{mode}.yaml")

    bridge_overrides = {}
    cabinet_ip = LaunchConfiguration("cabinet_ip").perform(context).strip()
    cabinet_port = LaunchConfiguration("cabinet_port").perform(context).strip()
    if cabinet_ip:
        bridge_overrides["cabinet_ip"] = cabinet_ip
    if cabinet_port:
        bridge_overrides["cabinet_port"] = _positive_int(
            cabinet_port, "cabinet_port"
        )

    web_overrides = {}
    web_port = LaunchConfiguration("web_port").perform(context).strip()
    if web_port:
        web_overrides["web_port"] = _positive_int(web_port, "web_port")

    nodes = []
    if mode == "mock":
        nodes.append(
            Node(
                package="otis_cabinet_bridge",
                executable="mock_cabinet",
                name="otis_mock_cabinet",
                output="screen",
                parameters=[config_file],
            )
        )

    nodes.extend(
        [
            Node(
                package="otis_cabinet_bridge",
                executable="cabinet_bridge",
                name="otis_cabinet_bridge",
                output="screen",
                parameters=[config_file, bridge_overrides],
            ),
            Node(
                package="otis_cabinet_bridge",
                executable="web_gateway",
                name="otis_cabinet_web",
                output="screen",
                parameters=[config_file, web_overrides],
            ),
        ]
    )
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode",
                default_value="mock",
                description="运行模式：mock 或 real",
            ),
            DeclareLaunchArgument(
                "cabinet_ip",
                default_value="",
                description="覆盖 YAML 中的真实柜 IP；留空使用配置文件",
            ),
            DeclareLaunchArgument(
                "cabinet_port",
                default_value="",
                description="覆盖 YAML 中的真实柜 TCP 端口",
            ),
            DeclareLaunchArgument(
                "web_port",
                default_value="",
                description="覆盖 YAML 中的 WebUI 端口",
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )

