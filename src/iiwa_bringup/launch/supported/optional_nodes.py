"""Опциональные узлы: Foxglove, веб-API этапа 12 и сцена браузера этапа 13."""

from dataclasses import asdict
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def make_foxglove_node(settings, use_sim_time: bool) -> Node:
    """Создаёт узел foxglove_bridge с параметрами профиля настроек."""
    params = asdict(settings.foxglove)
    params.pop("enabled")
    params["use_sim_time"] = use_sim_time

    return Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        output="screen",
        name="foxglove_bridge",
        parameters=[params],
    )


def make_web_server_node(settings, use_sim_time: bool) -> Node:
    """Создаёт узел версионированного REST/WebSocket API /api/v1."""
    return Node(
        package="iiwa_web",
        executable="iiwa_web_server",
        output="screen",
        name="iiwa_web_server",
        parameters=[{
            "host": settings.web.host,
            "port": settings.web.port,
            "joint_limits_path": settings.web.joint_limits,
            "use_sim_time": use_sim_time,
        }],
    )
