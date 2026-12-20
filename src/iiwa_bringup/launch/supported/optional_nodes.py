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


def make_visualization_node(
    settings,
    *,
    setting_path: str = "",
    host: str = "",
    port: int = 0,
    use_sim_time: bool = False,
) -> Node:
    """Создаёт узел интерактивной сцены Gzweb без оконной среды."""
    config_path = Path(setting_path) if setting_path else (
        Path(get_package_share_directory("iiwa_config"))
        / "config"
        / "setting.yaml"
    )
    if not config_path.is_file():
        raise FileNotFoundError(
            f"Не найден профиль iiwa_visualization: {config_path}"
        )
    return Node(
        package="iiwa_visualization",
        executable="iiwa_visualization_server",
        output="screen",
        name="iiwa_visualization",
        parameters=[{
            "host": str(host),
            "port": int(port),
            "api_host": "127.0.0.1",
            "api_port": int(settings.web.port),
            "config_path": str(config_path),
            "gz_launch_port": 0,
            "gz_launch_root": "",
            "use_sim_time": bool(use_sim_time),
        }],
    )
