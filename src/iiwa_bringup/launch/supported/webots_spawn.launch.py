"""Launch-файл мира и драйвера Webots (только симуляционный профиль)."""

import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

from iiwa_utils import converter


def _spawn_setup(context, *args, **kwargs):
    """Готовит параметры драйвера и создаёт действия запуска Webots."""
    robot_name = LaunchConfiguration("robot_name").perform(context)
    description = LaunchConfiguration("description").perform(context)
    world = LaunchConfiguration("world").perform(context)
    controller = LaunchConfiguration("controller").perform(context)
    initial_positions_file = LaunchConfiguration("initial_positions_file").perform(context)

    robot_description = converter.load_robot_description(
        model_path=description,
        robot_name=robot_name,
        xacro_args={
            "simulate": "true",
            "initial_positions_file": initial_positions_file,
        },
    )

    # Описание робота нельзя передать через -p key:=value: YAML-парсер rcl
    # не принимает XML с кавычками и угловыми скобками. Объединяем все
    # параметры в один временный файл и передаём через --params-file.
    # Минимальный словарь включает префикс --ros-args, необходимый
    # WebotsController в командной строке.
    with open(controller, "r", encoding="utf-8") as f:
        controller_cfg = yaml.safe_load(f) or {}

    combined = {
        "/**": {"ros__parameters": {
            "robot_description": robot_description,
            "set_robot_state_publisher": False,
        }}
    }
    combined.update(controller_cfg)

    with tempfile.NamedTemporaryFile(
        mode="w", suffix=".yaml", delete=False, prefix="iiwa7_webots_"
    ) as f:
        yaml.dump(combined, f, default_flow_style=False, allow_unicode=True)
        params_file = f.name

    # Импортируем Webots только в симуляционном профиле.
    from webots_ros2_driver.webots_controller import WebotsController
    from webots_ros2_driver.webots_launcher import WebotsLauncher

    webots = WebotsLauncher(world=world, ros2_supervisor=True)

    driver = WebotsController(
        robot_name=robot_name,
        parameters=[
            {"use_sim_time": True},  # Словарь включает префикс --ros-args
            params_file,             # Файл передаётся как --params-file
        ],
        respawn=True,
    )

    shutdown_on_webots_exit = RegisterEventHandler(
        OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])
    )

    return [
        webots,
        webots._supervisor,
        driver,
        shutdown_on_webots_exit,
    ]


def generate_launch_description():
    """Регистрирует отложенную настройку запуска Webots."""
    return LaunchDescription([OpaqueFunction(function=_spawn_setup)])
