# TODO: код на будущее

import os
import re
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _patch_proto_controller(proto_path: str):
    """Заменяет пустой контроллер PROTO на внешний контроллер exec."""
    pattern = r'(field\s+SFString\s+controller\s+)"void"'
    replacement = r'\1"exec"'
    proto = Path(proto_path)
    text = proto.read_text(encoding="utf-8")
    new_text, count = re.subn(pattern, replacement, text)

    if count != 0:
        proto.write_text(new_text, encoding="utf-8")


def _after_xacro(context, *args, **kwargs):
    """Выполняется после xacro2proto: патчит PROTO и запускает Webots и RSP."""
    proto_path = kwargs["proto_path"]
    # Проверяем существование файла PROTO
    if not Path(proto_path).exists():
        raise RuntimeError(f"Ожидаемый файл PROTO не найден: {proto_path}")

    # Патчим контроллер PROTO
    _patch_proto_controller(proto_path)

    # Импортируем Webots только при фактическом запуске этого launch-файла
    from webots_ros2_driver.webots_launcher import WebotsLauncher

    # Создаём действия, которые запускаются после xacro2proto
    world_path = LaunchConfiguration("world").perform(context)
    webots = WebotsLauncher(world=world_path, ros2_supervisor=True)

    # robot_state_publisher запускается вместе с Webots
    robot_description_sub: Command = kwargs["robot_description_sub"]
    robot_description_str = robot_description_sub.perform(context)
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description_str,
            "use_sim_time": True,
        }],
    )

    # Возвращаем действия, которые launch подключит после xacro2proto
    return [webots, rsp_node]


def _runtime_setup(context, *args, **kwargs):
    """Подготавливает конвертацию XACRO в PROTO и отложенный запуск Webots."""
    # Получаем значения аргументов запуска
    model_path = LaunchConfiguration("model").perform(context)
    protos_path = LaunchConfiguration("protos_path").perform(context)
    robot_name = LaunchConfiguration("robot_name").perform(context)
    tool_slot = LaunchConfiguration("tool_slot").perform(context)
    transform_proto = LaunchConfiguration("transform_proto").perform(context)
    rotation_proto = LaunchConfiguration("rotation_proto").perform(context)

    # Убеждаемся, что каталог для PROTO существует
    os.makedirs(protos_path, exist_ok=True)

    proto_output = f"{protos_path}/{robot_name}.proto"   # Явное расширение .proto

    xacro2proto_node = Node(
        package="webots_ros2_importer",
        executable="xacro2proto",
        name="xacro2proto",
        output="screen",
        arguments=[
            "--input", str(model_path),
            "--output", proto_output,
            "--tool-slot", str(tool_slot),
            "--translation", str(transform_proto).replace(",", " "),
            "--rotation", str(rotation_proto).replace(",", " "),
        ],
    )

    # После завершения xacro2proto патчим PROTO и запускаем Webots и RSP
    after_xacro = RegisterEventHandler(
        OnProcessExit(
            target_action=xacro2proto_node,
            on_exit=[
                OpaqueFunction(
                    function=_after_xacro,
                    kwargs={
                        "proto_path": proto_output,
                        "robot_description_sub": kwargs["robot_description_sub"],
                    },
                )
            ],
        )
    )

    return [xacro2proto_node, after_xacro]


def generate_launch_description():
    """Объявляет аргументы экспериментального запуска XACRO через PROTO."""
    description_pkg = "iiwa_description"

    declare_model_arg = DeclareLaunchArgument(
        name="model",
        default_value=PathJoinSubstitution([
            FindPackageShare(description_pkg),
            "urdf",
            "iiwa7.urdf.xacro",
        ]),
    )

    declare_robot_name_arg = DeclareLaunchArgument(name="robot_name", default_value="iiwa7")
    declare_world_arg = DeclareLaunchArgument(
        name="world",
        default_value=PathJoinSubstitution([
            FindPackageShare(description_pkg),
            "worlds",
            "simple_world.wbt",
        ]),
    )
    declare_proto_arg = DeclareLaunchArgument(
        name="protos_path",
        default_value=PathJoinSubstitution([
            FindPackageShare(description_pkg),
            "protos",
        ]),
    )
    declare_transform_arg = DeclareLaunchArgument(
        name="transform_proto",
        default_value="0 0 0",
    )
    declare_rotation_arg = DeclareLaunchArgument(
        name="rotation_proto",
        default_value="0 0 1 0",
    )
    declare_tool_arg = DeclareLaunchArgument(name="tool_slot", default_value="link7_ee")

    robot_description_cmd = Command([
        "xacro ", LaunchConfiguration("model"),
        " robot_name:=", LaunchConfiguration("robot_name"),
    ])

    runtime_setup = OpaqueFunction(
        function=_runtime_setup,
        kwargs={"robot_description_sub": robot_description_cmd},
    )

    return LaunchDescription([
        declare_model_arg,
        declare_robot_name_arg,
        declare_world_arg,
        declare_proto_arg,
        declare_transform_arg,
        declare_rotation_arg,
        declare_tool_arg,
        runtime_setup,
    ])
