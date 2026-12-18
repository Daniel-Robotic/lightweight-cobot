"""Основной launch-файл запуска робота в симуляции Webots или на FRI."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from iiwa_utils import converter, setting_loader

from supported.moveit_nodes import make_moveit_nodes
from supported.rviz_nodes import make_rviz_nodes
from supported.optional_nodes import make_foxglove_node, make_web_server_node


# Таймер контроллера для текущего запуска Webots до перехода на Gazebo на этапе 03.
_WEBOTS_CONTROLLER_TIMER = "50"


def _context_value(context, name: str) -> str:
    """Возвращает значение аргумента запуска или пустую строку, если он не задан."""
    value = context.launch_configurations.get(name)
    return "" if value is None else str(value)


def _runtime_overrides(context) -> dict:
    """Собирает временные переопределения runtime из аргументов запуска."""
    overrides = {}
    runtime_mode = _context_value(context, "runtime_mode").strip()
    runtime_backend = _context_value(context, "runtime_backend").strip()
    runtime_viewer = _context_value(context, "runtime_viewer").strip()
    if runtime_mode:
        overrides["runtime.mode"] = runtime_mode
    else:
        simulate = _context_value(context, "simulate").strip().lower()
        if simulate != "":
            overrides["runtime.mode"] = (
                "simulation" if simulate in ("true", "1", "yes", "да") else "real"
            )
    if runtime_backend:
        overrides["runtime.backend"] = runtime_backend
    if runtime_viewer:
        overrides["runtime.viewer"] = runtime_viewer
    return overrides


def resolve_launch_settings(context):
    """Единый резолвер эффективных настроек launch без записи в YAML."""
    settings_path = _context_value(context, "setting")
    if not settings_path:
        settings_path = LaunchConfiguration("setting").perform(context)
    return setting_loader.build_settings(
        settings_path=settings_path,
        check_files=True,
        overrides=_runtime_overrides(context),
    )


def _runtime_setup(context, *args, **kwargs):
    """Формирует действия запуска в зависимости от эффективного профиля runtime."""
    setup = []

    settings = resolve_launch_settings(context)
    simulate = settings.runtime.mode == "simulation"

    joint_limits_ros2 = converter.wrap_for_ros2_params(
        settings.controller.moveit.joint_limits,
        "robot_description_planning",
    )
    kinematics_ros2 = converter.wrap_for_ros2_params(
        settings.controller.moveit.kinematics,
        "robot_description_kinematics",
    )

    description_path = settings.robot.description
    use_sim_time = simulate

    if simulate:
        xacro_args = {
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "simulate": "true",
        }
    else:
        xacro_args = {
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "robot_ip": settings.robot.ip,
            "fri_port": str(settings.robot.port),
            "simulate": "false",
            "joint_position_tau": str(settings.robot.joint_position_tau),
        }

    robot_description = converter.load_robot_description(
        model_path=description_path,
        robot_name=settings.robot.name,
        xacro_args=xacro_args,
    )

    # Публикация описания робота
    setup.append(Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            {"use_sim_time": use_sim_time},
        ],
    ))

    # Профилизация оборудования: симулятор подключается только в режиме simulate
    if simulate:
        setup.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("iiwa_bringup"), "launch", "supported", "webots_spawn.launch.py",
                ])
            ),
            launch_arguments={
                "robot_name": str(settings.robot.name),
                "description": str(settings.robot.description),
                "world": str(settings.digital_twin.gazebo.world),
                "transform": str(settings.digital_twin.gazebo.pose.position),
                "rotation": str(settings.digital_twin.gazebo.pose.orientation),
                "controller_timer": _WEBOTS_CONTROLLER_TIMER,
                "controller": str(settings.controller.controller_path),
                "initial_positions_file": str(settings.controller.moveit.initial_positions),
            }.items(),
        ))

        # Ленивый импорт: физический профиль не загружает модули Webots.
        from supported.simulation_nodes import make_simulation_nodes

        setup += make_simulation_nodes(settings)

    # Контроллеры: профиль симуляции и физический профиль разделены аргументами
    if simulate:
        controller_args = {
            "robot_name": settings.robot.name,
            "description": description_path,
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "controller_path": settings.controller.controller_path,
            "simulate": "true",
            "transform": str(settings.digital_twin.gazebo.pose.position),
            "rotation": str(settings.digital_twin.gazebo.pose.orientation),
            "controller_timer": _WEBOTS_CONTROLLER_TIMER,
        }
    else:
        controller_args = {
            "robot_name": settings.robot.name,
            "description": description_path,
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "controller_path": settings.controller.controller_path,
            "simulate": "false",
            "fri_cycle_ms": str(settings.robot.fri_cycle_ms),
            "joint_position_tau": str(settings.robot.joint_position_tau),
            "controller": settings.robot.active_controller,
        }

    setup.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("iiwa_bringup"), "launch", "supported", "controllers.launch.py",
            ])
        ),
        launch_arguments={k: str(v) for k, v in controller_args.items()}.items(),
    ))

    # Узлы MoveIt
    moveit_configs, moveit_nodes = make_moveit_nodes(settings, robot_description, use_sim_time)
    setup += moveit_nodes

    # Узел визуализации RViz
    setup += make_rviz_nodes(settings, moveit_configs, joint_limits_ros2, kinematics_ros2, use_sim_time)

    # Опциональные сервисы
    if settings.foxglove.enabled:
        setup.append(make_foxglove_node(settings, use_sim_time))

    if settings.web.enabled:
        setup.append(make_web_server_node(settings, use_sim_time))

    return setup


def generate_launch_description():
    """Объявляет аргументы запуска и регистрирует функцию настройки."""
    declare_simulate = DeclareLaunchArgument(
        name="simulate",
        default_value="false",
        description="true = симуляция Webots, false = физический робот через FRI",
    )

    declare_rviz = DeclareLaunchArgument(
        name="rviz",
        default_value="false",
        description="true = запустить RViz",
    )

    declare_setting = DeclareLaunchArgument(
        name="setting",
        default_value=PathJoinSubstitution(
            [FindPackageShare("iiwa_config"), "config", "setting.yaml"]
        ),
        description="Путь к файлу настроек",
    )

    declare_runtime_mode = DeclareLaunchArgument(
        name="runtime_mode",
        default_value="",
        description="Временное переопределение runtime.mode: simulation | real",
    )

    declare_runtime_backend = DeclareLaunchArgument(
        name="runtime_backend",
        default_value="",
        description="Временное переопределение runtime.backend: local | docker",
    )

    declare_runtime_viewer = DeclareLaunchArgument(
        name="runtime_viewer",
        default_value="",
        description="Временное переопределение runtime.viewer: web | gui | headless",
    )

    return LaunchDescription([
        declare_simulate,
        declare_rviz,
        declare_setting,
        declare_runtime_mode,
        declare_runtime_backend,
        declare_runtime_viewer,
        OpaqueFunction(function=_runtime_setup),
    ])
