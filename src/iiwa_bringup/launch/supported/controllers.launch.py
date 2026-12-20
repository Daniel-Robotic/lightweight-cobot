"""Launch-файл контроллеров для симуляции Gazebo и физического профиля FRI."""

from __future__ import annotations

import math

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from iiwa_utils import converter


def _setup_controllers(context, *args, **kwargs):
    """Создаёт действия контроллеров для выбранного профиля оборудования."""
    robot_name = LaunchConfiguration("robot_name").perform(context)
    description = LaunchConfiguration("description").perform(context)
    initial_positions_file = LaunchConfiguration("initial_positions_file").perform(context)
    simulate = LaunchConfiguration("simulate").perform(context).lower() in ("true", "1", "yes")
    controller_domain = str(context.launch_configurations.get("controller_domain", "") or "").strip()

    # Профиль симуляции Gazebo: controller_manager уже создан системным плагином
    # gz_ros2_control внутри сервера Gazebo; здесь только загружаем контроллеры.
    if simulate:
        timeout_raw = context.launch_configurations.get("simulation_timeout", "60")
        try:
            timeout = float(timeout_raw)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f"Некорректный таймаут готовности симуляции Gazebo: {timeout_raw!r}"
            ) from exc
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError(
                f"Таймаут готовности симуляции Gazebo должен быть положительным: {timeout_raw!r}"
            )

        manager_timeout = max(int(math.ceil(timeout)) + 10, 15)
        switch_timeout = max(int(math.ceil(timeout)) + 5, 10)
        # Таймаут ответа на сервисные вызовы load/configure/switch_controller:
        # дефолт spawner 10 с мал для запуска Gazebo в CI и приводит к повтору
        # switch_controller после успешной активации (STRICT abort).
        service_call_timeout = max(int(math.ceil(timeout)) + 10, 20)

        spawner_kwargs = {}
        if controller_domain:
            # Изолированный домен привода: спавнер общается только с
            # controller_manager внутри этого домена.
            spawner_kwargs["additional_env"] = {"ROS_DOMAIN_ID": controller_domain}
        spawner = Node(
            package="controller_manager",
            executable="spawner",
            name="gazebo_controller_spawner",
            output="screen",
            arguments=[
                "joint_state_broadcaster",
                "iiwa_arm_controller",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                str(manager_timeout),
                "--switch-timeout",
                str(switch_timeout),
                "--service-call-timeout",
                str(service_call_timeout),
            ],
            parameters=[{"use_sim_time": True}],
            **spawner_kwargs,
        )

        def _on_spawner_exit(event, _context):
            """Сообщает русскую причину, если спавнер контроллеров завершился ошибкой."""
            if event.returncode == 0 or event.returncode in (-2, -15, 130):
                return []
            reason = (
                "Не удалось загрузить или активировать контроллеры "
                "joint_state_broadcaster и iiwa_arm_controller "
                f"(код {event.returncode}). Симуляция остановлена без перехода на FRI."
            )
            return [LogInfo(msg=reason), Shutdown(reason=reason)]

        return [
            spawner,
            RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=_on_spawner_exit)),
        ]

    # Физический профиль FRI сохраняет собственный controller_manager.
    controller_path = LaunchConfiguration("controller_path").perform(context)
    controller = LaunchConfiguration("controller").perform(context)  # Режим: "jtc" | "forward"
    fri_cycle_ms = int(LaunchConfiguration("fri_cycle_ms").perform(context))
    joint_position_tau = LaunchConfiguration("joint_position_tau").perform(context)
    update_rate = 1000 // fri_cycle_ms

    xacro_args = {
        "initial_positions_file": initial_positions_file,
        "simulate": "false",
        "joint_position_tau": joint_position_tau,
    }
    robot_description = converter.load_robot_description(
        model_path=description,
        robot_name=robot_name,
        xacro_args=xacro_args,
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            {"robot_description": robot_description},
            controller_path,
            {"update_rate": update_rate},
        ],
    )

    jsb = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
        ],
    )

    cm = ["--controller-manager", "/controller_manager"]

    jtc_args = ["iiwa_arm_controller"] + cm
    if controller == "forward":
        jtc_args += ["--inactive"]

    # ForwardCommandController активен при controller=forward, иначе неактивен.
    forward_args = ["forward_position_controller"] + cm
    if controller != "forward":
        forward_args += ["--inactive"]

    jtc = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=jtc_args,
    )

    forward_controller = Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=forward_args,
    )

    jtc_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=jsb,
            on_exit=[jtc, forward_controller],
        )
    )

    return [
        ros2_control_node,
        jsb,
        jtc_after_jsb,
    ]


def generate_launch_description():
    """Объявляет аргументы обоих профилей и регистрирует настройку действий."""
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="iiwa7"),
        DeclareLaunchArgument("description", default_value=""),
        DeclareLaunchArgument("initial_positions_file", default_value=""),
        DeclareLaunchArgument("controller_path", default_value=""),
        DeclareLaunchArgument("simulate", default_value="false"),
        DeclareLaunchArgument("transform", default_value="0.25 0 0.79"),
        DeclareLaunchArgument("rotation", default_value="0 0 1 3.141592653589793"),
        DeclareLaunchArgument("controller_timer", default_value="50"),
        DeclareLaunchArgument("fri_cycle_ms", default_value="5"),
        DeclareLaunchArgument("joint_position_tau", default_value="0.04"),
        DeclareLaunchArgument("controller", default_value="jtc"),
        DeclareLaunchArgument("simulation_timeout", default_value="60"),
        DeclareLaunchArgument("controller_domain", default_value=""),
        OpaqueFunction(function=_setup_controllers),
    ])
