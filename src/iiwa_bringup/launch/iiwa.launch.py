"""Основной launch-файл запуска робота в симуляции Gazebo или на FRI."""

import math
import os
import sys
import tempfile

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
from supported.optional_nodes import (
    make_foxglove_node,
    make_visualization_node,
    make_web_server_node,
)
from supported.motion_nodes import make_motion_bridge_node, make_motion_nodes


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


def _simulation_timeout(context) -> float:
    """Читает и проверяет настраиваемый таймаут готовности симуляции."""
    raw = _context_value(context, "simulation_timeout").strip() or "60"
    try:
        timeout = float(raw)
    except ValueError as exc:
        raise ValueError(
            f"Некорректный таймаут готовности симуляции Gazebo: {raw!r}"
        ) from exc
    if not math.isfinite(timeout) or timeout <= 0.0:
        raise ValueError(
            f"Таймаут готовности симуляции Gazebo должен быть положительным: {raw!r}"
        )
    return timeout


def _motion_manager_settings(context, simulate: bool) -> tuple[bool, int, str]:
    """Читает явное включение Motion Manager и вычисляет домен привода.

    В симуляционном профиле motion_manager:=true включает Motion Manager
    этапа 09 и помещает контроллер привода в отдельный ROS_DOMAIN_ID.
    Явное включение сохранено после приёмки 09: контракты этапов 03/06/07
    проверяют прямой доступ к контроллеру в едином домене и не должны
    ослабляться; физический профиль FRI не затрагивается, а этапы 12/15
    используют motion_manager:=true как штатный путь симуляционного исполнения.
    """
    raw = _context_value(context, "motion_manager").strip().lower()
    enabled = raw in ("true", "1", "yes", "да", "on")
    if not enabled:
        return False, 0, ""
    if not simulate:
        raise ValueError(
            "Motion Manager этапа 08 включается только в симуляционном профиле; "
            "физический профиль FRI не затрагивается"
        )
    public_domain_raw = os.environ.get("ROS_DOMAIN_ID", "0").strip() or "0"
    try:
        public_domain = int(public_domain_raw)
    except ValueError as exc:
        raise ValueError(
            f"Некорректный ROS_DOMAIN_ID публичного графа: {public_domain_raw!r}"
        ) from exc
    drive_raw = _context_value(context, "motion_drive_domain").strip()
    if drive_raw:
        try:
            drive_domain = int(drive_raw)
        except ValueError as exc:
            raise ValueError(
                f"Некорректный домен привода motion_drive_domain: {drive_raw!r}"
            ) from exc
    else:
        drive_domain = (public_domain + 116) % 232
        if drive_domain == public_domain:
            drive_domain = (public_domain + 1) % 232
    if drive_domain < 0 or drive_domain > 232:
        raise ValueError(
            f"Домен привода motion_drive_domain вне диапазона ROS 2 [0; 232]: {drive_domain}"
        )
    if drive_domain == public_domain:
        raise ValueError(
            "Домен привода motion_drive_domain должен отличаться от ROS_DOMAIN_ID публичного графа"
        )
    return True, int(drive_domain), str(drive_domain)


def _runtime_setup(context, *args, **kwargs):
    """Формирует действия запуска в зависимости от эффективного профиля runtime."""
    setup = []

    settings = resolve_launch_settings(context)
    simulate = settings.runtime.mode == "simulation"
    motion_manager_enabled, drive_domain, drive_domain_text = _motion_manager_settings(
        context, simulate
    )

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
    active_cameras = []
    camera_link_map = {}

    if simulate:
        # Камеры разрешаются только в симуляционном профиле; выключенные
        # записи не создают сенсоров и публикаторов.
        from iiwa_utils.camera_profile import (
            inject_link_cameras_into_urdf,
            resolve_camera_configs,
            resolve_gazebo_link_map,
        )

        entries = list(settings.digital_twin.gazebo.camera_entries)
        active_cameras = resolve_camera_configs(
            [entry.path for entry in entries],
            [entry.points_enabled for entry in entries],
        )
        camera_link_map = {}
        xacro_args = {
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "simulate": "true",
            "controller_config": settings.controller.controller_path,
        }
    else:
        xacro_args = {
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "robot_ip": settings.robot.ip,
            "fri_port": str(settings.robot.port),
            "simulate": "false",
            "joint_position_tau": str(settings.robot.joint_position_tau),
        }

    # Один XACRO и один robot_description для публикации, Gazebo и MoveIt.
    robot_description = converter.load_robot_description(
        model_path=description_path,
        robot_name=settings.robot.name,
        xacro_args=xacro_args,
    )
    if simulate and active_cameras:
        robot_description = inject_link_cameras_into_urdf(
            robot_description, active_cameras
        )
        camera_link_map = resolve_gazebo_link_map(robot_description, active_cameras)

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

    simulation_timeout = _simulation_timeout(context) if simulate else 0.0

    # Контроллеры: профиль симуляции Gazebo и физический профиль разделены аргументами
    if simulate:
        controller_args = {
            "robot_name": settings.robot.name,
            "description": description_path,
            "initial_positions_file": settings.controller.moveit.initial_positions,
            "controller_path": settings.controller.controller_path,
            "simulate": "true",
            "simulation_timeout": str(simulation_timeout),
        }
        if motion_manager_enabled:
            controller_args["controller_domain"] = drive_domain_text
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

    controllers_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("iiwa_bringup"), "launch", "supported", "controllers.launch.py",
            ])
        ),
        launch_arguments={k: str(v) for k, v in controller_args.items()}.items(),
    )

    # Узлы MoveIt
    moveit_configs, moveit_nodes = make_moveit_nodes(
        settings, robot_description, use_sim_time,
        motion_manager_enabled=motion_manager_enabled,
    )
    if motion_manager_enabled:
        moveit_nodes += make_motion_nodes(
            settings, moveit_configs, robot_description, use_sim_time, drive_domain
        )

    # Узел визуализации RViz
    rviz_nodes = make_rviz_nodes(
        settings,
        moveit_configs,
        joint_limits_ros2,
        kinematics_ros2,
        use_sim_time,
    )

    # Опциональные сервисы
    optional_nodes = []
    if settings.foxglove.enabled:
        optional_nodes.append(make_foxglove_node(settings, use_sim_time))

    if settings.web.enabled:
        optional_nodes.append(make_web_server_node(settings, use_sim_time))

    # Интерактивная сцена в браузере запускается только в симуляции при
    # viewer=web и включённом API /api/v1 (через него идут все управляющие команды).
    visualization_flag = _context_value(context, "visualization").strip().lower()
    visualization_enabled = visualization_flag in ("", "true", "1", "yes", "да", "on")
    if (
        simulate
        and visualization_enabled
        and settings.runtime.viewer == "web"
        and settings.web.enabled
    ):
        visualization_host = _context_value(context, "visualization_host").strip()
        visualization_port_raw = _context_value(context, "visualization_port").strip()
        visualization_port = 0
        if visualization_port_raw:
            try:
                visualization_port = int(visualization_port_raw)
            except ValueError as exc:
                raise ValueError(
                    "Некорректный порт сцены visualization_port: "
                    f"{visualization_port_raw!r}"
                ) from exc
            if visualization_port <= 0 or visualization_port > 65535:
                raise ValueError(
                    "Порт сцены visualization_port должен быть в диапазоне [1; 65535]: "
                    f"{visualization_port}"
                )
        optional_nodes.append(
            make_visualization_node(
                settings,
                host=visualization_host,
                port=visualization_port,
                setting_path=_context_value(context, "setting"),
                use_sim_time=False,
            )
        )

    if simulate:
        # Узлы движения запускаются только после подтверждения готовности Gazebo.
        fd, reason_file = tempfile.mkstemp(prefix="iiwa7_gazebo_ready_", suffix=".reason")
        os.close(fd)

        # Ленивый импорт: физический профиль не загружает модули Gazebo.
        from supported.simulation_nodes import make_simulation_nodes

        if motion_manager_enabled:
            # Мост запускается до готовности: controller_manager в домене
            # привода получает robot_description, а публичный граф — /joint_states.
            setup.append(make_motion_bridge_node(drive_domain))
        setup.append(controllers_include)
        setup += make_simulation_nodes(
            settings,
            timeout=simulation_timeout,
            reason_file=reason_file,
            on_ready_actions=[*moveit_nodes, *rviz_nodes, *optional_nodes],
            cameras=active_cameras,
            camera_link_map=camera_link_map,
            server_env={"ROS_DOMAIN_ID": drive_domain_text} if motion_manager_enabled else None,
            watchdog_controller_domain=drive_domain_text if motion_manager_enabled else "",
        )
    else:
        setup.append(controllers_include)
        setup += moveit_nodes
        setup += rviz_nodes
        setup += optional_nodes

    return setup


def generate_launch_description():
    """Объявляет аргументы запуска и регистрирует функцию настройки."""
    declare_simulate = DeclareLaunchArgument(
        name="simulate",
        default_value="false",
        description="true = симуляция Gazebo, false = физический робот через FRI",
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

    declare_simulation_timeout = DeclareLaunchArgument(
        name="simulation_timeout",
        default_value="60",
        description="Таймаут готовности симуляции Gazebo (секунды, системные часы)",
    )

    declare_motion_manager = DeclareLaunchArgument(
        name="motion_manager",
        default_value="false",
        description="Явно включить Motion Manager этапа 09 и изоляцию привода (только симуляция; штатный путь этапов 12/15)",
    )

    declare_motion_drive_domain = DeclareLaunchArgument(
        name="motion_drive_domain",
        default_value="",
        description="ROS_DOMAIN_ID внутреннего домена привода (пусто — вычисляется автоматически)",
    )

    declare_visualization = DeclareLaunchArgument(
        name="visualization",
        default_value="true",
        description="Запустить интерактивную сцену iiwa_visualization (в симуляции при runtime.viewer=web)",
    )

    declare_visualization_host = DeclareLaunchArgument(
        name="visualization_host",
        default_value="",
        description="Адрес прослушивания сцены (пусто — из раздела visualization)",
    )

    declare_visualization_port = DeclareLaunchArgument(
        name="visualization_port",
        default_value="",
        description="Порт сцены iiwa_visualization (пусто — из раздела visualization)",
    )

    return LaunchDescription([
        declare_simulate,
        declare_rviz,
        declare_setting,
        declare_runtime_mode,
        declare_runtime_backend,
        declare_runtime_viewer,
        declare_simulation_timeout,
        declare_motion_manager,
        declare_motion_drive_domain,
        declare_visualization,
        declare_visualization_host,
        declare_visualization_port,
        OpaqueFunction(function=_runtime_setup),
    ])
