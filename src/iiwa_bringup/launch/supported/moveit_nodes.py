from pathlib import Path

import yaml
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _load_yaml(path: Path) -> dict:
    """Загружает профиль MoveIt и проверяет его наличие."""
    if not path.is_file():
        raise FileNotFoundError(f"Не найден профиль MoveIt: {path}")
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Профиль MoveIt должен быть словарём: {path}")
    return data


def _load_planning_profiles(settings):
    """Загружает профили OMPL, Pilz, CHOMP, STOMP и планирования из config/moveit."""
    config_dir = Path(settings.controller.moveit.moveit_cpp).resolve().parent
    pipelines = ["ompl", "pilz_industrial_motion_planner", "chomp", "stomp"]
    profiles = {
        "ompl": _load_yaml(config_dir / "ompl_planning.yaml"),
        "pilz_industrial_motion_planner": _load_yaml(
            config_dir / "pilz_industrial_motion_planner_planning.yaml"
        ),
        "chomp": _load_yaml(config_dir / "chomp_planning.yaml"),
        "stomp": _load_yaml(config_dir / "stomp_planning.yaml"),
    }
    profile_path = config_dir / "planning_profile.yaml"
    _load_yaml(profile_path)
    return pipelines, profiles, str(profile_path)


def _controllers_config_path(settings, motion_manager_enabled: bool) -> str:
    """Выбирает профиль контроллеров MoveIt для Motion Manager или прямого привода."""
    configured = str(settings.controller.moveit.moveit_controllers)
    if motion_manager_enabled:
        return configured
    direct = Path(configured).with_name("moveit_controllers_direct.yaml")
    return str(direct) if direct.is_file() else configured


def build_moveit_config(
    settings, robot_description, use_sim_time, motion_manager_enabled: bool = False
):
    """Общие конвейеры и описание для MoveIt и RViz."""
    # Сопоставления XACRO должны соответствовать профилю оборудования:
    # симуляция не должна получать FRI-плагин в описании робота.
    mappings = {
        "initial_positions_file": settings.controller.moveit.initial_positions,
        "simulate": "true" if use_sim_time else "false",
    }
    if not use_sim_time:
        mappings.update({
            "robot_ip": settings.robot.ip,
            "fri_port": str(settings.robot.port),
            "joint_position_tau": str(settings.robot.joint_position_tau),
        })

    moveit_configs = (
        MoveItConfigsBuilder("iiwa7", package_name="iiwa_config")
        .robot_description(
            file_path=settings.robot.description,
            mappings=mappings,
        )
        .robot_description_semantic(file_path=settings.controller.moveit.srdf)
        .robot_description_kinematics(file_path=settings.controller.moveit.kinematics)
        .joint_limits(file_path=settings.controller.moveit.joint_limits)
        .pilz_cartesian_limits(file_path=settings.controller.moveit.pilz_limits)
        .trajectory_execution(
            file_path=_controllers_config_path(settings, motion_manager_enabled)
        )
        .moveit_cpp(file_path=settings.controller.moveit.moveit_cpp)
        .to_moveit_configs()
    )

    pipelines, profiles, profile_path = _load_planning_profiles(settings)
    moveit_configs.planning_pipelines = {
        "planning_pipelines": pipelines,
        "default_planning_pipeline": "ompl",
        **profiles,
    }
    # MoveItCpp/MoveItPy читает список конвейеров из planning_pipelines.pipeline_names.
    moveit_configs.moveit_cpp["planning_pipelines"] = {"pipeline_names": pipelines}

    moveit_configs.robot_description = {"robot_description": robot_description}
    return moveit_configs, profile_path


def make_moveit_nodes(settings, robot_description: str, use_sim_time: bool, motion_manager_enabled: bool = False):
    """Возвращает (moveit_configs, [move_group, planning_native, move_to_pose_server])."""
    moveit_configs, profile_path = build_moveit_config(
        settings, robot_description, use_sim_time, motion_manager_enabled
    )
    common_params = [
        moveit_configs.to_dict(),
        {"robot_description": robot_description},
        {"use_sim_time": use_sim_time},
    ]

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            *common_params,
            {
                "capabilities": (
                    "pilz_industrial_motion_planner/MoveGroupSequenceAction "
                    "pilz_industrial_motion_planner/MoveGroupSequenceService"
                ),
            },
        ],
    )

    planning_native = Node(
        package="iiwa_planning",
        executable="planning_native",
        output="screen",
        parameters=[
            *common_params,
            {
                "planning_group": settings.planning.planning_group,
                "pose_link": settings.planning.pose_link,
            },
        ],
    )

    move_to_pose_server = Node(
        package="iiwa_planning",
        executable="move_to_pose_server",
        output="screen",
        parameters=[
            *common_params,
            {
                "pose_link": settings.planning.pose_link,
                "planning_group": settings.planning.planning_group,
                "default_frame": settings.planning.default_frame,
                "planning_attempts": settings.planning.planning_attempts,
                "planning_profile_path": profile_path,
                "benchmark_profile_path": settings.controller.moveit.benchmark,
                # При включённом Motion Manager старые действия /cobot/*
                # отключаются: единственный владелец движения — диспетчер.
                "motion_manager_enabled": bool(motion_manager_enabled),
            },
        ],
    )

    return moveit_configs, [move_group, planning_native, move_to_pose_server]
