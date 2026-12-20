"""Единое описание робота для сервера и отдельных окон."""
from iiwa_utils import converter


def build_description(settings):
    """Готовит URDF, параметры планирования и привязки сенсоров."""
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

    return robot_description, joint_limits_ros2, kinematics_ros2, active_cameras, camera_link_map
