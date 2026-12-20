"""Узлы Motion Manager и MoveIt Servo для изолированного профиля этапа 08.

Профиль запускается явным аргументом motion_manager:=true в симуляции:
- Motion Manager работает в публичном домене и владеет всеми входами;
- MoveIt Servo и независимый узел защитного останова запускаются в отдельном
  домене привода; команды приводу идут только через контроллер JTC;
- явное включение сохраняет контракты этапов 03/06/07 с единым доменом и
  используется как штатный путь симуляции на этапах 12/15.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def _servo_params(moveit_configs, robot_description: str, use_sim_time: bool) -> list:
    """Формирует параметры установленного moveit_servo servo_node."""
    servo_config = {
        "publish_period": 0.05,
        "max_expected_latency": 0.2,
        "command_in_type": "speed_units",
        "scale": {
            "linear": 0.15,
            "rotational": 0.5,
            "joint": 0.4,
        },
        "incoming_command_timeout": 0.5,
        "command_out_type": "trajectory_msgs/JointTrajectory",
        "publish_joint_positions": True,
        "publish_joint_velocities": True,
        "publish_joint_accelerations": False,
        "use_smoothing": False,
        "smoothing_filter_plugin_name": "online_signal_smoothing::AccelerationLimitedPlugin",
        "is_primary_planning_scene_monitor": True,
        "check_octomap_collisions": False,
        "move_group_name": "iiwa_arm",
        "lower_singularity_threshold": 1.0e29,
        "hard_stop_singularity_threshold": 1.0e30,
        "leaving_singularity_threshold_multiplier": 2.0,
        "joint_limit_margins": [0.12],
        "pose_command_in_topic": "~/pose_target_cmds",
        "cartesian_command_in_topic": "~/delta_twist_cmds",
        "joint_command_in_topic": "~/delta_joint_cmds",
        "joint_topic": "/joint_states",
        "status_topic": "~/status",
        "command_out_topic": "/iiwa_arm_controller/joint_trajectory",
        "check_collisions": True,
        "collision_check_rate": 10.0,
        "self_collision_proximity_threshold": 0.01,
        "scene_collision_proximity_threshold": 0.02,
    }
    params = [
        {"moveit_servo": servo_config},
        {"update_period": 0.05},
        {"planning_group_name": "iiwa_arm"},
        {"robot_description": robot_description},
        moveit_configs.robot_description_semantic,
        moveit_configs.robot_description_kinematics,
        moveit_configs.joint_limits,
        {"use_sim_time": bool(use_sim_time)},
    ]
    return params


def make_motion_bridge_node(drive_domain: int):
    """Возвращает узел-мост публичного графа и изолированного домена привода."""
    return Node(
        package="iiwa_planning",
        executable="motion_domain_bridge",
        name="motion_domain_bridge",
        output="screen",
        additional_env={"IIWA_MOTION_DRIVE_DOMAIN": str(int(drive_domain))},
    )


def make_motion_nodes(settings, moveit_configs, robot_description: str, use_sim_time: bool, drive_domain: int):
    """Возвращает [motion_manager, servo_node, motion_safety_supervisor]."""
    config_share = Path(get_package_share_directory("iiwa_config"))
    description_share = Path(get_package_share_directory("iiwa_description"))
    tools_path = config_share / "config" / "tools.yaml"
    tool_xacro_path = description_share / "urdf" / "tools" / "tool_active.xacro"

    manager = Node(
        package="iiwa_planning",
        executable="motion_manager",
        name="motion_manager",
        output="screen",
        additional_env={"IIWA_MOTION_DRIVE_DOMAIN": str(int(drive_domain))},
        parameters=[{
            "drive_domain": int(drive_domain),
            "use_sim_time": bool(use_sim_time),
            "planning_group": settings.planning.planning_group,
            "pose_link": settings.planning.pose_link,
            "default_frame": settings.planning.default_frame,
            "planning_frame": "world",
            "joint_limits_path": settings.controller.moveit.joint_limits,
            "kinematics_path": settings.controller.moveit.kinematics,
            "controlled_stop_profile_path": settings.controller.moveit.controlled_stop,
            "stop_trace_dir": str(Path(tempfile.gettempdir()) / "iiwa_motion_traces"),
            "tools_path": str(tools_path),
            "srdf_path": settings.controller.moveit.srdf,
            "tool_active_xacro_path": str(tool_xacro_path),
            "tool_name": settings.tool.active,
            "servo_timeout": 0.5,
            "servo_command_ttl": 0.5,
            "servo_max_ttl": 2.0,
            "stop_velocity_tolerance": 0.05,
            "stop_timeout": 5.0,
            "plan_start_tolerance": 0.02,
            "joint_trajectory_pipeline": "pilz_industrial_motion_planner",
            "joint_trajectory_planner": "PTP",
            "joint_trajectory_velocity_scale": 0.3,
            "joint_trajectory_acceleration_scale": 0.3,
            "joint_trajectory_planning_time": 2.0,
            "joint_trajectory_smooth_ruckig": True,
        }],
    )

    safety_supervisor = Node(
        package="iiwa_planning",
        executable="motion_safety_supervisor",
        name="motion_safety_supervisor",
        output="screen",
        additional_env={"ROS_DOMAIN_ID": str(int(drive_domain))},
        parameters=[{
            "confirm_timeout": 0.6,
            "stale_timeout": 0.3,
            "velocity_threshold": 0.05,
        }],
    )

    servo = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        output="screen",
        additional_env={"ROS_DOMAIN_ID": str(int(drive_domain))},
        parameters=_servo_params(moveit_configs, robot_description, use_sim_time),
    )
    return [manager, servo, safety_supervisor]
