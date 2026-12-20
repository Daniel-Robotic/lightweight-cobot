from launch_ros.actions import Node


def make_rviz_nodes(settings, moveit_configs, joint_limits_ros2, kinematics_ros2, use_sim_time: bool):
    """Закрытие RViz не завершает сервер."""
    rviz_launch = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", settings.digital_twin.rviz.config],
        output="log",
        parameters=[
            moveit_configs.robot_description,
            moveit_configs.robot_description_semantic,
            moveit_configs.planning_pipelines,
            joint_limits_ros2,
            kinematics_ros2,
            {"use_sim_time": use_sim_time},
        ],
    )

    return [rviz_launch]
