from launch_ros.actions import Node


def make_rviz_nodes(settings, moveit_configs, use_sim_time: bool):
    """Закрытие RViz не завершает сервер.

    C-локаль для числовых параметров нужна, чтобы Qt не включал русскую
    десятичную запятую и RViz читал дробные параметры MoveIt как double.
    """
    rviz_launch = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", settings.digital_twin.rviz.config],
        output="log",
        additional_env={"LC_NUMERIC": "C"},
        parameters=[
            moveit_configs.robot_description,
            moveit_configs.robot_description_semantic,
            moveit_configs.robot_description_kinematics,
            moveit_configs.joint_limits,
            moveit_configs.planning_pipelines,
            {"use_sim_time": use_sim_time},
        ],
    )

    return [rviz_launch]
