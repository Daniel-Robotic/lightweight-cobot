"""Launch-файл контроллеров для симуляции Webots и физического профиля FRI."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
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

    # Профиль симуляции Webots
    if simulate:
        transform = LaunchConfiguration("transform").perform(context)
        rotation = LaunchConfiguration("rotation").perform(context)
        controller_timer = LaunchConfiguration("controller_timer").perform(context)

        xacro_args = {
            "initial_positions_file": initial_positions_file,
            "simulate": "true",
        }
        robot_description = converter.load_robot_description(
            model_path=description,
            robot_name=robot_name,
            xacro_args=xacro_args,
        )

        # Импортируем Webots только в симуляционном профиле.
        from webots_ros2_driver.urdf_spawner import URDFSpawner

        tmo = ["--controller-manager-timeout", str(controller_timer)]

        spawner_urdf = URDFSpawner(
            name=robot_name,
            robot_description=robot_description,
            translation=transform,
            rotation=rotation,
        )

        jsb = Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["joint_state_broadcaster"] + tmo,
            parameters=[{"use_sim_time": True}],
        )

        jtc = Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=["iiwa_arm_controller"] + tmo,
            parameters=[{"use_sim_time": True}],
        )

        jtc_after_jsb = RegisterEventHandler(
            OnProcessExit(
                target_action=jsb,
                on_exit=[jtc],
            )
        )

        return [spawner_urdf, jsb, jtc_after_jsb]

    # Физический профиль FRI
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
        DeclareLaunchArgument("transform", default_value="-0.25 0 0.79"),
        DeclareLaunchArgument("rotation", default_value="0 0 1 0"),
        DeclareLaunchArgument("controller_timer", default_value="50"),
        DeclareLaunchArgument("fri_cycle_ms", default_value="5"),
        DeclareLaunchArgument("joint_position_tau", default_value="0.04"),
        DeclareLaunchArgument("controller", default_value="jtc"),
        OpaqueFunction(function=_setup_controllers),
    ])
