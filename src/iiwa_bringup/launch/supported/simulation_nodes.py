"""Узлы симуляционного профиля Gazebo Harmonic.

Запускает сервер ros_gz_sim, мост /clock GZ→ROS через ros_gz_bridge,
создание модели робота из общего robot_description через ros_gz_sim create
и узел-сторож готовности. MoveIt и остальные узлы запускаются только после
подтверждения готовности; при ошибке или таймауте запуск завершается с
понятной русской причиной и не переходит на физический профиль FRI.
"""

from __future__ import annotations

import atexit
import json
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import (
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def _axis_angle_to_rpy(
    ax: float, ay: float, az: float, angle: float
) -> tuple[float, float, float]:
    """Преобразует ось и угол поворота настроек в roll, pitch, yaw для Gazebo."""
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-12 or abs(angle) < 1e-12:
        return 0.0, 0.0, 0.0
    x, y, z = ax / norm, ay / norm, az / norm
    half = angle / 2.0
    s = math.sin(half)
    qx, qy, qz, qw = x * s, y * s, z * s, math.cos(half)

    sinr = 2.0 * (qw * qx + qy * qz)
    cosr = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (qw * qy - qz * qx)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _pose_xyz_rpy(pose) -> tuple[float, float, float, float, float, float]:
    """Разбирает позу digital_twin.gazebo.pose в x, y, z, roll, pitch, yaw."""
    position_parts = str(pose.position).replace(",", " ").split()
    if len(position_parts) != 3:
        raise ValueError(
            "Позиция робота Gazebo должна содержать три числа x y z, "
            f"получено: {pose.position!r}"
        )
    try:
        x, y, z = (float(part) for part in position_parts)
    except ValueError as exc:
        raise ValueError(
            f"Некорректная позиция робота Gazebo: {pose.position!r}"
        ) from exc

    orientation_parts = str(pose.orientation).replace(",", " ").split()
    try:
        values = [float(part) for part in orientation_parts]
    except ValueError as exc:
        raise ValueError(
            f"Некорректная ориентация робота Gazebo: {pose.orientation!r}"
        ) from exc
    if len(values) == 4:
        roll, pitch, yaw = _axis_angle_to_rpy(*values)
    elif len(values) == 3:
        roll, pitch, yaw = values
    else:
        raise ValueError(
            "Ориентация робота Gazebo должна быть задана осью и углом "
            f"(четыре числа) или roll pitch yaw (три числа), получено: {pose.orientation!r}"
        )
    return x, y, z, roll, pitch, yaw


def _simulation_environment() -> list:
    """Готовит окружение Gazebo с установленным share описания робота и плагином."""
    description_share = Path(get_package_share_directory("iiwa_description"))
    resource_root = str(description_share.parent)
    existing_resources = [
        item
        for item in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep)
        if item
    ]
    if resource_root not in existing_resources:
        existing_resources.append(resource_root)

    gz_prefix = Path(get_package_prefix("gz_ros2_control"))
    plugin_dirs = [
        item
        for item in os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(os.pathsep)
        if item
    ]
    for candidate in (gz_prefix / "lib",):
        candidate_text = str(candidate)
        if candidate_text not in plugin_dirs:
            plugin_dirs.append(candidate_text)

    return [
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            os.pathsep.join(existing_resources),
        ),
        SetEnvironmentVariable(
            "GZ_SIM_SYSTEM_PLUGIN_PATH",
            os.pathsep.join(plugin_dirs),
        ),
    ]


def _world_name_from_sdf(world_path: str) -> str:
    """Определяет имя мира Gazebo из файла SDF."""
    try:
        root = ET.parse(world_path).getroot()
        world = root.find("world")
        if world is not None and world.get("name"):
            return str(world.get("name"))
    except Exception:
        pass
    return Path(world_path).stem or "workspace"


def make_simulation_nodes(
    settings,
    *,
    timeout: float,
    reason_file: str,
    on_ready_actions: list | None = None,
    cameras: list | None = None,
    camera_link_map: dict | None = None,
    server_env: dict | None = None,
    watchdog_controller_domain: str = "",
) -> list:
    """Возвращает действия сервера Gazebo, моста /clock, спавна модели и сторожа."""
    ready_actions = list(on_ready_actions or [])
    world_path = str(settings.digital_twin.gazebo.world)
    if not Path(world_path).is_file():
        raise FileNotFoundError(f"Не найден файл мира Gazebo: {world_path}")
    world_name = _world_name_from_sdf(world_path)

    # Подготовка активных камер: сенсоры добавляются только во временный мир
    # и/или URDF; выключенные камеры не создают сенсоров Gazebo.
    from iiwa_utils.camera_profile import (
        build_camera_node_payload,
        prepare_runtime_world,
        resolve_camera_configs,
    )

    if cameras is None:
        entries = list(settings.digital_twin.gazebo.camera_entries)
        cameras = resolve_camera_configs(
            [entry.path for entry in entries],
            [entry.points_enabled for entry in entries],
        )
    runtime_world_path = world_path
    runtime_world_tmp = ""
    runtime_world_dir = ""
    if cameras:
        runtime_world_dir = tempfile.mkdtemp(prefix="iiwa_cameras_world_")
        # Имя файла мира сохраняется, чтобы диагностика и проверки видели
        # исходный мир (например, workspace.sdf), но содержимое — с сенсорами.
        runtime_world_tmp = os.path.join(runtime_world_dir, Path(world_path).name)
        prepare_runtime_world(world_path, runtime_world_tmp, cameras)
        runtime_world_path = runtime_world_tmp

        def _cleanup_runtime_world() -> None:
            """Удаляет временный мир с сенсорами камер и его каталог."""
            if runtime_world_tmp:
                try:
                    Path(runtime_world_tmp).unlink(missing_ok=True)
                except OSError:
                    pass
            if runtime_world_dir:
                try:
                    os.rmdir(runtime_world_dir)
                except OSError:
                    pass

        atexit.register(_cleanup_runtime_world)

    x, y, z, roll, pitch, yaw = _pose_xyz_rpy(settings.digital_twin.gazebo.pose)

    server_kwargs = {}
    if server_env:
        # Сервер Gazebo вместе с плагином gz_ros2_control и JTC работает в
        # изолированном домене привода, отдельном от публичного графа.
        server_kwargs["additional_env"] = dict(server_env)
    server = Node(
        package="ros_gz_sim",
        executable="gzserver",
        name="gazebo_server",
        output="screen",
        parameters=[{
            "world_sdf_file": runtime_world_path,
            "world_sdf_string": "",
            "initial_sim_time": 0.0,
            "verbosity_level": 3,
        }],
        **server_kwargs,
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gazebo_clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        parameters=[{"use_sim_time": True}],
    )

    spawn_model = Node(
        package="ros_gz_sim",
        executable="create",
        name="gazebo_spawn_model",
        output="screen",
        parameters=[{
            "name": str(settings.robot.name),
            "topic": "/robot_description",
            "x": x,
            "y": y,
            "z": z,
            "R": roll,
            "P": pitch,
            "Y": yaw,
            "use_sim_time": True,
        }],
    )

    # Мост сервисов мира и потока поз с изолированными именами ROS-сервисов.
    gazebo_bridge_prefix = f"/gazebo_bridge/{world_name}"
    simulation_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gazebo_simulation_bridge",
        output="screen",
        arguments=[
            f"/world/{world_name}/control@ros_gz_interfaces/srv/ControlWorld",
            f"/world/{world_name}/create@ros_gz_interfaces/srv/SpawnEntity",
            f"/world/{world_name}/remove@ros_gz_interfaces/srv/DeleteEntity",
            f"/world/{world_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose",
            f"/world/{world_name}/pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "--ros-args",
            "-r", f"/world/{world_name}/control:={gazebo_bridge_prefix}/control",
            "-r", f"/world/{world_name}/create:={gazebo_bridge_prefix}/create",
            "-r", f"/world/{world_name}/remove:={gazebo_bridge_prefix}/remove",
            "-r", f"/world/{world_name}/set_pose:={gazebo_bridge_prefix}/set_pose",
            "-r", f"/world/{world_name}/pose/info:={gazebo_bridge_prefix}/pose_info",
        ],
    )

    simulation_node = Node(
        package="iiwa_simulation",
        executable="iiwa_simulation",
        name="iiwa_simulation",
        output="screen",
        parameters=[{
            "mode": "simulation",
            "world_name": world_name,
            "world_path": world_path,
            "planning_frame": "world",
            "robot_name": settings.robot.name,
            "tool_link": settings.planning.pose_link,
            "robot_base_x": x,
            "robot_base_y": y,
            "robot_base_z": z,
            "robot_base_roll": roll,
            "robot_base_pitch": pitch,
            "robot_base_yaw": yaw,
            "control_service": f"{gazebo_bridge_prefix}/control",
            "create_service": f"{gazebo_bridge_prefix}/create",
            "delete_service": f"{gazebo_bridge_prefix}/remove",
            "set_pose_service": f"{gazebo_bridge_prefix}/set_pose",
            "pose_bridge_topic": f"{gazebo_bridge_prefix}/pose_info",
            "use_sim_time": False,
        }],
    )
    ready_actions.append(simulation_node)

    camera_node = None
    if cameras:
        payload = build_camera_node_payload(
            cameras,
            world_name,
            str(settings.robot.name),
            gazebo_link_map=camera_link_map,
        )
        camera_node = Node(
            package="iiwa_simulation",
            executable="iiwa_cameras",
            name="iiwa_cameras",
            output="screen",
            parameters=[{
                "camera_configs": json.dumps(payload, ensure_ascii=False),
                "use_sim_time": True,
            }],
        )

    watchdog_arguments = [
        "--timeout",
        f"{float(timeout):.3f}",
        "--reason-file",
        str(reason_file),
    ]
    if watchdog_controller_domain:
        watchdog_arguments += [
            "--controller-domain",
            str(watchdog_controller_domain),
        ]
    watchdog = Node(
        package="iiwa_bringup",
        executable="simulation_watchdog",
        name="simulation_watchdog",
        output="screen",
        arguments=watchdog_arguments,
        parameters=[{"use_sim_time": False}],
    )

    supervisor_args = []
    if watchdog_controller_domain:
        supervisor_args = ["--controller-domain", str(watchdog_controller_domain)]
    supervisor_node = Node(
        package="iiwa_bringup",
        executable="controller_supervisor",
        name="simulation_controller_supervisor",
        output="screen",
        arguments=supervisor_args,
        parameters=[{
            "world_sdf_file": runtime_world_path,
            "server_domain": str((server_env or {}).get("ROS_DOMAIN_ID", "") or ""),
            "spawn_name": str(settings.robot.name),
            "spawn_topic": "/robot_description",
            "spawn_x": float(x),
            "spawn_y": float(y),
            "spawn_z": float(z),
            "spawn_R": float(roll),
            "spawn_P": float(pitch),
            "spawn_Y": float(yaw),
            "spawn_use_sim_time": True,
        }],
    )
    ready_actions.append(supervisor_node)

    def _read_reason(default: str) -> str:
        path = Path(reason_file)
        try:
            text = path.read_text(encoding="utf-8").strip()
        except OSError:
            text = ""
        finally:
            try:
                path.unlink(missing_ok=True)
            except OSError:
                pass
        return text or default

    def _on_server_exit(event, _context):
        if event.returncode in (0, -2, -15, 130):
            return []
        reason = (
            f"Сервер Gazebo завершился с ошибкой (код {event.returncode}). "
            "Симуляция остановлена, переход на физический профиль FRI не выполняется."
        )
        return [LogInfo(msg=reason), Shutdown(reason=reason)]

    def _on_spawn_exit(event, _context):
        if event.returncode == 0:
            return [LogInfo(msg="Модель робота создана в Gazebo из robot_description.")]
        reason = (
            f"Не удалось создать модель робота в Gazebo (код {event.returncode}). "
            "Симуляция остановлена, переход на физический профиль FRI не выполняется."
        )
        return [LogInfo(msg=reason), Shutdown(reason=reason)]

    def _on_watchdog_exit(event, _context):
        if event.returncode == 0:
            try:
                Path(reason_file).unlink(missing_ok=True)
            except OSError:
                pass
            return [
                LogInfo(msg="Готовность Gazebo подтверждена, запуск узлов MoveIt."),
                *ready_actions,
            ]
        if event.returncode in (-2, -15, 130, -9):
            return []
        reason = _read_reason(
            "Таймаут готовности симуляции Gazebo: узел-сторож завершился "
            f"с кодом {event.returncode}. Переход на физический профиль FRI не выполняется."
        )
        return [LogInfo(msg=reason), Shutdown(reason=reason)]

    actions = [
        *_simulation_environment(),
        server,
        clock_bridge,
        simulation_bridge,
        spawn_model,
        *( [camera_node] if camera_node is not None else [] ),
        watchdog,
        RegisterEventHandler(OnProcessExit(target_action=server, on_exit=_on_server_exit)),
        RegisterEventHandler(OnProcessExit(target_action=spawn_model, on_exit=_on_spawn_exit)),
        RegisterEventHandler(OnProcessExit(target_action=watchdog, on_exit=_on_watchdog_exit)),
    ]
    return actions
