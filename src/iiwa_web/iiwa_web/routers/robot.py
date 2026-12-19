"""Группа robot: телеметрия суставов, поза TCP, пределы, фреймы и контроллеры."""

from __future__ import annotations

from fastapi import APIRouter, Query
from iiwa_msgs.srv import ComputeFK, GetMotionControllers, GetSimulationStatus
from sensor_msgs.msg import JointState

from ..api_common import (
    call_ros,
    ensure_response,
    motion_status,
    motion_status_dict,
    pose_stamped_fields,
    simulation_status_dict,
    stamp_seconds,
    transform_fields,
)
from ..config_loader import load_joint_limits_full
from ..errors import ApiError, ERROR_RESPONSES
from ..models import OkResponse
from ..ros_node import TransformLookupError, get_bridge

router = APIRouter(
    prefix="/api/v1/robot",
    tags=["robot"],
    responses=ERROR_RESPONSES,
)


def _joint_state_message(timeout: float = 5.0):
    """Возвращает свежее сообщение /joint_states или поднимает 503."""
    bridge = get_bridge()
    bridge.subscribe("/joint_states", JointState)
    message = bridge.wait_for_message("/joint_states", timeout)
    if message is None:
        raise ApiError(
            503,
            "ROBOT_STATE_UNAVAILABLE",
            f"Нет сообщений /joint_states за {timeout:.1f} с: состояние робота недоступно",
        )
    return message


def _joint_payload(message) -> dict:
    """Преобразует JointState в словарь с именами и меткой времени."""
    header = message.header
    return {
        "stamp": stamp_seconds(header.stamp),
        "frame_id": str(header.frame_id or "base_link"),
        "name": [str(item) for item in message.name],
        "position": [float(value) for value in message.position],
        "velocity": [float(value) for value in message.velocity],
        "effort": [float(value) for value in message.effort],
    }


@router.get(
    "/state",
    response_model=OkResponse,
    summary="Полное состояние робота",
    description="Возвращает положения, скорости, усилия суставов, режим и состояние Motion Manager.",
)
def robot_state():
    """Полное состояние робота."""
    joints = _joint_payload(_joint_state_message())
    motion = motion_status().status
    simulation = call_ros(
        GetSimulationStatus, "/simulation/status", GetSimulationStatus.Request(), timeout=4.0
    )
    ensure_response(simulation, stage="чтения режима оборудования")
    return {
        "success": True,
        "message": "Состояние робота получено",
        "robot_name": "iiwa7",
        "stamp": joints["stamp"],
        "frame_id": joints["frame_id"],
        "joints": joints,
        "units": {"position": "рад", "velocity": "рад/с", "effort": "Н·м"},
        "motion": motion_status_dict(motion),
        "simulation": simulation_status_dict(simulation.status),
    }


@router.get(
    "/joints",
    response_model=OkResponse,
    summary="Положения суставов",
    description="Возвращает позиции joint1…joint7 в радианах и метку времени.",
)
def robot_joints():
    """Положения суставов."""
    payload = _joint_payload(_joint_state_message())
    return {
        "success": True,
        "message": "Положения суставов получены",
        "stamp": payload["stamp"],
        "frame_id": payload["frame_id"],
        "names": payload["name"],
        "positions": payload["position"],
        "units": "рад",
    }


@router.get(
    "/velocities",
    response_model=OkResponse,
    summary="Скорости суставов",
    description="Возвращает скорости joint1…joint7 в радианах в секунду.",
)
def robot_velocities():
    """Скорости суставов."""
    payload = _joint_payload(_joint_state_message())
    return {
        "success": True,
        "message": "Скорости суставов получены",
        "stamp": payload["stamp"],
        "frame_id": payload["frame_id"],
        "names": payload["name"],
        "velocities": payload["velocity"],
        "units": "рад/с",
    }


@router.get(
    "/efforts",
    response_model=OkResponse,
    summary="Усилия суставов",
    description="Возвращает измерения усилий joint1…joint7 из /joint_states.",
)
def robot_efforts():
    """Усилия суставов."""
    payload = _joint_payload(_joint_state_message())
    return {
        "success": True,
        "message": "Усилия суставов получены",
        "stamp": payload["stamp"],
        "frame_id": payload["frame_id"],
        "names": payload["name"],
        "efforts": payload["effort"],
        "units": "Н·м",
    }


@router.get(
    "/pose",
    response_model=OkResponse,
    summary="Текущая декартова поза TCP",
    description=(
        "Возвращает позу TCP относительно base_link через ROS-сервис прямой "
        "кинематики /planning/forward_kinematics. Позиция в метрах, ориентация "
        "кватернионом и углами KUKA ABC (ZYX) в радианах."
    ),
)
def robot_pose(
    frame_id: str = Query("base_link", description="Система отсчёта позы"),
    link_name: str = Query("tcp", description="Ссылка TCP"),
):
    """Текущая декартова поза TCP."""
    joint_msg = _joint_state_message()
    positions = [float(value) for value in joint_msg.position]
    if len(positions) < 7:
        raise ApiError(
            503,
            "ROBOT_STATE_UNAVAILABLE",
            f"В /joint_states недостаточно положений суставов: {len(positions)}",
        )
    request = ComputeFK.Request()
    request.joint_positions = positions[:7]
    request.link_name = str(link_name)
    request.frame_id = str(frame_id)
    request.check_collisions = False
    response = call_ros(
        ComputeFK, "/planning/forward_kinematics", request, timeout=8.0
    )
    ensure_response(response, stage="вычисления прямой кинематики")
    pose = pose_stamped_fields(response.pose, default_frame=str(frame_id))
    return {
        "success": True,
        "message": "Поза TCP получена",
        "link_name": str(link_name),
        **pose,
    }


@router.get(
    "/limits",
    response_model=OkResponse,
    summary="Пределы суставов",
    description="Возвращает пределы положений, скоростей, ускорений и рывка суставов в SI.",
)
def robot_limits():
    """Пределы суставов."""
    motion_status()
    bridge = get_bridge()
    limits_path = str(bridge.get_parameter("joint_limits_path").value or "") or None
    data = load_joint_limits_full(limits_path)
    return {
        "success": True,
        "message": "Пределы суставов получены",
        **data,
    }


@router.get(
    "/frames",
    response_model=OkResponse,
    summary="Фреймы TF и преобразование base_link → TCP",
    description="Возвращает известные фреймы ROS и текущее преобразование base_link → tcp.",
)
def robot_frames(
    parent_frame: str = Query("base_link", description="Родительский фрейм"),
    child_frame: str = Query("tcp", description="Дочерний фрейм TCP"),
):
    """Фреймы TF и преобразование base_link → TCP."""
    motion = motion_status().status
    bridge = get_bridge()
    try:
        transform = bridge.lookup_transform(parent_frame, child_frame, timeout=3.0)
    except TransformLookupError as exc:
        raise ApiError(404, "TF_UNAVAILABLE", str(exc)) from exc
    frames = bridge.known_frames()
    if not frames:
        frames = [
            {"frame_id": parent_frame, "parent_frame_id": ""},
            {"frame_id": child_frame, "parent_frame_id": parent_frame},
        ]
    header = transform.header
    return {
        "success": True,
        "message": "Фреймы и преобразование TCP получены",
        "planning_frame": "world",
        "base_frame": parent_frame,
        "tcp_frame": child_frame,
        "frames": frames,
        "transform": transform_fields(
            transform.transform,
            parent_frame,
            child_frame,
            getattr(header, "stamp", None),
        ),
        "motion_state": str(motion.state),
    }


@router.get(
    "/controllers",
    response_model=OkResponse,
    summary="Контроллеры привода",
    description=(
        "Возвращает список контроллеров из домена привода через Motion Manager "
        "без прямого доступа к controller_manager из публичного графа."
    ),
)
def robot_controllers():
    """Контроллеры привода."""
    response = call_ros(
        GetMotionControllers,
        "/motion/controllers",
        GetMotionControllers.Request(),
        timeout=6.0,
    )
    ensure_response(response, stage="чтения контроллеров привода")
    controllers = [
        {
            "name": str(name),
            "state": str(state),
            "type": str(kind),
            "active": str(state) == "active",
        }
        for name, state, kind in zip(response.names, response.states, response.types)
    ]
    return {
        "success": True,
        "message": "Список контроллеров привода получен",
        "controllers": controllers,
        "active_count": sum(1 for item in controllers if item["active"]),
    }
