"""Группа servo: запуск/останов сессии Servo, команды и статус."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter

from ..api_common import control_motion, ensure_response, motion_status, motion_status_dict
from ..errors import ERROR_RESPONSES
from ..models import (
    OkResponse,
    ReasonRequest,
    ServoJointsRequest,
    ServoPoseRequest,
    ServoStartRequest,
    ServoTwistRequest,
)
from ..servo_control import (
    build_joints_command,
    build_pose_command,
    build_twist_command,
    send_rest_servo_command,
    start_servo,
)

router = APIRouter(
    prefix="/api/v1/servo",
    tags=["servo"],
    responses=ERROR_RESPONSES,
)


@router.post(
    "/start",
    response_model=OkResponse,
    summary="Запуск сессии Servo",
    description=(
        "Запускает сессию Servo через /motion/servo/start Motion Manager. "
        "В состоянии LOCKED возвращает 409 MOTION_LOCKED с русской причиной."
    ),
)
def servo_start(model: ServoStartRequest):
    """Запуск сессии Servo."""
    response = start_servo(model.stream_id, model.timeout, model.source)
    return {
        "success": True,
        "message": str(response.message),
        "stream_id": str(response.status.servo_stream_id),
        "sequence": int(response.status.servo_sequence),
        "status": motion_status_dict(response.status),
    }


@router.post(
    "/stop",
    response_model=OkResponse,
    summary="Останов сессии Servo",
    description="Направляет останов Servo в единый контролируемый останов Motion Manager.",
)
def servo_stop(model: Optional[ReasonRequest] = None):
    """Останов сессии Servo."""
    reason = str(model.reason if model is not None else "") or "Останов сессии Servo из REST API"
    response = control_motion("stop", reason)
    ensure_response(response, stage="останова Servo", default_code="SERVO_STOP_FAILED")
    return {
        "success": True,
        "message": str(response.message),
        "state": str(response.status.state),
        "locked": bool(response.status.locked),
        "stop_confirmed": bool(response.status.stop_confirmed),
        "status": motion_status_dict(response.status),
    }


@router.post(
    "/joints",
    response_model=OkResponse,
    summary="Команда Servo суставам",
    description="Передаёт JointJog в Motion Manager /motion/servo_command с проверкой sequence и stream_id.",
)
def servo_joints(model: ServoJointsRequest):
    """Команда Servo суставам."""
    message = build_joints_command(
        stream_id=model.stream_id,
        sequence=model.sequence,
        ttl=model.ttl,
        joint_names=model.joint_names,
        velocities=model.velocities,
        displacements=model.displacements,
        duration=model.duration,
    )
    status = send_rest_servo_command(message)
    return {
        "success": True,
        "message": "Команда Servo joints принята Motion Manager",
        "stream_id": str(status.servo_stream_id),
        "sequence": int(status.servo_sequence),
        "state": str(status.state),
        "servo_active": bool(status.servo_active),
    }


@router.post(
    "/twist",
    response_model=OkResponse,
    summary="Команда Servo скорости TCP",
    description="Передаёт TwistStamped в Motion Manager /motion/servo_command.",
)
def servo_twist(model: ServoTwistRequest):
    """Команда Servo скорости TCP."""
    message = build_twist_command(
        stream_id=model.stream_id,
        sequence=model.sequence,
        ttl=model.ttl,
        linear=model.linear.model_dump(),
        angular=model.angular.model_dump(),
        frame_id=model.frame_id,
    )
    status = send_rest_servo_command(message)
    return {
        "success": True,
        "message": "Команда Servo twist принята Motion Manager",
        "stream_id": str(status.servo_stream_id),
        "sequence": int(status.servo_sequence),
        "state": str(status.state),
        "servo_active": bool(status.servo_active),
    }


@router.post(
    "/pose",
    response_model=OkResponse,
    summary="Команда Servo целевой позы TCP",
    description="Передаёт PoseStamped в Motion Manager /motion/servo_command.",
)
def servo_pose(model: ServoPoseRequest):
    """Команда Servo целевой позы TCP."""
    message = build_pose_command(
        stream_id=model.stream_id,
        sequence=model.sequence,
        ttl=model.ttl,
        target=model.target,
        frame_id=model.frame_id,
    )
    status = send_rest_servo_command(message)
    return {
        "success": True,
        "message": "Команда Servo pose принята Motion Manager",
        "stream_id": str(status.servo_stream_id),
        "sequence": int(status.servo_sequence),
        "state": str(status.state),
        "servo_active": bool(status.servo_active),
    }


@router.get(
    "/status",
    response_model=OkResponse,
    summary="Статус Servo",
    description="Возвращает состояние Servo, активный поток, последний sequence и причину отказа.",
)
def servo_status():
    """Статус Servo."""
    status = motion_status().status
    return {
        "success": True,
        "message": "Статус Servo получен",
        "state": str(status.state),
        "servo_active": bool(status.servo_active),
        "stream_id": str(status.servo_stream_id),
        "sequence": int(status.servo_sequence),
        "code": str(status.code),
        "message_detail": str(status.message),
        "locked": bool(status.locked),
        "status": motion_status_dict(status),
    }
