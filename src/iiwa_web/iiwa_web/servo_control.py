"""Формирование и публикация команд Servo через интерфейс Motion Manager."""

from __future__ import annotations

import time
from typing import Any

from control_msgs.msg import JointJog
from geometry_msgs.msg import PoseStamped, TwistStamped
from iiwa_msgs.msg import ServoCommand
from iiwa_msgs.srv import StartServo

from .api_common import (
    call_ros,
    cyrillic_message,
    ensure_response,
    motion_status,
    pose_stamped_from_input,
    status_for_ros_code,
)
from .errors import ApiError
from .ros_node import get_bridge

SERVO_TOPIC = "/motion/servo_command"

_REJECTION_CODES = {
    "MOTION_LOCKED",
    "MOTION_BUSY",
    "OWNERSHIP_CONFLICT",
    "SERVO_TIMEOUT",
    "SERVO_STALE_COMMAND",
    "SERVO_STREAM_MISMATCH",
    "SERVO_STALE_SEQUENCE",
    "SERVO_INVALID_COMMAND",
    "SERVO_DRIVER_UNAVAILABLE",
    "SERVO_PAUSE",
}


def start_servo(stream_id: str = "", timeout: float = 1.2, source: str = "web:servo") -> Any:
    """Запускает сессию Servo через /motion/servo/start Motion Manager."""
    request = StartServo.Request()
    request.stream_id = str(stream_id or "")
    request.timeout = float(timeout)
    request.source = str(source or "web:servo")
    response = call_ros(StartServo, "/motion/servo/start", request, timeout=6.0)
    ensure_response(response, stage="запуска сессии Servo", default_code="SERVO_START_FAILED")
    return response


def _servo_header():
    """Текущая метка времени ROS-узла для заголовка команды."""
    node = get_bridge()
    return node.get_clock().now().to_msg()


def build_joints_command(
    *,
    stream_id: str,
    sequence: int,
    ttl: float,
    joint_names: list[str],
    velocities: list[float] | None = None,
    displacements: list[float] | None = None,
    duration: float = 0.0,
) -> ServoCommand:
    """Строит ServoCommand типа joints (JointJog)."""
    message = ServoCommand()
    message.header.stamp = _servo_header()
    message.type = "joints"
    message.stream_id = str(stream_id)
    message.sequence = int(sequence)
    message.ttl = float(ttl)
    jog = JointJog()
    jog.header.stamp = message.header.stamp
    jog.joint_names = [str(name) for name in joint_names]
    jog.velocities = [float(v) for v in (velocities or [])]
    jog.displacements = [float(v) for v in (displacements or [])]
    jog.duration = float(duration)
    message.joint_jog = jog
    return message


def build_twist_command(
    *,
    stream_id: str,
    sequence: int,
    ttl: float,
    linear: dict[str, float],
    angular: dict[str, float],
    frame_id: str = "base_link",
) -> ServoCommand:
    """Строит ServoCommand типа twist (TwistStamped)."""
    message = ServoCommand()
    message.header.stamp = _servo_header()
    message.type = "twist"
    message.stream_id = str(stream_id)
    message.sequence = int(sequence)
    message.ttl = float(ttl)
    twist = TwistStamped()
    twist.header.stamp = message.header.stamp
    twist.header.frame_id = str(frame_id or "base_link")
    twist.twist.linear.x = float(linear.get("x", 0.0))
    twist.twist.linear.y = float(linear.get("y", 0.0))
    twist.twist.linear.z = float(linear.get("z", 0.0))
    twist.twist.angular.x = float(angular.get("x", 0.0))
    twist.twist.angular.y = float(angular.get("y", 0.0))
    twist.twist.angular.z = float(angular.get("z", 0.0))
    message.twist = twist
    return message


def build_pose_command(
    *,
    stream_id: str,
    sequence: int,
    ttl: float,
    target,
    frame_id: str,
) -> ServoCommand:
    """Строит ServoCommand типа pose (PoseStamped)."""
    message = ServoCommand()
    message.header.stamp = _servo_header()
    message.type = "pose"
    message.stream_id = str(stream_id)
    message.sequence = int(sequence)
    message.ttl = float(ttl)
    message.pose = pose_stamped_from_input(target, str(frame_id), stamp=message.header.stamp)
    return message


def publish_servo_command(message: ServoCommand) -> None:
    """Публикует команду только в публичный интерфейс Motion Manager."""
    get_bridge().publish(SERVO_TOPIC, ServoCommand, message)


def wait_for_servo_result(expected_stream: str, previous_sequence: int) -> Any:
    """Ждёт обновления статуса Motion Manager после команды и проверяет отказ."""
    deadline = time.monotonic() + 0.6
    last_status = motion_status().status
    while time.monotonic() < deadline:
        last_status = motion_status().status
        code = str(last_status.code or "")
        if code in _REJECTION_CODES:
            raise ApiError(
                status_for_ros_code(code, default=409),
                code,
                cyrillic_message(str(last_status.message or ""), "Команда Servo отклонена"),
            )
        if str(last_status.state) == "SERVO":
            if (
                str(last_status.servo_stream_id) == str(expected_stream)
                and int(last_status.servo_sequence) >= int(previous_sequence)
            ):
                return last_status
        time.sleep(0.02)
    return last_status


def send_rest_servo_command(message: ServoCommand) -> Any:
    """Проверяет сессию Servo, публикует команду и возвращает обновлённый статус."""
    status = motion_status().status
    if bool(status.locked) or str(status.state) == "LOCKED":
        raise ApiError(
            409,
            "MOTION_LOCKED",
            "Команда Servo отклонена: движение заблокировано Motion Manager",
        )
    if str(status.state) != "SERVO" or not bool(status.servo_active):
        raise ApiError(
            409,
            "SERVO_NOT_ACTIVE",
            "Сессия Servo не запущена: сначала выполните POST /api/v1/servo/start",
        )
    if str(status.servo_stream_id) != str(message.stream_id):
        raise ApiError(
            409,
            "SERVO_STREAM_MISMATCH",
            (
                f"Поток '{message.stream_id}' не владеет движением; "
                f"активен поток '{status.servo_stream_id}'"
            ),
        )
    if int(message.sequence) <= int(status.servo_sequence):
        raise ApiError(
            409,
            "SERVO_STALE_SEQUENCE",
            (
                "Устаревшая или повторная команда Servo отклонена: "
                f"sequence {int(message.sequence)} <= последней {int(status.servo_sequence)}"
            ),
        )
    publish_servo_command(message)
    return wait_for_servo_result(str(message.stream_id), int(message.sequence))
