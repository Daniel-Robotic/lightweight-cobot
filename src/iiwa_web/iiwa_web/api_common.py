"""Общие преобразования REST API /api/v1 и вызовы ROS-интерфейсов.

Модуль не публикует команды приводам: все операции идут через сервисы
Motion Manager, планировщика, сцены, камер, именованных позиций и
бенчмарков либо через разрешённый публичный топик Servo Motion Manager.
"""

from __future__ import annotations

import copy
import json
import math
import threading
import time
from typing import Any, Optional

from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Pose, PoseStamped
from iiwa_msgs.msg import (
    MotionGoal,
    MotionRequest,
    PilzSegment,
)
from iiwa_msgs.srv import (
    ComputeFK,
    ControlMotion,
    GetMotionStatus,
    GetPlannerRegistry,
)

from .errors import ApiError
from .models import MotionCommon
from .ros_node import RosUnavailableError, get_bridge

# Карты HTTP-статусов для стабильных машинных кодов ROS-интерфейсов.
_NOT_FOUND_CODES = {
    "TASK_NOT_FOUND",
    "TRAJECTORY_NOT_FOUND",
    "PLAN_NOT_FOUND",
    "NAMED_POSE_NOT_FOUND",
    "CAMERA_NOT_FOUND",
    "OBJECT_NOT_FOUND",
    "SERIES_NOT_FOUND",
    "EXPERIMENT_NOT_FOUND",
    "SCENE_NOT_FOUND",
    "SCENE_VERSION_NOT_FOUND",
    "SNAPSHOT_NOT_FOUND",
    "SOURCE_NOT_FOUND",
    "ANALYSIS_NOT_FOUND",
    "ANALYSIS_TABLE_NOT_FOUND",
    "RUN_NOT_FOUND",
    "CAPTURE_NOT_FOUND",
    "CAPTURE_ITEM_NOT_FOUND",
    "PREPARATION_NOT_FOUND",
    "VERSION_NOT_AVAILABLE",
    "TRANSFER_NOT_FOUND",
    "ARTIFACT_NOT_FOUND",
    "UNKNOWN_FRAME",
    "UNKNOWN_LINK",
}
_CONFLICT_CODES = {
    "MOTION_LOCKED",
    "MOTION_BUSY",
    "OWNERSHIP_CONFLICT",
    "SIMULATION_DISABLED",
    "OBJECT_ALREADY_EXISTS",
    "OBJECT_ALREADY_ATTACHED",
    "OBJECT_ATTACHED",
    "OBJECT_NOT_ATTACHED",
    "NAMED_POSE_BUILTIN",
    "NAMED_POSE_EXISTS",
    "SERVO_STALE_SEQUENCE",
    "SERVO_STREAM_MISMATCH",
    "SERVO_STALE_COMMAND",
    "SERVO_TIMEOUT",
    "SERVO_PAUSE",
    "TASK_NOT_ACTIVE",
    "EXECUTION_NOT_AUTHORIZED",
    "STALE_PLAN_SCENE",
    "STALE_PLAN_EPOCH",
    "STALE_PLAN_TOOL",
    "STALE_PLAN_START_STATE",
    "STALE_TRAJECTORY_SCENE",
    "STALE_TRAJECTORY_EPOCH",
    "STALE_TRAJECTORY_TOOL",
    "STALE_TRAJECTORY_START_STATE",
    "STALE_SCENE_REVISION",
    "STALE_SCENE_EPOCH",
    "SCENE_STALE",
    "RESET_MOTION_ACTIVE",
    "RESET_NOT_READY",
    "RESET_IN_PROGRESS",
    "INVALID_SCENE_VERSION",
    "SCENE_SYNCING",
    "SCENE_INCONSISTENT",
    "TF_UNAVAILABLE",
    "OBJECT_OBSERVATION_STALE",
    "CONTROLLER_UNAVAILABLE",
    "FEEDBACK_STALE",
    "OBJECT_COLLISION_DISABLED",
    "TRAJECTORY_NOT_AUTHORIZED",
    "EXPERIMENT_EXISTS",
    "SCENE_EXISTS",
    "SCENE_VERSION_EXISTS",
    "CONDITIONS_CHANGE_FORBIDDEN",
    "FINGERPRINT_MISMATCH",
    "GENERATION_BUSY",
    "EXPERIMENT_CANCELLED",
    "CAPTURE_PUBLISHER_AMBIGUOUS",
    "CAPTURE_PUBLISHER_NOT_FOUND",
    "REPEAT_BLOCKED",
    "SNAPSHOT_CHANGED",
    "REVISION_MISMATCH",
    "EPOCH_MISMATCH",
    "PREPARATION_EXPIRED",
    "SLOT_ALREADY_ACTIVE",
    "TRANSFER_CLOSED",
    "TRANSFER_CONFLICT",
    "ARTIFACT_CORRUPTED",
    "STORE_VERSION_MISMATCH",
    "ANALYSIS_IMMUTABLE",
}
_INVALID_CODES = {
    "INVALID_REQUEST",
    "INVALID_MODE",
    "INVALID_FORMAT",
    "INVALID_CSV",
    "INVALID_JSON",
    "INVALID_TRAJECTORY",
    "INVALID_POSE",
    "INVALID_OBJECT",
    "INVALID_OBJECT_ID",
    "RESERVED_OBJECT_ID",
    "INVALID_SHAPE",
    "INVALID_DIMENSIONS",
    "INVALID_SCALING",
    "INVALID_TIMEOUT",
    "INVALID_GOAL_TYPE",
    "INVALID_REPEATS",
    "INVALID_OPERATION",
    "INVALID_STEP_COUNT",
    "INVALID_SPEED_FACTOR",
    "INVALID_RADIUS",
    "INVALID_PATH",
    "INVALID_NAME",
    "INVALID_SEQUENCE",
    "INVALID_SEGMENT_MOTION",
    "LIMIT_VIOLATION",
    "LIMIT_VIOLATION_STATE",
    "STATE_COLLISION",
    "IK_UNREACHABLE",
    "IK_COLLISION",
    "IK_ACCURACY",
    "PLANNER_SELECTION_REQUIRED",
    "PLANNER_NOT_FOUND",
    "PLANNER_INCOMPATIBLE",
    "PLANNER_GOAL_UNSUPPORTED",
    "DUPLICATE_PLANNER",
    "PLANNER_TIMEOUT",
    "PLANNING_FAILED",
    "CARTESIAN_PATH_FAILED",
    "CARTESIAN_PATH_PARTIAL",
    "CIRC_GEOMETRY_REQUIRED",
    "CIRC_GEOMETRY_INVALID",
    "BLEND_RADIUS_INVALID",
    "LAST_BLEND_RADIUS_NOT_ZERO",
    "BLEND_RADII_OVERLAP",
    "COLLISION_AFTER_SMOOTHING",
    "INVALID_PROFILE",
    "BENCHMARK_SERIES_EXISTS",
    "INVALID_BENCHMARK_FORMAT",
    "RUCKIG_FAILED",
    "PARAMETRIZATION_FAILED",
    "CLEARANCE_FAILED",
    "EXPORT_FAILED",
    "BENCHMARK_EXPORT_FAILED",
    "UNSUPPORTED_VERSION",
    "INVALID_OPERATION",
    "INVALID_JSON",
    "INVALID_REQUEST",
    "INVALID_CASE",
    "INVALID_GOAL",
    "INVALID_GOAL_TYPE",
    "CONFLICTING_GOAL_FORMS",
    "CONFLICTING_CASE_FORM",
    "CONFLICTING_VARIANTS",
    "CONFLICTING_PARAMETERS",
    "FRAME_REQUIRED",
    "UNSUPPORTED_SCHEMA",
    "UNKNOWN_PARAMETER",
    "PARAMETER_OUT_OF_RANGE",
    "INVALID_PARAMETER_TYPE",
    "UNSUPPORTED_PARAMETER",
    "ARBITRARY_ROS_PARAMETER",
    "UNCONFIRMABLE_FACTOR",
    "EMPTY_GRID",
    "EMPTY_GRID_AXIS",
    "DUPLICATE_GRID_VALUE",
    "DUPLICATE_VARIANT",
    "DUPLICATE_PLANNER",
    "INVALID_VARIANTS",
    "INVALID_GRID",
    "INVALID_REPEATS",
    "INVALID_PARAMETERS",
    "INVALID_ANALYSIS",
    "INVALID_SCENE",
    "INVALID_CAPTURE",
    "INVALID_IMPORT_FORMAT",
    "INVALID_ENCODING",
    "INVALID_TRAJECTORY",
    "INVALID_JOINT_ORDER",
    "INVALID_TRANSFER_DIRECTION",
    "INVALID_TRANSFER_ID",
    "INVALID_TRANSFER_OFFSET",
    "INVALID_ARTIFACT_PATH",
    "INVALID_ARTIFACT_STAGE",
    "INVALID_ARTIFACT_NAME",
    "TRANSFER_CHECKSUM_MISMATCH",
    "TRANSFER_INCOMPLETE",
    "TRANSFER_SIZE_EXCEEDED",
    "TRANSFER_EXPIRED",
    "TRANSFER_ABORTED",
    "ANALYSIS_REQUIRED",
    "SOURCE_REQUIRED",
    "CAPTURE_REQUIRED",
    "RUN_REQUIRED",
    "EXPERIMENT_REQUIRED",
    "SERIES_REQUIRED",
    "PARENT_REQUIRED",
    "EMPTY_ANALYSIS",
    "SEGMENT_NOT_FOUND",
    "INVALID_SEGMENT",
}


def status_for_ros_code(code: str, default: int = 409) -> int:
    """Сопоставляет машинный код ROS-интерфейса с HTTP-статусом."""
    text = str(code or "").upper()
    if text in ("QUOTA_EXCEEDED", "DISK_QUOTA_EXCEEDED", "STORAGE_QUOTA_EXCEEDED", "QUEUE_QUOTA_EXCEEDED"):
        return 429
    if text in ("IMPORT_TOO_LARGE", "CHUNK_TOO_LARGE", "TRANSFER_SIZE_EXCEEDED", "ARCHIVE_TOO_LARGE"):
        return 413
    if text in _NOT_FOUND_CODES or text.endswith("_NOT_FOUND"):
        return 404
    if text in _CONFLICT_CODES:
        return 409
    if text in _INVALID_CODES or text.startswith("INVALID_"):
        return 422
    if text in (
        "ROS_UNAVAILABLE",
        "SERVICE_UNAVAILABLE",
        "PLANNING_UNAVAILABLE",
        "DRIVER_UNAVAILABLE",
        "CONTROLLER_UNAVAILABLE",
        "ROBOT_STATE_UNAVAILABLE",
        "SCENE_STATE_UNAVAILABLE",
        "PLANNING_SCENE_UNAVAILABLE",
        "FEEDBACK_STALE",
        "VALIDATION_UNAVAILABLE",
        "REGISTRY_UNAVAILABLE",
        "BRAKING_PLANNER_UNAVAILABLE",
    ):
        return 503
    return default


def cyrillic_message(message: str, fallback: str = "Операция отклонена ROS-интерфейсом") -> str:
    """Гарантирует русское сообщение: стороннему тексту добавляет пояснение."""
    text = str(message or "").strip()
    if not text:
        return fallback
    if any("\u0400" <= ch <= "\u04ff" for ch in text):
        return text
    return f"{fallback}: {text}"


def call_ros(srv_type, srv_name: str, request, timeout: float = 5.0, *, wait_timeout: Optional[float] = None):
    """Вызывает ROS-сервис через мост; недоступность преобразуется в 503."""
    try:
        return get_bridge().call_service(
            srv_type,
            srv_name,
            request,
            timeout=timeout,
            wait_timeout=wait_timeout,
        )
    except RosUnavailableError as exc:
        raise ApiError(
            503,
            "ROS_UNAVAILABLE",
            cyrillic_message(str(exc), "ROS-интерфейс недоступен"),
        ) from exc


def ensure_response(
    response,
    *,
    stage: str = "",
    default_code: str = "ROS_ERROR",
    status_override: Optional[int] = None,
) -> Any:
    """Проверяет response.success и поднимает единый ApiError с русской причиной."""
    if response is None:
        raise ApiError(
            503,
            "ROS_UNAVAILABLE",
            f"ROS-интерфейс не вернул ответ на этапе {stage or 'операции'}",
        )
    if not bool(getattr(response, "success", False)):
        code = str(getattr(response, "code", "") or default_code)
        message = cyrillic_message(
            str(getattr(response, "message", "") or ""),
            f"ROS-интерфейс отклонил {stage or 'операцию'}",
        )
        status = status_override or status_for_ros_code(code)
        raise ApiError(status, code, message)
    return response


def motion_status() -> Any:
    """Возвращает GetMotionStatus.Response через сервис Motion Manager."""
    response = call_ros(GetMotionStatus, "/motion/status", GetMotionStatus.Request(), timeout=4.0)
    if response is None or not bool(response.success):
        code = str(getattr(response, "code", "") or "MOTION_STATUS_UNAVAILABLE")
        message = cyrillic_message(
            str(getattr(response, "message", "") or ""),
            "Motion Manager недоступен",
        )
        raise ApiError(status_for_ros_code(code, default=503), code, message)
    return response


def control_motion(operation: str, reason: str = "") -> Any:
    """Вызывает /motion/control Motion Manager для останова, защёлки и сброса."""
    request = ControlMotion.Request()
    request.operation = str(operation)
    request.reason = str(reason or "")
    response = call_ros(ControlMotion, "/motion/control", request, timeout=30.0)
    return response


def quaternion_from_abc(a: float, b: float, c: float) -> tuple[float, float, float, float]:
    """KUKA ABC (ZYX) в радианах → кватернион (x, y, z, w)."""
    cr, sr = math.cos(c / 2.0), math.sin(c / 2.0)
    cp, sp = math.cos(b / 2.0), math.sin(b / 2.0)
    cy, sy = math.cos(a / 2.0), math.sin(a / 2.0)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


def euler_abc_from_quaternion(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    """Кватернион → углы KUKA ABC (ZYX) в радианах: (A=yaw, B=pitch, C=roll)."""
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return yaw, pitch, roll


def stamp_seconds(stamp) -> float:
    """builtin_interfaces/Time → секунды float."""
    if stamp is None:
        return 0.0
    return float(getattr(stamp, "sec", 0)) + float(getattr(stamp, "nanosec", 0)) * 1e-9


def time_to_dict(stamp) -> dict[str, int]:
    """builtin_interfaces/Time → словарь sec/nanosec."""
    return {
        "sec": int(getattr(stamp, "sec", 0)),
        "nanosec": int(getattr(stamp, "nanosec", 0)),
    }


def pose_input_to_msg(pose_input) -> Pose:
    """PoseInput (SI, ABC радианы) → geometry_msgs/Pose."""
    pose = Pose()
    pose.position.x = float(pose_input.x)
    pose.position.y = float(pose_input.y)
    pose.position.z = float(pose_input.z)
    qx, qy, qz, qw = quaternion_from_abc(
        float(pose_input.a), float(pose_input.b), float(pose_input.c)
    )
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def pose_stamped_from_input(pose_input, frame_id: str, *, stamp=None) -> PoseStamped:
    """PoseInput + frame_id → geometry_msgs/PoseStamped."""
    msg = PoseStamped()
    msg.header.frame_id = str(frame_id)
    if stamp is not None:
        msg.header.stamp = stamp
    msg.pose = pose_input_to_msg(pose_input)
    return msg


def pose_fields(pose, frame_id: str, stamp: Optional[Any] = None) -> dict[str, Any]:
    """Сериализует geometry_msgs/Pose с фреймом, меткой времени и углами ABC."""
    qx = float(pose.orientation.x)
    qy = float(pose.orientation.y)
    qz = float(pose.orientation.z)
    qw = float(pose.orientation.w)
    a, b, c = euler_abc_from_quaternion(qx, qy, qz, qw)
    seconds = stamp_seconds(stamp) if stamp is not None else 0.0
    return {
        "frame_id": str(frame_id),
        "stamp": seconds,
        "stamp_raw": time_to_dict(stamp) if stamp is not None else {"sec": 0, "nanosec": 0},
        "position": {
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
        },
        "orientation": {
            "quaternion": {"x": qx, "y": qy, "z": qz, "w": qw},
            "euler_rad": {"a": a, "b": b, "c": c},
            "euler_deg": {
                "a": math.degrees(a),
                "b": math.degrees(b),
                "c": math.degrees(c),
            },
        },
    }


def pose_stamped_fields(pose_stamped, *, default_frame: str = "") -> dict[str, Any]:
    """Сериализует PoseStamped."""
    header = getattr(pose_stamped, "header", None)
    frame_id = str(getattr(header, "frame_id", "") or default_frame)
    stamp = getattr(header, "stamp", None)
    return pose_fields(pose_stamped.pose, frame_id, stamp)


def transform_fields(transform, parent_frame: str, child_frame: str, stamp=None) -> dict[str, Any]:
    """Сериализует geometry_msgs/Transform как позу с фреймами."""
    t = transform.translation
    r = transform.rotation
    a, b, c = euler_abc_from_quaternion(float(r.x), float(r.y), float(r.z), float(r.w))
    return {
        "frame_id": str(parent_frame),
        "parent_frame": str(parent_frame),
        "child_frame": str(child_frame),
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "position": {"x": float(t.x), "y": float(t.y), "z": float(t.z)},
        "orientation": {
            "quaternion": {
                "x": float(r.x), "y": float(r.y), "z": float(r.z), "w": float(r.w)
            },
            "euler_rad": {"a": a, "b": b, "c": c},
            "euler_deg": {
                "a": math.degrees(a),
                "b": math.degrees(b),
                "c": math.degrees(c),
            },
        },
    }


def motion_status_dict(status) -> dict[str, Any]:
    """MotionStatus → JSON-словарь с состоянием, защёлкой и причиной сбоя."""
    header = getattr(status, "header", None)
    frame_id = str(getattr(header, "frame_id", "") or "")
    stamp = getattr(header, "stamp", None)
    return {
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "frame_id": frame_id,
        "state": str(status.state),
        "task_id": str(status.task_id),
        "plan_id": str(status.plan_id),
        "owner": str(status.owner),
        "source": str(status.source),
        "mode": str(status.mode),
        "code": str(status.code),
        "message": str(status.message),
        "locked": bool(status.locked),
        "servo_active": bool(status.servo_active),
        "servo_stream_id": str(status.servo_stream_id),
        "servo_sequence": int(status.servo_sequence),
        "tool_fingerprint": str(status.tool_fingerprint),
        "tool_name": str(getattr(status, "tool_name", "") or ""),
        "revision": int(status.revision),
        "epoch": int(status.epoch),
        "drive_command_count": int(status.drive_command_count),
        "task_count": int(status.task_count),
        "plan_count": int(status.plan_count),
        "stop_phase": str(status.stop_phase),
        "stop_confirmed": bool(status.stop_confirmed),
        "stop_branch": str(status.stop_branch),
        "stop_request_id": str(status.stop_request_id),
        "stop_request_accepted": bool(status.stop_request_accepted),
        "fault_code": str(status.fault_code),
        "fault_message": str(status.fault_message),
        "fault_active": bool(status.fault_active),
        "safety_stop_requested": bool(status.safety_stop_requested),
        "safety_stop_confirmed": bool(status.safety_stop_confirmed),
        "motion_epoch": int(status.motion_epoch),
        "trace_id": str(status.trace_id),
    }


def simulation_status_dict(status) -> dict[str, Any]:
    """SimulationStatus → JSON-словарь."""
    header = getattr(status, "header", None)
    stamp = getattr(header, "stamp", None)
    return {
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "frame_id": str(getattr(header, "frame_id", "") or ""),
        "mode": str(status.mode),
        "in_simulation": bool(status.in_simulation),
        "consistent": bool(status.consistent),
        "stale": bool(status.stale),
        "bridge_state": str(status.bridge_state),
        "revision": int(status.revision),
        "epoch": int(status.epoch),
        "paused": bool(status.paused),
        "stepping": bool(status.stepping),
        "speed_factor": float(status.speed_factor),
        "sim_time": float(status.sim_time),
        "world_name": str(status.world_name),
        "planning_frame": str(status.planning_frame),
        "code": str(status.code),
        "message": str(status.message),
        "object_count": int(status.object_count),
    }


def scene_object_dict(obj) -> dict[str, Any]:
    """SceneObject → JSON-словарь с позой, фреймом, временем и признаком коллизий."""
    frame_id = str(getattr(obj, "frame_id", "") or "world")
    stamp = getattr(obj, "stamp", None)
    return {
        "id": str(obj.id),
        "gazebo_name": str(obj.gazebo_name),
        "gazebo_entity_id": int(obj.gazebo_entity_id),
        "shape": str(obj.shape),
        "frame_id": frame_id,
        "stamp": time_to_dict(stamp),
        "pose": pose_fields(obj.pose, frame_id, stamp),
        "dimensions": {
            "x": float(obj.dimensions.x),
            "y": float(obj.dimensions.y),
            "z": float(obj.dimensions.z),
        },
        "is_static": bool(obj.is_static),
        "collision_enabled": bool(getattr(obj, "collision_enabled", True)),
        "attached": bool(obj.attached),
        "link_name": str(obj.link_name),
        "relative_pose": pose_fields(obj.relative_pose, str(obj.link_name or "world")),
    }


def scene_snapshot_dict(snapshot) -> dict[str, Any]:
    """SceneSnapshot → JSON-словарь."""
    header = getattr(snapshot, "header", None)
    stamp = getattr(header, "stamp", None)
    return {
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "frame_id": str(getattr(header, "frame_id", "") or ""),
        "revision": int(snapshot.revision),
        "epoch": int(snapshot.epoch),
        "consistent": bool(snapshot.consistent),
        "stale": bool(snapshot.stale),
        "code": str(snapshot.code),
        "message": str(snapshot.message),
        "objects": [scene_object_dict(item) for item in snapshot.objects],
    }


def trajectory_record_dict(record, *, include_waypoints: bool = True) -> dict[str, Any]:
    """TrajectoryRecord → JSON-словарь версии траектории."""
    result = {
        "id": str(record.id),
        "created_at": time_to_dict(record.created_at),
        "modified_at": time_to_dict(record.modified_at),
        "joint_order": [str(v) for v in record.joint_order],
        "units": {
            "position": str(record.position_unit),
            "velocity": str(record.velocity_unit),
            "acceleration": str(record.acceleration_unit),
            "time": str(record.time_unit),
        },
        "robot_fingerprint": str(record.robot_fingerprint),
        "tool_name": str(record.tool_name),
        "start_joints": [float(v) for v in record.start_joints],
        "revision": int(record.revision),
        "epoch": int(record.epoch),
        "valid": bool(record.valid),
        "execution_authorized": bool(record.execution_authorized),
        "code": str(record.code),
        "message": str(record.message),
        "source_format": str(record.source_format),
        "has_velocities": bool(record.has_velocities),
        "has_accelerations": bool(record.has_accelerations),
        "waypoint_count": len(record.waypoints),
        "trajectory_points": len(record.trajectory.joint_trajectory.points),
    }
    if include_waypoints:
        result["waypoints"] = [
            {
                "time_from_start": float(point.time_from_start),
                "positions": [float(v) for v in point.positions],
                "velocities": [float(v) for v in point.velocities],
                "accelerations": [float(v) for v in point.accelerations],
            }
            for point in record.waypoints
        ]
    return result


def named_pose_dict(record) -> dict[str, Any]:
    """NamedPoseRecord → JSON-словарь именованной позиции."""
    return {
        "name": str(record.name),
        "builtin": bool(record.builtin),
        "group": str(record.group),
        "positions": [float(v) for v in record.positions],
        "joint_order": [str(v) for v in record.joint_order],
        "description": str(record.description),
        "created_at": time_to_dict(record.created_at),
        "modified_at": time_to_dict(record.modified_at),
    }


def public_task_state(task, status) -> str:
    """Отображает внутреннее состояние задачи ROS-владельца в публичный контракт."""
    raw = str(task.state or "").upper()
    cancel_requested = bool(getattr(task, "cancel_requested", False))
    motion_state = str(getattr(status, "state", "") or "").upper()
    if raw in ("DONE", "READY", "SUCCEEDED"):
        return "succeeded"
    if raw == "CANCELED":
        return "canceled"
    if raw in ("FAILED", "REJECTED", "FAULT", "CANCEL_FAILED"):
        return "failed"
    if raw == "STOPPED":
        if cancel_requested and (bool(getattr(status, "stop_confirmed", False)) or motion_state in ("IDLE", "LOCKED")):
            return "canceled"
        return "failed"
    if raw == "QUEUED":
        return "queued"
    if raw == "STOPPING":
        return "stopping"
    if cancel_requested:
        if motion_state == "STOPPING":
            return "stopping"
        return "cancel_requested"
    if raw in ("PLANNING", "RUNNING", "EXECUTING", "SERVO", "CHECKING"):
        return "running"
    return raw.lower() if raw else "unknown"


def parse_task_result(task) -> dict[str, Any]:
    """Читает сохранённый ROS-владельцем JSON результата задачи."""
    raw = str(getattr(task, "result_json", "") or "")
    if not raw:
        return {}
    try:
        data = json.loads(raw)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def task_dict(task, status) -> dict[str, Any]:
    """Формирует публичное описание задачи с состоянием, защёлкой и причиной сбоя."""
    state = public_task_state(task, status)
    reason = str(getattr(task, "message", "") or "")
    if state == "failed" and str(getattr(status, "fault_message", "") or ""):
        reason = str(status.fault_message)
    return {
        "task_id": str(task.task_id),
        "state": state,
        "raw_state": str(task.state),
        "cancel_requested": bool(getattr(task, "cancel_requested", False)),
        "locked": bool(status.locked or str(status.state) == "LOCKED"),
        "code": str(task.code),
        "message": reason,
        "reason": reason,
        "plan_id": str(task.plan_id),
        "trajectory_id": str(getattr(task, "trajectory_id", "") or ""),
        "target_type": str(task.target_type),
        "mode": str(task.mode),
        "source": str(task.source),
        "created_at": time_to_dict(task.created_at),
        "updated_at": time_to_dict(task.updated_at),
        "stopping": str(status.state) == "STOPPING",
        "stop_confirmed": bool(status.stop_confirmed),
        "result_available": state in ("succeeded", "failed", "canceled"),
    }


def task_result_dict(task, status) -> dict[str, Any]:
    """Отдельная выдача результата задачи: траектория, план, серия или кандидаты."""
    base = task_dict(task, status)
    parsed = parse_task_result(task)
    result = {
        "task_id": base["task_id"],
        "state": base["state"],
        "code": base["code"],
        "message": base["message"],
        "plan_id": base["plan_id"],
        "trajectory_id": base["trajectory_id"],
        "locked": base["locked"],
        "result": parsed,
    }
    for key, value in parsed.items():
        if key in (
            "task_id",
            "state",
            "code",
            "message",
            "plan_id",
            "trajectory_id",
        ):
            if key == "trajectory_id" and value and not result["trajectory_id"]:
                result["trajectory_id"] = str(value)
            continue
        result[key] = value
    return result


# ---------------------------------------------------------------------------
# Проверка выбора планировщика по реестру ROS
# ---------------------------------------------------------------------------

_registry_cache_lock = threading.Lock()
_registry_cache: dict[str, Any] = {"time": 0.0, "value": None}


def normalize_pipeline(pipeline: str) -> str:
    """Нормализует явное имя конвейера, поддерживая короткий псевдоним pilz."""
    text = str(pipeline or "").strip()
    if text.lower() in ("pilz", "pilz_industrial_motion_planner"):
        return "pilz_industrial_motion_planner"
    return text


def normalize_planner_id(planner: str, pipeline: str) -> str:
    """Нормализует идентификатор планировщика в пределах выбранного конвейера."""
    text = str(planner or "").strip()
    if pipeline == "pilz_industrial_motion_planner" and text.upper() in (
        "PTP",
        "LIN",
        "CIRC",
        "SEQUENCE",
    ):
        return text.upper()
    return text


def get_planner_registry(force: bool = False):
    """Возвращает реестр планировщиков из ROS с коротким кэшем."""
    now = time.monotonic()
    with _registry_cache_lock:
        if not force and _registry_cache["value"] is not None and now - float(_registry_cache["time"]) < 5.0:
            return _registry_cache["value"]
    request = GetPlannerRegistry.Request()
    response = call_ros(
        GetPlannerRegistry,
        "/planning/get_planners",
        request,
        timeout=8.0,
        wait_timeout=5.0,
    )
    ensure_response(
        response,
        stage="получения реестра планировщиков",
        default_code="REGISTRY_UNAVAILABLE",
        status_override=503,
    )
    with _registry_cache_lock:
        _registry_cache["time"] = time.monotonic()
        _registry_cache["value"] = response.registry
    return response.registry


def validate_planner_selection(pipeline: str, planner: str) -> tuple[str, str, Any]:
    """Проверяет явный выбор pipeline/planner по реестру; 422 при отказе."""
    normalized_pipeline = normalize_pipeline(pipeline)
    normalized_planner = normalize_planner_id(planner, normalized_pipeline)
    registry = get_planner_registry()
    available = []
    for entry in registry.planners:
        if bool(entry.available):
            available.append(str(entry.id))
    if normalized_pipeline == "ompl" and normalized_planner.upper() == "RTTCONNECT":
        normalized_planner = "RRTConnect"
    for entry in registry.planners:
        if str(entry.pipeline) == normalized_pipeline and str(entry.planner_id) == normalized_planner:
            if not bool(entry.available):
                raise ApiError(
                    422,
                    "PLANNER_INCOMPATIBLE",
                    cyrillic_message(
                        str(entry.reason or ""),
                        f"Планировщик '{entry.id}' недоступен",
                    ),
                )
            return normalized_pipeline, normalized_planner, entry
    raise ApiError(
        422,
        "PLANNER_NOT_FOUND",
        (
            f"Планировщик '{normalized_pipeline}/{normalized_planner}' отсутствует в реестре MoveIt. "
            "Допустимые идентификаторы: " + ", ".join(available)
        ),
    )


def normalize_planner_full_id(planner_id: str) -> str:
    """Нормализует полный идентификатор вида pipeline/planner_id."""
    text = str(planner_id or "").strip()
    if text.lower().startswith("pilz/"):
        return "pilz_industrial_motion_planner/" + text.split("/", 1)[1]
    return text


def validate_planner_ids(planners: list[str]) -> list[str]:
    """Проверяет список полных идентификаторов планировщиков по реестру."""
    registry = get_planner_registry()
    available = [str(entry.id) for entry in registry.planners if bool(entry.available)]
    result: list[str] = []
    for raw in planners:
        candidate = normalize_planner_full_id(raw)
        match = None
        for entry in registry.planners:
            if str(entry.id) == candidate:
                match = entry
                break
        if match is None:
            raise ApiError(
                422,
                "PLANNER_NOT_FOUND",
                (
                    f"Планировщик '{raw}' отсутствует в реестре MoveIt. "
                    "Допустимые идентификаторы: " + ", ".join(available)
                ),
            )
        if not bool(match.available):
            raise ApiError(
                422,
                "PLANNER_INCOMPATIBLE",
                cyrillic_message(
                    str(match.reason or ""),
                    f"Планировщик '{match.id}' недоступен",
                ),
            )
        result.append(candidate)
    return result


# ---------------------------------------------------------------------------
# Построение запросов Motion Manager и планировщика
# ---------------------------------------------------------------------------


def fill_motion_common(
    request: MotionRequest,
    model: MotionCommon,
    *,
    mode: Optional[str] = None,
    source: str = "web",
    pipeline: str = "",
    planner_id: str = "",
) -> None:
    """Заполняет общие поля MotionRequest из схемы REST."""
    request.mode = str(mode or model.mode)
    request.pipeline = str(pipeline or normalize_pipeline(model.pipeline))
    request.planner_id = str(planner_id or normalize_planner_id(model.planner, request.pipeline))
    request.speed = float(model.velocity_scale)
    request.accel_scale = float(model.acceleration_scale)
    request.planning_time = float(model.planning_time)
    request.source = str(source)


def build_motion_request(
    goal_type: str,
    model: MotionCommon,
    *,
    source: str = "web",
    goal_builder=None,
) -> MotionRequest:
    """Строит MotionRequest с проверенным выбором планировщика и целью."""
    pipeline, planner_id, _entry = validate_planner_selection(
        model.pipeline, model.planner
    )
    request = MotionRequest()
    fill_motion_common(
        request,
        model,
        source=source,
        pipeline=pipeline,
        planner_id=planner_id,
    )
    request.goal.type = str(goal_type)
    if goal_builder is not None:
        goal_builder(request.goal, pipeline, planner_id)
    request.timeout = max(float(model.planning_time or 0.0), 15.0)
    request.smooth_ruckig = False
    return request
