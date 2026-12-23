"""Единый диспетчер движения (Motion Manager) этапа 08.

Узел является единственным владельцем права на движение робота:
- хранит таблицу задач, состояния IDLE/PLANNING/READY/EXECUTING/SERVO/
  STOPPING/LOCKED/FAULT и хранилище планов с идентификаторами;
- объединяет цели joint/pose/relative/named/sequence/trajectory;
- в режиме execute повторно проверяет старт, лимиты, план, сцену,
  инструмент и блокировку;
- арбитрирует Servo и траекторное исполнение, не допуская отложенного
  старта проигравшего запроса;
- изолирует привод в отдельном ROS_DOMAIN_ID: публичный граф не имеет
  доступа к контроллеру, а обмен идёт через внутренний шлюз;
- содержит точку расширения контролируемого останова для этапа 09.

Путь исполнения включается явным launch-аргументом motion_manager:=true:
контракты этапов 03/06/07 проверяют прямой доступ к контроллеру в едином
домене, поэтому включение по умолчанию оставлено явным; этапы 12/15
запускают симуляцию с motion_manager:=true, не создавая второго владельца.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import yaml
from ament_index_python.packages import get_package_share_directory

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointJog
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from moveit_msgs.msg import PlanningScene, RobotTrajectory
from moveit_msgs.srv import ServoCommandType
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from iiwa_msgs.action import ExecuteMotion, MoveToJoints, MoveToPose
from iiwa_msgs.msg import (
    MotionFault,
    MotionGoal,
    MotionRequest,
    MotionStatus,
    MotionTask,
    MotionTraceInfo,
    NamedPoseRecord,
    PlanCandidate,
    PlanRecord,
    PlanningGoal,
    PlanRequest,
    ServoCommand,
    StopFeedback,
    TrajectoryRecord,
    TrajectoryWaypoint,
)
from iiwa_msgs.srv import (
    AuthorizeTrajectory,
    CancelMotionTask,
    CancelPlannerBenchmark,
    ControlMotion,
    DeleteTrajectory,
    ExecuteTrajectory,
    ExecuteTrajectoryTask,
    ExperimentCommand,
    ExportTrajectory,
    GetMotionControllers,
    GetMotionStatus,
    GetMotionTask,
    GetMotionTrace,
    GetSceneSnapshot,
    GetTrajectory,
    ImportTrajectory,
    ListMotionTasks,
    ListTrajectories,
    ManageNamedPose,
    ManagePlan,
    MoveToNamedPose,
    PlanBraking,
    PlanMotion,
    PlanParallel,
    RequestSafetyStop,
    RetimeTrajectory,
    RunPlannerBenchmark,
    SmoothTrajectory,
    SceneAdmission,
    StartServo,
    SubmitBenchmarkTask,
    SubmitExperimentTask,
    SubmitMotion,
    SubmitMotionTask,
    SubmitParallelTask,
    TransformTrajectory,
    ValidateTrajectory,
)
from controller_manager_msgs.srv import ListControllers

from iiwa_planning import trajectory_store


class MotionState:
    """Допустимые состояния Motion Manager."""

    IDLE = "IDLE"
    PLANNING = "PLANNING"
    READY = "READY"
    EXECUTING = "EXECUTING"
    SERVO = "SERVO"
    STOPPING = "STOPPING"
    LOCKED = "LOCKED"
    FAULT = "FAULT"


class MotionCode:
    """Стабильные машинные коды ответов диспетчера движения."""

    OK = "OK"
    MOTION_LOCKED = "MOTION_LOCKED"
    MOTION_BUSY = "MOTION_BUSY"
    OWNERSHIP_CONFLICT = "OWNERSHIP_CONFLICT"
    INVALID_MODE = "INVALID_MODE"
    INVALID_REQUEST = "INVALID_REQUEST"
    PLAN_NOT_FOUND = "PLAN_NOT_FOUND"
    PLAN_IN_USE = "PLAN_IN_USE"
    INVALID_PLAN = "INVALID_PLAN"
    STALE_PLAN_START_STATE = "STALE_PLAN_START_STATE"
    STALE_PLAN_SCENE = "STALE_PLAN_SCENE"
    STALE_PLAN_EPOCH = "STALE_PLAN_EPOCH"
    STALE_PLAN_TOOL = "STALE_PLAN_TOOL"
    SCENE_STATE_UNAVAILABLE = "SCENE_STATE_UNAVAILABLE"
    SCENE_STALE = "SCENE_STALE"
    ROBOT_STATE_UNAVAILABLE = "ROBOT_STATE_UNAVAILABLE"
    PLANNING_FAILED = "PLANNING_FAILED"
    EXECUTION_FAILED = "EXECUTION_FAILED"
    STOPPED = "STOPPED"
    STOP_FAILED = "STOP_FAILED"
    SERVO_TIMEOUT = "SERVO_TIMEOUT"
    SERVO_STALE_COMMAND = "SERVO_STALE_COMMAND"
    SERVO_STREAM_MISMATCH = "SERVO_STREAM_MISMATCH"
    SERVO_STALE_SEQUENCE = "SERVO_STALE_SEQUENCE"
    SERVO_INVALID_COMMAND = "SERVO_INVALID_COMMAND"
    SERVO_DRIVER_UNAVAILABLE = "SERVO_DRIVER_UNAVAILABLE"
    SERVO_PAUSE = "SERVO_PAUSE"
    STOP_REQUESTED = "STOP_REQUESTED"
    LOCK_REQUESTED = "LOCK_REQUESTED"
    CANCELED = "CANCELED"
    NOT_IN_FAULT = "NOT_IN_FAULT"
    DRIVER_UNAVAILABLE = "DRIVER_UNAVAILABLE"
    STOP_TIMEOUT = "STOP_TIMEOUT"
    BRAKING_TIMEOUT = "BRAKING_TIMEOUT"
    FEEDBACK_STALE = "FEEDBACK_STALE"
    TRACKING_MISMATCH = "TRACKING_MISMATCH"
    TRACKING_ERROR = "TRACKING_ERROR"
    PROFILE_INFEASIBLE = "PROFILE_INFEASIBLE"
    PROFILE_LIMIT_VIOLATION = "PROFILE_LIMIT_VIOLATION"
    PROFILE_INVALID = "PROFILE_INVALID"
    BRAKING_PLANNER_UNAVAILABLE = "BRAKING_PLANNER_UNAVAILABLE"
    CONTROLLER_UNAVAILABLE = "CONTROLLER_UNAVAILABLE"
    FAULT_STATE = "FAULT_STATE"
    SAFETY_STOP_REQUESTED = "SAFETY_STOP_REQUESTED"
    LOCKED = "LOCKED"


_JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]


def _json_safe(value):
    """Преобразует значения для строгого JSON без NaN и Inf."""
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if isinstance(value, bool):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (int, str)) or value is None:
        return value
    return str(value)


def _now_msg(node: Node):
    """Возвращает текущую метку времени узла для сообщений."""
    return node.get_clock().now().to_msg()


def _compose_pose_matrix(parent_matrix, child_matrix):
    """Умножает однородные матрицы 4×4."""
    result = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(4):
            result[i][j] = sum(
                parent_matrix[i][k] * child_matrix[k][j] for k in range(4)
            )
    return result


def _pose_msg_to_matrix(pose: Pose):
    """Преобразует geometry_msgs/Pose в однородную матрицу 4×4."""
    x, y, z, w = (
        float(pose.orientation.x),
        float(pose.orientation.y),
        float(pose.orientation.z),
        float(pose.orientation.w),
    )
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        x, y, z, w = 0.0, 0.0, 0.0, 1.0
    else:
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
    matrix = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    matrix[0][0] = 1.0 - 2.0 * (y * y + z * z)
    matrix[0][1] = 2.0 * (x * y - z * w)
    matrix[0][2] = 2.0 * (x * z + y * w)
    matrix[1][0] = 2.0 * (x * y + z * w)
    matrix[1][1] = 1.0 - 2.0 * (x * x + z * z)
    matrix[1][2] = 2.0 * (y * z - x * w)
    matrix[2][0] = 2.0 * (x * z - y * w)
    matrix[2][1] = 2.0 * (y * z + x * w)
    matrix[2][2] = 1.0 - 2.0 * (x * x + y * y)
    matrix[0][3] = float(pose.position.x)
    matrix[1][3] = float(pose.position.y)
    matrix[2][3] = float(pose.position.z)
    return matrix


def _matrix_to_pose_msg(matrix):
    """Преобразует однородную матрицу 4×4 в geometry_msgs/Pose."""
    pose = Pose()
    pose.position.x = float(matrix[0][3])
    pose.position.y = float(matrix[1][3])
    pose.position.z = float(matrix[2][3])
    trace = matrix[0][0] + matrix[1][1] + matrix[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (matrix[2][1] - matrix[1][2]) / s
        y = (matrix[0][2] - matrix[2][0]) / s
        z = (matrix[1][0] - matrix[0][1]) / s
    elif matrix[0][0] > matrix[1][1] and matrix[0][0] > matrix[2][2]:
        s = math.sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]) * 2.0
        w = (matrix[2][1] - matrix[1][2]) / s
        x = 0.25 * s
        y = (matrix[0][1] + matrix[1][0]) / s
        z = (matrix[0][2] + matrix[2][0]) / s
    elif matrix[1][1] > matrix[2][2]:
        s = math.sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]) * 2.0
        w = (matrix[0][2] - matrix[2][0]) / s
        x = (matrix[0][1] + matrix[1][0]) / s
        y = 0.25 * s
        z = (matrix[1][2] + matrix[2][1]) / s
    else:
        s = math.sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]) * 2.0
        w = (matrix[1][0] - matrix[0][1]) / s
        x = (matrix[0][2] + matrix[2][0]) / s
        y = (matrix[1][2] + matrix[2][1]) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    pose.orientation.x = float(x / norm)
    pose.orientation.y = float(y / norm)
    pose.orientation.z = float(z / norm)
    pose.orientation.w = float(w / norm)
    return pose


def _interp_command_points(points: list[dict], time_value: float) -> dict:
    """Линейно интерполирует состояние команды в заданный момент времени."""
    if not points:
        return {"q": [0.0] * 7, "v": [0.0] * 7, "a": [0.0] * 7}
    if time_value <= points[0]["t"]:
        first = points[0]
        return {"q": first["q"], "v": first["v"], "a": first["a"]}
    if time_value >= points[-1]["t"]:
        last = points[-1]
        return {"q": last["q"], "v": last["v"], "a": last["a"]}
    low = 0
    high = len(points) - 1
    while high - low > 1:
        mid = (low + high) // 2
        if points[mid]["t"] <= time_value:
            low = mid
        else:
            high = mid
    p0 = points[low]
    p1 = points[high]
    dt = max(1e-9, p1["t"] - p0["t"])
    alpha = max(0.0, min(1.0, (time_value - p0["t"]) / dt))
    return {
        "q": [a + (b - a) * alpha for a, b in zip(p0["q"], p1["q"])],
        "v": [a + (b - a) * alpha for a, b in zip(p0["v"], p1["v"])],
        "a": [a + (b - a) * alpha for a, b in zip(p0["a"], p1["a"])],
    }


def _trajectory_points_from_joint_trajectory(joint_trajectory) -> list[dict]:
    """Преобразует JointTrajectory в список точек с каноническим порядком осей."""
    names = list(joint_trajectory.joint_names) or list(_JOINT_NAMES)
    index = {str(name): idx for idx, name in enumerate(names)}
    points = []
    for point in joint_trajectory.points:
        positions = list(point.positions)
        if len(positions) != len(names) or not all(n in index for n in _JOINT_NAMES):
            continue
        ordered_q = [float(positions[index[name]]) for name in _JOINT_NAMES]
        velocities = list(point.velocities)
        accelerations = list(point.accelerations)
        ordered_v = (
            [float(velocities[index[name]]) for name in _JOINT_NAMES]
            if len(velocities) == len(names)
            else [0.0] * 7
        )
        ordered_a = (
            [float(accelerations[index[name]]) for name in _JOINT_NAMES]
            if len(accelerations) == len(names)
            else [0.0] * 7
        )
        time_value = (
            float(point.time_from_start.sec)
            + float(point.time_from_start.nanosec) * 1e-9
        )
        points.append({"t": time_value, "q": ordered_q, "v": ordered_v, "a": ordered_a})
    points.sort(key=lambda item: item["t"])
    return points


def _validate_controlled_stop_profile(profile: dict) -> dict:
    """Проверяет структуру профиля торможения и возвращает нормализованные значения."""
    if not isinstance(profile, dict):
        raise ValueError("Профиль управляемого торможения должен быть словарём")
    schema = str(profile.get("schema") or "")
    if schema != "controlled-stop-profile-v1":
        raise ValueError(f"Неизвестная схема профиля торможения: {schema!r}")
    units = profile.get("units")
    if not isinstance(units, dict):
        raise ValueError("В профиле торможения отсутствует секция units")
    for key in ("position", "velocity", "acceleration", "jerk", "time"):
        if key not in units:
            raise ValueError(f"В профиле торможения не указаны единицы {key}")
    joints = profile.get("joint_limits")
    if not isinstance(joints, dict):
        raise ValueError("В профиле торможения отсутствует секция joint_limits")
    braking = profile.get("braking")
    if not isinstance(braking, dict):
        raise ValueError("В профиле торможения отсутствует секция braking")
    velocity_scale = float(braking.get("velocity_scale", 1.0))
    acceleration_scale = float(braking.get("acceleration_scale", 1.0))
    jerk_scale = float(braking.get("jerk_scale", 1.0))
    for name, value in (
        ("velocity_scale", velocity_scale),
        ("acceleration_scale", acceleration_scale),
        ("jerk_scale", jerk_scale),
    ):
        if not math.isfinite(value) or value <= 0.0 or value > 1.0:
            raise ValueError(f"Недопустимый масштаб {name} в профиле торможения: {value}")
    normalized = {
        "raw": profile,
        "joint_limits": {},
        "max_velocity": [],
        "max_acceleration": [],
        "max_jerk": [],
        "min_position": [],
        "max_position": [],
        "velocity_scale": velocity_scale,
        "acceleration_scale": acceleration_scale,
        "jerk_scale": jerk_scale,
    }
    for name in _JOINT_NAMES:
        entry = joints.get(name)
        if not isinstance(entry, dict):
            raise ValueError(f"В профиле торможения отсутствует запись сустава {name}")
        try:
            values = {
                "min_position": float(entry["min_position"]),
                "max_position": float(entry["max_position"]),
                "max_velocity": float(entry["max_velocity"]),
                "max_acceleration": float(entry["max_acceleration"]),
                "max_jerk": float(entry["max_jerk"]),
            }
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"Некорректные пределы сустава {name}: {exc}") from exc
        if (
            not all(math.isfinite(v) for v in values.values())
            or values["min_position"] >= values["max_position"]
            or values["max_velocity"] <= 0.0
            or values["max_acceleration"] <= 0.0
            or values["max_jerk"] <= 0.0
        ):
            raise ValueError(f"Недопустимые пределы сустава {name} в профиле торможения")
        normalized["joint_limits"][name] = dict(values)
        normalized["max_velocity"].append(values["max_velocity"] * velocity_scale)
        normalized["max_acceleration"].append(values["max_acceleration"] * acceleration_scale)
        normalized["max_jerk"].append(values["max_jerk"] * jerk_scale)
        normalized["min_position"].append(values["min_position"])
        normalized["max_position"].append(values["max_position"])

    def section(name: str) -> dict:
        value = profile.get(name)
        if not isinstance(value, dict):
            raise ValueError(f"В профиле торможения отсутствует секция {name}")
        return value

    sampling = section("sampling")
    derivative = section("derivatives")
    feedback = section("feedback")
    tracking = section("tracking")
    rest = section("rest")
    timeouts = section("timeouts")
    limits = section("limits")
    trace_cfg = profile.get("trace") or {}

    def positive(section_data: dict, key: str, section_name: str, allow_zero: bool = False) -> float:
        try:
            value = float(section_data[key])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"В секции {section_name} отсутствует числовое поле {key}") from exc
        if not math.isfinite(value) or (value < 0.0 if allow_zero else value <= 0.0):
            raise ValueError(f"Недопустимое значение {section_name}.{key}: {value}")
        return value

    normalized.update({
        "sample_period": positive(sampling, "trajectory_period", "sampling"),
        "feedback_period": positive(sampling, "feedback_period", "sampling"),
        "trace_period": positive(sampling, "trace_period", "sampling"),
        "stale_timeout": positive(feedback, "stale_timeout", "feedback"),
        "max_command_delay": positive(feedback, "max_command_measurement_delay", "feedback", allow_zero=True),
        "transport_delay": positive(feedback, "transport_delay", "feedback", allow_zero=True),
        "command_position_mismatch": positive(feedback, "command_position_mismatch", "feedback"),
        "command_velocity_mismatch": positive(feedback, "command_velocity_mismatch", "feedback"),
        "command_acceleration_mismatch": positive(feedback, "command_acceleration_mismatch", "feedback"),
        "max_tracking_position_error": positive(tracking, "max_position_error", "tracking"),
        "max_tracking_velocity_error": positive(tracking, "max_velocity_error", "tracking"),
        "rest_velocity_threshold": positive(rest, "velocity_threshold", "rest", allow_zero=True),
        "rest_position_drift_threshold": positive(rest, "position_drift_threshold", "rest", allow_zero=True),
        "rest_window": positive(rest, "window", "rest"),
        "rest_settle_timeout": positive(rest, "settle_timeout", "rest"),
        "timeout_braking": positive(timeouts, "braking", "timeouts"),
        "timeout_stop": positive(timeouts, "stop", "timeouts"),
        "path_margin": positive(limits, "path_margin", "limits", allow_zero=True),
        "position_tolerance": positive(limits, "position_tolerance", "limits", allow_zero=True),
        "velocity_tolerance": positive(limits, "velocity_tolerance", "limits", allow_zero=True),
        "acceleration_tolerance": positive(limits, "acceleration_tolerance", "limits", allow_zero=True),
        "jerk_tolerance": positive(limits, "jerk_tolerance", "limits", allow_zero=True),
        "acceleration_window": positive(derivative, "acceleration_window", "derivatives"),
        "jerk_window": positive(derivative, "jerk_window", "derivatives"),
        "derivative_min_samples": int(positive(derivative, "min_samples", "derivatives")),
        "acceleration_method": str(derivative.get("acceleration_method", "")),
        "jerk_method": str(derivative.get("jerk_method", "")),
        "trace_format": str(trace_cfg.get("format", "iiwa-motion-trace-v1")),
        "trace_keep": max(1, int(trace_cfg.get("keep", 20))),
    })
    return normalized


def load_controlled_stop_profile(path: str, joint_limits_path: str = "") -> dict:
    """Загружает YAML-профиль торможения и сверяет пределы с joint_limits.yaml."""
    profile_path = Path(str(path or ""))
    if not profile_path.is_file():
        raise ValueError(f"Файл профиля управляемого торможения не найден: {path!r}")
    try:
        data = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise ValueError(f"Не удалось прочитать профиль торможения {path}: {exc}") from exc
    normalized = _validate_controlled_stop_profile(data)
    if joint_limits_path and Path(joint_limits_path).is_file():
        try:
            limits_data = yaml.safe_load(Path(joint_limits_path).read_text(encoding="utf-8")) or {}
            joint_entries = limits_data.get("joint_limits", {})
            for name in _JOINT_NAMES:
                entry = joint_entries.get(name)
                if not isinstance(entry, dict):
                    continue
                profile_entry = normalized["joint_limits"][name]
                pairs = (
                    ("max_velocity", "max_velocity"),
                    ("max_acceleration", "max_acceleration"),
                    ("max_jerk", "max_jerk"),
                )
                for profile_key, limits_key in pairs:
                    if limits_key in entry:
                        limit_value = float(entry[limits_key])
                        if profile_entry[profile_key] > limit_value + 1e-6:
                            raise ValueError(
                                f"Предел {profile_key} сустава {name} в профиле торможения "
                                f"({profile_entry[profile_key]}) превышает joint_limits.yaml "
                                f"({limit_value})"
                            )
                for key in ("min_position", "max_position"):
                    if key in entry:
                        if abs(float(entry[key]) - profile_entry[key]) > 0.05:
                            raise ValueError(
                                f"Граница {key} сустава {name} в профиле торможения не "
                                f"согласована с joint_limits.yaml"
                            )
        except ValueError:
            raise
        except Exception as exc:
            raise ValueError(f"Не удалось проверить профиль по joint_limits.yaml: {exc}") from exc
    normalized["path"] = str(profile_path)
    return normalized


@dataclass
class StopOutcome:
    """Результат контролируемого останова для перехода состояния."""

    success: bool
    code: str
    message: str
    confirmed: bool
    max_velocity: float
    elapsed: float
    branch: str = "stop"
    fault_code: str = ""
    source: str = ""
    joint_name: str = ""
    planned_duration: float = 0.0
    path_length: list = field(default_factory=list)
    profile: dict = field(default_factory=dict)


class StopController:
    """Единый контролируемый останов с тормозным профилем Ruckig.

    Торможение строится в C++ сервисе /planning/plan_braking библиотекой
    Ruckig по согласованным последней команде и измерению, публикуется в JTC
    как непрерывная траектория без промежуточной отмены в hold, а завершение
    подтверждается свежими измерениями покоя всех семи осей.
    """

    def __init__(
        self,
        manager: "MotionManager",
        *,
        velocity_tolerance: float = 0.02,
        timeout: float = 4.5,
        settle_samples: int = 2,
    ) -> None:
        self._manager = manager
        self._velocity_tolerance = float(velocity_tolerance)
        self._timeout = float(timeout)
        self._settle_samples = max(1, int(settle_samples))

    def _outcome_fault(
        self,
        *,
        code: str,
        message: str,
        source: str,
        elapsed: float,
        branch: str,
        joint_name: str = "",
        profile: Optional[dict] = None,
    ) -> StopOutcome:
        """Формирует отказ останова с русской причиной и источником."""
        return StopOutcome(
            success=False,
            code=code,
            message=message,
            confirmed=False,
            max_velocity=float("inf"),
            elapsed=float(elapsed),
            branch=branch,
            fault_code=code,
            source=source,
            joint_name=joint_name,
            profile=profile or {},
        )

    def execute(self, context: dict) -> StopOutcome:
        """Выполняет останов: согласование, Ruckig, выдача в JTC, контроль покоя."""
        manager = self._manager
        gateway = manager._gateway

        def sim_now() -> float:
            return manager._sim_now()

        started = sim_now()
        branch_getter = getattr(manager, "_current_stop_branch", None)
        branch = branch_getter() if callable(branch_getter) else str(context.get("branch", "stop"))
        request_id = str(context.get("request_id", ""))
        trace_id = str(context.get("trace_id", ""))
        profile = None
        try:
            profile = manager._load_stop_profile()
        except Exception as exc:
            return self._outcome_fault(
                code=MotionCode.PROFILE_INVALID,
                message=f"Профиль управляемого торможения недействителен: {exc}",
                source="profile",
                elapsed=sim_now() - started,
                branch=branch,
            )
        timeout_getter = getattr(manager, "_current_stop_timeout", None)
        stop_timeout = timeout_getter(profile) if callable(timeout_getter) else min(
            self._timeout, profile["timeout_stop"]
        )
        if not math.isfinite(stop_timeout) or stop_timeout <= 0.0:
            return self._outcome_fault(
                code=MotionCode.STOP_TIMEOUT,
                message=f"Недопустимый срок останова: {stop_timeout}",
                source="timeout",
                elapsed=sim_now() - started,
                branch=branch,
                profile=profile,
            )
        gateway = manager._gateway
        if gateway is None:
            return self._outcome_fault(
                code=MotionCode.DRIVER_UNAVAILABLE,
                message="Внутренний шлюз привода недоступен для контролируемого останова",
                source="driver",
                elapsed=sim_now() - started,
                branch=branch,
                profile=profile,
            )

        owner = str(context.get("owner") or "")
        is_servo_stop = owner == "servo" or str(context.get("mode") or "") == "servo"
        if is_servo_stop:
            if not gateway.servo_pause(True):
                return self._outcome_fault(
                    code=MotionCode.DRIVER_UNAVAILABLE,
                    message="Не удалось поставить Servo на паузу для передачи владения торможению",
                    source="driver",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )

        now = sim_now()
        gateway_now = gateway.sim_now()
        measurement = gateway.measurement_state(profile)
        if not measurement or not measurement.get("valid"):
            return self._outcome_fault(
                code=MotionCode.FEEDBACK_STALE,
                message="Нет корректных свежих измерений всех семи суставов для торможения",
                source="feedback",
                elapsed=now - started,
                branch=branch,
                joint_name=(measurement or {}).get("stale_joints", [""])[0] if measurement else "",
                profile=profile,
            )
        if not measurement.get("fresh"):
            stale = list(measurement.get("stale_joints") or [])
            joint_name = stale[0] if stale else ""
            return self._outcome_fault(
                code=MotionCode.FEEDBACK_STALE,
                message=(
                    "Обратная связь устарела по суставам: "
                    + ", ".join(stale)
                    + f" (порог {profile['stale_timeout']:.3f} с)"
                ),
                source="feedback",
                elapsed=now - started,
                branch=branch,
                joint_name=joint_name,
                profile=profile,
            )
        q_meas = list(measurement["q"])
        v_meas = list(measurement["v"])
        a_meas = list(measurement["a"])
        sample_age = float(measurement.get("sample_age", 0.0))
        # Оценка ускорения по разностям скоростей может дать физически
        # невозможный выброс при редком/неравномерном пакете измерений.
        # Такой выброс не используется для прогноза рассогласования.
        implausible_acceleration = any(
            not math.isfinite(a_meas[i])
            or abs(a_meas[i]) > profile["max_acceleration"][i] * 1.5
            for i in range(7)
        )
        if implausible_acceleration:
            a_meas = [0.0] * 7
        command_ref = gateway.command_reference(gateway_now)
        command_active = bool(
            command_ref
            and command_ref.get("active")
            and command_ref.get("kind") in ("action", "braking")
        )
        delay_est = sample_age + profile["transport_delay"]
        if command_active:
            delay_est = float(
                gateway.estimate_command_delay(
                    q_meas,
                    gateway_now,
                    profile["max_command_delay"],
                    profile["sample_period"],
                )
            )
        if implausible_acceleration:
            delay_est = 0.0
        delay_est = max(0.0, min(profile["max_command_delay"], float(delay_est)))
        q_pred = [
            q_meas[i] + v_meas[i] * delay_est + 0.5 * a_meas[i] * delay_est * delay_est
            for i in range(7)
        ]
        v_pred = [v_meas[i] + a_meas[i] * delay_est for i in range(7)]
        a_pred = list(a_meas)
        if command_active:
            q_cmd_ref = list(command_ref["q"])
            v_cmd_ref = list(command_ref["v"])
            a_cmd_ref = list(command_ref["a"])
            mismatch_q = [abs(q_pred[i] - q_cmd_ref[i]) for i in range(7)]
            mismatch_v = [abs(v_pred[i] - v_cmd_ref[i]) for i in range(7)]
            mismatch_a = [abs(a_pred[i] - a_cmd_ref[i]) for i in range(7)]
            max_q = max(mismatch_q)
            max_v = max(mismatch_v)
            max_a = max(mismatch_a)
            worst_joint = max(range(7), key=lambda i: mismatch_q[i])
            if (
                max_q > profile["command_position_mismatch"]
                or max_v > profile["command_velocity_mismatch"]
                or max_a > profile["command_acceleration_mismatch"]
            ):
                return self._outcome_fault(
                    code=MotionCode.TRACKING_MISMATCH,
                    message=(
                        "Рассогласование последней команды и измерения выше допустимого: "
                        f"dq={max_q:.4f} рад, dv={max_v:.4f} рад/с, "
                        f"da={max_a:.4f} рад/с^2; сустав {_JOINT_NAMES[worst_joint]}, "
                        f"оценённая задержка {delay_est:.4f} с"
                    ),
                    source="tracking",
                    elapsed=now - started,
                    branch=branch,
                    joint_name=_JOINT_NAMES[worst_joint],
                    profile=profile,
                )
            q0 = list(q_cmd_ref)
            v0 = list(v_cmd_ref)
            a0 = list(a_cmd_ref)
            # Команда с нулевыми производными может быть позиционной
            # траекторией, которую контроллер интерполирует с ненулевой
            # скоростью. В этом случае торможение строится по измерениям,
            # иначе Ruckig получил бы нулевую длительность при движении.
            command_still = (
                max(abs(v) for v in v0) <= profile["rest_velocity_threshold"]
                and max(abs(a) for a in a0) <= 0.05
            )
            measured_moving = (
                max(abs(v) for v in v_pred) > profile["rest_velocity_threshold"]
                or max(abs(a) for a in a_pred) > 0.5
            )
            if command_still and measured_moving:
                q0 = q_pred
                v0 = v_pred
                a0 = a_pred
        else:
            q0 = q_pred
            v0 = v_pred
            a0 = a_pred
        for i in range(7):
            if not all(math.isfinite(v) for v in (q0[i], v0[i], a0[i])):
                return self._outcome_fault(
                    code=MotionCode.FEEDBACK_STALE,
                    message=f"Нечисловое состояние сустава {_JOINT_NAMES[i]} при согласовании торможения",
                    source="feedback",
                    elapsed=sim_now() - started,
                    branch=branch,
                    joint_name=_JOINT_NAMES[i],
                    profile=profile,
                )
            velocity_clamped = False
            if is_servo_stop and abs(v0[i]) > profile["max_velocity"][i]:
                v0[i] = math.copysign(profile["max_velocity"][i], v0[i])
                velocity_clamped = True
            elif abs(v0[i]) > profile["max_velocity"][i] + profile["velocity_tolerance"]:
                return self._outcome_fault(
                    code=MotionCode.PROFILE_LIMIT_VIOLATION,
                    message=(
                        f"Скорость сустава {_JOINT_NAMES[i]} ({abs(v0[i]):.4f} рад/с) "
                        f"превышает предел профиля {profile['max_velocity'][i]:.4f} рад/с"
                    ),
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=branch,
                    joint_name=_JOINT_NAMES[i],
                    profile=profile,
                )
            if is_servo_stop and abs(a0[i]) > profile["max_acceleration"][i]:
                a0[i] = math.copysign(profile["max_acceleration"][i], a0[i])
            elif abs(a0[i]) > profile["max_acceleration"][i] + profile["acceleration_tolerance"]:
                return self._outcome_fault(
                    code=MotionCode.PROFILE_LIMIT_VIOLATION,
                    message=(
                        f"Ускорение сустава {_JOINT_NAMES[i]} ({abs(a0[i]):.4f} рад/с^2) "
                        f"превышает предел профиля {profile['max_acceleration'][i]:.4f} рад/с^2"
                    ),
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=branch,
                    joint_name=_JOINT_NAMES[i],
                    profile=profile,
                )
            if abs(a0[i]) > profile["max_acceleration"][i]:
                a0[i] = math.copysign(profile["max_acceleration"][i], a0[i])
            if is_servo_stop and v0[i] * a0[i] > 0.0:
                peak_velocity = abs(v0[i]) + (
                    a0[i] * a0[i]
                ) / (2.0 * max(profile["max_jerk"][i], 1e-6))
                if (
                    velocity_clamped
                    or abs(v0[i]) >= profile["max_velocity"][i] * (1.0 - 1e-6)
                    or peak_velocity > profile["max_velocity"][i] * 0.98
                ):
                    a0[i] = 0.0
                    if abs(v0[i]) > profile["max_velocity"][i] * 0.98:
                        v0[i] = math.copysign(
                            profile["max_velocity"][i] * 0.98, v0[i]
                        )
                        velocity_clamped = True
        at_rest = (
            all(abs(v_meas[i]) <= profile["rest_velocity_threshold"] for i in range(7))
            and all(abs(v0[i]) <= profile["rest_velocity_threshold"] for i in range(7))
            and max(abs(a_meas[i]) for i in range(7)) <= 0.5
        )
        needs_braking = bool(command_active or not at_rest)
        planned_points: list[dict] = []
        duration = 0.0
        path_length: list[float] = [0.0] * 7
        planned_trajectory = None
        if needs_braking:
            max_braking_duration = min(
                profile["timeout_braking"],
                stop_timeout - profile["rest_window"] - 0.05,
            )
            if max_braking_duration <= 0.0:
                return self._outcome_fault(
                    code=MotionCode.STOP_TIMEOUT,
                    message=(
                        "Срок останова слишком мал для торможения и окна покоя: "
                        f"{stop_timeout:.3f} с"
                    ),
                    source="timeout",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )
            request = PlanBraking.Request()
            request.initial_position = [float(v) for v in q0]
            request.initial_velocity = [float(v) for v in v0]
            request.initial_acceleration = [float(v) for v in a0]
            request.max_velocity = [float(v) for v in profile["max_velocity"]]
            request.max_acceleration = [float(v) for v in profile["max_acceleration"]]
            request.max_jerk = [float(v) for v in profile["max_jerk"]]
            request.min_position = [float(v) for v in profile["min_position"]]
            request.max_position = [float(v) for v in profile["max_position"]]
            request.sample_period = float(profile["sample_period"])
            request.path_margin = float(profile["path_margin"])
            request.max_duration = float(max_braking_duration)
            response, error = manager._call_service_sync(
                manager._braking_client,
                request,
                timeout=2.0,
                service_name="/planning/plan_braking",
            )
            if error or response is None:
                return self._outcome_fault(
                    code=MotionCode.BRAKING_PLANNER_UNAVAILABLE,
                    message=(
                        "Сервис расчёта тормозного профиля Ruckig недоступен: "
                        + (error or "нет ответа")
                    ),
                    source="driver",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )
            if not response.success:
                code = MotionCode.PROFILE_INFEASIBLE
                if str(response.code) == "LIMIT_VIOLATION":
                    code = MotionCode.PROFILE_LIMIT_VIOLATION
                return self._outcome_fault(
                    code=code,
                    message=(
                        "Тормозной профиль невыполним: "
                        + (response.message or response.code or "Ruckig отклонил профиль")
                    ),
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )
            planned_trajectory = response.trajectory
            planned_points = _trajectory_points_from_joint_trajectory(
                planned_trajectory.joint_trajectory
            )
            duration = float(response.duration)
            if (
                len(planned_points) < 2
                or not math.isfinite(duration)
                or duration <= 0.0
                or duration > max_braking_duration + 1e-6
            ):
                return self._outcome_fault(
                    code=MotionCode.PROFILE_INFEASIBLE,
                    message=(
                        "Тормозной профиль Ruckig должен содержать минимум две точки "
                        f"и конечную длительность в пределах срока; получено точек "
                        f"{len(planned_points)}, длительность {duration:.4f} с"
                    ),
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )
            previous_time = -1.0
            for point_idx, point in enumerate(planned_points):
                if (
                    len(point["q"]) != 7
                    or len(point["v"]) != 7
                    or len(point["a"]) != 7
                    or point["t"] + 1e-9 < previous_time
                ):
                    return self._outcome_fault(
                        code=MotionCode.PROFILE_INFEASIBLE,
                        message=f"Точка {point_idx} тормозного профиля некорректна",
                        source="profile",
                        elapsed=sim_now() - started,
                        branch=branch,
                        profile=profile,
                    )
                previous_time = point["t"]
                for i in range(7):
                    if not all(
                        math.isfinite(v)
                        for v in (point["q"][i], point["v"][i], point["a"][i])
                    ):
                        return self._outcome_fault(
                            code=MotionCode.PROFILE_INFEASIBLE,
                            message=f"Точка {point_idx} тормозного профиля содержит нечисловое значение",
                            source="profile",
                            elapsed=sim_now() - started,
                            branch=branch,
                            profile=profile,
                        )
                    if not (
                        profile["min_position"][i] + profile["path_margin"] - profile["position_tolerance"]
                        <= point["q"][i]
                        <= profile["max_position"][i] - profile["path_margin"] + profile["position_tolerance"]
                    ):
                        return self._outcome_fault(
                            code=MotionCode.PROFILE_INFEASIBLE,
                            message=(
                                f"Тормозной путь сустава {_JOINT_NAMES[i]} выходит за границы "
                                f"с запасом {profile['path_margin']:.4f} рад"
                            ),
                            source="profile",
                            elapsed=sim_now() - started,
                            branch=branch,
                            joint_name=_JOINT_NAMES[i],
                            profile=profile,
                        )
                    if abs(point["v"][i]) > profile["max_velocity"][i] + profile["velocity_tolerance"]:
                        return self._outcome_fault(
                            code=MotionCode.PROFILE_LIMIT_VIOLATION,
                            message=f"Тормозной профиль нарушает предел скорости сустава {_JOINT_NAMES[i]}",
                            source="profile",
                            elapsed=sim_now() - started,
                            branch=branch,
                            joint_name=_JOINT_NAMES[i],
                            profile=profile,
                        )
                    if abs(point["a"][i]) > profile["max_acceleration"][i] + profile["acceleration_tolerance"]:
                        return self._outcome_fault(
                            code=MotionCode.PROFILE_LIMIT_VIOLATION,
                            message=f"Тормозной профиль нарушает предел ускорения сустава {_JOINT_NAMES[i]}",
                            source="profile",
                            elapsed=sim_now() - started,
                            branch=branch,
                            joint_name=_JOINT_NAMES[i],
                            profile=profile,
                        )
            if (
                max(abs(v) for v in planned_points[-1]["v"]) > 1e-4
                or max(abs(a) for a in planned_points[-1]["a"]) > 1e-3
            ):
                return self._outcome_fault(
                    code=MotionCode.PROFILE_INFEASIBLE,
                    message="Конечные скорость и ускорение тормозного профиля должны быть нулевыми",
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=branch,
                    profile=profile,
                )
            path_length = [float(v) for v in response.path_length] if len(response.path_length) == 7 else [0.0] * 7
            manager._trace_event(
                "braking_plan",
                request_id=request_id,
                branch=manager._current_stop_branch(),
                duration=duration,
                stop_positions=list(response.stop_positions),
                path_length=path_length,
                max_velocity=float(response.max_velocity),
                max_acceleration=float(response.max_acceleration),
                max_jerk=float(response.max_jerk),
                limits={
                    "max_velocity": list(profile["max_velocity"]),
                    "max_acceleration": list(profile["max_acceleration"]),
                    "max_jerk": list(profile["max_jerk"]),
                    "path_margin": profile["path_margin"],
                },
                initial_state={
                    "q": q0,
                    "v": v0,
                    "a": a0,
                    "delay": delay_est,
                    "measured_q": q_meas,
                    "measured_v": v_meas,
                    "measured_a": a_meas,
                    "command_active": command_active,
                },
            )
            manager._trace_command_trajectory(
                planned_points, source="braking_ruckig", duration=duration
            )

        manager._publish_stop_feedback(
            phase="braking" if needs_braking else "settling",
            branch=manager._current_stop_branch(),
            confirmed=False,
            elapsed=sim_now() - started,
            max_velocity=max(abs(float(v)) for v in v_meas),
            code=context.get("code", MotionCode.STOP_REQUESTED),
            message="Выполняется контролируемый останов",
            request_id=request_id,
            request_accepted=True,
            latched=manager._stop_escalated,
            trace_id=trace_id,
        )
        manager._trace_event(
            "stop_requested",
            request_id=request_id,
            request_accepted=True,
            branch=manager._current_stop_branch(),
            latched=bool(manager._stop_escalated),
            delay=delay_est,
            phase="braking" if needs_braking else "settling",
        )
        send_time = sim_now()
        if needs_braking:
            if planned_trajectory is None or not planned_points:
                return self._outcome_fault(
                    code=MotionCode.PROFILE_INFEASIBLE,
                    message="Тормозной профиль отсутствует для движущегося робота",
                    source="profile",
                    elapsed=sim_now() - started,
                    branch=manager._current_stop_branch(),
                    profile=profile,
                )
            if not gateway.publish_braking_trajectory(planned_trajectory):
                return self._outcome_fault(
                    code=MotionCode.DRIVER_UNAVAILABLE,
                    message="Не удалось передать тормозной профиль контроллеру JTC",
                    source="driver",
                    elapsed=sim_now() - started,
                    branch=manager._current_stop_branch(),
                    profile=profile,
                )
            manager._trace_event(
                "braking_start",
                request_id=request_id,
                duration=duration,
                phase="braking",
                branch=manager._current_stop_branch(),
            )
            phase = "braking"
            braking_ends_at = send_time + duration
            braking_deadline = send_time + min(profile["timeout_braking"], stop_timeout)
        else:
            phase = "settling"
            braking_ends_at = send_time
            braking_deadline = send_time + min(profile["rest_settle_timeout"], stop_timeout)
            manager._trace_event(
                "rest_settling",
                request_id=request_id,
                phase="settling",
                branch=manager._current_stop_branch(),
            )

        deadline = started + stop_timeout
        rest_since = None
        rest_anchor = None
        last_feedback = 0.0
        last_max_velocity = max(abs(float(v)) for v in v_meas)
        while True:
            now = sim_now()
            branch = manager._current_stop_branch()
            if now > deadline:
                return self._outcome_fault(
                    code=MotionCode.STOP_TIMEOUT,
                    message=(
                        "Превышен срок контролируемого останова "
                        f"{stop_timeout:.3f} с; подтверждение покоя не получено"
                    ),
                    source="timeout",
                    elapsed=now - started,
                    branch=branch,
                    profile=profile,
                )
            if needs_braking and phase == "braking" and now > braking_deadline:
                return self._outcome_fault(
                    code=MotionCode.BRAKING_TIMEOUT,
                    message=(
                        "Превышен срок торможения "
                        f"{min(profile['timeout_braking'], stop_timeout):.3f} с"
                    ),
                    source="timeout",
                    elapsed=now - started,
                    branch=branch,
                    profile=profile,
                )
            measurement = gateway.measurement_state(profile)
            if not measurement or not measurement.get("valid"):
                return self._outcome_fault(
                    code=MotionCode.FEEDBACK_STALE,
                    message="Потеряны корректные измерения всех семи суставов во время останова",
                    source="feedback",
                    elapsed=now - started,
                    branch=branch,
                    profile=profile,
                )
            if not measurement.get("fresh"):
                stale = list(measurement.get("stale_joints") or [])
                return self._outcome_fault(
                    code=MotionCode.FEEDBACK_STALE,
                    message=(
                        "Потеря свежей обратной связи во время останова: "
                        + ", ".join(stale)
                    ),
                    source="feedback",
                    elapsed=now - started,
                    branch=branch,
                    joint_name=(stale[0] if stale else ""),
                    profile=profile,
                )
            q_now = list(measurement["q"])
            v_now = list(measurement["v"])
            a_now = list(measurement["a"])
            max_velocity = max(abs(float(v)) for v in v_now)
            last_max_velocity = max_velocity
            elapsed = now - started
            if needs_braking and phase == "braking":
                if now >= braking_ends_at:
                    phase = "settling"
                    rest_since = None
                    rest_anchor = None
                    manager._trace_event(
                        "braking_end", request_id=request_id, duration=duration,
                        phase="settling", branch=branch,
                    )
                else:
                    command_time = max(0.0, (now - send_time) - delay_est)
                    expected = _interp_command_points(
                        planned_points, min(duration, command_time)
                    )
                    error_q = max(
                        abs(q_now[i] - expected["q"][i]) for i in range(7)
                    )
                    error_v = max(
                        abs(v_now[i] - expected["v"][i]) for i in range(7)
                    )
                    if not is_servo_stop and (
                        error_q > profile["max_tracking_position_error"]
                        or error_v > profile["max_tracking_velocity_error"]
                    ):
                        worst = max(
                            range(7), key=lambda i: abs(q_now[i] - expected["q"][i])
                        )
                        worst_v = max(
                            range(7), key=lambda i: abs(v_now[i] - expected["v"][i])
                        )
                        return self._outcome_fault(
                            code=MotionCode.TRACKING_ERROR,
                            message=(
                                "Отклонение от тормозного профиля выше допустимого: "
                                f"dq={error_q:.4f} рад, dv={error_v:.4f} рад/с; "
                                f"сустав {_JOINT_NAMES[worst]}; скорость "
                                f"{_JOINT_NAMES[worst_v]}: измерено {v_now[worst_v]:.4f}, "
                                f"профиль {expected['v'][worst_v]:.4f}, "
                                f"время {now - send_time:.4f} с, задержка {delay_est:.4f} с"
                            ),
                            source="tracking",
                            elapsed=elapsed,
                            branch=branch,
                            joint_name=_JOINT_NAMES[worst],
                            profile=profile,
                        )
                    if not is_servo_stop:
                        for i in range(7):
                            if abs(v_now[i]) > profile["max_velocity"][i] + profile["velocity_tolerance"]:
                                return self._outcome_fault(
                                    code=MotionCode.PROFILE_LIMIT_VIOLATION,
                                    message=(
                                        f"Скорость сустава {_JOINT_NAMES[i]} во время торможения "
                                        f"превышает предел профиля: {abs(v_now[i]):.4f} рад/с"
                                    ),
                                    source="tracking",
                                    elapsed=elapsed,
                                    branch=branch,
                                    joint_name=_JOINT_NAMES[i],
                                    profile=profile,
                                )
                            if abs(a_now[i]) > profile["max_acceleration"][i] + profile["acceleration_tolerance"]:
                                return self._outcome_fault(
                                    code=MotionCode.PROFILE_LIMIT_VIOLATION,
                                    message=(
                                        f"Ускорение сустава {_JOINT_NAMES[i]} во время торможения "
                                        f"превышает предел профиля: {abs(a_now[i]):.4f} рад/с^2"
                                    ),
                                    source="tracking",
                                    elapsed=elapsed,
                                    branch=branch,
                                    joint_name=_JOINT_NAMES[i],
                                    profile=profile,
                                )
            if phase == "settling":
                if rest_since is None:
                    rest_since = now
                    rest_anchor = list(q_now)
                drift = max(abs(q_now[i] - rest_anchor[i]) for i in range(7))
                if (
                    max_velocity <= profile["rest_velocity_threshold"]
                    and drift <= profile["rest_position_drift_threshold"]
                ):
                    if now - rest_since >= profile["rest_window"] + profile["feedback_period"]:
                        manager._trace_event(
                            "rest_confirmed",
                            request_id=request_id,
                            phase="stopped",
                            confirmed=True,
                            max_velocity=max_velocity,
                            elapsed=elapsed,
                            branch=branch,
                        )
                        return StopOutcome(
                            success=True,
                            code=str(context.get("code", MotionCode.STOP_REQUESTED)),
                            message=(
                                "Контролируемый останов подтверждён свежими измерениями "
                                "неподвижности всех семи суставов"
                            ),
                            confirmed=True,
                            max_velocity=max_velocity,
                            elapsed=elapsed,
                            branch=manager._current_stop_branch(),
                            planned_duration=duration,
                            path_length=path_length,
                            profile=profile,
                        )
                else:
                    rest_since = now
                    rest_anchor = list(q_now)
            if now - last_feedback >= 0.05:
                last_feedback = now
                manager._publish_stop_feedback(
                    phase=phase,
                    branch=branch,
                    confirmed=False,
                    elapsed=elapsed,
                    max_velocity=last_max_velocity,
                    code=context.get("code", MotionCode.STOP_REQUESTED),
                    message=(
                        "Торможение по профилю Ruckig"
                        if phase == "braking"
                        else "Ожидается подтверждение покоя всех семи осей"
                    ),
                    request_id=request_id,
                    request_accepted=True,
                    latched=bool(manager._stop_escalated),
                    trace_id=trace_id,
                )
                manager._publish_status()
            time.sleep(min(profile["feedback_period"], 0.02))


class DriveGatewayNode(Node):
    """Внутренний узел в домене привода: измерения, команды, счётчик, безопасность."""

    def __init__(self, manager: "MotionManager") -> None:
        super().__init__(
            "motion_drive_gateway",
            context=manager.drive_context,
            use_global_arguments=False,
        )
        self._manager = manager
        self._lock = threading.RLock()
        self._command_count = 0
        self._seen_goal_ids: set[bytes] = set()
        self._active_goal_handle = None
        self._deferred_goal_handle = None
        self._servo_type: Optional[int] = None
        self._joint_values = {
            name: {"q": None, "v": None, "last_seen": 0.0, "last_stamp": 0.0}
            for name in _JOINT_NAMES
        }
        self._samples: deque[dict] = deque(maxlen=400)
        self._sim_time = 0.0
        self._sim_time_wall = 0.0
        self._real_time_factor = 0.2
        self._last_rtf_stamp = 0.0
        self._last_rtf_wall = 0.0
        self._active_action_command: Optional[dict] = None
        self._braking_command: Optional[dict] = None
        self._topic_command: Optional[dict] = None
        self._cb_group = ReentrantCallbackGroup()

        qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_joint = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self._joint_jog_pub = self.create_publisher(
            JointJog, "/servo_node/delta_joint_cmds", qos_cmd
        )
        self._twist_pub = self.create_publisher(
            TwistStamped, "/servo_node/delta_twist_cmds", qos_cmd
        )
        self._pose_pub = self.create_publisher(
            PoseStamped, "/servo_node/pose_target_cmds", qos_cmd
        )
        self._command_pub = self.create_publisher(
            JointTrajectory, "/iiwa_arm_controller/joint_trajectory", qos_cmd
        )

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, qos_joint,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointTrajectory, "/iiwa_arm_controller/joint_trajectory",
            self._on_controller_command, qos_cmd, callback_group=self._cb_group,
        )
        self.create_subscription(
            GoalStatusArray, "/iiwa_arm_controller/follow_joint_trajectory/_action/status",
            self._on_action_status, qos_cmd, callback_group=self._cb_group,
        )

        self._follow_client = ActionClient(
            self, FollowJointTrajectory, "/iiwa_arm_controller/follow_joint_trajectory",
            callback_group=self._cb_group,
        )
        self._servo_pause_client = self.create_client(
            SetBool, "/servo_node/pause_servo", callback_group=self._cb_group
        )
        self._servo_type_client = self.create_client(
            ServoCommandType, "/servo_node/switch_command_type",
            callback_group=self._cb_group,
        )
        self._safety_client = self.create_client(
            RequestSafetyStop, "/motion_drive/safety_stop",
            callback_group=self._cb_group,
        )
        self._controllers_client = self.create_client(
            ListControllers, "/controller_manager/list_controllers",
            callback_group=self._cb_group,
        )
        ServoStatus = __import__(
            "moveit_msgs.msg", fromlist=["ServoStatus"]
        ).ServoStatus
        self.create_subscription(
            ServoStatus, "/servo_node/status", self._on_servo_status, qos_cmd,
            callback_group=self._cb_group,
        )

    def _on_servo_status(self, msg) -> None:
        """Передаёт статус установленного servo_node в публичный граф."""
        manager = self._manager
        try:
            manager._publish_servo_status(msg)
        except Exception:
            pass

    def sim_now(self) -> float:
        """Оценивает текущее симуляционное время по свежим /joint_states и RTF."""
        sim_time = self._sim_time
        if sim_time <= 0.0:
            return time.monotonic()
        elapsed_wall = max(0.0, time.monotonic() - self._sim_time_wall)
        factor = max(0.0, min(5.0, float(self._real_time_factor)))
        return sim_time + elapsed_wall * factor

    def _on_joint_states(self, msg: JointState) -> None:
        """Сохраняет измерения по каждому суставу с отметкой времени приёма."""
        now = time.monotonic()
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if stamp <= 0.0:
            stamp = self.sim_now()
        positions = list(msg.position)
        velocities = list(msg.velocity)
        names = list(msg.name)
        if not names and len(positions) >= 7:
            names = list(_JOINT_NAMES)
        with self._lock:
            if (
                self._last_rtf_stamp > 0.0
                and stamp > self._last_rtf_stamp
                and now > self._last_rtf_wall
            ):
                dt_sim = stamp - self._last_rtf_stamp
                dt_wall = now - self._last_rtf_wall
                if dt_wall > 1e-3:
                    instantaneous = max(0.0, min(5.0, dt_sim / dt_wall))
                    self._real_time_factor = (
                        0.8 * self._real_time_factor + 0.2 * instantaneous
                    )
            self._last_rtf_stamp = stamp
            self._last_rtf_wall = now
            self._sim_time = stamp
            self._sim_time_wall = now
        q_present: dict[str, float] = {}
        v_present: dict[str, float] = {}
        for index, raw_name in enumerate(names):
            name = str(raw_name)
            if name not in _JOINT_NAMES or index >= len(positions):
                continue
            position = float(positions[index])
            if not math.isfinite(position):
                continue
            q_present[name] = position
            velocity = None
            if index < len(velocities):
                candidate = float(velocities[index])
                if math.isfinite(candidate):
                    velocity = candidate
                    v_present[name] = candidate
            with self._lock:
                entry = self._joint_values[name]
                entry["q"] = position
                if velocity is not None:
                    entry["v"] = velocity
                entry["last_seen"] = now
                entry["last_stamp"] = stamp
        with self._lock:
            self._samples.append({
                "wall": now,
                "stamp": stamp,
                "q": q_present,
                "v": v_present,
            })

    def _on_controller_command(self, msg: JointTrajectory) -> None:
        """Учитывает реальную команду приводу и сохраняет её как опорную."""
        points = _trajectory_points_from_joint_trajectory(msg)
        with self._lock:
            self._command_count += 1
            if points:
                self._topic_command = {
                    "points": points,
                    "received_sim": self.sim_now(),
                    "duration": points[-1]["t"],
                }

    def _on_action_status(self, msg: GoalStatusArray) -> None:
        """Учитывает новые цели, реально принятые action-сервером контроллера."""
        with self._lock:
            for item in msg.status_list:
                goal_id = bytes(item.goal_info.goal_id.uuid)
                if item.status in (
                    GoalStatus.STATUS_ACCEPTED,
                    GoalStatus.STATUS_EXECUTING,
                    GoalStatus.STATUS_SUCCEEDED,
                    GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED,
                ):
                    if goal_id not in self._seen_goal_ids:
                        self._seen_goal_ids.add(goal_id)
                        self._command_count += 1

    def drive_command_count(self) -> int:
        """Возвращает число реально принятых приводом команд движения."""
        with self._lock:
            return int(self._command_count)

    def latest_joints(self):
        """Возвращает последнее известное состояние суставов в каноническом порядке."""
        now = time.monotonic()
        with self._lock:
            if any(self._joint_values[name]["q"] is None for name in _JOINT_NAMES):
                return None
            positions = [float(self._joint_values[name]["q"]) for name in _JOINT_NAMES]
            velocities = [
                float(self._joint_values[name]["v"] or 0.0) for name in _JOINT_NAMES
            ]
            sim = self.sim_now()
            ages = {
                name: sim - float(self._joint_values[name]["last_stamp"])
                if self._joint_values[name]["last_stamp"] > 0.0
                else float("inf")
                for name in _JOINT_NAMES
            }
            return {
                "name": list(_JOINT_NAMES),
                "position": positions,
                "velocity": velocities,
                "ages": ages,
                "fresh": all(age <= 0.3 for age in ages.values()),
            }

    @staticmethod
    def _slope(points: list[tuple[float, float]]) -> float:
        """Оценивает наклон прямой робастной медианой парных наклонов.

        Одиночный выброс скорости при неравномерном пакете измерений не
        должен порождать физически невозможное ускорение в диагностике.
        """
        if len(points) < 3:
            return 0.0
        slopes: list[float] = []
        for index in range(len(points)):
            t_i, y_i = points[index]
            for other in range(index + 1, len(points)):
                t_j, y_j = points[other]
                dt = float(t_j - t_i)
                if abs(dt) > 1e-9:
                    slopes.append(float((y_j - y_i) / dt))
        if not slopes:
            return 0.0
        slopes.sort()
        middle = len(slopes) // 2
        if len(slopes) % 2:
            return float(slopes[middle])
        return float(0.5 * (slopes[middle - 1] + slopes[middle]))

    def measurement_state(self, profile: dict) -> dict:
        """Возвращает q, v, оценённое ускорение и свежесть по всем семи осям."""
        now = time.monotonic()
        sim_now = self.sim_now()
        with self._lock:
            entries = {
                name: dict(self._joint_values[name]) for name in _JOINT_NAMES
            }
            samples = list(self._samples)
        ages = []
        stale_joints = []
        q_values = []
        v_values = []
        valid = True
        for name in _JOINT_NAMES:
            entry = entries[name]
            if entry["q"] is None or entry["v"] is None:
                valid = False
                q_values.append(float("nan"))
                v_values.append(float("nan"))
                ages.append(float("inf"))
                stale_joints.append(name)
                continue
            if entry["last_stamp"] > 0.0 and sim_now > 0.0:
                age = sim_now - float(entry["last_stamp"])
            else:
                age = now - float(entry["last_seen"]) if entry["last_seen"] > 0.0 else float("inf")
            ages.append(max(0.0, age))
            if age > float(profile["stale_timeout"]):
                stale_joints.append(name)
            q_values.append(float(entry["q"]))
            v_values.append(float(entry["v"]))
        fresh = bool(valid and not stale_joints)
        window = float(profile["acceleration_window"])
        min_samples = int(profile.get("derivative_min_samples", 3))
        latest_t = max(
            (float(sample["stamp"]) if float(sample["stamp"]) > 0.0 else float(sample["wall"])
             for sample in samples),
            default=sim_now,
        )
        accelerations = []
        for name in _JOINT_NAMES:
            points = []
            for sample in samples:
                if name not in sample["v"]:
                    continue
                t = float(sample["stamp"]) if float(sample["stamp"]) > 0.0 else float(sample["wall"])
                if t < latest_t - window - 1e-6:
                    continue
                points.append((t, float(sample["v"][name])))
            if len(points) >= max(3, min_samples):
                accelerations.append(self._slope(points))
            else:
                accelerations.append(0.0)
        if not valid:
            accelerations = [0.0] * 7
        sample_age = max(ages) if ages else float("inf")
        if not math.isfinite(sample_age):
            sample_age = 0.0 if valid else float("inf")
        return {
            "q": q_values,
            "v": v_values,
            "a": accelerations,
            "ages": ages,
            "valid": bool(valid),
            "fresh": bool(fresh),
            "stale_joints": stale_joints,
            "sample_age": float(sample_age),
            "wall": now,
            "sim_time": float(sim_now),
        }

    @staticmethod
    def _wait_future(future, timeout: float) -> bool:
        """Ожидает завершения future без блокировки исполнителя узла."""
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done()

    def _call_service(self, client, request, timeout: float = 2.0):
        """Синхронно вызывает сервис в домене привода."""
        deadline = time.monotonic() + timeout
        while not client.service_is_ready() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not client.service_is_ready():
            return None
        future = client.call_async(request)
        if not self._wait_future(future, timeout):
            try:
                future.cancel()
            except Exception:
                pass
            return None
        try:
            return future.result()
        except Exception:
            return None

    def servo_pause(self, paused: bool) -> bool:
        """Ставит Servo на паузу или возобновляет его в домене привода."""
        request = SetBool.Request()
        request.data = bool(paused)
        response = self._call_service(self._servo_pause_client, request, timeout=1.5)
        return bool(response is not None and response.success)

    def servo_switch_type(self, command_type: int) -> bool:
        """Переключает ожидаемый тип команды Servo в домене привода."""
        with self._lock:
            if self._servo_type == int(command_type):
                return True
        request = ServoCommandType.Request()
        request.command_type = int(command_type)
        response = self._call_service(self._servo_type_client, request, timeout=1.5)
        if response is not None and response.success:
            with self._lock:
                self._servo_type = int(command_type)
            return True
        return False

    def servo_publish_joint_jog(self, msg: JointJog) -> None:
        """Публикует разрешённую команду JointJog в домен привода."""
        self._joint_jog_pub.publish(msg)

    def servo_publish_twist(self, msg: TwistStamped) -> None:
        """Публикует разрешённую команду Twist в домен привода."""
        self._twist_pub.publish(msg)

    def servo_publish_pose(self, msg: PoseStamped) -> None:
        """Публикует разрешённую команду Pose в домен привода."""
        self._pose_pub.publish(msg)

    def request_safety_stop(
        self,
        *,
        fault_code: str,
        reason: str,
        task_id: str,
        plan_id: str,
        hold_positions: Optional[list[float]] = None,
    ) -> dict:
        """Запрашивает независимый защитный останов у отдельного узла в домене привода."""
        request = RequestSafetyStop.Request()
        request.fault_code = str(fault_code)
        request.reason = str(reason)
        request.task_id = str(task_id)
        request.plan_id = str(plan_id)
        request.hold_positions = [float(v) for v in (hold_positions or [])]
        response = self._call_service(self._safety_client, request, timeout=2.5)
        if response is None:
            return {
                "success": False,
                "code": "SAFETY_UNAVAILABLE",
                "message": "Независимый узел защитного останова недоступен в домене привода",
                "command_sent": False,
                "stop_confirmed": False,
                "positions": [],
                "max_velocity": float("inf"),
            }
        return {
            "success": bool(response.success),
            "code": str(response.code),
            "message": str(response.message),
            "command_sent": bool(response.command_sent),
            "stop_confirmed": bool(response.stop_confirmed),
            "positions": list(response.positions),
            "max_velocity": float(response.max_velocity),
        }

    def list_controllers(self) -> tuple[list[tuple[str, str, str]], str, str]:
        """Возвращает список контроллеров привода (имя, состояние, тип)."""
        response = self._call_service(
            self._controllers_client, ListControllers.Request(), timeout=1.5
        )
        if response is None:
            return [], "CONTROLLER_UNAVAILABLE", (
                "Сервис /controller_manager/list_controllers в домене привода недоступен"
            )
        items = [
            (str(item.name), str(item.state), str(item.type))
            for item in response.controller
        ]
        return items, MotionCode.OK, "Список контроллеров привода получен"

    def controllers_healthy(self) -> tuple[bool, str]:
        """Проверяет активность контроллеров JSB и JTC в домене привода."""
        items, code, message = self.list_controllers()
        if code != MotionCode.OK:
            return False, message
        states = {name: state for name, state, _kind in items}
        arm = states.get("iiwa_arm_controller")
        jsb = states.get("joint_state_broadcaster")
        if arm == "active" and jsb == "active":
            return True, "Контроллеры iiwa_arm_controller и joint_state_broadcaster активны"
        return False, (
            "Контроллеры неисправны: iiwa_arm_controller="
            f"'{arm or 'нет'}', joint_state_broadcaster='{jsb or 'нет'}'"
        )

    def command_reference(self, now: Optional[float] = None, max_topic_age: float = 0.35) -> Optional[dict]:
        """Возвращает последнюю заданную команду q,v,a в симуляционном времени."""
        if now is None:
            now = self.sim_now()
        with self._lock:
            braking = self._braking_command
            action = self._active_action_command
            topic = self._topic_command
        if braking is not None:
            elapsed = max(0.0, now - float(braking["start_sim"]))
            state = _interp_command_points(braking["points"], elapsed)
            return {
                "kind": "braking",
                "active": True,
                "q": state["q"],
                "v": state["v"],
                "a": state["a"],
                "age": 0.0,
            }
        if action is not None:
            elapsed = max(0.0, now - float(action["start_sim"]))
            state = _interp_command_points(action["points"], elapsed)
            return {
                "kind": "action",
                "active": True,
                "q": state["q"],
                "v": state["v"],
                "a": state["a"],
                "age": 0.0,
            }
        if topic is not None:
            age = max(0.0, now - float(topic["received_sim"]))
            if age <= max_topic_age and topic["points"]:
                last = topic["points"][-1]
                return {
                    "kind": "topic",
                    "active": True,
                    "q": list(last["q"]),
                    "v": list(last["v"]),
                    "a": list(last["a"]),
                    "age": age,
                }
        return None

    def estimate_command_delay(
        self, q_meas: list[float], now: float, max_delay: float, step: float
    ) -> float:
        """Оценивает задержку команда-измерение подбором сдвига траектории."""
        with self._lock:
            braking = self._braking_command
            action = self._active_action_command
        reference = None
        if braking is not None:
            reference = braking
        elif action is not None:
            reference = action
        if reference is None or not reference.get("points"):
            return max(0.0, min(max_delay, 0.02))
        points = reference["points"]
        start_sim = float(reference["start_sim"])
        step = max(0.002, float(step))
        best_lag = 0.0
        best_error = float("inf")
        lag = 0.0
        while lag <= max_delay + 1e-9:
            elapsed = max(0.0, (now - start_sim) - lag)
            state = _interp_command_points(points, elapsed)
            error = max(abs(state["q"][i] - q_meas[i]) for i in range(7))
            if error < best_error:
                best_error = error
                best_lag = lag
            lag += step
        return float(best_lag)

    def publish_braking_trajectory(self, trajectory: RobotTrajectory) -> bool:
        """Публикует непрерывный тормозной профиль в JTC без отмены в hold."""
        joint_trajectory = trajectory.joint_trajectory
        points = _trajectory_points_from_joint_trajectory(joint_trajectory)
        if len(points) < 2:
            return False
        deadline = time.monotonic() + 0.5
        while self._command_pub.get_subscription_count() <= 0 and time.monotonic() < deadline:
            time.sleep(0.01)
        if self._command_pub.get_subscription_count() <= 0:
            return False
        message = JointTrajectory()
        message.joint_names = list(_JOINT_NAMES)
        for point in joint_trajectory.points:
            item = JointTrajectoryPoint()
            item.positions = [float(v) for v in point.positions]
            item.velocities = [float(v) for v in point.velocities]
            item.accelerations = [float(v) for v in point.accelerations]
            item.effort = [float(v) for v in point.effort]
            item.time_from_start = point.time_from_start
            message.points.append(item)
        with self._lock:
            self._braking_command = {
                "points": points,
                "start_sim": self.sim_now(),
                "duration": points[-1]["t"],
            }
            self._active_action_command = None
        self._command_pub.publish(message)
        return True

    def clear_command_reference(self) -> None:
        """Очищает ссылки на завершённые команды после остановки."""
        with self._lock:
            self._braking_command = None
            self._active_action_command = None
            self._topic_command = None

    def release_deferred_goal(self) -> None:
        """Отменяет старую цель FollowJointTrajectory после передачи торможению."""
        with self._lock:
            handle = self._deferred_goal_handle
            self._deferred_goal_handle = None
            self._active_goal_handle = None
        if handle is None:
            return
        try:
            cancel_future = handle.cancel_goal_async()
            self._wait_future(cancel_future, 0.5)
        except Exception:
            pass

    def execute_trajectory(
        self,
        trajectory: RobotTrajectory,
        cancel_event: threading.Event,
        before_send=None,
    ):
        """Исполняет траекторию в домене привода через FollowJointTrajectory."""
        jt = trajectory.joint_trajectory
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(jt.joint_names) or list(_JOINT_NAMES)
        for point in jt.points:
            item = JointTrajectoryPoint()
            item.positions = [float(v) for v in point.positions]
            item.velocities = [float(v) for v in point.velocities]
            item.accelerations = [float(v) for v in point.accelerations]
            item.effort = [float(v) for v in point.effort]
            item.time_from_start = point.time_from_start
            goal.trajectory.points.append(item)
        deadline = time.monotonic() + 5.0
        while not self._follow_client.server_is_ready() and time.monotonic() < deadline:
            if cancel_event.is_set():
                return False, MotionCode.STOPPED, "Исполнение отменено до отправки цели контроллеру"
            time.sleep(0.02)
        if not self._follow_client.server_is_ready():
            return False, MotionCode.DRIVER_UNAVAILABLE, (
                "Action-сервер контроллера в домене привода недоступен"
            )
        if cancel_event.is_set():
            return False, MotionCode.STOPPED, "Исполнение отменено до отправки цели контроллеру"
        if before_send is not None:
            admitted, admit_code, admit_message = before_send()
            if not admitted:
                return (
                    False,
                    str(admit_code or MotionCode.SCENE_STALE),
                    str(admit_message or "Окончательный допуск на отправку цели не получен"),
                )
        if cancel_event.is_set():
            return False, MotionCode.STOPPED, "Исполнение отменено до отправки цели контроллеру"
        send_future = self._follow_client.send_goal_async(goal)
        # Если отмена запрошена во время ожидания ответа сервера, дожидаемся
        # исхода уже отправленной цели, чтобы отменить её и не повторять отправку.
        deadline = time.monotonic() + 12.0
        late_wait_deadline = None
        while not send_future.done():
            if cancel_event.is_set() and late_wait_deadline is None:
                late_wait_deadline = time.monotonic() + 20.0
            limit = late_wait_deadline if late_wait_deadline is not None else deadline
            if time.monotonic() >= limit:
                break
            time.sleep(0.01)
        if not send_future.done():
            return False, MotionCode.EXECUTION_FAILED, "Таймаут отправки цели контроллеру"
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            if cancel_event.is_set():
                return False, MotionCode.STOPPED, "Позднее принятие отменённой цели отклонено сервером"
            return False, MotionCode.EXECUTION_FAILED, "Контроллер отклонил цель FollowJointTrajectory"
        if cancel_event.is_set():
            with self._lock:
                self._deferred_goal_handle = goal_handle
                self._active_goal_handle = None
            try:
                cancel_future = goal_handle.cancel_goal_async()
                self._wait_future(cancel_future, 1.0)
            except Exception:
                pass
            return (
                False,
                MotionCode.STOPPED,
                "Позднее принятие отменённой цели: цель отслеживается и отменяется контроллером",
            )
        points = _trajectory_points_from_joint_trajectory(goal.trajectory)
        with self._lock:
            self._active_goal_handle = goal_handle
            self._active_action_command = {
                "points": points,
                "start_sim": self.sim_now(),
                "duration": points[-1]["t"] if points else 0.0,
            }
        result_future = goal_handle.get_result_async()
        handed_over = False
        try:
            while not result_future.done():
                if cancel_event.is_set():
                    with self._lock:
                        self._deferred_goal_handle = goal_handle
                        self._active_goal_handle = None
                        handed_over = True
                    return (
                        False,
                        MotionCode.STOPPED,
                        "Исполнение траектории передано контролируемому останову",
                    )
                time.sleep(0.01)
            wrapped = result_future.result()
            if wrapped is None:
                return False, MotionCode.EXECUTION_FAILED, "Контроллер не вернул результат"
            if cancel_event.is_set():
                return False, MotionCode.STOPPED, "Исполнение траектории остановлено"
            if int(wrapped.status) == GoalStatus.STATUS_CANCELED:
                return False, MotionCode.STOPPED, "Исполнение траектории отменено"
            result = wrapped.result
            error_code = int(getattr(result, "error_code", 1))
            error_string = str(getattr(result, "error_string", "") or "")
            if error_code == 0 and int(wrapped.status) == GoalStatus.STATUS_SUCCEEDED:
                return True, MotionCode.OK, "Траектория выполнена контроллером"
            reason = error_string or f"код ошибки контроллера {error_code}"
            return False, MotionCode.EXECUTION_FAILED, (
                f"Контроллер не выполнил траекторию: {reason}"
            )
        finally:
            if not handed_over:
                with self._lock:
                    self._active_goal_handle = None
                    self._active_action_command = None


class MotionManager(Node):
    """Единый диспетчер движения и владелец права исполнения."""

    def __init__(
        self,
        drive_domain: int,
        drive_context: Context,
        public_context: Optional[Context] = None,
    ) -> None:
        super().__init__("motion_manager", context=public_context)
        self.drive_context = drive_context
        self.drive_domain = int(drive_domain)

        self.declare_parameter("drive_domain", int(drive_domain))
        self.declare_parameter("planning_group", "iiwa_arm")
        self.declare_parameter("pose_link", "tcp")
        self.declare_parameter("default_frame", "base_link")
        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("joint_limits_path", "")
        self.declare_parameter("tools_path", "")
        self.declare_parameter("srdf_path", "")
        self.declare_parameter("tool_active_xacro_path", "")
        self.declare_parameter("tool_name", "patron")
        self.declare_parameter("servo_timeout", 0.5)
        self.declare_parameter("servo_command_ttl", 0.5)
        self.declare_parameter("servo_max_ttl", 2.0)
        self.declare_parameter("stop_velocity_tolerance", 0.05)
        self.declare_parameter("stop_timeout", 2.0)
        self.declare_parameter("plan_start_tolerance", 0.02)
        self.declare_parameter("controlled_stop_profile_path", "")
        self.declare_parameter("stop_trace_dir", "")
        self.declare_parameter("kinematics_path", "")
        self.declare_parameter(
            "joint_trajectory_pipeline", "pilz_industrial_motion_planner"
        )
        self.declare_parameter("joint_trajectory_planner", "PTP")
        self.declare_parameter("joint_trajectory_velocity_scale", 0.3)
        self.declare_parameter("joint_trajectory_acceleration_scale", 0.3)
        self.declare_parameter("joint_trajectory_planning_time", 2.0)
        self.declare_parameter("joint_trajectory_smooth_ruckig", True)

        self._planning_group = str(self.get_parameter("planning_group").value)
        self._pose_link = str(self.get_parameter("pose_link").value)
        self._default_frame = str(self.get_parameter("default_frame").value)
        self._planning_frame = str(self.get_parameter("planning_frame").value)
        self._joint_limits_path = str(self.get_parameter("joint_limits_path").value)
        self._tools_path = str(self.get_parameter("tools_path").value)
        self._srdf_path = str(self.get_parameter("srdf_path").value)
        self._kinematics_path = str(self.get_parameter("kinematics_path").value)
        self._joint_trajectory_pipeline = str(
            self.get_parameter("joint_trajectory_pipeline").value or ""
        ).strip()
        self._joint_trajectory_planner = str(
            self.get_parameter("joint_trajectory_planner").value or ""
        ).strip()
        self._joint_trajectory_velocity_scale = float(
            self.get_parameter("joint_trajectory_velocity_scale").value
        )
        self._joint_trajectory_acceleration_scale = float(
            self.get_parameter("joint_trajectory_acceleration_scale").value
        )
        self._joint_trajectory_planning_time = float(
            self.get_parameter("joint_trajectory_planning_time").value
        )
        self._joint_trajectory_smooth_ruckig = bool(
            self.get_parameter("joint_trajectory_smooth_ruckig").value
        )
        self._tool_active_xacro_path = str(
            self.get_parameter("tool_active_xacro_path").value
        )
        self._servo_timeout = max(0.1, float(self.get_parameter("servo_timeout").value))
        self._servo_command_ttl = max(
            0.05, float(self.get_parameter("servo_command_ttl").value)
        )
        self._servo_max_ttl = max(
            self._servo_command_ttl, float(self.get_parameter("servo_max_ttl").value)
        )
        self._stop_velocity_tolerance = float(
            self.get_parameter("stop_velocity_tolerance").value
        )
        self._stop_timeout = float(self.get_parameter("stop_timeout").value)
        self._start_tolerance = float(self.get_parameter("plan_start_tolerance").value)

        self._lock = threading.RLock()
        self._stop_lock = threading.Lock()
        self._driver_lock = threading.Lock()
        self._stop_done = threading.Event()
        self._stop_done.set()
        self._stop_executor = StopController(
            self,
            velocity_tolerance=self._stop_velocity_tolerance,
            timeout=self._stop_timeout,
        )
        self._execution_cancel = threading.Event()
        self._recent_rejection = {"code": "", "message": ""}

        self._state = MotionState.IDLE
        self._locked = False
        self._task_id = ""
        self._plan_id = ""
        self._owner = ""
        self._source = ""
        self._mode = ""
        self._code = MotionCode.OK
        self._message = "Диспетчер движения готов"
        self._sim_available = False
        self._sim_revision = 0
        self._sim_epoch = 0
        self._sim_consistent = False
        self._sim_stale = True
        self._sim_code = ""
        self._sim_message = ""
        self._tasks: dict[str, MotionTask] = {}
        self._task_order: list[str] = []
        self._async_queue: deque[str] = deque()
        self._async_requests: dict[str, tuple[str, object]] = {}
        self._async_condition = threading.Condition(self._lock)
        self._async_worker_started = False
        self._benchmark_task_series: dict[str, str] = {}
        self._experiment_task_links: dict[str, dict] = {}
        self._experiment_links_loaded = False
        self._plans: dict[str, PlanRecord] = {}
        self._plan_order: list[str] = []
        self._trajectories: dict[str, TrajectoryRecord] = {}
        self._trajectory_order: list[str] = []
        self._trajectory_limits = trajectory_store.load_joint_limits(self._joint_limits_path)
        self._builtin_poses: dict[str, NamedPoseRecord] = self._load_builtin_named_poses()
        self._user_poses: dict[str, NamedPoseRecord] = {}
        self._active_servo_stream = ""
        self._servo_sequence = 0
        self._servo_deadline = 0.0
        self._servo_lockout_all = False
        self._stop_phase = ""
        self._stop_confirmed = False
        self._stop_branch = "stop"
        self._stop_request_id = ""
        self._stop_request_accepted = False
        self._stop_escalated = False
        self._motion_epoch = 0
        self._fault_active = False
        self._fault_code = ""
        self._fault_message = ""
        self._fault_source = ""
        self._fault_joint = ""
        self._fault_context: dict = {}
        self._safety_stop_requested = False
        self._safety_stop_confirmed = False
        self._safety_code = ""
        self._safety_message = ""
        self._trace_id = ""
        self._trace_lock = threading.RLock()
        self._trace_dir = Path(
            str(self.get_parameter("stop_trace_dir").value or "")
            or str(Path(tempfile.gettempdir()) / "iiwa_motion_traces")
        )
        self._trace_dir.mkdir(parents=True, exist_ok=True)
        self._traces: dict[str, MotionTraceInfo] = {}
        self._trace_order: list[str] = []
        self._active_trace: Optional[dict] = None
        self._trace_handle = None
        self._trace_sample_count = 0
        self._trace_command_count = 0
        self._trace_a_history: deque = deque(maxlen=24)
        self._profile_cache: dict = {}
        self._joint_limits = self._load_joint_limits()
        self._cb_group = ReentrantCallbackGroup()
        self._gateway: Optional[DriveGatewayNode] = None

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_state = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._status_pub = self.create_publisher(MotionStatus, "/motion/state", qos_latched)
        self._stop_pub = self.create_publisher(StopFeedback, "/motion/stop_feedback", qos_state)
        self._fault_pub = self.create_publisher(MotionFault, "/motion/fault", qos_state)
        ServoStatus = __import__(
            "moveit_msgs.msg", fromlist=["ServoStatus"]
        ).ServoStatus
        self._servo_status_pub = self.create_publisher(
            ServoStatus, "/servo_node/status", qos_state
        )
        self._status_timer = self.create_timer(
            0.2, self._publish_status, callback_group=self._cb_group
        )
        self._watchdog_timer = self.create_timer(
            0.05, self._servo_watchdog, callback_group=self._cb_group
        )
        self._feedback_watchdog_timer = self.create_timer(
            0.05, self._feedback_watchdog, callback_group=self._cb_group
        )
        self._trace_timer = self.create_timer(
            0.02, self._trace_tick, callback_group=self._cb_group
        )

        self._plan_client = self.create_client(
            PlanMotion, "/planning/plan", callback_group=self._cb_group
        )
        ComputeFK = __import__(
            "iiwa_msgs.srv", fromlist=["ComputeFK"]
        ).ComputeFK
        self._fk_client = self.create_client(
            ComputeFK, "/planning/forward_kinematics", callback_group=self._cb_group
        )
        self._scene_client = self.create_client(
            GetSceneSnapshot, "/planning/scene_snapshot", callback_group=self._cb_group
        )
        self._admission_client = self.create_client(
            SceneAdmission, "/scene/admission", callback_group=self._cb_group
        )
        self._braking_client = self.create_client(
            PlanBraking, "/planning/plan_braking", callback_group=self._cb_group
        )
        self._trajectory_validate_client = self.create_client(
            ValidateTrajectory, "/planning/trajectory_validate", callback_group=self._cb_group
        )
        self._smooth_client = self.create_client(
            SmoothTrajectory, "/planning/smooth_ruckig", callback_group=self._cb_group
        )
        self._retime_client = self.create_client(
            RetimeTrajectory, "/planning/retime_ruckig", callback_group=self._cb_group
        )
        self._parallel_client = self.create_client(
            PlanParallel, "/planning/plan_parallel", callback_group=self._cb_group
        )
        self._benchmark_client = self.create_client(
            RunPlannerBenchmark, "/planning/benchmark/run", callback_group=self._cb_group
        )
        self._benchmark_cancel_client = self.create_client(
            CancelPlannerBenchmark, "/planning/benchmark/cancel",
            callback_group=self._cb_group,
        )
        self._experiment_command_client = self.create_client(
            ExperimentCommand, "/planning/experiment/command",
            callback_group=self._cb_group,
        )
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        SimulationStatus = __import__(
            "iiwa_msgs.msg", fromlist=["SimulationStatus"]
        ).SimulationStatus
        self.create_subscription(
            SimulationStatus, "/simulation/state", self._on_simulation_status, qos_latched
        )
        self._servo_command_sub = self.create_subscription(
            ServoCommand, "/motion/servo_command", self._on_servo_command,
            qos_state, callback_group=self._cb_group,
        )
        self._servo_joint_sub = self.create_subscription(
            JointJog, "/servo_node/delta_joint_cmds",
            lambda msg: self._on_standard_servo("joints", msg),
            qos_state, callback_group=self._cb_group,
        )
        self._servo_twist_sub = self.create_subscription(
            TwistStamped, "/servo_node/delta_twist_cmds",
            lambda msg: self._on_standard_servo("twist", msg),
            qos_state, callback_group=self._cb_group,
        )
        self._servo_pose_sub = self.create_subscription(
            PoseStamped, "/servo_node/pose_target_cmds",
            lambda msg: self._on_standard_servo("pose", msg),
            qos_state, callback_group=self._cb_group,
        )
        self._joint_trajectory_topic_sub = self.create_subscription(
            JointTrajectory,
            "/motion/joint_trajectory",
            self._on_joint_trajectory_topic,
            qos_state,
            callback_group=self._cb_group,
        )

        self._setup_servers()

    # ------------------------------------------------------------------
    # Инициализация сервисов, действий и загрузка параметров
    # ------------------------------------------------------------------

    def _setup_servers(self) -> None:
        """Создаёт публичные сервисы и действия Motion Manager."""
        cb = self._cb_group
        self.create_service(
            GetMotionStatus, "/motion/status", self._handle_status, callback_group=cb
        )
        self.create_service(
            ControlMotion, "/motion/control", self._handle_control, callback_group=cb
        )
        self.create_service(
            SubmitMotion, "/motion/submit", self._handle_submit, callback_group=cb
        )
        self.create_service(
            ManagePlan, "/motion/plans", self._handle_manage_plans, callback_group=cb
        )
        self.create_service(
            ListMotionTasks, "/motion/tasks", self._handle_list_tasks, callback_group=cb
        )
        self.create_service(
            GetMotionTask, "/motion/task/get", self._handle_get_task, callback_group=cb
        )
        self.create_service(
            CancelMotionTask, "/motion/task/cancel", self._handle_cancel_task,
            callback_group=cb,
        )
        self.create_service(
            SubmitMotionTask, "/motion/submit_task", self._handle_submit_task,
            callback_group=cb,
        )
        self.create_service(
            SubmitParallelTask, "/motion/submit_parallel",
            self._handle_submit_parallel, callback_group=cb,
        )
        self.create_service(
            SubmitBenchmarkTask, "/motion/submit_benchmark",
            self._handle_submit_benchmark, callback_group=cb,
        )
        self.create_service(
            SubmitExperimentTask, "/motion/submit_experiment",
            self._handle_submit_experiment, callback_group=cb,
        )
        self.create_service(
            ExecuteTrajectoryTask, "/motion/trajectories/execute_task",
            self._handle_execute_trajectory_task, callback_group=cb,
        )
        self.create_service(
            GetMotionControllers, "/motion/controllers",
            self._handle_get_controllers, callback_group=cb,
        )
        self.create_service(
            GetMotionTrace, "/motion/trace", self._handle_motion_trace, callback_group=cb
        )
        self.create_service(
            ListTrajectories, "/motion/trajectories/list",
            self._handle_list_trajectories, callback_group=cb,
        )
        self.create_service(
            GetTrajectory, "/motion/trajectories/get",
            self._handle_get_trajectory, callback_group=cb,
        )
        self.create_service(
            ImportTrajectory, "/motion/trajectories/import",
            self._handle_import_trajectory, callback_group=cb,
        )
        self.create_service(
            ExportTrajectory, "/motion/trajectories/export",
            self._handle_export_trajectory, callback_group=cb,
        )
        self.create_service(
            DeleteTrajectory, "/motion/trajectories/delete",
            self._handle_delete_trajectory, callback_group=cb,
        )
        self.create_service(
            TransformTrajectory, "/motion/trajectories/transform",
            self._handle_transform_trajectory, callback_group=cb,
        )
        self.create_service(
            AuthorizeTrajectory, "/motion/trajectories/authorize",
            self._handle_authorize_trajectory, callback_group=cb,
        )
        self.create_service(
            ExecuteTrajectory, "/motion/trajectories/execute",
            self._handle_execute_trajectory, callback_group=cb,
        )
        self.create_service(
            ManageNamedPose, "/motion/named_poses",
            self._handle_manage_named_pose, callback_group=cb,
        )
        self.create_service(
            StartServo, "/motion/servo/start", self._handle_start_servo, callback_group=cb
        )
        self.create_service(
            MoveToNamedPose, "/cobot/move_to_named", self._handle_named, callback_group=cb
        )
        self.create_service(
            Trigger, "/cobot/stop", self._handle_trigger_stop, callback_group=cb
        )
        self.create_service(
            SetBool, "/servo_node/pause_servo", self._handle_public_servo_pause,
            callback_group=cb,
        )
        self.create_service(
            ServoCommandType, "/servo_node/switch_command_type",
            self._handle_public_switch_type, callback_group=cb,
        )

        ActionServer(
            self, MoveToPose, "/cobot/move_to_pose", self._execute_pose_action,
            callback_group=cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self._on_action_cancel,
        )
        ActionServer(
            self, MoveToJoints, "/cobot/move_to_joints", self._execute_joints_action,
            callback_group=cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self._on_action_cancel,
        )
        ActionServer(
            self, ExecuteMotion, "/motion/execute", self._execute_motion_action,
            callback_group=cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self._on_action_cancel,
        )
        ActionServer(
            self,
            FollowJointTrajectory,
            "/motion/follow_joint_trajectory",
            self._execute_follow_joint_trajectory_action,
            callback_group=cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=self._on_follow_joint_trajectory_cancel,
        )

    def _load_joint_limits(self) -> dict[str, tuple[float, float]]:
        """Загружает границы положений суставов из joint_limits.yaml."""
        limits = {name: (-math.pi, math.pi) for name in _JOINT_NAMES}
        path = Path(self._joint_limits_path) if self._joint_limits_path else None
        if path and path.is_file():
            try:
                data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
                entries = data.get("joint_limits", {})
                for name in _JOINT_NAMES:
                    item = entries.get(name)
                    if (
                        isinstance(item, dict)
                        and "min_position" in item
                        and "max_position" in item
                    ):
                        limits[name] = (
                            float(item["min_position"]),
                            float(item["max_position"]),
                        )
            except Exception:
                pass
        return limits

    def _load_builtin_named_poses(self) -> dict[str, NamedPoseRecord]:
        """Загружает штатные именованные позиции из SRDF без их изменения."""
        result: dict[str, NamedPoseRecord] = {}
        candidates: list[Path] = []
        if self._srdf_path:
            candidates.append(Path(self._srdf_path))
        try:
            candidates.append(
                Path(get_package_share_directory("iiwa_config"))
                / "config"
                / "moveit"
                / "iiwa7.srdf"
            )
        except Exception:
            pass
        srdf_file = next((path for path in candidates if path.is_file()), None)
        if srdf_file is None:
            return result
        try:
            root = ET.parse(srdf_file).getroot()
        except Exception as exc:
            self.get_logger().error(f"Не удалось прочитать SRDF для штатных позиций: {exc}")
            return result
        for group_state in root.findall("group_state"):
            name = str(group_state.get("name", "")).strip()
            if not name:
                continue
            joint_values = {
                str(joint.get("name")): float(joint.get("value", 0.0))
                for joint in group_state.findall("joint")
                if joint.get("name")
            }
            if not all(joint_name in joint_values for joint_name in _JOINT_NAMES):
                continue
            record = NamedPoseRecord()
            record.name = name
            record.builtin = True
            record.group = str(group_state.get("group") or self._planning_group)
            record.positions = [float(joint_values[joint_name]) for joint_name in _JOINT_NAMES]
            record.joint_order = list(_JOINT_NAMES)
            record.description = "Штатная позиция из SRDF"
            record.created_at = self._now_msg()
            record.modified_at = record.created_at
            result[name] = record
        return result

    def attach_gateway(self, gateway: DriveGatewayNode) -> None:
        """Подключает внутренний шлюз домена привода."""
        self._gateway = gateway

    # ------------------------------------------------------------------
    # Репликация между публичным графом и доменом привода
    # ------------------------------------------------------------------

    def _publish_servo_status(self, msg) -> None:
        """Публикует статус servo_node из домена привода в публичный граф."""
        try:
            self._servo_status_pub.publish(msg)
        except Exception:
            pass

    def _on_simulation_status(self, msg) -> None:
        """Запоминает ревизию, эпоху и согласованность сцены."""
        stop_after_reset = False
        with self._lock:
            previous_available = self._sim_available
            previous_revision = self._sim_revision
            previous_epoch = self._sim_epoch
            self._sim_available = True
            self._sim_revision = int(msg.revision)
            self._sim_epoch = int(msg.epoch)
            self._sim_consistent = bool(msg.consistent)
            self._sim_stale = bool(msg.stale)
            self._sim_code = str(msg.code or "")
            self._sim_message = str(msg.message or "")
            scene_changed = previous_available and (
                self._sim_revision != previous_revision
                or self._sim_epoch != previous_epoch
            )
            epoch_reset = previous_available and previous_epoch > 0 and (
                int(msg.epoch) != previous_epoch
            )
            if epoch_reset:
                self._execution_cancel.set()
                self._servo_lockout_all = True
                self._active_servo_stream = ""
                self._servo_deadline = 0.0
                if self._state in (
                    MotionState.PLANNING,
                    MotionState.EXECUTING,
                    MotionState.SERVO,
                    MotionState.STOPPING,
                ):
                    stop_after_reset = True
            if scene_changed:
                self._revoke_all_trajectory_authorizations_locked(
                    "Сцена изменилась: прежние разрешения на исполнение траекторий отменены"
                )
        if stop_after_reset:
            # Внешний сброс не возобновляет прежнее исполнение; штатная защитная
            # реакция переводит активное движение в останов/FAULT без автосброса.
            threading.Thread(
                target=self._request_stop,
                args=(
                    "stop",
                    "Сброс мира во время активного движения: контролируемый останов",
                    MotionCode.CANCELED,
                ),
                daemon=True,
            ).start()

    def _on_parameters_changed(self, parameters) -> SetParametersResult:
        """Отменяет разрешения траекторий при смене параметров отпечатка робота."""
        robot_parameters = {
            "tool_name",
            "tools_path",
            "srdf_path",
            "tool_active_xacro_path",
            "kinematics_path",
            "joint_limits_path",
            "planning_group",
            "pose_link",
            "default_frame",
            "planning_frame",
        }
        changed = {str(parameter.name) for parameter in parameters}
        if changed & robot_parameters:
            with self._lock:
                for parameter in parameters:
                    if str(parameter.name) == "joint_limits_path":
                        self._trajectory_limits = trajectory_store.load_joint_limits(
                            str(parameter.value or "")
                        )
                self._revoke_all_trajectory_authorizations_locked(
                    "Параметры робота или инструмента изменились: "
                    "прежние разрешения на исполнение траекторий отменены"
                )
        return SetParametersResult(successful=True, reason="")

    # ------------------------------------------------------------------
    # Вспомогательные функции состояния
    # ------------------------------------------------------------------

    def _new_task_id(self) -> str:
        """Создаёт уникальный идентификатор задачи."""
        return f"task-{uuid.uuid4().hex[:12]}"

    def _new_plan_id(self) -> str:
        """Создаёт уникальный идентификатор плана."""
        return f"plan-{uuid.uuid4().hex[:12]}"

    def _now_msg(self):
        """Возвращает метку времени узла."""
        return _now_msg(self)

    def _sim_now(self) -> float:
        """Возвращает текущее время узла в секундах (симуляционное при use_sim_time)."""
        try:
            value = float(self.get_clock().now().nanoseconds) * 1e-9
            if value > 0.0:
                return value
        except Exception:
            pass
        return time.monotonic()

    def _build_status_locked(self) -> MotionStatus:
        """Собирает MotionStatus из состояния под удержанной блокировкой."""
        msg = MotionStatus()
        msg.header.stamp = self._now_msg()
        msg.header.frame_id = self._planning_frame
        msg.state = self._state
        msg.task_id = self._task_id
        msg.plan_id = self._plan_id
        msg.owner = self._owner
        msg.source = self._source
        msg.mode = self._mode
        msg.code = self._code
        msg.message = self._message
        msg.locked = bool(self._locked)
        msg.servo_active = self._state == MotionState.SERVO
        msg.servo_stream_id = self._active_servo_stream
        msg.servo_sequence = int(self._servo_sequence)
        tool_info = self._compute_tool_fingerprint()
        msg.tool_fingerprint = tool_info["fingerprint"]
        msg.tool_name = tool_info["tool_name"]
        msg.revision = int(self._sim_revision)
        msg.epoch = int(self._sim_epoch)
        msg.drive_command_count = (
            int(self._gateway.drive_command_count()) if self._gateway is not None else 0
        )
        msg.task_count = len(self._tasks)
        msg.plan_count = len(self._plans)
        msg.stop_phase = self._stop_phase
        msg.stop_confirmed = bool(self._stop_confirmed)
        msg.stop_branch = self._stop_branch
        msg.stop_request_id = self._stop_request_id
        msg.stop_request_accepted = bool(self._stop_request_accepted)
        msg.fault_code = self._fault_code
        msg.fault_message = self._fault_message
        msg.fault_active = bool(self._fault_active)
        msg.safety_stop_requested = bool(self._safety_stop_requested)
        msg.safety_stop_confirmed = bool(self._safety_stop_confirmed)
        msg.motion_epoch = int(self._motion_epoch)
        msg.trace_id = self._trace_id
        return msg

    def _publish_status(self) -> None:
        """Публикует текущее состояние в /motion/state."""
        with self._lock:
            msg = self._build_status_locked()
        try:
            self._status_pub.publish(msg)
        except Exception:
            pass

    def _update_task_locked(
        self,
        task_id: str,
        *,
        state: Optional[str] = None,
        plan_id: Optional[str] = None,
        code: Optional[str] = None,
        message: Optional[str] = None,
    ) -> None:
        """Обновляет запись таблицы задач под удержанной блокировкой."""
        task = self._tasks.get(task_id)
        if task is None:
            return
        if state is not None:
            task.state = str(state)
        if plan_id is not None:
            task.plan_id = str(plan_id)
        if code is not None:
            task.code = str(code)
        if message is not None:
            task.message = str(message)
        task.updated_at = self._now_msg()

    def _record_task_result_locked(
        self,
        task_id: str,
        *,
        state: Optional[str] = None,
        code: Optional[str] = None,
        message: Optional[str] = None,
        plan_id: Optional[str] = None,
        trajectory_id: Optional[str] = None,
        result: Optional[dict] = None,
    ) -> None:
        """Обновляет задачу и сохраняет её результат в JSON под удержанной блокировкой."""
        task = self._tasks.get(task_id)
        if task is None:
            return
        if state is not None:
            task.state = str(state)
        if code is not None:
            task.code = str(code)
        if message is not None:
            task.message = str(message)
        if plan_id is not None:
            task.plan_id = str(plan_id)
        if trajectory_id is not None and str(trajectory_id):
            task.trajectory_id = str(trajectory_id)
        if result is not None:
            task.result_json = json.dumps(
                _json_safe(result), ensure_ascii=False, sort_keys=True
            )
        task.updated_at = self._now_msg()

    def _create_task_locked(
        self, *, mode: str, source: str, target_type: str, state: str
    ) -> str:
        """Создаёт задачу в таблице задач под удержанной блокировкой."""
        task_id = self._new_task_id()
        task = MotionTask()
        task.task_id = task_id
        task.source = str(source or "ros")
        task.mode = str(mode or "")
        task.target_type = str(target_type or "")
        task.state = str(state)
        task.code = MotionCode.OK
        task.message = ""
        task.created_at = self._now_msg()
        task.updated_at = task.created_at
        self._tasks[task_id] = task
        self._task_order.append(task_id)
        if len(self._task_order) > 200:
            old = self._task_order.pop(0)
            self._tasks.pop(old, None)
        return task_id

    # ------------------------------------------------------------------
    # Состояние робота, сцены и инструмента
    # ------------------------------------------------------------------

    def current_joint_state(self):
        """Возвращает последнее состояние суставов из домена привода."""
        if self._gateway is not None:
            data = self._gateway.latest_joints()
            if data is not None:
                return data
        return None

    def current_joints(self) -> Optional[list[float]]:
        """Возвращает положения семи суставов в каноническом порядке."""
        data = self.current_joint_state()
        if data is None:
            return None
        names = list(data.get("name") or [])
        positions = list(data.get("position") or [])
        if len(names) >= 7 and len(positions) >= 7:
            mapping = {str(name): float(value) for name, value in zip(names, positions)}
            if all(name in mapping for name in _JOINT_NAMES):
                return [mapping[name] for name in _JOINT_NAMES]
        if len(positions) >= 7:
            return [float(v) for v in positions[:7]]
        return None

    def _call_service_sync(self, client, request, timeout: float, service_name: str):
        """Синхронно вызывает ROS-сервис с ожиданием готовности."""
        deadline = time.monotonic() + min(timeout, 10.0)
        while not client.service_is_ready() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not client.service_is_ready():
            return None, f"Сервис {service_name} недоступен"
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None, f"Сервис {service_name} не ответил за {timeout:.3f} с"
        try:
            return future.result(), None
        except Exception as exc:
            return None, f"Ошибка вызова {service_name}: {exc}"

    def _call_scene_admission_sync(
        self,
        operation: str,
        *,
        request_id: str = "",
        expected_revision: int = 0,
        expected_epoch: int = 0,
        message: str = "",
        lease_timeout: float = 0.0,
        timeout: float = 2.0,
    ):
        """Синхронно обращается к внутреннему шлюзу согласованности сцены."""
        request = SceneAdmission.Request()
        request.operation = str(operation)
        request.request_id = str(request_id or "")
        request.expected_revision = int(expected_revision or 0)
        request.expected_epoch = int(expected_epoch or 0)
        request.message = str(message or "")
        request.controllers_ready = False
        request.lease_timeout = float(lease_timeout or 0.0)
        return self._call_service_sync(
            self._admission_client, request, timeout, "/scene/admission"
        )

    def _map_scene_refusal(self, response, action: str) -> tuple[bool, str, str]:
        """Переводит отказ шлюза сцены в код Motion Manager и русскую причину."""
        if response is None:
            return (
                False,
                MotionCode.SCENE_STATE_UNAVAILABLE,
                f"{action} отклонено: шлюз согласованности сцены недоступен.",
            )
        if bool(response.success):
            return True, MotionCode.OK, ""
        raw = str(response.code or "")
        mapping = {
            "STALE_SCENE_EPOCH": MotionCode.STALE_PLAN_EPOCH,
            "STALE_SCENE_REVISION": MotionCode.STALE_PLAN_SCENE,
            "SCENE_STALE": MotionCode.SCENE_STALE,
            "SCENE_INCONSISTENT": MotionCode.SCENE_STALE,
            "SCENE_SYNCING": MotionCode.SCENE_STALE,
            "RESET_IN_PROGRESS": MotionCode.SCENE_STALE,
            "RESET_MOTION_ACTIVE": MotionCode.MOTION_BUSY,
            "RESET_NOT_READY": MotionCode.SCENE_STATE_UNAVAILABLE,
        }
        code = mapping.get(raw, raw or MotionCode.SCENE_STATE_UNAVAILABLE)
        detail = str(response.message or raw or "сцена не согласована")
        return False, code, f"{action} отклонено: {detail}"

    def _admit_motion(
        self,
        request_id: str,
        *,
        revision: int = 0,
        epoch: int = 0,
        message: str = "",
        lease_timeout: float = 2.0,
    ) -> tuple[bool, str, str, str]:
        """Получает краткий допуск на передачу цели/команды до границы привода."""
        response, error = self._call_scene_admission_sync(
            "motion_admit",
            request_id=request_id,
            expected_revision=revision,
            expected_epoch=epoch,
            message=message,
            lease_timeout=lease_timeout,
            timeout=2.0,
        )
        if error or response is None:
            return (
                False,
                MotionCode.SCENE_STATE_UNAVAILABLE,
                "Допуск движения отклонён: шлюз согласованности сцены недоступен: "
                + (error or "нет ответа"),
                "",
            )
        ok, code, detail = self._map_scene_refusal(response, "Допуск движения")
        if not ok:
            return False, code, detail, ""
        token = str(response.token or request_id)
        return True, MotionCode.OK, "", token

    def _release_motion_admission(self, token: str) -> None:
        """Освобождает краткий допуск после передачи команды приводу."""
        if not token:
            return
        try:
            self._call_scene_admission_sync(
                "motion_release", request_id=str(token), timeout=0.8
            )
        except Exception:
            pass

    def _admit_plan_execution(
        self, plan: PlanRecord, task_id: str
    ) -> tuple[bool, str, str, str]:
        """Проверяет версию снимка и шлюз сцены непосредственно перед исполнением."""
        request_id = f"{task_id}:{plan.plan_id}"
        return self._admit_motion(
            request_id,
            revision=int(plan.revision),
            epoch=int(plan.epoch),
            message=f"Исполнение плана {plan.plan_id}",
            lease_timeout=2.0,
        )

    def _check_scene_feedback_for_motion(self) -> tuple[bool, str, str]:
        """Проверяет последнее зеркало сцены перед началом/продолжением движения."""
        with self._lock:
            available = bool(self._sim_available)
            stale = bool(self._sim_stale)
            consistent = bool(self._sim_consistent)
            code = str(self._sim_code or "")
            message = str(self._sim_message or "")
        if available and (stale or not consistent or code == "WORLD_RESET"):
            return (
                False,
                MotionCode.SCENE_STALE,
                "Движение отклонено: сцена устарела или не согласована "
                f"({code or 'SCENE_STALE'}: {message or 'требуется сверка'}).",
            )
        return True, MotionCode.OK, ""

    def _get_scene_snapshot_result(self, timeout: float = 5.0):
        """Запрашивает согласованный снимок сцены и сохраняет код ошибки сервиса."""
        request = GetSceneSnapshot.Request()
        response, error = self._call_service_sync(
            self._scene_client, request, timeout, "/planning/scene_snapshot"
        )
        if error or response is None:
            return (
                None,
                MotionCode.SCENE_STATE_UNAVAILABLE,
                error or "нет ответа от сервиса снимка сцены",
            )
        if not response.success:
            code = str(response.code or MotionCode.SCENE_STATE_UNAVAILABLE)
            if code not in (MotionCode.SCENE_STALE, MotionCode.SCENE_STATE_UNAVAILABLE):
                code = MotionCode.SCENE_STATE_UNAVAILABLE
            message = str(response.message or "снимок сцены недоступен")
            return None, code, message
        return response, MotionCode.OK, ""

    def _compute_tool_fingerprint(self) -> dict:
        """Вычисляет отпечаток активного инструмента и его конфигурации."""
        tool_name = str(self.get_parameter("tool_name").value or "").strip()
        tools_path = str(self.get_parameter("tools_path").value or "").strip()
        srdf_path = str(self.get_parameter("srdf_path").value or "").strip()
        xacro_path = str(self.get_parameter("tool_active_xacro_path").value or "").strip()
        payload = {"tool": tool_name}
        if tools_path and Path(tools_path).is_file():
            try:
                data = yaml.safe_load(Path(tools_path).read_text(encoding="utf-8")) or {}
                tools = data.get("tools", {}) if isinstance(data, dict) else {}
                payload["tool_entry"] = tools.get(tool_name)
                payload["tools_sha256"] = hashlib.sha256(
                    Path(tools_path).read_bytes()
                ).hexdigest()
            except Exception as exc:
                payload["tools_error"] = str(exc)
        else:
            payload["tools_path"] = tools_path
        for key, path_value in (("srdf", srdf_path), ("tool_xacro", xacro_path)):
            if path_value and Path(path_value).is_file():
                try:
                    payload[f"{key}_sha256"] = hashlib.sha256(
                        Path(path_value).read_bytes()
                    ).hexdigest()
                except Exception as exc:
                    payload[f"{key}_error"] = str(exc)
            else:
                payload[key] = path_value
        raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, default=str)
        return {
            "fingerprint": hashlib.sha256(raw.encode("utf-8")).hexdigest()[:32],
            "tool_name": tool_name,
        }

    def _compute_robot_fingerprint(self) -> dict:
        """Вычисляет отпечаток робота: инструмент, кинематику и конфигурацию."""
        tool = self._compute_tool_fingerprint()
        payload = {
            "tool": tool,
            "planning_group": str(self.get_parameter("planning_group").value or ""),
            "pose_link": str(self.get_parameter("pose_link").value or ""),
            "default_frame": str(self.get_parameter("default_frame").value or ""),
            "planning_frame": str(self.get_parameter("planning_frame").value or ""),
            "kinematics_path": str(self.get_parameter("kinematics_path").value or ""),
            "joint_limits_path": str(self.get_parameter("joint_limits_path").value or ""),
            "srdf_path": str(self.get_parameter("srdf_path").value or ""),
            "tools_path": str(self.get_parameter("tools_path").value or ""),
            "tool_active_xacro_path": str(
                self.get_parameter("tool_active_xacro_path").value or ""
            ),
        }
        for key in (
            "kinematics_path",
            "joint_limits_path",
            "srdf_path",
            "tools_path",
            "tool_active_xacro_path",
        ):
            path_text = str(self.get_parameter(key).value or "").strip()
            if path_text and Path(path_text).is_file():
                try:
                    payload[f"{key}_sha256"] = hashlib.sha256(
                        Path(path_text).read_bytes()
                    ).hexdigest()
                except Exception as exc:
                    payload[f"{key}_error"] = str(exc)
        raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, default=str)
        return {
            "fingerprint": hashlib.sha256(raw.encode("utf-8")).hexdigest(),
            "tool_name": tool["tool_name"],
            "tool_fingerprint": tool["fingerprint"],
        }

    def _validate_trajectory(
        self, trajectory: RobotTrajectory
    ) -> tuple[bool, str, str, list[list[float]]]:
        """Проверяет имена суставов, конечность, время и лимиты траектории."""
        jt = trajectory.joint_trajectory
        if not jt.points:
            return False, MotionCode.INVALID_PLAN, "Траектория плана не содержит точек", []
        names = list(jt.joint_names)
        if len(names) != 7 or set(names) != set(_JOINT_NAMES):
            if not names:
                names = list(_JOINT_NAMES)
            else:
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Траектория содержит неполный список суставов: {names}",
                    [],
                )
        index = {name: idx for idx, name in enumerate(names)}
        rows: list[list[float]] = []
        times: list[float] = []
        previous_time = None
        has_velocities = False
        has_accelerations = False
        for point_index, point in enumerate(jt.points):
            positions = list(point.positions)
            if len(positions) != 7:
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Точка {point_index} траектории содержит {len(positions)} положений вместо 7",
                    [],
                )
            if not all(math.isfinite(float(v)) for v in positions):
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Точка {point_index} траектории содержит нечисловое положение",
                    [],
                )
            ordered = [float(positions[index[name]]) for name in _JOINT_NAMES]
            for name, value in zip(_JOINT_NAMES, ordered):
                low, high = self._joint_limits[name]
                if value < low - 1e-6 or value > high + 1e-6:
                    return (
                        False,
                        MotionCode.INVALID_PLAN,
                        (
                            f"Точка {point_index} траектории нарушает лимит {name}: "
                            f"{value:.5f} рад вне [{low:.5f}; {high:.5f}]"
                        ),
                        [],
                    )
            for field_name in ("velocities", "accelerations", "effort"):
                values = list(getattr(point, field_name, []))
                if values and not all(math.isfinite(float(v)) for v in values):
                    return (
                        False,
                        MotionCode.INVALID_PLAN,
                        f"Точка {point_index} траектории содержит нечисловое поле {field_name}",
                        [],
                    )
            if len(list(point.velocities)) > 0:
                has_velocities = True
            if len(list(point.accelerations)) > 0:
                has_accelerations = True
            point_time = (
                float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9
            )
            if not math.isfinite(point_time) or point_time < 0.0:
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Время точки {point_index} траектории должно быть неотрицательным конечным числом",
                    [],
                )
            if previous_time is not None and point_time <= previous_time + 1e-9:
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    (
                        f"Время точки {point_index} траектории должно строго возрастать: "
                        f"{point_time:.6f} с <= {previous_time:.6f} с"
                    ),
                    [],
                )
            previous_time = point_time
            times.append(point_time)
            rows.append(ordered)
        if not has_velocities and not has_accelerations:
            limits = self._trajectory_limits
            for point_index in range(1, len(rows)):
                dt = times[point_index] - times[point_index - 1]
                if dt <= 1e-6:
                    return (
                        False,
                        MotionCode.INVALID_PLAN,
                        f"Интервал времени перед точкой {point_index} траектории слишком мал",
                        [],
                    )
                for joint_index, name in enumerate(_JOINT_NAMES):
                    delta = abs(rows[point_index][joint_index] - rows[point_index - 1][joint_index])
                    if delta <= 1e-9:
                        continue
                    average_velocity = delta / dt
                    velocity_limit = 0.8 * float(limits["max_velocity"][joint_index])
                    if average_velocity > velocity_limit:
                        return (
                            False,
                            MotionCode.INVALID_PLAN,
                            (
                                f"Траектория без скоростей превышает лимит {name}: средняя скорость "
                                f"{average_velocity:.3f} рад/с > {velocity_limit:.3f} рад/с; "
                                "увеличьте время между точками или задайте velocities/accelerations"
                            ),
                            [],
                        )
                    acceleration_limit = 0.8 * float(limits["max_acceleration"][joint_index])
                    estimated_acceleration = 6.0 * delta / (dt * dt)
                    if estimated_acceleration > acceleration_limit:
                        return (
                            False,
                            MotionCode.INVALID_PLAN,
                            (
                                f"Траектория без ускорений превышает лимит {name}: оценка ускорения "
                                f"{estimated_acceleration:.3f} рад/с^2 > {acceleration_limit:.3f} рад/с^2; "
                                "увеличьте время между точками или задайте velocities/accelerations"
                            ),
                            [],
                        )
        return True, MotionCode.OK, "Траектория проверена", rows

    # ------------------------------------------------------------------
    # Профиль торможения, трассы и независимый контроль
    # ------------------------------------------------------------------

    def _load_stop_profile(self) -> dict:
        """Загружает актуальный профиль торможения из настроенного пути."""
        path = str(self.get_parameter("controlled_stop_profile_path").value or "").strip()
        if not path:
            path = str(
                Path(get_package_share_directory("iiwa_config"))
                / "config"
                / "moveit"
                / "controlled_stop.yaml"
            )
        try:
            stat = Path(path).stat()
            key = (path, self._joint_limits_path, int(stat.st_mtime_ns), int(stat.st_size))
        except OSError:
            key = None
        if key is not None and key == self._profile_cache.get("key"):
            return self._profile_cache["profile"]
        profile = load_controlled_stop_profile(path, self._joint_limits_path)
        if key is not None:
            self._profile_cache = {"key": key, "profile": profile}
        return profile

    def _current_stop_timeout(self, profile: dict) -> float:
        """Возвращает действующий срок останова с учётом параметра узла."""
        try:
            parameter_timeout = float(self.get_parameter("stop_timeout").value)
        except Exception:
            parameter_timeout = self._stop_timeout
        return float(min(parameter_timeout, profile["timeout_stop"]))

    def _current_stop_branch(self) -> str:
        """Возвращает актуальную ветку останова с учётом защёлки."""
        with self._lock:
            return str(self._stop_branch)

    def _escalate_stop_latch_locked(self, reason: str = "") -> None:
        """Усиливает активный STOPPING до ветки stop_and_lock под блокировкой."""
        if self._state == MotionState.STOPPING:
            self._stop_branch = "stop_and_lock"
            self._locked = True
            self._stop_escalated = True
            if reason:
                self._message = reason

    def _trace_sim_time(self) -> float:
        """Возвращает текущее симуляционное время узла в секундах."""
        try:
            return float(self.get_clock().now().nanoseconds) * 1e-9
        except Exception:
            return 0.0

    def _trace_profile_payload(self) -> dict:
        """Формирует описание эффективного профиля для заголовка трассы."""
        try:
            profile = self._load_stop_profile()
        except Exception as exc:
            return {"error": str(exc)}
        return {
            "path": profile.get("path", ""),
            "units": profile["raw"].get("units", {}),
            "joint_limits": profile["joint_limits"],
            "max_velocity": list(profile["max_velocity"]),
            "max_acceleration": list(profile["max_acceleration"]),
            "max_jerk": list(profile["max_jerk"]),
            "path_margin": profile["path_margin"],
            "sample_period": profile["sample_period"],
            "stale_timeout": profile["stale_timeout"],
            "rest_velocity_threshold": profile["rest_velocity_threshold"],
            "rest_position_drift_threshold": profile["rest_position_drift_threshold"],
            "rest_window": profile["rest_window"],
            "derivative_method": profile["acceleration_method"],
            "acceleration_window": profile["acceleration_window"],
            "jerk_method": profile["jerk_method"],
            "jerk_window": profile["jerk_window"],
            "command_position_mismatch": profile["command_position_mismatch"],
            "command_velocity_mismatch": profile["command_velocity_mismatch"],
            "command_acceleration_mismatch": profile["command_acceleration_mismatch"],
            "max_tracking_position_error": profile["max_tracking_position_error"],
            "max_tracking_velocity_error": profile["max_tracking_velocity_error"],
            "stop_timeout": profile["timeout_stop"],
            "braking_timeout": profile["timeout_braking"],
            "position_tolerance": profile["position_tolerance"],
            "velocity_tolerance": profile["velocity_tolerance"],
            "acceleration_tolerance": profile["acceleration_tolerance"],
            "jerk_tolerance": profile["jerk_tolerance"],
        }

    def _trace_write_locked(self, payload: dict) -> None:
        """Записывает одну строку JSON Lines активной трассы."""
        handle = self._trace_handle
        if handle is None:
            return
        try:
            handle.write(json.dumps(payload, ensure_ascii=False) + "\n")
            handle.flush()
        except Exception:
            pass

    def _trace_start(self, kind: str, *, source: str = "") -> Optional[str]:
        """Начинает новую трассу движения и записывает её метаданные."""
        with self._trace_lock:
            if self._active_trace is not None:
                return str(self._active_trace["trace_id"])
            trace_id = f"trace-{uuid.uuid4().hex[:12]}"
            file_path = self._trace_dir / f"{trace_id}.jsonl"
            try:
                self._trace_dir.mkdir(parents=True, exist_ok=True)
                handle = open(file_path, "w", encoding="utf-8")
            except Exception:
                return None
            with self._lock:
                task_id = self._task_id
                plan_id = self._plan_id
                branch = self._stop_branch
                trace_source = source or self._source or "internal"
                state = self._state
                self._trace_id = trace_id
            started = self._trace_sim_time()
            info = MotionTraceInfo()
            info.trace_id = trace_id
            info.kind = kind
            info.task_id = task_id
            info.plan_id = plan_id
            info.branch = branch
            info.source = trace_source
            info.file_path = str(file_path)
            info.format = "iiwa-motion-trace-v1"
            info.sample_count = 0
            info.command_count = 0
            info.started_sim_time = float(started)
            info.completed_sim_time = 0.0
            info.duration = 0.0
            info.complete = False
            info.state = state
            info.code = ""
            info.message = ""
            info.fault_code = ""
            self._active_trace = {
                "trace_id": trace_id,
                "kind": kind,
                "file_path": str(file_path),
                "started_sim_time": float(started),
                "started_wall": time.monotonic(),
                "task_id": task_id,
                "plan_id": plan_id,
                "source": trace_source,
            }
            self._trace_handle = handle
            self._trace_sample_count = 0
            self._trace_command_count = 0
            self._trace_a_history.clear()
            meta = {
                "record": "meta",
                "format": "iiwa-motion-trace-v1",
                "trace_id": trace_id,
                "kind": kind,
                "task_id": task_id,
                "plan_id": plan_id,
                "source": trace_source,
                "joint_names": list(_JOINT_NAMES),
                "units": {
                    "position": "rad",
                    "velocity": "rad/s",
                    "acceleration": "rad/s^2",
                    "jerk": "rad/s^3",
                    "sim_time": "s",
                },
                "profile": self._trace_profile_payload(),
                "started_sim_time": float(started),
                "state": state,
            }
            self._trace_write_locked(meta)
            return trace_id

    def _trace_event(self, event: str, **payload) -> None:
        """Записывает событие активной трассы с меткой симуляционного времени."""
        with self._trace_lock:
            active = self._active_trace
            if active is None:
                return
            data = {
                "record": "event",
                "trace_id": active["trace_id"],
                "sim_time": self._trace_sim_time(),
                "wall_time": time.monotonic(),
                "event": str(event),
            }
            data.update(payload)
            self._trace_write_locked(data)

    def _trace_command_trajectory(
        self,
        points: list[dict],
        *,
        source: str = "",
        duration: float = 0.0,
    ) -> None:
        """Записывает командную траекторию всех семи осей в активную трассу."""
        with self._trace_lock:
            active = self._active_trace
            if active is None:
                return
            serialized = [
                {
                    "t": float(point["t"]),
                    "q": [float(v) for v in point["q"]],
                    "v": [float(v) for v in point["v"]],
                    "a": [float(v) for v in point["a"]],
                }
                for point in points
            ]
            self._trace_command_count += len(serialized)
            payload = {
                "record": "command_trajectory",
                "trace_id": active["trace_id"],
                "sim_time": self._trace_sim_time(),
                "wall_time": time.monotonic(),
                "source": source,
                "duration": float(duration),
                "joint_names": list(_JOINT_NAMES),
                "points": serialized,
            }
            self._trace_write_locked(payload)

    def _trace_tick(self) -> None:
        """Пишет периодический отсчёт команд и измерений семи осей в трассу."""
        with self._trace_lock:
            active = self._active_trace
            if active is None or self._trace_handle is None:
                return
            trace_id = active["trace_id"]
        gateway = self._gateway
        if gateway is None:
            return
        try:
            profile = self._load_stop_profile()
        except Exception:
            profile = None
        if profile is not None:
            measurement = gateway.measurement_state(profile)
            a_values = list(measurement.get("a") or [0.0] * 7)
            jerk_values = [0.0] * 7
            now_wall = time.monotonic()
            self._trace_a_history.append((now_wall, a_values))
            window = float(profile["jerk_window"])
            points_for_jerk = [
                item for item in self._trace_a_history if item[0] >= now_wall - window - 1e-6
            ]
            if len(points_for_jerk) >= 2:
                t_mean = sum(item[0] for item in points_for_jerk) / len(points_for_jerk)
                denominator = sum((item[0] - t_mean) ** 2 for item in points_for_jerk)
                for index in range(7):
                    y_mean = sum(item[1][index] for item in points_for_jerk) / len(points_for_jerk)
                    if denominator > 1e-12:
                        numerator = sum(
                            (item[0] - t_mean) * (item[1][index] - y_mean)
                            for item in points_for_jerk
                        )
                        jerk_values[index] = float(numerator / denominator)
        else:
            measurement = {"q": [0.0] * 7, "v": [0.0] * 7, "a": [0.0] * 7,
                           "ages": [float("inf")] * 7, "fresh": False, "valid": False}
            a_values = [0.0] * 7
            jerk_values = [0.0] * 7
        command = gateway.command_reference()
        with self._lock:
            state = self._state
            stop_phase = self._stop_phase
            task_id = self._task_id
            plan_id = self._plan_id
            branch = self._stop_branch
        payload = {
            "record": "sample",
            "trace_id": trace_id,
            "sim_time": self._trace_sim_time(),
            "wall_time": time.monotonic(),
            "state": state,
            "stop_phase": stop_phase,
            "task_id": task_id,
            "plan_id": plan_id,
            "branch": branch,
            "joint_names": list(_JOINT_NAMES),
            "q_meas": [float(v) for v in measurement.get("q") or [0.0] * 7],
            "v_meas": [float(v) for v in measurement.get("v") or [0.0] * 7],
            "a_meas": [float(v) for v in a_values],
            "j_meas": [float(v) for v in jerk_values],
            "fresh": bool(measurement.get("fresh")),
            "ages": [float(v) for v in measurement.get("ages") or [0.0] * 7],
            "q_cmd": [float(v) for v in (command or {}).get("q", [0.0] * 7)],
            "v_cmd": [float(v) for v in (command or {}).get("v", [0.0] * 7)],
            "a_cmd": [float(v) for v in (command or {}).get("a", [0.0] * 7)],
            "command_active": bool(command and command.get("active")),
            "command_kind": str((command or {}).get("kind", "")),
        }
        with self._trace_lock:
            if self._active_trace is None or self._active_trace["trace_id"] != trace_id:
                return
            self._trace_sample_count += 1
            info = self._traces.get(trace_id)
            if info is not None:
                info.sample_count = int(self._trace_sample_count)
            self._trace_write_locked(payload)

    def _trace_finish(
        self,
        state: str,
        code: str,
        message: str,
        *,
        fault_code: str = "",
    ) -> Optional[str]:
        """Завершает активную трассу и сохраняет её метаданные."""
        with self._trace_lock:
            active = self._active_trace
            handle = self._trace_handle
            if active is None:
                return None
            trace_id = str(active["trace_id"])
            completed_sim_time = self._trace_sim_time()
            completed_wall = time.monotonic()
            end_event = {
                "record": "event",
                "trace_id": trace_id,
                "sim_time": completed_sim_time,
                "wall_time": completed_wall,
                "event": "trace_end",
                "state": state,
                "code": code,
                "message": message,
                "fault_code": fault_code,
                "duration": completed_wall - float(active["started_wall"]),
            }
            self._trace_write_locked(end_event)
            if handle is not None:
                try:
                    handle.flush()
                    handle.close()
                except Exception:
                    pass
            info = MotionTraceInfo()
            info.trace_id = trace_id
            info.kind = str(active["kind"])
            info.task_id = str(active["task_id"])
            info.plan_id = str(active["plan_id"])
            info.branch = str(self._current_stop_branch())
            info.source = str(active["source"])
            info.file_path = str(active["file_path"])
            info.format = "iiwa-motion-trace-v1"
            info.sample_count = int(self._trace_sample_count)
            info.command_count = int(self._trace_command_count)
            info.started_sim_time = float(active["started_sim_time"])
            info.completed_sim_time = float(completed_sim_time)
            info.duration = float(completed_wall - float(active["started_wall"]))
            info.complete = True
            info.state = str(state)
            info.code = str(code)
            info.message = str(message)
            info.fault_code = str(fault_code)
            self._traces[trace_id] = info
            self._trace_order.append(trace_id)
            keep = 20
            try:
                keep = int(self._load_stop_profile()["trace_keep"])
            except Exception:
                keep = 20
            while len(self._trace_order) > max(1, keep):
                old = self._trace_order.pop(0)
                self._traces.pop(old, None)
            self._active_trace = None
            self._trace_handle = None
            self._trace_sample_count = 0
            self._trace_command_count = 0
            return trace_id

    def _handle_motion_trace(self, request, response):
        """Обработчик сервиса /motion/trace."""
        operation = str(request.operation or "").strip().lower() or "latest"
        with self._trace_lock:
            traces = [
                copy.deepcopy(self._traces[trace_id])
                for trace_id in self._trace_order
                if trace_id in self._traces
            ]
            active_id = (
                str(self._active_trace["trace_id"]) if self._active_trace else ""
            )
        if operation == "clear":
            with self._trace_lock:
                self._traces.clear()
                self._trace_order.clear()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Список трасс очищен"
            return response
        if operation == "list":
            response.success = True
            response.code = MotionCode.OK
            response.traces = traces
            response.message = f"Записано трасс: {len(traces)}"
            return response
        if operation in ("get", "latest"):
            trace_id = str(request.trace_id or "").strip()
            if not trace_id and operation == "latest":
                trace_id = active_id or (self._trace_order[-1] if self._trace_order else "")
            if not trace_id:
                response.success = False
                response.code = "TRACE_NOT_FOUND"
                response.message = "Активная или последняя трасса отсутствует"
                return response
            if trace_id == active_id and self._active_trace is not None:
                active = self._active_trace
                info = MotionTraceInfo()
                info.trace_id = trace_id
                info.kind = str(active["kind"])
                info.task_id = str(active["task_id"])
                info.plan_id = str(active["plan_id"])
                info.branch = self._current_stop_branch()
                info.source = str(active["source"])
                info.file_path = str(active["file_path"])
                info.format = "iiwa-motion-trace-v1"
                info.sample_count = int(self._trace_sample_count)
                info.command_count = int(self._trace_command_count)
                info.started_sim_time = float(active["started_sim_time"])
                info.complete = False
                response.trace = info
                response.success = True
                response.code = MotionCode.OK
                response.message = "Активная трасса найдена"
                return response
            info = self._traces.get(trace_id)
            if info is None:
                response.success = False
                response.code = "TRACE_NOT_FOUND"
                response.message = f"Трасса '{trace_id}' не найдена"
                return response
            response.trace = copy.deepcopy(info)
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Трасса '{trace_id}' найдена"
            return response
        response.success = False
        response.code = MotionCode.INVALID_REQUEST
        response.message = f"Неизвестная операция трасс: '{operation}'"
        return response

    def _publish_fault_signal(
        self,
        *,
        trace_id: str,
        task_id: str,
        plan_id: str,
        branch: str,
        code: str,
        message: str,
        source: str,
        joint_name: str,
        elapsed: float,
    ) -> None:
        """Публикует сигнал неисправности в /motion/fault."""
        with self._lock:
            safety_requested = self._safety_stop_requested
            safety_confirmed = self._safety_stop_confirmed
            safety_code = self._safety_code
            safety_message = self._safety_message
        msg = MotionFault()
        msg.header.stamp = self._now_msg()
        msg.trace_id = str(trace_id)
        msg.task_id = str(task_id)
        msg.plan_id = str(plan_id)
        msg.branch = str(branch)
        msg.code = str(code)
        msg.message = str(message)
        msg.source = str(source)
        msg.joint_name = str(joint_name)
        msg.safety_stop_requested = bool(safety_requested)
        msg.safety_stop_confirmed = bool(safety_confirmed)
        msg.safety_code = str(safety_code)
        msg.safety_message = str(safety_message)
        msg.elapsed = float(elapsed)
        try:
            self._fault_pub.publish(msg)
        except Exception:
            pass

    def _enter_fault(
        self,
        code: str,
        message: str,
        *,
        source: str,
        branch: str = "stop",
        joint_name: str = "",
        elapsed: float = 0.0,
        trace_id: str = "",
    ) -> str:
        """Переводит диспетчер в FAULT и запрашивает независимый защитный останов."""
        with self._lock:
            task_id = self._task_id
            plan_id = self._plan_id
            if not trace_id:
                trace_id = self._trace_id
            self._state = MotionState.FAULT
            self._fault_active = True
            self._fault_code = str(code)
            self._fault_message = str(message)
            self._fault_source = str(source)
            self._fault_joint = str(joint_name)
            self._code = str(code)
            self._message = str(message)
            self._stop_phase = "fault"
            self._stop_confirmed = False
            self._stop_request_accepted = True
            self._owner = ""
            self._source = ""
            self._active_servo_stream = ""
            self._servo_deadline = 0.0
            self._servo_lockout_all = True
            self._execution_cancel.set()
            self._motion_epoch += 1
            self._safety_stop_requested = True
            self._safety_stop_confirmed = False
            self._safety_code = ""
            self._safety_message = ""
            self._fault_context = {
                "code": code,
                "source": source,
                "joint_name": joint_name,
                "task_id": task_id,
                "plan_id": plan_id,
                "branch": branch,
                "elapsed": elapsed,
            }
            if task_id:
                task_entry = self._tasks.get(task_id)
                task_state = (
                    "CANCEL_FAILED"
                    if task_entry is not None and task_entry.cancel_requested
                    else MotionState.FAULT
                )
                self._record_task_result_locked(
                    task_id,
                    state=task_state,
                    code=str(code),
                    message=str(message),
                    result={
                        "task_id": task_id,
                        "state": "failed",
                        "code": str(code),
                        "message": str(message),
                        "plan_id": plan_id,
                        "trajectory_id": str(
                            getattr(task_entry, "trajectory_id", "") or ""
                        ),
                    },
                )
            gateway = self._gateway
            hold_positions: list[float] = []
            if gateway is not None:
                try:
                    measurement_profile = self._load_stop_profile()
                    measurement = gateway.measurement_state(measurement_profile)
                    if measurement and measurement.get("valid"):
                        hold_positions = [float(v) for v in measurement.get("q") or []]
                except Exception:
                    latest = gateway.latest_joints()
                    if latest is not None:
                        hold_positions = [float(v) for v in latest.get("position") or []]
                safety_result = gateway.request_safety_stop(
                    fault_code=code,
                    reason=message,
                    task_id=task_id,
                    plan_id=plan_id,
                    hold_positions=hold_positions,
                )
            else:
                safety_result = {
                    "success": False,
                    "code": "SAFETY_DRIVER_UNAVAILABLE",
                    "message": "Внутренний шлюз привода недоступен для защитного останова",
                    "command_sent": False,
                    "stop_confirmed": False,
                }
            self._safety_stop_confirmed = bool(safety_result.get("command_sent"))
            self._safety_code = str(safety_result.get("code", ""))
            self._safety_message = str(safety_result.get("message", ""))
        self._publish_status()
        self._trace_event(
            "fault",
            code=code,
            message=message,
            source=source,
            joint_name=joint_name,
            branch=branch,
            task_id=task_id,
            plan_id=plan_id,
        )
        self._publish_stop_feedback(
            phase="fault",
            branch=branch,
            confirmed=False,
            elapsed=elapsed,
            max_velocity=float("inf"),
            code=code,
            message=message,
            fault_code=code,
            request_id=self._stop_request_id,
            request_accepted=True,
            latched=bool(self._locked),
            safety_stop_requested=True,
            safety_stop_confirmed=bool(safety_result.get("command_sent")),
            trace_id=trace_id,
        )
        if gateway is not None:
            gateway.clear_command_reference()
            gateway.release_deferred_goal()
        self._trace_event(
            "safety_stop",
            requested=True,
            confirmed=bool(safety_result.get("command_sent")),
            code=safety_result.get("code", ""),
            message=safety_result.get("message", ""),
            stop_confirmed=bool(safety_result.get("stop_confirmed")),
            fault_code=code,
        )
        self._trace_finish(
            MotionState.FAULT,
            str(code),
            str(message),
            fault_code=str(code),
        )
        self._publish_fault_signal(
            trace_id=trace_id,
            task_id=task_id,
            plan_id=plan_id,
            branch=branch,
            code=code,
            message=message,
            source=source,
            joint_name=joint_name,
            elapsed=elapsed,
        )
        self._publish_status()
        return trace_id

    def _feedback_watchdog(self) -> None:
        """Независимо контролирует свежесть обратной связи во время движения."""
        with self._lock:
            active = self._state in (MotionState.EXECUTING, MotionState.SERVO)
        if not active:
            return
        gateway = self._gateway
        if gateway is None:
            return
        try:
            profile = self._load_stop_profile()
        except Exception:
            return
        measurement = gateway.measurement_state(profile)
        if measurement and measurement.get("valid") and measurement.get("fresh"):
            return
        if not measurement or not measurement.get("valid"):
            return
        stale = list(measurement.get("stale_joints") or [])
        if not stale:
            return
        message = (
            "Потеря свежей обратной связи во время движения: "
            + ", ".join(stale)
            + f" (данные старше {profile['stale_timeout']:.3f} с)"
        )
        threading.Thread(
            target=self._enter_fault,
            args=(
                MotionCode.FEEDBACK_STALE,
                message,
            ),
            kwargs={
                "source": "feedback",
                "branch": self._current_stop_branch(),
                "joint_name": stale[0],
            },
            daemon=True,
        ).start()

    def _confirm_fresh_rest(
        self,
        profile: dict,
        *,
        timeout: Optional[float] = None,
    ) -> tuple[bool, str, float]:
        """Проверяет свежий покой всех семи осей непрерывно в течение окна."""
        gateway = self._gateway
        if gateway is None:
            return False, "Внутренний шлюз привода недоступен", float("inf")
        sim_now = self._sim_now
        deadline = sim_now() + (
            float(timeout) if timeout is not None else float(profile["rest_settle_timeout"])
        )
        stable_since = None
        anchor = None
        last_max_velocity = float("inf")
        window = float(profile["rest_window"]) + float(profile["feedback_period"])
        while sim_now() < deadline:
            measurement = gateway.measurement_state(profile)
            if not measurement or not measurement.get("valid"):
                return False, "Нет корректных измерений всех семи суставов", float("inf")
            if not measurement.get("fresh"):
                stale = list(measurement.get("stale_joints") or [])
                return (
                    False,
                    "Обратная связь устарела по суставам: " + ", ".join(stale),
                    float("inf"),
                )
            now = sim_now()
            q_now = list(measurement["q"])
            v_now = list(measurement["v"])
            max_velocity = max(abs(float(v)) for v in v_now)
            last_max_velocity = max_velocity
            if stable_since is None:
                stable_since = now
                anchor = list(q_now)
            drift = max(abs(q_now[i] - anchor[i]) for i in range(7))
            if (
                max_velocity <= float(profile["rest_velocity_threshold"])
                and drift <= float(profile["rest_position_drift_threshold"])
            ):
                if now - stable_since >= window:
                    return True, "Свежее подтверждение покоя всех семи осей получено", max_velocity
            else:
                stable_since = now
                anchor = list(q_now)
            time.sleep(min(float(profile["feedback_period"]), 0.02))
        return (
            False,
            "Покой всех семи осей не подтверждён за отведённое время: "
            f"максимальная скорость {last_max_velocity:.4f} рад/с",
            last_max_velocity,
        )

    # ------------------------------------------------------------------
    # Публикация обратной связи останова
    # ------------------------------------------------------------------

    def _publish_stop_feedback(
        self,
        *,
        phase: str,
        branch: str,
        confirmed: bool,
        elapsed: float,
        max_velocity: float,
        code: str,
        message: str,
        joints: Optional[dict] = None,
        request_id: Optional[str] = None,
        request_accepted: Optional[bool] = None,
        latched: Optional[bool] = None,
        fault_code: Optional[str] = None,
        safety_stop_requested: Optional[bool] = None,
        safety_stop_confirmed: Optional[bool] = None,
        trace_id: Optional[str] = None,
    ) -> None:
        """Публикует StopFeedback в /motion/stop_feedback."""
        with self._lock:
            self._stop_phase = phase
            self._stop_confirmed = bool(confirmed)
            self._stop_branch = branch
            task_id = self._task_id
            plan_id = self._plan_id
            state = self._state
            if request_id is not None:
                self._stop_request_id = str(request_id)
            if request_accepted is not None:
                self._stop_request_accepted = bool(request_accepted)
            if trace_id is not None:
                self._trace_id = str(trace_id)
            stop_request_id = self._stop_request_id
            stop_accepted = bool(self._stop_request_accepted)
            is_latched = bool(self._locked if latched is None else latched)
            fault_value = self._fault_code if fault_code is None else str(fault_code)
            safety_requested = (
                self._safety_stop_requested
                if safety_stop_requested is None
                else bool(safety_stop_requested)
            )
            safety_confirmed = (
                self._safety_stop_confirmed
                if safety_stop_confirmed is None
                else bool(safety_stop_confirmed)
            )
            trace_value = self._trace_id
        msg = StopFeedback()
        msg.header.stamp = self._now_msg()
        msg.state = state
        msg.task_id = task_id
        msg.plan_id = plan_id
        msg.branch = str(branch)
        msg.phase = str(phase)
        msg.code = str(code)
        msg.message = str(message)
        msg.confirmed = bool(confirmed)
        msg.elapsed = float(elapsed)
        msg.max_velocity = float(max_velocity)
        msg.request_id = str(stop_request_id)
        msg.request_accepted = bool(stop_accepted)
        msg.latched = bool(is_latched)
        msg.fault_code = str(fault_value)
        msg.safety_stop_requested = bool(safety_requested)
        msg.safety_stop_confirmed = bool(safety_confirmed)
        msg.trace_id = str(trace_value)
        if joints is not None:
            names = list(joints.get("name") or _JOINT_NAMES)
            positions = list(joints.get("position") or [])
            velocities = list(joints.get("velocity") or [])
            if len(names) == 7:
                msg.joint_names = [str(n) for n in names]
                msg.positions = [float(v) for v in positions[:7]]
                msg.velocities = [float(v) for v in velocities[:7]]
        try:
            self._stop_pub.publish(msg)
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Контролируемый останов и управление
    # ------------------------------------------------------------------

    def _perform_controlled_stop(
        self, branch: str, code: str, message: str
    ) -> tuple[bool, str, str]:
        """Выполняет ветвь stop или stop_and_lock через STOPPING с обратной связью."""
        if not self._stop_lock.acquire(blocking=False):
            with self._lock:
                if self._state == MotionState.STOPPING:
                    self._escalate_stop_latch_locked(message)
            self._publish_status()
            self._stop_done.wait(timeout=15.0)
            with self._lock:
                success = (
                    self._state in (MotionState.IDLE, MotionState.LOCKED)
                    and bool(self._stop_confirmed)
                )
                return success, self._code, self._message
        try:
            with self._lock:
                if self._state == MotionState.FAULT:
                    return (
                        False,
                        MotionCode.FAULT_STATE,
                        "Motion Manager в состоянии FAULT: выполните reset после устранения причины",
                    )
                if self._state == MotionState.LOCKED:
                    if branch == "stop_and_lock":
                        self._locked = True
                    return True, MotionCode.OK, "Движение уже остановлено и заблокировано"
                previous_owner = self._owner
                previous_mode = self._mode
                task_id = self._task_id
                self._state = MotionState.STOPPING
                self._stop_branch = "stop_and_lock" if branch == "stop_and_lock" else "stop"
                self._locked = bool(self._locked or branch == "stop_and_lock")
                self._stop_escalated = bool(branch == "stop_and_lock" or self._locked)
                self._code = code
                self._message = message
                self._stop_phase = "braking"
                self._stop_confirmed = False
                self._stop_request_accepted = True
                self._stop_request_id = f"stop-{uuid.uuid4().hex[:12]}"
                self._motion_epoch += 1
                self._recent_rejection = {"code": "", "message": ""}
                self._execution_cancel.set()
                self._stop_done.clear()
                old_trace_id = self._trace_id
            with self._trace_lock:
                active = self._active_trace
            if active is None:
                self._trace_start("stop", source=self._source or previous_mode or "stop")
            with self._lock:
                context = {
                    "branch": self._stop_branch,
                    "owner": previous_owner,
                    "mode": previous_mode,
                    "task_id": task_id,
                    "plan_id": self._plan_id,
                    "request_id": self._stop_request_id,
                    "trace_id": self._trace_id,
                    "code": code,
                    "message": message,
                    "started": time.monotonic(),
                }
                if not context["trace_id"]:
                    context["trace_id"] = old_trace_id
            self._trace_event(
                "stop_accepted",
                request_id=context["request_id"],
                request_accepted=True,
                branch=context["branch"],
                latched=bool(self._stop_escalated),
                state=MotionState.STOPPING,
            )
            self._publish_status()
            try:
                outcome = self._stop_executor.execute(context)
            except Exception as exc:
                outcome = StopOutcome(
                    success=False,
                    code=MotionCode.STOP_FAILED,
                    message=f"Внутренняя ошибка контролируемого останова: {exc}",
                    confirmed=False,
                    max_velocity=float("inf"),
                    elapsed=time.monotonic() - context["started"],
                    branch=self._current_stop_branch(),
                    fault_code=MotionCode.STOP_FAILED,
                    source="driver",
                )
            if outcome.success:
                with self._lock:
                    final_branch = (
                        "stop_and_lock"
                        if (
                            self._stop_branch == "stop_and_lock"
                            or self._locked
                            or self._stop_escalated
                            or outcome.branch == "stop_and_lock"
                        )
                        else "stop"
                    )
                    target_state = (
                        MotionState.LOCKED
                        if final_branch == "stop_and_lock"
                        else MotionState.IDLE
                    )
                    self._state = target_state
                    self._locked = target_state == MotionState.LOCKED
                    self._stop_branch = final_branch
                    self._stop_phase = "stopped"
                    self._stop_confirmed = True
                    self._stop_request_accepted = True
                    self._code = (
                        "LOCKED" if target_state == MotionState.LOCKED else MotionCode.STOPPED
                    )
                    self._message = (
                        "Контролируемый останов подтверждён; движение заблокировано"
                        if target_state == MotionState.LOCKED
                        else "Контролируемый останов подтверждён свежими измерениями покоя"
                    )
                    self._owner = ""
                    self._source = ""
                    self._active_servo_stream = ""
                    self._servo_deadline = 0.0
                    self._servo_lockout_all = True
                    if task_id:
                        task_entry = self._tasks.get(task_id)
                        canceled_task = bool(
                            task_entry is not None and task_entry.cancel_requested
                        )
                        if canceled_task:
                            self._record_task_result_locked(
                                task_id,
                                state="CANCELED",
                                code=MotionCode.CANCELED,
                                message=(
                                    "Задача отменена: контролируемый останов подтверждён "
                                    "обратной связью"
                                ),
                                result={
                                    "task_id": task_id,
                                    "state": "canceled",
                                    "code": MotionCode.CANCELED,
                                    "message": (
                                        "Задача отменена: контролируемый останов подтверждён "
                                        "обратной связью"
                                    ),
                                    "plan_id": self._plan_id,
                                    "trajectory_id": str(
                                        getattr(task_entry, "trajectory_id", "") or ""
                                    ),
                                },
                            )
                        else:
                            self._update_task_locked(
                                task_id,
                                state="STOPPED",
                                code=self._code,
                                message=self._message,
                            )
                    final_code = self._code
                    final_message = self._message
                    final_request_id = self._stop_request_id
                    final_trace_id = self._trace_id
                self._publish_stop_feedback(
                    phase="stopped",
                    branch=final_branch,
                    confirmed=True,
                    elapsed=outcome.elapsed,
                    max_velocity=outcome.max_velocity,
                    code=final_code,
                    message=final_message,
                    joints=self.current_joint_state(),
                    request_id=final_request_id,
                    request_accepted=True,
                    latched=final_branch == "stop_and_lock",
                    fault_code="",
                    safety_stop_requested=False,
                    safety_stop_confirmed=False,
                    trace_id=final_trace_id,
                )
                self._trace_event(
                    "state_transition",
                    state=target_state,
                    code=final_code,
                    message=final_message,
                    branch=final_branch,
                    confirmed=True,
                )
                if self._gateway is not None:
                    self._gateway.clear_command_reference()
                    self._gateway.release_deferred_goal()
                self._trace_finish(target_state, final_code, final_message)
            else:
                with self._lock:
                    fault_branch = self._stop_branch
                    fault_trace_id = self._trace_id
                self._enter_fault(
                    outcome.fault_code or outcome.code,
                    outcome.message,
                    source=outcome.source or "driver",
                    branch=fault_branch,
                    joint_name=outcome.joint_name,
                    elapsed=outcome.elapsed,
                    trace_id=fault_trace_id,
                )
            self._publish_status()
            with self._lock:
                return outcome.success, self._code, self._message
        finally:
            self._stop_done.set()
            self._stop_lock.release()

    def _servo_watchdog(self) -> None:
        """Проверяет свежесть команд Servo и запускает контролируемый останов."""
        trigger = False
        with self._lock:
            if (
                self._state == MotionState.SERVO
                and self._servo_deadline > 0.0
                and time.monotonic() > self._servo_deadline
            ):
                trigger = True
        if trigger:
            threading.Thread(
                target=self._perform_controlled_stop,
                args=(
                    "stop",
                    MotionCode.SERVO_TIMEOUT,
                    (
                        "Потеря свежих команд Servo: истёк срок действия последней команды; "
                        "запущен контролируемый останов"
                    ),
                ),
                daemon=True,
            ).start()

    def _request_stop(
        self, branch: str, reason: str, code: Optional[str] = None
    ) -> tuple[bool, str, str]:
        """Единая точка запроса останова с русской причиной и защёлкой STOPPING."""
        with self._lock:
            state = self._state
            if state == MotionState.FAULT:
                return (
                    False,
                    MotionCode.FAULT_STATE,
                    "Motion Manager в состоянии FAULT: выполните reset после устранения причины",
                )
            if state == MotionState.LOCKED:
                if branch == "stop_and_lock":
                    self._locked = True
                return True, MotionCode.OK, "Движение уже остановлено и заблокировано"
            escalate = state == MotionState.STOPPING
            if escalate:
                self._escalate_stop_latch_locked(
                    reason or "Повторный запрос останова во время STOPPING: ветка усилена до блокировки"
                )
        if escalate:
            self._publish_status()
            self._stop_done.wait(timeout=15.0)
            with self._lock:
                success = (
                    self._state in (MotionState.IDLE, MotionState.LOCKED)
                    and bool(self._stop_confirmed)
                )
                return success, self._code, self._message
        default_message = (
            "Контролируемый останов с блокировкой по запросу"
            if branch == "stop_and_lock"
            else "Контролируемый останов по запросу"
        )
        default_code = (
            MotionCode.LOCK_REQUESTED if branch == "stop_and_lock" else MotionCode.STOP_REQUESTED
        )
        return self._perform_controlled_stop(
            branch,
            code or default_code,
            reason or default_message,
        )

    # ------------------------------------------------------------------
    # Обработчики сервисов статуса и управления
    # ------------------------------------------------------------------

    def _handle_status(self, request, response):
        """Обработчик /motion/status."""
        with self._lock:
            response.status = self._build_status_locked()
        response.success = True
        response.code = MotionCode.OK
        response.message = "Состояние Motion Manager получено"
        return response

    def _handle_control(self, request, response):
        """Обработчик /motion/control: stop, stop_and_lock, reset, lock и unlock."""
        operation = str(request.operation or "").strip().lower()
        reason = str(request.reason or "").strip()
        if operation == "status":
            with self._lock:
                response.status = self._build_status_locked()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Состояние Motion Manager получено"
            return response
        if operation == "lock":
            ok, code, message = self._request_stop(
                "stop_and_lock",
                reason or "Блокировка движения по запросу: контролируемый останов",
                MotionCode.LOCK_REQUESTED,
            )
            with self._lock:
                response.status = self._build_status_locked()
            response.success = bool(ok)
            response.code = code
            response.message = message
            self._publish_status()
            return response
        if operation == "unlock":
            ok, code, message = self._perform_reset(
                unlock_only=True, from_fault_operation=False, reason=reason
            )
            with self._lock:
                response.status = self._build_status_locked()
            response.success = bool(ok)
            response.code = code
            response.message = message
            return response
        if operation in ("stop", "stop_and_lock"):
            branch = "stop_and_lock" if operation == "stop_and_lock" else "stop"
            ok, code, message = self._request_stop(branch, reason)
            with self._lock:
                response.status = self._build_status_locked()
            response.success = bool(ok)
            response.code = code
            response.message = message
            self._publish_status()
            return response
        if operation in ("reset", "reset_fault"):
            ok, code, message = self._perform_reset(
                unlock_only=False,
                from_fault_operation=(operation == "reset_fault"),
                reason=reason,
            )
            with self._lock:
                response.status = self._build_status_locked()
            response.success = bool(ok)
            response.code = code
            response.message = message
            self._publish_status()
            return response
        if operation == "clear_tasks":
            with self._lock:
                for tid in list(self._tasks):
                    if tid != self._task_id or self._state in (
                        MotionState.IDLE,
                        MotionState.READY,
                        MotionState.LOCKED,
                    ):
                        self._tasks.pop(tid, None)
                self._task_order = [t for t in self._task_order if t in self._tasks]
                response.status = self._build_status_locked()
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Таблица задач очищена"
            return response
        response.success = False
        response.code = MotionCode.INVALID_REQUEST
        response.message = f"Неизвестная операция управления движением: '{operation}'"
        with self._lock:
            response.status = self._build_status_locked()
        return response

    def _perform_reset(
        self,
        *,
        unlock_only: bool,
        from_fault_operation: bool,
        reason: str = "",
    ) -> tuple[bool, str, str]:
        """Снимает LOCKED или FAULT только после проверки контроллеров и покоя."""
        with self._lock:
            state = self._state
            if from_fault_operation and state != MotionState.FAULT:
                return (
                    False,
                    MotionCode.NOT_IN_FAULT,
                    "Диспетчер не находится в состоянии FAULT",
                )
            if state == MotionState.STOPPING:
                return (
                    False,
                    MotionCode.MOTION_BUSY,
                    "Сброс отклонён во время STOPPING: дождитесь подтверждения останова",
                )
            if state in (
                MotionState.PLANNING,
                MotionState.EXECUTING,
                MotionState.SERVO,
            ):
                return (
                    False,
                    MotionCode.MOTION_BUSY,
                    f"Сброс невозможен во время активного движения (состояние {state})",
                )
            if unlock_only and state == MotionState.FAULT:
                return (
                    False,
                    MotionCode.FAULT_STATE,
                    "Сначала выполните reset после устранения неисправности",
                )
            if state in (MotionState.IDLE, MotionState.READY) and not unlock_only:
                if self._fault_active:
                    pass
                else:
                    if self._locked:
                        self._locked = False
                    return True, MotionCode.OK, "Движение уже разблокировано"
            if state in (MotionState.IDLE, MotionState.READY) and unlock_only:
                if self._locked:
                    pass
                else:
                    return True, MotionCode.OK, "Движение уже разблокировано"
            fault_code = self._fault_code
            fault_source = self._fault_source
            task_id = self._task_id
        gateway = self._gateway
        if gateway is None:
            return (
                False,
                MotionCode.DRIVER_UNAVAILABLE,
                "Внутренний шлюз привода недоступен для проверки сброса",
            )
        try:
            profile = self._load_stop_profile()
        except Exception as exc:
            return (
                False,
                MotionCode.PROFILE_INVALID,
                f"Сброс невозможен: профиль торможения недействителен ({exc})",
            )
        healthy, healthy_message = gateway.controllers_healthy()
        if not healthy:
            return (
                False,
                MotionCode.CONTROLLER_UNAVAILABLE,
                f"Сброс невозможен: {healthy_message}",
            )
        if state == MotionState.FAULT:
            if fault_code in (MotionCode.BRAKING_TIMEOUT, MotionCode.STOP_TIMEOUT):
                try:
                    parameter_timeout = float(self.get_parameter("stop_timeout").value)
                except Exception:
                    parameter_timeout = self._stop_timeout
                if parameter_timeout < profile["timeout_stop"] - 1e-9:
                    return (
                        False,
                        "STOP_TIMEOUT_NOT_FIXED",
                        (
                            "Сброс невозможен: срок останова всё ещё меньше профиля "
                            f"({parameter_timeout:.3f} < {profile['timeout_stop']:.3f} с)"
                        ),
                    )
            if fault_code in (
                MotionCode.PROFILE_INVALID,
                MotionCode.PROFILE_INFEASIBLE,
                MotionCode.PROFILE_LIMIT_VIOLATION,
            ):
                measurement = gateway.measurement_state(profile)
                if measurement and measurement.get("valid"):
                    q_now = measurement.get("q") or []
                    for i in range(7):
                        low = profile["min_position"][i] + profile["path_margin"]
                        high = profile["max_position"][i] - profile["path_margin"]
                        if q_now[i] < low - profile["position_tolerance"] or q_now[i] > high + profile["position_tolerance"]:
                            return (
                                False,
                                MotionCode.PROFILE_INFEASIBLE,
                                (
                                    f"Сброс невозможен: сустав {_JOINT_NAMES[i]} вне запаса "
                                    "профиля торможения"
                                ),
                            )
                # Причина устраняется только заменой некорректного профиля.
                if self._fault_context.get("profile_path") and self._fault_context.get("profile_path") != profile.get("path"):
                    pass
        rest_ok, rest_message, _max_velocity = self._confirm_fresh_rest(profile)
        if not rest_ok:
            code = (
                MotionCode.FEEDBACK_STALE
                if "устарел" in rest_message or "измерен" in rest_message
                else MotionCode.STOP_FAILED
            )
            return (
                False,
                code,
                f"Сброс невозможен: {rest_message}",
            )
        with self._lock:
            if self._state not in (MotionState.FAULT, MotionState.LOCKED):
                return (
                    False,
                    MotionCode.MOTION_BUSY,
                    "Состояние изменилось во время проверки сброса: повторите запрос",
                )
            previous_state = self._state
            self._state = MotionState.IDLE
            self._locked = False
            self._fault_active = False
            self._fault_code = ""
            self._fault_message = ""
            self._fault_source = ""
            self._fault_joint = ""
            self._fault_context = {}
            self._safety_stop_requested = False
            self._safety_stop_confirmed = False
            self._safety_code = ""
            self._safety_message = ""
            self._stop_phase = ""
            self._stop_confirmed = False
            self._stop_request_accepted = False
            self._stop_branch = "stop"
            self._stop_escalated = False
            self._stop_request_id = ""
            self._code = MotionCode.OK
            self._message = (
                "Ошибка снята после подтверждения исправности и покоя"
                if previous_state == MotionState.FAULT
                else "Блокировка снята после подтверждения исправности и покоя"
            )
            self._owner = ""
            self._source = ""
            self._mode = ""
            self._active_servo_stream = ""
            self._servo_deadline = 0.0
            self._servo_lockout_all = True
            self._execution_cancel.set()
            self._motion_epoch += 1
            if task_id:
                self._update_task_locked(
                    task_id,
                    state="STOPPED",
                    code=MotionCode.OK,
                    message=self._message,
                )
        self._trace_event(
            "reset",
            reason=reason or "сброс",
            previous_state=previous_state,
            state=MotionState.IDLE,
            code=MotionCode.OK,
        )
        self._publish_status()
        return True, MotionCode.OK, self._message

    def _handle_list_tasks(self, request, response):
        """Обработчик /motion/tasks."""
        self._restore_experiment_task_links()
        limit = int(request.limit or 0)
        with self._lock:
            tasks = [
                copy.deepcopy(self._tasks[t]) for t in self._task_order if t in self._tasks
            ]
        if limit > 0:
            tasks = tasks[-limit:]
        response.tasks = tasks
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Получено задач: {len(tasks)}"
        return response

    # ------------------------------------------------------------------
    # Асинхронные задачи REST API и выдача результатов
    # ------------------------------------------------------------------

    def _ensure_async_worker_locked(self) -> None:
        """Запускает единственный фоновый обработчик очереди задач."""
        if self._async_worker_started:
            return
        self._async_worker_started = True
        threading.Thread(
            target=self._async_task_worker,
            daemon=True,
            name="motion_manager_async_tasks",
        ).start()

    def _enqueue_motion_request(
        self, request: MotionRequest, trajectory_id: str = ""
    ) -> dict:
        """Ставит длительную задачу движения в очередь ROS-владельца."""
        mode = str(request.mode or "").strip().lower()
        if mode not in ("plan_only", "plan_and_execute"):
            return {
                "success": False,
                "code": MotionCode.INVALID_MODE,
                "message": (
                    f"Неизвестный режим исполнения '{request.mode}': "
                    "допустимы plan_only и plan_and_execute"
                ),
                "task_id": "",
                "state": "",
            }
        source = str(request.source or "web").strip() or "web"
        goal_type = str(request.goal.type or "target").strip().lower() or "target"
        with self._async_condition:
            if self._locked or self._state == MotionState.LOCKED:
                if mode != "plan_only":
                    return {
                        "success": False,
                        "code": MotionCode.MOTION_LOCKED,
                        "message": "Движение заблокировано Motion Manager: выполните unlock",
                        "task_id": "",
                        "state": self._state,
                    }
            if self._state == MotionState.FAULT:
                return {
                    "success": False,
                    "code": "FAULT_STATE",
                    "message": "Motion Manager в состоянии FAULT: выполните reset_fault",
                    "task_id": "",
                    "state": self._state,
                }
            if self._state in (
                MotionState.PLANNING,
                MotionState.EXECUTING,
                MotionState.SERVO,
                MotionState.STOPPING,
            ):
                code = (
                    MotionCode.OWNERSHIP_CONFLICT
                    if self._state in (MotionState.EXECUTING, MotionState.SERVO)
                    else MotionCode.MOTION_BUSY
                )
                message = (
                    "Конфликт владения движением: активна задача "
                    f"'{self._task_id}' (состояние {self._state}); "
                    "запрос отклонён без отложенного запуска"
                )
                return {
                    "success": False,
                    "code": code,
                    "message": message,
                    "task_id": "",
                    "state": self._state,
                }
            task_id = self._create_task_locked(
                mode=mode,
                source=source,
                target_type=goal_type,
                state="QUEUED",
            )
            if trajectory_id:
                with self._lock:
                    task_entry = self._tasks.get(task_id)
                    if task_entry is not None:
                        task_entry.trajectory_id = str(trajectory_id)
            self._record_task_result_locked(
                task_id,
                state="QUEUED",
                code="QUEUED",
                message="Задача поставлена в очередь Motion Manager",
                result={
                    "task_id": task_id,
                    "state": "queued",
                    "code": "QUEUED",
                    "message": "Задача поставлена в очередь Motion Manager",
                    "target_type": goal_type,
                    "mode": mode,
                    "trajectory_id": str(trajectory_id or ""),
                },
            )
            self._async_requests[task_id] = ("motion", copy.deepcopy(request))
            self._async_queue.append(task_id)
            self._ensure_async_worker_locked()
            self._async_condition.notify_all()
        return {
            "success": True,
            "code": MotionCode.OK,
            "message": f"Задача {task_id} поставлена в очередь",
            "task_id": task_id,
            "state": "queued",
        }

    def _async_task_worker(self) -> None:
        """Последовательно выполняет задачи очереди, сохраняя результаты в ROS-владельце."""
        while True:
            with self._async_condition:
                while not self._async_queue:
                    self._async_condition.wait()
                task_id = self._async_queue.popleft()
                entry = self._async_requests.pop(task_id, None)
                task = self._tasks.get(task_id)
                if entry is None or task is None:
                    continue
                if task.state == "CANCELED" or bool(task.cancel_requested):
                    if task.state != "CANCELED":
                        self._record_task_result_locked(
                            task_id,
                            state="CANCELED",
                            code=MotionCode.CANCELED,
                            message="Задача отменена до начала выполнения",
                            result={
                                "task_id": task_id,
                                "state": "canceled",
                                "code": MotionCode.CANCELED,
                                "message": "Задача отменена до начала выполнения",
                            },
                        )
                    continue
                kind, payload = entry
                self._record_task_result_locked(
                    task_id,
                    state="RUNNING",
                    code="RUNNING",
                    message="Задача выполняется Motion Manager",
                    result={
                        "task_id": task_id,
                        "state": "running",
                        "code": "RUNNING",
                        "message": "Задача выполняется Motion Manager",
                    },
                )
            try:
                if kind == "motion":
                    result = self._submit_request(payload, existing_task_id=task_id)
                    self._finalize_motion_task(task_id, result)
                elif kind == "parallel":
                    self._run_parallel_task(task_id, payload)
                elif kind == "benchmark":
                    self._run_benchmark_task(task_id, payload)
                elif kind == "experiment":
                    self._run_experiment_task(task_id, payload)
            except Exception as exc:
                with self._lock:
                    self._record_task_result_locked(
                        task_id,
                        state="FAILED",
                        code="TASK_FAILED",
                        message=f"Внутренняя ошибка выполнения задачи: {exc}",
                        result={
                            "task_id": task_id,
                            "state": "failed",
                            "code": "TASK_FAILED",
                            "message": f"Внутренняя ошибка выполнения задачи: {exc}",
                        },
                    )

    def _finalize_motion_task(self, task_id: str, result: dict) -> None:
        """Фиксирует итог синхронного обработчика задачи в таблице ROS-владельца."""
        with self._lock:
            task = self._tasks.get(task_id)
            if task is None:
                return
            terminal = {
                "READY", "DONE", "FAILED", "CANCELED", "STOPPED", "REJECTED",
                "FAULT", "CANCEL_FAILED",
            }
            if task.state in terminal and task.result_json:
                return
            success = bool(result.get("success"))
            code = str(result.get("code") or "")
            message = str(result.get("message") or "")
            canceled = bool(task.cancel_requested)
            if canceled and self._state == MotionState.STOPPING and not self._stop_confirmed:
                self._record_task_result_locked(
                    task_id,
                    state="STOPPING",
                    code="CANCEL_REQUESTED",
                    message="Отмена запрошена: ожидается подтверждение контролируемого останова",
                    result={
                        "task_id": task_id,
                        "state": "cancel_requested",
                        "code": "CANCEL_REQUESTED",
                        "message": (
                            "Отмена запрошена: ожидается подтверждение "
                            "контролируемого останова"
                        ),
                        "plan_id": str(result.get("plan_id") or task.plan_id or ""),
                        "trajectory_id": str(
                            result.get("trajectory_id") or task.trajectory_id or ""
                        ),
                    },
                )
                return
            if success:
                if canceled and self._stop_confirmed:
                    state_value = "CANCELED"
                    public_state = "canceled"
                else:
                    state_value = "DONE"
                    public_state = "succeeded"
            else:
                if canceled and code in (MotionCode.CANCELED, MotionCode.STOPPED):
                    if self._stop_confirmed or self._state in (
                        MotionState.IDLE,
                        MotionState.LOCKED,
                    ) and self._stop_confirmed:
                        state_value = "CANCELED"
                        public_state = "canceled"
                    else:
                        self._record_task_result_locked(
                            task_id,
                            state="STOPPING",
                            code="CANCEL_REQUESTED",
                            message=(
                                "Отмена запрошена: ожидается подтверждение "
                                "контролируемого останова"
                            ),
                            result={
                                "task_id": task_id,
                                "state": "cancel_requested",
                                "code": "CANCEL_REQUESTED",
                                "message": (
                                    "Отмена запрошена: ожидается подтверждение "
                                    "контролируемого останова"
                                ),
                            },
                        )
                        return
                else:
                    state_value = "FAILED"
                    public_state = "failed"
            self._record_task_result_locked(
                task_id,
                state=state_value,
                code=code,
                message=message,
                plan_id=str(result.get("plan_id") or "") or None,
                trajectory_id=str(result.get("trajectory_id") or "") or None,
                result={
                    "task_id": task_id,
                    "state": public_state,
                    "code": code,
                    "message": message,
                    "plan_id": str(result.get("plan_id") or ""),
                    "trajectory_id": str(
                        result.get("trajectory_id") or task.trajectory_id or ""
                    ),
                    "mode": str(task.mode),
                    "target_type": str(task.target_type),
                },
            )

    def _run_parallel_task(self, task_id: str, payload: dict) -> None:
        """Выполняет параллельный расчёт кандидатов и сохраняет итог в задаче."""
        request = PlanParallel.Request()
        request.planners = [str(item) for item in payload.get("planners", [])]
        timeouts = [float(item) for item in payload.get("timeouts", [])]
        request.timeouts = timeouts
        request.goal = payload["goal"]
        request.has_start_state = bool(payload.get("has_start_state", False))
        if request.has_start_state and payload.get("start_state") is not None:
            request.start_state = payload["start_state"]
        request.expected_revision = int(payload.get("expected_revision", 0) or 0)
        request.expected_epoch = int(payload.get("expected_epoch", 0) or 0)
        request.smooth_ruckig = bool(payload.get("smooth_ruckig", False))
        request.timeout = float(payload.get("timeout", 0.0) or 0.0)
        timeout_value = float(request.timeout or 0.0)
        if timeout_value <= 0.0:
            timeout_value = 15.0

        def fail_parallel(code: str, message: str) -> None:
            with self._lock:
                self._record_task_result_locked(
                    task_id,
                    state="FAILED",
                    code=code,
                    message=message,
                    result={
                        "task_id": task_id,
                        "state": "failed",
                        "code": code,
                        "message": message,
                    },
                )

        # Фиксируем исходный снимок до запуска: все кандидаты должны
        # относиться именно к нему, даже если сцена изменится после ответа.
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            fail_parallel(
                snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE,
                "Не удалось получить согласованный снимок сцены перед параллельным "
                "планированием: " + (snapshot_error or "снимок сцены недоступен"),
            )
            return
        snapshot_revision = int(getattr(snapshot, "revision", 0) or 0)
        snapshot_epoch = int(getattr(snapshot, "epoch", 0) or 0)
        if request.expected_revision and int(request.expected_revision) != snapshot_revision:
            fail_parallel(
                MotionCode.STALE_PLAN_SCENE,
                f"Ожидалась ревизия сцены {int(request.expected_revision)}, текущая "
                f"{snapshot_revision}; сравнение отменено, выполните запрос заново",
            )
            return
        if request.expected_epoch and int(request.expected_epoch) != snapshot_epoch:
            fail_parallel(
                MotionCode.STALE_PLAN_EPOCH,
                f"Ожидалась эпоха мира {int(request.expected_epoch)}, текущая "
                f"{snapshot_epoch}; сравнение отменено, выполните запрос заново",
            )
            return
        request.expected_revision = snapshot_revision
        request.expected_epoch = snapshot_epoch

        response, error = self._call_service_sync(
            self._parallel_client,
            request,
            timeout=max(20.0, timeout_value + 20.0),
            service_name="/planning/plan_parallel",
        )
        if error or response is None:
            code = MotionCode.PLANNING_FAILED
            message = "Сервис параллельного планирования недоступен: " + (
                error or "нет ответа"
            )
            fail_parallel(code, message)
            return
        response_revision = int(getattr(response, "revision", 0) or 0)
        response_epoch = int(getattr(response, "epoch", 0) or 0)
        if not bool(response.success):
            code = str(response.code or MotionCode.PLANNING_FAILED)
            message = str(
                response.message or "Параллельное планирование не выполнено"
            )
            fail_parallel(code, message)
            return
        if (
            response_revision != snapshot_revision
            or response_epoch != snapshot_epoch
        ):
            fail_parallel(
                MotionCode.SCENE_STALE,
                "Снимок сцены изменился во время параллельного планирования: "
                f"запрошены ревизия/эпоха {snapshot_revision}/{snapshot_epoch}, "
                f"получены {response_revision}/{response_epoch}; сравнение отменено",
            )
            return
        candidates = []
        for candidate in response.candidates:
            candidate_revision = (
                int(getattr(candidate, "revision", 0) or 0) or response_revision
            )
            candidate_epoch = (
                int(getattr(candidate, "epoch", 0) or 0) or response_epoch
            )
            trajectory_id = ""
            if bool(candidate.success):
                temporary_plan = PlanRecord()
                temporary_plan.plan_id = ""
                temporary_plan.start_joints = (
                    self.current_joints() or [0.0] * 7
                )
                # Сохраняем траекторию вместе с исходным снимком сцены:
                # последующее изменение сцены не смешивает версии.
                trajectory_id = self._store_planning_trajectory(
                    temporary_plan,
                    candidate.trajectory,
                    snapshot,
                    format_name="parallel",
                    message="Траектория кандидата параллельного планирования",
                )
            candidates.append({
                "planner": str(candidate.planner),
                "pipeline": str(candidate.pipeline),
                "planner_id": str(candidate.planner_id),
                "success": bool(candidate.success),
                "code": str(candidate.code),
                "message": str(candidate.message),
                "timed_out": bool(candidate.timed_out),
                "planning_time": float(candidate.planning_time),
                "cartesian_fraction": float(candidate.cartesian_fraction),
                "trajectory_points": int(
                    len(candidate.trajectory.joint_trajectory.points)
                ),
                "trajectory_id": trajectory_id,
                "revision": candidate_revision,
                "epoch": candidate_epoch,
            })
        success = True
        code = str(response.code or MotionCode.OK)
        message = str(response.message or "Параллельное планирование завершено")
        with self._lock:
            task = self._tasks.get(task_id)
            canceled = bool(task is not None and task.cancel_requested)
            state_value = "CANCELED" if canceled else "DONE"
            public_state = "canceled" if canceled else "succeeded"
            result_payload = {
                "task_id": task_id,
                "state": public_state,
                "code": code if not canceled else MotionCode.CANCELED,
                "message": message,
                "candidates": candidates,
                "revision": response_revision,
                "epoch": response_epoch,
            }
            if candidates:
                for item in candidates:
                    if item.get("trajectory_id"):
                        task_trajectory = str(item["trajectory_id"])
                        break
                else:
                    task_trajectory = ""
            else:
                task_trajectory = ""
            self._record_task_result_locked(
                task_id,
                state=state_value,
                code=str(result_payload["code"]),
                message=message,
                trajectory_id=task_trajectory,
                result=result_payload,
            )

    def _run_benchmark_task(self, task_id: str, payload: dict) -> None:
        """Запускает серию сравнения планировщиков через /planning/benchmark/run."""
        request = RunPlannerBenchmark.Request()
        request.planners = [str(item) for item in payload.get("planners", [])]
        request.series_id = str(payload.get("series_id") or task_id)
        request.goal = payload["goal"]
        request.has_start_state = bool(payload.get("has_start_state", False))
        if request.has_start_state and payload.get("start_state") is not None:
            request.start_state = payload["start_state"]
        request.expected_revision = int(payload.get("expected_revision", 0) or 0)
        request.expected_epoch = int(payload.get("expected_epoch", 0) or 0)
        request.repeats = int(payload.get("repeats", 0) or 0)
        request.timeout = float(payload.get("timeout", 0.0) or 0.0)
        with self._lock:
            self._benchmark_task_series[task_id] = str(request.series_id)
        repeats = max(1, int(request.repeats or 1))
        planners_count = max(1, len(request.planners))
        per_run = float(request.timeout or 5.0)
        await_timeout = max(30.0, per_run * repeats * planners_count * 2.0 + 30.0)
        response, error = self._call_service_sync(
            self._benchmark_client,
            request,
            timeout=await_timeout,
            service_name="/planning/benchmark/run",
        )
        if error or response is None:
            code = "BENCHMARK_FAILED"
            message = "Сервис сравнения планировщиков недоступен: " + (
                error or "нет ответа"
            )
            with self._lock:
                self._record_task_result_locked(
                    task_id,
                    state="FAILED",
                    code=code,
                    message=message,
                    result={
                        "task_id": task_id,
                        "state": "failed",
                        "code": code,
                        "message": message,
                    },
                )
            return
        summary = {}
        summary_text = str(getattr(response.series, "summary_json", "") or "")
        if summary_text:
            try:
                summary = json.loads(summary_text)
            except Exception:
                summary = {}
        success = bool(response.success)
        code = str(response.code or ("OK" if success else "BENCHMARK_FAILED"))
        message = str(response.message or "Серия сравнения планировщиков завершена")
        series_id = str(response.series_id or request.series_id)
        series_revision = int(getattr(response.series, "revision", 0) or 0)
        series_epoch = int(getattr(response.series, "epoch", 0) or 0)
        with self._lock:
            task = self._tasks.get(task_id)
            canceled = bool(task is not None and task.cancel_requested)
            state_value = (
                "CANCELED" if canceled else ("DONE" if success else "FAILED")
            )
            public_state = (
                "canceled" if canceled else ("succeeded" if success else "failed")
            )
            self._record_task_result_locked(
                task_id,
                state=state_value,
                code=MotionCode.CANCELED if canceled else code,
                message=message,
                result={
                    "task_id": task_id,
                    "state": public_state,
                    "code": MotionCode.CANCELED if canceled else code,
                    "message": message,
                    "series_id": series_id,
                    "revision": series_revision,
                    "epoch": series_epoch,
                    "total_runs": int(response.series.total_runs),
                    "success_count": int(response.series.success_count),
                    "failure_count": int(response.series.failure_count),
                    "timeout_count": int(response.series.timeout_count),
                    "cancelled_count": int(response.series.cancelled_count),
                    "success_rate": float(response.series.success_rate),
                    "summary": summary,
                },
            )

    def _handle_submit_experiment(self, request, response):
        """Обработчик /motion/submit_experiment: постановка экспериментальной задачи."""
        response.success = False
        response.code = "INVALID_REQUEST"
        response.message = "Задача эксперимента не поставлена"
        response.task_id = ""
        response.state = ""
        operation = str(getattr(request, "operation", "") or "").strip()
        allowed = {
            "validate", "prepare", "start", "resume", "repeat", "cancel", "read",
            "capture", "capture_finish", "prepare_upload",
            "status", "list", "parameters", "scenes", "sources", "analyses",
        }
        version = str(getattr(request, "version", "1") or "1").strip() or "1"
        if version not in ("1", "iiwa-planner-experiment-v1"):
            response.code = "UNSUPPORTED_VERSION"
            response.message = f"Версия команды эксперимента '{version}' не поддерживается"
            return response
        if operation not in allowed:
            response.code = "INVALID_OPERATION"
            response.message = f"Неизвестная операция эксперимента '{operation}'"
            return response
        try:
            payload = json.loads(str(getattr(request, "request_json", "{}") or "{}") or "{}")
        except Exception as exc:
            response.code = "INVALID_JSON"
            response.message = f"Некорректный JSON запроса эксперимента: {exc}"
            return response
        if not isinstance(payload, dict):
            response.code = "INVALID_REQUEST"
            response.message = "Запрос эксперимента должен быть объектом JSON"
            return response
        with self._async_condition:
            if self._state == MotionState.FAULT:
                response.code = "FAULT_STATE"
                response.message = "Motion Manager в состоянии FAULT: выполните reset_fault"
                return response
            # В LOCKED исследования разрешены: они не меняют защёлку и не
            # вызывают публикацию команд приводу или контролируемый останов.
            if self._state in (MotionState.PLANNING, MotionState.EXECUTING, MotionState.SERVO, MotionState.STOPPING):
                response.code = MotionCode.MOTION_BUSY
                response.message = (
                    "Активна задача движения; дождитесь завершения или отмените её "
                    "перед запуском эксперимента"
                )
                response.state = self._state
                return response
            task_id = self._create_task_locked(
                mode="experiment",
                source="web",
                target_type=f"experiment:{operation}",
                state="QUEUED",
            )
            mapping = {
                "operation": operation,
                "version": version,
                "request": payload,
                "experiment_id": str(payload.get("experiment_id") or payload.get("parent_id") or ""),
                "series_id": str(payload.get("series_id") or ""),
                "active_series_id": str(payload.get("series_id") or ""),
                "state": "queued",
            }
            self._experiment_task_links[task_id] = mapping
            self._record_task_result_locked(
                task_id,
                state="QUEUED",
                code="QUEUED",
                message="Задача эксперимента поставлена в очередь Motion Manager",
                result={
                    "task_id": task_id,
                    "state": "queued",
                    "code": "QUEUED",
                    "message": "Задача эксперимента поставлена в очередь Motion Manager",
                    "operation": operation,
                    "experiment_id": mapping["experiment_id"],
                    "series_id": mapping["series_id"],
                    "active_series_id": mapping["active_series_id"],
                    "locked": bool(self._locked or self._state == MotionState.LOCKED),
                },
            )
            self._async_requests[task_id] = ("experiment", mapping)
            self._async_queue.append(task_id)
            self._ensure_async_worker_locked()
            self._async_condition.notify_all()
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Задача эксперимента {task_id} поставлена в очередь"
        response.task_id = task_id
        response.state = "queued"
        return response

    def _experiment_command(self, payload: dict, *, task_id: str, operation: str, timeout: float = 20.0):
        request = ExperimentCommand.Request()
        request.operation = str(operation)
        request.task_id = str(task_id or "")
        request.version = str(payload.get("version") or "1")
        request.request_json = json.dumps(
            _json_safe(payload.get("request") or {}), ensure_ascii=False, sort_keys=True
        )
        response, error = self._call_service_sync(
            self._experiment_command_client,
            request,
            timeout=float(timeout),
            service_name="/planning/experiment/command",
        )
        if error or response is None:
            return None, error or "Сервис экспериментов недоступен"
        parsed = {}
        if getattr(response, "result_json", ""):
            try:
                parsed = json.loads(str(response.result_json))
            except Exception:
                parsed = {}
        if not isinstance(parsed, dict):
            parsed = {}
        return {"response": response, "result": parsed}, ""

    def _experiment_task_state_to_task_state(self, state: str) -> str:
        normalized = str(state or "").lower()
        if normalized in ("completed", "complete", "done", "succeeded"):
            return "DONE"
        if normalized in ("cancelled", "canceled"):
            return "CANCELED"
        if normalized in ("failed", "partial", "cancelled_partial"):
            return "FAILED"
        return "RUNNING"

    def _run_experiment_task(self, task_id: str, payload: dict) -> None:
        """Выполняет операцию эксперимента и опрашивает статус до терминального."""
        operation = str(payload.get("operation") or "")
        version = str(payload.get("version") or "1")
        request_payload = copy.deepcopy(payload.get("request") or {})
        request_payload["task_id"] = request_payload.get("task_id") or task_id
        command_payload = {"version": version, "request": request_payload}
        response, error = self._experiment_command(
            command_payload, task_id=task_id, operation=operation, timeout=30.0
        )
        if response is None:
            with self._lock:
                self._record_task_result_locked(
                    task_id,
                    state="FAILED",
                    code="EXPERIMENT_UNAVAILABLE",
                    message="Сервис экспериментов недоступен: " + str(error),
                    result={
                        "task_id": task_id,
                        "state": "failed",
                        "code": "EXPERIMENT_UNAVAILABLE",
                        "message": "Сервис экспериментов недоступен: " + str(error),
                        "operation": operation,
                    },
                )
            return
        rosponse = response["response"]
        result = response["result"]
        if not bool(rosponse.success):
            with self._lock:
                self._record_task_result_locked(
                    task_id,
                    state="FAILED",
                    code=str(rosponse.code or result.get("code") or "EXPERIMENT_FAILED"),
                    message=str(rosponse.message or result.get("message") or "Операция отклонена"),
                    result={
                        **result,
                        "task_id": task_id,
                        "state": "failed",
                        "code": str(rosponse.code or result.get("code") or "EXPERIMENT_FAILED"),
                        "message": str(rosponse.message or result.get("message") or "Операция отклонена"),
                    },
                )
            return
        experiment_id = str(result.get("experiment_id") or payload.get("experiment_id") or "")
        series_id = str(result.get("series_id") or payload.get("series_id") or "")
        active_series = str(payload.get("active_series_id") or series_id or "")
        with self._lock:
            link = self._experiment_task_links.setdefault(task_id, {})
            link.update(
                {
                    "experiment_id": experiment_id,
                    "series_id": series_id,
                    "active_series_id": active_series,
                    "state": "running",
                    "operation": operation,
                }
            )
            self._record_task_result_locked(
                task_id,
                state="RUNNING",
                code="RUNNING",
                message="Эксперимент выполняется Motion Manager",
                result={
                    **result,
                    "task_id": task_id,
                    "state": "running",
                    "experiment_id": experiment_id,
                    "series_id": series_id,
                    "active_series_id": active_series,
                },
            )
        # Для операций запуска/продолжения/повтора опрашиваем владельца до
        # терминального состояния и сохраняем все исходы пакета.
        poll_required = operation in ("start", "resume", "repeat") and bool(experiment_id)
        if not poll_required:
            final_state = "DONE" if result.get("state") not in ("failed",) else "FAILED"
            public_state = "succeeded" if final_state == "DONE" else "failed"
            with self._lock:
                self._record_task_result_locked(
                    task_id,
                    state=final_state,
                    code=str(result.get("code") or ("OK" if final_state == "DONE" else "EXPERIMENT_FAILED")),
                    message=str(result.get("message") or "Операция эксперимента выполнена"),
                    result={
                        **result,
                        "task_id": task_id,
                        "state": public_state,
                        "experiment_id": experiment_id,
                        "series_id": series_id,
                        "active_series_id": active_series,
                    },
                )
            return
        deadline = time.monotonic() + 6.0 * 3600.0
        while time.monotonic() < deadline:
            with self._lock:
                task_entry = self._tasks.get(task_id)
                cancel_requested = bool(task_entry is not None and task_entry.cancel_requested)
            if cancel_requested:
                cancel_payload = {
                    "version": version,
                    "request": {
                        "experiment_id": experiment_id,
                        "task_id": task_id,
                        "reason": "Отмена задачи эксперимента пользователем",
                        "executor_available": True,
                    },
                }
                self._experiment_command(
                    cancel_payload, task_id=task_id, operation="cancel", timeout=10.0
                )
            status_response, status_error = self._experiment_command(
                {"version": version, "request": {"experiment_id": experiment_id, "task_id": task_id}},
                task_id=task_id,
                operation="status",
                timeout=10.0,
            )
            if status_response is None:
                time.sleep(0.2)
                continue
            if status_response is not None and bool(status_response["response"].success):
                status_result = status_response["result"]
                current_state = str(status_result.get("state") or status_result.get("status") or "").lower()
                with self._lock:
                    self._record_task_result_locked(
                        task_id,
                        state="RUNNING",
                        code="RUNNING",
                        message="Эксперимент выполняется Motion Manager",
                        result={
                            **status_result,
                            "task_id": task_id,
                            "state": "running",
                            "experiment_id": experiment_id,
                            "series_id": series_id,
                            "active_series_id": active_series,
                        },
                    )
                if current_state in ("completed", "cancelled", "canceled", "failed", "partial"):
                    task_state = self._experiment_task_state_to_task_state(current_state)
                    public_state = {
                        "DONE": "succeeded", "CANCELED": "canceled", "FAILED": "failed", "RUNNING": "running"
                    }[task_state]
                    final_result = {
                        **status_result,
                        "task_id": task_id,
                        "state": public_state,
                        "experiment_id": experiment_id,
                        "series_id": series_id,
                        "active_series_id": active_series,
                        "outcomes": copy.deepcopy((status_result.get("progress") or {}).get("outcomes") or {}),
                    }
                    with self._lock:
                        self._record_task_result_locked(
                            task_id,
                            state=task_state,
                            code=(
                                "OK" if task_state == "DONE"
                                else ("CANCELED" if task_state == "CANCELED" else "EXPERIMENT_FAILED")
                            ),
                            message=str(status_result.get("message") or "Эксперимент завершён"),
                            result=final_result,
                        )
                    return
            time.sleep(0.25)
        with self._lock:
            self._record_task_result_locked(
                task_id,
                state="FAILED",
                code="EXPERIMENT_TIMEOUT",
                message="Опрос эксперимента превысил допустимое время",
                result={
                    "task_id": task_id,
                    "state": "failed",
                    "code": "EXPERIMENT_TIMEOUT",
                    "message": "Опрос эксперимента превысил допустимое время",
                    "experiment_id": experiment_id,
                    "series_id": series_id,
                },
            )

    def _restore_experiment_task_links(self, *, timeout: float = 0.5) -> None:
        """Восстанавливает связи task_id с экспериментом из журнала владельца."""
        if self._experiment_links_loaded:
            return
        command_request = ExperimentCommand.Request()
        command_request.operation = "list_tasks"
        command_request.version = "1"
        command_request.request_json = "{}"
        response, error = self._call_service_sync(
            self._experiment_command_client,
            command_request,
            timeout=float(timeout),
            service_name="/planning/experiment/command",
        )
        if error or response is None or not bool(getattr(response, "success", False)):
            return
        try:
            parsed = json.loads(str(response.result_json or "{}"))
        except Exception:
            return
        tasks = parsed.get("tasks") if isinstance(parsed, dict) else []
        with self._lock:
            for task in tasks or []:
                if not isinstance(task, dict):
                    continue
                task_id = str(task.get("task_id") or "")
                if not task_id or task_id in self._tasks:
                    continue
                kind = str(task.get("kind") or "experiment")
                if kind != "experiment":
                    continue
                mapping = {
                    "experiment_id": str(task.get("experiment_id") or ""),
                    "series_id": str(task.get("series_id") or ""),
                    "active_series_id": str(task.get("series_id") or ""),
                    "state": str(task.get("state") or "queued"),
                    "operation": "status",
                }
                self._experiment_task_links[task_id] = mapping
                task_msg = MotionTask()
                task_msg.task_id = task_id
                task_msg.source = "web"
                task_msg.mode = "experiment"
                task_msg.target_type = "experiment:restore"
                raw_state = str(task.get("state") or "queued").lower()
                if raw_state in ("succeeded", "completed"):
                    task_msg.state = "DONE"
                elif raw_state in ("canceled", "cancelled"):
                    task_msg.state = "CANCELED"
                elif raw_state in ("failed",):
                    task_msg.state = "FAILED"
                elif raw_state in ("running", "cancel_requested"):
                    task_msg.state = "FAILED" if raw_state != "running" else "RUNNING"
                else:
                    task_msg.state = "QUEUED"
                task_msg.code = str((task.get("result") or {}).get("code") or raw_state.upper())
                task_msg.message = str((task.get("result") or {}).get("message") or "Связь задачи восстановлена из журнала")
                task_msg.result_json = json.dumps(
                    _json_safe(task.get("result") or {}), ensure_ascii=False, sort_keys=True
                )
                now_msg = self._now_msg()
                task_msg.created_at = now_msg
                task_msg.updated_at = now_msg
                self._tasks[task_id] = task_msg
                self._task_order.append(task_id)
            self._experiment_links_loaded = True

    def _handle_get_task(self, request, response):
        """Обработчик /motion/task/get: состояние и результат задачи."""
        self._restore_experiment_task_links()
        task_id = str(request.task_id or "").strip()
        with self._lock:
            task = self._tasks.get(task_id)
            task_copy = copy.deepcopy(task) if task is not None else None
            response.status = self._build_status_locked()
            if task_copy is None:
                response.success = False
                response.code = "TASK_NOT_FOUND"
                response.message = f"Задача '{task_id}' не найдена у ROS-владельца"
                response.found = False
                return response
            response.found = True
            response.task = task_copy
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Задача '{task_id}' прочитана"
        return response

    def _cancel_motion_task_stop(self, task_id: str, reason: str) -> None:
        """Направляет отмену активной задачи в единый контролируемый останов."""
        self._request_stop(
            "stop",
            reason or f"Отмена задачи {task_id}: контролируемый останов",
            MotionCode.CANCELED,
        )

    def _handle_cancel_task(self, request, response):
        """Обработчик /motion/task/cancel: отмена через единый останов Motion Manager."""
        task_id = str(request.task_id or "").strip()
        reason = str(request.reason or "").strip() or (
            f"Отмена задачи {task_id} из REST API: контролируемый останов"
        )
        action = ""
        with self._lock:
            task = self._tasks.get(task_id)
            response.status = self._build_status_locked()
            if task is None:
                response.success = False
                response.code = "TASK_NOT_FOUND"
                response.message = f"Задача '{task_id}' не найдена у ROS-владельца"
                response.state = ""
                return response
            terminal = {
                "READY", "DONE", "FAILED", "CANCELED", "STOPPED", "REJECTED",
                "FAULT", "CANCEL_FAILED",
            }
            if task.state in terminal:
                response.success = False
                response.code = "TASK_NOT_ACTIVE"
                response.message = (
                    f"Задача '{task_id}' уже завершена (состояние {task.state})"
                )
                response.state = "canceled" if task.state == "CANCELED" else "failed"
                response.cancel_requested = bool(task.cancel_requested)
                response.stop_confirmed = bool(task.state == "CANCELED")
                response.task = copy.deepcopy(task)
                return response
            queued_only = task.state == "QUEUED" or (
                task_id in self._async_requests and task_id != self._task_id
            )
            if queued_only and task.mode != "benchmark":
                try:
                    self._async_queue.remove(task_id)
                except ValueError:
                    pass
                self._async_requests.pop(task_id, None)
                task.cancel_requested = True
                self._record_task_result_locked(
                    task_id,
                    state="CANCELED",
                    code=MotionCode.CANCELED,
                    message="Задача отменена до начала выполнения",
                    result={
                        "task_id": task_id,
                        "state": "canceled",
                        "code": MotionCode.CANCELED,
                        "message": "Задача отменена до начала выполнения",
                        "plan_id": str(task.plan_id or ""),
                        "trajectory_id": str(task.trajectory_id or ""),
                    },
                )
                response.success = True
                response.code = "CANCELED"
                response.message = "Задача отменена до начала выполнения"
                response.state = "canceled"
                response.cancel_requested = True
                response.stop_confirmed = True
                response.task = copy.deepcopy(task)
                return response
            if task.mode == "experiment":
                if task.cancel_requested:
                    response.success = True
                    response.code = "CANCEL_REQUESTED"
                    response.message = "Отмена эксперимента уже запрошена; ожидается подтверждение"
                    response.state = "cancel_requested"
                    response.cancel_requested = True
                    response.stop_confirmed = False
                    response.task = copy.deepcopy(task)
                    return response
                task.cancel_requested = True
                response.success = True
                response.code = "CANCEL_REQUESTED"
                response.message = "Запрос отмены эксперимента направлен владельцу архива"
                response.state = "cancel_requested"
                response.cancel_requested = True
                response.stop_confirmed = False
                response.task = copy.deepcopy(task)
                action = "experiment"
            elif task.mode == "benchmark":
                if task.cancel_requested:
                    response.success = True
                    response.code = "CANCEL_REQUESTED"
                    response.message = "Отмена серии уже направлена в планировщик"
                    response.state = "cancel_requested"
                    response.cancel_requested = True
                    response.stop_confirmed = False
                    response.task = copy.deepcopy(task)
                    return response
                task.cancel_requested = True
                response.success = True
                response.code = "CANCEL_REQUESTED"
                response.message = (
                    "Запрос отмены серии направлен в сервис сравнения планировщиков"
                )
                response.state = "cancel_requested"
                response.cancel_requested = True
                response.stop_confirmed = False
                response.task = copy.deepcopy(task)
                action = "benchmark"
            else:
                if task_id != self._task_id and self._state not in (
                    MotionState.PLANNING,
                    MotionState.EXECUTING,
                    MotionState.SERVO,
                    MotionState.STOPPING,
                ):
                    response.success = False
                    response.code = "TASK_NOT_ACTIVE"
                    response.message = (
                        f"Задача '{task_id}' не является активной задачей движения"
                    )
                    response.state = "failed"
                    response.task = copy.deepcopy(task)
                    return response
                already = bool(task.cancel_requested)
                task.cancel_requested = True
                if already and self._state == MotionState.STOPPING:
                    response.success = True
                    response.code = "CANCEL_REQUESTED"
                    response.message = "Отмена уже выполняется: ожидается подтверждение останова"
                    response.state = "stopping"
                    response.cancel_requested = True
                    response.stop_confirmed = bool(self._stop_confirmed)
                    response.task = copy.deepcopy(task)
                    return response
                response.success = True
                response.code = "CANCEL_REQUESTED"
                response.message = (
                    "Отмена задачи направлена в единый контролируемый останов Motion Manager"
                )
                response.state = "cancel_requested"
                response.cancel_requested = True
                response.stop_confirmed = False
                response.task = copy.deepcopy(task)
                action = "motion"
            stop_confirmed_now = bool(self._stop_confirmed)
        if action == "motion":
            threading.Thread(
                target=self._cancel_motion_task_stop,
                args=(task_id, reason),
                daemon=True,
                name=f"motion_cancel_{task_id}",
            ).start()
        elif action == "experiment":
            link = copy.deepcopy(self._experiment_task_links.get(task_id) or {})
            cancel_request = ExperimentCommand.Request()
            cancel_request.operation = "cancel"
            cancel_request.task_id = str(task_id)
            cancel_request.version = "1"
            cancel_request.request_json = json.dumps(
                _json_safe(
                    {
                        "experiment_id": str(link.get("experiment_id") or ""),
                        "task_id": str(task_id),
                        "reason": str(reason),
                        "executor_available": True,
                    }
                ),
                ensure_ascii=False,
                sort_keys=True,
            )
            cancel_response, cancel_error = self._call_service_sync(
                self._experiment_command_client,
                cancel_request,
                timeout=10.0,
                service_name="/planning/experiment/command",
            )
            parsed_cancel = {}
            if cancel_response is not None and getattr(cancel_response, "success", False):
                try:
                    parsed_cancel = json.loads(str(cancel_response.result_json or "{}"))
                except Exception:
                    parsed_cancel = {}
            if cancel_error or cancel_response is None or not bool(getattr(cancel_response, "success", False)):
                code = (
                    str(getattr(cancel_response, "code", "") or "")
                    if cancel_response is not None else ""
                ) or "EXPERIMENT_CANCEL_UNAVAILABLE"
                message = (
                    str(getattr(cancel_response, "message", "") or "")
                    if cancel_response is not None else ""
                ) or ("Владелец эксперимента недоступен для отмены: " + str(cancel_error))
                # Признак ожидающей отмены сохраняется; ложное подтверждение не выдаётся.
                response.success = False
                response.code = code
                response.message = message
                response.state = "cancel_requested"
                response.cancel_requested = True
                response.stop_confirmed = False
                response.task = copy.deepcopy(self._tasks.get(task_id)) if task_id in self._tasks else None
            else:
                confirmed = bool(
                    parsed_cancel.get("confirmed", parsed_cancel.get("stop_confirmed", False))
                )
                response.success = True
                response.code = str(cancel_response.code or "CANCEL_REQUESTED")
                response.message = str(cancel_response.message or "Запрос отмены эксперимента принят")
                response.state = "canceled" if confirmed else "cancel_requested"
                response.cancel_requested = True
                response.stop_confirmed = confirmed
                if task_id in self._tasks:
                    self._tasks[task_id].cancel_requested = True
                    response.task = copy.deepcopy(self._tasks[task_id])
                with self._lock:
                    self._record_task_result_locked(
                        task_id,
                        state="CANCELED" if confirmed else "RUNNING",
                        code=response.code,
                        message=response.message,
                        result={
                            **parsed_cancel,
                            "task_id": task_id,
                            "state": "canceled" if confirmed else "cancel_requested",
                            "stop_confirmed": confirmed,
                        },
                    )
        elif action == "benchmark":
            cancel_request = CancelPlannerBenchmark.Request()
            cancel_request.series_id = str(task_id)
            cancel_response, cancel_error = self._call_service_sync(
                self._benchmark_cancel_client,
                cancel_request,
                timeout=3.0,
                service_name="/planning/benchmark/cancel",
            )
            if cancel_error or cancel_response is None or not cancel_response.success:
                with self._lock:
                    task_entry = self._tasks.get(task_id)
                    if task_entry is not None:
                        task_entry.cancel_requested = False
                    response.success = False
                    response.code = (
                        cancel_response.code
                        if cancel_response is not None and cancel_response.code
                        else "BENCHMARK_CANCEL_UNAVAILABLE"
                    )
                    response.message = (
                        cancel_response.message
                        if cancel_response is not None and cancel_response.message
                        else "Не удалось направить отмену серии сравнения планировщиков"
                    )
                    response.state = "running"
                    response.cancel_requested = False
            else:
                response.stop_confirmed = stop_confirmed_now
        return response

    def _handle_submit_task(self, request, response):
        """Обработчик /motion/submit_task: постановка задачи движения в очередь."""
        result = self._enqueue_motion_request(request.request)
        response.success = bool(result.get("success"))
        response.code = str(result.get("code") or "")
        response.message = str(result.get("message") or "")
        response.task_id = str(result.get("task_id") or "")
        response.state = str(result.get("state") or "")
        return response

    def _handle_submit_parallel(self, request, response):
        """Обработчик /motion/submit_parallel: асинхронные кандидаты планировщиков."""
        planners = [str(item).strip() for item in request.planners]
        response.success = False
        response.task_id = ""
        response.state = ""
        if not planners:
            response.code = "PLANNER_SELECTION_REQUIRED"
            response.message = "Не выбран ни один планировщик для параллельного планирования"
            return response
        if any(item.lower() == "auto" for item in planners):
            response.code = "PLANNER_NOT_FOUND"
            response.message = "Автоматический выбор планировщика 'auto' запрещён"
            return response
        if len(set(planners)) != len(planners):
            response.code = "DUPLICATE_PLANNER"
            response.message = "Список планировщиков содержит дубликаты; укажите каждого один раз"
            return response
        goal_type = str(request.goal.type or "").strip().lower()
        if goal_type not in ("joints", "pose", "named", "cartesian_path", "sequence"):
            response.code = "INVALID_GOAL_TYPE"
            response.message = (
                f"Неизвестный тип цели параллельного планирования: '{request.goal.type}'"
            )
            return response
        payload = {
            "planners": planners,
            "timeouts": [float(item) for item in request.timeouts],
            "goal": copy.deepcopy(request.goal),
            "has_start_state": bool(request.has_start_state),
            "start_state": copy.deepcopy(request.start_state),
            "expected_revision": int(request.expected_revision),
            "expected_epoch": int(request.expected_epoch),
            "smooth_ruckig": bool(request.smooth_ruckig),
            "timeout": float(request.timeout),
        }
        with self._async_condition:
            if self._state == MotionState.FAULT:
                response.code = "FAULT_STATE"
                response.message = "Motion Manager в состоянии FAULT: выполните reset_fault"
                return response
            task_id = self._create_task_locked(
                mode="parallel",
                source="web",
                target_type="parallel",
                state="QUEUED",
            )
            self._record_task_result_locked(
                task_id,
                state="QUEUED",
                code="QUEUED",
                message="Задача параллельного планирования поставлена в очередь",
                result={
                    "task_id": task_id,
                    "state": "queued",
                    "code": "QUEUED",
                    "message": "Задача параллельного планирования поставлена в очередь",
                },
            )
            self._async_requests[task_id] = ("parallel", payload)
            self._async_queue.append(task_id)
            self._ensure_async_worker_locked()
            self._async_condition.notify_all()
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Задача параллельного планирования {task_id} поставлена в очередь"
        response.task_id = task_id
        response.state = "queued"
        return response

    def _handle_submit_benchmark(self, request, response):
        """Обработчик /motion/submit_benchmark: асинхронная серия сравнения."""
        planners = [str(item).strip() for item in request.planners]
        response.success = False
        response.task_id = ""
        response.state = ""
        if not planners:
            response.code = "PLANNER_SELECTION_REQUIRED"
            response.message = "Не выбран ни один планировщик для сравнения"
            return response
        if any(item.lower() == "auto" for item in planners):
            response.code = "PLANNER_NOT_FOUND"
            response.message = "Автоматический выбор планировщика 'auto' запрещён"
            return response
        if len(set(planners)) != len(planners):
            response.code = "DUPLICATE_PLANNER"
            response.message = "Список планировщиков содержит дубликаты; укажите каждого один раз"
            return response
        goal_type = str(request.goal.type or "").strip().lower()
        if goal_type not in ("joints", "pose", "named"):
            response.code = "INVALID_GOAL_TYPE"
            response.message = (
                "Сравнение планировщиков поддерживает цели joints, pose и named"
            )
            return response
        payload = {
            "planners": planners,
            "series_id": str(request.series_id or ""),
            "goal": copy.deepcopy(request.goal),
            "has_start_state": bool(request.has_start_state),
            "start_state": copy.deepcopy(request.start_state),
            "expected_revision": int(request.expected_revision),
            "expected_epoch": int(request.expected_epoch),
            "repeats": int(request.repeats),
            "timeout": float(request.timeout),
        }
        with self._async_condition:
            if self._state == MotionState.FAULT:
                response.code = "FAULT_STATE"
                response.message = "Motion Manager в состоянии FAULT: выполните reset_fault"
                return response
            task_id = self._create_task_locked(
                mode="benchmark",
                source="web",
                target_type="benchmark",
                state="QUEUED",
            )
            payload["series_id"] = payload["series_id"] or task_id
            self._record_task_result_locked(
                task_id,
                state="QUEUED",
                code="QUEUED",
                message="Задача сравнения планировщиков поставлена в очередь",
                result={
                    "task_id": task_id,
                    "state": "queued",
                    "code": "QUEUED",
                    "message": "Задача сравнения планировщиков поставлена в очередь",
                    "series_id": payload["series_id"],
                },
            )
            self._async_requests[task_id] = ("benchmark", payload)
            self._async_queue.append(task_id)
            self._ensure_async_worker_locked()
            self._async_condition.notify_all()
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Задача сравнения планировщиков {task_id} поставлена в очередь"
        response.task_id = task_id
        response.state = "queued"
        return response

    def _handle_execute_trajectory_task(self, request, response):
        """Обработчик /motion/trajectories/execute_task: асинхронное исполнение версии."""
        trajectory_id = str(request.trajectory_id or "").strip()
        mode = str(request.mode or "plan_and_execute").strip().lower()
        source = str(request.source or "web:trajectory").strip() or "web:trajectory"
        response.success = False
        response.task_id = ""
        response.plan_id = ""
        response.state = self._state
        response.trajectory_id = trajectory_id
        if mode not in ("plan_only", "plan_and_execute"):
            response.code = MotionCode.INVALID_MODE
            response.message = (
                f"Неизвестный режим исполнения '{request.mode}': "
                "допустимы plan_only и plan_and_execute"
            )
            return response
        with self._lock:
            record = self._trajectories.get(trajectory_id)
            record_copy = copy.deepcopy(record) if record is not None else None
        if record_copy is None:
            response.code = "TRAJECTORY_NOT_FOUND"
            response.message = (
                f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
            )
            return response
        if bool(request.authorize):
            auth_request = AuthorizeTrajectory.Request()
            auth_request.trajectory_id = trajectory_id
            auth_request.source = source
            auth_response = AuthorizeTrajectory.Response()
            self._handle_authorize_trajectory(auth_request, auth_response)
            if not auth_response.success:
                response.code = str(auth_response.code)
                response.message = str(auth_response.message)
                response.state = self._state
                return response
            with self._lock:
                record_now = self._trajectories.get(trajectory_id)
                if record_now is not None:
                    record_copy = copy.deepcopy(record_now)
        if not record_copy.execution_authorized:
            response.code = "EXECUTION_NOT_AUTHORIZED"
            response.message = (
                f"Версия траектории '{trajectory_id}' не имеет разрешения на исполнение: "
                "сначала выполните проверку этой версии"
            )
            return response
        ok, code, message, snapshot = self._trajectory_recheck(record_copy)
        if not ok:
            self._note_trajectory_failure(trajectory_id, code, message)
            response.code = code
            response.message = message
            response.state = self._state
            return response
        motion = MotionRequest()
        motion.mode = "plan_only" if mode == "plan_only" else "plan_and_execute"
        motion.source = source
        motion.expected_revision = int(snapshot.revision)
        motion.expected_epoch = int(snapshot.epoch)
        goal = MotionGoal()
        goal.type = "trajectory"
        try:
            goal.trajectory = trajectory_store.to_robot_trajectory(
                trajectory_store.record_to_data(record_copy)
            )
        except Exception as exc:
            response.code = "INVALID_TRAJECTORY"
            response.message = f"Не удалось подготовить траекторию к исполнению: {exc}"
            return response
        motion.goal = goal
        outcome = self._enqueue_motion_request(motion, trajectory_id=trajectory_id)
        if outcome.get("success"):
            task_id = str(outcome.get("task_id") or "")
            response.success = True
            response.code = str(outcome.get("code") or MotionCode.OK)
            response.message = str(outcome.get("message") or "")
            response.task_id = task_id
            response.state = str(outcome.get("state") or "queued")
        else:
            response.success = False
            response.code = str(outcome.get("code") or MotionCode.INVALID_REQUEST)
            response.message = str(outcome.get("message") or "")
            response.state = str(outcome.get("state") or self._state)
        return response

    def _handle_get_controllers(self, request, response):
        """Обработчик /motion/controllers: контроллеры привода в домене привода."""
        response.success = False
        response.code = MotionCode.DRIVER_UNAVAILABLE
        response.message = "Внутренний шлюз привода недоступен"
        gateway = self._gateway
        if gateway is None:
            return response
        items, code, message = gateway.list_controllers()
        response.names = [name for name, _state, _kind in items]
        response.states = [state for _name, state, _kind in items]
        response.types = [kind for _name, _state, kind in items]
        response.code = code
        response.message = message
        response.success = code == MotionCode.OK
        return response

    # ------------------------------------------------------------------
    # Планирование и единый запрос движения
    # ------------------------------------------------------------------

    def _build_planning_goal_from_motion(self, request: MotionRequest):
        """Преобразует MotionGoal в PlanningGoal; возвращает (goal, code, message)."""
        goal = request.goal
        goal_type = str(goal.type or "").strip().lower()
        planning_goal = PlanningGoal()
        if goal_type == "joints":
            planning_goal.type = "joints"
            joints = [float(v) for v in goal.joints]
            if len(joints) != 7 or not all(math.isfinite(v) for v in joints):
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    "Для суставной цели требуется семь конечных положений суставов",
                )
            planning_goal.joints = joints
        elif goal_type == "pose":
            pose = copy.deepcopy(goal.pose)
            if not pose.header.frame_id:
                pose.header.frame_id = self._default_frame
            for value in (
                pose.pose.position.x,
                pose.pose.position.y,
                pose.pose.position.z,
                pose.pose.orientation.x,
                pose.pose.orientation.y,
                pose.pose.orientation.z,
                pose.pose.orientation.w,
            ):
                if not math.isfinite(float(value)):
                    return None, MotionCode.INVALID_REQUEST, "Поза цели содержит нечисловое значение"
            norm = math.sqrt(
                sum(
                    float(v) ** 2
                    for v in (
                        pose.pose.orientation.x,
                        pose.pose.orientation.y,
                        pose.pose.orientation.z,
                        pose.pose.orientation.w,
                    )
                )
            )
            if norm < 1e-9:
                return None, MotionCode.INVALID_REQUEST, "Кватернион позы цели имеет нулевую длину"
            planning_goal.type = "pose"
            planning_goal.pose = pose
            planning_goal.has_center = bool(getattr(goal, "has_center", False))
            if planning_goal.has_center:
                planning_goal.center = copy.deepcopy(goal.center)
                if not planning_goal.center.header.frame_id:
                    planning_goal.center.header.frame_id = pose.header.frame_id
            planning_goal.has_intermediate = bool(
                getattr(goal, "has_intermediate", False)
            )
            if planning_goal.has_intermediate:
                planning_goal.intermediate = copy.deepcopy(goal.intermediate)
                if not planning_goal.intermediate.header.frame_id:
                    planning_goal.intermediate.header.frame_id = pose.header.frame_id
        elif goal_type == "relative":
            current_q = self.current_joints()
            if current_q is None:
                return (
                    None,
                    MotionCode.ROBOT_STATE_UNAVAILABLE,
                    "Состояние суставов недоступно для расчёта относительной цели",
                )
            infos = __import__("iiwa_msgs.srv", fromlist=["ComputeFK"]).ComputeFK
            fk_request = infos.Request()
            fk_request.joint_positions = [float(v) for v in current_q]
            fk_request.link_name = self._pose_link
            fk_request.frame_id = self._planning_frame
            fk_request.check_collisions = False
            fk_response, fk_error = self._call_service_sync(
                self._fk_client, fk_request, 8.0, "/planning/forward_kinematics"
            )
            if fk_error or fk_response is None or not fk_response.success:
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    "Не удалось получить текущую позу TCP для относительной цели: "
                    + (fk_error or (fk_response.message if fk_response else "нет ответа")),
                )
            current_matrix = _pose_msg_to_matrix(fk_response.pose.pose)
            delta = copy.deepcopy(goal.relative_pose)
            delta_frame = str(delta.header.frame_id or "").strip()
            delta_pose = delta.pose
            if not all(
                math.isfinite(float(v))
                for v in (
                    delta_pose.position.x,
                    delta_pose.position.y,
                    delta_pose.position.z,
                    delta_pose.orientation.x,
                    delta_pose.orientation.y,
                    delta_pose.orientation.z,
                    delta_pose.orientation.w,
                )
            ):
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    "Относительное смещение содержит нечисловое значение",
                )
            delta_matrix = _pose_msg_to_matrix(delta_pose)
            if delta_frame in ("", "world", self._planning_frame, "tcp", self._pose_link, self._default_frame):
                target_matrix = _compose_pose_matrix(current_matrix, delta_matrix)
            else:
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    (
                        f"Относительная цель поддерживает кадры world, tcp и {self._default_frame}, "
                        f"получено '{delta_frame}'"
                    ),
                )
            planning_goal.type = "pose"
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = self._planning_frame
            pose_stamped.pose = _matrix_to_pose_msg(target_matrix)
            planning_goal.pose = pose_stamped
        elif goal_type == "named":
            planning_goal.type = "named"
            name = str(goal.named_target or "").strip()
            if not name:
                return None, MotionCode.INVALID_REQUEST, "Не указано имя именованной цели"
            planning_goal.named_target = name
        elif goal_type == "sequence":
            planning_goal.type = "sequence"
            planning_goal.segments = copy.deepcopy(goal.segments)
            if not planning_goal.segments:
                return None, MotionCode.INVALID_REQUEST, "Последовательность не содержит сегментов"
        elif goal_type == "cartesian_path":
            planning_goal.type = "cartesian_path"
            planning_goal.cartesian_poses = copy.deepcopy(goal.cartesian_poses)
            if not planning_goal.cartesian_poses:
                return None, MotionCode.INVALID_REQUEST, "Cartesian Path не содержит точек"
        else:
            return None, MotionCode.INVALID_REQUEST, (
                f"Неизвестный тип цели Motion Manager: '{goal.type}'"
            )
        speed = float(request.speed or 0.0)
        accel = float(request.accel_scale or 0.0)
        if speed < 0.0 or speed > 1.0 or not math.isfinite(speed):
            return (
                None,
                MotionCode.INVALID_REQUEST,
                f"Масштаб скорости должен быть в диапазоне (0, 1], получено {speed}",
            )
        if accel < 0.0 or accel > 1.0 or not math.isfinite(accel):
            return (
                None,
                MotionCode.INVALID_REQUEST,
                f"Масштаб ускорения должен быть в диапазоне (0, 1], получено {accel}",
            )
        planning_goal.velocity_scaling = float(speed)
        planning_goal.acceleration_scaling = float(accel if accel > 0.0 else speed)
        planning_goal.planning_time = float(request.planning_time or 0.0)
        planning_goal.avoid_collisions = True
        return planning_goal, MotionCode.OK, ""

    def _plan_request(self, request: MotionRequest, task_id: str):
        """Планирует движение через /planning/plan и возвращает результат."""
        goal_type = str(request.goal.type or "").strip().lower()
        trajectory = None
        if goal_type == "trajectory":
            if len(request.goal.trajectory.joint_trajectory.points) < 2:
                return (
                    None,
                    MotionCode.INVALID_PLAN,
                    "Траектория должна содержать минимум две точки: начальную и целевую",
                    None,
                    None,
                    None,
                    None,
                )
            ok, code, message, _rows = self._validate_trajectory(request.goal.trajectory)
            if not ok:
                return None, MotionCode.INVALID_REQUEST, message, None, None, None, None
            trajectory = copy.deepcopy(request.goal.trajectory)
            candidate = PlanCandidate()
            candidate.success = True
            candidate.code = MotionCode.OK
            candidate.message = "Траектория принята Motion Manager"
            candidate.cartesian_fraction = 1.0
        else:
            planning_goal, code, message = self._build_planning_goal_from_motion(request)
            if planning_goal is None:
                return None, code, message, None, None, None, None
            plan_request = PlanRequest()
            plan_request.pipeline = str(request.pipeline or "")
            plan_request.planner_id = str(request.planner_id or "")
            plan_request.goal = planning_goal
            plan_request.has_start_state = bool(request.has_start_state)
            if request.has_start_state:
                plan_request.start_state = request.start_state
            plan_request.expected_revision = int(request.expected_revision)
            plan_request.expected_epoch = int(request.expected_epoch)
            plan_request.smooth_ruckig = bool(request.smooth_ruckig)
            plan_request.timeout = float(request.timeout or 0.0)
            timeout = float(request.timeout or 0.0)
            if timeout <= 0.0:
                timeout = 15.0
            service_request = PlanMotion.Request()
            service_request.request = plan_request
            response, error = self._call_service_sync(
                self._plan_client,
                service_request,
                timeout=timeout,
                service_name="/planning/plan",
            )
            if error or response is None:
                return (
                    None,
                    MotionCode.PLANNING_FAILED,
                    "Сервис планирования недоступен: " + (error or "нет ответа"),
                    None,
                    None,
                    None,
                    None,
                )
            candidate = response.candidate
            if not response.success or not candidate.success:
                code = candidate.code if not candidate.success and candidate.code else response.code
                message = (
                    candidate.message
                    if not candidate.success and candidate.message
                    else response.message
                )
                if not code:
                    code = MotionCode.PLANNING_FAILED
                return (
                    None,
                    code,
                    message or "Планирование не выполнено",
                    candidate,
                    None,
                    None,
                    None,
                )
            trajectory = candidate.trajectory
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            return (
                None,
                snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE,
                "Не удалось получить снимок сцены для плана: "
                + (snapshot_error or "нет ответа"),
                candidate,
                None,
                None,
                None,
            )
        revision = int(snapshot.revision)
        epoch = int(snapshot.epoch)
        expected_revision = int(getattr(request, "expected_revision", 0) or 0)
        expected_epoch = int(getattr(request, "expected_epoch", 0) or 0)
        if expected_epoch and expected_epoch != epoch:
            return (
                None,
                MotionCode.STALE_PLAN_EPOCH,
                f"Ожидаемая эпоха мира {expected_epoch} не совпадает с текущей {epoch}: "
                "мир изменился, план не сохранён",
                candidate,
                None,
                None,
                None,
            )
        if expected_revision and expected_revision != revision:
            return (
                None,
                MotionCode.STALE_PLAN_SCENE,
                f"Ожидаемая ревизия сцены {expected_revision} не совпадает с текущей {revision}: "
                "сцена изменилась, план не сохранён",
                candidate,
                None,
                None,
                None,
            )
        if goal_type != "trajectory":
            if (
                int(getattr(candidate, "revision", 0) or 0) != revision
                or int(getattr(candidate, "epoch", 0) or 0) != epoch
            ):
                return (
                    None,
                    MotionCode.SCENE_STALE,
                    "Планировщик вернул результат без подтверждённой пары версий сцены "
                    f"(получено {int(getattr(candidate, 'revision', 0) or 0)}/"
                    f"{int(getattr(candidate, 'epoch', 0) or 0)}, требуется "
                    f"{revision}/{epoch}): план не сохранён",
                    candidate,
                    None,
                    None,
                    None,
                )
        ok, code, message, rows = self._validate_trajectory(trajectory)
        if not ok:
            return None, code, message, candidate, None, None, None
        if goal_type != "trajectory" and len(trajectory.joint_trajectory.points) == 1:
            # План из одной точки означает совпадение цели со стартом: добавляем
            # удерживающую вторую точку, чтобы контроллер получил корректную цель.
            first = copy.deepcopy(trajectory.joint_trajectory.points[0])
            first.velocities = [0.0] * 7
            first.accelerations = [0.0] * 7
            first.time_from_start.sec = 0
            first.time_from_start.nanosec = 0
            hold = copy.deepcopy(first)
            hold.time_from_start.sec = 0
            hold.time_from_start.nanosec = 100_000_000
            trajectory = copy.deepcopy(trajectory)
            trajectory.joint_trajectory.points = [first, hold]
            if candidate is not None:
                candidate.trajectory = copy.deepcopy(trajectory)
            rows = [list(rows[0]), list(rows[0])] if rows else rows
        if goal_type == "trajectory":
            spatial_ok, spatial_code, spatial_message, _index = (
                self._validate_trajectory_message_spatial(trajectory, snapshot)
            )
            if not spatial_ok:
                if isinstance(candidate, PlanCandidate):
                    candidate.success = False
                    candidate.code = spatial_code
                    candidate.message = spatial_message
                return (
                    None,
                    spatial_code,
                    spatial_message,
                    candidate,
                    None,
                    None,
                    None,
                )
            if isinstance(candidate, PlanCandidate):
                candidate.revision = revision
                candidate.epoch = epoch
        start_joints = rows[0] if rows else (self.current_joints() or [0.0] * 7)
        if request.has_start_state:
            try:
                names = list(request.start_state.joint_state.name)
                positions = list(request.start_state.joint_state.position)
                mapping = {str(n): float(v) for n, v in zip(names, positions)}
                if all(name in mapping for name in _JOINT_NAMES):
                    start_joints = [mapping[name] for name in _JOINT_NAMES]
            except Exception:
                pass
        return (
            candidate,
            MotionCode.OK,
            "План построен",
            trajectory,
            start_joints,
            snapshot,
            rows,
        )

    def _reject_result(self, code: str, message: str, state: str, **extra) -> dict:
        """Формирует словарь отказа единого запроса движения."""
        self._recent_rejection = {"code": code, "message": message}
        result = {
            "success": False,
            "code": code,
            "message": message,
            "state": state,
            "task_id": extra.get("task_id", ""),
            "plan_id": extra.get("plan_id", ""),
            "candidate": PlanCandidate(),
            "plan": PlanRecord(),
        }
        return result

    def _submit_request(self, request: MotionRequest, existing_task_id: Optional[str] = None) -> dict:
        """Общая реализация режимов plan_only/plan_and_execute/execute."""
        mode = str(request.mode or "").strip().lower()

        def reject_request(code: str, message: str, state: str, **extra):
            result = self._reject_result(code, message, state, **extra)
            if existing_task_id:
                tid = str(extra.get("task_id") or existing_task_id)
                result["task_id"] = tid
                with self._lock:
                    self._record_task_result_locked(
                        existing_task_id,
                        state="FAILED",
                        code=str(code),
                        message=str(message),
                        plan_id=str(extra.get("plan_id") or "") or None,
                        result={
                            "task_id": tid,
                            "state": "failed",
                            "code": str(code),
                            "message": str(message),
                        },
                    )
            return result

        if mode not in ("plan_only", "plan_and_execute", "execute"):
            return reject_request(
                MotionCode.INVALID_MODE,
                (
                    f"Неизвестный режим исполнения '{request.mode}': "
                    "допустимы plan_only, plan_and_execute и execute"
                ),
                self._state,
            )
        if mode == "execute":
            if existing_task_id:
                result = self._execute_stored_request(request)
                if existing_task_id:
                    result["task_id"] = existing_task_id
                    with self._lock:
                        if str(result.get("code")) == MotionCode.OK or result.get("success"):
                            pass
                return result
            return self._execute_stored_request(request)
        source = str(request.source or "ros").strip() or "ros"
        goal_type = str(request.goal.type or "target").strip().lower() or "target"
        with self._lock:
            locked_now = bool(self._locked or self._state == MotionState.LOCKED)
        if locked_now and mode == "plan_only":
            return self._plan_only_while_locked(
                request, source, goal_type, existing_task_id=existing_task_id
            )
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                return reject_request(
                    MotionCode.MOTION_LOCKED,
                    "Движение заблокировано Motion Manager: выполните unlock",
                    self._state,
                )
            if self._state == MotionState.FAULT:
                return reject_request(
                    "FAULT_STATE",
                    "Motion Manager в состоянии FAULT: выполните reset_fault",
                    self._state,
                )
            if self._state in (
                MotionState.PLANNING,
                MotionState.EXECUTING,
                MotionState.SERVO,
                MotionState.STOPPING,
            ):
                code = (
                    MotionCode.OWNERSHIP_CONFLICT
                    if self._state in (MotionState.EXECUTING, MotionState.SERVO)
                    else MotionCode.MOTION_BUSY
                )
                message = (
                    "Конфликт владения движением: движется задача "
                    f"'{self._task_id}' (состояние {self._state}, режим {self._mode}); "
                    "запрос отклонён без отложенного запуска"
                )
                return reject_request(code, message, self._state)
            previous_state = self._state
            if existing_task_id and existing_task_id in self._tasks:
                task_id = existing_task_id
                self._record_task_result_locked(
                    task_id,
                    state=MotionState.PLANNING,
                    code="PLANNING",
                    message=f"Планирование задачи {task_id} целью '{goal_type}'",
                    plan_id="",
                )
            else:
                task_id = self._create_task_locked(
                    mode=mode, source=source, target_type=goal_type, state=MotionState.PLANNING
                )
            self._task_id = task_id
            self._state = MotionState.PLANNING
            self._owner = task_id
            self._source = source
            self._mode = mode
            self._plan_id = ""
            self._code = "PLANNING"
            self._message = f"Планирование задачи {task_id} целью '{goal_type}'"
            self._recent_rejection = {"code": "", "message": ""}
            self._execution_cancel.clear()
            transaction_epoch = int(self._motion_epoch)
        self._publish_status()

        candidate, code, message, trajectory, start_joints, snapshot, rows = self._plan_request(
            request, task_id
        )
        if candidate is None or code != MotionCode.OK:
            with self._lock:
                target_state = (
                    previous_state
                    if previous_state in (MotionState.IDLE, MotionState.READY)
                    else MotionState.IDLE
                )
                self._state = target_state
                self._code = code
                self._message = message
                self._owner = ""
                self._source = ""
                self._record_task_result_locked(
                    task_id, state="FAILED", code=code, message=message,
                    result={
                        "task_id": task_id, "state": "failed",
                        "code": code, "message": message,
                    },
                )
            self._publish_status()
            return {
                "success": False,
                "code": code,
                "message": message,
                "state": self._state,
                "task_id": task_id,
                "plan_id": "",
                "trajectory_id": "",
                "candidate": candidate or PlanCandidate(),
                "plan": PlanRecord(),
            }

        plan = PlanRecord()
        plan.plan_id = self._new_plan_id()
        plan.task_id = task_id
        plan.mode = mode
        plan.source = source
        plan.created_at = self._now_msg()
        plan.start_joints = [float(v) for v in start_joints]
        plan.revision = int(snapshot.revision)
        plan.epoch = int(snapshot.epoch)
        tool = self._compute_tool_fingerprint()
        plan.tool_fingerprint = tool["fingerprint"]
        plan.tool_name = tool["tool_name"]
        plan.valid = True
        plan.code = MotionCode.OK
        plan.message = "План проверен и сохранён Motion Manager"
        plan.trajectory = copy.deepcopy(trajectory)
        plan.scene_snapshot = copy.deepcopy(snapshot.scene)
        with self._lock:
            self._plans[plan.plan_id] = copy.deepcopy(plan)
            self._plan_order.append(plan.plan_id)
            self._plan_id = plan.plan_id
            # План сохранён, но задача plan_and_execute ещё не завершена:
            # оставляем состояние PLANNING/running до перехода в EXECUTING,
            # иначе публичный контракт успевает показать READY→succeeded
            # до реального исполнения (гонка с ожиданием задачи).
            self._update_task_locked(task_id, plan_id=plan.plan_id)
        with self._lock:
            existing_task = self._tasks.get(task_id)
            existing_trajectory_id = (
                str(existing_task.trajectory_id) if existing_task is not None else ""
            )
        if goal_type == "trajectory":
            plan_trajectory_id = existing_trajectory_id
        else:
            plan_trajectory_id = self._store_planning_trajectory(
                plan, trajectory, snapshot, format_name="plan",
                message="Траектория сохранена по результату планирования Motion Manager",
            )
        if plan_trajectory_id:
            with self._lock:
                self._record_task_result_locked(task_id, trajectory_id=plan_trajectory_id)
        if mode == "plan_only":
            with self._lock:
                self._state = MotionState.READY
                self._owner = task_id
                self._code = MotionCode.OK
                self._message = (
                    f"План {plan.plan_id} сохранён (plan_only); "
                    "команды приводу не отправлялись"
                )
                self._record_task_result_locked(
                    task_id,
                    state=MotionState.READY,
                    plan_id=plan.plan_id,
                    trajectory_id=plan_trajectory_id,
                    code=MotionCode.OK,
                    message=self._message,
                    result={
                        "task_id": task_id,
                        "state": "succeeded",
                        "code": MotionCode.OK,
                        "message": self._message,
                        "plan_id": plan.plan_id,
                        "trajectory_id": plan_trajectory_id,
                        "target_type": goal_type,
                        "mode": "plan_only",
                    },
                )
            self._publish_status()
            return {
                "success": True,
                "code": MotionCode.OK,
                "message": self._message,
                "state": MotionState.READY,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "trajectory_id": plan_trajectory_id,
                "candidate": candidate,
                "plan": plan,
            }

        admit_ok, admit_code, admit_message, admission_token = (
            self._admit_plan_execution(plan, task_id)
        )
        if not admit_ok:
            with self._lock:
                if self._state == MotionState.PLANNING and self._owner == task_id:
                    self._state = (
                        previous_state
                        if previous_state in (MotionState.IDLE, MotionState.READY)
                        else MotionState.IDLE
                    )
                    self._owner = ""
                    self._source = ""
                    self._code = admit_code
                    self._message = admit_message
                    self._record_task_result_locked(
                        task_id,
                        state="FAILED",
                        code=admit_code,
                        message=admit_message,
                        plan_id=plan.plan_id,
                        trajectory_id=plan_trajectory_id,
                        result={
                            "task_id": task_id,
                            "state": "failed",
                            "code": admit_code,
                            "message": admit_message,
                            "plan_id": plan.plan_id,
                            "trajectory_id": plan_trajectory_id,
                        },
                    )
            self._publish_status()
            return {
                "success": False,
                "code": admit_code,
                "message": admit_message,
                "state": self._state,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "trajectory_id": plan_trajectory_id,
                "candidate": candidate,
                "plan": plan,
            }
        with self._lock:
            if (
                self._state != MotionState.PLANNING
                or self._owner != task_id
                or int(self._motion_epoch) != transaction_epoch
            ):
                self._release_motion_admission(admission_token)
                return self._reject_result(
                    MotionCode.STOPPED,
                    "Планирование завершено после останова или смены эпохи движения",
                    self._state,
                    task_id=task_id,
                    plan_id=plan.plan_id,
                )
            self._state = MotionState.EXECUTING
            self._owner = task_id
            self._source = source
            self._mode = mode
            self._plan_id = plan.plan_id
            self._code = "EXECUTING"
            self._message = f"Исполнение плана {plan.plan_id} (задача {task_id})"
            self._record_task_result_locked(
                task_id,
                state=MotionState.EXECUTING,
                plan_id=plan.plan_id,
                trajectory_id=plan_trajectory_id,
                code="EXECUTING",
                message=self._message,
                result={
                    "task_id": task_id,
                    "state": "running",
                    "code": "EXECUTING",
                    "message": self._message,
                    "plan_id": plan.plan_id,
                    "trajectory_id": plan_trajectory_id,
                    "target_type": goal_type,
                    "mode": mode,
                },
            )
        self._publish_status()
        return self._run_plan(
            plan, task_id, mode, source, candidate, admission_token=admission_token
        )

    def _plan_only_while_locked(
        self,
        request: MotionRequest,
        source: str,
        goal_type: str,
        existing_task_id: Optional[str] = None,
    ) -> dict:
        """Планирует без движения в LOCKED, не снимая блокировку и не меняя состояние."""
        with self._lock:
            if not (self._locked or self._state == MotionState.LOCKED):
                return self._reject_result(
                    MotionCode.MOTION_LOCKED,
                    "Движение заблокировано Motion Manager: выполните unlock",
                    self._state,
                )
            if existing_task_id and existing_task_id in self._tasks:
                task_id = existing_task_id
                self._record_task_result_locked(
                    task_id,
                    state=MotionState.PLANNING,
                    code="PLANNING",
                    message=f"Планирование задачи {task_id} целью '{goal_type}'",
                )
            else:
                task_id = self._create_task_locked(
                    mode="plan_only",
                    source=source,
                    target_type=goal_type,
                    state=MotionState.PLANNING,
                )
            previous_task = self._task_id
            previous_code = self._code
            previous_message = self._message
            self._code = "LOCKED"
            self._message = (
                "Планирование plan_only в состоянии LOCKED: команды приводу не отправляются"
            )
        self._publish_status()
        candidate, code, message, trajectory, start_joints, snapshot, rows = self._plan_request(
            request, task_id
        )
        if candidate is None or code != MotionCode.OK:
            with self._lock:
                self._task_id = previous_task
                self._code = previous_code
                self._message = previous_message
                self._record_task_result_locked(
                    task_id, state="FAILED", code=code, message=message,
                    result={
                        "task_id": task_id, "state": "failed",
                        "code": code, "message": message,
                    },
                )
            self._publish_status()
            return {
                "success": False,
                "code": code,
                "message": message,
                "state": self._state,
                "task_id": task_id,
                "plan_id": "",
                "trajectory_id": "",
                "candidate": candidate or PlanCandidate(),
                "plan": PlanRecord(),
            }
        plan = PlanRecord()
        plan.plan_id = self._new_plan_id()
        plan.task_id = task_id
        plan.mode = "plan_only"
        plan.source = source
        plan.created_at = self._now_msg()
        plan.start_joints = [float(v) for v in start_joints]
        plan.revision = int(snapshot.revision)
        plan.epoch = int(snapshot.epoch)
        tool = self._compute_tool_fingerprint()
        plan.tool_fingerprint = tool["fingerprint"]
        plan.tool_name = tool["tool_name"]
        plan.valid = True
        plan.code = MotionCode.OK
        plan.message = "План проверен и сохранён Motion Manager без исполнения"
        plan.trajectory = copy.deepcopy(trajectory)
        plan.scene_snapshot = copy.deepcopy(snapshot.scene)
        plan_trajectory_id = self._store_planning_trajectory(
            plan, trajectory, snapshot, format_name="plan",
            message="Траектория сохранена по результату планирования Motion Manager",
        )
        with self._lock:
            self._plans[plan.plan_id] = copy.deepcopy(plan)
            self._plan_order.append(plan.plan_id)
            self._plan_id = plan.plan_id
            self._task_id = previous_task
            self._code = "LOCKED"
            self._message = (
                f"План {plan.plan_id} сохранён (plan_only) в состоянии LOCKED; "
                "команды приводу не отправлялись, блокировка сохранена"
            )
            self._record_task_result_locked(
                task_id,
                state=MotionState.READY,
                plan_id=plan.plan_id,
                trajectory_id=plan_trajectory_id,
                code=MotionCode.OK,
                message=self._message,
                result={
                    "task_id": task_id,
                    "state": "succeeded",
                    "code": MotionCode.OK,
                    "message": self._message,
                    "plan_id": plan.plan_id,
                    "trajectory_id": plan_trajectory_id,
                    "target_type": goal_type,
                    "mode": "plan_only",
                    "locked": True,
                },
            )
        self._publish_status()
        return {
            "success": True,
            "code": MotionCode.OK,
            "message": self._message,
            "state": MotionState.LOCKED,
            "task_id": task_id,
            "plan_id": plan.plan_id,
            "trajectory_id": plan_trajectory_id,
            "candidate": candidate,
            "plan": plan,
        }

    def _execute_stored_request(self, request: MotionRequest) -> dict:
        """Режим execute: блокировка, поиск плана, повторные проверки, исполнение."""
        plan_id = str(request.plan_id or "").strip()
        source = str(request.source or "ros").strip() or "ros"
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                return self._reject_result(
                    MotionCode.MOTION_LOCKED,
                    "Движение заблокировано Motion Manager: выполните unlock",
                    self._state,
                    plan_id=plan_id,
                )
            if self._state == MotionState.FAULT:
                return self._reject_result(
                    "FAULT_STATE",
                    "Motion Manager в состоянии FAULT: выполните reset_fault",
                    self._state,
                    plan_id=plan_id,
                )
            if self._state in (
                MotionState.PLANNING,
                MotionState.EXECUTING,
                MotionState.SERVO,
                MotionState.STOPPING,
            ):
                code = (
                    MotionCode.OWNERSHIP_CONFLICT
                    if self._state in (MotionState.EXECUTING, MotionState.SERVO)
                    else MotionCode.MOTION_BUSY
                )
                message = (
                    "Конфликт владения движением: активна задача "
                    f"'{self._task_id}' (состояние {self._state}); "
                    "запрос исполнения отклонён без отложенного запуска"
                )
                return self._reject_result(code, message, self._state, plan_id=plan_id)
            if not plan_id:
                return self._reject_result(
                    MotionCode.INVALID_REQUEST,
                    "Для режима execute обязателен идентификатор плана plan_id",
                    self._state,
                )
            stored = self._plans.get(plan_id)
            if stored is None:
                return self._reject_result(
                    MotionCode.PLAN_NOT_FOUND,
                    f"План '{plan_id}' не найден в хранилище Motion Manager",
                    self._state,
                    plan_id=plan_id,
                )
            previous_state = self._state
            task_id = self._create_task_locked(
                mode="execute", source=source, target_type="plan", state=MotionState.PLANNING
            )
            self._task_id = task_id
            self._state = MotionState.PLANNING
            self._owner = task_id
            self._source = source
            self._mode = "execute"
            self._plan_id = plan_id
            self._code = "CHECKING"
            self._message = f"Проверка сохранённого плана {plan_id} перед исполнением"
            self._recent_rejection = {"code": "", "message": ""}
            self._execution_cancel.clear()
            transaction_epoch = int(self._motion_epoch)
            plan = copy.deepcopy(stored)
        self._publish_status()

        ok, code, message = self._recheck_plan(plan, request)
        if not ok:
            with self._lock:
                if self._owner == task_id and self._state == MotionState.PLANNING:
                    self._state = (
                        previous_state
                        if previous_state in (MotionState.IDLE, MotionState.READY)
                        else MotionState.IDLE
                    )
                    self._code = code
                    self._message = message
                    self._owner = ""
                    self._source = ""
                self._update_task_locked(
                    task_id,
                    state="REJECTED",
                    plan_id=plan_id,
                    code=code,
                    message=message,
                )
                self._recent_rejection = {"code": code, "message": message}
                state_now = self._state
            self._publish_status()
            return {
                "success": False,
                "code": code,
                "message": message,
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan_id,
                "candidate": PlanCandidate(),
                "plan": plan,
            }
        admit_ok, admit_code, admit_message, admission_token = (
            self._admit_plan_execution(plan, task_id)
        )
        if not admit_ok:
            with self._lock:
                if self._owner == task_id and self._state == MotionState.PLANNING:
                    self._state = (
                        previous_state
                        if previous_state in (MotionState.IDLE, MotionState.READY)
                        else MotionState.IDLE
                    )
                    self._code = admit_code
                    self._message = admit_message
                    self._owner = ""
                    self._source = ""
                self._update_task_locked(
                    task_id,
                    state="REJECTED",
                    plan_id=plan_id,
                    code=admit_code,
                    message=admit_message,
                )
                self._recent_rejection = {"code": admit_code, "message": admit_message}
                state_now = self._state
            self._publish_status()
            return {
                "success": False,
                "code": admit_code,
                "message": admit_message,
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan_id,
                "candidate": PlanCandidate(),
                "plan": plan,
            }
        with self._lock:
            if (
                self._state != MotionState.PLANNING
                or self._owner != task_id
                or int(self._motion_epoch) != transaction_epoch
            ):
                self._release_motion_admission(admission_token)
                return self._reject_result(
                    MotionCode.STOPPED,
                    "Исполнение плана отменено до старта из-за останова или смены эпохи движения",
                    self._state,
                    task_id=task_id,
                    plan_id=plan_id,
                )
            self._state = MotionState.EXECUTING
            self._code = "EXECUTING"
            self._message = f"Исполнение сохранённого плана {plan_id} (задача {task_id})"
            self._update_task_locked(
                task_id,
                state=MotionState.EXECUTING,
                plan_id=plan_id,
                code="EXECUTING",
                message=self._message,
            )
        self._publish_status()
        return self._run_plan(
            plan, task_id, "execute", source, PlanCandidate(),
            admission_token=admission_token,
        )

    def _recheck_plan(self, plan: PlanRecord, request: MotionRequest):
        """Повторная проверка плана: старт, лимиты, сцена, инструмент."""
        if not plan.valid:
            return (
                False,
                MotionCode.INVALID_PLAN,
                f"План {plan.plan_id} помечен недействительным: {plan.message}",
            )
        current_q = self.current_joints()
        if current_q is None:
            return (
                False,
                MotionCode.ROBOT_STATE_UNAVAILABLE,
                "Состояние суставов робота недоступно: невозможно проверить старт плана",
            )
        start = [float(v) for v in plan.start_joints]
        if len(start) != 7:
            return (
                False,
                MotionCode.INVALID_PLAN,
                f"План {plan.plan_id} не содержит корректного стартового состояния суставов",
            )
        deviation = max(abs(a - b) for a, b in zip(current_q, start))
        if deviation > self._start_tolerance:
            return (
                False,
                MotionCode.STALE_PLAN_START_STATE,
                f"План {plan.plan_id} устарел: стартовое состояние робота изменилось "
                f"(отклонение {deviation:.4f} рад > допуска {self._start_tolerance:.4f} рад); "
                "выполните новое планирование",
            )
        ok, code, message, rows = self._validate_trajectory(plan.trajectory)
        if not ok:
            return (
                False,
                MotionCode.INVALID_PLAN,
                f"План {plan.plan_id} не прошёл проверку траектории и лимитов: {message}",
            )
        if rows:
            start_deviation = max(abs(a - b) for a, b in zip(rows[0], start))
            if start_deviation > max(self._start_tolerance, 0.05):
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Первая точка траектории плана {plan.plan_id} не соответствует "
                    f"сохранённому стартовому состоянию "
                    f"(отклонение {start_deviation:.4f} рад)",
                )
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            return (
                False,
                snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE,
                "Не удалось проверить сцену перед исполнением: "
                + (snapshot_error or "снимок сцены недоступен"),
            )
        with self._lock:
            sim_available = self._sim_available
            sim_stale = self._sim_stale
            sim_consistent = self._sim_consistent
            sim_code = self._sim_code
            sim_message = self._sim_message
        if sim_available and (sim_stale or not sim_consistent):
            return (
                False,
                MotionCode.SCENE_STALE,
                "Сцена устарела или не согласована перед исполнением плана: "
                + (sim_message or sim_code or "требуется согласование сцены"),
            )
        if int(snapshot.epoch) != int(plan.epoch):
            return (
                False,
                MotionCode.STALE_PLAN_EPOCH,
                f"План {plan.plan_id} устарел: эпоха мира изменилась с {plan.epoch} "
                f"на {snapshot.epoch}; выполните новое планирование",
            )
        if int(snapshot.revision) != int(plan.revision):
            return (
                False,
                MotionCode.STALE_PLAN_SCENE,
                f"План {plan.plan_id} устарел: ревизия сцены изменилась с {plan.revision} "
                f"на {snapshot.revision}; выполните новое планирование",
            )
        tool = self._compute_tool_fingerprint()
        if str(plan.tool_fingerprint) != str(tool["fingerprint"]):
            return (
                False,
                MotionCode.STALE_PLAN_TOOL,
                f"План {plan.plan_id} устарел: инструмент или его конфигурация изменились "
                f"(было '{plan.tool_name}'/{plan.tool_fingerprint}, "
                f"стало '{tool['tool_name']}'/{tool['fingerprint']}); "
                "выполните новое планирование",
            )
        if request.expected_tool_fingerprint and (
            str(request.expected_tool_fingerprint) != str(plan.tool_fingerprint)
        ):
            return (
                False,
                MotionCode.STALE_PLAN_TOOL,
                "Ожидаемый отпечаток инструмента не совпадает с отпечатком плана "
                f"{plan.plan_id}",
            )
        return True, MotionCode.OK, "План актуален: старт, лимиты, сцена и инструмент проверены"

    def _run_plan(
        self,
        plan: PlanRecord,
        task_id: str,
        mode: str,
        source: str,
        candidate,
        *,
        admission_token: str = "",
    ) -> dict:
        """Исполняет сохранённый план через внутренний шлюз и обновляет состояние."""
        if self._gateway is None:
            self._enter_fault(
                MotionCode.DRIVER_UNAVAILABLE,
                "Внутренний шлюз привода не подключён",
                source="driver",
                branch=self._current_stop_branch(),
            )
            with self._lock:
                state_now = self._state
                code_now = self._code
                message_now = self._message
            return {
                "success": False,
                "code": code_now,
                "message": message_now,
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "candidate": candidate,
                "plan": plan,
            }
        with self._lock:
            if (
                self._execution_cancel.is_set()
                or self._state != MotionState.EXECUTING
                or self._owner != task_id
            ):
                self._release_motion_admission(admission_token)
                return {
                    "success": False,
                    "code": MotionCode.STOPPED,
                    "message": "Исполнение отменено до отправки команды контроллеру",
                    "state": self._state,
                    "task_id": task_id,
                    "plan_id": plan.plan_id,
                    "candidate": candidate,
                    "plan": plan,
                }
        with self._trace_lock:
            active_trace = self._active_trace
        if active_trace is None:
            self._trace_start("execution", source=source)
        points = _trajectory_points_from_joint_trajectory(
            plan.trajectory.joint_trajectory
        )
        duration = points[-1]["t"] if points else 0.0
        self._trace_event(
            "execution_start",
            task_id=task_id,
            plan_id=plan.plan_id,
            mode=mode,
            source=source,
            duration=duration,
        )
        self._trace_command_trajectory(points, source=f"execution:{source}", duration=duration)
        current_token = {"value": str(admission_token or "")}

        def before_send():
            """Окончательно проверяет версию сцены прямо перед send_goal_async."""
            with self._lock:
                if self._locked or self._state == MotionState.LOCKED:
                    return (
                        False,
                        MotionCode.MOTION_LOCKED,
                        "Отправка цели отклонена: движение заблокировано Motion Manager",
                    )
                if self._execution_cancel.is_set():
                    return (
                        False,
                        MotionCode.STOPPED,
                        "Отправка цели отменена до передачи контроллеру",
                    )
                if self._state != MotionState.EXECUTING or self._owner != task_id:
                    return (
                        False,
                        MotionCode.STOPPED,
                        "Отправка цели отменена: владелец движения изменился",
                    )
            previous_token = current_token["value"]
            if previous_token:
                self._release_motion_admission(previous_token)
                current_token["value"] = ""
            ok, admit_code, admit_message, token = self._admit_plan_execution(
                plan, task_id
            )
            if not ok:
                return False, admit_code, admit_message
            with self._lock:
                if self._locked or self._state == MotionState.LOCKED:
                    self._release_motion_admission(token)
                    return (
                        False,
                        MotionCode.MOTION_LOCKED,
                        "Отправка цели отклонена: движение заблокировано Motion Manager",
                    )
                if self._execution_cancel.is_set():
                    self._release_motion_admission(token)
                    return (
                        False,
                        MotionCode.STOPPED,
                        "Отправка цели отменена до передачи контроллеру",
                    )
                if self._state != MotionState.EXECUTING or self._owner != task_id:
                    self._release_motion_admission(token)
                    return (
                        False,
                        MotionCode.STOPPED,
                        "Отправка цели отменена: владелец движения изменился",
                    )
            current_token["value"] = token
            return True, MotionCode.OK, ""

        start_time = time.monotonic()
        try:
            success, code, message = self._gateway.execute_trajectory(
                plan.trajectory, self._execution_cancel, before_send=before_send
            )
        finally:
            self._release_motion_admission(current_token["value"])
        elapsed = time.monotonic() - start_time
        with self._lock:
            stop_requested = (
                self._execution_cancel.is_set()
                or self._state != MotionState.EXECUTING
            )
        if stop_requested:
            with self._lock:
                if (
                    self._state == MotionState.EXECUTING
                    and not self._execution_cancel.is_set()
                ):
                    self._state = MotionState.IDLE
                    self._code = MotionCode.STOPPED
                    self._message = message or "Исполнение плана остановлено"
                    self._owner = ""
                task = self._tasks.get(task_id)
                if task is not None and task.state in (
                    MotionState.EXECUTING,
                    MotionState.PLANNING,
                ):
                    canceled = bool(task.cancel_requested)
                    if canceled:
                        state_value = "STOPPING"
                        code_value = "CANCEL_REQUESTED"
                        message_value = (
                            "Отмена запрошена: ожидается подтверждение контролируемого останова"
                        )
                        public_state = "cancel_requested"
                    else:
                        state_value = "STOPPED"
                        code_value = MotionCode.STOPPED
                        message_value = (
                            "Исполнение плана остановлено контролируемым остановом"
                        )
                        public_state = "failed"
                    self._record_task_result_locked(
                        task_id,
                        state=state_value,
                        code=code_value,
                        message=message_value,
                        result={
                            "task_id": task_id,
                            "state": public_state,
                            "code": code_value,
                            "message": message_value,
                            "plan_id": plan.plan_id,
                            "trajectory_id": str(task.trajectory_id or ""),
                        },
                    )
                state_now = self._state
            self._publish_status()
            return {
                "success": False,
                "code": MotionCode.STOPPED,
                "message": "Исполнение плана остановлено контролируемым остановом",
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "candidate": candidate,
                "plan": plan,
            }
        if success:
            with self._lock:
                target_state = MotionState.LOCKED if self._locked else MotionState.IDLE
                self._state = target_state
                self._code = MotionCode.OK
                self._message = f"План {plan.plan_id} выполнен за {elapsed:.3f} с"
                self._owner = ""
                self._source = ""
                self._active_servo_stream = ""
                self._servo_deadline = 0.0
                task = self._tasks.get(task_id)
                trajectory_value = str(task.trajectory_id) if task is not None else ""
                if task is not None and task.cancel_requested and self._stop_confirmed:
                    self._record_task_result_locked(
                        task_id,
                        state="CANCELED",
                        plan_id=plan.plan_id,
                        code=MotionCode.CANCELED,
                        message="Задача отменена: контролируемый останов подтверждён",
                        result={
                            "task_id": task_id,
                            "state": "canceled",
                            "code": MotionCode.CANCELED,
                            "message": "Задача отменена: контролируемый останов подтверждён",
                            "plan_id": plan.plan_id,
                            "trajectory_id": trajectory_value,
                        },
                    )
                else:
                    self._record_task_result_locked(
                        task_id,
                        state="DONE",
                        plan_id=plan.plan_id,
                        code=MotionCode.OK,
                        message=self._message,
                        result={
                            "task_id": task_id,
                            "state": "succeeded",
                            "code": MotionCode.OK,
                            "message": self._message,
                            "plan_id": plan.plan_id,
                            "trajectory_id": trajectory_value,
                            "mode": mode,
                            "source": source,
                        },
                    )
                state_now = self._state
                code_now = self._code
                message_now = self._message
            self._trace_event(
                "execution_done", state=state_now, code=code_now,
                message=message_now, elapsed=elapsed,
            )
            if self._gateway is not None:
                self._gateway.clear_command_reference()
            self._trace_finish(state_now, code_now, message_now)
            self._publish_status()
            return {
                "success": True,
                "code": code_now,
                "message": message_now,
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "candidate": candidate,
                "plan": plan,
            }
        fault_code = code or MotionCode.EXECUTION_FAILED
        fault_message = message or "Исполнение плана завершилось ошибкой"
        self._enter_fault(
            fault_code,
            fault_message,
            source="driver",
            branch=self._current_stop_branch(),
        )
        with self._lock:
            state_now = self._state
            code_now = self._code
            message_now = self._message
        return {
            "success": False,
            "code": code_now,
            "message": message_now,
            "state": state_now,
            "task_id": task_id,
            "plan_id": plan.plan_id,
            "candidate": candidate,
            "plan": plan,
        }

    def _handle_submit(self, request: SubmitMotion.Request, response: SubmitMotion.Response):
        """Обработчик /motion/submit."""
        try:
            result = self._submit_request(request.request)
        except Exception as exc:
            result = {
                "success": False,
                "code": MotionCode.INVALID_REQUEST,
                "message": f"Внутренняя ошибка Motion Manager: {exc}",
                "state": self._state,
                "task_id": "",
                "plan_id": "",
                "candidate": PlanCandidate(),
                "plan": PlanRecord(),
            }
        response.success = bool(result["success"])
        response.code = result["code"]
        response.message = result["message"]
        response.state = result["state"]
        response.task_id = result["task_id"]
        response.plan_id = result["plan_id"]
        response.candidate = result["candidate"]
        response.plan = result["plan"]
        response.trajectory_id = str(result.get("trajectory_id") or "")
        with self._lock:
            response.status = self._build_status_locked()
        return response

    # ------------------------------------------------------------------
    # Управление планами
    # ------------------------------------------------------------------

    def _handle_manage_plans(self, request, response):
        """Обработчик /motion/plans."""
        operation = str(request.operation or "").strip().lower()
        plan_id = str(request.plan_id or "").strip()
        if operation == "get":
            with self._lock:
                plan = self._plans.get(plan_id)
                plan_copy = copy.deepcopy(plan) if plan is not None else PlanRecord()
            if plan is None:
                response.success = False
                response.code = MotionCode.PLAN_NOT_FOUND
                response.message = f"План '{plan_id}' не найден в хранилище Motion Manager"
                return response
            response.success = True
            response.code = MotionCode.OK
            response.message = f"План '{plan_id}' найден"
            response.plan = plan_copy
            return response
        if operation == "list":
            with self._lock:
                response.plans = [
                    copy.deepcopy(self._plans[pid])
                    for pid in self._plan_order
                    if pid in self._plans
                ]
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Сохранено планов: {len(response.plans)}"
            return response
        if operation == "delete":
            with self._lock:
                if plan_id == self._plan_id and self._state in (
                    MotionState.EXECUTING,
                    MotionState.STOPPING,
                    MotionState.PLANNING,
                ):
                    response.success = False
                    response.code = MotionCode.PLAN_IN_USE
                    response.message = f"План '{plan_id}' исполняется и не может быть удалён"
                    return response
                if plan_id not in self._plans:
                    response.success = False
                    response.code = MotionCode.PLAN_NOT_FOUND
                    response.message = f"План '{plan_id}' не найден в хранилище Motion Manager"
                    return response
                self._plans.pop(plan_id, None)
                self._plan_order = [pid for pid in self._plan_order if pid != plan_id]
                if self._plan_id == plan_id and self._state == MotionState.READY:
                    self._state = MotionState.IDLE
                    self._plan_id = ""
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = f"План '{plan_id}' удалён"
            return response
        if operation == "clear":
            with self._lock:
                if self._state in (
                    MotionState.EXECUTING,
                    MotionState.STOPPING,
                    MotionState.PLANNING,
                ):
                    response.success = False
                    response.code = MotionCode.MOTION_BUSY
                    response.message = "Нельзя очистить хранилище во время активного движения"
                    return response
                self._plans.clear()
                self._plan_order.clear()
                if self._state == MotionState.READY:
                    self._state = MotionState.IDLE
                    self._plan_id = ""
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Хранилище планов очищено"
            return response
        response.success = False
        response.code = MotionCode.INVALID_REQUEST
        response.message = f"Неизвестная операция управления планами: '{operation}'"
        return response

    # ------------------------------------------------------------------
    # Хранилище траекторий и именованных поз
    # ------------------------------------------------------------------

    _STALE_TRAJECTORY_CODES = {
        "STALE_TRAJECTORY_START_STATE",
        "STALE_TRAJECTORY_SCENE",
        "STALE_TRAJECTORY_EPOCH",
        "STALE_TRAJECTORY_TOOL",
        "STALE_PLAN_SCENE",
        "STALE_PLAN_EPOCH",
        "STALE_PLAN_TOOL",
        "SCENE_STALE",
        "STALE_PLAN_START_STATE",
    }

    def _new_trajectory_id(self) -> str:
        """Создаёт уникальный идентификатор неизменяемой версии траектории."""
        return f"traj-{uuid.uuid4().hex[:16]}"

    def _store_planning_trajectory(
        self,
        plan: PlanRecord,
        trajectory,
        snapshot,
        *,
        task_id: str = "",
        format_name: str = "plan",
        message: str = "Траектория сохранена по результату планирования",
    ) -> str:
        """Сохраняет построенную траекторию как версию хранилища Motion Manager."""
        if snapshot is None or trajectory is None:
            return ""
        try:
            data = trajectory_store.from_robot_trajectory(copy.deepcopy(trajectory))
            data.ensure_shapes()
            record = self._build_trajectory_record(
                data,
                format_name=format_name,
                snapshot=snapshot,
                execution_authorized=False,
                message=message,
            )
            record.start_joints = [float(v) for v in plan.start_joints]
            with self._lock:
                self._trajectories[record.id] = copy.deepcopy(record)
                self._trajectory_order.append(record.id)
            if task_id:
                with self._lock:
                    self._record_task_result_locked(
                        task_id,
                        trajectory_id=record.id,
                        plan_id=plan.plan_id,
                    )
            return str(record.id)
        except Exception as exc:
            self.get_logger().warn(
                f"Не удалось сохранить траекторию результата планирования: {exc}"
            )
            return ""

    def _revoke_all_trajectory_authorizations_locked(self, reason: str) -> None:
        """Отменяет разрешения на исполнение всех сохранённых версий под блокировкой."""
        for record in self._trajectories.values():
            if record.execution_authorized:
                record.execution_authorized = False
                record.message = str(reason)

    def _build_trajectory_record(
        self,
        data: trajectory_store.TrajectoryData,
        *,
        format_name: str,
        snapshot,
        execution_authorized: bool = False,
        message: str = "",
    ) -> TrajectoryRecord:
        """Формирует неизменяемую запись версии траектории из проверенных точек."""
        data.ensure_shapes()
        record = TrajectoryRecord()
        record.id = self._new_trajectory_id()
        now = self._now_msg()
        record.created_at = now
        record.modified_at = now
        record.joint_order = list(_JOINT_NAMES)
        record.position_unit = trajectory_store.UNITS["position"]
        record.velocity_unit = trajectory_store.UNITS["velocity"]
        record.acceleration_unit = trajectory_store.UNITS["acceleration"]
        record.time_unit = trajectory_store.UNITS["time"]
        robot = self._compute_robot_fingerprint()
        record.robot_fingerprint = robot["fingerprint"]
        record.tool_name = robot["tool_name"]
        record.start_joints = [float(v) for v in data.positions[0]]
        record.revision = int(snapshot.revision)
        record.epoch = int(snapshot.epoch)
        record.valid = True
        record.execution_authorized = bool(execution_authorized)
        record.code = "OK"
        record.message = message or "Траектория проверена и сохранена"
        waypoints: list[TrajectoryWaypoint] = []
        for index, time_value in enumerate(data.times):
            waypoint = TrajectoryWaypoint()
            waypoint.time_from_start = float(time_value)
            waypoint.positions = [float(v) for v in data.positions[index]]
            waypoint.velocities = [float(v) for v in data.velocities[index]]
            waypoint.accelerations = [float(v) for v in data.accelerations[index]]
            waypoints.append(waypoint)
        record.waypoints = waypoints
        record.trajectory = trajectory_store.to_robot_trajectory(data)
        record.scene_snapshot = copy.deepcopy(snapshot.scene)
        record.source_format = str(format_name or "")
        record.has_velocities = bool(data.has_velocities)
        record.has_accelerations = bool(data.has_accelerations)
        return record

    def _validate_trajectory_message_spatial(
        self,
        trajectory: RobotTrajectory,
        snapshot,
    ) -> tuple[bool, str, str, int]:
        """Проверяет траекторию по лимитам и коллизиям снимка сцены в planning_native."""
        request = ValidateTrajectory.Request()
        request.trajectory = copy.deepcopy(trajectory)
        request.planning_scene = copy.deepcopy(snapshot.scene)
        request.group_name = self._planning_group
        request.revision = int(getattr(snapshot, "revision", 0) or 0)
        request.epoch = int(getattr(snapshot, "epoch", 0) or 0)
        response, error = self._call_service_sync(
            self._trajectory_validate_client,
            request,
            timeout=10.0,
            service_name="/planning/trajectory_validate",
        )
        if error or response is None:
            return (
                False,
                "VALIDATION_UNAVAILABLE",
                "Сервис проверки траектории недоступен: " + (error or "нет ответа"),
                0,
            )
        returned_pair = (int(response.revision), int(response.epoch))
        expected_pair = (int(request.revision), int(request.epoch))
        if returned_pair != expected_pair and (
            response.success or bool(response.collision) or str(response.code) == "COLLISION"
        ):
            return (
                False,
                MotionCode.SCENE_STALE,
                "Ответ проверки траектории относится к другой версии снимка: "
                f"запрошена revision/epoch {expected_pair[0]}/{expected_pair[1]}, "
                f"получена {returned_pair[0]}/{returned_pair[1]}; результат не подтверждён.",
                0,
            )
        if not response.success:
            code = str(response.code or "INVALID_TRAJECTORY")
            message = str(response.message or "Траектория не прошла проверку")
            index = int(response.collision_index) if bool(response.collision) else 0
            if code == "COLLISION":
                index = int(response.collision_index)
            return False, code, message, index
        return True, MotionCode.OK, str(response.message or "Траектория проверена"), 0

    def _trajectory_validate_spatial(
        self,
        data: trajectory_store.TrajectoryData,
        snapshot,
    ) -> tuple[bool, str, str, int]:
        """Проверяет структуру, лимиты и коллизии траектории в planning_native."""
        return self._validate_trajectory_message_spatial(
            trajectory_store.to_robot_trajectory(data), snapshot
        )

    def _trajectory_recheck(self, record: TrajectoryRecord) -> tuple[bool, str, str, object]:
        """Повторно проверяет старт, структуру, лимиты, сцену, коллизии и отпечаток."""
        if not record.valid:
            return (
                False,
                "INVALID_TRAJECTORY",
                f"Траектория {record.id} помечена недействительной: {record.message}",
                None,
            )
        current_q = self.current_joints()
        if current_q is None:
            return (
                False,
                MotionCode.ROBOT_STATE_UNAVAILABLE,
                "Состояние суставов робота недоступно: невозможно проверить старт траектории",
                None,
            )
        start = [float(v) for v in record.start_joints]
        if len(start) != 7:
            return (
                False,
                "INVALID_TRAJECTORY",
                f"Траектория {record.id} не содержит корректного стартового состояния суставов",
                None,
            )
        deviation = max(abs(a - b) for a, b in zip(current_q, start))
        if deviation > self._start_tolerance:
            return (
                False,
                "STALE_TRAJECTORY_START_STATE",
                f"Траектория {record.id} устарела: стартовое состояние робота изменилось "
                f"(отклонение {deviation:.4f} рад > допуска {self._start_tolerance:.4f} рад); "
                "выполните импорт или новую проверку",
                None,
            )
        try:
            data = trajectory_store.record_to_data(record)
            trajectory_store.validate_trajectory_data(data, self._trajectory_limits)
        except trajectory_store.TrajectoryValidationError as exc:
            return (
                False,
                exc.code or "INVALID_TRAJECTORY",
                f"Траектория {record.id} не прошла проверку структуры и лимитов: {exc.message}",
                None,
            )
        if data.positions:
            first_deviation = max(
                abs(a - b) for a, b in zip(data.positions[0], start)
            )
            if first_deviation > max(self._start_tolerance, 0.05):
                return (
                    False,
                    "INVALID_TRAJECTORY",
                    f"Первая точка траектории {record.id} не соответствует сохранённому "
                    f"стартовому состоянию (отклонение {first_deviation:.4f} рад)",
                    None,
                )
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            return (
                False,
                snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE,
                "Не удалось проверить сцену перед исполнением траектории: "
                + (snapshot_error or "снимок сцены недоступен"),
                None,
            )
        with self._lock:
            sim_available = self._sim_available
            sim_stale = self._sim_stale
            sim_consistent = self._sim_consistent
            sim_code = self._sim_code
            sim_message = self._sim_message
        if sim_available and (sim_stale or not sim_consistent):
            return (
                False,
                MotionCode.SCENE_STALE,
                "Сцена устарела или не согласована перед проверкой траектории: "
                + (sim_message or sim_code or "требуется согласование сцены"),
                None,
            )
        if int(snapshot.epoch) != int(record.epoch):
            return (
                False,
                "STALE_TRAJECTORY_EPOCH",
                f"Траектория {record.id} устарела: эпоха мира изменилась с {record.epoch} "
                f"на {snapshot.epoch}; прежние разрешения отменены, выполните новый импорт",
                snapshot,
            )
        if int(snapshot.revision) != int(record.revision):
            return (
                False,
                "STALE_TRAJECTORY_SCENE",
                f"Траектория {record.id} устарела: ревизия сцены изменилась с {record.revision} "
                f"на {snapshot.revision}; прежние разрешения отменены, выполните новый импорт",
                snapshot,
            )
        robot = self._compute_robot_fingerprint()
        if str(record.robot_fingerprint) != str(robot["fingerprint"]):
            return (
                False,
                "STALE_TRAJECTORY_TOOL",
                f"Траектория {record.id} устарела: инструмент, кинематика или конфигурация "
                f"робота изменились (было '{record.tool_name}', стало '{robot['tool_name']}'); "
                "прежние разрешения отменены",
                snapshot,
            )
        ok, code, message, index = self._trajectory_validate_spatial(data, snapshot)
        if not ok:
            if index or code == "COLLISION":
                line = (
                    data.source_lines[index]
                    if 0 <= index < len(data.source_lines)
                    else index + 1
                )
                if line > 0:
                    message = f"Строка {line}: {message}"
            return False, code, message, snapshot
        return (
            True,
            MotionCode.OK,
            "Траектория актуальна: структура, лимиты, коллизии, сцена, старт и робот проверены",
            snapshot,
        )

    def _note_trajectory_failure(self, trajectory_id: str, code: str, message: str) -> None:
        """Фиксирует отказ проверки и отменяет старые разрешения при устаревании."""
        with self._lock:
            if code in self._STALE_TRAJECTORY_CODES:
                self._revoke_all_trajectory_authorizations_locked(message)
            record = self._trajectories.get(trajectory_id)
            if record is not None:
                record.execution_authorized = False
                record.code = str(code)
                record.message = str(message)

    def _handle_list_trajectories(self, request, response):
        """Обработчик /motion/trajectories/list."""
        limit = int(request.limit or 0)
        with self._lock:
            records = [
                copy.deepcopy(self._trajectories[trajectory_id])
                for trajectory_id in self._trajectory_order
                if trajectory_id in self._trajectories
            ]
        if limit > 0:
            records = records[-limit:]
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Получено версий траекторий: {len(records)}"
        response.trajectories = records
        return response

    def _handle_get_trajectory(self, request, response):
        """Обработчик /motion/trajectories/get."""
        trajectory_id = str(request.trajectory_id or "").strip()
        with self._lock:
            record = self._trajectories.get(trajectory_id)
            record_copy = copy.deepcopy(record) if record is not None else TrajectoryRecord()
        if record is None:
            response.success = False
            response.code = "TRAJECTORY_NOT_FOUND"
            response.message = (
                f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
            )
            return response
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Версия траектории '{trajectory_id}' прочитана"
        response.trajectory = record_copy
        return response

    def _handle_import_trajectory(self, request, response):
        """Обработчик /motion/trajectories/import: проверка и сохранение без движения."""
        source = str(request.source or "ros").strip() or "ros"
        format_name = str(request.format or "").strip().lower()
        response.success = False
        response.code = "INVALID_INPUT"
        response.message = "Импорт траектории не выполнен"
        response.line = 0
        response.trajectory = TrajectoryRecord()
        if format_name not in ("csv", "json"):
            response.code = "INVALID_FORMAT"
            response.message = (
                f"Неподдерживаемый формат импорта '{request.format}': допустимы csv и json"
            )
            return response
        try:
            if format_name == "csv":
                data = trajectory_store.parse_csv(request.content)
            else:
                data = trajectory_store.parse_json(request.content)
            trajectory_store.validate_trajectory_data(data, self._trajectory_limits)
        except trajectory_store.TrajectoryValidationError as exc:
            response.code = exc.code
            response.message = exc.message
            response.line = int(exc.line)
            self.get_logger().warn(
                f"[trajectory:import] отказ {exc.code} (строка {exc.line}): {exc.message}"
            )
            return response
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            response.code = snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE
            response.message = (
                "Не удалось получить снимок сцены для проверки траектории: "
                + (snapshot_error or "нет ответа")
            )
            return response
        ok, code, message, index = self._trajectory_validate_spatial(data, snapshot)
        if not ok:
            line = 0
            if code == "COLLISION" or index:
                line = (
                    int(data.source_lines[index])
                    if 0 <= index < len(data.source_lines)
                    else int(index) + 1
                )
            if line > 0:
                message = f"Строка {line}: {message}"
            response.code = code
            response.message = message
            response.line = line
            self.get_logger().warn(
                f"[trajectory:import] отказ {code} (строка {line}): {message}"
            )
            return response
        record = self._build_trajectory_record(
            data,
            format_name=format_name,
            snapshot=snapshot,
            execution_authorized=False,
            message=(
                "Траектория импортирована и проверена; команды приводу не отправлялись, "
                "требуется разрешение на исполнение"
            ),
        )
        with self._lock:
            self._trajectories[record.id] = copy.deepcopy(record)
            self._trajectory_order.append(record.id)
        self._trace_event(
            "trajectory_imported",
            trajectory_id=record.id,
            source=source,
            format=format_name,
            points=len(data.times),
            revision=int(snapshot.revision),
            epoch=int(snapshot.epoch),
        )
        response.success = True
        response.code = MotionCode.OK
        response.message = record.message
        response.line = 0
        response.trajectory = copy.deepcopy(record)
        return response

    def _handle_export_trajectory(self, request, response):
        """Обработчик /motion/trajectories/export."""
        trajectory_id = str(request.trajectory_id or "").strip()
        format_name = str(request.format or "").strip().lower()
        response.success = False
        response.code = "TRAJECTORY_NOT_FOUND"
        response.message = (
            f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
        )
        response.content = ""
        if format_name not in ("csv", "json"):
            response.code = "INVALID_FORMAT"
            response.message = (
                f"Неподдерживаемый формат экспорта '{request.format}': допустимы csv и json"
            )
            return response
        with self._lock:
            record = self._trajectories.get(trajectory_id)
            record_copy = copy.deepcopy(record) if record is not None else None
        if record_copy is None:
            return response
        try:
            data = trajectory_store.record_to_data(record_copy)
            if format_name == "csv":
                content = trajectory_store.export_csv(data)
            else:
                content = trajectory_store.export_json(data, record_copy.id)
        except Exception as exc:
            response.code = "EXPORT_FAILED"
            response.message = f"Не удалось экспортировать траекторию '{trajectory_id}': {exc}"
            return response
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Версия траектории '{trajectory_id}' экспортирована в {format_name}"
        response.content = content
        return response

    def _handle_delete_trajectory(self, request, response):
        """Обработчик /motion/trajectories/delete."""
        trajectory_id = str(request.trajectory_id or "").strip()
        with self._lock:
            if trajectory_id not in self._trajectories:
                response.success = False
                response.code = "TRAJECTORY_NOT_FOUND"
                response.message = (
                    f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
                )
                return response
            self._trajectories.pop(trajectory_id, None)
            self._trajectory_order = [
                item for item in self._trajectory_order if item != trajectory_id
            ]
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Версия траектории '{trajectory_id}' удалена"
        return response

    def _handle_transform_trajectory(self, request, response):
        """Обработчик /motion/trajectories/transform: retime или smooth с новым ID."""
        operation = str(request.operation or "").strip().lower()
        trajectory_id = str(request.trajectory_id or "").strip()
        source = str(request.source or "ros").strip() or "ros"
        response.success = False
        response.code = "INVALID_REQUEST"
        response.message = "Преобразование траектории не выполнено"
        response.trajectory = TrajectoryRecord()
        if operation not in ("retime", "smooth"):
            response.message = (
                f"Неизвестная операция преобразования '{request.operation}': "
                "допустимы retime и smooth"
            )
            return response
        with self._lock:
            stored = self._trajectories.get(trajectory_id)
            stored_copy = copy.deepcopy(stored) if stored is not None else None
        if stored_copy is None:
            response.code = "TRAJECTORY_NOT_FOUND"
            response.message = (
                f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
            )
            return response
        vel_scale = float(request.velocity_scaling_factor)
        acc_scale = float(request.acceleration_scaling_factor)
        if (
            not math.isfinite(vel_scale)
            or not math.isfinite(acc_scale)
            or vel_scale <= 0.0
            or vel_scale > 1.0
            or acc_scale <= 0.0
            or acc_scale > 1.0
        ):
            response.code = "INVALID_SCALING"
            response.message = "Масштабы скорости и ускорения должны быть в диапазоне (0, 1]"
            return response
        try:
            original_data = trajectory_store.record_to_data(stored_copy)
            trajectory_store.validate_trajectory_data(original_data, self._trajectory_limits)
        except trajectory_store.TrajectoryValidationError as exc:
            response.code = exc.code
            response.message = f"Исходная траектория не прошла проверку: {exc.message}"
            return response
        snapshot, snapshot_code, snapshot_error = self._get_scene_snapshot_result(
            timeout=5.0
        )
        if snapshot is None:
            response.code = snapshot_code or MotionCode.SCENE_STATE_UNAVAILABLE
            response.message = (
                "Не удалось получить снимок сцены для преобразования траектории: "
                + (snapshot_error or "нет ответа")
            )
            return response
        robot_before = self._compute_robot_fingerprint()
        input_trajectory = trajectory_store.to_robot_trajectory(original_data)
        if operation == "retime":
            service_request = RetimeTrajectory.Request()
            service_request.trajectory = input_trajectory
            service_request.planning_scene = copy.deepcopy(snapshot.scene)
            service_request.group_name = self._planning_group
            service_request.velocity_scaling_factor = vel_scale
            service_request.acceleration_scaling_factor = acc_scale
            service_request.revision = int(snapshot.revision)
            service_request.epoch = int(snapshot.epoch)
            client = self._retime_client
            service_name = "/planning/retime_ruckig"
        else:
            service_request = SmoothTrajectory.Request()
            service_request.trajectory = input_trajectory
            service_request.planning_scene = copy.deepcopy(snapshot.scene)
            service_request.group_name = self._planning_group
            service_request.velocity_scaling_factor = vel_scale
            service_request.acceleration_scaling_factor = acc_scale
            service_request.mitigate_overshoot = True
            service_request.overshoot_threshold = 0.01
            service_request.revision = int(snapshot.revision)
            service_request.epoch = int(snapshot.epoch)
            client = self._smooth_client
            service_name = "/planning/smooth_ruckig"
        service_response, service_error = self._call_service_sync(
            client, service_request, timeout=30.0, service_name=service_name
        )
        if service_error or service_response is None:
            response.code = "PLANNING_UNAVAILABLE"
            response.message = (
                f"Сервис {service_name} недоступен: " + (service_error or "нет ответа")
            )
            return response
        expected_pair = (int(snapshot.revision), int(snapshot.epoch))
        returned_pair = (
            int(getattr(service_response, "revision", 0) or 0),
            int(getattr(service_response, "epoch", 0) or 0),
        )
        if bool(service_response.success) and returned_pair != expected_pair:
            response.code = MotionCode.SCENE_STALE
            response.message = (
                f"Ответ {service_name} относится к другой версии снимка: "
                f"запрошена revision/epoch {expected_pair[0]}/{expected_pair[1]}, "
                f"получена {returned_pair[0]}/{returned_pair[1]}; результат не сохранён."
            )
            return response
        if not bool(service_response.success):
            response.code = str(service_response.code or f"{operation.upper()}_FAILED")
            response.message = str(
                service_response.message
                or f"Преобразование {operation} отклонено планировщиком"
            )
            return response
        try:
            transformed_data = trajectory_store.from_robot_trajectory(
                service_response.trajectory
            )
            # Планировщик этапа 07 может вернуть только времена и положения
            # без заполненных производных; нулевые производные не выдаём за
            # согласованные скорости и ускорения при экспорте JSON.
            velocities_all_zero = all(
                abs(float(value)) <= 1e-12
                for row in transformed_data.velocities
                for value in row
            )
            accelerations_all_zero = all(
                abs(float(value)) <= 1e-12
                for row in transformed_data.accelerations
                for value in row
            )
            if velocities_all_zero:
                transformed_data.has_velocities = False
                transformed_data.velocities = [[0.0] * 7 for _ in transformed_data.times]
            if accelerations_all_zero or not transformed_data.has_velocities:
                transformed_data.has_accelerations = False
                transformed_data.accelerations = [[0.0] * 7 for _ in transformed_data.times]
            trajectory_store.validate_trajectory_data(
                transformed_data, self._trajectory_limits
            )
        except trajectory_store.TrajectoryValidationError as exc:
            response.code = exc.code or "INVALID_TRANSFORM"
            response.message = (
                f"Траектория после {operation} не прошла повторную проверку: {exc.message}"
            )
            return response
        first_error = max(
            abs(a - b)
            for a, b in zip(transformed_data.positions[0], original_data.positions[0])
        )
        last_error = max(
            abs(a - b)
            for a, b in zip(transformed_data.positions[-1], original_data.positions[-1])
        )
        if first_error > 0.05 or last_error > 0.05:
            response.code = "INVALID_TRANSFORM"
            response.message = (
                f"Преобразование {operation} изменило начальную или конечную точку "
                f"траектории (отклонение {max(first_error, last_error):.4f} рад)"
            )
            return response
        snapshot_after, snapshot_after_code, snapshot_after_error = (
            self._get_scene_snapshot_result(timeout=5.0)
        )
        if snapshot_after is None:
            response.code = snapshot_after_code or MotionCode.SCENE_STATE_UNAVAILABLE
            response.message = (
                "Не удалось повторно проверить сцену после преобразования траектории: "
                + (snapshot_after_error or "нет ответа")
            )
            return response
        if (
            int(snapshot_after.revision) != int(snapshot.revision)
            or int(snapshot_after.epoch) != int(snapshot.epoch)
        ):
            response.code = "STALE_TRAJECTORY_SCENE"
            response.message = (
                "Сцена изменилась во время преобразования траектории: новая версия не сохранена"
            )
            self._note_trajectory_failure(trajectory_id, response.code, response.message)
            return response
        robot_after = self._compute_robot_fingerprint()
        if str(robot_after["fingerprint"]) != str(robot_before["fingerprint"]):
            response.code = "STALE_TRAJECTORY_TOOL"
            response.message = (
                "Инструмент, кинематика или конфигурация робота изменились во время "
                "преобразования траектории: новая версия не сохранена"
            )
            self._note_trajectory_failure(trajectory_id, response.code, response.message)
            return response
        ok, code, message, index = self._trajectory_validate_spatial(
            transformed_data, snapshot_after
        )
        if not ok:
            response.code = code
            response.message = (
                f"Траектория после {operation} не прошла повторную проверку: {message}"
            )
            if index or code == "COLLISION":
                line = (
                    transformed_data.source_lines[index]
                    if 0 <= index < len(transformed_data.source_lines)
                    else index + 1
                )
                if line > 0:
                    response.message = f"Строка {line}: {response.message}"
            return response
        record = self._build_trajectory_record(
            transformed_data,
            format_name=operation,
            snapshot=snapshot_after,
            execution_authorized=False,
            message=(
                f"Версия создана операцией {operation} с новым идентификатором; "
                "разрешение на исполнение не наследуется от исходной версии"
            ),
        )
        with self._lock:
            self._trajectories[record.id] = copy.deepcopy(record)
            self._trajectory_order.append(record.id)
        self._trace_event(
            f"trajectory_{operation}",
            trajectory_id=record.id,
            source_trajectory_id=trajectory_id,
            source=source,
            points=len(transformed_data.times),
            revision=int(snapshot_after.revision),
            epoch=int(snapshot_after.epoch),
        )
        response.success = True
        response.code = MotionCode.OK
        response.message = record.message
        response.trajectory = copy.deepcopy(record)
        return response

    def _handle_authorize_trajectory(self, request, response):
        """Обработчик /motion/trajectories/authorize: выдача разрешения на исполнение."""
        trajectory_id = str(request.trajectory_id or "").strip()
        response.success = False
        response.code = "TRAJECTORY_NOT_FOUND"
        response.message = (
            f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
        )
        response.trajectory = TrajectoryRecord()
        with self._lock:
            stored = self._trajectories.get(trajectory_id)
            record_copy = copy.deepcopy(stored) if stored is not None else None
        if record_copy is None:
            return response
        ok, code, message, _snapshot = self._trajectory_recheck(record_copy)
        if not ok:
            self._note_trajectory_failure(trajectory_id, code, message)
            response.code = code
            response.message = message
            with self._lock:
                current = self._trajectories.get(trajectory_id)
                if current is not None:
                    response.trajectory = copy.deepcopy(current)
            return response
        with self._lock:
            current = self._trajectories.get(trajectory_id)
            if current is None:
                response.code = "TRAJECTORY_NOT_FOUND"
                response.message = (
                    f"Версия траектории '{trajectory_id}' удалена во время проверки"
                )
                return response
            current.execution_authorized = True
            current.code = MotionCode.OK
            current.message = (
                f"Траектория '{trajectory_id}' проверена и разрешена к исполнению"
            )
            response.trajectory = copy.deepcopy(current)
        response.success = True
        response.code = MotionCode.OK
        response.message = (
            f"Траектория '{trajectory_id}' проверена и разрешена к исполнению; "
            "команды приводу не отправлялись"
        )
        self._trace_event(
            "trajectory_authorized",
            trajectory_id=trajectory_id,
            source=str(request.source or ""),
        )
        return response

    def _handle_execute_trajectory(self, request, response):
        """Обработчик /motion/trajectories/execute: исполнение только через Motion Manager."""
        trajectory_id = str(request.trajectory_id or "").strip()
        mode = str(request.mode or "plan_and_execute").strip().lower()
        source = str(request.source or "trajectory_store").strip() or "trajectory_store"
        response.success = False
        response.code = "TRAJECTORY_NOT_FOUND"
        response.message = (
            f"Версия траектории '{trajectory_id}' не найдена в хранилище Motion Manager"
        )
        response.task_id = ""
        response.plan_id = ""
        response.state = self._state
        response.trajectory = TrajectoryRecord()
        if mode not in ("plan_only", "plan_and_execute", "execute"):
            response.code = MotionCode.INVALID_MODE
            response.message = (
                f"Неизвестный режим исполнения '{request.mode}': "
                "допустимы plan_only, plan_and_execute и execute"
            )
            return response
        with self._lock:
            stored = self._trajectories.get(trajectory_id)
            record_copy = copy.deepcopy(stored) if stored is not None else None
        if record_copy is None:
            return response
        response.trajectory = copy.deepcopy(record_copy)
        if not record_copy.execution_authorized:
            # Отличаем отсутствие разрешения у актуальной версии от устаревания
            # сцены, старта или инструмента после ранее выданного разрешения.
            recheck_ok, recheck_code, recheck_message, _recheck_snapshot = (
                self._trajectory_recheck(record_copy)
            )
            if not recheck_ok and recheck_code in self._STALE_TRAJECTORY_CODES:
                self._note_trajectory_failure(
                    trajectory_id, recheck_code, recheck_message
                )
                response.code = recheck_code
                response.message = recheck_message
                with self._lock:
                    current = self._trajectories.get(trajectory_id)
                    if current is not None:
                        response.trajectory = copy.deepcopy(current)
                    response.state = self._state
                self._trace_event(
                    "trajectory_execute_rejected",
                    trajectory_id=trajectory_id,
                    source=source,
                    code=response.code,
                    message=response.message,
                )
                return response
            response.code = "EXECUTION_NOT_AUTHORIZED"
            response.message = (
                f"Версия траектории '{trajectory_id}' не имеет разрешения на исполнение: "
                "сначала выполните выдачу разрешения для этого идентификатора"
            )
            self._trace_event(
                "trajectory_execute_rejected",
                trajectory_id=trajectory_id,
                source=source,
                code=response.code,
                message=response.message,
            )
            return response
        ok, code, message, snapshot = self._trajectory_recheck(record_copy)
        if not ok:
            self._note_trajectory_failure(trajectory_id, code, message)
            response.code = code
            response.message = message
            with self._lock:
                current = self._trajectories.get(trajectory_id)
                if current is not None:
                    response.trajectory = copy.deepcopy(current)
                response.state = self._state
            self._trace_event(
                "trajectory_execute_rejected",
                trajectory_id=trajectory_id,
                source=source,
                code=code,
                message=message,
            )
            return response
        motion = MotionRequest()
        motion.mode = "plan_only" if mode == "plan_only" else "plan_and_execute"
        motion.source = source
        motion.expected_revision = int(snapshot.revision)
        motion.expected_epoch = int(snapshot.epoch)
        goal = MotionGoal()
        goal.type = "trajectory"
        try:
            goal.trajectory = trajectory_store.to_robot_trajectory(
                trajectory_store.record_to_data(record_copy)
            )
        except Exception as exc:
            response.code = "INVALID_TRAJECTORY"
            response.message = f"Не удалось подготовить траекторию к исполнению: {exc}"
            return response
        motion.goal = goal
        outcome = self._submit_request(motion)
        response.success = bool(outcome.get("success"))
        response.code = str(outcome.get("code") or "")
        response.message = str(outcome.get("message") or "")
        response.task_id = str(outcome.get("task_id") or "")
        response.plan_id = str(outcome.get("plan_id") or "")
        response.state = str(outcome.get("state") or self._state)
        if not response.success and response.code in self._STALE_TRAJECTORY_CODES:
            self._note_trajectory_failure(trajectory_id, response.code, response.message)
        with self._lock:
            current = self._trajectories.get(trajectory_id)
            if current is not None:
                response.trajectory = copy.deepcopy(current)
            response.state = str(response.state or self._state)
        return response

    @staticmethod
    def _validate_named_pose_positions(positions) -> tuple[bool, str, list[float]]:
        """Проверяет семь конечных положений пользовательской позиции."""
        values = [float(value) for value in positions]
        if len(values) != 7:
            return False, f"Ожидалось семь положений суставов, получено {len(values)}", []
        if not all(math.isfinite(value) for value in values):
            return False, "Положения суставов содержат нечисловое значение", []
        return True, "", values

    def _handle_manage_named_pose(self, request, response):
        """Обработчик /motion/named_poses: операции с штатными и пользовательскими позами."""
        operation = str(request.operation or "").strip().lower()
        name = str(request.name or "").strip()
        response.success = False
        response.code = "INVALID_REQUEST"
        response.message = "Операция с именованной позицией не выполнена"
        response.pose = NamedPoseRecord()
        response.poses = []
        if operation == "list":
            with self._lock:
                poses = [
                    copy.deepcopy(pose) for pose in self._builtin_poses.values()
                ] + [copy.deepcopy(pose) for pose in self._user_poses.values()]
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Получено именованных позиций: {len(poses)}"
            response.poses = poses
            return response
        if operation == "get":
            with self._lock:
                pose = self._builtin_poses.get(name) or self._user_poses.get(name)
                pose_copy = copy.deepcopy(pose) if pose is not None else None
            if pose_copy is None:
                response.code = "NAMED_POSE_NOT_FOUND"
                response.message = f"Именованная позиция '{name}' не найдена"
                return response
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Именованная позиция '{name}' прочитана"
            response.pose = pose_copy
            return response
        if operation in ("create", "update", "capture"):
            if not name:
                response.code = "INVALID_NAME"
                response.message = "Не указано имя именованной позиции"
                return response
            if name in self._builtin_poses:
                response.code = "NAMED_POSE_BUILTIN"
                response.message = (
                    f"Нельзя изменить или перезаписать штатную позицию '{name}': "
                    "она задана в SRDF и защищена"
                )
                return response
            if operation == "update":
                with self._lock:
                    existing = self._user_poses.get(name)
                    if existing is None:
                        response.code = "NAMED_POSE_NOT_FOUND"
                        response.message = f"Пользовательская позиция '{name}' не найдена"
                        return response
            response_payload = NamedPoseRecord()
            response_payload.name = name
            response_payload.builtin = False
            response_payload.joint_order = list(_JOINT_NAMES)
            now = self._now_msg()
            if operation == "capture":
                profile = None
                try:
                    profile = self._load_stop_profile()
                except Exception as exc:
                    response.code = MotionCode.PROFILE_INVALID
                    response.message = f"Профиль свежести обратной связи недействителен: {exc}"
                    return response
                gateway = self._gateway
                if gateway is None:
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = (
                        "Нет внутреннего шлюза привода: захват позы по свежим измерениям невозможен"
                    )
                    return response
                request_wall = time.monotonic()
                measurement = gateway.measurement_state(profile)
                if not measurement or not measurement.get("valid"):
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = (
                        "Нет корректных измерений всех семи суставов для захвата позиции"
                    )
                    return response
                if not measurement.get("fresh"):
                    stale = list(measurement.get("stale_joints") or [])
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = (
                        "Обратная связь устарела для захвата позиции по суставам: "
                        + ", ".join(stale)
                        + f" (порог {profile['stale_timeout']:.3f} с)"
                    )
                    return response
                measured_positions = [float(value) for value in measurement["q"]]
                if not all(math.isfinite(value) for value in measured_positions):
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = "Измеренные положения содержат нечисловое значение"
                    return response
                # Повторная проверка свежести непосредственно перед сохранением:
                # если данные истекли между запросом и захватом, поза не меняется.
                measurement_after = gateway.measurement_state(profile)
                elapsed_wall = time.monotonic() - request_wall
                if (
                    not measurement_after
                    or not measurement_after.get("valid")
                    or not measurement_after.get("fresh")
                    or elapsed_wall > max(float(profile["stale_timeout"]), 0.05)
                ):
                    stale = list((measurement_after or {}).get("stale_joints") or [])
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = (
                        "Свежесть обратной связи истекла между запросом и захватом позиции"
                        + (": " + ", ".join(stale) if stale else "")
                        + f" (порог {profile['stale_timeout']:.3f} с)"
                    )
                    return response
                measured_positions = [float(value) for value in measurement_after["q"]]
                ok, error_message, positions = self._validate_named_pose_positions(
                    measured_positions
                )
                if not ok:
                    response.code = MotionCode.FEEDBACK_STALE
                    response.message = f"Захват позиции отклонён: {error_message}"
                    return response
                for index, joint_name in enumerate(_JOINT_NAMES):
                    low = self._trajectory_limits["min_position"][index]
                    high = self._trajectory_limits["max_position"][index]
                    if positions[index] < low - 1e-6 or positions[index] > high + 1e-6:
                        response.code = "LIMIT_VIOLATION"
                        response.message = (
                            f"Измеренное положение {joint_name} вне допустимого диапазона"
                        )
                        return response
                with self._lock:
                    existing = self._user_poses.get(name)
                    record = copy.deepcopy(existing) if existing is not None else NamedPoseRecord()
                    record.name = name
                    record.builtin = False
                    record.group = (
                        str(request.group or "").strip()
                        or (str(existing.group) if existing is not None else "")
                        or self._planning_group
                    )
                    record.description = (
                        str(request.description or "").strip()
                        or (str(existing.description) if existing is not None else "")
                        or "Пользовательская позиция, захваченная по измерениям"
                    )
                    record.positions = [float(value) for value in positions]
                    record.joint_order = list(_JOINT_NAMES)
                    record.created_at = (
                        copy.deepcopy(existing.created_at) if existing is not None else now
                    )
                    record.modified_at = now
                    self._user_poses[name] = copy.deepcopy(record)
                response.success = True
                response.code = MotionCode.OK
                response.message = (
                    f"Пользовательская позиция '{name}' захвачена по свежим измеренным положениям"
                )
                response.pose = copy.deepcopy(record)
                return response
            if operation == "create":
                with self._lock:
                    if name in self._user_poses:
                        response.code = "NAMED_POSE_EXISTS"
                        response.message = f"Пользовательская позиция '{name}' уже существует"
                        return response
            ok, error_message, positions = self._validate_named_pose_positions(
                list(request.positions)
            )
            if not ok:
                response.code = "INVALID_POSE"
                response.message = error_message
                return response
            for index, joint_name in enumerate(_JOINT_NAMES):
                low = self._trajectory_limits["min_position"][index]
                high = self._trajectory_limits["max_position"][index]
                if positions[index] < low - 1e-6 or positions[index] > high + 1e-6:
                    response.code = "LIMIT_VIOLATION"
                    response.message = (
                        f"Положение {joint_name}={positions[index]:.6f} рад вне диапазона "
                        f"[{low:.6f}; {high:.6f}]"
                    )
                    return response
            with self._lock:
                existing = self._user_poses.get(name) if operation == "update" else None
                if operation == "update" and existing is None:
                    response.code = "NAMED_POSE_NOT_FOUND"
                    response.message = f"Пользовательская позиция '{name}' не найдена"
                    return response
                record = copy.deepcopy(existing) if existing is not None else NamedPoseRecord()
                record.name = name
                record.builtin = False
                record.group = (
                    str(request.group or "").strip()
                    or (str(existing.group) if existing is not None else "")
                    or self._planning_group
                )
                record.description = (
                    str(request.description or "").strip()
                    or (str(existing.description) if existing is not None else "")
                )
                record.positions = [float(value) for value in positions]
                record.joint_order = list(_JOINT_NAMES)
                record.created_at = (
                    copy.deepcopy(existing.created_at) if existing is not None else now
                )
                record.modified_at = now
                self._user_poses[name] = copy.deepcopy(record)
            response.success = True
            response.code = MotionCode.OK
            response.message = (
                f"Пользовательская позиция '{name}' создана"
                if operation == "create"
                else f"Пользовательская позиция '{name}' изменена"
            )
            response.pose = copy.deepcopy(record)
            return response
        if operation == "delete":
            if not name:
                response.code = "INVALID_NAME"
                response.message = "Не указано имя именованной позиции"
                return response
            if name in self._builtin_poses:
                response.code = "NAMED_POSE_BUILTIN"
                response.message = (
                    f"Нельзя удалить штатную позицию '{name}': она задана в SRDF и защищена"
                )
                return response
            with self._lock:
                record = self._user_poses.get(name)
                if record is None:
                    response.code = "NAMED_POSE_NOT_FOUND"
                    response.message = f"Пользовательская позиция '{name}' не найдена"
                    return response
                removed = copy.deepcopy(record)
                self._user_poses.pop(name, None)
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Пользовательская позиция '{name}' удалена"
            response.pose = removed
            return response
        response.code = "INVALID_OPERATION"
        response.message = f"Неизвестная операция с именованной позицией: '{operation}'"
        return response

    # ------------------------------------------------------------------
    # Раздел Servo
    # ------------------------------------------------------------------

    def _handle_start_servo(self, request: StartServo.Request, response: StartServo.Response):
        """Обработчик /motion/servo/start."""
        stream_id = str(request.stream_id or "").strip() or f"servo-{uuid.uuid4().hex[:8]}"
        source = str(request.source or "servo").strip() or "servo"
        timeout = float(request.timeout or 0.0)
        if timeout <= 0.0:
            timeout = self._servo_timeout
        timeout = max(0.05, min(timeout, self._servo_max_ttl))
        feedback_ok, feedback_code, feedback_message = (
            self._check_scene_feedback_for_motion()
        )
        if not feedback_ok:
            with self._lock:
                response.success = False
                response.code = feedback_code
                response.message = feedback_message
                response.status = self._build_status_locked()
            return response
        with self._lock:
            expected_revision = int(self._sim_revision)
            expected_epoch = int(self._sim_epoch)
        admitted, admit_code, admit_message, admission_token = self._admit_motion(
            f"servo-start-{stream_id}-{uuid.uuid4().hex[:8]}",
            revision=expected_revision,
            epoch=expected_epoch,
            message=f"Запуск сессии Servo '{stream_id}'",
            lease_timeout=1.0,
        )
        if not admitted:
            with self._lock:
                response.success = False
                response.code = admit_code
                response.message = admit_message
                response.status = self._build_status_locked()
            return response
        try:
            with self._lock:
                if self._locked or self._state == MotionState.LOCKED:
                    response.success = False
                    response.code = MotionCode.MOTION_LOCKED
                    response.message = "Servo отклонён: движение заблокировано Motion Manager"
                    response.status = self._build_status_locked()
                    return response
                if self._state == MotionState.STOPPING:
                    self._escalate_stop_latch_locked(
                        "Попытка запуска Servo во время STOPPING: ветка останова усилена до блокировки"
                    )
                    response.success = False
                    response.code = MotionCode.MOTION_BUSY
                    response.message = (
                        "Запуск Servo во время STOPPING отклонён: ветка останова усилена "
                        "до блокировки"
                    )
                    response.status = self._build_status_locked()
                    return response
                if self._state in (
                    MotionState.PLANNING,
                    MotionState.EXECUTING,
                    MotionState.FAULT,
                ):
                    response.success = False
                    response.code = MotionCode.OWNERSHIP_CONFLICT
                    response.message = (
                        "Конфликт владения движением: активна задача "
                        f"'{self._task_id}' (состояние {self._state}); "
                        "Servo отклонён без отложенного запуска"
                    )
                    response.status = self._build_status_locked()
                    self._recent_rejection = {
                        "code": response.code,
                        "message": response.message,
                    }
                    return response
                if self._state == MotionState.SERVO:
                    response.success = False
                    response.code = MotionCode.OWNERSHIP_CONFLICT
                    response.message = f"Servo уже активно с потоком '{self._active_servo_stream}'"
                    response.status = self._build_status_locked()
                    return response
                task_id = self._create_task_locked(
                    mode="servo", source=source, target_type="servo", state=MotionState.SERVO
                )
                self._task_id = task_id
                self._state = MotionState.SERVO
                self._owner = "servo"
                self._source = source
                self._mode = "servo"
                self._plan_id = ""
                self._code = "SERVO_ACTIVE"
                self._message = f"Servo захватил управление: поток '{stream_id}'"
                self._active_servo_stream = stream_id
                self._servo_sequence = 0
                self._servo_deadline = time.monotonic() + timeout
                self._servo_lockout_all = False
                self._recent_rejection = {"code": "", "message": ""}
                response.status = self._build_status_locked()
            self._trace_start("servo", source=source)
            self._trace_event("servo_start", stream_id=stream_id, source=source)
            self._publish_status()
            if self._gateway is not None:
                self._gateway.servo_pause(False)
            # Срок свежести команд отсчитывается после фактического снятия паузы
            # Servo, чтобы задержка запуска не приводила к ложному SERVO_TIMEOUT.
            with self._lock:
                if (
                    self._state == MotionState.SERVO
                    and self._active_servo_stream == stream_id
                ):
                    self._servo_deadline = time.monotonic() + timeout
            response.success = True
            response.code = MotionCode.OK
            response.message = f"Сессия Servo '{stream_id}' запущена"
            with self._lock:
                response.status = self._build_status_locked()
            return response
        finally:
            self._release_motion_admission(admission_token)

    def _servo_stamp_ok(self, header) -> tuple[bool, str]:
        """Отклоняет команду Servo прошлой эпохи или устаревшую метку времени."""
        try:
            sec = int(header.stamp.sec)
            nanosec = int(header.stamp.nanosec)
        except Exception:
            return True, ""
        if sec == 0 and nanosec == 0:
            return True, ""
        stamp = float(sec) + float(nanosec) * 1e-9
        # Клиенты публичного графа могут штамповать команды системными
        # часами, а не симуляционным временем: такие метки допустимы.
        if abs(stamp - time.time()) <= 300.0:
            return True, ""
        now_sim = self.get_clock().now().nanoseconds * 1e-9
        if now_sim <= 1e-6:
            return True, ""
        if stamp > now_sim + max(0.5, self._servo_command_ttl):
            return (
                False,
                "Метка времени команды Servo относится к прошлой эпохе или будущему "
                f"({stamp:.3f} > {now_sim:.3f} с): пакет отклонён без публикации в привод",
            )
        if now_sim - stamp > max(1.0, self._servo_max_ttl):
            return (
                False,
                "Метка времени команды Servo устарела на "
                f"{now_sim - stamp:.3f} с: пакет отклонён без публикации в привод",
            )
        return True, ""

    def _reject_servo_locked(self, code: str, message: str) -> None:
        """Фиксирует русскую причину отказа Servo в статусе под блокировкой."""
        self._recent_rejection = {"code": code, "message": message}
        self._code = code
        self._message = message

    def _on_standard_servo(self, command_type: str, msg) -> None:
        """Принимает стандартную команду Servo из публичного графа."""
        stamp_ok, stamp_message = self._servo_stamp_ok(getattr(msg, "header", None))
        if not stamp_ok:
            with self._lock:
                self._reject_servo_locked(MotionCode.SERVO_STALE_COMMAND, stamp_message)
            self._publish_status()
            return
        if command_type == "joints":
            cmd = JointJog()
            cmd.header = msg.header
            cmd.joint_names = list(msg.joint_names)
            cmd.displacements = [float(v) for v in msg.displacements]
            cmd.velocities = [float(v) for v in msg.velocities]
            cmd.duration = float(msg.duration)
        elif command_type == "twist":
            cmd = TwistStamped()
            cmd.header = msg.header
            cmd.twist = copy.deepcopy(msg.twist)
        else:
            cmd = PoseStamped()
            cmd.header = msg.header
            cmd.pose = copy.deepcopy(msg.pose)
        self._accept_servo_command(
            command_type,
            cmd,
            stream_id="",
            sequence=0,
            ttl=0.0,
            explicit=False,
        )

    def _on_servo_command(self, msg: ServoCommand) -> None:
        """Принимает унифицированную команду Servo из /motion/servo_command."""
        stamp_ok, stamp_message = self._servo_stamp_ok(msg.header)
        if not stamp_ok:
            with self._lock:
                self._reject_servo_locked(MotionCode.SERVO_STALE_COMMAND, stamp_message)
            self._publish_status()
            return
        command_type = str(msg.type or "").strip().lower()
        if command_type not in ("joints", "twist", "pose"):
            with self._lock:
                self._reject_servo_locked(
                    MotionCode.SERVO_INVALID_COMMAND,
                    f"Неизвестный тип команды Servo: '{msg.type}'",
                )
            self._publish_status()
            return
        if command_type == "joints":
            payload = copy.deepcopy(msg.joint_jog)
        elif command_type == "twist":
            payload = copy.deepcopy(msg.twist)
        else:
            payload = copy.deepcopy(msg.pose)
        self._accept_servo_command(
            command_type,
            payload,
            stream_id=str(msg.stream_id or "").strip(),
            sequence=int(msg.sequence),
            ttl=float(msg.ttl or 0.0),
            explicit=True,
        )

    def _validate_servo_payload(self, command_type: str, payload) -> tuple[bool, str]:
        """Проверяет числовость и структуру команды Servo."""
        if command_type == "joints":
            names = list(getattr(payload, "joint_names", []))
            velocities = list(getattr(payload, "velocities", []))
            displacements = list(getattr(payload, "displacements", []))
            if not names:
                return False, "Команда JointJog не содержит имён суставов"
            if len(names) != len(velocities) and len(names) != len(displacements):
                return (
                    False,
                    "Команда JointJog требует длины velocities или displacements, "
                    "совпадающей с joint_names",
                )
            if any(str(n) not in _JOINT_NAMES for n in names):
                return False, f"Команда JointJog содержит неизвестные суставы: {names}"
            for values in (velocities, displacements):
                if values and not all(math.isfinite(float(v)) for v in values):
                    return False, "Команда JointJog содержит нечисловое значение"
            return True, ""
        if command_type == "twist":
            values = [
                payload.twist.linear.x,
                payload.twist.linear.y,
                payload.twist.linear.z,
                payload.twist.angular.x,
                payload.twist.angular.y,
                payload.twist.angular.z,
            ]
            if not all(math.isfinite(float(v)) for v in values):
                return False, "Команда Twist содержит нечисловое значение"
            return True, ""
        values = [
            payload.pose.position.x,
            payload.pose.position.y,
            payload.pose.position.z,
            payload.pose.orientation.x,
            payload.pose.orientation.y,
            payload.pose.orientation.z,
            payload.pose.orientation.w,
        ]
        if not all(math.isfinite(float(v)) for v in values):
            return False, "Команда Pose содержит нечисловое значение"
        norm = math.sqrt(sum(float(v) ** 2 for v in values[3:7]))
        if norm < 1e-9:
            return False, "Кватернион команды Pose имеет нулевую длину"
        return True, ""

    def _accept_servo_command(
        self,
        command_type: str,
        payload,
        *,
        stream_id: str,
        sequence: int,
        ttl: float,
        explicit: bool,
    ) -> None:
        """Арбитрирует и пересылает команду Servo в домен привода."""
        valid, reason = self._validate_servo_payload(command_type, payload)
        if not valid:
            with self._lock:
                self._reject_servo_locked(MotionCode.SERVO_INVALID_COMMAND, reason)
            self._publish_status()
            return
        feedback_ok, feedback_code, feedback_message = (
            self._check_scene_feedback_for_motion()
        )
        if not feedback_ok:
            with self._lock:
                self._reject_servo_locked(feedback_code, feedback_message)
            self._publish_status()
            return
        with self._lock:
            expected_revision = int(self._sim_revision)
            expected_epoch = int(self._sim_epoch)
        request_id = (
            f"servo-{stream_id or 'auto'}-{int(sequence)}-{uuid.uuid4().hex[:8]}"
        )
        admitted, admit_code, admit_message, admission_token = self._admit_motion(
            request_id,
            revision=expected_revision,
            epoch=expected_epoch,
            message=f"Команда Servo '{command_type}'",
            lease_timeout=1.0,
        )
        if not admitted:
            with self._lock:
                self._reject_servo_locked(admit_code, admit_message)
            self._publish_status()
            return
        try:
            now = time.monotonic()
            blocked = False
            started_servo_trace = False
            with self._lock:
                if self._locked or self._state == MotionState.LOCKED:
                    self._reject_servo_locked(
                        MotionCode.MOTION_LOCKED,
                        "Команда Servo отклонена: движение заблокировано Motion Manager",
                    )
                    blocked = True
                elif self._state == MotionState.STOPPING:
                    self._escalate_stop_latch_locked(
                        "Команда Servo во время STOPPING: ветка останова усилена до блокировки"
                    )
                    self._reject_servo_locked(
                        MotionCode.MOTION_BUSY,
                        "Команда Servo во время STOPPING отклонена: ветка останова "
                        "усилена до блокировки",
                    )
                    blocked = True
                elif self._state == MotionState.SERVO:
                    if explicit and stream_id and stream_id != self._active_servo_stream:
                        self._reject_servo_locked(
                            MotionCode.SERVO_STREAM_MISMATCH,
                            "Команда Servo отклонена: поток "
                            f"'{stream_id}' не владеет движением "
                            f"(активен '{self._active_servo_stream}')",
                        )
                        blocked = True
                    elif explicit and sequence <= self._servo_sequence:
                        self._reject_servo_locked(
                            MotionCode.SERVO_STALE_SEQUENCE,
                            "Устаревшая или повторная команда Servo отклонена: "
                            f"sequence {sequence} <= последней {self._servo_sequence}",
                        )
                        blocked = True
                    else:
                        self._servo_sequence = max(self._servo_sequence, int(sequence))
                        effective_ttl = ttl if ttl > 0.0 else self._servo_command_ttl
                        effective_ttl = max(
                            0.05, min(float(effective_ttl), self._servo_max_ttl)
                        )
                        self._servo_deadline = now + effective_ttl
                        self._recent_rejection = {"code": "", "message": ""}
                        self._code = "SERVO_ACTIVE"
                        self._message = (
                            f"Servo активен: поток '{self._active_servo_stream}', "
                            f"команда '{command_type}'"
                        )
                else:
                    if self._servo_lockout_all:
                        self._reject_servo_locked(
                            MotionCode.SERVO_STALE_COMMAND,
                            "Запоздалая команда Servo отклонена: после останова "
                            "требуется новый запуск сессии /motion/servo/start",
                        )
                        blocked = True
                    elif self._state in (MotionState.IDLE, MotionState.READY):
                        if not stream_id:
                            stream_id = f"servo-{uuid.uuid4().hex[:8]}"
                        task_id = self._create_task_locked(
                            mode="servo",
                            source="servo",
                            target_type="servo",
                            state=MotionState.SERVO,
                        )
                        self._task_id = task_id
                        self._state = MotionState.SERVO
                        self._owner = "servo"
                        self._source = "servo"
                        self._mode = "servo"
                        self._plan_id = ""
                        self._active_servo_stream = stream_id
                        self._servo_sequence = max(0, int(sequence))
                        effective_ttl = ttl if ttl > 0.0 else self._servo_command_ttl
                        effective_ttl = max(
                            0.05, min(float(effective_ttl), self._servo_max_ttl)
                        )
                        self._servo_deadline = now + effective_ttl
                        self._code = "SERVO_ACTIVE"
                        self._message = (
                            f"Servo захватил управление первым пакетом потока '{stream_id}'"
                        )
                        self._recent_rejection = {"code": "", "message": ""}
                        started_servo_trace = True
                    else:
                        self._reject_servo_locked(
                            MotionCode.OWNERSHIP_CONFLICT,
                            "Конфликт владения движением: команда Servo отклонена, "
                            f"активна задача '{self._task_id}' (состояние {self._state}); "
                            "отложенный запуск не выполняется",
                        )
                        blocked = True
            if blocked:
                self._publish_status()
                return
            if started_servo_trace:
                self._trace_start("servo", source="servo")
                self._trace_event("servo_start", stream_id=stream_id, source="servo")
            # MoveIt Servo проверяет метку времени команды; диспетчер штампует
            # разрешённую команду текущим временем своего графа.
            try:
                if hasattr(payload, "header") and payload.header is not None:
                    payload.header.stamp = self.get_clock().now().to_msg()
            except Exception:
                pass
            with self._driver_lock:
                if self._gateway is None:
                    with self._lock:
                        self._reject_servo_locked(
                            MotionCode.SERVO_DRIVER_UNAVAILABLE,
                            "Внутренний шлюз привода недоступен для команды Servo",
                        )
                    self._publish_status()
                    return
                type_code = {"joints": 0, "twist": 1, "pose": 2}[command_type]
                if not self._gateway.servo_switch_type(type_code):
                    with self._lock:
                        self._reject_servo_locked(
                            MotionCode.SERVO_DRIVER_UNAVAILABLE,
                            "Не удалось переключить тип команды Servo в домене привода",
                        )
                    self._publish_status()
                    return
                if command_type == "joints":
                    self._gateway.servo_publish_joint_jog(payload)
                elif command_type == "twist":
                    self._gateway.servo_publish_twist(payload)
                else:
                    self._gateway.servo_publish_pose(payload)
            self._publish_status()
        finally:
            self._release_motion_admission(admission_token)

    def _handle_public_servo_pause(self, request: SetBool.Request, response: SetBool.Response):
        """Публичный /servo_node/pause_servo управляется только диспетчером."""
        if request.data:
            ok, _code, message = self._request_stop(
                "stop",
                "Пауза Servo по запросу: выполняется контролируемый останов",
                MotionCode.SERVO_PAUSE,
            )
            response.success = bool(ok)
            response.message = message
            return response
        response.success = False
        response.message = (
            "Возобновление Servo доступно только через /motion/servo/start "
            "после захвата владения"
        )
        return response

    def _handle_public_switch_type(
        self, request: ServoCommandType.Request, response: ServoCommandType.Response
    ):
        """Публичный /servo_node/switch_command_type с проверкой блокировки."""
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                response.success = False
                return response
            state = self._state
        if self._gateway is None:
            response.success = False
            return response
        if state not in (MotionState.SERVO, MotionState.IDLE, MotionState.READY):
            response.success = False
            return response
        response.success = self._gateway.servo_switch_type(int(request.command_type))
        return response

    # ------------------------------------------------------------------
    # Действия и сервисы совместимости
    # ------------------------------------------------------------------

    @staticmethod
    def _abc_to_quaternion(a: float, b: float, c: float):
        """Преобразует углы KUKA ABC (ZYX) в кватернион (x, y, z, w)."""
        cr, sr = math.cos(c / 2.0), math.sin(c / 2.0)
        cp, sp = math.cos(b / 2.0), math.sin(b / 2.0)
        cy, sy = math.cos(a / 2.0), math.sin(a / 2.0)
        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return x, y, z, w

    def _execute_pose_action(self, goal_handle):
        """Action-сервер /cobot/move_to_pose через единый Motion Manager."""
        req = goal_handle.request
        result = MoveToPose.Result()
        feedback = MoveToPose.Feedback()
        motion = MotionRequest()
        motion.mode = "plan_only" if req.plan_only else "plan_and_execute"
        motion.pipeline = str(req.pipeline or "")
        motion.planner_id = str(req.planner_id or "")
        motion.speed = float(req.speed or 0.0)
        motion.planning_time = float(req.planning_time or 0.0)
        motion.source = "ros_action:move_to_pose"
        goal = MotionGoal()
        goal.type = "pose"
        pose = PoseStamped()
        pose.header.frame_id = str(req.frame_id or self._default_frame)
        pose.pose.position.x = float(req.x)
        pose.pose.position.y = float(req.y)
        pose.pose.position.z = float(req.z)
        qx, qy, qz, qw = self._abc_to_quaternion(float(req.a), float(req.b), float(req.c))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose
        motion.goal = goal
        feedback.state = "planning"
        goal_handle.publish_feedback(feedback)
        outcome = self._submit_request(motion)
        if outcome["state"] == MotionState.EXECUTING:
            feedback.state = "executing"
            goal_handle.publish_feedback(feedback)
        result.success = bool(outcome["success"])
        result.code = outcome["code"]
        result.message = outcome["message"]
        feedback.state = "done"
        feedback.message = outcome["message"]
        goal_handle.publish_feedback(feedback)
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _execute_joints_action(self, goal_handle):
        """Action-сервер /cobot/move_to_joints через единый Motion Manager."""
        req = goal_handle.request
        result = MoveToJoints.Result()
        feedback = MoveToJoints.Feedback()
        motion = MotionRequest()
        motion.mode = "plan_only" if req.plan_only else "plan_and_execute"
        motion.pipeline = str(req.pipeline or "")
        motion.planner_id = str(req.planner_id or "")
        motion.speed = float(req.speed or 0.0)
        motion.planning_time = float(req.planning_time or 0.0)
        motion.source = "ros_action:move_to_joints"
        goal = MotionGoal()
        goal.type = "joints"
        goal.joints = [float(v) for v in req.joints]
        motion.goal = goal
        feedback.state = "planning"
        goal_handle.publish_feedback(feedback)
        outcome = self._submit_request(motion)
        if outcome["state"] == MotionState.EXECUTING:
            feedback.state = "executing"
            goal_handle.publish_feedback(feedback)
        result.success = bool(outcome["success"])
        result.code = outcome["code"]
        result.message = outcome["message"]
        feedback.state = "done"
        goal_handle.publish_feedback(feedback)
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _execute_motion_action(self, goal_handle):
        """Action-сервер /motion/execute через единый Motion Manager."""
        result = ExecuteMotion.Result()
        feedback = ExecuteMotion.Feedback()
        feedback.state = "accepted"
        goal_handle.publish_feedback(feedback)
        outcome = self._submit_request(goal_handle.request.request)
        result.success = bool(outcome["success"])
        result.code = outcome["code"]
        result.message = outcome["message"]
        result.state = outcome["state"]
        result.task_id = outcome["task_id"]
        result.plan_id = outcome["plan_id"]
        result.candidate = outcome["candidate"]
        result.plan = outcome["plan"]
        with self._lock:
            result.status = self._build_status_locked()
        feedback.state = outcome["state"]
        feedback.task_id = outcome["task_id"]
        feedback.plan_id = outcome["plan_id"]
        feedback.message = outcome["message"]
        goal_handle.publish_feedback(feedback)
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _on_action_cancel(self, goal_handle):
        """Отменяет активную задачу через контролируемый останов."""
        threading.Thread(
            target=self._request_stop,
            args=(
                "stop",
                "Отмена цели action-клиентом: контролируемый останов",
                MotionCode.CANCELED,
            ),
            daemon=True,
        ).start()
        return CancelResponse.ACCEPT

    def _execute_follow_joint_trajectory_action(self, goal_handle):
        """Action-сервер /motion/follow_joint_trajectory для MoveIt без прямого доступа к JTC."""
        request = goal_handle.request
        result = FollowJointTrajectory.Result()
        result.error_code = int(FollowJointTrajectory.Result.INVALID_GOAL)
        result.error_string = "Цель FollowJointTrajectory не выполнена Motion Manager"
        motion = MotionRequest()
        motion.mode = "plan_and_execute"
        motion.source = "ros_action:follow_joint_trajectory"
        motion.timeout = 15.0
        motion.goal.type = "trajectory"
        motion.goal.trajectory.joint_trajectory = copy.deepcopy(request.trajectory)
        try:
            outcome = self._submit_request(motion)
        except Exception as exc:
            message = f"Внутренняя ошибка Motion Manager при исполнении цели MoveIt: {exc}"
            result.error_string = message
            self.get_logger().error(message)
            goal_handle.abort()
            return result
        if bool(outcome.get("success")):
            result.error_code = int(FollowJointTrajectory.Result.SUCCESSFUL)
            result.error_string = ""
            goal_handle.succeed()
            return result
        result.error_code = int(FollowJointTrajectory.Result.INVALID_GOAL)
        result.error_string = str(
            outcome.get("message") or "Motion Manager отклонил цель FollowJointTrajectory"
        )
        cancel_requested = bool(getattr(goal_handle, "is_cancel_requested", False))
        if cancel_requested or str(outcome.get("code") or "") == MotionCode.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _on_follow_joint_trajectory_cancel(self, goal_handle):
        """Отмена цели MoveIt проходит через единый контролируемый останов."""
        threading.Thread(
            target=self._request_stop,
            args=(
                "stop",
                "Отмена цели MoveIt FollowJointTrajectory: контролируемый останов",
                MotionCode.CANCELED,
            ),
            daemon=True,
        ).start()
        return CancelResponse.ACCEPT

    def _log_joint_trajectory_topic_rejection(self, code: str, message: str) -> None:
        """Публикует понятную русскую причину отказа входа /motion/joint_trajectory."""
        self._recent_rejection = {"code": str(code), "message": str(message)}
        self.get_logger().error(
            f"Траектория /motion/joint_trajectory отклонена [{code}]: {message}"
        )

    def _build_joint_trajectory_topic_request(self, msg: JointTrajectory):
        """Проверяет сообщение /motion/joint_trajectory и строит MotionRequest.

        Одна точка трактуется как суставная цель: Motion Manager планирует её
        штатным планировщиком с проверкой лимитов, старта, сцены и коллизий.
        Две и более точек задают явную траекторию с проверкой времени, лимитов,
        скоростей/ускорений при наличии и коллизий по снимку сцены.
        """
        names = [str(name) for name in msg.joint_names]
        if (
            len(names) != len(_JOINT_NAMES)
            or len(set(names)) != len(names)
            or set(names) != set(_JOINT_NAMES)
        ):
            return (
                None,
                MotionCode.INVALID_REQUEST,
                (
                    "Список joint_names должен содержать ровно семь уникальных имён "
                    f"joint1…joint7; получено: {names}"
                ),
            )
        points = list(msg.points)
        if not points:
            return (
                None,
                MotionCode.INVALID_REQUEST,
                "Сообщение /motion/joint_trajectory не содержит точек",
            )
        index = {name: position for position, name in enumerate(names)}
        ordered_positions: list[list[float]] = []
        ordered_velocities: list[list[float]] = []
        ordered_accelerations: list[list[float]] = []
        ordered_effort: list[list[float]] = []
        times: list[float] = []
        has_velocities = False
        has_accelerations = False
        for point_index, point in enumerate(points):
            positions = list(point.positions)
            if len(positions) != len(_JOINT_NAMES) or not all(
                math.isfinite(float(value)) for value in positions
            ):
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    (
                        f"Точка {point_index} должна содержать семь конечных положений "
                        f"joint1…joint7 в радианах; получено {len(positions)}"
                    ),
                )
            ordered_positions.append(
                [float(positions[index[name]]) for name in _JOINT_NAMES]
            )
            for field_name, store, flag_name in (
                ("velocities", ordered_velocities, "velocities"),
                ("accelerations", ordered_accelerations, "accelerations"),
                ("effort", ordered_effort, "effort"),
            ):
                values = list(getattr(point, field_name))
                if values and len(values) != len(_JOINT_NAMES):
                    return (
                        None,
                        MotionCode.INVALID_REQUEST,
                        (
                            f"Точка {point_index} содержит {len(values)} значений {field_name} "
                            "вместо семи"
                        ),
                    )
                if values and not all(math.isfinite(float(value)) for value in values):
                    return (
                        None,
                        MotionCode.INVALID_REQUEST,
                        f"Точка {point_index} содержит нечисловое значение {field_name}",
                    )
                ordered = (
                    [float(values[index[name]]) for name in _JOINT_NAMES]
                    if values
                    else []
                )
                store.append(ordered)
                if values and flag_name == "velocities":
                    has_velocities = True
                if values and flag_name == "accelerations":
                    has_accelerations = True
            time_value = (
                float(point.time_from_start.sec)
                + float(point.time_from_start.nanosec) * 1e-9
            )
            if not math.isfinite(time_value) or time_value < 0.0:
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    (
                        f"Время time_from_start точки {point_index} должно быть "
                        "неотрицательным конечным числом в секундах"
                    ),
                )
            if times and time_value <= times[-1] + 1e-9:
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    (
                        f"Время точек траектории должно строго возрастать: точка {point_index} "
                        f"({time_value:.6f} с) не позже предыдущей ({times[-1]:.6f} с)"
                    ),
                )
            times.append(time_value)

        if len(points) == 1:
            velocities = ordered_velocities[0] if ordered_velocities else []
            accelerations = ordered_accelerations[0] if ordered_accelerations else []
            if any(abs(value) > 1e-9 for value in velocities) or any(
                abs(value) > 1e-9 for value in accelerations
            ):
                return (
                    None,
                    MotionCode.INVALID_REQUEST,
                    (
                        "Одноточечная траектория трактуется как суставная цель и требует "
                        "нулевых скоростей и ускорений; задайте не менее двух точек "
                        "для явной траектории"
                    ),
                )
            request = MotionRequest()
            request.mode = "plan_and_execute"
            request.pipeline = self._joint_trajectory_pipeline
            request.planner_id = self._joint_trajectory_planner
            request.speed = float(self._joint_trajectory_velocity_scale)
            request.accel_scale = float(self._joint_trajectory_acceleration_scale)
            request.planning_time = float(self._joint_trajectory_planning_time)
            request.timeout = max(float(self._joint_trajectory_planning_time), 15.0)
            request.smooth_ruckig = bool(self._joint_trajectory_smooth_ruckig)
            request.source = "ros_topic:motion/joint_trajectory:goal"
            request.goal.type = "joints"
            request.goal.joints = [float(value) for value in ordered_positions[0]]
            return request, MotionCode.OK, ""

        request = MotionRequest()
        request.mode = "plan_and_execute"
        request.source = "ros_topic:motion/joint_trajectory:trajectory"
        request.timeout = 15.0
        request.goal.type = "trajectory"
        joint_trajectory = request.goal.trajectory.joint_trajectory
        joint_trajectory.header = copy.deepcopy(msg.header)
        joint_trajectory.joint_names = list(_JOINT_NAMES)
        for point_index in range(len(points)):
            item = JointTrajectoryPoint()
            item.positions = [float(v) for v in ordered_positions[point_index]]
            if ordered_velocities[point_index]:
                item.velocities = [
                    float(v) for v in ordered_velocities[point_index]
                ]
            if ordered_accelerations[point_index]:
                item.accelerations = [
                    float(v) for v in ordered_accelerations[point_index]
                ]
            if ordered_effort[point_index]:
                item.effort = [float(v) for v in ordered_effort[point_index]]
            seconds = float(times[point_index])
            whole = int(math.floor(seconds))
            item.time_from_start.sec = whole
            item.time_from_start.nanosec = int(round((seconds - whole) * 1e9))
            if item.time_from_start.nanosec >= 1_000_000_000:
                item.time_from_start.sec += 1
                item.time_from_start.nanosec -= 1_000_000_000
            joint_trajectory.points.append(item)
        return request, MotionCode.OK, ""

    def _submit_joint_trajectory_topic_request(self, request: MotionRequest) -> None:
        """Исполняет проверенный запрос топика в фоне через единый _submit_request."""
        try:
            outcome = self._submit_request(request)
        except Exception as exc:
            self._log_joint_trajectory_topic_rejection(
                MotionCode.INVALID_REQUEST,
                f"Внутренняя ошибка обработки траектории: {exc}",
            )
            return
        if bool(outcome.get("success")):
            self.get_logger().info(
                "Траектория /motion/joint_trajectory выполнена: "
                f"{outcome.get('message')} (задача {outcome.get('task_id')})"
            )
            return
        self._log_joint_trajectory_topic_rejection(
            str(outcome.get("code") or MotionCode.INVALID_REQUEST),
            str(outcome.get("message") or "Motion Manager отклонил траекторию"),
        )

    def _on_joint_trajectory_topic(self, msg: JointTrajectory) -> None:
        """Публичный вход Foxglove /motion/joint_trajectory через Motion Manager."""
        request, code, message = self._build_joint_trajectory_topic_request(msg)
        if request is None:
            self._log_joint_trajectory_topic_rejection(code, message)
            return
        threading.Thread(
            target=self._submit_joint_trajectory_topic_request,
            args=(request,),
            daemon=True,
            name="motion_joint_trajectory_topic",
        ).start()

    def _handle_named(self, request: MoveToNamedPose.Request, response: MoveToNamedPose.Response):
        """Сервис /cobot/move_to_named через единый Motion Manager."""
        motion = MotionRequest()
        motion.mode = "plan_only" if request.plan_only else "plan_and_execute"
        motion.pipeline = str(request.pipeline or "")
        motion.planner_id = str(request.planner_id or "")
        motion.speed = float(request.speed or 0.0)
        motion.accel_scale = float(request.accel_scale or 0.0)
        motion.planning_time = float(request.planning_time or 0.0)
        motion.source = "ros_service:move_to_named"
        goal = MotionGoal()
        goal.type = "named"
        goal.named_target = str(request.name or "")
        motion.goal = goal
        outcome = self._submit_request(motion)
        response.success = bool(outcome["success"])
        response.code = outcome["code"]
        response.message = outcome["message"]
        return response

    def _handle_trigger_stop(self, request: Trigger.Request, response: Trigger.Response):
        """Сервис /cobot/stop: контролируемый останов через Motion Manager."""
        ok, _code, message = self._request_stop(
            "stop", "Запрошен останов движения (/cobot/stop)"
        )
        response.success = bool(ok)
        response.message = message
        return response


def _build_context(domain_id, signal_handlers: bool = False) -> Context:
    """Создаёт rclpy-контекст; None означает домен из окружения процесса."""
    context = Context()
    kwargs = {"context": context}
    if domain_id is not None:
        kwargs["domain_id"] = int(domain_id)
    try:
        from rclpy.signals import SignalHandlerOptions

        kwargs["signal_handler_options"] = (
            SignalHandlerOptions.ALL if signal_handlers else SignalHandlerOptions.NO
        )
    except Exception:
        pass
    try:
        rclpy.init(**kwargs)
    except Exception:
        kwargs.pop("signal_handler_options", None)
        rclpy.init(**kwargs)
    return context


def main(args=None):
    """Точка входа исполняемого узла motion_manager."""
    drive_domain = int(os.environ.get("IIWA_MOTION_DRIVE_DOMAIN", "0") or 0)
    public_ctx = _build_context(None, signal_handlers=True)
    drive_context = None
    public_node = None
    drive_node = None
    public_executor = None
    drive_executor = None
    try:
        drive_context = _build_context(drive_domain, signal_handlers=False)
        public_node = MotionManager(drive_domain, drive_context, public_context=public_ctx)
        drive_node = DriveGatewayNode(public_node)
        public_node.attach_gateway(drive_node)

        public_executor = MultiThreadedExecutor(num_threads=8, context=public_ctx)
        public_executor.add_node(public_node)
        drive_executor = SingleThreadedExecutor(context=drive_context)
        drive_executor.add_node(drive_node)

        def _spin_drive() -> None:
            """Крутит исполнитель домена привода до штатного завершения."""
            try:
                drive_executor.spin()
            except Exception:
                pass

        drive_thread = threading.Thread(
            target=_spin_drive, daemon=True, name="motion_drive_executor"
        )
        drive_thread.start()
        public_executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if public_executor is not None:
                public_executor.shutdown()
        except Exception:
            pass
        try:
            if drive_executor is not None:
                drive_executor.shutdown()
        except Exception:
            pass
        try:
            if public_node is not None:
                public_node.destroy_node()
        except Exception:
            pass
        try:
            if drive_node is not None:
                drive_node.destroy_node()
        except Exception:
            pass
        if drive_context is not None:
            try:
                rclpy.shutdown(context=drive_context)
            except Exception:
                pass
        try:
            rclpy.shutdown(context=public_ctx)
        except Exception:
            pass


if __name__ == "__main__":
    main()
