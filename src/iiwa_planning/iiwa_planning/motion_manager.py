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

Новый путь исполнения включается только явным launch-аргументом
motion_manager:=true в изолированных проверках до приёмки этапа 09.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import os
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import yaml

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointJog
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from moveit_msgs.msg import PlanningScene, RobotTrajectory
from moveit_msgs.srv import ServoCommandType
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
    MotionGoal,
    MotionRequest,
    MotionStatus,
    MotionTask,
    PlanCandidate,
    PlanRecord,
    PlanningGoal,
    PlanRequest,
    ServoCommand,
    StopFeedback,
)
from iiwa_msgs.srv import (
    ControlMotion,
    GetMotionStatus,
    GetSceneSnapshot,
    ListMotionTasks,
    ManagePlan,
    MoveToNamedPose,
    PlanMotion,
    StartServo,
    SubmitMotion,
)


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


_JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]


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


@dataclass
class StopOutcome:
    """Результат контролируемого останова для перехода состояния."""

    success: bool
    code: str
    message: str
    confirmed: bool
    max_velocity: float
    elapsed: float


class StopController:
    """Контроллер контролируемого останова — чистая точка расширения этапа 09.

    Этап 08 выполняет реальный останов привода (пауза Servo, отмена цели JTC,
    удержание текущей позиции) и подтверждает останов по обратной связи
    /joint_states. Этап 09 расширяет методы begin/apply/verify трассами семи
    осей, торможением по производным, приоритетом stop и ветвями
    stop -> IDLE / stop-and-lock -> LOCKED без переделки Motion Manager.
    """

    def __init__(
        self,
        manager: "MotionManager",
        *,
        velocity_tolerance: float,
        timeout: float,
        settle_samples: int = 2,
    ) -> None:
        self._manager = manager
        self._velocity_tolerance = float(velocity_tolerance)
        self._timeout = float(timeout)
        self._settle_samples = max(1, int(settle_samples))

    def begin(self, context: dict) -> None:
        """Начинает останов: переводит драйвер в безопасное удержание."""
        manager = self._manager
        gateway = manager._gateway
        if gateway is None:
            return
        if context.get("owner") == "servo" or context.get("mode") == "servo":
            try:
                gateway.servo_pause(True)
            except Exception:
                pass
        try:
            gateway.stop_trajectory()
        except Exception:
            pass
        joints = manager.current_joints()
        if joints is not None:
            try:
                gateway.send_hold_trajectory(joints, duration=0.0)
            except Exception:
                pass
        manager._publish_stop_feedback(
            phase="braking",
            branch=context["branch"],
            confirmed=False,
            elapsed=0.0,
            max_velocity=0.0,
            code=context.get("code", MotionCode.STOP_REQUESTED),
            message=context.get("message", "Выполняется контролируемый останов"),
        )

    def apply(self, context: dict) -> dict:
        """Этап 09 может переопределить торможение и трассы семи осей."""
        return context

    def verify(self, context: dict) -> StopOutcome:
        """Проверяет останов по реальной обратной связи скоростей суставов."""
        started = context["started"]
        deadline = started + self._timeout
        stable_count = 0
        max_velocity = float("inf")
        while time.monotonic() < deadline:
            joints = self._manager.current_joint_state()
            if joints is None:
                velocities = None
            else:
                velocities = [abs(float(v)) for v in joints.get("velocity", [])]
                if len(velocities) < 7:
                    velocities = None
            if velocities is not None:
                max_velocity = max(velocities)
                if max_velocity <= self._velocity_tolerance:
                    stable_count += 1
                else:
                    stable_count = 0
            else:
                max_velocity = float("inf")
            elapsed = time.monotonic() - started
            self._manager._publish_stop_feedback(
                phase="settling",
                branch=context["branch"],
                confirmed=False,
                elapsed=elapsed,
                max_velocity=0.0 if math.isinf(max_velocity) else max_velocity,
                code=context.get("code", MotionCode.STOP_REQUESTED),
                message="Ожидается подтверждение останова по скоростям суставов",
                joints=joints,
            )
            if stable_count >= self._settle_samples:
                elapsed = time.monotonic() - started
                if elapsed < 0.15:
                    time.sleep(min(0.15 - elapsed, max(0.0, deadline - time.monotonic())))
                    elapsed = time.monotonic() - started
                return StopOutcome(
                    success=True,
                    code=context.get("code", MotionCode.STOP_REQUESTED),
                    message="Контролируемый останов подтверждён: скорости суставов в допуске",
                    confirmed=True,
                    max_velocity=0.0 if math.isinf(max_velocity) else max_velocity,
                    elapsed=elapsed,
                )
            time.sleep(0.02)
        elapsed = time.monotonic() - started
        return StopOutcome(
            success=False,
            code=MotionCode.STOP_FAILED,
            message=(
                "Контролируемый останов не подтверждён за отведённый таймаут "
                f"{self._timeout:.3f} с: максимальная скорость суставов "
                f"{0.0 if math.isinf(max_velocity) else max_velocity:.4f} рад/с"
            ),
            confirmed=False,
            max_velocity=0.0 if math.isinf(max_velocity) else max_velocity,
            elapsed=elapsed,
        )

    def finish(self, context: dict, outcome: StopOutcome) -> StopOutcome:
        """Завершает останов и публикует итоговую обратную связь."""
        self._manager._publish_stop_feedback(
            phase="stopped" if outcome.success else "fault",
            branch=context["branch"],
            confirmed=outcome.confirmed,
            elapsed=outcome.elapsed,
            max_velocity=outcome.max_velocity,
            code=outcome.code,
            message=outcome.message,
            joints=self._manager.current_joint_state(),
        )
        return outcome

    def execute(self, context: dict) -> StopOutcome:
        """Выполняет полный цикл контролируемого останова."""
        context["started"] = time.monotonic()
        self.begin(context)
        context = self.apply(context)
        outcome = self.verify(context)
        return self.finish(context, outcome)


class DriveGatewayNode(Node):
    """Внутренний узел в домене привода: наблюдает счётчик и исполняет команды."""

    def __init__(self, manager: "MotionManager") -> None:
        super().__init__(
            "motion_drive_gateway",
            context=manager.drive_context,
            use_global_arguments=False,
        )
        self._manager = manager
        self._lock = threading.Lock()
        self._latest_joints = None
        self._command_count = 0
        self._seen_goal_ids: set[bytes] = set()
        self._active_goal_handle = None
        self._servo_type: Optional[int] = None
        self._cb_group = ReentrantCallbackGroup()

        qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_joint = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_clock = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_scene = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf_static = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Репликацию /clock, /tf и Planning Scene выполняет motion_domain_bridge;
        # шлюз менеджера отвечает только за команды привода и их учёт.
        self._joint_jog_pub = self.create_publisher(
            JointJog, "/servo_node/delta_joint_cmds", qos_cmd
        )
        self._twist_pub = self.create_publisher(
            TwistStamped, "/servo_node/delta_twist_cmds", qos_cmd
        )
        self._pose_pub = self.create_publisher(
            PoseStamped, "/servo_node/pose_target_cmds", qos_cmd
        )
        self._hold_pub = self.create_publisher(
            JointTrajectory, "/iiwa_arm_controller/joint_trajectory", qos_cmd
        )

        # Наблюдатель внутреннего графа привода: считает реально доставленные
        # команды JTC (топик команд и принятые цели action-сервера).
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

    def _on_joint_states(self, msg: JointState) -> None:
        """Сохраняет свежее состояние суставов привода для проверок менеджера."""
        with self._lock:
            self._latest_joints = {
                "name": list(msg.name),
                "position": [float(v) for v in msg.position],
                "velocity": [float(v) for v in msg.velocity],
            }
        return None

    def _on_controller_command(self, _msg: JointTrajectory) -> None:
        """Учитывает реальное сообщение команды, принятое приводом в его домене."""
        with self._lock:
            self._command_count += 1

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
        """Возвращает последнее состояние суставов внутреннего домена."""
        with self._lock:
            return copy.deepcopy(self._latest_joints)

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

    def send_hold_trajectory(self, joints: list[float], duration: float = 0.0) -> None:
        """Отправляет удерживающую точку в JTC для реального останова."""
        msg = JointTrajectory()
        msg.joint_names = list(_JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints[:7]]
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        sec = int(duration)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = int(round((duration - sec) * 1e9))
        msg.points.append(point)
        self._hold_pub.publish(msg)

    def stop_trajectory(self) -> None:
        """Отменяет активную цель FollowJointTrajectory в домене привода."""
        with self._lock:
            handle = self._active_goal_handle
        if handle is None:
            return
        try:
            cancel_future = handle.cancel_goal_async()
            self._wait_future(cancel_future, 1.0)
        except Exception:
            pass

    def execute_trajectory(self, trajectory: RobotTrajectory, cancel_event: threading.Event):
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
        send_future = self._follow_client.send_goal_async(goal)
        if not self._wait_future(send_future, 3.0):
            return False, MotionCode.EXECUTION_FAILED, "Таймаут отправки цели контроллеру"
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False, MotionCode.EXECUTION_FAILED, "Контроллер отклонил цель FollowJointTrajectory"
        with self._lock:
            self._active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        try:
            while not result_future.done():
                if cancel_event.is_set():
                    try:
                        cancel_future = goal_handle.cancel_goal_async()
                        self._wait_future(cancel_future, 1.0)
                    except Exception:
                        pass
                    return False, MotionCode.STOPPED, "Исполнение траектории остановлено"
                time.sleep(0.01)
            wrapped = result_future.result()
            if wrapped is None:
                return False, MotionCode.EXECUTION_FAILED, "Контроллер не вернул результат"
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
            with self._lock:
                self._active_goal_handle = None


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

        self._planning_group = str(self.get_parameter("planning_group").value)
        self._pose_link = str(self.get_parameter("pose_link").value)
        self._default_frame = str(self.get_parameter("default_frame").value)
        self._planning_frame = str(self.get_parameter("planning_frame").value)
        self._joint_limits_path = str(self.get_parameter("joint_limits_path").value)
        self._tools_path = str(self.get_parameter("tools_path").value)
        self._srdf_path = str(self.get_parameter("srdf_path").value)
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
        self._plans: dict[str, PlanRecord] = {}
        self._plan_order: list[str] = []
        self._active_servo_stream = ""
        self._servo_sequence = 0
        self._servo_deadline = 0.0
        self._servo_lockout_all = False
        self._stop_phase = ""
        self._stop_confirmed = False
        self._stop_branch = "stop"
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
        with self._lock:
            self._sim_available = True
            self._sim_revision = int(msg.revision)
            self._sim_epoch = int(msg.epoch)
            self._sim_consistent = bool(msg.consistent)
            self._sim_stale = bool(msg.stale)
            self._sim_code = str(msg.code or "")
            self._sim_message = str(msg.message or "")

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
        msg.tool_fingerprint = self._compute_tool_fingerprint()["fingerprint"]
        msg.revision = int(self._sim_revision)
        msg.epoch = int(self._sim_epoch)
        msg.drive_command_count = (
            int(self._gateway.drive_command_count()) if self._gateway is not None else 0
        )
        msg.task_count = len(self._tasks)
        msg.plan_count = len(self._plans)
        msg.stop_phase = self._stop_phase
        msg.stop_confirmed = bool(self._stop_confirmed)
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

    def _get_scene_snapshot(self, timeout: float = 5.0):
        """Запрашивает у планировщика снимок сцены и её ревизию/эпоху."""
        request = GetSceneSnapshot.Request()
        response, error = self._call_service_sync(
            self._scene_client, request, timeout, "/planning/scene_snapshot"
        )
        if error or response is None:
            return None, error or "нет ответа от сервиса снимка сцены"
        if not response.success:
            return None, response.message or "снимок сцены недоступен"
        return response, None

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
        previous_time = None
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
            point_time = (
                float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9
            )
            if previous_time is not None and point_time + 1e-9 < previous_time:
                return (
                    False,
                    MotionCode.INVALID_PLAN,
                    f"Время точки {point_index} траектории убывает",
                    [],
                )
            previous_time = point_time
            rows.append(ordered)
        return True, MotionCode.OK, "Траектория проверена", rows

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
    ) -> None:
        """Публикует StopFeedback в /motion/stop_feedback."""
        with self._lock:
            self._stop_phase = phase
            self._stop_confirmed = bool(confirmed)
            self._stop_branch = branch
            task_id = self._task_id
            plan_id = self._plan_id
            state = self._state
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
            return False, MotionCode.MOTION_BUSY, "Контролируемый останов уже выполняется"
        try:
            with self._lock:
                if self._state == MotionState.LOCKED and self._owner == "":
                    if branch == "stop_and_lock":
                        self._locked = True
                        return True, MotionCode.OK, "Движение уже заблокировано"
                    return True, MotionCode.OK, "Движение уже остановлено и заблокировано"
                previous_owner = self._owner
                previous_mode = self._mode
                task_id = self._task_id
                self._state = MotionState.STOPPING
                self._locked = bool(self._locked or branch == "stop_and_lock")
                self._code = code
                self._message = message
                self._stop_phase = "braking"
                self._stop_confirmed = False
                self._stop_branch = branch
                self._recent_rejection = {"code": "", "message": ""}
                self._execution_cancel.set()
            self._publish_status()
            context = {
                "branch": branch,
                "owner": previous_owner,
                "mode": previous_mode,
                "task_id": task_id,
                "plan_id": self._plan_id,
                "code": code,
                "message": message,
                "started": time.monotonic(),
            }
            outcome = self._stop_executor.execute(context)
            with self._lock:
                if outcome.success:
                    target_state = (
                        MotionState.LOCKED
                        if branch == "stop_and_lock" or self._locked
                        else MotionState.IDLE
                    )
                    self._state = target_state
                    self._stop_phase = "stopped"
                    self._stop_confirmed = True
                    self._code = "LOCKED" if target_state == MotionState.LOCKED else MotionCode.STOPPED
                    self._message = (
                        "Контролируемый останов выполнен; движение заблокировано"
                        if target_state == MotionState.LOCKED
                        else "Контролируемый останов выполнен"
                    )
                    self._owner = ""
                    self._source = ""
                    if task_id:
                        self._update_task_locked(
                            task_id,
                            state="STOPPED",
                            code=self._code,
                            message=self._message,
                        )
                else:
                    self._state = MotionState.FAULT
                    self._stop_phase = "fault"
                    self._stop_confirmed = False
                    self._code = MotionCode.STOP_FAILED
                    self._message = outcome.message
                    if task_id:
                        self._update_task_locked(
                            task_id,
                            state=MotionState.FAULT,
                            code=self._code,
                            message=self._message,
                        )
                self._active_servo_stream = ""
                self._servo_lockout_all = True
                self._servo_deadline = 0.0
            self._publish_status()
            return outcome.success, self._code, self._message
        finally:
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
        """Единая точка запроса останова с русской причиной."""
        if self._state_is_idle_or_ready():
            with self._lock:
                if self._state == MotionState.LOCKED:
                    if branch == "stop_and_lock":
                        self._locked = True
                        return True, MotionCode.OK, "Движение уже заблокировано"
                    return True, MotionCode.OK, "Движение уже остановлено и заблокировано"
                if branch == "stop_and_lock":
                    self._locked = True
                    self._state = MotionState.LOCKED
                    self._code = "LOCKED"
                    self._message = reason or "Движение заблокировано"
                    return True, MotionCode.OK, self._message
                self._state = MotionState.IDLE
                self._code = MotionCode.STOPPED
                self._message = reason or "Движение уже остановлено"
                return True, MotionCode.OK, self._message
        return self._perform_controlled_stop(
            branch,
            code or ("STOP_AND_LOCK" if branch == "stop_and_lock" else "STOP_REQUESTED"),
            reason
            or (
                "Контролируемый останов с блокировкой по запросу"
                if branch == "stop_and_lock"
                else "Контролируемый останов по запросу"
            ),
        )

    def _state_is_idle_or_ready(self) -> bool:
        """Проверяет отсутствие активного движения или останова."""
        with self._lock:
            return self._state in (
                MotionState.IDLE,
                MotionState.READY,
                MotionState.LOCKED,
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
        """Обработчик /motion/control: lock/unlock/stop/stop_and_lock/reset_fault."""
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
            with self._lock:
                if self._state in (MotionState.PLANNING, MotionState.STOPPING):
                    response.success = False
                    response.code = MotionCode.MOTION_BUSY
                    response.message = (
                        "Блокировка невозможна: дождитесь завершения текущей операции "
                        "планирования или останова"
                    )
                    response.status = self._build_status_locked()
                    return response
                active = self._state in (MotionState.EXECUTING, MotionState.SERVO)
            if active:
                ok, code, message = self._perform_controlled_stop(
                    "stop_and_lock",
                    MotionCode.LOCK_REQUESTED,
                    reason or "Блокировка движения по запросу: контролируемый останов",
                )
                with self._lock:
                    response.status = self._build_status_locked()
                response.success = bool(ok)
                response.code = code
                response.message = message
                return response
            with self._lock:
                self._locked = True
                self._state = MotionState.LOCKED
                self._code = "LOCKED"
                self._message = reason or "Движение заблокировано"
                self._owner = ""
                self._source = ""
                response.status = self._build_status_locked()
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = reason or "Движение заблокировано"
            return response
        if operation == "unlock":
            with self._lock:
                if self._state in (
                    MotionState.PLANNING,
                    MotionState.EXECUTING,
                    MotionState.SERVO,
                    MotionState.STOPPING,
                ):
                    response.success = False
                    response.code = MotionCode.MOTION_BUSY
                    response.message = "Снятие блокировки невозможно во время активного движения"
                    response.status = self._build_status_locked()
                    return response
                if self._state == MotionState.FAULT:
                    response.success = False
                    response.code = "FAULT_STATE"
                    response.message = "Сначала выполните сброс ошибки (reset_fault)"
                    response.status = self._build_status_locked()
                    return response
                self._locked = False
                if self._state == MotionState.LOCKED:
                    self._state = MotionState.IDLE
                self._code = MotionCode.OK
                self._message = "Блокировка снята"
                response.status = self._build_status_locked()
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Блокировка снята"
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
        if operation == "reset_fault":
            with self._lock:
                if self._state != MotionState.FAULT:
                    response.success = False
                    response.code = MotionCode.NOT_IN_FAULT
                    response.message = "Диспетчер не находится в состоянии FAULT"
                    response.status = self._build_status_locked()
                    return response
                self._state = MotionState.LOCKED if self._locked else MotionState.IDLE
                self._code = MotionCode.OK
                self._message = "Ошибка сброшена"
                self._stop_phase = ""
                self._stop_confirmed = False
                response.status = self._build_status_locked()
            self._publish_status()
            response.success = True
            response.code = MotionCode.OK
            response.message = "Ошибка сброшена"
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

    def _handle_list_tasks(self, request, response):
        """Обработчик /motion/tasks."""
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
        snapshot, snapshot_error = self._get_scene_snapshot(timeout=5.0)
        if snapshot is None:
            return (
                None,
                MotionCode.SCENE_STATE_UNAVAILABLE,
                "Не удалось получить снимок сцены для плана: "
                + (snapshot_error or "нет ответа"),
                candidate,
                None,
                None,
                None,
            )
        revision = int(snapshot.revision)
        epoch = int(snapshot.epoch)
        if int(getattr(candidate, "revision", 0) or 0) not in (0, revision):
            return (
                None,
                MotionCode.STALE_PLAN_SCENE,
                "Ревизия сцены изменилась во время планирования: план не сохранён",
                candidate,
                None,
                None,
                None,
            )
        if int(getattr(candidate, "epoch", 0) or 0) not in (0, epoch):
            return (
                None,
                MotionCode.STALE_PLAN_EPOCH,
                "Эпоха мира изменилась во время планирования: план не сохранён",
                candidate,
                None,
                None,
                None,
            )
        ok, code, message, rows = self._validate_trajectory(trajectory)
        if not ok:
            return None, code, message, candidate, None, None, None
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

    def _submit_request(self, request: MotionRequest) -> dict:
        """Общая реализация режимов plan_only/plan_and_execute/execute."""
        mode = str(request.mode or "").strip().lower()
        if mode not in ("plan_only", "plan_and_execute", "execute"):
            return self._reject_result(
                MotionCode.INVALID_MODE,
                (
                    f"Неизвестный режим исполнения '{request.mode}': "
                    "допустимы plan_only, plan_and_execute и execute"
                ),
                self._state,
            )
        if mode == "execute":
            return self._execute_stored_request(request)
        source = str(request.source or "ros").strip() or "ros"
        goal_type = str(request.goal.type or "target").strip().lower() or "target"
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                return self._reject_result(
                    MotionCode.MOTION_LOCKED,
                    "Движение заблокировано Motion Manager: выполните unlock",
                    self._state,
                )
            if self._state == MotionState.FAULT:
                return self._reject_result(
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
                return self._reject_result(code, message, self._state)
            previous_state = self._state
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
                self._update_task_locked(
                    task_id, state="FAILED", code=code, message=message
                )
            self._publish_status()
            return {
                "success": False,
                "code": code,
                "message": message,
                "state": self._state,
                "task_id": task_id,
                "plan_id": "",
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
            self._update_task_locked(
                task_id,
                state=MotionState.READY,
                plan_id=plan.plan_id,
                code=MotionCode.OK,
                message="План сохранён",
            )
        if mode == "plan_only":
            with self._lock:
                self._state = MotionState.READY
                self._owner = task_id
                self._code = MotionCode.OK
                self._message = (
                    f"План {plan.plan_id} сохранён (plan_only); "
                    "команды приводу не отправлялись"
                )
                self._update_task_locked(
                    task_id,
                    state=MotionState.READY,
                    plan_id=plan.plan_id,
                    code=MotionCode.OK,
                    message=self._message,
                )
            self._publish_status()
            return {
                "success": True,
                "code": MotionCode.OK,
                "message": self._message,
                "state": MotionState.READY,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "candidate": candidate,
                "plan": plan,
            }

        with self._lock:
            if self._state != MotionState.PLANNING or self._owner != task_id:
                return self._reject_result(
                    MotionCode.STOPPED,
                    "Планирование завершено после останова или смены владельца",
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
            self._update_task_locked(
                task_id,
                state=MotionState.EXECUTING,
                plan_id=plan.plan_id,
                code="EXECUTING",
                message=self._message,
            )
        self._publish_status()
        return self._run_plan(plan, task_id, mode, source, candidate)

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
                mode="execute", source=source, target_type="plan", state=MotionState.EXECUTING
            )
            self._task_id = task_id
            self._state = MotionState.EXECUTING
            self._owner = task_id
            self._source = source
            self._mode = "execute"
            self._plan_id = plan_id
            self._code = "CHECKING"
            self._message = f"Проверка сохранённого плана {plan_id} перед исполнением"
            self._recent_rejection = {"code": "", "message": ""}
            self._execution_cancel.clear()
            plan = copy.deepcopy(stored)
        self._publish_status()

        ok, code, message = self._recheck_plan(plan, request)
        if not ok:
            with self._lock:
                if self._owner == task_id and self._state == MotionState.EXECUTING:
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
        with self._lock:
            if self._state != MotionState.EXECUTING or self._owner != task_id:
                return self._reject_result(
                    MotionCode.STOPPED,
                    "Исполнение плана отменено до старта из-за останова или смены владельца",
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
        return self._run_plan(plan, task_id, "execute", source, PlanCandidate())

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
        snapshot, snapshot_error = self._get_scene_snapshot(timeout=5.0)
        if snapshot is None:
            return (
                False,
                MotionCode.SCENE_STATE_UNAVAILABLE,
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
        if int(snapshot.revision) != int(plan.revision):
            return (
                False,
                MotionCode.STALE_PLAN_SCENE,
                f"План {plan.plan_id} устарел: ревизия сцены изменилась с {plan.revision} "
                f"на {snapshot.revision}; выполните новое планирование",
            )
        if int(snapshot.epoch) != int(plan.epoch):
            return (
                False,
                MotionCode.STALE_PLAN_EPOCH,
                f"План {plan.plan_id} устарел: эпоха мира изменилась с {plan.epoch} "
                f"на {snapshot.epoch}; выполните новое планирование",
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

    def _run_plan(self, plan: PlanRecord, task_id: str, mode: str, source: str, candidate) -> dict:
        """Исполняет сохранённый план через внутренний шлюз и обновляет состояние."""
        if self._gateway is None:
            with self._lock:
                self._state = MotionState.FAULT
                self._code = MotionCode.DRIVER_UNAVAILABLE
                self._message = "Внутренний шлюз привода не подключён"
                self._owner = ""
                self._update_task_locked(
                    task_id, state=MotionState.FAULT, code=self._code, message=self._message
                )
                state_now = self._state
            self._publish_status()
            return {
                "success": False,
                "code": self._code,
                "message": self._message,
                "state": state_now,
                "task_id": task_id,
                "plan_id": plan.plan_id,
                "candidate": candidate,
                "plan": plan,
            }
        start_time = time.monotonic()
        success, code, message = self._gateway.execute_trajectory(
            plan.trajectory, self._execution_cancel
        )
        elapsed = time.monotonic() - start_time
        with self._lock:
            stop_requested = self._execution_cancel.is_set() or self._state != MotionState.EXECUTING
            if stop_requested:
                if self._state == MotionState.EXECUTING:
                    self._state = MotionState.IDLE
                    self._code = MotionCode.STOPPED
                    self._message = message or "Исполнение плана остановлено"
                    self._owner = ""
                result = {
                    "success": False,
                    "code": MotionCode.STOPPED,
                    "message": "Исполнение плана остановлено контролируемым остановом",
                    "state": self._state,
                    "task_id": task_id,
                    "plan_id": plan.plan_id,
                    "candidate": candidate,
                    "plan": plan,
                }
                self._update_task_locked(
                    task_id,
                    state="STOPPED",
                    code=MotionCode.STOPPED,
                    message=result["message"],
                )
            elif success:
                target_state = MotionState.LOCKED if self._locked else MotionState.IDLE
                self._state = target_state
                self._code = MotionCode.OK
                self._message = f"План {plan.plan_id} выполнен за {elapsed:.3f} с"
                self._owner = ""
                self._source = ""
                self._update_task_locked(
                    task_id,
                    state="DONE",
                    plan_id=plan.plan_id,
                    code=MotionCode.OK,
                    message=self._message,
                )
                result = {
                    "success": True,
                    "code": MotionCode.OK,
                    "message": self._message,
                    "state": self._state,
                    "task_id": task_id,
                    "plan_id": plan.plan_id,
                    "candidate": candidate,
                    "plan": plan,
                }
            else:
                self._state = MotionState.FAULT
                self._code = code or MotionCode.EXECUTION_FAILED
                self._message = message or "Исполнение плана завершилось ошибкой"
                self._owner = ""
                self._source = ""
                self._update_task_locked(
                    task_id,
                    state=MotionState.FAULT,
                    plan_id=plan.plan_id,
                    code=self._code,
                    message=self._message,
                )
                result = {
                    "success": False,
                    "code": self._code,
                    "message": self._message,
                    "state": self._state,
                    "task_id": task_id,
                    "plan_id": plan.plan_id,
                    "candidate": candidate,
                    "plan": plan,
                }
        self._publish_status()
        return result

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
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                response.success = False
                response.code = MotionCode.MOTION_LOCKED
                response.message = "Servo отклонён: движение заблокировано Motion Manager"
                response.status = self._build_status_locked()
                return response
            if self._state in (
                MotionState.PLANNING,
                MotionState.EXECUTING,
                MotionState.STOPPING,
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
        self._publish_status()
        if self._gateway is not None:
            self._gateway.servo_pause(False)
        response.success = True
        response.code = MotionCode.OK
        response.message = f"Сессия Servo '{stream_id}' запущена"
        with self._lock:
            response.status = self._build_status_locked()
        return response

    def _reject_servo_locked(self, code: str, message: str) -> None:
        """Фиксирует русскую причину отказа Servo в статусе под блокировкой."""
        self._recent_rejection = {"code": code, "message": message}
        self._code = code
        self._message = message

    def _on_standard_servo(self, command_type: str, msg) -> None:
        """Принимает стандартную команду Servo из публичного графа."""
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
        now = time.monotonic()
        blocked = False
        with self._lock:
            if self._locked or self._state == MotionState.LOCKED:
                self._reject_servo_locked(
                    MotionCode.MOTION_LOCKED,
                    "Команда Servo отклонена: движение заблокировано Motion Manager",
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
