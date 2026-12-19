#!/usr/bin/env python3
"""Сервер планирования и кинематики манипулятора iiwa.

Узел предоставляет явное планирование MoveIt (OMPL, Pilz PTP/LIN/CIRC и
Motion Sequence с blending, CHOMP, STOMP, Cartesian Path), кинематику
(FK, IK, Jacobian 6×7, преобразования фреймов, сингулярность и коллизии),
параллельных кандидатов с неизменяемым снимком, а также совместимые
действия управления движением. Планирование не отправляет цель контроллеру,
если запрос отклонён или задан режим plan_only.
"""

from __future__ import annotations

import copy
import json
import math
import os
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped, Transform
from moveit.core.kinematic_constraints import (
    construct_joint_constraint,
    construct_link_constraint,
)
from moveit.core.planning_scene import PlanningScene
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from std_srvs.srv import Trigger

from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    MotionPlanRequest,
    MotionSequenceItem,
    MotionSequenceRequest,
    PlanningScene as PlanningSceneMsg,
    RobotState as RobotStateMsg,
    RobotTrajectory,
)
from moveit_msgs.srv import GetCartesianPath, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

from iiwa_msgs.action import MoveToJoints, MoveToPose, PlanMotion as PlanMotionAction
from iiwa_msgs.msg import (
    PlanCandidate,
    PlanRequest,
    PlannerInfo,
    PlannerRegistry,
    PlanningGoal,
    PilzSegment,
    SimulationStatus,
)
from iiwa_msgs.srv import (
    CheckRobotState,
    ComputeFK,
    ComputeJacobian,
    GetFrameTransform,
    GetPlannerRegistry,
    MoveToNamedPose,
    PlanMotion,
    PlanParallel,
    PlanSequence,
    SmoothTrajectory,
    SolveIK,
    GetSceneSnapshot,
)

from iiwa_planning import planning_utils as utils
from iiwa_planning.planning_utils import PlanningCode, PlanningValidationError


_PLANNER_ERROR_MESSAGES = {
    -27: "планировщик не уложился в отведённое время",
    -6: "планировщик не смог построить траекторию",
    -2: "запрос недопустим для выбранного планировщика",
    -17: "недопустимое начальное состояние робота",
    -3: "неизвестная группа планирования",
    -1: "планирование завершилось неудачей",
    99999: "планировщик завершился с ошибкой",
}


def _abc_to_quaternion(a: float, b: float, c: float):
    """ZYX Euler (радианы, конвенция KUKA ABC) → (qx, qy, qz, qw)."""
    return Rotation.from_euler("ZYX", [a, b, c], degrees=False).as_quat()


def _set_candidate_base(candidate: PlanCandidate, entry: PlannerInfo | None, fallback_id: str = "") -> None:
    """Заполняет идентификацию кандидата из записи реестра."""
    if entry is not None:
        candidate.planner = entry.id
        candidate.pipeline = entry.pipeline
        candidate.planner_id = entry.planner_id
    else:
        candidate.planner = fallback_id


def _error_reason(code_value: int) -> str:
    """Русское пояснение кода ошибки MoveIt."""
    return _PLANNER_ERROR_MESSAGES.get(int(code_value), f"код ошибки MoveIt {code_value}")


class IiwaMotionServer(Node):
    """Сервер планирования, кинематики и совместимых действий iiwa."""

    def __init__(self):
        super().__init__(
            "iiwa_motion_server",
            automatically_declare_parameters_from_overrides=True,
        )
        self._plan_lock = threading.Lock()
        self._registry_lock = threading.Lock()
        self._registry = None
        self._service_clients = {}
        self._planning_action_clients = {}
        self._sim_revision = 0
        self._sim_epoch = 0
        self._sim_available = False
        self._setup_parameters()
        self._profile = utils.load_planning_profile(self._profile_path)
        self._setup_moveit()
        self._setup_simulation_subscription()
        self._setup_servers()
        self.get_logger().info(
            f"Сервер планирования iiwa запущен: pose_link={self._pose_link}, "
            f"group={self._planning_group}, профиль={self._profile_path}"
        )

    # ------------------------------------------------------------------
    # Параметры, MoveIt и подписки
    # ------------------------------------------------------------------

    def _param(self, name: str, default):
        """Возвращает параметр узла, объявляя его при отсутствии."""
        if self.has_parameter(name):
            return self.get_parameter(name).value
        return self.declare_parameter(name, default).value

    def _setup_parameters(self) -> None:
        self._pose_link = str(self._param("pose_link", "tcp"))
        self._planning_group = str(self._param("planning_group", "iiwa_arm"))
        self._default_frame = str(self._param("default_frame", "base_link"))
        self._planning_attempts = int(self._param("planning_attempts", 1))
        self._motion_manager_enabled = bool(self._param("motion_manager_enabled", False))
        profile_path = str(self._param("planning_profile_path", ""))
        if not profile_path:
            try:
                profile_path = str(
                    Path(get_package_share_directory("iiwa_config"))
                    / "config"
                    / "moveit"
                    / "planning_profile.yaml"
                )
            except Exception:
                profile_path = ""
        self._profile_path = profile_path
        # Скрытый планировщик по умолчанию запрещён контрактом.
        self._default_planner = ""

    def _setup_moveit(self) -> None:
        self._moveit = MoveItPy(node_name="iiwa_motion_server")
        self._arm = self._moveit.get_planning_component(self._planning_group)
        self._robot_model = self._moveit.get_robot_model()
        self._monitor = self._moveit.get_planning_scene_monitor()
        self._group = self._robot_model.get_joint_model_group(self._planning_group)
        try:
            self._joint_names = list(self._group.joint_model_names)
        except Exception:
            self._joint_names = [f"joint{i}" for i in range(1, 8)]
        if len(self._joint_names) != 7:
            self._joint_names = [f"joint{i}" for i in range(1, 8)]

    def _setup_simulation_subscription(self) -> None:
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_sub = self.create_subscription(
            SimulationStatus,
            "simulation/state",
            self._on_simulation_status,
            qos_latched,
        )

    def _on_simulation_status(self, msg: SimulationStatus) -> None:
        self._sim_revision = int(msg.revision)
        self._sim_epoch = int(msg.epoch)
        self._sim_available = True

    # ------------------------------------------------------------------
    # Сервисы и действия
    # ------------------------------------------------------------------

    def _setup_servers(self) -> None:
        cb = ReentrantCallbackGroup()
        # В режиме Motion Manager действия /cobot/* принадлежат диспетчеру,
        # чтобы старые клиенты не могли обойти единый владелец движения.
        if not self._motion_manager_enabled:
            ActionServer(
                self, MoveToPose, "cobot/move_to_pose", self._execute_pose,
                callback_group=cb,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
            ActionServer(
                self, MoveToJoints, "cobot/move_to_joints", self._execute_joints,
                callback_group=cb,
                goal_callback=lambda _: GoalResponse.ACCEPT,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
            )
        ActionServer(
            self, PlanMotionAction, "planning/plan_motion", self._execute_plan_motion,
            callback_group=cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )
        self.create_service(
            PlanMotion, "planning/plan", self._handle_plan_motion, callback_group=cb
        )
        self.create_service(
            PlanParallel, "planning/plan_parallel", self._handle_plan_parallel, callback_group=cb
        )
        self.create_service(
            ComputeFK, "planning/forward_kinematics", self._handle_fk, callback_group=cb
        )
        self.create_service(
            SolveIK, "planning/inverse_kinematics", self._handle_ik, callback_group=cb
        )
        self.create_service(
            ComputeJacobian, "planning/jacobian", self._handle_jacobian, callback_group=cb
        )
        self.create_service(
            GetFrameTransform, "planning/frame_transform", self._handle_frame_transform, callback_group=cb
        )
        self.create_service(
            CheckRobotState, "planning/check_state", self._handle_check_state, callback_group=cb
        )
        if not self._motion_manager_enabled:
            self.create_service(
                MoveToNamedPose, "cobot/move_to_named", self._handle_named, callback_group=cb
            )
            self.create_service(Trigger, "cobot/stop", self._handle_stop, callback_group=cb)
        self.create_service(
            GetSceneSnapshot, "planning/scene_snapshot", self._handle_scene_snapshot,
            callback_group=cb,
        )
        self._service_clients["smooth"] = self.create_client(
            SmoothTrajectory, "planning/smooth_ruckig", callback_group=cb
        )
        self._service_clients["sequence"] = self.create_client(
            PlanSequence, "planning/plan_pilz_sequence", callback_group=cb
        )
        self._service_clients["registry"] = self.create_client(
            GetPlannerRegistry, "planning/get_planners", callback_group=cb
        )
        self._service_clients["cartesian"] = self.create_client(
            GetCartesianPath, "compute_cartesian_path", callback_group=cb
        )
        self._service_clients["get_scene"] = self.create_client(
            GetPlanningScene, "get_planning_scene", callback_group=cb
        )

    # ------------------------------------------------------------------
    # Вспомогательные вызовы сервисов
    # ------------------------------------------------------------------

    def _wait_client(self, client, timeout: float) -> bool:
        """Ожидает готовности клиента без повторного запуска исполнителя."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if client.service_is_ready():
                return True
            time.sleep(0.02)
        return client.service_is_ready()

    def _call_sync(self, key: str, request, timeout: float):
        """Синхронно вызывает сервис в многопоточном исполнителе."""
        client = self._service_clients[key]
        if not self._wait_client(client, min(5.0, max(1.0, timeout))):
            return None, f"Сервис {client.srv_name} недоступен"
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None, f"Сервис {client.srv_name} не ответил за {timeout:.3f} с"
        try:
            return future.result(), None
        except Exception as exc:
            return None, f"Ошибка вызова {client.srv_name}: {exc}"

    def _ensure_registry(self):
        """Лениво загружает реестр планировщиков из planning_native."""
        if self._registry is not None:
            return self._registry
        with self._registry_lock:
            if self._registry is not None:
                return self._registry
            response, error = self._call_sync(
                "registry", GetPlannerRegistry.Request(), timeout=12.0
            )
            if error or response is None or not response.success:
                raise PlanningValidationError(
                    PlanningCode.REGISTRY_UNAVAILABLE,
                    "Реестр планировщиков недоступен: " + (error or (response.message if response else "нет ответа")),
                )
            self._registry = response.registry
            return self._registry

    def _allowed_ids_message(self, registry: PlannerRegistry) -> str:
        """Формирует список допустимых идентификаторов реестра."""
        ids = [entry.id for entry in registry.planners if entry.available]
        return ", ".join(ids)

    def _validate_selection(self, pipeline: str, planner_id: str) -> PlannerInfo:
        """Проверяет явный выбор pipeline/planner_id по реестру MoveIt."""
        registry = self._ensure_registry()
        pipeline = str(pipeline or "").strip()
        planner_id = str(planner_id or "").strip()
        allowed = self._allowed_ids_message(registry)
        if not pipeline or not planner_id:
            raise PlanningValidationError(
                PlanningCode.PLANNER_SELECTION_REQUIRED,
                "Не указан явный выбор планировщика: обязательны pipeline и planner_id. "
                f"Допустимые идентификаторы: {allowed}",
            )
        matching = None
        for entry in registry.planners:
            if entry.pipeline == pipeline and entry.planner_id == planner_id:
                matching = entry
                break
        if matching is None:
            raise PlanningValidationError(
                PlanningCode.PLANNER_NOT_FOUND,
                f"Планировщик '{pipeline}/{planner_id}' отсутствует в реестре MoveIt. "
                f"Допустимые идентификаторы: {allowed}",
            )
        if not matching.available:
            reason = matching.reason or "планировщик недоступен для группы iiwa_arm"
            raise PlanningValidationError(
                PlanningCode.PLANNER_INCOMPATIBLE,
                f"Планировщик '{pipeline}/{planner_id}' несовместим: {reason}. "
                f"Допустимые идентификаторы: {allowed}",
            )
        return matching

    def _check_goal_supported(self, entry: PlannerInfo, goal_type: str) -> None:
        """Проверяет поддержку типа цели выбранным планировщиком."""
        if goal_type not in list(entry.supported_goals):
            allowed = ",".join(entry.supported_goals)
            raise PlanningValidationError(
                PlanningCode.PLANNER_GOAL_UNSUPPORTED,
                f"Планировщик '{entry.id}' не поддерживает цель '{goal_type}' "
                f"(поддерживаются: {allowed})",
            )

    def _check_scene_expectation(self, expected_revision: int, expected_epoch: int) -> None:
        """Проверяет ожидаемую ревизию/эпоху сцены при ненулевых значениях."""
        expected_revision = int(expected_revision or 0)
        expected_epoch = int(expected_epoch or 0)
        if expected_revision == 0 and expected_epoch == 0:
            return
        if not self._sim_available:
            raise PlanningValidationError(
                PlanningCode.SCENE_STATE_UNAVAILABLE,
                "Состояние сцены недоступно: невозможно проверить ревизию и эпоху",
            )
        if expected_revision and expected_revision != self._sim_revision:
            raise PlanningValidationError(
                PlanningCode.STALE_SCENE_REVISION,
                f"Устаревшая ревизия сцены: ожидалась {expected_revision}, текущая {self._sim_revision}",
            )
        if expected_epoch and expected_epoch != self._sim_epoch:
            raise PlanningValidationError(
                PlanningCode.STALE_SCENE_EPOCH,
                f"Устаревшая эпоха мира: ожидалась {expected_epoch}, текущая {self._sim_epoch}",
            )

    def _parse_timeout(self, value, default: float | None = None) -> float:
        """Проверяет и возвращает положительный таймаут в допустимых границах профиля."""
        planning_profile = self._profile["planning"]
        timeout = float(value or 0.0)
        if timeout == 0.0:
            timeout = float(default if default is not None else planning_profile["planning_time"])
        if not math.isfinite(timeout):
            raise PlanningValidationError(PlanningCode.INVALID_TIMEOUT, "Таймаут планирования не является числом")
        minimum = float(planning_profile.get("min_timeout", 0.01))
        maximum = float(planning_profile.get("max_timeout", 60.0))
        if timeout < minimum or timeout > maximum:
            raise PlanningValidationError(
                PlanningCode.INVALID_TIMEOUT,
                f"Таймаут планирования {timeout:.3f} с выходит за границы [{minimum}; {maximum}] с",
            )
        return timeout

    def _validate_scaling(self, value, default: float) -> float:
        """Проверяет масштаб скорости/ускорения в диапазоне (0, 1]."""
        scale = float(value or 0.0)
        if scale == 0.0:
            scale = float(default)
        if not math.isfinite(scale) or scale <= 0.0 or scale > 1.0:
            raise PlanningValidationError(
                PlanningCode.INVALID_SCALING,
                f"Масштаб движения должен быть в диапазоне (0, 1], получено {scale}",
            )
        return scale

    def _validate_goal_numbers(self, goal: PlanningGoal) -> tuple[float, float, int, float]:
        """Проверяет числовые поля цели и возвращает масштабы, попытки и время."""
        profile = self._profile["planning"]
        velocity = self._validate_scaling(goal.velocity_scaling, profile["velocity_scaling"])
        acceleration = self._validate_scaling(goal.acceleration_scaling, profile["acceleration_scaling"])
        attempts = int(goal.planning_attempts) if goal.planning_attempts > 0 else int(profile["planning_attempts"])
        if attempts <= 0 or attempts > 100:
            raise PlanningValidationError(
                PlanningCode.INVALID_REQUEST,
                f"Недопустимое число попыток планирования: {attempts}",
            )
        planning_time = float(goal.planning_time or 0.0)
        if planning_time < 0.0 or not math.isfinite(planning_time):
            raise PlanningValidationError(
                PlanningCode.INVALID_REQUEST,
                "Время планирования должно быть неотрицательным конечным числом",
            )
        if planning_time == 0.0:
            planning_time = float(profile["planning_time"])
        return velocity, acceleration, attempts, planning_time

    # ------------------------------------------------------------------
    # Состояние, снимки и геометрия
    # ------------------------------------------------------------------

    def _current_joints_from_scene(self, ro) -> list[float]:
        """Возвращает текущие положения суставов группы из снимка сцены."""
        try:
            values = ro.current_state.get_joint_group_positions(self._planning_group)
            return utils.check_joint_vector(values)
        except Exception:
            return utils.check_joint_vector(
                self._arm.get_start_state().get_joint_group_positions(self._planning_group)
            )

    def _joints_from_state_msg(self, state_msg: RobotStateMsg) -> list[float]:
        """Извлекает положения суставов группы из moveit_msgs/RobotState."""
        names = list(state_msg.joint_state.name)
        positions = list(state_msg.joint_state.position)
        if len(names) == 0 or len(names) != len(positions):
            raise PlanningValidationError(
                PlanningCode.INVALID_START_STATE,
                "Снимок стартового состояния не содержит корректного списка суставов",
            )
        mapping = {str(name): float(value) for name, value in zip(names, positions)}
        if not all(name in mapping for name in self._joint_names):
            raise PlanningValidationError(
                PlanningCode.INVALID_START_STATE,
                "Снимок стартового состояния не содержит все суставы группы iiwa_arm",
            )
        q = [mapping[name] for name in self._joint_names]
        return utils.check_joint_vector(q, PlanningCode.INVALID_START_STATE)

    def _make_state(self, q: list[float]) -> RobotState:
        """Создаёт RobotState по положениям суставов группы."""
        state = RobotState(self._robot_model)
        state.set_joint_group_positions(self._planning_group, list(q))
        state.update()
        return state

    def _world_from_frame(self, ro, state: RobotState, frame: str) -> np.ndarray:
        """Возвращает матрицу T_world_frame для известного фрейма."""
        planning_frame = str(ro.planning_frame or "world")
        frame = str(frame or "").strip()
        if not frame or frame == planning_frame:
            return np.eye(4, dtype=float)
        if not ro.knows_frame_transform(frame):
            raise PlanningValidationError(
                PlanningCode.UNKNOWN_FRAME,
                f"Неизвестный фрейм '{frame}' для кадра планирования '{planning_frame}'",
            )
        try:
            matrix = np.asarray(state.get_global_link_transform(frame), dtype=float)
            if matrix.shape == (4, 4):
                return matrix
        except Exception:
            pass
        matrix = np.asarray(ro.get_frame_transform(frame), dtype=float)
        if matrix.shape != (4, 4):
            raise PlanningValidationError(
                PlanningCode.UNKNOWN_FRAME,
                f"Не удалось получить преобразование фрейма '{frame}'",
            )
        return matrix

    def _pose_to_world(self, pose_stamped: PoseStamped, ro, state: RobotState) -> Pose:
        """Преобразует PoseStamped в кадр планирования world."""
        matrix = utils.transform_pose_into_world(
            pose_stamped,
            lambda frame: self._world_from_frame(ro, state, frame),
        )
        pose = Pose()
        utils.matrix_to_pose(matrix, pose)
        return pose

    def _fk_pose(self, q: list[float], link: str) -> Pose:
        """Вычисляет позу ссылки для конфигурации суставов."""
        state = self._make_state(q)
        try:
            return state.get_pose(str(link))
        except Exception as exc:
            raise PlanningValidationError(
                PlanningCode.UNKNOWN_LINK,
                f"Неизвестная ссылка '{link}' в модели робота: {exc}",
            )

    def _jacobian_metrics(self, state: RobotState, link: str, reference_point=None, frame_state=None):
        """Вычисляет матрицу Якоби 6×7 и её сингулярные характеристики."""
        try:
            if reference_point is None:
                transform = np.asarray(state.get_global_link_transform(link), dtype=float)
                point = transform[:3, 3]
            else:
                point = np.asarray(reference_point, dtype=float)
            ref = np.array([[float(point[0])], [float(point[1])], [float(point[2])]], dtype=np.float64)
            matrix = np.asarray(
                state.get_jacobian(self._planning_group, link, ref, False),
                dtype=float,
            )
        except PlanningValidationError:
            raise
        except Exception as exc:
            raise PlanningValidationError(
                PlanningCode.UNKNOWN_LINK,
                f"Не удалось вычислить якобиан для ссылки '{link}': {exc}",
            )
        if matrix.shape != (6, 7):
            raise PlanningValidationError(
                PlanningCode.INVALID_REQUEST,
                f"Ожидался якобиан 6×7, получено {matrix.shape}",
            )
        singular_values = np.linalg.svd(matrix, compute_uv=False)
        min_value = float(singular_values[-1]) if len(singular_values) else 0.0
        max_value = float(singular_values[0]) if len(singular_values) else 0.0
        threshold = float(
            self._profile["kinematics"].get("singularity_min_singular_value", 0.05)
        )
        condition = float(max_value / min_value) if min_value > 1e-12 else 1e12
        return matrix, min_value, condition, bool(min_value < threshold)

    def _check_state_collision(self, ro, state: RobotState) -> bool:
        """Проверяет коллизии состояния в снимке Planning Scene."""
        try:
            return bool(ro.is_state_colliding(state, self._planning_group))
        except Exception:
            return bool(ro.is_state_valid(state, self._planning_group) is False)

    def _within_limits(self, q: list[float]) -> bool:
        """Проверяет положение суставов относительно границ модели MoveIt."""
        try:
            raw_bounds = self._group.active_joint_model_bounds
            bounds = []
            for item in raw_bounds:
                if isinstance(item, (list, tuple)):
                    bounds.extend(item)
                else:
                    bounds.append(item)
            if len(bounds) < len(q):
                return True
            for index, value in enumerate(q):
                bound = bounds[index]
                if getattr(bound, "position_bounded", False):
                    minimum = float(bound.min_position)
                    maximum = float(bound.max_position)
                    if value < minimum - 1e-6 or value > maximum + 1e-6:
                        return False
            return True
        except Exception:
            return True

    def _robot_state_msg(self, q: list[float]) -> RobotStateMsg:
        """Создаёт moveit_msgs/RobotState по положениям суставов."""
        msg = RobotStateMsg()
        msg.joint_state.name = list(self._joint_names)
        msg.joint_state.position = [float(value) for value in q]
        return msg

    def _build_scene_snapshot(self):
        """Возвращает неизменяемые снимки Planning Scene, текущих суставов и блокировку."""
        with self._monitor.read_only() as ro:
            scene_msg = copy.deepcopy(ro.planning_scene_message)
            current_q = self._current_joints_from_scene(ro)
            scene_copy = copy.deepcopy(ro)
        return scene_msg, current_q, scene_copy

    def _pose_goal_constraints(self, pose: Pose, frame_id: str, link_name: str, tolerance: float = 1e-3):
        """Строит moveit_msgs/Constraints для цели по позе."""
        from moveit_msgs.msg import OrientationConstraint, PositionConstraint

        constraints = Constraints()
        constraints.name = "goal_constraints"
        position = PositionConstraint()
        position.header.frame_id = frame_id
        position.link_name = link_name
        position.weight = 1.0
        volume = BoundingVolume()
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [float(tolerance)]
        volume.primitives.append(primitive)
        volume.primitive_poses.append(pose)
        position.constraint_region = volume
        constraints.position_constraints.append(position)
        orientation = OrientationConstraint()
        orientation.header.frame_id = frame_id
        orientation.link_name = link_name
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = float(tolerance)
        orientation.absolute_y_axis_tolerance = float(tolerance)
        orientation.absolute_z_axis_tolerance = float(tolerance)
        orientation.weight = 1.0
        constraints.orientation_constraints.append(orientation)
        return constraints

    def _joint_goal_constraints(self, q: list[float], tolerance: float = 1e-4):
        """Строит moveit_msgs/Constraints для цели по суставам."""
        state = self._make_state(q)
        return construct_joint_constraint(state, self._group, float(tolerance))

    def _make_plan_params(self, pipeline: str, planner_id: str, plan_time: float, velocity_scale: float, accel_scale: float | None = None) -> PlanRequestParameters:
        params = PlanRequestParameters(self._moveit, self._planning_group)
        params.planning_pipeline = pipeline
        params.planner_id = planner_id
        params.planning_time = float(plan_time)
        params.planning_attempts = self._planning_attempts
        params.max_velocity_scaling_factor = float(velocity_scale)
        params.max_acceleration_scaling_factor = float(accel_scale if accel_scale is not None else velocity_scale)
        return params

    # ------------------------------------------------------------------
    # Планирование: одиночный запрос
    # ------------------------------------------------------------------

    def _apply_ruckig(self, candidate: PlanCandidate, scene_msg: PlanningSceneMsg, velocity_scale: float, acceleration_scale: float) -> None:
        """Вызывает нативный сервис Ruckig и обновляет кандидата."""
        if not candidate.success or len(candidate.trajectory.joint_trajectory.points) < 2:
            return
        ruckig_profile = self._profile["ruckig"]
        request = SmoothTrajectory.Request()
        request.trajectory = candidate.trajectory
        request.planning_scene = scene_msg
        request.group_name = self._planning_group
        request.velocity_scaling_factor = float(velocity_scale)
        request.acceleration_scaling_factor = float(acceleration_scale)
        request.mitigate_overshoot = bool(ruckig_profile.get("mitigate_overshoot", True))
        request.overshoot_threshold = float(ruckig_profile.get("overshoot_threshold", 0.01))
        response, error = self._call_sync("smooth", request, timeout=15.0)
        if error or response is None:
            candidate.success = False
            candidate.code = PlanningCode.RUCKIG_FAILED
            candidate.message = "Сглаживание Ruckig недоступно: " + (error or "нет ответа")
            candidate.trajectory = RobotTrajectory()
            return
        if not response.success:
            candidate.success = False
            candidate.code = response.code or PlanningCode.RUCKIG_FAILED
            candidate.message = response.message or "Сглаживание Ruckig отклонило траекторию"
            candidate.trajectory = RobotTrajectory()
            return
        candidate.trajectory = response.trajectory
        candidate.success = True
        candidate.code = PlanningCode.OK
        candidate.message = (candidate.message + "; " if candidate.message else "") + response.message

    def _plan_cartesian(self, goal: PlanningGoal, start_q: list[float], scene_msg, velocity_scale, acceleration_scale, smooth_ruckig) -> PlanCandidate:
        """Планирует Cartesian Path через MoveIt и проверяет долю прохождения."""
        candidate = PlanCandidate()
        candidate.cartesian_fraction = 0.0
        candidate.revision = self._sim_revision
        candidate.epoch = self._sim_epoch
        profile = self._profile["planning"]
        if not goal.cartesian_poses:
            raise PlanningValidationError(
                PlanningCode.INVALID_REQUEST,
                "Для Cartesian Path нужна хотя бы одна точка пути",
            )
        max_step = float(goal.cartesian_max_step or 0.0)
        if max_step <= 0.0 or not math.isfinite(max_step):
            max_step = float(profile["cartesian_max_step"])
        min_fraction = float(goal.min_cartesian_fraction or 0.0)
        if min_fraction <= 0.0:
            min_fraction = float(profile["min_cartesian_fraction"])
        if not math.isfinite(min_fraction) or min_fraction <= 0.0 or min_fraction > 1.0:
            raise PlanningValidationError(
                PlanningCode.INVALID_REQUEST,
                f"Минимальная доля Cartesian Path должна быть в (0, 1], получено {min_fraction}",
            )
        with self._monitor.read_only() as ro:
            state = self._make_state(start_q)
            planning_frame = str(ro.planning_frame or "world")
            waypoints = []
            for item in goal.cartesian_poses:
                pose = self._pose_to_world(item, ro, state)
                waypoints.append(pose)
        request = GetCartesianPath.Request()
        request.header.frame_id = planning_frame
        request.start_state = self._robot_state_msg(start_q)
        request.group_name = self._planning_group
        request.link_name = self._pose_link
        request.waypoints = waypoints
        request.max_step = max_step
        request.avoid_collisions = bool(goal.avoid_collisions)
        if goal.use_path_constraints:
            request.path_constraints = goal.path_constraints
        request.max_velocity_scaling_factor = float(velocity_scale)
        request.max_acceleration_scaling_factor = float(acceleration_scale)
        start_time = time.monotonic()
        response, error = self._call_sync("cartesian", request, timeout=20.0)
        elapsed = time.monotonic() - start_time
        candidate.planning_time = elapsed
        if error or response is None:
            candidate.success = False
            candidate.code = PlanningCode.CARTESIAN_PATH_FAILED
            candidate.message = "Не удалось вычислить Cartesian Path: " + (error or "нет ответа")
            return candidate
        fraction = float(response.fraction)
        candidate.cartesian_fraction = fraction
        if fraction < min_fraction - 1e-9:
            candidate.success = False
            candidate.code = PlanningCode.CARTESIAN_PATH_PARTIAL
            candidate.message = (
                f"Cartesian Path пройден только на {fraction:.3f}, требуется не менее {min_fraction:.3f}; "
                "частичная траектория не возвращается и не исполняется"
            )
            candidate.trajectory = RobotTrajectory()
            return candidate
        if response.error_code.val != 1 or len(response.solution.joint_trajectory.points) < 2:
            candidate.success = False
            candidate.code = PlanningCode.CARTESIAN_PATH_FAILED
            candidate.message = (
                f"Cartesian Path не построен: {_error_reason(response.error_code.val)} "
                f"(код MoveIt {response.error_code.val})"
            )
            return candidate
        candidate.success = True
        candidate.code = PlanningCode.OK
        candidate.trajectory = response.solution
        points = len(response.solution.joint_trajectory.points)
        candidate.message = (
            f"Cartesian Path построен ({points} точек, доля {fraction:.3f} за {elapsed:.3f} с)"
        )
        if smooth_ruckig:
            self._apply_ruckig(candidate, scene_msg, velocity_scale, acceleration_scale)
        return candidate

    def _resolve_sequence_geometry(self, segments, start_pose: Pose, ro, start_state: RobotState):
        """Проверяет геометрию сегментов и возвращает длины и данные CIRC."""
        if not segments:
            raise PlanningValidationError(
                PlanningCode.INVALID_SEQUENCE,
                "Последовательность Motion Sequence не содержит сегментов",
            )
        planning_frame = str(ro.planning_frame or "world")
        current_pose = copy.deepcopy(start_pose)
        resolved = []
        lengths = []
        radii = []
        for index, segment in enumerate(segments):
            motion = str(segment.motion or "").strip().lower()
            goal_type = str(segment.goal_type or "").strip().lower()
            if motion not in ("ptp", "lin", "circ"):
                raise PlanningValidationError(
                    PlanningCode.INVALID_SEGMENT_MOTION,
                    f"Сегмент {index}: неизвестный тип движения '{segment.motion}' (допустимо ptp, lin, circ)",
                )
            if goal_type not in ("joints", "pose"):
                raise PlanningValidationError(
                    PlanningCode.INVALID_SEQUENCE,
                    f"Сегмент {index}: тип цели должен быть joints или pose",
                )
            if motion in ("lin", "circ") and goal_type != "pose":
                raise PlanningValidationError(
                    PlanningCode.INVALID_SEQUENCE,
                    f"Сегмент {index}: для {motion.upper()} требуется цель pose",
                )
            end_pose = None
            end_joints = None
            circ_info = None
            if goal_type == "joints":
                end_joints = utils.check_joint_vector(
                    list(segment.joints), PlanningCode.INVALID_SEQUENCE
                )
                end_pose = self._fk_pose(end_joints, self._pose_link)
            else:
                end_pose = self._pose_to_world(segment.pose, ro, start_state)
            if motion == "circ":
                center_pose = None
                intermediate_pose = None
                if segment.has_center:
                    center_pose = self._pose_to_world(segment.center, ro, start_state)
                if segment.has_intermediate:
                    intermediate_pose = self._pose_to_world(segment.intermediate, ro, start_state)
                circ_info = utils.validate_circ_geometry(
                    current_pose,
                    end_pose,
                    has_center=bool(segment.has_center),
                    center_pose=center_pose,
                    has_intermediate=bool(segment.has_intermediate),
                    intermediate_pose=intermediate_pose,
                )
                length = float(circ_info["arc_length"])
            else:
                length = float(
                    np.linalg.norm(utils.position_of_pose(end_pose) - utils.position_of_pose(current_pose))
                )
            resolved.append({
                "index": index,
                "motion": motion,
                "goal_type": goal_type,
                "end_pose": end_pose,
                "end_joints": end_joints,
                "circ_info": circ_info,
                "length": length,
                "segment": segment,
            })
            lengths.append(length)
            radii.append(float(segment.blend_radius))
            current_pose = end_pose
        utils.validate_last_blend_radius(radii)
        utils.check_blend_radii_overlap(lengths, radii)
        return resolved, planning_frame

    def _plan_sequence(self, goal: PlanningGoal, start_q: list[float], timeout: float, scene_msg: PlanningSceneMsg, velocity_scale, acceleration_scale, smooth_ruckig) -> PlanCandidate:
        """Планирует Motion Sequence реальным Pilz CommandListManager."""
        candidate = PlanCandidate()
        candidate.revision = self._sim_revision
        candidate.epoch = self._sim_epoch
        with self._monitor.read_only() as ro:
            state = self._make_state(start_q)
            start_pose = self._fk_pose(start_q, self._pose_link)
            resolved, planning_frame = self._resolve_sequence_geometry(
                goal.segments, start_pose, ro, state
            )
        sequence = MotionSequenceRequest()
        profile = self._profile["planning"]
        for item_info in resolved:
            index = item_info["index"]
            segment: PilzSegment = item_info["segment"]
            motion = item_info["motion"]
            planner_id = {"ptp": "PTP", "lin": "LIN", "circ": "CIRC"}[motion]
            seg_velocity = self._validate_scaling(
                segment.velocity_scaling or velocity_scale, profile["velocity_scaling"]
            )
            seg_acceleration = self._validate_scaling(
                segment.acceleration_scaling or acceleration_scale, profile["acceleration_scaling"]
            )
            request = MotionPlanRequest()
            request.group_name = self._planning_group
            request.pipeline_id = "pilz_industrial_motion_planner"
            request.planner_id = planner_id
            request.num_planning_attempts = int(goal.planning_attempts or profile["planning_attempts"])
            request.allowed_planning_time = float(goal.planning_time or min(timeout, profile["planning_time"]))
            request.max_velocity_scaling_factor = seg_velocity
            request.max_acceleration_scaling_factor = seg_acceleration
            if index == 0:
                request.start_state = self._robot_state_msg(start_q)
            if item_info["goal_type"] == "joints":
                request.goal_constraints.append(
                    self._joint_goal_constraints(item_info["end_joints"])
                )
            else:
                request.goal_constraints.append(
                    self._pose_goal_constraints(
                        item_info["end_pose"], planning_frame, self._pose_link
                    )
                )
            if motion == "circ":
                circ_info = item_info["circ_info"]
                request.path_constraints = utils.build_circ_path_constraints(
                    circ_info["name"],
                    circ_info["point"],
                    circ_info["radius"],
                    planning_frame,
                    self._pose_link,
                )
            item = MotionSequenceItem()
            item.req = request
            item.blend_radius = float(segment.blend_radius)
            sequence.items.append(item)

        service_request = PlanSequence.Request()
        service_request.planning_scene = scene_msg
        service_request.request = sequence
        service_request.group_name = self._planning_group
        start_time = time.monotonic()
        response, error = self._call_sync("sequence", service_request, timeout=max(timeout + 5.0, 15.0))
        elapsed = time.monotonic() - start_time
        candidate.planning_time = elapsed
        if error or response is None:
            candidate.success = False
            candidate.code = PlanningCode.PLANNING_FAILED
            candidate.message = "Сервис последовательности Pilz недоступен: " + (error or "нет ответа")
            return candidate
        if not response.success:
            candidate.success = False
            code_value = int(response.error_code)
            if code_value == -27:
                candidate.code = PlanningCode.PLANNER_TIMEOUT
                candidate.timed_out = True
            else:
                candidate.code = PlanningCode.PLANNING_FAILED
            candidate.message = response.message or "Планирование последовательности Pilz не выполнено"
            if candidate.message and not any("\u0400" <= ch <= "\u04ff" for ch in candidate.message):
                candidate.message = "Ошибка планирования последовательности Pilz: " + candidate.message
            candidate.trajectory = RobotTrajectory()
            return candidate
        candidate.success = True
        candidate.code = PlanningCode.OK
        candidate.trajectory = response.trajectory
        candidate.cartesian_fraction = 1.0
        points = len(response.trajectory.joint_trajectory.points)
        candidate.message = (
            f"Последовательность Pilz построена ({points} точек, {len(resolved)} сегментов, "
            f"blending проверен, {elapsed:.3f} с)"
        )
        if smooth_ruckig:
            self._apply_ruckig(candidate, scene_msg, velocity_scale, acceleration_scale)
        return candidate

    def _plan_single(self, request: PlanRequest) -> PlanCandidate:
        """Выполняет одиночный запрос планирования с проверками контракта."""
        registry = self._ensure_registry()
        entry = self._validate_selection(request.pipeline, request.planner_id)
        goal_type = str(request.goal.type or "").strip().lower()
        if goal_type not in ("joints", "pose", "named", "cartesian_path", "sequence"):
            raise PlanningValidationError(
                PlanningCode.INVALID_GOAL_TYPE,
                f"Неизвестный тип цели планирования: '{request.goal.type}'",
            )
        self._check_goal_supported(entry, goal_type)
        self._check_scene_expectation(request.expected_revision, request.expected_epoch)
        timeout = self._parse_timeout(request.timeout)
        velocity, acceleration, attempts, planning_time = self._validate_goal_numbers(request.goal)

        scene_msg, current_q, scene_copy = self._build_scene_snapshot()
        start_q = (
            self._joints_from_state_msg(request.start_state)
            if request.has_start_state
            else current_q
        )

        if goal_type == "sequence":
            candidate = self._plan_sequence(
                request.goal,
                start_q,
                timeout,
                scene_msg,
                velocity,
                acceleration,
                bool(request.smooth_ruckig),
            )
            _set_candidate_base(candidate, entry)
            candidate.revision = self._sim_revision
            candidate.epoch = self._sim_epoch
            return candidate
        if goal_type == "cartesian_path":
            candidate = self._plan_cartesian(
                request.goal,
                start_q,
                scene_msg,
                velocity,
                acceleration,
                bool(request.smooth_ruckig),
            )
            _set_candidate_base(candidate, entry)
            candidate.revision = self._sim_revision
            candidate.epoch = self._sim_epoch
            return candidate

        candidate = PlanCandidate()
        _set_candidate_base(candidate, entry)
        candidate.revision = self._sim_revision
        candidate.epoch = self._sim_epoch
        candidate.cartesian_fraction = 1.0
        candidate.planning_time = 0.0
        planning_time = min(planning_time, timeout)
        start_state = self._make_state(start_q)
        circ_constraints = None
        if entry.pipeline == "pilz_industrial_motion_planner" and entry.planner_id == "CIRC":
            with self._monitor.read_only() as ro:
                planning_frame = str(ro.planning_frame or "world")
                start_pose = self._fk_pose(start_q, self._pose_link)
                goal_pose = self._pose_to_world(request.goal.pose, ro, start_state)
                center_pose = (
                    self._pose_to_world(request.goal.center, ro, start_state)
                    if request.goal.has_center
                    else None
                )
                intermediate_pose = (
                    self._pose_to_world(request.goal.intermediate, ro, start_state)
                    if request.goal.has_intermediate
                    else None
                )
                circ_info = utils.validate_circ_geometry(
                    start_pose,
                    goal_pose,
                    has_center=bool(request.goal.has_center),
                    center_pose=center_pose,
                    has_intermediate=bool(request.goal.has_intermediate),
                    intermediate_pose=intermediate_pose,
                )
                circ_constraints = utils.build_circ_path_constraints(
                    circ_info["name"],
                    circ_info["point"],
                    circ_info["radius"],
                    planning_frame,
                    self._pose_link,
                )
        try:
            with self._plan_lock:
                with self._monitor.read_only() as ro:
                    planning_frame = str(ro.planning_frame or "world")
                self._arm.set_start_state(robot_state=start_state)
                if goal_type == "joints":
                    goal_joints = utils.check_joint_vector(list(request.goal.joints))
                    goal_state = self._make_state(goal_joints)
                    self._arm.set_goal_state(robot_state=goal_state)
                elif goal_type == "pose":
                    with self._monitor.read_only() as ro:
                        target_pose = self._pose_to_world(request.goal.pose, ro, start_state)
                    pose_stamped = PoseStamped()
                    pose_stamped.header.frame_id = planning_frame
                    pose_stamped.pose = target_pose
                    self._arm.set_goal_state(
                        pose_stamped_msg=pose_stamped, pose_link=self._pose_link
                    )
                else:
                    named = str(request.goal.named_target or "").strip()
                    if not named:
                        raise PlanningValidationError(
                            PlanningCode.INVALID_REQUEST,
                            "Не указано имя именованной цели",
                        )
                    try:
                        self._arm.set_goal_state(configuration_name=named)
                    except Exception as exc:
                        raise PlanningValidationError(
                            PlanningCode.INVALID_REQUEST,
                            f"Неизвестная именованная цель '{named}': {exc}",
                        )
                if circ_constraints is not None:
                    self._arm.set_path_constraints(circ_constraints)
                elif request.goal.use_path_constraints:
                    self._arm.set_path_constraints(request.goal.path_constraints)
                else:
                    self._arm.set_path_constraints(Constraints())
                params = PlanRequestParameters(self._moveit, self._planning_group)
                params.planning_pipeline = entry.pipeline
                params.planner_id = entry.planner_id
                params.planning_time = planning_time
                params.planning_attempts = attempts
                params.max_velocity_scaling_factor = velocity
                params.max_acceleration_scaling_factor = acceleration
                started = time.monotonic()
                plan_result = self._arm.plan(
                    single_plan_parameters=params, planning_scene=scene_copy
                )
                elapsed = time.monotonic() - started
        except PlanningValidationError:
            raise
        except Exception as exc:
            candidate.success = False
            candidate.code = PlanningCode.PLANNING_FAILED
            candidate.message = f"Ошибка вызова планировщика '{entry.id}': {exc}"
            return candidate
        candidate.planning_time = elapsed
        if not plan_result:
            code_value = -1
            try:
                code_value = int(plan_result.error_code.val)
            except Exception:
                pass
            candidate.success = False
            candidate.code = (
                PlanningCode.PLANNER_TIMEOUT if code_value == -27 else PlanningCode.PLANNING_FAILED
            )
            candidate.timed_out = code_value == -27
            candidate.message = (
                f"Планировщик '{entry.id}' не построил траекторию: {_error_reason(code_value)} "
                f"(код MoveIt {code_value})"
            )
            candidate.trajectory = RobotTrajectory()
            return candidate
        trajectory_msg = plan_result.trajectory.get_robot_trajectory_msg()
        candidate.success = True
        candidate.code = PlanningCode.OK
        candidate.trajectory = trajectory_msg
        points = len(trajectory_msg.joint_trajectory.points)
        candidate.message = (
            f"План построен планировщиком '{entry.id}' ({points} точек за {elapsed:.3f} с)"
        )
        if request.smooth_ruckig:
            self._apply_ruckig(candidate, scene_msg, velocity, acceleration)
        return candidate

    def _handle_plan_motion(self, request: PlanMotion.Request, response: PlanMotion.Response):
        """Обработчик сервиса /planning/plan."""
        try:
            candidate = self._plan_single(request.request)
            response.candidate = candidate
            response.success = bool(candidate.success)
            response.code = candidate.code
            response.message = candidate.message
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
            response.candidate = PlanCandidate()
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.PLANNING_FAILED
            response.message = f"Внутренняя ошибка планирования: {exc}"
            response.candidate = PlanCandidate()
        return response

    def _execute_plan_motion(self, goal_handle):
        """Действие PlanMotion: только планирование, без исполнения."""
        feedback = PlanMotionAction.Feedback()
        feedback.state = "validating"
        goal_handle.publish_feedback(feedback)
        result = PlanMotionAction.Result()
        try:
            candidate = self._plan_single(goal_handle.request.request)
            result.success = bool(candidate.success)
            result.code = candidate.code
            result.message = candidate.message
            result.candidate = candidate
        except PlanningValidationError as exc:
            result.success = False
            result.code = exc.code
            result.message = exc.message
            result.candidate = PlanCandidate()
        except Exception as exc:
            result.success = False
            result.code = PlanningCode.PLANNING_FAILED
            result.message = f"Внутренняя ошибка планирования: {exc}"
            result.candidate = PlanCandidate()
        feedback.state = "done"
        goal_handle.publish_feedback(feedback)
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    # ------------------------------------------------------------------
    # Параллельные кандидаты
    # ------------------------------------------------------------------

    def _collect_parameters(self) -> dict:
        """Собирает эффективные параметры узла в вложенный словарь."""
        result = self.list_parameters([], 20)
        names = list(result.names)
        if not names:
            return {}
        parameters = self.get_parameters(names)
        mapping = {}
        for name, parameter in zip(names, parameters):
            if "qos_overrides" in name or "event_callbacks" in name:
                continue
            value = parameter.value
            if isinstance(value, (bytes, bytearray)):
                value = value.decode("utf-8", errors="replace")
            elif isinstance(value, np.generic):
                value = value.item()
            mapping[name] = value
        nested = {}
        for name, value in mapping.items():
            parts = name.split(".")
            current = nested
            for part in parts[:-1]:
                if part not in current or not isinstance(current[part], dict):
                    current[part] = {}
                current = current[part]
            current[parts[-1]] = value
        return nested

    def _serialize_message(self, path: Path, message) -> None:
        """Сохраняет CDR-сообщение в файл."""
        from rclpy.serialization import serialize_message

        path.write_bytes(serialize_message(message))

    def _deserialize_message(self, path: Path, message_type):
        """Читает CDR-сообщение из файла."""
        from rclpy.serialization import deserialize_message

        return deserialize_message(path.read_bytes(), message_type)

    def _read_line_timeout(self, process, timeout: float) -> str | None:
        """Читает одну строку stdout процесса с таймаутом."""
        if process.stdout is None:
            return None
        deadline = time.monotonic() + timeout
        fd = process.stdout.fileno()
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], min(0.05, max(0.0, deadline - time.monotonic())))
            if ready:
                return process.stdout.readline()
            if process.poll() is not None:
                line = process.stdout.readline()
                return line if line else None
        return None

    def _kill_worker(self, process, log_handle) -> None:
        """Завершает группу процессов рабочего процесса."""
        if process is None:
            return
        try:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.0)
        except Exception:
            pass
        try:
            if process.stdin:
                process.stdin.close()
        except Exception:
            pass
        try:
            if process.stdout:
                process.stdout.close()
        except Exception:
            pass
        try:
            log_handle.close()
        except Exception:
            pass

    def _handle_plan_parallel(self, request: PlanParallel.Request, response: PlanParallel.Response) -> PlanParallel.Response:
        """Обработчик /planning/plan_parallel с изолированными процессами."""
        response.success = False
        response.code = PlanningCode.INVALID_REQUEST
        response.message = "Параллельное планирование не выполнено"
        response.revision = self._sim_revision
        response.epoch = self._sim_epoch
        workdir = None
        workers = []
        try:
            registry = self._ensure_registry()
            self._check_scene_expectation(request.expected_revision, request.expected_epoch)
            planners = [str(item or "").strip() for item in request.planners]
            if not planners:
                raise PlanningValidationError(
                    PlanningCode.PLANNER_SELECTION_REQUIRED,
                    "Не выбран ни один планировщик для параллельного расчёта. "
                    f"Допустимые идентификаторы: {self._allowed_ids_message(registry)}",
                )
            if len(set(planners)) != len(planners):
                raise PlanningValidationError(
                    PlanningCode.DUPLICATE_PLANNER,
                    "Список планировщиков содержит дубликаты; выберите каждого кандидата один раз",
                )
            entries = {}
            for item in planners:
                matching = None
                for entry in registry.planners:
                    if entry.id == item:
                        matching = entry
                        break
                allowed = self._allowed_ids_message(registry)
                if matching is None:
                    raise PlanningValidationError(
                        PlanningCode.PLANNER_NOT_FOUND,
                        f"Планировщик '{item}' отсутствует в реестре. Допустимые идентификаторы: {allowed}",
                    )
                if not matching.available:
                    raise PlanningValidationError(
                        PlanningCode.PLANNER_INCOMPATIBLE,
                        f"Планировщик '{item}' несовместим: {matching.reason or 'недоступен'}. "
                        f"Допустимые идентификаторы: {allowed}",
                    )
                entries[item] = matching
            goal_type = str(request.goal.type or "").strip().lower()
            if goal_type not in ("joints", "pose", "named"):
                raise PlanningValidationError(
                    PlanningCode.INVALID_GOAL_TYPE,
                    "Параллельный расчёт поддерживает цели joints, pose и named",
                )
            for entry in entries.values():
                self._check_goal_supported(entry, goal_type)
            self._validate_goal_numbers(request.goal)
            common_timeout = self._parse_timeout(request.timeout)
            if request.timeouts:
                if len(request.timeouts) != len(planners):
                    raise PlanningValidationError(
                        PlanningCode.INVALID_TIMEOUT,
                        "Число таймаутов кандидатов должно совпадать с числом планировщиков или быть пустым",
                    )
                timeouts = [self._parse_timeout(value) for value in request.timeouts]
            else:
                timeouts = [common_timeout for _ in planners]

            scene_msg, current_q, _ = self._build_scene_snapshot()
            start_q = (
                self._joints_from_state_msg(request.start_state)
                if request.has_start_state
                else current_q
            )
            base_params = self._collect_parameters()
            workdir = Path(tempfile.mkdtemp(prefix="iiwa_plan_parallel_", dir="/tmp"))
            scene_path = workdir / "scene.cdr"
            goal_path = workdir / "goal.cdr"
            self._serialize_message(scene_path, scene_msg)
            self._serialize_message(goal_path, request.goal)
            for index, planner_id in enumerate(planners):
                entry = entries[planner_id]
                node_name = f"planning_worker_{uuid.uuid4().hex[:10]}"
                worker_dir = workdir / f"worker_{index}"
                worker_dir.mkdir()
                request_path = worker_dir / "request.json"
                result_path = worker_dir / "result.json"
                trajectory_path = worker_dir / "trajectory.cdr"
                params_path = worker_dir / "params.yaml"
                log_path = worker_dir / "worker.log"
                request_payload = {
                    "node_name": node_name,
                    "pipeline": entry.pipeline,
                    "planner_id": entry.planner_id,
                    "goal_file": str(goal_path),
                    "scene_file": str(scene_path),
                    "start_joints": start_q,
                    "group_name": self._planning_group,
                    "pose_link": self._pose_link,
                    "timeout": float(timeouts[index]),
                }
                request_path.write_text(json.dumps(request_payload, ensure_ascii=False), encoding="utf-8")
                worker_params = copy.deepcopy(base_params)
                worker_params["use_sim_time"] = False
                params_payload = {node_name: {"ros__parameters": worker_params}}
                params_path.write_text(
                    yaml.safe_dump(params_payload, allow_unicode=True, sort_keys=False),
                    encoding="utf-8",
                )
                log_handle = open(log_path, "w", encoding="utf-8")
                command = [
                    sys.executable,
                    "-m",
                    "iiwa_planning.plan_worker",
                    "--request", str(request_path),
                    "--result", str(result_path),
                    "--trajectory", str(trajectory_path),
                    "--ros-args",
                    "--params-file", str(params_path),
                ]
                worker_env = os.environ.copy()
                parent_domain = int(worker_env.get("ROS_DOMAIN_ID", "0") or 0)
                worker_domain = 10 + (uuid.uuid4().int % 200)
                if worker_domain == parent_domain:
                    worker_domain = 10 + ((worker_domain - 9) % 200)
                worker_env["ROS_DOMAIN_ID"] = str(worker_domain)
                worker_env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
                process = subprocess.Popen(
                    command,
                    cwd=worker_dir,
                    env=worker_env,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=log_handle,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
                workers.append({
                    "index": index,
                    "id": planner_id,
                    "entry": entry,
                    "node_name": node_name,
                    "process": process,
                    "stdout": process.stdout,
                    "stdin": process.stdin,
                    "result_path": result_path,
                    "trajectory_path": trajectory_path,
                    "log_path": log_path,
                    "log_handle": log_handle,
                    "timeout": float(timeouts[index]),
                    "ready": False,
                    "done": False,
                    "started_at": None,
                    "deadline": None,
                    "timed_out": False,
                    "result": None,
                })

            # Ожидаем готовность всех рабочих процессов до запуска планирования.
            ready_deadline = time.monotonic() + 25.0
            for worker in workers:
                remaining = max(0.1, ready_deadline - time.monotonic())
                line = self._read_line_timeout(worker["process"], remaining)
                if line is not None and line.strip() == "READY":
                    worker["ready"] = True
                else:
                    worker["result"] = {
                        "success": False,
                        "code": PlanningCode.PLANNING_FAILED,
                        "message": (
                            f"Рабочий процесс планировщика '{worker['id']}' не подтвердил готовность: "
                            + self._tail_log(worker["log_path"])
                        ),
                        "timed_out": False,
                        "planning_time": 0.0,
                        "points": 0,
                    }

            started_at = time.monotonic()
            for worker in workers:
                if not worker["ready"]:
                    continue
                worker["started_at"] = started_at
                worker["deadline"] = started_at + worker["timeout"]
                try:
                    worker["stdin"].write("GO\n")
                    worker["stdin"].flush()
                except Exception as exc:
                    worker["result"] = {
                        "success": False,
                        "code": PlanningCode.PLANNING_FAILED,
                        "message": f"Не удалось запустить планирование '{worker['id']}': {exc}",
                        "timed_out": False,
                        "planning_time": 0.0,
                        "points": 0,
                    }

            # Собираем результаты и принудительно завершаем процессы по таймауту.
            while any(worker["ready"] and not worker["done"] for worker in workers):
                now = time.monotonic()
                for worker in workers:
                    if not worker["ready"] or worker["done"]:
                        continue
                    process = worker["process"]
                    if process.poll() is not None:
                        worker["done"] = True
                        try:
                            worker["result"] = json.loads(
                                worker["result_path"].read_text(encoding="utf-8")
                            )
                        except Exception as exc:
                            worker["result"] = {
                                "success": False,
                                "code": PlanningCode.PLANNING_FAILED,
                                "message": (
                                    f"Рабочий процесс '{worker['id']}' завершился без результата: {exc}; "
                                    + self._tail_log(worker["log_path"])
                                ),
                                "timed_out": False,
                                "planning_time": 0.0,
                                "points": 0,
                            }
                        continue
                    if worker["deadline"] is not None and now >= worker["deadline"]:
                        worker["done"] = True
                        worker["timed_out"] = True
                        worker["result"] = {
                            "success": False,
                            "code": PlanningCode.PLANNER_TIMEOUT,
                            "message": (
                                f"Планировщик '{worker['id']}' превысил таймаут {worker['timeout']:.3f} с "
                                "и был остановлен"
                            ),
                            "timed_out": True,
                            "planning_time": worker["timeout"],
                            "points": 0,
                        }
                        self._kill_worker(process, worker["log_handle"])
                time.sleep(0.01)

            candidates = []
            success_count = 0
            for worker in workers:
                entry = worker["entry"]
                result_data = worker["result"] or {
                    "success": False,
                    "code": PlanningCode.PLANNING_FAILED,
                    "message": f"Кандидат '{worker['id']}' не вернул результат",
                    "timed_out": False,
                    "planning_time": 0.0,
                    "points": 0,
                }
                candidate = PlanCandidate()
                _set_candidate_base(candidate, entry)
                candidate.revision = self._sim_revision
                candidate.epoch = self._sim_epoch
                candidate.success = bool(result_data.get("success", False)) and not worker["timed_out"]
                candidate.code = str(result_data.get("code") or PlanningCode.PLANNING_FAILED)
                candidate.message = str(result_data.get("message") or "")
                if candidate.message and not any("\u0400" <= ch <= "\u04ff" for ch in candidate.message):
                    candidate.message = "Ошибка планировщика: " + candidate.message
                candidate.timed_out = bool(worker["timed_out"] or result_data.get("timed_out", False))
                candidate.planning_time = float(result_data.get("planning_time", 0.0) or 0.0)
                candidate.cartesian_fraction = 1.0 if candidate.success else 0.0
                if candidate.success:
                    try:
                        candidate.trajectory = self._deserialize_message(
                            worker["trajectory_path"], RobotTrajectory
                        )
                        points = len(candidate.trajectory.joint_trajectory.points)
                        if points < 2:
                            candidate.success = False
                            candidate.code = PlanningCode.PLANNING_FAILED
                            candidate.message = f"Планировщик '{entry.id}' вернул пустую траекторию"
                            candidate.trajectory = RobotTrajectory()
                    except Exception as exc:
                        candidate.success = False
                        candidate.code = PlanningCode.PLANNING_FAILED
                        candidate.message = f"Не удалось прочитать траекторию '{entry.id}': {exc}"
                        candidate.trajectory = RobotTrajectory()
                if candidate.success and request.smooth_ruckig:
                    self._apply_ruckig(
                        candidate,
                        scene_msg,
                        float(request.goal.velocity_scaling or self._profile["planning"]["velocity_scaling"]),
                        float(request.goal.acceleration_scaling or self._profile["planning"]["acceleration_scaling"]),
                    )
                if candidate.success:
                    success_count += 1
                else:
                    self.get_logger().error(
                        f"Кандидат {entry.id} завершился ошибкой {candidate.code}: {candidate.message}"
                    )
                candidates.append(candidate)
            response.success = True
            response.code = PlanningCode.OK
            response.message = (
                f"Параллельный расчёт завершён: успешно {success_count} из {len(candidates)} кандидатов; "
                "победитель автоматически не выбирается"
            )
            response.candidates = candidates
            response.revision = self._sim_revision
            response.epoch = self._sim_epoch
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
            response.candidates = []
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.PLANNING_FAILED
            response.message = f"Внутренняя ошибка параллельного планирования: {exc}"
            response.candidates = []
        finally:
            for worker in workers:
                process = worker.get("process")
                if process is not None and process.poll() is None:
                    self._kill_worker(process, worker["log_handle"])
                else:
                    try:
                        if worker.get("stdin"):
                            worker["stdin"].close()
                    except Exception:
                        pass
                    try:
                        if worker.get("stdout"):
                            worker["stdout"].close()
                    except Exception:
                        pass
                    try:
                        worker["log_handle"].close()
                    except Exception:
                        pass
            if workdir is not None:
                try:
                    import shutil

                    shutil.rmtree(workdir, ignore_errors=True)
                except Exception:
                    pass
        return response

    @staticmethod
    def _tail_log(path: Path, limit: int = 500) -> str:
        """Возвращает последние символы журнала рабочего процесса."""
        try:
            text = path.read_text(encoding="utf-8", errors="replace")
        except Exception:
            return ""
        text = text.strip()
        return text[-limit:] if len(text) > limit else text

    # ------------------------------------------------------------------
    # Кинематика
    # ------------------------------------------------------------------

    def _kinematics_common(self, q_values):
        q = utils.check_joint_vector(q_values)
        state = self._make_state(q)
        return q, state

    def _handle_fk(self, request: ComputeFK.Request, response: ComputeFK.Response) -> ComputeFK.Response:
        try:
            q, state = self._kinematics_common(request.joint_positions)
            link = str(request.link_name or self._pose_link)
            frame = str(request.frame_id or self._profile["planning"].get("planning_frame", "world"))
            try:
                pose = state.get_pose(link)
            except Exception as exc:
                raise PlanningValidationError(
                    PlanningCode.UNKNOWN_LINK,
                    f"Неизвестная ссылка '{link}': {exc}",
                )
            matrix = utils.pose_to_matrix(pose)
            with self._monitor.read_only() as ro:
                planning_frame = str(ro.planning_frame or "world")
                if frame != planning_frame:
                    world_from_frame = self._world_from_frame(ro, state, frame)
                    matrix = utils.invert_transform(world_from_frame) @ matrix
                collision_free = (
                    not self._check_state_collision(ro, state)
                    if request.check_collisions
                    else True
                )
            _, min_singular, condition, singular = self._jacobian_metrics(state, link)
            response.success = True
            response.code = PlanningCode.STATE_COLLISION if not collision_free else PlanningCode.OK
            response.message = (
                "Прямая кинематика вычислена"
                if collision_free
                else "Прямая кинематика вычислена, состояние находится в коллизии"
            )
            response.pose.header.frame_id = frame
            response.pose.header.stamp = self.get_clock().now().to_msg()
            utils.matrix_to_pose(matrix, response.pose.pose)
            response.collision_free = bool(collision_free)
            response.min_singular_value = float(min_singular)
            response.condition_number = float(condition)
            response.singular = bool(singular)
            response.revision = self._sim_revision
            response.epoch = self._sim_epoch
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.INVALID_REQUEST
            response.message = f"Ошибка прямой кинематики: {exc}"
        return response

    def _handle_ik(self, request: SolveIK.Request, response: SolveIK.Response) -> SolveIK.Response:
        try:
            utils.check_pose(request.target_pose.pose)
            link = str(request.link_name or self._pose_link)
            seed = (
                utils.check_joint_vector(list(request.seed_positions))
                if request.use_seed
                else [0.0] * 7
            )
            timeout = float(request.timeout or 0.0)
            if timeout <= 0.0:
                timeout = float(self._profile["kinematics"].get("ik_timeout", 0.2))
            if not math.isfinite(timeout) or timeout <= 0.0 or timeout > 10.0:
                raise PlanningValidationError(
                    PlanningCode.INVALID_TIMEOUT,
                    f"Недопустимый таймаут решения ИК: {timeout}",
                )
            state = self._make_state(seed)
            with self._monitor.read_only() as ro:
                planning_frame = str(ro.planning_frame or "world")
                target_pose = self._pose_to_world(request.target_pose, ro, state)
                target_matrix = utils.pose_to_matrix(target_pose)
                solver_state = self._make_state(seed)
                try:
                    found = bool(
                        solver_state.set_from_ik(
                            self._planning_group, target_pose, link, timeout
                        )
                    )
                except Exception:
                    found = False
                if not found:
                    response.success = False
                    response.reachable = False
                    response.code = PlanningCode.IK_UNREACHABLE
                    response.message = (
                        f"Цель недостижима: обратная кинематика не нашла решения для '{link}' "
                        f"за {timeout:.3f} с"
                    )
                    response.revision = self._sim_revision
                    response.epoch = self._sim_epoch
                    return response
                solver_state.update()
                solution = utils.check_joint_vector(
                    solver_state.get_joint_group_positions(self._planning_group)
                )
                fk_pose = solver_state.get_pose(link)
                position_error, orientation_error = utils.pose_error(fk_pose, target_pose)
                _, min_singular, condition, singular = self._jacobian_metrics(solver_state, link)
                colliding = (
                    self._check_state_collision(ro, solver_state)
                    if request.check_collisions
                    else False
                )
            max_position = float(self._profile["kinematics"].get("max_position_error", 0.001))
            max_orientation = float(self._profile["kinematics"].get("max_orientation_error", 0.01))
            response.joint_positions = [float(value) for value in solution]
            response.fk_pose.header.frame_id = planning_frame
            response.fk_pose.header.stamp = self.get_clock().now().to_msg()
            utils.matrix_to_pose(utils.pose_to_matrix(fk_pose), response.fk_pose.pose)
            response.position_error = float(position_error)
            response.orientation_error = float(orientation_error)
            response.min_singular_value = float(min_singular)
            response.condition_number = float(condition)
            response.singular = bool(singular)
            response.collision_free = not bool(colliding)
            response.reachable = True
            response.revision = self._sim_revision
            response.epoch = self._sim_epoch
            if colliding:
                response.success = False
                response.code = PlanningCode.IK_COLLISION
                response.message = "Решение обратной кинематики приводит к коллизии"
                return response
            if position_error > max_position or orientation_error > max_orientation:
                response.success = False
                response.code = PlanningCode.IK_ACCURACY
                response.message = (
                    f"Решение ИК не уложилось в допуски: положение {position_error:.6f} м, "
                    f"ориентация {orientation_error:.6f} рад"
                )
                return response
            response.success = True
            response.code = PlanningCode.OK
            response.message = (
                f"Решение ИК найдено: ошибка положения {position_error:.6f} м, "
                f"ориентации {orientation_error:.6f} рад"
            )
        except PlanningValidationError as exc:
            response.success = False
            response.reachable = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.reachable = False
            response.code = PlanningCode.INVALID_REQUEST
            response.message = f"Ошибка обратной кинематики: {exc}"
        return response

    def _handle_jacobian(self, request: ComputeJacobian.Request, response: ComputeJacobian.Response) -> ComputeJacobian.Response:
        try:
            q, state = self._kinematics_common(request.joint_positions)
            link = str(request.link_name or self._pose_link)
            reference = None
            if request.use_reference_point:
                reference = [float(value) for value in request.reference_point]
                if len(reference) != 3 or not all(math.isfinite(v) for v in reference):
                    raise PlanningValidationError(
                        PlanningCode.INVALID_POSE,
                        "Точка приложения якобиана должна содержать три конечных числа",
                    )
                frame = str(request.reference_frame or "").strip()
                if frame:
                    with self._monitor.read_only() as ro:
                        planning_frame = str(ro.planning_frame or "world")
                        if frame != planning_frame:
                            world_from_frame = self._world_from_frame(ro, state, frame)
                            point = world_from_frame @ np.array([*reference, 1.0], dtype=float)
                            reference = [float(point[0]), float(point[1]), float(point[2])]
            matrix, min_singular, condition, singular = self._jacobian_metrics(
                state, link, reference_point=reference
            )
            pose = state.get_pose(link)
            response.success = True
            response.code = PlanningCode.OK
            response.message = "Матрица Якоби 6×7 вычислена"
            response.joint_names = list(self._joint_names)
            response.rows = 6
            response.cols = 7
            response.matrix = [float(value) for value in matrix.reshape(-1)]
            response.min_singular_value = float(min_singular)
            response.condition_number = float(condition)
            response.singular = bool(singular)
            response.end_effector_pose.header.frame_id = str(self._profile["planning"].get("planning_frame", "world"))
            response.end_effector_pose.header.stamp = self.get_clock().now().to_msg()
            utils.matrix_to_pose(utils.pose_to_matrix(pose), response.end_effector_pose.pose)
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.INVALID_REQUEST
            response.message = f"Ошибка вычисления якобиана: {exc}"
        return response

    def _handle_frame_transform(self, request: GetFrameTransform.Request, response: GetFrameTransform.Response) -> GetFrameTransform.Response:
        try:
            q, state = self._kinematics_common(request.joint_positions)
            from_frame = str(request.from_frame or "").strip()
            to_frame = str(request.to_frame or "").strip()
            with self._monitor.read_only() as ro:
                planning_frame = str(ro.planning_frame or "world")
                if not from_frame:
                    from_frame = planning_frame
                if not to_frame:
                    to_frame = planning_frame
                world_from = self._world_from_frame(ro, state, from_frame)
                world_to = self._world_from_frame(ro, state, to_frame)
            matrix = utils.invert_transform(world_from) @ world_to
            response.success = True
            response.code = PlanningCode.OK
            response.message = f"Преобразование {from_frame} → {to_frame} вычислено"
            response.parent_frame = from_frame
            response.child_frame = to_frame
            response.transform.translation.x = float(matrix[0, 3])
            response.transform.translation.y = float(matrix[1, 3])
            response.transform.translation.z = float(matrix[2, 3])
            x, y, z, w = utils.matrix_to_quaternion(matrix[:3, :3])
            response.transform.rotation.x = float(x)
            response.transform.rotation.y = float(y)
            response.transform.rotation.z = float(z)
            response.transform.rotation.w = float(w)
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.INVALID_REQUEST
            response.message = f"Ошибка преобразования фреймов: {exc}"
        return response

    def _handle_check_state(self, request: CheckRobotState.Request, response: CheckRobotState.Response) -> CheckRobotState.Response:
        try:
            q, state = self._kinematics_common(request.joint_positions)
            within_limits = self._within_limits(q)
            threshold = float(request.singularity_threshold or 0.0)
            if threshold <= 0.0:
                threshold = float(
                    self._profile["kinematics"].get("singularity_min_singular_value", 0.05)
                )
            matrix, min_singular, condition, singular = self._jacobian_metrics(state, self._pose_link)
            singular = bool(min_singular < threshold)
            colliding = False
            with self._monitor.read_only() as ro:
                if request.check_collisions:
                    colliding = self._check_state_collision(ro, state)
            collision_free = not colliding
            valid = bool(within_limits and collision_free and not singular)
            response.success = True
            response.valid = valid
            response.within_limits = bool(within_limits)
            response.collision_free = bool(collision_free)
            response.singular = bool(singular)
            response.min_singular_value = float(min_singular)
            response.condition_number = float(condition)
            response.revision = self._sim_revision
            response.epoch = self._sim_epoch
            if not within_limits:
                response.code = PlanningCode.LIMIT_VIOLATION_STATE
                response.message = "Состояние выходит за допустимые границы суставов"
            elif colliding:
                response.code = PlanningCode.STATE_COLLISION
                response.message = "Состояние робота находится в коллизии с препятствием или самим собой"
                response.collision_links = list(self._joint_names)
            elif singular:
                response.code = PlanningCode.SINGULAR_CONFIGURATION
                response.message = (
                    f"Конфигурация близка к сингулярной: минимальное сингулярное число "
                    f"{min_singular:.6f} меньше порога {threshold:.6f}"
                )
            else:
                response.code = PlanningCode.OK
                response.message = "Состояние допустимо: границы, коллизии и сингулярность проверены"
        except PlanningValidationError as exc:
            response.success = False
            response.valid = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.valid = False
            response.code = PlanningCode.INVALID_REQUEST
            response.message = f"Ошибка проверки состояния: {exc}"
        return response

    # ------------------------------------------------------------------
    # Совместимые действия движения
    # ------------------------------------------------------------------

    def _finish_action(self, goal_handle, result, ok, msg, code: str = ""):
        result.success = bool(ok)
        result.message = msg
        if hasattr(result, "code"):
            result.code = code or (PlanningCode.OK if ok else PlanningCode.PLANNING_FAILED)
        if ok is None:
            goal_handle.canceled()
        elif ok:
            goal_handle.succeed()
        else:
            self.get_logger().error(msg)
            goal_handle.abort()
        return result

    def _plan_and_execute(self, plan_params: PlanRequestParameters, goal_handle, plan_only: bool = False):
        """Планирует траекторию и при необходимости выполняет её."""
        with self._plan_lock:
            self._arm.set_path_constraints(Constraints())
            plan_result = self._arm.plan(single_plan_parameters=plan_params)
        if not plan_result:
            return False, "Планирование не удалось: поза недостижима, в коллизии или запрос некорректен", PlanningCode.PLANNING_FAILED
        if goal_handle.is_cancel_requested:
            return None, "canceled", "CANCELED"
        if plan_only:
            return True, "План построен без отправки контроллеру", PlanningCode.OK

        done = threading.Event()
        failed = threading.Event()

        def do_execute():
            try:
                self._moveit.execute(plan_result.trajectory, controllers=[])
            except Exception as exc:
                self.get_logger().error(f"Ошибка выполнения траектории: {exc}")
                failed.set()
            finally:
                done.set()

        threading.Thread(target=do_execute, daemon=True).start()
        while not done.wait(timeout=0.05):
            if goal_handle.is_cancel_requested:
                try:
                    self._moveit.get_trajectory_execution_manager().stop_execution()
                except Exception:
                    pass
                done.wait()
                return None, "canceled", "CANCELED"
        if failed.is_set():
            return False, "Выполнение траектории завершилось ошибкой", PlanningCode.PLANNING_FAILED
        return True, "Движение выполнено успешно", PlanningCode.OK

    def _execute_pose(self, goal_handle):
        req = goal_handle.request
        feedback = MoveToPose.Feedback()
        result = MoveToPose.Result()
        try:
            entry = self._validate_selection(req.pipeline, req.planner_id)
            self._check_goal_supported(entry, "pose")
        except PlanningValidationError as exc:
            return self._finish_action(goal_handle, result, False, exc.message, exc.code)
        velocity_scale = max(0.01, min(1.0, float(req.speed)))
        pose = PoseStamped()
        pose.header.frame_id = req.frame_id or self._default_frame
        pose.pose.position.x = req.x
        pose.pose.position.y = req.y
        pose.pose.position.z = req.z
        qx, qy, qz, qw = _abc_to_quaternion(req.a, req.b, req.c)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.get_logger().info(
            f"[pose] xyz=({req.x:.3f}, {req.y:.3f}, {req.z:.3f}) speed={velocity_scale:.2f} "
            f"planner={entry.id} plan_only={bool(req.plan_only)}"
        )
        feedback.state = "planning"
        goal_handle.publish_feedback(feedback)
        plan_time = float(req.planning_time or 0.0)
        if plan_time <= 0.0:
            plan_time = float(self._profile["planning"]["planning_time"])
        with self._plan_lock:
            self._arm.set_start_state_to_current_state()
            self._arm.set_goal_state(pose_stamped_msg=pose, pose_link=self._pose_link)
            plan_params = self._make_plan_params(
                entry.pipeline, entry.planner_id, plan_time, velocity_scale
            )
            plan_result = self._arm.plan(single_plan_parameters=plan_params)
        if not plan_result:
            return self._finish_action(
                goal_handle,
                result,
                False,
                f"Планировщик '{entry.id}' не построил траекторию",
                PlanningCode.PLANNING_FAILED,
            )
        if req.plan_only:
            return self._finish_action(
                goal_handle, result, True, "План построен без отправки контроллеру", PlanningCode.OK
            )
        done = threading.Event()
        failed = threading.Event()

        def do_execute():
            try:
                self._moveit.execute(plan_result.trajectory, controllers=[])
            except Exception as exc:
                self.get_logger().error(f"Ошибка выполнения траектории: {exc}")
                failed.set()
            finally:
                done.set()

        threading.Thread(target=do_execute, daemon=True).start()
        feedback.state = "executing"
        goal_handle.publish_feedback(feedback)
        while not done.wait(timeout=0.05):
            if goal_handle.is_cancel_requested:
                try:
                    self._moveit.get_trajectory_execution_manager().stop_execution()
                except Exception:
                    pass
                done.wait()
                return self._finish_action(goal_handle, result, None, "canceled", "CANCELED")
        if failed.is_set():
            return self._finish_action(
                goal_handle, result, False, "Выполнение траектории завершилось ошибкой", PlanningCode.PLANNING_FAILED
            )
        return self._finish_action(goal_handle, result, True, "Движение выполнено успешно", PlanningCode.OK)

    def _execute_joints(self, goal_handle):
        req = goal_handle.request
        feedback = MoveToJoints.Feedback()
        result = MoveToJoints.Result()
        try:
            entry = self._validate_selection(req.pipeline, req.planner_id)
            self._check_goal_supported(entry, "joints")
            joints = utils.check_joint_vector(list(req.joints))
        except PlanningValidationError as exc:
            return self._finish_action(goal_handle, result, False, exc.message, exc.code)
        velocity_scale = max(0.01, min(1.0, float(req.speed)))
        self.get_logger().info(
            f"[joints] {[f'{v:.3f}' for v in joints]} speed={velocity_scale:.2f} "
            f"planner={entry.id} plan_only={bool(req.plan_only)}"
        )
        feedback.state = "planning"
        goal_handle.publish_feedback(feedback)
        goal_state = self._make_state(joints)
        plan_time = float(req.planning_time or 0.0)
        if plan_time <= 0.0:
            plan_time = float(self._profile["planning"]["planning_time"])
        with self._plan_lock:
            self._arm.set_start_state_to_current_state()
            self._arm.set_goal_state(robot_state=goal_state)
            self._arm.set_path_constraints(Constraints())
            plan_params = self._make_plan_params(
                entry.pipeline, entry.planner_id, plan_time, velocity_scale
            )
            plan_result = self._arm.plan(single_plan_parameters=plan_params)
        if not plan_result:
            return self._finish_action(
                goal_handle,
                result,
                False,
                f"Планировщик '{entry.id}' не построил траекторию",
                PlanningCode.PLANNING_FAILED,
            )
        if req.plan_only:
            return self._finish_action(
                goal_handle, result, True, "План построен без отправки контроллеру", PlanningCode.OK
            )
        done = threading.Event()
        failed = threading.Event()

        def do_execute():
            try:
                self._moveit.execute(plan_result.trajectory, controllers=[])
            except Exception as exc:
                self.get_logger().error(f"Ошибка выполнения траектории: {exc}")
                failed.set()
            finally:
                done.set()

        threading.Thread(target=do_execute, daemon=True).start()
        feedback.state = "executing"
        goal_handle.publish_feedback(feedback)
        while not done.wait(timeout=0.05):
            if goal_handle.is_cancel_requested:
                try:
                    self._moveit.get_trajectory_execution_manager().stop_execution()
                except Exception:
                    pass
                done.wait()
                return self._finish_action(goal_handle, result, None, "canceled", "CANCELED")
        if failed.is_set():
            return self._finish_action(
                goal_handle, result, False, "Выполнение траектории завершилось ошибкой", PlanningCode.PLANNING_FAILED
            )
        return self._finish_action(goal_handle, result, True, "Движение выполнено успешно", PlanningCode.OK)

    def _handle_named(self, request: MoveToNamedPose.Request, response: MoveToNamedPose.Response):
        name = request.name.strip()
        try:
            entry = self._validate_selection(request.pipeline, request.planner_id)
            self._check_goal_supported(entry, "named")
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
            return response
        velocity_scale = max(0.01, min(1.0, float(request.speed)))
        raw_accel = float(request.accel_scale)
        accel_scale = max(0.01, min(1.0, raw_accel)) if raw_accel > 0.0 else velocity_scale
        self.get_logger().info(
            f"[named] name='{name}' speed={velocity_scale:.2f} accel={accel_scale:.2f} "
            f"planner={entry.id} plan_only={bool(request.plan_only)}"
        )
        plan_time = float(request.planning_time or 0.0)
        if plan_time <= 0.0:
            plan_time = float(self._profile["planning"]["planning_time"])
        with self._plan_lock:
            self._arm.set_start_state_to_current_state()
            try:
                self._arm.set_goal_state(configuration_name=name)
            except Exception as exc:
                response.success = False
                response.code = PlanningCode.INVALID_REQUEST
                response.message = f"Неизвестное состояние '{name}': {exc}"
                self.get_logger().error(response.message)
                return response
            self._arm.set_path_constraints(Constraints())
            plan_params = self._make_plan_params(
                entry.pipeline, entry.planner_id, plan_time, velocity_scale, accel_scale
            )
            plan_result = self._arm.plan(single_plan_parameters=plan_params)
        if not plan_result:
            response.success = False
            response.code = PlanningCode.PLANNING_FAILED
            response.message = f"Не удалось построить траекторию для '{name}'"
            self.get_logger().error(response.message)
            return response
        if request.plan_only:
            response.success = True
            response.code = PlanningCode.OK
            response.message = f"План для '{name}' построен без отправки контроллеру"
            return response
        exec_result = self._moveit.execute(plan_result.trajectory, controllers=[])
        if exec_result:
            response.success = True
            response.code = PlanningCode.OK
            response.message = f"Переместился в '{name}'"
            self.get_logger().info(response.message)
        else:
            response.success = False
            response.code = PlanningCode.PLANNING_FAILED
            response.message = f"Выполнение траектории для '{name}' прервано (hardware fault?)"
            self.get_logger().error(response.message)
        return response

    def _handle_scene_snapshot(self, request: GetSceneSnapshot.Request, response: GetSceneSnapshot.Response):
        """Возвращает снимок планирующей сцены и её ревизию/эпоху для Motion Manager."""
        try:
            scene_msg, _current_q, _scene_copy = self._build_scene_snapshot()
            response.success = True
            response.code = PlanningCode.OK
            response.message = "Снимок планирующей сцены получен"
            response.revision = int(self._sim_revision)
            response.epoch = int(self._sim_epoch)
            response.scene = scene_msg
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.SCENE_STATE_UNAVAILABLE
            response.message = f"Не удалось получить снимок планирующей сцены: {exc}"
        return response

    def _handle_stop(self, request: Trigger.Request, response: Trigger.Response):
        try:
            self._moveit.get_trajectory_execution_manager().stop_execution()
            response.success = True
            response.message = "Выполнение траектории остановлено"
        except Exception as exc:
            response.success = False
            response.message = str(exc)
        self.get_logger().info(f"[stop] {response.message}")
        return response


def main(args=None):
    try:
        rclpy.init(args=args)
        node = IiwaMotionServer()
        executor = MultiThreadedExecutor(num_threads=8)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
