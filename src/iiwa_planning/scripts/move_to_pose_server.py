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
from dataclasses import dataclass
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
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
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
    BenchmarkMetrics,
    BenchmarkRun,
    BenchmarkSeries,
    PlanCandidate,
    PlanRequest,
    PlannerInfo,
    PlannerRegistry,
    PlanningGoal,
    PilzSegment,
    SceneSnapshot,
    SimulationStatus,
)
from iiwa_msgs.srv import (
    AnalyzeBenchmarkTrajectory,
    CancelPlannerBenchmark,
    CheckRobotState,
    ComputeFK,
    ComputeJacobian,
    ExportPlannerBenchmark,
    GetFrameTransform,
    GetPlannerBenchmark,
    GetPlannerRegistry,
    ListPlannerBenchmarks,
    MoveToNamedPose,
    PlanMotion,
    PlanParallel,
    PlanSequence,
    RetimeTrajectory,
    RunPlannerBenchmark,
    SmoothTrajectory,
    SolveIK,
    ValidateTrajectory,
    GetScene,
    GetSceneSnapshot,
)

from iiwa_planning import planning_benchmarks as benchmarks
from iiwa_planning import planning_utils as utils
from iiwa_planning.planning_utils import PlanningCode, PlanningValidationError


def _primitive_shape_dimensions(primitive) -> tuple[str, list[float]]:
    """Возвращает форму и размеры примитива SolidPrimitive для сверки."""
    from shape_msgs.msg import SolidPrimitive

    kind = int(getattr(primitive, "type", 0) or 0)
    dims = [float(v) for v in getattr(primitive, "dimensions", [])]
    if kind == int(SolidPrimitive.BOX):
        return "box", dims
    if kind == int(SolidPrimitive.CYLINDER):
        if len(dims) >= 2:
            return "cylinder", [dims[1] * 2.0, dims[1] * 2.0, dims[0]]
        return "cylinder", dims
    if kind == int(SolidPrimitive.SPHERE):
        if dims:
            return "sphere", [dims[0] * 2.0] * 3
        return "sphere", dims
    return "unknown", dims


def obj_utils_shape_matches_primitive(obj, primitive) -> bool:
    """Проверяет совпадение формы и размеров SceneObject с примитивом MoveIt."""
    shape, dimensions = _primitive_shape_dimensions(primitive)
    expected = str(getattr(obj, "shape", "") or "").strip().lower()
    if expected != shape:
        return False
    actual_dims = getattr(obj, "dimensions", None)
    values = (
        [
            float(getattr(actual_dims, "x", 0.0)),
            float(getattr(actual_dims, "y", 0.0)),
            float(getattr(actual_dims, "z", 0.0)),
        ]
        if actual_dims is not None
        else [0.0, 0.0, 0.0]
    )
    if shape == "cylinder":
        expected_values = [values[0], values[1], values[2]]
    elif shape == "sphere":
        expected_values = [values[0], values[0], values[0]]
    else:
        expected_values = values
    if len(expected_values) != len(dimensions):
        return False
    return all(
        math.isfinite(float(a)) and abs(float(a) - float(b)) <= 1e-3
        for a, b in zip(dimensions, expected_values)
    )


def _composed_collision_pose(collision_object, index: int) -> Pose:
    """Возвращает мировую позу примитива CollisionObject с учётом позы объекта."""
    base = getattr(collision_object, "pose", None)
    base_values = [
        float(getattr(base.position, "x", 0.0)) if base is not None else 0.0,
        float(getattr(base.position, "y", 0.0)) if base is not None else 0.0,
        float(getattr(base.position, "z", 0.0)) if base is not None else 0.0,
        float(getattr(base.orientation, "x", 0.0)) if base is not None else 0.0,
        float(getattr(base.orientation, "y", 0.0)) if base is not None else 0.0,
        float(getattr(base.orientation, "z", 0.0)) if base is not None else 0.0,
        float(getattr(base.orientation, "w", 1.0)) if base is not None else 1.0,
    ]
    posed = list(getattr(collision_object, "primitive_poses", []))
    local = posed[index] if index < len(posed) else Pose()
    local = Pose() if local is None else local
    local_values = [
        float(local.position.x),
        float(local.position.y),
        float(local.position.z),
        float(local.orientation.x),
        float(local.orientation.y),
        float(local.orientation.z),
        float(local.orientation.w),
    ]
    values = utils.pose_compose_pose(base_values, local_values) if hasattr(utils, "pose_compose_pose") else None
    if values is None:
        # Локальная композиция без зависимости от вспомогательных функций.
        def _quat_mul(a, b):
            ax, ay, az, aw = a
            bx, by, bz, bw = b
            return [
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
                aw * bw - ax * bx - ay * by - az * bz,
            ]

        def _quat_rotate(q, v):
            x, y, z, w = q
            vx, vy, vz = v
            tx = 2.0 * (y * vz - z * vy)
            ty = 2.0 * (z * vx - x * vz)
            tz = 2.0 * (x * vy - y * vx)
            return [
                vx + w * tx + (y * tz - z * ty),
                vy + w * ty + (z * tx - x * tz),
                vz + w * tz + (x * ty - y * tx),
            ]

        base_q = base_values[3:7]
        norm = math.sqrt(sum(v * v for v in base_q))
        if norm < 1e-12:
            base_q = [0.0, 0.0, 0.0, 1.0]
        else:
            base_q = [v / norm for v in base_q]
        local_q = local_values[3:7]
        norm = math.sqrt(sum(v * v for v in local_q))
        if norm < 1e-12:
            local_q = [0.0, 0.0, 0.0, 1.0]
        else:
            local_q = [v / norm for v in local_q]
        rotated = _quat_rotate(base_q, local_values[0:3])
        q = _quat_mul(base_q, local_q)
        values = [
            base_values[0] + rotated[0],
            base_values[1] + rotated[1],
            base_values[2] + rotated[2],
            q[0],
            q[1],
            q[2],
            q[3],
        ]
    pose = Pose()
    pose.position.x = float(values[0])
    pose.position.y = float(values[1])
    pose.position.z = float(values[2])
    pose.orientation.x = float(values[3])
    pose.orientation.y = float(values[4])
    pose.orientation.z = float(values[5])
    pose.orientation.w = float(values[6])
    return pose


_PLANNER_ERROR_MESSAGES = {
    -27: "планировщик не уложился в отведённое время",
    -6: "планировщик не смог построить траекторию",
    -2: "запрос недопустим или путь заблокирован для выбранного планировщика",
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


@dataclass
class _VerifiedSceneSnapshot:
    """Согласованный снимок сцены iiwa_scene и Planning Scene MoveIt."""

    scene_msg: PlanningSceneMsg
    current_q: list[float]
    scene_copy: object
    revision: int
    epoch: int
    objects: list
    scene_snapshot: object = None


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
        self._latest_scene_snapshot = None
        self._latest_scene_snapshot_lock = threading.Lock()
        self._benchmark_lock = threading.Lock()
        self._benchmark_series = {}
        self._benchmark_order = []
        self._benchmark_cancel_events = {}
        self._setup_parameters()
        self._profile = utils.load_planning_profile(self._profile_path)
        try:
            self._benchmark_profile = benchmarks.load_benchmark_profile(
                self._benchmark_profile_path
            )
        except benchmarks.BenchmarkError:
            raise
        self._setup_moveit()
        self._setup_simulation_subscription()
        self._setup_scene_subscription()
        self._wait_for_scene_ready_startup()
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
        benchmark_profile_path = str(self._param("benchmark_profile_path", ""))
        if not benchmark_profile_path:
            try:
                benchmark_profile_path = str(
                    Path(get_package_share_directory("iiwa_config"))
                    / "config"
                    / "moveit"
                    / "planning_benchmark_profile.yaml"
                )
            except Exception:
                benchmark_profile_path = ""
        self._benchmark_profile_path = benchmark_profile_path
        # Скрытый планировщик по умолчанию запрещён контрактом.
        self._default_planner = ""

    def _setup_moveit(self) -> None:
        # Локальный PlanningSceneMonitor MoveItPy не должен публиковать
        # собственный /get_planning_scene: иначе сервис дублируется с move_group
        # и клиенты сцены могут получить пустую локальную сцену вместо рабочей.
        self._moveit = MoveItPy(
            node_name="iiwa_motion_server",
            provide_planning_service=False,
        )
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

    def _setup_scene_subscription(self) -> None:
        """Подписывается на публикуемый снимок сцены iiwa_scene."""
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._scene_snapshot_sub = self.create_subscription(
            SceneSnapshot,
            "/scene/snapshot",
            self._on_scene_snapshot,
            qos_latched,
        )

    def _on_scene_snapshot(self, msg: SceneSnapshot) -> None:
        """Запоминает последний снимок сцены iiwa_scene для сверки версии."""
        with self._latest_scene_snapshot_lock:
            self._latest_scene_snapshot = copy.deepcopy(msg)

    # ------------------------------------------------------------------
    # Сервисы и действия
    # ------------------------------------------------------------------

    def _wait_for_scene_ready_startup(self) -> bool:
        """Ждёт готовности iiwa_scene, чтобы открыть планирование после загрузки профиля."""
        timeout = float(self._param("scene_startup_timeout", 30.0))
        client = self.create_client(GetScene, "/scene/get_scene")
        self._service_clients["scene"] = client
        deadline = time.monotonic() + max(0.0, timeout)
        executor = SingleThreadedExecutor()
        executor.add_node(self)
        try:
            while time.monotonic() < deadline and rclpy.ok():
                if not client.service_is_ready():
                    executor.spin_once(timeout_sec=0.05)
                    continue
                try:
                    future = client.call_async(GetScene.Request())
                except Exception:
                    executor.spin_once(timeout_sec=0.05)
                    continue
                wait_until = min(deadline, time.monotonic() + 1.0)
                while not future.done() and time.monotonic() < wait_until:
                    executor.spin_once(timeout_sec=0.02)
                if not future.done():
                    try:
                        future.cancel()
                    except Exception:
                        pass
                    time.sleep(0.05)
                    continue
                try:
                    response = future.result()
                except Exception:
                    response = None
                if response is not None and bool(response.success):
                    snapshot = response.snapshot
                    if (
                        snapshot is not None
                        and bool(snapshot.consistent)
                        and not bool(snapshot.stale)
                    ):
                        with self._latest_scene_snapshot_lock:
                            self._latest_scene_snapshot = copy.deepcopy(snapshot)
                        return True
                executor.spin_once(timeout_sec=0.05)
            self.get_logger().warn(
                "Сцена iiwa_scene не подтвердила готовность за "
                f"{timeout:.1f} с; сервисы планирования откроются, но запросы "
                "будут отклоняться до согласования сцены"
            )
            return False
        finally:
            try:
                executor.remove_node(self)
            except Exception:
                pass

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
        if "scene" not in self._service_clients:
            self._service_clients["scene"] = self.create_client(
                GetScene, "/scene/get_scene", callback_group=cb
            )
        self._service_clients["retime"] = self.create_client(
            RetimeTrajectory, "planning/retime_ruckig", callback_group=cb
        )
        self._service_clients["validate_trajectory"] = self.create_client(
            ValidateTrajectory, "planning/trajectory_validate", callback_group=cb
        )
        self.create_service(
            RunPlannerBenchmark, "planning/benchmark/run", self._handle_benchmark_run,
            callback_group=cb,
        )
        self.create_service(
            ExportPlannerBenchmark, "planning/benchmark/export", self._handle_benchmark_export,
            callback_group=cb,
        )
        self.create_service(
            GetPlannerBenchmark, "planning/benchmark/get", self._handle_benchmark_get,
            callback_group=cb,
        )
        self.create_service(
            ListPlannerBenchmarks, "planning/benchmark/list", self._handle_benchmark_list,
            callback_group=cb,
        )
        self.create_service(
            CancelPlannerBenchmark, "planning/benchmark/cancel", self._handle_benchmark_cancel,
            callback_group=cb,
        )
        self.create_service(
            AnalyzeBenchmarkTrajectory, "planning/benchmark/analyze",
            self._handle_benchmark_analyze, callback_group=cb,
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

    def _check_scene_expectation(
        self, expected_revision: int, expected_epoch: int, snapshot=None
    ) -> None:
        """Проверяет ожидаемую ревизию/эпоху по согласованному снимку iiwa_scene."""
        expected_revision = int(expected_revision or 0)
        expected_epoch = int(expected_epoch or 0)
        if expected_revision == 0 and expected_epoch == 0:
            return
        if snapshot is None:
            snapshot, error = self._call_scene_get(timeout=1.5)
            if snapshot is None:
                raise PlanningValidationError(
                    PlanningCode.SCENE_STATE_UNAVAILABLE,
                    "Состояние сцены недоступно: невозможно проверить ревизию и эпоху: "
                    + (error or "нет ответа /scene/get_scene"),
                )
        if isinstance(snapshot, _VerifiedSceneSnapshot):
            revision = int(snapshot.revision)
            epoch = int(snapshot.epoch)
        else:
            revision = int(getattr(snapshot, "revision", 0) or 0)
            epoch = int(getattr(snapshot, "epoch", 0) or 0)
        if expected_epoch and expected_epoch != epoch:
            raise PlanningValidationError(
                PlanningCode.STALE_SCENE_EPOCH,
                f"Устаревшая эпоха мира: ожидалась {expected_epoch}, текущая {epoch}. "
                "Мир был сброшен, выполните новое планирование",
            )
        if expected_revision and expected_revision != revision:
            raise PlanningValidationError(
                PlanningCode.STALE_SCENE_REVISION,
                f"Устаревшая ревизия сцены: ожидалась {expected_revision}, текущая {revision}. "
                "Сцена изменилась, выполните новое планирование",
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

    def _read_local_scene_snapshot(self):
        """Читает неизменяемые снимки MoveIt Planning Scene и текущих суставов."""
        with self._monitor.read_only() as ro:
            scene_msg = copy.deepcopy(ro.planning_scene_message)
            current_q = self._current_joints_from_scene(ro)
            scene_copy = copy.deepcopy(ro)
        return scene_msg, current_q, scene_copy

    def _call_scene_get(self, timeout: float):
        """Запрашивает согласованный снимок SceneSnapshot у iiwa_scene."""
        client = self._service_clients.get("scene")
        if client is None:
            return None, "Клиент сервиса /scene/get_scene не создан"
        if not self._wait_client(client, min(2.0, max(0.2, float(timeout)))):
            return None, "Сервис /scene/get_scene недоступен"
        request = GetScene.Request()
        future = client.call_async(request)
        deadline = time.monotonic() + max(0.05, float(timeout))
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None, f"Сервис /scene/get_scene не ответил за {float(timeout):.3f} с"
        try:
            response = future.result()
        except Exception as exc:
            return None, f"Ошибка вызова /scene/get_scene: {exc}"
        if response is None:
            return None, "Сервис /scene/get_scene не вернул ответ"
        if not bool(response.success):
            reason = str(response.message or response.code or "сцена iiwa_scene недоступна")
            return None, f"Сцена iiwa_scene недоступна: {reason}"
        snapshot = response.snapshot
        if snapshot is None:
            return None, "Сервис /scene/get_scene не вернул снимок сцены"
        if not bool(getattr(snapshot, "consistent", False)) or bool(
            getattr(snapshot, "stale", False)
        ):
            detail = str(
                getattr(snapshot, "message", "")
                or getattr(snapshot, "code", "")
                or "сцена не согласована"
            )
            raise PlanningValidationError(
                PlanningCode.SCENE_STALE,
                "Сцена не согласована или устарела "
                f"(ревизия {int(getattr(snapshot, 'revision', 0))}, "
                f"эпоха {int(getattr(snapshot, 'epoch', 0))}): {detail}. "
                "Дождитесь согласования сцены и повторите запрос",
            )
        return snapshot, None

    @staticmethod
    def _verify_collision_object_shape(obj, collision_object) -> tuple[bool, str]:
        """Проверяет форму и размеры примитива объекта в Planning Scene MoveIt."""
        shape = str(getattr(obj, "shape", "") or "").strip().lower()
        dimensions = getattr(obj, "dimensions", None)
        dims = (
            [
                float(getattr(dimensions, "x", 0.0)),
                float(getattr(dimensions, "y", 0.0)),
                float(getattr(dimensions, "z", 0.0)),
            ]
            if dimensions is not None
            else [0.0, 0.0, 0.0]
        )
        if shape == "box":
            expected_type = SolidPrimitive.BOX
            expected = [dims[0], dims[1], dims[2]]
        elif shape == "cylinder":
            expected_type = SolidPrimitive.CYLINDER
            expected = [dims[2], dims[0] / 2.0]
        elif shape == "sphere":
            expected_type = SolidPrimitive.SPHERE
            expected = [dims[0] / 2.0]
        else:
            return False, f"неизвестная форма '{shape}'"
        primitives = list(getattr(collision_object, "primitives", []))
        poses = list(getattr(collision_object, "primitive_poses", []))
        if len(primitives) != 1 or len(poses) != 1:
            return (
                False,
                f"ожидался один примитив с одной позой, найдено примитивов "
                f"{len(primitives)}, поз {len(poses)}",
            )
        primitive = primitives[0]
        if int(primitive.type) != int(expected_type):
            return (
                False,
                f"тип примитива {int(primitive.type)} не совпадает с ожидаемым "
                f"{int(expected_type)} для формы '{shape}'",
            )
        actual = [float(value) for value in primitive.dimensions]
        if len(actual) != len(expected):
            return (
                False,
                f"число размеров примитива {len(actual)} не совпадает с ожидаемым {len(expected)}",
            )
        for index, (got, want) in enumerate(zip(actual, expected)):
            if not math.isfinite(got) or abs(got - want) > 1e-3:
                return (
                    False,
                    f"размер примитива [{index}] {got:.6f} не совпадает с ожидаемым {want:.6f}",
                )
        identity_pose = Pose()
        identity_pose.orientation.w = 1.0
        pos_error, ang_error = utils.pose_error(poses[0], identity_pose)
        if pos_error > 1e-5 or ang_error > 1e-4:
            return (
                False,
                "поза примитива относительно объекта не единичная: "
                f"положение {pos_error:.6f} м, ориентация {ang_error:.6f} рад",
            )
        return True, ""

    def _verify_scene_snapshot_objects(self, objects: list, scene_msg) -> str:
        """Сверяет управляемые и встроенные объекты iiwa_scene с Planning Scene MoveIt."""
        world_by_id: dict[str, list] = {}
        world = getattr(scene_msg, "world", None)
        for item in list(getattr(world, "collision_objects", [])):
            world_by_id.setdefault(str(getattr(item, "id", "")), []).append(item)
        attached_by_id: dict[str, list] = {}
        robot_state = getattr(scene_msg, "robot_state", None)
        for item in list(getattr(robot_state, "attached_collision_objects", [])):
            collision_object = getattr(item, "object", None)
            key = str(getattr(collision_object, "id", "")) if collision_object is not None else ""
            attached_by_id.setdefault(key, []).append(item)
        position_tolerance = 1e-3
        orientation_tolerance = 1e-2
        grouped: dict[str, list] = {}
        for obj in objects:
            object_id = str(getattr(obj, "id", "") or "")
            if not object_id:
                return "в снимке iiwa_scene обнаружен объект без идентификатора"
            grouped.setdefault(object_id, []).append(obj)
        extra_world = sorted(set(world_by_id) - set(grouped) - {""})
        if extra_world:
            return (
                "в Planning Scene MoveIt присутствуют объекты, отсутствующие в снимке "
                f"iiwa_scene: {', '.join(extra_world)}"
            )
        extra_attached = sorted(set(attached_by_id) - set(grouped) - {""})
        if extra_attached:
            return (
                "в Planning Scene MoveIt присутствуют прикреплённые объекты, отсутствующие "
                f"в снимке iiwa_scene: {', '.join(extra_attached)}"
            )
        for object_id in sorted(grouped):
            group = grouped[object_id]
            enabled = all(bool(getattr(obj, "collision_enabled", True)) for obj in group)
            attached_flags = {bool(getattr(obj, "attached", False)) for obj in group}
            if len(attached_flags) != 1:
                return (
                    f"снимок iiwa_scene содержит противоречивые признаки крепления объекта "
                    f"'{object_id}'"
                )
            attached = attached_flags.pop()
            world_items = world_by_id.get(object_id, [])
            attached_items = attached_by_id.get(object_id, [])
            if not enabled:
                if world_items or attached_items:
                    return (
                        f"отключённый объект '{object_id}' присутствует в Planning Scene MoveIt "
                        f"(world={len(world_items)}, attached={len(attached_items)})"
                    )
                continue
            if attached:
                if len(group) != 1:
                    return (
                        f"прикреплённый объект '{object_id}' должен быть описан одним "
                        f"примитивом в снимке iiwa_scene, получено {len(group)}"
                    )
                if len(attached_items) != 1:
                    return (
                        f"ожидался один attached-объект '{object_id}' в Planning Scene MoveIt, "
                        f"найдено {len(attached_items)}"
                    )
                if world_items:
                    return (
                        f"для attached-объекта '{object_id}' найден дублирующий world-объект "
                        "в Planning Scene MoveIt"
                    )
                item = attached_items[0]
                obj = group[0]
                expected_link = str(getattr(obj, "link_name", "") or "")
                actual_link = str(getattr(item, "link_name", "") or "")
                if actual_link != expected_link:
                    return (
                        f"attached-объект '{object_id}' прикреплён к ссылке '{actual_link}', "
                        f"ожидалась '{expected_link}'"
                    )
                collision_object = getattr(item, "object", None)
                actual_pose = getattr(collision_object, "pose", None)
                expected_pose = getattr(obj, "relative_pose", None)
                if actual_pose is None or expected_pose is None:
                    return f"у attached-объекта '{object_id}' отсутствует относительная поза"
                if len(getattr(collision_object, "primitives", [])) != 1 or len(
                    getattr(collision_object, "primitive_poses", [])
                ) != 1:
                    return (
                        f"attached-объект '{object_id}' в Planning Scene MoveIt должен "
                        "содержать ровно один примитив и одну позу"
                    )
                shape_ok, shape_reason = self._verify_collision_object_shape(
                    obj, collision_object
                )
                if not shape_ok:
                    return (
                        f"attached-объект '{object_id}' в Planning Scene MoveIt не совпадает "
                        f"по форме: {shape_reason}"
                    )
                pos_error, ang_error = utils.pose_error(actual_pose, expected_pose)
                if pos_error > position_tolerance or ang_error > orientation_tolerance:
                    return (
                        f"относительная поза attached-объекта '{object_id}' не совпадает с "
                        f"iiwa_scene: положение {pos_error:.4f} м, ориентация {ang_error:.4f} рад"
                    )
                continue
            if len(world_items) != 1:
                return (
                    f"ожидался один world-объект '{object_id}' в Planning Scene MoveIt, "
                    f"найдено {len(world_items)}"
                )
            if attached_items:
                return (
                    f"для world-объекта '{object_id}' найден дублирующий attached-объект "
                    "в Planning Scene MoveIt"
                )
            collision_object = world_items[0]
            primitives = list(getattr(collision_object, "primitives", []))
            primitive_poses = list(getattr(collision_object, "primitive_poses", []))
            if len(primitives) != len(group) or len(primitive_poses) != len(group):
                return (
                    f"объект '{object_id}' в Planning Scene MoveIt содержит "
                    f"{len(primitives)} примитивов и {len(primitive_poses)} поз, "
                    f"в снимке iiwa_scene — {len(group)}"
                )
            if len(group) == 1:
                obj = group[0]
                shape_ok, shape_reason = self._verify_collision_object_shape(
                    obj, collision_object
                )
                if not shape_ok:
                    return (
                        f"объект '{object_id}' в Planning Scene MoveIt не совпадает по форме: "
                        f"{shape_reason}"
                    )
                expected_pose = getattr(obj, "pose", None)
                actual_pose = getattr(collision_object, "pose", None)
                if expected_pose is None or actual_pose is None:
                    return f"у объекта '{object_id}' отсутствует поза в снимке или Planning Scene"
                pos_error, ang_error = utils.pose_error(actual_pose, expected_pose)
                if pos_error > position_tolerance or ang_error > orientation_tolerance:
                    return (
                        f"поза объекта '{object_id}' в Planning Scene MoveIt не совпадает со снимком: "
                        f"положение {pos_error:.4f} м, ориентация {ang_error:.4f} рад"
                    )
                continue
            # Встроенный объект может состоять из нескольких примитивов в одном
            # CollisionObject: сверяем каждый примитив по форме, размерам и мировой позе.
            remaining = list(range(len(group)))
            for primitive_index, primitive in enumerate(primitives):
                matched_index = None
                for group_index in remaining:
                    obj = group[group_index]
                    if not obj_utils_shape_matches_primitive(obj, primitive):
                        continue
                    actual_pose = _composed_collision_pose(
                        collision_object, primitive_index
                    )
                    pos_error, ang_error = utils.pose_error(
                        actual_pose, getattr(obj, "pose", Pose())
                    )
                    if (
                        pos_error <= position_tolerance
                        and ang_error <= orientation_tolerance
                    ):
                        matched_index = group_index
                        break
                if matched_index is None:
                    return (
                        f"примитив {primitive_index} встроенного объекта '{object_id}' в "
                        "Planning Scene MoveIt не совпадает с геометрией и позой снимка "
                        "iiwa_scene"
                    )
                remaining.remove(matched_index)
        return ""

    def _build_verified_scene_snapshot(
        self, *, timeout: float = 2.5, strict: bool = True
    ) -> _VerifiedSceneSnapshot:
        """Возвращает единый согласованный снимок сцены iiwa_scene и MoveIt."""
        deadline = time.monotonic() + max(0.05, float(timeout))
        while True:
            remaining = max(0.05, deadline - time.monotonic())
            snapshot, snapshot_error = self._call_scene_get(timeout=min(1.0, remaining))
            if snapshot is None:
                if not strict:
                    scene_msg, current_q, scene_copy = self._read_local_scene_snapshot()
                    with self._latest_scene_snapshot_lock:
                        latest = copy.deepcopy(self._latest_scene_snapshot)
                    revision = int(
                        getattr(latest, "revision", self._sim_revision) or 0
                    )
                    epoch = int(getattr(latest, "epoch", self._sim_epoch) or 0)
                    if latest is not None:
                        static_objects = list(
                            getattr(latest, "static_objects", []) or []
                        )
                        static_ids = {
                            str(getattr(item, "id", "")) for item in static_objects
                        }
                        objects = [
                            item
                            for item in getattr(latest, "objects", [])
                            if str(getattr(item, "id", "")) not in static_ids
                        ] + static_objects
                    else:
                        objects = []
                    return _VerifiedSceneSnapshot(
                        scene_msg=scene_msg,
                        current_q=current_q,
                        scene_copy=scene_copy,
                        revision=revision,
                        epoch=epoch,
                        objects=objects,
                        scene_snapshot=latest,
                    )
                raise PlanningValidationError(
                    PlanningCode.SCENE_STATE_UNAVAILABLE,
                    "Сцена iiwa_scene недоступна для согласования снимка: "
                    + (snapshot_error or "нет ответа /scene/get_scene"),
                )
            revision = int(getattr(snapshot, "revision", 0) or 0)
            epoch = int(getattr(snapshot, "epoch", 0) or 0)
            try:
                scene_msg, current_q, scene_copy = self._read_local_scene_snapshot()
            except Exception as exc:
                if time.monotonic() >= deadline:
                    raise PlanningValidationError(
                        PlanningCode.SCENE_STATE_UNAVAILABLE,
                        "Не удалось прочитать Planning Scene MoveIt для согласования сцены: "
                        + str(exc),
                    )
                time.sleep(0.05)
                continue
            static_objects = list(getattr(snapshot, "static_objects", []) or [])
            static_ids = {str(getattr(item, "id", "")) for item in static_objects}
            objects = [
                item
                for item in getattr(snapshot, "objects", [])
                if str(getattr(item, "id", "")) not in static_ids
            ] + static_objects
            mismatch = self._verify_scene_snapshot_objects(objects, scene_msg)
            if mismatch:
                if time.monotonic() >= deadline:
                    raise PlanningValidationError(
                        PlanningCode.SCENE_STALE,
                        "Сцена MoveIt не согласована с подтверждённым снимком iiwa_scene "
                        f"(ревизия {revision}, эпоха {epoch}): {mismatch}. "
                        "Дождитесь полной сверки сцены и повторите запрос",
                    )
                time.sleep(0.05)
                continue
            after_remaining = max(0.05, deadline - time.monotonic())
            snapshot_after, after_error = self._call_scene_get(
                timeout=min(1.0, after_remaining)
            )
            if snapshot_after is None:
                if not strict:
                    return _VerifiedSceneSnapshot(
                        scene_msg=scene_msg,
                        current_q=current_q,
                        scene_copy=scene_copy,
                        revision=revision,
                        epoch=epoch,
                        objects=objects,
                        scene_snapshot=snapshot,
                    )
                if time.monotonic() >= deadline:
                    raise PlanningValidationError(
                        PlanningCode.SCENE_STATE_UNAVAILABLE,
                        "Не удалось повторно проверить состояние сцены iiwa_scene: "
                        + (after_error or "нет ответа /scene/get_scene"),
                    )
                time.sleep(0.05)
                continue
            after_revision = int(getattr(snapshot_after, "revision", 0) or 0)
            after_epoch = int(getattr(snapshot_after, "epoch", 0) or 0)
            if after_revision != revision or after_epoch != epoch:
                if time.monotonic() >= deadline:
                    raise PlanningValidationError(
                        PlanningCode.SCENE_STALE,
                        "Сцена изменилась во время получения согласованного снимка: "
                        f"ревизия/эпоха {revision}/{epoch} сменились на "
                        f"{after_revision}/{after_epoch}; повторите запрос",
                    )
                time.sleep(0.05)
                continue
            return _VerifiedSceneSnapshot(
                scene_msg=scene_msg,
                current_q=current_q,
                scene_copy=scene_copy,
                revision=revision,
                epoch=epoch,
                objects=objects,
                scene_snapshot=snapshot,
            )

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

    def _apply_ruckig(
        self,
        candidate: PlanCandidate,
        scene_msg: PlanningSceneMsg,
        velocity_scale: float,
        acceleration_scale: float,
        revision: int = 0,
        epoch: int = 0,
    ) -> None:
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
        request.revision = int(revision)
        request.epoch = int(epoch)
        response, error = self._call_sync("smooth", request, timeout=15.0)
        if error or response is None:
            candidate.success = False
            candidate.code = PlanningCode.RUCKIG_FAILED
            candidate.message = "Сглаживание Ruckig недоступно: " + (error or "нет ответа")
            candidate.trajectory = RobotTrajectory()
            return
        returned_pair = (int(getattr(response, "revision", 0) or 0), int(getattr(response, "epoch", 0) or 0))
        expected_pair = (int(revision), int(epoch))
        if returned_pair != expected_pair and (response.success or str(response.code) in ("COLLISION_AFTER_SMOOTHING",)):
            candidate.success = False
            candidate.code = PlanningCode.SCENE_STALE
            candidate.message = (
                "Ответ сглаживания Ruckig относится к другой версии сцены: "
                f"запрошена revision/epoch {expected_pair[0]}/{expected_pair[1]}, "
                f"получена {returned_pair[0]}/{returned_pair[1]}; результат не подтверждён"
            )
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

    def _plan_cartesian(self, goal: PlanningGoal, start_q: list[float], scene_msg, velocity_scale, acceleration_scale, smooth_ruckig, revision: int = 0, epoch: int = 0) -> PlanCandidate:
        """Планирует Cartesian Path через MoveIt и проверяет долю прохождения."""
        candidate = PlanCandidate()
        candidate.cartesian_fraction = 0.0
        candidate.revision = int(revision)
        candidate.epoch = int(epoch)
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
            self._apply_ruckig(candidate, scene_msg, velocity_scale, acceleration_scale, revision, epoch)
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

    def _plan_sequence(self, goal: PlanningGoal, start_q: list[float], timeout: float, scene_msg: PlanningSceneMsg, velocity_scale, acceleration_scale, smooth_ruckig, revision: int = 0, epoch: int = 0) -> PlanCandidate:
        """Планирует Motion Sequence реальным Pilz CommandListManager."""
        candidate = PlanCandidate()
        candidate.revision = int(revision)
        candidate.epoch = int(epoch)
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
            self._apply_ruckig(candidate, scene_msg, velocity_scale, acceleration_scale, revision, epoch)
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
        scene_state = self._build_verified_scene_snapshot()
        self._check_scene_expectation(
            request.expected_revision, request.expected_epoch, scene_state
        )
        timeout = self._parse_timeout(request.timeout)
        velocity, acceleration, attempts, planning_time = self._validate_goal_numbers(request.goal)

        scene_msg = scene_state.scene_msg
        current_q = scene_state.current_q
        scene_copy = scene_state.scene_copy
        scene_revision = int(scene_state.revision)
        scene_epoch = int(scene_state.epoch)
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
                revision=scene_revision,
                epoch=scene_epoch,
            )
            _set_candidate_base(candidate, entry)
            candidate.revision = scene_revision
            candidate.epoch = scene_epoch
            return candidate
        if goal_type == "cartesian_path":
            candidate = self._plan_cartesian(
                request.goal,
                start_q,
                scene_msg,
                velocity,
                acceleration,
                bool(request.smooth_ruckig),
                revision=scene_revision,
                epoch=scene_epoch,
            )
            _set_candidate_base(candidate, entry)
            candidate.revision = scene_revision
            candidate.epoch = scene_epoch
            return candidate

        candidate = PlanCandidate()
        _set_candidate_base(candidate, entry)
        candidate.revision = scene_revision
        candidate.epoch = scene_epoch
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
            self._apply_ruckig(candidate, scene_msg, velocity, acceleration, scene_revision, scene_epoch)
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
        response.revision = 0
        response.epoch = 0
        workdir = None
        workers = []
        scene_state = None
        try:
            registry = self._ensure_registry()
            scene_state = self._build_verified_scene_snapshot()
            scene_revision = int(scene_state.revision)
            scene_epoch = int(scene_state.epoch)
            response.revision = scene_revision
            response.epoch = scene_epoch
            self._check_scene_expectation(
                request.expected_revision, request.expected_epoch, scene_state
            )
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

            scene_msg = scene_state.scene_msg
            current_q = scene_state.current_q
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
                candidate.revision = scene_revision
                candidate.epoch = scene_epoch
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
                        scene_revision,
                        scene_epoch,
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
            response.revision = scene_revision
            response.epoch = scene_epoch
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
            response.candidates = []
        except Exception as exc:
            self.get_logger().error(
                f"Внутренняя ошибка параллельного планирования: {exc!r}"
            )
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
    # Сравнение планировщиков
    # ------------------------------------------------------------------

    @staticmethod
    def _benchmark_has_russian(text: str) -> bool:
        """Проверяет наличие кириллицы в сообщении пользователю."""
        return any("\u0400" <= ch <= "\u04ff" for ch in str(text or ""))

    def _benchmark_metrics_message(self, metrics: dict) -> BenchmarkMetrics:
        """Строит сообщение метрик; отсутствующие значения задаются как NaN."""
        message = BenchmarkMetrics()
        present = benchmarks.metrics_present(metrics)
        message.available = bool(benchmarks.metrics_available(metrics))
        message.present = [bool(value) for value in present]
        message.missing = [str(name) for name in benchmarks.missing_metrics(metrics)]
        for key in benchmarks.METRIC_KEYS:
            value = metrics.get(key)
            setattr(
                message,
                key,
                float(value) if value is not None else float("nan"),
            )
        return message

    def _benchmark_series_message(
        self,
        *,
        payload: dict,
        created_at,
        scene_msg,
        start_q: list[float],
        goal,
        selected_entries,
        run_messages,
    ) -> BenchmarkSeries:
        """Строит сообщение серии с зафиксированным снимком, прогонами и сводкой."""
        snapshot = payload["snapshot"]
        summary = payload["summary"]
        message = BenchmarkSeries()
        message.series_id = str(payload["series_id"])
        message.created_at = copy.deepcopy(created_at)
        message.group_name = str(snapshot.get("group_name", ""))
        message.pose_link = str(snapshot.get("pose_link", ""))
        message.scene = copy.deepcopy(scene_msg)
        start_state = RobotStateMsg()
        start_state.joint_state.name = list(benchmarks.JOINT_NAMES)
        start_state.joint_state.position = [float(v) for v in start_q]
        message.start_state = start_state
        message.start_joints = [float(v) for v in start_q]
        message.goal = copy.deepcopy(goal)
        message.moveit_version = str(snapshot.get("moveit_version", ""))
        message.ompl_version = str(snapshot.get("ompl_version", ""))
        message.selected_planners = [copy.deepcopy(entry) for entry in selected_entries]
        message.repeats = int(snapshot.get("repeats", 0))
        seeds = snapshot.get("seeds", [])
        message.seed_names = [str(seed.get("name", "")) for seed in seeds]
        message.seed_joints_flat = [
            float(value)
            for seed in seeds
            for value in seed.get("joints", [])
        ]
        message.planning_time_budget_s = float(snapshot.get("planning_time_budget_s", 0.0))
        message.timeout_s = float(snapshot.get("timeout_s", 0.0))
        message.velocity_scaling = float(snapshot.get("velocity_scaling", 0.0))
        message.acceleration_scaling = float(snapshot.get("acceleration_scaling", 0.0))
        message.planning_attempts = int(snapshot.get("planning_attempts", 0))
        message.smooth_ruckig = bool(snapshot.get("smooth_ruckig", False))
        message.discretization_step_s = float(snapshot.get("discretization_step_s", 0.0))
        message.parametrization = str(snapshot.get("parametrization", ""))
        message.jerk_method = str(snapshot.get("jerk_method", ""))
        message.clearance_method = str(snapshot.get("clearance_method", ""))
        message.revision = int(snapshot.get("revision", 0))
        message.epoch = int(snapshot.get("epoch", 0))
        message.runs = list(run_messages)
        message.total_runs = int(summary.get("total_runs", 0))
        message.success_count = int(summary.get("success_count", 0))
        message.failure_count = int(summary.get("failure_count", 0))
        message.timeout_count = int(summary.get("timeout_count", 0))
        message.cancelled_count = int(summary.get("cancelled_count", 0))
        message.success_rate = float(summary.get("success_rate", 0.0))
        available = []
        counts = []
        means = []
        minimums = []
        maximums = []
        metric_stats = summary.get("metrics", {})
        for metric_key in benchmarks.METRIC_KEYS:
            stats = metric_stats.get(metric_key, {})
            available.append(bool(stats.get("available", False)))
            counts.append(int(stats.get("count", 0)))
            for target, source in ((means, "mean"), (minimums, "min"), (maximums, "max")):
                value = stats.get(source)
                target.append(float(value) if value is not None else float("nan"))
        message.summary_metric_available = available
        message.summary_metric_count = counts
        message.summary_metric_mean = means
        message.summary_metric_min = minimums
        message.summary_metric_max = maximums
        message.summary_json = json.dumps(
            summary, ensure_ascii=False, sort_keys=True, allow_nan=False
        )
        return message

    def _benchmark_run_message(self, record: dict, trajectory) -> BenchmarkRun:
        """Строит сообщение одной записи запуска серии."""
        message = BenchmarkRun()
        message.series_id = str(record.get("series_id", ""))
        message.index = int(record.get("index", 0))
        message.planner = str(record.get("planner", ""))
        message.pipeline = str(record.get("pipeline", ""))
        message.planner_id = str(record.get("planner_id", ""))
        message.repeat = int(record.get("repeat", 0))
        message.seed = str(record.get("seed", ""))
        message.outcome = str(record.get("outcome", ""))
        message.code = str(record.get("code", ""))
        message.message = str(record.get("message", ""))
        message.success = bool(record.get("success", False))
        message.timed_out = bool(record.get("timed_out", False))
        message.cancelled = bool(record.get("cancelled", False))
        message.timeout_s = float(record.get("timeout_s", 0.0))
        metrics = {key: record.get(key) for key in benchmarks.METRIC_KEYS}
        message.metrics = self._benchmark_metrics_message(metrics)
        message.has_trajectory = bool(record.get("has_trajectory", False))
        message.trajectory = (
            copy.deepcopy(trajectory) if trajectory is not None else RobotTrajectory()
        )
        message.revision = int(record.get("revision", 0) or 0)
        message.epoch = int(record.get("epoch", 0) or 0)
        return message

    def _compute_min_clearance(self, scene_msg, trajectory_msg, group_name: str) -> float:
        """Вычисляет минимальный зазор траектории до препятствий сцены [м]."""
        from moveit.core.collision_detection import CollisionRequest, CollisionResult
        from moveit.core.planning_scene import PlanningScene as CorePlanningScene
        from moveit.core.robot_state import RobotState as CoreRobotState

        try:
            scene = CorePlanningScene(self._robot_model)
            try:
                scene.process_planning_scene_world(scene_msg.world)
            except Exception:
                for obj in scene_msg.world.collision_objects:
                    scene.apply_collision_object(obj)
            acm = benchmarks.build_allowed_collision_matrix(scene_msg)
            if acm is not None:
                scene.allowed_collision_matrix = acm
            attached = getattr(scene_msg.robot_state, "attached_collision_objects", [])
            for item in attached:
                try:
                    scene.process_attached_collision_object(item)
                except Exception:
                    pass
        except Exception as exc:
            raise benchmarks.BenchmarkError(
                benchmarks.BenchmarkCode.INVALID_SCENE,
                f"Не удалось применить снимок Planning Scene для расчёта зазора: {exc}",
            ) from exc
        samples = benchmarks.parse_trajectory_samples(trajectory_msg)
        joint_names = list(self._joint_names) if self._joint_names else list(benchmarks.JOINT_NAMES)
        request = CollisionRequest()
        if group_name:
            request.joint_model_group_name = str(group_name)
        request.distance = True
        request.contacts = False
        minimum = None
        for index, position in enumerate(samples["positions"]):
            mapping = dict(zip(benchmarks.JOINT_NAMES, position))
            ordered = [float(mapping.get(name, position[index_name])) for index_name, name in enumerate(joint_names)]
            state = CoreRobotState(self._robot_model)
            try:
                state.set_joint_group_positions(group_name, ordered)
                state.update()
                result = CollisionResult()
                scene.check_collision(request, result, state)
            except Exception as exc:
                raise benchmarks.BenchmarkError(
                    benchmarks.BenchmarkCode.CLEARANCE_FAILED,
                    f"Ошибка расчёта зазора в точке {index}: {exc}",
                ) from exc
            distance = float(result.distance)
            if not math.isfinite(distance):
                continue
            if distance < 0.0:
                distance = 0.0
            if minimum is None or distance < minimum:
                minimum = distance
        if minimum is None:
            raise benchmarks.BenchmarkError(
                benchmarks.BenchmarkCode.CLEARANCE_FAILED,
                "Не удалось получить минимальный зазор траектории до препятствий",
            )
        self.get_logger().info(
            "Минимальный зазор траектории: "
            f"{minimum:.6f} м; объектов в сцене={len(scene_msg.world.collision_objects)}; "
            f"идентификаторы={[obj.id for obj in scene_msg.world.collision_objects]}"
        )
        return float(minimum)

    def _kill_benchmark_worker(self, process, log_handle) -> None:
        """Завершает группу процессов рабочего процесса бенчмарка."""
        if process is not None:
            try:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3.0)
            except Exception:
                pass
            for handle in (process.stdin, process.stdout):
                try:
                    if handle is not None:
                        handle.close()
                except Exception:
                    pass
        try:
            if log_handle is not None:
                log_handle.close()
        except Exception:
            pass

    def _run_benchmark_worker(
        self,
        *,
        workdir: Path,
        index: int,
        series_id: str,
        scene_path: Path,
        goal_path: Path,
        entry,
        start_q: list[float],
        timeout: float,
        base_params: dict,
        cancel_event: threading.Event,
    ) -> dict:
        """Запускает изолированный реальный запрос планирования без исполнителя."""
        node_name = f"planning_benchmark_{uuid.uuid4().hex[:10]}"
        run_dir = workdir / f"run_{index}"
        run_dir.mkdir(parents=True, exist_ok=True)
        request_path = run_dir / "request.json"
        result_path = run_dir / "result.json"
        trajectory_path = run_dir / "trajectory.cdr"
        params_path = run_dir / "params.yaml"
        log_path = run_dir / "worker.log"
        request_payload = {
            "node_name": node_name,
            "pipeline": entry.pipeline,
            "planner_id": entry.planner_id,
            "goal_file": str(goal_path),
            "scene_file": str(scene_path),
            "start_joints": [float(v) for v in start_q],
            "group_name": self._planning_group,
            "pose_link": self._pose_link,
            "timeout": float(timeout),
        }
        request_path.write_text(
            json.dumps(request_payload, ensure_ascii=False), encoding="utf-8"
        )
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
            cwd=run_dir,
            env=worker_env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=log_handle,
            text=True,
            bufsize=1,
            start_new_session=True,
        )

        def cancelled_result(elapsed):
            return {
                "outcome": benchmarks.BenchmarkCode.OUTCOME_CANCELLED,
                "code": benchmarks.BenchmarkCode.CANCELLED,
                "message": (
                    f"Планировщик '{entry.id}' остановлен: "
                    "серия сравнения планировщиков отменена пользователем"
                ),
                "planning_time_s": elapsed,
                "trajectory": None,
            }

        try:
            ready = False
            ready_deadline = time.monotonic() + 25.0
            while time.monotonic() < ready_deadline:
                if cancel_event.is_set():
                    self._kill_benchmark_worker(process, log_handle)
                    return cancelled_result(None)
                line = self._read_line_timeout(process, 0.1)
                if line is not None and line.strip() == "READY":
                    ready = True
                    break
                if process.poll() is not None:
                    break
            if cancel_event.is_set():
                self._kill_benchmark_worker(process, log_handle)
                return cancelled_result(None)
            if not ready:
                return {
                    "outcome": benchmarks.BenchmarkCode.OUTCOME_FAILED,
                    "code": benchmarks.BenchmarkCode.PLANNING_FAILED,
                    "message": (
                        f"Рабочий процесс планировщика '{entry.id}' не подтвердил готовность: "
                        + self._tail_log(log_path)
                    ),
                    "planning_time_s": None,
                    "trajectory": None,
                }
            started = time.monotonic()
            try:
                process.stdin.write("GO\n")
                process.stdin.flush()
            except Exception as exc:
                return {
                    "outcome": benchmarks.BenchmarkCode.OUTCOME_FAILED,
                    "code": benchmarks.BenchmarkCode.PLANNING_FAILED,
                    "message": f"Не удалось запустить планирование '{entry.id}': {exc}",
                    "planning_time_s": None,
                    "trajectory": None,
                }
            while True:
                if cancel_event.is_set():
                    elapsed = time.monotonic() - started
                    self._kill_benchmark_worker(process, log_handle)
                    return cancelled_result(float(elapsed))
                if process.poll() is not None:
                    break
                if time.monotonic() - started >= timeout:
                    self._kill_benchmark_worker(process, log_handle)
                    return {
                        "outcome": benchmarks.BenchmarkCode.OUTCOME_TIMEOUT,
                        "code": benchmarks.BenchmarkCode.PLANNER_TIMEOUT,
                        "message": (
                            f"Планировщик '{entry.id}' превысил таймаут "
                            f"{timeout:.3f} с и был остановлен"
                        ),
                        "planning_time_s": float(timeout),
                        "trajectory": None,
                    }
                time.sleep(0.01)
            result_data = None
            read_error = "некорректный формат файла результата"
            if result_path.is_file():
                try:
                    loaded = json.loads(result_path.read_text(encoding="utf-8"))
                    if isinstance(loaded, dict):
                        result_data = loaded
                    else:
                        read_error = "корень файла результата не является объектом"
                except Exception as exc:
                    result_data = None
                    read_error = str(exc)
            else:
                read_error = "файл результата не создан"
            if not isinstance(result_data, dict):
                return {
                    "outcome": benchmarks.BenchmarkCode.OUTCOME_FAILED,
                    "code": benchmarks.BenchmarkCode.PLANNING_FAILED,
                    "message": (
                        f"Рабочий процесс '{entry.id}' завершился без результата: "
                        f"{read_error}; " + self._tail_log(log_path)
                    ),
                    "planning_time_s": None,
                    "trajectory": None,
                }
            planning_time = benchmarks.finite_or_none(result_data.get("planning_time"))
            if result_data.get("success"):
                try:
                    trajectory = self._deserialize_message(trajectory_path, RobotTrajectory)
                except Exception as exc:
                    return {
                        "outcome": benchmarks.BenchmarkCode.OUTCOME_FAILED,
                        "code": benchmarks.BenchmarkCode.PLANNING_FAILED,
                        "message": f"Не удалось прочитать траекторию '{entry.id}': {exc}",
                        "planning_time_s": planning_time,
                        "trajectory": None,
                    }
                points = len(trajectory.joint_trajectory.points)
                if points < 2:
                    return {
                        "outcome": benchmarks.BenchmarkCode.OUTCOME_FAILED,
                        "code": benchmarks.BenchmarkCode.PLANNING_FAILED,
                        "message": f"Планировщик '{entry.id}' вернул пустую траекторию",
                        "planning_time_s": planning_time,
                        "trajectory": None,
                    }
                message = str(
                    result_data.get("message")
                    or f"План построен планировщиком '{entry.id}'"
                )
                if not self._benchmark_has_russian(message):
                    message = f"План построен планировщиком '{entry.id}'"
                return {
                    "outcome": benchmarks.BenchmarkCode.OUTCOME_SUCCESS,
                    "code": benchmarks.BenchmarkCode.OK,
                    "message": message,
                    "planning_time_s": planning_time,
                    "trajectory": trajectory,
                }
            code = str(result_data.get("code") or benchmarks.BenchmarkCode.PLANNING_FAILED)
            timed_out = bool(result_data.get("timed_out", False)) or code == "PLANNER_TIMEOUT"
            message = str(
                result_data.get("message") or "Планировщик не построил траекторию"
            )
            if not self._benchmark_has_russian(message):
                message = "Ошибка планировщика: " + message
            if not timed_out:
                log_tail = self._tail_log(log_path, 500).strip()
                if log_tail:
                    self.get_logger().info(
                        f"Диагностика планировщика '{entry.id}': {log_tail}"
                    )
            if timed_out:
                code = benchmarks.BenchmarkCode.PLANNER_TIMEOUT
                outcome = benchmarks.BenchmarkCode.OUTCOME_TIMEOUT
            else:
                outcome = benchmarks.BenchmarkCode.OUTCOME_FAILED
            return {
                "outcome": outcome,
                "code": code,
                "message": message,
                "planning_time_s": planning_time,
                "trajectory": None,
            }
        finally:
            self._kill_benchmark_worker(process, log_handle)

    def _handle_benchmark_run(
        self,
        request: RunPlannerBenchmark.Request,
        response: RunPlannerBenchmark.Response,
    ) -> RunPlannerBenchmark.Response:
        """Обработчик /planning/benchmark/run: серия реальных запросов без исполнителя."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.INVALID_REQUEST
        response.message = "Серия сравнения планировщиков не выполнена"
        series_id = str(request.series_id or "").strip() or f"benchmark_{uuid.uuid4().hex[:12]}"
        workdir = None
        cancel_event = None
        try:
            registry = self._ensure_registry()
            profile = self._benchmark_profile
            planners_raw = [str(item or "").strip() for item in request.planners]
            allowed = self._allowed_ids_message(registry)
            if not planners_raw:
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.PLANNER_SELECTION_REQUIRED,
                    "Не выбран ни один планировщик для сравнения. "
                    f"Допустимые идентификаторы: {allowed}",
                )
            if any(item.lower() == "auto" for item in planners_raw):
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.PLANNER_NOT_FOUND,
                    "Автоматический выбор планировщика 'auto' запрещён: укажите явные "
                    f"идентификаторы. Допустимые идентификаторы: {allowed}",
                )
            if len(set(planners_raw)) != len(planners_raw):
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.DUPLICATE_PLANNER,
                    "Список планировщиков содержит дубликаты; укажите каждого один раз",
                )
            entries = {}
            selected_entries = []
            for item in planners_raw:
                matching = None
                for entry in registry.planners:
                    if entry.id == item:
                        matching = entry
                        break
                if matching is None:
                    raise PlanningValidationError(
                        benchmarks.BenchmarkCode.PLANNER_NOT_FOUND,
                        f"Планировщик '{item}' отсутствует в реестре MoveIt. "
                        f"Допустимые идентификаторы: {allowed}",
                    )
                if not matching.available:
                    raise PlanningValidationError(
                        benchmarks.BenchmarkCode.PLANNER_INCOMPATIBLE,
                        f"Планировщик '{item}' несовместим: "
                        f"{matching.reason or 'недоступен'}. Допустимые идентификаторы: {allowed}",
                    )
                entries[item] = matching
                selected_entries.append(matching)
            goal_type = str(request.goal.type or "").strip().lower()
            if goal_type not in ("joints", "pose", "named"):
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_GOAL_TYPE,
                    "Сравнение планировщиков поддерживает цели joints, pose и named",
                )
            for entry in entries.values():
                self._check_goal_supported(entry, goal_type)
            repeats = int(request.repeats) if int(request.repeats) > 0 else int(profile["repeats"])
            if repeats <= 0 or repeats > int(profile["max_repeats"]):
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_REPEATS,
                    f"Число повторов должно быть в диапазоне [1; {profile['max_repeats']}], "
                    f"получено {repeats}",
                )
            total_runs = len(planners_raw) * repeats
            if total_runs > int(profile["max_runs"]):
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_REPEATS,
                    f"Число запусков серии {total_runs} превышает предел профиля "
                    f"{profile['max_runs']}",
                )
            if request.timeout and float(request.timeout) != 0.0:
                timeout = self._parse_timeout(float(request.timeout))
            else:
                timeout = float(profile["timeout_s"])
            if not math.isfinite(timeout) or timeout <= 0.0:
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_TIMEOUT,
                    "Таймаут запуска бенчмарка должен быть положительным конечным числом",
                )
            velocity = self._validate_scaling(
                request.goal.velocity_scaling, profile["velocity_scaling"]
            )
            acceleration = self._validate_scaling(
                request.goal.acceleration_scaling, profile["acceleration_scaling"]
            )
            attempts = (
                int(request.goal.planning_attempts)
                if int(request.goal.planning_attempts) > 0
                else int(profile["planning_attempts"])
            )
            if attempts <= 0 or attempts > 100:
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_REQUEST,
                    f"Недопустимое число попыток планирования: {attempts}",
                )
            planning_time_budget = float(request.goal.planning_time or 0.0)
            if planning_time_budget <= 0.0:
                planning_time_budget = float(profile["planning_time_s"])
            if not math.isfinite(planning_time_budget) or planning_time_budget <= 0.0:
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_TIMEOUT,
                    "Время планирования бенчмарка должно быть положительным конечным числом",
                )
            with self._benchmark_lock:
                if series_id in self._benchmark_series or series_id in self._benchmark_cancel_events:
                    raise PlanningValidationError(
                        benchmarks.BenchmarkCode.SERIES_EXISTS,
                        f"Серия сравнения планировщиков '{series_id}' уже существует",
                    )
            scene_state = self._build_verified_scene_snapshot()
            self._check_scene_expectation(
                request.expected_revision, request.expected_epoch, scene_state
            )
            scene_revision = int(scene_state.revision)
            scene_epoch = int(scene_state.epoch)
            scene_msg = scene_state.scene_msg
            current_q = scene_state.current_q
            start_q = (
                self._joints_from_state_msg(request.start_state)
                if request.has_start_state
                else current_q
            )
            original_goal = copy.deepcopy(request.goal)
            goal_copy = copy.deepcopy(request.goal)
            goal_copy.velocity_scaling = velocity
            goal_copy.acceleration_scaling = acceleration
            goal_copy.planning_attempts = attempts
            goal_copy.planning_time = float(min(planning_time_budget, timeout))
            created_at = self.get_clock().now().to_msg()
            created_at_dict = {
                "sec": int(created_at.sec),
                "nanosec": int(created_at.nanosec),
            }
            digest = benchmarks.scene_digest(scene_msg)
            seeds = [{"name": "start", "joints": [float(v) for v in start_q]}]
            selected_payload = [
                {
                    "id": entry.id,
                    "pipeline": entry.pipeline,
                    "planner_id": entry.planner_id,
                    "plugin": entry.plugin,
                    "version": entry.version,
                    "algorithm_type": entry.algorithm_type,
                    "available": bool(entry.available),
                }
                for entry in selected_entries
            ]
            discretization = benchmarks.discretization_metadata(
                step_s=profile["discretization_step_s"],
                parametrization=profile["parametrization"],
                jerk_method=profile["jerk_method"],
                clearance_method=profile["clearance_method"],
                clearance_group=profile["clearance_group"],
                velocity_scaling=velocity,
                acceleration_scaling=acceleration,
                uniform_discretization=True,
                path_tolerance_rad=profile.get("path_tolerance_rad"),
            )
            snapshot_dict = benchmarks.snapshot_to_dict(
                series_id=series_id,
                created_at=created_at_dict,
                group_name=self._planning_group,
                pose_link=self._pose_link,
                scene_msg=scene_msg,
                start_joints=start_q,
                goal=goal_copy,
                moveit_version=registry.moveit_version,
                ompl_version=registry.ompl_version,
                selected_planners=selected_payload,
                repeats=repeats,
                seeds=seeds,
                planning_time_budget_s=planning_time_budget,
                timeout_s=timeout,
                velocity_scaling=velocity,
                acceleration_scaling=acceleration,
                planning_attempts=attempts,
                smooth_ruckig=False,
                discretization=discretization,
                revision=scene_revision,
                epoch=scene_epoch,
                digest=digest,
            )
            workdir = Path(tempfile.mkdtemp(prefix="iiwa_benchmark_", dir="/tmp"))
            scene_path = workdir / "scene.cdr"
            goal_path = workdir / "goal.cdr"
            self._serialize_message(scene_path, scene_msg)
            self._serialize_message(goal_path, goal_copy)
            base_params = self._collect_parameters()
            cancel_event = threading.Event()
            with self._benchmark_lock:
                self._benchmark_cancel_events[series_id] = cancel_event
            run_records = []
            run_messages = []
            run_index = 0
            for planner_id in planners_raw:
                entry = entries[planner_id]
                for repeat_index in range(1, repeats + 1):
                    if cancel_event.is_set():
                        metrics = benchmarks.empty_metrics(None)
                        record = benchmarks.make_run_record(
                            series_id=series_id,
                            index=run_index,
                            planner=entry.id,
                            pipeline=entry.pipeline,
                            planner_id=entry.planner_id,
                            repeat=repeat_index,
                            seed="start",
                            outcome=benchmarks.BenchmarkCode.OUTCOME_CANCELLED,
                            code=benchmarks.BenchmarkCode.CANCELLED,
                            message=(
                                "Серия сравнения планировщиков отменена пользователем "
                                "до запуска"
                            ),
                            timeout_s=timeout,
                            metrics=metrics,
                            has_trajectory=False,
                            revision=scene_revision,
                            epoch=scene_epoch,
                        )
                        run_records.append(record)
                        run_messages.append(self._benchmark_run_message(record, None))
                        run_index += 1
                        continue
                    worker_result = self._run_benchmark_worker(
                        workdir=workdir,
                        index=run_index,
                        series_id=series_id,
                        scene_path=scene_path,
                        goal_path=goal_path,
                        entry=entry,
                        start_q=start_q,
                        timeout=timeout,
                        base_params=base_params,
                        cancel_event=cancel_event,
                    )
                    outcome = worker_result["outcome"]
                    code = worker_result["code"]
                    message = worker_result["message"]
                    planning_time = worker_result.get("planning_time_s")
                    trajectory = worker_result.get("trajectory")
                    normalized_trajectory = None
                    metrics = benchmarks.empty_metrics(planning_time)
                    has_trajectory = False
                    point_count = 0
                    if outcome == benchmarks.BenchmarkCode.OUTCOME_SUCCESS and trajectory is not None:
                        retime_request = RetimeTrajectory.Request()
                        retime_request.trajectory = copy.deepcopy(trajectory)
                        retime_request.planning_scene = copy.deepcopy(scene_msg)
                        retime_request.group_name = self._planning_group
                        retime_request.velocity_scaling_factor = float(velocity)
                        retime_request.acceleration_scaling_factor = float(acceleration)
                        retime_request.sample_period = float(profile["discretization_step_s"])
                        retime_request.method = "time_optimal"
                        retime_request.path_tolerance = float(
                            profile.get("path_tolerance_rad", 0.00001)
                        )
                        retime_request.revision = int(scene_revision)
                        retime_request.epoch = int(scene_epoch)
                        retime_response, retime_error = self._call_sync(
                            "retime", retime_request, timeout=max(20.0, timeout + 15.0)
                        )
                        pair_mismatch = (
                            retime_response is not None
                            and bool(retime_response.success)
                            and (
                                int(retime_response.revision) != int(scene_revision)
                                or int(retime_response.epoch) != int(scene_epoch)
                            )
                        )
                        if retime_error or retime_response is None or not retime_response.success or pair_mismatch:
                            outcome = benchmarks.BenchmarkCode.OUTCOME_FAILED
                            code = (
                                PlanningCode.SCENE_STALE
                                if pair_mismatch
                                else benchmarks.BenchmarkCode.PARAMETRIZATION_FAILED
                            )
                            detail = (
                                retime_error
                                or (
                                    retime_response.message
                                    if retime_response is not None
                                    else "нет ответа"
                                )
                            )
                            message = (
                                "Не удалось нормализовать траекторию Ruckig с общим шагом: "
                                + str(detail)
                            )
                            metrics = benchmarks.empty_metrics(planning_time)
                        else:
                            normalized_trajectory = retime_response.trajectory
                            try:
                                clearance = self._compute_min_clearance(
                                    scene_msg,
                                    normalized_trajectory,
                                    profile["clearance_group"],
                                )
                                metrics = benchmarks.compute_trajectory_metrics(
                                    normalized_trajectory,
                                    planning_time_s=planning_time,
                                    clearance_m=clearance,
                                )
                                has_trajectory = True
                                point_count = len(
                                    normalized_trajectory.joint_trajectory.points
                                )
                            except benchmarks.BenchmarkError as exc:
                                outcome = benchmarks.BenchmarkCode.OUTCOME_FAILED
                                code = exc.code
                                message = exc.message
                                metrics = benchmarks.empty_metrics(planning_time)
                                normalized_trajectory = None
                    if outcome != benchmarks.BenchmarkCode.OUTCOME_SUCCESS and not self._benchmark_has_russian(message):
                        message = "Ошибка планирования: " + str(message)
                    record = benchmarks.make_run_record(
                        series_id=series_id,
                        index=run_index,
                        planner=entry.id,
                        pipeline=entry.pipeline,
                        planner_id=entry.planner_id,
                        repeat=repeat_index,
                        seed="start",
                        outcome=outcome,
                        code=code,
                        message=message,
                        timeout_s=timeout,
                        metrics=metrics,
                        has_trajectory=has_trajectory,
                        trajectory_waypoint_count=point_count,
                        revision=scene_revision,
                        epoch=scene_epoch,
                    )
                    run_records.append(record)
                    run_messages.append(
                        self._benchmark_run_message(
                            record,
                            normalized_trajectory if has_trajectory else None,
                        )
                    )
                    run_index += 1
            payload = benchmarks.make_series_payload(
                series_id=series_id,
                created_at=created_at_dict,
                snapshot=snapshot_dict,
                runs=run_records,
                discretization=discretization,
            )
            summary_payload = payload["summary"]
            series_message = self._benchmark_series_message(
                payload=payload,
                created_at=created_at,
                scene_msg=scene_msg,
                start_q=start_q,
                goal=goal_copy,
                selected_entries=selected_entries,
                run_messages=run_messages,
            )
            with self._benchmark_lock:
                self._benchmark_series[series_id] = {
                    "payload": payload,
                    "message": series_message,
                }
                self._benchmark_order.append(series_id)
            response.success = True
            response.code = benchmarks.BenchmarkCode.OK
            response.message = (
                f"Серия сравнения планировщиков '{series_id}' завершена: успешно "
                f"{summary_payload['success_count']} из {summary_payload['total_runs']} запусков; "
                "цели исполнителю не отправлялись"
            )
            response.series_id = series_id
            response.series = series_message
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except benchmarks.BenchmarkError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = benchmarks.BenchmarkCode.PLANNING_FAILED
            response.message = f"Внутренняя ошибка сравнения планировщиков: {exc}"
        finally:
            if cancel_event is not None:
                with self._benchmark_lock:
                    self._benchmark_cancel_events.pop(series_id, None)
            if workdir is not None:
                try:
                    import shutil

                    shutil.rmtree(workdir, ignore_errors=True)
                except Exception:
                    pass
        return response

    def _handle_benchmark_export(
        self,
        request: ExportPlannerBenchmark.Request,
        response: ExportPlannerBenchmark.Response,
    ) -> ExportPlannerBenchmark.Response:
        """Обработчик /planning/benchmark/export: JSON или CSV одной серии."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.INVALID_FORMAT
        response.message = "Экспорт серии сравнения планировщиков не выполнен"
        response.format = str(request.format or "")
        response.content = ""
        response.path = ""
        try:
            fmt = str(request.format or "").strip().lower()
            if fmt not in ("json", "csv"):
                raise benchmarks.BenchmarkError(
                    benchmarks.BenchmarkCode.INVALID_FORMAT,
                    f"Неизвестный формат экспорта '{request.format}': допустимы json и csv",
                )
            series_id = str(request.series_id or "").strip()
            with self._benchmark_lock:
                stored = self._benchmark_series.get(series_id)
            if stored is None:
                raise benchmarks.BenchmarkError(
                    benchmarks.BenchmarkCode.SERIES_NOT_FOUND,
                    f"Серия сравнения планировщиков '{series_id}' не найдена",
                )
            payload = stored["payload"]
            content = (
                benchmarks.export_json(payload)
                if fmt == "json"
                else benchmarks.export_csv(payload)
            )
            path_text = str(request.path or "").strip()
            if path_text:
                try:
                    output_path = Path(path_text)
                    output_path.parent.mkdir(parents=True, exist_ok=True)
                    output_path.write_text(content, encoding="utf-8")
                except Exception as exc:
                    raise benchmarks.BenchmarkError(
                        benchmarks.BenchmarkCode.EXPORT_FAILED,
                        f"Не удалось записать файл экспорта '{path_text}': {exc}",
                    ) from exc
            response.success = True
            response.code = benchmarks.BenchmarkCode.OK
            response.message = f"Серия сравнения планировщиков экспортирована в {fmt.upper()}"
            response.format = fmt
            response.content = content
            response.path = path_text
        except benchmarks.BenchmarkError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = benchmarks.BenchmarkCode.EXPORT_FAILED
            response.message = f"Ошибка экспорта серии сравнения планировщиков: {exc}"
        return response

    def _handle_benchmark_get(
        self,
        request: GetPlannerBenchmark.Request,
        response: GetPlannerBenchmark.Response,
    ) -> GetPlannerBenchmark.Response:
        """Обработчик /planning/benchmark/get: чтение сохранённой серии."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.SERIES_NOT_FOUND
        response.message = "Серия сравнения планировщиков не найдена"
        series_id = str(request.series_id or "").strip()
        with self._benchmark_lock:
            stored = self._benchmark_series.get(series_id)
        if stored is None:
            response.message = f"Серия сравнения планировщиков '{series_id}' не найдена"
            return response
        response.success = True
        response.code = benchmarks.BenchmarkCode.OK
        response.message = f"Серия сравнения планировщиков '{series_id}' прочитана"
        response.series = copy.deepcopy(stored["message"])
        return response

    def _handle_benchmark_list(
        self,
        request: ListPlannerBenchmarks.Request,
        response: ListPlannerBenchmarks.Response,
    ) -> ListPlannerBenchmarks.Response:
        """Обработчик /planning/benchmark/list: список сохранённых серий."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.INVALID_REQUEST
        response.message = "Список серий сравнения планировщиков не получен"
        try:
            limit = int(request.limit)
            with self._benchmark_lock:
                ids = list(self._benchmark_order)
                if limit > 0:
                    ids = ids[-limit:]
                items = [self._benchmark_series[series_id] for series_id in ids if series_id in self._benchmark_series]
            for stored in items:
                payload = stored["payload"]
                response.series_ids.append(str(payload["series_id"]))
                response.summaries_json.append(
                    json.dumps(
                        payload["summary"],
                        ensure_ascii=False,
                        sort_keys=True,
                        allow_nan=False,
                    )
                )
            response.success = True
            response.code = benchmarks.BenchmarkCode.OK
            response.message = f"Получено серий сравнения планировщиков: {len(response.series_ids)}"
        except Exception as exc:
            response.success = False
            response.code = benchmarks.BenchmarkCode.INVALID_REQUEST
            response.message = f"Ошибка чтения списка серий сравнения планировщиков: {exc}"
        return response

    def _handle_benchmark_cancel(
        self,
        request: CancelPlannerBenchmark.Request,
        response: CancelPlannerBenchmark.Response,
    ) -> CancelPlannerBenchmark.Response:
        """Обработчик /planning/benchmark/cancel: отмена активной серии."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.SERIES_NOT_ACTIVE
        response.message = "Активная серия сравнения планировщиков не найдена"
        series_id = str(request.series_id or "").strip()
        with self._benchmark_lock:
            event = self._benchmark_cancel_events.get(series_id)
        if event is None:
            response.message = (
                f"Активная серия сравнения планировщиков '{series_id}' не найдена "
                "или уже завершена"
            )
            return response
        event.set()
        response.success = True
        response.code = benchmarks.BenchmarkCode.OK
        response.message = f"Запрос отмены серии сравнения планировщиков '{series_id}' принят"
        return response

    def _handle_benchmark_analyze(
        self,
        request: AnalyzeBenchmarkTrajectory.Request,
        response: AnalyzeBenchmarkTrajectory.Response,
    ) -> AnalyzeBenchmarkTrajectory.Response:
        """Обработчик /planning/benchmark/analyze: метрики известной траектории."""
        response.success = False
        response.code = benchmarks.BenchmarkCode.INVALID_TRAJECTORY
        response.message = "Метрики известной траектории не рассчитаны"
        response.series_id = ""
        response.json = ""
        response.csv = ""
        started = time.monotonic()
        try:
            profile = self._benchmark_profile
            registry = self._ensure_registry()
            series_id = (
                str(request.series_id or "").strip()
                or f"reference_{uuid.uuid4().hex[:12]}"
            )
            group_name = str(request.group_name or self._planning_group).strip() or self._planning_group
            if group_name != self._planning_group:
                raise PlanningValidationError(
                    benchmarks.BenchmarkCode.INVALID_REQUEST,
                    f"Группа планирования '{group_name}' не поддерживается: "
                    f"доступна '{self._planning_group}'",
                )
            with self._benchmark_lock:
                if series_id in self._benchmark_series or series_id in self._benchmark_cancel_events:
                    raise PlanningValidationError(
                        benchmarks.BenchmarkCode.SERIES_EXISTS,
                        f"Серия сравнения планировщиков '{series_id}' уже существует",
                    )
            scene_state = self._build_verified_scene_snapshot(timeout=3.0)
            scene_msg = scene_state.scene_msg
            scene_revision = int(scene_state.revision)
            scene_epoch = int(scene_state.epoch)
            if request.parametrize:
                retime_request = RetimeTrajectory.Request()
                retime_request.trajectory = copy.deepcopy(request.trajectory)
                retime_request.planning_scene = copy.deepcopy(scene_msg)
                retime_request.group_name = group_name
                retime_request.velocity_scaling_factor = float(profile["velocity_scaling"])
                retime_request.acceleration_scaling_factor = float(profile["acceleration_scaling"])
                retime_request.sample_period = float(profile["discretization_step_s"])
                retime_request.method = "time_optimal"
                retime_request.path_tolerance = float(
                    profile.get("path_tolerance_rad", 0.00001)
                )
                retime_request.revision = int(scene_revision)
                retime_request.epoch = int(scene_epoch)
                retime_response, retime_error = self._call_sync(
                    "retime", retime_request, timeout=30.0
                )
                pair_mismatch = (
                    retime_response is not None
                    and bool(retime_response.success)
                    and (
                        int(retime_response.revision) != int(scene_revision)
                        or int(retime_response.epoch) != int(scene_epoch)
                    )
                )
                if retime_error or retime_response is None or not retime_response.success or pair_mismatch:
                    detail = (
                        "ответ относится к другой версии снимка"
                        if pair_mismatch
                        else retime_error or (
                            retime_response.message if retime_response is not None else "нет ответа"
                        )
                    )
                    raise benchmarks.BenchmarkError(
                        PlanningCode.SCENE_STALE if pair_mismatch else benchmarks.BenchmarkCode.PARAMETRIZATION_FAILED,
                        f"Не удалось перепараметризовать траекторию Ruckig: {detail}",
                    )
                normalized = retime_response.trajectory
                parametrization = str(profile["parametrization"])
                step_s = float(profile["discretization_step_s"])
                uniform = True
                velocity_scaling = float(profile["velocity_scaling"])
                acceleration_scaling = float(profile["acceleration_scaling"])
            else:
                normalized = copy.deepcopy(request.trajectory)
                samples = benchmarks.parse_trajectory_samples(normalized)
                diffs = [
                    samples["times"][index + 1] - samples["times"][index]
                    for index in range(len(samples["times"]) - 1)
                ]
                uniform = bool(diffs) and all(abs(diff - diffs[0]) <= 1e-9 for diff in diffs)
                step_s = float(diffs[0]) if uniform else 0.0
                parametrization = "fixed_samples"
                velocity_scaling = 1.0
                acceleration_scaling = 1.0
            # Итоговая проверка траектории учитывает включённые препятствия
            # подтверждённого снимка сцены в обоих режимах параметризации.
            self._validate_analyzed_trajectory(
                normalized, scene_msg, group_name, scene_revision, scene_epoch
            )
            samples = benchmarks.parse_trajectory_samples(normalized)
            clearance = self._compute_min_clearance(
                scene_msg, normalized, profile["clearance_group"]
            )
            elapsed = time.monotonic() - started
            if elapsed <= 0.0:
                elapsed = 1e-6
            metrics = benchmarks.compute_trajectory_metrics(
                normalized, planning_time_s=elapsed, clearance_m=clearance
            )
            created_at = self.get_clock().now().to_msg()
            created_at_dict = {
                "sec": int(created_at.sec),
                "nanosec": int(created_at.nanosec),
            }
            first_positions = [float(v) for v in samples["positions"][0]]
            reference_info = PlannerInfo()
            reference_info.id = "reference/known_trajectory"
            reference_info.pipeline = "reference"
            reference_info.planner_id = "known_trajectory"
            reference_info.plugin = "reference"
            reference_info.version = "1"
            reference_info.algorithm_type = "reference"
            reference_info.available = True
            reference_info.supported_goals = ["joints", "pose", "named"]
            selected_payload = [
                {
                    "id": reference_info.id,
                    "pipeline": reference_info.pipeline,
                    "planner_id": reference_info.planner_id,
                    "plugin": reference_info.plugin,
                    "version": reference_info.version,
                    "algorithm_type": reference_info.algorithm_type,
                    "available": True,
                }
            ]
            discretization = benchmarks.discretization_metadata(
                step_s=step_s,
                parametrization=parametrization,
                jerk_method=profile["jerk_method"],
                clearance_method=profile["clearance_method"],
                clearance_group=profile["clearance_group"],
                velocity_scaling=velocity_scaling,
                acceleration_scaling=acceleration_scaling,
                uniform_discretization=uniform,
                path_tolerance_rad=(
                    profile.get("path_tolerance_rad") if request.parametrize else None
                ),
            )
            seeds = [{"name": "reference", "joints": first_positions}]
            snapshot_dict = benchmarks.snapshot_to_dict(
                series_id=series_id,
                created_at=created_at_dict,
                group_name=group_name,
                pose_link=self._pose_link,
                scene_msg=scene_msg,
                start_joints=first_positions,
                goal=request.goal,
                moveit_version=registry.moveit_version,
                ompl_version=registry.ompl_version,
                selected_planners=selected_payload,
                repeats=1,
                seeds=seeds,
                planning_time_budget_s=float(profile["planning_time_s"]),
                timeout_s=float(profile["timeout_s"]),
                velocity_scaling=velocity_scaling,
                acceleration_scaling=acceleration_scaling,
                planning_attempts=1,
                smooth_ruckig=False,
                discretization=discretization,
                revision=scene_revision,
                epoch=scene_epoch,
            )
            point_count = len(normalized.joint_trajectory.points)
            record = benchmarks.make_run_record(
                series_id=series_id,
                index=0,
                planner="reference/known_trajectory",
                pipeline="reference",
                planner_id="known_trajectory",
                repeat=1,
                seed="reference",
                outcome=benchmarks.BenchmarkCode.OUTCOME_SUCCESS,
                code=benchmarks.BenchmarkCode.OK,
                message="Метрики известной траектории рассчитаны без отправки команд исполнителю",
                timeout_s=float(profile["timeout_s"]),
                metrics=metrics,
                has_trajectory=True,
                trajectory_waypoint_count=point_count,
                revision=scene_revision,
                epoch=scene_epoch,
            )
            payload = benchmarks.make_series_payload(
                series_id=series_id,
                created_at=created_at_dict,
                snapshot=snapshot_dict,
                runs=[record],
                discretization=discretization,
            )
            series_message = self._benchmark_series_message(
                payload=payload,
                created_at=created_at,
                scene_msg=scene_msg,
                start_q=first_positions,
                goal=request.goal,
                selected_entries=[reference_info],
                run_messages=[self._benchmark_run_message(record, normalized)],
            )
            if request.store_series:
                with self._benchmark_lock:
                    self._benchmark_series[series_id] = {
                        "payload": payload,
                        "message": series_message,
                    }
                    self._benchmark_order.append(series_id)
            response.success = True
            response.code = benchmarks.BenchmarkCode.OK
            response.message = (
                "Метрики известной траектории рассчитаны; единицы и шаг дискретизации "
                "зафиксированы в экспорте"
            )
            response.series_id = series_id
            response.metrics = self._benchmark_metrics_message(metrics)
            response.normalized_trajectory = copy.deepcopy(normalized)
            response.series = series_message
            response.json = benchmarks.export_json(payload)
            response.csv = benchmarks.export_csv(payload)
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except benchmarks.BenchmarkError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
        except Exception as exc:
            response.success = False
            response.code = benchmarks.BenchmarkCode.INVALID_TRAJECTORY
            response.message = f"Ошибка расчёта метрик известной траектории: {exc}"
        return response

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
            snapshot = (
                self._build_verified_scene_snapshot(timeout=3.0)
                if request.check_collisions
                else None
            )
            with self._monitor.read_only() as ro:
                planning_frame = str(ro.planning_frame or "world")
                if frame != planning_frame:
                    world_from_frame = self._world_from_frame(ro, state, frame)
                    matrix = utils.invert_transform(world_from_frame) @ matrix
            if snapshot is not None:
                collision_free = not self._check_state_collision(
                    snapshot.scene_copy, state
                )
            else:
                collision_free = True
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
            response.revision = int(snapshot.revision) if snapshot is not None else 0
            response.epoch = int(snapshot.epoch) if snapshot is not None else 0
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
            snapshot = (
                self._build_verified_scene_snapshot(timeout=3.0)
                if request.check_collisions
                else None
            )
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
                    response.revision = int(snapshot.revision) if snapshot is not None else 0
                    response.epoch = int(snapshot.epoch) if snapshot is not None else 0
                    return response
                solver_state.update()
                solution = utils.check_joint_vector(
                    solver_state.get_joint_group_positions(self._planning_group)
                )
                fk_pose = solver_state.get_pose(link)
                position_error, orientation_error = utils.pose_error(fk_pose, target_pose)
                _, min_singular, condition, singular = self._jacobian_metrics(solver_state, link)
                colliding = (
                    self._check_state_collision(snapshot.scene_copy, solver_state)
                    if request.check_collisions and snapshot is not None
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
            response.revision = int(snapshot.revision) if snapshot is not None else 0
            response.epoch = int(snapshot.epoch) if snapshot is not None else 0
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
            snapshot = None
            if request.check_collisions:
                snapshot = self._build_verified_scene_snapshot(timeout=3.0)
                colliding = self._check_state_collision(snapshot.scene_copy, state)
            collision_free = not colliding
            valid = bool(within_limits and collision_free and not singular)
            response.success = True
            response.valid = valid
            response.within_limits = bool(within_limits)
            response.collision_free = bool(collision_free)
            response.singular = bool(singular)
            response.min_singular_value = float(min_singular)
            response.condition_number = float(condition)
            response.revision = int(snapshot.revision) if snapshot is not None else 0
            response.epoch = int(snapshot.epoch) if snapshot is not None else 0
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

    def _verify_scene_version_before_execute(self, scene_state):
        """Повторно сверяет revision/epoch сцены перед отправкой траектории исполнителю."""
        try:
            current = self._build_verified_scene_snapshot(timeout=3.0)
        except PlanningValidationError as exc:
            return (
                False,
                exc.code,
                "Не удалось подтвердить актуальность сцены перед исполнением: "
                + exc.message
                + "; траектория не отправлена исполнителю, выполните новое планирование",
            )
        if int(current.epoch) != int(scene_state.epoch):
            return (
                False,
                PlanningCode.STALE_SCENE_EPOCH,
                f"Эпоха мира изменилась после планирования с {int(scene_state.epoch)} "
                f"на {int(current.epoch)}; требуется перепланирование, "
                "траектория не отправлена исполнителю",
            )
        if int(current.revision) != int(scene_state.revision):
            return (
                False,
                PlanningCode.STALE_SCENE_REVISION,
                f"Ревизия сцены изменилась после планирования с "
                f"{int(scene_state.revision)} на {int(current.revision)}; "
                "требуется перепланирование, траектория не отправлена исполнителю",
            )
        return True, PlanningCode.OK, ""

    def _validate_analyzed_trajectory(
        self,
        trajectory,
        scene_msg,
        group_name: str,
        revision: int = 0,
        epoch: int = 0,
    ):
        """Проверяет структуру, лимиты и коллизии контрольной траектории."""
        request = ValidateTrajectory.Request()
        request.trajectory = copy.deepcopy(trajectory)
        request.planning_scene = copy.deepcopy(scene_msg)
        request.group_name = str(group_name)
        request.revision = int(revision)
        request.epoch = int(epoch)
        response, error = self._call_sync("validate_trajectory", request, timeout=30.0)
        if error or response is None:
            raise PlanningValidationError(
                PlanningCode.SCENE_STATE_UNAVAILABLE,
                "Сервис проверки траектории недоступен: " + (error or "нет ответа"),
            )
        returned_pair = (int(getattr(response, "revision", 0) or 0), int(getattr(response, "epoch", 0) or 0))
        expected_pair = (int(revision), int(epoch))
        if returned_pair != expected_pair and (
            bool(response.success) or bool(response.collision) or str(response.code) == "COLLISION"
        ):
            raise PlanningValidationError(
                PlanningCode.SCENE_STALE,
                "Ответ проверки траектории относится к другой версии сцены: "
                f"запрошена revision/epoch {expected_pair[0]}/{expected_pair[1]}, "
                f"получена {returned_pair[0]}/{returned_pair[1]}",
            )
        if not bool(response.success):
            code = str(response.code or benchmarks.BenchmarkCode.INVALID_TRAJECTORY)
            message = str(response.message or "Траектория не прошла проверку")
            if not any("\u0400" <= ch <= "\u04ff" for ch in message):
                message = "Траектория не прошла проверку: " + message
            raise PlanningValidationError(code, message)
        return response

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
        try:
            scene_state = self._build_verified_scene_snapshot(timeout=3.0)
        except PlanningValidationError as exc:
            return self._finish_action(
                goal_handle,
                result,
                False,
                f"Планирование отклонено: {exc.message}",
                exc.code,
            )
        with self._plan_lock:
            self._arm.set_start_state_to_current_state()
            self._arm.set_goal_state(pose_stamped_msg=pose, pose_link=self._pose_link)
            plan_params = self._make_plan_params(
                entry.pipeline, entry.planner_id, plan_time, velocity_scale
            )
            plan_result = self._arm.plan(
                single_plan_parameters=plan_params,
                planning_scene=scene_state.scene_copy,
            )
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
        ok, code, message = self._verify_scene_version_before_execute(scene_state)
        if not ok:
            return self._finish_action(goal_handle, result, False, message, code)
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
        try:
            scene_state = self._build_verified_scene_snapshot(timeout=3.0)
        except PlanningValidationError as exc:
            return self._finish_action(
                goal_handle,
                result,
                False,
                f"Планирование отклонено: {exc.message}",
                exc.code,
            )
        with self._plan_lock:
            self._arm.set_start_state_to_current_state()
            self._arm.set_goal_state(robot_state=goal_state)
            self._arm.set_path_constraints(Constraints())
            plan_params = self._make_plan_params(
                entry.pipeline, entry.planner_id, plan_time, velocity_scale
            )
            plan_result = self._arm.plan(
                single_plan_parameters=plan_params,
                planning_scene=scene_state.scene_copy,
            )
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
        ok, code, message = self._verify_scene_version_before_execute(scene_state)
        if not ok:
            return self._finish_action(goal_handle, result, False, message, code)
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
        try:
            scene_state = self._build_verified_scene_snapshot(timeout=3.0)
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = f"Планирование отклонено: {exc.message}"
            self.get_logger().error(response.message)
            return response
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
            plan_result = self._arm.plan(
                single_plan_parameters=plan_params,
                planning_scene=scene_state.scene_copy,
            )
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
        ok, code, message = self._verify_scene_version_before_execute(scene_state)
        if not ok:
            response.success = False
            response.code = code
            response.message = message
            self.get_logger().error(message)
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
        """Возвращает согласованный снимок Planning Scene и версию iiwa_scene."""
        try:
            scene_state = self._build_verified_scene_snapshot()
            response.success = True
            response.code = PlanningCode.OK
            response.message = "Согласованный снимок планирующей сцены получен"
            response.revision = int(scene_state.revision)
            response.epoch = int(scene_state.epoch)
            response.scene = copy.deepcopy(scene_state.scene_msg)
        except PlanningValidationError as exc:
            response.success = False
            response.code = exc.code
            response.message = exc.message
            response.revision = 0
            response.epoch = 0
        except Exception as exc:
            response.success = False
            response.code = PlanningCode.SCENE_STATE_UNAVAILABLE
            response.message = f"Не удалось получить снимок планирующей сцены: {exc}"
            response.revision = 0
            response.epoch = 0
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
