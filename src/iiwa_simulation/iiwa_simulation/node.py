"""Узел управления симуляцией Gazebo Harmonic и сценой MoveIt.

Узел iiwa_simulation — единственный владелец отображения Gazebo entity ID ↔
стабильный ID препятствия и синхронизации с MoveIt Planning Scene. Он
управляет временем симуляции, создаёт/перемещает/удаляет SDF-объекты,
выполняет attach/detach, подтверждает изменения реальными снимками Gazebo
и Planning Scene, отслеживает потерю моста и сброс мира.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Pose
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneWorld,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetPlanningScene,
)
from ros_gz_interfaces.msg import Entity, EntityFactory, WorldControl, WorldReset
from ros_gz_interfaces.srv import (
    ControlWorld,
    DeleteEntity,
    SetEntityPose,
    SpawnEntity,
)
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
import tf2_ros

from iiwa_msgs.msg import SceneObject, SceneSnapshot, SimulationStatus
from iiwa_msgs.srv import (
    AttachObject,
    CheckCollision,
    ControlSimulation,
    CreateSceneObject,
    DeleteSceneObject,
    DetachObject,
    GetScene,
    GetSimulationStatus,
    UpdateSceneObject,
    ValidatePlan,
)

from . import geometry as geo


class SimulationErrorCode:
    """Стабильные машинные коды узла симуляции."""

    OK = "OK"
    SYNCING = "SYNCING"
    SIMULATION_DISABLED = "SIMULATION_DISABLED"
    SCENE_INCONSISTENT = "SCENE_INCONSISTENT"
    BRIDGE_LOST = "BRIDGE_LOST"
    GAZEBO_UNAVAILABLE = "GAZEBO_UNAVAILABLE"
    GAZEBO_COMMAND_FAILED = "GAZEBO_COMMAND_FAILED"
    GAZEBO_CONFIRMATION_FAILED = "GAZEBO_CONFIRMATION_FAILED"
    PLANNING_SCENE_UNAVAILABLE = "PLANNING_SCENE_UNAVAILABLE"
    PLANNING_SCENE_FAILED = "PLANNING_SCENE_FAILED"
    PLANNING_SCENE_CONFIRMATION_FAILED = "PLANNING_SCENE_CONFIRMATION_FAILED"
    WORLD_RESET = "WORLD_RESET"
    INVALID_OPERATION = "INVALID_OPERATION"
    INVALID_SPEED_FACTOR = "INVALID_SPEED_FACTOR"
    INVALID_STEP_COUNT = "INVALID_STEP_COUNT"
    NOT_PAUSED = "NOT_PAUSED"
    INVALID_OBJECT = "INVALID_OBJECT"
    INVALID_OBJECT_ID = "INVALID_OBJECT_ID"
    RESERVED_OBJECT_ID = "RESERVED_OBJECT_ID"
    INVALID_SHAPE = "INVALID_SHAPE"
    INVALID_DIMENSIONS = "INVALID_DIMENSIONS"
    INVALID_POSE = "INVALID_POSE"
    OBJECT_ALREADY_EXISTS = "OBJECT_ALREADY_EXISTS"
    OBJECT_NOT_FOUND = "OBJECT_NOT_FOUND"
    OBJECT_ATTACHED = "OBJECT_ATTACHED"
    OBJECT_NOT_ATTACHED = "OBJECT_NOT_ATTACHED"
    OBJECT_ALREADY_ATTACHED = "OBJECT_ALREADY_ATTACHED"
    TF_UNAVAILABLE = "TF_UNAVAILABLE"
    INVALID_PATH = "INVALID_PATH"
    INVALID_RADIUS = "INVALID_RADIUS"
    PATH_COLLISION = "PATH_COLLISION"
    STALE_SCENE_REVISION = "STALE_SCENE_REVISION"
    STALE_SCENE_EPOCH = "STALE_SCENE_EPOCH"


def _pose_msg_to_list(pose: Pose, *, strict: bool = True) -> list[float]:
    """Преобразует geometry_msgs/Pose в список [x, y, z, qx, qy, qz, qw]."""
    values = [
        float(pose.position.x),
        float(pose.position.y),
        float(pose.position.z),
        float(pose.orientation.x),
        float(pose.orientation.y),
        float(pose.orientation.z),
        float(pose.orientation.w),
    ]
    if not all(math.isfinite(v) for v in values):
        raise ValueError("Поза содержит нечисловое значение")
    q_norm = math.sqrt(sum(v * v for v in values[3:7]))
    if q_norm < 1e-9:
        if not strict:
            values[3:7] = [0.0, 0.0, 0.0, 1.0]
        else:
            values[3:7] = [0.0, 0.0, 0.0, 1.0]
            # Нулевой кватернион трактуем как единичный: так удобнее
            # API-клиентам, которые не задают ориентацию явно.
    else:
        values[3:7] = [v / q_norm for v in values[3:7]]
    return values


def _pose_list_to_msg(values: list[float]) -> Pose:
    """Создаёт geometry_msgs/Pose из списка [x, y, z, qx, qy, qz, qw]."""
    pose = Pose()
    pose.position.x = float(values[0])
    pose.position.y = float(values[1])
    pose.position.z = float(values[2])
    pose.orientation.x = float(values[3])
    pose.orientation.y = float(values[4])
    pose.orientation.z = float(values[5])
    pose.orientation.w = float(values[6])
    return pose


def _pose_close(actual: list[float], expected: list[float], pos_tol: float = 3e-3, ang_tol: float = 2e-2) -> bool:
    """Проверяет совпадение поз по положению и ориентации."""
    dpos = math.sqrt(sum((actual[i] - expected[i]) ** 2 for i in range(3)))
    dot = abs(sum(actual[3 + i] * expected[3 + i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    return dpos <= pos_tol and angle <= ang_tol


def _transform_to_pose(transform) -> list[float]:
    """Преобразует TransformStamped в список позы."""
    t = transform.transform.translation
    r = transform.transform.rotation
    return [float(t.x), float(t.y), float(t.z), float(r.x), float(r.y), float(r.z), float(r.w)]


def _identity_pose_list() -> list[float]:
    """Возвращает единичную позу."""
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def _make_primitive(shape: str, dimensions: list[float]) -> SolidPrimitive:
    """Создаёт shape_msgs/SolidPrimitive по форме и размерам."""
    primitive = SolidPrimitive()
    if shape == "box":
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(dimensions[0]), float(dimensions[1]), float(dimensions[2])]
    elif shape == "cylinder":
        primitive.type = SolidPrimitive.CYLINDER
        primitive.dimensions = [float(dimensions[2]), float(dimensions[0] / 2.0)]
    elif shape == "sphere":
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [float(dimensions[0] / 2.0)]
    else:
        raise ValueError(f"Неизвестная форма объекта: {shape!r}")
    return primitive


class IiwaSimulationNode(Node):
    """Узел управления симуляцией Gazebo и согласования с MoveIt."""

    def __init__(self) -> None:
        super().__init__("iiwa_simulation")
        self._declare_parameters()
        self._load_parameters()

        self._lock = threading.RLock()
        self._snapshot_lock = threading.RLock()
        self._snapshot_cond = threading.Condition(self._snapshot_lock)
        self._maintenance_busy = False
        self._cb_group = ReentrantCallbackGroup()

        # Состояние сцены и симуляции.
        self._consistent = False
        self._stale = True
        self._bridge_state = "not_applicable" if not self._simulation else "recovering"
        self._revision = 0
        self._epoch = 1 if self._simulation else 0
        self._paused = False
        self._stepping = False
        self._speed_factor = 1.0 if self._simulation else 0.0
        self._sim_time = 0.0
        self._ignore_clock_reset = False
        self._external_reset_detected = False
        self._code = (
            SimulationErrorCode.SIMULATION_DISABLED
            if not self._simulation
            else SimulationErrorCode.SYNCING
        )
        self._message = (
            "Узел запущен в физическом режиме: операции симуляции отклоняются."
            if not self._simulation
            else "Ожидается первичный снимок сцены Gazebo и Planning Scene."
        )
        self._objects: dict[str, dict] = {}
        self._static_objects: dict[str, list[dict]] = {}
        self._initialized = False
        self._resync_needed = False
        self._resync_reason = ""
        self._resync_not_before = 0.0
        self._reset_target_snapshot_seq = 0

        # Состояние снимка Gazebo.
        self._gz_latest: dict[str, dict] = {}
        self._pose_seq = 0
        self._pose_mono = 0.0
        self._last_bridge_pose_time = 0.0
        self._gz_stamp: float | None = None

        # Внутренние клиенты и транспорт инициализируются только в симуляции.
        self._gz_transport_node = None
        self._tf_buffer = None
        self._tf_listener = None
        self._planning_scene_diff_pub = None
        self._planning_scene_world_pub = None
        self._monitored_scene_subscribers = 0
        self._monitored_scene_publish_pending = False
        self._service_clients: dict[str, object] = {}

        # Публикации состояния.
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            SimulationStatus, "simulation/state", qos_latched
        )
        self._snapshot_pub = self.create_publisher(
            SceneSnapshot, "scene/snapshot", qos_latched
        )
        self._objects_pub = self.create_publisher(
            SceneSnapshot, "simulation/objects", qos_latched
        )

        # Сервисы узла.
        self.create_service(
            GetSimulationStatus,
            "simulation/status",
            self._handle_get_status,
            callback_group=self._cb_group,
        )
        self.create_service(
            ControlSimulation,
            "simulation/control",
            self._handle_control,
            callback_group=self._cb_group,
        )
        self.create_service(
            CreateSceneObject,
            "scene/create_object",
            self._handle_create_object,
            callback_group=self._cb_group,
        )
        self.create_service(
            UpdateSceneObject,
            "scene/update_object",
            self._handle_update_object,
            callback_group=self._cb_group,
        )
        self.create_service(
            DeleteSceneObject,
            "scene/delete_object",
            self._handle_delete_object,
            callback_group=self._cb_group,
        )
        self.create_service(
            AttachObject,
            "scene/attach_object",
            self._handle_attach_object,
            callback_group=self._cb_group,
        )
        self.create_service(
            DetachObject,
            "scene/detach_object",
            self._handle_detach_object,
            callback_group=self._cb_group,
        )
        self.create_service(
            CheckCollision,
            "scene/check_collision",
            self._handle_check_collision,
            callback_group=self._cb_group,
        )
        self.create_service(
            CheckCollision,
            "scene/check_path",
            self._handle_check_collision,
            callback_group=self._cb_group,
        )
        self.create_service(
            ValidatePlan,
            "scene/validate_plan",
            self._handle_validate_plan,
            callback_group=self._cb_group,
        )
        self.create_service(
            GetScene,
            "scene/get_scene",
            self._handle_get_scene,
            callback_group=self._cb_group,
        )

        self._publish_outputs()

        if self._simulation:
            self._init_simulation_transport()
            self._parse_static_scene()
            self._status_timer = self.create_timer(
                1.0, self._publish_status_timer, callback_group=self._cb_group
            )
            self._maintenance_timer = self.create_timer(
                float(self._maintenance_period),
                self._maintenance,
                callback_group=self._cb_group,
            )
        else:
            self._status_timer = self.create_timer(
                1.0, self._publish_status_timer, callback_group=self._cb_group
            )

    # ------------------------------------------------------------------
    # Параметры и транспорт
    # ------------------------------------------------------------------

    def _declare_parameters(self) -> None:
        """Объявляет параметры узла."""
        self.declare_parameter("mode", "real")
        self.declare_parameter("world_name", "")
        self.declare_parameter("world_path", "")
        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("robot_name", "iiwa7")
        self.declare_parameter("tool_link", "tcp")
        self.declare_parameter("robot_base_x", 0.25)
        self.declare_parameter("robot_base_y", 0.0)
        self.declare_parameter("robot_base_z", 0.79)
        self.declare_parameter("robot_base_roll", 0.0)
        self.declare_parameter("robot_base_pitch", 0.0)
        self.declare_parameter("robot_base_yaw", 3.141592653589793)
        self.declare_parameter("control_service", "")
        self.declare_parameter("create_service", "")
        self.declare_parameter("delete_service", "")
        self.declare_parameter("set_pose_service", "")
        self.declare_parameter("apply_planning_scene_service", "/apply_planning_scene")
        self.declare_parameter("get_planning_scene_service", "/get_planning_scene")
        self.declare_parameter("pose_bridge_topic", "")
        self.declare_parameter("bridge_timeout", 2.0)
        self.declare_parameter("service_timeout", 2.0)
        self.declare_parameter("planning_timeout", 5.0)
        self.declare_parameter("maintenance_period", 0.2)
        self.declare_parameter("reset_settle_period", 0.25)

    def _load_parameters(self) -> None:
        """Читает параметры узла и вычисляет имена сервисов мира."""
        self._mode = str(self.get_parameter("mode").value).strip().lower()
        self._simulation = self._mode == "simulation"
        self._world_name = str(self.get_parameter("world_name").value).strip()
        self._world_path = str(self.get_parameter("world_path").value).strip()
        if not self._world_name and self._world_path:
            try:
                self._world_name = geo.parse_sdf_world_name(self._world_path)
            except Exception:
                self._world_name = ""
        if not self._world_name:
            self._world_name = "workspace"
        self._planning_frame = str(self.get_parameter("planning_frame").value).strip() or "world"
        self._robot_name = str(self.get_parameter("robot_name").value).strip() or "iiwa7"
        self._tool_link = str(self.get_parameter("tool_link").value).strip() or "tcp"
        self._robot_base_pose = [
            float(self.get_parameter("robot_base_x").value),
            float(self.get_parameter("robot_base_y").value),
            float(self.get_parameter("robot_base_z").value),
            *geo.rpy_to_quat(
                float(self.get_parameter("robot_base_roll").value),
                float(self.get_parameter("robot_base_pitch").value),
                float(self.get_parameter("robot_base_yaw").value),
            ),
        ]
        self._inverse_base_pose = geo.pose_inverse(self._robot_base_pose)
        prefix = f"/gazebo_bridge/{self._world_name}"
        self._control_service = (
            str(self.get_parameter("control_service").value).strip()
            or f"{prefix}/control"
        )
        self._create_service = (
            str(self.get_parameter("create_service").value).strip()
            or f"{prefix}/create"
        )
        self._delete_service = (
            str(self.get_parameter("delete_service").value).strip()
            or f"{prefix}/remove"
        )
        self._set_pose_service = (
            str(self.get_parameter("set_pose_service").value).strip()
            or f"{prefix}/set_pose"
        )
        self._apply_scene_service = (
            str(self.get_parameter("apply_planning_scene_service").value).strip()
            or "/apply_planning_scene"
        )
        self._get_scene_service = (
            str(self.get_parameter("get_planning_scene_service").value).strip()
            or "/get_planning_scene"
        )
        self._pose_bridge_topic = (
            str(self.get_parameter("pose_bridge_topic").value).strip()
            or f"{prefix}/pose_info"
        )
        self._bridge_timeout = max(0.3, float(self.get_parameter("bridge_timeout").value))
        self._service_timeout = max(0.3, float(self.get_parameter("service_timeout").value))
        self._planning_timeout = max(0.5, float(self.get_parameter("planning_timeout").value))
        self._maintenance_period = max(0.05, float(self.get_parameter("maintenance_period").value))
        self._reset_settle_period = max(
            0.0, float(self.get_parameter("reset_settle_period").value)
        )

    def _init_simulation_transport(self) -> None:
        """Создаёт клиентов сервисов Gazebo/Planning Scene и подписки снимков."""
        qos_clock = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_bridge = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            TFMessage,
            self._pose_bridge_topic,
            self._on_bridge_pose_info,
            qos_bridge,
            callback_group=self._cb_group,
        )

        qos_scene = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._planning_scene_diff_pub = self.create_publisher(
            PlanningScene, "/planning_scene", qos_scene
        )
        # Полный мир Planning Scene нужен, чтобы MoveIt-мониторы опубликовали
        # полный снимок в /monitored_planning_scene для поздно подключённого RViz:
        # штатный поток /monitored_planning_scene состоит из diff-сообщений.
        self._planning_scene_world_pub = self.create_publisher(
            PlanningSceneWorld, "/planning_scene_world", qos_scene
        )
        self._service_clients = {
            "control": self.create_client(
                ControlWorld, self._control_service, callback_group=self._cb_group
            ),
            "create": self.create_client(
                SpawnEntity, self._create_service, callback_group=self._cb_group
            ),
            "delete": self.create_client(
                DeleteEntity, self._delete_service, callback_group=self._cb_group
            ),
            "set_pose": self.create_client(
                SetEntityPose, self._set_pose_service, callback_group=self._cb_group
            ),
            "apply_scene": self.create_client(
                ApplyPlanningScene, self._apply_scene_service, callback_group=self._cb_group
            ),
            "get_scene": self.create_client(
                GetPlanningScene, self._get_scene_service, callback_group=self._cb_group
            ),
        }
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self, spin_thread=False
        )

        try:
            import gz.transport13 as gz_transport
            from gz.msgs10.pose_v_pb2 import Pose_V

            self._gz_transport_node = gz_transport.Node()
            self._gz_transport_node.subscribe(
                Pose_V,
                f"/world/{self._world_name}/pose/info",
                self._on_gz_pose_info,
            )
        except Exception as exc:  # pragma: no cover - диагностика импорта gz
            self.get_logger().error(
                f"Не удалось подключиться к потоку поз Gazebo: {exc}"
            )

    def _parse_static_scene(self) -> None:
        """Разбирает статические препятствия мира SDF в кадр планирования."""
        if not self._world_path:
            return
        try:
            self._static_objects = geo.load_static_scene_objects(
                self._world_path,
                self._robot_base_pose,
                self._robot_name,
                self._planning_frame,
            )
        except Exception as exc:
            self.get_logger().error(
                f"Не удалось разобрать статические объекты мира '{self._world_path}': {exc}"
            )
            self._static_objects = {}

    # ------------------------------------------------------------------
    # Снимки Gazebo и /clock
    # ------------------------------------------------------------------

    def _on_bridge_pose_info(self, _msg: TFMessage) -> None:
        """Отмечает живость потока поз, проходящего через ros_gz_bridge."""
        # Высокочастотный callback не должен блокировать потоки исполнителя
        # на основной блокировке узла: иначе клиентский ответ может не успеть
        # обработаться, пока обслуживание держит блокировку.
        self._last_bridge_pose_time = time.monotonic()

    def _on_gz_pose_info(self, msg) -> None:
        """Сохраняет полный снимок поз Gazebo с именами и entity ID."""
        snapshot: dict[str, dict] = {}
        for item in msg.pose:
            name = item.name
            if not name:
                continue
            snapshot[name] = {
                "id": int(item.id),
                "pose": [
                    float(item.position.x),
                    float(item.position.y),
                    float(item.position.z),
                    float(item.orientation.x),
                    float(item.orientation.y),
                    float(item.orientation.z),
                    float(item.orientation.w),
                ],
            }
        stamp = None
        try:
            stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nsec) * 1e-9
        except Exception:
            stamp = None
        with self._snapshot_cond:
            if stamp is not None:
                if (
                    not self._ignore_clock_reset
                    and self._gz_stamp is not None
                    and stamp < self._gz_stamp - 0.05
                ):
                    self._external_reset_detected = True
                self._gz_stamp = stamp
                self._sim_time = stamp
            self._gz_latest = snapshot
            self._pose_seq += 1
            self._pose_mono = time.monotonic()
            self._snapshot_cond.notify_all()

    def _snapshot_seq(self) -> int:
        """Возвращает номер последнего полученного снимка Gazebo."""
        with self._snapshot_lock:
            return self._pose_seq

    def _get_snapshot(self) -> tuple[dict[str, dict], int]:
        """Возвращает копию последнего снимка поз и его номер."""
        with self._snapshot_lock:
            return dict(self._gz_latest), self._pose_seq

    def _wait_snapshot_after(self, after_seq: int, timeout: float = 2.0) -> tuple[bool, dict[str, dict]]:
        """Ждёт снимок Gazebo новее указанного номера."""
        deadline = time.monotonic() + timeout
        with self._snapshot_cond:
            while self._pose_seq <= after_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False, dict(self._gz_latest)
                self._snapshot_cond.wait(min(0.05, remaining))
            return True, dict(self._gz_latest)

    def _wait_entity_pose(
        self,
        gazebo_name: str,
        expected_pose: list[float] | None,
        *,
        present: bool,
        after_seq: int,
        timeout: float = 2.5,
    ) -> tuple[bool, dict | None, str]:
        """Ждёт подтверждения наличия/позы сущности в свежем снимке Gazebo."""
        deadline = time.monotonic() + timeout
        with self._snapshot_cond:
            while True:
                if self._pose_seq > after_seq:
                    snapshot = dict(self._gz_latest)
                    entry = snapshot.get(gazebo_name)
                    if present:
                        if entry is not None:
                            if expected_pose is None or _pose_close(entry["pose"], expected_pose):
                                return True, entry, ""
                    else:
                        if entry is None:
                            return True, None, ""
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    break
                self._snapshot_cond.wait(min(0.05, remaining))
        return (
            False,
            None,
            "Gazebo не подтвердил "
            + ("наличие и позу" if present else "удаление")
            + f" сущности '{gazebo_name}' за {timeout:.1f} с",
        )

    # ------------------------------------------------------------------
    # Вспомогательные вызовы ROS-сервисов
    # ------------------------------------------------------------------

    def _client_ready(self, key: str, timeout: float = 0.0) -> bool:
        """Проверяет готовность внутреннего клиента без блокировки исполнителя."""
        client = self._service_clients.get(key)
        if client is None:
            return False
        deadline = time.monotonic() + max(0.0, timeout)
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.01)
        return True

    def _call_client(self, key: str, request, timeout: float) -> tuple[object | None, str | None, str]:
        """Вызывает внутренний сервис и возвращает (ответ, код_сбоя, текст)."""
        client = self._service_clients.get(key)
        if client is None:
            return None, "CLIENT_MISSING", f"Клиент '{key}' не создан"
        if not self._client_ready(key, min(1.0, timeout)):
            return None, "SERVICE_UNAVAILABLE", f"Сервис '{client.srv_name}' недоступен"
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None, "SERVICE_TIMEOUT", f"Таймаут вызова сервиса '{client.srv_name}'"
        try:
            return future.result(), None, ""
        except Exception as exc:
            return None, "SERVICE_ERROR", f"Ошибка сервиса '{client.srv_name}': {exc}"

    def _planning_scene_get(self, timeout: float | None = None):
        """Читает актуальную Planning Scene из MoveIt."""
        request = GetPlanningScene.Request()
        # Компоненты сцены: имена и геометрия мировых объектов (8 и 16),
        # а также прикреплённые объекты состояния робота (4).
        request.components.components = 4 | 8 | 16
        response, err, detail = self._call_client(
            "get_scene", request, timeout or self._planning_timeout
        )
        if err:
            return None, err, detail
        return response.scene, None, ""

    def _planning_scene_apply(self, diff: PlanningScene, timeout: float | None = None) -> tuple[bool, str, str]:
        """Применяет diff к Planning Scene и проверяет ответ сервиса."""
        if diff.robot_state.attached_collision_objects:
            diff.robot_state.is_diff = True
        request = ApplyPlanningScene.Request()
        request.scene = diff
        response, err, detail = self._call_client(
            "apply_scene", request, timeout or self._planning_timeout
        )
        if err:
            return False, SimulationErrorCode.PLANNING_SCENE_FAILED, detail
        if response is None or not bool(response.success):
            return (
                False,
                SimulationErrorCode.PLANNING_SCENE_FAILED,
                "MoveIt отклонил применение diff Planning Scene",
            )
        # В графе есть два узла MoveIt (move_group и MoveItPy сервера движения),
        # каждый со своим Planning Scene Monitor. Публикация diff в /planning_scene
        # обновляет оба монитора, а сервис /apply_planning_scene подтверждает
        # применение в move_group. Даём подписчикам темы обработать diff.
        if self._planning_scene_diff_pub is not None:
            self._planning_scene_diff_pub.publish(diff)
            time.sleep(0.12)
        return True, "OK", ""

    # ------------------------------------------------------------------
    # Построение сообщений Planning Scene
    # ------------------------------------------------------------------

    def _make_world_collision_object(
        self,
        object_id: str,
        *,
        operation: int,
        shape: str | None = None,
        dimensions: list[float] | None = None,
        pose: list[float] | None = None,
        primitives: list[dict] | None = None,
    ) -> CollisionObject:
        """Создаёт CollisionObject для диффа Planning Scene."""
        obj = CollisionObject()
        obj.header.stamp = self.get_clock().now().to_msg()
        obj.header.frame_id = self._planning_frame
        obj.id = object_id
        obj.operation = operation
        obj.pose = _pose_list_to_msg(pose or _identity_pose_list())
        if shape is not None and dimensions is not None:
            obj.primitives.append(_make_primitive(shape, dimensions))
            obj.primitive_poses.append(_pose_list_to_msg(_identity_pose_list()))
        if primitives:
            for primitive in primitives:
                obj.primitives.append(
                    _make_primitive(primitive["shape"], primitive["dimensions"])
                )
                obj.primitive_poses.append(
                    _pose_list_to_msg(primitive["pose"])
                )
        return obj

    def _make_attached_object(
        self,
        object_id: str,
        link_name: str,
        relative_pose: list[float],
        *,
        operation: int,
        shape: str | None = None,
        dimensions: list[float] | None = None,
        remove_only: bool = False,
    ) -> AttachedCollisionObject:
        """Создаёт AttachedCollisionObject для attach/detach."""
        attached = AttachedCollisionObject()
        attached.link_name = link_name
        attached.object.id = object_id
        attached.object.header.stamp = self.get_clock().now().to_msg()
        attached.object.header.frame_id = link_name
        attached.object.operation = operation
        attached.object.pose = _pose_list_to_msg(relative_pose)
        if not remove_only and shape is not None and dimensions is not None:
            attached.object.primitives.append(_make_primitive(shape, dimensions))
            attached.object.primitive_poses.append(
                _pose_list_to_msg(_identity_pose_list())
            )
            touch = [link_name]
            for candidate in ("link7", "link_ee", "patron"):
                if candidate not in touch:
                    touch.append(candidate)
            attached.touch_links = touch
        return attached

    def _apply_object_to_scene_diff(
        self,
        diff: PlanningScene,
        entry: dict,
        *,
        scene_world_ids: set[str],
        scene_attached: dict[str, str],
    ) -> None:
        """Добавляет в diff операции для согласования одного объекта."""
        object_id = entry["id"]
        if entry["attached"]:
            diff.robot_state.attached_collision_objects.append(
                self._make_attached_object(
                    object_id,
                    entry["link_name"],
                    entry["relative_pose"],
                    operation=CollisionObject.ADD,
                    shape=entry["shape"],
                    dimensions=entry["dimensions"],
                )
            )
        else:
            if object_id in scene_attached:
                diff.robot_state.attached_collision_objects.append(
                    self._make_attached_object(
                        object_id,
                        scene_attached[object_id],
                        _identity_pose_list(),
                        operation=CollisionObject.REMOVE,
                        remove_only=True,
                    )
                )
            diff.world.collision_objects.append(
                self._make_world_collision_object(
                    object_id,
                    operation=CollisionObject.ADD,
                    shape=entry["shape"],
                    dimensions=entry["dimensions"],
                    pose=entry["pose"],
                )
            )

    @staticmethod
    def _world_ids(scene: PlanningScene) -> list[str]:
        """Возвращает список id мировых CollisionObject."""
        return [obj.id for obj in scene.world.collision_objects]

    @staticmethod
    def _attached_index(scene: PlanningScene) -> dict[str, list[AttachedCollisionObject]]:
        """Группирует прикреплённые объекты по id."""
        result: dict[str, list[AttachedCollisionObject]] = {}
        for item in scene.robot_state.attached_collision_objects:
            result.setdefault(item.object.id, []).append(item)
        return result

    def _confirm_planning_object(
        self,
        scene: PlanningScene,
        entry: dict,
        *,
        attached: bool,
    ) -> tuple[bool, str]:
        """Проверяет, что объект присутствует в сцене ровно один раз."""
        object_id = entry["id"]
        world_items = [
            obj for obj in scene.world.collision_objects if obj.id == object_id
        ]
        attached_items = self._attached_index(scene).get(object_id, [])
        if attached:
            if len(attached_items) != 1:
                return False, f"Ожидался один AttachedCollisionObject '{object_id}', получено {len(attached_items)}"
            if attached_items[0].link_name != entry["link_name"]:
                return (
                    False,
                    f"Объект '{object_id}' прикреплён к '{attached_items[0].link_name}', "
                    f"ожидалась ссылка '{entry['link_name']}'",
                )
            if world_items:
                return (
                    False,
                    f"После attach найден дублирующий world CollisionObject '{object_id}'",
                )
            return True, ""
        if len(world_items) != 1:
            return False, f"Ожидался один world CollisionObject '{object_id}', получено {len(world_items)}"
        if attached_items:
            return (
                False,
                f"После detach/обновления найден дублирующий AttachedCollisionObject '{object_id}'",
            )
        actual_pose = [
            world_items[0].pose.position.x,
            world_items[0].pose.position.y,
            world_items[0].pose.position.z,
            world_items[0].pose.orientation.x,
            world_items[0].pose.orientation.y,
            world_items[0].pose.orientation.z,
            world_items[0].pose.orientation.w,
        ]
        if not _pose_close(actual_pose, entry["pose"]):
            return (
                False,
                f"Поза объекта '{object_id}' в Planning Scene не совпадает с подтверждённой",
            )
        return True, ""

    def _wait_planning_confirmation(self, check_fn, timeout: float = 3.0) -> tuple[bool, str]:
        """Повторно читает Planning Scene до подтверждения изменения."""
        deadline = time.monotonic() + timeout
        last_detail = "Planning Scene не подтвердила изменение"
        while True:
            remaining = deadline - time.monotonic()
            scene, err, detail = self._planning_scene_get(
                timeout=max(0.3, min(1.5, remaining if remaining > 0 else 0.3))
            )
            if err or scene is None:
                last_detail = detail or "Planning Scene недоступна"
            else:
                ok, detail = check_fn(scene)
                if ok:
                    return True, ""
                last_detail = detail
            if time.monotonic() >= deadline:
                return False, last_detail
            time.sleep(0.05)

    # ------------------------------------------------------------------
    # Статус и публикации
    # ------------------------------------------------------------------

    def _build_status_locked(self) -> SimulationStatus:
        """Собирает сообщение статуса под удерживаемой блокировкой."""
        status = SimulationStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.header.frame_id = self._planning_frame
        status.mode = self._mode
        status.in_simulation = bool(self._simulation)
        status.consistent = bool(self._consistent)
        status.stale = bool(self._stale)
        status.bridge_state = self._bridge_state
        status.revision = int(self._revision)
        status.epoch = int(self._epoch)
        status.paused = bool(self._paused)
        status.stepping = bool(self._stepping)
        status.speed_factor = float(self._speed_factor)
        status.sim_time = float(self._sim_time)
        status.world_name = self._world_name
        status.planning_frame = self._planning_frame
        status.code = self._code
        status.message = self._message
        status.object_count = len(self._objects)
        return status

    @staticmethod
    def _object_to_msg(entry: dict) -> SceneObject:
        """Преобразует внутреннее описание объекта в сообщение SceneObject."""
        msg = SceneObject()
        msg.id = entry["id"]
        msg.gazebo_name = entry["gazebo_name"]
        msg.gazebo_entity_id = int(entry.get("entity_id", 0))
        msg.shape = entry["shape"]
        msg.pose = _pose_list_to_msg(entry["pose"])
        msg.dimensions.x = float(entry["dimensions"][0])
        msg.dimensions.y = float(entry["dimensions"][1])
        msg.dimensions.z = float(entry["dimensions"][2])
        msg.is_static = bool(entry.get("static", True))
        msg.attached = bool(entry.get("attached", False))
        msg.link_name = entry.get("link_name", "") or ""
        msg.relative_pose = _pose_list_to_msg(
            entry.get("relative_pose", _identity_pose_list())
        )
        return msg

    def _build_snapshot_locked(self) -> SceneSnapshot:
        """Собирает полный снимок управляемых объектов сцены."""
        snapshot = SceneSnapshot()
        snapshot.header.stamp = self.get_clock().now().to_msg()
        snapshot.header.frame_id = self._planning_frame
        snapshot.revision = int(self._revision)
        snapshot.epoch = int(self._epoch)
        snapshot.consistent = bool(self._consistent)
        snapshot.stale = bool(self._stale)
        snapshot.code = self._code
        snapshot.message = self._message
        snapshot.objects = [
            self._object_to_msg(self._objects[object_id])
            for object_id in sorted(self._objects)
        ]
        return snapshot

    def _publish_outputs_locked(self) -> None:
        """Публикует статус и снимок сцены под удерживаемой блокировкой."""
        status = self._build_status_locked()
        snapshot = self._build_snapshot_locked()
        self._status_pub.publish(status)
        self._snapshot_pub.publish(snapshot)
        self._objects_pub.publish(snapshot)

    def _publish_outputs(self) -> None:
        """Публикует статус и снимок сцены с блокировкой."""
        with self._lock:
            self._publish_outputs_locked()

    def _publish_status_timer(self) -> None:
        """Периодически публикует актуальный статус."""
        self._publish_outputs()

    def _mark_inconsistent_locked(
        self,
        code: str,
        message: str,
        bridge_state: str | None = None,
    ) -> None:
        """Помечает сцену неактуальной и блокирует исполнение до сверки."""
        self._consistent = False
        self._stale = True
        if bridge_state is not None:
            self._bridge_state = bridge_state
        self._code = code
        self._message = message
        self._resync_needed = True
        if not self._resync_reason:
            self._resync_reason = "bridge"

    # ------------------------------------------------------------------
    # Согласование полного снимка и Planning Scene
    # ------------------------------------------------------------------

    def _full_reconcile(self, reason: str) -> bool:
        """Согласует управляемые объекты, Gazebo и Planning Scene полным снимком."""
        with self._lock:
            if not self._planning_clients_ready():
                if reason == "initial":
                    return False
                self._code = SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE
                self._message = "Planning Scene недоступна: ожидается восстановление сервиса MoveIt."
                self._publish_outputs_locked()
                return False
            snapshot, seq = self._get_snapshot()
            if seq == 0:
                return False
            for key, expected_comment in (("get_scene", "получение"), ("apply_scene", "применение")):
                if not self._client_ready(key, 0.0):
                    if reason == "initial":
                        return False
                    self._code = SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE
                    self._message = f"Сервис Planning Scene недоступен ({expected_comment})."
                    self._publish_outputs_locked()
                    return False
            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._code = SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE
                self._message = f"Не удалось прочитать Planning Scene: {detail}"
                self._publish_outputs_locked()
                return False

            diff = PlanningScene()
            diff.is_diff = True
            scene_world_ids = set(self._world_ids(scene))
            scene_attached = {
                object_id: items[0].link_name
                for object_id, items in self._attached_index(scene).items()
                if items
            }

            # Объекты, управляемые узлом: сохраняем только подтверждённые Gazebo.
            for object_id, entry in list(self._objects.items()):
                gazebo_entry = snapshot.get(entry["gazebo_name"])
                if gazebo_entry is None:
                    if object_id in scene_world_ids:
                        diff.world.collision_objects.append(
                            self._make_world_collision_object(
                                object_id, operation=CollisionObject.REMOVE
                            )
                        )
                    if object_id in scene_attached:
                        diff.robot_state.attached_collision_objects.append(
                            self._make_attached_object(
                                object_id,
                                scene_attached[object_id],
                                _identity_pose_list(),
                                operation=CollisionObject.REMOVE,
                                remove_only=True,
                            )
                        )
                    del self._objects[object_id]
                    continue
                entry["entity_id"] = int(gazebo_entry["id"])
                if not entry.get("attached", False):
                    entry["pose"] = geo.pose_compose(
                        self._inverse_base_pose, gazebo_entry["pose"]
                    )

            # Статические объекты мира (включая стол) всегда в Planning Scene.
            for static_id, primitives in self._static_objects.items():
                if static_id in scene_attached:
                    diff.robot_state.attached_collision_objects.append(
                        self._make_attached_object(
                            static_id,
                            scene_attached[static_id],
                            _identity_pose_list(),
                            operation=CollisionObject.REMOVE,
                            remove_only=True,
                        )
                    )
                diff.world.collision_objects.append(
                    self._make_world_collision_object(
                        static_id,
                        operation=CollisionObject.ADD,
                        primitives=primitives,
                    )
                )

            for entry in self._objects.values():
                self._apply_object_to_scene_diff(
                    diff,
                    entry,
                    scene_world_ids=scene_world_ids,
                    scene_attached=scene_attached,
                )

            ok, code, detail = self._planning_scene_apply(diff)
            if not ok:
                self._code = code
                self._message = f"Не удалось согласовать Planning Scene: {detail}"
                self._publish_outputs_locked()
                return False

            def check_scene(scene: PlanningScene) -> tuple[bool, str]:
                world_ids = self._world_ids(scene)
                attached_index = self._attached_index(scene)
                for static_id in self._static_objects:
                    if world_ids.count(static_id) != 1:
                        return False, (
                            f"Planning Scene не подтвердила статический объект '{static_id}' "
                            "ровно один раз."
                        )
                    if static_id in attached_index:
                        return False, (
                            f"Статический объект '{static_id}' ошибочно оказался прикреплён."
                        )
                for entry in self._objects.values():
                    confirmed, detail = self._confirm_planning_object(
                        scene,
                        entry,
                        attached=bool(entry.get("attached", False)),
                    )
                    if not confirmed:
                        return False, detail
                return True, ""

            confirmed, detail = self._wait_planning_confirmation(check_scene, timeout=3.0)
            if not confirmed:
                self._code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
                self._message = f"Planning Scene не подтвердила сцену: {detail}"
                self.get_logger().warning(self._message)
                self._publish_outputs_locked()
                return False

            self._revision += 1
            self._consistent = True
            self._stale = False
            self._bridge_state = "connected"
            self._code = SimulationErrorCode.OK
            if reason == "reset":
                self._message = "Сцена согласована после сброса мира."
                self._speed_factor = 1.0
                self._stepping = False
                self._ignore_clock_reset = False
                self._resync_reason = ""
            elif reason == "bridge":
                self._message = "Сцена согласована после восстановления моста."
                self._resync_reason = ""
            else:
                self._message = "Сцена согласована при запуске."
                self._resync_reason = ""
            self._publish_outputs_locked()
            return True

    def _planning_clients_ready(self) -> bool:
        """Проверяет готовность сервисов Planning Scene."""
        return (
            self._client_ready("get_scene", 0.0)
            and self._client_ready("apply_scene", 0.0)
        )

    # ------------------------------------------------------------------
    # Синхронизация прикреплённых объектов с инструментом
    # ------------------------------------------------------------------

    def _lookup_link_pose(self, link_name: str, timeout: float = 2.0) -> list[float] | None:
        """Находит позу ссылки в кадре планирования через TF."""
        if self._tf_buffer is None:
            return None
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._planning_frame,
                    link_name,
                    rclpy.time.Time(),
                )
                return _transform_to_pose(transform)
            except Exception:
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.02)

    def _sync_attached_objects_locked(self, now: float) -> None:
        """Подводит физические модели прикреплённых объектов к инструменту."""
        if not self._initialized or not self._consistent:
            return
        if now - self._last_bridge_pose_time > self._bridge_timeout:
            return
        for entry in self._objects.values():
            if not entry.get("attached", False):
                continue
            link_pose = self._lookup_link_pose(entry["link_name"], timeout=0.0)
            if link_pose is None:
                continue
            world_pose = geo.pose_compose(link_pose, entry["relative_pose"])
            gz_pose = geo.pose_compose(self._robot_base_pose, world_pose)
            last_gz = entry.get("synced_gz_pose")
            if last_gz is not None and _pose_close(last_gz, gz_pose, pos_tol=1e-3, ang_tol=1e-2):
                continue
            after_seq = self._snapshot_seq()
            request = SetEntityPose.Request()
            request.entity.name = entry["gazebo_name"]
            request.entity.type = Entity.MODEL
            request.pose = _pose_list_to_msg(gz_pose)
            response, err, detail = self._call_client(
                "set_pose", request, min(1.0, self._service_timeout)
            )
            if err or response is None or not bool(response.success):
                self._mark_inconsistent_locked(
                    SimulationErrorCode.BRIDGE_LOST if err else SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                    f"Не удалось синхронизировать прикреплённый объект '{entry['id']}' с инструментом: {detail}",
                    bridge_state="lost" if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT") else None,
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return
            confirmed, _item, detail = self._wait_entity_pose(
                entry["gazebo_name"],
                gz_pose,
                present=True,
                after_seq=after_seq,
                timeout=1.0,
            )
            if not confirmed:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                    f"Gazebo не подтвердил позу прикреплённого объекта '{entry['id']}': {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return
            entry["synced_gz_pose"] = list(gz_pose)
            entry["pose"] = list(world_pose)

    # ------------------------------------------------------------------
    # Периодическое обслуживание
    # ------------------------------------------------------------------

    def _maintenance(self) -> None:
        """Проверяет мост, выполняет отложенное согласование и синхронизацию."""
        if not self._simulation or self._maintenance_busy:
            return
        self._maintenance_busy = True
        try:
            with self._lock:
                now = time.monotonic()
                bridge_age = (
                    now - self._last_bridge_pose_time
                    if self._last_bridge_pose_time > 0.0
                    else float("inf")
                )
                if not self._initialized:
                    if (
                        self._pose_seq > 0
                        and bridge_age <= self._bridge_timeout
                        and self._planning_clients_ready()
                        and self._client_ready("control", 0.0)
                        and self.count_subscribers("/planning_scene") >= 2
                    ):
                        if self._full_reconcile("initial"):
                            self._initialized = True
                        else:
                            self._publish_outputs_locked()
                    return

                # Внешний сброс мира по возврату /clock назад.
                if self._external_reset_detected:
                    self._external_reset_detected = False
                    self._epoch += 1
                    self._ignore_clock_reset = True
                    self._reset_target_snapshot_seq = self._snapshot_seq() + 2
                    self._resync_needed = True
                    self._resync_reason = "reset"
                    self._resync_not_before = now + self._reset_settle_period
                    self._mark_inconsistent_locked(
                        SimulationErrorCode.WORLD_RESET,
                        "Мир сброшен: ожидается полный снимок сцены.",
                        bridge_state="recovering",
                    )
                    self._resync_reason = "reset"
                    self._publish_outputs_locked()

                if bridge_age > self._bridge_timeout:
                    if self._bridge_state != "lost" or self._consistent or not self._stale:
                        self._mark_inconsistent_locked(
                            SimulationErrorCode.BRIDGE_LOST,
                            "Мост Gazebo↔ROS потерян: сцена устарела до полного снимка.",
                            bridge_state="lost",
                        )
                        self._resync_reason = "bridge"
                        self._publish_outputs_locked()
                else:
                    if self._bridge_state == "lost" or (
                        self._stale and self._resync_reason not in ("reset", "initial") and not self._consistent
                    ):
                        if self._bridge_state == "lost":
                            self._bridge_state = "recovering"
                            self._code = SimulationErrorCode.SYNCING
                            self._message = (
                                "Мост Gazebo↔ROS восстановлен: ожидается полный снимок сцены."
                            )
                            self._resync_needed = True
                            self._resync_reason = "bridge"
                            self._resync_not_before = max(now + 0.1, self._resync_not_before)
                            self._publish_outputs_locked()

                if (
                    self._stale
                    and self._resync_needed
                    and now >= self._resync_not_before
                    and bridge_age <= self._bridge_timeout
                ):
                    if (
                        self._resync_reason == "reset"
                        and self._snapshot_seq() < self._reset_target_snapshot_seq
                    ):
                        pass
                    else:
                        reason = self._resync_reason or "bridge"
                        if self._full_reconcile(reason):
                            self._resync_needed = False
                            self._resync_reason = ""
                            self._initialized = True
                self._refresh_monitored_scene_locked()
                self._sync_attached_objects_locked(time.monotonic())
        finally:
            self._maintenance_busy = False

    def _refresh_monitored_scene_locked(self) -> None:
        """Публикует полный мир для поздно подключившихся подписчиков RViz.

        Штатный MoveIt-поток /monitored_planning_scene (VOLATILE) отдаёт полный
        PlanningScene только один раз при старте, а затем шлёт diff-сообщения.
        Поэтому RViz, подключившийся после применения статики, видит только
        пустые state-diff. При появлении/изменении числа подписчиков
        /monitored_planning_scene передаём полный мир в /planning_scene_world:
        оба Planning Scene Monitor публикуют полный снимок со столом, шкафом
        и d455_top в /monitored_planning_scene.
        """
        if not self._initialized or self._planning_scene_world_pub is None:
            return
        subscribers = int(self.count_subscribers("/monitored_planning_scene"))
        if subscribers != self._monitored_scene_subscribers:
            self._monitored_scene_subscribers = subscribers
            if subscribers > 0:
                self._monitored_scene_publish_pending = True
        if not self._monitored_scene_publish_pending or subscribers <= 0:
            return
        scene, err, _detail = self._planning_scene_get(
            timeout=max(0.3, min(1.5, self._service_timeout))
        )
        if err or scene is None:
            return
        self._planning_scene_world_pub.publish(scene.world)
        self._monitored_scene_publish_pending = False

    # ------------------------------------------------------------------
    # Обработчики сервисов: статус и управление
    # ------------------------------------------------------------------

    def _fail_response(self, response, code: str, message: str):
        """Заполняет общий отрицательный ответ сервиса."""
        response.success = False
        response.code = code
        response.message = message
        if hasattr(response, "revision"):
            response.revision = int(self._revision)
        if hasattr(response, "epoch"):
            response.epoch = int(self._epoch)
        if hasattr(response, "status"):
            response.status = self._build_status_locked()
        return response

    def _succeed_response(self, response, code: str, message: str):
        """Заполняет общий положительный ответ сервиса."""
        response.success = True
        response.code = code
        response.message = message
        if hasattr(response, "revision"):
            response.revision = int(self._revision)
        if hasattr(response, "epoch"):
            response.epoch = int(self._epoch)
        if hasattr(response, "status"):
            response.status = self._build_status_locked()
        return response

    def _reject_not_simulation(self, response, operation: str = ""):
        """Отклоняет операцию вне симуляции с русской причиной."""
        detail = (
            f"Операция '{operation}' отклонена: управление симуляцией доступно "
            "только в режиме simulation (текущий режим: real)."
            if operation
            else "Операция недоступна: узел запущен в физическом режиме (mode=real); "
            "управление сценой и симуляцией разрешено только в mode=simulation."
        )
        return self._fail_response(response, SimulationErrorCode.SIMULATION_DISABLED, detail)

    def _handle_get_status(self, _request, response):
        """Возвращает текущее состояние симуляции и сцены."""
        with self._lock:
            status = self._build_status_locked()
            response.success = True
            response.code = status.code
            response.message = status.message
            response.status = status
            return response

    def _handle_control(self, request, response):
        """Выполняет операцию управления временем и коэффициентом симуляции."""
        operation = (request.operation or "").strip().lower()
        with self._lock:
            if not self._simulation:
                if operation == "status":
                    status = self._build_status_locked()
                    response.success = True
                    response.code = SimulationErrorCode.OK
                    response.message = (
                        "Узел работает в физическом режиме: управление симуляцией недоступно."
                    )
                    response.status = status
                    return response
                return self._reject_not_simulation(response, operation or "control")

            if not self._initialized and operation != "status":
                return self._fail_response(
                    response,
                    SimulationErrorCode.SCENE_INCONSISTENT,
                    "Сцена ещё не согласована: операция управления временем отклонена.",
                )

            if operation == "status":
                status = self._build_status_locked()
                response.success = True
                response.code = SimulationErrorCode.OK
                response.message = "Состояние симуляции получено."
                response.status = status
                return response

            if operation in ("pause", "resume"):
                pause = operation == "pause"
                ok, code, detail = self._gazebo_control(pause=pause)
                if not ok:
                    self._publish_outputs_locked()
                    return self._fail_response(response, code, detail)
                self._paused = pause
                self._stepping = False
                self._code = SimulationErrorCode.OK
                self._message = (
                    "Симуляция поставлена на паузу."
                    if pause
                    else "Симуляция продолжена."
                )
                self._publish_outputs_locked()
                return self._succeed_response(response, SimulationErrorCode.OK, self._message)

            if operation == "step":
                if request.steps not in (0, 1):
                    return self._fail_response(
                        response,
                        SimulationErrorCode.INVALID_STEP_COUNT,
                        "За один вызов разрешён ровно один физический такт (steps=0 или 1).",
                    )
                if not self._paused:
                    return self._fail_response(
                        response,
                        SimulationErrorCode.NOT_PAUSED,
                        "Одиночный шаг доступен только на паузе симуляции.",
                    )
                ok, code, detail = self._gazebo_control(pause=True, step=True)
                if not ok:
                    self._publish_outputs_locked()
                    return self._fail_response(response, code, detail)
                self._stepping = False
                self._code = SimulationErrorCode.OK
                self._message = "Выполнен один физический такт симуляции."
                self._publish_outputs_locked()
                return self._succeed_response(response, SimulationErrorCode.OK, self._message)

            if operation == "reset":
                self._ignore_clock_reset = True
                ok, code, detail = self._gazebo_reset()
                if not ok:
                    self._ignore_clock_reset = False
                    self._publish_outputs_locked()
                    return self._fail_response(response, code, detail)
                self._epoch += 1
                self._speed_factor = 1.0
                self._stepping = False
                self._reset_target_snapshot_seq = self._snapshot_seq() + 2
                self._resync_needed = True
                self._resync_reason = "reset"
                self._resync_not_before = time.monotonic() + self._reset_settle_period
                self._mark_inconsistent_locked(
                    SimulationErrorCode.WORLD_RESET,
                    "Мир сброшен: ожидается полный снимок сцены.",
                    bridge_state="recovering",
                )
                self._resync_reason = "reset"
                self._publish_outputs_locked()
                response.success = True
                response.code = SimulationErrorCode.WORLD_RESET
                response.message = "Мир сброшен: ожидается полный снимок сцены."
                response.status = self._build_status_locked()
                return response

            if operation == "set_speed_factor":
                factor = float(request.speed_factor)
                if not math.isfinite(factor) or factor <= 0.0:
                    return self._fail_response(
                        response,
                        SimulationErrorCode.INVALID_SPEED_FACTOR,
                        f"Коэффициент скорости должен быть положительным конечным числом, получено: {factor}",
                    )
                ok, code, detail = self._set_gazebo_speed_factor(factor)
                if not ok:
                    return self._fail_response(response, code, detail)
                self._speed_factor = factor
                self._code = SimulationErrorCode.OK
                self._message = f"Коэффициент скорости симуляции установлен: {factor:g}."
                self._publish_outputs_locked()
                return self._succeed_response(response, SimulationErrorCode.OK, self._message)

            return self._fail_response(
                response,
                SimulationErrorCode.INVALID_OPERATION,
                f"Неизвестная операция управления симуляцией: '{operation}'. "
                "Доступно: status, pause, resume, step, reset, set_speed_factor.",
            )

    def _gazebo_control(
        self,
        *,
        pause: bool | None = None,
        step: bool = False,
        reset_all: bool = False,
    ) -> tuple[bool, str, str]:
        """Вызывает ControlWorld через ros_gz_bridge и обрабатывает сбой моста."""
        request = ControlWorld.Request()
        if pause is not None:
            request.world_control.pause = bool(pause)
        request.world_control.step = bool(step)
        if reset_all:
            request.world_control.reset.all = True
        response, err, detail = self._call_client(
            "control", request, self._service_timeout
        )
        if err or response is None or not bool(response.success):
            if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT"):
                self._mark_inconsistent_locked(
                    SimulationErrorCode.BRIDGE_LOST,
                    "Мост Gazebo↔ROS недоступен: сцена устарела до полного снимка.",
                    bridge_state="lost",
                )
                self._resync_reason = "bridge"
                return False, SimulationErrorCode.BRIDGE_LOST, (
                    "Мост Gazebo↔ROS недоступен: управление симуляцией невозможно."
                )
            self._mark_inconsistent_locked(
                SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                f"Gazebo отклонил команду управления: {detail}",
            )
            return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
                f"Gazebo отклонил команду управления: {detail}"
            )
        return True, SimulationErrorCode.OK, ""

    def _gazebo_reset(self) -> tuple[bool, str, str]:
        """Сбрасывает мир Gazebo через ControlWorld(reset.all=true)."""
        return self._gazebo_control(reset_all=True)

    def _set_gazebo_speed_factor(self, factor: float) -> tuple[bool, str, str]:
        """Устанавливает real_time_factor мира через сервис Gazebo set_physics."""
        gz_binary = shutil.which("gz")
        if not gz_binary:
            candidate = "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
            if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
                gz_binary = candidate
        if not gz_binary:
            return False, SimulationErrorCode.GAZEBO_UNAVAILABLE, (
                "Утилита gz недоступна для изменения коэффициента скорости."
            )
        last_detail = "нет ответа"
        for _attempt in range(2):
            try:
                result = subprocess.run(
                    [
                        gz_binary,
                        "service",
                        "-s",
                        f"/world/{self._world_name}/set_physics/blocking",
                        "--reqtype",
                        "gz.msgs.Physics",
                        "--reptype",
                        "gz.msgs.Boolean",
                        "--timeout",
                        "3000",
                        "--req",
                        f"real_time_factor: {float(factor):.12g}",
                    ],
                    capture_output=True,
                    text=True,
                    encoding="utf-8",
                    errors="replace",
                    timeout=5.0,
                    env=os.environ.copy(),
                )
            except Exception as exc:
                last_detail = str(exc)
                continue
            combined = (result.stdout + "\n" + result.stderr).lower()
            if result.returncode == 0 and "data: true" in combined:
                return True, SimulationErrorCode.OK, ""
            last_detail = (result.stdout + " " + result.stderr).strip() or f"код {result.returncode}"
        return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
            f"Gazebo не подтвердил коэффициент скорости {factor:g}: {last_detail}"
        )

    # ------------------------------------------------------------------
    # Валидация объектов
    # ------------------------------------------------------------------

    def _validate_object_request(
        self,
        object_msg: SceneObject,
    ) -> tuple[dict | None, str, str]:
        """Проверяет сообщение объекта и готовит внутреннее описание."""
        object_id = (object_msg.id or "").strip()
        if not object_id:
            return None, SimulationErrorCode.INVALID_OBJECT_ID, "Идентификатор объекта не может быть пустым."
        if object_id == "collaborative_robot_table" or object_id in self._static_objects:
            return None, SimulationErrorCode.RESERVED_OBJECT_ID, (
                f"Идентификатор '{object_id}' зарезервирован за статическим объектом мира."
            )
        shape = (object_msg.shape or "").strip().lower()
        if shape not in geo.SHAPES:
            return None, SimulationErrorCode.INVALID_SHAPE, (
                f"Неизвестная форма объекта '{object_msg.shape}'; доступно: box, cylinder, sphere."
            )
        try:
            dimensions = geo.normalize_dimensions(
                shape,
                [
                    float(object_msg.dimensions.x),
                    float(object_msg.dimensions.y),
                    float(object_msg.dimensions.z),
                ],
            )
        except ValueError as exc:
            return None, SimulationErrorCode.INVALID_DIMENSIONS, str(exc)
        try:
            pose = _pose_msg_to_list(object_msg.pose)
        except ValueError as exc:
            return None, SimulationErrorCode.INVALID_POSE, f"Некорректная поза объекта: {exc}"
        return {
            "id": object_id,
            "gazebo_name": geo.sanitize_gazebo_name(object_id),
            "entity_id": 0,
            "shape": shape,
            "dimensions": dimensions,
            "pose": pose,
            "static": bool(object_msg.is_static),
            "attached": False,
            "link_name": "",
            "relative_pose": _identity_pose_list(),
            "synced_gz_pose": None,
        }, "OK", ""

    @staticmethod
    def _object_changed_geometry(old: dict, new: dict) -> bool:
        """Проверяет смену формы, размеров или статичности объекта."""
        return (
            old["shape"] != new["shape"]
            or len(old["dimensions"]) != len(new["dimensions"])
            or any(abs(a - b) > 1e-9 for a, b in zip(old["dimensions"], new["dimensions"]))
            or bool(old.get("static", True)) != bool(new.get("static", True))
        )

    # ------------------------------------------------------------------
    # Обработчики объектов сцены
    # ------------------------------------------------------------------

    def _gazebo_spawn_entity(self, entry: dict, pose: list[float]) -> tuple[bool, str, str]:
        """Создаёт SDF-сущность в Gazebo и подтверждает её снимок."""
        after_seq = self._snapshot_seq()
        request = SpawnEntity.Request()
        request.entity_factory.name = entry["gazebo_name"]
        request.entity_factory.sdf = geo.generate_sdf_model(
            entry["gazebo_name"],
            entry["shape"],
            entry["dimensions"],
            entry["static"],
        )
        request.entity_factory.pose = _pose_list_to_msg(pose)
        request.entity_factory.relative_to = "world"
        request.entity_factory.allow_renaming = False
        response, err, detail = self._call_client(
            "create", request, max(3.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT"):
                self._mark_inconsistent_locked(
                    SimulationErrorCode.BRIDGE_LOST,
                    "Мост Gazebo↔ROS недоступен при создании объекта: сцена устарела.",
                    bridge_state="lost",
                )
                self._resync_reason = "bridge"
                return False, SimulationErrorCode.BRIDGE_LOST, (
                    "Мост Gazebo↔ROS недоступен: объект не создан."
                )
            return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
                f"Gazebo не создал объект '{entry['id']}': {detail}"
            )
        confirmed, item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            pose,
            present=True,
            after_seq=after_seq,
            timeout=3.0,
        )
        if not confirmed or item is None:
            self._mark_inconsistent_locked(
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                detail,
            )
            self._resync_reason = "bridge"
            return False, SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED, detail
        return True, SimulationErrorCode.OK, ""

    def _gazebo_delete_entity(self, entry: dict) -> tuple[bool, str, str]:
        """Удаляет сущность Gazebo и подтверждает её отсутствие снимком."""
        after_seq = self._snapshot_seq()
        request = DeleteEntity.Request()
        request.entity.name = entry["gazebo_name"]
        request.entity.type = Entity.MODEL
        if entry.get("entity_id", 0):
            request.entity.id = int(entry["entity_id"])
        response, err, detail = self._call_client(
            "delete", request, max(3.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT"):
                self._mark_inconsistent_locked(
                    SimulationErrorCode.BRIDGE_LOST,
                    "Мост Gazebo↔ROS недоступен при удалении объекта: сцена устарела.",
                    bridge_state="lost",
                )
                self._resync_reason = "bridge"
                return False, SimulationErrorCode.BRIDGE_LOST, (
                    "Мост Gazebo↔ROS недоступен: объект не удалён."
                )
            return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
                f"Gazebo не удалил объект '{entry['id']}': {detail}"
            )
        confirmed, _item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            None,
            present=False,
            after_seq=after_seq,
            timeout=3.0,
        )
        if not confirmed:
            self._mark_inconsistent_locked(
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                detail,
            )
            self._resync_reason = "bridge"
            return False, SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED, detail
        return True, SimulationErrorCode.OK, ""

    def _gazebo_set_pose(
        self,
        entry: dict,
        gz_pose: list[float],
    ) -> tuple[bool, str, str]:
        """Перемещает сущность Gazebo и подтверждает позу снимком."""
        after_seq = self._snapshot_seq()
        request = SetEntityPose.Request()
        request.entity.name = entry["gazebo_name"]
        request.entity.type = Entity.MODEL
        if entry.get("entity_id", 0):
            request.entity.id = int(entry["entity_id"])
        request.pose = _pose_list_to_msg(gz_pose)
        response, err, detail = self._call_client(
            "set_pose", request, max(3.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT"):
                self._mark_inconsistent_locked(
                    SimulationErrorCode.BRIDGE_LOST,
                    "Мост Gazebo↔ROS недоступен при перемещении объекта: сцена устарела.",
                    bridge_state="lost",
                )
                self._resync_reason = "bridge"
                return False, SimulationErrorCode.BRIDGE_LOST, (
                    "Мост Gazebo↔ROS недоступен: объект не перемещён."
                )
            return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
                f"Gazebo не переместил объект '{entry['id']}': {detail}"
            )
        confirmed, _item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            gz_pose,
            present=True,
            after_seq=after_seq,
            timeout=3.0,
        )
        if not confirmed:
            self._mark_inconsistent_locked(
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                detail,
            )
            self._resync_reason = "bridge"
            return False, SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED, detail
        return True, SimulationErrorCode.OK, ""

    def _check_scene_ready(self, response) -> bool:
        """Проверяет, что сцена согласована перед изменением."""
        if not self._initialized or not self._consistent or self._stale:
            self._fail_response(
                response,
                SimulationErrorCode.SCENE_INCONSISTENT,
                "Сцена не согласована: операция отклонена до полного снимка.",
            )
            return False
        return True

    def _handle_create_object(self, request, response):
        """Создаёт объект в Gazebo и синхронизирует его с Planning Scene."""
        with self._lock:
            if not self._simulation:
                return self._reject_not_simulation(response, "create_object")
            if not self._check_scene_ready(response):
                return response
            entry, code, message = self._validate_object_request(request.object)
            if entry is None:
                return self._fail_response(response, code, message)
            existing = self._objects.get(entry["id"])
            if existing is not None and not bool(request.replace):
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_ALREADY_EXISTS,
                    f"Объект '{entry['id']}' уже существует; передайте replace=true для замены.",
                )
            if existing is not None:
                if existing.get("attached", False):
                    return self._fail_response(
                        response,
                        SimulationErrorCode.OBJECT_ATTACHED,
                        f"Нельзя заменить прикреплённый объект '{entry['id']}' без detach.",
                    )
                ok, code, message = self._gazebo_delete_entity(existing)
                if not ok:
                    self._publish_outputs_locked()
                    return self._fail_response(response, code, message)
                self._objects.pop(entry["id"], None)

            gz_pose = geo.pose_compose(self._robot_base_pose, entry["pose"])
            ok, code, message = self._gazebo_spawn_entity(entry, gz_pose)
            if not ok:
                self._publish_outputs_locked()
                return self._fail_response(response, code, message)
            snapshot, _seq = self._get_snapshot()
            item = snapshot.get(entry["gazebo_name"])
            if item is not None:
                entry["entity_id"] = int(item["id"])
            self._objects[entry["id"]] = entry

            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна после создания объекта: {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(
                    response,
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна: {detail}",
                )
            diff = PlanningScene()
            diff.is_diff = True
            diff.world.collision_objects.append(
                self._make_world_collision_object(
                    entry["id"],
                    operation=CollisionObject.ADD,
                    shape=entry["shape"],
                    dimensions=entry["dimensions"],
                    pose=entry["pose"],
                )
            )
            ok, code, detail = self._planning_scene_apply(diff)
            if ok:
                def check_entry(scene: PlanningScene) -> tuple[bool, str]:
                    return self._confirm_planning_object(scene, entry, attached=False)
                ok, detail = self._wait_planning_confirmation(check_entry, timeout=3.0)
                if not ok:
                    code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
            if not ok:
                self.get_logger().warning(f"Отказ Planning Scene: {detail}")
                self._mark_inconsistent_locked(code, detail)
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(response, code, detail)

            self._revision += 1
            self._code = SimulationErrorCode.OK
            self._message = f"Объект '{entry['id']}' создан и согласован с Gazebo и Planning Scene."
            self._publish_outputs_locked()
            self._succeed_response(response, SimulationErrorCode.OK, self._message)
            response.object = self._object_to_msg(entry)
            return response

    def _handle_update_object(self, request, response):
        """Обновляет позу или геометрию объекта и синхронизирует сцену."""
        with self._lock:
            if not self._simulation:
                return self._reject_not_simulation(response, "update_object")
            if not self._check_scene_ready(response):
                return response
            new_entry, code, message = self._validate_object_request(request.object)
            if new_entry is None:
                return self._fail_response(response, code, message)
            old_entry = self._objects.get(new_entry["id"])
            if old_entry is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{new_entry['id']}' не найден в сцене.",
                )
            if old_entry.get("attached", False):
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_ATTACHED,
                    f"Объект '{new_entry['id']}' прикреплён к инструменту; сначала выполните detach.",
                )
            new_entry["gazebo_name"] = old_entry["gazebo_name"]
            new_entry["entity_id"] = int(old_entry.get("entity_id", 0))
            gz_pose = geo.pose_compose(self._robot_base_pose, new_entry["pose"])

            geometry_changed = self._object_changed_geometry(old_entry, new_entry)
            ok = True
            if geometry_changed:
                ok, code, message = self._gazebo_delete_entity(old_entry)
                if ok:
                    ok, code, message = self._gazebo_spawn_entity(new_entry, gz_pose)
            else:
                ok, code, message = self._gazebo_set_pose(old_entry, gz_pose)
            if not ok:
                self._publish_outputs_locked()
                return self._fail_response(response, code, message)
            snapshot, _seq = self._get_snapshot()
            item = snapshot.get(new_entry["gazebo_name"])
            if item is not None:
                new_entry["entity_id"] = int(item["id"])
            self._objects[new_entry["id"]] = new_entry

            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна после обновления объекта: {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(
                    response,
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна: {detail}",
                )
            diff = PlanningScene()
            diff.is_diff = True
            scene_ids = set(self._world_ids(scene))
            scene_attached = {
                oid: items[0].link_name
                for oid, items in self._attached_index(scene).items()
                if items
            }
            self._apply_object_to_scene_diff(
                diff,
                new_entry,
                scene_world_ids=scene_ids,
                scene_attached=scene_attached,
            )
            ok, code, detail = self._planning_scene_apply(diff)
            if ok:
                def check_entry(scene: PlanningScene) -> tuple[bool, str]:
                    return self._confirm_planning_object(scene, new_entry, attached=False)
                ok, detail = self._wait_planning_confirmation(check_entry, timeout=3.0)
                if not ok:
                    code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
            if not ok:
                self.get_logger().warning(f"Отказ Planning Scene: {detail}")
                self._mark_inconsistent_locked(code, detail)
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(response, code, detail)

            self._revision += 1
            self._code = SimulationErrorCode.OK
            self._message = f"Объект '{new_entry['id']}' обновлён и согласован с Gazebo и Planning Scene."
            self._publish_outputs_locked()
            self._succeed_response(response, SimulationErrorCode.OK, self._message)
            response.object = self._object_to_msg(new_entry)
            return response

    def _handle_delete_object(self, request, response):
        """Удаляет объект из Gazebo и Planning Scene."""
        with self._lock:
            if not self._simulation:
                return self._reject_not_simulation(response, "delete_object")
            if not self._check_scene_ready(response):
                return response
            object_id = (request.id or "").strip()
            entry = self._objects.get(object_id)
            if entry is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            ok, code, message = self._gazebo_delete_entity(entry)
            if not ok:
                self._publish_outputs_locked()
                return self._fail_response(response, code, message)
            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна после удаления объекта: {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(
                    response,
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна: {detail}",
                )
            diff = PlanningScene()
            diff.is_diff = True
            if object_id in set(self._world_ids(scene)):
                diff.world.collision_objects.append(
                    self._make_world_collision_object(
                        object_id, operation=CollisionObject.REMOVE
                    )
                )
            attached_items = self._attached_index(scene).get(object_id, [])
            for item in attached_items:
                diff.robot_state.attached_collision_objects.append(
                    self._make_attached_object(
                        object_id,
                        item.link_name,
                        _identity_pose_list(),
                        operation=CollisionObject.REMOVE,
                        remove_only=True,
                    )
                )
            ok, code, detail = self._planning_scene_apply(diff)
            if ok:
                def check_deleted(scene: PlanningScene) -> tuple[bool, str]:
                    world_count = self._world_ids(scene).count(object_id)
                    attached_count = len(self._attached_index(scene).get(object_id, []))
                    if world_count != 0 or attached_count != 0:
                        return False, (
                            f"Planning Scene не подтвердила удаление '{object_id}': "
                            f"world={world_count}, attached={attached_count}"
                        )
                    return True, ""
                ok, detail = self._wait_planning_confirmation(check_deleted, timeout=3.0)
                if not ok:
                    code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
            if not ok:
                self.get_logger().warning(f"Отказ Planning Scene: {detail}")
                self._mark_inconsistent_locked(code, detail)
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(response, code, detail)

            self._objects.pop(object_id, None)
            self._revision += 1
            self._code = SimulationErrorCode.OK
            self._message = f"Объект '{object_id}' удалён из Gazebo и Planning Scene."
            self._publish_outputs_locked()
            return self._succeed_response(response, SimulationErrorCode.OK, self._message)

    # ------------------------------------------------------------------
    # Захват и освобождение
    # ------------------------------------------------------------------

    def _handle_attach_object(self, request, response):
        """Прикрепляет объект к ссылке инструмента без дублирования в мире."""
        with self._lock:
            if not self._simulation:
                return self._reject_not_simulation(response, "attach_object")
            if not self._check_scene_ready(response):
                return response
            object_id = (request.id or "").strip()
            entry = self._objects.get(object_id)
            if entry is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if entry.get("attached", False):
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_ALREADY_ATTACHED,
                    f"Объект '{object_id}' уже прикреплён к ссылке '{entry['link_name']}'.",
                )
            link_name = (request.link_name or "").strip() or self._tool_link
            try:
                if request.use_relative_pose:
                    relative_pose = _pose_msg_to_list(request.relative_pose)
                else:
                    link_pose = self._lookup_link_pose(link_name, timeout=2.0)
                    if link_pose is None:
                        return self._fail_response(
                            response,
                            SimulationErrorCode.TF_UNAVAILABLE,
                            f"Не удалось получить позу ссылки '{link_name}' из TF для расчёта захвата.",
                        )
                    relative_pose = geo.pose_compose(
                        geo.pose_inverse(link_pose), entry["pose"]
                    )
            except ValueError as exc:
                return self._fail_response(
                    response,
                    SimulationErrorCode.INVALID_POSE,
                    f"Некорректная относительная поза захвата: {exc}",
                )
            link_pose = self._lookup_link_pose(link_name, timeout=2.0)
            if link_pose is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.TF_UNAVAILABLE,
                    f"Не удалось получить позу ссылки '{link_name}' из TF для синхронизации Gazebo.",
                )
            world_pose = geo.pose_compose(link_pose, relative_pose)
            gz_pose = geo.pose_compose(self._robot_base_pose, world_pose)
            current = dict(entry)
            current["attached"] = True
            current["link_name"] = link_name
            current["relative_pose"] = relative_pose
            current["pose"] = world_pose
            ok, code, message = self._gazebo_set_pose(current, gz_pose)
            if not ok:
                self._publish_outputs_locked()
                return self._fail_response(response, code, message)
            current["synced_gz_pose"] = list(gz_pose)
            self._objects[object_id] = current

            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна при захвате: {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(
                    response,
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна: {detail}",
                )
            diff = PlanningScene()
            diff.is_diff = True
            diff.robot_state.attached_collision_objects.append(
                self._make_attached_object(
                    object_id,
                    link_name,
                    relative_pose,
                    operation=CollisionObject.ADD,
                    shape=current["shape"],
                    dimensions=current["dimensions"],
                )
            )
            ok, code, detail = self._planning_scene_apply(diff)
            if ok:
                def check_attached(scene: PlanningScene) -> tuple[bool, str]:
                    return self._confirm_planning_object(scene, current, attached=True)
                ok, detail = self._wait_planning_confirmation(check_attached, timeout=3.0)
                if not ok:
                    code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
            if not ok:
                self.get_logger().warning(f"Отказ Planning Scene: {detail}")
                self._mark_inconsistent_locked(code, detail)
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(response, code, detail)

            self._revision += 1
            self._code = SimulationErrorCode.OK
            self._message = (
                f"Объект '{object_id}' прикреплён к ссылке '{link_name}' "
                "и согласован с Gazebo и Planning Scene."
            )
            self._publish_outputs_locked()
            self._succeed_response(response, SimulationErrorCode.OK, self._message)
            response.object = self._object_to_msg(current)
            return response

    def _handle_detach_object(self, request, response):
        """Отсоединяет объект от инструмента и возвращает его в мир без дублей."""
        with self._lock:
            if not self._simulation:
                return self._reject_not_simulation(response, "detach_object")
            if not self._check_scene_ready(response):
                return response
            object_id = (request.id or "").strip()
            entry = self._objects.get(object_id)
            if entry is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if not entry.get("attached", False):
                return self._fail_response(
                    response,
                    SimulationErrorCode.OBJECT_NOT_ATTACHED,
                    f"Объект '{object_id}' не прикреплён к инструменту.",
                )
            link_name = entry["link_name"]
            link_pose = self._lookup_link_pose(link_name, timeout=2.0)
            if link_pose is None:
                return self._fail_response(
                    response,
                    SimulationErrorCode.TF_UNAVAILABLE,
                    f"Не удалось получить позу ссылки '{link_name}' из TF для освобождения объекта.",
                )
            world_pose = geo.pose_compose(link_pose, entry["relative_pose"])
            gz_pose = geo.pose_compose(self._robot_base_pose, world_pose)
            current = dict(entry)
            current["attached"] = False
            current["link_name"] = ""
            current["relative_pose"] = _identity_pose_list()
            current["pose"] = world_pose
            ok, code, message = self._gazebo_set_pose(current, gz_pose)
            if not ok:
                self._publish_outputs_locked()
                return self._fail_response(response, code, message)
            current["synced_gz_pose"] = None
            self._objects[object_id] = current

            scene, err, detail = self._planning_scene_get()
            if err or scene is None:
                self._mark_inconsistent_locked(
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна при освобождении: {detail}",
                )
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(
                    response,
                    SimulationErrorCode.PLANNING_SCENE_UNAVAILABLE,
                    f"Planning Scene недоступна: {detail}",
                )
            diff = PlanningScene()
            diff.is_diff = True
            attached_items = self._attached_index(scene).get(object_id, [])
            if attached_items:
                for item in attached_items:
                    diff.robot_state.attached_collision_objects.append(
                        self._make_attached_object(
                            object_id,
                            item.link_name,
                            _identity_pose_list(),
                            operation=CollisionObject.REMOVE,
                            remove_only=True,
                        )
                    )
            else:
                diff.robot_state.attached_collision_objects.append(
                    self._make_attached_object(
                        object_id,
                        link_name,
                        _identity_pose_list(),
                        operation=CollisionObject.REMOVE,
                        remove_only=True,
                    )
                )
            diff.world.collision_objects.append(
                self._make_world_collision_object(
                    object_id,
                    operation=CollisionObject.ADD,
                    shape=current["shape"],
                    dimensions=current["dimensions"],
                    pose=world_pose,
                )
            )
            ok, code, detail = self._planning_scene_apply(diff)
            if ok:
                def check_detached(scene: PlanningScene) -> tuple[bool, str]:
                    return self._confirm_planning_object(scene, current, attached=False)
                ok, detail = self._wait_planning_confirmation(check_detached, timeout=3.0)
                if not ok:
                    code = SimulationErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED
            if not ok:
                self.get_logger().warning(f"Отказ Planning Scene: {detail}")
                self._mark_inconsistent_locked(code, detail)
                self._resync_reason = "bridge"
                self._publish_outputs_locked()
                return self._fail_response(response, code, detail)

            self._revision += 1
            self._code = SimulationErrorCode.OK
            self._message = (
                f"Объект '{object_id}' освобождён в мире и согласован с Gazebo и Planning Scene."
            )
            self._publish_outputs_locked()
            self._succeed_response(response, SimulationErrorCode.OK, self._message)
            response.object = self._object_to_msg(current)
            return response

    # ------------------------------------------------------------------
    # Проверка коллизий, планов и чтение сцены
    # ------------------------------------------------------------------

    def _token_error_locked(self, revision: int, epoch: int) -> tuple[str, str] | None:
        """Проверяет ревизию/эпоху сцены и возвращает код и причину ошибки."""
        if epoch and int(epoch) != self._epoch:
            return (
                SimulationErrorCode.STALE_SCENE_EPOCH,
                f"Эпоха мира устарела: ожидалась {int(epoch)}, текущая {self._epoch}. "
                "После сброса мира старые планы и токены недействительны.",
            )
        if revision and int(revision) != self._revision:
            return (
                SimulationErrorCode.STALE_SCENE_REVISION,
                f"Ревизия сцены устарела: ожидалась {int(revision)}, текущая {self._revision}. "
                "Сцена изменилась после построения плана.",
            )
        if not self._initialized or not self._consistent or self._stale:
            return (
                SimulationErrorCode.SCENE_INCONSISTENT,
                "Сцена не согласована: проверка заблокирована до полного снимка.",
            )
        return None

    def _build_colliders_locked(self) -> list[dict]:
        """Собирает все препятствия сцены для проверки коллизий пути."""
        colliders: list[dict] = []
        for static_id, primitives in self._static_objects.items():
            for primitive in primitives:
                colliders.append({
                    "id": static_id,
                    "shape": primitive["shape"],
                    "dimensions": primitive["dimensions"],
                    "pose": primitive["pose"],
                })
        for entry in self._objects.values():
            pose = entry["pose"]
            if entry.get("attached", False):
                link_pose = self._lookup_link_pose(entry["link_name"], timeout=0.0)
                if link_pose is not None:
                    pose = geo.pose_compose(link_pose, entry["relative_pose"])
            colliders.append({
                "id": entry["id"],
                "shape": entry["shape"],
                "dimensions": entry["dimensions"],
                "pose": pose,
            })
        return colliders

    def _handle_check_collision(self, request, response):
        """Проверяет путь TCP на пересечение с текущей согласованной сценой."""
        with self._lock:
            response.revision = int(self._revision)
            response.epoch = int(self._epoch)
            response.collided = False
            response.collision_object_id = ""
            if not self._simulation:
                response.valid = False
                response.code = SimulationErrorCode.SIMULATION_DISABLED
                response.message = (
                    "Проверка коллизий пути доступна только в режиме simulation "
                    "(текущий режим: real)."
                )
                return response
            token_error = self._token_error_locked(
                request.expected_revision, request.expected_epoch
            )
            if token_error is not None:
                response.valid = False
                response.code, response.message = token_error
                return response
            radius = float(request.radius)
            if not math.isfinite(radius) or radius < 0.0:
                response.valid = False
                response.code = SimulationErrorCode.INVALID_RADIUS
                response.message = (
                    f"Радиус коллизии должен быть неотрицательным конечным числом, получено: {radius}"
                )
                return response
            if not request.poses:
                response.valid = False
                response.code = SimulationErrorCode.INVALID_PATH
                response.message = "Путь TCP пуст: передайте хотя бы одну позу."
                return response
            poses: list[list[float]] = []
            for index, pose_msg in enumerate(request.poses):
                try:
                    poses.append(_pose_msg_to_list(pose_msg))
                except ValueError as exc:
                    response.valid = False
                    response.code = SimulationErrorCode.INVALID_PATH
                    response.message = f"Некорректная поза пути[{index}]: {exc}"
                    return response
            collision = geo.check_path_collision(
                poses, radius, self._build_colliders_locked()
            )
            if collision is not None:
                response.valid = False
                response.collided = True
                response.collision_object_id = collision
                response.code = SimulationErrorCode.PATH_COLLISION
                response.message = (
                    f"Путь TCP пересекает объект '{collision}' в текущей сцене "
                    f"(ревизия {self._revision})."
                )
                return response
            response.valid = True
            response.code = SimulationErrorCode.OK
            response.message = (
                f"Путь TCP свободен в текущей сцене (ревизия {self._revision})."
            )
            return response

    def _handle_validate_plan(self, request, response):
        """Проверяет актуальность плана по ревизии и эпохе сцены."""
        with self._lock:
            response.revision = int(self._revision)
            response.epoch = int(self._epoch)
            if not self._simulation:
                response.valid = False
                response.code = SimulationErrorCode.SIMULATION_DISABLED
                response.message = (
                    "Проверка плана по сцене доступна только в режиме simulation "
                    "(текущий режим: real)."
                )
                return response
            token_error = self._token_error_locked(request.revision, request.epoch)
            if token_error is not None:
                response.valid = False
                response.code, response.message = token_error
                return response
            response.valid = True
            response.code = SimulationErrorCode.OK
            response.message = (
                f"План действителен для текущей сцены (ревизия {self._revision}, "
                f"эпоха {self._epoch})."
            )
            return response

    def _handle_get_scene(self, _request, response):
        """Возвращает полный снимок управляемых объектов сцены."""
        with self._lock:
            response.success = True
            response.code = self._code
            response.message = self._message
            response.snapshot = self._build_snapshot_locked()
            return response

    # ------------------------------------------------------------------
    # Завершение
    # ------------------------------------------------------------------

    def destroy_node(self) -> bool:
        """Корректно освобождает подписку gz-transport и ресурсы узла."""
        if self._gz_transport_node is not None:
            try:
                self._gz_transport_node.unsubscribe(
                    f"/world/{self._world_name}/pose/info"
                )
            except Exception:
                pass
            try:
                del self._gz_transport_node
            except Exception:
                pass
            self._gz_transport_node = None
        return super().destroy_node()


def main(argv: list[str] | None = None) -> None:
    """Точка входа исполняемого файла узла iiwa_simulation."""
    rclpy.init(args=argv)
    node = IiwaSimulationNode()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        try:
            executor.shutdown(timeout_sec=0.5)
        except BaseException:
            pass
        try:
            node.destroy_node()
        except BaseException:
            pass
        try:
            rclpy.shutdown()
        except BaseException:
            pass


if __name__ == "__main__":
    main()
