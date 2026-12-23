"""Узел управления симуляцией Gazebo Harmonic и внутренний адаптер мира.

Узел iiwa_simulation является единственным владельцем управления временем
симуляции, соответствия логического id объекта сущности Gazebo и подтверждения
операций по потоку поз. Реестр объектов сцены, сервисы ``/scene/*`` и
Planning Scene принадлежат отдельному узлу ``iiwa_scene``; адаптер общается с
ним через внутренние сервисы ``/scene_adapter/*`` и событие
``/scene/adapter_event``. В режиме ``real`` зависимости Gazebo не
импортируются: узел обслуживает статус и отклоняет управление симуляцией.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import threading
import time
import uuid

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Pose
from iiwa_msgs.msg import SceneObject, SceneSnapshot, SimulationStatus
from iiwa_msgs.srv import (
    ControlSimulation,
    GetSceneWorld,
    GetSimulationStatus,
    SceneAdapterCommand,
    SceneAdapterEvent,
    SceneAdmission,
)
from iiwa_utils import scene_geometry as sg

from . import geometry as geo


class SimulationErrorCode:
    """Стабильные машинные коды узла симуляции и адаптера."""

    OK = "OK"
    SYNCING = "SYNCING"
    SIMULATION_DISABLED = "SIMULATION_DISABLED"
    SCENE_INCONSISTENT = "SCENE_INCONSISTENT"
    BRIDGE_LOST = "BRIDGE_LOST"
    GAZEBO_UNAVAILABLE = "GAZEBO_UNAVAILABLE"
    GAZEBO_COMMAND_FAILED = "GAZEBO_COMMAND_FAILED"
    GAZEBO_CONFIRMATION_FAILED = "GAZEBO_CONFIRMATION_FAILED"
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
    RESET_MOTION_ACTIVE = "RESET_MOTION_ACTIVE"
    RESET_NOT_READY = "RESET_NOT_READY"
    RESET_IN_PROGRESS = "RESET_IN_PROGRESS"


# Типы Gazebo и ros_gz_interfaces загружаются лениво: путь mode=real не должен
# зависеть от установленных пакетов Gazebo.
_GAZEBO_TYPES: dict[str, object] | None = None


def _load_gazebo_types() -> dict[str, object]:
    """Лениво импортирует типы сервисов и сообщений Gazebo для симуляции."""
    global _GAZEBO_TYPES
    if _GAZEBO_TYPES is None:
        from ros_gz_interfaces.msg import Entity, EntityFactory, WorldControl, WorldReset
        from ros_gz_interfaces.srv import (
            ControlWorld,
            DeleteEntity,
            SetEntityPose,
            SpawnEntity,
        )
        from rosgraph_msgs.msg import Clock
        from tf2_msgs.msg import TFMessage

        _GAZEBO_TYPES = {
            "Entity": Entity,
            "EntityFactory": EntityFactory,
            "WorldControl": WorldControl,
            "WorldReset": WorldReset,
            "ControlWorld": ControlWorld,
            "DeleteEntity": DeleteEntity,
            "SetEntityPose": SetEntityPose,
            "SpawnEntity": SpawnEntity,
            "Clock": Clock,
            "TFMessage": TFMessage,
        }
    return _GAZEBO_TYPES


def _pose_msg_to_list(pose: Pose) -> list[float]:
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
    return sg.normalize_pose_values(values)


def _pose_list_to_msg(values: list[float] | tuple[float, ...]) -> Pose:
    """Создаёт geometry_msgs/Pose из списка [x, y, z, qx, qy, qz, qw]."""
    normalized = sg.normalize_pose_values(values)
    pose = Pose()
    pose.position.x = float(normalized[0])
    pose.position.y = float(normalized[1])
    pose.position.z = float(normalized[2])
    pose.orientation.x = float(normalized[3])
    pose.orientation.y = float(normalized[4])
    pose.orientation.z = float(normalized[5])
    pose.orientation.w = float(normalized[6])
    return pose


def _pose_close(
    actual: list[float],
    expected: list[float],
    pos_tol: float = 1e-3,
    ang_tol: float = 1e-2,
) -> bool:
    """Проверяет совпадение поз по положению и ориентации."""
    try:
        return sg.pose_close(actual, expected, pos_tol=pos_tol, ang_tol=ang_tol)
    except ValueError:
        return False


class IiwaSimulationNode(Node):
    """Узел управления симуляцией Gazebo и адаптер мира для узла сцены."""

    def __init__(self) -> None:
        super().__init__("iiwa_simulation")
        self._declare_parameters()
        self._load_parameters()

        self._lock = threading.RLock()
        self._snapshot_lock = threading.RLock()
        self._snapshot_cond = threading.Condition(self._snapshot_lock)
        self._maintenance_busy = False
        self._cb_group = ReentrantCallbackGroup()

        # Состояние сцены зеркалируется из подписки scene/snapshot.
        self._scene_snapshot_received = False
        self._scene_available = False
        self._scene_revision = 0
        self._scene_epoch = 0
        self._scene_consistent = False
        self._scene_stale = True
        self._scene_code = ""
        self._scene_message = ""
        self._scene_object_count = 0

        # Собственное состояние узла симуляции и моста.
        self._bridge_state = "not_applicable" if not self._simulation else "recovering"
        self._own_code = (
            SimulationErrorCode.SIMULATION_DISABLED
            if not self._simulation
            else SimulationErrorCode.SYNCING
        )
        self._own_message = (
            "Узел запущен в физическом режиме: управление симуляцией недоступно."
            if not self._simulation
            else "Ожидается первичный снимок сцены и поток поз Gazebo."
        )
        self._paused = False
        self._stepping = False
        self._gz_stamp_msg = (0, 0)
        self._speed_factor = 1.0 if self._simulation else 0.0
        self._sim_time = 0.0
        self._ignore_clock_reset = False
        self._reset_ignore_clear_seq = 0
        self._external_reset_detected = False
        self._resetting = False
        # Незавершённая доставка события сброса мира в iiwa_scene и её целевая эпоха.
        self._pending_reset_epoch = 0
        self._pending_reset_message = ""
        self._pending_reset_request_id = ""
        self._reset_uncertain_request_id = ""
        self._scene_admission_client = None
        self._last_control_failure_unknown = False
        # Последнее недоставленное событие моста (bridge_lost/bridge_restored).
        self._pending_bridge_event: tuple[str, str] | None = None

        # Карта управляемых объектов адаптера: id -> подтверждённая запись.
        self._objects: dict[str, dict] = {}
        self._static_objects: dict[str, list[dict]] = {}

        # Состояние снимка Gazebo.
        self._gz_latest: dict[str, dict] = {}
        self._pose_seq = 0
        self._pose_mono = 0.0
        self._gz_stamp: float | None = None
        self._clock_stamp: float | None = None
        self._last_bridge_pose_time = 0.0
        self._bridge_seen = False
        self._transport_ready = False
        self._gz_transport_node = None
        self._service_clients: dict[str, object] = {}
        self._scene_event_client = None

        # Публикация статуса: снимок сцены публикует iiwa_scene.
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_pub = self.create_publisher(
            SimulationStatus, "simulation/state", qos_latched
        )

        # Зеркало общего снимка сцены в обоих режимах.
        self.create_subscription(
            SceneSnapshot,
            self._scene_topic,
            self._on_scene_snapshot,
            qos_latched,
            callback_group=self._cb_group,
        )

        # Сервисы узла и внутреннего адаптера.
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
            GetSceneWorld,
            self._adapter_world_service,
            self._handle_get_world,
            callback_group=self._cb_group,
        )
        self.create_service(
            SceneAdapterCommand,
            self._adapter_command_service,
            self._handle_adapter_command,
            callback_group=self._cb_group,
        )

        self._parse_static_scene()
        self._publish_status()

        if self._simulation:
            self._scene_event_client = self.create_client(
                SceneAdapterEvent,
                self._scene_event_service,
                callback_group=self._cb_group,
            )
            self._scene_admission_client = self.create_client(
                SceneAdmission,
                "/scene/admission",
                callback_group=self._cb_group,
            )
            self._init_simulation_transport()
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
        self.declare_parameter("pose_bridge_topic", "")
        self.declare_parameter("scene_topic", "scene/snapshot")
        self.declare_parameter("adapter_world_service", "/scene_adapter/get_world")
        self.declare_parameter("adapter_command_service", "/scene_adapter/command")
        self.declare_parameter("scene_event_service", "/scene/adapter_event")
        self.declare_parameter("bridge_timeout", 2.0)
        self.declare_parameter("service_timeout", 2.0)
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
        self._pose_bridge_topic = (
            str(self.get_parameter("pose_bridge_topic").value).strip()
            or f"{prefix}/pose_info"
        )
        self._scene_topic = (
            str(self.get_parameter("scene_topic").value).strip() or "scene/snapshot"
        )
        self._adapter_world_service = (
            str(self.get_parameter("adapter_world_service").value).strip()
            or "/scene_adapter/get_world"
        )
        self._adapter_command_service = (
            str(self.get_parameter("adapter_command_service").value).strip()
            or "/scene_adapter/command"
        )
        self._scene_event_service = (
            str(self.get_parameter("scene_event_service").value).strip()
            or "/scene/adapter_event"
        )
        self._bridge_timeout = max(0.3, float(self.get_parameter("bridge_timeout").value))
        self._service_timeout = max(0.3, float(self.get_parameter("service_timeout").value))
        self._maintenance_period = max(0.05, float(self.get_parameter("maintenance_period").value))
        self._reset_settle_period = max(
            0.0, float(self.get_parameter("reset_settle_period").value)
        )

    def _init_simulation_transport(self) -> None:
        """Создаёт клиентов Gazebo и подписки снимков только в симуляции."""
        types = _load_gazebo_types()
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
            types["TFMessage"],
            self._pose_bridge_topic,
            self._on_bridge_pose_info,
            qos_bridge,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            types["Clock"],
            "/clock",
            self._on_clock,
            qos_clock,
            callback_group=self._cb_group,
        )
        self._service_clients = {
            "control": self.create_client(
                types["ControlWorld"],
                self._control_service,
                callback_group=self._cb_group,
            ),
            "create": self.create_client(
                types["SpawnEntity"],
                self._create_service,
                callback_group=self._cb_group,
            ),
            "delete": self.create_client(
                types["DeleteEntity"],
                self._delete_service,
                callback_group=self._cb_group,
            ),
            "set_pose": self.create_client(
                types["SetEntityPose"],
                self._set_pose_service,
                callback_group=self._cb_group,
            ),
        }

        gz_ok = False
        try:
            import gz.transport13 as gz_transport
            from gz.msgs10.pose_v_pb2 import Pose_V

            self._gz_transport_node = gz_transport.Node()
            self._gz_transport_node.subscribe(
                Pose_V,
                f"/world/{self._world_name}/pose/info",
                self._on_gz_pose_info,
            )
            gz_ok = True
        except Exception as exc:  # pragma: no cover - диагностика импорта gz
            self.get_logger().error(
                f"Не удалось подключиться к потоку поз Gazebo: {exc}"
            )
            self._gz_transport_node = None
        self._transport_ready = gz_ok

    def _parse_static_scene(self) -> None:
        """Разбирает статические препятствия мира SDF в кадр планирования."""
        if not self._world_path:
            self._static_objects = {}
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
    # Снимки Gazebo, /clock и сцена
    # ------------------------------------------------------------------

    def _on_scene_snapshot(self, msg: SceneSnapshot) -> None:
        """Обновляет зеркало состояния сцены из общего снимка iiwa_scene."""
        with self._lock:
            if self._simulation:
                snapshot_epoch = int(msg.epoch)
                # Старый снимок сцены не должен откатывать эпоху и снимать
                # состояние WORLD_RESET до подтверждения доставки сброса.
                if snapshot_epoch < int(self._scene_epoch):
                    self._status_pub.publish(self._build_status_locked())
                    return
                if self._pending_reset_epoch and snapshot_epoch < int(self._pending_reset_epoch):
                    self._status_pub.publish(self._build_status_locked())
                    return
                if self._pending_reset_epoch and snapshot_epoch >= int(self._pending_reset_epoch):
                    self._pending_reset_epoch = 0
                    self._pending_reset_message = ""
            self._scene_snapshot_received = True
            self._scene_available = True
            self._scene_revision = int(msg.revision)
            self._scene_epoch = int(msg.epoch)
            self._scene_consistent = bool(msg.consistent)
            self._scene_stale = bool(msg.stale)
            self._scene_code = str(msg.code or "")
            self._scene_message = str(msg.message or "")
            self._scene_object_count = len(msg.objects)
            if self._simulation:
                if self._scene_consistent and self._bridge_state != "lost":
                    self._bridge_state = "connected"
                if (
                    self._scene_consistent
                    and not self._scene_stale
                    and self._bridge_state != "lost"
                    and self._own_code
                    in (
                        SimulationErrorCode.SYNCING,
                        SimulationErrorCode.BRIDGE_LOST,
                        SimulationErrorCode.WORLD_RESET,
                    )
                ):
                    self._own_code = SimulationErrorCode.OK
                    self._own_message = "Сцена согласована."
            self._status_pub.publish(self._build_status_locked())

    def _on_bridge_pose_info(self, _msg) -> None:
        """Отмечает живость потока поз, проходящего через ros_gz_bridge."""
        # Высокочастотный callback не должен блокировать потоки исполнителя
        # на основной блокировке узла.
        self._last_bridge_pose_time = time.monotonic()
        self._bridge_seen = True

    def _on_clock(self, msg) -> None:
        """Обновляет симуляционное время и замечает внешний возврат часов."""
        try:
            value = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        except Exception:
            return
        with self._snapshot_cond:
            if (
                not self._ignore_clock_reset
                and self._clock_stamp is not None
                and value < self._clock_stamp - 0.05
            ):
                self._external_reset_detected = True
            self._clock_stamp = value
            self._sim_time = value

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
        stamp_sec = 0
        stamp_nanosec = 0
        try:
            stamp_sec = int(msg.header.stamp.sec)
            stamp_nanosec = int(
                getattr(msg.header.stamp, "nanosec", getattr(msg.header.stamp, "nsec", 0))
            )
            stamp = float(stamp_sec) + float(stamp_nanosec) * 1e-9
        except Exception:
            stamp = None
        with self._snapshot_cond:
            if stamp is not None:
                self._gz_stamp_msg = (stamp_sec, stamp_nanosec)
                if (
                    not self._ignore_clock_reset
                    and self._gz_stamp is not None
                    and stamp < self._gz_stamp - 0.05
                ):
                    self._external_reset_detected = True
                self._gz_stamp = stamp
                if self._clock_stamp is None:
                    self._sim_time = stamp
            self._gz_latest = snapshot
            self._pose_seq += 1
            self._pose_mono = time.monotonic()
            if self._ignore_clock_reset and self._pose_seq >= self._reset_ignore_clear_seq:
                self._ignore_clock_reset = False
            self._snapshot_cond.notify_all()

    def _hold_clock_reset_ignore(self) -> None:
        """Удерживает подавление обнаружения сброса до подтверждения команды."""
        with self._snapshot_cond:
            self._ignore_clock_reset = True
            self._reset_ignore_clear_seq = 1 << 60

    def _arm_clock_reset_ignore(self, snapshots: int = 2) -> None:
        """Временно игнорирует возврат часов от собственного сброса мира."""
        with self._snapshot_cond:
            self._ignore_clock_reset = True
            self._reset_ignore_clear_seq = self._pose_seq + max(1, int(snapshots))

    def _disarm_clock_reset_ignore(self) -> None:
        """Снимает подавление обнаружения сброса часов."""
        with self._snapshot_cond:
            self._ignore_clock_reset = False
            self._reset_ignore_clear_seq = 0

    def _snapshot_seq(self) -> int:
        """Возвращает номер последнего полученного снимка Gazebo."""
        with self._snapshot_lock:
            return self._pose_seq

    def _get_snapshot(self) -> tuple[dict[str, dict], int]:
        """Возвращает копию последнего снимка поз и его номер."""
        with self._snapshot_lock:
            return dict(self._gz_latest), self._pose_seq

    def _entity_snapshot_entry(self, gazebo_name: str) -> dict | None:
        """Возвращает копию записи сущности из последнего снимка Gazebo."""
        with self._snapshot_lock:
            item = self._gz_latest.get(gazebo_name)
            if item is None:
                return None
            return {"id": int(item["id"]), "pose": list(item["pose"])}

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

    def _call_scene_event(
        self,
        kind: str,
        message: str,
        timeout: float = 0.6,
        target_epoch: int = 0,
        request_id: str = "",
    ):
        """Коротко вызывает событие сцены без удержания основной блокировки.

        Для идемпотентного reset передаётся целевая эпоха мира; повторные
        доставки с той же эпохой сцена игнорирует без нового сброса.
        """
        client = self._scene_event_client
        if client is None:
            return None
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(timeout_sec=min(0.1, timeout)):
                    return None
        except Exception:
            return None
        request = SceneAdapterEvent.Request()
        request.kind = str(kind)
        request.message = str(message)
        if hasattr(request, "target_epoch"):
            request.target_epoch = int(target_epoch or 0)
        if hasattr(request, "request_id") and request_id:
            request.request_id = str(request_id)
        try:
            future = client.call_async(request)
        except Exception as exc:
            self.get_logger().warning(f"Не удалось отправить событие '{kind}' сцене: {exc}")
            return None
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().warning(f"Ошибка ответа на событие '{kind}' сцены: {exc}")
            return None

    def _call_scene_admission(
        self,
        operation: str,
        *,
        request_id: str = "",
        expected_revision: int = 0,
        expected_epoch: int = 0,
        message: str = "",
        timeout: float = 2.0,
    ):
        """Вызывает внутренний шлюз согласованности сцены без удержания блокировки."""
        client = self._scene_admission_client
        if client is None:
            return None
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(timeout_sec=min(0.2, timeout)):
                    return None
        except Exception:
            return None
        request = SceneAdmission.Request()
        request.operation = str(operation)
        request.request_id = str(request_id or "")
        request.expected_revision = int(expected_revision or 0)
        request.expected_epoch = int(expected_epoch or 0)
        request.message = str(message or "")
        request.controllers_ready = False
        request.lease_timeout = 1.0
        try:
            future = client.call_async(request)
        except Exception:
            return None
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return None
        try:
            return future.result()
        except Exception:
            return None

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
        status.bridge_state = self._bridge_state
        status.revision = int(self._scene_revision)
        status.epoch = int(self._scene_epoch)
        status.paused = bool(self._paused)
        status.stepping = bool(self._stepping)
        status.speed_factor = float(self._speed_factor)
        status.sim_time = float(self._sim_time)
        status.world_name = self._world_name
        status.planning_frame = self._planning_frame
        status.object_count = int(
            self._scene_object_count
            if self._scene_snapshot_received
            else len(self._objects)
        )

        if self._bridge_state == "lost":
            status.consistent = False
            status.stale = True
            status.code = SimulationErrorCode.BRIDGE_LOST
            status.message = (
                self._own_message
                if self._own_code == SimulationErrorCode.BRIDGE_LOST
                else "Мост Gazebo↔ROS потерян: сцена устарела до полного снимка."
            )
            return status

        if self._scene_available:
            status.consistent = bool(self._scene_consistent)
            status.stale = bool(self._scene_stale)
        else:
            status.consistent = False
            status.stale = True

        scene_ok = (
            self._scene_available
            and self._scene_consistent
            and not self._scene_stale
            and self._scene_code == SimulationErrorCode.OK
            and self._own_code in ("", SimulationErrorCode.OK)
        )
        if scene_ok:
            status.code = self._own_code or SimulationErrorCode.OK
            status.message = self._own_message or "Сцена согласована."
        elif self._scene_available and (self._scene_code or self._scene_message):
            status.code = self._scene_code or self._own_code
            status.message = self._scene_message or self._own_message
        else:
            status.code = self._own_code
            status.message = self._own_message
        return status

    def _publish_status_locked(self) -> None:
        """Публикует статус под удерживаемой блокировкой."""
        self._status_pub.publish(self._build_status_locked())

    def _publish_status(self) -> None:
        """Публикует статус с блокировкой."""
        with self._lock:
            self._publish_status_locked()

    def _publish_status_timer(self) -> None:
        """Периодически публикует актуальный статус."""
        self._publish_status()

    def _apply_scene_event_response_locked(self, response) -> None:
        """Обновляет зеркало сцены из ответа операций сцены."""
        if response is None or not bool(getattr(response, "success", False)):
            return
        self._scene_available = True
        self._scene_revision = int(response.revision)
        self._scene_epoch = int(response.epoch)
        self._scene_consistent = bool(response.consistent)
        self._scene_stale = bool(response.stale)
        state_code = str(getattr(response, "state_code", "") or "")
        state_message = str(getattr(response, "state_message", "") or "")
        if state_code:
            self._scene_code = state_code
        if state_message:
            self._scene_message = state_message
        if (
            self._simulation
            and self._scene_consistent
            and not self._scene_stale
            and (not self._scene_code or self._scene_code == SimulationErrorCode.OK)
            and self._bridge_state != "lost"
            and self._own_code
            in (
                SimulationErrorCode.SYNCING,
                SimulationErrorCode.BRIDGE_LOST,
                SimulationErrorCode.WORLD_RESET,
            )
        ):
            self._own_code = SimulationErrorCode.OK
            self._own_message = "Сцена согласована."

    # ------------------------------------------------------------------
    # Готовность адаптера и объекта
    # ------------------------------------------------------------------

    def _pose_stream_fresh_locked(self) -> bool:
        """Проверяет свежесть потока поз моста Gazebo↔ROS."""
        if self._last_bridge_pose_time <= 0.0:
            return False
        return (time.monotonic() - self._last_bridge_pose_time) <= self._bridge_timeout

    def _gazebo_clients_ready_locked(self) -> bool:
        """Проверяет готовность сервисов создания, удаления, позы и мира."""
        for key in ("create", "delete", "set_pose", "control"):
            client = self._service_clients.get(key)
            if client is None or not client.service_is_ready():
                return False
        return True

    def _adapter_available_locked(self) -> bool:
        """Проверяет полную готовность адаптера к операциям с миром."""
        if not self._simulation or not self._transport_ready:
            return False
        if self._bridge_state == "lost":
            return False
        if self._pose_seq <= 0:
            return False
        if not self._pose_stream_fresh_locked():
            return False
        if not self._gazebo_clients_ready_locked():
            return False
        return True

    def _adapter_unavailable_reason_locked(self) -> tuple[str, str]:
        """Возвращает код и русскую причину недоступности адаптера."""
        if not self._simulation:
            return (
                SimulationErrorCode.SIMULATION_DISABLED,
                "Адаптер Gazebo недоступен в физическом режиме (mode=real).",
            )
        if not self._transport_ready:
            return (
                SimulationErrorCode.GAZEBO_UNAVAILABLE,
                "Транспорт Gazebo не инициализирован: ожидается подключение к потоку поз.",
            )
        if self._bridge_state == "lost":
            return (
                SimulationErrorCode.BRIDGE_LOST,
                "Мост Gazebo↔ROS потерян: операции адаптера недоступны до восстановления.",
            )
        if self._pose_seq <= 0:
            return (
                SimulationErrorCode.SYNCING,
                "Поток поз Gazebo ещё не получен: адаптер ожидает первый снимок.",
            )
        if self._last_bridge_pose_time <= 0.0:
            return (
                SimulationErrorCode.SYNCING,
                "Мост Gazebo↔ROS ещё не прислал поток поз: адаптер ожидает подтверждение связи.",
            )
        if not self._pose_stream_fresh_locked():
            return (
                SimulationErrorCode.BRIDGE_LOST,
                "Поток поз Gazebo устарел: адаптер не подтверждает сущности до восстановления моста.",
            )
        if not self._gazebo_clients_ready_locked():
            return (
                SimulationErrorCode.GAZEBO_UNAVAILABLE,
                "Сервисы Gazebo ещё не готовы: адаптер временно недоступен.",
            )
        return SimulationErrorCode.OK, ""

    def _scene_control_ready_locked(self) -> tuple[bool, str, str]:
        """Проверяет готовность сцены к управлению временем симуляции."""
        if not self._scene_snapshot_received:
            return (
                False,
                SimulationErrorCode.SYNCING,
                "Снимок сцены ещё не получен: операция управления отклонена.",
            )
        if self._bridge_state == "lost":
            return (
                False,
                SimulationErrorCode.SCENE_INCONSISTENT,
                "Мост Gazebo↔ROS потерян: сцена не согласована, операция управления отклонена.",
            )
        if self._bridge_state == "recovering":
            return (
                False,
                SimulationErrorCode.SYNCING,
                "Мост Gazebo↔ROS восстанавливается: ожидается сверка сцены.",
            )
        if not self._scene_consistent or self._scene_stale:
            return (
                False,
                SimulationErrorCode.SCENE_INCONSISTENT,
                "Сцена не согласована: операция управления временем отклонена до полного снимка.",
            )
        if self._bridge_state != "connected":
            return (
                False,
                SimulationErrorCode.SCENE_INCONSISTENT,
                "Связь адаптера с Gazebo не подтверждена: операция управления отклонена.",
            )
        return True, SimulationErrorCode.OK, ""

    def _reserved_ids_locked(self) -> list[str]:
        """Возвращает зарезервированные идентификаторы встроенной геометрии."""
        ids = set(self._static_objects.keys())
        ids.add("collaborative_robot_table")
        ids.add("ground_plane")
        return sorted(ids)

    # ------------------------------------------------------------------
    # Преобразование объектов и проверка запросов
    # ------------------------------------------------------------------

    def _object_to_msg(self, entry: dict) -> SceneObject:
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
        msg.is_static = bool(entry.get("is_static", True))
        msg.attached = False
        msg.link_name = ""
        msg.relative_pose = _pose_list_to_msg(sg.identity_pose())
        msg.frame_id = self._planning_frame
        stamp_sec, stamp_nanosec = self._gz_stamp_msg
        if stamp_sec or stamp_nanosec:
            msg.stamp.sec = int(stamp_sec)
            msg.stamp.nanosec = int(stamp_nanosec)
        else:
            msg.stamp = self.get_clock().now().to_msg()
        msg.collision_enabled = bool(entry.get("collision_enabled", True))
        return msg

    def _static_scene_objects_locked(self) -> list[SceneObject]:
        """Собирает встроенные статические примитивы мира для узла сцены."""
        snapshot, _seq = self._get_snapshot()
        result: list[SceneObject] = []
        for static_id in sorted(self._static_objects):
            primitives = self._static_objects[static_id]
            item = snapshot.get(static_id)
            for primitive in primitives:
                msg = SceneObject()
                msg.id = static_id
                msg.gazebo_name = static_id
                msg.gazebo_entity_id = int(item["id"]) if item is not None else 0
                msg.shape = primitive["shape"]
                msg.pose = _pose_list_to_msg(primitive["pose"])
                dimensions = primitive["dimensions"]
                msg.dimensions.x = float(dimensions[0])
                msg.dimensions.y = float(dimensions[1])
                msg.dimensions.z = float(dimensions[2])
                msg.is_static = True
                msg.attached = False
                msg.link_name = ""
                msg.relative_pose = _pose_list_to_msg(sg.identity_pose())
                msg.frame_id = primitive.get("frame_id", self._planning_frame)
                msg.stamp = self.get_clock().now().to_msg()
                msg.collision_enabled = True
                result.append(msg)
        return result

    def _validate_object_msg(self, object_msg: SceneObject) -> tuple[dict | None, str, str]:
        """Проверяет полное описание объекта и готовит запись адаптера."""
        object_id = str(object_msg.id or "").strip()
        if not object_id:
            return (
                None,
                SimulationErrorCode.INVALID_OBJECT_ID,
                "Идентификатор объекта не может быть пустым.",
            )
        if object_id in self._reserved_ids_locked():
            return (
                None,
                SimulationErrorCode.RESERVED_OBJECT_ID,
                f"Идентификатор '{object_id}' зарезервирован за статическим объектом мира.",
            )
        frame_id = str(object_msg.frame_id or "").strip()
        if frame_id and frame_id not in ("world", self._planning_frame):
            return (
                None,
                SimulationErrorCode.INVALID_OBJECT,
                f"Поза объекта '{object_id}' должна быть в кадре '{self._planning_frame}', "
                f"получено: '{frame_id}'.",
            )
        shape = str(object_msg.shape or "").strip().lower()
        if shape not in sg.SHAPES:
            return (
                None,
                SimulationErrorCode.INVALID_SHAPE,
                f"Неизвестная форма объекта '{object_msg.shape}'; доступно: box, cylinder, sphere.",
            )
        try:
            dimensions = sg.normalize_dimensions(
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
            return (
                None,
                SimulationErrorCode.INVALID_POSE,
                f"Некорректная поза объекта '{object_id}': {exc}",
            )
        return {
            "id": object_id,
            "gazebo_name": geo.sanitize_gazebo_name(object_id),
            "entity_id": 0,
            "shape": shape,
            "dimensions": dimensions,
            "pose": pose,
            "is_static": bool(object_msg.is_static),
            "collision_enabled": bool(object_msg.collision_enabled),
        }, SimulationErrorCode.OK, ""

    @staticmethod
    def _validate_id_pose(object_msg: SceneObject) -> tuple[dict | None, str, str]:
        """Проверяет идентификатор и позу для операции set_pose."""
        object_id = str(object_msg.id or "").strip()
        if not object_id:
            return (
                None,
                SimulationErrorCode.INVALID_OBJECT_ID,
                "Идентификатор объекта не может быть пустым.",
            )
        try:
            pose = _pose_msg_to_list(object_msg.pose)
        except ValueError as exc:
            return (
                None,
                SimulationErrorCode.INVALID_POSE,
                f"Некорректная поза объекта '{object_id}': {exc}",
            )
        return {"id": object_id, "pose": pose}, SimulationErrorCode.OK, ""

    @staticmethod
    def _object_changed_geometry(old: dict, new: dict) -> bool:
        """Проверяет смену формы, размеров, статичности и признака коллизий."""
        return (
            old["shape"] != new["shape"]
            or len(old["dimensions"]) != len(new["dimensions"])
            or any(abs(a - b) > 1e-9 for a, b in zip(old["dimensions"], new["dimensions"]))
            or bool(old.get("is_static", True)) != bool(new.get("is_static", True))
            or bool(old.get("collision_enabled", True))
            != bool(new.get("collision_enabled", True))
        )

    # ------------------------------------------------------------------
    # Низкоуровневые операции Gazebo (вызываются под self._lock)
    # ------------------------------------------------------------------

    def _service_failure_locked(
        self,
        err: str | None,
        detail: str,
        action: str,
        object_id: str,
    ) -> tuple[bool, str, str]:
        """Преобразует сбой сервиса Gazebo в код и русскую причину."""
        if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT", "CLIENT_MISSING"):
            self._bridge_state = "lost"
            self._own_code = SimulationErrorCode.BRIDGE_LOST
            self._own_message = (
                "Мост Gazebo↔ROS недоступен: сцена устарела до полного снимка."
            )
            return (
                False,
                SimulationErrorCode.BRIDGE_LOST,
                f"Мост Gazebo↔ROS недоступен: не удалось {action} объект '{object_id}'.",
            )
        return (
            False,
            SimulationErrorCode.GAZEBO_COMMAND_FAILED,
            f"Gazebo не выполнил действие «{action}» для объекта '{object_id}': "
            f"{detail or 'команда отклонена'}",
        )

    def _gazebo_spawn_entry(
        self,
        entry: dict,
        gz_pose: list[float],
        *,
        timeout: float | None = None,
    ) -> tuple[bool, str, str]:
        """Создаёт SDF-сущность в Gazebo и подтверждает её снимок."""
        types = _load_gazebo_types()
        after_seq = self._snapshot_seq()
        request = types["SpawnEntity"].Request()
        request.entity_factory.name = entry["gazebo_name"]
        request.entity_factory.sdf = geo.generate_sdf_model(
            entry["gazebo_name"],
            entry["shape"],
            entry["dimensions"],
            entry["is_static"],
            collision_enabled=entry["collision_enabled"],
        )
        request.entity_factory.pose = _pose_list_to_msg(gz_pose)
        request.entity_factory.relative_to = "world"
        request.entity_factory.allow_renaming = False
        call_timeout = timeout or max(3.0, self._service_timeout + 1.0)
        response, err, detail = self._call_client("create", request, call_timeout)
        if err or response is None or not bool(response.success):
            if err:
                return self._service_failure_locked(err, detail, "создать", entry["id"])
            return (
                False,
                SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                f"Gazebo не создал объект '{entry['id']}': {detail or 'команда отклонена'}",
            )
        confirm_timeout = timeout or 3.0
        # Динамическая модель с включёнными коллизиями сразу начинает
        # движение под действием гравитации; подтверждаем её появление и
        # фиксируем логическую позу команды, а не уже изменившуюся позу снимка.
        dynamic_free = (
            not bool(entry.get("is_static", True))
            and bool(entry.get("collision_enabled", True))
        )
        confirmed, item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            None if dynamic_free else gz_pose,
            present=True,
            after_seq=after_seq,
            timeout=confirm_timeout,
        )
        if not confirmed or item is None:
            # Неуверенный результат: убираем возможный осиротевший дубль.
            self._best_effort_delete_locked(entry["gazebo_name"], 0)
            return (
                False,
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                f"Gazebo не подтвердил создание объекта '{entry['id']}' "
                f"с ожидаемой позой: {detail}",
            )
        entry["entity_id"] = int(item["id"])
        if not dynamic_free:
            entry["pose"] = geo.pose_compose(self._inverse_base_pose, item["pose"])
        return True, SimulationErrorCode.OK, ""

    def _best_effort_delete_locked(self, gazebo_name: str, entity_id: int = 0) -> bool:
        """Пытается удалить возможный дубль сущности без изменения состояния моста."""
        types = _load_gazebo_types()
        after_seq = self._snapshot_seq()
        request = types["DeleteEntity"].Request()
        request.entity.name = gazebo_name
        request.entity.type = types["Entity"].MODEL
        if entity_id:
            request.entity.id = int(entity_id)
        response, err, _detail = self._call_client(
            "delete", request, min(2.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            return False
        confirmed, _item, _detail = self._wait_entity_pose(
            gazebo_name,
            None,
            present=False,
            after_seq=after_seq,
            timeout=1.0,
        )
        return confirmed

    def _gazebo_delete_entry(
        self,
        entry: dict,
        *,
        timeout: float | None = None,
    ) -> tuple[bool, str, str]:
        """Удаляет сущность Gazebo и подтверждает её отсутствие снимком."""
        types = _load_gazebo_types()
        after_seq = self._snapshot_seq()
        request = types["DeleteEntity"].Request()
        request.entity.name = entry["gazebo_name"]
        request.entity.type = types["Entity"].MODEL
        if entry.get("entity_id", 0):
            request.entity.id = int(entry["entity_id"])
        response, err, detail = self._call_client(
            "delete", request, timeout or max(3.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            if err:
                return self._service_failure_locked(err, detail, "удалить", entry["id"])
            return (
                False,
                SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                f"Gazebo не удалил объект '{entry['id']}': {detail or 'команда отклонена'}",
            )
        confirmed, _item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            None,
            present=False,
            after_seq=after_seq,
            timeout=timeout or 3.0,
        )
        if not confirmed:
            return (
                False,
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                f"Gazebo не подтвердил удаление объекта '{entry['id']}': {detail}",
            )
        return True, SimulationErrorCode.OK, ""

    def _gazebo_set_pose_entry(
        self,
        entry: dict,
        gz_pose: list[float],
        *,
        timeout: float | None = None,
    ) -> tuple[bool, str, str, dict | None]:
        """Перемещает сущность Gazebo и подтверждает позу снимком."""
        types = _load_gazebo_types()
        after_seq = self._snapshot_seq()
        request = types["SetEntityPose"].Request()
        request.entity.name = entry["gazebo_name"]
        request.entity.type = types["Entity"].MODEL
        if entry.get("entity_id", 0):
            request.entity.id = int(entry["entity_id"])
        request.pose = _pose_list_to_msg(gz_pose)
        response, err, detail = self._call_client(
            "set_pose", request, timeout or max(3.0, self._service_timeout + 1.0)
        )
        if err or response is None or not bool(response.success):
            if err:
                ok, code, message = self._service_failure_locked(
                    err, detail, "переместить", entry["id"]
                )
                return ok, code, message, None
            return (
                False,
                SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                f"Gazebo не переместил объект '{entry['id']}': "
                f"{detail or 'команда отклонена'}",
                None,
            )
        # Свободная динамическая модель после SetEntityPose может сразу
        # изменить позу под действием гравитации; подтверждаем применение
        # команды появлением и свежим снимком, не требуя неподвижности позы.
        dynamic_free = (
            not bool(entry.get("is_static", True))
            and bool(entry.get("collision_enabled", True))
        )
        confirmed, item, detail = self._wait_entity_pose(
            entry["gazebo_name"],
            None if dynamic_free else gz_pose,
            present=True,
            after_seq=after_seq,
            timeout=timeout or 3.0,
        )
        if not confirmed or item is None:
            return (
                False,
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                f"Gazebo не подтвердил позу объекта '{entry['id']}': {detail}",
                None,
            )
        return True, SimulationErrorCode.OK, "", item

    def _restore_entry_locked(
        self,
        entry: dict,
        gz_pose: list[float],
        *,
        timeout: float = 2.0,
    ) -> bool:
        """Восстанавливает прежнюю сущность Gazebo при подтверждённом откате."""
        self._best_effort_delete_locked(entry["gazebo_name"], 0)
        restored = dict(entry)
        restored["entity_id"] = 0
        ok, _code, _message = self._gazebo_spawn_entry(restored, gz_pose, timeout=timeout)
        if not ok:
            return False
        self._objects[restored["id"]] = restored
        return True

    # ------------------------------------------------------------------
    # Операции адаптера
    # ------------------------------------------------------------------

    def _adapter_fail(self, response, code: str, message: str):
        """Заполняет отрицательный ответ адаптера."""
        response.success = False
        response.code = code
        response.message = message
        return response

    def _adapter_succeed(self, response, code: str, message: str):
        """Заполняет положительный ответ адаптера."""
        response.success = True
        response.code = code
        response.message = message
        return response

    def _op_spawn_locked(self, request, response):
        """Создаёт объект в Gazebo по команде узла сцены."""
        entry, code, message = self._validate_object_msg(request.object)
        if entry is None:
            return self._adapter_fail(response, code, message)
        object_id = entry["id"]
        if object_id in self._objects:
            return self._adapter_fail(
                response,
                SimulationErrorCode.OBJECT_ALREADY_EXISTS,
                f"Объект '{object_id}' уже создан в Gazebo.",
            )
        gz_pose = geo.pose_compose(self._robot_base_pose, entry["pose"])
        ok, code, message = self._gazebo_spawn_entry(entry, gz_pose)
        if not ok:
            return self._adapter_fail(response, code, message)
        self._objects[object_id] = entry
        response.object = self._object_to_msg(entry)
        return self._adapter_succeed(
            response,
            SimulationErrorCode.OK,
            f"Объект '{object_id}' создан в Gazebo и подтверждён.",
        )

    def _op_set_pose_locked(self, request, response):
        """Перемещает существующий объект без пересоздания сущности."""
        parsed, code, message = self._validate_id_pose(request.object)
        if parsed is None:
            return self._adapter_fail(response, code, message)
        object_id = parsed["id"]
        old_entry = self._objects.get(object_id)
        if old_entry is None:
            return self._adapter_fail(
                response,
                SimulationErrorCode.OBJECT_NOT_FOUND,
                f"Объект '{object_id}' не найден в адаптере Gazebo.",
            )
        snapshot_item = self._entity_snapshot_entry(old_entry["gazebo_name"])
        old_gz_pose = (
            list(snapshot_item["pose"])
            if snapshot_item is not None
            else geo.pose_compose(self._robot_base_pose, old_entry["pose"])
        )
        new_entry = dict(old_entry)
        new_entry["pose"] = list(parsed["pose"])
        gz_pose = geo.pose_compose(self._robot_base_pose, new_entry["pose"])

        ok, code, message, item = self._gazebo_set_pose_entry(old_entry, gz_pose)
        if not ok or item is None:
            if code == SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED:
                # Возвращаем подтверждённую позу, чтобы не оставить объект
                # в неопределённом положении.
                restore_ok, _r_code, _r_msg, restored_item = self._gazebo_set_pose_entry(
                    old_entry, old_gz_pose, timeout=2.0
                )
                if restore_ok and restored_item is not None:
                    old_entry["entity_id"] = int(restored_item["id"])
                    old_entry["pose"] = geo.pose_compose(
                        self._inverse_base_pose, restored_item["pose"]
                    )
                    self._objects[object_id] = old_entry
            return self._adapter_fail(response, code, message)

        new_entry["entity_id"] = int(item["id"])
        new_entry["pose"] = geo.pose_compose(self._inverse_base_pose, item["pose"])
        self._objects[object_id] = new_entry
        response.object = self._object_to_msg(new_entry)
        return self._adapter_succeed(
            response,
            SimulationErrorCode.OK,
            f"Поза объекта '{object_id}' обновлена и подтверждена.",
        )

    def _op_update_locked(self, request, response):
        """Обновляет объект: позу через SetEntityPose, геометрию пересозданием."""
        new_entry, code, message = self._validate_object_msg(request.object)
        if new_entry is None:
            return self._adapter_fail(response, code, message)
        object_id = new_entry["id"]
        old_entry = self._objects.get(object_id)
        if old_entry is None:
            return self._adapter_fail(
                response,
                SimulationErrorCode.OBJECT_NOT_FOUND,
                f"Объект '{object_id}' не найден в адаптере Gazebo.",
            )
        new_entry["gazebo_name"] = old_entry["gazebo_name"]
        new_entry["entity_id"] = int(old_entry.get("entity_id", 0))

        snapshot_item = self._entity_snapshot_entry(old_entry["gazebo_name"])
        old_gz_actual = (
            list(snapshot_item["pose"])
            if snapshot_item is not None
            else geo.pose_compose(self._robot_base_pose, old_entry["pose"])
        )
        old_world_actual = (
            geo.pose_compose(self._inverse_base_pose, old_gz_actual)
            if snapshot_item is not None
            else list(old_entry["pose"])
        )

        # При отключении коллизий у подвижной модели без явной команды позы
        # фиксируем текущую подтверждённую позу из снимка Gazebo, чтобы она
        # не провалилась и не уехала. Явно заданная новая поза сохраняется.
        if (
            bool(old_entry.get("collision_enabled", True))
            and not bool(new_entry.get("collision_enabled", True))
            and not bool(old_entry.get("is_static", True))
            and snapshot_item is not None
            and _pose_close(
                new_entry["pose"], old_entry["pose"], pos_tol=1e-9, ang_tol=1e-6
            )
        ):
            new_entry["pose"] = list(old_world_actual)

        geometry_changed = self._object_changed_geometry(old_entry, new_entry)
        pose_changed = not _pose_close(
            new_entry["pose"], old_entry["pose"], pos_tol=1e-9, ang_tol=1e-6
        )
        gz_pose = geo.pose_compose(self._robot_base_pose, new_entry["pose"])

        if geometry_changed:
            ok, code, message = self._gazebo_delete_entry(old_entry)
            if not ok:
                return self._adapter_fail(response, code, message)
            ok, code, message = self._gazebo_spawn_entry(new_entry, gz_pose)
            if not ok:
                rollback_ok = self._restore_entry_locked(old_entry, old_gz_actual)
                if rollback_ok:
                    return self._adapter_fail(
                        response,
                        code,
                        f"{message} Откат восстановил прежнюю модель объекта '{object_id}'.",
                    )
                self._objects.pop(object_id, None)
                return self._adapter_fail(
                    response,
                    code,
                    f"{message} Откат не подтверждён: объект '{object_id}' требует полной сверки.",
                )
            self._objects[object_id] = new_entry
            response.object = self._object_to_msg(new_entry)
            return self._adapter_succeed(
                response,
                SimulationErrorCode.OK,
                f"Объект '{object_id}' пересоздан в Gazebo с обновлёнными свойствами.",
            )

        if pose_changed:
            ok, code, message, item = self._gazebo_set_pose_entry(old_entry, gz_pose)
            if not ok or item is None:
                if code == SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED:
                    restore_ok, _r_code, _r_msg, restored_item = self._gazebo_set_pose_entry(
                        old_entry, old_gz_actual, timeout=2.0
                    )
                    if restore_ok and restored_item is not None:
                        old_entry["entity_id"] = int(restored_item["id"])
                        old_entry["pose"] = geo.pose_compose(
                            self._inverse_base_pose, restored_item["pose"]
                        )
                        self._objects[object_id] = old_entry
                return self._adapter_fail(response, code, message)
            new_entry["entity_id"] = int(item["id"])
            new_entry["pose"] = geo.pose_compose(self._inverse_base_pose, item["pose"])
            self._objects[object_id] = new_entry
            response.object = self._object_to_msg(new_entry)
            return self._adapter_succeed(
                response,
                SimulationErrorCode.OK,
                f"Поза объекта '{object_id}' обновлена и подтверждена.",
            )

        # Свойства и поза не изменились: подтверждаем текущее состояние снимком.
        if snapshot_item is None:
            return self._adapter_fail(
                response,
                SimulationErrorCode.GAZEBO_CONFIRMATION_FAILED,
                f"Объект '{object_id}' отсутствует в последнем снимке Gazebo.",
            )
        old_entry["entity_id"] = int(snapshot_item["id"])
        old_entry["pose"] = geo.pose_compose(
            self._inverse_base_pose, snapshot_item["pose"]
        )
        self._objects[object_id] = old_entry
        response.object = self._object_to_msg(old_entry)
        return self._adapter_succeed(
            response,
            SimulationErrorCode.OK,
            f"Состояние объекта '{object_id}' подтверждено без изменений.",
        )

    def _op_delete_locked(self, request, response):
        """Удаляет объект из Gazebo по логическому id."""
        object_id = str(request.object.id or "").strip()
        if not object_id:
            return self._adapter_fail(
                response,
                SimulationErrorCode.INVALID_OBJECT_ID,
                "Идентификатор объекта не может быть пустым.",
            )
        old_entry = self._objects.get(object_id)
        if old_entry is None:
            return self._adapter_fail(
                response,
                SimulationErrorCode.OBJECT_NOT_FOUND,
                f"Объект '{object_id}' не найден в адаптере Gazebo.",
            )
        ok, code, message = self._gazebo_delete_entry(old_entry)
        if not ok:
            return self._adapter_fail(response, code, message)
        self._objects.pop(object_id, None)
        response.object = self._object_to_msg(old_entry)
        return self._adapter_succeed(
            response,
            SimulationErrorCode.OK,
            f"Объект '{object_id}' удалён из Gazebo и его отсутствие подтверждено.",
        )

    def _op_get_objects_locked(self, response):
        """Возвращает объекты адаптера с позами из свежего снимка Gazebo."""
        snapshot, _seq = self._get_snapshot()
        objects: list[SceneObject] = []
        missing: list[str] = []
        for object_id in sorted(self._objects):
            entry = self._objects[object_id]
            item = snapshot.get(entry["gazebo_name"])
            if item is None:
                # Чтение состояния не удаляет запись о логическом объекте:
                # временное отсутствие наблюдения должно блокировать сцену,
                # а не подменять его скрытым пересозданием сущности.
                missing.append(object_id)
                continue
            entry["entity_id"] = int(item["id"])
            entry["pose"] = geo.pose_compose(
                self._inverse_base_pose, item["pose"]
            )
            objects.append(self._object_to_msg(entry))
        response.objects = objects
        return self._adapter_succeed(
            response,
            SimulationErrorCode.OK,
            f"Получено подтверждённых объектов сцены: {len(objects)}.",
        )

    # ------------------------------------------------------------------
    # Обработчики сервисов: статус, управление и адаптер
    # ------------------------------------------------------------------

    def _handle_get_status(self, _request, response):
        """Возвращает текущее состояние симуляции и зеркала сцены."""
        with self._lock:
            status = self._build_status_locked()
            response.success = True
            response.code = status.code
            response.message = status.message
            response.status = status
            return response

    def _control_fail(self, response, code: str, message: str):
        """Заполняет отрицательный ответ управления симуляцией."""
        with self._lock:
            status = self._build_status_locked()
            response.success = False
            response.code = code
            response.message = message
            response.status = status
            return response

    def _control_succeed(self, response, code: str, message: str):
        """Заполняет положительный ответ управления симуляцией."""
        with self._lock:
            status = self._build_status_locked()
            response.success = True
            response.code = code
            response.message = message
            response.status = status
            return response

    def _handle_control(self, request, response):
        """Выполняет операцию управления временем и коэффициентом симуляции."""
        operation = str(request.operation or "").strip().lower()
        # Сброс выполняет синхронный вызов события сцены, поэтому он не должен
        # удерживать основную блокировку узла.
        if self._simulation and operation == "reset":
            return self._handle_reset_command(response)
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
                return self._control_fail(
                    response,
                    SimulationErrorCode.SIMULATION_DISABLED,
                    f"Операция '{operation or 'control'}' отклонена: управление симуляцией "
                    "доступно только в режиме simulation (текущий режим: real).",
                )

            if operation == "status":
                status = self._build_status_locked()
                response.success = True
                response.code = SimulationErrorCode.OK
                response.message = "Состояние симуляции получено."
                response.status = status
                return response

            ready, code, message = self._scene_control_ready_locked()
            if not ready:
                return self._control_fail(response, code, message)

            if operation in ("pause", "resume"):
                pause = operation == "pause"
                ok, code, detail = self._gazebo_control_locked(pause=pause)
                if not ok:
                    self._publish_status_locked()
                    return self._control_fail(response, code, detail)
                self._paused = pause
                self._stepping = False
                self._own_code = SimulationErrorCode.OK
                self._own_message = (
                    "Симуляция поставлена на паузу."
                    if pause
                    else "Симуляция продолжена."
                )
                self._publish_status_locked()
                return self._control_succeed(
                    response, SimulationErrorCode.OK, self._own_message
                )

            if operation == "step":
                if request.steps not in (0, 1):
                    return self._control_fail(
                        response,
                        SimulationErrorCode.INVALID_STEP_COUNT,
                        "За один вызов разрешён ровно один физический такт (steps=0 или 1).",
                    )
                if not self._paused:
                    return self._control_fail(
                        response,
                        SimulationErrorCode.NOT_PAUSED,
                        "Одиночный шаг доступен только на паузе симуляции.",
                    )
                ok, code, detail = self._gazebo_control_locked(pause=True, step=True)
                if not ok:
                    self._publish_status_locked()
                    return self._control_fail(response, code, detail)
                self._stepping = False
                self._own_code = SimulationErrorCode.OK
                self._own_message = "Выполнен один физический такт симуляции."
                self._publish_status_locked()
                return self._control_succeed(
                    response, SimulationErrorCode.OK, self._own_message
                )

            if operation == "set_speed_factor":
                factor = float(request.speed_factor)
                if not math.isfinite(factor) or factor <= 0.0:
                    return self._control_fail(
                        response,
                        SimulationErrorCode.INVALID_SPEED_FACTOR,
                        "Коэффициент скорости должен быть положительным конечным числом, "
                        f"получено: {factor}",
                    )
                ok, code, detail = self._set_gazebo_speed_factor_locked(factor)
                if not ok:
                    return self._control_fail(response, code, detail)
                self._speed_factor = factor
                self._own_code = SimulationErrorCode.OK
                self._own_message = (
                    f"Коэффициент скорости симуляции установлен: {factor:g}."
                )
                self._publish_status_locked()
                return self._control_succeed(
                    response, SimulationErrorCode.OK, self._own_message
                )

            return self._control_fail(
                response,
                SimulationErrorCode.INVALID_OPERATION,
                f"Неизвестная операция управления симуляцией: '{operation}'. "
                "Доступно: status, pause, resume, step, reset, set_speed_factor.",
            )

    def _handle_reset_command(self, response):
        """Сбрасывает мир Gazebo только после допуска сцены и подтверждённого покоя.

        До ControlWorld запрашивается взаимное исключение и резервирование
        эпохи у владельца сцены. После фактического сброса доставляется
        идемпотентное событие reset с тем же request_id; прочие команды
        остаются заблокированными до завершения восстановления.
        """
        request_id = f"reset-{uuid.uuid4().hex[:16]}"
        reset_message = "Мир сброшен: ожидается полный снимок сцены."
        with self._lock:
            if self._resetting:
                status = self._build_status_locked()
                response.success = False
                response.code = SimulationErrorCode.RESET_IN_PROGRESS
                response.message = (
                    "Сброс мира уже выполняется: дождитесь завершения восстановления."
                )
                response.status = status
                return response
            if self._reset_uncertain_request_id:
                status = self._build_status_locked()
                response.success = False
                response.code = SimulationErrorCode.RESET_IN_PROGRESS
                response.message = (
                    "Предыдущий сброс мира имеет неопределённый исход: "
                    "повторная физическая команда запрещена до сверки состояния."
                )
                response.status = status
                return response
            self._resetting = True

        admission = self._call_scene_admission(
            "reset_begin",
            request_id=request_id,
            message="Управляемый сброс мира: требуется подтверждённый покой и резервирование эпохи.",
            timeout=3.0,
        )
        if admission is None or not bool(getattr(admission, "success", False)):
            code = (
                str(getattr(admission, "code", "") or "")
                if admission is not None
                else ""
            ) or "SCENE_STATE_UNAVAILABLE"
            message = (
                str(getattr(admission, "message", "") or "")
                if admission is not None
                else ""
            ) or (
                "Узел сцены не подтвердил допуск управляемого сброса: "
                "шлюз /scene/admission недоступен."
            )
            with self._lock:
                self._resetting = False
                status = self._build_status_locked()
            response.success = False
            response.code = code
            response.message = message
            response.status = status
            return response

        reserved_epoch = int(getattr(admission, "epoch", 0) or 0)
        with self._lock:
            self._hold_clock_reset_ignore()
            ok, code, detail = self._gazebo_control_locked(reset_all=True)
            failure_unknown = bool(self._last_control_failure_unknown)
            if not ok:
                self._resetting = False
                if failure_unknown:
                    self._reset_uncertain_request_id = request_id
                    self._pending_reset_request_id = request_id
                    self._pending_reset_message = (
                        "Исход сброса мира неизвестен: повторная физическая команда "
                        "запрещена до сверки состояния."
                    )
                    self._pending_reset_epoch = int(reserved_epoch or 0)
                    self._scene_available = True
                    self._scene_consistent = False
                    self._scene_stale = True
                    self._scene_code = SimulationErrorCode.WORLD_RESET
                    self._scene_message = self._pending_reset_message
                self._publish_status_locked()
            else:
                self._arm_clock_reset_ignore(2)
                self._last_bridge_pose_time = time.monotonic()
                self._bridge_seen = True
                self._objects.clear()
                self._bridge_state = "recovering"
                self._speed_factor = 1.0
                self._stepping = False
                self._external_reset_detected = False
                self._scene_available = True
                self._scene_consistent = False
                self._scene_stale = True
                self._scene_code = SimulationErrorCode.WORLD_RESET
                self._scene_message = reset_message
                self._own_code = SimulationErrorCode.WORLD_RESET
                self._own_message = reset_message
                self._pending_reset_epoch = int(reserved_epoch or 0)
                self._pending_reset_message = reset_message
                self._pending_reset_request_id = request_id

        if not ok:
            if failure_unknown:
                self._call_scene_admission(
                    "reset_unknown",
                    request_id=request_id,
                    message=self._pending_reset_message,
                    timeout=1.0,
                )
            else:
                self._call_scene_admission(
                    "reset_abort",
                    request_id=request_id,
                    message="Gazebo явно отклонил сброс мира без изменения состояния.",
                    timeout=1.0,
                )
                with self._lock:
                    self._pending_reset_epoch = 0
                    self._pending_reset_message = ""
                    self._pending_reset_request_id = ""
                    self._disarm_clock_reset_ignore()
                    self._publish_status_locked()
            with self._lock:
                status = self._build_status_locked()
            response.success = False
            response.code = code
            response.message = detail
            response.status = status
            return response

        event_response = self._call_scene_event(
            "reset",
            "Мир Gazebo сброшен командой: требуется полный снимок сцены.",
            timeout=1.5,
            target_epoch=reserved_epoch,
            request_id=request_id,
        )
        delivered = False
        delivered_epoch = 0
        if event_response is not None and bool(getattr(event_response, "success", False)):
            delivered_epoch = int(getattr(event_response, "epoch", 0) or 0)
            if reserved_epoch == 0 or delivered_epoch >= reserved_epoch:
                delivered = True

        with self._lock:
            if delivered:
                self._apply_scene_event_response_locked(event_response)
                self._scene_epoch = max(int(self._scene_epoch), int(delivered_epoch))
                self._pending_reset_epoch = 0
                self._pending_reset_message = ""
                self._pending_reset_request_id = ""
            self._resetting = False
            self._last_bridge_pose_time = time.monotonic()
            self._bridge_seen = True
            status = self._build_status_locked()
            if not delivered:
                status.epoch = int(reserved_epoch or self._scene_epoch)
                status.revision = int(self._scene_revision)
                status.consistent = False
                status.stale = True
                status.bridge_state = "recovering"
                status.code = SimulationErrorCode.WORLD_RESET
                status.message = (
                    "Мир сброшен: подтверждение узла сцены ожидается, событие будет повторено."
                )
            else:
                status.epoch = int(self._scene_epoch)
                status.consistent = False
                status.stale = True
                status.bridge_state = "recovering"
                status.code = SimulationErrorCode.WORLD_RESET
                status.message = str(
                    getattr(event_response, "message", "") or reset_message
                )
            self._status_pub.publish(status)
            response.success = True
            response.code = SimulationErrorCode.WORLD_RESET
            response.message = status.message
            response.status = status
            return response

    def _gazebo_control_locked(
        self,
        *,
        pause: bool | None = None,
        step: bool = False,
        reset_all: bool = False,
    ) -> tuple[bool, str, str]:
        """Вызывает ControlWorld через ros_gz_bridge и обрабатывает сбой моста."""
        types = _load_gazebo_types()
        request = types["ControlWorld"].Request()
        if pause is not None:
            request.world_control.pause = bool(pause)
        request.world_control.step = bool(step)
        if reset_all:
            request.world_control.reset.all = True
        self._last_control_failure_unknown = False
        response, err, detail = self._call_client(
            "control", request, self._service_timeout
        )
        if err or response is None or not bool(response.success):
            if err in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT", "CLIENT_MISSING", "SERVICE_ERROR"):
                self._last_control_failure_unknown = True
                self._bridge_state = "lost"
                self._own_code = SimulationErrorCode.BRIDGE_LOST
                self._own_message = (
                    "Мост Gazebo↔ROS недоступен: сцена устарела до полного снимка."
                )
                return (
                    False,
                    SimulationErrorCode.BRIDGE_LOST,
                    "Мост Gazebo↔ROS недоступен: управление симуляцией невозможно.",
                )
            self._own_code = SimulationErrorCode.GAZEBO_COMMAND_FAILED
            self._own_message = f"Gazebo отклонил команду управления: {detail}"
            return (
                False,
                SimulationErrorCode.GAZEBO_COMMAND_FAILED,
                self._own_message,
            )
        return True, SimulationErrorCode.OK, ""

    def _set_gazebo_speed_factor_locked(self, factor: float) -> tuple[bool, str, str]:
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
            last_detail = (
                (result.stdout + " " + result.stderr).strip()
                or f"код {result.returncode}"
            )
        return False, SimulationErrorCode.GAZEBO_COMMAND_FAILED, (
            f"Gazebo не подтвердил коэффициент скорости {factor:g}: {last_detail}"
        )

    def _handle_get_world(self, _request, response):
        """Возвращает встроенную геометрию мира и готовность адаптера."""
        with self._lock:
            response.world_name = self._world_name
            response.planning_frame = self._planning_frame
            response.bridge_state = self._bridge_state
            response.reserved_ids = self._reserved_ids_locked()
            response.static_objects = self._static_scene_objects_locked()
            observed: list[SceneObject] = []
            snapshot, pose_seq = self._get_snapshot()
            for object_id in sorted(self._objects):
                entry = self._objects[object_id]
                item = snapshot.get(entry["gazebo_name"])
                if item is None:
                    continue
                try:
                    msg = self._object_to_msg(entry)
                    item_id = int(item.get("id", 0))
                    if item_id <= 0:
                        continue
                    msg.gazebo_entity_id = item_id
                    msg.pose = _pose_list_to_msg(
                        geo.pose_compose(self._inverse_base_pose, item["pose"])
                    )
                    observed.append(msg)
                except Exception:
                    continue
            response.observed_objects = observed
            response.observation_seq = int(pose_seq)
            available = self._adapter_available_locked()
            response.available = bool(available)
            if available:
                response.success = True
                response.code = SimulationErrorCode.OK
                response.message = "Геометрия мира и готовность адаптера получены."
            else:
                code, message = self._adapter_unavailable_reason_locked()
                response.success = False
                response.code = code
                response.message = message
            return response

    def _handle_adapter_command(self, request, response):
        """Выполняет команду узла сцены над сущностями Gazebo."""
        operation = str(request.operation or "").strip().lower()
        with self._lock:
            if operation not in (
                "spawn",
                "update",
                "delete",
                "set_pose",
                "get_objects",
            ):
                return self._adapter_fail(
                    response,
                    SimulationErrorCode.INVALID_OPERATION,
                    f"Неизвестная операция адаптера: '{operation}'. "
                    "Доступно: spawn, update, delete, set_pose, get_objects.",
                )
            if not self._simulation:
                return self._adapter_fail(
                    response,
                    SimulationErrorCode.SIMULATION_DISABLED,
                    "Адаптер Gazebo недоступен в физическом режиме (mode=real).",
                )
            if not self._adapter_available_locked():
                code, message = self._adapter_unavailable_reason_locked()
                return self._adapter_fail(response, code, message)
            if operation == "spawn":
                return self._op_spawn_locked(request, response)
            if operation == "update":
                return self._op_update_locked(request, response)
            if operation == "delete":
                return self._op_delete_locked(request, response)
            if operation == "set_pose":
                return self._op_set_pose_locked(request, response)
            return self._op_get_objects_locked(response)

    # ------------------------------------------------------------------
    # Периодическое обслуживание: мост, внешний сброс, события сцены
    # ------------------------------------------------------------------

    def _maintenance(self) -> None:
        """Отслеживает поток поз, внешний сброс мира и уведомляет сцену."""
        if not self._simulation or self._maintenance_busy:
            return
        self._maintenance_busy = True
        actions: list[tuple[str, str, int, str]] = []
        try:
            with self._lock:
                now = time.monotonic()
                bridge_age = (
                    now - self._last_bridge_pose_time
                    if self._last_bridge_pose_time > 0.0
                    else float("inf")
                )
                publish = False
                if self._external_reset_detected:
                    self._external_reset_detected = False
                    self._arm_clock_reset_ignore(10)
                    self._objects.clear()
                    self._bridge_state = "recovering"
                    self._speed_factor = 1.0
                    self._stepping = False
                    self._scene_available = True
                    self._scene_consistent = False
                    self._scene_stale = True
                    message = (
                        "Мир сброшен внешним воздействием: ожидается полный снимок сцены."
                    )
                    self._scene_code = SimulationErrorCode.WORLD_RESET
                    self._scene_message = message
                    self._own_code = SimulationErrorCode.WORLD_RESET
                    self._own_message = message
                    request_id = (
                        str(self._pending_reset_request_id or "").strip()
                        or str(self._reset_uncertain_request_id or "").strip()
                    )
                    if not request_id:
                        request_id = f"external-{uuid.uuid4().hex[:16]}"
                    target_epoch = int(self._pending_reset_epoch or 0)
                    self._pending_reset_request_id = request_id
                    self._pending_reset_message = message
                    self._pending_reset_epoch = target_epoch
                    actions.append((
                        "reset",
                        "Мир Gazebo сброшен внешним воздействием: требуется полный снимок сцены.",
                        target_epoch,
                        request_id,
                    ))
                    publish = True

                if not self._resetting and self._bridge_seen and bridge_age > self._bridge_timeout:
                    if self._bridge_state != "lost":
                        self._bridge_state = "lost"
                        self._own_code = SimulationErrorCode.BRIDGE_LOST
                        self._own_message = (
                            "Мост Gazebo↔ROS потерян: сцена устарела до полного снимка."
                        )
                        self._pending_bridge_event = (
                            "bridge_lost",
                            "Потерян поток поз Gazebo: сцена считается устаревшей до сверки.",
                        )
                        actions.append((
                            "bridge_lost",
                            "Потерян поток поз Gazebo: сцена считается устаревшей до сверки.",
                            0,
                            "",
                        ))
                        publish = True
                elif (
                    not self._resetting
                    and self._bridge_state == "lost"
                    and self._pose_stream_fresh_locked()
                ):
                    self._bridge_state = "recovering"
                    self._own_code = SimulationErrorCode.SYNCING
                    self._own_message = (
                        "Мост Gazebo↔ROS восстановлен: ожидается сверка сцены."
                    )
                    self._pending_bridge_event = (
                        "bridge_restored",
                        "Мост Gazebo↔ROS восстановлен: требуется сверка сцены.",
                    )
                    actions.append((
                        "bridge_restored",
                        "Мост Gazebo↔ROS восстановлен: требуется сверка сцены.",
                        0,
                        "",
                    ))
                    publish = True

                # Повторяем недоставленные события до подтверждения сценой.
                if self._pending_reset_request_id and not any(
                    item[0] == "reset" for item in actions
                ):
                    actions.append((
                        "reset",
                        self._pending_reset_message
                        or "Мир сброшен: требуется полный снимок сцены.",
                        int(self._pending_reset_epoch or 0),
                        str(self._pending_reset_request_id),
                    ))
                if self._pending_bridge_event is not None and not any(
                    item[0] == self._pending_bridge_event[0] for item in actions
                ):
                    actions.append((
                        self._pending_bridge_event[0],
                        self._pending_bridge_event[1],
                        0,
                        "",
                    ))

                if publish:
                    self._publish_status_locked()

            for kind, message, target_epoch, request_id in actions:
                event_response = self._call_scene_event(
                    kind,
                    message,
                    timeout=0.5,
                    target_epoch=target_epoch,
                    request_id=request_id,
                )
                with self._lock:
                    if event_response is not None and bool(
                        getattr(event_response, "success", False)
                    ):
                        if kind == "reset":
                            response_epoch = int(
                                getattr(event_response, "epoch", 0) or 0
                            )
                            if target_epoch == 0 or response_epoch >= int(target_epoch):
                                self._apply_scene_event_response_locked(event_response)
                                self._scene_epoch = max(
                                    int(self._scene_epoch), response_epoch
                                )
                                if (
                                    not request_id
                                    or int(self._pending_reset_epoch or 0) == int(target_epoch)
                                    and str(self._pending_reset_request_id) == request_id
                                ):
                                    self._pending_reset_epoch = 0
                                    self._pending_reset_message = ""
                                    self._pending_reset_request_id = ""
                                if self._reset_uncertain_request_id == request_id:
                                    self._reset_uncertain_request_id = ""
                        else:
                            self._apply_scene_event_response_locked(event_response)
                            if self._pending_bridge_event == (kind, message):
                                self._pending_bridge_event = None
                    self._publish_status_locked()
        finally:
            self._maintenance_busy = False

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
