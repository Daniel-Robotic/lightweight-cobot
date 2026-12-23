"""Единый узел управления объектами сцены для симуляции и реального робота.

Узел iiwa_scene владеет реестром объектов, снимком сцены, ревизиями и
эпохой мира, сервисами /scene/*, преобразованием поз по TF2, согласованием
MoveIt Planning Scene с откатом и маркерами RViz2. В симуляции он работает
через внутренний адаптер Gazebo, а в режиме real не зависит от Gazebo и
самостоятельно обслуживает совместимые /simulation/status и
/simulation/control с отказом SIMULATION_DISABLED для управления миром.
"""

from __future__ import annotations

import copy
import hashlib
import math
import os
import threading
import time
import uuid

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose
from iiwa_msgs.msg import MotionStatus, SceneObject, SceneSnapshot, SimulationStatus
from iiwa_msgs.srv import (
    AttachObject,
    CheckCollision,
    ControlSimulation,
    CreateSceneObject,
    DeleteSceneObject,
    DetachObject,
    GetScene,
    GetSceneWorld,
    GetSimulationStatus,
    SceneAdmission,
    SceneAdapterCommand,
    SceneAdapterEvent,
    UpdateSceneObject,
    ValidatePlan,
)
from iiwa_utils import scene_geometry as geo
from iiwa_utils.setting_loader import SettingsError, build_settings, resolve_path
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    PlanningScene,
    PlanningSceneWorld,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time as RclpyTime
import tf2_ros
from sensor_msgs.msg import JointState
from visualization_msgs.msg import MarkerArray

from . import objects as obj_utils
from .codes import SceneErrorCode
from .epoch_store import EpochStore, EpochStoreError


_RESERVED_REAL_IDS = {
    "collaborative_robot_table",
    "d455_top",
    "ground_plane",
}
_JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
_MAX_REVISION = 0xFFFFFFFF
_MUTABLE_MASK_FIELDS = {
    "shape",
    "dimensions",
    "pose",
    "frame_id",
    "stamp",
    "is_static",
    "collision_enabled",
}


class SceneNode(Node):
    """Узел владения объектами сцены и согласования с MoveIt."""

    def __init__(self) -> None:
        super().__init__("iiwa_scene")
        self._declare_parameters()
        self._read_parameters()

        self._lock = threading.RLock()
        self._maintenance_guard = threading.Lock()
        self._feedback_lock = threading.Lock()
        self._motion_feedback_lock = threading.Lock()
        self._cb_group = ReentrantCallbackGroup()

        self._objects: dict[str, dict] = {}
        self._managed_ever_ids: set[str] = set()
        self._builtin_prims: dict[str, list[dict]] = {}
        self._reserved_ids: set[str] = set(_RESERVED_REAL_IDS)
        self._world_name = ""
        self._bridge_state = "recovering" if self._simulation else "not_applicable"
        self._revision = 0
        self._epoch = 0
        self._consistent = False
        self._stale = True
        self._initialized = False
        self._init_failed = False
        self._init_started = time.monotonic()
        self._resync_needed = False
        self._resync_reason = ""
        self._resync_not_before = 0.0
        self._init_last_error: tuple[str, str] | None = None
        self._attached_last_sync: dict[str, tuple] = {}
        self._monitored_scene_subscribers = 0
        self._planning_world_subscribers = 0
        self._monitored_scene_publish_pending = False
        self._sim_status_cache: SimulationStatus | None = None
        self._last_syncing_message = ""
        # Эпохи и шлюз согласованности.
        self._epoch_store: EpochStore | None = None
        self._epoch_store_error: tuple[str, str] | None = None
        self._reset_active = False
        self._reset_request_id = ""
        self._reset_reserved_epoch = 0
        self._reset_uncertain = False
        self._reset_pre_state: dict | None = None
        self._recovering = False
        self._recovery_generation = 0
        self._recovery_started_mono = 0.0
        self._recovery_timeout_reported = False
        self._controllers_ready: bool | None = None
        self._motion_leases: dict[str, dict] = {}
        self._motion_state: MotionStatus | None = None
        self._motion_state_mono = 0.0
        self._motion_state_ever_seen = False
        # Наблюдения суставов и TF текущей эпохи.
        self._joint_generation = 0
        self._joint_positions: list[float] | None = None
        self._joint_velocities: list[float] | None = None
        self._joint_last_stamp: tuple[int, int] | None = None
        self._joint_recv_mono = 0.0
        self._joint_good_count = 0
        self._tf_epoch_generation = 0
        self._tf_epoch_started_mono = time.monotonic()
        # Наблюдения свободных тел Gazebo.
        self._observation_last_seen: dict[str, float] = {}
        self._observation_last_stamp: dict[str, tuple[int, int]] = {}
        self._observation_seq = 0
        self._observation_stale_ids: set[str] = set()
        self._late_write_guard_until = 0.0
        self._init_removed_ids: set[str] = set()

        self._settings = None
        self._profile_cfgs = []
        self._config_error: Exception | None = None
        self._load_settings()
        if self._config_error is None:
            self._initialize_epoch_store()

        if self._config_error is not None:
            self._init_failed = True
            self._code = SceneErrorCode.SCENE_INIT_FAILED
            self._message = f"Не удалось загрузить настройки сцены: {self._config_error}"
            self.get_logger().error(
                f"Инициализация сцены не выполнена [{self._code}]: {self._message}"
            )
        elif self._epoch_store_error is not None:
            self._init_failed = True
            self._code = str(self._epoch_store_error[0])
            self._message = str(self._epoch_store_error[1])
            self.get_logger().error(
                f"Инициализация сцены не выполнена [{self._code}]: {self._message}"
            )
        else:
            self._code = (
                SceneErrorCode.SYNCING
                if self._simulation
                else SceneErrorCode.SCENE_SYNCING
            )
            self._message = "Ожидается инициализация сцены."

        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self, spin_thread=False
        )

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._snapshot_pub = self.create_publisher(
            SceneSnapshot, self._scene_topic, qos_latched
        )
        self._objects_pub = self.create_publisher(
            SceneSnapshot, self._simulation_objects_topic, qos_latched
        )
        self._marker_pub = self.create_publisher(
            MarkerArray, self._marker_topic, qos_latched
        )
        qos_reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._planning_scene_diff_pub = self.create_publisher(
            PlanningScene, "/planning_scene", qos_reliable
        )
        self._planning_scene_world_pub = self.create_publisher(
            PlanningSceneWorld, "/planning_scene_world", qos_reliable
        )
        self._sim_state_pub = None
        if self._serve_facade:
            self._sim_state_pub = self.create_publisher(
                SimulationStatus, self._sim_state_topic, qos_latched
            )

        self._apply_scene_client = self.create_client(
            ApplyPlanningScene,
            self._apply_scene_service,
            callback_group=self._cb_group,
        )
        self._get_scene_client = self.create_client(
            GetPlanningScene,
            self._get_scene_service,
            callback_group=self._cb_group,
        )
        self._adapter_world_client = None
        self._adapter_command_client = None
        if self._simulation:
            self._adapter_world_client = self.create_client(
                GetSceneWorld,
                self._adapter_world_service,
                callback_group=self._cb_group,
            )
            self._adapter_command_client = self.create_client(
                SceneAdapterCommand,
                self._adapter_command_service,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                SimulationStatus,
                self._sim_state_topic,
                self._on_simulation_status,
                qos_latched,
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
            GetScene,
            "scene/get_scene",
            self._handle_get_scene,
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
            SceneAdapterEvent,
            "scene/adapter_event",
            self._handle_adapter_event,
            callback_group=self._cb_group,
        )
        self.create_service(
            SceneAdmission,
            "scene/admission",
            self._handle_admission,
            callback_group=self._cb_group,
        )
        qos_feedback = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_states,
            qos_feedback,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            MotionStatus,
            "/motion/state",
            self._on_motion_status,
            qos_latched,
            callback_group=self._cb_group,
        )
        if self._serve_facade:
            self.create_service(
                GetSimulationStatus,
                "simulation/status",
                self._handle_get_simulation_status,
                callback_group=self._cb_group,
            )
            self.create_service(
                ControlSimulation,
                "simulation/control",
                self._handle_control_simulation,
                callback_group=self._cb_group,
            )

        self._maintenance_timer = self.create_timer(
            self._maintenance_period,
            self._maintenance,
            callback_group=self._cb_group,
        )
        if self._serve_facade:
            self._facade_timer = self.create_timer(
                1.0, self._publish_facade_status, callback_group=self._cb_group
            )

        with self._lock:
            self._publish_outputs_locked()
        self.get_logger().info(
            f"Узел сцены запущен: mode={self._mode}, planning_frame={self._planning_frame}, "
            f"объектов профиля={len(self._profile_cfgs)}"
        )

    # ------------------------------------------------------------------
    # Параметры, настройки и клиенты
    # ------------------------------------------------------------------

    def _declare_parameters(self) -> None:
        """Объявляет параметры узла сцены."""
        self.declare_parameter("setting", "")
        self.declare_parameter("mode", "")
        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("tool_link", "tcp")
        self.declare_parameter("scene_topic", "scene/snapshot")
        self.declare_parameter("marker_topic", "scene/markers")
        self.declare_parameter("simulation_state_topic", "simulation/state")
        self.declare_parameter("serve_simulation_facade", True)
        self.declare_parameter("adapter_world_service", "/scene_adapter/get_world")
        self.declare_parameter("adapter_command_service", "/scene_adapter/command")
        self.declare_parameter("scene_event_service", "/scene/adapter_event")
        self.declare_parameter("apply_planning_scene_service", "/apply_planning_scene")
        self.declare_parameter("get_planning_scene_service", "/get_planning_scene")
        self.declare_parameter("initialization_timeout", 30.0)
        self.declare_parameter("maintenance_period", 0.2)
        self.declare_parameter("reset_settle_period", 0.25)
        self.declare_parameter("adapter_command_timeout", 8.0)
        self.declare_parameter("planning_timeout", 5.0)
        self.declare_parameter("service_timeout", 3.0)
        self.declare_parameter("tf_lookup_timeout", 0.2)
        self.declare_parameter("epoch_store_dir", "")
        self.declare_parameter("controlled_stop_profile_path", "")
        self.declare_parameter("feedback_stale_timeout", 0.0)
        self.declare_parameter("observation_stale_timeout", 2.0)
        self.declare_parameter("motion_lease_timeout", 2.0)
        self.declare_parameter("motion_rest_velocity", 0.05)

    def _read_parameters(self) -> None:
        """Читает параметры узла."""
        self._setting_param = str(self.get_parameter("setting").value or "").strip()
        self._mode_param = str(self.get_parameter("mode").value or "").strip().lower()
        self._planning_frame = (
            str(self.get_parameter("planning_frame").value or "").strip() or "world"
        )
        self._tool_link = (
            str(self.get_parameter("tool_link").value or "").strip() or "tcp"
        )
        self._scene_topic = str(self.get_parameter("scene_topic").value).strip() or "scene/snapshot"
        self._marker_topic = str(self.get_parameter("marker_topic").value).strip() or "scene/markers"
        self._simulation_objects_topic = "simulation/objects"
        self._sim_state_topic = (
            str(self.get_parameter("simulation_state_topic").value).strip()
            or "simulation/state"
        )
        self._serve_facade = bool(self.get_parameter("serve_simulation_facade").value)
        self._adapter_world_service = str(self.get_parameter("adapter_world_service").value)
        self._adapter_command_service = str(self.get_parameter("adapter_command_service").value)
        self._scene_event_service = str(self.get_parameter("scene_event_service").value)
        self._apply_scene_service = str(self.get_parameter("apply_planning_scene_service").value)
        self._get_scene_service = str(self.get_parameter("get_planning_scene_service").value)
        self._initialization_timeout = max(
            0.5, float(self.get_parameter("initialization_timeout").value)
        )
        self._maintenance_period = max(
            0.05, float(self.get_parameter("maintenance_period").value)
        )
        self._reset_settle_period = max(
            0.0, float(self.get_parameter("reset_settle_period").value)
        )
        self._adapter_command_timeout = max(
            1.0, float(self.get_parameter("adapter_command_timeout").value)
        )
        self._planning_timeout = max(0.5, float(self.get_parameter("planning_timeout").value))
        self._service_timeout = max(0.3, float(self.get_parameter("service_timeout").value))
        self._tf_lookup_timeout = max(0.0, float(self.get_parameter("tf_lookup_timeout").value))
        self._epoch_store_dir_param = str(
            self.get_parameter("epoch_store_dir").value or ""
        ).strip()
        self._controlled_stop_profile_path = str(
            self.get_parameter("controlled_stop_profile_path").value or ""
        ).strip()
        self._feedback_stale_timeout = max(
            0.05, float(self.get_parameter("feedback_stale_timeout").value)
        )
        if float(self.get_parameter("feedback_stale_timeout").value) <= 0.0:
            self._feedback_stale_timeout = 0.3
            path = self._controlled_stop_profile_path
            if path and os.path.isfile(path):
                try:
                    import yaml

                    data = yaml.safe_load(open(path, encoding="utf-8")) or {}
                    value = float(((data or {}).get("feedback") or {}).get("stale_timeout", 0.3))
                    if value > 0.0:
                        self._feedback_stale_timeout = value
                except Exception:
                    pass
        self._observation_stale_timeout = max(
            0.2, float(self.get_parameter("observation_stale_timeout").value)
        )
        self._motion_lease_timeout = max(
            0.1, float(self.get_parameter("motion_lease_timeout").value)
        )
        self._motion_rest_velocity = max(
            0.0, float(self.get_parameter("motion_rest_velocity").value)
        )
        # Режим определяется параметром mode или профилем настроек.
        selected = self._mode_param
        if not selected and self._settings is not None:
            selected = str(self._settings.runtime.mode)
        if selected not in ("simulation", "real"):
            if self._config_error is None:
                self._config_error = SettingsError(
                    "SETTINGS_INVALID_MODE",
                    f"Недопустимый режим узла сцены: {selected or 'пусто'}",
                )
            selected = "simulation"
        self._mode = selected
        self._simulation = self._mode == "simulation"

    def _load_settings(self) -> None:
        """Загружает профиль настроек через общий резолвер iiwa_utils."""
        path = self._setting_param
        if not path:
            try:
                path = os.path.join(
                    get_package_share_directory("iiwa_config"),
                    "config",
                    "setting.yaml",
                )
            except Exception as exc:
                self._config_error = SettingsError(
                    "SETTINGS_FILE_NOT_FOUND",
                    f"Не удалось найти профиль iiwa_config: {exc}",
                )
                return
        elif path.startswith("pkg://"):
            try:
                path = resolve_path(path, os.getcwd(), key="setting")
            except SettingsError as exc:
                self._config_error = exc
                return
        try:
            self._settings = build_settings(path, check_files=True)
            self._profile_cfgs = list(self._settings.scene.objects)
        except SettingsError as exc:
            self._config_error = exc
        except Exception as exc:
            self._config_error = SettingsError(
                "SETTINGS_INVALID_VALUE",
                f"Ошибка загрузки настроек сцены: {exc}",
            )

    @staticmethod
    def _client_ready(client, timeout: float = 0.0) -> bool:
        """Проверяет готовность сервисного клиента без блокировки исполнителя."""
        if client is None:
            return False
        deadline = time.monotonic() + max(0.0, timeout)
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.01)
        return True

    @staticmethod
    def _call_client(client, request, timeout: float):
        """Синхронно вызывает сервисный клиент: (ответ, ошибка, детали)."""
        if client is None:
            return None, "CLIENT_MISSING", "Сервисный клиент не создан"
        if not SceneNode._client_ready(client, min(1.0, max(0.05, timeout))):
            return None, "SERVICE_UNAVAILABLE", f"Сервис '{client.srv_name}' недоступен"
        try:
            future = client.call_async(request)
        except Exception as exc:
            return None, "SERVICE_ERROR", f"Не удалось вызвать сервис '{client.srv_name}': {exc}"
        deadline = time.monotonic() + max(0.05, timeout)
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

    # ------------------------------------------------------------------
    # Время, TF и преобразование поз
    # ------------------------------------------------------------------

    def _now_stamp(self) -> tuple[int, int]:
        """Возвращает текущую метку времени ROS в виде (sec, nanosec)."""
        msg = self.get_clock().now().to_msg()
        return int(msg.sec), int(msg.nanosec)

    def _now_msg(self) -> TimeMsg:
        """Возвращает текущую метку времени как builtin_interfaces/Time."""
        return obj_utils.stamp_to_msg(self._now_stamp())

    def _epoch_store_path(self) -> str:
        """Возвращает каталог устойчивого счётчика эпох логического экземпляра сцены."""
        explicit = (
            self._epoch_store_dir_param
            or str(os.environ.get("IIWA_SCENE_STATE_DIR", "") or "").strip()
            or str(os.environ.get("IIWA_SCENE_EPOCH_DIR", "") or "").strip()
        )
        if explicit:
            return os.path.abspath(os.path.expanduser(explicit))
        base = str(os.environ.get("XDG_STATE_HOME", "") or "").strip()
        if not base:
            base = os.path.join(os.path.expanduser("~"), ".local", "state")
        source = self._setting_param or "default"
        key = hashlib.sha256(
            f"{self._mode}:{os.path.abspath(source)}".encode("utf-8")
        ).hexdigest()[:16]
        return os.path.join(base, "iiwa_scene", key)

    def _initialize_epoch_store(self) -> None:
        """Открывает эксклюзивный счётчик эпох и резервирует эпоху запуска."""
        directory = self._epoch_store_path()
        try:
            store = EpochStore(directory)
            epoch = store.reserve_startup()
            self._epoch_store = store
            self._epoch = int(epoch)
            self._epoch_store_error = None
        except EpochStoreError as exc:
            self._epoch_store = None
            self._epoch = 0
            self._epoch_store_error = (str(exc.code), str(exc.message))
        except Exception as exc:
            self._epoch_store = None
            self._epoch = 0
            self._epoch_store_error = (
                "SCENE_EPOCH_UNAVAILABLE",
                f"Не удалось открыть хранилище эпох сцены '{directory}': {exc}",
            )

    def _reset_tf_history_locked(self) -> None:
        """Заменяет историю динамического TF и пересоздаёт подписки текущей эпохи."""
        old_listener = getattr(self, "_tf_listener", None)
        if old_listener is not None:
            try:
                old_listener.unregister()
            except Exception:
                pass
        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self, spin_thread=False
        )
        self._tf_epoch_generation += 1
        self._tf_epoch_started_mono = time.monotonic()

    def _reset_joint_feedback_locked(self) -> None:
        """Начинает ожидание свежей последовательности суставов нового поколения."""
        with self._feedback_lock:
            self._joint_generation += 1
            self._joint_positions = None
            self._joint_velocities = None
            self._joint_last_stamp = None
            self._joint_recv_mono = 0.0
            self._joint_good_count = 0

    def _on_joint_states(self, msg: JointState) -> None:
        """Принимает только полные последовательные измерения семи суставов."""
        names = [str(name) for name in msg.name]
        if (
            len(names) != 7
            or len(set(names)) != 7
            or set(names) != set(_JOINT_NAMES)
        ):
            return
        positions = list(msg.position)
        velocities = list(msg.velocity)
        if len(positions) != 7:
            return
        if len(velocities) not in (0, 7):
            return
        try:
            if not all(math.isfinite(float(v)) for v in positions):
                return
            if velocities and not all(math.isfinite(float(v)) for v in velocities):
                return
        except (TypeError, ValueError):
            return
        index = {name: position for position, name in enumerate(names)}
        ordered_positions = [float(positions[index[name]]) for name in _JOINT_NAMES]
        ordered_velocities = (
            [float(velocities[index[name]]) for name in _JOINT_NAMES]
            if velocities
            else None
        )
        stamp = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))
        if stamp == (0, 0):
            return
        try:
            now_sim = self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            now_sim = 0.0
        stamp_sec = float(stamp[0]) + float(stamp[1]) * 1e-9
        with self._feedback_lock:
            # Сообщение старой эпохи с будущей для новых часов меткой либо
            # дубль/перестановка не подтверждают готовность.
            if now_sim > 1e-6 and stamp_sec > now_sim + 1.0:
                return
            if self._joint_last_stamp is not None:
                if stamp <= self._joint_last_stamp:
                    return
            self._joint_last_stamp = stamp
            self._joint_positions = ordered_positions
            self._joint_velocities = ordered_velocities
            self._joint_recv_mono = time.monotonic()
            self._joint_good_count += 1

    def _joint_feedback_locked(self) -> tuple[bool, bool, str]:
        """Возвращает (свежесть, готовность последовательности, диагностика)."""
        with self._feedback_lock:
            positions = self._joint_positions
            velocities = self._joint_velocities
            recv_mono = self._joint_recv_mono
            good_count = self._joint_good_count
        now = time.monotonic()
        if positions is None or velocities is None:
            return False, False, "нет полной свежей последовательности положений и скоростей семи суставов"
        age = now - recv_mono
        fresh = age <= self._feedback_stale_timeout
        if not fresh:
            # Устаревшее поколение не должно засчитывать следующее первое
            # сообщение как готовую последовательность: после возобновления
            # нужны два новых полных сообщения подряд.
            with self._feedback_lock:
                if self._joint_recv_mono == recv_mono:
                    self._joint_good_count = 0
            return False, False, (
                f"обратная связь суставов устарела на {age:.3f} с "
                f"(допустимо {self._feedback_stale_timeout:.3f} с)"
            )
        ready = fresh and good_count >= 2
        if good_count < 2:
            return True, False, (
                f"получено {good_count} из двух последовательных "
                "растущих сообщений суставов нового поколения"
            )
        return True, ready, ""

    def _joint_rest_locked(self) -> tuple[bool, str]:
        """Проверяет свежесть и неподвижность суставов по обратной связи."""
        fresh, _ready, detail = self._joint_feedback_locked()
        if not fresh:
            return False, detail
        with self._feedback_lock:
            velocities = list(self._joint_velocities or [])
        max_velocity = max((abs(float(v)) for v in velocities), default=float("inf"))
        if max_velocity > self._motion_rest_velocity + 1e-9:
            return False, (
                f"суставы не в покое: максимальная скорость {max_velocity:.4f} рад/с "
                f"превышает порог {self._motion_rest_velocity:.4f} рад/с"
            )
        return True, ""

    def _on_motion_status(self, msg: MotionStatus) -> None:
        """Кэширует состояние Motion Manager для решения о допуске сброса."""
        snapshot = copy.deepcopy(msg)
        with self._motion_feedback_lock:
            self._motion_state = snapshot
            self._motion_state_mono = time.monotonic()
            self._motion_state_ever_seen = True

    def _motion_rest_locked(self) -> tuple[bool, str, str]:
        """Проверяет подтверждённый покой и отсутствие активной цели/Servo/торможения."""
        now = time.monotonic()
        # Краткие допуски на отправку цели истекают по монотонным часам.
        for token in list(self._motion_leases):
            lease = self._motion_leases[token]
            if float(lease.get("deadline", 0.0)) <= now:
                self._motion_leases.pop(token, None)
        if self._motion_leases:
            return (
                False,
                SceneErrorCode.RESET_MOTION_ACTIVE,
                "Сброс мира отклонён: есть допущенная к отправке, но не завершённая цель движения.",
            )
        with self._motion_feedback_lock:
            state_msg = copy.deepcopy(self._motion_state)
            motion_state_mono = self._motion_state_mono
            ever_seen = bool(self._motion_state_ever_seen)
        state_age = now - motion_state_mono if motion_state_mono > 0.0 else float("inf")
        if ever_seen and (
            state_msg is None
            or state_age > max(1.0, self._feedback_stale_timeout * 3.0)
        ):
            return (
                False,
                SceneErrorCode.RESET_NOT_READY,
                "Сброс мира отклонён: связь с владельцем команд движения утрачена "
                f"(статус Motion Manager устарел на {state_age:.3f} с); "
                "дождитесь восстановления проверки состояния привода.",
            )
        if state_msg is not None and state_age <= max(1.0, self._feedback_stale_timeout * 3.0):
            state = str(state_msg.state or "").strip().upper()
            if state in ("PLANNING", "EXECUTING", "SERVO", "STOPPING") or bool(
                getattr(state_msg, "servo_active", False)
            ):
                return (
                    False,
                    SceneErrorCode.RESET_MOTION_ACTIVE,
                    "Сброс мира отклонён: активно движение, цель, Servo или торможение "
                    f"(состояние Motion Manager {state or 'неизвестно'}).",
                )
            if state == "FAULT":
                return (
                    False,
                    SceneErrorCode.RESET_NOT_READY,
                    "Сброс мира отклонён: Motion Manager находится в состоянии FAULT; "
                    "устраните причину и выполните штатное восстановление.",
                )
            stop_phase = str(getattr(state_msg, "stop_phase", "") or "").strip().lower()
            if stop_phase in ("braking", "settling") or (
                state == "LOCKED" and not bool(getattr(state_msg, "stop_confirmed", False))
            ):
                return (
                    False,
                    SceneErrorCode.RESET_MOTION_ACTIVE,
                    "Сброс мира отклонён: не завершено подтверждение торможения или останова.",
                )
            if state in ("IDLE", "READY", "LOCKED"):
                rest_ok, rest_detail = self._joint_rest_locked()
                if not rest_ok:
                    return (
                        False,
                        SceneErrorCode.RESET_NOT_READY,
                        "Сброс мира отклонён: " + rest_detail,
                    )
                return True, SceneErrorCode.OK, ""
            return (
                False,
                SceneErrorCode.RESET_NOT_READY,
                f"Сброс мира отклонён: состояние Motion Manager '{state}' не подтверждает покой.",
            )
        rest_ok, rest_detail = self._joint_rest_locked()
        if not rest_ok:
            fresh, _ready, _detail = self._joint_feedback_locked()
            code = (
                SceneErrorCode.RESET_MOTION_ACTIVE
                if fresh and "не в покое" in rest_detail
                else SceneErrorCode.RESET_NOT_READY
            )
            return (
                False,
                code,
                "Сброс мира отклонён: статус привода или покой не подтверждены — "
                + rest_detail,
            )
        return True, SceneErrorCode.OK, ""

    def _recovery_blockers_locked(self) -> list[str]:
        """Возвращает список неготовых зависимостей восстановления после сброса."""
        blockers: list[str] = []
        if self._simulation and self._controllers_ready is not True:
            state = (
                "неизвестно"
                if self._controllers_ready is None
                else "контроллеры не активны"
            )
            blockers.append(f"контроллеры привода не подтверждены ({state})")
        fresh, ready, detail = self._joint_feedback_locked()
        if not ready:
            blockers.append("свежие последовательные сообщения семи суставов: " + (detail or "нет данных"))
        link_pose = self._lookup_link_pose_with_stamp(self._tool_link, timeout=0.0)
        if link_pose is None:
            blockers.append(f"TF звена '{self._tool_link}' недоступно или устарело")
        return blockers

    def _next_revision_locked(self) -> int | None:
        """Возвращает следующую ревизию без переполнения uint32."""
        if self._revision >= _MAX_REVISION:
            return None
        return int(self._revision) + 1

    def _lookup_link_pose_with_stamp(
        self, link_name: str, timeout: float = 0.2
    ) -> tuple[list[float], tuple[int, int]] | None:
        """Возвращает свежую позу ссылки и метку использованного TF."""
        frame = str(link_name or "").strip()
        if not frame:
            return None
        if frame == self._planning_frame:
            return geo.identity_pose(), self._now_stamp()
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                transform = self._tf_buffer.lookup_transform(
                    self._planning_frame, frame, RclpyTime()
                )
                t = transform.transform.translation
                r = transform.transform.rotation
                pose = geo.normalize_pose_values(
                    [float(t.x), float(t.y), float(t.z), float(r.x), float(r.y), float(r.z), float(r.w)]
                )
                stamp = (
                    int(transform.header.stamp.sec),
                    int(transform.header.stamp.nanosec),
                )
                now_sim = self.get_clock().now().nanoseconds * 1e-9
                stamp_sec = float(stamp[0]) + float(stamp[1]) * 1e-9
                # Статические преобразования могут иметь нулевую метку; для
                # динамических проверяем принадлежность текущей эпохе и возраст.
                if stamp != (0, 0) and now_sim > 1e-6:
                    if stamp_sec > now_sim + 1.0:
                        raise ValueError("TF из будущего или прошлой эпохи")
                    if now_sim - stamp_sec > self._feedback_stale_timeout:
                        raise ValueError("TF устарело")
                return pose, stamp
            except Exception:
                if time.monotonic() >= deadline:
                    return None
                time.sleep(0.02)

    def _lookup_transform_pose(
        self,
        source_frame: str,
        stamp: tuple[int, int],
        timeout: float | None = None,
    ) -> tuple[list[float], tuple[int, int]] | None:
        """Ищет преобразование source_frame -> planning_frame по TF."""
        frame = str(source_frame or "").strip()
        if not frame or frame == self._planning_frame:
            return None
        zero = obj_utils.stamp_is_zero(stamp)
        target_time = (
            RclpyTime()
            if zero
            else RclpyTime(nanoseconds=int(stamp[0]) * 1_000_000_000 + int(stamp[1]))
        )
        wait = self._tf_lookup_timeout if timeout is None else max(0.0, float(timeout))
        try:
            transform = self._tf_buffer.lookup_transform(
                self._planning_frame,
                frame,
                target_time,
                timeout=Duration(seconds=wait),
            )
        except Exception:
            return None
        t = transform.transform.translation
        r = transform.transform.rotation
        try:
            pose = geo.normalize_pose_values(
                [float(t.x), float(t.y), float(t.z), float(r.x), float(r.y), float(r.z), float(r.w)]
            )
        except ValueError:
            return None
        header = transform.header.stamp
        transform_stamp = (int(header.sec), int(header.nanosec))
        applied = stamp if not zero else transform_stamp
        if obj_utils.stamp_is_zero(applied):
            applied = self._now_stamp()
        return pose, applied

    def _resolve_pose(
        self,
        frame_id: str,
        stamp: tuple[int, int],
        pose: list[float],
    ) -> tuple[list[float], tuple[int, int]]:
        """Вычисляет T_world_object = T_world_frame(stamp) * T_frame_object."""
        frame = str(frame_id or "").strip() or self._planning_frame
        if frame == self._planning_frame:
            applied = stamp
            if obj_utils.stamp_is_zero(applied):
                applied = self._now_stamp()
            return list(pose), applied
        lookup = self._lookup_transform_pose(frame, stamp)
        if lookup is None:
            zero_text = "последнее" if obj_utils.stamp_is_zero(stamp) else (
                f"{int(stamp[0])}.{int(stamp[1]):09d}"
            )
            raise LookupError(
                f"Не удалось получить преобразование кадра '{frame}' в '{self._planning_frame}' "
                f"по TF ({zero_text} время): кадр неизвестен или история TF не покрывает время"
            )
        frame_pose, applied = lookup
        world_pose = geo.pose_compose(frame_pose, pose)
        return world_pose, applied

    def _lookup_link_pose(self, link_name: str, timeout: float = 0.2) -> list[float] | None:
        """Возвращает свежую позу ссылки в кадре планирования по последнему TF."""
        lookup = self._lookup_link_pose_with_stamp(link_name, timeout=timeout)
        return lookup[0] if lookup is not None else None

    # ------------------------------------------------------------------
    # Публикации и снимки
    # ------------------------------------------------------------------

    def _build_status_locked(self) -> SimulationStatus:
        """Собирает статус для ответов сервисов сцены и фасада real."""
        status = SimulationStatus()
        status.header.stamp = self._now_msg()
        status.header.frame_id = self._planning_frame
        status.mode = self._mode
        status.in_simulation = bool(self._simulation)
        status.consistent = bool(self._consistent)
        status.stale = bool(self._stale)
        status.bridge_state = (
            "not_applicable" if not self._simulation else str(self._bridge_state)
        )
        status.revision = int(self._revision)
        status.epoch = int(self._epoch)
        if self._sim_status_cache is not None and self._simulation:
            cache = self._sim_status_cache
            status.paused = bool(cache.paused)
            status.stepping = bool(cache.stepping)
            status.speed_factor = float(cache.speed_factor)
            status.sim_time = float(cache.sim_time)
            status.world_name = str(cache.world_name or self._world_name)
        else:
            status.paused = False
            status.stepping = False
            status.speed_factor = 1.0 if self._simulation else 0.0
            status.sim_time = 0.0
            status.world_name = str(self._world_name)
        status.planning_frame = self._planning_frame
        status.code = str(self._code)
        status.message = str(self._message)
        status.object_count = len(self._objects)
        return status

    def _build_snapshot_locked(self) -> SceneSnapshot:
        """Собирает полный снимок управляемых объектов сцены."""
        snapshot = SceneSnapshot()
        snapshot.header.stamp = self._now_msg()
        snapshot.header.frame_id = self._planning_frame
        snapshot.revision = int(self._revision)
        snapshot.epoch = int(self._epoch)
        snapshot.consistent = bool(self._consistent)
        snapshot.stale = bool(self._stale)
        snapshot.code = str(self._code)
        snapshot.message = str(self._message)
        snapshot.objects = [
            obj_utils.entry_to_object_msg(self._objects[object_id], self._planning_frame)
            for object_id in sorted(self._objects)
        ]
        static_objects: list[SceneObject] = []
        if self._simulation:
            for static_id, primitives in sorted(self._builtin_prims.items()):
                for primitive in primitives:
                    msg = SceneObject()
                    msg.id = str(static_id)
                    msg.gazebo_name = str(static_id)
                    msg.gazebo_entity_id = 0
                    msg.shape = str(primitive.get("shape", "box"))
                    msg.dimensions = obj_utils.dimensions_msg(
                        list(primitive.get("dimensions", [0.01, 0.01, 0.01]))
                    )
                    msg.pose = obj_utils.pose_list_to_msg(
                        primitive.get("pose", geo.identity_pose())
                    )
                    msg.frame_id = str(self._planning_frame)
                    msg.stamp = self._now_msg()
                    msg.is_static = True
                    msg.attached = False
                    msg.link_name = ""
                    msg.relative_pose = obj_utils.pose_list_to_msg(geo.identity_pose())
                    msg.collision_enabled = True
                    static_objects.append(msg)
        snapshot.static_objects = static_objects
        if static_objects:
            # В списке объектов каждый встроенный объект присутствует один раз
            # для обзора, а полный набор его примитивов передан в static_objects.
            seen_static: set[str] = set()
            for item in static_objects:
                static_id = str(item.id)
                if static_id in seen_static:
                    continue
                seen_static.add(static_id)
                snapshot.objects.append(copy.deepcopy(item))
            snapshot.objects.sort(key=lambda item: str(item.id))
        return snapshot

    def _publish_outputs_locked(self) -> None:
        """Публикует снимок, маркеры и при необходимости статус фасада real."""
        snapshot = self._build_snapshot_locked()
        self._snapshot_pub.publish(snapshot)
        self._objects_pub.publish(copy.deepcopy(snapshot))
        marker_array = obj_utils.build_markers(
            self._objects, self._planning_frame, self._now_msg()
        )
        self._marker_pub.publish(marker_array)
        if self._sim_state_pub is not None:
            self._sim_state_pub.publish(self._build_status_locked())

    def _publish_facade_status(self) -> None:
        """Периодически публикует статус фасада real в simulation/state."""
        if self._sim_state_pub is None:
            return
        with self._lock:
            self._sim_state_pub.publish(self._build_status_locked())

    def _on_simulation_status(self, msg: SimulationStatus) -> None:
        """Кэширует собственные поля мира из simulation/state для ответов сцены."""
        self._sim_status_cache = copy.deepcopy(msg)

    def _fail_response(self, response, code: str, message: str):
        """Заполняет отрицательный ответ сервиса сцены."""
        response.success = False
        response.code = str(code)
        response.message = str(message)
        if hasattr(response, "revision"):
            response.revision = int(self._revision)
        if hasattr(response, "epoch"):
            response.epoch = int(self._epoch)
        if hasattr(response, "status"):
            response.status = self._build_status_locked()
        return response

    def _succeed_response(self, response, code: str, message: str, obj=None):
        """Заполняет положительный ответ сервиса сцены."""
        response.success = True
        response.code = str(code)
        response.message = str(message)
        if hasattr(response, "revision"):
            response.revision = int(self._revision)
        if hasattr(response, "epoch"):
            response.epoch = int(self._epoch)
        if hasattr(response, "status"):
            response.status = self._build_status_locked()
        if obj is not None and hasattr(response, "object"):
            response.object = obj_utils.entry_to_object_msg(obj, self._planning_frame)
        return response

    # ------------------------------------------------------------------
    # Внутренние клиенты MoveIt и адаптера
    # ------------------------------------------------------------------

    def _planning_scene_get(self, timeout: float | None = None):
        """Читает актуальную Planning Scene из MoveIt."""
        request = GetPlanningScene.Request()
        request.components.components = 4 | 8 | 16
        response, err, detail = self._call_client(
            self._get_scene_client, request, timeout or self._planning_timeout
        )
        if err:
            return None, err, detail
        return response.scene, None, ""

    def _planning_scene_apply(self, diff: PlanningScene, timeout: float | None = None):
        """Применяет diff Planning Scene и публикует его подписчикам."""
        if diff.robot_state.attached_collision_objects:
            diff.robot_state.is_diff = True
        request = ApplyPlanningScene.Request()
        request.scene = diff
        response, err, detail = self._call_client(
            self._apply_scene_client, request, timeout or self._planning_timeout
        )
        if err:
            return False, SceneErrorCode.PLANNING_SCENE_FAILED, detail
        if response is None or not bool(response.success):
            return (
                False,
                SceneErrorCode.PLANNING_SCENE_FAILED,
                "MoveIt отклонил применение diff Planning Scene",
            )
        try:
            self._planning_scene_diff_pub.publish(diff)
        except Exception:
            pass
        time.sleep(0.12)
        return True, SceneErrorCode.OK, ""

    def _adapter_get_world(self, timeout: float | None = None):
        """Запрашивает геометрию мира и готовность адаптера Gazebo."""
        request = GetSceneWorld.Request()
        return self._call_client(
            self._adapter_world_client,
            request,
            timeout or max(1.0, self._service_timeout),
        )

    def _adapter_command(self, request, timeout: float | None = None):
        """Вызывает команду внутреннего адаптера Gazebo."""
        return self._call_client(
            self._adapter_command_client,
            request,
            timeout or self._adapter_command_timeout,
        )

    def _adapter_get_objects_locked(self) -> dict[str, SceneObject] | None:
        """Возвращает карту объектов, известных адаптеру, или None при сбое."""
        if not self._simulation:
            return {}
        request = SceneAdapterCommand.Request()
        request.operation = "get_objects"
        response, err, detail = self._adapter_command(
            request, timeout=max(1.0, min(self._adapter_command_timeout, 4.0))
        )
        if err or response is None or not bool(response.success):
            return None
        result: dict[str, SceneObject] = {}
        for item in response.objects:
            object_id = str(item.id or "").strip()
            if object_id:
                result[object_id] = item
        return result

    def _store_world_response_locked(self, response) -> None:
        """Сохраняет статическую геометрию мира и список защищённых id."""
        prims_by_id: dict[str, list[dict]] = {}
        for item in response.static_objects:
            object_id = str(item.id or "").strip()
            if not object_id:
                continue
            shape = str(item.shape or "").strip().lower()
            try:
                dims = geo.normalize_dimensions(
                    shape,
                    [float(item.dimensions.x), float(item.dimensions.y), float(item.dimensions.z)],
                )
                pose = obj_utils.pose_msg_to_list(item.pose)
            except Exception:
                continue
            prims_by_id.setdefault(object_id, []).append(
                {
                    "id": object_id,
                    "shape": shape,
                    "dimensions": dims,
                    "pose": pose,
                }
            )
        self._builtin_prims = prims_by_id
        reserved = {str(x).strip() for x in response.reserved_ids if str(x).strip()}
        reserved |= set(_RESERVED_REAL_IDS)
        if self._simulation:
            reserved |= set(prims_by_id.keys())
            reserved.add("collaborative_robot_table")
        self._reserved_ids = reserved
        if response.world_name:
            self._world_name = str(response.world_name)
        if response.bridge_state:
            if self._bridge_state not in ("lost",):
                self._bridge_state = str(response.bridge_state)

    # ------------------------------------------------------------------
    # Построение и проверка MoveIt Planning Scene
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
        """Создаёт CollisionObject для diff Planning Scene."""
        obj = CollisionObject()
        obj.header.stamp = self._now_msg()
        obj.header.frame_id = self._planning_frame
        obj.id = str(object_id)
        obj.operation = self._operation_value(operation)
        obj.pose = obj_utils.pose_list_to_msg(pose or geo.identity_pose())
        if shape is not None and dimensions is not None:
            obj.primitives.append(obj_utils.make_primitive(shape, dimensions))
            obj.primitive_poses.append(obj_utils.pose_list_to_msg(geo.identity_pose()))
        if primitives:
            for primitive in primitives:
                obj.primitives.append(
                    obj_utils.make_primitive(primitive["shape"], primitive["dimensions"])
                )
                obj.primitive_poses.append(
                    obj_utils.pose_list_to_msg(primitive["pose"])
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
        attached.link_name = str(link_name)
        attached.object.id = str(object_id)
        attached.object.header.stamp = self._now_msg()
        attached.object.header.frame_id = str(link_name)
        attached.object.operation = self._operation_value(operation)
        attached.object.pose = obj_utils.pose_list_to_msg(relative_pose)
        if not remove_only and shape is not None and dimensions is not None:
            attached.object.primitives.append(
                obj_utils.make_primitive(shape, dimensions)
            )
            attached.object.primitive_poses.append(
                obj_utils.pose_list_to_msg(geo.identity_pose())
            )
            touch = [str(link_name)]
            for candidate in ("link7", "link_ee", "patron"):
                if candidate not in touch:
                    touch.append(candidate)
            attached.touch_links = touch
        return attached

    @staticmethod
    def _operation_value(operation):
        """Приводит константу операции CollisionObject к допустимому типу поля."""
        if isinstance(operation, (bytes, bytearray)):
            return bytes(operation)
        return int(operation)

    @staticmethod
    def _attached_index(scene: PlanningScene) -> dict[str, list[AttachedCollisionObject]]:
        """Группирует прикреплённые объекты по id."""
        result: dict[str, list[AttachedCollisionObject]] = {}
        for item in scene.robot_state.attached_collision_objects:
            result.setdefault(str(item.object.id), []).append(item)
        return result

    @staticmethod
    def _object_pose_list(obj) -> list[float]:
        """Извлекает позу CollisionObject из сообщения."""
        pose = obj.pose
        return [
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        ]

    @staticmethod
    def _pose_list_from_pose(pose: Pose) -> list[float]:
        """Преобразует geometry_msgs/Pose в список семи чисел."""
        return [
            float(pose.position.x),
            float(pose.position.y),
            float(pose.position.z),
            float(pose.orientation.x),
            float(pose.orientation.y),
            float(pose.orientation.z),
            float(pose.orientation.w),
        ]

    def _composed_world_pose(self, obj, primitive_index: int) -> list[float]:
        """Возвращает мировую позу примитива с учётом позы объекта и примитива."""
        object_pose = self._object_pose_list(obj)
        try:
            primitive_pose = self._pose_list_from_pose(
                obj.primitive_poses[primitive_index]
            )
        except IndexError:
            primitive_pose = geo.identity_pose()
        return geo.pose_compose(object_pose, primitive_pose)

    def _world_object_matches_entry(self, obj, entry: dict) -> bool:
        """Проверяет геометрию и позу мирового CollisionObject."""
        if len(obj.primitives) != 1 or len(obj.primitive_poses) != 1:
            return False
        if not obj_utils.primitive_matches(
            obj.primitives[0], entry["shape"], entry["dimensions"]
        ):
            return False
        actual_pose = self._composed_world_pose(obj, 0)
        return geo.pose_close(actual_pose, entry["pose"], 1e-3, 1e-2)

    def _attached_matches_entry(self, item, entry: dict) -> bool:
        """Проверяет прикреплённый объект по ссылке, геометрии и позе."""
        if str(item.link_name) != str(entry.get("link_name", "")):
            return False
        obj = item.object
        if len(obj.primitives) != 1 or len(obj.primitive_poses) != 1:
            return False
        if not obj_utils.primitive_matches(
            obj.primitives[0], entry["shape"], entry["dimensions"]
        ):
            return False
        actual_pose = self._composed_world_pose(obj, 0)
        return geo.pose_close(
            actual_pose, entry.get("relative_pose", geo.identity_pose()), 1e-3, 1e-2
        )

    def _builtin_object_matches(self, obj, primitives: list[dict]) -> bool:
        """Проверяет совпадение встроенного объекта с SDF-примитивами."""
        if len(obj.primitives) != len(primitives) or len(obj.primitive_poses) != len(primitives):
            return False
        for index, primitive in enumerate(primitives):
            if not obj_utils.primitive_matches(
                obj.primitives[index], primitive["shape"], primitive["dimensions"]
            ):
                return False
            actual_pose = self._composed_world_pose(obj, index)
            if not geo.pose_close(actual_pose, primitive["pose"], 1e-3, 1e-2):
                return False
        return True

    def _build_moveit_diff(
        self,
        scene: PlanningScene,
        entries: dict[str, dict],
        all_ids: set[str],
        *,
        include_builtin: bool,
    ) -> PlanningScene:
        """Строит diff для приведения управляемых объектов MoveIt к desired."""
        diff = PlanningScene()
        diff.is_diff = True
        world_items = {str(obj.id): obj for obj in scene.world.collision_objects}
        attached_index = self._attached_index(scene)

        if include_builtin and self._simulation:
            for static_id, primitives in sorted(self._builtin_prims.items()):
                for item in attached_index.get(static_id, []):
                    diff.robot_state.attached_collision_objects.append(
                        self._make_attached_object(
                            static_id,
                            item.link_name,
                            geo.identity_pose(),
                            operation=CollisionObject.REMOVE,
                            remove_only=True,
                        )
                    )
                existing = world_items.get(static_id)
                if existing is None or not self._builtin_object_matches(existing, primitives):
                    diff.world.collision_objects.append(
                        self._make_world_collision_object(
                            static_id,
                            operation=CollisionObject.ADD,
                            primitives=primitives,
                        )
                    )

        ids = set(all_ids) | set(entries.keys())
        for object_id in sorted(ids):
            desired = entries.get(object_id)
            existing_world = world_items.get(object_id)
            existing_attached = list(attached_index.get(object_id, []))
            if desired is None or not bool(desired.get("collision_enabled", True)):
                if existing_world is not None:
                    diff.world.collision_objects.append(
                        self._make_world_collision_object(
                            object_id, operation=CollisionObject.REMOVE
                        )
                    )
                for item in existing_attached:
                    diff.robot_state.attached_collision_objects.append(
                        self._make_attached_object(
                            object_id,
                            item.link_name,
                            geo.identity_pose(),
                            operation=CollisionObject.REMOVE,
                            remove_only=True,
                        )
                    )
                continue
            if bool(desired.get("attached", False)):
                # MoveIt при добавлении AttachedCollisionObject с тем же id
                # сам переносит объект из мира в прикреплённые; отдельное
                # удаление world-объекта в том же diff отклоняется.
                matches_existing = (
                    len(existing_attached) == 1
                    and self._attached_matches_entry(existing_attached[0], desired)
                )
                if not matches_existing:
                    for item in existing_attached:
                        diff.robot_state.attached_collision_objects.append(
                            self._make_attached_object(
                                object_id,
                                item.link_name,
                                geo.identity_pose(),
                                operation=CollisionObject.REMOVE,
                                remove_only=True,
                            )
                        )
                    diff.robot_state.attached_collision_objects.append(
                        self._make_attached_object(
                            object_id,
                            desired["link_name"],
                            desired.get("relative_pose", geo.identity_pose()),
                            operation=CollisionObject.ADD,
                            shape=desired["shape"],
                            dimensions=desired["dimensions"],
                        )
                    )
                continue
            # Обычный мировой объект с включёнными коллизиями.
            for item in existing_attached:
                diff.robot_state.attached_collision_objects.append(
                    self._make_attached_object(
                        object_id,
                        item.link_name,
                        geo.identity_pose(),
                        operation=CollisionObject.REMOVE,
                        remove_only=True,
                    )
                )
            if existing_world is None or not self._world_object_matches_entry(existing_world, desired):
                diff.world.collision_objects.append(
                    self._make_world_collision_object(
                        object_id,
                        operation=CollisionObject.ADD,
                        shape=desired["shape"],
                        dimensions=desired["dimensions"],
                        pose=desired["pose"],
                    )
                )
        return diff

    def _confirm_scene(
        self,
        scene: PlanningScene,
        entries: dict[str, dict],
        all_ids: set[str],
        *,
        include_builtin: bool,
    ) -> tuple[bool, str]:
        """Проверяет состав, геометрию и позы управляемых объектов MoveIt."""
        world_items: dict[str, list] = {}
        for obj in scene.world.collision_objects:
            world_items.setdefault(str(obj.id), []).append(obj)
        attached_index = self._attached_index(scene)

        if include_builtin and self._simulation:
            for static_id, primitives in self._builtin_prims.items():
                items = world_items.get(static_id, [])
                if len(items) != 1:
                    return False, (
                        f"Planning Scene не содержит встроенный объект '{static_id}' ровно один раз "
                        f"(найдено {len(items)})"
                    )
                if attached_index.get(static_id):
                    return False, f"Встроенный объект '{static_id}' ошибочно прикреплён"
                if not self._builtin_object_matches(items[0], primitives):
                    return False, (
                        f"Геометрия или поза встроенного объекта '{static_id}' не совпадает с миром"
                    )

        ids = set(all_ids) | set(entries.keys())
        for object_id in sorted(ids):
            desired = entries.get(object_id)
            world_objects = world_items.get(object_id, [])
            attached_items = attached_index.get(object_id, [])
            if desired is None or not bool(desired.get("collision_enabled", True)):
                if world_objects or attached_items:
                    return False, (
                        f"Отключённый или удалённый объект '{object_id}' остался в Planning Scene "
                        f"(world={len(world_objects)}, attached={len(attached_items)})"
                    )
                continue
            if bool(desired.get("attached", False)):
                if len(world_objects) != 0:
                    return False, f"Прикреплённый объект '{object_id}' продублирован в мире"
                if len(attached_items) != 1:
                    return False, (
                        f"Ожидался один AttachedCollisionObject '{object_id}', получено {len(attached_items)}"
                    )
                if not self._attached_matches_entry(attached_items[0], desired):
                    return False, (
                        f"Прикреплённый объект '{object_id}' имеет несовпадающую ссылку, геометрию или позу"
                    )
                continue
            if len(world_objects) != 1:
                return False, (
                    f"Ожидался один world CollisionObject '{object_id}', получено {len(world_objects)}"
                )
            if attached_items:
                return False, (
                    f"Для мирового объекта '{object_id}' найден дублирующий AttachedCollisionObject"
                )
            if not self._world_object_matches_entry(world_objects[0], desired):
                return False, (
                    f"Объект '{object_id}' в Planning Scene имеет несовпадающую геометрию или позу"
                )
        return True, ""

    def _wait_planning_confirmation(
        self,
        entries: dict[str, dict],
        all_ids: set[str],
        *,
        include_builtin: bool,
        timeout: float = 3.0,
    ) -> tuple[bool, str]:
        """Повторно читает Planning Scene до подтверждения состава и геометрии."""
        deadline = time.monotonic() + timeout
        last_detail = "Planning Scene не подтвердила состав сцены"
        while True:
            remaining = deadline - time.monotonic()
            scene, err, detail = self._planning_scene_get(
                timeout=max(0.3, min(1.5, remaining if remaining > 0 else 0.3))
            )
            if err or scene is None:
                last_detail = detail or "Planning Scene недоступна"
            else:
                ok, detail = self._confirm_scene(
                    scene, entries, all_ids, include_builtin=include_builtin
                )
                if ok:
                    return True, ""
                last_detail = detail
            if time.monotonic() >= deadline:
                return False, last_detail
            time.sleep(0.05)

    def _apply_and_confirm_locked(
        self,
        entries: dict[str, dict],
        all_ids: set[str],
        *,
        include_builtin: bool | None = None,
    ) -> tuple[bool, str, str]:
        """Применяет желаемое состояние MoveIt и подтверждает его снимком."""
        if include_builtin is None:
            include_builtin = self._simulation
        scene, err, detail = self._planning_scene_get()
        if err or scene is None:
            return (
                False,
                SceneErrorCode.PLANNING_SCENE_UNAVAILABLE,
                f"Planning Scene недоступна: {detail}",
            )
        diff = self._build_moveit_diff(
            scene, entries, all_ids, include_builtin=include_builtin
        )
        if (
            not diff.world.collision_objects
            and not diff.robot_state.attached_collision_objects
        ):
            ok, detail = self._confirm_scene(
                scene, entries, all_ids, include_builtin=include_builtin
            )
            if ok:
                return True, SceneErrorCode.OK, ""
        else:
            ok, code, detail = self._planning_scene_apply(diff)
            if not ok:
                return False, code, detail
        ok, detail = self._wait_planning_confirmation(
            entries, all_ids, include_builtin=include_builtin, timeout=3.0
        )
        if not ok:
            return False, SceneErrorCode.PLANNING_SCENE_CONFIRMATION_FAILED, detail
        return True, SceneErrorCode.OK, ""

    # ------------------------------------------------------------------
    # Инициализация и полная сверка
    # ------------------------------------------------------------------

    def _build_profile_entries_locked(self) -> tuple[dict[str, dict] | None, str, str]:
        """Проверяет и преобразует объекты scene.objects из настроек в world."""
        entries: dict[str, dict] = {}
        for cfg in self._profile_cfgs:
            object_id = str(cfg.id).strip()
            if not object_id:
                return None, SceneErrorCode.INVALID_OBJECT_ID, "Идентификатор объекта сцены пуст"
            if object_id in entries:
                return (
                    None,
                    SceneErrorCode.OBJECT_ALREADY_EXISTS,
                    f"Повторяющийся идентификатор объекта сцены '{object_id}' в профиле",
                )
            if object_id in self._reserved_ids:
                return (
                    None,
                    SceneErrorCode.RESERVED_OBJECT_ID,
                    f"Идентификатор '{object_id}' зарезервирован за встроенным объектом мира",
                )
            shape = str(cfg.shape).strip().lower()
            try:
                dimensions = geo.normalize_dimensions(shape, list(cfg.dimensions))
            except ValueError as exc:
                return (
                    None,
                    SceneErrorCode.INVALID_DIMENSIONS,
                    f"Объект '{object_id}': {exc}",
                )
            pose = cfg.pose
            local_pose = [
                float(pose.x),
                float(pose.y),
                float(pose.z),
                *geo.abc_to_quat(float(pose.a), float(pose.b), float(pose.c)),
            ]
            stamp = (int(cfg.stamp[0]), int(cfg.stamp[1]))
            try:
                world_pose, applied_stamp = self._resolve_pose(
                    cfg.frame_id, stamp, local_pose
                )
            except LookupError as exc:
                return (
                    None,
                    SceneErrorCode.TF_UNAVAILABLE,
                    f"Объект '{object_id}': {exc}",
                )
            entries[object_id] = {
                "id": object_id,
                "gazebo_name": "",
                "gazebo_entity_id": 0,
                "shape": shape,
                "dimensions": list(dimensions),
                "pose": world_pose,
                "frame_id": self._planning_frame,
                "stamp": applied_stamp,
                "is_static": bool(cfg.is_static),
                "collision_enabled": bool(cfg.collision_enabled),
                "attached": False,
                "link_name": "",
                "relative_pose": geo.identity_pose(),
            }
        return entries, SceneErrorCode.OK, ""

    @staticmethod
    def _merge_adapter_object(entry: dict, msg: SceneObject | None) -> dict:
        """Переносит подтверждённые адаптером метаданные в описание объекта."""
        result = obj_utils.copy_entry(entry)
        if msg is None or str(msg.id or "").strip() != str(result["id"]):
            return result
        if str(msg.gazebo_name or "").strip():
            result["gazebo_name"] = str(msg.gazebo_name).strip()
        if int(msg.gazebo_entity_id or 0) > 0:
            result["gazebo_entity_id"] = int(msg.gazebo_entity_id)
        q_norm = math.sqrt(
            float(msg.pose.orientation.x) ** 2
            + float(msg.pose.orientation.y) ** 2
            + float(msg.pose.orientation.z) ** 2
            + float(msg.pose.orientation.w) ** 2
        )
        if q_norm > 1e-6:
            try:
                result["pose"] = obj_utils.pose_msg_to_list(msg.pose)
            except ValueError:
                pass
        return result

    def _adapter_command_request(self, operation: str, target: dict | None, previous: dict | None):
        """Собирает запрос внутреннего адаптера Gazebo."""
        request = SceneAdapterCommand.Request()
        request.operation = str(operation)
        if target is not None:
            request.object = obj_utils.entry_to_adapter_msg(target, self._planning_frame)
        if previous is not None:
            request.previous = obj_utils.entry_to_adapter_msg(previous, self._planning_frame)
            request.has_previous = True
        else:
            request.has_previous = False
        return request

    def _fail_initialization_locked(self, code: str, message: str) -> None:
        """Снимает готовность сцены и фиксирует диагностику инициализации."""
        self._init_failed = True
        self._initialized = False
        self._consistent = False
        self._stale = True
        self._code = str(code)
        self._message = str(message)
        self.get_logger().error(f"Инициализация сцены не выполнена [{code}]: {message}")
        self._publish_outputs_locked()

    def _try_initialize_locked(self) -> None:
        """Ожидает TF, MoveIt и адаптер, затем применяет профиль до планирования."""
        elapsed = time.monotonic() - self._init_started
        if elapsed > self._initialization_timeout:
            if self._init_last_error is not None:
                last_code, last_message = self._init_last_error
                self._fail_initialization_locked(last_code, last_message)
            else:
                self._fail_initialization_locked(
                    SceneErrorCode.SCENE_INIT_TIMEOUT,
                    "Таймаут инициализации сцены: не дождались TF, Planning Scene MoveIt"
                    + (" и адаптера Gazebo." if self._simulation else "."),
                )
            return

        if self._simulation:
            response, err, detail = self._adapter_get_world(timeout=0.6)
            if err or response is None or not bool(response.success) or not bool(response.available):
                reason = ""
                if response is not None and str(getattr(response, "message", "") or "").strip():
                    reason = str(response.message).strip()
                error_code = (
                    str(getattr(response, "code", "") or "")
                    if response is not None
                    else ""
                ) or SceneErrorCode.ADAPTER_UNAVAILABLE
                message = (
                    f"Ожидается готовность адаптера Gazebo: {reason or detail or 'нет ответа'}"
                )
                self._init_last_error = (error_code, message)
                self._set_syncing_locked(message)
                return
            self._store_world_response_locked(response)
        else:
            self._builtin_prims = {}
            self._reserved_ids = set(_RESERVED_REAL_IDS)

        if not (
            self._client_ready(self._apply_scene_client, 0.0)
            and self._client_ready(self._get_scene_client, 0.0)
        ):
            message = "Ожидается Planning Scene MoveIt: сервисы сцены недоступны."
            self._init_last_error = (
                SceneErrorCode.PLANNING_SCENE_UNAVAILABLE,
                message,
            )
            self._set_syncing_locked(message)
            return

        if self._lookup_link_pose("base_link", timeout=0.0) is None:
            message = "Ожидается преобразование TF world -> base_link."
            self._init_last_error = (SceneErrorCode.TF_UNAVAILABLE, message)
            self._set_syncing_locked(message)
            return

        entries, code, message = self._build_profile_entries_locked()
        if entries is None:
            if code == SceneErrorCode.TF_UNAVAILABLE and elapsed < self._initialization_timeout:
                self._init_last_error = (code, message)
                self._set_syncing_locked(f"Ожидается TF для объекта сцены: {message}")
                return
            self._fail_initialization_locked(code, message)
            return
        # Кадры и геометрия профиля проверены: прежняя временная причина
        # ожидания TF больше не является актуальной диагностикой.
        self._init_last_error = None

        # Применяем сцену без частичного результата.
        final_entries: dict[str, dict] = (
            {object_id: obj_utils.copy_entry(entry) for object_id, entry in entries.items()}
            if not self._simulation
            else {}
        )
        if self._simulation:
            adapter_objects = self._adapter_get_objects_locked()
            if adapter_objects is None:
                message = (
                    "Ожидается чтение объектов адаптера Gazebo для сверки начальной сцены."
                )
                self._init_last_error = (
                    SceneErrorCode.ADAPTER_UNAVAILABLE,
                    message,
                )
                self._set_syncing_locked(message)
                return
            # Остатки прежней операции/процесса удаляются до открытия допуска;
            # одноимённые объекты профиля восстанавливаются по настройкам.
            for extra_id in sorted(set(adapter_objects.keys()) - set(entries.keys())):
                extra_msg = adapter_objects[extra_id]
                request = SceneAdapterCommand.Request()
                request.operation = "delete"
                request.object = extra_msg
                request.previous = extra_msg
                request.has_previous = True
                response, err, detail = self._adapter_command(request)
                if err or response is None or not bool(response.success):
                    message = (
                        f"Не удалось удалить остаток прежней сцены '{extra_id}' в Gazebo: "
                        + (
                            str(response.message)
                            if response is not None and response.message
                            else detail or err or "нет ответа"
                        )
                    )
                    self._init_last_error = (
                        SceneErrorCode.ADAPTER_COMMAND_FAILED,
                        message,
                    )
                    self._set_syncing_locked(message)
                    return
                self._init_removed_ids.add(str(extra_id))
            if self._init_removed_ids:
                after_cleanup = self._adapter_get_objects_locked()
                leftover = (
                    sorted(self._init_removed_ids & set(after_cleanup.keys()))
                    if after_cleanup is not None
                    else []
                )
                if after_cleanup is None or leftover:
                    message = (
                        "В Gazebo сохраняются остатки прежней сцены после удаления: "
                        + (", ".join(leftover) if leftover else "адаптер недоступен")
                    )
                    self._init_last_error = (
                        SceneErrorCode.ADAPTER_CONFIRMATION_FAILED,
                        message,
                    )
                    self._set_syncing_locked(message)
                    return
            for object_id in sorted(entries):
                target = obj_utils.copy_entry(entries[object_id])
                existing_msg = adapter_objects.get(object_id)
                if existing_msg is not None:
                    operation = "update"
                    existing_entry = obj_utils.copy_entry(target)
                    operation_request = self._adapter_command_request(
                        operation, target, existing_entry
                    )
                else:
                    operation = "spawn"
                    operation_request = self._adapter_command_request(
                        operation, target, None
                    )
                response, err, detail = self._adapter_command(operation_request)
                if err or response is None or not bool(response.success):
                    error_code = (
                        str(response.code)
                        if response is not None and response.code
                        else SceneErrorCode.ADAPTER_COMMAND_FAILED
                    )
                    error_message = (
                        str(response.message)
                        if response is not None and response.message
                        else f"Адаптер Gazebo не применил объект '{object_id}': {detail}"
                    )
                    if operation == "spawn":
                        self._rollback_initial_adapter_locked(final_entries)
                    if error_code in (
                        SceneErrorCode.INVALID_OBJECT,
                        SceneErrorCode.INVALID_OBJECT_ID,
                        SceneErrorCode.RESERVED_OBJECT_ID,
                        SceneErrorCode.INVALID_SHAPE,
                        SceneErrorCode.INVALID_DIMENSIONS,
                        SceneErrorCode.INVALID_POSE,
                        SceneErrorCode.OBJECT_ALREADY_EXISTS,
                    ):
                        self._fail_initialization_locked(error_code, error_message)
                        return
                    self._init_last_error = (error_code, error_message)
                    self._set_syncing_locked(
                        f"Ожидается применение объекта '{object_id}' в Gazebo: {error_message}"
                    )
                    return
                final_entries[object_id] = self._merge_adapter_object(target, response.object)
            adapter_check = self._adapter_get_objects_locked()
            if adapter_check is None:
                message = (
                    "Не удалось повторно прочитать объекты адаптера Gazebo "
                    "при инициализации сцены."
                )
                self._init_last_error = (
                    SceneErrorCode.ADAPTER_CONFIRMATION_FAILED,
                    message,
                )
                self._set_syncing_locked(message)
                return
            for object_id in sorted(final_entries):
                if not self._adapter_object_matches_entry(
                    final_entries[object_id], adapter_check.get(object_id)
                ):
                    message = (
                        f"Адаптер Gazebo не подтвердил состояние объекта '{object_id}' "
                        "при инициализации сцены."
                    )
                    self._init_last_error = (
                        SceneErrorCode.ADAPTER_CONFIRMATION_FAILED,
                        message,
                    )
                    self._set_syncing_locked(message)
                    return

        all_ids = (
            set(entries.keys())
            | set(final_entries.keys())
            | set(self._init_removed_ids)
        )
        ok, code, detail = self._apply_and_confirm_locked(
            final_entries, all_ids, include_builtin=self._simulation
        )
        if not ok:
            if self._simulation:
                self._rollback_initial_adapter_locked(final_entries)
            # Пытаемся убрать частично применённые объекты из MoveIt и
            # повторяем попытку до таймаута инициализации.
            self._apply_and_confirm_locked({}, all_ids, include_builtin=self._simulation)
            message = f"Не удалось применить начальную сцену: {detail}"
            self._init_last_error = (code, message)
            self._set_syncing_locked(
                f"Ожидается Planning Scene MoveIt для применения начальной сцены: {detail}"
            )
            return

        self._objects = final_entries
        self._managed_ever_ids |= set(final_entries.keys())
        next_revision = self._next_revision_locked()
        if next_revision is None:
            self._fail_initialization_locked(
                SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                "Диапазон ревизий сцены исчерпан: инициализация невозможна.",
            )
            return
        self._revision = max(1, next_revision)
        self._initialized = True
        self._init_removed_ids.clear()
        self._init_failed = False
        self._init_last_error = None
        self._observation_last_seen.clear()
        now_mono = time.monotonic()
        for object_id, entry in self._objects.items():
            if not bool(entry.get("is_static", True)) and not bool(entry.get("attached", False)):
                self._observation_last_seen[object_id] = now_mono
        self._consistent = True
        self._stale = False
        self._code = SceneErrorCode.OK
        if self._simulation:
            self._bridge_state = "connected"
        self._message = (
            f"Сцена инициализирована: загружено объектов {len(self._objects)}."
        )
        self._publish_outputs_locked()
        self.get_logger().info(self._message)

    def _set_syncing_locked(self, message: str) -> None:
        """Обновляет диагностику ожидания без лишних публикаций."""
        changed = (
            self._message != message
            or self._consistent
            or not self._stale
            or self._initialized
        )
        self._consistent = False
        self._stale = True
        self._code = (
            SceneErrorCode.SYNCING if self._simulation else SceneErrorCode.SCENE_SYNCING
        )
        if changed:
            self._message = message
            self._publish_outputs_locked()

    def _rollback_initial_adapter_locked(self, entries: dict[str, dict]) -> None:
        """Удаляет объекты, созданные до отказа инициализации."""
        if not self._simulation:
            return
        for object_id in reversed(sorted(entries.keys())):
            entry = entries[object_id]
            request = self._adapter_command_request("delete", entry, entry)
            self._adapter_command(
                request, timeout=max(1.0, min(self._adapter_command_timeout, 4.0))
            )

    def _is_dynamic_free_entry(self, entry: dict) -> bool:
        """Свободное нестатическое тело, поза которого приходит из Gazebo."""
        return not bool(entry.get("is_static", True)) and not bool(
            entry.get("attached", False)
        )

    def _mark_observation_baseline_locked(
        self, entries: dict[str, dict], now: float | None = None
    ) -> None:
        """Фиксирует момент начала наблюдения для новых свободных тел."""
        moment = time.monotonic() if now is None else float(now)
        for object_id, entry in entries.items():
            if self._is_dynamic_free_entry(entry):
                self._observation_last_seen.setdefault(object_id, moment)
            else:
                self._observation_last_seen.pop(object_id, None)
                self._observation_last_stamp.pop(object_id, None)
                self._observation_stale_ids.discard(object_id)

    def _missing_observation_ids_locked(
        self, entries: dict[str, dict]
    ) -> list[str]:
        """Возвращает свободные тела, для которых потеряно наблюдение дольше 2 с."""
        now = time.monotonic()
        missing: list[str] = []
        for object_id, entry in entries.items():
            if not self._is_dynamic_free_entry(entry):
                continue
            last_seen = self._observation_last_seen.get(object_id)
            if last_seen is None:
                self._observation_last_seen[object_id] = now
                continue
            if (
                object_id in self._observation_stale_ids
                and now - float(last_seen) > self._observation_stale_timeout
            ):
                missing.append(object_id)
        return sorted(missing)

    def _accept_observation_seq_locked(self, world_response) -> bool:
        """Отбрасывает устаревшую выборку по монотонному номеру наблюдений."""
        try:
            seq = int(getattr(world_response, "observation_seq", 0) or 0)
        except Exception:
            seq = 0
        if seq <= 0:
            return True
        if seq < int(self._observation_seq):
            return False
        self._observation_seq = seq
        return True

    def _parse_observed_objects(self, world_response) -> dict[str, dict]:
        """Преобразует наблюдаемые объекты адаптера в карту по логическому id."""
        entries: list[tuple[str, dict]] = []
        counts: dict[str, int] = {}
        for item in getattr(world_response, "observed_objects", []) or []:
            object_id = str(getattr(item, "id", "") or "").strip()
            if not object_id:
                continue
            counts[object_id] = counts.get(object_id, 0) + 1
            try:
                pose = obj_utils.pose_msg_to_list(item.pose)
                stamp = obj_utils.stamp_from_msg(item.stamp)
            except Exception:
                continue
            entries.append((
                object_id,
                {
                    "pose": pose,
                    "stamp": stamp,
                    "gazebo_entity_id": int(getattr(item, "gazebo_entity_id", 0) or 0),
                },
            ))
        observed: dict[str, dict] = {}
        for object_id, value in entries:
            # Дубль логического id в одной выборке нельзя разрешать
            # произвольным выбором последнего экземпляра.
            if counts.get(object_id, 0) != 1:
                continue
            observed[object_id] = value
        return observed

    def _poll_dynamic_observations_locked(self) -> None:
        """Синхронизирует свободные тела с фактическими позами Gazebo."""
        if (
            not self._simulation
            or not self._initialized
            or self._recovering
            or self._reset_active
        ):
            return
        world, err, _detail = self._adapter_get_world(timeout=0.5)
        now = time.monotonic()
        paused = bool(
            self._sim_status_cache is not None and getattr(self._sim_status_cache, "paused", False)
        )
        if err or world is None or not bool(world.success) or not bool(world.available):
            # Даже при недоступном чтении мира известное отсутствие
            # подтверждения по свободным телам должно достигать порога.
            stale_missing: set[str] = set()
            if not paused:
                for object_id, entry in self._objects.items():
                    if not self._is_dynamic_free_entry(entry):
                        continue
                    last_seen = self._observation_last_seen.get(object_id)
                    if last_seen is None:
                        self._observation_last_seen[object_id] = now
                    elif now - float(last_seen) > self._observation_stale_timeout:
                        stale_missing.add(object_id)
            if stale_missing:
                self._observation_stale_ids |= stale_missing
            if self._observation_stale_ids:
                ids_text = ", ".join(sorted(self._observation_stale_ids))
                message = (
                    "Потеряно достоверное наблюдение свободных тел Gazebo дольше "
                    f"{self._observation_stale_timeout:.1f} с: {ids_text}."
                )
                if self._consistent or not self._resync_needed:
                    self._consistent = False
                    self._stale = True
                    self._code = SceneErrorCode.OBJECT_OBSERVATION_STALE
                    self._message = message
                    self._resync_needed = True
                    self._resync_reason = "observations"
                    self._resync_not_before = now + 0.2
                    self._publish_outputs_locked()
            return
        self._store_world_response_locked(world)
        if not self._accept_observation_seq_locked(world):
            return
        observed = self._parse_observed_objects(world)
        changed_entries = {
            key: obj_utils.copy_entry(value) for key, value in self._objects.items()
        }
        changed_ids: list[str] = []
        new_stale: set[str] = set()
        fresh_observed_ids: set[str] = set()
        for object_id, entry in self._objects.items():
            if not self._is_dynamic_free_entry(entry):
                continue
            msg = observed.get(object_id)
            if msg is None:
                # На паузе физика и поток наблюдений не обязаны обновляться:
                # срок потери данных не накапливается и не объявляет тело
                # пропавшим; после возобновления нужна свежая выборка.
                if paused:
                    self._observation_last_seen[object_id] = now
                    continue
                if object_id not in self._observation_last_seen:
                    self._observation_last_seen[object_id] = now
                elif now - float(self._observation_last_seen[object_id]) > self._observation_stale_timeout:
                    new_stale.add(object_id)
                continue
            obs_entity = int(msg.get("gazebo_entity_id", 0) or 0)
            known_entity = int(entry.get("gazebo_entity_id", 0) or entry.get("gazebo_entity_id", 0) or 0)
            if known_entity > 0 and obs_entity > 0 and obs_entity != known_entity:
                # Сообщение прежней сущности с тем же логическим id отброшено.
                continue
            fresh_observed_ids.add(object_id)
            self._observation_last_seen[object_id] = now
            stamp = tuple(msg["stamp"])
            last_stamp = self._observation_last_stamp.get(object_id)
            if last_stamp is not None and stamp < last_stamp:
                continue
            self._observation_last_stamp[object_id] = stamp
            pose = list(msg["pose"])
            if obs_entity > 0 and known_entity == 0:
                changed_entries[object_id]["gazebo_entity_id"] = obs_entity
            if not geo.pose_close(pose, entry["pose"], 1e-3, 1e-2):
                updated = changed_entries[object_id]
                updated["pose"] = pose
                updated["stamp"] = stamp
                if obs_entity > 0 and known_entity == 0:
                    updated["gazebo_entity_id"] = obs_entity
                changed_entries[object_id] = updated
                changed_ids.append(object_id)
        if fresh_observed_ids:
            self._observation_stale_ids -= fresh_observed_ids
        if new_stale:
            self._observation_stale_ids |= new_stale
        if self._observation_stale_ids:
            ids_text = ", ".join(sorted(self._observation_stale_ids))
            message = (
                "Потеряно достоверное наблюдение свободных тел Gazebo дольше "
                f"{self._observation_stale_timeout:.1f} с: {ids_text}."
            )
            if self._consistent or not self._resync_needed:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.OBJECT_OBSERVATION_STALE
                self._message = message
                self._resync_needed = True
                self._resync_reason = "observations"
                self._resync_not_before = now + 0.2
                self._publish_outputs_locked()
            return
        if self._observation_stale_ids == set() and self._resync_needed and self._resync_reason == "observations":
            # Наблюдение восстановлено: полная сверка выполнится в обслуживании.
            self._resync_not_before = now
            return
        if not changed_ids or not self._consistent or self._resync_needed:
            return
        # Объединяем промежуточные наблюдения и подтверждаем последнюю позу.
        all_ids = set(self._managed_ever_ids) | set(self._objects.keys()) | set(changed_entries.keys())
        ok, code, detail = self._apply_and_confirm_locked(
            changed_entries, all_ids, include_builtin=self._simulation
        )
        if not ok:
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.SCENE_INCONSISTENT
            self._message = (
                "Не удалось согласовать фактическую позу свободного тела с MoveIt: "
                + (detail or code)
                + ". Сцена заблокирована до полной сверки."
            )
            self._resync_needed = True
            self._resync_reason = "reconcile"
            self._resync_not_before = now + 0.2
            self._publish_outputs_locked()
            return
        # Повторное чтение гарантирует, что за время подтверждения не пришла
        # следующая значимо другая поза (поздняя выборка не откроет допуск по A).
        world_after, err_after, _detail_after = self._adapter_get_world(timeout=0.5)
        if err_after or world_after is None or not bool(world_after.success):
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.SCENE_SYNCING
            self._message = (
                "Поза свободного тела изменилась или недоступна во время подтверждения; "
                "требуется повторная сверка."
            )
            self._resync_needed = True
            self._resync_reason = "reconcile"
            self._resync_not_before = now + 0.2
            self._publish_outputs_locked()
            return
        if not self._accept_observation_seq_locked(world_after):
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.SCENE_SYNCING
            self._message = (
                "Пришла устаревшая выборка наблюдений во время подтверждения позы; "
                "требуется повторная сверка."
            )
            self._resync_needed = True
            self._resync_reason = "reconcile"
            self._resync_not_before = now + 0.05
            self._publish_outputs_locked()
            return
        observed_after = self._parse_observed_objects(world_after)
        for object_id in changed_ids:
            msg = observed_after.get(object_id)
            if msg is None or not geo.pose_close(
                msg["pose"], changed_entries[object_id]["pose"], 1e-3, 1e-2
            ):
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.SCENE_SYNCING
                self._message = (
                    f"Поза свободного тела '{object_id}' изменилась во время подтверждения "
                    "в MoveIt; допуск не открыт до сверки последней выборки."
                )
                self._resync_needed = True
                self._resync_reason = "reconcile"
                self._resync_not_before = now + 0.05
                self._publish_outputs_locked()
                return
        next_revision = self._next_revision_locked()
        if next_revision is None:
            self._mark_inconsistent_locked(
                SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                "Диапазон ревизий сцены исчерпан: обновление позы невозможно.",
                resync_reason="reconcile",
            )
            return
        self._objects = changed_entries
        self._revision = next_revision
        self._consistent = True
        self._stale = False
        self._code = SceneErrorCode.OK
        self._message = (
            "Фактические позы свободных тел синхронизированы из Gazebo: "
            + ", ".join(sorted(changed_ids))
        )
        self._mark_observation_baseline_locked(self._objects, now)
        self._publish_outputs_locked()

    @staticmethod
    def _confirmed_state_equal_for_revision(old: dict, new: dict) -> bool:
        """Сравнивает состояние объектов без позы/метки для прикреплённого тела.

        Движение инструмента с неизменным относительным креплением меняет
        мировую позу и метку SceneObject, но не ревизию сцены.
        """
        if obj_utils.entries_equal(old, new):
            return True
        if not (bool(old.get("attached", False)) and bool(new.get("attached", False))):
            return False
        left = obj_utils.copy_entry(old)
        right = obj_utils.copy_entry(new)
        left["pose"] = geo.identity_pose()
        right["pose"] = geo.identity_pose()
        left["stamp"] = (0, 0)
        right["stamp"] = (0, 0)
        left.pop("gazebo_entity_id", None)
        right.pop("gazebo_entity_id", None)
        left.pop("gazebo_name", None)
        right.pop("gazebo_name", None)
        return obj_utils.entries_equal(left, right)

    def _full_reconcile_locked(self, reason: str) -> bool:
        """Полная сверка реестра, адаптера Gazebo и MoveIt Planning Scene."""
        if self._simulation and self._bridge_state == "lost":
            self._resync_not_before = time.monotonic() + 0.5
            return False
        world = None
        if self._simulation:
            world, err, detail = self._adapter_get_world(timeout=1.0)
            if err or world is None or not bool(world.success) or not bool(world.available):
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.ADAPTER_UNAVAILABLE
                self._message = (
                    "Адаптер Gazebo недоступен для сверки сцены: "
                    + (str(world.message) if world is not None and world.message else detail or "нет ответа")
                )
                self._resync_not_before = time.monotonic() + 0.5
                self._publish_outputs_locked()
                return False
            self._store_world_response_locked(world)
            if not self._accept_observation_seq_locked(world):
                self._resync_not_before = time.monotonic() + 0.1
                return False

        now = time.monotonic()
        if reason == "reset":
            desired, code, message = self._build_profile_entries_locked()
            if desired is None:
                self._consistent = False
                self._stale = True
                self._code = code
                self._message = f"Не удалось восстановить профиль сцены после сброса: {message}"
                self._resync_not_before = now + 0.5
                self._publish_outputs_locked()
                return False
        else:
            desired = {key: obj_utils.copy_entry(value) for key, value in self._objects.items()}
            for object_id, entry in list(desired.items()):
                if bool(entry.get("attached", False)):
                    refreshed = self._refresh_attached_entry_from_tf_locked(entry)
                    if refreshed is None:
                        self._resync_not_before = time.monotonic() + 0.2
                        return False
                    desired[object_id] = refreshed
            if world is not None:
                observed = self._parse_observed_objects(world)
                for object_id, entry in desired.items():
                    if not self._is_dynamic_free_entry(entry):
                        continue
                    msg = observed.get(object_id)
                    if msg is None:
                        continue
                    obs_entity = int(msg.get("gazebo_entity_id", 0) or 0)
                    known_entity = int(entry.get("gazebo_entity_id", 0) or 0)
                    if known_entity > 0 and obs_entity > 0 and obs_entity != known_entity:
                        continue
                    entry["pose"] = list(msg["pose"])
                    entry["stamp"] = tuple(msg["stamp"])
                    if obs_entity > 0:
                        entry["gazebo_entity_id"] = obs_entity
                    self._observation_last_seen[object_id] = now
                    self._observation_last_stamp[object_id] = tuple(msg["stamp"])
                    self._observation_stale_ids.discard(object_id)

        if reason != "reset":
            missing_observations = self._missing_observation_ids_locked(desired)
            if missing_observations:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.OBJECT_OBSERVATION_STALE
                self._message = (
                    "Потеряно достоверное наблюдение свободных тел Gazebo дольше "
                    f"{self._observation_stale_timeout:.1f} с: "
                    + ", ".join(missing_observations)
                    + "."
                )
                self._resync_needed = True
                self._resync_reason = "observations"
                self._resync_not_before = time.monotonic() + 0.2
                self._publish_outputs_locked()
                return False

        final_entries: dict[str, dict] = {key: obj_utils.copy_entry(value) for key, value in desired.items()}
        if self._simulation:
            adapter_objects = self._adapter_get_objects_locked()
            if adapter_objects is None:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.ADAPTER_UNAVAILABLE
                self._message = "Не удалось получить объекты адаптера Gazebo для сверки сцены."
                self._resync_not_before = now + 0.5
                self._publish_outputs_locked()
                return False
            for object_id in sorted(set(adapter_objects.keys()) - set(final_entries.keys())):
                previous = desired.get(object_id) or self._objects.get(object_id)
                current_msg = adapter_objects[object_id]
                current_entry = dict(previous or {"id": object_id, "shape": "box", "dimensions": [0.01, 0.01, 0.01], "pose": geo.identity_pose()})
                current_entry = self._merge_adapter_object(current_entry, current_msg)
                request = self._adapter_command_request("delete", current_entry, current_entry)
                response, err, detail = self._adapter_command(request)
                if err or response is None or not bool(response.success):
                    self._consistent = False
                    self._stale = True
                    self._code = SceneErrorCode.ADAPTER_COMMAND_FAILED
                    self._message = (
                        f"Не удалось удалить лишний объект '{object_id}' в Gazebo при сверке: "
                        + (str(response.message) if response is not None and response.message else detail)
                    )
                    self._resync_not_before = now + 0.5
                    self._publish_outputs_locked()
                    return False
            for object_id in sorted(final_entries):
                target = obj_utils.copy_entry(final_entries[object_id])
                if object_id in adapter_objects:
                    current = self._merge_adapter_object(target, adapter_objects[object_id])
                    operation = "update"
                    previous = current
                else:
                    operation = "spawn"
                    previous = None
                request = self._adapter_command_request(operation, target, previous)
                response, err, detail = self._adapter_command(request)
                if err or response is None or not bool(response.success):
                    self._consistent = False
                    self._stale = True
                    self._code = (
                        str(response.code)
                        if response is not None and response.code
                        else SceneErrorCode.ADAPTER_COMMAND_FAILED
                    )
                    self._message = (
                        f"Не удалось согласовать объект '{object_id}' с Gazebo: "
                        + (str(response.message) if response is not None and response.message else detail)
                    )
                    self._resync_not_before = now + 0.5
                    self._publish_outputs_locked()
                    return False
                final_entries[object_id] = self._merge_adapter_object(target, response.object)
            adapter_after = self._adapter_get_objects_locked()
            if adapter_after is None:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.ADAPTER_CONFIRMATION_FAILED
                self._message = (
                    "Не удалось повторно прочитать объекты адаптера Gazebo "
                    "для подтверждения сверки сцены."
                )
                self._resync_not_before = now + 0.5
                self._publish_outputs_locked()
                return False
            extra_after = sorted(set(adapter_after.keys()) - set(final_entries.keys()))
            if extra_after:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.ADAPTER_CONFIRMATION_FAILED
                self._message = (
                    "После сверки в Gazebo сохранились лишние объекты: "
                    + ", ".join(extra_after)
                )
                self._resync_not_before = now + 0.5
                self._publish_outputs_locked()
                return False
            for object_id in sorted(final_entries):
                if not self._adapter_object_matches_entry(
                    final_entries[object_id], adapter_after.get(object_id)
                ):
                    self._consistent = False
                    self._stale = True
                    self._code = SceneErrorCode.ADAPTER_CONFIRMATION_FAILED
                    self._message = (
                        f"Адаптер Gazebo не подтвердил состояние объекта '{object_id}' "
                        "после сверки сцены."
                    )
                    self._resync_not_before = now + 0.5
                    self._publish_outputs_locked()
                    return False

        all_ids = set(self._managed_ever_ids) | set(self._objects.keys()) | set(final_entries.keys())
        ok, code, detail = self._apply_and_confirm_locked(
            final_entries, all_ids, include_builtin=self._simulation
        )
        if not ok:
            self._consistent = False
            self._stale = True
            self._code = code
            self._message = f"Не удалось согласовать Planning Scene при сверке: {detail}"
            self._resync_not_before = now + 0.5
            self._publish_outputs_locked()
            return False

        if (
            self._simulation
            and not self._recovering
            and self._controllers_ready is False
        ):
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.CONTROLLER_UNAVAILABLE
            self._message = (
                "Контроллеры привода не активны: сцена не допускается к планированию "
                "и исполнению до подтверждения готовности контроллеров."
            )
            self._resync_not_before = time.monotonic() + 0.5
            self._publish_outputs_locked()
            return False

        # До открытия допуска после сброса перепроверяем готовность всех
        # зависимостей: контроллеры, свежие суставы и TF кадра планирования.
        if reason == "reset" and self._recovering:
            blockers = self._recovery_blockers_locked()
            if blockers:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.WORLD_RESET
                self._message = (
                    "Восстановление после сброса мира ещё не завершено: "
                    + "; ".join(blockers)
                )
                self._resync_not_before = time.monotonic() + 0.1
                self._publish_outputs_locked()
                return False
        if reason != "reset":
            missing = self._missing_observation_ids_locked(final_entries)
            if missing:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.OBJECT_OBSERVATION_STALE
                self._message = (
                    "Сверка не подтверждает наблюдение свободных тел: "
                    + ", ".join(missing)
                )
                self._resync_reason = "observations"
                self._resync_not_before = time.monotonic() + 0.2
                self._publish_outputs_locked()
                return False

        state_changed = set(final_entries.keys()) != set(self._objects.keys()) or any(
            not self._confirmed_state_equal_for_revision(
                self._objects[object_id], final_entries[object_id]
            )
            for object_id in final_entries
            if object_id in self._objects
        )
        # Сверка после отката без изменения подтверждённого состояния не
        # увеличивает ревизию; восстановление моста/сброса и фактические
        # изменения состояния — увеличивают.
        need_bump = state_changed or reason in ("reset", "bridge")
        if need_bump:
            next_revision = self._next_revision_locked()
            if next_revision is None:
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.SCENE_REVISION_EXHAUSTED
                self._message = "Диапазон ревизий сцены исчерпан: согласование невозможно."
                self._publish_outputs_locked()
                return False
            self._revision = next_revision
        self._objects = final_entries
        self._managed_ever_ids |= set(final_entries.keys())
        if (
            reason != "reset"
            and time.monotonic() < float(self._late_write_guard_until or 0.0)
        ):
            # После потери ответа адаптера нельзя объявлять готовность до
            # истечения окна возможного завершения уже отправленной команды.
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.SCENE_INCONSISTENT
            self._message = (
                "Ожидается завершение запоздалой команды адаптера Gazebo: "
                "допуск сцены закрыт до повторной полной сверки."
            )
            self._resync_needed = True
            self._resync_reason = "reconcile"
            self._resync_not_before = time.monotonic() + 0.2
            self._publish_outputs_locked()
            return False
        self._late_write_guard_until = 0.0
        self._consistent = True
        self._stale = False
        self._initialized = True
        if self._simulation:
            self._bridge_state = "connected"
        self._code = SceneErrorCode.OK
        if reason == "reset":
            self._message = (
                f"Сцена восстановлена после сброса мира: загружено объектов {len(self._objects)}."
            )
        elif reason == "bridge":
            self._message = "Сцена согласована после восстановления моста."
        else:
            self._message = "Сцена согласована после восстановления."
        self._resync_needed = False
        self._resync_reason = ""
        if self._recovering:
            self._recovering = False
            self._recovery_timeout_reported = False
            self._recovery_started_mono = 0.0
        self._observation_stale_ids = {
            object_id for object_id in self._observation_stale_ids if object_id not in final_entries
        }
        self._mark_observation_baseline_locked(self._objects, time.monotonic())
        self._publish_outputs_locked()
        self.get_logger().info(self._message)
        return True

    # ------------------------------------------------------------------
    # Периодическое обслуживание
    # ------------------------------------------------------------------

    def _maintenance(self) -> None:
        """Выполняет инициализацию, сверку, синхронизацию захватов и сцены RViz."""
        if not self._maintenance_guard.acquire(blocking=False):
            return
        try:
            with self._lock:
                if self._config_error is not None or self._epoch_store_error is not None:
                    return
                if not self._initialized:
                    if not self._init_failed:
                        self._try_initialize_locked()
                    return
                if (
                    self._simulation
                    and not self._recovering
                    and not self._reset_active
                    and self._consistent
                    and not self._resync_needed
                ):
                    self._poll_dynamic_observations_locked()
                if self._resync_needed and time.monotonic() >= self._resync_not_before:
                    if self._recovering:
                        blockers = self._recovery_blockers_locked()
                        if blockers:
                            elapsed = time.monotonic() - self._recovery_started_mono
                            message = (
                                "Восстановление после сброса мира ожидает: "
                                + "; ".join(blockers)
                            )
                            if elapsed > self._initialization_timeout:
                                code = SceneErrorCode.SCENE_INIT_TIMEOUT
                                message = (
                                    "Таймаут восстановления после сброса мира: не готовы "
                                    + "; ".join(blockers)
                                    + "."
                                )
                            else:
                                code = SceneErrorCode.WORLD_RESET
                            changed = (
                                self._code != code
                                or self._message != message
                                or self._consistent
                                or not self._stale
                            )
                            self._consistent = False
                            self._stale = True
                            if changed:
                                self._code = code
                                self._message = message
                                if code == SceneErrorCode.SCENE_INIT_TIMEOUT:
                                    self._recovery_timeout_reported = True
                                    self.get_logger().error(
                                        f"Восстановление после сброса мира остановлено по таймауту "
                                        f"[{code}]: {message}"
                                    )
                                self._publish_outputs_locked()
                            self._resync_not_before = time.monotonic() + 0.1
                        else:
                            self._full_reconcile_locked("reset")
                    else:
                        self._full_reconcile_locked(self._resync_reason or "bridge")
                self._sync_attached_locked()
                self._refresh_monitored_scene_locked()
        finally:
            self._maintenance_guard.release()

    def _refresh_attached_entry_from_tf_locked(
        self, entry: dict
    ) -> dict | None:
        """Возвращает копию прикреплённого объекта с актуальной позой и меткой TF."""
        object_id = str(entry.get("id", ""))
        link_name = str(entry.get("link_name", ""))
        lookup = self._lookup_link_pose_with_stamp(link_name, timeout=0.0)
        if lookup is None:
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.TF_UNAVAILABLE
            self._message = (
                f"Не удалось получить свежее преобразование TF ссылки '{link_name}' "
                f"для прикреплённого объекта '{object_id}': отпускание и зависимые "
                "операции заблокированы до подтверждения TF."
            )
            self._resync_needed = True
            self._resync_reason = "reconcile"
            self._resync_not_before = time.monotonic() + 0.2
            self._publish_outputs_locked()
            return None
        link_pose, tf_stamp = lookup
        updated = obj_utils.copy_entry(entry)
        updated["pose"] = geo.pose_compose(
            link_pose, entry.get("relative_pose", geo.identity_pose())
        )
        # Метка наблюдения отражает именно использованное преобразование TF,
        # а не время публикации снимка.
        updated["stamp"] = (int(tf_stamp[0]), int(tf_stamp[1]))
        return updated

    def _sync_attached_locked(self) -> None:
        """Подводит сущности Gazebo и снимок прикреплённых объектов к инструменту."""
        if (
            not self._simulation
            or not self._initialized
            or self._recovering
            or self._reset_active
        ):
            return
        for object_id, entry in list(self._objects.items()):
            if not bool(entry.get("attached", False)):
                continue
            updated = self._refresh_attached_entry_from_tf_locked(entry)
            if updated is None:
                return
            last = self._attached_last_sync.get(object_id)
            if last is not None:
                last_pose, last_stamp = last
                if geo.pose_close(last_pose, updated["pose"], 1e-3, 1e-2) and tuple(
                    last_stamp
                ) == tuple(updated["stamp"]):
                    # Сверяем также сам снимок реестра на случай ручной правки.
                    if geo.pose_close(
                        entry.get("pose", geo.identity_pose()),
                        updated["pose"],
                        1e-3,
                        1e-2,
                    ) and tuple(entry.get("stamp", (0, 0))) == tuple(updated["stamp"]):
                        continue
            current = obj_utils.copy_entry(updated)
            request = self._adapter_command_request("set_pose", current, entry)
            response, err, detail = self._adapter_command(
                request, timeout=max(1.0, min(self._adapter_command_timeout, 3.0))
            )
            if err or response is None or not bool(response.success):
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.BRIDGE_LOST
                self._message = (
                    f"Не удалось синхронизировать прикреплённый объект '{object_id}' с инструментом: "
                    + (str(response.message) if response is not None and response.message else detail)
                )
                self._resync_needed = True
                self._resync_reason = "bridge"
                self._resync_not_before = time.monotonic() + 0.5
                self._publish_outputs_locked()
                return
            merged = self._merge_adapter_object(current, response.object)
            # Фактическая поза прикреплённой детали определяется TF инструмента;
            # метка наблюдения остаётся меткой использованного преобразования.
            merged["pose"] = list(updated["pose"])
            merged["stamp"] = tuple(updated["stamp"])
            self._objects[object_id] = merged
            self._attached_last_sync[object_id] = (
                list(updated["pose"]),
                tuple(updated["stamp"]),
            )
            # Поза закреплённого объекта меняется вместе с инструментом;
            # публикуем свежий снимок без увеличения ревизии сцены.
            self._publish_outputs_locked()

    def _refresh_monitored_scene_locked(self) -> None:
        """Публикует полный мир Planning Scene для поздно подключённого RViz."""
        if not self._initialized or not self._consistent:
            return
        try:
            subscribers = int(self.count_subscribers("/monitored_planning_scene"))
            world_subscribers = int(self.count_subscribers("/planning_scene_world"))
        except Exception:
            return
        if (
            subscribers != self._monitored_scene_subscribers
            or world_subscribers != self._planning_world_subscribers
        ):
            self._monitored_scene_subscribers = subscribers
            self._planning_world_subscribers = world_subscribers
            if subscribers > 0 or world_subscribers > 0:
                self._monitored_scene_publish_pending = True
        if not self._monitored_scene_publish_pending or (
            subscribers <= 0 and world_subscribers <= 0
        ):
            return
        scene, err, _detail = self._planning_scene_get(
            timeout=max(0.3, min(1.5, self._service_timeout))
        )
        if err or scene is None:
            return
        # Не публикуем в /planning_scene_world снимок, не совпадающий с
        # подтверждённым реестром: пустой или чужой снимок затёр бы сцену MoveIt.
        all_ids = set(self._managed_ever_ids) | set(self._objects.keys())
        ok, detail = self._confirm_scene(
            scene, self._objects, all_ids, include_builtin=self._simulation
        )
        if not ok:
            self._consistent = False
            self._stale = True
            self._code = SceneErrorCode.SCENE_INCONSISTENT
            self._message = (
                f"Planning Scene MoveIt разошлась с реестром сцены: {detail}. "
                "Требуется сверка."
            )
            self._resync_needed = True
            if self._resync_reason != "reset":
                self._resync_reason = "reconcile"
            self._resync_not_before = time.monotonic() + 0.05
            self._monitored_scene_publish_pending = False
            self._publish_outputs_locked()
            return
        self._planning_scene_world_pub.publish(scene.world)
        self._monitored_scene_publish_pending = False

    # ------------------------------------------------------------------
    # Валидация объектов
    # ------------------------------------------------------------------

    def _validate_shape_dimensions(
        self, shape: str, dims_msg
    ) -> tuple[list[float] | None, str, str]:
        """Проверяет форму и размеры объекта."""
        normalized_shape = str(shape or "").strip().lower()
        if normalized_shape not in geo.SHAPES:
            return (
                None,
                SceneErrorCode.INVALID_SHAPE,
                f"Неизвестная форма объекта '{shape}'; доступно: box, cylinder, sphere.",
            )
        try:
            dimensions = geo.normalize_dimensions(
                normalized_shape,
                [
                    float(dims_msg.x),
                    float(dims_msg.y),
                    float(dims_msg.z),
                ],
            )
        except (ValueError, TypeError) as exc:
            return None, SceneErrorCode.INVALID_DIMENSIONS, str(exc)
        return dimensions, SceneErrorCode.OK, ""

    def _make_entry_from_request_locked(
        self,
        object_msg: SceneObject,
        *,
        object_id: str,
        base_entry: dict | None = None,
    ) -> tuple[dict | None, str, str]:
        """Проверяет полное описание объекта и преобразует позу в world."""
        object_id = str(object_id or "").strip()
        if not object_id:
            return (
                None,
                SceneErrorCode.INVALID_OBJECT_ID,
                "Идентификатор объекта не может быть пустым.",
            )
        if object_id in self._reserved_ids:
            return (
                None,
                SceneErrorCode.RESERVED_OBJECT_ID,
                f"Идентификатор '{object_id}' зарезервирован за встроенным объектом мира.",
            )
        shape = str(object_msg.shape or "").strip().lower()
        dimensions, code, message = self._validate_shape_dimensions(
            shape, object_msg.dimensions
        )
        if dimensions is None:
            return None, code, message
        try:
            local_pose = obj_utils.pose_msg_to_list(object_msg.pose)
        except ValueError as exc:
            return None, SceneErrorCode.INVALID_POSE, f"Некорректная поза объекта: {exc}"
        frame_id = str(object_msg.frame_id or "").strip() or self._planning_frame
        try:
            stamp = obj_utils.stamp_from_msg(object_msg.stamp)
        except ValueError as exc:
            return None, SceneErrorCode.INVALID_POSE, f"Некорректная метка времени позы: {exc}"
        try:
            world_pose, applied_stamp = self._resolve_pose(frame_id, stamp, local_pose)
        except LookupError as exc:
            return None, SceneErrorCode.TF_UNAVAILABLE, str(exc)
        previous = base_entry or {}
        entry = {
            "id": object_id,
            "gazebo_name": str(previous.get("gazebo_name", "") or ""),
            "gazebo_entity_id": int(previous.get("gazebo_entity_id", 0) or 0),
            "shape": shape,
            "dimensions": list(dimensions),
            "pose": world_pose,
            "frame_id": self._planning_frame,
            "stamp": applied_stamp,
            "is_static": bool(object_msg.is_static),
            "collision_enabled": bool(object_msg.collision_enabled),
            "attached": False,
            "link_name": "",
            "relative_pose": geo.identity_pose(),
        }
        return entry, SceneErrorCode.OK, ""

    def _apply_partial_update_locked(
        self,
        old_entry: dict,
        object_msg: SceneObject,
        mask: list[str],
    ) -> tuple[dict | None, str, str]:
        """Применяет маску полей к существующему объекту без сброса остальных."""
        for field_name in mask:
            if field_name == "id":
                return (
                    None,
                    SceneErrorCode.INVALID_OBJECT_ID,
                    "Идентификатор объекта 'id' недоступен для изменения.",
                )
            if field_name not in _MUTABLE_MASK_FIELDS:
                return (
                    None,
                    SceneErrorCode.INVALID_OBJECT,
                    f"Неизвестное поле маски обновления: '{field_name}'.",
                )
        if ("frame_id" in mask or "stamp" in mask) and "pose" not in mask:
            return (
                None,
                SceneErrorCode.INVALID_OBJECT,
                "Поля frame_id и stamp изменяются только вместе с полем pose.",
            )
        entry = obj_utils.copy_entry(old_entry)
        effective_shape = str(entry["shape"])
        if "shape" in mask:
            new_shape = str(object_msg.shape or "").strip().lower()
            if new_shape not in geo.SHAPES:
                return (
                    None,
                    SceneErrorCode.INVALID_SHAPE,
                    f"Неизвестная форма объекта '{object_msg.shape}'; доступно: box, cylinder, sphere.",
                )
            effective_shape = new_shape
            entry["shape"] = new_shape
        if "dimensions" in mask:
            dimensions, code, message = self._validate_shape_dimensions(
                effective_shape, object_msg.dimensions
            )
            if dimensions is None:
                return None, code, message
            entry["dimensions"] = dimensions
        elif "shape" in mask:
            try:
                entry["dimensions"] = geo.normalize_dimensions(
                    effective_shape, list(entry["dimensions"])
                )
            except ValueError as exc:
                return None, SceneErrorCode.INVALID_DIMENSIONS, str(exc)
        if "pose" in mask:
            try:
                local_pose = obj_utils.pose_msg_to_list(object_msg.pose)
            except ValueError as exc:
                return (
                    None,
                    SceneErrorCode.INVALID_POSE,
                    f"Некорректная поза объекта: {exc}",
                )
            frame_id = str(object_msg.frame_id or "").strip() or self._planning_frame
            try:
                stamp = obj_utils.stamp_from_msg(object_msg.stamp)
            except ValueError as exc:
                return (
                    None,
                    SceneErrorCode.INVALID_POSE,
                    f"Некорректная метка времени позы: {exc}",
                )
            try:
                world_pose, applied_stamp = self._resolve_pose(frame_id, stamp, local_pose)
            except LookupError as exc:
                return None, SceneErrorCode.TF_UNAVAILABLE, str(exc)
            entry["pose"] = world_pose
            entry["stamp"] = applied_stamp
            entry["frame_id"] = self._planning_frame
        if "is_static" in mask:
            entry["is_static"] = bool(object_msg.is_static)
        if "collision_enabled" in mask:
            entry["collision_enabled"] = bool(object_msg.collision_enabled)
        return entry, SceneErrorCode.OK, ""

    # ------------------------------------------------------------------
    # Транзакционные изменения и откат
    # ------------------------------------------------------------------

    def _adapter_object_matches_entry(self, entry: dict, msg) -> bool:
        """Проверяет подтверждённое адаптером описание относительно реестра."""
        if msg is None:
            return False
        if str(getattr(msg, "id", "")) != str(entry.get("id", "")):
            return False
        if str(getattr(msg, "shape", "")) != str(entry.get("shape", "")):
            return False
        if bool(getattr(msg, "is_static", True)) != bool(entry.get("is_static", True)):
            return False
        if bool(getattr(msg, "collision_enabled", True)) != bool(
            entry.get("collision_enabled", True)
        ):
            return False
        dims_msg = getattr(msg, "dimensions", None)
        dims = [
            float(getattr(dims_msg, "x", 0.0)),
            float(getattr(dims_msg, "y", 0.0)),
            float(getattr(dims_msg, "z", 0.0)),
        ]
        expected_dims = list(entry.get("dimensions", []))
        if len(expected_dims) != 3 or any(
            abs(a - float(b)) > 1e-6 for a, b in zip(dims, expected_dims)
        ):
            return False
        if self._is_dynamic_free_entry(entry):
            # Свободное тело под гравитацией может уже сместиться между
            # подтверждением команды и повторным чтением снимка.
            return True
        try:
            pose = obj_utils.pose_msg_to_list(msg.pose)
        except ValueError:
            return False
        return geo.pose_close(
            pose, entry.get("pose", geo.identity_pose()), 1e-3, 1e-2
        )

    def _adapter_rollback_locked(
        self,
        operation: str,
        old_entry: dict | None,
        new_entry: dict | None,
    ) -> bool:
        """Пытается вернуть адаптер Gazebo к предыдущему состоянию."""
        if not self._simulation:
            return True
        adapter_objects = self._adapter_get_objects_locked()
        if adapter_objects is None:
            return False
        if operation == "create":
            object_id = new_entry["id"]
            if object_id not in adapter_objects:
                return True
            target = self._merge_adapter_object(new_entry, adapter_objects[object_id])
            request = self._adapter_command_request("delete", target, target)
            response, err, _detail = self._adapter_command(request)
            if err or response is None or not bool(response.success):
                return False
            check = self._adapter_get_objects_locked()
            return check is not None and object_id not in check
        if operation == "delete":
            object_id = old_entry["id"]
            if object_id in adapter_objects:
                current = self._merge_adapter_object(old_entry, adapter_objects[object_id])
                if obj_utils.entries_equal(current, old_entry):
                    return True
            request = self._adapter_command_request("spawn", old_entry, None)
            response, err, _detail = self._adapter_command(request)
            if err or response is None or not bool(response.success):
                return False
            check = self._adapter_get_objects_locked()
            if check is None or object_id not in check:
                return False
            return self._adapter_object_matches_entry(old_entry, check[object_id])
        # Обновление или замена существующего объекта
        object_id = new_entry["id"]
        current_msg = adapter_objects.get(object_id)
        if current_msg is not None and self._adapter_object_matches_entry(
            old_entry, current_msg
        ):
            return True
        restore_entry = obj_utils.copy_entry(old_entry)
        if self._is_dynamic_free_entry(old_entry) and current_msg is not None:
            # Свободное тело могло физически сместиться: откат возвращает
            # геометрию и свойства, сохраняя фактическую текущую позу.
            try:
                restore_entry["pose"] = obj_utils.pose_msg_to_list(current_msg.pose)
            except ValueError:
                pass
        request = self._adapter_command_request("update", restore_entry, new_entry)
        response, err, _detail = self._adapter_command(request)
        if err or response is None or not bool(response.success):
            return False
        check = self._adapter_get_objects_locked()
        if check is None or object_id not in check:
            return False
        return self._adapter_object_matches_entry(old_entry, check[object_id])

    def _commit_change_locked(
        self,
        operation: str,
        old_entry: dict | None,
        new_entry: dict | None,
    ) -> tuple[bool, str, str, dict | None]:
        """Сериализует изменение сцены с закрытием планирования, сверкой и откатом."""
        if self._next_revision_locked() is None:
            return (
                False,
                SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                "Диапазон ревизий сцены исчерпан: изменение отклонено без побочных эффектов.",
                None,
            )
        previous_state = (
            self._code,
            self._message,
            self._consistent,
            self._stale,
        )
        previous_registry = {k: obj_utils.copy_entry(v) for k, v in self._objects.items()}
        target_registry = {k: obj_utils.copy_entry(v) for k, v in previous_registry.items()}
        if operation in ("create", "replace", "update"):
            target_registry[new_entry["id"]] = obj_utils.copy_entry(new_entry)
        else:
            target_registry.pop(old_entry["id"], None)

        # Закрываем допуск новых планов и исполнения на время записи.
        self._consistent = False
        self._stale = True
        self._code = SceneErrorCode.SCENE_SYNCING
        self._message = "Применяется изменение сцены: планирование и исполнение временно заблокированы."
        self._publish_outputs_locked()

        adapter_changed = False
        if self._simulation:
            if operation == "create":
                request = self._adapter_command_request("spawn", new_entry, None)
            elif operation == "delete":
                request = self._adapter_command_request("delete", old_entry, old_entry)
            else:
                request = self._adapter_command_request("update", new_entry, old_entry)
            response, err, detail = self._adapter_command(request)
            if err or response is None or not bool(response.success):
                code = (
                    str(response.code)
                    if response is not None and response.code
                    else SceneErrorCode.ADAPTER_COMMAND_FAILED
                )
                message = (
                    str(response.message)
                    if response is not None and response.message
                    else f"Адаптер Gazebo отклонил операцию '{operation}': {detail or err}"
                )
                uncertain = bool(err) or response is None
                rollback_ok = self._adapter_rollback_locked(operation, old_entry, new_entry)
                if rollback_ok and not uncertain:
                    self._code, self._message, self._consistent, self._stale = previous_state
                    self._publish_outputs_locked()
                    return False, code, message, None
                if rollback_ok and uncertain:
                    # Ответ мог потеряться уже после фактической записи:
                    # до отложенной полной сверки подтверждаем состояние
                    # сцены как несогласованное и не допускаем новые команды.
                    self._objects = previous_registry
                    self._managed_ever_ids.add(new_entry["id"] if new_entry is not None else old_entry["id"])
                    self._mark_inconsistent_locked(
                        SceneErrorCode.SCENE_INCONSISTENT,
                        f"{message}; результат операции не подтверждён из-за потери ответа "
                        "адаптера, требуется полная сверка сцены.",
                        resync_reason="reconcile",
                    )
                    self._late_write_guard_until = time.monotonic() + max(
                        1.5, min(self._adapter_command_timeout, 8.0) + 0.5
                    )
                    self._resync_not_before = time.monotonic() + 0.2
                    return False, SceneErrorCode.SCENE_INCONSISTENT, self._message, None
                self._objects = previous_registry
                self._managed_ever_ids.add(new_entry["id"] if new_entry is not None else old_entry["id"])
                self._mark_inconsistent_locked(
                    SceneErrorCode.SCENE_INCONSISTENT,
                    f"{message}; откат адаптера Gazebo не подтверждён, требуется сверка сцены.",
                    resync_reason="reconcile",
                )
                return False, SceneErrorCode.SCENE_INCONSISTENT, self._message, None
            adapter_changed = True
            if new_entry is not None:
                new_entry = self._merge_adapter_object(new_entry, response.object)
                target_registry[new_entry["id"]] = obj_utils.copy_entry(new_entry)

        all_ids = (
            set(self._managed_ever_ids)
            | set(previous_registry.keys())
            | set(target_registry.keys())
        )
        if old_entry is not None:
            all_ids.add(old_entry["id"])
        if new_entry is not None:
            all_ids.add(new_entry["id"])
        ok, code, detail = self._apply_and_confirm_locked(
            target_registry, all_ids, include_builtin=self._simulation
        )
        if ok:
            self._objects = target_registry
            if old_entry is not None and operation == "delete":
                removed_id = str(old_entry["id"])
                self._observation_last_seen.pop(removed_id, None)
                self._observation_last_stamp.pop(removed_id, None)
                self._observation_stale_ids.discard(removed_id)
            if new_entry is not None:
                created_id = str(new_entry["id"])
                self._managed_ever_ids.add(created_id)
                self._observation_last_stamp.pop(created_id, None)
                self._observation_last_seen.pop(created_id, None)
                self._observation_stale_ids.discard(created_id)
            self._mark_observation_baseline_locked(self._objects)
            next_revision = self._next_revision_locked()
            if next_revision is None:
                self._objects = previous_registry
                return (
                    False,
                    SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                    "Диапазон ревизий сцены исчерпан: изменение отменено.",
                    None,
                )
            self._revision = next_revision
            self._consistent = True
            self._stale = False
            self._code = SceneErrorCode.OK
            if operation == "create":
                self._message = (
                    f"Объект '{new_entry['id']}' создан и согласован с MoveIt"
                    + (" и Gazebo." if self._simulation else ".")
                )
            elif operation == "delete":
                self._message = (
                    f"Объект '{old_entry['id']}' удалён из MoveIt"
                    + (" и Gazebo." if self._simulation else ".")
                )
            else:
                self._message = (
                    f"Объект '{new_entry['id']}' обновлён и согласован с MoveIt"
                    + (" и Gazebo." if self._simulation else ".")
                )
            self._publish_outputs_locked()
            return True, SceneErrorCode.OK, self._message, new_entry if new_entry is not None else None

        # MoveIt не подтвердил изменение: откатываем обе стороны.
        moveit_rollback_ok, _rb_code, _rb_detail = self._apply_and_confirm_locked(
            previous_registry, all_ids, include_builtin=self._simulation
        )
        adapter_rollback_ok = True
        if self._simulation and adapter_changed:
            adapter_rollback_ok = self._adapter_rollback_locked(
                operation, old_entry, new_entry
            )
        if moveit_rollback_ok and adapter_rollback_ok:
            self._code, self._message, self._consistent, self._stale = previous_state
            self._publish_outputs_locked()
            return False, code, detail, None
        # Неопределённый результат: источником восстановления остаётся
        # последний подтверждённый реестр, а не отклонённая целевая операция.
        self._objects = previous_registry
        if new_entry is not None:
            self._managed_ever_ids.add(new_entry["id"])
        self._mark_observation_baseline_locked(self._objects)
        self._mark_inconsistent_locked(
            SceneErrorCode.SCENE_INCONSISTENT,
            f"Изменение сцены не подтверждено ({detail}); откат не подтверждён, "
            "сцена помечена несогласованной до полной сверки.",
            resync_reason="reconcile",
        )
        return False, SceneErrorCode.SCENE_INCONSISTENT, self._message, None

    def _mark_inconsistent_locked(
        self, code: str, message: str, *, resync_reason: str = "reconcile"
    ) -> None:
        """Помечает сцену несогласованной и планирует полную сверку."""
        self._consistent = False
        self._stale = True
        self._code = str(code)
        self._message = str(message)
        self._resync_needed = True
        self._resync_reason = str(resync_reason)
        self._resync_not_before = time.monotonic() + 0.5
        self._publish_outputs_locked()

    # ------------------------------------------------------------------
    # Обработчики сервисов: объекты
    # ------------------------------------------------------------------

    def _check_ready_locked(self, response) -> bool:
        """Проверяет готовность согласованной сцены перед изменением."""
        if not self._initialized or self._consistent is False or self._stale:
            self._fail_response(
                response,
                SceneErrorCode.SCENE_INCONSISTENT,
                "Сцена не согласована: операция отклонена до полной сверки.",
            )
            return False
        return True

    def _handle_create_object(self, request, response):
        """Создаёт или заменяет объект сцены в MoveIt и Gazebo."""
        with self._lock:
            if not self._check_ready_locked(response):
                return response
            object_id = str(request.object.id or "").strip()
            existing = self._objects.get(object_id)
            if existing is not None and not bool(request.replace):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_ALREADY_EXISTS,
                    f"Объект '{object_id}' уже существует; передайте replace=true для замены.",
                )
            if existing is not None and existing.get("attached", False):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_ATTACHED,
                    f"Нельзя заменить прикреплённый объект '{object_id}' без освобождения.",
                )
            entry, code, message = self._make_entry_from_request_locked(
                request.object,
                object_id=object_id,
                base_entry=existing,
            )
            if entry is None:
                return self._fail_response(response, code, message)
            operation = "replace" if existing is not None else "create"
            ok, code, message, final_entry = self._commit_change_locked(
                operation, existing, entry
            )
            if not ok:
                return self._fail_response(response, code, message)
            return self._succeed_response(response, code, message, final_entry)

    def _handle_update_object(self, request, response):
        """Обновляет объект целиком или по маске полей."""
        with self._lock:
            if not self._check_ready_locked(response):
                return response
            object_id = str(request.object.id or "").strip()
            if not object_id:
                return self._fail_response(
                    response,
                    SceneErrorCode.INVALID_OBJECT_ID,
                    "Идентификатор объекта не может быть пустым.",
                )
            if object_id in self._reserved_ids:
                return self._fail_response(
                    response,
                    SceneErrorCode.RESERVED_OBJECT_ID,
                    f"Идентификатор '{object_id}' зарезервирован за встроенным объектом мира.",
                )
            old_entry = self._objects.get(object_id)
            if old_entry is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if old_entry.get("attached", False):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_ATTACHED,
                    f"Объект '{object_id}' прикреплён к инструменту; сначала выполните освобождение.",
                )
            mask = [str(item).strip() for item in request.field_mask if str(item).strip()]
            if not mask:
                new_entry, code, message = self._make_entry_from_request_locked(
                    request.object,
                    object_id=object_id,
                    base_entry=old_entry,
                )
            else:
                new_entry, code, message = self._apply_partial_update_locked(
                    old_entry, request.object, mask
                )
            if new_entry is None:
                return self._fail_response(response, code, message)
            if obj_utils.entries_equal(old_entry, new_entry):
                return self._succeed_response(
                    response,
                    SceneErrorCode.OK,
                    f"Объект '{object_id}' не изменился.",
                    old_entry,
                )
            ok, code, message, final_entry = self._commit_change_locked(
                "update", old_entry, new_entry
            )
            if not ok:
                return self._fail_response(response, code, message)
            return self._succeed_response(response, code, message, final_entry)

    def _handle_delete_object(self, request, response):
        """Удаляет объект из MoveIt и Gazebo."""
        with self._lock:
            if not self._check_ready_locked(response):
                return response
            object_id = str(request.id or "").strip()
            if not object_id:
                return self._fail_response(
                    response,
                    SceneErrorCode.INVALID_OBJECT_ID,
                    "Идентификатор удаляемого объекта не может быть пустым.",
                )
            if object_id in self._reserved_ids:
                return self._fail_response(
                    response,
                    SceneErrorCode.RESERVED_OBJECT_ID,
                    f"Идентификатор '{object_id}' зарезервирован за встроенным объектом мира.",
                )
            old_entry = self._objects.get(object_id)
            if old_entry is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if old_entry.get("attached", False):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_ATTACHED,
                    f"Нельзя удалить прикреплённый объект '{object_id}' до освобождения.",
                )
            ok, code, message, _entry = self._commit_change_locked(
                "delete", old_entry, None
            )
            if not ok:
                return self._fail_response(response, code, message)
            return self._succeed_response(response, code, message)

    def _reject_simulation_only(self, response, operation: str):
        """Отклоняет операцию, доступную только в симуляции."""
        return self._fail_response(
            response,
            SceneErrorCode.SIMULATION_DISABLED,
            f"Операция '{operation}' доступна только в режиме simulation (текущий режим: {self._mode}).",
        )

    def _handle_attach_object(self, request, response):
        """Прикрепляет объект к ссылке инструмента без дубля в мире."""
        with self._lock:
            if not self._simulation:
                return self._reject_simulation_only(response, "attach_object")
            if not self._check_ready_locked(response):
                return response
            object_id = str(request.id or "").strip()
            if not object_id:
                return self._fail_response(
                    response,
                    SceneErrorCode.INVALID_OBJECT_ID,
                    "Идентификатор объекта не может быть пустым.",
                )
            old_entry = self._objects.get(object_id)
            if old_entry is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if not bool(old_entry.get("collision_enabled", True)):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_COLLISION_DISABLED,
                    f"Нельзя захватить объект '{object_id}' с отключёнными коллизиями.",
                )
            if old_entry.get("attached", False):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_ALREADY_ATTACHED,
                    f"Объект '{object_id}' уже прикреплён к ссылке '{old_entry.get('link_name', '')}'.",
                )
            link_name = str(request.link_name or "").strip() or self._tool_link
            lookup = self._lookup_link_pose_with_stamp(
                link_name, timeout=self._tf_lookup_timeout
            )
            if lookup is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.TF_UNAVAILABLE,
                    f"Не удалось получить свежее преобразование TF ссылки '{link_name}' "
                    "для расчёта захвата.",
                )
            link_pose, tf_stamp = lookup
            try:
                if bool(request.use_relative_pose):
                    relative_pose = obj_utils.pose_msg_to_list(
                        request.relative_pose, label="относительная поза"
                    )
                else:
                    relative_pose = geo.pose_compose(
                        geo.pose_inverse(link_pose), old_entry["pose"]
                    )
            except ValueError as exc:
                return self._fail_response(
                    response,
                    SceneErrorCode.INVALID_POSE,
                    f"Некорректная относительная поза захвата: {exc}",
                )
            new_entry = obj_utils.copy_entry(old_entry)
            new_entry["attached"] = True
            new_entry["link_name"] = link_name
            new_entry["relative_pose"] = relative_pose
            new_entry["pose"] = geo.pose_compose(link_pose, relative_pose)
            new_entry["stamp"] = (int(tf_stamp[0]), int(tf_stamp[1]))
            # Захват сериализуется как изменение того же объекта.
            ok, code, message, final_entry = self._commit_attachment_change_locked(
                new_entry, attaching=True
            )
            if not ok:
                return self._fail_response(response, code, message)
            return self._succeed_response(response, code, message, final_entry)

    def _handle_detach_object(self, request, response):
        """Освобождает объект в мир и согласует MoveIt и Gazebo."""
        with self._lock:
            if not self._simulation:
                return self._reject_simulation_only(response, "detach_object")
            if not self._check_ready_locked(response):
                return response
            object_id = str(request.id or "").strip()
            if not object_id:
                return self._fail_response(
                    response,
                    SceneErrorCode.INVALID_OBJECT_ID,
                    "Идентификатор объекта не может быть пустым.",
                )
            old_entry = self._objects.get(object_id)
            if old_entry is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_NOT_FOUND,
                    f"Объект '{object_id}' не найден в сцене.",
                )
            if not old_entry.get("attached", False):
                return self._fail_response(
                    response,
                    SceneErrorCode.OBJECT_NOT_ATTACHED,
                    f"Объект '{object_id}' не прикреплён к инструменту.",
                )
            link_name = str(old_entry.get("link_name", ""))
            lookup = self._lookup_link_pose_with_stamp(
                link_name, timeout=self._tf_lookup_timeout
            )
            if lookup is None:
                return self._fail_response(
                    response,
                    SceneErrorCode.TF_UNAVAILABLE,
                    f"Не удалось получить свежее преобразование TF ссылки '{link_name}' "
                    "для освобождения объекта: прежняя поза не используется.",
                )
            link_pose, tf_stamp = lookup
            new_entry = obj_utils.copy_entry(old_entry)
            new_entry["attached"] = False
            new_entry["link_name"] = ""
            new_entry["relative_pose"] = geo.identity_pose()
            new_entry["pose"] = geo.pose_compose(link_pose, old_entry["relative_pose"])
            new_entry["stamp"] = (int(tf_stamp[0]), int(tf_stamp[1]))
            ok, code, message, final_entry = self._commit_attachment_change_locked(
                new_entry, attaching=False
            )
            if not ok:
                return self._fail_response(response, code, message)
            self._attached_last_sync.pop(object_id, None)
            return self._succeed_response(response, code, message, final_entry)

    def _commit_attachment_change_locked(
        self, new_entry: dict, *, attaching: bool
    ) -> tuple[bool, str, str, dict | None]:
        """Выполняет захват/освобождение через общую транзакцию с откатом."""
        if self._next_revision_locked() is None:
            return (
                False,
                SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                "Диапазон ревизий сцены исчерпан: изменение захвата отклонено.",
                None,
            )
        object_id = new_entry["id"]
        old_entry = self._objects.get(object_id)
        previous_state = (self._code, self._message, self._consistent, self._stale)
        previous_registry = {k: obj_utils.copy_entry(v) for k, v in self._objects.items()}
        target_registry = {k: obj_utils.copy_entry(v) for k, v in previous_registry.items()}
        target_registry[object_id] = obj_utils.copy_entry(new_entry)
        self._consistent = False
        self._stale = True
        self._code = SceneErrorCode.SCENE_SYNCING
        self._message = "Применяется изменение захвата объекта."
        self._publish_outputs_locked()
        adapter_changed = False
        if self._simulation:
            request = self._adapter_command_request("update", new_entry, old_entry)
            response, err, detail = self._adapter_command(request)
            if err or response is None or not bool(response.success):
                code = (
                    str(response.code)
                    if response is not None and response.code
                    else SceneErrorCode.ADAPTER_COMMAND_FAILED
                )
                message = (
                    str(response.message)
                    if response is not None and response.message
                    else f"Адаптер Gazebo отклонил изменение захвата: {detail or err}"
                )
                uncertain = bool(err) or response is None
                rollback_ok = self._adapter_rollback_locked("update", old_entry, new_entry)
                if rollback_ok and not uncertain:
                    self._code, self._message, self._consistent, self._stale = previous_state
                    self._publish_outputs_locked()
                    return False, code, message, None
                self._objects = previous_registry
                self._managed_ever_ids.add(object_id)
                self._mark_inconsistent_locked(
                    SceneErrorCode.SCENE_INCONSISTENT,
                    f"{message}; "
                    + (
                        "результат операции не подтверждён из-за потери ответа адаптера."
                        if uncertain and rollback_ok
                        else "откат адаптера не подтверждён."
                    ),
                    resync_reason="reconcile",
                )
                if uncertain:
                    self._late_write_guard_until = time.monotonic() + max(
                        1.5, min(self._adapter_command_timeout, 8.0) + 0.5
                    )
                    self._resync_not_before = time.monotonic() + 0.2
                return False, SceneErrorCode.SCENE_INCONSISTENT, self._message, None
            adapter_changed = True
            new_entry = self._merge_adapter_object(new_entry, response.object)
            target_registry[object_id] = obj_utils.copy_entry(new_entry)
        all_ids = set(self._managed_ever_ids) | set(previous_registry.keys()) | {object_id}
        ok, code, detail = self._apply_and_confirm_locked(
            target_registry, all_ids, include_builtin=self._simulation
        )
        if ok:
            self._objects = target_registry
            self._managed_ever_ids.add(object_id)
            self._observation_last_stamp.pop(object_id, None)
            self._observation_last_seen.pop(object_id, None)
            self._observation_stale_ids.discard(object_id)
            self._mark_observation_baseline_locked(self._objects)
            next_revision = self._next_revision_locked()
            if next_revision is None:
                self._objects = previous_registry
                return (
                    False,
                    SceneErrorCode.SCENE_REVISION_EXHAUSTED,
                    "Диапазон ревизий сцены исчерпан: изменение захвата отменено.",
                    None,
                )
            self._revision = next_revision
            self._consistent = True
            self._stale = False
            self._code = SceneErrorCode.OK
            link_name = str(new_entry.get("link_name", ""))
            self._message = (
                f"Объект '{object_id}' прикреплён к ссылке '{link_name}' и согласован с MoveIt и Gazebo."
                if attaching
                else f"Объект '{object_id}' освобождён в мире и согласован с MoveIt и Gazebo."
            )
            self._publish_outputs_locked()
            return True, SceneErrorCode.OK, self._message, new_entry
        moveit_rollback_ok, _c, _d = self._apply_and_confirm_locked(
            previous_registry, all_ids, include_builtin=self._simulation
        )
        adapter_rollback_ok = True
        if self._simulation and adapter_changed:
            adapter_rollback_ok = self._adapter_rollback_locked("update", old_entry, new_entry)
        if moveit_rollback_ok and adapter_rollback_ok:
            self._code, self._message, self._consistent, self._stale = previous_state
            self._publish_outputs_locked()
            return False, code, detail, None
        self._objects = previous_registry
        self._managed_ever_ids.add(object_id)
        self._mark_observation_baseline_locked(self._objects)
        self._mark_inconsistent_locked(
            SceneErrorCode.SCENE_INCONSISTENT,
            f"Изменение захвата не подтверждено ({detail}); откат не подтверждён.",
            resync_reason="reconcile",
        )
        return False, SceneErrorCode.SCENE_INCONSISTENT, self._message, None

    # ------------------------------------------------------------------
    # Чтение, проверка коллизий, валидность плана и события адаптера
    # ------------------------------------------------------------------

    def _handle_get_scene(self, _request, response):
        """Возвращает полный снимок управляемых объектов сцены."""
        with self._lock:
            response.success = True
            response.code = str(self._code)
            response.message = str(self._message)
            response.snapshot = self._build_snapshot_locked()
            return response

    def _token_error_locked(
        self,
        expected_revision: int,
        expected_epoch: int,
        *,
        require_complete: bool = False,
    ):
        """Проверяет ревизию/эпоху и готовность сцены."""
        revision = int(expected_revision or 0)
        epoch = int(expected_epoch or 0)
        if require_complete and (revision == 0 or epoch == 0):
            return (
                SceneErrorCode.INVALID_SCENE_VERSION,
                (
                    "Неполная версия сцены: для подтверждения плана нужны "
                    f"ненулевые revision и epoch, получено revision={revision}, epoch={epoch}."
                ),
            )
        # При расхождении обеих частей приоритетно сообщаем об устаревшей
        # эпохе, затем о ревизии.
        if epoch and epoch != self._epoch:
            return (
                SceneErrorCode.STALE_SCENE_EPOCH,
                f"Эпоха мира устарела: ожидалась {epoch}, текущая {self._epoch}. "
                "После сброса мира старые планы и токены недействительны.",
            )
        if revision and revision != self._revision:
            return (
                SceneErrorCode.STALE_SCENE_REVISION,
                f"Ревизия сцены устарела: ожидалась {revision}, текущая {self._revision}. "
                "Сцена изменилась после построения плана.",
            )
        if not self._initialized or not self._consistent or self._stale:
            return (
                SceneErrorCode.SCENE_INCONSISTENT,
                "Сцена не согласована: проверка заблокирована до полной сверки "
                f"({self._code}: {self._message}).",
            )
        return None

    def _build_colliders_locked(self) -> list[dict]:
        """Собирает включённые препятствия сцены для проверки пути TCP."""
        colliders: list[dict] = []
        if self._simulation:
            for static_id, primitives in self._builtin_prims.items():
                for primitive in primitives:
                    colliders.append(
                        {
                            "id": static_id,
                            "shape": primitive["shape"],
                            "dimensions": primitive["dimensions"],
                            "pose": primitive["pose"],
                        }
                    )
        for entry in self._objects.values():
            if not bool(entry.get("collision_enabled", True)):
                continue
            pose = entry["pose"]
            if bool(entry.get("attached", False)):
                link_pose = self._lookup_link_pose(entry["link_name"], timeout=0.0)
                if link_pose is not None:
                    pose = geo.pose_compose(link_pose, entry.get("relative_pose", geo.identity_pose()))
            colliders.append(
                {
                    "id": entry["id"],
                    "shape": entry["shape"],
                    "dimensions": entry["dimensions"],
                    "pose": pose,
                }
            )
        return colliders

    def _handle_check_collision(self, request, response):
        """Проверяет путь TCP на пересечение с включёнными препятствиями."""
        with self._lock:
            response.revision = int(self._revision)
            response.epoch = int(self._epoch)
            response.collided = False
            response.collision_object_id = ""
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
                response.code = SceneErrorCode.INVALID_RADIUS
                response.message = (
                    f"Радиус коллизии должен быть неотрицательным конечным числом, получено: {radius}"
                )
                return response
            if not request.poses:
                response.valid = False
                response.code = SceneErrorCode.INVALID_PATH
                response.message = "Путь TCP пуст: передайте хотя бы одну позу."
                return response
            poses: list[list[float]] = []
            for index, pose_msg in enumerate(request.poses):
                try:
                    poses.append(obj_utils.pose_msg_to_list(pose_msg, label=f"поза пути[{index}]"))
                except ValueError as exc:
                    response.valid = False
                    response.code = SceneErrorCode.INVALID_PATH
                    response.message = f"Некорректная поза пути[{index}]: {exc}"
                    return response
            collision = geo.check_path_collision(
                poses, radius, self._build_colliders_locked()
            )
            if collision is not None:
                response.valid = False
                response.collided = True
                response.collision_object_id = str(collision)
                response.code = SceneErrorCode.PATH_COLLISION
                response.message = (
                    f"Путь TCP пересекает объект '{collision}' в текущей сцене "
                    f"(ревизия {self._revision})."
                )
                return response
            response.valid = True
            response.code = SceneErrorCode.OK
            response.message = (
                f"Путь TCP свободен в текущей сцене (ревизия {self._revision})."
            )
            return response

    def _handle_validate_plan(self, request, response):
        """Проверяет актуальность плана по ревизии и эпохе сцены."""
        with self._lock:
            response.revision = int(self._revision)
            response.epoch = int(self._epoch)
            token_error = self._token_error_locked(
                request.revision, request.epoch, require_complete=True
            )
            if token_error is not None:
                response.valid = False
                response.code, response.message = token_error
                return response
            response.valid = True
            response.code = SceneErrorCode.OK
            response.message = (
                f"План действителен для текущей сцены (ревизия {self._revision}, "
                f"эпоха {self._epoch})."
            )
            return response

    def _fill_event_response(self, response, *, success: bool, code: str, message: str):
        """Заполняет ответ события адаптера состояниями сцены."""
        response.success = bool(success)
        response.code = str(code)
        response.message = str(message)
        response.revision = int(self._revision)
        response.epoch = int(self._epoch)
        response.consistent = bool(self._consistent)
        response.stale = bool(self._stale)
        response.state_code = str(self._code)
        response.state_message = str(self._message)
        return response

    def _fill_admission_response_locked(
        self,
        response,
        *,
        success: bool,
        code: str,
        message: str,
        epoch: int | None = None,
        token: str = "",
    ):
        """Заполняет ответ внутреннего шлюза согласованности сцены."""
        response.success = bool(success)
        response.code = str(code)
        response.message = str(message)
        response.epoch = int(self._epoch if epoch is None else epoch)
        response.revision = int(self._revision)
        response.consistent = bool(self._consistent)
        response.stale = bool(self._stale)
        response.state_code = str(self._code)
        response.state_message = str(self._message)
        response.token = str(token or "")
        return response

    def _start_reset_recovery_locked(
        self, new_epoch: int, message: str, request_id: str
    ) -> None:
        """Переходит в новую эпоху и запускает восстановление после сброса мира."""
        now = time.monotonic()
        self._epoch = int(new_epoch)
        self._objects = {}
        self._attached_last_sync.clear()
        self._builtin_prims = {}
        self._consistent = False
        self._stale = True
        self._initialized = True
        self._init_failed = False
        self._code = SceneErrorCode.WORLD_RESET
        self._message = (
            str(message).strip()
            or "Мир сброшен: ожидается полное восстановление сцены."
        )
        self._bridge_state = "recovering"
        self._resync_needed = True
        self._resync_reason = "reset"
        self._resync_not_before = now + self._reset_settle_period
        self._reset_active = False
        self._reset_request_id = ""
        self._reset_reserved_epoch = 0
        self._reset_uncertain = False
        self._reset_pre_state = None
        self._recovering = True
        self._recovery_generation += 1
        self._recovery_started_mono = now
        self._recovery_timeout_reported = False
        self._controllers_ready = False if self._simulation else True
        self._motion_leases.clear()
        self._observation_last_seen.clear()
        self._observation_last_stamp.clear()
        self._observation_stale_ids.clear()
        self._late_write_guard_until = 0.0
        self._init_removed_ids.clear()
        self._reset_joint_feedback_locked()
        self._reset_tf_history_locked()
        self._publish_outputs_locked()

    def _handle_admission(self, request, response):
        """Сериализует сброс мира, допуск новых целей и готовность контроллеров."""
        operation = str(getattr(request, "operation", "") or "").strip().lower()
        with self._lock:
            if operation == "status":
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message="Состояние шлюза согласованности сцены получено.",
                )
            if self._epoch_store_error is not None and operation in (
                "reset_begin",
                "motion_admit",
            ):
                return self._fill_admission_response_locked(
                    response,
                    success=False,
                    code=str(self._epoch_store_error[0]),
                    message=str(self._epoch_store_error[1]),
                )
            if operation == "reset_begin":
                if not self._simulation:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.SIMULATION_DISABLED,
                        message=(
                            "Управляемый сброс мира недоступен в физическом режиме: "
                            "используется профиль real без Gazebo."
                        ),
                    )
                request_id = str(getattr(request, "request_id", "") or "").strip()
                if not request_id:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.INVALID_OPERATION,
                        message="Для допуска сброса мира требуется идентификатор операции.",
                    )
                if self._reset_active and request_id == self._reset_request_id:
                    return self._fill_admission_response_locked(
                        response,
                        success=True,
                        code=SceneErrorCode.OK,
                        message="Допуск уже выдан для этой операции сброса.",
                        epoch=int(self._reset_reserved_epoch),
                        token=request_id,
                    )
                if self._reset_active or self._reset_uncertain or self._recovering:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.RESET_IN_PROGRESS,
                        message=(
                            "Сброс мира уже выполняется или предыдущее восстановление "
                            "не завершено: второй сброс отклонён без отложенного запуска."
                        ),
                    )
                if self._epoch_store is None:
                    code, message = self._epoch_store_error or (
                        SceneErrorCode.SCENE_EPOCH_UNAVAILABLE,
                        "Хранилище эпох сцены недоступно.",
                    )
                    return self._fill_admission_response_locked(
                        response, success=False, code=code, message=message
                    )
                if not self._initialized or not self._consistent or self._stale:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.RESET_NOT_READY,
                        message=(
                            "Сброс мира отклонён: сцена не согласована и не готова "
                            "к управляемому сбросу."
                        ),
                    )
                rest_ok, code, message = self._motion_rest_locked()
                if not rest_ok:
                    return self._fill_admission_response_locked(
                        response, success=False, code=code, message=message
                    )
                try:
                    reserved = self._epoch_store.reserve_reset(request_id)
                except EpochStoreError as exc:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=str(exc.code),
                        message=str(exc.message),
                    )
                self._reset_pre_state = {
                    "code": self._code,
                    "message": self._message,
                    "consistent": self._consistent,
                    "stale": self._stale,
                    "initialized": self._initialized,
                }
                self._reset_active = True
                self._reset_request_id = request_id
                self._reset_reserved_epoch = int(reserved)
                self._reset_uncertain = False
                self._consistent = False
                self._stale = True
                self._code = (
                    SceneErrorCode.SYNCING
                    if self._simulation
                    else SceneErrorCode.SCENE_SYNCING
                )
                self._message = (
                    "Выполняется управляемый сброс мира: новые команды движения, "
                    "сброс и записи сцены заблокированы до подтверждения операции."
                )
                self._publish_outputs_locked()
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message=self._message,
                    epoch=int(reserved),
                    token=request_id,
                )
            if operation == "reset_abort":
                request_id = str(getattr(request, "request_id", "") or "").strip()
                if not self._reset_active:
                    return self._fill_admission_response_locked(
                        response,
                        success=True,
                        code=SceneErrorCode.OK,
                        message="Операция сброса мира не активна: откат не требуется.",
                    )
                if request_id != self._reset_request_id:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.RESET_IN_PROGRESS,
                        message="Завершение относится к другой операции сброса мира.",
                    )
                try:
                    if self._epoch_store is not None:
                        self._epoch_store.abort_reset(request_id)
                except EpochStoreError as exc:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=str(exc.code),
                        message=str(exc.message),
                    )
                previous = self._reset_pre_state or {}
                self._reset_active = False
                self._reset_request_id = ""
                self._reset_reserved_epoch = 0
                self._reset_uncertain = False
                self._reset_pre_state = None
                self._code = str(previous.get("code", SceneErrorCode.OK))
                self._message = str(
                    previous.get("message", "Сброс мира отклонён до изменения мира.")
                )
                self._consistent = bool(previous.get("consistent", True))
                self._stale = bool(previous.get("stale", False))
                self._publish_outputs_locked()
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message="Управляемый сброс отклонён без изменения мира: блокировка снята.",
                )
            if operation == "reset_unknown":
                request_id = str(getattr(request, "request_id", "") or "").strip()
                if not self._reset_active or request_id != self._reset_request_id:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.INVALID_OPERATION,
                        message="Нет активной операции сброса с указанным идентификатором.",
                    )
                self._reset_uncertain = True
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.WORLD_RESET
                self._message = (
                    str(getattr(request, "message", "") or "").strip()
                    or "Исход сброса мира неизвестен: допуск закрыт до установления состояния."
                )
                self._publish_outputs_locked()
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.WORLD_RESET,
                    message=self._message,
                    epoch=int(self._reset_reserved_epoch),
                )
            if operation == "motion_admit":
                if self._reset_active or self._reset_uncertain:
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.RESET_IN_PROGRESS,
                        message=(
                            "Допуск движения отклонён: выполняется сброс мира "
                            "или его исход не подтверждён."
                        ),
                    )
                if (
                    self._recovering
                    or not self._initialized
                    or not self._consistent
                    or self._stale
                ):
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.SCENE_STALE,
                        message=(
                            "Допуск движения отклонён: сцена устарела или не согласована "
                            f"({self._code}: {self._message})."
                        ),
                    )
                expected_epoch = int(getattr(request, "expected_epoch", 0) or 0)
                expected_revision = int(getattr(request, "expected_revision", 0) or 0)
                if expected_epoch and expected_epoch != int(self._epoch):
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.STALE_SCENE_EPOCH,
                        message=(
                            f"Эпоха мира изменилась: ожидалась {expected_epoch}, "
                            f"текущая {self._epoch}; требуется новый расчёт."
                        ),
                    )
                if expected_revision and expected_revision != int(self._revision):
                    return self._fill_admission_response_locked(
                        response,
                        success=False,
                        code=SceneErrorCode.STALE_SCENE_REVISION,
                        message=(
                            f"Ревизия сцены изменилась: ожидалась {expected_revision}, "
                            f"текущая {self._revision}; требуется новый расчёт."
                        ),
                    )
                now = time.monotonic()
                for token in list(self._motion_leases):
                    if float(self._motion_leases[token].get("deadline", 0.0)) <= now:
                        self._motion_leases.pop(token, None)
                request_id = str(getattr(request, "request_id", "") or "").strip()
                token = request_id or f"motion-{uuid.uuid4().hex[:12]}"
                lease = float(getattr(request, "lease_timeout", 0.0) or 0.0)
                if lease <= 0.0:
                    lease = self._motion_lease_timeout
                self._motion_leases[token] = {
                    "deadline": now + max(0.1, min(lease, 5.0)),
                    "request_id": request_id,
                }
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message="Краткий допуск на отправку цели получен.",
                    token=token,
                )
            if operation == "motion_release":
                token = str(getattr(request, "request_id", "") or "").strip()
                if token:
                    self._motion_leases.pop(token, None)
                    for key, lease in list(self._motion_leases.items()):
                        if str(lease.get("request_id", "")) == token:
                            self._motion_leases.pop(key, None)
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message="Краткий допуск на отправку цели освобождён.",
                )
            if operation == "controllers_ready":
                event_epoch = int(getattr(request, "expected_epoch", 0) or 0)
                if event_epoch and event_epoch != int(self._epoch):
                    return self._fill_admission_response_locked(
                        response,
                        success=True,
                        code=SceneErrorCode.OK,
                        message=(
                            "Подтверждение контроллеров относится к прежней эпохе "
                            f"{event_epoch} (текущая {self._epoch}); проигнорировано."
                        ),
                    )
                previous = self._controllers_ready
                self._controllers_ready = bool(getattr(request, "controllers_ready", False))
                if previous != self._controllers_ready and self._initialized:
                    if self._controllers_ready and self._recovering and self._resync_needed:
                        self._resync_not_before = time.monotonic()
                    elif not self._controllers_ready and self._consistent:
                        self._mark_inconsistent_locked(
                            SceneErrorCode.CONTROLLER_UNAVAILABLE,
                            "Контроллеры привода недоступны: "
                            + (
                                str(getattr(request, "message", "") or "").strip()
                                or "joint_state_broadcaster или iiwa_arm_controller не активны."
                            ),
                            resync_reason="reconcile",
                        )
                return self._fill_admission_response_locked(
                    response,
                    success=True,
                    code=SceneErrorCode.OK,
                    message=(
                        "Готовность контроллеров привода подтверждена."
                        if self._controllers_ready
                        else "Контроллеры привода не готовы."
                    ),
                )
            return self._fill_admission_response_locked(
                response,
                success=False,
                code=SceneErrorCode.INVALID_OPERATION,
                message=f"Неизвестная операция шлюза согласованности сцены: '{operation}'.",
            )

    def _handle_adapter_event(self, request, response):
        """Принимает события адаптера: сброс мира, потеря и восстановление моста."""
        with self._lock:
            kind = str(request.kind or "").strip().lower()
            if kind == "reset":
                if not self._simulation:
                    return self._fill_event_response(
                        response,
                        success=False,
                        code=SceneErrorCode.SIMULATION_DISABLED,
                        message=(
                            "Событие сброса мира отклонено: в физическом режиме "
                            "управление симуляцией недоступно."
                        ),
                    )
                if self._epoch_store is None:
                    code, message = self._epoch_store_error or (
                        SceneErrorCode.SCENE_EPOCH_UNAVAILABLE,
                        "Хранилище эпох сцены недоступно: сброс мира не принят.",
                    )
                    return self._fill_event_response(
                        response, success=False, code=code, message=message
                    )
                request_id = str(getattr(request, "request_id", "") or "").strip()
                target_epoch = int(getattr(request, "target_epoch", 0) or 0)
                if request_id:
                    processed = self._epoch_store.processed_epoch(request_id)
                    if processed is not None:
                        return self._fill_event_response(
                            response,
                            success=True,
                            code=SceneErrorCode.WORLD_RESET,
                            message=(
                                "Событие сброса уже обработано для эпохи "
                                f"{processed}; повторная доставка идемпотентна."
                            ),
                        )
                matching_active = self._reset_active and (
                    (request_id and request_id == self._reset_request_id)
                    or (
                        not request_id
                        and (target_epoch == 0 or target_epoch == int(self._reset_reserved_epoch))
                    )
                )
                try:
                    if matching_active:
                        active_id = self._reset_request_id or request_id or "reset"
                        new_epoch = self._epoch_store.commit_reset(active_id)
                    else:
                        if target_epoch > 0 and target_epoch <= int(self._epoch):
                            # Повтор уже обработанного события без request_id.
                            return self._fill_event_response(
                                response,
                                success=True,
                                code=SceneErrorCode.WORLD_RESET,
                                message=(
                                    "Событие сброса мира уже обработано для эпохи "
                                    f"{self._epoch}; повторная доставка идемпотентна."
                                ),
                            )
                        if self._reset_active:
                            # Самостоятельный внешний сброс во время незавершённой
                            # операции создаёт новое поколение, не переиспользуя
                            # неопределённое резервирование.
                            try:
                                self._epoch_store.abort_reset(self._reset_request_id)
                            except EpochStoreError:
                                pass
                            self._reset_active = False
                        external_id = request_id or f"external-{uuid.uuid4().hex[:16]}"
                        self._epoch_store.reserve_reset(external_id)
                        new_epoch = self._epoch_store.commit_reset(external_id)
                except EpochStoreError as exc:
                    self._consistent = False
                    self._stale = True
                    self._code = str(exc.code)
                    self._message = str(exc.message)
                    self._publish_outputs_locked()
                    return self._fill_event_response(
                        response,
                        success=False,
                        code=str(exc.code),
                        message=str(exc.message),
                    )
                message = (
                    str(request.message).strip()
                    or "Мир сброшен: ожидается полное восстановление сцены."
                )
                self._start_reset_recovery_locked(
                    int(new_epoch), message, request_id
                )
                return self._fill_event_response(
                    response,
                    success=True,
                    code=SceneErrorCode.WORLD_RESET,
                    message=self._message,
                )
            if kind == "bridge_lost":
                self._consistent = False
                self._stale = True
                self._code = SceneErrorCode.BRIDGE_LOST
                self._message = (
                    str(request.message).strip()
                    if str(request.message or "").strip()
                    else "Мост Gazebo↔ROS потерян: сцена устарела до полной сверки."
                )
                self._bridge_state = "lost"
                self._resync_needed = True
                if self._resync_reason != "reset":
                    self._resync_reason = "bridge"
                self._resync_not_before = time.monotonic() + 0.5
                self._publish_outputs_locked()
                return self._fill_event_response(
                    response, success=True, code=SceneErrorCode.BRIDGE_LOST, message=self._message
                )
            if kind == "bridge_restored":
                self._bridge_state = "recovering"
                self._consistent = False
                self._stale = True
                self._code = (
                    SceneErrorCode.SYNCING
                    if self._simulation
                    else SceneErrorCode.SCENE_SYNCING
                )
                self._message = (
                    str(request.message).strip()
                    if str(request.message or "").strip()
                    else "Мост Gazebo↔ROS восстановлен: ожидается сверка сцены."
                )
                self._resync_needed = True
                if self._resync_reason != "reset":
                    self._resync_reason = "bridge"
                    self._resync_not_before = time.monotonic() + 0.05
                self._publish_outputs_locked()
                return self._fill_event_response(
                    response, success=True, code=self._code, message=self._message
                )
            return self._fill_event_response(
                response,
                success=False,
                code=SceneErrorCode.INVALID_OPERATION,
                message=f"Неизвестное событие адаптера сцены: '{kind}'.",
            )

    # ------------------------------------------------------------------
    # Фасад /simulation/* для режима real
    # ------------------------------------------------------------------

    def _handle_get_simulation_status(self, _request, response):
        """Отдаёт совместимый статус режима real без Gazebo."""
        with self._lock:
            status = self._build_status_locked()
            response.success = True
            response.code = str(self._code)
            response.message = str(self._message)
            response.status = status
            return response

    def _handle_control_simulation(self, request, response):
        """В режиме real разрешает только status, управление миром отклоняет."""
        operation = str(request.operation or "").strip().lower()
        with self._lock:
            status = self._build_status_locked()
            if operation == "status":
                response.success = True
                response.code = SceneErrorCode.OK
                response.message = (
                    "Узел работает в физическом режиме: управление симуляцией недоступно."
                )
                response.status = status
                return response
            response.success = False
            response.code = SceneErrorCode.SIMULATION_DISABLED
            response.message = (
                f"Операция '{operation}' отклонена: управление симуляцией доступно "
                f"только в режиме simulation (текущий режим: {self._mode})."
            )
            response.status = status
            return response

    def destroy_node(self) -> bool:
        """Освобождает ресурсы TF, счётчика эпох и узла."""
        try:
            listener = getattr(self, "_tf_listener", None)
            if listener is not None:
                listener.unregister()
        except Exception:
            pass
        try:
            store = getattr(self, "_epoch_store", None)
            if store is not None:
                store.close()
        except Exception:
            pass
        return super().destroy_node()


def main(argv: list[str] | None = None) -> None:
    """Точка входа исполняемого файла узла iiwa_scene."""
    rclpy.init(args=argv)
    node = SceneNode()
    executor = MultiThreadedExecutor(num_threads=12)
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
