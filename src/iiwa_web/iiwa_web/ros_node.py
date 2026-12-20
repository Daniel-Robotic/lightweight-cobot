"""Единый асинхронный ROS-мост REST API iiwa_web.

Мост является единственным местом обращения веб-сервера к ROS 2:
сервисы планирования, Motion Manager, сцены, камер и бенчмарков
вызываются через клиентов с явными таймаутами, телеметрия и кадры
читаются из ограниченных кэшей подписок, а команды Servo передаются
только в интерфейс Motion Manager /motion/servo_command.
Прямых публикаций в контроллер привода и обхода Motion Manager нет.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Optional

import rclpy
import tf2_ros
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class RosUnavailableError(RuntimeError):
    """ROS-сервис или узел недоступен; преобразуется в HTTP 503."""

    def __init__(self, message: str, service: str = ""):
        self.service = str(service)
        super().__init__(str(message))


class TransformLookupError(RuntimeError):
    """Фрейм TF не найден; преобразуется в HTTP 404."""


def _qos_reliable(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


def _qos_latched() -> QoSProfile:
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


def _qos_sensor() -> QoSProfile:
    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )


class CobotWebNode(Node):
    """Единый ROS-узел веб-адаптера с кэшами и сервисными клиентами."""

    def __init__(self) -> None:
        super().__init__("cobot_web_node")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8007)
        self.declare_parameter("joint_limits_path", "")
        self.declare_parameter("service_wait_timeout", 5.0)

        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._topic_cache: dict[str, tuple[Any, float, int, float]] = {}
        self._topic_events: dict[str, threading.Event] = {}
        self._topic_subscriptions: dict[str, Any] = {}
        self._topic_callbacks: dict[str, list[Callable[[Any], None]]] = {}
        self._service_clients: dict[str, tuple[Any, Any, threading.Lock]] = {}
        self._topic_publishers: dict[str, Any] = {}
        self._sequence = 0
        self._service_wait_timeout = max(
            0.05, float(self.get_parameter("service_wait_timeout").value)
        )

        self._tf_buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self, spin_thread=False)

        self.get_logger().info("ROS-мост iiwa_web инициализирован")

    # ------------------------------------------------------------------
    # Подписки и телеметрия
    # ------------------------------------------------------------------

    def _qos_for(self, msg_type: Any, *, latched: bool = False) -> QoSProfile:
        """Подбирает QoS по типу сообщения: камеры и сенсоры — малая глубина."""
        type_name = str(getattr(msg_type, "__name__", msg_type))
        if latched:
            return _qos_latched()
        if type_name in (
            "Image",
            "PointCloud2",
            "CameraInfo",
            "JointState",
            "Clock",
            "TFMessage",
        ):
            return _qos_sensor() if type_name in (
                "Image",
                "PointCloud2",
                "CameraInfo",
            ) else _qos_reliable(20)
        return _qos_reliable(10)

    def subscribe(self, topic_name: str, msg_type: Any, *, latched: bool = False) -> None:
        """Создаёт подписку на топик, если она ещё не создана."""
        with self._lock:
            if topic_name in self._topic_subscriptions:
                return
            generation = self._topic_events.setdefault(topic_name, threading.Event())
            self._topic_callbacks.setdefault(topic_name, [])
            subscription = self.create_subscription(
                msg_type,
                topic_name,
                lambda msg: self._handle_message(topic_name, msg, generation),
                self._qos_for(msg_type, latched=latched),
                callback_group=self._cb_group,
            )
            self._topic_subscriptions[topic_name] = subscription
        self.get_logger().info(f"Подписка на топик: {topic_name}")

    def add_topic_callback(
        self,
        topic_name: str,
        msg_type: Any,
        callback: Callable[[Any], None],
        *,
        latched: bool = False,
    ) -> Callable[[], None]:
        """Добавляет обработчик сообщений и возвращает функцию отписки обработчика."""
        with self._lock:
            self.subscribe(topic_name, msg_type, latched=latched)
            self._topic_callbacks.setdefault(topic_name, []).append(callback)

        def remove() -> None:
            with self._lock:
                callbacks = self._topic_callbacks.get(topic_name, [])
                if callback in callbacks:
                    callbacks.remove(callback)
                    if not callbacks and topic_name.startswith("/cameras/"):
                        self._topic_cache.pop(topic_name, None)
                        self._topic_events.pop(topic_name, None)
                        self._topic_callbacks.pop(topic_name, None)
                        self.destroy_subscription(self._topic_subscriptions.pop(topic_name))

        return remove

    def _handle_message(self, topic_name: str, msg: Any, generation=None) -> None:
        """Обновляет кэш последнего сообщения и уведомляет слушателей потока."""
        now = time.monotonic()
        stamp_seconds = 0.0
        header = getattr(msg, "header", None)
        if header is not None:
            stamp = getattr(header, "stamp", None)
            if stamp is not None:
                stamp_seconds = float(getattr(stamp, "sec", 0)) + float(
                    getattr(stamp, "nanosec", 0)
                ) * 1e-9
        with self._lock:
            if generation is not None and self._topic_events.get(topic_name) is not generation:
                return
            self._sequence += 1
            sequence = self._sequence
            self._topic_cache[topic_name] = (msg, now, sequence, stamp_seconds)
            event = self._topic_events.setdefault(topic_name, threading.Event())
            event.set()
            callbacks = list(self._topic_callbacks.get(topic_name, []))
        for callback in callbacks:
            try:
                callback(msg)
            except Exception as exc:  # pragma: no cover - защита ROS-потока
                self.get_logger().warning(
                    f"Ошибка обработчика потока '{topic_name}': {exc}"
                )

    def get_latest(self, topic_name: str) -> Any:
        """Возвращает последнее сообщение топика или None."""
        with self._lock:
            item = self._topic_cache.get(topic_name)
            return item[0] if item is not None else None

    def get_latest_entry(self, topic_name: str) -> Optional[tuple[Any, float, int, float]]:
        """Возвращает (сообщение, момент получения, порядковый номер, метку заголовка)."""
        with self._lock:
            return self._topic_cache.get(topic_name)

    def wait_for_message(
        self,
        topic_name: str,
        timeout: float,
        *,
        predicate: Optional[Callable[[Any], bool]] = None,
        after_sequence: int = 0,
    ) -> Any:
        """Ждёт сообщение топика с опциональной проверкой и номером не раньше заданного."""
        with self._lock:
            item = self._topic_cache.get(topic_name)
            if item is not None and item[2] > after_sequence:
                if predicate is None or predicate(item[0]):
                    return item[0]
            event = self._topic_events.setdefault(topic_name, threading.Event())
        deadline = time.monotonic() + max(0.0, float(timeout))
        while time.monotonic() < deadline:
            remaining = deadline - time.monotonic()
            event.wait(min(0.05, max(0.0, remaining)))
            event.clear()
            with self._lock:
                item = self._topic_cache.get(topic_name)
            if item is not None and item[2] > after_sequence:
                if predicate is None or predicate(item[0]):
                    return item[0]
        return None

    # ------------------------------------------------------------------
    # Сервисы, публикации и TF
    # ------------------------------------------------------------------

    def call_service(
        self,
        srv_type: Any,
        srv_name: str,
        request: Any,
        timeout: float = 5.0,
        *,
        wait_timeout: Optional[float] = None,
    ) -> Any:
        """Синхронно вызывает ROS-сервис; недоступность — RosUnavailableError."""
        with self._lock:
            entry = self._service_clients.get(srv_name)
            if entry is None:
                client = self.create_client(
                    srv_type, srv_name, callback_group=self._cb_group
                )
                entry = (srv_type, client, threading.Lock())
                self._service_clients[srv_name] = entry
            else:
                _stored_type, client, _client_lock = entry
        _stored_type, client, client_lock = entry
        wait_budget = float(
            self._service_wait_timeout if wait_timeout is None else wait_timeout
        )
        wait_budget = max(0.05, min(wait_budget, float(timeout)))
        with client_lock:
            if not client.wait_for_service(timeout_sec=wait_budget):
                raise RosUnavailableError(
                    f"ROS-сервис '{srv_name}' недоступен",
                    service=srv_name,
                )
            try:
                future = client.call_async(request)
            except Exception as exc:
                raise RosUnavailableError(
                    f"Не удалось вызвать ROS-сервис '{srv_name}': {exc}",
                    service=srv_name,
                ) from exc
            deadline = time.monotonic() + max(0.05, float(timeout))
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            if not future.done():
                try:
                    future.cancel()
                except Exception:
                    pass
                raise RosUnavailableError(
                    f"Таймаут ответа ROS-сервиса '{srv_name}' за {float(timeout):.2f} с",
                    service=srv_name,
                )
            try:
                return future.result()
            except Exception as exc:
                raise RosUnavailableError(
                    f"Ошибка ответа ROS-сервиса '{srv_name}': {exc}",
                    service=srv_name,
                ) from exc

    def publish(
        self,
        topic_name: str,
        msg_type: Any,
        msg: Any,
        *,
        latched: bool = False,
    ) -> None:
        """Публикует сообщение в разрешённый публичный интерфейс ROS."""
        with self._lock:
            publisher = self._topic_publishers.get(topic_name)
            if publisher is None:
                publisher = self.create_publisher(
                    msg_type,
                    topic_name,
                    _qos_latched() if latched else _qos_reliable(10),
                    callback_group=self._cb_group,
                )
                self._topic_publishers[topic_name] = publisher
        publisher.publish(msg)

    def lookup_transform(
        self,
        parent_frame: str,
        child_frame: str,
        timeout: float = 1.0,
        *,
        stamp: Optional[Any] = None,
    ):
        """Возвращает преобразование TF или поднимает TransformLookupError."""
        try:
            target_time = rclpy.time.Time() if stamp is None else stamp
            return self._tf_buffer.lookup_transform(
                parent_frame,
                child_frame,
                target_time,
                timeout=rclpy.duration.Duration(seconds=max(0.05, float(timeout))),
            )
        except Exception as exc:
            raise TransformLookupError(
                f"Фрейм '{child_frame}' относительно '{parent_frame}' недоступен в TF: {exc}"
            ) from exc

    def known_frames(self) -> list[dict[str, str]]:
        """Возвращает пары родитель/потомок из буфера TF."""
        try:
            raw = self._tf_buffer.all_frames_as_yaml()
        except Exception:
            raw = ""
        frames: list[dict[str, str]] = []
        current_parent = ""
        for line in str(raw or "").splitlines():
            stripped = line.strip()
            if not stripped.endswith(":"):
                continue
            indent = len(line) - len(line.lstrip(" "))
            name = stripped[:-1].strip().strip("'\"")
            if not name:
                continue
            if indent == 0:
                current_parent = name
            else:
                frames.append({"frame_id": name, "parent_frame_id": current_parent})
        return frames

    def topic_names_and_types(self) -> list[tuple[str, list[str]]]:
        """Возвращает топики публичного графа ROS."""
        try:
            return list(self.get_topic_names_and_types())
        except Exception:
            return []

    def node_names(self) -> list[str]:
        """Возвращает имена узлов публичного графа."""
        try:
            return list(self.get_node_names())
        except Exception:
            return []

    def service_names(self) -> list[str]:
        """Возвращает имена сервисов публичного графа."""
        try:
            return list(self.get_service_names_and_types())
        except Exception:
            return []

    def now_seconds(self) -> float:
        """Текущее время ROS-узла в секундах (с учётом use_sim_time)."""
        try:
            return float(self.get_clock().now().nanoseconds) * 1e-9
        except Exception:
            return time.time()


_bridge: Optional[CobotWebNode] = None
_executor: Optional[MultiThreadedExecutor] = None
_spin_thread: Optional[threading.Thread] = None
_spin_lock = threading.Lock()


def init_ros_node() -> CobotWebNode:
    """Инициализирует rclpy, узел моста и многопоточный исполнитель."""
    global _bridge, _executor, _spin_thread
    with _spin_lock:
        if _bridge is not None:
            return _bridge
        rclpy.init()
        node = CobotWebNode()
        executor = MultiThreadedExecutor(num_threads=12)
        executor.add_node(node)
        thread = threading.Thread(
            target=_spin_executor, args=(executor,), daemon=True, name="iiwa_web_ros"
        )
        thread.start()
        _bridge = node
        _executor = executor
        _spin_thread = thread
        return node


def _spin_executor(executor: MultiThreadedExecutor) -> None:
    """Крутит исполнитель ROS до штатного завершения."""
    try:
        executor.spin()
    except Exception:
        pass


def set_bridge(node: CobotWebNode) -> None:
    """Устанавливает используемый маршрутизаторами экземпляр моста."""
    global _bridge
    _bridge = node


def get_bridge() -> CobotWebNode:
    """Возвращает единственный ROS-мост или поднимает ошибку недоступности."""
    if _bridge is None:
        raise RosUnavailableError("ROS-мост ещё не инициализирован")
    return _bridge


def shutdown_ros_node() -> None:
    """Корректно останавливает исполнитель и уничтожает узел."""
    global _bridge, _executor, _spin_thread
    with _spin_lock:
        executor = _executor
        node = _bridge
        _bridge = None
        _executor = None
        _spin_thread = None
    if executor is not None:
        try:
            executor.shutdown()
        except Exception:
            pass
    if node is not None:
        try:
            node.destroy_node()
        except Exception:
            pass
    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass
