"""Узел RGB-D камер Gazebo Harmonic для двух D455.

Узел подписывается на gz-transport потоки сенсоров rgbd_camera и публикует
ROS 2 топики /cameras/{id}/rgb, depth, camera_info и опционально points.
Глубина выдаётся как sensor_msgs/Image 32FC1 в метрах, невалидные и
далёкие точки заменяются на NaN. CameraInfo привязан к optical_frame из
профиля, облако точек вычисляется из глубины и калибровки только при
включённом потоке точек. Верхние камеры дополнительно получают статический
TF world → optical_frame; ручная камера следует URDF-креплению на patron.
Сервис /cameras/control независимо переключает камеру и поток точек.
"""

from __future__ import annotations

import json
import math
import threading
from typing import Any, Dict, Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

from iiwa_msgs.srv import ControlCamera

import gz.transport13 as gz_transport
from gz.msgs10.camera_info_pb2 import CameraInfo as GzCameraInfo
from gz.msgs10.image_pb2 import Image as GzImage


RGB_INT8 = 3
R_FLOAT32 = 13


def _qos_default() -> QoSProfile:
    """QoS публикации сенсорных потоков с малой очередью."""
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)


def _stamp_from_gz(header: Any) -> Tuple[int, int]:
    """Возвращает метку времени Gazebo (sim-time) как sec, nanosec."""
    return int(header.stamp.sec), int(header.stamp.nsec)


def _stamp_seconds(sec: int, nanosec: int) -> float:
    """Переводит метку времени в секунды симуляции."""
    return float(sec) + float(nanosec) * 1e-9


class CameraRuntime:
    """Состояние, подписки и публикации одной активной камеры."""

    def __init__(self, node: "CamerasNode", config: Dict[str, Any]) -> None:
        self._node = node
        self._config = config
        self.id = str(config["id"])
        self.optical_frame = str(config["optical_frame"])
        self._topic_base = str(config["topic_base"])
        camera = config["camera"]
        self._width = int(camera["width"])
        self._height = int(camera["height"])
        self._horizontal_fov = float(camera["horizontal_fov"])
        self._rgb_rate = float(camera["rgb_rate"])
        self._depth_rate = float(camera["depth_rate"])
        self._depth_min = float(camera["depth_min"])
        self._depth_max = float(camera["depth_max"])
        self._points_enabled = bool(config.get("points_enabled", True))
        self._enabled = True
        self._lock = threading.RLock()
        self._gz_active: set[str] = set()
        self._last_rgb_stamp: Optional[float] = None
        self._last_depth_stamp: Optional[float] = None
        self._last_intrinsics = self._default_intrinsics()
        self._publishers: Dict[str, Any] = {}
        self._gz_topics = {
            "rgb": f"{self._topic_base}/image",
            "depth": f"{self._topic_base}/depth_image",
            "info": f"{self._topic_base}/camera_info",
        }
        with self._lock:
            self._create_publishers_locked()
            self._sync_demand_locked()

    @property
    def enabled(self) -> bool:
        """Признак включённой камеры."""
        with self._lock:
            return self._enabled

    @property
    def points_enabled(self) -> bool:
        """Признак включённого потока облака точек."""
        with self._lock:
            return self._points_enabled

    def _default_intrinsics(self) -> Tuple[float, float, float, float]:
        """Пиксельная калибровка по горизонтальному FOV до прихода CameraInfo."""
        fx = self._width / (2.0 * math.tan(self._horizontal_fov / 2.0))
        return fx, fx, self._width / 2.0, self._height / 2.0

    def _create_publishers_locked(self) -> None:
        """Создаёт ROS-публикаторы включённых потоков."""
        node = self._node
        if "rgb" not in self._publishers:
            self._publishers["rgb"] = node.create_publisher(
                Image, f"/cameras/{self.id}/rgb", _qos_default()
            )
        if "depth" not in self._publishers:
            self._publishers["depth"] = node.create_publisher(
                Image, f"/cameras/{self.id}/depth", _qos_default()
            )
        if "info" not in self._publishers:
            self._publishers["info"] = node.create_publisher(
                CameraInfo, f"/cameras/{self.id}/camera_info", _qos_default()
            )
        if self._points_enabled and "points" not in self._publishers:
            self._publishers["points"] = node.create_publisher(
                PointCloud2, f"/cameras/{self.id}/points", _qos_default()
            )
        if not self._points_enabled and "points" in self._publishers:
            self._destroy_publisher_locked("points")

    def _destroy_publisher_locked(self, kind: str) -> None:
        """Уничтожает ROS-публикатор указанного потока."""
        publisher = self._publishers.pop(kind, None)
        if publisher is None:
            return
        try:
            self._node.destroy_publisher(publisher)
        except Exception:
            pass

    def _destroy_all_publishers_locked(self) -> None:
        """Уничтожает все публикаторы камеры при выключении."""
        for kind in list(self._publishers):
            self._destroy_publisher_locked(kind)

    def _subscribed_count(self, kind: str) -> int:
        """Возвращает число ROS-подписчиков потока камеры."""
        publisher = self._publishers.get(kind)
        if publisher is None:
            return 0
        return int(publisher.get_subscription_count())

    def _subscribe_gz_locked(self, key: str) -> None:
        """Подписывает gz-transport на поток сенсора при наличии спроса."""
        if key in self._gz_active:
            return
        gz_node = self._node.gz_node
        if key == "rgb":
            gz_node.subscribe(GzImage, self._gz_topics[key], self._on_gz_rgb)
            self._last_rgb_stamp = None
        elif key == "depth":
            gz_node.subscribe(GzImage, self._gz_topics[key], self._on_gz_depth)
            self._last_depth_stamp = None
        else:
            gz_node.subscribe(GzCameraInfo, self._gz_topics[key], self._on_gz_info)
        self._gz_active.add(key)

    def _unsubscribe_gz_locked(self, key: str) -> None:
        """Отписывает gz-transport от потока сенсора без спроса."""
        if key not in self._gz_active:
            return
        try:
            self._node.gz_node.unsubscribe(self._gz_topics[key])
        except Exception:
            pass
        self._gz_active.discard(key)

    def _sync_demand_locked(self) -> None:
        """Приводит подписки gz-transport в соответствие спросу ROS-потребителей.

        Gazebo рендерит сенсор только при наличии подписчика на его поток,
        поэтому без подписчиков RGB, глубины, CameraInfo и точек подписки
        снимаются, а при появлении первого потребителя восстанавливаются.
        """
        if not self._enabled:
            self._unsubscribe_locked()
            return
        need_points = (
            self._points_enabled and self._subscribed_count("points") > 0
        )
        need_depth = self._subscribed_count("depth") > 0
        need_rgb = self._subscribed_count("rgb") > 0
        need_info = self._subscribed_count("info") > 0
        demands = {
            "rgb": need_rgb,
            "depth": need_depth or need_points,
            "info": need_info or need_points,
        }
        for key, needed in demands.items():
            if needed:
                self._subscribe_gz_locked(key)
            else:
                self._unsubscribe_gz_locked(key)

    def _unsubscribe_locked(self) -> None:
        """Отписывается от gz-transport, чтобы Gazebo не рендерил сенсор."""
        for key in list(self._gz_active):
            self._unsubscribe_gz_locked(key)

    def set_enabled(self, enabled: bool) -> None:
        """Включает или выключает камеру вместе со всеми потоками."""
        with self._lock:
            self._enabled = bool(enabled)
            if self._enabled:
                self._last_rgb_stamp = None
                self._last_depth_stamp = None
                self._create_publishers_locked()
                self._sync_demand_locked()
            else:
                self._unsubscribe_locked()
                self._destroy_all_publishers_locked()
                self._last_rgb_stamp = None
                self._last_depth_stamp = None

    def set_points_enabled(self, enabled: bool) -> None:
        """Независимо включает или выключает поток облака точек."""
        with self._lock:
            self._points_enabled = bool(enabled)
            if self._enabled:
                if self._points_enabled:
                    if "points" not in self._publishers:
                        self._publishers["points"] = self._node.create_publisher(
                            PointCloud2, f"/cameras/{self.id}/points", _qos_default()
                        )
                else:
                    self._destroy_publisher_locked("points")
                self._sync_demand_locked()

    def _should_publish(self, last: Optional[float], current: float, rate: float) -> bool:
        """Прореживает поток по симуляционным меткам времени."""
        if last is not None:
            delta = current - last
            if delta <= 1e-9:
                return False
            if delta < (0.85 / max(rate, 1e-6)):
                return False
        return True

    def _on_gz_rgb(self, msg: Any) -> None:
        """Публикует RGB-кадр в sensor_msgs/Image (rgb8)."""
        try:
            with self._lock:
                rgb_pub = self._publishers.get("rgb")
                if not self._enabled or rgb_pub is None or not rgb_pub.get_subscription_count():
                    return
                fmt = int(msg.pixel_format_type)
                if fmt != RGB_INT8:
                    self._node.get_logger().warning(
                        f"Камера '{self.id}': неожиданный формат RGB Gazebo {fmt}, ожидался RGB_INT8"
                    )
                    return
                width, height = int(msg.width), int(msg.height)
                if width <= 0 or height <= 0:
                    return
                data = bytes(msg.data)
                expected = width * height * 3
                if len(data) != expected:
                    self._node.get_logger().warning(
                        f"Камера '{self.id}': размер RGB {len(data)} не равен {expected}"
                    )
                    return
                sec, nsec = _stamp_from_gz(msg.header)
                stamp_sec = _stamp_seconds(sec, nsec)
                if not self._should_publish(self._last_rgb_stamp, stamp_sec, self._rgb_rate):
                    return
                self._last_rgb_stamp = stamp_sec
                out = Image()
                out.header.stamp.sec = sec
                out.header.stamp.nanosec = nsec
                out.header.frame_id = self.optical_frame
                out.height = height
                out.width = width
                out.encoding = "rgb8"
                out.is_bigendian = 0
                out.step = width * 3
                out.data = data
                rgb_pub.publish(out)
        except Exception as exc:  # pragma: no cover - защита потока gz-transport
            self._node.get_logger().error(
                f"Камера '{self.id}': ошибка публикации RGB: {exc}"
            )

    def _convert_depth(self, msg: Any) -> Optional[np.ndarray]:
        """Преобразует глубину Gazebo R_FLOAT32 в метры с NaN для невалидных."""
        fmt = int(msg.pixel_format_type)
        if fmt != R_FLOAT32:
            self._node.get_logger().warning(
                f"Камера '{self.id}': неожиданный формат глубины Gazebo {fmt}, ожидался R_FLOAT32"
            )
            return None
        width, height = int(msg.width), int(msg.height)
        if width <= 0 or height <= 0:
            return None
        data = bytes(msg.data)
        expected = width * height * 4
        if len(data) != expected:
            self._node.get_logger().warning(
                f"Камера '{self.id}': размер глубины {len(data)} не равен {expected}"
            )
            return None
        raw = np.frombuffer(data, dtype="<f4")
        depth = raw.reshape(height, width).astype(np.float32, copy=True)
        valid = (
            np.isfinite(depth)
            & (depth > 0.0)
            & (depth >= self._depth_min)
            & (depth <= self._depth_max)
        )
        converted = np.where(valid, depth, np.nan).astype("<f4", copy=False)
        return converted

    def _compute_points(self, depth: np.ndarray) -> np.ndarray:
        """Вычисляет организованное облако XYZ в оптическом кадре камеры."""
        height, width = depth.shape
        fx, fy, cx, cy = self._last_intrinsics
        u = np.arange(width, dtype=np.float32)
        v = np.arange(height, dtype=np.float32)
        xx = (u - np.float32(cx)) / np.float32(fx)
        yy = (v - np.float32(cy)) / np.float32(fy)
        x = xx[None, :] * depth
        y = yy[:, None] * depth
        points = np.empty((height, width, 3), dtype="<f4")
        points[:, :, 0] = x
        points[:, :, 1] = y
        points[:, :, 2] = depth
        return points

    def _on_gz_depth(self, msg: Any) -> None:
        """Публикует 32FC1-глубину в метрах и опционально PointCloud2."""
        try:
            with self._lock:
                if not self._enabled:
                    return
                depth_pub = self._publishers.get("depth")
                points_pub = self._publishers.get("points")
                need_points = bool(
                    self._points_enabled
                    and points_pub is not None
                    and points_pub.get_subscription_count()
                )
                need_depth = bool(
                    depth_pub is not None and depth_pub.get_subscription_count()
                )
                if not need_points and not need_depth:
                    return
                sec, nsec = _stamp_from_gz(msg.header)
                stamp_sec = _stamp_seconds(sec, nsec)
                if not self._should_publish(self._last_depth_stamp, stamp_sec, self._depth_rate):
                    return
                depth = self._convert_depth(msg)
                if depth is None:
                    return
                self._last_depth_stamp = stamp_sec
                height, width = depth.shape

                if need_depth:
                    depth_msg = Image()
                    depth_msg.header.stamp.sec = sec
                    depth_msg.header.stamp.nanosec = nsec
                    depth_msg.header.frame_id = self.optical_frame
                    depth_msg.height = height
                    depth_msg.width = width
                    depth_msg.encoding = "32FC1"
                    depth_msg.is_bigendian = 0
                    depth_msg.step = width * 4
                    depth_msg.data = depth.tobytes(order="C")
                    depth_pub.publish(depth_msg)

                if need_points:
                    points = self._compute_points(depth)
                    cloud = PointCloud2()
                    cloud.header.stamp.sec = sec
                    cloud.header.stamp.nanosec = nsec
                    cloud.header.frame_id = self.optical_frame
                    cloud.height = height
                    cloud.width = width
                    cloud.is_bigendian = False
                    cloud.is_dense = False
                    field_specs = (
                        ("x", 0),
                        ("y", 4),
                        ("z", 8),
                    )
                    for name, offset in field_specs:
                        field = PointField()
                        field.name = name
                        field.offset = offset
                        field.datatype = PointField.FLOAT32
                        field.count = 1
                        cloud.fields.append(field)
                    cloud.point_step = 12
                    cloud.row_step = width * 12
                    cloud.data = points.tobytes(order="C")
                    points_pub.publish(cloud)
        except Exception as exc:  # pragma: no cover - защита потока gz-transport
            self._node.get_logger().error(
                f"Камера '{self.id}': ошибка публикации глубины/облака: {exc}"
            )

    def _on_gz_info(self, msg: Any) -> None:
        """Публикует CameraInfo с frame_id = optical_frame из профиля."""
        try:
            with self._lock:
                info_pub = self._publishers.get("info")
                if not self._enabled or info_pub is None:
                    return
                sec, nsec = _stamp_from_gz(msg.header)
                width = int(msg.width) or self._width
                height = int(msg.height) or self._height
                k = [float(v) for v in msg.intrinsics.k]
                p = [float(v) for v in msg.projection.p]
                if len(k) == 9:
                    self._last_intrinsics = (k[0], k[4], k[2], k[5])
                else:
                    k = [0.0] * 9
                    fx, fy, cx, cy = self._default_intrinsics()
                    k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
                if len(p) != 12:
                    fx, fy, cx, cy = self._last_intrinsics
                    p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
                d = [float(v) for v in msg.distortion.k]
                if len(d) < 5:
                    d = d + [0.0] * (5 - len(d))
                elif len(d) > 5:
                    d = d[:5]
                r = [float(v) for v in msg.rectification_matrix]
                if len(r) != 9:
                    r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                if not info_pub.get_subscription_count():
                    return
                out = CameraInfo()
                out.header.stamp.sec = sec
                out.header.stamp.nanosec = nsec
                out.header.frame_id = self.optical_frame
                out.width = width
                out.height = height
                out.distortion_model = "plumb_bob"
                out.d = d
                out.k = k
                out.r = r
                out.p = p
                info_pub.publish(out)
        except Exception as exc:  # pragma: no cover - защита потока gz-transport
            self._node.get_logger().error(
                f"Камера '{self.id}': ошибка публикации CameraInfo: {exc}"
            )

    def destroy(self) -> None:
        """Закрывает подписки и публикаторы камеры."""
        with self._lock:
            self._unsubscribe_locked()
            self._destroy_all_publishers_locked()


class CamerasNode(Node):
    """ROS 2 узел публикации RGB-D камер и управления их потоками."""

    def __init__(self) -> None:
        super().__init__("iiwa_cameras")
        self.declare_parameter("camera_configs", "[]")
        raw_configs = str(self.get_parameter("camera_configs").value)
        try:
            configs = json.loads(raw_configs)
        except json.JSONDecodeError as exc:
            raise ValueError(f"Некорректный JSON параметра camera_configs: {exc}") from exc
        if not isinstance(configs, list):
            raise ValueError("Параметр camera_configs должен быть JSON-списком камер")

        self.gz_node = gz_transport.Node()
        self._cameras: Dict[str, CameraRuntime] = {}
        self._static_tf_pub = StaticTransformBroadcaster(self)
        world_transforms = []
        for config in configs:
            if not isinstance(config, dict) or "id" not in config:
                raise ValueError("Каждая запись camera_configs должна быть словарём с ключом id")
            camera = CameraRuntime(self, config)
            self._cameras[camera.id] = camera
            mount = config.get("mount") or {}
            if mount.get("kind") == "world":
                transform = TransformStamped()
                transform.header.stamp = self.get_clock().now().to_msg()
                transform.header.frame_id = "world"
                transform.child_frame_id = camera.optical_frame
                position = mount.get("position") or [0.0, 0.0, 0.0]
                orientation = mount.get("orientation") or [0.0, 0.0, 0.0, 1.0]
                transform.transform.translation.x = float(position[0])
                transform.transform.translation.y = float(position[1])
                transform.transform.translation.z = float(position[2])
                transform.transform.rotation.x = float(orientation[0])
                transform.transform.rotation.y = float(orientation[1])
                transform.transform.rotation.z = float(orientation[2])
                transform.transform.rotation.w = float(orientation[3])
                world_transforms.append(transform)
            self.get_logger().info(
                f"Камера '{camera.id}': optical_frame={camera.optical_frame}, "
                f"points_enabled={camera.points_enabled}, поток={config.get('topic_base')}"
            )
        if world_transforms:
            self._static_tf_pub.sendTransform(world_transforms)
        if not self._cameras:
            self.get_logger().warning("Активные камеры в профиле не заданы.")
        self.create_service(ControlCamera, "/cameras/control", self._handle_control)
        self._tf_timer = self.create_timer(0.5, self._publish_static_tf)
        self._demand_timer = self.create_timer(0.1, self._update_demands)
        self._world_transforms = world_transforms

    def _update_demands(self) -> None:
        """Синхронизирует подписки gz-transport с активными ROS-подписчиками."""
        for camera in list(self._cameras.values()):
            try:
                with camera._lock:
                    camera._sync_demand_locked()
            except Exception as exc:  # pragma: no cover - защита таймера
                self.get_logger().warning(
                    f"Камера '{camera.id}': ошибка обновления спроса: {exc}"
                )

    def _publish_static_tf(self) -> None:
        """Повторно публикует статические TF верхних камер с текущим временем."""
        if not self._world_transforms:
            return
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for source in self._world_transforms:
            copy = TransformStamped()
            copy.header.stamp = stamp
            copy.header.frame_id = source.header.frame_id
            copy.child_frame_id = source.child_frame_id
            copy.transform = source.transform
            transforms.append(copy)
        self._static_tf_pub.sendTransform(transforms)

    def _response(
        self,
        response: ControlCamera.Response,
        *,
        success: bool,
        code: str,
        message: str,
        camera: Optional[CameraRuntime],
    ) -> ControlCamera.Response:
        """Заполняет ответ сервиса управления камерой."""
        response.success = bool(success)
        response.code = code
        response.message = message
        if camera is not None:
            response.enabled = bool(camera.enabled)
            response.points_enabled = bool(camera.points_enabled)
        else:
            response.enabled = False
            response.points_enabled = False
        return response

    def _handle_control(
        self,
        request: ControlCamera.Request,
        response: ControlCamera.Response,
    ) -> ControlCamera.Response:
        """Обрабатывает операции status/enable/disable/enable_points/disable_points."""
        camera_id = str(request.id).strip()
        operation = str(request.operation).strip().lower()
        camera = self._cameras.get(camera_id)
        if camera is None:
            return self._response(
                response,
                success=False,
                code="CAMERA_NOT_FOUND",
                message=(
                    f"Камера '{camera_id}' не запущена или отсутствует в активном профиле"
                ),
                camera=None,
            )
        if operation == "status":
            return self._response(
                response,
                success=True,
                code="OK",
                message=f"Камера '{camera_id}': enabled={camera.enabled}, points_enabled={camera.points_enabled}",
                camera=camera,
            )
        if operation == "enable":
            camera.set_enabled(True)
            return self._response(
                response,
                success=True,
                code="OK",
                message=f"Камера '{camera_id}' включена",
                camera=camera,
            )
        if operation == "disable":
            camera.set_enabled(False)
            return self._response(
                response,
                success=True,
                code="OK",
                message=f"Камера '{camera_id}' выключена",
                camera=camera,
            )
        if operation == "enable_points":
            camera.set_points_enabled(True)
            return self._response(
                response,
                success=True,
                code="OK",
                message=f"Поток облака точек камеры '{camera_id}' включён",
                camera=camera,
            )
        if operation == "disable_points":
            camera.set_points_enabled(False)
            return self._response(
                response,
                success=True,
                code="OK",
                message=f"Поток облака точек камеры '{camera_id}' выключен",
                camera=camera,
            )
        return self._response(
            response,
            success=False,
            code="INVALID_OPERATION",
            message=(
                f"Неизвестная операция '{request.operation}' для камеры '{camera_id}'; "
                "допустимы status, enable, disable, enable_points, disable_points"
            ),
            camera=camera,
        )

    def destroy_node(self) -> bool:
        """Отписывает gz-transport и освобождает ресурсы узла."""
        for camera in list(self._cameras.values()):
            try:
                camera.destroy()
            except Exception:
                pass
        self._cameras.clear()
        try:
            del self.gz_node
        except Exception:
            pass
        return super().destroy_node()


def main(argv=None) -> None:
    """Точка входа исполняемого файла iiwa_cameras."""
    rclpy.init(args=argv)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = CamerasNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        print(f"Ошибка запуска узла камер: {exc}", flush=True)
        raise
    finally:
        try:
            executor.shutdown(timeout_sec=0.5)
        except BaseException:
            pass
        if node is not None:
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
