"""ROS-узел спавна камер Webots через сервис Ros2Supervisor.

Документация Webots:
  Camera:      https://cyberbotics.com/doc/reference/camera
  RangeFinder: https://cyberbotics.com/doc/reference/rangefinder
"""

import json
from typing import List

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future

from iiwa_utils.camera_config import (
    CameraConfig,
    build_robot_proto,
    load_camera_config,
)


class CameraSpawner(Node):
    """Спавнит камеры в Webots через /Ros2Supervisor/spawn_node_from_string.

    Параметры ROS-ноды:
        camera_configs (string): JSON-массив абсолютных путей к YAML-файлам камер.
    """

    def __init__(self):
        super().__init__("camera_spawner")
        # Импортируем интерфейс Webots только при запуске узла, не при импорте модуля.
        from webots_ros2_msgs.srv import SpawnNodeFromString

        self._spawn_srv = SpawnNodeFromString

        self.declare_parameter("camera_configs", "[]")
        configs_json = (
            self.get_parameter("camera_configs")
            .get_parameter_value()
            .string_value
        )
        config_paths: List[str] = json.loads(configs_json)

        self._pending: List[CameraConfig] = []
        for path in config_paths:
            try:
                cfg = load_camera_config(path)
                self._pending.append(cfg)
                self.get_logger().info(f"Загружена камера: '{cfg.name}' из {path}")
            except Exception as e:
                self.get_logger().error(f"Не удалось загрузить камеру '{path}': {e}")

        if not self._pending:
            self.get_logger().info("Камеры для спавна отсутствуют.")
            return

        self._in_flight = False

        self._client = self.create_client(
            SpawnNodeFromString, "/Ros2Supervisor/spawn_node_from_string"
        )

        self.get_logger().info("Ожидание /Ros2Supervisor/spawn_node_from_string...")
        while not self._client.wait_for_service(timeout_sec=10.0):
            self.get_logger().warning(
                "Сервис /Ros2Supervisor/spawn_node_from_string недоступен, повтор..."
            )

        self._timer = self.create_timer(0.1, self._tick)

    def _tick(self):
        """Отправляет следующую камеру в сервис спавна."""
        if not self._pending:
            self.get_logger().info("Все камеры заспавнены.")
            self._timer.cancel()
            return

        if self._in_flight:
            return

        cfg = self._pending[0]
        proto = build_robot_proto(cfg)

        self.get_logger().info(f"Спавн камеры '{cfg.name}'...")
        self.get_logger().debug(f"PROTO:\n{proto}")

        req = self._spawn_srv.Request(data=proto, check_fields=True)
        self._in_flight = True
        future = self._client.call_async(req)
        future.add_done_callback(lambda f: self._on_spawned(f, cfg))

    def _on_spawned(self, future: Future, cfg: CameraConfig):
        """Обрабатывает результат асинхронного вызова спавна."""
        try:
            response = future.result()
            self.get_logger().info(f"Камера '{cfg.name}' заспавнена: {response}")
        except Exception as e:
            self.get_logger().error(f"Не удалось заспавнить камеру '{cfg.name}': {e}")
        finally:
            self._pending.pop(0)
            self._in_flight = False


def main(args=None):
    """Точка входа исполняемого узла CameraSpawner."""
    node = None
    try:
        rclpy.init(args=args)
        node = CameraSpawner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
