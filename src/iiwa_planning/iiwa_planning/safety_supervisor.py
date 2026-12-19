"""Независимый узел защитного останова в изолированном домене привода.

Узел не использует Motion Manager и его StopController: по запросу
/motion_drive/safety_stop он сам публикует удерживающую команду контроллеру
JTC в домене привода и проверяет подтверждение по свежим /joint_states.
"""

from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from iiwa_msgs.srv import RequestSafetyStop

_JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]


class SafetySupervisorNode(Node):
    """Независимый защитный останов: реальная удерживающая команда JTC."""

    def __init__(self) -> None:
        super().__init__("motion_safety_supervisor")
        self.declare_parameter("confirm_timeout", 0.6)
        self.declare_parameter("stale_timeout", 0.3)
        self.declare_parameter("velocity_threshold", 0.05)
        self.declare_parameter("command_burst", 3)
        self.declare_parameter("command_interval", 0.01)
        self._confirm_timeout = max(0.05, float(self.get_parameter("confirm_timeout").value))
        self._stale_timeout = max(0.05, float(self.get_parameter("stale_timeout").value))
        self._velocity_threshold = max(0.0, float(self.get_parameter("velocity_threshold").value))
        self._command_burst = max(1, int(self.get_parameter("command_burst").value))
        self._command_interval = max(0.0, float(self.get_parameter("command_interval").value))
        self._lock = threading.Lock()
        self._positions: dict[str, float] = {}
        self._velocities: dict[str, float] = {}
        self._updated: dict[str, float] = {}
        self._cb_group = ReentrantCallbackGroup()
        qos_cmd = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_state = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self._command_pub = self.create_publisher(
            JointTrajectory, "/iiwa_arm_controller/joint_trajectory", qos_cmd
        )
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, qos_state,
            callback_group=self._cb_group,
        )
        self.create_service(
            RequestSafetyStop,
            "/motion_drive/safety_stop",
            self._handle_safety_stop,
            callback_group=self._cb_group,
        )
        self.get_logger().info("Независимый узел защитного останова готов")

    def _on_joint_states(self, msg: JointState) -> None:
        """Запоминает свежие измерения суставов для защитного удержания."""
        now = time.monotonic()
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                key = str(name)
                if key in _JOINT_NAMES and math.isfinite(float(position)):
                    self._positions[key] = float(position)
                    self._updated[key] = now
            for name, velocity in zip(msg.name, msg.velocity):
                key = str(name)
                if key in _JOINT_NAMES and math.isfinite(float(velocity)):
                    self._velocities[key] = float(velocity)

    def _hold_positions(self, requested: list[float]) -> tuple[list[float] | None, list[str]]:
        """Возвращает позиции удержания и список отсутствующих суставов."""
        if len(requested) == 7 and all(math.isfinite(float(v)) for v in requested):
            return [float(v) for v in requested], []
        with self._lock:
            missing = [name for name in _JOINT_NAMES if name not in self._positions]
            if missing:
                return None, missing
            return [self._positions[name] for name in _JOINT_NAMES], []

    def _wait_subscriber(self, timeout: float = 1.0) -> bool:
        """Дожидается подписчика топика команд JTC в домене привода."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self._command_pub.get_subscription_count() > 0:
                return True
            time.sleep(0.02)
        return self._command_pub.get_subscription_count() > 0

    def _send_hold(self, positions: list[float]) -> bool:
        """Публикует реальную удерживающую команду контроллеру JTC."""
        if not self._wait_subscriber(timeout=1.0):
            return False
        msg = JointTrajectory()
        msg.joint_names = list(_JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in positions]
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 0
        msg.points.append(point)
        for _ in range(self._command_burst):
            self._command_pub.publish(msg)
            if self._command_interval > 0.0:
                time.sleep(self._command_interval)
        return True

    def _confirm_stop(self) -> tuple[bool, float]:
        """Проверяет неподвижность по свежим измерениям независимого узла."""
        started = time.monotonic()
        deadline = started + self._confirm_timeout
        stable_since = None
        max_velocity = float("inf")
        while time.monotonic() < deadline:
            now = time.monotonic()
            with self._lock:
                fresh = all(
                    name in self._positions
                    and name in self._velocities
                    and now - self._updated.get(name, 0.0) <= self._stale_timeout
                    for name in _JOINT_NAMES
                )
                velocities = [abs(self._velocities.get(name, float("inf"))) for name in _JOINT_NAMES]
            if fresh:
                max_velocity = max(velocities) if velocities else float("inf")
                if max_velocity <= self._velocity_threshold:
                    if stable_since is None:
                        stable_since = now
                    elif now - stable_since >= 0.05:
                        return True, max_velocity
                else:
                    stable_since = None
            else:
                max_velocity = float("inf")
                stable_since = None
            time.sleep(0.01)
        return False, 0.0 if math.isinf(max_velocity) else max_velocity

    def _handle_safety_stop(self, request, response):
        """Обработчик независимого защитного останова."""
        positions, missing = self._hold_positions(list(request.hold_positions))
        response.success = False
        response.code = "SAFETY_NO_STATE"
        response.message = "Независимый защитный останов не выполнен"
        response.command_sent = False
        response.stop_confirmed = False
        response.joint_names = list(_JOINT_NAMES)
        response.positions = positions or []
        response.max_velocity = 0.0
        if positions is None:
            response.message = (
                "Нет измерений суставов для защитного удержания: "
                + ", ".join(missing)
            )
            self.get_logger().error(response.message)
            return response
        command_sent = self._send_hold(positions)
        response.command_sent = bool(command_sent)
        response.positions = [float(v) for v in positions]
        if not command_sent:
            response.code = "SAFETY_DRIVER_UNAVAILABLE"
            response.message = (
                "Контроллер JTC в домене привода недоступен для защитной команды"
            )
            self.get_logger().error(response.message)
            return response
        confirmed, max_velocity = self._confirm_stop()
        response.stop_confirmed = bool(confirmed)
        response.max_velocity = float(max_velocity)
        response.success = True
        response.code = "SAFETY_STOP_CONFIRMED" if confirmed else "SAFETY_STOP_SENT"
        response.message = (
            "Независимый защитный останов подтверждён свежими измерениями"
            if confirmed
            else "Независимая защитная команда удержания отправлена контроллеру; "
            "подтверждение покоя по свежим данным не получено"
        )
        self.get_logger().warn(
            f"[safety_stop] {request.fault_code}: {request.reason}; "
            f"command_sent={command_sent}, confirmed={confirmed}, "
            f"max_velocity={max_velocity:.4f}"
        )
        return response


def main(args=None) -> None:
    """Точка входа независимого узла защитного останова."""
    rclpy.init(args=args)
    node = SafetySupervisorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
