"""Мост между публичным графом ROS и изолированным доменом привода.

Этап 08 держит gzserver с gz_ros2_control и JTC в отдельном ROS_DOMAIN_ID,
чтобы внешние клиенты не могли напрямую доставить команду контроллеру.
Мост запускается до подтверждения готовности симуляции и реплицирует только
необходимые данные:
- публичный граф → домен привода: robot_description, /clock, /tf, /tf_static,
  diff Planning Scene для MoveIt Servo;
- домен привода → публичный граф: /joint_states от joint_state_broadcaster.

Команды движения через мост не проходят: их принимает только Motion Manager
и его внутренний шлюз, проверяя владельца, режим, блокировку и свежесть.
"""

from __future__ import annotations

import os
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from moveit_msgs.msg import PlanningScene
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def _build_context(domain_id, signal_handlers: bool) -> Context:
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


class PublicBridgeNode(Node):
    """Публичная сторона моста: читает описание/TF/часы и отдаёт /joint_states."""

    def __init__(self, public_context: Context) -> None:
        super().__init__(
            "motion_domain_bridge_public",
            context=public_context,
            use_global_arguments=False,
        )
        self._cb = ReentrantCallbackGroup()
        self._drive_node: "DriveBridgeNode | None" = None
        qos_clock = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf_static = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._joints_pub = self.create_publisher(JointState, "/joint_states", qos_reliable)
        self.create_subscription(
            String, "/robot_description", self._on_robot_description, qos_latched,
            callback_group=self._cb,
        )
        self.create_subscription(
            Clock, "/clock", self._on_clock, qos_clock, callback_group=self._cb
        )
        self.create_subscription(
            PlanningScene, "/planning_scene", self._on_scene, qos_reliable,
            callback_group=self._cb,
        )
        self.create_subscription(
            TFMessage, "/tf", self._on_tf, qos_tf, callback_group=self._cb
        )
        self.create_subscription(
            TFMessage, "/tf_static", self._on_tf_static, qos_tf_static,
            callback_group=self._cb,
        )

    def attach_drive(self, drive_node: "DriveBridgeNode") -> None:
        """Подключает внутреннюю сторону моста."""
        self._drive_node = drive_node

    def publish_joints(self, msg: JointState) -> None:
        """Отдаёт состояние суставов из домена привода в публичный граф."""
        try:
            self._joints_pub.publish(msg)
        except Exception:
            pass

    def _on_robot_description(self, msg: String) -> None:
        if self._drive_node is not None:
            self._drive_node.publish_robot_description(msg)

    def _on_clock(self, msg: Clock) -> None:
        if self._drive_node is not None:
            self._drive_node.publish_clock(msg)

    def _on_scene(self, msg: PlanningScene) -> None:
        if self._drive_node is not None:
            self._drive_node.publish_scene(msg)

    def _on_tf(self, msg: TFMessage) -> None:
        if self._drive_node is not None:
            self._drive_node.publish_tf(msg, static=False)

    def _on_tf_static(self, msg: TFMessage) -> None:
        if self._drive_node is not None:
            self._drive_node.publish_tf(msg, static=True)


class DriveBridgeNode(Node):
    """Сторона домена привода: отдаёт описание/TF/часы и читает /joint_states."""

    def __init__(self, public_node: PublicBridgeNode, drive_context: Context) -> None:
        super().__init__(
            "motion_domain_bridge_drive",
            context=drive_context,
            use_global_arguments=False,
        )
        self._cb = ReentrantCallbackGroup()
        self._public = public_node
        qos_clock = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        qos_reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf_static = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._description_pub = self.create_publisher(String, "/robot_description", qos_latched)
        self._clock_pub = self.create_publisher(Clock, "/clock", qos_clock)
        self._scene_pub = self.create_publisher(PlanningScene, "/planning_scene", qos_reliable)
        self._tf_pub = self.create_publisher(TFMessage, "/tf", qos_tf)
        self._tf_static_pub = self.create_publisher(TFMessage, "/tf_static", qos_tf_static)
        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, qos_reliable,
            callback_group=self._cb,
        )

    def _on_joint_states(self, msg: JointState) -> None:
        self._public.publish_joints(msg)

    def publish_robot_description(self, msg: String) -> None:
        try:
            self._description_pub.publish(msg)
        except Exception:
            pass

    def publish_clock(self, msg: Clock) -> None:
        try:
            self._clock_pub.publish(msg)
        except Exception:
            pass

    def publish_scene(self, msg: PlanningScene) -> None:
        try:
            self._scene_pub.publish(msg)
        except Exception:
            pass

    def publish_tf(self, msg: TFMessage, static: bool = False) -> None:
        try:
            if static:
                self._tf_static_pub.publish(msg)
            else:
                self._tf_pub.publish(msg)
        except Exception:
            pass


def main() -> None:
    """Точка входа моста доменов."""
    drive_domain = int(os.environ.get("IIWA_MOTION_DRIVE_DOMAIN", "0") or 0)
    public_ctx = _build_context(None, signal_handlers=True)
    drive_ctx = None
    public_node = None
    drive_node = None
    public_executor = None
    drive_executor = None
    try:
        drive_ctx = _build_context(drive_domain, signal_handlers=False)
        public_node = PublicBridgeNode(public_ctx)
        drive_node = DriveBridgeNode(public_node, drive_ctx)
        public_node.attach_drive(drive_node)
        public_executor = MultiThreadedExecutor(num_threads=2, context=public_ctx)
        public_executor.add_node(public_node)
        drive_executor = SingleThreadedExecutor(context=drive_ctx)
        drive_executor.add_node(drive_node)
        def _spin_drive() -> None:
            """Крутит исполнитель домена привода до штатного завершения.

            Транзиентная ошибка исполнителя при смене участника DDS (например,
            после перезапуска gzserver) не должна навсегда останавливать
            передачу /joint_states из домена привода в публичный граф.
            """
            while drive_ctx.ok():
                try:
                    drive_executor.spin_once(timeout_sec=0.1)
                except KeyboardInterrupt:
                    break
                except Exception as exc:  # noqa: BLE001
                    if drive_ctx.ok():
                        print(
                            "Ошибка исполнителя домена привода моста движения: "
                            f"{exc}",
                            file=sys.stderr,
                            flush=True,
                        )
                        time.sleep(0.05)

        drive_thread = threading.Thread(
            target=_spin_drive, daemon=True, name="motion_bridge_drive"
        )
        drive_thread.start()
        while public_ctx.ok():
            try:
                public_executor.spin_once(timeout_sec=0.1)
            except KeyboardInterrupt:
                break
            except Exception as exc:  # noqa: BLE001
                if public_ctx.ok():
                    print(
                        "Ошибка исполнителя публичного графа моста движения: "
                        f"{exc}",
                        file=sys.stderr,
                        flush=True,
                    )
                    time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        for executor in (public_executor, drive_executor):
            if executor is not None:
                try:
                    executor.shutdown()
                except Exception:
                    pass
        for node in (public_node, drive_node):
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
        if drive_ctx is not None:
            try:
                rclpy.shutdown(context=drive_ctx)
            except Exception:
                pass
        try:
            rclpy.shutdown(context=public_ctx)
        except Exception:
            pass


if __name__ == "__main__":
    main()
