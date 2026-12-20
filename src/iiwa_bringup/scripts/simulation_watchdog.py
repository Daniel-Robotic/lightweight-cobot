#!/usr/bin/env python3
"""Узел-сторож готовности симуляции Gazebo Harmonic (этап 03).

Сторож работает по системным монотонным часам, а не по /clock: он должен
завершать запуск по таймауту даже при отсутствии или остановке симуляционного
времени. Движение не разрешается, пока не появились /clock, TF робота,
состояния joint1…joint7 и активный контроллер iiwa_arm_controller.
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from controller_manager_msgs.srv import ListControllers


READY_MARKER = "Готовность симуляции Gazebo подтверждена"
TIMEOUT_MARKER = "Таймаут готовности симуляции Gazebo"
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
REQUIRED_TF_FRAMES = (
    "base_link",
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
    "link7",
    "tcp",
)


class ReadinessWatchdog(Node):
    """Проверяет условия готовности Gazebo и контроллера и следит за таймаутом."""

    def __init__(self, timeout: float, controller_domain: int | None = None) -> None:
        super().__init__("simulation_watchdog")
        self.timeout = float(timeout)
        self._controller_domain = controller_domain
        self._drive_context = None
        self._drive_node = None
        self._drive_executor = None
        self._drive_thread = None
        self.started_at = time.monotonic()
        self.ready = False
        self.failure_reason: str | None = None

        self._clock_min: float | None = None
        self._clock_max: float | None = None
        self._joint_names: set[str] = set()
        self._joints_valid = False
        self._tf_frames: set[str] = set()
        self._controllers_ok = False
        self._controller_summary = "сервис ещё не ответил"
        self._list_pending = False

        qos_clock = QoSProfile(
            depth=50,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_joints = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        qos_tf_static = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Clock, "/clock", self._on_clock, qos_clock)
        self.create_subscription(JointState, "/joint_states", self._on_joints, qos_joints)
        self.create_subscription(TFMessage, "/tf", self._on_tf, qos_tf)
        self.create_subscription(TFMessage, "/tf_static", self._on_tf_static, qos_tf_static)
        if controller_domain is None:
            self._manager = self.create_client(
                ListControllers, "/controller_manager/list_controllers"
            )
        else:
            # В изолированном профиле этапа 08 controller_manager находится в
            # отдельном домене привода; опрашиваем его из второго контекста.
            self._drive_context = Context()
            try:
                from rclpy.signals import SignalHandlerOptions

                rclpy.init(
                    context=self._drive_context,
                    domain_id=int(controller_domain),
                    signal_handler_options=SignalHandlerOptions.NO,
                )
            except Exception:
                rclpy.init(context=self._drive_context, domain_id=int(controller_domain))
            self._drive_node = Node(
                "simulation_watchdog_drive",
                context=self._drive_context,
                use_global_arguments=False,
            )
            self._manager = self._drive_node.create_client(
                ListControllers, "/controller_manager/list_controllers"
            )
            self._drive_executor = SingleThreadedExecutor(context=self._drive_context)
            self._drive_executor.add_node(self._drive_node)
            self._drive_thread = threading.Thread(
                target=self._drive_executor.spin,
                daemon=True,
                name="watchdog_drive_executor",
            )
            self._drive_thread.start()
        self.create_timer(0.25, self._poll)

    def _on_clock(self, msg: Clock) -> None:
        """Запоминает диапазон полученного симуляционного времени."""
        value = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if self._clock_min is None or value < self._clock_min:
            self._clock_min = value
        if self._clock_max is None or value > self._clock_max:
            self._clock_max = value

    def _on_joints(self, msg: JointState) -> None:
        """Проверяет наличие конечных положений всех семи суставов."""
        self._joint_names.update(msg.name)
        positions = {
            name: float(position)
            for name, position in zip(msg.name, msg.position)
        }
        self._joints_valid = all(
            name in positions and math.isfinite(positions[name])
            for name in JOINT_NAMES
        )

    def _on_tf(self, msg: TFMessage) -> None:
        """Собирает кадры динамических преобразований TF."""
        for transform in msg.transforms:
            self._tf_frames.add(transform.child_frame_id)

    def _on_tf_static(self, msg: TFMessage) -> None:
        """Собирает кадры статических преобразований TF."""
        for transform in msg.transforms:
            self._tf_frames.add(transform.child_frame_id)

    def shutdown_drive(self) -> None:
        """Останавливает вспомогательный контекст опроса домена привода."""
        if self._drive_executor is not None:
            try:
                self._drive_executor.shutdown()
            except Exception:
                pass
        if self._drive_thread is not None:
            # Сначала дожидаемся выхода spin(), иначе destroy_node()/shutdown()
            # разрушают контекст параллельно с потоком исполнителя.
            try:
                self._drive_thread.join(timeout=5.0)
            except Exception:
                pass
        if self._drive_node is not None:
            try:
                self._drive_node.destroy_node()
            except Exception:
                pass
        if self._drive_context is not None:
            try:
                rclpy.shutdown(context=self._drive_context)
            except Exception:
                pass

    def _controllers_response(self, future) -> None:
        """Разбирает ответ сервиса controller_manager."""
        self._list_pending = False
        try:
            response = future.result()
        except Exception as exc:  # pragma: no cover - диагностический путь rclpy
            self._controller_summary = f"ошибка сервиса: {exc}"
            self._controllers_ok = False
            return
        if response is None:
            return
        controllers = [
            (item.name, item.type, item.state)
            for item in response.controller
        ]
        self._controller_summary = (
            ", ".join(f"{name}={state}" for name, _type, state in controllers)
            if controllers
            else "контроллеры не загружены"
        )
        active = [
            (name, ctype)
            for name, ctype, state in controllers
            if state == "active"
        ]
        arm = [
            name
            for name, ctype in active
            if name == "iiwa_arm_controller" and "JointTrajectoryController" in ctype
        ]
        jsb = [name for name, _ctype in active if name == "joint_state_broadcaster"]
        others = [
            name
            for name, _ctype in active
            if name not in ("iiwa_arm_controller", "joint_state_broadcaster")
        ]
        self._controllers_ok = len(arm) == 1 and len(jsb) == 1 and not others

    def _missing_conditions(self) -> list[str]:
        """Возвращает русский список ещё не выполненных условий готовности."""
        missing: list[str] = []
        clock_ok = (
            self._clock_min is not None
            and self._clock_max is not None
            and (self._clock_max - self._clock_min) > 1e-6
        )
        if not clock_ok:
            missing.append("часы /clock (нет продвижения симуляционного времени)")
        missing_frames = [frame for frame in REQUIRED_TF_FRAMES if frame not in self._tf_frames]
        if missing_frames:
            missing.append(f"TF робота (нет кадров: {', '.join(missing_frames)})")
        if not self._joints_valid:
            missing_joints = [name for name in JOINT_NAMES if name not in self._joint_names]
            detail = (
                f"нет суставов: {', '.join(missing_joints)}"
                if missing_joints
                else "положения суставов не получены"
            )
            missing.append(f"состояния суставов /joint_states ({detail})")
        if not self._controllers_ok:
            missing.append(
                "активный контроллер iiwa_arm_controller и joint_state_broadcaster "
                f"(сейчас: {self._controller_summary})"
            )
        return missing

    def _poll(self) -> None:
        """Запрашивает controller_manager и проверяет готовность либо таймаут."""
        if self.ready or self.failure_reason is not None:
            return
        missing = self._missing_conditions()
        if not missing:
            self.ready = True
            self.get_logger().info(
                f"{READY_MARKER}: /clock, TF, /joint_states, "
                "iiwa_arm_controller и joint_state_broadcaster активны."
            )
            return
        # Не запускаем новый запрос после достижения готовности: висящий
        # клиентский запрос мог бы задержать штатное завершение сторожа.
        if self._manager.service_is_ready() and not self._list_pending:
            self._list_pending = True
            future = self._manager.call_async(ListControllers.Request())
            future.add_done_callback(self._controllers_response)

        elapsed = time.monotonic() - self.started_at
        if elapsed >= self.timeout:
            reason = (
                f"{TIMEOUT_MARKER} ({self.timeout:.1f} с): не готовы "
                + "; ".join(missing)
                + ". Переход на физический профиль FRI не выполняется."
            )
            self.failure_reason = reason
            self.get_logger().error(reason)

    def update(self) -> bool:
        """Повторяет проверку вне таймера и сообщает, пора ли завершать узел."""
        self._poll()
        return self.ready or self.failure_reason is not None


def main(argv: list[str] | None = None) -> int:
    """Точка входа исполняемого файла сторожа готовности."""
    parser = argparse.ArgumentParser(description="Сторож готовности симуляции Gazebo")
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--reason-file", default="")
    parser.add_argument(
        "--controller-domain",
        default="",
        help="ROS_DOMAIN_ID контроллера привода (пусто — текущий домен)",
    )
    args, _unknown = parser.parse_known_args(argv)
    controller_domain = None
    if str(args.controller_domain or "").strip():
        try:
            controller_domain = int(str(args.controller_domain).strip())
        except ValueError:
            print(
                f"Некорректный домен контроллера: {args.controller_domain!r}",
                flush=True,
            )
            return 2

    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        message = f"Некорректный таймаут готовности симуляции Gazebo: {args.timeout}"
        print(message, flush=True)
        return 2

    rclpy.init(args=[])
    node = ReadinessWatchdog(args.timeout, controller_domain=controller_domain)
    code = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node.update():
                continue
            if node.ready:
                code = 0
            else:
                code = 2
            break
    finally:
        reason = node.failure_reason
        node.shutdown_drive()
        node.destroy_node()
        rclpy.shutdown()

    if code != 0 and reason:
        print(reason, flush=True)
        if args.reason_file:
            try:
                Path(args.reason_file).write_text(reason, encoding="utf-8")
            except OSError as exc:
                print(f"Не удалось записать причину отказа: {exc}", flush=True)
    return code


if __name__ == "__main__":
    sys.exit(main())
