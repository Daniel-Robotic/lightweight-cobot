#!/usr/bin/env python3
"""Восстановление контроллеров привода после сброса мира Gazebo.

Узел работает в публичном графе, а controller_manager находится в текущем
или отдельном (изолированном) домене привода. При подтверждённом сбросе мира
он запрашивает состояние менеджера, догружает и активирует отсутствующие
контроллеры joint_state_broadcaster и iiwa_arm_controller, не повторно
активируя уже работающие, и сообщает готовность шлюзу сцены.
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ament_index_python.packages import get_package_prefix

from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)
from iiwa_msgs.msg import SceneSnapshot, SimulationStatus
from iiwa_msgs.srv import SceneAdmission
from rosgraph_msgs.msg import Clock

_REQUIRED_CONTROLLERS = ("joint_state_broadcaster", "iiwa_arm_controller")


def _make_context(domain_id: int | None) -> Context:
    """Создаёт отдельный rclpy-контекст для домена привода."""
    context = Context()
    kwargs = {"context": context}
    if domain_id is not None:
        kwargs["domain_id"] = int(domain_id)
    try:
        from rclpy.signals import SignalHandlerOptions

        kwargs["signal_handler_options"] = SignalHandlerOptions.NO
    except Exception:
        pass
    try:
        rclpy.init(**kwargs)
    except Exception:
        kwargs.pop("signal_handler_options", None)
        rclpy.init(**kwargs)
    return context


class ControllerSupervisor(Node):
    """Следит за сбросом мира и восстанавливает недостающие контроллеры."""

    def __init__(
        self,
        controller_domain: int | None = None,
        *,
        world_sdf_file: str = "",
        server_domain: str = "",
        spawn_params: dict | None = None,
    ) -> None:
        super().__init__("simulation_controller_supervisor")
        self.declare_parameter("world_sdf_file", "")
        self.declare_parameter("server_domain", "")
        self.declare_parameter("spawn_name", "")
        self.declare_parameter("spawn_topic", "/robot_description")
        self.declare_parameter("spawn_x", 0.0)
        self.declare_parameter("spawn_y", 0.0)
        self.declare_parameter("spawn_z", 0.0)
        self.declare_parameter("spawn_R", 0.0)
        self.declare_parameter("spawn_P", 0.0)
        self.declare_parameter("spawn_Y", 0.0)
        self.declare_parameter("spawn_use_sim_time", True)
        self._controller_domain = controller_domain
        self._world_sdf_file = str(world_sdf_file or "").strip() or str(
            self.get_parameter("world_sdf_file").value or ""
        ).strip()
        self._server_domain = str(server_domain or "").strip() or str(
            self.get_parameter("server_domain").value or ""
        ).strip()
        self._spawn_params = dict(spawn_params or {})
        if not self._spawn_params:
            keys = ("name", "topic", "x", "y", "z", "R", "P", "Y", "use_sim_time")
            self._spawn_params = {
                key: self.get_parameter(f"spawn_{key}").value for key in keys
            }
        self._gzserver_proc: subprocess.Popen | None = None
        self._server_params_path = ""
        self._gzrestart_generation = 0
        self._gz_restart_attempted = False
        self._restart_required = False
        self._recovery_busy = False
        self._recovery_not_before = 0.0
        self._last_code = ""
        self._last_epoch_seen = 0
        self._reset_handled_epoch = 0
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()
        self._needs_check = False
        self._pending_recovery = False
        self._last_epoch = 0
        self._last_consistent = False
        self._last_health = None
        self._reported_ready = False
        self._started_mono = time.monotonic()
        self._next_poll = 0.0
        self._drive_context: Context | None = None
        self._drive_node: Node | None = None
        self._drive_executor: SingleThreadedExecutor | None = None
        self._drive_thread: threading.Thread | None = None
        # Контроль поступления /clock в публичный граф после перезапуска gzserver:
        # штатный gazebo_clock_bridge может не переоткрыть gz-transport к новому
        # экземпляру сервера, тогда контроллеры привода не получают время.
        self._public_clock_seq = 0
        self._drive_clock_seq = 0
        self._clock_baseline = 0
        self._drive_clock_baseline = 0
        self._clock_watch_deadline = 0.0
        self._clock_recovery_attempts = 0
        self._clock_gz_retries = 0
        self._recovery_clock_proc: subprocess.Popen | None = None

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            SimulationStatus,
            "/simulation/state",
            self._on_simulation_status,
            qos_latched,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            SceneSnapshot,
            "/scene/snapshot",
            self._on_scene_snapshot,
            qos_latched,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Clock,
            "/clock",
            self._on_public_clock,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self._cb_group,
        )

        if controller_domain is None:
            self._drive_context = None
            self._drive_node = self
        else:
            self._setup_drive_context(int(controller_domain))
        self._drive_node.create_subscription(
            Clock,
            "/clock",
            self._on_drive_clock,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        self._admission_client = self.create_client(
            SceneAdmission,
            "/scene/admission",
            callback_group=self._cb_group,
        )
        drive_node = self._drive_node
        self._list_client = drive_node.create_client(ListControllers, "/controller_manager/list_controllers")
        self._load_client = drive_node.create_client(LoadController, "/controller_manager/load_controller")
        self._configure_client = drive_node.create_client(
            ConfigureController, "/controller_manager/configure_controller"
        )
        self._switch_client = drive_node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self.create_timer(
            0.15, self._tick, callback_group=self._cb_group
        )
        self.get_logger().info(
            "Супервизор контроллеров симуляции готов"
            + (
                f" (домен привода {controller_domain})"
                if controller_domain is not None
                else ""
            )
        )

    def _setup_drive_context(self, domain_id: int) -> None:
        """Создаёт узел и исполнитель в отдельном домене привода."""
        self._drive_context = _make_context(domain_id)
        self._drive_node = Node(
            "simulation_controller_supervisor_drive",
            context=self._drive_context,
            use_global_arguments=False,
        )
        self._drive_executor = SingleThreadedExecutor(context=self._drive_context)
        self._drive_executor.add_node(self._drive_node)
        self._drive_thread = threading.Thread(
            target=self._spin_drive,
            daemon=True,
            name="controller_supervisor_drive",
        )
        self._drive_thread.start()

    def _spin_drive(self) -> None:
        """Крутит исполнитель домена привода."""
        try:
            self._drive_executor.spin()
        except Exception:
            pass

    # ------------------------------------------------------------------
    # Подписки на состояние сцены и симуляции
    # ------------------------------------------------------------------

    def _on_simulation_status(self, msg: SimulationStatus) -> None:
        """Замечает подтверждённый сброс мира или потерю согласованности."""
        with self._lock:
            epoch = int(msg.epoch)
            code = str(msg.code or "")
            epoch_changed = self._last_epoch_seen > 0 and epoch != self._last_epoch_seen
            reset_event = epoch_changed or (
                code == "WORLD_RESET"
                and not self._pending_recovery
                and epoch != self._reset_handled_epoch
            )
            if reset_event:
                self._pending_recovery = True
                self._needs_check = True
                self._reported_ready = False
                self._next_poll = 0.0
                self._last_health = None
                self._gz_restart_attempted = False
                self._restart_required = True
                self._gzrestart_generation += 1
                self._recovery_not_before = time.monotonic() + 1.5
                self._reset_handled_epoch = epoch
                self._clock_watch_deadline = 0.0
                self._clock_recovery_attempts = 0
                self._clock_gz_retries = 0
            self._last_code = code
            if bool(msg.consistent):
                self._last_consistent = True
                if code == "OK":
                    self._pending_recovery = False
            else:
                self._last_consistent = False
            if epoch > 0:
                self._last_epoch = epoch
                self._last_epoch_seen = epoch

    def _on_scene_snapshot(self, msg: SceneSnapshot) -> None:
        """Дублирует обнаружение сброса по снимку сцены."""
        with self._lock:
            epoch = int(msg.epoch)
            if (
                str(msg.code or "") == "WORLD_RESET"
                and not self._pending_recovery
                and epoch != self._reset_handled_epoch
            ):
                self._pending_recovery = True
                self._needs_check = True
                self._reported_ready = False
                self._next_poll = 0.0
                self._gz_restart_attempted = False
                self._restart_required = True
                self._gzrestart_generation += 1
                self._recovery_not_before = time.monotonic() + 1.5
                self._reset_handled_epoch = epoch
                self._clock_watch_deadline = 0.0
                self._clock_recovery_attempts = 0
                self._clock_gz_retries = 0

    def _on_public_clock(self, _msg: Clock) -> None:
        """Считает принятые в публичном графе сообщения часов."""
        with self._lock:
            self._public_clock_seq += 1

    def _on_drive_clock(self, _msg: Clock) -> None:
        """Считает сообщения часов, дошедшие до домена привода."""
        with self._lock:
            self._drive_clock_seq += 1

    # ------------------------------------------------------------------
    # Вызовы сервисов домена привода и сцены
    # ------------------------------------------------------------------

    @staticmethod
    def _wait_future(future, timeout: float) -> bool:
        """Ожидает завершения future, не удерживая блокировку сцены."""
        deadline = time.monotonic() + max(0.05, float(timeout))
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            try:
                future.cancel()
            except Exception:
                pass
            return False
        return True

    def _call_drive(self, client, request, timeout: float = 1.5):
        """Синхронно вызывает сервис controller_manager в его домене."""
        if client is None:
            return None
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(timeout_sec=min(0.2, timeout)):
                    return None
        except Exception:
            return None
        try:
            future = client.call_async(request)
        except Exception:
            return None
        if not self._wait_future(future, timeout):
            return None
        try:
            return future.result()
        except Exception:
            return None

    def _call_admission(self, request, timeout: float = 1.0):
        """Сообщает шлюзу сцены готовность или недоступность контроллеров."""
        client = self._admission_client
        try:
            if not client.service_is_ready():
                if not client.wait_for_service(timeout_sec=min(0.2, timeout)):
                    return None
        except Exception:
            return None
        try:
            future = client.call_async(request)
        except Exception:
            return None
        if not self._wait_future(future, timeout):
            return None
        try:
            return future.result()
        except Exception:
            return None

    def _report_controllers(self, ready: bool, message: str) -> None:
        """Передаёт сцене подтверждённую готовность контроллеров привода."""
        with self._lock:
            if self._reported_ready == ready:
                return
            self._reported_ready = ready
        request = SceneAdmission.Request()
        request.operation = "controllers_ready"
        request.controllers_ready = bool(ready)
        request.message = str(message)
        with self._lock:
            request.expected_epoch = int(self._last_epoch or 0)
        self._call_admission(request, timeout=0.8)

    # ------------------------------------------------------------------
    # Проверка, догрузка и активация контроллеров
    # ------------------------------------------------------------------

    def _list_controllers(self):
        """Возвращает словарь состояний контроллеров или None при недоступности."""
        response = self._call_drive(
            self._list_client, ListControllers.Request(), timeout=1.2
        )
        if response is None:
            return None
        return {
            str(item.name): str(item.state)
            for item in response.controller
        }

    def _ensure_controllers(self) -> tuple[bool, str]:
        """Загружает, конфигурирует и активирует недостающие контроллеры."""
        states = self._list_controllers()
        if states is None:
            return False, "controller_manager в домене привода недоступен"
        missing = [name for name in _REQUIRED_CONTROLLERS if name not in states]
        for name in missing:
            response = self._call_drive(
                self._load_client,
                self._load_request(name),
                timeout=2.0,
            )
            if response is None or not bool(response.ok):
                return False, (
                    f"не удалось загрузить контроллер '{name}' "
                    f"({'нет ответа' if response is None else 'отказ controller_manager'})"
                )
        states = self._list_controllers()
        if states is None:
            return False, "controller_manager стал недоступен после загрузки контроллеров"
        for name in _REQUIRED_CONTROLLERS:
            state = states.get(name)
            if state == "unconfigured":
                response = self._call_drive(
                    self._configure_client,
                    self._configure_request(name),
                    timeout=2.0,
                )
                if response is None or not bool(response.ok):
                    return False, f"не удалось сконфигурировать контроллер '{name}'"
            elif state is None:
                return False, f"контроллер '{name}' отсутствует после загрузки"
        states = self._list_controllers() or {}
        inactive = [
            name
            for name in _REQUIRED_CONTROLLERS
            if states.get(name) != "active"
        ]
        if inactive:
            request = SwitchController.Request()
            request.activate_controllers = list(inactive)
            request.deactivate_controllers = []
            request.strictness = SwitchController.Request.BEST_EFFORT
            request.activate_asap = True
            request.timeout.sec = 5
            request.timeout.nanosec = 0
            response = self._call_drive(self._switch_client, request, timeout=4.0)
            if response is None or not bool(response.ok):
                detail = (
                    str(getattr(response, "message", "") or "")
                    if response is not None
                    else "нет ответа"
                )
                return False, (
                    "не удалось активировать контроллеры "
                    + ", ".join(inactive)
                    + (f": {detail}" if detail else "")
                )
        states = self._list_controllers()
        if states is None:
            return False, "не удалось повторно прочитать состояния контроллеров"
        bad = [
            f"{name}={states.get(name) or 'нет'}"
            for name in _REQUIRED_CONTROLLERS
            if states.get(name) != "active"
        ]
        if bad:
            return False, "контроллеры не активны: " + ", ".join(bad)
        return True, "joint_state_broadcaster и iiwa_arm_controller активны"

    @staticmethod
    def _load_request(name: str) -> LoadController.Request:
        request = LoadController.Request()
        request.name = str(name)
        return request

    @staticmethod
    def _configure_request(name: str) -> ConfigureController.Request:
        request = ConfigureController.Request()
        request.name = str(name)
        return request

    # ------------------------------------------------------------------
    # Перезапуск Gazebo при потере менеджера контроллеров после сброса
    # ------------------------------------------------------------------

    @staticmethod
    def _find_gzserver_pids(partition: str) -> list[int]:
        """Находит процессы gzserver текущего экземпляра по GZ_PARTITION."""
        if not partition:
            return []
        needle = f"GZ_PARTITION={partition}".encode("utf-8")
        pids: list[int] = []
        for entry in Path("/proc").iterdir():
            if not entry.name.isdigit():
                continue
            pid = int(entry.name)
            if pid == os.getpid():
                continue
            try:
                raw_env = (entry / "environ").read_bytes().split(b"\x00")
                raw_cmd = (entry / "cmdline").read_bytes()
            except (OSError, PermissionError):
                continue
            if needle not in raw_env:
                continue
            cmd = raw_cmd.replace(b"\x00", b" ").decode("utf-8", errors="ignore")
            if "/gzserver" in cmd or cmd.strip().endswith("gzserver"):
                pids.append(pid)
        return sorted(pids)

    def _stop_gzserver_children(self) -> None:
        """Завершает ранее запущенный супервизором gzserver."""
        proc = self._gzserver_proc
        if self._server_params_path:
            try:
                os.unlink(self._server_params_path)
            except OSError:
                pass
            self._server_params_path = ""
        if proc is None:
            return
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=3.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        self._gzserver_proc = None

    def _write_params_file(self, payload: dict) -> str:
        """Создаёт временный YAML-файл параметров узла ROS 2."""
        fd, path = tempfile.mkstemp(
            prefix="iiwa_gz_restart_", suffix=".yaml"
        )
        os.close(fd)
        lines = ["/**" + ":", "  ros__parameters:"]
        for key, value in payload.items():
            if isinstance(value, str):
                escaped = value.replace('"', '\\"')
                lines.append(f'    {key}: "{escaped}"')
            elif isinstance(value, bool):
                lines.append(f"    {key}: {'true' if value else 'false'}")
            else:
                lines.append(f"    {key}: {value}")
        Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")
        return path

    def _gazebo_env(self) -> dict[str, str]:
        """Окружение нового gzserver с доменом привода и путями ресурсов."""
        env = os.environ.copy()
        if self._server_domain:
            env["ROS_DOMAIN_ID"] = self._server_domain
        return env

    def _stop_recovery_clock_bridge(self) -> None:
        """Останавливает вспомогательный мост часов Gazebo, запущенный супервизором."""
        proc = self._recovery_clock_proc
        if proc is None:
            return
        if proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
        self._recovery_clock_proc = None

    def _start_recovery_clock_bridge(self) -> bool:
        """Запускает новый мост gz-transport /clock -> ROS /clock в публичном домене."""
        self._stop_recovery_clock_bridge()
        prefix = Path(get_package_prefix("ros_gz_bridge")) / "lib" / "ros_gz_bridge"
        bridge_exe = prefix / "parameter_bridge"
        if not bridge_exe.is_file():
            self.get_logger().error(
                f"Не найден исполняемый файл моста часов: {bridge_exe}"
            )
            return False
        command = [
            str(bridge_exe),
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "--ros-args",
            "-r",
            "__node:=gazebo_clock_bridge_recovery",
            "-p",
            "use_sim_time:=true",
        ]
        try:
            self._recovery_clock_proc = subprocess.Popen(
                command,
                env=os.environ.copy(),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return True
        except Exception as exc:
            self.get_logger().error(
                f"Не удалось запустить мост часов Gazebo: {exc}"
            )
            self._recovery_clock_proc = None
            return False

    def _restart_gazebo(self) -> bool:
        """Перезапускает gzserver и заново создаёт модель робота в мире."""
        if not self._world_sdf_file or not os.path.isfile(self._world_sdf_file):
            self.get_logger().error(
                "Не удалось перезапустить gzserver: путь мира не задан или не найден: "
                f"{self._world_sdf_file!r}"
            )
            return False
        partition = os.environ.get("GZ_PARTITION", "")
        old_pids = self._find_gzserver_pids(partition)
        self._stop_gzserver_children()
        for pid in old_pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            alive = [pid for pid in old_pids if Path(f"/proc/{pid}").exists()]
            if not alive:
                break
            time.sleep(0.05)
        for pid in old_pids:
            if Path(f"/proc/{pid}").exists():
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
        time.sleep(0.15)

        prefix = Path(get_package_prefix("ros_gz_sim")) / "lib" / "ros_gz_sim"
        gzserver_exe = prefix / "gzserver"
        create_exe = prefix / "create"
        if not gzserver_exe.is_file() or not create_exe.is_file():
            self.get_logger().error(
                "Не найдены исполняемые файлы ros_gz_sim gzserver/create для перезапуска."
            )
            return False
        server_params = self._write_params_file({
            "initial_sim_time": 0.0,
            "verbosity_level": 3,
            "world_sdf_file": self._world_sdf_file,
            "world_sdf_string": "",
        })
        child_env = self._gazebo_env()
        if self._server_params_path:
            try:
                os.unlink(self._server_params_path)
            except OSError:
                pass
        self._server_params_path = server_params
        try:
            self._gzserver_proc = subprocess.Popen(
                [
                    str(gzserver_exe),
                    "--ros-args",
                    "-r",
                    "__node:=gazebo_server",
                    "--params-file",
                    server_params,
                ],
                env=child_env,
                stdin=subprocess.DEVNULL,
            )
        except Exception as exc:
            self.get_logger().error(f"Не удалось запустить новый gzserver: {exc}")
            return False
        # Даём новому серверу подняться до готовности мира, затем запускаем
        # мост часов и дожидаемся /clock в обоих доменах до создания модели
        # робота: иначе controller_manager из gz_ros2_control инициализируется
        # без времени и перестаёт публиковать /joint_states, из-за чего сцена
        # не может завершить восстановление после сброса мира.
        deadline = time.monotonic() + 12.0
        settle_until = time.monotonic() + 4.0
        while time.monotonic() < settle_until:
            if self._gzserver_proc.poll() is not None:
                break
            time.sleep(0.1)
        if self._gzserver_proc.poll() is not None:
            self.get_logger().error(
                "Новый gzserver завершился до запуска моста часов с кодом "
                f"{self._gzserver_proc.returncode}."
            )
            return False
        clock_ready = False
        for attempt in range(3):
            if self._gzserver_proc.poll() is not None:
                break
            with self._lock:
                public_base = int(self._public_clock_seq)
                drive_base = int(self._drive_clock_seq)
            if self._start_recovery_clock_bridge():
                clock_deadline = time.monotonic() + 2.0
                while time.monotonic() < clock_deadline:
                    with self._lock:
                        public_now = int(self._public_clock_seq)
                        drive_now = int(self._drive_clock_seq)
                    if public_now > public_base and drive_now > drive_base:
                        clock_ready = True
                        break
                    if self._gzserver_proc.poll() is not None:
                        break
                    time.sleep(0.02)
            if clock_ready:
                break
            self.get_logger().warning(
                "Мост часов Gazebo не подтвердил /clock в публичном графе и "
                f"домене привода (попытка {attempt + 1} из 3)."
            )
        if not clock_ready:
            self.get_logger().error(
                "Не удалось подтвердить /clock в обоих доменах до создания модели робота."
            )
            return False
        self.get_logger().info(
            "Мост часов Gazebo подтвердил /clock в публичном графе и домене привода "
            "до создания модели робота."
        )
        spawn_payload = dict(self._spawn_params)
        if not spawn_payload:
            self.get_logger().error(
                "Не удалось создать модель робота после перезапуска: параметры создания пусты."
            )
            return False
        spawn_params_file = self._write_params_file(spawn_payload)
        try:
            for attempt in range(8):
                if self._gzserver_proc.poll() is not None:
                    self.get_logger().error(
                        "Новый gzserver завершился при перезапуске с кодом "
                        f"{self._gzserver_proc.returncode}."
                    )
                    return False
                result = subprocess.run(
                    [
                        str(create_exe),
                        "--ros-args",
                        "-r",
                        "__node:=gazebo_spawn_model",
                        "--params-file",
                        spawn_params_file,
                    ],
                    env=child_env,
                    stdin=subprocess.DEVNULL,
                    capture_output=True,
                    text=True,
                    encoding="utf-8",
                    errors="replace",
                    timeout=12.0,
                )
                if result.returncode == 0:
                    # После создания модели gzserver доинициализирует плагины и
                    # может на секунды приостановить /clock. Возвращаем успех
                    # только после возобновления часов в обоих доменах, чтобы
                    # controller_manager и датчики не остались без времени.
                    time.sleep(0.3)
                    with self._lock:
                        public_base = int(self._public_clock_seq)
                        drive_base = int(self._drive_clock_seq)
                    clock_deadline = time.monotonic() + 8.0
                    while time.monotonic() < clock_deadline:
                        if self._gzserver_proc.poll() is not None:
                            self.get_logger().error(
                                "Новый gzserver завершился при ожидании /clock после "
                                f"создания модели робота (код {self._gzserver_proc.returncode})."
                            )
                            return False
                        with self._lock:
                            public_now = int(self._public_clock_seq)
                            drive_now = int(self._drive_clock_seq)
                        if public_now > public_base and drive_now > drive_base:
                            self.get_logger().info(
                                "Мост часов Gazebo подтвердил /clock в публичном графе и "
                                "домене привода после создания модели робота."
                            )
                            return True
                        time.sleep(0.02)
                    self.get_logger().error(
                        "После создания модели робота /clock не поступил в публичный "
                        "граф и домен привода за отведённое время."
                    )
                    return False
                time.sleep(0.5)
            self.get_logger().error(
                "Не удалось создать модель робота в новом gzserver: "
                + (result.stderr or result.stdout or "нет вывода")
            )
            return False
        except Exception as exc:
            self.get_logger().error(
                f"Ошибка перезапуска/создания модели Gazebo: {exc}"
            )
            return False
        finally:
            try:
                os.unlink(spawn_params_file)
            except OSError:
                pass

    def _tick(self) -> None:
        """Периодически проверяет необходимость восстановления контроллеров."""
        with self._lock:
            if self._recovery_busy:
                return
            self._recovery_busy = True
        try:
            self._tick_locked_inner()
        finally:
            with self._lock:
                self._recovery_busy = False

    def _clock_ready_for_controllers(self, now: float) -> bool:
        """Проверяет поступление /clock после перезапуска и при необходимости восстанавливает мост."""
        with self._lock:
            deadline = self._clock_watch_deadline
            if deadline <= 0.0:
                return True
            seq = self._public_clock_seq
            baseline = self._clock_baseline
            drive_seq = self._drive_clock_seq
            drive_baseline = self._drive_clock_baseline
            attempts = self._clock_recovery_attempts
        if seq > baseline and drive_seq > drive_baseline:
            with self._lock:
                self._clock_watch_deadline = 0.0
            return True
        if now < deadline:
            with self._lock:
                self._next_poll = now + 0.1
            return False
        if attempts == 0:
            self.get_logger().warning(
                "После перезапуска gzserver не поступает /clock в публичный граф "
                "или домен привода: перезапускается мост часов Gazebo."
            )
            self._start_recovery_clock_bridge()
            with self._lock:
                self._clock_recovery_attempts = 1
                self._clock_baseline = self._public_clock_seq
                self._drive_clock_baseline = self._drive_clock_seq
                self._clock_watch_deadline = now + 2.0
                self._next_poll = now + 0.1
            return False
        if self._clock_gz_retries == 0:
            self.get_logger().warning(
                "Мост часов не восстановил /clock: выполняется повторный перезапуск gzserver."
            )
            with self._lock:
                self._clock_gz_retries = 1
                self._clock_watch_deadline = 0.0
                self._restart_required = True
                self._next_poll = 0.0
            return False
        self.get_logger().error(
            "После перезапуска gzserver /clock не поступил; "
            "загрузка контроллеров продолжится с диагностикой."
        )
        with self._lock:
            self._clock_watch_deadline = 0.0
            self._next_poll = now + 0.1
        return False

    def _tick_locked_inner(self) -> None:
        """Выполняет один шаг восстановления под защитой от повторного входа."""
        now = time.monotonic()
        with self._lock:
            if not self._pending_recovery:
                return
            if now < self._next_poll:
                return
            if now < self._recovery_not_before:
                self._next_poll = now + 0.15
                return
            restart_now = bool(self._restart_required)
            if restart_now:
                self._restart_required = False
                self._gz_restart_attempted = True
        if restart_now:
            # После сброса мира прежний экземпляр системного плагина
            # controller_manager теряет ROS-узел. Перезапускаем gzserver,
            # создаём робота заново и только затем работаем с новым менеджером.
            self.get_logger().warning(
                "После сброса мира выполняется перезапуск gzserver "
                "для восстановления нового экземпляра controller_manager."
            )
            restarted = self._restart_gazebo()
            self.get_logger().info(
                "Перезапуск gzserver после сброса завершён: "
                + ("успешно" if restarted else "ошибка")
            )
            with self._lock:
                if not restarted:
                    self._restart_required = True
                else:
                    self._clock_baseline = self._public_clock_seq
                    self._drive_clock_baseline = self._drive_clock_seq
                    self._clock_recovery_attempts = 0
                    self._clock_watch_deadline = time.monotonic() + 2.5
                self._next_poll = time.monotonic() + (0.1 if restarted else 1.0)
            return
        if not self._clock_ready_for_controllers(now):
            return
        states = self._list_controllers()
        if states is None:
            with self._lock:
                changed = self._last_health != (False, "controller_manager недоступен")
                self._last_health = (False, "controller_manager недоступен")
                self._next_poll = time.monotonic() + 0.35
            if changed:
                self.get_logger().warning(
                    "Контроллеры привода не готовы: controller_manager недоступен"
                )
            return
        try:
            healthy, message = self._ensure_controllers()
        except Exception as exc:
            healthy, message = False, f"ошибка супервизора контроллеров: {exc}"
        with self._lock:
            changed = self._last_health != (healthy, message)
            self._last_health = (healthy, message)
            if healthy:
                self._pending_recovery = False
                self._next_poll = 0.0
            else:
                self._next_poll = time.monotonic() + 0.35
            if changed:
                if healthy:
                    self.get_logger().info(
                        "Контроллеры привода восстановлены: " + message
                    )
                else:
                    self.get_logger().warning(
                        "Контроллеры привода не готовы: " + message
                    )
        if healthy:
            self._report_controllers(True, message)
        elif self._reported_ready:
            self._report_controllers(False, message)

    # ------------------------------------------------------------------
    # Завершение
    # ------------------------------------------------------------------

    def shutdown_drive(self) -> None:
        """Останавливает исполнитель домена привода и дочерний gzserver."""
        self._stop_recovery_clock_bridge()
        self._stop_gzserver_children()
        if self._drive_executor is not None:
            try:
                self._drive_executor.shutdown()
            except Exception:
                pass
        if self._drive_thread is not None:
            try:
                self._drive_thread.join(timeout=5.0)
            except Exception:
                pass
        if self._drive_node is not None and self._drive_node is not self:
            try:
                self._drive_node.destroy_node()
            except Exception:
                pass
        if self._drive_context is not None:
            try:
                rclpy.shutdown(context=self._drive_context)
            except Exception:
                pass
        self._drive_node = None
        self._drive_context = None
        self._drive_executor = None
        self._drive_thread = None


def main(argv: list[str] | None = None) -> int:
    """Точка входа исполняемого файла супервизора контроллеров."""
    parser = argparse.ArgumentParser(
        description="Восстановление контроллеров привода после сброса мира Gazebo"
    )
    parser.add_argument(
        "--controller-domain",
        default="",
        help="ROS_DOMAIN_ID controller_manager привода (пусто — текущий домен)",
    )
    args, _unknown = parser.parse_known_args(argv)
    domain_raw = str(args.controller_domain or "").strip()
    controller_domain = None
    if domain_raw:
        try:
            controller_domain = int(domain_raw)
        except ValueError:
            print(
                f"Некорректный домен контроллеров привода: {domain_raw!r}",
                flush=True,
            )
            return 2
        if controller_domain < 0 or controller_domain > 232:
            print(
                f"Домен контроллеров привода вне диапазона ROS 2: {controller_domain}",
                flush=True,
            )
            return 2

    ros_args = [sys.argv[0]]
    if "--ros-args" in sys.argv:
        ros_args.extend(sys.argv[sys.argv.index("--ros-args"):])
    rclpy.init(args=ros_args)
    node = ControllerSupervisor(controller_domain)
    try:
        node._world_sdf_file = str(
            node.get_parameter("world_sdf_file").value or ""
        ).strip() or node._world_sdf_file
        node._server_domain = str(
            node.get_parameter("server_domain").value or ""
        ).strip() or node._server_domain
        spawn_keys = (
            "name",
            "topic",
            "x",
            "y",
            "z",
            "R",
            "P",
            "Y",
            "use_sim_time",
        )
        payload = {}
        for key in spawn_keys:
            param_name = f"spawn_{key}"
            try:
                payload[key] = node.get_parameter(param_name).value
            except Exception:
                pass
        if payload:
            node._spawn_params = payload
    except Exception:
        pass
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        try:
            executor.shutdown(timeout_sec=0.5)
        except Exception:
            pass
        node.shutdown_drive()
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
