"""Контрактные тесты этапа 03: симуляция Gazebo Harmonic.

Проверяются три сценария спецификации gazebo-runtime плюс повторный
запуск/остановка без осиротевших процессов:
- «Единый контур»: один controller_manager, один /clock, семь состояний
  суставов, ровно один активный позиционный исполнитель, тестовая цель
  FollowJointTrajectory достигается фактическими суставами.
- «Готовность»: при недостижимой готовности запуск завершается по
  настраиваемому таймауту с понятной русской причиной и без FRI.
- «Изоляция времени»: на паузе /clock не продвигается, а диагностика по
  монотонным часам продолжает работать.
- Повторный старт/остановка не оставляют сиротских процессов.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import signal
import subprocess
import time
import uuid
from dataclasses import dataclass
from pathlib import Path

import pytest
import yaml


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
TIMEOUT_MARKER = "Таймаут готовности симуляции Gazebo"


@dataclass(frozen=True)
class InstalledWorkspace:
    """Чистый временный префикс установки выбранных пакетов."""

    root: Path
    install: Path
    build: Path
    log: Path
    workdir: Path
    home: Path


def _clean_env(home: Path) -> dict[str, str]:
    """Минимальное окружение без унаследованных путей исходного дерева."""
    return {
        "HOME": str(home),
        "USER": os.environ.get("USER", "daniel"),
        "PATH": os.environ.get(
            "PATH",
            "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
        ),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONIOENCODING": "utf-8",
    }


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в чистый временный префикс."""
    root = tmp_path_factory.mktemp("gazebo_runtime_ws")
    build = root / "build"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()

    # Если рабочая область уже собрана (штатный colcon build перед pytest),
    # используем её установленный share, иначе собираем изолированный префикс.
    workspace_install = REPO / "install"
    required_installed = [
        workspace_install / "setup.bash",
        workspace_install / "iiwa_bringup" / "share" / "iiwa_bringup" / "launch" / "iiwa.launch.py",
        workspace_install / "iiwa_bringup" / "lib" / "iiwa_bringup" / "simulation_watchdog",
        workspace_install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
        / "gazebo"
        / "worlds"
        / "workspace.sdf",
    ]
    if all(path.exists() for path in required_installed):
        return InstalledWorkspace(
            root=root,
            install=workspace_install,
            build=build,
            log=log,
            workdir=workdir,
            home=home,
        )

    install = root / "install"
    env = _clean_env(home)
    # Репозиторий mixin-файлов colcon хранится в домашнем каталоге пользователя.
    env["HOME"] = os.environ.get("HOME", "/home/daniel")
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")

    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        "--packages-select iiwa_msgs iiwa_config iiwa_description iiwa_utils "
        "iiwa_planning iiwa_web iiwa_simulation iiwa_bringup iiwa_visualization "
        f"--build-base '{build}' --install-base '{install}' "
        "--mixin release --event-handlers console_direct-"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=420,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Сборка выбранных пакетов во временный префикс не удалась.\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    assert (install / "setup.bash").is_file(), "colcon не создал setup.bash во временном префиксе"
    return InstalledWorkspace(
        root=root,
        install=install,
        build=build,
        log=log,
        workdir=workdir,
        home=home,
    )


def _installed_setting(ws: InstalledWorkspace) -> Path:
    path = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert path.is_file(), f"В установленном share нет профиля настроек: {path}"
    return path


def _write_setting(
    ws: InstalledWorkspace,
    target: Path,
    *,
    description: Path | None = None,
) -> Path:
    """Создаёт тестовый корневой файл настроек на основе установленного профиля."""
    data = yaml.safe_load(_installed_setting(ws).read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = False
    data["digital_twin"]["gazebo"]["cameras"] = []
    if description is not None:
        data["robot"]["description"] = str(description)
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _session_env(ws: InstalledWorkspace) -> tuple[dict[str, str], str, str]:
    """Окружение изолированной сессии: уникальные ROS_DOMAIN_ID и GZ_PARTITION."""
    suffix = uuid.uuid4().hex[:10]
    domain = str(40 + (uuid.uuid4().int % 50))
    partition = f"iiwa7_stage03_{suffix}"
    env = _clean_env(ws.home)
    env.update({
        "ROS_DOMAIN_ID": domain,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "GZ_PARTITION": partition,
    })
    return env, domain, partition


def _bash(ws: InstalledWorkspace, env: dict[str, str], script: str, timeout: int = 30):
    full = (
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{ws.install}/setup.bash'\n"
        f"{script}\n"
    )
    return subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", full],
        cwd=ws.workdir,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def _run_ros_python(
    ws: InstalledWorkspace,
    env: dict[str, str],
    code: str,
    timeout: int = 45,
) -> dict:
    """Выполняет Python-проверку в изолированном ROS-окружении и читает JSON."""
    result = _bash(
        ws,
        env,
        "python3 - <<'PY'\n" + code + "\nPY",
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Проверка в изолированном ROS-окружении завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    assert lines, f"Проверка не напечатала JSON.\nstderr:\n{result.stderr}"
    return json.loads(lines[-1])


def _marker_pids(partition: str) -> list[int]:
    """Возвращает PID процессов, унаследовавших уникальный GZ_PARTITION."""
    needle = f"GZ_PARTITION={partition}".encode()
    pids: list[int] = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            raw = (entry / "environ").read_bytes()
            stat = (entry / "stat").read_text(encoding="utf-8", errors="ignore")
        except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
            continue
        # Зомби уже завершились и не являются сиротскими процессами.
        try:
            state = stat.rsplit(")", 1)[1].split()[0]
        except (IndexError, AttributeError):
            state = ""
        if state == "Z":
            continue
        if needle in raw.split(b"\x00"):
            pids.append(pid)
    return sorted(pids)


def _marker_process_environment(partition: str, cmd_fragment: str) -> dict[str, str] | None:
    """Возвращает окружение процесса сессии, чей cmdline содержит фрагмент."""
    for pid in _marker_pids(partition):
        try:
            cmdline = (
                Path(f"/proc/{pid}/cmdline")
                .read_bytes()
                .replace(b"\x00", b" ")
                .decode("utf-8", errors="replace")
            )
            if cmd_fragment not in cmdline:
                continue
            raw_env = Path(f"/proc/{pid}/environ").read_bytes()
        except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
            continue
        env: dict[str, str] = {}
        for item in raw_env.split(b"\x00"):
            if b"=" not in item:
                continue
            key, value = item.split(b"=", 1)
            env[key.decode("utf-8", errors="replace")] = value.decode(
                "utf-8", errors="replace"
            )
        return env
    return None


def _wait_no_marker_pids(partition: str, timeout: float = 6.0) -> list[int]:
    deadline = time.monotonic() + timeout
    pids = _marker_pids(partition)
    while pids and time.monotonic() < deadline:
        time.sleep(0.2)
        pids = _marker_pids(partition)
    if pids:
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.5)
        pids = _marker_pids(partition)
    return pids


class LaunchSession:
    """Запущенный `ros2 launch` в собственной группе процессов."""

    def __init__(
        self,
        ws: InstalledWorkspace,
        setting: Path,
        timeout: float,
        log_path: Path,
        extra_args: list[str] | None = None,
    ) -> None:
        self.ws = ws
        self.setting = setting
        self.timeout = timeout
        self.log_path = log_path
        self.env, self.domain, self.partition = _session_env(ws)
        extra = " ".join(extra_args or [])
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{ws.install}/setup.bash'\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
            f"runtime_viewer:=headless rviz:=false simulation_timeout:={timeout} {extra}"
        )
        self._log_handle = open(log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=ws.workdir,
            env=self.env,
            stdout=self._log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )

    def log_text(self) -> str:
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_for_ready(self, timeout: float = 35.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск симуляции завершился до готовности.\n"
                    f"Код возврата: {self.proc.returncode}\n"
                    f"Журнал:\n{text}"
                )
            time.sleep(0.2)
        raise AssertionError(
            "Симуляция не подтвердила готовность за отведённое время.\n"
            f"Журнал:\n{self.log_text()}"
        )

    def wait_exit(self, timeout: float) -> tuple[int, str]:
        try:
            returncode = self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired as exc:
            raise AssertionError(
                f"Запуск не завершился за {timeout} с.\nЖурнал:\n{self.log_text()}"
            ) from exc
        return returncode, self.log_text()

    def stop(self, timeout: float = 8.0) -> bool:
        """Останавливает группу процессов; True — удалось штатно по SIGINT."""
        graceful = True
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                graceful = False
                try:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.proc.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.proc.wait(timeout=5.0)
        try:
            self._log_handle.close()
        except Exception:
            pass
        remaining = _wait_no_marker_pids(self.partition)
        assert not remaining, (
            f"После остановки остались процессы симуляции: {remaining}\n"
            f"Журнал:\n{self.log_text()}"
        )
        return graceful


# ---------------------------------------------------------------------------
# «Единый контур»
# ---------------------------------------------------------------------------


UNIFIED_PROBE = r"""
import json
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from controller_manager_msgs.srv import ListControllers
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

TARGET = [0.30, -0.20, 0.25, -0.15, 0.20, -0.10, 0.23]
JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]


def spin_until(node, future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.done()


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


def get_bool_param(node, node_name, param_name, timeout=10.0):
    client = node.create_client(GetParameters, f"/{node_name}/get_parameters")
    deadline = time.monotonic() + timeout
    while not client.service_is_ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not client.service_is_ready():
        return None
    req = GetParameters.Request()
    req.names = [param_name]
    fut = client.call_async(req)
    if not spin_until(node, fut, 3.0) or fut.result() is None:
        return None
    values = fut.result().values
    if not values:
        return None
    value = values[0]
    if value.type == 1:
        return bool(value.bool_value)
    if value.type == 2:
        return int(value.integer_value)
    return None


rclpy.init()
node = Node("gazebo_runtime_probe")
result = {"errors": []}
try:
    def topics_by_nodes(node_names):
        topics = set()
        for name in node_names:
            try:
                subs = node.get_subscriber_names_and_types_by_node(name, "/")
                topics.update(topic for topic, _types in subs)
            except Exception:
                continue
        return sorted(topics)

    # Ожидаем готовность MoveIt после события готовности симуляции: узлы
    # планирующей сцены должны успеть подписаться на /joint_states и /tf.
    moveit_deadline = time.monotonic() + 18.0
    all_names = []
    monitor_topics = []
    listener_topics = []
    while time.monotonic() < moveit_deadline:
        all_names = [name.lstrip("/") for name in node.get_node_names()]
        monitor_nodes = sorted(
            n for n in all_names if n.startswith("move_group_private_")
        )
        listener_nodes = sorted(
            n for n in all_names if n.startswith("transform_listener_impl_")
        )
        if monitor_nodes:
            monitor_topics = topics_by_nodes(monitor_nodes)
        if listener_nodes:
            listener_topics = topics_by_nodes(listener_nodes)
        if (
            "move_group" in all_names
            and "iiwa_motion_server" in all_names
            and "/joint_states" in monitor_topics
            and "/tf" in listener_topics
        ):
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    result["move_group_present"] = "move_group" in all_names
    result["move_group_monitor_topics"] = monitor_topics
    result["transform_listener_topics"] = listener_topics
    result["use_sim_time"] = {
        "robot_state_publisher": get_bool_param(node, "robot_state_publisher", "use_sim_time"),
        "move_group": get_bool_param(node, "move_group", "use_sim_time"),
        "iiwa_motion_server": get_bool_param(node, "iiwa_motion_server", "use_sim_time"),
        "controller_manager": get_bool_param(node, "controller_manager", "use_sim_time"),
    }

    # Сервис controller_manager: список загруженных контроллеров и их состояния.
    cli = node.create_client(ListControllers, "/controller_manager/list_controllers")
    if not cli.wait_for_service(timeout_sec=10.0):
        raise RuntimeError("Сервис /controller_manager/list_controllers недоступен")
    controllers = []
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        req = ListControllers.Request()
        fut = cli.call_async(req)
        if not spin_until(node, fut, 5.0) or fut.result() is None:
            continue
        controllers = [
            {"name": c.name, "type": c.type, "state": c.state}
            for c in fut.result().controller
        ]
        active = {c["name"] for c in controllers if c["state"] == "active"}
        if {"joint_state_broadcaster", "iiwa_arm_controller"} <= active:
            break
        time.sleep(0.2)
    result["controllers"] = controllers

    # Один источник /clock и его продвижение в системе координат ROS.
    # Дожидаемся обновления графа обнаружения после старта probe-узла, не
    # ослабляя проверку единственности публикатора.
    topic_types = dict(node.get_topic_names_and_types())
    result["clock_topic_types"] = topic_types.get("/clock", [])
    clock_pub_deadline = time.monotonic() + 5.0
    while node.count_publishers("/clock") == 0 and time.monotonic() < clock_pub_deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    result["clock_publishers"] = node.count_publishers("/clock")

    clock_samples = []
    joint_msgs = []
    tf_frames = set()
    tf_static_frames = set()

    def cb_clock(msg):
        clock_samples.append((
            time.monotonic(),
            msg.clock.sec + msg.clock.nanosec * 1e-9,
        ))

    def cb_joints(msg):
        joint_msgs.append(msg)

    def cb_tf(msg):
        for tr in msg.transforms:
            tf_frames.add(tr.child_frame_id)

    def cb_tf_static(msg):
        for tr in msg.transforms:
            tf_static_frames.add(tr.child_frame_id)

    qos_clock = QoSProfile(
        depth=50,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    qos_joints = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    qos_tf = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    qos_tf_static = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(Clock, "/clock", cb_clock, qos_clock)
    node.create_subscription(JointState, "/joint_states", cb_joints, qos_joints)
    node.create_subscription(TFMessage, "/tf", cb_tf, qos_tf)
    node.create_subscription(TFMessage, "/tf_static", cb_tf_static, qos_tf_static)

    discovery_deadline = time.monotonic() + 4.0
    while time.monotonic() < discovery_deadline:
        if clock_samples and joint_msgs and tf_frames and tf_static_frames:
            break
        rclpy.spin_once(node, timeout_sec=0.02)
    clock_samples.clear()
    sample_start = time.monotonic()
    while time.monotonic() - sample_start < 1.3:
        rclpy.spin_once(node, timeout_sec=0.02)

    result["clock_message_count"] = len(clock_samples)
    if len(clock_samples) >= 2:
        result["clock_sim_elapsed"] = clock_samples[-1][1] - clock_samples[0][1]
        result["clock_wall_elapsed"] = clock_samples[-1][0] - clock_samples[0][0]
    else:
        result["clock_sim_elapsed"] = 0.0
        result["clock_wall_elapsed"] = 0.0
    if joint_msgs:
        latest = joint_msgs[-1]
        result["joint_names"] = list(latest.name)
        result["joint_positions"] = {
            name: float(pos)
            for name, pos in zip(latest.name, latest.position)
        }
    else:
        result["joint_names"] = []
        result["joint_positions"] = {}
    result["tf_frames"] = sorted(tf_frames)
    result["tf_static_frames"] = sorted(tf_static_frames)

    # Тестовая цель FollowJointTrajectory и фактические положения после неё.
    client = ActionClient(
        node,
        FollowJointTrajectory,
        "/iiwa_arm_controller/follow_joint_trajectory",
    )
    result["action_server"] = client.wait_for_server(timeout_sec=10.0)
    if result["action_server"]:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = TARGET
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        point.time_from_start.sec = 2
        point.time_from_start.nanosec = 0
        goal.trajectory.points = [point]

        send_future = client.send_goal_async(goal)
        if not spin_until(node, send_future, 10.0) or send_future.result() is None:
            raise RuntimeError("Не удалось отправить цель FollowJointTrajectory")
        goal_handle = send_future.result()
        result["goal_accepted"] = bool(goal_handle.accepted)
        if goal_handle.accepted:
            result_future = goal_handle.get_result_async()
            deadline = time.monotonic() + 20.0
            while not result_future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if result_future.done() and result_future.result() is not None:
                action_result = result_future.result().result
                result["action_error_code"] = int(action_result.error_code)
                result["action_error_string"] = action_result.error_string
            else:
                result["action_error_code"] = None
                result["action_error_string"] = "результат не получен"
        # Даём широковещателю обновить положения после завершения движения.
        spin_for(node, 0.8)
        if joint_msgs:
            latest = joint_msgs[-1]
            positions = {
                name: float(pos)
                for name, pos in zip(latest.name, latest.position)
            }
            result["final_positions"] = positions
            result["final_errors"] = {
                name: abs(positions.get(name, float("nan")) - target)
                for name, target in zip(JOINT_NAMES, TARGET)
            }
            result["final_velocities"] = {
                name: float(vel)
                for name, vel in zip(latest.name, latest.velocity)
            }
        else:
            result["final_positions"] = {}
            result["final_errors"] = {}
            result["final_velocities"] = {}
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(result, ensure_ascii=False))
"""


@pytest.fixture(scope="module")
def simulation_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна готовая симуляция Gazebo для сценариев «Единый контур» и «Изоляция времени»."""
    tmp = tmp_path_factory.mktemp("gazebo_main_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    session = LaunchSession(
        installed_workspace,
        setting,
        timeout=35.0,
        log_path=tmp / "launch.log",
    )
    try:
        log = session.wait_for_ready(timeout=35.0)
        yield session, log
    finally:
        session.stop()


def test_profile_points_to_installed_gazebo_workspace_world(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Профиль iiwa_config указывает на установленный рабочий мир Gazebo."""
    setting = yaml.safe_load(_installed_setting(installed_workspace).read_text(encoding="utf-8"))
    world = setting["digital_twin"]["gazebo"]["world"]
    assert world == "pkg://iiwa_description/gazebo/worlds/workspace.sdf", (
        f"Профиль iiwa_config должен ссылаться на pkg://iiwa_description/gazebo/worlds/workspace.sdf, получено: {world}"
    )
    installed_world = (
        installed_workspace.install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
        / "gazebo"
        / "worlds"
        / "workspace.sdf"
    )
    assert installed_world.is_file(), f"Мир Gazebo не установлен в share: {installed_world}"
    empty_world = installed_world.parent / "empty.sdf"
    assert empty_world.is_file(), f"Минимальный мир empty.sdf не установлен: {empty_world}"
    root_setting = yaml.safe_load((REPO / "cobot-setting.yaml").read_text(encoding="utf-8"))
    assert root_setting["digital_twin"]["gazebo"]["world"] == world, (
        "cobot-setting.yaml и профиль iiwa_config должны указывать один и тот же мир Gazebo"
    )


def test_unified_controller_clock_states_tf_and_trajectory(
    installed_workspace: InstalledWorkspace,
    simulation_session,
) -> None:
    """«Единый контур»: один менеджер, один /clock, суставы и тестовая цель."""
    session, log = simulation_session
    assert READY_MARKER in log, "Готовность симуляции не была подтверждена"
    assert "IIWAHardwareInterface" not in log, "В журнале симуляции обнаружен FRI-плагин"
    assert "[controller_manager]: Using ROS clock" in log or "controller_manager" in log

    # Проверка штатной CLI-команды из дорожной карты.
    cli = _bash(
        installed_workspace,
        session.env,
        "ros2 control list_controllers",
        timeout=25,
    )
    assert cli.returncode == 0, (
        f"ros2 control list_controllers завершился ошибкой:\n{cli.stdout}\n{cli.stderr}"
    )
    controller_lines = [line.strip() for line in cli.stdout.splitlines() if line.strip()]
    arm_lines = [line for line in controller_lines if "iiwa_arm_controller" in line]
    jsb_lines = [line for line in controller_lines if "joint_state_broadcaster" in line]
    forward_lines = [line for line in controller_lines if "forward_position_controller" in line]
    assert arm_lines and all("active" in line and "inactive" not in line for line in arm_lines), (
        f"iiwa_arm_controller не активен:\n{cli.stdout}"
    )
    assert jsb_lines and all("active" in line and "inactive" not in line for line in jsb_lines), (
        f"joint_state_broadcaster не активен:\n{cli.stdout}"
    )
    assert not any("active" in line and "inactive" not in line for line in forward_lines), (
        f"forward_position_controller не должен быть активен:\n{cli.stdout}"
    )

    data = _run_ros_python(installed_workspace, session.env, UNIFIED_PROBE, timeout=50)

    # Ровно один controller_manager и один активный позиционный исполнитель.
    controllers = data["controllers"]
    active = [c for c in controllers if c["state"] == "active"]
    active_arm = [
        c for c in active
        if "JointTrajectoryController" in c["type"] or c["name"] == "iiwa_arm_controller"
    ]
    assert [c["name"] for c in active_arm] == ["iiwa_arm_controller"], (
        f"Ожидался ровно один активный позиционный исполнитель iiwa_arm_controller: {controllers}"
    )
    active_non_broadcasters = [
        c["name"] for c in active if c["name"] != "joint_state_broadcaster"
    ]
    assert active_non_broadcasters == ["iiwa_arm_controller"], (
        f"Кроме iiwa_arm_controller активные исполнители недопустимы: {controllers}"
    )
    assert any(c["name"] == "joint_state_broadcaster" and c["state"] == "active" for c in active), (
        f"joint_state_broadcaster не активен: {controllers}"
    )

    # Единый источник /clock от Gazebo и его продвижение.
    assert "rosgraph_msgs/msg/Clock" in data["clock_topic_types"], (
        f"Тип /clock не соответствует ROS Clock: {data['clock_topic_types']}"
    )
    assert data["clock_publishers"] == 1, (
        f"У /clock должен быть один ROS-публикатор (мост GZ→ROS): {data['clock_publishers']}"
    )
    assert data["clock_message_count"] >= 2, "Сообщения /clock не поступают"
    assert data["clock_sim_elapsed"] > 0.1, (
        f"Симуляционное время /clock не продвигается: {data['clock_sim_elapsed']}"
    )
    assert data["clock_wall_elapsed"] > 0.5, (
        f"Недостаточно реального времени наблюдения за /clock: {data['clock_wall_elapsed']}"
    )

    # Семь состояний суставов и TF.
    positions = data["joint_positions"]
    for name in [f"joint{i}" for i in range(1, 8)]:
        assert name in positions, f"В /joint_states отсутствует {name}: {data['joint_names']}"
        assert isinstance(positions[name], (int, float)), f"Положение {name} не число"
    tf_frames = set(data["tf_frames"]) | set(data["tf_static_frames"])
    required_frames = {"base_link", "link1", "link2", "link3", "link4", "link5", "link6", "link7", "tcp"}
    missing_frames = required_frames - tf_frames
    assert not missing_frames, (
        f"В TF отсутствуют кадры робота: {sorted(missing_frames)}; есть: {sorted(tf_frames)}"
    )

    # MoveIt и узлы симуляции используют симуляционное время и получают TF/состояния.
    assert data["move_group_present"], "Узел move_group не запущен после готовности симуляции"
    for node_name in ("robot_state_publisher", "move_group", "iiwa_motion_server"):
        value = data["use_sim_time"].get(node_name)
        assert value in (True, 1), (
            f"Узел {node_name} должен использовать use_sim_time=true, получено: {value}"
        )
    monitor_topics = set(data["move_group_monitor_topics"])
    assert "/joint_states" in monitor_topics, (
        "MoveIt (планирующая сцена) не получает /joint_states: "
        f"{data['move_group_monitor_topics']}"
    )
    tf_consumers = set(data["transform_listener_topics"])
    assert "/tf" in tf_consumers, (
        "MoveIt (слушатели TF) не подписан на /tf: "
        f"{data['transform_listener_topics']}"
    )

    # Тестовая цель FollowJointTrajectory достигнута фактическими суставами.
    assert data["action_server"], "Action-сервер iiwa_arm_controller недоступен"
    assert data.get("goal_accepted"), "Тестовая цель FollowJointTrajectory не принята"
    assert data.get("action_error_code") == 0, (
        f"Исполнение цели завершилось ошибкой: {data.get('action_error_code')} "
        f"{data.get('action_error_string')}"
    )
    errors = data.get("final_errors", {})
    assert len(errors) == 7, f"Нет фактических положений после движения: {data}"
    tolerance = 0.03
    worst = max(errors.values())
    assert worst <= tolerance, (
        f"Фактические суставы не достигли цели в допуске {tolerance} рад: {errors}"
    )
    velocities = data.get("final_velocities", {})
    assert velocities and max(abs(v) for v in velocities.values()) <= 0.1, (
        f"После движения суставы не остановились: {velocities}"
    )

    # В журнале сервера Gazebo нет ошибок поиска мешей package:// из share.
    for marker in ("Unable to find file", "Failed to load mesh", "Could not find file"):
        assert marker not in log, f"Gazebo не нашёл ресурс ({marker}):\n{log}"

    # Сервер Gazebo получил установленный share iiwa_description и путь плагина gz_ros2_control.
    gz_env = _marker_process_environment(session.partition, "/ros_gz_sim/gzserver")
    assert gz_env is not None, "Не найдено окружение процесса gzserver"
    resource_entries = [
        Path(entry).resolve()
        for entry in gz_env.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep)
        if entry
    ]
    description_parent = (
        installed_workspace.install / "iiwa_description" / "share"
    ).resolve()
    assert description_parent in resource_entries, (
        f"GZ_SIM_RESOURCE_PATH сервера не содержит установленный share: {resource_entries}"
    )
    mesh_file = (
        description_parent
        / "iiwa_description"
        / "meshes"
        / "robot"
        / "visual"
        / "base_link.DAE"
    )
    assert mesh_file.is_file(), f"Меш package://iiwa_description не установлен: {mesh_file}"
    plugin_entries = [
        Path(entry).resolve()
        for entry in gz_env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(os.pathsep)
        if entry
    ]
    assert any((entry / "libgz_ros2_control-system.so").is_file() for entry in plugin_entries), (
        "GZ_SIM_SYSTEM_PLUGIN_PATH не содержит системный плагин gz_ros2_control: "
        f"{plugin_entries}"
    )


def test_readiness_timeout_fails_with_russian_reason_and_no_fri(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """«Готовность»: нет готовности контура → русская причина по таймауту, без FRI."""
    # Валидное описание без gz_ros2_control: модель создаётся, но готовности нет.
    broken_xacro = tmp_path / "incomplete_robot.urdf.xacro"
    broken_xacro.write_text(
        """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="iiwa7">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
  </link>
</robot>
""",
        encoding="utf-8",
    )
    setting = _write_setting(
        installed_workspace,
        tmp_path / "incomplete_setting.yaml",
        description=broken_xacro,
    )
    timeout = 4.0
    session = LaunchSession(
        installed_workspace,
        setting,
        timeout=timeout,
        log_path=tmp_path / "incomplete.log",
    )
    start = time.monotonic()
    try:
        _returncode, log = session.wait_exit(timeout=timeout + 15.0)
    finally:
        if session.proc.poll() is None:
            session.stop()
        else:
            remaining = _wait_no_marker_pids(session.partition)
            assert remaining == [], (
                f"После аварийного завершения остались процессы: {remaining}"
            )
    elapsed = time.monotonic() - start
    assert elapsed >= timeout * 0.8, (
        f"Таймаут готовности не выдержан: {elapsed:.1f} с при simulation_timeout={timeout}"
    )
    assert elapsed < timeout + 12.0, f"Аварийный запуск завершился слишком поздно: {elapsed:.1f} с"
    assert CYRILLIC.search(log), f"Причина отказа не на русском языке:\n{log}"
    assert TIMEOUT_MARKER in log, f"Нет причины по таймауту готовности:\n{log}"
    assert "готовност" in log.lower(), f"Сообщение не указывает на готовность:\n{log}"
    assert "контроллер" in log.lower() or "состоян" in log.lower(), (
        f"Сообщение не указывает, чего не хватило для готовности:\n{log}"
    )
    assert "IIWAHardwareInterface" not in log, f"Обнаружен переход в физический FRI:\n{log}"
    assert "ros2_control_node" not in log, (
        f"Симуляционный отказ не должен запускать собственный ros2_control_node:\n{log}"
    )


TIME_ISOLATION_PROBE = r"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock

rclpy.init()
node = Node("time_isolation_probe")
samples = []
ticks = {"count": 0, "first": None, "last": None}


def cb_clock(msg):
    samples.append((
        time.monotonic(),
        msg.clock.sec + msg.clock.nanosec * 1e-9,
    ))


def cb_timer():
    ticks["count"] += 1
    now = time.monotonic()
    if ticks["first"] is None:
        ticks["first"] = now
    ticks["last"] = now


qos_clock = QoSProfile(
    depth=50,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)
node.create_subscription(Clock, "/clock", cb_clock, qos_clock)
node.create_timer(0.05, cb_timer)

# Дожидаемся обнаружения издателя /clock (DDS discovery), затем измеряем окно.
discovery_deadline = time.monotonic() + 4.0
while not samples and time.monotonic() < discovery_deadline:
    rclpy.spin_once(node, timeout_sec=0.02)
samples.clear()
start_wall = time.monotonic()
while time.monotonic() - start_wall < 1.3:
    rclpy.spin_once(node, timeout_sec=0.02)
wall_elapsed = time.monotonic() - start_wall
sim_values = [v for _, v in samples]
monotonic_span = (
    ticks["last"] - ticks["first"]
    if ticks["first"] is not None and ticks["last"] is not None
    else 0.0
)
result = {
    "tick_count": ticks["count"],
    "wall_elapsed": wall_elapsed,
    "monotonic_span": monotonic_span,
    "clock_message_count": len(samples),
    "clock_sim_min": min(sim_values) if sim_values else None,
    "clock_sim_max": max(sim_values) if sim_values else None,
    "clock_sim_span": (max(sim_values) - min(sim_values)) if sim_values else 0.0,
}
node.destroy_node()
rclpy.shutdown()
print(json.dumps(result, ensure_ascii=False))
"""


def _set_pause(ws: InstalledWorkspace, env: dict[str, str], paused: bool) -> None:
    value = "true" if paused else "false"
    result = _bash(
        ws,
        env,
        "gz service -s /world/workspace/control "
        "--reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean "
        f"--timeout 5000 --req 'pause: {value}'",
        timeout=15,
    )
    assert result.returncode == 0, (
        f"Не удалось изменить паузу Gazebo на {value}:\n{result.stdout}\n{result.stderr}"
    )
    assert "data: true" in result.stdout.lower() or "true" in result.stdout.lower(), (
        f"Gazebo не подтвердил паузу={value}: {result.stdout}"
    )


def test_time_isolation_pause_stops_clock_but_not_monotonic_diagnostics(
    installed_workspace: InstalledWorkspace,
    simulation_session,
) -> None:
    """«Изоляция времени»: на паузе /clock стоит, диагностика по монотонным часам идёт."""
    session, _log = simulation_session
    _set_pause(installed_workspace, session.env, True)
    try:
        time.sleep(0.6)
        paused = _run_ros_python(
            installed_workspace,
            session.env,
            TIME_ISOLATION_PROBE,
            timeout=20,
        )
        assert paused["clock_sim_span"] <= 1e-3, (
            f"На паузе симуляционное время /clock продвигается: {paused}"
        )
        assert paused["wall_elapsed"] >= 1.2, f"Мало реального времени наблюдения: {paused}"
        assert paused["monotonic_span"] >= 1.0, (
            f"Монотонные часы процесса не продвигаются: {paused}"
        )
        assert paused["tick_count"] >= 10, (
            f"ROS-таймер диагностики не срабатывает на паузе: {paused}"
        )
    finally:
        _set_pause(installed_workspace, session.env, False)

    # После снятия паузы единое время снова продвигается.
    resumed = _run_ros_python(
        installed_workspace,
        session.env,
        TIME_ISOLATION_PROBE,
        timeout=20,
    )
    assert resumed["clock_sim_span"] > 0.1, (
        f"После снятия паузы /clock не продвигается: {resumed}"
    )


def test_repeated_start_and_stop_leaves_no_orphan_processes(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """Повторный старт/остановка в изолированных окружениях без сиротских процессов."""
    setting = _write_setting(installed_workspace, tmp_path / "restart_setting.yaml")
    for iteration in (1, 2):
        session = LaunchSession(
            installed_workspace,
            setting,
            timeout=30.0,
            log_path=tmp_path / f"restart_{iteration}.log",
        )
        try:
            session.wait_for_ready(timeout=30.0)
            assert session.proc.poll() is None, (
                f"Итерация {iteration}: запуск завершился до остановки.\n{session.log_text()}"
            )
            active_pids = _marker_pids(session.partition)
            assert active_pids, f"Итерация {iteration}: не найдены процессы сессии"
        finally:
            graceful = session.stop()
        assert graceful, (
            f"Итерация {iteration}: остановка не завершилась штатно по SIGINT.\n"
            f"Журнал:\n{session.log_text()}"
        )
        assert _marker_pids(session.partition) == [], (
            f"Итерация {iteration}: остались сиротские процессы {_marker_pids(session.partition)}"
        )
