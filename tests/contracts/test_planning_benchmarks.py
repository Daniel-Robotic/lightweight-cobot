"""Контрактные тесты этапа 11: сравнение планировщиков.

Проверяются требования спецификации planner-benchmarks на реальном
изолированном стеке MoveIt 2.12.4 и Gazebo Harmonic с явно включённым
Motion Manager (отдельный домен привода):
- «Сопоставимость»: серия из четырёх запусков на одном снимке сцены, где
  реальный планировщик Pilz CIRC без обязательной геометрии окружности не
  находит путь на той же цели: успех 75% (3/4), причина неуспеха сохранена,
  отсутствующие метрики не заменены нулями, выбранные алгоритмы совпадают с
  запросом, счётчик команд приводу не растёт и суставы не смещаются.
  Отдельно проверяются реальные исходы таймаута и отмены с русскими причинами.
- «Метрики»: реальное планирование через MoveIt с временем расчёта, длиной
  по суставам, длительностью по временным меткам, пиками скорости, ускорения
  и рывка, минимальным зазором; выгрузка JSON и CSV одной серии с единицами
  и параметрами дискретизации; сводка воспроизводится из отдельных записей;
  известная аналитическая траектория сверяется с экспортом и метриками.
"""

from __future__ import annotations

import json
import os
import re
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
METRIC_KEYS = (
    "planning_time_s",
    "length_rad",
    "duration_s",
    "peak_velocity_rad_s",
    "peak_acceleration_rad_s2",
    "peak_jerk_rad_s3",
    "min_clearance_m",
)
EXPECTED_UNITS = {
    "planning_time_s": "с",
    "length_rad": "рад",
    "duration_s": "с",
    "peak_velocity_rad_s": "рад/с",
    "peak_acceleration_rad_s2": "рад/с^2",
    "peak_jerk_rad_s3": "рад/с^3",
    "min_clearance_m": "м",
}


@dataclass(frozen=True)
class InstalledWorkspace:
    """Чистый временный префикс установки пакетов."""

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


def _colcon_build(root: Path, packages: list[str], timeout: int = 480) -> InstalledWorkspace:
    """Собирает пакеты colcon в отдельный префикс."""
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir(parents=True, exist_ok=True)
    home.mkdir(parents=True, exist_ok=True)
    env = _clean_env(home)
    env["HOME"] = os.environ.get("HOME", "/home/daniel")
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        f"--packages-select {' '.join(packages)} "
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
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Сборка выбранных пакетов во временный префикс не удалась.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )
    assert (install / "setup.bash").is_file(), "colcon не создал setup.bash"
    return InstalledWorkspace(
        root=root, install=install, build=build, log=log, workdir=workdir, home=home
    )


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Использует штатный install после colcon build или собирает префикс."""
    root = tmp_path_factory.mktemp("planning_benchmarks_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install / "iiwa_bringup" / "share" / "iiwa_bringup" / "launch" / "iiwa.launch.py",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "move_to_pose_server",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_manager",
        workspace_install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "moveit"
        / "planning_benchmark_profile.yaml",
        workspace_install
        / "iiwa_planning"
        / "lib"
        / "python3.12"
        / "site-packages"
        / "iiwa_planning"
        / "planning_benchmarks.py",
        workspace_install
        / "iiwa_msgs"
        / "lib"
        / "python3.12"
        / "site-packages"
        / "iiwa_msgs"
        / "srv"
        / "_run_planner_benchmark.py",
        workspace_install
        / "iiwa_msgs"
        / "lib"
        / "python3.12"
        / "site-packages"
        / "iiwa_msgs"
        / "srv"
        / "_export_planner_benchmark.py",
        workspace_install
        / "iiwa_msgs"
        / "lib"
        / "python3.12"
        / "site-packages"
        / "iiwa_msgs"
        / "msg"
        / "_benchmark_series.py",
    ]
    if all(path.exists() for path in required):
        return InstalledWorkspace(
            root=root, install=workspace_install, build=root / "build", log=root / "log",
            workdir=workdir, home=home,
        )
    return _colcon_build(
        root,
        [
            "iiwa_msgs",
            "iiwa_config",
            "iiwa_description",
            "iiwa_utils",
            "iiwa_planning",
            "iiwa_web",
            "iiwa_simulation",
            "iiwa_bringup",
            "iiwa_visualization",
        ],
    )


def _write_setting(ws: InstalledWorkspace, target: Path) -> Path:
    """Создаёт тестовый профиль настроек без камер, Foxglove и web."""
    source = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert source.is_file(), f"Нет установленного профиля настроек: {source}"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = False
    data["digital_twin"]["gazebo"]["cameras"] = []
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _session_env(ws: InstalledWorkspace) -> tuple[dict[str, str], str, str, str]:
    """Уникальные ROS_DOMAIN_ID публичного графа, домен привода и GZ_PARTITION."""
    suffix = uuid.uuid4().hex[:10]
    public_domain = 140 + (uuid.uuid4().int % 50)
    drive_domain = 40 + (uuid.uuid4().int % 60)
    if drive_domain == public_domain:
        drive_domain = (drive_domain + 1) % 232
    partition = f"iiwa7_stage11_{suffix}"
    env = _clean_env(ws.home)
    env.update({
        "ROS_DOMAIN_ID": str(public_domain),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "GZ_PARTITION": partition,
    })
    return env, str(public_domain), str(drive_domain), partition


def _marker_pids(partition: str) -> list[int]:
    """Возвращает PID живых процессов сессии по уникальному GZ_PARTITION."""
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
        try:
            state = stat.rsplit(")", 1)[1].split()[0]
        except (IndexError, AttributeError):
            state = ""
        if state == "Z":
            continue
        if needle in raw.split(b"\x00"):
            pids.append(pid)
    return sorted(pids)


def _wait_no_marker_pids(partition: str, timeout: float = 6.0) -> list[int]:
    """Дожидается завершения процессов сессии, при необходимости убивает их."""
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


class BenchmarkSession:
    """Изолированная симуляция с Motion Manager и планированием этапа 11."""

    def __init__(
        self,
        ws: InstalledWorkspace,
        setting: Path,
        drive_domain: str,
        timeout: float,
        log_path: Path,
    ) -> None:
        self.ws = ws
        self.setting = setting
        self.timeout = timeout
        self.log_path = log_path
        self.env, self.domain, _, self.partition = _session_env(ws)
        self.drive_domain = drive_domain
        self.env["IIWA_TEST_DRIVE_DOMAIN"] = str(drive_domain)
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{ws.install}/setup.bash'\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
            f"runtime_viewer:=headless rviz:=false simulation_timeout:={timeout} "
            f"motion_manager:=true motion_drive_domain:={drive_domain}"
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
        """Возвращает текст журнала запуска сессии."""
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_for_ready(self, timeout: float = 50.0) -> str:
        """Ждёт подтверждения готовности симуляции Gazebo."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск изолированной симуляции завершился до готовности.\n"
                    f"Код возврата: {self.proc.returncode}\nЖурнал:\n{text}"
                )
            time.sleep(0.2)
        raise AssertionError(
            "Симуляция не подтвердила готовность за отведённое время.\n"
            f"Журнал:\n{self.log_text()}"
        )

    def stop(self, timeout: float = 8.0) -> None:
        """Останавливает сессию и проверяет отсутствие оставшихся процессов."""
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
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
            f"После остановки остались процессы сессии: {remaining}\n"
            f"Журнал:\n{self.log_text()}"
        )


PROBE_PRELUDE = r"""
import io
import csv
import json
import math
import os
import re
import tempfile
import threading
import time
import uuid

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from moveit_msgs.msg import PlanningScene, RobotState as RobotStateMsg, RobotTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from iiwa_msgs.msg import (
    MotionStatus,
    PlanningGoal,
    SceneObject,
)
from iiwa_msgs.srv import (
    AnalyzeBenchmarkTrajectory,
    CancelPlannerBenchmark,
    ComputeFK,
    CreateSceneObject,
    DeleteSceneObject,
    ExportPlannerBenchmark,
    GetMotionStatus,
    GetPlannerBenchmark,
    GetPlannerRegistry,
    GetSceneSnapshot,
    GetSimulationStatus,
    ListPlannerBenchmarks,
    RunPlannerBenchmark,
)

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
JOINTS = [f"joint{i}" for i in range(1, 8)]
METRIC_KEYS = [
    "planning_time_s",
    "length_rad",
    "duration_s",
    "peak_velocity_rad_s",
    "peak_acceleration_rad_s2",
    "peak_jerk_rad_s3",
    "min_clearance_m",
]

rclpy.init()
node = Node("stage11_benchmark_probe")
executor = MultiThreadedExecutor(num_threads=12)
executor.add_node(node)


def __spin_executor():
    try:
        executor.spin()
    except Exception:
        pass


__exec_thread = threading.Thread(target=__spin_executor, daemon=True)
__exec_thread.start()

_services = {}
_joint_lock = threading.Lock()
_latest_joints = None
_latest_velocities = []


def _on_joint_state(msg):
    global _latest_joints, _latest_velocities
    positions = [float(v) for v in msg.position]
    velocities = [float(v) for v in msg.velocity]
    if len(positions) >= 7:
        with _joint_lock:
            _latest_joints = positions[:7]
            _latest_velocities = velocities[:7] if len(velocities) >= 7 else []


node.create_subscription(JointState, "/joint_states", _on_joint_state, 20)


def _client(service_type, name):
    client = _services.get(name)
    if client is None:
        client = node.create_client(service_type, name)
        _services[name] = client
    return client


def call_service(service_type, name, request, timeout=60.0):
    client = _client(service_type, name)
    if not client.wait_for_service(timeout_sec=15.0):
        raise RuntimeError(f"Сервис {name} недоступен")
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not future.done():
        raise TimeoutError(f"Сервис {name} не ответил за {timeout} с")
    return future.result()


def call_async(service_type, name, request):
    client = _client(service_type, name)
    if not client.wait_for_service(timeout_sec=15.0):
        raise RuntimeError(f"Сервис {name} недоступен")
    return client.call_async(request)


def has_cyrillic(text):
    return bool(CYRILLIC.search(text or ""))


def joints():
    with _joint_lock:
        return list(_latest_joints) if _latest_joints is not None else None


def wait_joints(timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = joints()
        if value is not None and len(value) == 7:
            return value
        time.sleep(0.02)
    raise AssertionError("Не получены положения суставов /joint_states")


def wait_until(condition, timeout=30.0, step=0.05, message="условие"):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if condition():
                return True
        except Exception:
            pass
        time.sleep(step)
    raise AssertionError(f"Не дождались: {message}")


def motion_status():
    return call_service(
        GetMotionStatus, "/motion/status", GetMotionStatus.Request(), timeout=15.0
    ).status


def sim_status():
    return call_service(
        GetSimulationStatus, "/simulation/status", GetSimulationStatus.Request(), timeout=15.0
    )


def wait_scene_consistent(timeout=20.0):
    wait_until(
        lambda: (
            (lambda resp: resp.success and resp.status.consistent and not resp.status.stale)(sim_status())
        ),
        timeout,
        step=0.2,
        message="согласованность сцены",
    )
    return True


def joint_drift(before, after):
    return max(abs(a - b) for a, b in zip(before, after))


def registry():
    resp = call_service(
        GetPlannerRegistry, "/planning/get_planners", GetPlannerRegistry.Request(), timeout=20.0
    )
    assert resp.success, resp.message
    return resp.registry


def fk_pose(q):
    req = ComputeFK.Request()
    req.joint_positions = [float(v) for v in q]
    req.link_name = "tcp"
    req.frame_id = "world"
    req.check_collisions = False
    resp = call_service(
        ComputeFK, "/planning/forward_kinematics", req, timeout=20.0
    )
    assert resp.success, f"FK недоступна: {resp.code} {resp.message}"
    return resp.pose.pose


def make_pose(position):
    p = Pose()
    p.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
    p.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    return p


def make_pose_stamped(pose, frame_id="world"):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose = pose
    return msg


def robot_state_msg(q):
    msg = RobotStateMsg()
    msg.joint_state.name = list(JOINTS)
    msg.joint_state.position = [float(v) for v in q]
    return msg


def create_scene_box(object_id, position, dimensions=(0.08, 0.08, 0.08)):
    req = CreateSceneObject.Request()
    req.object.id = object_id
    req.object.shape = "box"
    req.object.pose = make_pose(position)
    req.object.dimensions.x = float(dimensions[0])
    req.object.dimensions.y = float(dimensions[1])
    req.object.dimensions.z = float(dimensions[2])
    req.object.is_static = False
    resp = call_service(CreateSceneObject, "/scene/create_object", req, timeout=45.0)
    assert resp.success, f"Не удалось создать объект {object_id}: {resp.code} {resp.message}"
    return resp


def delete_scene_box(object_id):
    req = DeleteSceneObject.Request()
    req.id = object_id
    return call_service(DeleteSceneObject, "/scene/delete_object", req, timeout=45.0)


def goal_joints(q):
    goal = PlanningGoal()
    goal.type = "joints"
    goal.joints = [float(v) for v in q]
    goal.velocity_scaling = 0.3
    goal.acceleration_scaling = 0.3
    goal.planning_attempts = 1
    goal.planning_time = 3.0
    goal.avoid_collisions = True
    return goal


def goal_pose(pose):
    goal = PlanningGoal()
    goal.type = "pose"
    goal.pose = make_pose_stamped(pose)
    goal.velocity_scaling = 0.3
    goal.acceleration_scaling = 0.3
    goal.planning_attempts = 1
    goal.planning_time = 3.0
    goal.avoid_collisions = True
    return goal


def point_time(point):
    return float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9


def metrics_present_list(metrics):
    return [bool(v) for v in metrics.present]


def trajectory_arrays(trajectory):
    points = list(trajectory.joint_trajectory.points)
    times = [point_time(point) for point in points]
    positions = [[float(v) for v in point.positions] for point in points]
    velocities = [[float(v) for v in point.velocities] for point in points]
    accelerations = [[float(v) for v in point.accelerations] for point in points]
    return times, positions, velocities, accelerations


def recompute_metrics(trajectory):
    times, positions, velocities, accelerations = trajectory_arrays(trajectory)
    length = 0.0
    for index in range(len(positions) - 1):
        diff = np.array(positions[index + 1]) - np.array(positions[index])
        length += float(np.linalg.norm(diff))
    duration = times[-1] - times[0] if len(times) >= 2 else None
    peak_v = max((abs(v) for row in velocities for v in row), default=0.0)
    peak_a = max((abs(a) for row in accelerations for a in row), default=0.0)
    peak_j = 0.0
    for index in range(len(times) - 1):
        dt = times[index + 1] - times[index]
        if dt <= 1e-12:
            continue
        for joint_index in range(7):
            jerk = abs(accelerations[index + 1][joint_index] - accelerations[index][joint_index]) / dt
            peak_j = max(peak_j, jerk)
    return {
        "length_rad": float(length),
        "duration_s": float(duration) if duration is not None else None,
        "peak_velocity_rad_s": float(peak_v),
        "peak_acceleration_rad_s2": float(peak_a),
        "peak_jerk_rad_s3": float(peak_j),
    }


def recompute_summary(runs):
    successes = [run for run in runs if run["outcome"] == "SUCCESS"]
    total = len(runs)
    success_count = len(successes)
    outcomes = {"SUCCESS": 0, "FAILED": 0, "TIMEOUT": 0, "CANCELLED": 0}
    for run in runs:
        outcomes[run["outcome"]] = outcomes.get(run["outcome"], 0) + 1
    metrics = {}
    for key in METRIC_KEYS:
        values = [
            float(run[key])
            for run in successes
            if run.get(key) is not None and math.isfinite(float(run[key]))
        ]
        if values:
            metrics[key] = {
                "available": True,
                "count": len(values),
                "mean": sum(values) / len(values),
                "min": min(values),
                "max": max(values),
            }
        else:
            metrics[key] = {
                "available": False,
                "count": 0,
                "mean": None,
                "min": None,
                "max": None,
            }
    return {
        "total_runs": total,
        "success_count": success_count,
        "failure_count": outcomes.get("FAILED", 0),
        "timeout_count": outcomes.get("TIMEOUT", 0),
        "cancelled_count": outcomes.get("CANCELLED", 0),
        "success_rate": success_count / total if total else 0.0,
        "outcomes": outcomes,
        "metric_scope": "successful_runs",
        "metrics": metrics,
    }
"""


def _run_probe(session: BenchmarkSession, code: str, timeout: int = 240) -> dict:
    """Выполняет Python-пробу в изолированном окружении сессии."""
    import textwrap

    probe_path = session.ws.workdir / f"probe_{uuid.uuid4().hex[:10]}.py"
    indented = textwrap.indent(code, "    ")
    probe_source = (
        PROBE_PRELUDE
        + "\n\nembedded_ok = True\ntry:\n"
        + indented
        + "\nexcept BaseException:\n"
        "    import traceback, sys\n"
        "    traceback.print_exc()\n"
        "    sys.stdout.flush()\n"
        "    sys.stderr.flush()\n"
        "    __import__('os')._exit(1)\n"
        "import sys\n"
        "sys.stdout.flush()\n"
        "sys.stderr.flush()\n"
        "__import__('os')._exit(0)\n"
    )
    probe_path.write_text(probe_source, encoding="utf-8")
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{session.ws.install}/setup.bash'\n"
        f"python3 '{probe_path}'\n"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", script],
        cwd=session.ws.workdir,
        env=session.env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Проба сравнения планировщиков завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}\n"
            f"Журнал запуска (хвост):\n{session.log_text()[-6000:]}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    assert lines, f"Проба не напечатала JSON.\nstderr:\n{result.stderr}"
    return json.loads(lines[-1])


@pytest.fixture(scope="module")
def benchmark_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна изолированная симуляция этапа 11 на модуль тестов."""
    tmp = tmp_path_factory.mktemp("planning_benchmarks_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    _env, _public_domain, drive_domain, _partition = _session_env(installed_workspace)
    session = BenchmarkSession(
        installed_workspace,
        setting,
        drive_domain=drive_domain,
        timeout=30.0,
        log_path=tmp / "launch.log",
    )
    try:
        session.wait_for_ready(timeout=55.0)
        probe = _run_probe(
            session,
            r"""
wait_until(
    lambda: motion_status().state in ("IDLE", "READY"),
    35.0,
    message="состояние Motion Manager",
)
wait_until(lambda: motion_status().revision > 0, 30.0, message="ревизия сцены")
wait_scene_consistent(25.0)
wait_joints(15.0)
required = [
    ("/planning/benchmark/run", RunPlannerBenchmark),
    ("/planning/benchmark/export", ExportPlannerBenchmark),
    ("/planning/benchmark/get", GetPlannerBenchmark),
    ("/planning/benchmark/list", ListPlannerBenchmarks),
    ("/planning/benchmark/analyze", AnalyzeBenchmarkTrajectory),
    ("/planning/benchmark/cancel", CancelPlannerBenchmark),
    ("/planning/get_planners", GetPlannerRegistry),
    ("/planning/scene_snapshot", GetSceneSnapshot),
]
for service_name, service_type in required:
    client = node.create_client(service_type, service_name)
    assert client.wait_for_service(timeout_sec=30.0), f"Нет сервиса {service_name}"
print(json.dumps({"ready": True, "state": motion_status().state}, ensure_ascii=False))
""",
            timeout=120,
        )
        assert probe["ready"]
        yield session
    finally:
        session.stop()


def test_comparability_75_percent_missing_metrics_and_zero_drive_commands(
    benchmark_session: BenchmarkSession,
) -> None:
    """«Сопоставимость»: 3 из 4 запусков успешны, CIRC, таймаут и отмена реальны."""
    data = _run_probe(
        benchmark_session,
        r"""
wait_until(lambda: motion_status().revision > 0, 20.0, message="ревизия сцены")
wait_scene_consistent(20.0)
wait_joints()
st0 = motion_status()
drive0 = int(st0.drive_command_count)
q_before = wait_joints()
reg = registry()
available_ids = {entry.id for entry in reg.planners if entry.available}

q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
q1 = [0.6, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
p1 = fk_pose(q1)
planners = [
    "ompl/RRTConnect",
    "pilz_industrial_motion_planner/PTP",
    "pilz_industrial_motion_planner/LIN",
    "pilz_industrial_motion_planner/CIRC",
]
assert all(pid in available_ids for pid in planners), sorted(available_ids)
summary = {}
try:
    wait_scene_consistent(20.0)
    time.sleep(0.4)

    goal = goal_pose(p1)
    goal.planning_time = 8.0
    series_id = "stage11_comparable_" + uuid.uuid4().hex[:8]
    request = RunPlannerBenchmark.Request()
    request.planners = list(planners)
    request.series_id = series_id
    request.goal = goal
    request.has_start_state = True
    request.start_state = robot_state_msg(q0)
    request.repeats = 1
    request.timeout = 10.0
    request.expected_revision = 0
    request.expected_epoch = 0
    response = call_service(
        RunPlannerBenchmark, "/planning/benchmark/run", request, timeout=180.0
    )
    assert response.success, f"{response.code}: {response.message}"
    assert response.series_id == series_id
    assert has_cyrillic(response.message), response.message
    series = response.series
    snap = series
    runs = list(series.runs)
    summary_resp = series
    assert len(runs) == 4, len(runs)
    assert [run.planner for run in runs] == planners
    assert all(int(run.repeat) == 1 for run in runs)
    assert int(summary_resp.total_runs) == 4
    assert int(summary_resp.success_count) == 3, [
        (r.planner, r.outcome, r.code, r.message) for r in runs
    ]
    assert int(summary_resp.failure_count) == 1
    assert int(summary_resp.timeout_count) == 0
    assert int(summary_resp.cancelled_count) == 0
    assert abs(float(summary_resp.success_rate) - 0.75) < 1e-9

    # Снимок задачи фиксирует сцену, старт, цель, версии, параметры, повторы, seed и таймауты.
    assert snap.series_id == series_id
    assert snap.group_name == "iiwa_arm"
    assert snap.pose_link == "tcp"
    assert snap.goal.type == "pose"
    assert abs(snap.goal.pose.pose.position.x - p1.position.x) < 1e-6
    assert abs(snap.goal.pose.pose.position.y - p1.position.y) < 1e-6
    assert abs(snap.goal.pose.pose.position.z - p1.position.z) < 1e-6
    assert max(abs(a - b) for a, b in zip(snap.start_joints, q0)) < 1e-9
    assert snap.moveit_version.startswith("2.12.4"), snap.moveit_version
    assert snap.ompl_version.startswith("1.7.0"), snap.ompl_version
    assert [item.id for item in snap.selected_planners] == planners
    assert all(item.available for item in snap.selected_planners)
    assert int(snap.repeats) == 1
    assert len(snap.seed_names) >= 1
    assert snap.seed_names[0] == "start"
    assert len(snap.seed_joints_flat) == 7 * len(snap.seed_names)
    assert max(abs(a - b) for a, b in zip(list(snap.seed_joints_flat)[:7], q0)) < 1e-9
    assert float(snap.planning_time_budget_s) > 0.0
    assert float(snap.timeout_s) > 0.0
    assert abs(float(snap.velocity_scaling) - 0.3) < 1e-9
    assert abs(float(snap.acceleration_scaling) - 0.3) < 1e-9
    assert int(snap.planning_attempts) == 1
    assert abs(float(snap.discretization_step_s) - 0.01) < 1e-12
    assert snap.parametrization == "moveit_time_optimal", snap.parametrization
    assert snap.jerk_method == "finite_difference_acceleration", snap.jerk_method
    assert snap.clearance_method == "collision_distance_sampling", snap.clearance_method
    assert int(snap.revision) > 0 and int(snap.epoch) > 0
    assert snap.scene.world is not None

    # Неуспешный запуск: сохранена русская причина, метрики траектории отсутствуют (NaN), не 0.
    failed = [run for run in runs if run.outcome != "SUCCESS"]
    assert len(failed) == 1, [(r.planner, r.outcome) for r in runs]
    failed_run = failed[0]
    assert failed_run.planner == "pilz_industrial_motion_planner/CIRC", failed_run.planner
    assert not failed_run.success
    assert not failed_run.timed_out and not failed_run.cancelled
    assert failed_run.code, failed_run.code
    assert failed_run.message and has_cyrillic(failed_run.message), failed_run.message
    fm = failed_run.metrics
    assert not fm.available
    assert len(fm.present) == 7
    present = metrics_present_list(fm)
    assert present[1:] == [False] * 6, present
    assert set(fm.missing) >= {
        "length_rad",
        "duration_s",
        "peak_velocity_rad_s",
        "peak_acceleration_rad_s2",
        "peak_jerk_rad_s3",
        "min_clearance_m",
    }, list(fm.missing)
    for key in METRIC_KEYS[1:]:
        value = float(getattr(fm, key))
        assert math.isnan(value), f"Отсутствующая метрика {key} заменена значением {value!r}"
    assert not failed_run.has_trajectory
    assert len(failed_run.trajectory.joint_trajectory.points) == 0

    # Успешные запуски имеют реальные метрики и траекторию с временными метками.
    for run in runs:
        if run.outcome != "SUCCESS":
            continue
        assert run.success and not run.timed_out and not run.cancelled
        assert run.message and has_cyrillic(run.message), run.message
        metrics = run.metrics
        assert metrics.available, run.planner
        assert metrics_present_list(metrics) == [True] * 7, run.planner
        assert list(metrics.missing) == [], list(metrics.missing)
        for key in METRIC_KEYS:
            value = float(getattr(metrics, key))
            assert math.isfinite(value), (run.planner, key, value)
        assert float(metrics.planning_time_s) > 0.0
        assert float(metrics.length_rad) > 0.0
        assert float(metrics.duration_s) > 0.0
        assert float(metrics.peak_velocity_rad_s) > 0.0
        assert float(metrics.peak_acceleration_rad_s2) > 0.0
        assert float(metrics.peak_jerk_rad_s3) >= 0.0
        assert float(metrics.min_clearance_m) > 0.0
        assert run.has_trajectory
        points = list(run.trajectory.joint_trajectory.points)
        assert len(points) >= 2
        times = [point_time(point) for point in points]
        assert all(times[i] < times[i + 1] for i in range(len(times) - 1))
        assert abs(float(metrics.duration_s) - (times[-1] - times[0])) < 1e-6
        assert list(run.trajectory.joint_trajectory.joint_names) == JOINTS

    # Отказ явного выбора без auto/скрытого fallback.
    bad_requests = []
    empty = RunPlannerBenchmark.Request()
    empty.goal = goal
    empty.has_start_state = True
    empty.start_state = robot_state_msg(q0)
    empty.timeout = 2.0
    bad_requests.append(("empty", empty))
    auto = RunPlannerBenchmark.Request()
    auto.planners = ["auto"]
    auto.goal = goal
    auto.has_start_state = True
    auto.start_state = robot_state_msg(q0)
    auto.timeout = 2.0
    bad_requests.append(("auto", auto))
    duplicate = RunPlannerBenchmark.Request()
    duplicate.planners = [planners[0], planners[0]]
    duplicate.goal = goal
    duplicate.has_start_state = True
    duplicate.start_state = robot_state_msg(q0)
    duplicate.timeout = 2.0
    bad_requests.append(("duplicate", duplicate))
    rejected = []
    for label, bad in bad_requests:
        bad_resp = call_service(
            RunPlannerBenchmark, "/planning/benchmark/run", bad, timeout=20.0
        )
        assert not bad_resp.success, f"Недопустимый запрос '{label}' принят"
        assert bad_resp.message and has_cyrillic(bad_resp.message), bad_resp.message
        rejected.append((label, bad_resp.code))

    # Экспорт JSON и CSV той же серии: отсутствующие метрики не нули.
    export_dir = tempfile.mkdtemp(prefix="stage11_compare_", dir=os.getcwd())
    json_path = os.path.join(export_dir, "series.json")
    csv_path = os.path.join(export_dir, "series.csv")
    json_req = ExportPlannerBenchmark.Request()
    json_req.series_id = series_id
    json_req.format = "json"
    json_req.path = json_path
    json_resp = call_service(
        ExportPlannerBenchmark, "/planning/benchmark/export", json_req, timeout=30.0
    )
    assert json_resp.success, json_resp.message
    assert json_resp.path == json_path and os.path.isfile(json_path)
    assert open(json_path, encoding="utf-8").read() == json_resp.content
    csv_req = ExportPlannerBenchmark.Request()
    csv_req.series_id = series_id
    csv_req.format = "csv"
    csv_req.path = csv_path
    csv_resp = call_service(
        ExportPlannerBenchmark, "/planning/benchmark/export", csv_req, timeout=30.0
    )
    assert csv_resp.success, csv_resp.message
    assert csv_resp.path == csv_path and os.path.isfile(csv_path)
    assert open(csv_path, encoding="utf-8").read() == csv_resp.content
    payload = json.loads(json_resp.content)
    rows = list(csv.DictReader(io.StringIO(csv_resp.content)))
    assert len(payload["runs"]) == len(rows) == 4
    for index, run_json in enumerate(payload["runs"]):
        row = rows[index]
        assert row["series_id"] == series_id
        assert row["planner"] == run_json["planner"]
        assert row["outcome"] == run_json["outcome"]
        assert json.loads(row["missing_metrics"]) == run_json["missing_metrics"]
        for key in METRIC_KEYS:
            if run_json[key] is None:
                assert row[key] == "", (key, row[key])
            else:
                assert row[key] != ""
                assert abs(float(row[key]) - float(run_json[key])) < 1e-9
        assert json.loads(row["units"]) == payload["units"]
        assert abs(float(row["discretization_step_s"]) - 0.01) < 1e-12
        assert row["parametrization"] == "moveit_time_optimal"
        assert json.loads(row["summary_json"]) == payload["summary"]

    # Реальный таймаут: отдельный исход с причиной и без метрик траектории.
    timeout_req = RunPlannerBenchmark.Request()
    timeout_req.planners = ["chomp/CHOMP"]
    timeout_req.series_id = "stage11_timeout_" + uuid.uuid4().hex[:8]
    timeout_req.goal = goal_joints(q1)
    timeout_req.has_start_state = True
    timeout_req.start_state = robot_state_msg(q0)
    timeout_req.repeats = 1
    timeout_req.timeout = 0.2
    timeout_resp = call_service(
        RunPlannerBenchmark, "/planning/benchmark/run", timeout_req, timeout=60.0
    )
    assert timeout_resp.success, f"{timeout_resp.code}: {timeout_resp.message}"
    timeout_run = list(timeout_resp.series.runs)[0]
    assert timeout_run.outcome == "TIMEOUT", (timeout_run.outcome, timeout_run.code, timeout_run.message)
    assert timeout_run.timed_out and not timeout_run.success and not timeout_run.cancelled
    assert timeout_run.code == "PLANNER_TIMEOUT"
    assert timeout_run.message and has_cyrillic(timeout_run.message)
    assert int(timeout_resp.series.timeout_count) == 1
    assert int(timeout_resp.series.success_count) == 0
    assert float(timeout_resp.series.success_rate) == 0.0
    assert math.isnan(float(timeout_run.metrics.length_rad))
    assert not timeout_run.metrics.available

    # Реальная отмена активной серии: отдельный исход CANCELLED с причиной.
    cancel_id = "stage11_cancel_" + uuid.uuid4().hex[:8]
    cancel_req = RunPlannerBenchmark.Request()
    cancel_req.planners = ["chomp/CHOMP"]
    cancel_req.series_id = cancel_id
    cancel_req.goal = goal_joints(q1)
    cancel_req.has_start_state = True
    cancel_req.start_state = robot_state_msg(q0)
    cancel_req.repeats = 2
    cancel_req.timeout = 5.0
    cancel_future = call_async(RunPlannerBenchmark, "/planning/benchmark/run", cancel_req)
    cancel_response = None
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline and not cancel_future.done():
        cancel_srv = CancelPlannerBenchmark.Request()
        cancel_srv.series_id = cancel_id
        candidate = call_service(
            CancelPlannerBenchmark, "/planning/benchmark/cancel", cancel_srv, timeout=10.0
        )
        if candidate.success:
            cancel_response = candidate
            break
        time.sleep(0.05)
    assert cancel_response is not None, "Не удалось отменить активную серию"
    assert has_cyrillic(cancel_response.message), cancel_response.message
    deadline = time.monotonic() + 30.0
    while not cancel_future.done() and time.monotonic() < deadline:
        time.sleep(0.02)
    assert cancel_future.done(), "Серия не завершилась после отмены"
    cancelled_series = cancel_future.result()
    assert cancelled_series.success, f"{cancelled_series.code}: {cancelled_series.message}"
    cancelled_runs = list(cancelled_series.series.runs)
    assert len(cancelled_runs) == 2
    assert int(cancelled_series.series.cancelled_count) >= 1
    assert any(run.cancelled and run.outcome == "CANCELLED" for run in cancelled_runs)
    for run in cancelled_runs:
        if run.outcome == "CANCELLED":
            assert run.cancelled and not run.success
            assert run.message and has_cyrillic(run.message)
            assert not run.metrics.available
            assert math.isnan(float(run.metrics.length_rad))
            assert not run.has_trajectory

    summary = {
        "outcomes": [(r.planner, r.outcome) for r in runs],
        "failed_code": failed_run.code,
        "failed_message": failed_run.message,
        "failed_missing": list(fm.missing),
        "success_metrics": [
            dict(
                {"planner": r.planner},
                **{key: float(getattr(r.metrics, key)) for key in METRIC_KEYS},
            )
            for r in runs if r.outcome == "SUCCESS"
        ],
        "success_rate": float(summary_resp.success_rate),
        "rejected": rejected,
        "json_path": json_path,
        "csv_path": csv_path,
        "timeout_run": {
            "outcome": timeout_run.outcome,
            "code": timeout_run.code,
            "message": timeout_run.message,
        },
        "cancel": {
            "cancelled_count": int(cancelled_series.series.cancelled_count),
            "outcomes": [(r.outcome, r.code) for r in cancelled_runs],
            "messages": [r.message for r in cancelled_runs],
        },
    }
finally:
    pass

time.sleep(0.5)
drive_after = int(motion_status().drive_command_count)
q_after = wait_joints()
summary["drive_before"] = drive0
summary["drive_after"] = drive_after
summary["joint_drift"] = float(joint_drift(q_before, q_after))
assert drive_after == drive0, f"Бенчмарк отправил команды приводу: {drive0} -> {drive_after}"
assert summary["joint_drift"] < 5e-3, f"Бенчмарк сдвинул робота: {summary['joint_drift']}"
print(json.dumps(summary, ensure_ascii=False))
""",
        timeout=300,
    )
    assert data["success_rate"] == 0.75
    assert len(data["outcomes"]) == 4
    assert [item[1] for item in data["outcomes"]].count("SUCCESS") == 3
    assert [item[1] for item in data["outcomes"]].count("FAILED") == 1
    assert data["drive_before"] == data["drive_after"]
    assert data["joint_drift"] < 0.005
    assert data["failed_code"]
    assert CYRILLIC.search(data["failed_message"]), data["failed_message"]
    for key in METRIC_KEYS[1:]:
        assert key in data["failed_missing"]
    for metrics in data["success_metrics"]:
        for key in METRIC_KEYS:
            assert metrics[key] is not None
            assert metrics["planning_time_s"] > 0.0
            assert metrics["length_rad"] > 0.0
            assert metrics["duration_s"] > 0.0
            assert metrics["peak_velocity_rad_s"] > 0.0
            assert metrics["peak_acceleration_rad_s2"] > 0.0
            assert metrics["peak_jerk_rad_s3"] >= 0.0
            assert metrics["min_clearance_m"] > 0.0
    assert data["timeout_run"]["outcome"] == "TIMEOUT"
    assert data["timeout_run"]["code"] == "PLANNER_TIMEOUT"
    assert CYRILLIC.search(data["timeout_run"]["message"])
    assert data["cancel"]["cancelled_count"] >= 1
    assert any(outcome == "CANCELLED" for outcome, _ in data["cancel"]["outcomes"])
    assert any(CYRILLIC.search(message) for message in data["cancel"]["messages"])
    assert Path(data["json_path"]).is_file()
    assert Path(data["csv_path"]).is_file()


def test_metrics_export_known_trajectory_and_summary_reproducibility(
    benchmark_session: BenchmarkSession,
) -> None:
    """«Метрики»: реальные метрики, сверка с известной траекторией, JSON=CSV."""
    data = _run_probe(
        benchmark_session,
        r"""
wait_until(lambda: motion_status().revision > 0, 20.0, message="ревизия сцены")
wait_scene_consistent(20.0)
wait_joints()
st0 = motion_status()
drive0 = int(st0.drive_command_count)
q_before = wait_joints()
reg = registry()
available_ids = {entry.id for entry in reg.planners if entry.available}

q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
q1 = [0.46, -0.55, 0.86, -1.2, 0.66, 1.0, 0.36]
planners = ["ompl/RRTConnect", "pilz_industrial_motion_planner/PTP"]
assert all(pid in available_ids for pid in planners), sorted(available_ids)
obstacle_id = "stage11_metrics_obstacle_" + uuid.uuid4().hex[:8]
wait_scene_consistent(20.0)
time.sleep(0.4)
scene_has_obstacle = False
for _attempt in range(5):
    create_scene_box(obstacle_id, [1.5, 0.0, 0.5], (0.05, 0.05, 0.05))
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        snap_resp = call_service(
            GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request(), timeout=15.0
        )
        if snap_resp.success and obstacle_id in [
            obj.id for obj in snap_resp.scene.world.collision_objects
        ]:
            scene_has_obstacle = True
            break
        time.sleep(0.2)
    if scene_has_obstacle:
        break
assert scene_has_obstacle, "Препятствие не появилось в снимке Planning Scene"
time.sleep(0.4)

series_id = "stage11_metrics_" + uuid.uuid4().hex[:8]
request = RunPlannerBenchmark.Request()
request.planners = list(planners)
request.series_id = series_id
request.goal = goal_joints(q1)
request.has_start_state = True
request.start_state = robot_state_msg(q0)
request.repeats = 1
request.timeout = 8.0
request.expected_revision = 0
request.expected_epoch = 0
response = call_service(
    RunPlannerBenchmark, "/planning/benchmark/run", request, timeout=120.0
)
assert response.success, f"{response.code}: {response.message}"
series = response.series
runs = list(series.runs)
assert len(runs) == 2
assert all(run.outcome == "SUCCESS" for run in runs), [
    (r.planner, r.outcome, r.code, r.message) for r in runs
]
assert int(series.success_count) == 2
assert abs(float(series.success_rate) - 1.0) < 1e-9
assert series.moveit_version.startswith("2.12.4")
assert series.ompl_version.startswith("1.7.0")
assert obstacle_id in [obj.id for obj in series.scene.world.collision_objects]

recomputed = []
for run in runs:
    metrics = run.metrics
    assert metrics.available
    assert metrics_present_list(metrics) == [True] * 7
    values = {key: float(getattr(metrics, key)) for key in METRIC_KEYS}
    for key, value in values.items():
        assert math.isfinite(value), (run.planner, key, value)
    assert values["planning_time_s"] > 0.0
    assert values["length_rad"] > 0.0
    assert values["duration_s"] > 0.0
    assert values["peak_velocity_rad_s"] > 0.0
    assert values["peak_acceleration_rad_s2"] > 0.0
    assert values["peak_jerk_rad_s3"] >= 0.0
    assert values["min_clearance_m"] > 0.0
    assert run.has_trajectory
    computed = recompute_metrics(run.trajectory)
    times, positions, velocities, accelerations = trajectory_arrays(run.trajectory)
    assert len(times) >= 2
    assert all(len(row) == 7 for row in positions)
    assert all(len(row) == 7 for row in velocities)
    assert all(len(row) == 7 for row in accelerations)
    assert abs(values["duration_s"] - (times[-1] - times[0])) < 1e-6
    assert abs(values["length_rad"] - computed["length_rad"]) < 1e-5, (
        values["length_rad"], computed["length_rad"]
    )
    assert abs(values["duration_s"] - computed["duration_s"]) < 1e-5
    assert abs(values["peak_velocity_rad_s"] - computed["peak_velocity_rad_s"]) < 1e-5
    assert abs(values["peak_acceleration_rad_s2"] - computed["peak_acceleration_rad_s2"]) < 1e-5
    assert abs(values["peak_jerk_rad_s3"] - computed["peak_jerk_rad_s3"]) < 1e-4
    recomputed.append({
        "planner": run.planner,
        "metrics": values,
        "computed": computed,
    })

# Экспорт JSON и CSV одной серии в файлы и через ROS-сервисы.
export_dir = tempfile.mkdtemp(prefix="stage11_metrics_", dir=os.getcwd())
json_path = os.path.join(export_dir, "metrics_series.json")
csv_path = os.path.join(export_dir, "metrics_series.csv")
json_req = ExportPlannerBenchmark.Request()
json_req.series_id = series_id
json_req.format = "json"
json_req.path = json_path
json_resp = call_service(
    ExportPlannerBenchmark, "/planning/benchmark/export", json_req, timeout=30.0
)
assert json_resp.success, json_resp.message
assert json_resp.format == "json"
assert open(json_path, encoding="utf-8").read() == json_resp.content
csv_req = ExportPlannerBenchmark.Request()
csv_req.series_id = series_id
csv_req.format = "csv"
csv_req.path = csv_path
csv_resp = call_service(
    ExportPlannerBenchmark, "/planning/benchmark/export", csv_req, timeout=30.0
)
assert csv_resp.success, csv_resp.message
assert csv_resp.format == "csv"
assert open(csv_path, encoding="utf-8").read() == csv_resp.content

payload = json.loads(json_resp.content)
rows = list(csv.DictReader(io.StringIO(csv_resp.content)))
assert payload["schema"] == "iiwa-planner-benchmark-v1"
assert payload["series_id"] == series_id
assert payload["units"] == {
    "planning_time_s": "с",
    "length_rad": "рад",
    "duration_s": "с",
    "peak_velocity_rad_s": "рад/с",
    "peak_acceleration_rad_s2": "рад/с^2",
    "peak_jerk_rad_s3": "рад/с^3",
    "min_clearance_m": "м",
}
assert abs(float(payload["discretization"]["step_s"]) - 0.01) < 1e-12
assert payload["discretization"]["parametrization"] == "moveit_time_optimal"
assert payload["discretization"]["jerk_method"] == "finite_difference_acceleration"
assert payload["discretization"]["clearance_method"] == "collision_distance_sampling"
assert len(payload["runs"]) == len(rows) == 2
for index, run_json in enumerate(payload["runs"]):
    row = rows[index]
    assert run_json["outcome"] == "SUCCESS"
    assert row["series_id"] == series_id
    assert row["planner"] == run_json["planner"]
    assert row["outcome"] == run_json["outcome"]
    assert row["has_metrics"] == "true"
    assert json.loads(row["units"]) == payload["units"]
    assert abs(float(row["discretization_step_s"]) - 0.01) < 1e-12
    assert row["parametrization"] == "moveit_time_optimal"
    assert json.loads(row["summary_json"]) == payload["summary"]
    for key in METRIC_KEYS:
        assert run_json[key] is not None
        assert row[key] != ""
        assert abs(float(row[key]) - float(run_json[key])) < 1e-9

# Сводка воспроизводится из отдельных записей JSON и CSV.
expected_summary = recompute_summary(payload["runs"])
assert int(payload["summary"]["total_runs"]) == expected_summary["total_runs"]
assert int(payload["summary"]["success_count"]) == expected_summary["success_count"]
assert int(payload["summary"]["failure_count"]) == expected_summary["failure_count"]
assert int(payload["summary"]["timeout_count"]) == expected_summary["timeout_count"]
assert int(payload["summary"]["cancelled_count"]) == expected_summary["cancelled_count"]
assert abs(float(payload["summary"]["success_rate"]) - expected_summary["success_rate"]) < 1e-12
for key in METRIC_KEYS:
    got = payload["summary"]["metrics"][key]
    want = expected_summary["metrics"][key]
    assert bool(got["available"]) == want["available"]
    assert int(got["count"]) == want["count"]
    if want["available"]:
        assert abs(float(got["mean"]) - want["mean"]) < 1e-6
        assert abs(float(got["min"]) - want["min"]) < 1e-6
        assert abs(float(got["max"]) - want["max"]) < 1e-6
    else:
        assert got["mean"] is None and got["min"] is None and got["max"] is None
from_csv_runs = []
for row in rows:
    item = {
        "outcome": row["outcome"],
        "planner": row["planner"],
        "success": row["success"] == "true",
    }
    for key in METRIC_KEYS:
        item[key] = None if row[key] == "" else float(row[key])
    from_csv_runs.append(item)
expected_from_csv = recompute_summary(from_csv_runs)
assert int(payload["summary"]["success_count"]) == expected_from_csv["success_count"]
for key in METRIC_KEYS:
    got = payload["summary"]["metrics"][key]
    want = expected_from_csv["metrics"][key]
    assert int(got["count"]) == want["count"]
    if want["available"]:
        assert abs(float(got["mean"]) - want["mean"]) < 1e-6
        assert abs(float(got["min"]) - want["min"]) < 1e-6
        assert abs(float(got["max"]) - want["max"]) < 1e-6

# Чтение и список сохранённых серий через ROS-сервисы.
get_req = GetPlannerBenchmark.Request()
get_req.series_id = series_id
get_resp = call_service(
    GetPlannerBenchmark, "/planning/benchmark/get", get_req, timeout=20.0
)
assert get_resp.success, get_resp.message
assert get_resp.series.series_id == series_id
assert int(get_resp.series.success_count) == 2
list_req = ListPlannerBenchmarks.Request()
list_req.limit = 0
list_resp = call_service(
    ListPlannerBenchmarks, "/planning/benchmark/list", list_req, timeout=20.0
)
assert list_resp.success, list_resp.message
listed_ids = list(list_resp.series_ids)
assert listed_ids.count(series_id) == 1, listed_ids
listed_index = listed_ids.index(series_id)
listed_summary = json.loads(list(list_resp.summaries_json)[listed_index])
listed_planners = [item["planner"] for item in listed_summary["planners"]]
assert listed_planners == planners
assert int(listed_summary["total_runs"]) == 2
assert int(listed_summary["success_count"]) == 2
assert abs(float(listed_summary["success_rate"]) - 1.0) < 1e-9

# Известная аналитическая траектория: q1(t)=0.2t+t^3/6, v=0.2+0.5t^2, a=t, jerk=1.
scene_resp = call_service(
    GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request(), timeout=20.0
)
assert scene_resp.success, scene_resp.message
base = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
dt_known = 0.05
count = 21
known_traj = RobotTrajectory()
known_traj.joint_trajectory.joint_names = list(JOINTS)
expected_positions = []
for index in range(count):
    t = index * dt_known
    point = JointTrajectoryPoint()
    position = list(base)
    position[0] = base[0] + 0.2 * t + (t ** 3) / 6.0
    velocity = [0.0] * 7
    velocity[0] = 0.2 + 0.5 * t * t
    acceleration = [0.0] * 7
    acceleration[0] = t
    point.positions = position
    point.velocities = velocity
    point.accelerations = acceleration
    sec = int(math.floor(t + 1e-12))
    point.time_from_start.sec = sec
    point.time_from_start.nanosec = int(round((t - sec) * 1e9))
    known_traj.joint_trajectory.points.append(point)
    expected_positions.append(position)
expected_length = sum(
    float(np.linalg.norm(np.array(expected_positions[i + 1]) - np.array(expected_positions[i])))
    for i in range(count - 1)
)
analyze_id = "stage11_known_" + uuid.uuid4().hex[:8]
analyze_req = AnalyzeBenchmarkTrajectory.Request()
analyze_req.series_id = analyze_id
analyze_req.trajectory = known_traj
analyze_req.planning_scene = scene_resp.scene
analyze_req.group_name = "iiwa_arm"
analyze_req.goal = goal_joints(expected_positions[-1])
analyze_req.parametrize = False
analyze_req.store_series = True
analyze_resp = call_service(
    AnalyzeBenchmarkTrajectory, "/planning/benchmark/analyze", analyze_req, timeout=60.0
)
assert analyze_resp.success, f"{analyze_resp.code}: {analyze_resp.message}"
assert analyze_resp.message and has_cyrillic(analyze_resp.message)
known_metrics = analyze_resp.metrics
assert known_metrics.available
assert metrics_present_list(known_metrics) == [True] * 7
assert abs(float(known_metrics.length_rad) - expected_length) < 1e-6, (
    float(known_metrics.length_rad), expected_length
)
assert abs(float(known_metrics.length_rad) - 0.2 - 1.0 / 6.0) < 1e-6
assert abs(float(known_metrics.duration_s) - 1.0) < 1e-6
assert abs(float(known_metrics.peak_velocity_rad_s) - 0.7) < 1e-6
assert abs(float(known_metrics.peak_acceleration_rad_s2) - 1.0) < 1e-6
assert abs(float(known_metrics.peak_jerk_rad_s3) - 1.0) < 1e-6
assert math.isfinite(float(known_metrics.min_clearance_m))
assert float(known_metrics.min_clearance_m) > 0.0
assert int(analyze_resp.series.success_count) == 1
assert len(analyze_resp.normalized_trajectory.joint_trajectory.points) == count
known_json = json.loads(analyze_resp.json)
known_rows = list(csv.DictReader(io.StringIO(analyze_resp.csv)))
assert known_json["series_id"] == analyze_id
assert known_json["units"] == payload["units"]
assert abs(float(known_json["discretization"]["step_s"]) - dt_known) < 1e-12
assert known_json["discretization"]["parametrization"] == "fixed_samples"
assert len(known_json["runs"]) == len(known_rows) == 1
known_run = known_json["runs"][0]
assert known_run["outcome"] == "SUCCESS"
assert abs(float(known_run["length_rad"]) - expected_length) < 1e-6
assert abs(float(known_run["duration_s"]) - 1.0) < 1e-6
assert abs(float(known_run["peak_velocity_rad_s"]) - 0.7) < 1e-6
assert abs(float(known_run["peak_acceleration_rad_s2"]) - 1.0) < 1e-6
assert abs(float(known_run["peak_jerk_rad_s3"]) - 1.0) < 1e-6
known_row = known_rows[0]
assert known_row["series_id"] == analyze_id
assert abs(float(known_row["length_rad"]) - expected_length) < 1e-6
assert abs(float(known_row["duration_s"]) - 1.0) < 1e-6
assert abs(float(known_row["discretization_step_s"]) - dt_known) < 1e-12
assert json.loads(known_row["units"]) == known_json["units"]
known_export_req = ExportPlannerBenchmark.Request()
known_export_req.series_id = analyze_id
known_export_req.format = "json"
known_export_req.path = ""
known_export_resp = call_service(
    ExportPlannerBenchmark, "/planning/benchmark/export", known_export_req, timeout=20.0
)
assert known_export_resp.success, known_export_resp.message
assert json.loads(known_export_resp.content)["runs"][0]["length_rad"] == known_json["runs"][0]["length_rad"]
delete_scene_box(obstacle_id)
time.sleep(0.5)

time.sleep(0.5)
drive_after = int(motion_status().drive_command_count)
q_after = wait_joints()
summary = {
    "series_id": series_id,
    "recomputed": recomputed,
    "summary": payload["summary"],
    "comparability_rates": {},
    "json_path": json_path,
    "csv_path": csv_path,
    "known": {
        "length_rad": float(known_metrics.length_rad),
        "duration_s": float(known_metrics.duration_s),
        "peak_velocity_rad_s": float(known_metrics.peak_velocity_rad_s),
        "peak_acceleration_rad_s2": float(known_metrics.peak_acceleration_rad_s2),
        "peak_jerk_rad_s3": float(known_metrics.peak_jerk_rad_s3),
        "min_clearance_m": float(known_metrics.min_clearance_m),
        "expected_length": expected_length,
    },
    "drive_before": drive0,
    "drive_after": drive_after,
    "joint_drift": float(joint_drift(q_before, q_after)),
}
assert drive_after == drive0, f"Расчёт метрик отправил команды приводу: {drive0} -> {drive_after}"
assert summary["joint_drift"] < 5e-3, f"Расчёт метрик сдвинул робота: {summary['joint_drift']}"
print(json.dumps(summary, ensure_ascii=False))
""",
        timeout=300,
    )
    assert data["drive_before"] == data["drive_after"]
    assert data["joint_drift"] < 0.005
    assert len(data["recomputed"]) == 2
    for item in data["recomputed"]:
        metrics = item["metrics"]
        computed = item["computed"]
        assert metrics["length_rad"] > 0.0
        assert metrics["duration_s"] > 0.0
        assert metrics["peak_velocity_rad_s"] > 0.0
        assert metrics["peak_acceleration_rad_s2"] > 0.0
        assert metrics["min_clearance_m"] > 0.0
        assert abs(metrics["length_rad"] - computed["length_rad"]) < 1e-5
        assert abs(metrics["duration_s"] - computed["duration_s"]) < 1e-5
        assert abs(metrics["peak_velocity_rad_s"] - computed["peak_velocity_rad_s"]) < 1e-5
        assert abs(metrics["peak_acceleration_rad_s2"] - computed["peak_acceleration_rad_s2"]) < 1e-5
        assert abs(metrics["peak_jerk_rad_s3"] - computed["peak_jerk_rad_s3"]) < 1e-4
    assert abs(data["known"]["length_rad"] - 0.2 - 1.0 / 6.0) < 1e-6
    assert abs(data["known"]["duration_s"] - 1.0) < 1e-6
    assert abs(data["known"]["peak_velocity_rad_s"] - 0.7) < 1e-6
    assert abs(data["known"]["peak_acceleration_rad_s2"] - 1.0) < 1e-6
    assert abs(data["known"]["peak_jerk_rad_s3"] - 1.0) < 1e-6
    assert Path(data["json_path"]).is_file()
    assert Path(data["csv_path"]).is_file()
