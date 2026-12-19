"""Контрактные тесты этапа 10: хранение и проверка траекторий.

Проверяются требования спецификации trajectory-store на реальной изолированной
симуляции Gazebo Harmonic с явным motion_manager:=true и отдельным доменом
привода:
- «Входные данные»: CSV с NaN, дублированием времени, пропуском оси, Inf,
  превышением пределов и коллизией отклоняются с номером строки и русской
  причиной; JSON с несогласованными производными и неверной структурой также
  отклоняется; счётчик команд привода не растёт.
- «Версии»: импорт создаёт неизменяемую версию с метаданными; retime и smooth
  библиотекой Ruckig создают новые ID без наследования разрешения; экспорт
  CSV/JSON и повторный импорт сохраняют времена и положения точно; исполнение
  разрешённой версии идёт только через Motion Manager и реально двигает робота;
  после изменения старта, сцены или инструмента исполнение отклоняется с
  русской причиной без команд приводу, старые разрешения отменяются.
- «Именованные позы»: штатные позиции SRDF защищены от изменения и удаления;
  пользовательские позиции создаются, читаются, перечисляются, изменяются и
  удаляются; capture по свежим данным сохраняет семь измеренных положений;
  capture по устаревшим/отсутствующим данным не создаёт новую позицию и не
  перезаписывает существующую.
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
    root = tmp_path_factory.mktemp("trajectory_store_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install / "iiwa_bringup" / "share" / "iiwa_bringup" / "launch" / "iiwa.launch.py",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_manager",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_safety_supervisor",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_domain_bridge",
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_import_trajectory.py",
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_execute_trajectory.py",
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_manage_named_pose.py",
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_retime_trajectory.py",
    ]
    if all(path.exists() for path in required):
        return InstalledWorkspace(
            root=root,
            install=workspace_install,
            build=root / "build",
            log=root / "log",
            workdir=workdir,
            home=home,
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
    partition = f"iiwa7_stage10_{suffix}"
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


class TrajectorySession:
    """Изолированная симуляция с Motion Manager и хранилищем траекторий."""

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


@pytest.fixture(scope="module")
def trajectory_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна изолированная симуляция этапа 10 на модуль тестов."""
    tmp = tmp_path_factory.mktemp("trajectory_store_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    _env, _public_domain, drive_domain, _partition = _session_env(installed_workspace)
    session = TrajectorySession.__new__(TrajectorySession)
    session.ws = installed_workspace
    session.setting = setting
    session.timeout = 25.0
    session.log_path = tmp / "launch.log"
    session.env = _env
    session.env["IIWA_TEST_DRIVE_DOMAIN"] = str(drive_domain)
    session.domain = _env["ROS_DOMAIN_ID"]
    session.drive_domain = drive_domain
    session.partition = _env["GZ_PARTITION"]
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{installed_workspace.install}/setup.bash'\n"
        "exec ros2 launch iiwa_bringup iiwa.launch.py "
        f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
        f"runtime_viewer:=headless rviz:=false simulation_timeout:=25 "
        f"motion_manager:=true motion_drive_domain:={drive_domain}"
    )
    session._log_handle = open(session.log_path, "w", encoding="utf-8")
    session.proc = subprocess.Popen(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=installed_workspace.workdir,
        env=_env,
        stdout=session._log_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    try:
        session.wait_for_ready(timeout=50.0)
        probe = _run_probe(
            session,
            r"""
wait_until(lambda: motion_status().revision > 0, 30.0, message="ревизия сцены")
st = motion_status()
assert st.tool_fingerprint, f"Не вычислен отпечаток инструмента: {st}"
required = [
    ("/motion/trajectories/import", ImportTrajectory),
    ("/motion/trajectories/get", GetTrajectory),
    ("/motion/trajectories/export", ExportTrajectory),
    ("/motion/trajectories/transform", TransformTrajectory),
    ("/motion/trajectories/authorize", AuthorizeTrajectory),
    ("/motion/trajectories/execute", ExecuteTrajectory),
    ("/motion/named_poses", ManageNamedPose),
    ("/planning/trajectory_validate", ValidateTrajectory),
    ("/planning/retime_ruckig", RetimeTrajectory),
    ("/planning/smooth_ruckig", __import__("iiwa_msgs.srv", fromlist=["SmoothTrajectory"]).SmoothTrajectory),
]
for service_name, service_type in required:
    client = node.create_client(service_type, service_name)
    assert client.wait_for_service(timeout_sec=25.0), f"Нет сервиса {service_name}"
print(json.dumps({"ready": True, "state": st.state}, ensure_ascii=False))
""",
            timeout=110,
        )
        assert probe["ready"]
        yield session
    finally:
        session.stop()


PROBE_PRELUDE = r"""
import json
import math
import os
import re
import threading
import time
import uuid

import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.context import Context
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from controller_manager_msgs.srv import SwitchController

from iiwa_msgs.msg import (
    MotionGoal,
    MotionRequest,
    MotionStatus,
    PlanRecord,
    SceneObject,
)
from iiwa_msgs.srv import (
    AuthorizeTrajectory,
    ComputeFK,
    ControlMotion,
    CreateSceneObject,
    DeleteSceneObject,
    DeleteTrajectory,
    ExecuteTrajectory,
    ExportTrajectory,
    GetMotionStatus,
    GetSceneSnapshot,
    GetSimulationStatus,
    GetTrajectory,
    ImportTrajectory,
    ListTrajectories,
    ManageNamedPose,
    ManagePlan,
    RetimeTrajectory,
    SmoothTrajectory,
    SubmitMotion,
    TransformTrajectory,
    ValidateTrajectory,
)

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
JOINTS = [f"joint{i}" for i in range(1, 8)]


def has_cyrillic(text):
    return bool(CYRILLIC.search(text or ""))


rclpy.init()
node = Node("stage10_trajectory_probe")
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
_joint_wall = 0.0
_joint_seq = 0
_state_lock = threading.Lock()
_status_history = []
_drive_lock = threading.Lock()
_drive_node = None
_drive_executor = None
_drive_thread = None
_drive_ctx = None


def _on_joint_state(msg):
    global _latest_joints, _latest_velocities, _joint_wall, _joint_seq
    positions = [float(v) for v in msg.position]
    velocities = [float(v) for v in msg.velocity]
    if len(positions) >= 7:
        with _joint_lock:
            _latest_joints = positions[:7]
            _latest_velocities = velocities[:7] if len(velocities) >= 7 else []
            _joint_wall = time.monotonic()
            _joint_seq += 1


node.create_subscription(JointState, "/joint_states", _on_joint_state, 20)


def _on_status(msg):
    with _state_lock:
        _status_history.append(msg)
        if len(_status_history) > 500:
            _status_history.pop(0)


node.create_subscription(MotionStatus, "/motion/state", _on_status, 20)


def call_service(service_type, name, request, timeout=45.0):
    client = _services.get(name)
    if client is None:
        client = node.create_client(service_type, name)
        _services[name] = client
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(f"Сервис {name} недоступен")
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not future.done():
        raise TimeoutError(f"Сервис {name} не ответил за {timeout} с")
    return future.result()


def motion_status():
    return call_service(GetMotionStatus, "/motion/status", GetMotionStatus.Request()).status


def joints():
    with _joint_lock:
        return list(_latest_joints) if _latest_joints is not None else None


def joint_velocities():
    with _joint_lock:
        return list(_latest_velocities)


def wait_until(condition, timeout=30.0, step=0.02, message="условие"):
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        try:
            if condition():
                return True
        except Exception as exc:
            last_error = exc
        time.sleep(step)
    if last_error is not None:
        raise AssertionError(f"Не дождались {message}: {last_error}")
    return False


def control(operation, reason="", timeout=30.0):
    request = ControlMotion.Request()
    request.operation = operation
    request.reason = reason
    return call_service(ControlMotion, "/motion/control", request, timeout=timeout)


def _manage_plan_request(operation, plan_id=""):
    req = ManagePlan.Request()
    req.operation = operation
    req.plan_id = plan_id
    return req


def joint_drift(before, after):
    return max(abs(a - b) for a, b in zip(before, after))


def wait_joints(timeout=15.0):
    wait_until(lambda: joints() is not None, timeout, message="сообщения /joint_states")
    return joints()


def wait_joints_stable(timeout=20.0, drift_tol=0.0005, velocity_tol=0.001, window=0.8):
    wait_joints(timeout)
    deadline = time.monotonic() + timeout
    stable_since = None
    prev = None
    while time.monotonic() < deadline:
        time.sleep(0.08)
        now = time.monotonic()
        with _joint_lock:
            cur = list(_latest_joints) if _latest_joints is not None else None
            velocities = list(_latest_velocities)
            last_wall = _joint_wall
        if cur is None or len(cur) < 7:
            stable_since = None
            prev = None
            continue
        fresh = (now - last_wall) <= 1.0
        velocity_ok = (
            len(velocities) >= 7
            and max(abs(float(v)) for v in velocities[:7]) <= velocity_tol
        )
        position_ok = prev is None or joint_drift(prev, cur) <= drift_tol
        if fresh and velocity_ok and position_ok:
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= window:
                return cur
        else:
            stable_since = None
        prev = cur
    return joints()


def reset_idle_unlocked(timeout=25.0):
    wait_until(
        lambda: motion_status().state not in ("PLANNING", "STOPPING"),
        timeout,
        step=0.05,
        message="конец перехода",
    )
    st = motion_status()
    if st.state == "FAULT":
        res = control("reset_fault", "подготовка теста", timeout=20.0)
        assert res.success, f"reset_fault не выполнен: {res.code} {res.message}"
    st = motion_status()
    if st.locked or st.state == "LOCKED":
        res = control("unlock", "подготовка теста", timeout=20.0)
        assert res.success, f"unlock не выполнен: {res.code} {res.message}"
    st = motion_status()
    if st.state in ("EXECUTING", "SERVO"):
        res = control("stop", "подготовка теста")
        assert res.success, res.message
    if motion_status().state == "READY":
        got = call_service(ManagePlan, "/motion/plans", _manage_plan_request("clear"))
        assert got.success or got.code == "OK", got.message
    assert wait_until(
        lambda: motion_status().state in ("IDLE", "READY"),
        timeout,
        message="состояние IDLE",
    )
    wait_joints_stable()


def wait_scene_consistent(timeout=20.0):
    def check():
        resp = call_service(GetSimulationStatus, "/simulation/status", GetSimulationStatus.Request())
        return resp.success and resp.status.consistent and not resp.status.stale

    return wait_until(check, timeout, step=0.2, message="согласованность сцены")


def set_manager_parameter(name, string_value=None, double_value=None):
    request = SetParameters.Request()
    param = Parameter()
    param.name = name
    if double_value is not None:
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(double_value)
        )
    else:
        param.value = ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=str(string_value)
        )
    request.parameters = [param]
    return call_service(SetParameters, "/motion_manager/set_parameters", request)


def make_request(mode, goal_type="joints", joints_target=None, pipeline="pilz_industrial_motion_planner", planner_id="PTP", speed=0.6, planning_time=3.0, timeout=15.0, plan_id="", source="test"):
    request = MotionRequest()
    request.mode = mode
    request.plan_id = plan_id
    request.pipeline = pipeline
    request.planner_id = planner_id
    request.speed = float(speed)
    request.planning_time = float(planning_time)
    request.timeout = float(timeout)
    request.source = source
    goal = request.goal
    goal.type = goal_type
    if goal_type == "joints" and joints_target is not None:
        goal.joints = [float(v) for v in joints_target]
    return request


def submit_motion(request, timeout=60.0):
    wrapper = SubmitMotion.Request()
    wrapper.request = request
    return call_service(SubmitMotion, "/motion/submit", wrapper, timeout=timeout)


def import_csv(content, source="test:csv"):
    req = ImportTrajectory.Request()
    req.format = "csv"
    req.content = content
    req.source = source
    return call_service(ImportTrajectory, "/motion/trajectories/import", req, timeout=45.0)


def import_json(content, source="test:json"):
    req = ImportTrajectory.Request()
    req.format = "json"
    req.content = content
    req.source = source
    return call_service(ImportTrajectory, "/motion/trajectories/import", req, timeout=45.0)


def get_trajectory(trajectory_id):
    req = GetTrajectory.Request()
    req.trajectory_id = trajectory_id
    return call_service(GetTrajectory, "/motion/trajectories/get", req, timeout=20.0)


def list_trajectories():
    req = ListTrajectories.Request()
    req.limit = 0
    return call_service(ListTrajectories, "/motion/trajectories/list", req, timeout=20.0)


def export_trajectory(trajectory_id, format_name):
    req = ExportTrajectory.Request()
    req.trajectory_id = trajectory_id
    req.format = format_name
    return call_service(ExportTrajectory, "/motion/trajectories/export", req, timeout=20.0)


def delete_trajectory(trajectory_id):
    req = DeleteTrajectory.Request()
    req.trajectory_id = trajectory_id
    return call_service(DeleteTrajectory, "/motion/trajectories/delete", req, timeout=20.0)


def transform_trajectory(operation, trajectory_id, vel=0.5, acc=0.5):
    req = TransformTrajectory.Request()
    req.operation = operation
    req.trajectory_id = trajectory_id
    req.velocity_scaling_factor = float(vel)
    req.acceleration_scaling_factor = float(acc)
    req.source = f"test:{operation}"
    return call_service(TransformTrajectory, "/motion/trajectories/transform", req, timeout=60.0)


def authorize_trajectory(trajectory_id):
    req = AuthorizeTrajectory.Request()
    req.trajectory_id = trajectory_id
    req.source = "test:authorize"
    return call_service(AuthorizeTrajectory, "/motion/trajectories/authorize", req, timeout=45.0)


def execute_trajectory(trajectory_id, mode="plan_and_execute", timeout=90.0):
    req = ExecuteTrajectory.Request()
    req.trajectory_id = trajectory_id
    req.mode = mode
    req.source = "test:execute"
    return call_service(ExecuteTrajectory, "/motion/trajectories/execute", req, timeout=timeout)


def manage_pose(operation, name="", positions=None, group="iiwa_arm", description=""):
    req = ManageNamedPose.Request()
    req.operation = operation
    req.name = name
    if positions is not None:
        req.positions = [float(v) for v in positions]
    req.group = group
    req.description = description
    return call_service(ManageNamedPose, "/motion/named_poses", req, timeout=20.0)


def make_csv(rows, header=None):
    if header is None:
        header = ["time_from_start"] + JOINTS
    lines = [",".join(header)]
    for row in rows:
        lines.append(",".join(row if isinstance(row, list) else [repr(v) for v in row]))
    return "\n".join(lines) + "\n"


def csv_rows_from_points(points):
    rows = []
    for time_value, positions in points:
        rows.append([repr(float(time_value))] + [repr(float(v)) for v in positions])
    return make_csv(rows)


def make_csv_for_positions(times, positions_list):
    return csv_rows_from_points(list(zip(times, positions_list)))


def positions_from_record(record):
    return [
        [float(value) for value in waypoint.positions]
        for waypoint in record.waypoints
    ]


def times_from_record(record):
    return [float(waypoint.time_from_start) for waypoint in record.waypoints]


def velocities_from_record(record):
    return [
        [float(value) for value in waypoint.velocities]
        for waypoint in record.waypoints
    ]


def accelerations_from_record(record):
    return [
        [float(value) for value in waypoint.accelerations]
        for waypoint in record.waypoints
    ]


def fk_pose(q):
    req = ComputeFK.Request()
    req.joint_positions = [float(v) for v in q]
    req.link_name = "tcp"
    req.frame_id = "world"
    req.check_collisions = False
    resp = call_service(ComputeFK, "/planning/forward_kinematics", req, timeout=20.0)
    assert resp.success, f"FK недоступна: {resp.code} {resp.message}"
    return resp.pose.pose


def create_scene_box(object_id, pose, dimensions=0.05):
    req = CreateSceneObject.Request()
    req.object.id = object_id
    req.object.shape = "box"
    req.object.pose = pose
    req.object.dimensions.x = dimensions
    req.object.dimensions.y = dimensions
    req.object.dimensions.z = dimensions
    req.object.is_static = False
    resp = call_service(CreateSceneObject, "/scene/create_object", req, timeout=45.0)
    assert resp.success, f"Не удалось создать объект сцены {object_id}: {resp.code} {resp.message}"
    return resp


def delete_scene_box(object_id):
    req = DeleteSceneObject.Request()
    req.id = object_id
    return call_service(DeleteSceneObject, "/scene/delete_object", req, timeout=45.0)


def get_drive_node():
    global _drive_node, _drive_executor, _drive_thread, _drive_ctx
    with _drive_lock:
        if _drive_node is not None:
            return _drive_node
        domain = int(os.environ["IIWA_TEST_DRIVE_DOMAIN"])
        ctx = Context()
        rclpy.init(context=ctx, domain_id=domain)
        dn = Node("stage10_drive_helper", context=ctx)
        ex = MultiThreadedExecutor(num_threads=4, context=ctx)
        ex.add_node(dn)
        thread = threading.Thread(target=ex.spin, daemon=True)
        thread.start()
        _drive_node = dn
        _drive_executor = ex
        _drive_thread = thread
        _drive_ctx = ctx
        return dn


def drive_switch(activate=None, deactivate=None):
    dn = get_drive_node()
    client = dn.create_client(SwitchController, "/controller_manager/switch_controller")
    assert client.wait_for_service(timeout_sec=10.0), "controller_manager недоступен"
    request = SwitchController.Request()
    request.activate_controllers = list(activate or [])
    request.deactivate_controllers = list(deactivate or [])
    request.strictness = SwitchController.Request.BEST_EFFORT
    future = client.call_async(request)
    deadline = time.monotonic() + 10.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert future.done(), "switch_controller не ответил"
    return bool(future.result().ok)
"""


def _run_probe(session: TrajectorySession, code: str, timeout: int = 180) -> dict:
    """Выполняет Python-пробу в изолированном окружении сессии."""
    import textwrap

    probe_path = session.ws.workdir / f"probe_{uuid.uuid4().hex[:10]}.py"
    indented = textwrap.indent(code, "    ")
    probe_source = (
        PROBE_PRELUDE
        + "\n\ntry:\n"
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
            "Проба хранилища траекторий завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}\n"
            f"Журнал запуска (хвост):\n{session.log_text()[-6000:]}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    assert lines, f"Проба не напечатала JSON.\nstderr:\n{result.stderr}"
    return json.loads(lines[-1])


def test_input_validation_csv_and_json_no_drive_commands(
    trajectory_session: TrajectorySession,
) -> None:
    """«Входные данные»: ошибки CSV/JSON дают строку и русскую причину без команд."""
    data = _run_probe(
        trajectory_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
q0 = wait_joints()
assert q0 is not None and len(q0) == 7
st0 = motion_status()
drive0 = int(st0.drive_command_count)
q_rest = list(q0)
results = {}

# 1. CSV с NaN в строке 3 (вторая точка после заголовка).
nan_rows = [
    [repr(0.0)] + [repr(float(v)) for v in q_rest],
    [repr(0.8)] + [repr(float(v)) for v in q_rest],
]
nan_rows[1][2] = "nan"
resp_nan = import_csv(make_csv(nan_rows))
results["nan"] = {
    "success": bool(resp_nan.success),
    "code": str(resp_nan.code),
    "line": int(resp_nan.line),
    "message": str(resp_nan.message),
    "cyrillic": has_cyrillic(resp_nan.message),
    "drive": int(motion_status().drive_command_count),
}
assert not resp_nan.success, "CSV с NaN не отклонён"
assert resp_nan.line == 3, f"Ожидалась строка 3, получено {resp_nan.line}: {resp_nan.message}"
assert has_cyrillic(resp_nan.message), resp_nan.message
assert "nan" in resp_nan.message.lower() or "нечисл" in resp_nan.message.lower(), resp_nan.message

# 2. CSV с двумя точками с равным временем (строки 2 и 3).
dup_rows = [
    [repr(0.0)] + [repr(float(v)) for v in q_rest],
    [repr(0.0)] + [repr(float(v)) for v in q_rest],
]
resp_dup = import_csv(make_csv(dup_rows))
results["duplicate_time"] = {
    "success": bool(resp_dup.success),
    "line": int(resp_dup.line),
    "message": str(resp_dup.message),
    "cyrillic": has_cyrillic(resp_dup.message),
}
assert not resp_dup.success, "CSV с дублированием времени не отклонён"
assert resp_dup.line == 3, f"Ожидалась строка 3, получено {resp_dup.line}: {resp_dup.message}"
assert has_cyrillic(resp_dup.message), resp_dup.message
assert "врем" in resp_dup.message.lower(), resp_dup.message

# 3. CSV с Inf в строке 2.
inf_rows = [
    [repr(0.0)] + [repr(float(v)) for v in q_rest],
    [repr(0.8)] + [repr(float(v)) for v in q_rest],
    [repr(1.6)] + [repr(float(v)) for v in q_rest],
]
inf_rows[0][3] = "inf"
resp_inf = import_csv(make_csv(inf_rows))
results["inf"] = {
    "success": bool(resp_inf.success),
    "line": int(resp_inf.line),
    "message": str(resp_inf.message),
    "cyrillic": has_cyrillic(resp_inf.message),
}
assert not resp_inf.success and resp_inf.line == 2, (resp_inf.success, resp_inf.line, resp_inf.message)
assert has_cyrillic(resp_inf.message), resp_inf.message

# 4. CSV с пропуском оси joint7 в заголовке.
missing_header = ["time_from_start", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
missing_rows = [
    [repr(0.0)] + [repr(float(v)) for v in q_rest[:6]],
    [repr(0.8)] + [repr(float(v)) for v in q_rest[:6]],
]
resp_missing = import_csv(make_csv(missing_rows, header=missing_header))
results["missing_axis"] = {
    "success": bool(resp_missing.success),
    "line": int(resp_missing.line),
    "message": str(resp_missing.message),
    "cyrillic": has_cyrillic(resp_missing.message),
}
assert not resp_missing.success, "CSV без оси не отклонён"
assert resp_missing.line == 1, (resp_missing.line, resp_missing.message)
assert has_cyrillic(resp_missing.message) and "joint7" in resp_missing.message, resp_missing.message

# 5. Проверка пределов: положение вне допустимого диапазона в строке 2.
limit_rows = [
    [repr(0.0)] + [repr(float(v)) for v in q_rest],
    [repr(0.8)] + [repr(float(v)) for v in q_rest],
]
limit_positions = list(q_rest)
limit_positions[0] = 9.0
limit_rows[0] = [repr(0.0)] + [repr(float(v)) for v in limit_positions]
resp_limit = import_csv(make_csv(limit_rows))
results["limit"] = {
    "success": bool(resp_limit.success),
    "code": str(resp_limit.code),
    "line": int(resp_limit.line),
    "message": str(resp_limit.message),
    "cyrillic": has_cyrillic(resp_limit.message),
}
assert not resp_limit.success, "Превышение предела не отклонено"
assert resp_limit.line == 2, (resp_limit.line, resp_limit.message)
assert has_cyrillic(resp_limit.message), resp_limit.message

# 6. Структура JSON: недостаточно точек и несогласованные скорости.
json_bad_structure = json.dumps({
    "joint_order": JOINTS,
    "units": {"position": "рад", "velocity": "рад/с", "acceleration": "рад/с^2", "time": "с"},
    "points": [{"time_from_start": 0.0, "positions": [float(v) for v in q_rest]}],
}, ensure_ascii=False)
resp_json_structure = import_json(json_bad_structure)
results["json_structure"] = {
    "success": bool(resp_json_structure.success),
    "code": str(resp_json_structure.code),
    "line": int(resp_json_structure.line),
    "message": str(resp_json_structure.message),
    "cyrillic": has_cyrillic(resp_json_structure.message),
}
assert not resp_json_structure.success and has_cyrillic(resp_json_structure.message)

q_next = list(q_rest)
q_next[0] = min(2.5, q_next[0] + 0.08)
json_inconsistent = json.dumps({
    "joint_order": JOINTS,
    "units": {"position": "рад", "velocity": "рад/с", "acceleration": "рад/с^2", "time": "с"},
    "points": [
        {"time_from_start": 0.0, "positions": [float(v) for v in q_rest], "velocities": [0.0] * 7},
        {"time_from_start": 0.8, "positions": [float(v) for v in q_next], "velocities": [0.0] * 7},
    ],
}, ensure_ascii=False)
resp_json_inconsistent = import_json(json_inconsistent)
results["json_inconsistent"] = {
    "success": bool(resp_json_inconsistent.success),
    "code": str(resp_json_inconsistent.code),
    "line": int(resp_json_inconsistent.line),
    "message": str(resp_json_inconsistent.message),
    "cyrillic": has_cyrillic(resp_json_inconsistent.message),
}
assert not resp_json_inconsistent.success, "Несогласованные скорости JSON не отклонены"
assert has_cyrillic(resp_json_inconsistent.message), resp_json_inconsistent.message

# 7. Коллизия: препятствие в точке траектории.
q_target = list(q_rest)
q_target[0] = min(2.5, q_target[0] + 0.08)
q_target[2] = max(-2.5, q_target[2] - 0.05)
target_pose = fk_pose(q_target)
create_scene_box("stage10_collision_box", target_pose, dimensions=0.18)
try:
    def scene_revision_greater():
        snap = call_service(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request())
        return bool(snap.success) and int(snap.revision) > int(st0.revision)

    assert wait_until(scene_revision_greater, 15.0, message="новая ревизия сцены после препятствия")
    colliding_csv = make_csv_for_positions([0.0, 0.9], [q_rest, q_target])
    resp_collision = import_csv(colliding_csv)
    results["collision"] = {
        "success": bool(resp_collision.success),
        "code": str(resp_collision.code),
        "line": int(resp_collision.line),
        "message": str(resp_collision.message),
        "cyrillic": has_cyrillic(resp_collision.message),
    }
    assert not resp_collision.success, "Коллизия на пути не отклонена"
    assert has_cyrillic(resp_collision.message), resp_collision.message
    assert resp_collision.line >= 2, (resp_collision.line, resp_collision.message)
finally:
    deleted = delete_scene_box("stage10_collision_box")
    assert deleted.success, f"Не удалось удалить препятствие: {deleted.code} {deleted.message}"
    wait_scene_consistent(20.0)

# Ни один отказ не отправил команд приводу и не сдвинул робота.
st_after = motion_status()
drift = joint_drift(q0, wait_joints())
results["drive_before"] = drive0
results["drive_after"] = int(st_after.drive_command_count)
results["joint_drift"] = float(drift)
results["all_errors_cyrillic"] = all(
    item.get("cyrillic", True) for item in results.values() if isinstance(item, dict)
)
assert int(st_after.drive_command_count) == drive0, (
    f"Отклонённый импорт отправил команды приводу: {drive0} -> {st_after.drive_command_count}"
)
assert drift < 0.01, f"Отклонённый импорт сдвинул робота на {drift} рад"
print(json.dumps(results, ensure_ascii=False))
""",
        timeout=200,
    )
    assert data["drive_after"] == data["drive_before"]
    assert data["joint_drift"] < 0.01
    assert data["all_errors_cyrillic"]
    assert data["nan"]["line"] == 3
    assert data["duplicate_time"]["line"] == 3
    assert data["inf"]["line"] == 2
    assert data["missing_axis"]["line"] == 1
    assert data["limit"]["line"] == 2
    assert data["collision"]["line"] >= 2


def test_versions_export_reload_and_execution_through_motion_manager(
    trajectory_session: TrajectorySession,
) -> None:
    """«Версии»: новые ID, точный экспорт/импорт, исполнение и запрет устаревания."""
    data = _run_probe(
        trajectory_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
q0 = wait_joints()
st0 = motion_status()
drive0 = int(st0.drive_command_count)
q_b = list(q0)
q_b[0] = min(2.5, q_b[0] + 0.08)
q_b[1] = max(-1.8, q_b[1] - 0.04)
q_b[2] = min(2.5, q_b[2] + 0.05)
q_c = list(q_b)
q_c[0] = min(2.5, q_c[0] + 0.04)
q_c[3] = max(-1.8, q_c[3] - 0.06)
original_csv = make_csv_for_positions([0.0, 0.8, 1.6], [q0, q_b, q_c])
summary = {}

# 1. Импорт версии: метаданные, единицы, отпечаток, старт, сцена, без команд приводу.
resp0 = import_csv(original_csv, source="test:versions")
assert resp0.success, f"Импорт не выполнен: {resp0.code} {resp0.message}"
rec0 = resp0.trajectory
assert rec0.id, "Не выдан идентификатор версии"
assert rec0.joint_order == JOINTS, list(rec0.joint_order)
assert rec0.position_unit == "рад"
assert rec0.velocity_unit == "рад/с"
assert rec0.acceleration_unit in ("рад/с^2", "рад/с²")
assert rec0.time_unit == "с"
assert rec0.robot_fingerprint, "Не сохранён отпечаток робота"
assert rec0.tool_name, "Не сохранено имя инструмента"
assert len(rec0.start_joints) == 7
assert joint_drift(list(rec0.start_joints), q0) < 0.02
assert int(rec0.revision) == int(st0.revision)
assert int(rec0.epoch) == int(st0.epoch)
assert bool(rec0.valid) and not bool(rec0.execution_authorized)
assert rec0.source_format == "csv"
assert len(rec0.waypoints) == 3
assert rec0.created_at.sec > 0 or rec0.created_at.nanosec > 0
assert has_cyrillic(rec0.message), rec0.message
initial_drive = int(motion_status().drive_command_count)
initial_drift = joint_drift(q0, joints())
assert initial_drive == drive0, "Импорт изменил счётчик команд привода"
assert initial_drift < 0.01, "Импорт сдвинул робота"
summary["initial"] = {
    "id": rec0.id,
    "drive_before": drive0,
    "drive_after": initial_drive,
    "initial_drift": float(initial_drift),
    "revision": int(rec0.revision),
    "epoch": int(rec0.epoch),
    "robot_fingerprint": rec0.robot_fingerprint[:12],
}

listed = list_trajectories()
assert listed.success and any(item.id == rec0.id for item in listed.trajectories)
got0 = get_trajectory(rec0.id)
assert got0.success and got0.trajectory.id == rec0.id

# 2. Экспорт исходной версии CSV/JSON и повторный импорт: точные времена и положения.
export_csv0 = export_trajectory(rec0.id, "csv")
assert export_csv0.success, export_csv0.message
assert export_csv0.content.splitlines()[0] == "time_from_start," + ",".join(JOINTS)
reload_csv0 = import_csv(export_csv0.content, source="test:reload_csv")
assert reload_csv0.success, f"Повторный импорт CSV не выполнен: {reload_csv0.code} {reload_csv0.message}"
reloaded_csv0 = reload_csv0.trajectory
assert reloaded_csv0.id != rec0.id, "Повторный импорт CSV не создал новый ID"
assert not bool(reloaded_csv0.execution_authorized), "Новый ID унаследовал разрешение"
assert times_from_record(reloaded_csv0) == times_from_record(rec0), (
    times_from_record(reloaded_csv0), times_from_record(rec0)
)
assert positions_from_record(reloaded_csv0) == positions_from_record(rec0)
export_json0 = export_trajectory(rec0.id, "json")
assert export_json0.success, export_json0.message
reload_json0 = import_json(export_json0.content, source="test:reload_json")
assert reload_json0.success, f"Повторный импорт JSON не выполнен: {reload_json0.code} {reload_json0.message}"
reloaded_json0 = reload_json0.trajectory
assert reloaded_json0.id not in (rec0.id, reloaded_csv0.id)
assert not bool(reloaded_json0.execution_authorized)
assert times_from_record(reloaded_json0) == times_from_record(rec0)
assert positions_from_record(reloaded_json0) == positions_from_record(rec0)

# 3. Разрешение старой версии и преобразования retime/smooth -> новые ID без наследования.
auth0 = authorize_trajectory(rec0.id)
assert auth0.success, f"Разрешение не выдано: {auth0.code} {auth0.message}"
assert has_cyrillic(auth0.message)
assert get_trajectory(rec0.id).trajectory.execution_authorized
assert int(motion_status().drive_command_count) == drive0, "Разрешение отправило команды приводу"

retime = transform_trajectory("retime", rec0.id, 0.5, 0.5)
assert retime.success, f"Retime не выполнен: {retime.code} {retime.message}"
rec_retime = retime.trajectory
assert rec_retime.id not in (rec0.id, reloaded_csv0.id, reloaded_json0.id), "Retime не создал новый ID"
assert bool(rec_retime.valid) and not bool(rec_retime.execution_authorized), (
    "Новый ID после retime унаследовал разрешение"
)
assert rec_retime.source_format == "retime"
assert len(rec_retime.waypoints) >= 2
retime_times = times_from_record(rec_retime)
assert all(retime_times[i] < retime_times[i + 1] for i in range(len(retime_times) - 1))
assert has_cyrillic(retime.message)

auth_retime = authorize_trajectory(rec_retime.id)
assert auth_retime.success, f"Разрешение retime не выдано: {auth_retime.code} {auth_retime.message}"
smooth = transform_trajectory("smooth", rec0.id, 0.5, 0.5)
assert smooth.success, f"Smooth не выполнен: {smooth.code} {smooth.message}"
rec_smooth = smooth.trajectory
assert rec_smooth.id not in (rec0.id, rec_retime.id), "Smooth не создал новый ID"
assert bool(rec_smooth.valid) and not bool(rec_smooth.execution_authorized), (
    "Новый ID после smooth унаследовал разрешение"
)
assert rec_smooth.source_format == "smooth"
assert has_cyrillic(smooth.message)
summary["ids"] = {
    "original": rec0.id,
    "retime": rec_retime.id,
    "smooth": rec_smooth.id,
    "retime_authorized_new": bool(rec_retime.execution_authorized),
    "smooth_authorized_new": bool(rec_smooth.execution_authorized),
}

# 4. Экспорт преобразованного плана и повторный импорт: точное сохранение формата.
auth_smooth = authorize_trajectory(rec_smooth.id)
assert auth_smooth.success, auth_smooth.message
smooth_times = times_from_record(rec_smooth)
smooth_positions = positions_from_record(rec_smooth)
smooth_velocities = velocities_from_record(rec_smooth)
smooth_accelerations = accelerations_from_record(rec_smooth)
export_smooth_csv = export_trajectory(rec_smooth.id, "csv")
assert export_smooth_csv.success, export_smooth_csv.message
reload_smooth_csv = import_csv(export_smooth_csv.content, source="test:smooth_csv")
assert reload_smooth_csv.success, (
    f"Повторный импорт CSV сглаженной траектории не выполнен: "
    f"{reload_smooth_csv.code} {reload_smooth_csv.message}"
)
rec_smooth_csv = reload_smooth_csv.trajectory
assert rec_smooth_csv.id != rec_smooth.id
assert not bool(rec_smooth_csv.execution_authorized), "Повторный импорт CSV унаследовал разрешение"
assert times_from_record(rec_smooth_csv) == smooth_times, "Времена CSV искажены при экспорте/импорте"
assert positions_from_record(rec_smooth_csv) == smooth_positions, "Положения CSV искажены"
export_smooth_json = export_trajectory(rec_smooth.id, "json")
assert export_smooth_json.success, export_smooth_json.message
reload_smooth_json = import_json(export_smooth_json.content, source="test:smooth_json")
assert reload_smooth_json.success, (
    f"Повторный импорт JSON сглаженной траектории не выполнен: "
    f"{reload_smooth_json.code} {reload_smooth_json.message}"
)
rec_smooth_json = reload_smooth_json.trajectory
assert rec_smooth_json.id not in (rec_smooth.id, rec_smooth_csv.id)
assert not bool(rec_smooth_json.execution_authorized)
assert times_from_record(rec_smooth_json) == smooth_times, "Времена JSON искажены"
assert positions_from_record(rec_smooth_json) == smooth_positions, "Положения JSON искажены"
assert velocities_from_record(rec_smooth_json) == smooth_velocities, "Скорости JSON искажены"
assert accelerations_from_record(rec_smooth_json) == smooth_accelerations, "Ускорения JSON искажены"
summary["format"] = {
    "smooth_points": len(rec_smooth.waypoints),
    "csv_reloaded_id": rec_smooth_csv.id,
    "json_reloaded_id": rec_smooth_json.id,
    "times_exact": times_from_record(rec_smooth_json) == smooth_times,
    "positions_exact": positions_from_record(rec_smooth_json) == smooth_positions,
    "velocities_exact": velocities_from_record(rec_smooth_json) == smooth_velocities,
    "accelerations_exact": accelerations_from_record(rec_smooth_json) == smooth_accelerations,
}

# Новый ID без разрешения отклоняется без команд приводу.
drive_before_unauth = int(motion_status().drive_command_count)
q_before_unauth = joints()
unauthorized = execute_trajectory(rec_smooth_csv.id, "plan_and_execute", timeout=30.0)
assert not unauthorized.success, "Неразрешённая версия траектории исполнена"
assert unauthorized.code == "EXECUTION_NOT_AUTHORIZED", (unauthorized.code, unauthorized.message)
assert has_cyrillic(unauthorized.message), unauthorized.message
assert int(motion_status().drive_command_count) == drive_before_unauth
assert joint_drift(q_before_unauth, joints()) < 0.01
deleted = delete_trajectory(rec_smooth_csv.id)
assert deleted.success, deleted.message
assert not get_trajectory(rec_smooth_csv.id).success

# 5. plan_only не двигает робота, затем plan_and_execute реально исполняет через Motion Manager.
drive_before_plan = int(motion_status().drive_command_count)
plan_only_resp = execute_trajectory(rec_smooth.id, "plan_only", timeout=45.0)
assert plan_only_resp.success, f"plan_only не выполнен: {plan_only_resp.code} {plan_only_resp.message}"
assert plan_only_resp.plan_id, "Не выдан plan_id Motion Manager"
assert int(motion_status().drive_command_count) == drive_before_plan, (
    "plan_only отправил команды приводу"
)
assert joint_drift(q0, joints()) < 0.01, "plan_only сдвинул робота"
exec_resp = execute_trajectory(rec_smooth.id, "plan_and_execute", timeout=90.0)
assert exec_resp.success, f"Исполнение траектории отклонено: {exec_resp.code} {exec_resp.message}"
assert has_cyrillic(exec_resp.message), exec_resp.message
wait_joints_stable()
q_after = joints()
target_last = positions_from_record(rec_smooth)[-1]
final_error = joint_drift(q_after, target_last)
st_exec = motion_status()
drive_after = int(st_exec.drive_command_count)
assert final_error < 0.08, f"Исполнение не достигло конца траектории: {final_error} рад"
assert drive_after > drive0, f"Счётчик привода не вырос: {drive0} -> {drive_after}"
summary["execution"] = {
    "mode": "plan_and_execute",
    "plan_id": exec_resp.plan_id,
    "task_id": exec_resp.task_id,
    "state": exec_resp.state,
    "final_error": float(final_error),
    "drive_before": drive0,
    "drive_after": drive_after,
}

# 6. Изменение старта: старый план был разрешён, но старт уже изменился.
q_now = joints()
drive_before_start = int(motion_status().drive_command_count)
stale_start = execute_trajectory(rec0.id, "plan_and_execute", timeout=30.0)
assert not stale_start.success, "Устаревшая по старту траектория исполнена"
assert stale_start.code == "STALE_TRAJECTORY_START_STATE", (stale_start.code, stale_start.message)
assert has_cyrillic(stale_start.message), stale_start.message
assert int(motion_status().drive_command_count) == drive_before_start
assert joint_drift(q_now, joints()) < 0.01
summary["stale_start"] = {
    "code": stale_start.code,
    "message": stale_start.message,
    "drive_unchanged": int(motion_status().drive_command_count) == drive_before_start,
}

# 7. Изменение сцены после разрешения: исполнение отклоняется, старое разрешение отменено.
q_scene = wait_joints()
q_scene_target = list(q_scene)
q_scene_target[0] = min(2.5, q_scene_target[0] + 0.07)
resp_scene = import_csv(make_csv_for_positions([0.0, 0.7], [q_scene, q_scene_target]))
assert resp_scene.success, resp_scene.message
rec_scene = resp_scene.trajectory
assert authorize_trajectory(rec_scene.id).success
scene_box_pose = Pose()
scene_box_pose.position.x = 1.3
scene_box_pose.position.y = 1.3
scene_box_pose.position.z = 1.0
scene_box_pose.orientation.w = 1.0
create_scene_box("stage10_scene_box", scene_box_pose, dimensions=0.05)
try:
    assert wait_until(
        lambda: (
            call_service(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request()).revision
            != rec_scene.revision
        ),
        15.0,
        message="изменение ревизии сцены",
    )
    assert wait_until(
        lambda: not get_trajectory(rec_scene.id).trajectory.execution_authorized,
        5.0,
        message="отмена старого разрешения при смене сцены",
    ), "Разрешение не отменено после изменения сцены"
    drive_before_scene = int(motion_status().drive_command_count)
    q_before_scene = joints()
    stale_scene = execute_trajectory(rec_scene.id, "plan_and_execute", timeout=30.0)
    assert not stale_scene.success, "Траектория с изменённой сценой исполнена"
    assert stale_scene.code == "STALE_TRAJECTORY_SCENE", (stale_scene.code, stale_scene.message)
    assert has_cyrillic(stale_scene.message), stale_scene.message
    assert int(motion_status().drive_command_count) == drive_before_scene
    assert joint_drift(q_before_scene, joints()) < 0.01
    summary["stale_scene"] = {
        "code": stale_scene.code,
        "message": stale_scene.message,
        "authorization_revoked": True,
    }
finally:
    delete_resp = delete_scene_box("stage10_scene_box")
    assert delete_resp.success, delete_resp.message
    wait_scene_consistent(20.0)

# 8. Изменение инструмента после разрешения: отказ без команд приводу и отмена разрешения.
q_tool = wait_joints()
q_tool_target = list(q_tool)
q_tool_target[0] = min(2.5, q_tool_target[0] + 0.06)
resp_tool = import_csv(make_csv_for_positions([0.0, 0.7], [q_tool, q_tool_target]))
assert resp_tool.success, resp_tool.message
rec_tool = resp_tool.trajectory
assert authorize_trajectory(rec_tool.id).success
old_fp = motion_status().tool_fingerprint
try:
    set_resp = set_manager_parameter("tool_name", "none")
    assert set_resp.results and set_resp.results[0].successful
    assert wait_until(lambda: motion_status().tool_fingerprint != old_fp, 10.0, message="смена инструмента")
    assert not get_trajectory(rec_tool.id).trajectory.execution_authorized, (
        "Разрешение не отменено при смене инструмента"
    )
    drive_before_tool = int(motion_status().drive_command_count)
    q_before_tool = joints()
    stale_tool = execute_trajectory(rec_tool.id, "plan_and_execute", timeout=30.0)
    assert not stale_tool.success, "Траектория с изменённым инструментом исполнена"
    assert stale_tool.code == "STALE_TRAJECTORY_TOOL", (stale_tool.code, stale_tool.message)
    assert has_cyrillic(stale_tool.message), stale_tool.message
    assert int(motion_status().drive_command_count) == drive_before_tool
    assert joint_drift(q_before_tool, joints()) < 0.01
    summary["stale_tool"] = {
        "code": stale_tool.code,
        "message": stale_tool.message,
        "authorization_revoked": True,
    }
finally:
    restore = set_manager_parameter("tool_name", "patron")
    assert restore.results and restore.results[0].successful
    assert wait_until(lambda: motion_status().tool_fingerprint == old_fp, 10.0, message="возврат инструмента")

summary["drive_final"] = int(motion_status().drive_command_count)
assert summary["drive_final"] >= drive_after
print(json.dumps(summary, ensure_ascii=False))
""",
        timeout=360,
    )
    assert data["initial"]["drive_after"] == data["initial"]["drive_before"]
    assert data["initial"]["initial_drift"] < 0.01
    assert data["ids"]["retime_authorized_new"] is False
    assert data["ids"]["smooth_authorized_new"] is False
    assert data["format"]["times_exact"] is True
    assert data["format"]["positions_exact"] is True
    assert data["format"]["velocities_exact"] is True
    assert data["format"]["accelerations_exact"] is True
    assert data["execution"]["drive_after"] > data["execution"]["drive_before"]
    assert data["execution"]["final_error"] < 0.08
    assert data["stale_start"]["code"] == "STALE_TRAJECTORY_START_STATE"
    assert data["stale_scene"]["code"] == "STALE_TRAJECTORY_SCENE"
    assert data["stale_scene"]["authorization_revoked"] is True
    assert data["stale_tool"]["code"] == "STALE_TRAJECTORY_TOOL"
    assert data["stale_tool"]["authorization_revoked"] is True


def test_named_poses_protection_fresh_and_stale_capture(
    trajectory_session: TrajectorySession,
) -> None:
    """«Именованные позы»: защита SRDF, CRUD и отказ capture по устаревшим данным."""
    data = _run_probe(
        trajectory_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
wait_joints_stable()
q_now = wait_joints()
st0 = motion_status()
drive0 = int(st0.drive_command_count)
summary = {}

# 1. Штатные позиции SRDF видны, но защищены от изменения и удаления.
listed = manage_pose("list")
assert listed.success, listed.message
by_name = {pose.name: pose for pose in listed.poses}
for builtin_name in ("home", "work", "transport"):
    assert builtin_name in by_name, f"Отсутствует штатная позиция {builtin_name}"
    assert bool(by_name[builtin_name].builtin), f"Позиция {builtin_name} не помечена штатной"
home = manage_pose("get", "home")
assert home.success and list(home.pose.positions) == [0.0] * 7
new_home = [0.2, -0.1, 0.3, -0.4, 0.1, 0.2, -0.3]
update_home = manage_pose("update", "home", positions=new_home, description="попытка изменить SRDF")
assert not update_home.success, "Штатная позиция home изменена"
assert update_home.code == "NAMED_POSE_BUILTIN", update_home.code
assert has_cyrillic(update_home.message), update_home.message
assert list(manage_pose("get", "home").pose.positions) == [0.0] * 7
delete_work = manage_pose("delete", "work")
assert not delete_work.success, "Штатная позиция work удалена"
assert delete_work.code == "NAMED_POSE_BUILTIN", delete_work.code
assert has_cyrillic(delete_work.message), delete_work.message
assert manage_pose("get", "work").success
summary["builtin"] = {
    "protected_update": update_home.code,
    "protected_delete": delete_work.code,
    "home_preserved": list(manage_pose("get", "home").pose.positions) == [0.0] * 7,
}

# 2. CRUD пользовательской позиции.
user_positions = [0.1, -0.2, 0.3, -0.4, 0.1, 0.2, -0.1]
created = manage_pose("create", "stage10_user_pose", positions=user_positions, description="тестовая поза")
assert created.success, f"Создание позы не выполнено: {created.code} {created.message}"
assert not bool(created.pose.builtin)
assert [float(v) for v in created.pose.positions] == user_positions
got = manage_pose("get", "stage10_user_pose")
assert got.success and [float(v) for v in got.pose.positions] == user_positions
listed = manage_pose("list")
assert any(pose.name == "stage10_user_pose" and not pose.builtin for pose in listed.poses)
updated_positions = [0.05, -0.15, 0.25, -0.35, 0.15, 0.25, -0.05]
updated = manage_pose("update", "stage10_user_pose", positions=updated_positions, description="обновлена")
assert updated.success, updated.message
assert [float(v) for v in manage_pose("get", "stage10_user_pose").pose.positions] == updated_positions
deleted = manage_pose("delete", "stage10_user_pose")
assert deleted.success, deleted.message
assert not manage_pose("get", "stage10_user_pose").success
summary["crud"] = "ok"

# 3. Capture по свежим данным сохраняет семь измеренных положений.
wait_joints_stable()
q_fresh_before = wait_joints()
captured = manage_pose("capture", "stage10_capture_fresh", description="свежий захват")
assert captured.success, f"Захват по свежим данным отклонён: {captured.code} {captured.message}"
assert not bool(captured.pose.builtin)
captured_positions = [float(v) for v in captured.pose.positions]
assert len(captured_positions) == 7 and all(math.isfinite(v) for v in captured_positions)
q_fresh_after = joints()
assert joint_drift(captured_positions, q_fresh_before) < 0.05, (
    captured_positions, q_fresh_before
)
assert joint_drift(captured_positions, q_fresh_after) < 0.05, (
    captured_positions, q_fresh_after
)
assert manage_pose("get", "stage10_capture_fresh").success
summary["fresh_capture"] = {
    "success": True,
    "positions": [round(v, 6) for v in captured_positions],
    "measured_error": float(joint_drift(captured_positions, q_fresh_before)),
}

# 4. Критический случай: capture по устаревшим данным не создаёт новую позицию
# и не перезаписывает существующую.
keep_positions = [0.2, -0.2, 0.25, -0.3, 0.1, 0.15, -0.1]
keep = manage_pose("create", "stage10_stale_keep", positions=keep_positions, description="существующая")
assert keep.success, keep.message
stale_new = None
stale_existing = None
try:
    # Отключаем реальный поток измерений joint_state_broadcaster в домене привода.
    assert drive_switch(deactivate=["joint_state_broadcaster"]), (
        "Не удалось отключить joint_state_broadcaster"
    )
    time.sleep(5.0)
    stale_new = manage_pose("capture", "stage10_stale_new")
    stale_existing = manage_pose("capture", "stage10_stale_keep")
finally:
    restored = drive_switch(activate=["joint_state_broadcaster"])
    assert restored, "Не удалось вернуть joint_state_broadcaster"
assert not stale_new.success, "Capture по устаревшим данным создал новую позицию"
assert stale_new.code == "FEEDBACK_STALE", (stale_new.code, stale_new.message)
assert has_cyrillic(stale_new.message), stale_new.message
assert not manage_pose("get", "stage10_stale_new").success, (
    "Новая позиция появилась после отказа capture по устаревшим данным"
)
assert not stale_existing.success, "Capture по устаревшим данным перезаписал существующую позицию"
assert stale_existing.code == "FEEDBACK_STALE", (stale_existing.code, stale_existing.message)
assert has_cyrillic(stale_existing.message), stale_existing.message
kept = manage_pose("get", "stage10_stale_keep")
assert kept.success, "Существующая позиция исчезла после отказа capture"
assert [float(v) for v in kept.pose.positions] == keep_positions, (
    f"Существующая позиция перезаписана: {list(kept.pose.positions)}"
)
wait_joints_stable()
summary["stale_capture"] = {
    "new_pose_success": bool(stale_new.success),
    "new_pose_code": str(stale_new.code),
    "new_pose_message": str(stale_new.message),
    "new_pose_absent": not manage_pose("get", "stage10_stale_new").success,
    "existing_pose_success": bool(stale_existing.success),
    "existing_pose_code": str(stale_existing.code),
    "existing_pose_message": str(stale_existing.message),
    "existing_pose_preserved": [float(v) for v in kept.pose.positions] == keep_positions,
}
# После восстановления обратной связи capture снова работает по свежим данным.
wait_until(lambda: joints() is not None, 5.0, message="восстановление /joint_states")
captured_after = manage_pose("capture", "stage10_capture_fresh", description="повторный свежий захват")
assert captured_after.success, (
    f"Capture после восстановления обратной связи отклонён: "
    f"{captured_after.code} {captured_after.message}"
)
summary["drive_before"] = drive0
summary["drive_after"] = int(motion_status().drive_command_count)
assert summary["drive_after"] == drive0, "Операции с позами отправили команды приводу"
print(json.dumps(summary, ensure_ascii=False))
""",
        timeout=240,
    )
    assert data["builtin"]["home_preserved"] is True
    assert data["builtin"]["protected_update"] == "NAMED_POSE_BUILTIN"
    assert data["builtin"]["protected_delete"] == "NAMED_POSE_BUILTIN"
    assert data["crud"] == "ok"
    assert data["fresh_capture"]["success"] is True
    assert data["fresh_capture"]["measured_error"] < 0.05
    assert data["stale_capture"]["new_pose_success"] is False
    assert data["stale_capture"]["new_pose_code"] == "FEEDBACK_STALE"
    assert data["stale_capture"]["new_pose_absent"] is True
    assert data["stale_capture"]["existing_pose_success"] is False
    assert data["stale_capture"]["existing_pose_code"] == "FEEDBACK_STALE"
    assert data["stale_capture"]["existing_pose_preserved"] is True
    assert data["drive_after"] == data["drive_before"]
