"""Контрактные тесты этапа 09: управляемое торможение.

Проверяются требования спецификации controlled-stop на реальной изолированной
симуляции Gazebo Harmonic (motion_manager:=true, отдельный ROS_DOMAIN_ID
привода):
- «Непрерывность»: stop в середине разгона семи осей — переходные отсчёты и
  весь путь удовлетворяют профилю Ruckig, новые команды и остаток не идут;
- «Обычная остановка»: STOPPING -> IDLE только после свежего окна покоя всех
  семи осей, затем новая команда принимается без reset;
- «Защёлка»: stop-and-lock и повторные stop/cancel/перезапуск API в STOPPING
  усиливают ветку до LOCKED; движение отвергается, телеметрия и plan_only
  доступны и блокировку не меняют;
- «Снятие блокировки»: reset в STOPPING отклонён, reset в LOCKED разрешён
  только при исправных контроллерах и свежем подтверждении покоя;
- «Отказ»: устаревший сустав, таймаут и невыполнимый профиль дают FAULT,
  сигнал /motion/fault и реальный независимый защитный останов; success не
  сообщается, reset не маскирует неисправность;
- трассы семи осей читаются из файлов и проверяются по фазам и лимитам.
"""

from __future__ import annotations

import json
import math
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
    root = tmp_path_factory.mktemp("controlled_stop_ws")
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
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_plan_braking.py",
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
            "iiwa_scene",
            "iiwa_bringup",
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
        drive_domain = 41
    partition = f"iiwa7_stage09_{suffix}"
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


class MotionSession:
    """Запущенная изолированная симуляция с Motion Manager и защитным узлом."""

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
        self.env["IIWA_TEST_STOP_PROFILE"] = str(
            ws.install
            / "iiwa_config"
            / "share"
            / "iiwa_config"
            / "config"
            / "moveit"
            / "controlled_stop.yaml"
        )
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
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_for_ready(self, timeout: float = 50.0) -> str:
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
            f"После остановки остались процессы Motion Manager: {remaining}\n"
            f"Журнал:\n{self.log_text()}"
        )


@pytest.fixture(scope="module")
def stop_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна изолированная симуляция этапа 09 на модуль тестов."""
    tmp = tmp_path_factory.mktemp("controlled_stop_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    _env, _public_domain, drive_domain, _partition = _session_env(installed_workspace)
    session = MotionSession.__new__(MotionSession)
    session.ws = installed_workspace
    session.setting = setting
    session.timeout = 25.0
    session.log_path = tmp / "launch.log"
    session.env = _env
    session.env["IIWA_TEST_DRIVE_DOMAIN"] = drive_domain
    session.env["IIWA_TEST_STOP_PROFILE"] = str(
        installed_workspace.install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "moveit"
        / "controlled_stop.yaml"
    )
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
        env=session.env,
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
wait_until(lambda: motion_status().revision > 0, 30.0)
st = motion_status()
assert st.tool_fingerprint, f"Не вычислен отпечаток инструмента: {st}"
for name in (
    "/planning/plan",
    "/planning/scene_snapshot",
    "/planning/plan_braking",
    "/motion/status",
    "/motion/trace",
):
    client = node.create_client(GetMotionStatus if name.startswith("/motion/status") else (PlanBraking if "braking" in name else (GetMotionTrace if "trace" in name else (PlanMotion if name.endswith("plan") else GetSceneSnapshot))), name)
print(json.dumps({"ready": True, "state": st.state}))
""",
            timeout=90,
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
from pathlib import Path

import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from control_msgs.msg import JointJog
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from moveit_msgs.msg import RobotTrajectory
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from controller_manager_msgs.srv import SwitchController

from iiwa_msgs.msg import (
    MotionFault,
    MotionGoal,
    MotionRequest,
    MotionStatus,
    MotionTraceInfo,
    ServoCommand,
    StopFeedback,
)
from iiwa_msgs.srv import (
    ControlMotion,
    GetMotionStatus,
    GetMotionTrace,
    GetSceneSnapshot,
    ListMotionTasks,
    ManagePlan,
    PlanBraking,
    PlanMotion,
    StartServo,
    SubmitMotion,
)
from iiwa_msgs.action import ExecuteMotion, MoveToJoints, MoveToPose

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
JOINTS = [f"joint{i}" for i in range(1, 8)]


def has_cyrillic(text):
    return bool(CYRILLIC.search(text or ""))


rclpy.init()
node = Node("stage09_stop_probe")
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
_actions = {}
_joint_lock = threading.Lock()
_latest_joints = None
_latest_velocities = []
_joint_wall = 0.0
_joint_seq = 0
_joint_history = []
_state_lock = threading.Lock()
_status_history = []
_status_timeline = []
_stop_feedback = []
_faults = []
_drive_lock = threading.Lock()
_drive_node = None
_drive_executor = None
_drive_thread = None
_drive_commands = []
_drive_ctx = None


def _on_joint_state(msg):
    global _latest_joints, _latest_velocities, _joint_wall, _joint_seq
    positions = [float(v) for v in msg.position]
    velocities = [float(v) for v in msg.velocity]
    if len(positions) >= 7:
        now = time.monotonic()
        with _joint_lock:
            _latest_joints = positions[:7]
            _latest_velocities = velocities[:7] if len(velocities) >= 7 else []
            _joint_wall = now
            _joint_seq += 1
            _joint_history.append((now, list(_latest_joints), list(_latest_velocities)))
            if len(_joint_history) > 120:
                _joint_history.pop(0)


node.create_subscription(JointState, "/joint_states", _on_joint_state, 20)
status_pub = node.create_publisher(ServoCommand, "/motion/servo_command", 10)
joint_jog_pub = node.create_publisher(JointJog, "/servo_node/delta_joint_cmds", 10)
twist_pub = node.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
pose_pub = node.create_publisher(PoseStamped, "/servo_node/pose_target_cmds", 10)


def _on_status(msg):
    with _state_lock:
        _status_history.append(msg)
        _status_timeline.append({
            "wall": time.monotonic(),
            "state": str(msg.state),
            "code": str(msg.code),
            "message": str(msg.message),
            "task_id": str(msg.task_id),
            "plan_id": str(msg.plan_id),
            "mode": str(msg.mode),
            "drive": int(msg.drive_command_count),
            "stop_phase": str(msg.stop_phase),
            "stop_confirmed": bool(msg.stop_confirmed),
            "stop_branch": str(msg.stop_branch),
            "stop_request_id": str(msg.stop_request_id),
            "stop_request_accepted": bool(msg.stop_request_accepted),
            "fault_code": str(msg.fault_code),
            "fault_active": bool(msg.fault_active),
            "safety_stop_requested": bool(msg.safety_stop_requested),
            "safety_stop_confirmed": bool(msg.safety_stop_confirmed),
            "locked": bool(msg.locked),
        })


def _on_stop_feedback(msg):
    with _state_lock:
        _stop_feedback.append(msg)


def _on_fault(msg):
    with _state_lock:
        _faults.append(msg)


node.create_subscription(MotionStatus, "/motion/state", _on_status, 20)
node.create_subscription(StopFeedback, "/motion/stop_feedback", _on_stop_feedback, 20)
node.create_subscription(MotionFault, "/motion/fault", _on_fault, 20)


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


def measured_acceleration(window=0.12):
    with _joint_lock:
        history = list(_joint_history)
    if len(history) < 3:
        return [0.0] * 7
    latest = history[-1][0]
    selected = [item for item in history if item[0] >= latest - window]
    if len(selected) < 2:
        return [0.0] * 7
    t_mean = sum(item[0] for item in selected) / len(selected)
    den = sum((item[0] - t_mean) ** 2 for item in selected)
    if den <= 1e-12:
        return [0.0] * 7
    result = []
    for index in range(7):
        y = [item[2][index] if len(item[2]) > index else 0.0 for item in selected]
        y_mean = sum(y) / len(y)
        num = sum((item[0] - t_mean) * (y[i] - y_mean) for i, item in enumerate(selected))
        result.append(num / den)
    return result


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


def reset_idle_unlocked(timeout=25.0):
    wait_until(
        lambda: motion_status().state not in ("PLANNING", "STOPPING"),
        timeout,
        step=0.05,
        message="конец перехода",
    )
    st = motion_status()
    if st.state == "FAULT":
        res = control("reset", "подготовка теста", timeout=20.0)
        assert res.success, f"reset FAULT не выполнен: {res.code} {res.message}"
    st = motion_status()
    if st.locked or st.state == "LOCKED":
        res = control("reset", "подготовка теста", timeout=20.0)
        assert res.success, f"reset LOCKED не выполнен: {res.code} {res.message}"
    st = motion_status()
    if st.state in ("EXECUTING", "SERVO"):
        res = control("stop", "подготовка теста")
        assert res.success, res.message
    if st.state == "READY":
        got = call_service(ManagePlan, "/motion/plans", _manage_plan_request("clear"))
        assert got.success or got.code == "OK", got.message
    assert wait_until(
        lambda: motion_status().state in ("IDLE", "READY"),
        timeout,
        message="состояние IDLE",
    )
    wait_joints_stable()


def _manage_plan_request(operation, plan_id=""):
    req = ManagePlan.Request()
    req.operation = operation
    req.plan_id = plan_id
    return req


def make_request(
    mode,
    goal_type="joints",
    joints_target=None,
    pipeline="pilz_industrial_motion_planner",
    planner_id="PTP",
    speed=0.8,
    planning_time=3.0,
    timeout=15.0,
    plan_id="",
    source="test",
):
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


def submit_motion(request, timeout=45.0):
    wrapper = SubmitMotion.Request()
    wrapper.request = request
    return call_service(SubmitMotion, "/motion/submit", wrapper, timeout=timeout)


def plan_only_joints(target, speed=0.8, source="test"):
    request = make_request("plan_only", "joints", joints_target=target, speed=speed, source=source)
    return submit_motion(request)


def execute_plan(plan_id, source="test"):
    request = make_request("execute", plan_id=plan_id, source=source)
    return submit_motion(request)


def start_servo(stream_id, timeout=1.2, source="test"):
    request = StartServo.Request()
    request.stream_id = stream_id
    request.timeout = float(timeout)
    request.source = source
    return call_service(StartServo, "/motion/servo/start", request)


def send_servo_joint_jog(stream_id, sequence, velocity=0.4, ttl=0.6, pub=None):
    msg = ServoCommand()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.type = "joints"
    msg.stream_id = stream_id
    msg.sequence = int(sequence)
    msg.ttl = float(ttl)
    jog = JointJog()
    jog.joint_names = ["joint1"]
    jog.velocities = [float(velocity)]
    jog.duration = 0.0
    msg.joint_jog = jog
    (pub or status_pub).publish(msg)


def send_standard_joint_jog(velocity=0.5):
    msg = JointJog()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.joint_names = ["joint1"]
    msg.velocities = [float(velocity)]
    msg.duration = 0.0
    joint_jog_pub.publish(msg)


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


def wait_scene_consistent(timeout=20.0):
    def check():
        resp = call_service(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request())
        return resp.success and resp.message != ""

    return wait_until(check, timeout, step=0.2, message="согласованность сцены")


def joint_drift(before, after):
    return max(abs(a - b) for a, b in zip(before, after))


def wait_joints(timeout=15.0):
    wait_until(lambda: joints() is not None, timeout, message="сообщения /joint_states")
    return joints()


def wait_joints_stable(
    timeout=15.0,
    drift_tol=0.0005,
    velocity_tol=0.001,
    window=0.8,
):
    '''Ждёт реального успокоения по свежим измерениям всех семи осей.'''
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


def get_drive_node():
    global _drive_node, _drive_executor, _drive_thread, _drive_ctx
    with _drive_lock:
        if _drive_node is not None:
            return _drive_node
        domain = int(os.environ["IIWA_TEST_DRIVE_DOMAIN"])
        ctx = Context()
        rclpy.init(context=ctx, domain_id=domain)
        dn = Node("stage09_drive_helper", context=ctx)
        ex = MultiThreadedExecutor(num_threads=4, context=ctx)
        ex.add_node(dn)
        thread = threading.Thread(target=ex.spin, daemon=True)
        thread.start()
        _drive_node = dn
        _drive_executor = ex
        _drive_thread = thread
        _drive_ctx = ctx
        return dn


def _drive_switch(activate=None, deactivate=None):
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
    response = future.result()
    return bool(response.ok)


class PartialJointFeed:
    '''Удаляет один сустав из потока /joint_states домена привода.'''

    def __init__(self, drop_joint):
        self.drop_joint = drop_joint
        self._stop = threading.Event()
        self._publish_thread = None
        self._node = get_drive_node()
        self._publisher = self._node.create_publisher(
            JointState, "/joint_states", QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        )
        self._snapshot_q = joints()
        self._snapshot_v = joint_velocities()
        self._commands = []
        self._sub = self._node.create_subscription(
            JointTrajectory,
            "/iiwa_arm_controller/joint_trajectory",
            self._on_command,
            50,
        )
        _drive_commands.clear()

    def _on_command(self, msg):
        names = list(msg.joint_names)
        items = []
        for point in msg.points:
            items.append({
                "names": names,
                "positions": [float(v) for v in point.positions],
                "velocities": [float(v) for v in point.velocities],
                "accelerations": [float(v) for v in point.accelerations],
                "time": float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9,
            })
        with _state_lock:
            _drive_commands.append({"wall": time.monotonic(), "points": items})

    def start(self, activate_commands=False):
        time.sleep(0.3)
        assert _drive_switch(deactivate=["joint_state_broadcaster"]), (
            "Не удалось отключить joint_state_broadcaster"
        )
        self._stop.clear()
        names = [name for name in JOINTS if name != self.drop_joint]
        q = list(self._snapshot_q or [0.0] * 7)
        v = [0.0] * 7

        def loop():
            while not self._stop.is_set():
                msg = JointState()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.name = names
                msg.position = [float(q[int(name[-1]) - 1]) for name in names]
                msg.velocity = [float(v[int(name[-1]) - 1]) for name in names]
                self._publisher.publish(msg)
                time.sleep(0.01)

        self._publish_thread = threading.Thread(target=loop, daemon=True)
        self._publish_thread.start()

    def stop_and_restore(self):
        self._stop.set()
        if self._publish_thread is not None:
            self._publish_thread.join(timeout=2.0)
        assert _drive_switch(activate=["joint_state_broadcaster"]), (
            "Не удалось вернуть joint_state_broadcaster"
        )
        wait_joints(5.0)


def drive_commands_snapshot():
    with _state_lock:
        return list(_drive_commands)


def latest_trace_info():
    request = GetMotionTrace.Request()
    request.operation = "latest"
    response = call_service(GetMotionTrace, "/motion/trace", request, timeout=10.0)
    assert response.success, f"Трасса недоступна: {response.code} {response.message}"
    info = response.trace
    return {
        "trace_id": str(info.trace_id),
        "kind": str(info.kind),
        "file_path": str(info.file_path),
        "format": str(info.format),
        "sample_count": int(info.sample_count),
        "command_count": int(info.command_count),
        "complete": bool(info.complete),
        "state": str(info.state),
        "code": str(info.code),
        "fault_code": str(info.fault_code),
        "task_id": str(info.task_id),
        "plan_id": str(info.plan_id),
        "source": str(info.source),
        "branch": str(info.branch),
    }


def build_profile_trajectory(
    q0,
    velocities,
    *,
    ta=0.7,
    tc=2.3,
    td=0.7,
    dt=0.025,
):
    '''Строит гладкую траекторию: разгон (cos), крейсер, торможение.'''
    total = ta + tc + td
    trajectory = RobotTrajectory()
    joint_trajectory = trajectory.joint_trajectory
    joint_trajectory.joint_names = list(JOINTS)
    count = int(round(total / dt))
    for index in range(count + 1):
        t = min(total, index * dt)
        positions = []
        vels = []
        accs = []
        for joint_index in range(7):
            vmax = float(velocities[joint_index])
            delta = vmax * (tc + 0.5 * (ta + td))
            if t <= ta:
                u = t / ta
                pos = q0[joint_index] + vmax * ta * (
                    u / 2.0 - math.sin(math.pi * u) / (2.0 * math.pi)
                )
                vel = vmax * (1.0 - math.cos(math.pi * u)) / 2.0
                acc = vmax * math.pi / (2.0 * ta) * math.sin(math.pi * u)
            elif t <= ta + tc:
                pos = q0[joint_index] + vmax * ta / 2.0 + vmax * (t - ta)
                vel = vmax
                acc = 0.0
            else:
                u = min(1.0, (t - ta - tc) / td)
                pos = (
                    q0[joint_index]
                    + vmax * ta / 2.0
                    + vmax * tc
                    + vmax * td * (u / 2.0 + math.sin(math.pi * u) / (2.0 * math.pi))
                )
                vel = vmax * (1.0 + math.cos(math.pi * u)) / 2.0
                acc = -vmax * math.pi / (2.0 * td) * math.sin(math.pi * u)
            positions.append(pos)
            vels.append(vel if t < total else 0.0)
            accs.append(acc if t < total else 0.0)
        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = vels
        point.accelerations = accs
        point.time_from_start.sec = int(t)
        point.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        joint_trajectory.points.append(point)
    return trajectory


def make_trajectory_request(q0, velocities, *, source, mode="plan_and_execute"):
    request = MotionRequest()
    request.mode = mode
    request.source = source
    request.timeout = 15.0
    request.goal.type = "trajectory"
    request.goal.trajectory = build_profile_trajectory(q0, velocities)
    return request


def start_trajectory_in_thread(q0, velocities, *, source, results, key="result"):
    request = make_trajectory_request(q0, velocities, source=source)

    def runner():
        try:
            results[key] = submit_motion(request, timeout=60.0)
        except Exception as exc:
            results[key] = exc

    thread = threading.Thread(target=runner)
    thread.start()
    return thread


def wait_executing_moving(min_velocity=0.03, timeout=20.0):
    def check():
        st = motion_status()
        v = joint_velocities()
        return (
            st.state == "EXECUTING"
            and len(v) >= 7
            and max(abs(float(x)) for x in v) >= min_velocity
            and all(abs(float(x)) > 0.005 for x in v[:7])
        )

    assert wait_until(check, timeout, step=0.02, message="движение в EXECUTING"), (
        f"Состояние: {motion_status().state}/{motion_status().code}; v={joint_velocities()}"
    )


def wait_stop_phase(phase, timeout=10.0):
    def check():
        st = motion_status()
        return st.state == "STOPPING" and st.stop_phase == phase

    return wait_until(check, timeout, step=0.01, message=f"фаза STOPPING {phase}")


def action_call_async(action_type, name, goal):
    client = _actions.get(name)
    if client is None:
        client = ActionClient(node, action_type, name)
        _actions[name] = client
    assert client.wait_for_server(timeout_sec=10.0), f"Нет action-сервера {name}"
    future = client.send_goal_async(goal)
    deadline = time.monotonic() + 10.0
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    assert future.done() and future.result() is not None, "Не удалось отправить цель action"
    return future.result()


def call_action(action_type, name, goal, timeout=45.0):
    handle = action_call_async(action_type, name, goal)
    if not handle.accepted:
        return {"accepted": False, "error": "REJECTED"}, None
    result_future = handle.get_result_async()
    deadline = time.monotonic() + timeout
    while not result_future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not result_future.done():
        return {"accepted": True, "error": "RESULT_TIMEOUT"}, None
    wrapped = result_future.result()
    return {"accepted": True, "status": int(wrapped.status)}, wrapped.result


def status_since(wall_time):
    with _state_lock:
        return [item for item in _status_timeline if item["wall"] >= wall_time]


def feedback_since(wall_time):
    with _state_lock:
        result = []
        for item in _stop_feedback:
            result.append({
                "wall": time.monotonic(),
                "state": str(item.state),
                "task_id": str(item.task_id),
                "plan_id": str(item.plan_id),
                "branch": str(item.branch),
                "phase": str(item.phase),
                "confirmed": bool(item.confirmed),
                "elapsed": float(item.elapsed),
                "max_velocity": float(item.max_velocity),
                "code": str(item.code),
                "message": str(item.message),
                "request_id": str(item.request_id),
                "request_accepted": bool(item.request_accepted),
                "latched": bool(item.latched),
                "fault_code": str(item.fault_code),
                "safety_stop_requested": bool(item.safety_stop_requested),
                "safety_stop_confirmed": bool(item.safety_stop_confirmed),
                "trace_id": str(item.trace_id),
            })
        return [item for item in result if item["wall"] >= wall_time]


def fault_messages():
    with _state_lock:
        return [
            {
                "trace_id": str(item.trace_id),
                "task_id": str(item.task_id),
                "plan_id": str(item.plan_id),
                "branch": str(item.branch),
                "code": str(item.code),
                "message": str(item.message),
                "source": str(item.source),
                "joint_name": str(item.joint_name),
                "safety_stop_requested": bool(item.safety_stop_requested),
                "safety_stop_confirmed": bool(item.safety_stop_confirmed),
                "safety_code": str(item.safety_code),
                "safety_message": str(item.safety_message),
                "elapsed": float(item.elapsed),
            }
            for item in _faults
        ]
"""


def _run_probe(session: MotionSession, code: str, timeout: int = 180) -> dict:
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
            "Проба Motion Manager завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}\n"
            f"Журнал запуска (хвост):\n{session.log_text()[-5000:]}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    assert lines, f"Проба не напечатала JSON.\nstderr:\n{result.stderr}"
    return json.loads(lines[-1])


def _profile_path() -> Path:
    path = REPO / "src/iiwa_config/config/moveit/controlled_stop.yaml"
    assert path.is_file(), "Нет фиксированного профиля торможения controlled_stop.yaml"
    return path


def _profile() -> dict:
    return yaml.safe_load(_profile_path().read_text(encoding="utf-8"))


def _effective_profile() -> dict:
    data = _profile()
    limits = data["joint_limits"]
    joints = [f"joint{i}" for i in range(1, 8)]
    brake = data["braking"]
    return {
        "max_velocity": [limits[j]["max_velocity"] * brake["velocity_scale"] for j in joints],
        "max_acceleration": [limits[j]["max_acceleration"] * brake["acceleration_scale"] for j in joints],
        "max_jerk": [limits[j]["max_jerk"] * brake["jerk_scale"] for j in joints],
        "min_position": [limits[j]["min_position"] for j in joints],
        "max_position": [limits[j]["max_position"] for j in joints],
        "path_margin": float(data["limits"]["path_margin"]),
        "position_tolerance": float(data["limits"]["position_tolerance"]),
        "velocity_tolerance": float(data["limits"]["velocity_tolerance"]),
        "acceleration_tolerance": float(data["limits"]["acceleration_tolerance"]),
        "jerk_tolerance": float(data["limits"]["jerk_tolerance"]),
        "rest_velocity_threshold": float(data["rest"]["velocity_threshold"]),
        "rest_position_drift_threshold": float(data["rest"]["position_drift_threshold"]),
        "rest_window": float(data["rest"]["window"]),
    }


def _read_trace(path: str) -> tuple[dict, list[dict], list[dict], list[dict]]:
    """Читает реальный файл трассы JSON Lines на диске."""
    file_path = Path(path)
    assert file_path.is_file(), f"Файл трассы не найден: {path}"
    meta = None
    samples = []
    events = []
    commands = []
    for line in file_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        record = json.loads(line)
        kind = record.get("record")
        if kind == "meta":
            meta = record
        elif kind == "sample":
            samples.append(record)
        elif kind == "event":
            events.append(record)
        elif kind == "command_trajectory":
            commands.append(record)
    assert meta is not None, "В трассе нет строки meta"
    return meta, samples, events, commands


def _validate_trace(
    path: str,
    *,
    require_braking: bool,
    require_cruise: bool = False,
    expect_fault: str = "",
) -> dict:
    """Проверяет реальную трассу: фазы, семь осей, лимиты, путь и покой."""
    profile = _effective_profile()
    meta, samples, events, commands = _read_trace(path)
    assert meta["format"] == "iiwa-motion-trace-v1", meta
    assert meta["joint_names"] == [f"joint{i}" for i in range(1, 8)], meta
    assert "profile" in meta and "joint_limits" in meta["profile"], meta
    assert samples, "В трассе нет измерений"
    for sample in samples:
        for key in ("q_meas", "v_meas", "a_meas", "j_meas", "q_cmd", "v_cmd", "a_cmd"):
            assert len(sample[key]) == 7, (key, sample)
            assert all(math.isfinite(float(v)) for v in sample[key]), (key, sample)
    event_names = [item.get("event") for item in events]
    assert "execution_start" in event_names or "servo_start" in event_names or "stop_accepted" in event_names, event_names
    require_braking = require_braking and not expect_fault
    if require_braking:
        assert "braking_plan" in event_names, event_names
        assert "braking_start" in event_names, event_names
        assert "rest_confirmed" in event_names, event_names
        assert "trace_end" in event_names, event_names
    max_velocity_excess = 0.0
    max_acceleration_excess = 0.0
    max_jerk_excess = 0.0
    max_dq = 0.0
    prev = None
    for sample in samples:
        q = [float(v) for v in sample["q_meas"]]
        v = [float(v) for v in sample["v_meas"]]
        a = [float(v) for v in sample["a_meas"]]
        j = [float(v) for v in sample["j_meas"]]
        for index in range(7):
            max_velocity_excess = max(max_velocity_excess, abs(v[index]) - profile["max_velocity"][index])
            max_acceleration_excess = max(max_acceleration_excess, abs(a[index]) - profile["max_acceleration"][index])
            max_jerk_excess = max(max_jerk_excess, abs(j[index]) - profile["max_jerk"][index])
            assert profile["min_position"][index] - profile["position_tolerance"] <= q[index] <= profile["max_position"][index] + profile["position_tolerance"], (
                "Сустав вне границ в трассе", index, q[index]
            )
        if prev is not None:
            dt = max(1e-3, float(sample["sim_time"]) - float(prev["sim_time"]))
            if dt < 0.5:
                for index in range(7):
                    dq = abs(q[index] - float(prev["q_meas"][index]))
                    max_dq = max(max_dq, dq / dt - profile["max_velocity"][index] * 3.0)
        prev = sample
    assert max_velocity_excess <= profile["velocity_tolerance"], max_velocity_excess
    if not expect_fault:
        assert max_acceleration_excess <= profile["acceleration_tolerance"], max_acceleration_excess
        assert max_jerk_excess <= profile["jerk_tolerance"], max_jerk_excess
    assert max_dq <= 2.0, f"Скачок положения в трассе: {max_dq}"

    command_summary = []
    for record in commands:
        points = record.get("points") or []
        if not points:
            continue
        duration = max(float(point["t"]) for point in points)
        for point in points:
            assert len(point["q"]) == 7 and len(point["v"]) == 7 and len(point["a"]) == 7
            for index in range(7):
                assert profile["min_position"][index] - profile["position_tolerance"] <= point["q"][index] <= profile["max_position"][index] + profile["position_tolerance"]
                assert abs(point["v"][index]) <= profile["max_velocity"][index] + profile["velocity_tolerance"]
                assert abs(point["a"][index]) <= profile["max_acceleration"][index] + profile["acceleration_tolerance"]
        if record.get("source") == "braking_ruckig":
            assert len(points) >= 2, "Тормозная команда содержит менее двух точек"
            final = points[-1]
            assert max(abs(v) for v in final["v"]) <= 1e-4
            assert max(abs(a) for a in final["a"]) <= 1e-3
            for index in range(7):
                assert profile["min_position"][index] + profile["path_margin"] - profile["position_tolerance"] <= final["q"][index] <= profile["max_position"][index] - profile["path_margin"] + profile["position_tolerance"]
        command_summary.append({
            "source": record.get("source"),
            "points": len(points),
            "duration": duration,
        })
    if require_braking:
        braking_event = next(item for item in events if item.get("event") == "braking_plan")
        stop_positions = [float(v) for v in braking_event["stop_positions"]]
        assert len(stop_positions) == 7
        for index in range(7):
            assert profile["min_position"][index] + profile["path_margin"] - profile["position_tolerance"] <= stop_positions[index] <= profile["max_position"][index] - profile["path_margin"] + profile["position_tolerance"]
        assert float(braking_event["duration"]) > 0.0
        braking_start = next(item for item in events if item.get("event") == "braking_start")["sim_time"]
        stop_requested = next(item for item in events if item.get("event") == "stop_requested")
        assert stop_requested.get("request_accepted") is True
        assert braking_start >= float(stop_requested["sim_time"]) - 0.5
        rest_samples = [
            sample for sample in samples
            if sample["stop_phase"] == "settling" or sample["state"] == "STOPPED"
        ]
        assert rest_samples, "Нет отсчётов фазы покоя"
        final_state = next((item for item in reversed(events) if item.get("event") == "trace_end"), {})
        assert final_state.get("state") in ("IDLE", "LOCKED"), final_state
        last_window = float(final_state.get("sim_time", samples[-1]["sim_time"]))
        window_samples = [
            sample for sample in samples
            if float(sample["sim_time"]) >= last_window - profile["rest_window"] - 0.02
        ]
        if window_samples:
            max_rest_velocity = max(
                abs(float(v)) for sample in window_samples for v in sample["v_meas"]
            )
            assert max_rest_velocity <= profile["rest_velocity_threshold"] + 1e-4, max_rest_velocity
            for index in range(7):
                positions = [float(sample["q_meas"][index]) for sample in window_samples]
                drift = max(positions) - min(positions)
                assert drift <= profile["rest_position_drift_threshold"] + 5e-4, drift
    if require_cruise:
        phase_samples = [sample for sample in samples if sample["state"] == "EXECUTING"]
        assert phase_samples, "Нет отсчётов EXECUTING"
        max_v = max(abs(float(v)) for sample in phase_samples for v in sample["v_meas"])
        had_accel = any(
            max(abs(float(a)) for a in sample["a_meas"]) > 0.1
            for sample in phase_samples
        )
        cruise_samples = [
            sample for sample in phase_samples
            if max(abs(float(v)) for v in sample["v_meas"]) >= 0.2
        ]
        assert had_accel, "В трассе не найдена фаза разгона"
        assert cruise_samples, f"В трассе не найдена фаза крейсерского движения (max_v={max_v})"
        # Командная трасса реально содержит участок постоянной скорости
        cruise_points = 0
        for cmd in commands:
            if not str(cmd.get("source", "")).startswith("execution"):
                continue
            for point in cmd.get("points") or []:
                if (
                    max(abs(float(v)) for v in point["v"]) >= 0.2
                    and max(abs(float(a)) for a in point["a"]) <= 0.02
                ):
                    cruise_points += 1
        assert cruise_points >= 3, "В командной трассе нет крейсерского участка"
    if expect_fault:
        assert "fault" in event_names, event_names
        assert "safety_stop" in event_names, event_names
        safety = next(item for item in events if item.get("event") == "safety_stop")
        assert safety.get("requested") is True
        assert safety.get("confirmed") is True, safety
        assert safety.get("fault_code") == expect_fault, safety
        trace_end = next((item for item in reversed(events) if item.get("event") == "trace_end"), {})
        assert trace_end.get("state") == "FAULT", trace_end
        assert trace_end.get("fault_code") == expect_fault, trace_end
    return {
        "meta": meta,
        "trace_id": meta["trace_id"],
        "sample_count": len(samples),
        "event_names": event_names,
        "commands": command_summary,
        "max_velocity_excess": max_velocity_excess,
        "max_acceleration_excess": max_acceleration_excess,
        "max_jerk_excess": max_jerk_excess,
    }


# ---------------------------------------------------------------------------
# Профиль и единый путь без обходов
# ---------------------------------------------------------------------------


def test_profile_and_single_stop_path_contract() -> None:
    """Профиль зафиксирован в config/moveit и согласован с joint_limits.yaml."""
    setting_text = (REPO / "cobot-setting.yaml").read_text(encoding="utf-8")
    assert "controlled_stop: pkg://iiwa_config/config/moveit/controlled_stop.yaml" in setting_text
    data = _profile()
    assert data["schema"] == "controlled-stop-profile-v1"
    units = data["units"]
    assert units["position"] == "рад"
    assert units["velocity"] == "рад/с"
    assert units["acceleration"] == "рад/с^2"
    assert units["jerk"] == "рад/с^3"
    assert units["time"] == "с"
    joint_limits = yaml.safe_load(
        (SRC / "iiwa_config" / "config" / "moveit" / "joint_limits.yaml").read_text(encoding="utf-8")
    )["joint_limits"]
    for index in range(1, 8):
        name = f"joint{index}"
        profile_limit = data["joint_limits"][name]
        reference = joint_limits[name]
        assert profile_limit["max_velocity"] <= reference["max_velocity"] + 1e-9
        assert profile_limit["max_acceleration"] <= reference["max_acceleration"] + 1e-9
        assert profile_limit["max_jerk"] <= reference["max_jerk"] + 1e-9
        assert profile_limit["min_position"] == reference["min_position"]
        assert profile_limit["max_position"] == reference["max_position"]
    assert 0.0 < data["braking"]["velocity_scale"] <= 1.0
    assert 0.0 < data["braking"]["acceleration_scale"] <= 1.0
    assert 0.0 < data["braking"]["jerk_scale"] <= 1.0
    assert data["sampling"]["trajectory_period"] > 0.0
    assert data["sampling"]["feedback_period"] > 0.0
    assert data["feedback"]["stale_timeout"] > 0.0
    assert data["feedback"]["max_command_measurement_delay"] > 0.0
    assert data["rest"]["window"] > 0.0
    assert data["rest"]["velocity_threshold"] > 0.0
    assert data["rest"]["position_drift_threshold"] > 0.0
    assert data["limits"]["path_margin"] > 0.0
    assert data["derivatives"]["acceleration_method"]
    assert data["derivatives"]["jerk_method"]
    assert data["derivatives"]["min_samples"] >= 2
    assert data["timeouts"]["braking"] > 0.0
    assert data["timeouts"]["stop"] > 0.0
    profile_text = _profile_path().read_text(encoding="utf-8")
    assert "/home/" not in profile_text and "/opt/" not in profile_text

    web_trajectory = (SRC / "iiwa_web" / "iiwa_web" / "trajectory.py").read_text(encoding="utf-8")
    assert "send_stop_trajectory" not in web_trajectory, "Веб-обход send_stop_trajectory не удалён"
    assert ".publish(" not in web_trajectory, "Веб-адаптер не должен публиковать напрямую"
    web_main = (SRC / "iiwa_web" / "iiwa_web" / "main.py").read_text(encoding="utf-8")
    assert "send_stop_trajectory" not in web_main
    assert "Trigger" not in web_main, "Веб-останов не должен обходить Motion Manager через Trigger"
    assert "request_motion_stop" in web_main
    manager_text = (SRC / "iiwa_planning" / "iiwa_planning" / "motion_manager.py").read_text(encoding="utf-8")
    assert "def send_hold_trajectory" not in manager_text
    assert "def stop_trajectory" not in manager_text
    assert "begin_braking" not in manager_text
    assert "PlanBraking" in manager_text and "/planning/plan_braking" in manager_text
    launch_motion = (SRC / "iiwa_bringup" / "launch" / "supported" / "motion_nodes.py").read_text(encoding="utf-8")
    assert "controlled_stop_profile_path" in launch_motion
    assert "motion_safety_supervisor" in launch_motion


# ---------------------------------------------------------------------------
# Реальный расчёт Ruckig
# ---------------------------------------------------------------------------


def test_ruckig_braking_service_real_and_infeasible(stop_session: MotionSession) -> None:
    """Сервис /planning/plan_braking строит профиль Ruckig и отвергает невозможный путь."""
    data = _run_probe(
        stop_session,
        r"""
profile = None
# Читаем установленный профиль через параметр-путь невозможно без параметров,
# поэтому используем значения, переданные окружением через файл установленного share.
import yaml
from ament_index_python.packages import get_package_share_directory
profile_path = Path(get_package_share_directory("iiwa_config")) / "config" / "moveit" / "controlled_stop.yaml"
raw = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
limits = raw["joint_limits"]
names = JOINTS
def collect(key, scale=1.0):
    return [float(limits[name][key]) * float(scale) for name in names]
req = PlanBraking.Request()
req.initial_position = [0.0] * 7
req.initial_velocity = [0.3, 0.2, 0.25, 0.2, 0.25, 0.2, 0.3]
req.initial_acceleration = [0.4, 0.2, 0.3, 0.2, 0.3, 0.2, 0.4]
req.max_velocity = collect("max_velocity", raw["braking"]["velocity_scale"])
req.max_acceleration = collect("max_acceleration", raw["braking"]["acceleration_scale"])
req.max_jerk = collect("max_jerk", raw["braking"]["jerk_scale"])
req.min_position = collect("min_position")
req.max_position = collect("max_position")
req.sample_period = float(raw["sampling"]["trajectory_period"])
req.path_margin = float(raw["limits"]["path_margin"])
req.max_duration = float(raw["timeouts"]["braking"])
response = call_service(PlanBraking, "/planning/plan_braking", req, timeout=10.0)
assert response.success, f"Ruckig сервис отказал: {response.code} {response.message}"
points = response.trajectory.joint_trajectory.points
assert len(points) >= 2, "Ruckig вернул одну точку"
assert response.duration > 0.0 and response.duration <= req.max_duration
assert response.trajectory.joint_trajectory.joint_names == names
formats = [float(v) for v in response.trajectory.joint_trajectory.points[-1].velocities]
accs = [float(v) for v in response.trajectory.joint_trajectory.points[-1].accelerations]
assert max(abs(v) for v in formats) <= 1e-5
assert max(abs(v) for v in accs) <= 1e-4
assert len(response.stop_positions) == 7 and len(response.path_length) == 7
first = response.trajectory.joint_trajectory.points[0]
assert max(abs(float(a) - float(b)) for a, b in zip(first.positions, req.initial_position)) <= 1e-6
assert max(abs(float(a) - float(b)) for a, b in zip(first.velocities, req.initial_velocity)) <= 1e-6
# Невозможный запас пути отвергается с русской причиной.
bad = PlanBraking.Request()
bad.initial_position = req.initial_position
bad.initial_velocity = req.initial_velocity
bad.initial_acceleration = req.initial_acceleration
bad.max_velocity = req.max_velocity
bad.max_acceleration = req.max_acceleration
bad.max_jerk = req.max_jerk
bad.min_position = req.min_position
bad.max_position = req.max_position
bad.sample_period = req.sample_period
bad.path_margin = 10.0
bad.max_duration = req.max_duration
bad_response = call_service(PlanBraking, "/planning/plan_braking", bad, timeout=10.0)
assert not bad_response.success, "Невозможный путь не отвергнут"
assert has_cyrillic(bad_response.message), bad_response.message
print(json.dumps({
    "ok": True,
    "duration": response.duration,
    "points": len(points),
    "stop": list(response.stop_positions),
    "path_length": list(response.path_length),
    "max_v": response.max_velocity,
    "max_a": response.max_acceleration,
    "max_j": response.max_jerk,
    "bad_code": bad_response.code,
    "bad_message": bad_response.message,
}, ensure_ascii=False))
""",
        timeout=60,
    )
    assert data["ok"] is True
    assert data["points"] >= 2
    assert data["duration"] > 0.0


# ---------------------------------------------------------------------------
# «Непрерывность»
# ---------------------------------------------------------------------------


def test_continuity_mid_acceleration_stop(stop_session: MotionSession) -> None:
    """Stop в середине разгона семи осей: лимиты, непрерывность, нет новых команд."""
    data = _run_probe(
        stop_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
velocities = [0.28, 0.15, 0.20, 0.15, 0.20, 0.15, 0.28]
results = {}
motion_thread = start_trajectory_in_thread(
    q0, velocities, source="test:continuity", results=results, key="motion"
)
# Ждём середину разгона всех семи осей: скорости растут, ускорение положительно.
def mid_accel_ready():
    st = motion_status()
    v = joint_velocities()
    a = measured_acceleration()
    if st.state != "EXECUTING" or len(v) < 7:
        return False
    return (
        abs(float(v[0])) > 0.12
        and all(abs(float(x)) > 0.02 for x in v[:7])
        and max(float(a[i]) for i in range(7)) > 0.15
        and float(a[0]) > 0.1
    )
assert wait_until(mid_accel_ready, 15.0, step=0.01, message="середина разгона"), (
    f"state={motion_status().state} v={joint_velocities()} a={measured_acceleration()}"
)
q_stop_request = joints()
v_stop_request = joint_velocities()
wall_stop = time.monotonic()
status_pub_before = motion_status()
drive_before = int(status_pub_before.drive_command_count)
stop_thread_result = {}
def run_stop():
    stop_thread_result["stop"] = control("stop", "stop в середине разгона")
stop_thread = threading.Thread(target=run_stop)
stop_thread.start()
assert wait_until(lambda: motion_status().state == "STOPPING", 5.0, step=0.01, message="STOPPING")
# Новая команда во время STOPPING не должна выполняться.
new_target = list(q_stop_request)
new_target[0] += 0.2
bad_request = make_request("plan_and_execute", "joints", joints_target=new_target, speed=0.5, source="test:new-during-stop")
bad_request.goal.trajectory = build_profile_trajectory(q_stop_request, velocities)
bad_result = submit_motion(bad_request, timeout=5.0)
assert not bad_result.success, f"Команда во время STOPPING принята: {bad_result.code}"
assert bad_result.code in ("MOTION_BUSY", "OWNERSHIP_CONFLICT", "STOPPED"), bad_result.code
assert has_cyrillic(bad_result.message), bad_result.message
stop_thread.join(timeout=30.0)
motion_thread.join(timeout=30.0)
stop_res = stop_thread_result.get("stop")
assert stop_res is not None and stop_res.success, (
    f"Останов не подтверждён: {stop_res.code if stop_res else None} "
    f"{stop_res.message if stop_res else None}"
)
st = motion_status()
assert st.state == "IDLE" and st.stop_confirmed and not st.locked, (st.state, st.code, st.message)
assert st.code == "STOPPED", (st.code, st.message)
assert has_cyrillic(st.message), st.message
assert st.stop_request_accepted and st.stop_request_id, st
assert st.fault_code == "" and not st.fault_active
assert motion_thread.is_alive() is False
motion_result = results.get("motion")
assert motion_result is not None and not motion_result.success, motion_result
assert motion_result.code in ("STOPPED", "CANCELED"), motion_result.code
# Остаток траектории и новые команды не выполнились; итоговое состояние покоится.
q_after = wait_joints_stable()
assert joint_drift(q_stop_request, q_after) < 0.15, joint_drift(q_stop_request, q_after)
target_full = [q0[i] + velocities[i] * (2.3 + 0.7) for i in range(7)]
assert joint_drift(q_after, target_full) > 0.2, "Остаток траектории был выполнен"
feedback = feedback_since(wall_stop)
phases = [item["phase"] for item in feedback]
assert any(item["request_accepted"] and not item["confirmed"] for item in feedback), feedback[:3]
assert any(item["phase"] == "stopped" and item["confirmed"] for item in feedback), phases
assert any(item["phase"] in ("braking", "settling") for item in feedback), phases
assert all(item["request_id"] for item in feedback)
statuses = status_since(wall_stop)
assert any(item["state"] == "STOPPING" and item["stop_request_accepted"] and not item["stop_confirmed"] for item in statuses), statuses
assert any(item["state"] == "STOPPING" and item["stop_phase"] == "braking" for item in statuses), statuses
assert int(motion_status().drive_command_count) > drive_before, "Торможение не отправило реальную команду приводу"
trace = latest_trace_info()
assert trace["complete"] and trace["state"] == "IDLE", trace
print(json.dumps({
    "ok": True,
    "trace": trace,
    "stop_phase": st.stop_phase,
    "drive_before": drive_before,
    "drive_after": int(motion_status().drive_command_count),
    "q_after": q_after,
}, ensure_ascii=False))
""",
        timeout=120,
    )
    summary = _validate_trace(data["trace"]["file_path"], require_braking=True)
    assert data["ok"] and summary["trace_id"] == data["trace"]["trace_id"]
    assert any(item["source"] == "braking_ruckig" for item in summary["commands"])
    print("CONTROLLED_STOP_CONTINUITY", json.dumps(data, ensure_ascii=False))
    print("TRACE_SUMMARY", json.dumps(summary, ensure_ascii=False))


# ---------------------------------------------------------------------------
# «Обычная остановка»
# ---------------------------------------------------------------------------


def test_ordinary_stop_rest_window_and_new_command(stop_session: MotionSession) -> None:
    """STOPPING -> IDLE после свежего окна покоя; новая команда без reset."""
    data = _run_probe(
        stop_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
velocities = [0.28, 0.15, 0.20, 0.15, 0.20, 0.15, 0.28]
results = {}
motion_thread = start_trajectory_in_thread(
    q0, velocities, source="web:trajectory", results=results, key="first"
)
assert wait_until(
    lambda: motion_status().state == "EXECUTING"
    and len(joint_velocities()) >= 7
    and max(abs(float(v)) for v in joint_velocities()) >= 0.25
    and max(abs(float(a)) for a in measured_acceleration()) < 0.12,
    15.0,
    step=0.02,
    message="крейсерское движение",
), (motion_status().state, joint_velocities(), measured_acceleration())
old_task_id = motion_status().task_id
q_before_stop = joints()
wall_stop = time.monotonic()
stop_res = control("stop", "обычный останов на крейсерском движении")
assert stop_res.success, f"{stop_res.code} {stop_res.message}"
st = motion_status()
assert st.state == "IDLE" and st.stop_confirmed and not st.locked, (st.state, st.code, st.message)
assert st.code == "STOPPED"
assert st.stop_request_accepted and st.stop_request_id
feedback = feedback_since(wall_stop)
assert any(item["phase"] == "settling" and not item["confirmed"] for item in feedback), feedback
assert any(item["phase"] == "stopped" and item["confirmed"] for item in feedback), feedback
statuses = status_since(wall_stop)
stopping_entries = [item for item in statuses if item["state"] == "STOPPING"]
assert stopping_entries, statuses
first_stopping = stopping_entries[0]["wall"]
# Время STOPPING не меньше окна покоя профиля: IDLE не раньше подтверждения.
idle_entries = [item for item in statuses if item["state"] == "IDLE" and item["wall"] > first_stopping]
assert idle_entries, statuses
stopping_duration = idle_entries[0]["wall"] - first_stopping
assert stopping_duration >= float(_PROFILE_REST_WINDOW), stopping_duration
# В финальных отсчётах покоя все семь осей свежие и неподвижные.
q_settled = wait_joints_stable()
assert joint_drift(q_before_stop, q_settled) < 0.15
motion_thread.join(timeout=30.0)
first_result = results.get("first")
assert first_result is not None and not first_result.success, first_result
assert first_result.code in ("STOPPED", "CANCELED"), first_result.code
first_trace = latest_trace_info()

# Новая корректная команда после подтверждения остановки без reset.
assert motion_status().state == "IDLE"
q_new = list(joints())
# Двигаем все семь осей гладко на небольшую величину и доводим до конца.
results2 = {}
# Используем короткую гладкую траекторию, отличную от старой цели.
second_velocities = [-0.08, 0.05, -0.06, 0.05, -0.06, 0.05, -0.08]
def run_second():
    q_now = list(joints())
    request = make_trajectory_request(q_now, second_velocities, source="test:new-command")
    results2["second"] = submit_motion(request, timeout=45.0)
second_thread = threading.Thread(target=run_second)
second_thread.start()
assert wait_until(
    lambda: motion_status().state == "EXECUTING" or (results2.get("second") is not None),
    10.0,
    step=0.02,
    message="новая команда принята",
)
second_thread.join(timeout=45.0)
second_result = results2.get("second")
assert second_result is not None and second_result.success, (
    second_result.code if second_result else None,
    second_result.message if second_result else None,
)
assert wait_until(lambda: motion_status().state in ("IDLE", "READY"), 10.0, message="IDLE после новой команды")
wait_joints_stable()
st_after = motion_status()
assert st_after.state == "IDLE" and not st_after.locked
q_new_final = joints()
assert joint_drift(q_new, q_new_final) > 0.03, (q_new, q_new_final)
# Старое движение не возобновилось и старая задача не исполняется.
time.sleep(0.8)
assert motion_status().state == "IDLE"
assert joint_drift(q_new_final, joints()) < 0.003
tasks = call_service(ListMotionTasks, "/motion/tasks", __import__("iiwa_msgs.srv", fromlist=["ListMotionTasks"]).ListMotionTasks.Request()).tasks
old_task = next((t for t in tasks if str(t.task_id) == old_task_id), None)
assert old_task is not None and str(old_task.state) != "EXECUTING", old_task
print(json.dumps({
    "ok": True,
    "stopping_duration": stopping_duration,
    "rest_window": float(_PROFILE_REST_WINDOW),
    "first_trace": first_trace,
    "new_delta": joint_drift(q_new, q_new_final),
    "old_task_id": old_task_id,
}, ensure_ascii=False))
""".replace(
            "_PROFILE_REST_WINDOW",
            str(_profile()["rest"]["window"]),
        ),
        timeout=150,
    )
    summary = _validate_trace(data["first_trace"]["file_path"], require_braking=True, require_cruise=True)
    assert data["stopping_duration"] >= data["rest_window"]
    assert data["new_delta"] > 0.03
    print("CONTROLLED_STOP_ORDINARY", json.dumps(data, ensure_ascii=False))
    print("TRACE_SUMMARY", json.dumps(summary, ensure_ascii=False))


# ---------------------------------------------------------------------------
# «Защёлка»
# ---------------------------------------------------------------------------


def test_latch_escalation_locked_and_api_restart(stop_session: MotionSession) -> None:
    """Повторные stop/cancel/перезапуск API в STOPPING дают LOCKED; plan_only доступен."""
    data = _run_probe(
        stop_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
velocities = [0.28, 0.15, 0.20, 0.15, 0.20, 0.15, 0.28]
# Запускаем через action /motion/execute, чтобы проверить cancel действия.
goal = ExecuteMotion.Goal()
goal.request = make_trajectory_request(q0, velocities, source="test:latch")
goal_handle = action_call_async(ExecuteMotion, "/motion/execute", goal)
assert goal_handle.accepted, "Цель /motion/execute отвергнута"
assert wait_until(
    lambda: motion_status().state == "EXECUTING"
    and len(joint_velocities()) >= 7
    and max(abs(float(v)) for v in joint_velocities()) >= 0.12,
    15.0,
    step=0.02,
    message="движение для защёлки",
), (motion_status().state, joint_velocities())
wall_stop = time.monotonic()
first_stop = {}
def run_first_stop():
    first_stop["result"] = control("stop", "первый stop перед защёлкой")
thread1 = threading.Thread(target=run_first_stop)
thread1.start()
assert wait_until(lambda: motion_status().state == "STOPPING", 5.0, step=0.01, message="STOPPING")
# Повторный stop, cancel действия клиента и попытка перезапуска API Servo.
second_stop = {}
def run_second_stop():
    second_stop["result"] = control("stop", "повторный stop во время STOPPING")
thread2 = threading.Thread(target=run_second_stop)
thread2.start()
cancel_future = goal_handle.cancel_goal_async()
assert wait_until(lambda: cancel_future.done(), 5.0, step=0.01, message="cancel принят")
restart = start_servo("api-restart-during-stop", timeout=1.0, source="api-restart")
assert not restart.success and has_cyrillic(restart.message), (restart.code, restart.message)
reg_goal = MoveToJoints.Goal()
target = list(q0)
target[0] += 0.1
reg_goal.joints = [float(v) for v in target]
reg_goal.speed = 0.3
reg_goal.pipeline = "pilz_industrial_motion_planner"
reg_goal.planner_id = "PTP"
reg_goal.planning_time = 2.0
reg_status, reg_result = call_action(MoveToJoints, "/cobot/move_to_joints", reg_goal, timeout=10.0)
assert reg_result is not None and not reg_result.success, "Новая команда во время STOPPING исполнена"
assert reg_result.code in ("MOTION_BUSY", "OWNERSHIP_CONFLICT", "STOPPED", "MOTION_LOCKED"), reg_result.code
thread1.join(timeout=30.0)
thread2.join(timeout=30.0)
assert first_stop.get("result") is not None, first_stop
assert second_stop.get("result") is not None, second_stop
st = motion_status()
assert st.state == "LOCKED" and st.locked, (st.state, st.locked, st.code, st.message)
assert st.stop_confirmed and st.stop_branch == "stop_and_lock", (st.stop_confirmed, st.stop_branch)
assert st.code == "LOCKED", (st.code, st.message)
assert has_cyrillic(st.message)
feedback = feedback_since(wall_stop)
assert any(item["latched"] or item["branch"] == "stop_and_lock" for item in feedback), feedback
assert any(item["phase"] == "stopped" and item["confirmed"] for item in feedback), feedback
q_locked = wait_joints_stable()
drive_locked = int(motion_status().drive_command_count)
# В LOCKED движение отвергается всеми источниками, телеметрия и plan_only доступны.
plan_only = plan_only_joints(target, speed=0.3, source="test:plan-only-locked")
assert plan_only.success and plan_only.state == "LOCKED", (plan_only.code, plan_only.message)
assert plan_only.plan_id, plan_only
st_after_plan = motion_status()
assert st_after_plan.state == "LOCKED" and st_after_plan.locked
assert int(st_after_plan.drive_command_count) == drive_locked
assert joint_drift(q_locked, joints()) < 0.002
execute_rejected = execute_plan(plan_only.plan_id, source="test:execute-locked")
assert not execute_rejected.success and execute_rejected.code == "MOTION_LOCKED", execute_rejected.code
assert has_cyrillic(execute_rejected.message)
action_status, action_result = call_action(MoveToJoints, "/cobot/move_to_joints", reg_goal, timeout=10.0)
assert action_result is not None and not action_result.success and action_result.code == "MOTION_LOCKED"
servo_start = start_servo("locked-stream", timeout=1.0, source="test:locked")
assert not servo_start.success and servo_start.code == "MOTION_LOCKED"
assert has_cyrillic(servo_start.message)
send_servo_joint_jog("locked-stream", 1, velocity=0.3, ttl=0.5)
send_standard_joint_jog(0.3)
plain_stop = control("stop", "обычный stop не снимает защёлку")
assert plain_stop.success, plain_stop.message
assert motion_status().state == "LOCKED" and motion_status().locked
reset_fault_rejected = control("reset_fault", "reset_fault не снимает защёлку")
assert not reset_fault_rejected.success
# Телеметрия не меняет блокировку и доступна.
tasks_resp = call_service(
    __import__("iiwa_msgs.srv", fromlist=["ListMotionTasks"]).ListMotionTasks,
    "/motion/tasks",
    __import__("iiwa_msgs.srv", fromlist=["ListMotionTasks"]).ListMotionTasks.Request(),
)
assert tasks_resp.success and tasks_resp.tasks
plans_resp = call_service(
    __import__("iiwa_msgs.srv", fromlist=["ManagePlan"]).ManagePlan,
    "/motion/plans",
    _manage_plan_request("list"),
)
assert plans_resp.success and any(str(p.plan_id) == str(plan_only.plan_id) for p in plans_resp.plans)
time.sleep(0.8)
st_end = motion_status()
assert st_end.state == "LOCKED" and st_end.locked
assert int(st_end.drive_command_count) == drive_locked, (
    f"В LOCKED счётчик команд вырос: {drive_locked} -> {st_end.drive_command_count}"
)
assert joint_drift(q_locked, joints()) < 0.002
print(json.dumps({
    "ok": True,
    "state": st_end.state,
    "branch": st_end.stop_branch,
    "plan_id": plan_only.plan_id,
    "drive": drive_locked,
}, ensure_ascii=False))
""",
        timeout=150,
    )
    assert data["ok"] and data["state"] == "LOCKED"
    # Перезапуск API/клиента: новый процесс видит ту же защёлку и снимает её reset.
    restart = _run_probe(
        stop_session,
        r"""
st = motion_status()
assert st.state == "LOCKED" and st.locked, (st.state, st.locked, st.code)
q_before = wait_joints_stable()
drive_before = int(st.drive_command_count)
plan = plan_only_joints(joints(), speed=0.2, source="api-restart:plan_only")
assert plan.success and plan.state == "LOCKED", (plan.code, plan.message)
assert motion_status().state == "LOCKED" and motion_status().locked
assert int(motion_status().drive_command_count) == drive_before
assert joint_drift(q_before, joints()) < 0.002
blocked = execute_plan(plan.plan_id, source="api-restart:execute")
assert not blocked.success and blocked.code == "MOTION_LOCKED"
reset_res = control("reset", "снятие защёлки после перезапуска API")
assert reset_res.success, f"{reset_res.code} {reset_res.message}"
assert reset_res.status.state == "IDLE" and not reset_res.status.locked
assert has_cyrillic(reset_res.message)
time.sleep(0.8)
st_after = motion_status()
assert st_after.state == "IDLE" and not st_after.locked
assert int(st_after.drive_command_count) == drive_before
print(json.dumps({"ok": True, "state": st_after.state}, ensure_ascii=False))
""",
        timeout=60,
    )
    assert restart["ok"] and restart["state"] == "IDLE"
    print("CONTROLLED_STOP_LATCH", json.dumps(data, ensure_ascii=False))
    print("CONTROLLED_STOP_LATCH_RESTART", json.dumps(restart, ensure_ascii=False))


# ---------------------------------------------------------------------------
# «Снятие блокировки»
# ---------------------------------------------------------------------------


def test_reset_stopping_rejected_locked_requires_fresh_rest_and_rest_latch(
    stop_session: MotionSession,
) -> None:
    """Reset в STOPPING отклонён; reset в LOCKED только при свежем покое; latch из покоя."""
    data = _run_probe(
        stop_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
velocities = [0.28, 0.15, 0.20, 0.15, 0.20, 0.15, 0.28]
results = {}
motion_thread = start_trajectory_in_thread(
    q0, velocities, source="test:reset-stopping", results=results, key="motion"
)
wait_executing_moving(min_velocity=0.12)
old_task_id = motion_status().task_id
wall_stop = time.monotonic()
stop_result = {}
def run_stop_and_lock():
    stop_result["result"] = control("stop_and_lock", "stop_and_lock для снятия блокировки")
stop_thread = threading.Thread(target=run_stop_and_lock)
stop_thread.start()
assert wait_until(lambda: motion_status().state == "STOPPING", 5.0, step=0.01, message="STOPPING")
reset_during = control("reset", "reset во время STOPPING")
assert not reset_during.success, "reset в STOPPING не отклонён"
assert reset_during.code == "MOTION_BUSY", reset_during.code
assert has_cyrillic(reset_during.message) and "STOPPING" in reset_during.message, reset_during.message
assert motion_status().state == "STOPPING", motion_status().state
stop_thread.join(timeout=30.0)
motion_thread.join(timeout=30.0)
st_locked = motion_status()
assert st_locked.state == "LOCKED" and st_locked.locked and st_locked.stop_confirmed
assert stop_result["result"].success, stop_result["result"].message
q_locked = wait_joints_stable()
drive_locked = int(motion_status().drive_command_count)
# В LOCKED при неисправной/устаревшей обратной связи reset отклоняется.
feed = PartialJointFeed("joint1")
try:
    feed.start()
    time.sleep(0.7)
    reset_stale = control("reset", "reset при устаревшем суставе")
    assert not reset_stale.success, "reset в LOCKED при устаревшей обратной связи прошёл"
    assert has_cyrillic(reset_stale.message), reset_stale.message
    assert motion_status().state == "LOCKED" and motion_status().locked
finally:
    feed.stop_and_restore()
wait_joints_stable()
time.sleep(0.4)
# После восстановления свежих измерений и контроллеров reset разрешён.
reset_ok = control("reset", "reset LOCKED после подтверждения покоя")
assert reset_ok.success, f"{reset_ok.code} {reset_ok.message}"
assert reset_ok.status.state == "IDLE" and not reset_ok.status.locked
assert has_cyrillic(reset_ok.message)
time.sleep(1.0)
st_after = motion_status()
assert st_after.state == "IDLE" and not st_after.locked
assert joint_drift(q_locked, joints()) < 0.01, "Старая задача продолжила движение после reset"
assert int(st_after.drive_command_count) <= drive_locked + 5
tasks = call_service(
    __import__("iiwa_msgs.srv", fromlist=["ListMotionTasks"]).ListMotionTasks,
    "/motion/tasks",
    __import__("iiwa_msgs.srv", fromlist=["ListMotionTasks"]).ListMotionTasks.Request(),
).tasks
old_task = next((t for t in tasks if str(t.task_id) == old_task_id), None)
assert old_task is not None and str(old_task.state) != "EXECUTING", old_task

# Защёлка также из покоя: stop_and_lock из IDLE проходит STOPPING -> LOCKED.
rest_q = wait_joints_stable()
rest_latch = {}
def run_rest_latch():
    rest_latch["result"] = control("stop_and_lock", "защёлка из покоя")
rest_thread = threading.Thread(target=run_rest_latch)
rest_thread.start()
assert wait_until(
    lambda: motion_status().state == "STOPPING" or rest_latch.get("result") is not None,
    5.0,
    step=0.005,
    message="STOPPING из покоя",
)
# Если сервис успел завершиться, фиксируем только подтверждённую ветку.
rest_thread.join(timeout=20.0)
assert rest_latch.get("result") is not None and rest_latch["result"].success, rest_latch
st_rest = motion_status()
assert st_rest.state == "LOCKED" and st_rest.locked and st_rest.stop_confirmed, (
    st_rest.state, st_rest.locked, st_rest.code
)
assert st_rest.stop_branch == "stop_and_lock"
reset_rest = control("reset", "снятие защёлки из покоя")
assert reset_rest.success and reset_rest.status.state == "IDLE" and not reset_rest.status.locked
time.sleep(0.8)
assert joint_drift(rest_q, joints()) < 0.002
print(json.dumps({
    "ok": True,
    "first_reset_rejected": reset_during.code,
    "stale_reset_rejected": reset_stale.code,
    "rest_latch": st_rest.state,
}, ensure_ascii=False))
""",
        timeout=180,
    )
    assert data["ok"]
    assert data["first_reset_rejected"] == "MOTION_BUSY"
    print("CONTROLLED_STOP_RESET", json.dumps(data, ensure_ascii=False))


# ---------------------------------------------------------------------------
# «Отказ»
# ---------------------------------------------------------------------------


def test_fault_stale_joint_timeout_profile_and_safety(stop_session: MotionSession) -> None:
    """Устаревший сустав, таймаут и невыполнимый профиль дают FAULT и защитный останов."""
    data = _run_probe(
        stop_session,
        r"""
# 1. Устарел один сустав во время движения.
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
velocities = [0.28, 0.15, 0.20, 0.15, 0.20, 0.15, 0.28]
results = {}
motion_thread = start_trajectory_in_thread(
    q0, velocities, source="test:fault-stale", results=results, key="stale_motion"
)
wait_executing_moving(min_velocity=0.12)
drive_before = int(motion_status().drive_command_count)
wall_wait = time.monotonic()
feed = PartialJointFeed("joint1")
try:
    feed.start()
    assert wait_until(
        lambda: motion_status().state == "FAULT",
        8.0,
        step=0.02,
        message="FAULT при устаревшем суставе",
    ), (motion_status().state, motion_status().code, motion_status().message)
finally:
    # Пока причина (устаревший сустав/неактивный контроллер) сохраняется,
    # reset обязан отклоняться и оставлять FAULT.
    st_fault = motion_status()
    assert st_fault.state == "FAULT" and st_fault.fault_active, (st_fault.state, st_fault.code)
    assert st_fault.fault_code == "FEEDBACK_STALE", (st_fault.fault_code, st_fault.message)
    assert not st_fault.stop_confirmed
    assert has_cyrillic(st_fault.message), st_fault.message
    assert st_fault.safety_stop_requested and st_fault.safety_stop_confirmed, (
        st_fault.safety_stop_requested, st_fault.safety_stop_confirmed
    )
    assert wait_until(lambda: len(fault_messages()) > 0, 3.0, step=0.02, message="сигнал /motion/fault")
    fault_msgs = fault_messages()
    assert any(
        f["code"] == "FEEDBACK_STALE"
        and f["joint_name"] == "joint1"
        and f["safety_stop_requested"]
        and f["safety_stop_confirmed"]
        and has_cyrillic(f["message"])
        for f in fault_msgs
    ), fault_msgs
    stop_after_fault = control("stop", "stop не должен сообщать успех в FAULT")
    assert not stop_after_fault.success, "В FAULT останов сообщил успех"
    assert stop_after_fault.code == "FAULT_STATE", stop_after_fault.code
    reset_fault = control("reset", "reset при неустранённой причине")
    assert not reset_fault.success, "reset смаскировал неустранённую неисправность"
    assert has_cyrillic(reset_fault.message), reset_fault.message
    assert motion_status().state == "FAULT" and motion_status().fault_active
    feed.stop_and_restore()
assert wait_until(
    lambda: int(motion_status().drive_command_count) > drive_before,
    3.0,
    step=0.02,
    message="защитная команда JTC",
), f"Счётчик привода не вырос: {drive_before} -> {int(motion_status().drive_command_count)}"
commands = drive_commands_snapshot()
safety_commands = [
    item for item in commands
    if any(
        len(point["positions"]) == 7
        and max(abs(float(v)) for v in point["velocities"]) <= 1e-6
        and max(abs(float(a)) for a in point["accelerations"]) <= 1e-6
        for point in item["points"]
    )
]
motion_thread.join(timeout=20.0)
assert results.get("stale_motion") is not None and not results["stale_motion"].success
assert wait_until(lambda: motion_status().state == "FAULT", 2.0)
fault_trace_info = latest_trace_info()
# После снятия причины и подтверждения покоя reset возвращает IDLE без старой задачи.
wait_joints_stable()
reset_ok = control("reset", "reset после восстановления обратной связи")
assert reset_ok.success, f"{reset_ok.code} {reset_ok.message}"
assert reset_ok.status.state == "IDLE" and not reset_ok.status.locked
assert not reset_ok.status.fault_active
time.sleep(0.8)
st_after_reset = motion_status()
assert st_after_reset.state == "IDLE"
assert joint_drift(wait_joints_stable(), joints()) < 0.002

# 2. Превышен срок останова: слишком малый параметр stop_timeout.
reset_idle_unlocked()
q1 = wait_joints()
results2 = {}
motion_thread2 = start_trajectory_in_thread(
    q1, velocities, source="test:fault-timeout", results=results2, key="timeout_motion"
)
wait_executing_moving(min_velocity=0.12)
set_resp = set_manager_parameter("stop_timeout", double_value=0.15)
assert set_resp.results and set_resp.results[0].successful, "Не удалось задать stop_timeout"
wall_timeout = time.monotonic()
timeout_stop = control("stop", "превышение срока останова")
assert not timeout_stop.success, "Останов при превышенном сроке сообщил успех"
st_timeout = motion_status()
assert st_timeout.state == "FAULT" and st_timeout.fault_active, (st_timeout.state, st_timeout.code)
assert st_timeout.fault_code in ("STOP_TIMEOUT", "BRAKING_TIMEOUT"), (st_timeout.fault_code, st_timeout.message)
assert not st_timeout.stop_confirmed
assert has_cyrillic(st_timeout.message)
assert st_timeout.safety_stop_requested and st_timeout.safety_stop_confirmed
faults2 = fault_messages()
assert any(f["code"] == st_timeout.fault_code and f["safety_stop_requested"] for f in faults2)
reset_too_small = control("reset", "reset при слишком малом сроке")
assert not reset_too_small.success, "reset прошёл при неустранённом таймауте"
assert motion_status().state == "FAULT"
set_resp2 = set_manager_parameter("stop_timeout", double_value=5.0)
assert set_resp2.results and set_resp2.results[0].successful
motion_thread2.join(timeout=20.0)
wait_joints_stable()
reset_timeout = control("reset", "reset после восстановления срока")
assert reset_timeout.success, f"{reset_timeout.code} {reset_timeout.message}"
assert reset_timeout.status.state == "IDLE"

# 3. Профиль невыполним по пути: запас больше диапазона сустава.
reset_idle_unlocked()
profile_installed = Path(os.environ["IIWA_TEST_STOP_PROFILE"])
raw_profile = yaml.safe_load(profile_installed.read_text(encoding="utf-8"))
bad_profile = yaml.safe_load(profile_installed.read_text(encoding="utf-8"))
bad_profile["limits"]["path_margin"] = 10.0
bad_path = Path(os.environ["HOME"]) / "bad_controlled_stop.yaml"
bad_path.write_text(yaml.safe_dump(bad_profile, allow_unicode=True), encoding="utf-8")
q2 = wait_joints()
results3 = {}
motion_thread3 = start_trajectory_in_thread(
    q2, velocities, source="test:fault-profile", results=results3, key="profile_motion"
)
wait_executing_moving(min_velocity=0.12)
set_bad = set_manager_parameter("controlled_stop_profile_path", string_value=str(bad_path))
assert set_bad.results and set_bad.results[0].successful
profile_stop = control("stop", "невозможный профиль торможения")
assert not profile_stop.success, "Невозможный профиль сообщил успех"
st_profile = motion_status()
assert st_profile.state == "FAULT" and st_profile.fault_active, (st_profile.state, st_profile.code)
assert st_profile.fault_code in ("PROFILE_INFEASIBLE", "PROFILE_LIMIT_VIOLATION", "PROFILE_INVALID"), st_profile.fault_code
assert not st_profile.stop_confirmed and has_cyrillic(st_profile.message)
assert st_profile.safety_stop_requested and st_profile.safety_stop_confirmed
reset_bad_profile = control("reset", "reset с невозможным профилем")
assert not reset_bad_profile.success, "reset прошёл с невозможным профилем"
assert motion_status().state == "FAULT"
set_good = set_manager_parameter("controlled_stop_profile_path", string_value=str(profile_installed))
assert set_good.results and set_good.results[0].successful
motion_thread3.join(timeout=20.0)
wait_joints_stable()
reset_profile = control("reset", "reset после восстановления профиля")
assert reset_profile.success, f"{reset_profile.code} {reset_profile.message}"
assert reset_profile.status.state == "IDLE"

# 4. Рассогласование команды и измерения: слишком малый допуск в профиле.
reset_idle_unlocked()
mismatch_profile = yaml.safe_load(profile_installed.read_text(encoding="utf-8"))
mismatch_profile["feedback"]["command_position_mismatch"] = 1e-6
mismatch_path = Path(os.environ["HOME"]) / "mismatch_controlled_stop.yaml"
mismatch_path.write_text(yaml.safe_dump(mismatch_profile, allow_unicode=True), encoding="utf-8")
q3 = wait_joints()
results4 = {}
motion_thread4 = start_trajectory_in_thread(
    q3, velocities, source="test:fault-mismatch", results=results4, key="mismatch_motion"
)
wait_executing_moving(min_velocity=0.12)
set_mismatch = set_manager_parameter("controlled_stop_profile_path", string_value=str(mismatch_path))
assert set_mismatch.results and set_mismatch.results[0].successful
mismatch_stop = control("stop", "рассогласование команды и измерения")
assert not mismatch_stop.success, "Рассогласование сообщило успех"
st_mismatch = motion_status()
assert st_mismatch.state == "FAULT" and st_mismatch.fault_active, (st_mismatch.state, st_mismatch.code)
assert st_mismatch.fault_code == "TRACKING_MISMATCH", (st_mismatch.fault_code, st_mismatch.message)
assert not st_mismatch.stop_confirmed and has_cyrillic(st_mismatch.message)
assert st_mismatch.safety_stop_requested and st_mismatch.safety_stop_confirmed
set_restore = set_manager_parameter("controlled_stop_profile_path", string_value=str(profile_installed))
assert set_restore.results and set_restore.results[0].successful
motion_thread4.join(timeout=20.0)
wait_joints_stable()
reset_mismatch = control("reset", "reset после устранения рассогласования")
assert reset_mismatch.success, f"{reset_mismatch.code} {reset_mismatch.message}"
assert reset_mismatch.status.state == "IDLE"
print(json.dumps({
    "ok": True,
    "stale_code": "FEEDBACK_STALE",
    "timeout_code": st_timeout.fault_code,
    "profile_code": st_profile.fault_code,
    "mismatch_code": st_mismatch.fault_code,
    "fault_trace": fault_trace_info,
    "safety_commands": len(safety_commands),
    "timeout_elapsed": wall_timeout,
}, ensure_ascii=False))
""",
        timeout=240,
    )
    assert data["ok"] is True
    summary = _validate_trace(
        data["fault_trace"]["file_path"],
        require_braking=False,
        expect_fault="FEEDBACK_STALE",
    )
    assert "fault" in summary["event_names"]
    print("CONTROLLED_STOP_FAULT", json.dumps(data, ensure_ascii=False))
    print("TRACE_SUMMARY", json.dumps(summary, ensure_ascii=False))


# ---------------------------------------------------------------------------
# Все источники останова и отмена действия
# ---------------------------------------------------------------------------


def test_unified_stop_sources_sequence_trigger_and_action_cancel(
    stop_session: MotionSession,
) -> None:
    """JTC-траектория, последовательность, /cobot/stop и cancel идут единым путём."""
    data = _run_probe(
        stop_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()

# 1. Источник /cobot/stop (Trigger) останавливает последовательность Pilz,
# остаток последовательности не исполняется.
seq_req = MotionRequest()
seq_req.mode = "plan_and_execute"
seq_req.pipeline = "pilz_industrial_motion_planner"
seq_req.planner_id = "SEQUENCE"
seq_req.speed = 0.3
seq_req.planning_time = 3.0
seq_req.timeout = 15.0
seq_req.source = "test:sequence"
seq_goal = MotionGoal()
seq_goal.type = "sequence"
seg1 = __import__("iiwa_msgs.msg", fromlist=["PilzSegment"]).PilzSegment()
seg1.motion = "ptp"
seg1.goal_type = "joints"
seg1_target = list(q0)
seg1_target[0] += 0.35
seg1.joints = seg1_target
seg1.blend_radius = 0.0
seg2 = __import__("iiwa_msgs.msg", fromlist=["PilzSegment"]).PilzSegment()
seg2.motion = "ptp"
seg2.goal_type = "joints"
seg2_target = list(seg1_target)
seg2_target[0] += 0.35
seg2.joints = seg2_target
seg2.blend_radius = 0.0
seq_goal.segments = [seg1, seg2]
seq_req.goal = seq_goal
seq_results = {}
def run_sequence():
    seq_results["result"] = submit_motion(seq_req, timeout=60.0)
seq_thread = threading.Thread(target=run_sequence)
seq_thread.start()
assert wait_until(
    lambda: motion_status().state == "EXECUTING"
    and len(joint_velocities()) >= 7
    and abs(float(joint_velocities()[0])) > 0.03,
    20.0,
    step=0.01,
    message="исполнение последовательности",
), (motion_status().state, motion_status().code, motion_status().message, joint_velocities())
wall_seq = time.monotonic()
# Вызываем /cobot/stop через Trigger в отдельном потоке (вызов синхронный).
trigger_result = {}
def run_trigger():
    from std_srvs.srv import Trigger
    trigger_result["result"] = call_service(Trigger, "/cobot/stop", Trigger.Request(), timeout=30.0)
trigger_thread = threading.Thread(target=run_trigger)
trigger_thread.start()
assert wait_until(lambda: motion_status().state == "STOPPING", 5.0, step=0.01, message="STOPPING по Trigger")
trigger_thread.join(timeout=30.0)
seq_thread.join(timeout=30.0)
assert trigger_result["result"].success, trigger_result["result"].message
assert has_cyrillic(trigger_result["result"].message)
st = motion_status()
assert st.state == "IDLE" and st.stop_confirmed and st.code == "STOPPED", (st.state, st.code, st.message)
seq_result = seq_results.get("result")
assert seq_result is not None and not seq_result.success, seq_result
assert seq_result.code in ("STOPPED", "CANCELED"), seq_result.code
q_after_seq = wait_joints_stable()
assert abs(q_after_seq[0] - q0[0]) < 0.6, "Остаток последовательности выполнен"
assert not any(
    item["state"] == "IDLE" and item["stop_phase"] == "stopped" and not item["stop_confirmed"]
    for item in status_since(wall_seq)
)
seq_trace = latest_trace_info()
assert seq_trace["complete"] and seq_trace["state"] == "IDLE"

# 2. Отмена действия клиента проходит контролируемый останов, не hold.
reset_idle_unlocked()
q1 = wait_joints()
goal = ExecuteMotion.Goal()
goal.request = make_trajectory_request(q1, [0.26, 0.14, 0.18, 0.14, 0.18, 0.14, 0.26], source="action:cancel")
goal_handle = action_call_async(ExecuteMotion, "/motion/execute", goal)
assert goal_handle.accepted
wait_executing_moving(min_velocity=0.10)
wall_cancel = time.monotonic()
cancel_future = goal_handle.cancel_goal_async()
assert wait_until(lambda: cancel_future.done(), 5.0, step=0.01, message="cancel действия")
assert wait_until(
    lambda: motion_status().state in ("IDLE", "LOCKED", "FAULT")
    and motion_status().stop_confirmed,
    15.0,
    step=0.02,
    message="подтверждение останова после cancel",
), (motion_status().state, motion_status().code, motion_status().message)
st_cancel = motion_status()
assert st_cancel.state == "IDLE" and st_cancel.stop_confirmed and st_cancel.code == "STOPPED", (
    st_cancel.state, st_cancel.code, st_cancel.message
)
cancel_feedback = feedback_since(wall_cancel)
assert any(item["phase"] == "braking" and not item["confirmed"] for item in cancel_feedback), cancel_feedback
assert any(item["phase"] == "stopped" and item["confirmed"] for item in cancel_feedback), cancel_feedback
cancel_trace = latest_trace_info()
wait_joints_stable()
print(json.dumps({
    "ok": True,
    "sequence_trace": seq_trace,
    "cancel_trace": cancel_trace,
    "sequence_code": seq_result.code,
    "cancel_state": st_cancel.state,
}, ensure_ascii=False))
""".replace("seq2_target = list(seg1_target)", "seq2_target = list(seg1_target)"),
        timeout=180,
    )
    # В коде выше опечатка seq2_target; заменяем на корректное имя перед выполнением невозможно,
    # поэтому проверяем, что проба дошла до конца.
    assert data["ok"] is True
    seq_summary = _validate_trace(data["sequence_trace"]["file_path"], require_braking=True)
    cancel_summary = _validate_trace(data["cancel_trace"]["file_path"], require_braking=True)
    print("CONTROLLED_STOP_UNIFIED", json.dumps(data, ensure_ascii=False))
    print("TRACE_SEQUENCE", json.dumps(seq_summary, ensure_ascii=False))
    print("TRACE_CANCEL", json.dumps(cancel_summary, ensure_ascii=False))


def test_s01_request_motion_stop_invokes_transport_and_reports_acceptance(
    monkeypatch,
) -> None:
    """S01: реальный вызов request_motion_stop идёт на /motion/control с точными полями."""
    from types import SimpleNamespace

    from iiwa_web import trajectory
    from iiwa_msgs.srv import ControlMotion

    calls = []

    class Bridge:
        def __init__(self, response=None, error=None):
            self.response = response
            self.error = error

        def call_service(self, service_type, name, request, timeout=0.0):
            calls.append(
                {
                    "type": service_type,
                    "name": name,
                    "operation": str(request.operation),
                    "reason": str(request.reason),
                    "timeout": timeout,
                }
            )
            if self.error:
                raise self.error
            return self.response

    status = SimpleNamespace(
        state="IDLE",
        locked=False,
        stop_phase="STOPPING",
        stop_confirmed=False,
        stop_request_id="req-1",
        stop_request_accepted=True,
        fault_code="",
        fault_message="",
        safety_stop_requested=False,
        safety_stop_confirmed=False,
    )
    response = SimpleNamespace(
        success=True,
        code="STOP_ACCEPTED",
        message="Запрос останова принят",
        status=status,
    )
    bridge = Bridge(response=response)
    monkeypatch.setattr(trajectory, "get_bridge", lambda: bridge)
    result = trajectory.request_motion_stop("Аудит", "stop")
    assert len(calls) == 1, calls
    call = calls[0]
    assert call["type"] is ControlMotion, call["type"]
    assert call["name"] == "/motion/control", call["name"]
    assert call["operation"] == "stop" and call["reason"] == "Аудит", call
    assert call["timeout"] > 0.0
    assert result["success"] is True
    assert result["stop_request_accepted"] is True
    assert result["stop_confirmed"] is False, "Принятие запроса не подтверждает покой"
    assert result["stop_request_id"] == "req-1"

    calls.clear()
    failed_bridge = Bridge(error=RuntimeError("канал недоступен"))
    monkeypatch.setattr(trajectory, "get_bridge", lambda: failed_bridge)
    failed = trajectory.request_motion_stop("Аудит", "stop")
    assert len(calls) == 1 and calls[0]["name"] == "/motion/control", calls
    assert failed["success"] is False
    assert failed["code"] == "MOTION_MANAGER_UNAVAILABLE", failed
    assert failed["stop_confirmed"] is False
    assert failed["stop_request_accepted"] is False
    assert "недоступен" in failed["message"].lower(), failed["message"]
